"""Offline unit tests for the full-space information-driven NBV algorithm.

Covers the research-relevant guarantees:
* the gain function is monotone in the right directions (distance / geometry);
* every termination criterion fires at the right boundary;
* the search really explores a dense view space, not a small candidate table;
* the persisted metric rows expose every required field.

The module under test (``cs625_view_evaluation.nbv_algorithm``) is ROS-free, so
these tests run with plain ``python3 -m pytest`` without a ROS runtime.
"""

from __future__ import annotations

import csv
import math
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "src" / "cs625_view_evaluation"))

from cs625_view_evaluation import nbv_algorithm as nbv  # noqa: E402


SENSOR = nbv.SensorModel()
TARGET = (0.0, 0.0, 0.10)
SINGLE_VIEW_CAM = (0.65, 0.0, 0.35)


def _prior_from_one_view():
    return nbv.single_view_covariance(SINGLE_VIEW_CAM, TARGET, SENSOR)


# ---------------------------------------------------------------------------
# Gain monotonicity
# ---------------------------------------------------------------------------
def test_gain_decreases_with_range_for_a_fixed_prior():
    prior = _prior_from_one_view()
    close = nbv.expected_information_gain(prior, (0.0, 0.35, 0.20), TARGET, SENSOR)
    far = nbv.expected_information_gain(prior, (0.0, 1.20, 0.50), TARGET, SENSOR)
    assert close > far > 0.0


def test_orthogonal_view_has_more_gain_than_collinear_view():
    prior = _prior_from_one_view()
    # Collinear with the original viewing ray (same direction, further out).
    collinear = nbv.expected_information_gain(prior, (1.30, 0.0, 0.60), TARGET, SENSOR)
    # Roughly orthogonal: triangulates the depth-weak direction.
    orthogonal = nbv.expected_information_gain(prior, (0.0, 0.65, 0.35), TARGET, SENSOR)
    assert orthogonal > collinear > 0.0


def test_gain_is_zero_when_view_is_out_of_range():
    prior = _prior_from_one_view()
    gain = nbv.expected_information_gain(prior, (5.0, 0.0, 0.0), TARGET, SENSOR)
    assert gain == 0.0
    assert nbv.is_admissible((5.0, 0.0, 0.0), TARGET, SENSOR) is False


def test_posterior_trace_never_increases():
    prior = _prior_from_one_view()
    posterior = nbv.posterior_covariance(prior, (0.0, 0.65, 0.35), TARGET, SENSOR)
    assert nbv.trace(posterior) <= nbv.trace(prior) + 1e-15


# ---------------------------------------------------------------------------
# Termination criteria
# ---------------------------------------------------------------------------
def _dense_views():
    return nbv.sample_full_view_space(TARGET, nbv.ViewSpaceConfig())


def test_max_iterations_terminates():
    plan = nbv.plan_full_nbv(
        TARGET, _prior_from_one_view(), _dense_views(), SENSOR,
        nbv.TerminationConfig(max_iterations=3, min_gain_m2=0.0,
                              uncertainty_trace_threshold_m2=0.0),
    )
    assert plan.iterations == 3
    assert plan.termination_reason == "MAX_ITERATIONS"


def test_gain_below_threshold_terminates_immediately():
    plan = nbv.plan_full_nbv(
        TARGET, _prior_from_one_view(), _dense_views(), SENSOR,
        nbv.TerminationConfig(max_iterations=5, min_gain_m2=1e9,
                              uncertainty_trace_threshold_m2=0.0),
    )
    assert plan.iterations == 0
    assert plan.termination_reason == "GAIN_BELOW_THRESHOLD"


def test_uncertainty_below_threshold_terminates():
    plan = nbv.plan_full_nbv(
        TARGET, _prior_from_one_view(), _dense_views(), SENSOR,
        nbv.TerminationConfig(max_iterations=5, min_gain_m2=0.0,
                              uncertainty_trace_threshold_m2=1e9),
    )
    assert plan.iterations == 0
    assert plan.termination_reason == "UNCERTAINTY_BELOW_THRESHOLD"


def test_no_admissible_view_terminates():
    far_views = [nbv.ViewPoint(label="far", position=(9.0, 9.0, 9.0))]
    plan = nbv.plan_full_nbv(
        TARGET, _prior_from_one_view(), far_views, SENSOR,
        nbv.TerminationConfig(),
    )
    assert plan.termination_reason == "NO_ADMISSIBLE_VIEW"
    assert plan.iterations == 0


def test_reachable_predicate_is_respected():
    views = _dense_views()
    allowed = {views[0].label}
    plan = nbv.plan_full_nbv(
        TARGET, _prior_from_one_view(), views, SENSOR,
        nbv.TerminationConfig(max_iterations=2),
        reachable=lambda view: view.label in allowed,
    )
    assert plan.reachable_count == 1
    assert plan.iterations == 1
    assert plan.selected_labels == [views[0].label]


# ---------------------------------------------------------------------------
# Full-space search: not a small candidate table
# ---------------------------------------------------------------------------
def test_sample_full_view_space_matches_configuration():
    config = nbv.ViewSpaceConfig(azimuth_steps=10, elevation_steps=4, radii_m=(0.5, 0.7))
    views = nbv.sample_full_view_space(TARGET, config)
    assert len(views) == 10 * 4 * 2 == config.sample_count()
    assert len({view.label for view in views}) == len(views)


def test_search_improves_over_a_small_hand_table():
    prior = _prior_from_one_view()
    small_table = [
        nbv.ViewPoint(label="t0", position=(1.30, 0.0, 0.60)),   # collinear
        nbv.ViewPoint(label="t1", position=(0.0, 0.65, 0.35)),   # orthogonal
        nbv.ViewPoint(label="t2", position=(0.0, 0.0, 0.90)),    # along +z
    ]
    termination = nbv.TerminationConfig(max_iterations=3, min_gain_m2=0.0,
                                        uncertainty_trace_threshold_m2=0.0)
    table_plan = nbv.plan_full_nbv(TARGET, prior, small_table, SENSOR, termination)
    dense_plan = nbv.plan_full_nbv(TARGET, prior, _dense_views(), SENSOR, termination)

    # The dense search considers far more views and never ends with more uncertainty.
    assert dense_plan.considered_count > len(small_table)
    assert dense_plan.final_trace_m2 <= table_plan.final_trace_m2 + 1e-15
    # Every selected view comes from the dense sampled set, not a curated list.
    dense_labels = {view.label for view in _dense_views()}
    assert set(dense_plan.selected_labels).issubset(dense_labels)


def test_search_does_not_depend_on_a_fixed_candidate_id_scheme():
    prior = _prior_from_one_view()
    termination = nbv.TerminationConfig(max_iterations=2)
    relabeled = [
        nbv.ViewPoint(label=f"custom_{index}", position=view.position)
        for index, view in enumerate(_dense_views())
    ]
    plan = nbv.plan_full_nbv(TARGET, prior, relabeled, SENSOR, termination)
    assert plan.iterations == 2
    assert all(label.startswith("custom_") for label in plan.selected_labels)


# ---------------------------------------------------------------------------
# Target recovery from look-at rays
# ---------------------------------------------------------------------------
def test_estimate_target_from_look_at_rays():
    target = (0.3, -0.2, 0.15)
    cameras = [(0.9, 0.0, 0.4), (0.0, 0.8, 0.5), (0.2, 0.1, 1.0)]
    poses = []
    for camera in cameras:
        forward = nbv.normalize(nbv._sub(target, camera))  # noqa: SLF001 - same package helper
        # Build a quaternion whose +Z axis is ``forward`` via the rotation that
        # maps +Z to forward (sufficient for the least-squares recovery).
        up = (0.0, 0.0, 1.0)
        if abs(sum(forward[index] * up[index] for index in range(3))) > 0.98:
            up = (0.0, 1.0, 0.0)
        right = nbv.normalize(
            (
                up[1] * forward[2] - up[2] * forward[1],
                up[2] * forward[0] - up[0] * forward[2],
                up[0] * forward[1] - up[1] * forward[0],
            )
        )
        down = (
            forward[1] * right[2] - forward[2] * right[1],
            forward[2] * right[0] - forward[0] * right[2],
            forward[0] * right[1] - forward[1] * right[0],
        )
        # Rotation matrix columns are (right, down, forward) -> convert to quat.
        quat = _quat_from_rotation((right, down, forward))
        poses.append((camera, quat))
    recovered = nbv.estimate_target_from_view_rays(poses)
    assert recovered is not None
    assert nbv.distance(recovered, target) < 1e-6


def _quat_from_rotation(columns):
    (r0, r1, r2) = columns  # each is a column vector
    m = (
        (r0[0], r1[0], r2[0]),
        (r0[1], r1[1], r2[1]),
        (r0[2], r1[2], r2[2]),
    )
    trace = m[0][0] + m[1][1] + m[2][2]
    if trace > 0.0:
        scale = math.sqrt(trace + 1.0) * 2.0
        return (
            (m[2][1] - m[1][2]) / scale,
            (m[0][2] - m[2][0]) / scale,
            (m[1][0] - m[0][1]) / scale,
            0.25 * scale,
        )
    diag = [m[0][0], m[1][1], m[2][2]]
    index = diag.index(max(diag))
    if index == 0:
        scale = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2.0
        return (
            0.25 * scale,
            (m[0][1] + m[1][0]) / scale,
            (m[0][2] + m[2][0]) / scale,
            (m[2][1] - m[1][2]) / scale,
        )
    if index == 1:
        scale = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2.0
        return (
            (m[0][1] + m[1][0]) / scale,
            0.25 * scale,
            (m[1][2] + m[2][1]) / scale,
            (m[0][2] - m[2][0]) / scale,
        )
    scale = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2.0
    return (
        (m[0][2] + m[2][0]) / scale,
        (m[1][2] + m[2][1]) / scale,
        0.25 * scale,
        (m[1][0] - m[0][1]) / scale,
    )


# ---------------------------------------------------------------------------
# Metric completeness and CSV persistence
# ---------------------------------------------------------------------------
def test_locization_error_mm_deg():
    error_mm, error_deg = nbv.localization_error_mm_deg(
        (0.001, 0.0, 0.0), (0.0, 0.0, 0.0), estimated_yaw_deg=181.0, ground_truth_yaw_deg=-179.0
    )
    assert error_mm == pytest.approx(1.0)
    assert error_deg == pytest.approx(0.0)  # 181 vs -179 is a 0 deg wrap


def test_episode_and_step_rows_have_every_required_column():
    plan = nbv.plan_full_nbv(
        TARGET, _prior_from_one_view(), _dense_views(), SENSOR,
        nbv.TerminationConfig(max_iterations=3),
    )
    episode = nbv.episode_metrics_row(
        scene_id="scene", strategy="nbv_full", seed=17, plan=plan,
        localization_error_mm=2.5, localization_error_deg=0.4, error_source="gz_model_pose",
    )
    for column in ("reachable_candidate_count", "iterations", "convergence_time_sec",
                   "termination_reason", "final_uncertainty_trace_m2",
                   "localization_error_mm", "localization_error_deg"):
        assert column in nbv.NBV_EPISODE_COLUMNS
        assert column in episode
    steps = nbv.step_metrics_rows(scene_id="scene", strategy="nbv_full", seed=17, plan=plan)
    assert len(steps) == plan.iterations
    for column in ("expected_information_gain_m2", "actual_trace_reduction_m2",
                   "prior_uncertainty_trace_m2", "posterior_uncertainty_trace_m2"):
        assert column in nbv.NBV_STEP_COLUMNS
        assert column in steps[0]


def test_write_metrics_csv_round_trips(tmp_path):
    plan = nbv.plan_full_nbv(
        TARGET, _prior_from_one_view(), _dense_views(), SENSOR,
        nbv.TerminationConfig(max_iterations=2),
    )
    destination = tmp_path / "nbv_metrics.csv"
    nbv.write_metrics_csv(
        destination,
        nbv.NBV_EPISODE_COLUMNS,
        [nbv.episode_metrics_row(scene_id="s", strategy="nbv_full", seed=1, plan=plan)],
    )
    with destination.open(newline="", encoding="utf-8") as handle:
        rows = list(csv.DictReader(handle))
    assert len(rows) == 1
    assert set(rows[0].keys()) == set(nbv.NBV_EPISODE_COLUMNS)
    assert rows[0]["strategy"] == "nbv_full"
    assert rows[0]["localization_error_source"] == "unavailable"
