"""Full-space, uncertainty-driven Next-Best-View (NBV) core.

Why this module exists
----------------------
The previous pipeline selected views by ``max(coverage_proxy)`` where
``coverage_proxy = sin(elevation)`` (see ``candidate_generator.py``).  That is a
*geometry heuristic over a fixed candidate table*, not information-theoretic
NBV.  This module implements a real NBV objective:

    gain(view) = trace( Sigma_prior ) - trace( Sigma_posterior(view) )

where ``Sigma`` is the 3x3 position covariance of the target estimate and the
posterior fuses a Gaussian depth-camera measurement model.  Selection is a
*sequential greedy search over a densely sampled view space*, updating the
belief after every chosen view until an explicit termination criterion fires.

This module is deliberately ROS-free and dependency-free (pure Python + stdlib)
so it can be unit-tested offline and reused by any node.  The ROS node in
``localization_quality_estimator.py`` produces the prior covariance it consumes
and ``sim_episode_coordinator.py`` drives the selection loop.

Coordinate / uncertainty convention
-----------------------------------
All positions are in one right-handed frame (``base_link`` in the profile).
A single depth-camera view at range ``r`` has measurement noise:

    lateral (perpendicular to the ray): sigma_lat = (r / f) * sigma_pixel
    depth   (along the ray)           : sigma_rng = sigma_depth

so the information matrix of one view is

    J = (1/sigma_lat^2) * P_perp(d) + (1/sigma_rng^2) * P_par(d)

with ``P_par(d)=d d^T`` and ``P_perp(d)=I - d d^T``.  This makes the estimate
weak along the viewing ray (``sigma_depth`` ~ 3 mm) and strong laterally, which
is exactly why a second, roughly orthogonal view has high information gain.

All numeric defaults come from a :class:`SensorModel` dataclass; nothing is a
scattered magic number.
"""

from __future__ import annotations

import csv
import math
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Iterable, List, Optional, Sequence, Tuple

Matrix3 = Tuple[Tuple[float, float, float], Tuple[float, float, float], Tuple[float, float, float]]
Vector3 = Tuple[float, float, float]

IDENTITY3: Matrix3 = (
    (1.0, 0.0, 0.0),
    (0.0, 1.0, 0.0),
    (0.0, 0.0, 1.0),
)


# ---------------------------------------------------------------------------
# Small 3x3 linear algebra (pure Python; a 3x3 block is all this problem needs)
# ---------------------------------------------------------------------------
def mat_mul(left: Matrix3, right: Matrix3) -> Matrix3:
    return tuple(
        tuple(sum(left[row][k] * right[k][col] for k in range(3)) for col in range(3))
        for row in range(3)
    )


def mat_add(left: Matrix3, right: Matrix3) -> Matrix3:
    return tuple(
        tuple(left[row][col] + right[row][col] for col in range(3))
        for row in range(3)
    )


def mat_scale(matrix: Matrix3, factor: float) -> Matrix3:
    return tuple(tuple(value * factor for value in row) for row in matrix)


def trace(matrix: Matrix3) -> float:
    return float(matrix[0][0] + matrix[1][1] + matrix[2][2])


def outer(direction: Vector3) -> Matrix3:
    x, y, z = direction
    return ((x * x, x * y, x * z), (y * x, y * y, y * z), (z * x, z * y, z * z))


def mat_sub(left: Matrix3, right: Matrix3) -> Matrix3:
    return tuple(
        tuple(left[row][col] - right[row][col] for col in range(3))
        for row in range(3)
    )


def inv3(matrix: Matrix3, *, singular_epsilon: float = 0.0) -> Matrix3:
    """Inverse of a 3x3 matrix via the adjugate; raises on a singular matrix.

    ``singular_epsilon`` defaults to 0.0 because covariance matrices here are
    legitimately tiny (variances ~1e-7 m^2, determinant ~1e-19); a fixed
    absolute threshold would wrongly reject them as singular.
    """
    a, b, c = matrix[0]
    d, e, f = matrix[1]
    g, h, i = matrix[2]
    determinant = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g)
    if abs(determinant) <= singular_epsilon:
        raise ValueError("singular 3x3 matrix")
    inv_det = 1.0 / determinant
    return (
        ((e * i - f * h) * inv_det, (c * h - b * i) * inv_det, (b * f - c * e) * inv_det),
        ((f * g - d * i) * inv_det, (a * i - c * g) * inv_det, (c * d - a * f) * inv_det),
        ((d * h - e * g) * inv_det, (b * g - a * h) * inv_det, (a * e - b * d) * inv_det),
    )


def det3(matrix: Matrix3) -> float:
    a, b, c = matrix[0]
    d, e, f = matrix[1]
    g, h, i = matrix[2]
    return a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g)


def normalize(vector: Vector3) -> Vector3:
    length = math.sqrt(sum(component * component for component in vector))
    if length < 1e-12:
        raise ValueError("zero-length vector")
    return (vector[0] / length, vector[1] / length, vector[2] / length)


def _sub(left: Vector3, right: Vector3) -> Vector3:
    return (left[0] - right[0], left[1] - right[1], left[2] - right[2])


def distance(left: Vector3, right: Vector3) -> float:
    delta = _sub(left, right)
    return math.sqrt(sum(component * component for component in delta))


def isotropic_covariance(sigma_m: float) -> Matrix3:
    variance = float(sigma_m) ** 2
    return mat_scale(IDENTITY3, variance)


def quaternion_to_matrix_xyzw(quaternion: Sequence[float]) -> Matrix3:
    """Rotate a 3-vector: xyzw quaternion -> 3x3 rotation matrix."""
    x, y, z, w = (float(value) for value in quaternion)
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1e-12:
        raise ValueError("zero-norm quaternion")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return (
        (1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
        (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
        (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)),
    )


def rotation_forward_axis(quaternion: Sequence[float]) -> Vector3:
    """Optical-frame +Z (the look direction) expressed in the parent frame."""
    rotation = quaternion_to_matrix_xyzw(quaternion)
    return normalize((rotation[0][2], rotation[1][2], rotation[2][2]))


def yaw_deg_from_quaternion(quaternion: Sequence[float]) -> float:
    """Yaw (degrees) of an xyzw quaternion."""
    x, y, z, w = (float(value) for value in quaternion)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.degrees(math.atan2(siny_cosp, cosy_cosp))


# ---------------------------------------------------------------------------
# Sensor / measurement model
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class SensorModel:
    """Depth-camera noise model that turns a view geometry into an information matrix."""

    focal_px: float = 931.47
    depth_sigma_m: float = 0.003
    pixel_sigma_px: float = 0.5
    min_range_m: float = 0.2
    max_range_m: float = 3.0

    def validate(self) -> None:
        if self.focal_px <= 0.0:
            raise ValueError("focal_px must be positive")
        if self.depth_sigma_m <= 0.0 or self.pixel_sigma_px <= 0.0:
            raise ValueError("sensor sigmas must be positive")
        if not 0.0 < self.min_range_m < self.max_range_m:
            raise ValueError("min_range_m must be positive and below max_range_m")

    def lateral_sigma_m(self, range_m: float) -> float:
        return (range_m / self.focal_px) * self.pixel_sigma_px

    def in_range(self, range_m: float) -> bool:
        return self.min_range_m <= range_m <= self.max_range_m


def _ray(target: Vector3, camera: Vector3, sensor: SensorModel) -> Tuple[Vector3, float]:
    delta = _sub(target, camera)
    range_m = math.sqrt(sum(component * component for component in delta))
    if range_m < 1e-9:
        raise ValueError("camera coincides with target")
    return (delta[0] / range_m, delta[1] / range_m, delta[2] / range_m), range_m


def measurement_information(camera: Vector3, target: Vector3, sensor: SensorModel) -> Matrix3:
    """Information matrix (inverse covariance) of one depth-view measurement."""
    sensor.validate()
    direction, range_m = _ray(target, camera, sensor)
    lateral_sigma = sensor.lateral_sigma_m(range_m)
    lateral_information = 1.0 / (lateral_sigma * lateral_sigma)
    range_information = 1.0 / (sensor.depth_sigma_m * sensor.depth_sigma_m)
    dd = outer(direction)
    perpendicular = mat_sub(IDENTITY3, dd)
    return mat_add(
        mat_scale(perpendicular, lateral_information),
        mat_scale(dd, range_information),
    )


def single_view_covariance(camera: Vector3, target: Vector3, sensor: SensorModel) -> Matrix3:
    """Posterior covariance of a target estimated from one view (no prior)."""
    sensor.validate()
    direction, range_m = _ray(target, camera, sensor)
    lateral_sigma = sensor.lateral_sigma_m(range_m)
    dd = outer(direction)
    perpendicular = mat_sub(IDENTITY3, dd)
    return mat_add(
        mat_scale(perpendicular, lateral_sigma * lateral_sigma),
        mat_scale(dd, sensor.depth_sigma_m * sensor.depth_sigma_m),
    )


def posterior_covariance(
    prior_covariance: Matrix3,
    camera: Vector3,
    target: Vector3,
    sensor: SensorModel,
) -> Matrix3:
    """Gaussian posterior after fusing one measurement onto ``prior_covariance``."""
    prior_information = inv3(prior_covariance)
    fused = mat_add(prior_information, measurement_information(camera, target, sensor))
    return inv3(fused)


def expected_information_gain(
    prior_covariance: Matrix3,
    camera: Vector3,
    target: Vector3,
    sensor: SensorModel,
) -> float:
    """Expected trace reduction of adding this view (>= 0).

    For a linear-Gaussian measurement model the *expected* posterior covariance
    does not depend on the yet-unseen measurement, so this is deterministic and
    equals the mutual information in the trace (A-optimality) sense.
    """
    if not is_admissible(camera, target, sensor):
        return 0.0
    try:
        posterior = posterior_covariance(prior_covariance, camera, target, sensor)
    except ValueError:
        return 0.0
    return max(0.0, trace(prior_covariance) - trace(posterior))


def is_admissible(camera: Vector3, target: Vector3, sensor: SensorModel) -> bool:
    """A view is usable when it is inside the depth range and not degenerate."""
    try:
        _, range_m = _ray(target, camera, sensor)
    except ValueError:
        return False
    return sensor.in_range(range_m)


# ---------------------------------------------------------------------------
# Full view-space sampling (a dense lattice, NOT a curated candidate table)
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class ViewSpaceConfig:
    """Parameters describing how finely the reachable sphere around the target is sampled."""

    azimuth_steps: int = 12
    elevation_min_rad: float = math.radians(11.0)
    elevation_max_rad: float = math.radians(60.0)
    elevation_steps: int = 5
    radii_m: Tuple[float, ...] = (0.55, 0.70, 0.85)

    def validate(self) -> None:
        if self.azimuth_steps < 3 or self.elevation_steps < 1:
            raise ValueError("view space needs >=3 azimuth and >=1 elevation steps")
        if not 0.0 <= self.elevation_min_rad < self.elevation_max_rad < math.pi / 2.0:
            raise ValueError("elevation bounds must be within [0, pi/2)")
        if not self.radii_m or any(radius <= 0.0 for radius in self.radii_m):
            raise ValueError("all view radii must be positive")

    def sample_count(self) -> int:
        return self.azimuth_steps * self.elevation_steps * len(self.radii_m)


@dataclass(frozen=True)
class ViewPoint:
    """One camera position that always looks at the target."""

    label: str
    position: Vector3
    azimuth_rad: float = 0.0
    elevation_rad: float = 0.0
    radius_m: float = 0.0


def sample_full_view_space(target: Vector3, config: ViewSpaceConfig) -> List[ViewPoint]:
    """Enumerate a dense lattice over azimuth x elevation x radius around the target."""
    config.validate()
    views: List[ViewPoint] = []
    for radius in config.radii_m:
        for elevation_index in range(config.elevation_steps):
            fraction = (elevation_index + 0.5) / config.elevation_steps
            elevation = config.elevation_min_rad + fraction * (
                config.elevation_max_rad - config.elevation_min_rad
            )
            for azimuth_index in range(config.azimuth_steps):
                azimuth = 2.0 * math.pi * azimuth_index / config.azimuth_steps
                position = (
                    target[0] + radius * math.cos(elevation) * math.cos(azimuth),
                    target[1] + radius * math.cos(elevation) * math.sin(azimuth),
                    target[2] + radius * math.sin(elevation),
                )
                views.append(
                    ViewPoint(
                        label=f"az{azimuth_index:02d}_el{elevation_index:02d}_r{radius:.2f}",
                        position=position,
                        azimuth_rad=azimuth,
                        elevation_rad=elevation,
                        radius_m=radius,
                    )
                )
    return views


def estimate_target_from_view_rays(poses: Iterable[Tuple[Vector3, Sequence[float]]]) -> Optional[Vector3]:
    """Least-squares intersection of look-at rays (recovers the target from candidates).

    Each ``pose`` is ``(position, xyzw_quaternion)`` whose +Z axis points at the
    target.  Solves ``sum (I - d d^T) x = sum (I - d d^T) p`` for the closest
    point to all rays.  Returns ``None`` when the rays are near-parallel.
    """
    accum = [[0.0, 0.0, 0.0] for _ in range(3)]
    rhs = [0.0, 0.0, 0.0]
    count = 0
    for position, quaternion in poses:
        try:
            direction = rotation_forward_axis(quaternion)
        except ValueError:
            continue
        projector = mat_sub(IDENTITY3, outer(direction))
        for row in range(3):
            for col in range(3):
                accum[row][col] += projector[row][col]
            rhs[row] += sum(projector[row][col] * position[col] for col in range(3))
        count += 1
    if count < 2:
        return None
    try:
        solution = inv3(
            (
                tuple(accum[0]),
                tuple(accum[1]),
                tuple(accum[2]),
            ),
            singular_epsilon=1e-9,
        )
    except ValueError:
        return None
    return (
        sum(solution[0][col] * rhs[col] for col in range(3)),
        sum(solution[1][col] * rhs[col] for col in range(3)),
        sum(solution[2][col] * rhs[col] for col in range(3)),
    )


# ---------------------------------------------------------------------------
# Sequential greedy NBV plan + termination
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class TerminationConfig:
    """Explicit stopping rules for the sequential search."""

    max_iterations: int = 6
    min_gain_m2: float = 1e-9
    uncertainty_trace_threshold_m2: float = 1e-9

    def validate(self) -> None:
        if self.max_iterations < 1:
            raise ValueError("max_iterations must be >= 1")
        if self.min_gain_m2 < 0.0 or self.uncertainty_trace_threshold_m2 < 0.0:
            raise ValueError("termination thresholds must be non-negative")


@dataclass
class NbvStep:
    iteration: int
    view: ViewPoint
    expected_gain_m2: float
    prior_trace_m2: float
    posterior_trace_m2: float

    @property
    def actual_trace_reduction_m2(self) -> float:
        """Modelled reduction; at runtime the loop overwrites with measured value."""
        return self.prior_trace_m2 - self.posterior_trace_m2


@dataclass
class NbvPlan:
    steps: List[NbvStep] = field(default_factory=list)
    termination_reason: str = "NOT_STARTED"
    initial_trace_m2: float = 0.0
    final_trace_m2: float = 0.0
    convergence_time_sec: float = 0.0
    reachable_count: int = 0
    considered_count: int = 0

    @property
    def iterations(self) -> int:
        return len(self.steps)

    @property
    def selected_positions(self) -> List[Vector3]:
        return [step.view.position for step in self.steps]

    @property
    def selected_labels(self) -> List[str]:
        return [step.view.label for step in self.steps]


def plan_full_nbv(
    target: Vector3,
    prior_covariance: Matrix3,
    views: Sequence[ViewPoint],
    sensor: SensorModel,
    termination: TerminationConfig,
    reachable: Optional[Callable[[ViewPoint], bool]] = None,
    clock: Callable[[], float] = time.perf_counter,
) -> NbvPlan:
    """Greedy full-space NBV: pick max-gain view, fuse, repeat until termination.

    ``reachable`` is an injected predicate (MoveIt IK/validity in production,
    a geometric predicate in tests).  The search always evaluates every
    remaining view at every step, so the chosen position is never restricted to
    a small hand-authored candidate table.
    """
    sensor.validate()
    termination.validate()
    started = clock()
    plan = NbvPlan(
        initial_trace_m2=trace(prior_covariance),
        final_trace_m2=trace(prior_covariance),
        considered_count=len(views),
    )
    admissible = [
        view for view in views
        if is_admissible(view.position, target, sensor)
        and (reachable is None or reachable(view))
    ]
    plan.reachable_count = len(admissible)
    covariance = prior_covariance

    if not admissible:
        plan.termination_reason = "NO_ADMISSIBLE_VIEW"
        plan.convergence_time_sec = max(0.0, clock() - started)
        return plan

    while True:
        if plan.iterations >= termination.max_iterations:
            plan.termination_reason = "MAX_ITERATIONS"
            break
        if trace(covariance) <= termination.uncertainty_trace_threshold_m2:
            plan.termination_reason = "UNCERTAINTY_BELOW_THRESHOLD"
            break

        best_view: Optional[ViewPoint] = None
        best_gain = -1.0
        for view in admissible:
            gain = expected_information_gain(covariance, view.position, target, sensor)
            if gain > best_gain:
                best_gain = gain
                best_view = view
        if best_view is None or best_gain < termination.min_gain_m2:
            plan.termination_reason = "GAIN_BELOW_THRESHOLD"
            break

        prior_trace = trace(covariance)
        covariance = posterior_covariance(covariance, best_view.position, target, sensor)
        plan.steps.append(
            NbvStep(
                iteration=plan.iterations,
                view=best_view,
                expected_gain_m2=best_gain,
                prior_trace_m2=prior_trace,
                posterior_trace_m2=trace(covariance),
            )
        )
        admissible = [view for view in admissible if view is not best_view]

    plan.final_trace_m2 = trace(covariance)
    plan.convergence_time_sec = max(0.0, clock() - started)
    return plan


# ---------------------------------------------------------------------------
# Metrics: localization error and CSV column contract
# ---------------------------------------------------------------------------
def localization_error_mm_deg(
    estimated_position: Sequence[float],
    ground_truth_position: Sequence[float],
    estimated_yaw_deg: Optional[float] = None,
    ground_truth_yaw_deg: Optional[float] = None,
) -> Tuple[float, Optional[float]]:
    """Position error in millimetres and absolute wrapped yaw error in degrees."""
    delta = (
        float(estimated_position[0]) - float(ground_truth_position[0]),
        float(estimated_position[1]) - float(ground_truth_position[1]),
        float(estimated_position[2]) - float(ground_truth_position[2]),
    )
    error_mm = 1000.0 * math.sqrt(sum(component * component for component in delta))
    if estimated_yaw_deg is None or ground_truth_yaw_deg is None:
        return error_mm, None
    difference = (float(estimated_yaw_deg) - float(ground_truth_yaw_deg)) % 360.0
    if difference > 180.0:
        difference -= 360.0
    return error_mm, abs(difference)


NBV_EPISODE_COLUMNS: Tuple[str, ...] = (
    "scene_id",
    "strategy",
    "seed",
    "reachable_candidate_count",
    "considered_candidate_count",
    "iterations",
    "convergence_time_sec",
    "termination_reason",
    "initial_uncertainty_trace_m2",
    "final_uncertainty_trace_m2",
    "final_uncertainty_sigma_m",
    "localization_error_mm",
    "localization_error_deg",
    "localization_error_source",
)

NBV_STEP_COLUMNS: Tuple[str, ...] = (
    "scene_id",
    "strategy",
    "seed",
    "iteration",
    "candidate_id",
    "camera_x",
    "camera_y",
    "camera_z",
    "expected_information_gain_m2",
    "prior_uncertainty_trace_m2",
    "posterior_uncertainty_trace_m2",
    "actual_trace_reduction_m2",
)


def final_sigma_m(trace_m2: float) -> float:
    """RMS position uncertainty (sqrt of mean variance) in metres."""
    return math.sqrt(max(0.0, float(trace_m2)) / 3.0)


def episode_metrics_row(
    *,
    scene_id: str,
    strategy: str,
    seed: int,
    plan: NbvPlan,
    localization_error_mm: Optional[float] = None,
    localization_error_deg: Optional[float] = None,
    error_source: str = "unavailable",
) -> dict:
    """One episode-level metric row using :data:`NBV_EPISODE_COLUMNS` keys."""
    return {
        "scene_id": scene_id,
        "strategy": strategy,
        "seed": int(seed),
        "reachable_candidate_count": int(plan.reachable_count),
        "considered_candidate_count": int(plan.considered_count),
        "iterations": int(plan.iterations),
        "convergence_time_sec": round(float(plan.convergence_time_sec), 6),
        "termination_reason": plan.termination_reason,
        "initial_uncertainty_trace_m2": float(plan.initial_trace_m2),
        "final_uncertainty_trace_m2": float(plan.final_trace_m2),
        "final_uncertainty_sigma_m": round(final_sigma_m(plan.final_trace_m2), 9),
        "localization_error_mm": None if localization_error_mm is None else round(float(localization_error_mm), 3),
        "localization_error_deg": None if localization_error_deg is None else round(float(localization_error_deg), 4),
        "localization_error_source": error_source,
    }


def step_metrics_rows(*, scene_id: str, strategy: str, seed: int, plan: NbvPlan) -> List[dict]:
    """One row per selected view using :data:`NBV_STEP_COLUMNS` keys."""
    rows: List[dict] = []
    for step in plan.steps:
        rows.append(
            {
                "scene_id": scene_id,
                "strategy": strategy,
                "seed": int(seed),
                "iteration": int(step.iteration),
                "candidate_id": step.view.label,
                "camera_x": round(float(step.view.position[0]), 6),
                "camera_y": round(float(step.view.position[1]), 6),
                "camera_z": round(float(step.view.position[2]), 6),
                "expected_information_gain_m2": float(step.expected_gain_m2),
                "prior_uncertainty_trace_m2": float(step.prior_trace_m2),
                "posterior_uncertainty_trace_m2": float(step.posterior_trace_m2),
                "actual_trace_reduction_m2": float(step.actual_trace_reduction_m2),
            }
        )
    return rows


def select_next_view_online(
    *,
    target: Vector3,
    prior_covariance: Matrix3,
    available_views: Sequence[ViewPoint],
    sensor: SensorModel,
    glare_normal: Optional[Vector3] = None,
    glare_angle_deg: float = 12.0,
    motion_costs: Optional[dict] = None,
    motion_weight: float = 0.0,
) -> Tuple[Optional[ViewPoint], float, Matrix3]:
    """Select ONE next best view online from currently available views (true closed-loop step).

    Applies coaxial metallic glare attenuation when ``glare_normal`` is provided and
    optional motion-cost regularization without precomputing open-loop sequences at cycle 0.
    """
    sensor.validate()
    prior_tr = trace(prior_covariance)
    cos_glare = math.cos(math.radians(glare_angle_deg))
    best_view: Optional[ViewPoint] = None
    best_score = -float("inf")
    best_gain = 0.0
    best_post = prior_covariance

    for view in available_views:
        try:
            direction, range_m = _ray(target, view.position, sensor)
        except ValueError:
            continue
        if not sensor.in_range(range_m):
            continue
        post = posterior_covariance(prior_covariance, view.position, target, sensor)
        raw_gain = prior_tr - trace(post)
        # Attenuate coaxial metallic glare views (viewing ray aligned with plate normal within 12 deg)
        glare_scale = 1.0
        if glare_normal is not None:
            gn = normalize(glare_normal)
            cos_inc = abs(direction[0] * gn[0] + direction[1] * gn[1] + direction[2] * gn[2])
            if cos_inc >= cos_glare:
                glare_scale = 0.25
        m_cost = float((motion_costs or {}).get(view.label, 0.0))
        score = glare_scale * raw_gain - motion_weight * m_cost
        if score > best_score:
            best_score = score
            best_view = view
            best_gain = raw_gain * glare_scale
            best_post = post
    return best_view, best_gain, best_post


def write_metrics_csv(path, columns: Sequence[str], rows: Iterable[dict]) -> None:
    """Write rows (dicts keyed by ``columns``) to a CSV atomically."""
    destination = Path(path)
    destination.parent.mkdir(parents=True, exist_ok=True)
    temporary = destination.with_suffix(destination.suffix + ".tmp")
    with temporary.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(columns))
        writer.writeheader()
        for row in rows:
            writer.writerow({column: row.get(column) for column in columns})
    temporary.replace(destination)
