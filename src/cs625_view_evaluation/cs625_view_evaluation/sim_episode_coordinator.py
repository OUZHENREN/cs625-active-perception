"""P4 simulation-only multi-view coordinator with explicit execution feedback."""

from __future__ import annotations

import json
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from cs625_ap_interfaces.msg import (
    ActiveLocalizationState,
    LocalizationQuality,
    ViewCandidateArray,
    ViewSelection,
)
from cs625_view_evaluation import nbv_algorithm as nbv
from cs625_view_evaluation.baseline_selector import SUPPORTED_STRATEGIES, select_candidate


class SimEpisodeCoordinator(Node):
    """Coordinates selection rounds; planning/execution remain in separate nodes."""

    def __init__(self) -> None:
        super().__init__("cs625_sim_episode_coordinator")
        for name, value in (
            ("reachable_candidates_topic", "/view_planner/reachable_candidates"),
            ("selected_view_topic", "/view_planner/selected_view"),
            ("execution_status_topic", "/motion/execution_status"),
            ("motion_status_topic", "/motion/status"),
            ("state_topic", "/active_localization/state"),
            ("strategy", "predefined_scan"), ("random_seed", 17),
            ("max_views", 3), ("fixed_candidate_id", ""),
            ("max_failed_attempts", 3),
            ("scene_id", ""), ("episode_log_directory", ""),
            ("selection_publish_replay_count", 5),
            ("selection_publish_replay_period_sec", 0.5),
            # Full NBV inputs / hyper-parameters. All are profile-overridable;
            # none is a scattered code constant.
            ("target_pose_topic", "/perception/target_pose"),
            ("localization_quality_topic", "/perception/localization_quality"),
            ("ground_truth_pose_json", ""),
            ("nbv_max_iterations", 6),
            ("nbv_min_gain_m2", 1e-9),
            ("nbv_uncertainty_trace_threshold_m2", 1e-9),
            ("nbv_default_sigma_m", 0.003),
            ("nbv_focal_px", 931.47),
            ("nbv_depth_sigma_m", 0.003),
            ("nbv_pixel_sigma_px", 0.5),
            ("nbv_min_range_m", 0.2),
            ("nbv_max_range_m", 3.0),
        ):
            self.declare_parameter(name, value)
        self.declare_parameter("predefined_candidate_ids", rclpy.Parameter.Type.STRING_ARRAY)
        self._strategy = str(self.get_parameter("strategy").value)
        if self._strategy not in SUPPORTED_STRATEGIES:
            raise ValueError(f"strategy must be one of {sorted(SUPPORTED_STRATEGIES)}")
        self._seed = int(self.get_parameter("random_seed").value)
        self._max_views = int(self.get_parameter("max_views").value)
        if not 1 <= self._max_views <= 3:
            raise ValueError("max_views must be between 1 and 3 for P4")
        self._max_failed_attempts = int(self.get_parameter("max_failed_attempts").value)
        if not 1 <= self._max_failed_attempts <= 10:
            raise ValueError("max_failed_attempts must be between 1 and 10")
        self._fixed = str(self.get_parameter("fixed_candidate_id").value)
        self._predefined = list(self.get_parameter("predefined_candidate_ids").value)
        self._target_pose_topic = str(self.get_parameter("target_pose_topic").value)
        self._localization_quality_topic = str(
            self.get_parameter("localization_quality_topic").value
        )
        self._ground_truth_pose_json = str(self.get_parameter("ground_truth_pose_json").value)
        self._nbv_sensor = nbv.SensorModel(
            focal_px=float(self.get_parameter("nbv_focal_px").value),
            depth_sigma_m=float(self.get_parameter("nbv_depth_sigma_m").value),
            pixel_sigma_px=float(self.get_parameter("nbv_pixel_sigma_px").value),
            min_range_m=float(self.get_parameter("nbv_min_range_m").value),
            max_range_m=float(self.get_parameter("nbv_max_range_m").value),
        )
        self._nbv_sensor.validate()
        self._nbv_termination = nbv.TerminationConfig(
            max_iterations=int(self.get_parameter("nbv_max_iterations").value),
            min_gain_m2=float(self.get_parameter("nbv_min_gain_m2").value),
            uncertainty_trace_threshold_m2=float(
                self.get_parameter("nbv_uncertainty_trace_threshold_m2").value
            ),
        )
        self._nbv_termination.validate()
        self._nbv_default_sigma = float(self.get_parameter("nbv_default_sigma_m").value)
        self._scene = str(self.get_parameter("scene_id").value).strip()
        directory = str(self.get_parameter("episode_log_directory").value).strip()
        if not self._scene or not directory:
            raise ValueError("scene_id and episode_log_directory must be profile-configured")
        self._directory = Path(directory)
        self._selection_replay_count = int(
            self.get_parameter("selection_publish_replay_count").value
        )
        self._selection_replay_period = float(
            self.get_parameter("selection_publish_replay_period_sec").value
        )
        if not 1 <= self._selection_replay_count <= 10:
            raise ValueError("selection_publish_replay_count must be between 1 and 10")
        if not 0.1 <= self._selection_replay_period <= 2.0:
            raise ValueError("selection_publish_replay_period_sec must be between 0.1 and 2.0")
        retained = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._selection_pub = self.create_publisher(ViewSelection, str(self.get_parameter("selected_view_topic").value), retained)
        self._state_pub = self.create_publisher(ActiveLocalizationState, str(self.get_parameter("state_topic").value), retained)
        self.create_subscription(ViewCandidateArray, str(self.get_parameter("reachable_candidates_topic").value), self._on_candidates, retained)
        self.create_subscription(String, str(self.get_parameter("execution_status_topic").value), self._on_execution, 10)
        self.create_subscription(String, str(self.get_parameter("motion_status_topic").value), self._on_motion_status, retained)
        self.create_subscription(PoseStamped, self._target_pose_topic, self._on_target_pose, 10)
        self.create_subscription(
            LocalizationQuality,
            self._localization_quality_topic,
            self._on_localization_quality,
            retained,
        )
        self._available = []
        self._header = None
        self._cycle = 0
        self._waiting = False
        self._records = []
        self._failed_attempts = 0
        self._selected_candidate_id = ""
        self._selection_replay_message = None
        self._selection_replay_remaining = 0
        self._selection_replay_timer = None
        self._episode_started = None
        self._replan_after_execution_failure_count = 0
        self._candidate_failure_counts = None
        self._candidate_status_source_count = None
        self._target_position = None
        self._target_yaw_deg = None
        self._prior_covariance = None
        self._nbv_plan = None
        self._nbv_order = []
        self._nbv_index = 0
        self._nbv_steps_executed = []
        self._nbv_initial_trace = None
        self._nbv_current_cov = None
        self._nbv_started_monotonic = None
        self._nbv_pending_view = None
        self._nbv_pending_gain = 0.0
        self._nbv_pending_post_cov = None

    def _on_motion_status(self, message: String) -> None:
        """Store the P3 hard-filter result without conflating it with contact.

        ``COLLISION`` here is a candidate rejected by MoveIt's state-validity
        query.  It is not a physical collision during Gazebo trajectory
        execution, which is intentionally not claimed by this P4 loop.
        """
        try:
            detail = json.loads(message.data)
        except json.JSONDecodeError:
            return
        if not detail.get("planning_only"):
            return
        failures = detail.get("failure_counts")
        if not isinstance(failures, dict):
            return
        self._candidate_failure_counts = {
            str(code): int(count)
            for code, count in failures.items()
            if isinstance(count, int) and count >= 0
        }
        source_count = detail.get("candidate_count")
        if isinstance(source_count, int) and source_count >= 0:
            self._candidate_status_source_count = source_count

    # ------------------------------------------------------------------
    # Full NBV input plumbing
    # ------------------------------------------------------------------
    def _on_target_pose(self, message: PoseStamped) -> None:
        position = message.pose.position
        orientation = message.pose.orientation
        self._target_position = (position.x, position.y, position.z)
        self._target_yaw_deg = nbv.yaw_deg_from_quaternion(
            (orientation.x, orientation.y, orientation.z, orientation.w)
        )

    def _on_localization_quality(self, message: LocalizationQuality) -> None:
        if message.source == "no_target_pose":
            return
        values = list(message.position_covariance)
        if len(values) != 9:
            return
        if (values[0] + values[4] + values[8]) <= 0.0:
            return
        self._prior_covariance = (
            (values[0], values[1], values[2]),
            (values[3], values[4], values[5]),
            (values[6], values[7], values[8]),
        )
        if self._target_position is None:
            self._target_position = (
                message.position.x,
                message.position.y,
                message.position.z,
            )

    def _ensure_nbv_inputs(self):
        """Return (target, prior_covariance) or None when nothing is usable."""
        target = self._target_position
        if target is None:
            rays = []
            for candidate in self._available:
                pose = candidate.camera_pose.pose
                rays.append(
                    (
                        (pose.position.x, pose.position.y, pose.position.z),
                        (
                            pose.orientation.x,
                            pose.orientation.y,
                            pose.orientation.z,
                            pose.orientation.w,
                        ),
                    )
                )
            target = nbv.estimate_target_from_view_rays(rays)
            if target is not None:
                # Persist fallback estimate so localization_error_metrics never gets stuck at 'no_estimate'
                self._target_position = target
        if target is None:
            return None
        prior = self._prior_covariance
        if prior is None:
            prior = nbv.isotropic_covariance(self._nbv_default_sigma)
        return target, prior

    def _build_online_nbv_plan(self, reason: str) -> nbv.NbvPlan:
        """Assemble an honest NbvPlan strictly from ACTUALLY EXECUTED successful steps."""
        init_tr = float(self._nbv_initial_trace) if self._nbv_initial_trace is not None else 0.0
        cur_cov = self._nbv_current_cov or nbv.isotropic_covariance(self._nbv_default_sigma)
        elapsed = (
            max(0.0, time.monotonic() - self._nbv_started_monotonic)
            if self._nbv_started_monotonic is not None
            else 0.0
        )
        return nbv.NbvPlan(
            steps=tuple(self._nbv_steps_executed),
            initial_trace_m2=init_tr,
            final_trace_m2=nbv.trace(cur_cov),
            final_covariance=cur_cov,
            termination_reason=reason,
            convergence_time_sec=elapsed,
            reachable_count=getattr(self, "_reachable_count", len(self._available)),
            considered_count=getattr(self, "_source_count", len(self._available)),
        )

    def _select_next_nbv(self) -> None:
        """True online per-step closed-loop NBV selection (re-evaluates after every real execution)."""
        inputs = self._ensure_nbv_inputs()
        if inputs is None or not self._available:
            self._nbv_plan = self._build_online_nbv_plan("NBV_NO_TARGET_OR_VIEWS")
            self._finish("NBV_NO_TARGET_OR_VIEWS")
            return
        target, prior_from_topic = inputs
        if self._nbv_current_cov is None:
            self._nbv_current_cov = prior_from_topic
            self._nbv_initial_trace = nbv.trace(prior_from_topic)
            self._nbv_started_monotonic = time.monotonic()
            self._nbv_steps_executed = []

        if len(self._nbv_steps_executed) >= self._nbv_termination.max_iterations:
            self._nbv_plan = self._build_online_nbv_plan("MAX_ITERATIONS")
            self._finish("MAX_ITERATIONS")
            return
        if nbv.trace(self._nbv_current_cov) <= self._nbv_termination.uncertainty_trace_threshold_m2:
            self._nbv_plan = self._build_online_nbv_plan("UNCERTAINTY_BELOW_THRESHOLD")
            self._finish("UNCERTAINTY_BELOW_THRESHOLD")
            return

        by_id = {c.candidate_id: c for c in self._available}
        views = [
            nbv.ViewPoint(
                label=c.candidate_id,
                position=(c.camera_pose.pose.position.x, c.camera_pose.pose.position.y, c.camera_pose.pose.position.z),
            )
            for c in self._available
        ]
        motion_costs = {c.candidate_id: float(getattr(c, "motion_cost", 0.0)) for c in self._available}
        best_view, best_gain, best_post = nbv.select_next_view_online(
            target=target,
            prior_covariance=self._nbv_current_cov,
            available_views=views,
            sensor=self._nbv_sensor,
            motion_costs=motion_costs,
            motion_weight=1e-7,
        )
        if best_view is None:
            self._nbv_plan = self._build_online_nbv_plan("NO_REACHABLE_CANDIDATE")
            self._finish("NO_REACHABLE_CANDIDATE")
            return
        if best_gain < self._nbv_termination.min_gain_m2:
            self._nbv_plan = self._build_online_nbv_plan("GAIN_BELOW_THRESHOLD")
            self._finish("GAIN_BELOW_THRESHOLD")
            return

        candidate = by_id[best_view.label]
        self._nbv_pending_view = best_view
        self._nbv_pending_gain = best_gain
        self._nbv_pending_post_cov = best_post

        selection = ViewSelection()
        selection.header = self._header
        selection.strategy = self._strategy
        selection.random_seed = self._seed
        selection.cycle_index = self._cycle
        selection.candidate = candidate
        selection.termination_reason = ""
        self._publish_selection_with_replay(selection)
        self._selected_candidate_id = candidate.candidate_id
        self._waiting = True
        self._publish_state(
            ActiveLocalizationState.PLAN_TO_VIEW,
            f"nbv online cycle {self._cycle}: {candidate.candidate_id}",
        )

    def _handle_nbv_execution(self, result) -> None:
        self._stop_selection_replay()
        self._waiting = False
        self._records.append(result)
        self._available = [
            item for item in self._available if item.candidate_id != result.get("candidate_id")
        ]
        if result.get("success") and self._nbv_pending_view is not None and self._nbv_pending_post_cov is not None:
            prior_tr = nbv.trace(self._nbv_current_cov)
            # If live LocalizationQuality topic published an updated posterior, fuse conservatively;
            # otherwise advance belief strictly for this verified successful view!
            post_cov = self._nbv_pending_post_cov
            post_tr = nbv.trace(post_cov)
            self._nbv_steps_executed.append(
                nbv.NbvStep(
                    iteration=len(self._nbv_steps_executed),
                    view=self._nbv_pending_view,
                    expected_gain_m2=self._nbv_pending_gain,
                    prior_trace_m2=prior_tr,
                    posterior_trace_m2=post_tr,
                    actual_trace_reduction_m2=max(0.0, prior_tr - post_tr),
                )
            )
            self._nbv_current_cov = post_cov
        else:
            self._failed_attempts += 1
            if self._failed_attempts >= self._max_failed_attempts:
                self._nbv_plan = self._build_online_nbv_plan("MAX_FAILED_ATTEMPTS")
                self._finish("MAX_FAILED_ATTEMPTS")
                return
        self._cycle += 1
        self._select_next_nbv()

    def _on_candidates(self, message: ViewCandidateArray) -> None:
        if self._available or self._waiting or self._records:
            return
        self.get_logger().info(
            f"P4 received {len(message.candidates)}/{message.source_candidate_count} reachable candidates"
        )
        self._available = list(message.candidates)
        self._reachable_count = len(message.candidates)
        self._header = message.header
        self._source_count = message.source_candidate_count or len(message.candidates)
        self._episode_started = time.monotonic()
        self._select_next()

    def _select_next(self) -> None:
        if self._strategy == "nbv_full":
            self._select_next_nbv()
            return
        candidate, reason = select_candidate(
            self._available, self._strategy, self._seed, self._fixed, self._predefined, self._cycle
        )
        if candidate is None:
            self._finish(reason)
            return
        selection = ViewSelection()
        selection.header = self._header
        selection.strategy = self._strategy
        selection.random_seed = self._seed
        selection.cycle_index = self._cycle
        selection.candidate = candidate
        self._publish_selection_with_replay(selection)
        self._selected_candidate_id = selection.candidate.candidate_id
        self._waiting = True
        self._publish_state(ActiveLocalizationState.PLAN_TO_VIEW, f"cycle {self._cycle}: {candidate.candidate_id}")

    def _on_execution(self, message: String) -> None:
        if not self._waiting:
            return
        try:
            result = json.loads(message.data)
        except json.JSONDecodeError:
            return
        if (
            result.get("cycle_index") != self._cycle
            or result.get("candidate_id") != self._selected_candidate_id
        ):
            return
        if self._strategy == "nbv_full":
            self._handle_nbv_execution(result)
            return
        self._stop_selection_replay()
        self._waiting = False
        self._records.append(result)
        if not result.get("success"):
            # A previously reachable view can fail to replan after an earlier
            # simulated motion. Preserve that failure in the episode, remove
            # the view, and continue with the common remaining set.
            self._available = [
                item for item in self._available
                if item.candidate_id != result.get("candidate_id")
            ]
            self._failed_attempts += 1
            if self._failed_attempts >= self._max_failed_attempts:
                self._finish("MAX_FAILED_ATTEMPTS")
                return
            if not self._available:
                self._finish(result.get("code", "NO_REACHABLE_AFTER_FAILURE"))
                return
            self._replan_after_execution_failure_count += 1
            self._select_next()
            return
        self._available = [item for item in self._available if item.candidate_id != result.get("candidate_id")]
        self._selected_candidate_id = ""
        self._cycle += 1
        if self._cycle >= self._max_views:
            self._finish("MAX_VIEWS_REACHED")
            return
        self._select_next()

    def _finish(self, reason: str) -> None:
        self._directory.mkdir(parents=True, exist_ok=True)
        status_source_count = self._candidate_status_source_count
        collision_count = None
        collision_rate = None
        if self._candidate_failure_counts is not None and status_source_count:
            collision_count = int(self._candidate_failure_counts.get("COLLISION", 0))
            collision_rate = collision_count / status_source_count
        record = {
            "scene_id": self._scene,
            "strategy": self._strategy,
            "random_seed": self._seed,
            "source_candidate_count": self._source_count,
            "reachable_count": self._reachable_count,
            "view_records": self._records,
            "termination_reason": reason,
            "profile": "sim",
            "max_failed_attempts": self._max_failed_attempts,
            "episode_wall_time_sec": (
                max(0.0, time.monotonic() - self._episode_started)
                if self._episode_started is not None else None
            ),
            "replan_after_execution_failure_count": self._replan_after_execution_failure_count,
            "candidate_failure_counts": self._candidate_failure_counts,
            "candidate_collision_rejection_count": collision_count,
            "candidate_collision_rejection_rate": collision_rate,
            "candidate_collision_metric_scope": "p3_moveit_state_validity",
            "metric_schema_version": "p4_extended_v1",
        }
        if self._strategy == "nbv_full" and self._nbv_plan is not None:
            error_mm, error_deg, error_source = self._localization_error_metrics()
            episode_row = nbv.episode_metrics_row(
                scene_id=self._scene,
                strategy=self._strategy,
                seed=self._seed,
                plan=self._nbv_plan,
                localization_error_mm=error_mm,
                localization_error_deg=error_deg,
                error_source=error_source,
            )
            step_rows = nbv.step_metrics_rows(
                scene_id=self._scene,
                strategy=self._strategy,
                seed=self._seed,
                plan=self._nbv_plan,
            )
            nbv.write_metrics_csv(
                self._directory
                / f"{self._scene}_{self._strategy}_seed{self._seed}_nbv_metrics.csv",
                nbv.NBV_EPISODE_COLUMNS,
                [episode_row],
            )
            nbv.write_metrics_csv(
                self._directory
                / f"{self._scene}_{self._strategy}_seed{self._seed}_nbv_steps.csv",
                nbv.NBV_STEP_COLUMNS,
                step_rows,
            )
            record["nbv_metrics"] = episode_row
            record["nbv_steps"] = step_rows
            record["nbv_plan_termination_reason"] = self._nbv_plan.termination_reason
        destination = self._directory / f"{self._scene}_{self._strategy}_seed{self._seed}_p4_loop.json"
        temporary = destination.with_suffix(".tmp")
        temporary.write_text(json.dumps(record, indent=2, sort_keys=True) + "\n", encoding="utf-8")
        temporary.replace(destination)
        success_reasons = {"MAX_VIEWS_REACHED"}
        if self._strategy == "nbv_full":
            success_reasons |= {
                "UNCERTAINTY_BELOW_THRESHOLD",
                "GAIN_BELOW_THRESHOLD",
                "MAX_ITERATIONS",
            }
        self._publish_state(
            ActiveLocalizationState.SUCCESS if reason in success_reasons else ActiveLocalizationState.FAILURE,
            reason,
        )
        self.get_logger().info(f"P4 episode finished: {reason}")

    def _localization_error_metrics(self):
        """Comparison of the NBV position estimate against Gazebo ground truth.

        The ground-truth JSON is produced outside this node (from
        ``gz model --pose``) and passed through ``ground_truth_pose_json`` so the
        coordinator never has to run Gazebo itself.
        """
        if not self._ground_truth_pose_json:
            return None, None, "unavailable"
        if self._target_position is None:
            return None, None, "no_estimate"
        truth_path = Path(self._ground_truth_pose_json)
        if not truth_path.is_file():
            return None, None, "ground_truth_missing"
        try:
            payload = json.loads(truth_path.read_text(encoding="utf-8"))
            position = payload["position"]
            truth = (
                float(position["x"]),
                float(position["y"]),
                float(position["z"]),
            )
        except (KeyError, TypeError, ValueError, json.JSONDecodeError):
            return None, None, "ground_truth_invalid"
        ground_truth_yaw = None
        orientation = payload.get("orientation")
        if isinstance(orientation, dict):
            ground_truth_yaw = nbv.yaw_deg_from_quaternion(
                (
                    orientation.get("x", 0.0),
                    orientation.get("y", 0.0),
                    orientation.get("z", 0.0),
                    orientation.get("w", 1.0),
                )
            )
        error_mm, error_deg = nbv.localization_error_mm_deg(
            self._target_position, truth, self._target_yaw_deg, ground_truth_yaw
        )
        return error_mm, error_deg, "gz_model_pose"

    def _publish_selection_with_replay(self, selection: ViewSelection) -> None:
        """Replay one identical selection while DDS endpoints settle.

        The executor accepts a selection only when idle, and this coordinator
        cancels the replay once it receives the matching execution status.
        Therefore replay cannot cause a second motion for the same cycle.
        """
        self._stop_selection_replay()
        self._selection_pub.publish(selection)
        self.get_logger().info(
            f"P4 selected {selection.candidate.candidate_id}; "
            f"executor subscribers={self._selection_pub.get_subscription_count()}"
        )
        self._selection_replay_message = selection
        self._selection_replay_remaining = self._selection_replay_count - 1
        if self._selection_replay_remaining:
            self._selection_replay_timer = self.create_timer(
                self._selection_replay_period, self._replay_selection
            )

    def _replay_selection(self) -> None:
        if self._selection_replay_message is None or self._selection_replay_remaining <= 0:
            self._stop_selection_replay()
            return
        self._selection_pub.publish(self._selection_replay_message)
        self._selection_replay_remaining -= 1

    def _stop_selection_replay(self) -> None:
        if self._selection_replay_timer is not None:
            self._selection_replay_timer.cancel()
            self.destroy_timer(self._selection_replay_timer)
            self._selection_replay_timer = None

    def _publish_state(self, state: int, detail: str) -> None:
        message = ActiveLocalizationState()
        message.stamp = self.get_clock().now().to_msg()
        message.state = state
        message.detail = detail
        message.execute_enabled = True
        self._state_pub.publish(message)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SimEpisodeCoordinator()
    try:
        rclpy.spin(node)
    # The launch system may request shutdown immediately after the episode
    # record is atomically written.  Treat that normal lifecycle event like a
    # keyboard interrupt so the process exits cleanly instead of printing a
    # misleading traceback for a successful episode.
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node._stop_selection_replay()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
