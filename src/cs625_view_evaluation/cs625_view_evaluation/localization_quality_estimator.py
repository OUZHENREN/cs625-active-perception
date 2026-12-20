"""Publish a target-localization uncertainty estimate for information-driven NBV.

Data flow
---------
    /perception/target_pose (geometry_msgs/PoseStamped)
    TF: planning_frame <- camera_frame
                     -> LocalizationQualityEstimator (this node)
                     -> /perception/localization_quality (LocalizationQuality)
                     -> cs625_sim_episode_coordinator (NBV prior belief)

Why a producer is needed
------------------------
The whole repository referenced ``/perception/localization_quality`` but no
message type and no producer existed, so information-theoretic NBV had no prior
uncertainty to reduce.  This node supplies a minimal, honest estimate:

* **Source A (default) ``depth_sensor_model``** — a single depth view at range
  ``r`` localizes the target with lateral sigma ``(r/f)*sigma_pixel`` and depth
  sigma ``sigma_depth``; ``nbv_algorithm.single_view_covariance`` turns that into
  a 3x3 covariance.  The estimate is weak along the current viewing ray, which
  is precisely what a second view can reduce.
* **Source B ``empirical_pose_spread``** — when TF is unavailable but at least
  ``min_empirical_samples`` target poses have arrived, the per-axis variance of
  the recent pose window is used instead.

Neither source claims a validated localizer; the ``source`` field records which
one produced the numbers.  The node never moves anything and publishes only
state.
"""

from __future__ import annotations

import math
from collections import deque

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from cs625_ap_interfaces.msg import LocalizationQuality
from cs625_view_evaluation import nbv_algorithm as nbv


def _yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """Yaw (rad) of an xyzw quaternion."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class LocalizationQualityEstimator(Node):
    """Estimate target position covariance and publish LocalizationQuality."""

    def __init__(self) -> None:
        super().__init__("cs625_localization_quality_estimator")
        for name, value in (
            ("target_pose_topic", "/perception/target_pose"),
            ("output_topic", "/perception/localization_quality"),
            ("planning_frame", "base_link"),
            ("camera_frame", "camera_depth_optical_frame"),
            ("publish_period_sec", 0.5),
            ("sample_window", 10),
            ("min_empirical_samples", 3),
            ("default_sigma_m", 0.003),
            ("focal_px", 931.47),
            ("depth_sigma_m", 0.003),
            ("pixel_sigma_px", 0.5),
            ("min_range_m", 0.2),
            ("max_range_m", 3.0),
        ):
            self.declare_parameter(name, value)

        self._planning_frame = str(self.get_parameter("planning_frame").value)
        self._camera_frame = str(self.get_parameter("camera_frame").value)
        self._min_empirical = int(self.get_parameter("min_empirical_samples").value)
        self._default_sigma = float(self.get_parameter("default_sigma_m").value)
        self._sensor = nbv.SensorModel(
            focal_px=float(self.get_parameter("focal_px").value),
            depth_sigma_m=float(self.get_parameter("depth_sigma_m").value),
            pixel_sigma_px=float(self.get_parameter("pixel_sigma_px").value),
            min_range_m=float(self.get_parameter("min_range_m").value),
            max_range_m=float(self.get_parameter("max_range_m").value),
        )
        self._sensor.validate()
        window = int(self.get_parameter("sample_window").value)
        if window < 1:
            raise ValueError("sample_window must be >= 1")
        self._samples = deque(maxlen=window)
        self._target = None
        self._header_stamp = None

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._publisher = self.create_publisher(
            LocalizationQuality,
            str(self.get_parameter("output_topic").value),
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_subscription(
            PoseStamped,
            str(self.get_parameter("target_pose_topic").value),
            self._on_target_pose,
            10,
        )
        period = float(self.get_parameter("publish_period_sec").value)
        if period <= 0.0:
            raise ValueError("publish_period_sec must be positive")
        self.create_timer(period, self._publish_estimate)

    # ------------------------------------------------------------------
    def _on_target_pose(self, target_pose: PoseStamped) -> None:
        if not target_pose.header.frame_id:
            self.get_logger().warning("target pose has no frame_id; ignored")
            return
        try:
            target_in_planning = self._tf_buffer.transform(
                target_pose, self._planning_frame, timeout=Duration(seconds=0.2)
            )
        except TransformException as error:
            self.get_logger().warning(f"target pose transform unavailable: {error}")
            return
        position = target_in_planning.pose.position
        orientation = target_in_planning.pose.orientation
        self._target = (position.x, position.y, position.z)
        self._header_stamp = target_pose.header.stamp
        self._samples.append(
            (
                position.x,
                position.y,
                position.z,
                _yaw_from_quaternion(orientation.x, orientation.y, orientation.z, orientation.w),
            )
        )

    # ------------------------------------------------------------------
    def _camera_position(self):
        try:
            transform = self._tf_buffer.lookup_transform(
                self._planning_frame, self._camera_frame, Time()
            )
        except Exception:  # noqa: BLE001 - TF raises several unrelated exception types
            return None
        translation = transform.transform.translation
        return (translation.x, translation.y, translation.z)

    def _depth_model_covariance(self):
        if self._target is None:
            return None
        camera = self._camera_position()
        if camera is None:
            return None
        range_m = nbv.distance(self._target, camera)
        if not self._sensor.in_range(range_m):
            return None
        return nbv.single_view_covariance(camera, self._target, self._sensor), range_m

    def _empirical_diagonal_covariance(self):
        if len(self._samples) < self._min_empirical:
            return None
        count = len(self._samples)
        means = [sum(sample[axis] for sample in self._samples) / count for axis in range(3)]
        variances = [
            sum((sample[axis] - means[axis]) ** 2 for sample in self._samples) / count
            for axis in range(3)
        ]
        return (
            (variances[0], 0.0, 0.0),
            (0.0, variances[1], 0.0),
            (0.0, 0.0, variances[2]),
        )

    def _publish_estimate(self) -> None:
        message = LocalizationQuality()
        message.stamp = self.get_clock().now().to_msg()
        message.frame_id = self._planning_frame
        message.sample_count = len(self._samples)
        if self._target is None:
            message.source = "no_target_pose"
            default_covariance = nbv.isotropic_covariance(self._default_sigma)
            message.position_covariance = [
                default_covariance[row][col] for row in range(3) for col in range(3)
            ]
            message.uncertainty_trace = nbv.trace(default_covariance)
            message.uncertainty_sigma_m = nbv.final_sigma_m(message.uncertainty_trace)
            message.yaw_sigma_deg = 0.0
            self._publisher.publish(message)
            return

        message.position.x, message.position.y, message.position.z = self._target
        covariance = None
        source = "unavailable"
        yaw_sigma_deg = 0.0
        model = self._depth_model_covariance()
        if model is not None:
            covariance, range_m = model
            source = "depth_sensor_model"
            lateral_sigma = self._sensor.lateral_sigma_m(range_m)
            yaw_sigma_deg = math.degrees(math.atan2(lateral_sigma, max(range_m, 1e-6)))
        else:
            covariance = self._empirical_diagonal_covariance()
            if covariance is not None:
                source = "empirical_pose_spread"
        if covariance is None:
            covariance = nbv.isotropic_covariance(self._default_sigma)
            source = "default_isotropic"

        message.position_covariance = [covariance[row][col] for row in range(3) for col in range(3)]
        message.uncertainty_trace = nbv.trace(covariance)
        message.uncertainty_sigma_m = nbv.final_sigma_m(message.uncertainty_trace)
        message.yaw_sigma_deg = yaw_sigma_deg
        message.source = source
        self._publisher.publish(message)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LocalizationQualityEstimator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
