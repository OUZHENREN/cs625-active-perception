# Estimated target-localization quality / uncertainty (Gaussian approximation).
#
# Producer: cs625_view_evaluation/localization_quality_estimator
# Data flow: /perception/target_pose + TF(base_link <- camera_depth_optical_frame)
#            -> LocalizationQualityEstimator -> /perception/localization_quality
# Consumer: cs625_sim_episode_coordinator (full NBV prior belief)
#
# This is the minimal interface needed by information-theoretic NBV: the target
# position estimate and its 3x3 covariance.  It intentionally does NOT claim a
# validated localizer; ``source`` records how the numbers were produced.
builtin_interfaces/Time stamp
string frame_id

# Best current estimate of the target origin in ``frame_id``.
geometry_msgs/Point position

# Row-major 3x3 position covariance in m^2 (xx, xy, xz, yx, yy, yz, zx, zy, zz).
float64[9] position_covariance

# Convenience scalars derived from position_covariance.
float64 uncertainty_trace   # sum of the diagonal (m^2)
float64 uncertainty_sigma_m # sqrt(trace / 3), RMS position uncertainty (m)
float64 yaw_sigma_deg       # 1-sigma angular uncertainty about the viewing axis (deg)

uint32 sample_count
string source               # e.g. "depth_sensor_model" or "empirical_pose_spread"
