#pragma once

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace cs625 {

using Vec3 = Eigen::Vector3d;
using Vec6 = Eigen::Matrix<double, 6, 1>;
using Mat3 = Eigen::Matrix3d;
using Mat4 = Eigen::Matrix4d;
using Mat6 = Eigen::Matrix<double, 6, 6>;

// Layered safety profile: loaded 9.85 kg keeps tight J5 +-120 deg & wrist delta <= 45 deg;
// unloaded observe/NBV permits J5 +-150 deg / J4,J6 +-165 deg ONLY when paired with >=20 mm
// real tool0+camera+motor-guard self-collision clearance verification.
enum class SafetyProfile {
  LOADED = 0,
  UNLOADED_OBSERVE = 1,
};

struct AabbObstacle {
  std::string name;
  Vec3 min_xyz = Vec3::Zero();
  Vec3 max_xyz = Vec3::Zero();
};

// Authoritative real CS625 joint limits & anti-flip guards (synced with config/tasks/common.yaml:safety_limits)
struct RealSafetyLimits {
  static constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
  std::array<double, 6> joint_min_rad{
      -110.0 * kDegToRad, -135.0 * kDegToRad, -160.0 * kDegToRad,
      -160.0 * kDegToRad, -120.0 * kDegToRad, -160.0 * kDegToRad};
  std::array<double, 6> joint_max_rad{
       150.0 * kDegToRad,   15.0 * kDegToRad,  -45.0 * kDegToRad,
       160.0 * kDegToRad,  120.0 * kDegToRad,  160.0 * kDegToRad};
  std::array<double, 6> unloaded_observe_min_rad{
      -110.0 * kDegToRad, -135.0 * kDegToRad, -160.0 * kDegToRad,
      -165.0 * kDegToRad, -150.0 * kDegToRad, -165.0 * kDegToRad};
  std::array<double, 6> unloaded_observe_max_rad{
       150.0 * kDegToRad,   15.0 * kDegToRad,  -45.0 * kDegToRad,
       165.0 * kDegToRad,  150.0 * kDegToRad,  165.0 * kDegToRad};
  double min_self_clearance_m = 0.020;     // >= 20 mm hard clearance tool0/camera/motor-guard <-> arm
  double min_table_clearance_m = 0.005;    // >= 5 mm clearance tool0/motor-guard <-> table/static workpiece
  double wrist3_flip_deg = 170.0;
  double flip_travel_deg = 90.0;
  double loaded_wrist_delta_deg = 45.0;
  double default_joint_speed_rad_s = 0.20;
  double hard_max_joint_speed_rad_s = 0.30;
  double default_joint_accel_rad_s2 = 0.35;
  double loaded_max_joint_accel_rad_s2 = 0.20;  // 16.26 kg carried smooth accel ceiling (prevents err=-4)
  double max_hand_guide_linear_m_s = 0.08;
  double max_hand_guide_angular_rad_s = 0.25;

  // Calibrated KWR75D three-tier protection (18 N·m rated / 54 N·m 300% mechanical safe overload;
  // pre_insert static |M| = 10.2–10.4 N·m, healthy perturbed peak = 13.4 N·m / ext 4.6 N·m):
  double soft_delta_moment_nm = 6.5;       // admittance relief line (zero feed + roller-axle compliance)
  double soft_abs_moment_nm = 17.0;        // admittance relief line near 18 N·m linear rating
  double abs_moment_hard_nm = 22.0;        // independent 125 Hz hard cutoff (<41% of 54 N·m safe overload)
  double delta_moment_guard_nm = 10.0;     // independent 125 Hz incremental moment cutoff (contact phases)
  double delta_force_guard_n = 38.0;       // independent 125 Hz incremental force cutoff (contact phases)
  // Real Elite CS625 /joint_states.effort scale is motor current (J4 saturates ~12.7 A), not 100 N·m:
  // Authoritative defaults mirror config/tasks/common.yaml:safety_limits (overridden via ROS params at launch).
  double wrist_effort_abs_limit = 10.5;
  double total_effort_empty_limit = 30.0;
  double total_effort_loaded_limit = 45.0;

  bool check_ft_hard_guard(const Vec6& raw_wrench,
                           const Vec6* baseline_wrench,
                           bool check_incremental,
                           std::string* reason = nullptr) const {
    const double m_abs = raw_wrench.tail<3>().norm();
    if (!std::isfinite(m_abs) || !std::isfinite(raw_wrench.head<3>().norm())) {
      if (reason) *reason = "non-finite FT wrench";
      return false;
    }
    if (m_abs > abs_moment_hard_nm) {
      if (reason) {
        *reason = "KWR75 |M_raw|=" + std::to_string(m_abs) + " > " +
                  std::to_string(abs_moment_hard_nm) + " N·m";
      }
      return false;
    }
    if (check_incremental && baseline_wrench != nullptr) {
      const double df = (raw_wrench.head<3>() - baseline_wrench->head<3>()).norm();
      const double dm = (raw_wrench.tail<3>() - baseline_wrench->tail<3>()).norm();
      if (dm > delta_moment_guard_nm) {
        if (reason) {
          *reason = "KWR75 |dM|=" + std::to_string(dm) + " > " +
                    std::to_string(delta_moment_guard_nm) + " N·m";
        }
        return false;
      }
      if (df > delta_force_guard_n) {
        if (reason) {
          *reason = "KWR75 |dF|=" + std::to_string(df) + " > " +
                    std::to_string(delta_force_guard_n) + " N";
        }
        return false;
      }
    }
    return true;
  }

  bool check_wrist_effort(const std::array<double, 6>& effort,
                          bool carrying_workpiece,
                          std::string* reason = nullptr) const {
    double sum_abs = 0.0;
    for (int i = 0; i < 6; ++i) {
      if (!std::isfinite(effort[i])) return true;
      sum_abs += std::abs(effort[i]);
    }
    for (int i = 3; i < 6; ++i) {
      if (std::abs(effort[i]) > wrist_effort_abs_limit) {
        if (reason) {
          *reason = "wrist_" + std::to_string(i - 2) + " |effort|=" +
                    std::to_string(std::abs(effort[i])) + " > " +
                    std::to_string(wrist_effort_abs_limit);
        }
        return false;
      }
    }
    const double sum_lim = carrying_workpiece ? total_effort_loaded_limit : total_effort_empty_limit;
    if (sum_abs > sum_lim) {
      if (reason) {
        *reason = "sum|effort|=" + std::to_string(sum_abs) + " > " + std::to_string(sum_lim);
      }
      return false;
    }
    return true;
  }

  bool check_joints(const std::array<double, 6>& q, std::string* reason = nullptr,
                    SafetyProfile profile = SafetyProfile::LOADED) const {
    static const char* kNames[6] = {"shoulder_pan", "shoulder_lift", "elbow",
                                    "wrist_1", "wrist_2", "wrist_3"};
    const auto& lo = (profile == SafetyProfile::UNLOADED_OBSERVE) ? unloaded_observe_min_rad : joint_min_rad;
    const auto& hi = (profile == SafetyProfile::UNLOADED_OBSERVE) ? unloaded_observe_max_rad : joint_max_rad;
    for (int i = 0; i < 6; ++i) {
      if (!std::isfinite(q[i]) || q[i] < lo[i] - 1e-4 || q[i] > hi[i] + 1e-4) {
        if (reason) {
          *reason = std::string(kNames[i]) + " out of real safety limits";
        }
        return false;
      }
    }
    const double lift_deg = q[1] / kDegToRad;
    const double elbow_deg = q[2] / kDegToRad;
    const double w3_deg = q[5] / kDegToRad;
    if (std::abs(w3_deg) > wrist3_flip_deg) {
      if (reason) *reason = "wrist_3 flipped branch (>170 deg)";
      return false;
    }
    if (lift_deg > -20.0 && std::abs(elbow_deg) > 100.0) {
      if (reason) *reason = "low-shoulder extended-elbow table-sweep risk";
      return false;
    }
    return true;
  }

  // Nearest-branch transition check matching scripts/plan_pose_ik.py
  bool check_transition(const std::array<double, 6>& q0,
                        const std::array<double, 6>& q1,
                        bool allow_flip = false,
                        std::string* reason = nullptr,
                        SafetyProfile profile = SafetyProfile::LOADED) const {
    if (!check_joints(q1, reason, profile)) return false;
    const double w1_travel = std::abs(q1[3] - q0[3]) / kDegToRad;
    const double w3_travel = std::abs(q1[5] - q0[5]) / kDegToRad;
    if (!allow_flip && std::max(w1_travel, w3_travel) > flip_travel_deg) {
      if (reason) *reason = "wrist_1/wrist_3 branch flip (>90 deg)";
      return false;
    }
    // Same elbow-sign check prevents elbow-up <-> elbow-down branch jump
    if (!allow_flip && (q0[2] * q1[2] < 0.0)) {
      if (reason) *reason = "elbow sign branch jump";
      return false;
    }
    return true;
  }
};

// ---------------------------------------------------------------------------
// Exact CS625 URDF Forward Kinematics & 6x6 Geometric Jacobian (Eigen 3.4)
// Parameters match eli_cs_robot_description/config/cs625/default_kinematics.yaml
// ---------------------------------------------------------------------------
struct Cs625FkResult {
  Mat4 T_flange = Mat4::Identity();
  Mat4 T_ft = Mat4::Identity();
  Mat4 T_tcp = Mat4::Identity();
  Mat4 T_pivot = Mat4::Identity();
  std::array<Mat4, 6> link_frames{};
  std::array<Vec3, 6> joint_origins{};
  std::array<Vec3, 6> joint_axes{};
};

inline Mat4 _rigid_xyz_rx(double x, double y, double z, double roll_rad) {
  Mat4 T = Mat4::Identity();
  if (std::abs(roll_rad) > 1e-12) {
    T.block<3, 3>(0, 0) = Eigen::AngleAxisd(roll_rad, Vec3::UnitX()).toRotationMatrix();
  }
  T(0, 3) = x;
  T(1, 3) = y;
  T(2, 3) = z;
  return T;
}

inline Mat4 _rot_z(double angle_rad) {
  Mat4 T = Mat4::Identity();
  T.block<3, 3>(0, 0) = Eigen::AngleAxisd(angle_rad, Vec3::UnitZ()).toRotationMatrix();
  return T;
}

inline Cs625FkResult cs625_fk(const std::array<double, 6>& q) {
  static constexpr double kRx[6] = {0.0, 1.5707999, 0.0, 0.0, 1.5707999, -1.5707999};
  static constexpr double kTx[6] = {0.0, 0.0, -0.7505170, -0.6230980, 0.0, 0.0};
  static constexpr double kTy[6] = {0.0, 0.0, 0.0, 0.0, -0.1279060, 0.1274780};
  static constexpr double kTz[6] = {0.2310070, 0.0, 0.0, 0.1711440, 0.0, 0.0};

  Cs625FkResult res;
  Mat4 T = Mat4::Identity();
  for (int i = 0; i < 6; ++i) {
    T = T * _rigid_xyz_rx(kTx[i], kTy[i], kTz[i], kRx[i]);
    res.joint_origins[i] = T.block<3, 1>(0, 3);
    res.joint_axes[i] = T.block<3, 1>(0, 2);
    T = T * _rot_z(q[i]);
    res.link_frames[i] = T;
  }
  res.T_flange = T;

  Mat4 T_fl_ft = Mat4::Identity();
  T_fl_ft(2, 3) = 0.045;
  res.T_ft = T * T_fl_ft;

  Mat4 T_fl_tcp = Mat4::Identity();
  T_fl_tcp(0, 3) = -0.0305;
  T_fl_tcp(2, 3) = 0.0995;
  res.T_tcp = T * T_fl_tcp;

  Mat4 T_fl_piv = Mat4::Identity();
  T_fl_piv(0, 3) = -0.0460;
  T_fl_piv(2, 3) = 0.3755;
  res.T_pivot = T * T_fl_piv;
  return res;
}

// Fast (<3 us/pose) Eigen FK tool0/camera/motor-guard/finger self-collision & environment envelope check.
// Uses exact tool0_20261205_collision.stl bounds (X[-50,+127.1], Y[-119,+86], Z[-7,+184.5] mm in tool0 frame)
// plus stepped finger tips (Y=+-120 mm, Z=+127.5 mm) against upperarm/forearm/wrist_1 capsules and AABB boxes.
inline double _point_to_segment_dist(const Vec3& p, const Vec3& a, const Vec3& b) {
  const Vec3 ab = b - a;
  const double denom = ab.squaredNorm();
  if (denom <= 1e-12) return (p - a).norm();
  const double t = std::clamp((p - a).dot(ab) / denom, 0.0, 1.0);
  return (p - (a + t * ab)).norm();
}

inline double _point_to_aabb_signed_dist(const Vec3& p, const AabbObstacle& box) {
  Vec3 d_out = Vec3::Zero();
  bool inside = true;
  double max_neg = -1e9;
  for (int i = 0; i < 3; ++i) {
    if (p[i] < box.min_xyz[i]) {
      d_out[i] = box.min_xyz[i] - p[i];
      inside = false;
    } else if (p[i] > box.max_xyz[i]) {
      d_out[i] = p[i] - box.max_xyz[i];
      inside = false;
    } else {
      double margin = std::min(p[i] - box.min_xyz[i], box.max_xyz[i] - p[i]);
      max_neg = std::max(max_neg, -margin);
    }
  }
  return inside ? max_neg : d_out.norm();
}

inline double cs625_tool_self_clearance_m(const std::array<double, 6>& q, std::string* worst_pair = nullptr) {
  const Cs625FkResult fk = cs625_fk(q);
  const Mat3 R_t = fk.T_ft.block<3, 3>(0, 0);
  const Vec3 p_t = fk.T_ft.block<3, 1>(0, 3);

  // 20 key boundary points of tool0_20261205_collision.stl + fingers (in tool0 = ft_sensor frame, meters):
  //   - PS800-E1 wrist camera & bracket (+X up to +127.1 mm, -Y out to -119.0 mm)
  //   - Main gripper housing (+X=+95 mm, +-Y=86 mm, Z=0..85 mm)
  //   - Motor protection guard (-50..+20 mm X, +-86 mm Y, Z down to +184.5 mm = flange + 229.5 mm)
  //   - Stepped gripper fingers (Y +-120 mm, Z up to +127.5 mm)
  static const std::array<std::pair<const char*, Vec3>, 20> kToolPts = {{
      {"cam_front_negY_top", Vec3(0.1271, -0.1190, 0.005)},
      {"cam_front_negY_bot", Vec3(0.1271, -0.1190, 0.090)},
      {"cam_front_posY_top", Vec3(0.1271,  0.0600, 0.005)},
      {"cam_front_posY_bot", Vec3(0.1271,  0.0600, 0.090)},
      {"cam_mid_negY",       Vec3(0.0650, -0.1190, 0.045)},
      {"housing_fl_top",     Vec3(0.0950,  0.0860, 0.005)},
      {"housing_fl_bot",     Vec3(0.0950,  0.0860, 0.085)},
      {"housing_fr_top",     Vec3(0.0950, -0.0860, 0.005)},
      {"housing_fr_bot",     Vec3(0.0950, -0.0860, 0.085)},
      {"housing_rear_posY",  Vec3(-0.0495, 0.0860, 0.045)},
      {"housing_rear_negY",  Vec3(-0.0495,-0.0860, 0.045)},
      {"motor_guard_fl",     Vec3(0.0200,  0.0860, 0.1845)},
      {"motor_guard_fr",     Vec3(0.0200, -0.0860, 0.1845)},
      {"motor_guard_rl",     Vec3(-0.0500, 0.0860, 0.1845)},
      {"motor_guard_rr",     Vec3(-0.0500,-0.0860, 0.1845)},
      {"motor_guard_mid",    Vec3(-0.0150, 0.0000, 0.1845)},
      {"finger_L_tip",       Vec3(-0.0320, 0.1200, 0.1050)},
      {"finger_R_tip",       Vec3(-0.0320,-0.1200, 0.1050)},
      {"finger_L_bot",       Vec3(-0.0490, 0.0960, 0.1275)},
      {"finger_R_bot",       Vec3(-0.0490,-0.0960, 0.1275)},
  }};

  // Exact physical link tube capsules verified 1:1 against CS625 STL meshes in MuJoCo:
  //   - upperarm_link (link_frames[1]): X in [0.0, -0.7505], Z = +0.2233 m, R = 0.085 m
  //   - forearm_link  (link_frames[2]): X in [+0.02, -0.6231], Z = +0.0502 m, R = 0.068 m
  //                                     + wrist_1 elbow housing end-stub X = -0.6231, Z in [0.05, 0.14], R = 0.058 m
  //   - wrist_1_link  (link_frames[3]): sphere at origin, R = 0.058 m
  //   - wrist_2_link  (link_frames[4]): sphere at origin, R = 0.052 m
  const auto xform = [](const Mat4& M, const Vec3& v) -> Vec3 {
    return M.block<3, 3>(0, 0) * v + M.block<3, 1>(0, 3);
  };
  const Vec3 up_a = xform(fk.link_frames[1], Vec3(0.0, 0.0, 0.2233));
  const Vec3 up_b = xform(fk.link_frames[1], Vec3(-0.7505, 0.0, 0.2233));
  const Vec3 fa_a = xform(fk.link_frames[2], Vec3(0.02, 0.0, 0.0502));
  const Vec3 fa_b = xform(fk.link_frames[2], Vec3(-0.6231, 0.0, 0.0502));
  const Vec3 fa_stub = xform(fk.link_frames[2], Vec3(-0.6231, 0.0, 0.1450));
  const Vec3 p_w1 = fk.link_frames[3].block<3, 1>(0, 3);
  const Vec3 p_w2 = fk.link_frames[4].block<3, 1>(0, 3);
  constexpr double kUpperRadius = 0.085;
  constexpr double kForearmRadius = 0.068;
  constexpr double kWrist1Radius = 0.058;
  constexpr double kWrist2Radius = 0.052;
  constexpr double kBaseRadius = 0.105;

  double min_clr = 10.0;
  for (const auto& kv : kToolPts) {
    const Vec3 pw = p_t + R_t * kv.second;
    const double d_up = _point_to_segment_dist(pw, up_a, up_b) - kUpperRadius;
    const double d_fa = std::min(
        _point_to_segment_dist(pw, fa_a, fa_b) - kForearmRadius,
        _point_to_segment_dist(pw, fa_b, fa_stub) - kWrist1Radius);
    const double d_w1 = (pw - p_w1).norm() - kWrist1Radius;
    const double d_w2 = (pw - p_w2).norm() - kWrist2Radius;
    const double d_bs = _point_to_segment_dist(pw, Vec3(0.0, 0.0, 0.0), Vec3(0.0, 0.0, 0.23)) - kBaseRadius;
    const double d_min = std::min({d_up, d_fa, d_w1, d_w2, d_bs});
    if (d_min < min_clr) {
      min_clr = d_min;
      if (worst_pair) {
        const char* lnk = (d_min == d_fa) ? "forearm_link"
                        : (d_min == d_w1) ? "wrist_1_link"
                        : (d_min == d_w2) ? "wrist_2_link"
                        : (d_min == d_up) ? "upperarm_link"
                                          : "base_link";
        *worst_pair = std::string(kv.first) + "<->" + lnk;
      }
    }
  }
  return min_clr;
}

inline bool cs625_check_tool_envelope(
    const std::array<double, 6>& q,
    double min_self_clearance_m,
    const std::vector<AabbObstacle>& obstacles,
    double min_obs_clearance_m,
    std::string* reason = nullptr,
    bool carrying = false) {
  std::string pair;
  const double self_clr = cs625_tool_self_clearance_m(q, &pair);
  if (self_clr < min_self_clearance_m) {
    if (reason) {
      *reason = "SELF_COLLISION_ENVELOPE:" + pair +
                " clr=" + std::to_string(self_clr * 1000.0) + "mm < " +
                std::to_string(min_self_clearance_m * 1000.0) + "mm";
    }
    return false;
  }

  // Built-in rear silver counterweight on robot_base_table (synced with common.yaml:counterweight_aabb_m, ~8 cm height)
  static const AabbObstacle kCounterweightAabb{
      "counterweight", Vec3(-0.08, 0.14, 0.00), Vec3(0.34, 0.41, 0.085)};

  const Cs625FkResult fk = cs625_fk(q);
  const Mat3 R_t = fk.T_ft.block<3, 3>(0, 0);
  const Vec3 p_t = fk.T_ft.block<3, 1>(0, 3);
  const Mat3 R_tcp = fk.T_tcp.block<3, 3>(0, 0);
  const Vec3 p_tcp = fk.T_tcp.block<3, 1>(0, 3);

  // Empty tool/camera/motor-guard/finger boundary points in tool0 (ft_sensor) frame (flange + 229.5 mm)
  static const std::array<Vec3, 10> kEnvPts = {{
      Vec3(0.1271, -0.1190, 0.045), Vec3(0.1271, 0.0600, 0.045),
      Vec3(0.0200,  0.0860, 0.1845), Vec3(0.0200,-0.0860, 0.1845),
      Vec3(-0.0500, 0.0860, 0.1845), Vec3(-0.0500,-0.0860, 0.1845),
      Vec3(-0.0150, 0.0000, 0.1845), Vec3(-0.0320, 0.1200, 0.1050),
      Vec3(-0.0320,-0.1200, 0.1050), Vec3(-0.0305, 0.0000, 0.0545),
  }};

  // Exact carried 454.6x131x465 mm workpiece boundary points in TCP (my_end_effector_link) frame
  // derived from STL + config/tasks/common.yaml:grasp_in_workpiece_frame (z=-0.096751 m real-verified depth):
  //   X_tcp in [-0.0970, +0.0350], Y_tcp in [-0.2280, +0.2280], Z_tcp in [-0.1440, +0.3225] m
  static const std::array<Vec3, 12> kCarriedWpPtsTcp = {{
      Vec3( 0.0350, -0.2280, -0.1440), Vec3( 0.0350,  0.2280, -0.1440),
      Vec3(-0.0970, -0.2280, -0.1440), Vec3(-0.0970,  0.2280, -0.1440),
      Vec3( 0.0350, -0.2280,  0.3225), Vec3( 0.0350,  0.2280,  0.3225),
      Vec3(-0.0970, -0.2280,  0.3225), Vec3(-0.0970,  0.2280,  0.3225),
      Vec3(-0.0310,  0.0000,  0.3225), Vec3(-0.0310, -0.2280,  0.1500),
      Vec3(-0.0310,  0.2280,  0.1500), Vec3( 0.0350,  0.0000,  0.1500),
  }};

  // Always check tool + motor-guard against built-in counterweight
  for (const auto& pt : kEnvPts) {
    const Vec3 pw = p_t + R_t * pt;
    const double d = _point_to_aabb_signed_dist(pw, kCounterweightAabb);
    if (d < min_obs_clearance_m) {
      if (reason) {
        *reason = "TOOL_ENVELOPE_SWEEP:counterweight clr=" + std::to_string(d * 1000.0) + "mm";
      }
      return false;
    }
  }

  for (const auto& box : obstacles) {
    for (const auto& pt : kEnvPts) {
      const Vec3 pw = p_t + R_t * pt;
      const double d = _point_to_aabb_signed_dist(pw, box);
      if (d < min_obs_clearance_m) {
        if (reason) {
          *reason = "TOOL_ENVELOPE_SWEEP:" + box.name +
                    " clr=" + std::to_string(d * 1000.0) + "mm";
        }
        return false;
      }
    }
  }

  if (carrying) {
    for (const auto& pt_tcp : kCarriedWpPtsTcp) {
      const Vec3 pw = p_tcp + R_tcp * pt_tcp;
      if (pw.z() < -0.140) {
        if (reason) {
          *reason = "CARRIED_WORKPIECE_BELOW_TABLE:z=" + std::to_string(pw.z() * 1000.0) + "mm";
        }
        return false;
      }
      const double d_cw = _point_to_aabb_signed_dist(pw, kCounterweightAabb);
      if (d_cw < min_obs_clearance_m) {
        if (reason) {
          *reason = "CARRIED_WORKPIECE_SWEEP:counterweight clr=" + std::to_string(d_cw * 1000.0) + "mm";
        }
        return false;
      }
      for (const auto& box : obstacles) {
        const double d = _point_to_aabb_signed_dist(pw, box);
        if (d < min_obs_clearance_m) {
          if (reason) {
            *reason = "CARRIED_WORKPIECE_SWEEP:" + box.name +
                      " clr=" + std::to_string(d * 1000.0) + "mm";
          }
          return false;
        }
      }
    }
  }
  return true;
}

inline Mat6 cs625_jacobian_tcp(const Cs625FkResult& fk) {
  Mat6 J = Mat6::Zero();
  const Vec3 p_tcp = fk.T_tcp.block<3, 1>(0, 3);
  for (int i = 0; i < 6; ++i) {
    const Vec3 z = fk.joint_axes[i];
    const Vec3 r = p_tcp - fk.joint_origins[i];
    J.block<3, 1>(0, i) = z.cross(r);
    J.block<3, 1>(3, i) = z;
  }
  return J;
}

inline std::array<double, 6> cs625_dls_ik_step(
    const std::array<double, 6>& q_cur,
    const Vec3& target_tcp_pos,
    const Mat3& target_tcp_rot,
    double max_dq_rad = 0.015,
    double damping = 0.04) {
  const Cs625FkResult fk = cs625_fk(q_cur);
  const Vec3 pos_err = target_tcp_pos - fk.T_tcp.block<3, 1>(0, 3);
  const Mat3 R_err = target_tcp_rot * fk.T_tcp.block<3, 3>(0, 0).transpose();
  Eigen::AngleAxisd aa(R_err);
  Vec3 rot_err = Vec3::Zero();
  if (std::isfinite(aa.angle()) && std::abs(aa.angle()) > 1e-9) {
    rot_err = aa.axis() * aa.angle();
  }
  Vec6 err;
  err.head<3>() = pos_err;
  err.tail<3>() = rot_err;

  const Mat6 J = cs625_jacobian_tcp(fk);
  const Mat6 JJt = J * J.transpose() + (damping * damping) * Mat6::Identity();
  Vec6 dq = J.transpose() * JJt.ldlt().solve(err);

  const double peak = dq.cwiseAbs().maxCoeff();
  if (peak > max_dq_rad && peak > 1e-12) {
    dq *= (max_dq_rad / peak);
  }
  std::array<double, 6> q_next = q_cur;
  for (int i = 0; i < 6; ++i) {
    q_next[i] = q_cur[i] + dq[i];
  }
  return q_next;
}

// C2 minimum-jerk (quintic) trajectory re-timer obeying strict joint speed cap (continuous single segment)
struct RetimedPoint {
  double time_s = 0.0;
  std::array<double, 6> q{};
  std::array<double, 6> qd{};
  std::array<double, 6> qdd{};
};

inline std::vector<RetimedPoint> quintic_retime(
    const std::array<double, 6>& q0,
    const std::array<double, 6>& q1,
    double max_joint_speed_rad_s,
    double dt = 0.008) {
  double max_dq = 0.0;
  for (int i = 0; i < 6; ++i) {
    max_dq = std::max(max_dq, std::abs(q1[i] - q0[i]));
  }
  const double v = std::max(max_joint_speed_rad_s, 1e-4);
  const double dur = std::max(0.10, 1.875 * max_dq / v);
  const int steps = std::max(2, static_cast<int>(std::ceil(dur / dt)));
  std::vector<RetimedPoint> out;
  out.reserve(static_cast<size_t>(steps));
  for (int k = 0; k < steps; ++k) {
    const double u = static_cast<double>(k) / static_cast<double>(steps - 1);
    const double s = 10.0 * u * u * u - 15.0 * u * u * u * u + 6.0 * u * u * u * u * u;
    const double ds_du = 30.0 * u * u - 60.0 * u * u * u + 30.0 * u * u * u * u;
    const double d2s_du2 = 60.0 * u - 180.0 * u * u + 120.0 * u * u * u;
    RetimedPoint pt;
    pt.time_s = u * dur;
    for (int i = 0; i < 6; ++i) {
      const double dq = q1[i] - q0[i];
      pt.q[i] = q0[i] + s * dq;
      pt.qd[i] = (ds_du / dur) * dq;
      pt.qdd[i] = (d2s_du2 / (dur * dur)) * dq;
    }
    out.push_back(pt);
  }
  return out;
}

// Stitch K consecutive MoveIt trajectory segments with per-junction blend radii
// (0.0 rad enforces exact zero-deviation Cartesian straight lines near workpiece/table;
//  >0.0 rad applies bounded quadratic Bezier corner blending in high free space).
inline std::vector<std::array<double, 6>> stitch_and_blend_chains_per_junction(
    const std::vector<std::vector<std::array<double, 6>>>& segments,
    const std::vector<double>& junction_blend_radii,
    int blend_samples = 8) {
  std::vector<std::array<double, 6>> stitched;
  if (segments.empty()) return stitched;

  auto dist_inf = [](const std::array<double, 6>& a, const std::array<double, 6>& b) {
    double m = 0.0;
    for (int i = 0; i < 6; ++i) m = std::max(m, std::abs(a[i] - b[i]));
    return m;
  };
  auto dist_l2 = [](const std::array<double, 6>& a, const std::array<double, 6>& b) {
    double s = 0.0;
    for (int i = 0; i < 6; ++i) s += (a[i] - b[i]) * (a[i] - b[i]);
    return std::sqrt(s);
  };
  auto lerp_q = [](const std::array<double, 6>& a, const std::array<double, 6>& b, double t) {
    std::array<double, 6> r{};
    for (int i = 0; i < 6; ++i) r[i] = a[i] + t * (b[i] - a[i]);
    return r;
  };

  std::vector<std::vector<std::array<double, 6>>> clean;
  std::vector<double> clean_radii;
  for (size_t idx = 0; idx < segments.size(); ++idx) {
    std::vector<std::array<double, 6>> s;
    for (const auto& pt : segments[idx]) {
      if (s.empty() || dist_inf(s.back(), pt) > 1e-6) s.push_back(pt);
    }
    if (!s.empty()) {
      if (!clean.empty()) {
        double r_j = 0.0;
        if (idx - 1 < junction_blend_radii.size()) {
          r_j = std::max(0.0, junction_blend_radii[idx - 1]);
        } else if (!junction_blend_radii.empty()) {
          r_j = std::max(0.0, junction_blend_radii.back());
        }
        clean_radii.push_back(r_j);
      }
      clean.push_back(std::move(s));
    }
  }
  if (clean.empty()) return stitched;
  if (clean.size() == 1) return clean[0];

  auto trim_tail = [&](const std::vector<std::array<double, 6>>& seg, double d,
                       std::vector<std::array<double, 6>>& out_prefix,
                       std::array<double, 6>& p_enter) {
    double rem = d;
    size_t idx = seg.size() - 1;
    while (idx > 0) {
      double len = dist_l2(seg[idx - 1], seg[idx]);
      if (len >= rem && len > 1e-9) {
        double frac = rem / len;
        p_enter = lerp_q(seg[idx], seg[idx - 1], frac);
        out_prefix.assign(seg.begin(), seg.begin() + static_cast<std::ptrdiff_t>(idx));
        return;
      }
      rem -= len;
      --idx;
    }
    p_enter = seg.front();
    out_prefix.clear();
  };

  auto trim_head = [&](const std::vector<std::array<double, 6>>& seg, double d,
                       std::vector<std::array<double, 6>>& out_suffix,
                       std::array<double, 6>& p_exit) {
    double rem = d;
    size_t idx = 0;
    while (idx + 1 < seg.size()) {
      double len = dist_l2(seg[idx], seg[idx + 1]);
      if (len >= rem && len > 1e-9) {
        double frac = rem / len;
        p_exit = lerp_q(seg[idx], seg[idx + 1], frac);
        out_suffix.assign(seg.begin() + static_cast<std::ptrdiff_t>(idx + 1), seg.end());
        return;
      }
      rem -= len;
      ++idx;
    }
    p_exit = seg.back();
    out_suffix.clear();
  };

  auto seg_arc_len = [&](const std::vector<std::array<double, 6>>& seg) {
    double L = 0.0;
    for (size_t i = 1; i < seg.size(); ++i) L += dist_l2(seg[i - 1], seg[i]);
    return L;
  };

  stitched = clean[0];
  for (size_t s_idx = 1; s_idx < clean.size(); ++s_idx) {
    const auto& next = clean[s_idx];
    const double req_r = (s_idx - 1 < clean_radii.size()) ? clean_radii[s_idx - 1] : 0.0;
    if (req_r <= 1e-6 || stitched.size() < 2 || next.size() < 2) {
      for (const auto& pt : next) {
        if (stitched.empty() || dist_inf(stitched.back(), pt) > 1e-6) stitched.push_back(pt);
      }
      continue;
    }
    const double len_prev = seg_arc_len(clean[s_idx - 1]);
    const double len_next = seg_arc_len(next);
    const double r = std::min({req_r, 0.35 * len_prev, 0.35 * len_next});
    if (r <= 1e-4) {
      for (const auto& pt : next) {
        if (dist_inf(stitched.back(), pt) > 1e-6) stitched.push_back(pt);
      }
      continue;
    }
    std::array<double, 6> p_corner = stitched.back();
    std::vector<std::array<double, 6>> prefix, suffix;
    std::array<double, 6> p_enter{}, p_exit{};
    trim_tail(stitched, r, prefix, p_enter);
    trim_head(next, r, suffix, p_exit);

    std::vector<std::array<double, 6>> merged = std::move(prefix);
    const int n_b = std::max(3, blend_samples);
    for (int k = 0; k <= n_b; ++k) {
      const double t = static_cast<double>(k) / static_cast<double>(n_b);
      const double omt = 1.0 - t;
      std::array<double, 6> q_b{};
      for (int j = 0; j < 6; ++j) {
        q_b[j] = omt * omt * p_enter[j] + 2.0 * omt * t * p_corner[j] + t * t * p_exit[j];
      }
      if (merged.empty() || dist_inf(merged.back(), q_b) > 1e-6) merged.push_back(q_b);
    }
    for (const auto& pt : suffix) {
      if (merged.empty() || dist_inf(merged.back(), pt) > 1e-6) merged.push_back(pt);
    }
    stitched = std::move(merged);
  }
  return stitched;
}

inline std::vector<std::array<double, 6>> stitch_and_blend_chains(
    const std::vector<std::vector<std::array<double, 6>>>& segments,
    double blend_radius_rad = 0.06,
    int blend_samples = 8) {
  std::vector<double> radii(segments.size() > 1 ? segments.size() - 1 : 0, blend_radius_rad);
  return stitch_and_blend_chains_per_junction(segments, radii, blend_samples);
}

// Geometry-preserving arc-length C2 S-curve (quintic accel + constant-velocity cruise + quintic decel)
// over arbitrary N-point Joint or Cartesian polyline. Preserves every MoveIt intermediate waypoint
// (zero arc deviation on 3 mm Cartesian lines!) while obeying BOTH max_joint_speed_rad_s and max_joint_accel_rad_s2.
inline std::vector<RetimedPoint> arc_length_smooth_retime(
    const std::vector<std::array<double, 6>>& raw_waypoints,
    double max_joint_speed_rad_s,
    double dt = 0.02,
    double min_duration_s = 0.20,
    double max_joint_accel_rad_s2 = 0.35) {
  std::vector<RetimedPoint> out;
  if (raw_waypoints.empty()) return out;

  std::vector<std::array<double, 6>> pts;
  pts.reserve(raw_waypoints.size());
  for (const auto& p : raw_waypoints) {
    if (pts.empty()) {
      pts.push_back(p);
      continue;
    }
    double dmax = 0.0;
    for (int j = 0; j < 6; ++j) dmax = std::max(dmax, std::abs(p[j] - pts.back()[j]));
    if (dmax > 1e-7) pts.push_back(p);
  }
  if (pts.size() == 1) {
    RetimedPoint p0;
    p0.time_s = 0.0;
    p0.q = pts[0];
    out.push_back(p0);
    return out;
  }
  if (pts.size() == 2) {
    return quintic_retime(pts[0], pts[1], max_joint_speed_rad_s, dt);
  }

  std::vector<double> s_cum(pts.size(), 0.0);
  double max_joint_slope = 0.0;
  for (size_t k = 1; k < pts.size(); ++k) {
    double seg_l2 = 0.0;
    double seg_inf = 0.0;
    for (int j = 0; j < 6; ++j) {
      const double d = pts[k][j] - pts[k - 1][j];
      seg_l2 += d * d;
      seg_inf = std::max(seg_inf, std::abs(d));
    }
    const double ds = std::sqrt(seg_l2);
    s_cum[k] = s_cum[k - 1] + ds;
    if (ds > 1e-9) {
      max_joint_slope = std::max(max_joint_slope, seg_inf / ds);
    }
  }
  const double S = s_cum.back();
  if (S <= 1e-9) {
    RetimedPoint p0;
    p0.time_s = 0.0;
    p0.q = pts[0];
    out.push_back(p0);
    return out;
  }

  const double slope = std::max(max_joint_slope, 1e-6);
  const double s_dot_max = std::max(max_joint_speed_rad_s, 1e-4) / slope;
  const double s_ddot_max = std::max(max_joint_accel_rad_s2, 0.05) / slope;

  // C2 S-curve velocity profile: quintic ramp-up (T_r) + constant-velocity cruise (T_c) + quintic ramp-down (T_r).
  // For quintic velocity ramp v(u)=v_c*(10u^3-15u^4+6u^5), peak accel = 1.875*v_c/T_r, ramp distance = 0.5*v_c*T_r.
  double v_cruise = s_dot_max;
  double t_ramp = 1.875 * v_cruise / s_ddot_max;
  double d_ramp = 0.5 * v_cruise * t_ramp;
  double t_cruise = 0.0;
  bool use_scurve = true;
  if (2.0 * d_ramp <= S) {
    t_cruise = (S - 2.0 * d_ramp) / v_cruise;
  } else {
    v_cruise = std::sqrt(S * s_ddot_max / 1.875);
    t_ramp = 1.875 * v_cruise / s_ddot_max;
    d_ramp = 0.5 * S;
    t_cruise = 0.0;
  }
  double dur = 2.0 * t_ramp + t_cruise;
  if (dur < min_duration_s) {
    dur = min_duration_s;
    use_scurve = false;
  }

  const double step_dt = std::max(dt, 0.004);
  const int steps = std::max(static_cast<int>(pts.size()), static_cast<int>(std::ceil(dur / step_dt)) + 1);
  const int final_steps = std::clamp(steps, 4, 2000);

  auto eval_at_s = [&](double s_val, std::array<double, 6>& q_out, std::array<double, 6>& dq_ds_out) {
    const double sc = std::clamp(s_val, 0.0, S);
    auto it = std::upper_bound(s_cum.begin(), s_cum.end(), sc);
    size_t hi = (it == s_cum.end()) ? (pts.size() - 1) : static_cast<size_t>(std::distance(s_cum.begin(), it));
    if (hi == 0) hi = 1;
    const size_t lo = hi - 1;
    const double seg_ds = std::max(s_cum[hi] - s_cum[lo], 1e-12);
    const double frac = std::clamp((sc - s_cum[lo]) / seg_ds, 0.0, 1.0);
    for (int j = 0; j < 6; ++j) {
      q_out[j] = pts[lo][j] + frac * (pts[hi][j] - pts[lo][j]);
      dq_ds_out[j] = (pts[hi][j] - pts[lo][j]) / seg_ds;
    }
  };

  out.reserve(static_cast<size_t>(final_steps));
  for (int k = 0; k < final_steps; ++k) {
    const double t = (static_cast<double>(k) / static_cast<double>(final_steps - 1)) * dur;
    double s_val = 0.0, s_dot = 0.0, s_ddot = 0.0;
    if (!use_scurve) {
      const double u = t / dur;
      const double s_norm = 10.0 * u * u * u - 15.0 * u * u * u * u + 6.0 * u * u * u * u * u;
      const double ds_du = 30.0 * u * u - 60.0 * u * u * u + 30.0 * u * u * u * u;
      const double d2s_du2 = 60.0 * u - 180.0 * u * u + 120.0 * u * u * u;
      s_val = S * s_norm;
      s_dot = (S * ds_du) / dur;
      s_ddot = (S * d2s_du2) / (dur * dur);
    } else if (t <= t_ramp) {
      const double u = std::clamp(t / std::max(t_ramp, 1e-9), 0.0, 1.0);
      const double u2 = u * u, u3 = u2 * u, u4 = u3 * u, u5 = u4 * u, u6 = u5 * u;
      s_val = v_cruise * t_ramp * (2.5 * u4 - 3.0 * u5 + u6);
      s_dot = v_cruise * (10.0 * u3 - 15.0 * u4 + 6.0 * u5);
      s_ddot = (v_cruise / std::max(t_ramp, 1e-9)) * (30.0 * u2 - 60.0 * u3 + 30.0 * u4);
    } else if (t <= t_ramp + t_cruise) {
      s_val = d_ramp + v_cruise * (t - t_ramp);
      s_dot = v_cruise;
      s_ddot = 0.0;
    } else {
      const double w = std::clamp((dur - t) / std::max(t_ramp, 1e-9), 0.0, 1.0);
      const double w2 = w * w, w3 = w2 * w, w4 = w3 * w, w5 = w4 * w, w6 = w5 * w;
      s_val = S - v_cruise * t_ramp * (2.5 * w4 - 3.0 * w5 + w6);
      s_dot = v_cruise * (10.0 * w3 - 15.0 * w4 + 6.0 * w5);
      s_ddot = -(v_cruise / std::max(t_ramp, 1e-9)) * (30.0 * w2 - 60.0 * w3 + 30.0 * w4);
    }

    RetimedPoint pt;
    pt.time_s = t;
    std::array<double, 6> dq_ds{};
    eval_at_s(s_val, pt.q, dq_ds);
    for (int j = 0; j < 6; ++j) {
      pt.qd[j] = (k == 0 || k == final_steps - 1) ? 0.0 : (dq_ds[j] * s_dot);
      pt.qdd[j] = (k == 0 || k == final_steps - 1) ? 0.0 : (dq_ds[j] * s_ddot);
    }
    out.push_back(pt);
  }
  return out;
}

// Single-shot multi-speed continuous C1/C2 arc-length retimer for graded deceleration
// (e.g. high-altitude 0.28 rad/s -> vertical pre-grasp 0.10 rad/s -> final grasp 0.045 rad/s)
// with ZERO inter-segment stop pauses and strict forward/backward acceleration-limited velocity profile!
inline std::vector<RetimedPoint> arc_length_multi_speed_retime(
    const std::vector<std::vector<std::array<double, 6>>>& segments,
    const std::vector<double>& segment_speed_caps,
    const std::vector<double>& junction_blend_radii,
    double dt = 0.02,
    double max_joint_accel_rad_s2 = 0.45) {
  std::vector<RetimedPoint> out;
  if (segments.empty()) return out;

  // Record cumulative arc length of each raw segment to map speed caps accurately onto stitched path
  auto dist_l2 = [](const std::array<double, 6>& a, const std::array<double, 6>& b) {
    double s = 0.0;
    for (int j = 0; j < 6; ++j) s += (a[j] - b[j]) * (a[j] - b[j]);
    return std::sqrt(s);
  };
  std::vector<double> seg_cum_end;
  double cum_raw = 0.0;
  for (const auto& seg : segments) {
    for (size_t k = 1; k < seg.size(); ++k) cum_raw += dist_l2(seg[k - 1], seg[k]);
    seg_cum_end.push_back(cum_raw);
  }

  auto pts = stitch_and_blend_chains_per_junction(segments, junction_blend_radii, 8);
  if (pts.size() < 2) {
    if (!pts.empty()) {
      RetimedPoint p0;
      p0.q = pts[0];
      out.push_back(p0);
    }
    return out;
  }

  // Build uniform arc-length grid (~0.008 rad resolution) along the stitched polyline
  std::vector<double> s_raw(pts.size(), 0.0);
  for (size_t k = 1; k < pts.size(); ++k) s_raw[k] = s_raw[k - 1] + dist_l2(pts[k - 1], pts[k]);
  const double S = s_raw.back();
  if (S <= 1e-9) {
    RetimedPoint p0;
    p0.q = pts[0];
    out.push_back(p0);
    return out;
  }

  const size_t N = static_cast<size_t>(std::clamp<int>(static_cast<int>(std::ceil(S / 0.008)) + 1, 16, 1500));
  const double ds = S / static_cast<double>(N - 1);
  std::vector<std::array<double, 6>> q_grid(N);
  std::vector<std::array<double, 6>> dq_ds(N);
  std::vector<double> v_cap(N, 0.0);
  std::vector<double> a_cap(N, std::max(max_joint_accel_rad_s2, 0.08));

  const double scale_raw = (cum_raw > 1e-9) ? (cum_raw / S) : 1.0;
  for (size_t i = 0; i < N; ++i) {
    const double sc = static_cast<double>(i) * ds;
    auto it = std::upper_bound(s_raw.begin(), s_raw.end(), sc);
    size_t hi = (it == s_raw.end()) ? (pts.size() - 1) : static_cast<size_t>(std::distance(s_raw.begin(), it));
    if (hi == 0) hi = 1;
    const size_t lo = hi - 1;
    const double seg_ds = std::max(s_raw[hi] - s_raw[lo], 1e-12);
    const double frac = std::clamp((sc - s_raw[lo]) / seg_ds, 0.0, 1.0);
    double slope = 0.0;
    for (int j = 0; j < 6; ++j) {
      q_grid[i][j] = pts[lo][j] + frac * (pts[hi][j] - pts[lo][j]);
      dq_ds[i][j] = (pts[hi][j] - pts[lo][j]) / seg_ds;
      slope = std::max(slope, std::abs(dq_ds[i][j]));
    }
    slope = std::max(slope, 1e-4);

    // Find active segment speed cap at sc
    const double sc_raw = sc * scale_raw;
    size_t seg_idx = 0;
    while (seg_idx + 1 < seg_cum_end.size() && sc_raw > seg_cum_end[seg_idx]) ++seg_idx;
    const double j_cap = (seg_idx < segment_speed_caps.size())
                             ? std::max(segment_speed_caps[seg_idx], 0.01)
                             : (segment_speed_caps.empty() ? 0.20 : std::max(segment_speed_caps.back(), 0.01));
    v_cap[i] = j_cap / slope;
    a_cap[i] = std::max(max_joint_accel_rad_s2, 0.08) / slope;
  }

  // Forward-backward pass enforces continuous deceleration BEFORE entering slower zones (zero pause!)
  std::vector<double> v_prof = v_cap;
  v_prof[0] = 0.0;
  v_prof[N - 1] = 0.0;
  for (size_t i = 1; i + 1 < N; ++i) {
    const double v_next = std::sqrt(v_prof[i - 1] * v_prof[i - 1] + 2.0 * a_cap[i] * ds);
    v_prof[i] = std::min(v_prof[i], v_next);
  }
  for (size_t i = N - 1; i-- > 1;) {
    const double v_prev = std::sqrt(v_prof[i + 1] * v_prof[i + 1] + 2.0 * a_cap[i] * ds);
    v_prof[i] = std::min(v_prof[i], v_prev);
  }

  // Integrate timestamps t(s) and resample cleanly onto dt
  std::vector<double> t_grid(N, 0.0);
  for (size_t i = 1; i < N; ++i) {
    const double v_avg = std::max(0.5 * (v_prof[i - 1] + v_prof[i]), 0.005);
    t_grid[i] = t_grid[i - 1] + ds / v_avg;
  }
  const double total_dur = std::max(t_grid.back(), 0.20);
  const double step_dt = std::max(dt, 0.008);
  const int n_out = std::clamp<int>(static_cast<int>(std::ceil(total_dur / step_dt)) + 1, 4, 2000);
  out.reserve(static_cast<size_t>(n_out));

  for (int k = 0; k < n_out; ++k) {
    const double t = (static_cast<double>(k) / static_cast<double>(n_out - 1)) * total_dur;
    auto it = std::upper_bound(t_grid.begin(), t_grid.end(), t);
    size_t hi = (it == t_grid.end()) ? (N - 1) : static_cast<size_t>(std::distance(t_grid.begin(), it));
    if (hi == 0) hi = 1;
    const size_t lo = hi - 1;
    const double seg_dt = std::max(t_grid[hi] - t_grid[lo], 1e-9);
    const double f = std::clamp((t - t_grid[lo]) / seg_dt, 0.0, 1.0);
    const double s_dot = (k == 0 || k == n_out - 1) ? 0.0 : (v_prof[lo] + f * (v_prof[hi] - v_prof[lo]));
    const double s_ddot = (k == 0 || k == n_out - 1) ? 0.0 : ((v_prof[hi] - v_prof[lo]) / seg_dt);

    RetimedPoint pt;
    pt.time_s = t;
    for (int j = 0; j < 6; ++j) {
      pt.q[j] = q_grid[lo][j] + f * (q_grid[hi][j] - q_grid[lo][j]);
      const double slp = dq_ds[lo][j] + f * (dq_ds[hi][j] - dq_ds[lo][j]);
      pt.qd[j] = slp * s_dot;
      pt.qdd[j] = slp * s_ddot;
    }
    out.push_back(pt);
  }
  return out;
}

// Transport wrench from KWR75 sensor frame to independent workpiece rotation pivot (-46, 0, 375.5) mm
inline Vec6 transport_wrench_to_pivot(
    const Vec6& w_sensor,
    const Vec3& r_sensor_to_pivot = Vec3(-0.0460, 0.0, 0.3305)) {
  Vec6 out = w_sensor;
  out.tail<3>() = w_sensor.tail<3>() - r_sensor_to_pivot.cross(w_sensor.head<3>());
  return out;
}

enum class ContactState {
  FREE = 0,
  ENTRY_GUIDE = 1,
  WEDGE_SLIDE = 2,
  BOTTOM_CONTACT = 3,
  Y_RELIEF = 4,
  STRAIGHTEN = 5,
  SEATED = 6,
  JAM_ABORT = 7,
  RIM_SEARCH = 8,
};

inline const char* contact_state_name(ContactState s) {
  switch (s) {
    case ContactState::FREE: return "FREE";
    case ContactState::ENTRY_GUIDE: return "ENTRY_GUIDE";
    case ContactState::WEDGE_SLIDE: return "WEDGE_SLIDE";
    case ContactState::BOTTOM_CONTACT: return "BOTTOM_CONTACT";
    case ContactState::Y_RELIEF: return "Y_RELIEF";
    case ContactState::STRAIGHTEN: return "STRAIGHTEN";
    case ContactState::SEATED: return "SEATED";
    case ContactState::JAM_ABORT: return "JAM_ABORT";
    case ContactState::RIM_SEARCH: return "RIM_SEARCH";
  }
  return "UNKNOWN";
}

// Map internal ContactState to HMI state convention
inline const char* hmi_force_state_name(ContactState s) {
  switch (s) {
    case ContactState::FREE: return "APPROACH";
    case ContactState::ENTRY_GUIDE: return "ENTRY";
    case ContactState::RIM_SEARCH: return "RIM_SEARCH";
    case ContactState::WEDGE_SLIDE: return "SLIDE";
    case ContactState::BOTTOM_CONTACT: return "BOTTOM";
    case ContactState::Y_RELIEF: return "RELAX";
    case ContactState::STRAIGHTEN: return "STRAIGHTEN";
    case ContactState::SEATED: return "DONE";
    case ContactState::JAM_ABORT: return "ABORT";
  }
  return "APPROACH";
}

struct NominalSplineKnot {
  double depth_mm = 0.0;
  double dx_mm = 0.0;
  double dy_mm = 0.0;
  double tilt_deg = -10.0;
};

// Monotone Fritsch-Carlson cubic Hermite (PCHIP) 1D interpolator matching scipy.interpolate.PchipInterpolator.
class Pchip1D {
 public:
  void build(const std::vector<double>& x, const std::vector<double>& y) {
    x_ = x;
    y_ = y;
    const size_t n = x_.size();
    d_.assign(n, 0.0);
    if (n < 2) return;
    if (n == 2) {
      const double s = (y_[1] - y_[0]) / std::max(x_[1] - x_[0], 1e-12);
      d_[0] = d_[1] = s;
      return;
    }
    std::vector<double> h(n - 1), delta(n - 1);
    for (size_t k = 0; k + 1 < n; ++k) {
      h[k] = x_[k + 1] - x_[k];
      delta[k] = (y_[k + 1] - y_[k]) / std::max(h[k], 1e-12);
    }
    for (size_t k = 1; k + 1 < n; ++k) {
      if (delta[k - 1] * delta[k] <= 0.0) {
        d_[k] = 0.0;
      } else {
        const double w1 = 2.0 * h[k] + h[k - 1];
        const double w2 = h[k] + 2.0 * h[k - 1];
        d_[k] = (w1 + w2) / (w1 / delta[k - 1] + w2 / delta[k]);
      }
    }
    auto end_slope = [](double h0, double h1, double m0, double m1) {
      double d = ((2.0 * h0 + h1) * m0 - h0 * m1) / std::max(h0 + h1, 1e-12);
      if (d * m0 <= 0.0) return 0.0;
      if (m0 * m1 <= 0.0 && std::abs(d) > 3.0 * std::abs(m0)) return 3.0 * m0;
      return d;
    };
    d_[0] = end_slope(h[0], h[1], delta[0], delta[1]);
    d_[n - 1] = end_slope(h[n - 2], h[n - 3], delta[n - 2], delta[n - 3]);
  }

  bool empty() const { return x_.size() < 2; }

  double eval(double xq) const {
    if (x_.empty()) return 0.0;
    if (x_.size() == 1 || xq <= x_.front()) return y_.front();
    if (xq >= x_.back()) return y_.back();
    auto it = std::upper_bound(x_.begin(), x_.end(), xq);
    size_t hi = static_cast<size_t>(std::distance(x_.begin(), it));
    if (hi == 0) hi = 1;
    if (hi >= x_.size()) hi = x_.size() - 1;
    const size_t lo = hi - 1;
    const double h = std::max(x_[hi] - x_[lo], 1e-12);
    const double t = (xq - x_[lo]) / h;
    const double t2 = t * t;
    const double t3 = t2 * t;
    const double h00 = 2.0 * t3 - 3.0 * t2 + 1.0;
    const double h10 = t3 - 2.0 * t2 + t;
    const double h01 = -2.0 * t3 + 3.0 * t2;
    const double h11 = t3 - t2;
    return h00 * y_[lo] + h10 * h * d_[lo] + h01 * y_[hi] + h11 * h * d_[hi];
  }

 private:
  std::vector<double> x_;
  std::vector<double> y_;
  std::vector<double> d_;
};

struct PivotAdmittanceConfig {
  double stroke_m = 0.4446;
  double entry_tilt_deg = -9.5;
  double bottom_play_tilt_deg = -1.5;
  double nominal_feed_m_s = 0.0025;  // 2026-12-28 real-verified 2.5 mm/s deep/contact feed
  double air_lead_depth_m = 0.100;   // free-air lead-in above slot mouth (0..100 mm)
  double air_feed_m_s = 0.012;       // 2026-12-28 12 mm/s gentle mouth lead-in
  double slot_cruise_feed_m_s = 0.016; // 2026-12-28 16 mm/s zero-resistance in-slot cruise
  double contact_slow_force_n = 5.0;
  double contact_slow_moment_nm = 1.5;
  double deep_slow_depth_m = 0.412;
  double max_feed_accel_m_s2 = 0.025;
  double bottom_search_feed_m_s = 0.0055;
  std::vector<NominalSplineKnot> nominal_spline_knots;
  Vec3 M_xyz{8.0, 8.0, 10.0};
  Vec3 B_xyz{4000.0, 3000.0, 1600.0}; // 2026-12-28 4/4 real SEATED lag-stable damping
  Vec3 K_xyz{19.5, 19.5, 0.0};        // K_z = 0 strictly preserved!
  double M_rx = 3.0;
  double B_rx = 450.0;
  double K_rx = 3.0;
  double max_corr_rx_deg = 2.5;
  double M_ry = 0.45;
  double B_ry = 380.0;
  double K_ry = 7.2;
  double M_rz = 2.0;
  double B_rz = 500.0;
  double K_rz = 20.4;
  double max_corr_rz_deg = 1.8;
  double desired_fz_n = 6.0;
  double deadband_f_n = 2.0;
  double deadband_m_nm = 0.85;
  double max_corr_x_m = 0.014;       // +14 mm max +X compliance (absorbs slot pitch bottom shift)
  double max_corr_x_neg_m = 0.018;   // -18 mm max -X away from vertical back wall
  double max_corr_y_m = 0.026;       // +-26 mm passive Y compliance
  double max_corr_ry_deg = 5.0;
  bool rim_search_enabled = true;
  double rim_search_max_depth_m = 0.110;
  double rim_search_fz_trigger_n = 10.0;
  double rim_search_lift_m = 0.004;
  double rim_search_step_m = 0.002;
  double rim_search_max_x_m = 0.010;
  double rim_search_max_y_m = 0.008;
  int rim_search_max_attempts = 4;
  double bottom_level_mx_threshold_nm = 2.0;
  double bottom_level_mx_release_nm = 1.5;
  double bottom_level_max_s = 2.0;
  bool in_slot_y_center_enabled = false;
  double in_slot_y_center_step_m = 0.0005;
  double in_slot_y_center_max_m = 0.0020;
  double in_slot_y_center_min_depth_m = 0.140;
  double in_slot_y_center_fy_trigger_n = 3.5;
  double in_slot_y_center_fz_trigger_n = 8.5;
  double in_slot_y_center_m_trigger_nm = 2.2;
  bool straighten_y_center_enabled = false;
  double straighten_y_center_max_m = 0.0020;
  double straighten_y_center_m_trigger_nm = 2.0;
  double straighten_duration_s = 11.5;
  double bottom_fz_trigger_n = 15.5;
  double bottom_depth_min_m = 0.438;
  double max_search_depth_m = 0.4536;
  double fz_seat_target_n = 8.0;
  double max_corr_z_up_m = 0.008;
  double max_corr_z_down_m = 0.008;
  double abort_force_n = 50.0;
  double abort_torque_nm = 18.0;
  int abort_hold_steps = 8;
  double vision_blend_end_m = 0.080;
  Vec3 tcp_to_pivot_m{-0.0155, 0.0, 0.2760};
};

struct PivotAdmittanceOutput {
  Vec3 target_tcp_pos = Vec3::Zero();
  Mat3 target_tcp_rot = Mat3::Identity();
  ContactState state = ContactState::FREE;
  std::string contact_class = "FREE";
  double depth_m = 0.0;
  double tilt_deg = -10.0;
  Vec3 corr_xyz_m = Vec3::Zero();
  double corr_ry_deg = 0.0;
  bool aborted = false;
  bool done = false;
  std::string reason;
};

class PivotAdmittanceCore {
 public:
  PivotAdmittanceCore(const Vec3& slot_pos,
                      const Mat3& slot_rot,
                      const Vec3& straighten_tcp_pos,
                      const Mat3& straighten_tcp_rot,
                      const PivotAdmittanceConfig& cfg = PivotAdmittanceConfig{})
      : cfg_(cfg),
        slot_pos_(slot_pos),
        slot_rot_(slot_rot),
        str_tcp_pos_(straighten_tcp_pos),
        str_tcp_rot_(straighten_tcp_rot) {
    T_tcp_piv_ = Mat4::Identity();
    T_tcp_piv_.block<3, 1>(0, 3) = cfg_.tcp_to_pivot_m;
    T_piv_tcp_ = Mat4::Identity();
    T_piv_tcp_.block<3, 1>(0, 3) = -cfg_.tcp_to_pivot_m;
    tilt_deg_ = cfg_.entry_tilt_deg;
    smooth_base_feed_ = (cfg_.air_feed_m_s > 0.0) ? cfg_.air_feed_m_s : cfg_.nominal_feed_m_s;
    build_spline_from_config();
  }

  void update_slot_reference(const Vec3& slot_pos, const Mat3& slot_rot,
                             const Vec3& str_tcp_pos, const Mat3& str_tcp_rot) {
    slot_pos_ = slot_pos;
    slot_rot_ = slot_rot;
    str_tcp_pos_ = str_tcp_pos;
    str_tcp_rot_ = str_tcp_rot;
  }

  void eval_nominal_spline(double depth_m, double& dx_m, double& dy_m, double& tilt_deg) const {
    if (spline_dx_.empty()) {
      dx_m = 0.0;
      dy_m = 0.0;
      tilt_deg = cfg_.entry_tilt_deg;
      return;
    }
    const double d_mm = depth_m * 1000.0;
    dx_m = spline_dx_.eval(d_mm) / 1000.0;
    dy_m = spline_dy_.eval(d_mm) / 1000.0;
    tilt_deg = spline_tilt_.eval(d_mm);
  }

  double nominal_tilt_deg(double depth_m) const {
    double dx_m = 0.0, dy_m = 0.0, t_deg = cfg_.entry_tilt_deg;
    eval_nominal_spline(depth_m, dx_m, dy_m, t_deg);
    return t_deg;
  }

  double max_rotational_play_deg(double depth_m) const {
    // Compliant angular play narrows smoothly with depth down to +-1.5 deg at bottom (Manual §23 ②)
    const double u = std::clamp(depth_m / std::max(cfg_.stroke_m, 1e-4), 0.0, 1.0);
    return 3.5 - 2.0 * u;
  }

  PivotAdmittanceOutput step(const Vec6& ext_wrench_sensor,
                             const Mat3& R_world_sensor,
                             double dt,
                             double damping_scale = 1.0) {
    return step_multi6(ext_wrench_sensor, R_world_sensor, dt,
                       damping_scale, damping_scale, damping_scale, damping_scale, damping_scale, 1.0);
  }

  PivotAdmittanceOutput step_multi(const Vec6& ext_wrench_sensor,
                                   const Mat3& R_world_sensor,
                                   double dt,
                                   double alpha_xy,
                                   double alpha_z,
                                   double alpha_ry,
                                   double alpha_rxz,
                                   double beta_feed = 1.0) {
    return step_multi6(ext_wrench_sensor, R_world_sensor, dt,
                       alpha_xy, alpha_z, alpha_ry, alpha_rxz, alpha_rxz, beta_feed);
  }

  PivotAdmittanceOutput step_multi6(const Vec6& ext_wrench_sensor,
                                    const Mat3& R_world_sensor,
                                    double dt,
                                    double alpha_xy,
                                    double alpha_z,
                                    double alpha_ry,
                                    double alpha_rx,
                                    double alpha_rz,
                                    double beta_feed = 1.0,
                                    double feed_throttle = 1.0) {
    return step_multi7(ext_wrench_sensor, R_world_sensor, dt,
                       alpha_xy, alpha_xy, alpha_z, alpha_ry, alpha_rx, alpha_rz, beta_feed, feed_throttle);
  }

  PivotAdmittanceOutput step_multi7(const Vec6& ext_wrench_sensor,
                                    const Mat3& R_world_sensor,
                                    double dt,
                                    double alpha_x,
                                    double alpha_y,
                                    double alpha_z,
                                    double alpha_ry,
                                    double alpha_rx,
                                    double alpha_rz,
                                    double beta_feed = 1.0,
                                    double feed_throttle = 1.0) {
    const Vec6 w_piv = transport_wrench_to_pivot(ext_wrench_sensor);
    const Vec3 f_slot = slot_rot_.transpose() * (R_world_sensor * w_piv.head<3>());
    const Vec3 m_slot = slot_rot_.transpose() * (R_world_sensor * w_piv.tail<3>());

    const double f_mag = f_slot.norm();
    const double m_mag = m_slot.norm();
    if (f_mag > cfg_.abort_force_n || m_mag > cfg_.abort_torque_nm) {
      ++overforce_count_;
    } else {
      overforce_count_ = 0;
    }

    PivotAdmittanceOutput out;
    if (overforce_count_ >= cfg_.abort_hold_steps) {
      state_ = ContactState::JAM_ABORT;
      compose_tcp(depth_m_, tilt_deg_, e_xyz_, e_rz_ / RealSafetyLimits::kDegToRad, e_rx_ / RealSafetyLimits::kDegToRad,
                out.target_tcp_pos, out.target_tcp_rot);
      out.state = state_;
      out.contact_class = "JAM_ABORT";
      out.depth_m = depth_m_;
      out.tilt_deg = tilt_deg_;
      out.corr_xyz_m = e_xyz_;
      out.corr_ry_deg = e_ry_ / RealSafetyLimits::kDegToRad;
      out.aborted = true;
      out.done = true;
      out.reason = "overforce_hold_triggered";
      return out;
    }

    const double a_x = std::clamp(alpha_x, 0.85, 2.50);
    const double a_y = std::clamp(alpha_y, 0.85, 2.50);
    const double a_z = std::clamp(alpha_z, 0.85, 2.50);
    const double a_ry = std::clamp(alpha_ry, 0.85, 2.50);
    const double a_rx = std::clamp(alpha_rx, 0.70, 2.50);
    const double a_rz = std::clamp(alpha_rz, 0.85, 2.50);
    const double b_feed = std::clamp(beta_feed, 0.35, 1.35);
    const double fx = deadband(f_slot.x(), cfg_.deadband_f_n);
    const double fy = deadband(f_slot.y(), cfg_.deadband_f_n);
    const double mx = deadband(m_slot.x(), cfg_.deadband_m_nm);
    const double my = deadband(m_slot.y(), cfg_.deadband_m_nm);
    const double mz = deadband(m_slot.z(), cfg_.deadband_m_nm);
    const double blend = std::clamp(depth_m_ / std::max(cfg_.vision_blend_end_m, 1e-4), 0.75, 1.0);

    if (state_ == ContactState::RIM_SEARCH) {
      v_xyz_.setZero();
      v_rx_ = 0.0;
      v_ry_ = 0.0;
      v_rz_ = 0.0;
      e_rx_ = pre_rim_e_rx_;
    } else if (state_ == ContactState::SEATED) {
      v_xyz_.x() = 0.0;
      v_xyz_.y() = 0.0;
    } else if (state_ == ContactState::BOTTOM_CONTACT) {
      // Hold c_x steady; lock c_y on normal flat contact, but allow slow overdamped (2*B_y, <=3 mm/s, +-2.5 mm)
      // unilateral lug-pinch relief when |Fy|>3.5 N & same-sign |Mx|>1.8 Nm (matches force_control_core.py).
      v_xyz_.x() = 0.0;
      if (!bot_y_anchor_set_) {
        bot_y_anchor_m_ = e_xyz_.y();
        bot_y_anchor_set_ = true;
      }
      const bool unilateral_lug_pinch =
          (std::abs(f_slot.y()) > 3.5) && (std::abs(m_slot.x()) > 1.8) && (f_slot.y() * m_slot.x() > 0.0);
      if (unilateral_lug_pinch) {
        const double by_e = cfg_.B_xyz.y() * a_y;
        const double fn_y_bot = deadband(f_slot.y(), 2.0);
        v_xyz_.y() = std::clamp(
            (v_xyz_.y() + (fn_y_bot / cfg_.M_xyz.y()) * dt) / (1.0 + (2.0 * by_e / cfg_.M_xyz.y()) * dt),
            -0.003, 0.003);
        const double y_lo = std::max(-cfg_.max_corr_y_m, bot_y_anchor_m_ - 0.0025);
        const double y_hi = std::min(cfg_.max_corr_y_m, bot_y_anchor_m_ + 0.0025);
        e_xyz_.y() = std::clamp(e_xyz_.y() + v_xyz_.y() * dt, y_lo, y_hi);
      } else {
        v_xyz_.y() = 0.0;
      }
    } else if (state_ == ContactState::STRAIGHTEN) {
      if (!str_y_anchor_set_) {
        str_y_anchor_m_ = e_xyz_.y();
        str_y_anchor_set_ = true;
      }
      const double fn_x = deadband(f_slot.x(), 4.0);
      const double bx_e = cfg_.B_xyz.x() * a_x;
      const double by_e = cfg_.B_xyz.y() * a_y;
      v_xyz_.x() = std::clamp((v_xyz_.x() + (fn_x / cfg_.M_xyz.x()) * dt) / (1.0 + (3.5 * bx_e / cfg_.M_xyz.x()) * dt), -0.006, 0.006);
      e_xyz_.x() = std::clamp(e_xyz_.x() + v_xyz_.x() * dt, -cfg_.max_corr_x_neg_m, cfg_.max_corr_x_m);
      if (cfg_.straighten_y_center_enabled) {
        const double fn_y = deadband(f_slot.y(), 2.5);
        v_xyz_.y() = std::clamp((v_xyz_.y() + (fn_y / cfg_.M_xyz.y()) * dt) / (1.0 + (2.0 * by_e / cfg_.M_xyz.y()) * dt), -0.004, 0.004);
        const double y_lo = std::max(-cfg_.max_corr_y_m, str_y_anchor_m_ - cfg_.straighten_y_center_max_m);
        const double y_hi = std::min(cfg_.max_corr_y_m, str_y_anchor_m_ + cfg_.straighten_y_center_max_m);
        e_xyz_.y() = std::clamp(e_xyz_.y() + v_xyz_.y() * dt, y_lo, y_hi);
      } else {
        v_xyz_.y() = 0.0;
      }
    } else {
      const double fn_x = blend * fx - cfg_.K_xyz.x() * e_xyz_.x();
      double fn_y = blend * fy - cfg_.K_xyz.y() * e_xyz_.y();
      if (cfg_.rim_search_enabled && depth_m_ >= 0.360 && depth_m_ < cfg_.bottom_depth_min_m &&
          f_slot.z() > 9.0 && std::abs(m_slot.x()) > 1.8 && std::abs(f_slot.y()) < 12.0) {
        fn_y += -std::copysign(std::min(0.45 * f_slot.z(), 10.0), m_slot.x());
      }
      const double bx_e = cfg_.B_xyz.x() * a_x;
      const double by_e = cfg_.B_xyz.y() * a_y;
      v_xyz_.x() = (v_xyz_.x() + (fn_x / cfg_.M_xyz.x()) * dt) / (1.0 + (bx_e / cfg_.M_xyz.x()) * dt);
      v_xyz_.y() = (v_xyz_.y() + (fn_y / cfg_.M_xyz.y()) * dt) / (1.0 + (by_e / cfg_.M_xyz.y()) * dt);
      v_xyz_.x() = std::clamp(v_xyz_.x(), -0.05, 0.05);
      v_xyz_.y() = std::clamp(v_xyz_.y(), -0.05, 0.05);
      e_xyz_.x() = std::clamp(e_xyz_.x() + v_xyz_.x() * dt, -cfg_.max_corr_x_neg_m, cfg_.max_corr_x_m);
      e_xyz_.y() = std::clamp(e_xyz_.y() + v_xyz_.y() * dt, -cfg_.max_corr_y_m, cfg_.max_corr_y_m);
    }

    if (state_ != ContactState::RIM_SEARCH) {
      // Match force_control_core.py: freeze roll ONLY during top-rim entry impacts (< rim_search_max_depth_m),
      // never locking roll inside the deep slot channel up to 438 mm!
      const bool top_rim_tip_guard =
          (cfg_.rim_search_enabled && depth_m_ < cfg_.rim_search_max_depth_m && f_slot.z() > 6.5);
      if (top_rim_tip_guard) {
        v_rx_ = 0.0;
      } else if (state_ == ContactState::STRAIGHTEN || state_ == ContactState::SEATED) {
        // Freeze roll (rx) during normal STRAIGHTEN/SEATED (|Mx| <= 4.0 N·m); heavy-damped relief if > 4.0 N·m
        const double mx_relief = deadband(m_slot.x(), 4.0);
        if (std::abs(mx_relief) > 1e-6) {
          const double brx_e = cfg_.B_rx * a_rx * 2.0;
          const double mn_rx = blend * mx_relief - cfg_.K_rx * e_rx_;
          v_rx_ = std::clamp((v_rx_ + (mn_rx / cfg_.M_rx) * dt) / (1.0 + (brx_e / cfg_.M_rx) * dt), -0.025, 0.025);
          const double max_rx_rad = cfg_.max_corr_rx_deg * RealSafetyLimits::kDegToRad;
          e_rx_ = std::clamp(e_rx_ + v_rx_ * dt, -max_rx_rad, max_rx_rad);
        } else {
          v_rx_ = 0.0;
        }
      } else {
        const double mx_eff = (depth_m_ < 0.15) ? deadband(m_slot.x(), 0.8) : mx;
        const double mn_rx = blend * mx_eff - cfg_.K_rx * e_rx_;
        const double brx_e = cfg_.B_rx * a_rx;
        v_rx_ = std::clamp((v_rx_ + (mn_rx / cfg_.M_rx) * dt) / (1.0 + (brx_e / cfg_.M_rx) * dt), -0.045, 0.045);
        const double max_rx_rad = cfg_.max_corr_rx_deg * RealSafetyLimits::kDegToRad;
        e_rx_ = std::clamp(e_rx_ + v_rx_ * dt, -max_rx_rad, max_rx_rad);
      }

      const double mn_ry = blend * my - cfg_.K_ry * e_ry_;
      const double bry_e = cfg_.B_ry * a_ry;
      v_ry_ = std::clamp((v_ry_ + (mn_ry / cfg_.M_ry) * dt) / (1.0 + (bry_e / cfg_.M_ry) * dt), -0.35, 0.35);
      const double max_ry_rad = std::min(cfg_.max_corr_ry_deg, max_rotational_play_deg(depth_m_)) * RealSafetyLimits::kDegToRad;
      e_ry_ = std::clamp(e_ry_ + v_ry_ * dt, -max_ry_rad, max_ry_rad);

      if (state_ == ContactState::STRAIGHTEN || state_ == ContactState::SEATED) {
        v_rz_ = 0.0;
      } else {
        const double mn_rz = blend * mz - cfg_.K_rz * e_rz_;
        const double brz_e = cfg_.B_rz * a_rz;
        v_rz_ = std::clamp((v_rz_ + (mn_rz / cfg_.M_rz) * dt) / (1.0 + (brz_e / cfg_.M_rz) * dt), -0.25, 0.25);
        const double max_rz_rad = cfg_.max_corr_rz_deg * RealSafetyLimits::kDegToRad;
        e_rz_ = std::clamp(e_rz_ + v_rz_ * dt, -max_rz_rad, max_rz_rad);
      }
    }

    // K_z = 0 axial force-regulated relief (mirrors force_control_core.py: zero normal bottom lift, <=0.15mm cap,
    // and bidirectional emergency Z relief during STRAIGHTEN/SEATED when |Fz| > 26 N)
    auto step_axial_relief = [&]() {
      const double fz_now = f_slot.z();
      const double bz_e = cfg_.B_xyz.z() * a_z;
      if (state_ == ContactState::STRAIGHTEN || state_ == ContactState::SEATED) {
        if (fz_now > 26.0) {
          const double fz_crush = fz_now - 26.0;
          const double vz_next = (v_xyz_.z() + (fz_crush / cfg_.M_xyz.z()) * dt) / (1.0 + (bz_e / cfg_.M_xyz.z()) * dt);
          v_xyz_.z() = std::clamp(vz_next, 0.0, 0.002);
          // Never step-clamp an already-lifted e_xyz_.z() downward when fz_now drops across 36 N!
          const double soft_cap = std::max(e_xyz_.z(), std::min(cfg_.max_corr_z_up_m, 0.00020));
          const double z_up_cap = (fz_now > 36.0) ? cfg_.max_corr_z_up_m : soft_cap;
          e_xyz_.z() = std::clamp(e_xyz_.z() + v_xyz_.z() * dt, -cfg_.max_corr_z_down_m, z_up_cap);
        } else if (fz_now < -26.0) {
          const double fz_pull = fz_now + 26.0;
          const double vz_next = (v_xyz_.z() + (fz_pull / cfg_.M_xyz.z()) * dt) / (1.0 + (bz_e / cfg_.M_xyz.z()) * dt);
          v_xyz_.z() = std::clamp(vz_next, -0.004, 0.0);
          e_xyz_.z() = std::clamp(e_xyz_.z() + v_xyz_.z() * dt, -cfg_.max_corr_z_down_m, cfg_.max_corr_z_up_m);
        } else {
          v_xyz_.z() = 0.0;
        }
        return;
      }
      if (fz_now > 28.0) {
        const double fz_err = fz_now - 28.0;
        const double vz_next = (v_xyz_.z() + (fz_err / cfg_.M_xyz.z()) * dt) / (1.0 + (bz_e / cfg_.M_xyz.z()) * dt);
        v_xyz_.z() = std::clamp(vz_next, 0.0, 0.0020);
      } else if (fz_now < cfg_.fz_seat_target_n - 2.5 && e_xyz_.z() > 0.0) {
        const double fz_err = fz_now - cfg_.fz_seat_target_n;
        const double vz_next = (v_xyz_.z() + (fz_err / cfg_.M_xyz.z()) * dt) / (1.0 + (bz_e / cfg_.M_xyz.z()) * dt);
        v_xyz_.z() = std::clamp(vz_next, -0.003, 0.0);
      } else {
        v_xyz_.z() = 0.0;
      }
      const double z_bot_cap = std::min(cfg_.max_corr_z_up_m, 0.00040);
      e_xyz_.z() = std::clamp(e_xyz_.z() + v_xyz_.z() * dt, -cfg_.max_corr_z_down_m, z_bot_cap);
    };

    const double fz_up = f_slot.z();
    if (state_ == ContactState::RIM_SEARCH) {
      if (rim_substate_ == 1) {  // LIFT
        depth_m_ = std::max(rim_lift_target_depth_, depth_m_ - 0.015 * dt);
        if (depth_m_ <= rim_lift_target_depth_ + 1e-5) {
          rim_lift_settle_s_ += dt;
          if (fz_up < 3.5 || rim_lift_settle_s_ >= 0.08) rim_substate_ = 2;
        }
      } else if (rim_substate_ == 2) {  // SHIFT
        const double step_d = 0.012 * dt;
        const double dx_m = std::clamp(rim_shift_rem_x_, -step_d, step_d);
        const double dy_m = std::clamp(rim_shift_rem_y_, -step_d, step_d);
        e_xyz_.x() = std::clamp(e_xyz_.x() + dx_m, -cfg_.max_corr_x_neg_m, cfg_.max_corr_x_m);
        e_xyz_.y() = std::clamp(e_xyz_.y() + dy_m, -cfg_.max_corr_y_m, cfg_.max_corr_y_m);
        rim_cum_x_ += dx_m;
        rim_cum_y_ += dy_m;
        rim_shift_rem_x_ -= dx_m;
        rim_shift_rem_y_ -= dy_m;
        if (std::abs(rim_shift_rem_x_) < 1e-6 && std::abs(rim_shift_rem_y_) < 1e-6) {
          state_ = ContactState::ENTRY_GUIDE;
          rim_substate_ = 0;
          rim_hit_hold_ = 0;
          rim_slow_until_depth_ = depth_m_ + 0.014;
        }
      }
    } else if (state_ == ContactState::FREE || state_ == ContactState::ENTRY_GUIDE || state_ == ContactState::WEDGE_SLIDE) {
      if (depth_m_ < cfg_.rim_search_max_depth_m && fz_up < 4.5) pre_rim_e_rx_ = e_rx_;

      bool rim_triggered = false;
      if (cfg_.rim_search_enabled && depth_m_ < cfg_.rim_search_max_depth_m && fz_up > cfg_.rim_search_fz_trigger_n) {
        if (++rim_hit_hold_ >= 2) {
          rim_hit_hold_ = 0;
          if (rim_search_attempts_ >= cfg_.rim_search_max_attempts) {
            state_ = ContactState::JAM_ABORT;
            compose_tcp(depth_m_, tilt_deg_, e_xyz_, e_rz_ / RealSafetyLimits::kDegToRad, pre_rim_e_rx_ / RealSafetyLimits::kDegToRad,
                        out.target_tcp_pos, out.target_tcp_rot);
            out.state = state_;
            out.contact_class = "JAM_ABORT";
            out.depth_m = depth_m_;
            out.tilt_deg = tilt_deg_;
            out.corr_xyz_m = e_xyz_;
            out.corr_ry_deg = e_ry_ / RealSafetyLimits::kDegToRad;
            out.aborted = true;
            out.done = true;
            out.reason = "rim_search_exhausted";
            return out;
          }
          e_rx_ = pre_rim_e_rx_;
          v_rx_ = 0.0;
          v_xyz_.setZero();
          ++rim_search_attempts_;
          double dy_step = 0.0;
          if (std::abs(m_slot.x()) >= 0.8) {
            dy_step = -std::copysign(cfg_.rim_search_step_m, m_slot.x());
          } else if (std::abs(f_slot.y()) >= 1.5) {
            dy_step = std::copysign(cfg_.rim_search_step_m, f_slot.y());
          }
          double dx_step = (std::abs(f_slot.x()) >= 2.5) ? std::copysign(cfg_.rim_search_step_m, f_slot.x()) : 0.0;
          if (dx_step == 0.0 && dy_step == 0.0) {
            const int idx = (rim_search_attempts_ - 1) % 4;
            if (idx == 0) dy_step = cfg_.rim_search_step_m;
            else if (idx == 1) dy_step = -cfg_.rim_search_step_m;
            else if (idx == 2) dx_step = -cfg_.rim_search_step_m;
            else dx_step = cfg_.rim_search_step_m;
          }
          const double tgt_x = std::clamp(rim_cum_x_ + dx_step, -cfg_.rim_search_max_x_m, cfg_.rim_search_max_x_m);
          const double tgt_y = std::clamp(rim_cum_y_ + dy_step, -cfg_.rim_search_max_y_m, cfg_.rim_search_max_y_m);
          rim_shift_rem_x_ = tgt_x - rim_cum_x_;
          rim_shift_rem_y_ = tgt_y - rim_cum_y_;
          rim_lift_target_depth_ = std::max(0.0, depth_m_ - cfg_.rim_search_lift_m);
          rim_lift_settle_s_ = 0.0;
          rim_substate_ = 1;
          state_ = ContactState::RIM_SEARCH;
          rim_triggered = true;
        }
      } else {
        rim_hit_hold_ = 0;
      }

      if (!rim_triggered) {
        if (depth_m_ < 0.050 && f_mag < 3.0) {
          state_ = ContactState::FREE;
        } else if (depth_m_ < 0.120) {
          state_ = ContactState::ENTRY_GUIDE;
        } else {
          state_ = ContactState::WEDGE_SLIDE;
        }

        const bool tactile_floor_hit = (depth_m_ >= cfg_.bottom_depth_min_m && fz_up >= cfg_.bottom_fz_trigger_n);
        const bool tactile_pocket_hit = (depth_m_ >= (cfg_.bottom_depth_min_m + 0.004) && fz_up >= 10.5 && std::abs(f_slot.x()) >= 5.0);
        const bool tactile_hit = tactile_floor_hit || tactile_pocket_hit;
        if (tactile_hit || depth_m_ >= cfg_.max_search_depth_m - 0.0005) {
          if (fz_up > cfg_.fz_seat_target_n + 4.0) step_axial_relief();
          if (++bottom_hold_ >= 3 || depth_m_ >= cfg_.max_search_depth_m - 0.0005) {
            state_ = ContactState::BOTTOM_CONTACT;
            bottom_hold_ = 0;
            bottom_level_elapsed_s_ = 0.0;
            was_unlevel_bottom_ = false;
            flat_settle_steps_ = 0;
          }
        } else {
          bottom_hold_ = 0;
          const double f_res = std::max(0.0, fz_up - cfg_.desired_fz_n);
          const double ext_m_mag = ext_wrench_sensor.tail<3>().norm();
          const double f_blend = std::clamp(1.0 - std::max(0.0, f_mag - 2.0) / 3.0, 0.0, 1.0);
          const double m_blend = std::clamp(1.0 - std::max(0.0, ext_m_mag - 0.5) / 1.0, 0.0, 1.0);
          const double free_blend = f_blend * m_blend;
          const double b_feed_nom = (depth_m_ >= cfg_.deep_slow_depth_m) ? std::min(b_feed, 1.0) : b_feed;
          const double nom_f = cfg_.nominal_feed_m_s * b_feed_nom;
          double target_base_feed = nom_f;
          if (cfg_.air_feed_m_s > 0.0 && depth_m_ < cfg_.air_lead_depth_m) {
            const double hi_air = cfg_.air_feed_m_s * std::min(b_feed, 1.0);
            target_base_feed = nom_f + free_blend * std::max(0.0, hi_air - nom_f);
          } else if (cfg_.slot_cruise_feed_m_s > 0.0 && depth_m_ < cfg_.deep_slow_depth_m) {
            const double hi_cr = cfg_.slot_cruise_feed_m_s * std::min(b_feed, 1.15);
            target_base_feed = nom_f + free_blend * std::max(0.0, hi_cr - nom_f);
          }
          double base_feed = target_base_feed;
          if (cfg_.air_feed_m_s > 0.0 || cfg_.slot_cruise_feed_m_s > 0.0) {
            if (target_base_feed < smooth_base_feed_) {
              const double max_dec = std::max(0.06, 3.0 * cfg_.max_feed_accel_m_s2) * dt;
              smooth_base_feed_ = std::max(target_base_feed, smooth_base_feed_ - max_dec);
            } else {
              const double max_inc = std::max(0.01, cfg_.max_feed_accel_m_s2) * dt;
              smooth_base_feed_ = std::min(target_base_feed, smooth_base_feed_ + max_inc);
            }
            base_feed = smooth_base_feed_;
          }
          if (depth_m_ < rim_slow_until_depth_) base_feed = std::min(base_feed, 0.004);
          if (depth_m_ >= cfg_.bottom_depth_min_m - 0.012) {
            base_feed = std::min(base_feed, cfg_.bottom_search_feed_m_s * std::min(b_feed, 1.0));
          } else if (depth_m_ >= cfg_.bottom_depth_min_m - 0.028) {
            base_feed = std::min(base_feed, std::max(0.010, 2.0 * cfg_.bottom_search_feed_m_s) * std::min(b_feed, 1.0));
          }
          const double denom = std::max(12.0, 22.0 / std::max(a_z, 0.5));
          double feed = std::clamp(feed_throttle, 0.0, 1.0) * base_feed * std::max(0.05, 1.0 - f_res / denom);
          if (fz_up > 20.0 && depth_m_ < cfg_.bottom_depth_min_m) feed = -0.003;

          // Mechanism 1 (2026-12-25): In-slot Y-eccentricity 1-2 mm micro-centering
          inslot_y_cooldown_s_ = std::max(0.0, inslot_y_cooldown_s_ - dt);
          if (cfg_.in_slot_y_center_enabled &&
              depth_m_ >= cfg_.in_slot_y_center_min_depth_m &&
              depth_m_ < std::min(0.360, cfg_.bottom_depth_min_m)) {
            const double drag_metric = std::max(0.0, fz_up) + 2.5 * std::abs(m_slot.y()) + 2.0 * std::abs(m_slot.z());
            if (std::abs(inslot_y_shift_rem_m_) > 1e-6) {
              if (std::abs(f_slot.y()) > 14.0 || std::abs(m_slot.x()) > 3.5) {
                inslot_y_shift_rem_m_ = 0.0;
                inslot_y_probe_active_ = false;
              } else {
                const double sy = std::clamp(inslot_y_shift_rem_m_, -0.006 * dt, 0.006 * dt);
                e_xyz_.y() = std::clamp(e_xyz_.y() + sy, -cfg_.max_corr_y_m, cfg_.max_corr_y_m);
                inslot_y_cum_m_ += sy;
                inslot_y_shift_rem_m_ -= sy;
                feed = (fz_up > 14.0) ? -0.0020 : 0.0;
                if (std::abs(inslot_y_shift_rem_m_) <= 1e-6 && inslot_y_probe_active_) {
                  inslot_y_probe_wait_ = 4;
                }
              }
            } else if (inslot_y_probe_active_ && inslot_y_probe_wait_ > 0) {
              --inslot_y_probe_wait_;
              feed = 0.0;
              if (inslot_y_probe_wait_ == 0) {
                inslot_y_probe_active_ = false;
                if (drag_metric > 0.85 * inslot_y_probe_base_metric_) {
                  const double rev = -2.0 * inslot_y_probe_dir_ * cfg_.in_slot_y_center_step_m;
                  const double tgt = std::clamp(inslot_y_cum_m_ + rev, -cfg_.in_slot_y_center_max_m, cfg_.in_slot_y_center_max_m);
                  inslot_y_shift_rem_m_ = tgt - inslot_y_cum_m_;
                  ++inslot_y_steps_count_;
                }
                inslot_y_cooldown_s_ = 0.25;
              }
            } else {
              const bool drag_high = (fz_up >= cfg_.in_slot_y_center_fz_trigger_n) ||
                                     (std::abs(m_slot.y()) >= cfg_.in_slot_y_center_m_trigger_nm) ||
                                     (std::abs(m_slot.z()) >= cfg_.in_slot_y_center_m_trigger_nm);
              const bool lat_asym = (std::abs(f_slot.y()) >= cfg_.in_slot_y_center_fy_trigger_n) ||
                                    (std::abs(m_slot.x()) >= 1.8) ||
                                    (std::abs(m_slot.z()) >= 1.6);
              const bool not_roll_or_hard_fy = (std::abs(f_slot.y()) <= 9.0) && (std::abs(m_slot.x()) <= 2.2);
              if (not_roll_or_hard_fy &&
                  inslot_y_cooldown_s_ <= 1e-6 &&
                  std::abs(inslot_y_cum_m_) < cfg_.in_slot_y_center_max_m - 1e-5 &&
                  ((drag_high && lat_asym) || (fz_up >= 12.0 && std::abs(m_slot.y()) >= 1.5))) {
                if (++inslot_y_hold_ >= 3) {
                  inslot_y_hold_ = 0;
                  double dy_cmd = 0.0;
                  if (std::abs(f_slot.y()) >= 2.5) {
                    dy_cmd = std::copysign(cfg_.in_slot_y_center_step_m, f_slot.y());
                    inslot_y_probe_active_ = false;
                  } else if (std::abs(m_slot.z()) >= 0.6) {
                    dy_cmd = -std::copysign(cfg_.in_slot_y_center_step_m, m_slot.z());
                    inslot_y_probe_active_ = false;
                  } else if (std::abs(m_slot.x()) >= 1.2) {
                    dy_cmd = -std::copysign(cfg_.in_slot_y_center_step_m, m_slot.x());
                    inslot_y_probe_active_ = false;
                  } else {
                    inslot_y_probe_dir_ = (inslot_y_steps_count_ % 2 == 0) ? 1.0 : -1.0;
                    dy_cmd = inslot_y_probe_dir_ * cfg_.in_slot_y_center_step_m;
                    inslot_y_probe_active_ = true;
                    inslot_y_probe_base_metric_ = drag_metric;
                  }
                  const double tgt = std::clamp(inslot_y_cum_m_ + dy_cmd, -cfg_.in_slot_y_center_max_m, cfg_.in_slot_y_center_max_m);
                  if (std::abs(tgt - inslot_y_cum_m_) > 1e-5) {
                    inslot_y_shift_rem_m_ = tgt - inslot_y_cum_m_;
                    ++inslot_y_steps_count_;
                    inslot_y_cooldown_s_ = 0.22;
                    feed = 0.0;
                  }
                }
              } else {
                inslot_y_hold_ = 0;
              }
            }
          }
          depth_m_ = std::clamp(depth_m_ + feed * dt, 0.0, cfg_.max_search_depth_m);
        }
        const double max_allowed_tilt = (depth_m_ < cfg_.bottom_depth_min_m) ? -6.5 : 1.5;
        const double nom_tilt = nominal_tilt_deg(depth_m_);
        const double min_allowed_tilt = std::max(-14.5, std::min(cfg_.entry_tilt_deg, nom_tilt) - 2.5);
        tilt_deg_ = std::clamp(
            nom_tilt + e_ry_ / RealSafetyLimits::kDegToRad,
            min_allowed_tilt, max_allowed_tilt);
      }
    } else if (state_ == ContactState::BOTTOM_CONTACT) {
      step_axial_relief();
      const double mx_abs = std::abs(m_slot.x());
      if (mx_abs > cfg_.bottom_level_mx_threshold_nm && bottom_level_elapsed_s_ < cfg_.bottom_level_max_s) {
        was_unlevel_bottom_ = true;
        bottom_level_elapsed_s_ += dt;
      } else if (was_unlevel_bottom_ && mx_abs <= cfg_.bottom_level_mx_release_nm && depth_m_ < cfg_.stroke_m - 0.004) {
        was_unlevel_bottom_ = false;
        bottom_hold_ = 0;
        state_ = ContactState::WEDGE_SLIDE;
      } else {
        state_ = ContactState::STRAIGHTEN;
        tilt_at_straighten_start_ = tilt_deg_;
        straighten_progress_ = 0.0;
        flat_settle_steps_ = 0;
      }
    } else if (state_ == ContactState::STRAIGHTEN) {
      step_axial_relief();
      if (!str_y_anchor_set_) {
        str_y_anchor_m_ = e_xyz_.y();
        str_y_anchor_set_ = true;
      }
      str_y_cooldown_s_ = std::max(0.0, str_y_cooldown_s_ - dt);
      bool pause_rot_for_y = false;
      if (cfg_.straighten_y_center_enabled && straighten_progress_ < 0.98) {
        const double y_lo = std::max(-cfg_.max_corr_y_m, str_y_anchor_m_ - cfg_.straighten_y_center_max_m);
        const double y_hi = std::min(cfg_.max_corr_y_m, str_y_anchor_m_ + cfg_.straighten_y_center_max_m);
        const double bind_metric = std::abs(m_slot.y()) + 0.6 * std::abs(m_slot.x()) + 0.6 * std::abs(m_slot.z()) + 0.15 * std::abs(f_slot.y());
        if (std::abs(str_y_shift_rem_m_) > 1e-6) {
          const double sy = std::clamp(str_y_shift_rem_m_, -0.005 * dt, 0.005 * dt);
          e_xyz_.y() = std::clamp(e_xyz_.y() + sy, y_lo, y_hi);
          str_y_shift_rem_m_ -= sy;
          pause_rot_for_y = true;
          if (std::abs(str_y_shift_rem_m_) <= 1e-6 && str_y_probe_active_) {
            str_y_probe_wait_ = 4;
          }
        } else if (str_y_probe_active_ && str_y_probe_wait_ > 0) {
          --str_y_probe_wait_;
          pause_rot_for_y = true;
          if (str_y_probe_wait_ == 0) {
            str_y_probe_active_ = false;
            if (bind_metric > 0.80 * str_y_probe_base_metric_) {
              const double rev = -2.0 * str_y_probe_dir_ * cfg_.in_slot_y_center_step_m;
              const double tgt_y = std::clamp(e_xyz_.y() + rev, y_lo, y_hi);
              str_y_shift_rem_m_ = tgt_y - e_xyz_.y();
              ++str_y_steps_count_;
            }
            str_y_cooldown_s_ = 0.25;
          }
        } else {
          const bool not_back_flush = std::abs(f_slot.x()) < 14.0;
          const bool str_bind = not_back_flush && (
              std::abs(m_slot.y()) >= cfg_.straighten_y_center_m_trigger_nm ||
              std::abs(m_slot.x()) >= 2.5 ||
              std::abs(m_slot.z()) >= 2.0 ||
              std::abs(f_slot.y()) >= 4.0);
          const double y_used = std::abs(e_xyz_.y() - str_y_anchor_m_);
          if (str_bind && str_y_cooldown_s_ <= 1e-6 && y_used < cfg_.straighten_y_center_max_m - 1e-5) {
            double dy_cmd = 0.0;
            if (std::abs(f_slot.y()) >= 2.5) {
              dy_cmd = std::copysign(cfg_.in_slot_y_center_step_m, f_slot.y());
              str_y_probe_active_ = false;
            } else if (std::abs(m_slot.z()) >= 0.6) {
              dy_cmd = -std::copysign(cfg_.in_slot_y_center_step_m, m_slot.z());
              str_y_probe_active_ = false;
            } else if (std::abs(m_slot.x()) >= 1.2) {
              dy_cmd = -std::copysign(cfg_.in_slot_y_center_step_m, m_slot.x());
              str_y_probe_active_ = false;
            } else {
              str_y_probe_dir_ = (str_y_steps_count_ % 2 == 0) ? 1.0 : -1.0;
              dy_cmd = str_y_probe_dir_ * cfg_.in_slot_y_center_step_m;
              str_y_probe_active_ = true;
              str_y_probe_base_metric_ = bind_metric;
            }
            const double tgt_y = std::clamp(e_xyz_.y() + dy_cmd, y_lo, y_hi);
            if (std::abs(tgt_y - e_xyz_.y()) > 1e-5) {
              str_y_shift_rem_m_ = tgt_y - e_xyz_.y();
              ++str_y_steps_count_;
              str_y_cooldown_s_ = 0.25;
              pause_rot_for_y = true;
            }
          }
        }
      }

      const bool back_wall_flush =
          (straighten_progress_ >= 0.78 &&
           ((std::abs(tilt_deg_) <= 1.2 &&
             (std::abs(f_slot.x()) >= 16.0 || (std::abs(f_slot.x()) >= 10.0 && std::abs(m_slot.y()) >= 4.5))) ||
            (std::abs(tilt_deg_) <= 2.0 && std::abs(f_slot.x()) >= 22.0)));
      back_flush_steps_ = back_wall_flush ? (back_flush_steps_ + 1) : 0;

      if (straighten_progress_ < 1.0 && back_flush_steps_ < 4) {
        double rate = pause_rot_for_y ? 0.0 : (1.0 / std::max(1.0, cfg_.straighten_duration_s)) * std::clamp(b_feed, 0.65, 1.25);
        if (!pause_rot_for_y && (std::abs(my) > 4.0 || std::abs(m_slot.x()) > 4.5 || std::abs(f_slot.x()) > 12.0 || std::abs(f_slot.y()) > 12.0 || fz_up > 22.0)) {
          rate *= 0.35;
        }
        straighten_progress_ = std::min(1.0, straighten_progress_ + rate * dt);
        const double s = straighten_progress_;
        const double eased = s * s * (3.0 - 2.0 * s);
        tilt_deg_ = (1.0 - eased) * tilt_at_straighten_start_;
      } else {
        if (back_flush_steps_ < 4) tilt_deg_ = 0.0;
        ++flat_settle_steps_;
        if (fz_up < 5.0 && flat_settle_steps_ < 25 && back_flush_steps_ < 4) {
          e_xyz_.z() = std::clamp(e_xyz_.z() - 0.005 * dt, -cfg_.max_corr_z_down_m, cfg_.max_corr_z_up_m);
        }
        if (fz_up >= 5.0 || flat_settle_steps_ >= 25 || back_flush_steps_ >= 4) {
          v_xyz_.setZero();
          v_ry_ = 0.0;
          state_ = ContactState::SEATED;
          out.done = true;
        }
      }
    } else if (state_ == ContactState::SEATED) {
      out.done = true;
    }

    compose_tcp(depth_m_, tilt_deg_, e_xyz_, e_rz_ / RealSafetyLimits::kDegToRad, e_rx_ / RealSafetyLimits::kDegToRad,
                out.target_tcp_pos, out.target_tcp_rot);
    out.state = state_;
    const double f_lat = std::hypot(f_slot.x(), f_slot.y());
    if (state_ == ContactState::BOTTOM_CONTACT || state_ == ContactState::Y_RELIEF ||
        state_ == ContactState::STRAIGHTEN || state_ == ContactState::SEATED ||
        (depth_m_ >= cfg_.bottom_depth_min_m && f_slot.z() >= 10.0)) {
      out.contact_class = "BOTTOM_CONTACT";
    } else if (f_lat >= 2.2 || std::abs(m_slot.y()) >= 0.35 || f_slot.z() >= 4.5) {
      out.contact_class = "WALL_CONTACT";
    } else {
      out.contact_class = "FREE";
    }
    out.depth_m = depth_m_;
    out.tilt_deg = tilt_deg_;
    out.corr_xyz_m = e_xyz_;
    out.corr_ry_deg = e_ry_ / RealSafetyLimits::kDegToRad;
    return out;
  }

  double smooth_base_feed_m_s() const { return smooth_base_feed_; }
  double depth_m() const { return depth_m_; }
  double e_rx_rad() const { return e_rx_; }
  double e_rz_rad() const { return e_rz_; }

  std::array<double, 22> build_obs_22(const Vec6& ext_wrench_sensor,
                                      const Mat3& R_world_sensor,
                                      double last_damping_scale = 1.0,
                                      double vision_conf = 0.9) const {
    const Vec6 w_piv = transport_wrench_to_pivot(ext_wrench_sensor);
    const Vec3 f_slot = slot_rot_.transpose() * (R_world_sensor * w_piv.head<3>());
    const Vec3 m_slot = slot_rot_.transpose() * (R_world_sensor * w_piv.tail<3>());
    return {
        f_slot.x() / 40.0, f_slot.y() / 40.0, f_slot.z() / 40.0,
        m_slot.x() / 15.0, m_slot.y() / 15.0, m_slot.z() / 15.0,
        depth_m_ / std::max(cfg_.stroke_m, 1e-4),
        tilt_deg_ * RealSafetyLimits::kDegToRad,
        last_damping_scale,
        vision_conf,
        e_xyz_.x() * 100.0, e_xyz_.y() * 100.0, e_xyz_.z() * 100.0,
        e_ry_,
        v_xyz_.x() * 10.0, v_xyz_.y() * 10.0, v_xyz_.z() * 10.0,
        v_ry_,
        e_rx_, e_rz_, v_rx_, v_rz_,
    };
  }

 private:
  static double deadband(double v, double db) {
    if (std::abs(v) <= db) return 0.0;
    return std::copysign(std::abs(v) - db, v);
  }

  void build_spline_from_config() {
    if (cfg_.nominal_spline_knots.size() < 2) return;
    auto knots = cfg_.nominal_spline_knots;
    std::sort(knots.begin(), knots.end(),
              [](const NominalSplineKnot& a, const NominalSplineKnot& b) { return a.depth_mm < b.depth_mm; });
    std::vector<double> d, dx, dy, tl;
    d.reserve(knots.size());
    dx.reserve(knots.size());
    dy.reserve(knots.size());
    tl.reserve(knots.size());
    for (const auto& k : knots) {
      if (!d.empty() && k.depth_mm <= d.back()) return;
      d.push_back(k.depth_mm);
      dx.push_back(k.dx_mm);
      dy.push_back(k.dy_mm);
      tl.push_back(k.tilt_deg);
    }
    spline_dx_.build(d, dx);
    spline_dy_.build(d, dy);
    spline_tilt_.build(d, tl);
    tilt_deg_ = spline_tilt_.eval(d.front());
  }

  void compose_tcp(double depth_m, double tilt_deg, const Vec3& corr_slot,
                   double yaw_deg, double roll_deg, Vec3& pos_out, Mat3& rot_out) const {
    Mat4 T_base = Mat4::Identity();
    T_base.block<3, 3>(0, 0) = str_tcp_rot_;
    const double rem_z = cfg_.stroke_m - depth_m;
    const double rem_x = -std::max(0.0, rem_z) * std::tan(std::abs(cfg_.entry_tilt_deg) * RealSafetyLimits::kDegToRad);
    double nom_dx = 0.0, nom_dy = 0.0, nom_tilt_unused = 0.0;
    eval_nominal_spline(depth_m, nom_dx, nom_dy, nom_tilt_unused);
    Vec3 shift(rem_x + nom_dx + corr_slot.x(), nom_dy + corr_slot.y(), rem_z + corr_slot.z());
    T_base.block<3, 1>(0, 3) = str_tcp_pos_ + slot_rot_ * shift;

    Mat4 R_tilt = Mat4::Identity();
    const double rad_x = roll_deg * RealSafetyLimits::kDegToRad;
    const double rad_y = tilt_deg * RealSafetyLimits::kDegToRad;
    const double rad_z = yaw_deg * RealSafetyLimits::kDegToRad;
    const Mat3 R_slot_rot =
        Eigen::AngleAxisd(rad_z, Vec3::UnitZ()).toRotationMatrix() *
        Eigen::AngleAxisd(rad_x, Vec3::UnitX()).toRotationMatrix() *
        Eigen::AngleAxisd(rad_y, Vec3::UnitY()).toRotationMatrix();
    const Mat3 R_tcp_slot = str_tcp_rot_.transpose() * slot_rot_;
    R_tilt.block<3, 3>(0, 0) = R_tcp_slot * R_slot_rot * R_tcp_slot.transpose();
    const Mat4 T_cmd = T_base * T_tcp_piv_ * R_tilt * T_piv_tcp_;
    pos_out = T_cmd.block<3, 1>(0, 3);
    rot_out = T_cmd.block<3, 3>(0, 0);
  }

  void compose_tcp(double depth_m, double tilt_deg, const Vec3& corr_slot,
                   Vec3& pos_out, Mat3& rot_out) const {
    compose_tcp(depth_m, tilt_deg, corr_slot, 0.0, 0.0, pos_out, rot_out);
  }

  PivotAdmittanceConfig cfg_;
  Vec3 slot_pos_;
  Mat3 slot_rot_;
  Vec3 str_tcp_pos_;
  Mat3 str_tcp_rot_;
  Mat4 T_tcp_piv_;
  Mat4 T_piv_tcp_;
  Pchip1D spline_dx_;
  Pchip1D spline_dy_;
  Pchip1D spline_tilt_;
  double smooth_base_feed_ = 0.005;

  ContactState state_ = ContactState::FREE;
  double depth_m_ = 0.0;
  double tilt_deg_ = -10.0;
  Vec3 e_xyz_ = Vec3::Zero();
  Vec3 v_xyz_ = Vec3::Zero();
  double e_rx_ = 0.0;
  double v_rx_ = 0.0;
  double e_ry_ = 0.0;
  double v_ry_ = 0.0;
  double e_rz_ = 0.0;
  double v_rz_ = 0.0;
  int overforce_count_ = 0;
  int bottom_hold_ = 0;
  double bottom_level_elapsed_s_ = 0.0;
  bool was_unlevel_bottom_ = false;
  int flat_settle_steps_ = 0;
  int back_flush_steps_ = 0;
  double straighten_progress_ = 0.0;
  double tilt_at_straighten_start_ = -10.0;
  double inslot_y_cum_m_ = 0.0;
  int inslot_y_hold_ = 0;
  double inslot_y_cooldown_s_ = 0.0;
  double inslot_y_shift_rem_m_ = 0.0;
  int inslot_y_steps_count_ = 0;
  bool inslot_y_probe_active_ = false;
  double inslot_y_probe_dir_ = 1.0;
  double inslot_y_probe_base_metric_ = 0.0;
  int inslot_y_probe_wait_ = 0;
  double str_y_anchor_m_ = 0.0;
  bool str_y_anchor_set_ = false;
  double bot_y_anchor_m_ = 0.0;
  bool bot_y_anchor_set_ = false;
  double str_y_shift_rem_m_ = 0.0;
  double str_y_cooldown_s_ = 0.0;
  int str_y_steps_count_ = 0;
  bool str_y_probe_active_ = false;
  double str_y_probe_dir_ = 1.0;
  double str_y_probe_base_metric_ = 0.0;
  int str_y_probe_wait_ = 0;
  int rim_hit_hold_ = 0;
  int rim_search_attempts_ = 0;
  int rim_substate_ = 0;
  double rim_lift_target_depth_ = 0.0;
  double rim_lift_settle_s_ = 0.0;
  double rim_shift_rem_x_ = 0.0;
  double rim_shift_rem_y_ = 0.0;
  double rim_cum_x_ = 0.0;
  double rim_cum_y_ = 0.0;
  double rim_slow_until_depth_ = 0.0;
  double pre_rim_e_rx_ = 0.0;
};

// ---------------------------------------------------------------------------
// Passive 423-param MLP Variable-Damping Policy v6 (18 -> 16 tanh -> 7 tanh)
// Decouples alpha_x and alpha_y! Auto-lifts legacy 406-param v4/v5.1 JSONs.
// Bit-identical to sim_mujoco/rl_variable_damping.py:PassiveMLPAdmittancePolicy
// Enforces Kronander & Billard (2016) passivity + 220 ms lag stability floor:
// alpha in [0.85, 2.50] (so B_y_min = 0.85 * 3000 = 2550 N·s/m), |da/dt| <= 4.0/s
// ---------------------------------------------------------------------------
class PassiveMlpPolicy {
 public:
  static constexpr int kInDim = 18;
  static constexpr int kHidDim = 16;
  static constexpr int kOutDim = 7;
  static constexpr int kLegacyV4ParamDim = kHidDim * kInDim + kHidDim + 6 * kHidDim + 6;  // 406
  static constexpr int kParamDim = kHidDim * kInDim + kHidDim + kOutDim * kHidDim + kOutDim;  // 423
  static constexpr double kAlphaMin = 0.85;
  static constexpr double kAlphaRxMin = 0.70;
  static constexpr double kAlphaMax = 2.50;
  static constexpr double kBetaMin = 0.35;
  static constexpr double kBetaMax = 1.35;
  static constexpr double kMaxRatePerS = 4.0;

  PassiveMlpPolicy() {
    weights_.fill(0.0);
    reset();
  }

  void reset() {
    last_alpha_.fill(1.0);
    last_beta_ = 1.0;
  }

  bool set_weights(const std::vector<double>& w) {
    if (static_cast<int>(w.size()) == kParamDim) {
      for (int i = 0; i < kParamDim; ++i) weights_[static_cast<size_t>(i)] = w[static_cast<size_t>(i)];
      loaded_ = true;
      reset();
      return true;
    }
    if (static_cast<int>(w.size()) == kLegacyV4ParamDim) {
      // Auto-lift 406-param v4/v5.1 weights by duplicating shared alpha_xy row into alpha_x and alpha_y
      const int n1 = kHidDim * kInDim;
      const int n2 = n1 + kHidDim;
      const int n3_old = n2 + 6 * kHidDim;
      const int n3_new = n2 + kOutDim * kHidDim;
      for (int i = 0; i < n2; ++i) weights_[static_cast<size_t>(i)] = w[static_cast<size_t>(i)];
      // W2[0] -> alpha_x (row 0) & alpha_y (row 1); W2[1..5] -> rows 2..6
      for (int j = 0; j < kHidDim; ++j) {
        weights_[static_cast<size_t>(n2 + 0 * kHidDim + j)] = w[static_cast<size_t>(n2 + 0 * kHidDim + j)];
        weights_[static_cast<size_t>(n2 + 1 * kHidDim + j)] = w[static_cast<size_t>(n2 + 0 * kHidDim + j)];
      }
      for (int r = 1; r < 6; ++r) {
        for (int j = 0; j < kHidDim; ++j) {
          weights_[static_cast<size_t>(n2 + (r + 1) * kHidDim + j)] = w[static_cast<size_t>(n2 + r * kHidDim + j)];
        }
      }
      weights_[static_cast<size_t>(n3_new + 0)] = w[static_cast<size_t>(n3_old + 0)];
      weights_[static_cast<size_t>(n3_new + 1)] = w[static_cast<size_t>(n3_old + 0)];
      for (int r = 1; r < 6; ++r) {
        weights_[static_cast<size_t>(n3_new + r + 1)] = w[static_cast<size_t>(n3_old + r)];
      }
      loaded_ = true;
      reset();
      return true;
    }
    return false;
  }

  bool load_json_file(const std::string& path, std::string* err = nullptr) {
    std::ifstream ifs(path);
    if (!ifs.is_open()) {
      if (err) *err = "cannot_open:" + path;
      return false;
    }
    std::ostringstream ss;
    ss << ifs.rdbuf();
    const std::string txt = ss.str();
    const auto key = txt.find("\"weights\"");
    if (key == std::string::npos) {
      if (err) *err = "missing_weights_key";
      return false;
    }
    const auto lb = txt.find('[', key);
    const auto rb = (lb != std::string::npos) ? txt.find(']', lb) : std::string::npos;
    if (lb == std::string::npos || rb == std::string::npos) {
      if (err) *err = "malformed_weights_array";
      return false;
    }
    std::vector<double> parsed;
    parsed.reserve(kParamDim);
    size_t pos = lb + 1;
    while (pos < rb) {
      while (pos < rb && (txt[pos] == ' ' || txt[pos] == '\n' || txt[pos] == '\r' || txt[pos] == '\t' || txt[pos] == ',')) ++pos;
      if (pos >= rb) break;
      char* endp = nullptr;
      double val = std::strtod(txt.c_str() + pos, &endp);
      if (endp == txt.c_str() + pos) break;
      parsed.push_back(val);
      pos = static_cast<size_t>(endp - txt.c_str());
    }
    if (!set_weights(parsed)) {
      if (err) *err = "weight_count_mismatch:" + std::to_string(parsed.size());
      return false;
    }
    return true;
  }

  bool is_loaded() const { return loaded_; }

  std::array<double, 7> step(const std::array<double, 22>& obs, double dt) {
    std::array<double, 22> x{};
    for (int i = 0; i < 22; ++i) x[static_cast<size_t>(i)] = std::clamp(obs[static_cast<size_t>(i)], -5.0, 5.0);
    const double fxy = std::hypot(x[0], x[1]);
    const double vxy = std::hypot(x[14], x[15]);
    const std::array<double, kInDim> phi = {
        x[0], x[1], x[2], fxy,
        x[3], x[4], x[5], std::clamp(x[6], 0.0, 1.2), x[7],
        x[10], x[11], x[12], x[18], x[19],
        vxy, x[16], x[17], x[20],
    };
    const int n1 = kHidDim * kInDim;
    const int n2 = n1 + kHidDim;
    const int n3 = n2 + kOutDim * kHidDim;
    std::array<double, kHidDim> h{};
    for (int i = 0; i < kHidDim; ++i) {
      double acc = weights_[static_cast<size_t>(n1 + i)];
      for (int j = 0; j < kInDim; ++j) {
        acc += weights_[static_cast<size_t>(i * kInDim + j)] * phi[static_cast<size_t>(j)];
      }
      h[static_cast<size_t>(i)] = std::tanh(acc);
    }
    std::array<double, kOutDim> raw{};
    for (int i = 0; i < kOutDim; ++i) {
      double acc = weights_[static_cast<size_t>(n3 + i)];
      for (int j = 0; j < kHidDim; ++j) {
        acc += weights_[static_cast<size_t>(n2 + i * kHidDim + j)] * h[static_cast<size_t>(j)];
      }
      raw[static_cast<size_t>(i)] = std::tanh(acc);
    }
    std::array<double, 7> out{};
    const double dt_s = std::max(dt, 1e-4);
    const double max_da = kMaxRatePerS * dt_s;
    for (int i = 0; i < 6; ++i) {
      const double r = raw[static_cast<size_t>(i)];
      const double lo_i = (i == 4) ? kAlphaRxMin : kAlphaMin;
      const double neg_span = 1.0 - lo_i;
      double tgt = 1.0 + (r >= 0.0 ? 1.50 * r : neg_span * r);
      tgt = std::clamp(tgt, lo_i, kAlphaMax);
      const double a = std::clamp(
          std::clamp(tgt, last_alpha_[static_cast<size_t>(i)] - max_da, last_alpha_[static_cast<size_t>(i)] + max_da),
          lo_i, kAlphaMax);
      last_alpha_[static_cast<size_t>(i)] = a;
      out[static_cast<size_t>(i)] = a;
    }
    const double rb = raw[6];
    const double b_tgt = std::clamp(1.0 + (rb >= 0.0 ? 0.35 * rb : 0.65 * rb), kBetaMin, kBetaMax);
    const double max_db = 3.0 * dt_s;
    last_beta_ = std::clamp(b_tgt, last_beta_ - max_db, last_beta_ + max_db);
    out[6] = last_beta_;
    return out;
  }

 private:
  std::array<double, kParamDim> weights_{};
  std::array<double, 6> last_alpha_{1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
  double last_beta_ = 1.0;
  bool loaded_ = false;
};

// Unloaded KWR75 hand-guiding core (hard <=0.08 m/s cap, virtual walls, >1 Hz dead-man)
struct HandGuideConfig {
  double deadband_force_n = 3.5;
  double deadband_torque_nm = 0.30;
  double M_lin = 6.0;
  double B_lin = 160.0;
  double M_rot = 0.35;
  double B_rot = 12.0;
  double max_linear_speed_m_s = 0.08;
  double max_angular_speed_rad_s = 0.25;
  double heartbeat_timeout_s = 1.0;
  Vec3 ws_min{0.25, -0.55, 0.12};
  Vec3 ws_max{1.35, 0.90, 1.15};
};

class HandGuideCore {
 public:
  explicit HandGuideCore(const HandGuideConfig& cfg = HandGuideConfig{}) : cfg_(cfg) {}

  bool arm(const Vec3& tcp_pos, const Mat3& tcp_rot, bool tared, bool carrying_workpiece, std::string* msg = nullptr) {
    if (carrying_workpiece) {
      if (msg) *msg = "REFUSE: hand-guiding forbidden while carrying 9.85 kg workpiece";
      return false;
    }
    if (!tared) {
      if (msg) *msg = "REFUSE: KWR75 must be tared before enabling hand-guiding";
      return false;
    }
    armed_ = true;
    pos_ = tcp_pos;
    rot_ = tcp_rot;
    v_lin_.setZero();
    v_rot_.setZero();
    if (msg) *msg = "ARMED";
    return true;
  }

  void heartbeat(double now_s) { last_hb_s_ = now_s; }

  bool step(const Vec6& ext_wrench_sensor, const Mat3& R_world_sensor,
            double now_s, double dt, Vec3& out_pos, Mat3& out_rot, bool& clamped_wall) {
    clamped_wall = false;
    if (!armed_ || (now_s - last_hb_s_) > cfg_.heartbeat_timeout_s) {
      v_lin_.setZero();
      v_rot_.setZero();
      out_pos = pos_;
      out_rot = rot_;
      return false;
    }
    Vec3 fw = R_world_sensor * ext_wrench_sensor.head<3>();
    Vec3 mw = R_world_sensor * ext_wrench_sensor.tail<3>();
    double fn = fw.norm();
    Vec3 f_eff = (fn <= cfg_.deadband_force_n) ? Vec3(0.0, 0.0, 0.0) : Vec3(fw * ((fn - cfg_.deadband_force_n) / fn));
    double mn = mw.norm();
    Vec3 m_eff = (mn <= cfg_.deadband_torque_nm) ? Vec3(0.0, 0.0, 0.0) : Vec3(mw * ((mn - cfg_.deadband_torque_nm) / mn));

    v_lin_ += ((f_eff - cfg_.B_lin * v_lin_) / cfg_.M_lin) * dt;
    v_rot_ += ((m_eff - cfg_.B_rot * v_rot_) / cfg_.M_rot) * dt;

    if (v_lin_.norm() > cfg_.max_linear_speed_m_s) {
      v_lin_ *= cfg_.max_linear_speed_m_s / v_lin_.norm();
    }
    if (v_rot_.norm() > cfg_.max_angular_speed_rad_s) {
      v_rot_ *= cfg_.max_angular_speed_rad_s / v_rot_.norm();
    }

    Vec3 next = pos_ + v_lin_ * dt;
    for (int i = 0; i < 3; ++i) {
      double c = std::clamp(next[i], cfg_.ws_min[i], cfg_.ws_max[i]);
      if (std::abs(c - next[i]) > 1e-9) {
        clamped_wall = true;
        v_lin_[i] = 0.0;
      }
      next[i] = c;
    }
    pos_ = next;
    double wn = v_rot_.norm();
    if (wn > 1e-6) {
      rot_ = Eigen::AngleAxisd(wn * dt, v_rot_ / wn).toRotationMatrix() * rot_;
    }
    out_pos = pos_;
    out_rot = rot_;
    return true;
  }

 private:
  HandGuideConfig cfg_;
  bool armed_ = false;
  double last_hb_s_ = -1e9;
  Vec3 pos_ = Vec3::Zero();
  Mat3 rot_ = Mat3::Identity();
  Vec3 v_lin_ = Vec3::Zero();
  Vec3 v_rot_ = Vec3::Zero();
};

}  // namespace cs625
