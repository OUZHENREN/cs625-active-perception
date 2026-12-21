#pragma once

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <string>
#include <vector>

namespace cs625 {

using Vec3 = Eigen::Vector3d;
using Vec6 = Eigen::Matrix<double, 6, 1>;
using Mat3 = Eigen::Matrix3d;
using Mat4 = Eigen::Matrix4d;
using Mat6 = Eigen::Matrix<double, 6, 6>;

// Authoritative real CS625 joint limits & anti-flip guards (synced with config/tasks/common.yaml:safety_limits)
struct RealSafetyLimits {
  static constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
  std::array<double, 6> joint_min_rad{
      -110.0 * kDegToRad, -135.0 * kDegToRad, -160.0 * kDegToRad,
      -160.0 * kDegToRad, -160.0 * kDegToRad, -160.0 * kDegToRad};
  std::array<double, 6> joint_max_rad{
       110.0 * kDegToRad,   15.0 * kDegToRad,  -45.0 * kDegToRad,
       160.0 * kDegToRad,  160.0 * kDegToRad,  160.0 * kDegToRad};
  double wrist3_flip_deg = 170.0;
  double flip_travel_deg = 90.0;
  double default_joint_speed_rad_s = 0.10;
  double hard_max_joint_speed_rad_s = 0.20;
  double max_hand_guide_linear_m_s = 0.08;
  double max_hand_guide_angular_rad_s = 0.25;

  bool check_joints(const std::array<double, 6>& q, std::string* reason = nullptr) const {
    static const char* kNames[6] = {"shoulder_pan", "shoulder_lift", "elbow",
                                    "wrist_1", "wrist_2", "wrist_3"};
    for (int i = 0; i < 6; ++i) {
      if (!std::isfinite(q[i]) || q[i] < joint_min_rad[i] - 1e-4 || q[i] > joint_max_rad[i] + 1e-4) {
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
                        std::string* reason = nullptr) const {
    if (!check_joints(q1, reason)) return false;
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
    RetimedPoint pt;
    pt.time_s = u * dur;
    for (int i = 0; i < 6; ++i) {
      const double dq = q1[i] - q0[i];
      pt.q[i] = q0[i] + s * dq;
      pt.qd[i] = (ds_du / dur) * dq;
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
  }
  return "UNKNOWN";
}

// Map internal ContactState to HMI 8-state convention
inline const char* hmi_force_state_name(ContactState s) {
  switch (s) {
    case ContactState::FREE: return "APPROACH";
    case ContactState::ENTRY_GUIDE: return "ENTRY";
    case ContactState::WEDGE_SLIDE: return "SLIDE";
    case ContactState::BOTTOM_CONTACT: return "BOTTOM";
    case ContactState::Y_RELIEF: return "RELAX";
    case ContactState::STRAIGHTEN: return "STRAIGHTEN";
    case ContactState::SEATED: return "DONE";
    case ContactState::JAM_ABORT: return "ABORT";
  }
  return "APPROACH";
}

struct PivotAdmittanceConfig {
  double stroke_m = 0.4446;
  double entry_tilt_deg = -10.0;
  double bottom_play_tilt_deg = -1.5;
  double nominal_feed_m_s = 0.005;   // real-safe 5 mm/s default
  Vec3 M_xyz{8.0, 8.0, 10.0};
  Vec3 B_xyz{450.0, 380.0, 500.0};
  Vec3 K_xyz{0.0, 0.0, 0.0};         // K_z = 0 strictly; K_lat = 0 optimal from MuJoCo N=30 ablation!
  double M_rx = 3.0;
  double B_rx = 160.0;
  double K_rx = 35.0;
  double max_corr_rx_deg = 1.2;
  double M_ry = 0.45;
  double B_ry = 18.0;
  double K_ry = 12.0;
  double M_rz = 2.0;
  double B_rz = 90.0;
  double K_rz = 25.0;
  double max_corr_rz_deg = 1.5;
  double desired_fz_n = 6.0;
  double deadband_f_n = 1.8;
  double deadband_m_nm = 0.25;
  double max_corr_x_m = 0.0035;      // +3.5 mm max +X into back datum (prevents overshoot into vertical back wall!)
  double max_corr_x_neg_m = 0.011;   // -11 mm max -X away from vertical back wall
  double max_corr_y_m = 0.008;
  double max_corr_ry_deg = 5.0;
  double bottom_fz_trigger_n = 13.0;
  double bottom_depth_min_m = 0.432;
  double max_search_depth_m = 0.4536;
  double fz_seat_target_n = 8.0;
  double max_corr_z_up_m = 0.008;
  double max_corr_z_down_m = 0.004;
  double abort_force_n = 42.0;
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
  }

  void update_slot_reference(const Vec3& slot_pos, const Mat3& slot_rot,
                             const Vec3& str_tcp_pos, const Mat3& str_tcp_rot) {
    slot_pos_ = slot_pos;
    slot_rot_ = slot_rot;
    str_tcp_pos_ = str_tcp_pos;
    str_tcp_rot_ = str_tcp_rot;
  }

  double nominal_tilt_deg(double /*depth_m*/) const {
    // True -10.0 deg inclined baseline insertion (matches common.yaml pre_insert -> insert & Manual §23 ⑤)
    return cfg_.entry_tilt_deg;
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

    const double alpha_b = std::clamp(damping_scale, 0.35, 3.00);
    const double fx = deadband(f_slot.x(), cfg_.deadband_f_n);
    const double fy = deadband(f_slot.y(), cfg_.deadband_f_n);
    const double mx = deadband(m_slot.x(), cfg_.deadband_m_nm);
    const double my = deadband(m_slot.y(), cfg_.deadband_m_nm);
    const double mz = deadband(m_slot.z(), cfg_.deadband_m_nm);
    const double blend = std::clamp(depth_m_ / std::max(cfg_.vision_blend_end_m, 1e-4), 0.75, 1.0);

    // During STRAIGHTEN/SEATED, lock lateral X/Y 100% (ZERO horizontal translation inside slot!)
    // so the workpiece executes a PURE +10.0 deg rotation strictly around the locked bottom pivot!
    if (state_ == ContactState::STRAIGHTEN || state_ == ContactState::SEATED) {
      v_xyz_.x() = 0.0;
      v_xyz_.y() = 0.0;
    } else {
      const double fn_x = blend * fx - cfg_.K_xyz.x() * e_xyz_.x();
      const double fn_y = blend * fy - cfg_.K_xyz.y() * e_xyz_.y();
      const double bx_e = cfg_.B_xyz.x() * alpha_b;
      const double by_e = cfg_.B_xyz.y() * alpha_b;
      v_xyz_.x() = (v_xyz_.x() + (fn_x / cfg_.M_xyz.x()) * dt) / (1.0 + (bx_e / cfg_.M_xyz.x()) * dt);
      v_xyz_.y() = (v_xyz_.y() + (fn_y / cfg_.M_xyz.y()) * dt) / (1.0 + (by_e / cfg_.M_xyz.y()) * dt);
      v_xyz_.x() = std::clamp(v_xyz_.x(), -0.05, 0.05);
      v_xyz_.y() = std::clamp(v_xyz_.y(), -0.05, 0.05);
      e_xyz_.x() = std::clamp(e_xyz_.x() + v_xyz_.x() * dt, -cfg_.max_corr_x_neg_m, cfg_.max_corr_x_m);
      e_xyz_.y() = std::clamp(e_xyz_.y() + v_xyz_.y() * dt, -cfg_.max_corr_y_m, cfg_.max_corr_y_m);
    }

    const bool in_str = (state_ == ContactState::STRAIGHTEN || state_ == ContactState::SEATED);
    const double mn_rx = blend * mx - cfg_.K_rx * e_rx_;
    const double brx_e = cfg_.B_rx * alpha_b * (in_str ? 1.6 : 1.0);
    const double rx_v_cap = in_str ? 0.05 : 0.12;
    v_rx_ = std::clamp((v_rx_ + (mn_rx / cfg_.M_rx) * dt) / (1.0 + (brx_e / cfg_.M_rx) * dt), -rx_v_cap, rx_v_cap);
    const double max_rx_rad = cfg_.max_corr_rx_deg * RealSafetyLimits::kDegToRad;
    e_rx_ = std::clamp(e_rx_ + v_rx_ * dt, -max_rx_rad, max_rx_rad);

    const double mn_ry = blend * my - cfg_.K_ry * e_ry_;
    const double bry_e = cfg_.B_ry * alpha_b;
    v_ry_ = std::clamp((v_ry_ + (mn_ry / cfg_.M_ry) * dt) / (1.0 + (bry_e / cfg_.M_ry) * dt), -0.35, 0.35);
    const double max_ry_rad = std::min(cfg_.max_corr_ry_deg, max_rotational_play_deg(depth_m_)) * RealSafetyLimits::kDegToRad;
    e_ry_ = std::clamp(e_ry_ + v_ry_ * dt, -max_ry_rad, max_ry_rad);

    if (state_ == ContactState::STRAIGHTEN || state_ == ContactState::SEATED) {
      v_rz_ = 0.0;
    } else {
      const double mn_rz = blend * mz - cfg_.K_rz * e_rz_;
      const double brz_e = cfg_.B_rz * alpha_b;
      v_rz_ = std::clamp((v_rz_ + (mn_rz / cfg_.M_rz) * dt) / (1.0 + (brz_e / cfg_.M_rz) * dt), -0.25, 0.25);
      const double max_rz_rad = cfg_.max_corr_rz_deg * RealSafetyLimits::kDegToRad;
      e_rz_ = std::clamp(e_rz_ + v_rz_ * dt, -max_rz_rad, max_rz_rad);
    }

    // K_z = 0 axial force-regulated relief on rigid aluminum floor during BOTTOM_CONTACT/STRAIGHTEN
    auto step_axial_relief = [&]() {
      const double fz_err = deadband(f_slot.z() - cfg_.fz_seat_target_n, 2.5);
      const double bz_e = cfg_.B_xyz.z() * alpha_b;
      const double vz_next = (v_xyz_.z() + (fz_err / cfg_.M_xyz.z()) * dt) / (1.0 + (bz_e / cfg_.M_xyz.z()) * dt);
      v_xyz_.z() = std::clamp(vz_next, -0.008, 0.018);
      e_xyz_.z() = std::clamp(e_xyz_.z() + v_xyz_.z() * dt, -cfg_.max_corr_z_down_m, cfg_.max_corr_z_up_m);
    };

    const double fz_up = f_slot.z();
    if (state_ == ContactState::FREE || state_ == ContactState::ENTRY_GUIDE || state_ == ContactState::WEDGE_SLIDE) {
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
          state_ = ContactState::STRAIGHTEN;
          tilt_at_straighten_start_ = tilt_deg_;
          straighten_progress_ = 0.0;
          flat_settle_steps_ = 0;
        }
      } else {
        bottom_hold_ = 0;
        const double f_res = std::max(0.0, fz_up - cfg_.desired_fz_n);
        double base_feed = cfg_.nominal_feed_m_s;
        if (depth_m_ >= cfg_.bottom_depth_min_m) {
          base_feed = std::min(base_feed, 0.0095);
        }
        double feed = base_feed * std::max(0.05, 1.0 - f_res / 22.0);
        if (fz_up > 20.0 && depth_m_ < cfg_.bottom_depth_min_m) feed = -0.003;
        depth_m_ = std::clamp(depth_m_ + feed * dt, 0.0, cfg_.max_search_depth_m);
      }
      // Anti-early-straighten interlock: keep tilt <= -6.5 deg until depth >= 432 mm so middle lugs clear upper rollers!
      const double max_allowed_tilt = (depth_m_ < cfg_.bottom_depth_min_m) ? -6.5 : 1.5;
      tilt_deg_ = std::clamp(
          nominal_tilt_deg(depth_m_) + e_ry_ / RealSafetyLimits::kDegToRad,
          cfg_.entry_tilt_deg - 2.0, max_allowed_tilt);
    } else if (state_ == ContactState::STRAIGHTEN) {
      step_axial_relief();
      if (straighten_progress_ < 1.0) {
        double rate = 1.0 / 2.20;
        if (std::abs(my) > 6.0 || fz_up > 22.0) rate *= 0.45;
        straighten_progress_ = std::min(1.0, straighten_progress_ + rate * dt);
        const double s = straighten_progress_;
        const double eased = s * s * (3.0 - 2.0 * s);
        tilt_deg_ = (1.0 - eased) * tilt_at_straighten_start_;
      } else {
        tilt_deg_ = 0.0;
        ++flat_settle_steps_;
        if (fz_up < 5.0 && flat_settle_steps_ < 25) {
          e_xyz_.z() = std::clamp(e_xyz_.z() - 0.005 * dt, -cfg_.max_corr_z_down_m, cfg_.max_corr_z_up_m);
        }
        if (fz_up >= 5.0 || flat_settle_steps_ >= 25) {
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

 private:
  static double deadband(double v, double db) {
    if (std::abs(v) <= db) return 0.0;
    return std::copysign(std::abs(v) - db, v);
  }

  void compose_tcp(double depth_m, double tilt_deg, const Vec3& corr_slot,
                   double yaw_deg, double roll_deg, Vec3& pos_out, Mat3& rot_out) const {
    Mat4 T_base = Mat4::Identity();
    T_base.block<3, 3>(0, 0) = str_tcp_rot_;
    const double rem_z = cfg_.stroke_m - depth_m;
    const double rem_x = -std::max(0.0, rem_z) * std::tan(std::abs(cfg_.entry_tilt_deg) * RealSafetyLimits::kDegToRad);
    Vec3 shift(rem_x + corr_slot.x(), corr_slot.y(), rem_z + corr_slot.z());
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
  int flat_settle_steps_ = 0;
  double straighten_progress_ = 0.0;
  double tilt_at_straighten_start_ = -10.0;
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
