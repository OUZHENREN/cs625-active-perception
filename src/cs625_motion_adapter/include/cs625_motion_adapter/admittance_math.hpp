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

// Authoritative real CS625 joint limits (rad) synced with config/tasks/common.yaml:safety_limits
struct RealSafetyLimits {
  static constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
  std::array<double, 6> joint_min_rad{
      -110.0 * kDegToRad, -135.0 * kDegToRad, -160.0 * kDegToRad,
      -160.0 * kDegToRad, -160.0 * kDegToRad, -160.0 * kDegToRad};
  std::array<double, 6> joint_max_rad{
       110.0 * kDegToRad,   15.0 * kDegToRad,  -45.0 * kDegToRad,
       160.0 * kDegToRad,  160.0 * kDegToRad,  160.0 * kDegToRad};
  double wrist3_flip_deg = 170.0;
  double default_joint_speed_rad_s = 0.10;
  double hard_max_joint_speed_rad_s = 0.20;
  double max_hand_guide_linear_m_s = 0.08;
  double max_hand_guide_angular_rad_s = 0.25;

  bool check_joints(const std::array<double, 6>& q, std::string* reason = nullptr) const {
    static const char* kNames[6] = {"shoulder_pan", "shoulder_lift", "elbow",
                                    "wrist_1", "wrist_2", "wrist_3"};
    for (int i = 0; i < 6; ++i) {
      if (q[i] < joint_min_rad[i] - 1e-4 || q[i] > joint_max_rad[i] + 1e-4) {
        if (reason) {
          *reason = std::string(kNames[i]) + " out of real safety limits";
        }
        return false;
      }
    }
    if (std::abs(q[5] / kDegToRad) > wrist3_flip_deg) {
      if (reason) *reason = "wrist_3 flipped branch (>170 deg)";
      return false;
    }
    return true;
  }
};

// C2 minimum-jerk (quintic) trajectory re-timer obeying strict joint speed cap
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

struct PivotAdmittanceConfig {
  double stroke_m = 0.4446;
  double entry_tilt_deg = -10.0;
  double bottom_play_tilt_deg = -1.5;
  double nominal_feed_m_s = 0.005;   // real-safe 5 mm/s default
  Vec3 M_xyz{8.0, 8.0, 10.0};
  Vec3 B_xyz{450.0, 380.0, 500.0};
  Vec3 K_xyz{0.0, 0.0, 0.0};         // K_z = 0 strictly; K_lat = 0 optimal from MuJoCo N=30 ablation!
  double M_ry = 0.45;
  double B_ry = 18.0;
  double K_ry = 12.0;
  double desired_fz_n = 6.0;
  double deadband_f_n = 1.8;
  double deadband_m_nm = 0.25;
  double max_corr_x_m = 0.015;
  double max_corr_y_m = 0.008;
  double max_corr_ry_deg = 6.0;
  double bottom_fz_trigger_n = 16.0;
  double bottom_depth_min_m = 0.415;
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

  double nominal_tilt_deg(double depth_m) const {
    const double u = std::clamp(depth_m / std::max(cfg_.stroke_m, 1e-4), 0.0, 1.0);
    const double s = u * u * (3.0 - 2.0 * u);
    return cfg_.entry_tilt_deg + s * (cfg_.bottom_play_tilt_deg - cfg_.entry_tilt_deg);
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
      compose_tcp(depth_m_, tilt_deg_, e_xyz_, out.target_tcp_pos, out.target_tcp_rot);
      out.state = state_;
      out.depth_m = depth_m_;
      out.tilt_deg = tilt_deg_;
      out.corr_xyz_m = e_xyz_;
      out.corr_ry_deg = e_ry_ * 180.0 / 3.14159265358979323846;
      out.aborted = true;
      out.done = true;
      out.reason = "overforce_hold_triggered";
      return out;
    }

    const double alpha_b = std::clamp(damping_scale, 0.4, 2.5);
    const double fx = deadband(f_slot.x(), cfg_.deadband_f_n);
    const double fy = deadband(f_slot.y(), cfg_.deadband_f_n);
    const double fz = deadband(f_slot.z(), cfg_.deadband_f_n);
    const double my = deadband(m_slot.y(), cfg_.deadband_m_nm);
    const double blend = std::clamp(depth_m_ / std::max(cfg_.vision_blend_end_m, 1e-4), 0.35, 1.0);

    const double fx_bias = (state_ == ContactState::STRAIGHTEN) ? 6.0 : 0.0;
    const double ax = (blend * fx + fx_bias - cfg_.B_xyz.x() * alpha_b * v_xyz_.x() - cfg_.K_xyz.x() * e_xyz_.x()) / cfg_.M_xyz.x();
    const double ay = (blend * fy - cfg_.B_xyz.y() * alpha_b * v_xyz_.y() - cfg_.K_xyz.y() * e_xyz_.y()) / cfg_.M_xyz.y();
    v_xyz_.x() += ax * dt;
    v_xyz_.y() += ay * dt;
    e_xyz_.x() = std::clamp(e_xyz_.x() + v_xyz_.x() * dt, -cfg_.max_corr_x_m, cfg_.max_corr_x_m);
    e_xyz_.y() = std::clamp(e_xyz_.y() + v_xyz_.y() * dt, -cfg_.max_corr_y_m, cfg_.max_corr_y_m);

    const double ary = (blend * my - cfg_.B_ry * alpha_b * v_ry_ - cfg_.K_ry * e_ry_) / cfg_.M_ry;
    v_ry_ += ary * dt;
    const double max_ry_rad = cfg_.max_corr_ry_deg * RealSafetyLimits::kDegToRad;
    e_ry_ = std::clamp(e_ry_ + v_ry_ * dt, -max_ry_rad, max_ry_rad);

    if (state_ == ContactState::FREE || state_ == ContactState::ENTRY_GUIDE || state_ == ContactState::WEDGE_SLIDE) {
      if (depth_m_ < 0.050 && f_mag < 3.0) {
        state_ = ContactState::FREE;
      } else if (depth_m_ < 0.120) {
        state_ = ContactState::ENTRY_GUIDE;
      } else {
        state_ = ContactState::WEDGE_SLIDE;
      }

      if (depth_m_ >= cfg_.stroke_m - 0.002 ||
          (depth_m_ >= cfg_.bottom_depth_min_m && std::abs(f_slot.z()) >= cfg_.bottom_fz_trigger_n)) {
        if (++bottom_hold_ >= 5 || depth_m_ >= cfg_.stroke_m - 0.001) {
          state_ = ContactState::STRAIGHTEN;
          tilt_at_straighten_start_ = tilt_deg_;
          straighten_progress_ = 0.0;
        }
      } else {
        bottom_hold_ = 0;
        const double f_res = std::max(0.0, std::abs(fz) - cfg_.desired_fz_n);
        double feed = cfg_.nominal_feed_m_s * std::max(0.08, 1.0 - f_res / 24.0);
        if (std::abs(fz) > 22.0 && depth_m_ < cfg_.bottom_depth_min_m) feed = -0.003;
        depth_m_ = std::clamp(depth_m_ + feed * dt, 0.0, cfg_.stroke_m);
      }
      tilt_deg_ = std::clamp(
          nominal_tilt_deg(depth_m_) + e_ry_ / RealSafetyLimits::kDegToRad,
          cfg_.entry_tilt_deg - 2.0, 1.5);
    } else if (state_ == ContactState::STRAIGHTEN) {
      double rate = 1.0 / 1.2;
      if (std::abs(my) > 5.0) rate *= 0.35;
      straighten_progress_ = std::min(1.0, straighten_progress_ + rate * dt);
      const double s = straighten_progress_;
      const double eased = s * s * (3.0 - 2.0 * s);
      tilt_deg_ = (1.0 - eased) * tilt_at_straighten_start_;
      if (straighten_progress_ >= 1.0) {
        tilt_deg_ = 0.0;
        state_ = ContactState::SEATED;
        out.done = true;
      }
    } else if (state_ == ContactState::SEATED) {
      out.done = true;
    }

    compose_tcp(depth_m_, tilt_deg_, e_xyz_, out.target_tcp_pos, out.target_tcp_rot);
    out.state = state_;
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
                   Vec3& pos_out, Mat3& rot_out) const {
    Mat4 T_base = Mat4::Identity();
    T_base.block<3, 3>(0, 0) = str_tcp_rot_;
    Vec3 shift(corr_slot.x(), corr_slot.y(), (cfg_.stroke_m - depth_m) + corr_slot.z());
    T_base.block<3, 1>(0, 3) = str_tcp_pos_ + slot_rot_ * shift;

    Mat4 R_tilt = Mat4::Identity();
    const double rad = tilt_deg * RealSafetyLimits::kDegToRad;
    R_tilt.block<3, 3>(0, 0) = Eigen::AngleAxisd(rad, Vec3::UnitY()).toRotationMatrix();
    const Mat4 T_cmd = T_base * T_tcp_piv_ * R_tilt * T_piv_tcp_;
    pos_out = T_cmd.block<3, 1>(0, 3);
    rot_out = T_cmd.block<3, 3>(0, 0);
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
  double e_ry_ = 0.0;
  double v_ry_ = 0.0;
  int overforce_count_ = 0;
  int bottom_hold_ = 0;
  double straighten_progress_ = 0.0;
  double tilt_at_straighten_start_ = -1.5;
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
