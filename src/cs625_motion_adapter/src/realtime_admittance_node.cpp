#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <unordered_map>

#include "cs625_motion_adapter/admittance_math.hpp"

namespace cs625 {

static const std::array<std::string, 6> kJointOrder = {
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"};
static constexpr std::array<double, 6> kEffortLimits = {730.0, 730.0, 430.0, 100.0, 100.0, 100.0};

/**
 * Production C++17 125-1000 Hz Real-Time Pivot Admittance & Hand-Guiding Node.
 *
 * Uses live /joint_states -> exact Eigen CS625 FK & 6x6 Jacobian for real sensor orientation
 * R_base_ft and damped least-squares joint targets q_cmd (screened against RealSafetyLimits),
 * subscribes to live /perception/slot_pose for runtime slot_origin derivation, publishes
 * /force_control/state JSON for HMI 8-state & safety-lamp monitoring, and ONLY outputs
 * /forward_position_controller/commands when execute:=true.
 */
class RealtimeAdmittanceNode : public rclcpp::Node {
 public:
  RealtimeAdmittanceNode() : Node("cs625_realtime_admittance_node") {
    declare_parameter<std::string>("mode", "hand_guide");  // "hand_guide" | "insert"
    declare_parameter<std::string>("controller_mode", "B");  // "B" | "C_RL"
    declare_parameter<std::string>("policy_json_path", "");
    declare_parameter<std::string>("trace_jsonl_path", "");
    declare_parameter<double>("lag_feedforward_tau_s", 0.22);
    declare_parameter<double>("lag_base_margin_mm", 2.5);
    declare_parameter<double>("control_rate_hz", 125.0);
    declare_parameter<bool>("execute", false);             // SAFE DEFAULT: never command live arm implicitly
    declare_parameter<bool>("carrying_workpiece", false);
    declare_parameter<double>("sum_tau_limit_nm", 45.0);
    declare_parameter<std::string>("wrench_topic", "/ft_sensor/wrench_compensated");
    declare_parameter<std::string>("joint_states_topic", "/joint_states");
    declare_parameter<std::string>("slot_pose_topic", "/perception/slot_pose");
    declare_parameter<std::string>("deadman_topic", "/cs625/hand_guide/deadman");
    declare_parameter<std::string>("target_pose_topic", "/cs625/admittance/target_pose");
    declare_parameter<std::string>("joint_cmd_topic", "/forward_position_controller/commands");
    declare_parameter<std::string>("force_state_topic", "/force_control/state");
    declare_parameter<std::string>("status_topic", "/cs625/admittance/status");

    mode_ = get_parameter("mode").as_string();
    controller_mode_ = get_parameter("controller_mode").as_string();
    policy_json_path_ = get_parameter("policy_json_path").as_string();
    trace_jsonl_path_ = get_parameter("trace_jsonl_path").as_string();
    lag_tau_s_ = std::max(0.0, get_parameter("lag_feedforward_tau_s").as_double());
    lag_base_margin_mm_ = std::max(0.5, get_parameter("lag_base_margin_mm").as_double());
    rate_hz_ = std::clamp(get_parameter("control_rate_hz").as_double(), 20.0, 1000.0);
    execute_ = get_parameter("execute").as_bool();
    carrying_ = get_parameter("carrying_workpiece").as_bool();
    sum_tau_limit_ = get_parameter("sum_tau_limit_nm").as_double();

    if (controller_mode_ == "C_RL" && !policy_json_path_.empty()) {
      std::string perr;
      if (rl_policy_.load_json_file(policy_json_path_, &perr)) {
        RCLCPP_INFO(get_logger(), "Loaded C++17 PassiveMlpPolicy v6 (423 params, decoupled X/Y) from %s", policy_json_path_.c_str());
      } else {
        RCLCPP_WARN(get_logger(), "Failed to load C_RL JSON (%s): %s — falling back to analytical B",
                    policy_json_path_.c_str(), perr.c_str());
        controller_mode_ = "B";
      }
    }
    if (!trace_jsonl_path_.empty()) {
      trace_ofs_.open(trace_jsonl_path_, std::ios::out | std::ios::trunc);
    }

    // Nominal fallback straightened slot reference (immediately overridden when /perception/slot_pose arrives)
    Mat3 str_rot;
    str_rot << -1.0, 0.0, 0.0,
                0.0, 1.0, 0.0,
                0.0, 0.0, -1.0;
    pivot_ctrl_ = std::make_unique<PivotAdmittanceCore>(
        Vec3(1.257020, 0.150470, 0.444630),
        Mat3::Identity(),
        Vec3(1.1597, -0.0436, 0.3096),
        str_rot);

    js_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        get_parameter("joint_states_topic").as_string(), rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
          std::unordered_map<std::string, size_t> idx;
          for (size_t i = 0; i < msg->name.size(); ++i) idx[msg->name[i]] = i;
          bool all_ok = true;
          for (size_t k = 0; k < 6; ++k) {
            auto it = idx.find(kJointOrder[k]);
            if (it == idx.end() || it->second >= msg->position.size()) {
              all_ok = false;
              continue;
            }
            q_live_[k] = msg->position[it->second];
            if (it->second < msg->effort.size()) {
              eff_live_[k] = std::abs(msg->effort[it->second]);
            }
          }
          if (all_ok) {
            has_js_ = true;
            last_js_time_s_ = now().seconds();
          }
        });

    slot_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        get_parameter("slot_pose_topic").as_string(), 10,
        [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
          Vec3 s_pos(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
          Eigen::Quaterniond sq(msg->pose.orientation.w, msg->pose.orientation.x,
                                msg->pose.orientation.y, msg->pose.orientation.z);
          Mat3 s_rot = sq.normalized().toRotationMatrix();
          // Live slot_origin -> straighten TCP derivation (authoritative offset in slot frame)
          Vec3 str_pos = s_pos + s_rot * Vec3(-0.0973, -0.1941, -0.1350);
          Mat3 str_rot;
          str_rot << -1.0, 0.0, 0.0,
                      0.0, 1.0, 0.0,
                      0.0, 0.0, -1.0;
          pivot_ctrl_->update_slot_reference(s_pos, s_rot, str_pos, s_rot * str_rot);
          RCLCPP_INFO(get_logger(), "Updated live slot_origin reference from /perception/slot_pose");
        });

    wrench_sub_ = create_subscription<geometry_msgs::msg::WrenchStamped>(
        get_parameter("wrench_topic").as_string(), rclcpp::SensorDataQoS(),
        [this](const geometry_msgs::msg::WrenchStamped::SharedPtr msg) {
          latest_wrench_ << msg->wrench.force.x, msg->wrench.force.y, msg->wrench.force.z,
                            msg->wrench.torque.x, msg->wrench.torque.y, msg->wrench.torque.z;
          has_wrench_ = true;
          last_wrench_time_s_ = now().seconds();
        });

    deadman_sub_ = create_subscription<std_msgs::msg::Bool>(
        get_parameter("deadman_topic").as_string(), 10,
        [this](const std_msgs::msg::Bool::SharedPtr msg) {
          if (msg->data) {
            hand_guide_.heartbeat(now().seconds());
          }
        });

    tare_srv_ = create_service<std_srvs::srv::Trigger>(
        "/cs625/admittance/tare",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          tare_offset_ = latest_wrench_;
          tared_ = true;
          const Cs625FkResult fk = cs625_fk(q_live_);
          std::string msg;
          bool ok = hand_guide_.arm(fk.T_tcp.block<3, 1>(0, 3), fk.T_tcp.block<3, 3>(0, 0),
                                    tared_, carrying_, &msg);
          res->success = ok;
          res->message = ok ? "tared_and_armed" : msg;
        });

    target_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
        get_parameter("target_pose_topic").as_string(), 10);
    joint_cmd_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
        get_parameter("joint_cmd_topic").as_string(), 10);
    force_state_pub_ = create_publisher<std_msgs::msg::String>(
        get_parameter("force_state_topic").as_string(), 10);
    status_pub_ = create_publisher<std_msgs::msg::String>(
        get_parameter("status_topic").as_string(), 10);

    state_since_s_ = now().seconds();
    const auto period = std::chrono::duration<double>(1.0 / rate_hz_);
    timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        [this]() { tick(); });

    RCLCPP_INFO(get_logger(),
                "C++17 RealtimeAdmittanceNode live at %.1f Hz (mode=%s, execute=%s, FK+Jacobian active)",
                rate_hz_, mode_.c_str(), execute_ ? "true" : "false");
  }

 private:
  void tick() {
    const double t_now = now().seconds();
    const double dt = 1.0 / rate_hz_;
    const Cs625FkResult fk = cs625_fk(q_live_);
    const Mat3 R_base_ft = fk.T_ft.block<3, 3>(0, 0);

    Vec6 ext = Vec6::Zero();
    if (has_wrench_) {
      ext = latest_wrench_ - tare_offset_;
    }

    double sum_tau = 0.0;
    for (int i = 0; i < 6; ++i) sum_tau += eff_live_[i];
    const bool effort_ok = (sum_tau < sum_tau_limit_);

    // 3-frame KWR75 hard moment/force guard (|M_raw|<=22 Nm, |dM|<=10 Nm, |dF|<=38 N)
    std::string ft_guard_reason;
    if (has_wrench_ && !limits_.check_ft_hard_guard(latest_wrench_, tared_ ? &tare_offset_ : nullptr, carrying_, &ft_guard_reason)) {
      ++ft_hard_breach_;
    } else {
      ft_hard_breach_ = 0;
    }
    const bool ft_hard_ok = (ft_hard_breach_ < 3);

    Vec3 out_pos = fk.T_tcp.block<3, 1>(0, 3);
    Mat3 out_rot = fk.T_tcp.block<3, 3>(0, 0);
    std::string hmi_state = "APPROACH";
    double depth_mm = 0.0;
    double tilt_deg = 0.0;
    double off_x_mm = 0.0;
    double off_y_mm = 0.0;
    double lag_mm = 0.0;
    bool motion_active = false;
    bool safety_rejected = (!effort_ok) || (!ft_hard_ok);
    std::string reject_reason = !effort_ok ? "sum_tau_exceeded" : (!ft_hard_ok ? ft_guard_reason : "");

    if (mode_ == "insert") {
      if (!q_cmd_init_ && has_js_) {
        q_cmd_int_ = q_live_;
        q_cmd_init_ = true;
      }
      const Cs625FkResult fk_cmd = cs625_fk(q_cmd_int_);
      lag_mm = (fk_cmd.T_tcp.block<3, 1>(0, 3) - fk.T_tcp.block<3, 1>(0, 3)).norm() * 1000.0;
      const double depth_m_now = pivot_ctrl_->depth_m();
      const bool in_impact_zone = (depth_m_now < 0.095) || (depth_m_now >= 0.390);
      const bool in_contact = in_impact_zone || (ext.head<3>().norm() >= 3.0) || (ext.tail<3>().norm() >= 0.9);
      double feed_throttle = 1.0;
      if (in_contact) {
        const double lag_allow_mm = 2.6;
        feed_throttle = std::clamp(1.0 - std::max(0.0, lag_mm - lag_allow_mm) / 1.5, 0.0, 1.0);
        if (lag_mm > 2.8) feed_throttle = 0.0;
      } else {
        const double v_cmd_mm_s = std::max(pivot_ctrl_->smooth_base_feed_m_s() * 1000.0, 2.0);
        const double lag_allow_mm = std::min(lag_base_margin_mm_ + 0.90 * v_cmd_mm_s * lag_tau_s_, 4.8);
        feed_throttle = std::clamp(1.0 - std::max(0.0, lag_mm - lag_allow_mm) / 2.2, 0.0, 1.0);
        if (lag_mm > lag_allow_mm + 2.2) feed_throttle = 0.0;
      }

      PivotAdmittanceOutput step;
      if (controller_mode_ == "C_RL" && rl_policy_.is_loaded()) {
        const auto obs22 = pivot_ctrl_->build_obs_22(ext, R_base_ft, last_alpha_mean_, 0.9);
        const auto act7 = rl_policy_.step(obs22, dt);
        last_alpha_mean_ = (act7[0] + act7[1] + act7[2] + act7[3] + act7[4] + act7[5]) / 6.0;
        step = pivot_ctrl_->step_multi7(ext, R_base_ft, dt,
                                        act7[0], act7[1], act7[2], act7[3], act7[4], act7[5],
                                        act7[6], feed_throttle);
      } else {
        step = pivot_ctrl_->step_multi7(ext, R_base_ft, dt, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, feed_throttle);
      }
      out_pos = step.target_tcp_pos;
      out_rot = step.target_tcp_rot;
      hmi_state = hmi_force_state_name(step.state);
      depth_mm = step.depth_m * 1000.0;
      tilt_deg = step.tilt_deg;
      off_x_mm = step.corr_xyz_m.x() * 1000.0;
      off_y_mm = step.corr_xyz_m.y() * 1000.0;
      motion_active = (!step.aborted && !step.done && effort_ok && ft_hard_ok);
      if (step.aborted) {
        safety_rejected = true;
        reject_reason = step.reason;
      }
    } else {
      bool clamped = false;
      bool active = hand_guide_.step(ext, R_base_ft, t_now, dt, out_pos, out_rot, clamped);
      hmi_state = active ? "ALIGN" : "APPROACH";
      motion_active = active && effort_ok;
    }

    if (hmi_state != last_hmi_state_) {
      last_hmi_state_ = hmi_state;
      state_since_s_ = t_now;
    }

    // Publish Cartesian target pose
    geometry_msgs::msg::PoseStamped pose_msg;
    pose_msg.header.stamp = now();
    pose_msg.header.frame_id = "base_link";
    pose_msg.pose.position.x = out_pos.x();
    pose_msg.pose.position.y = out_pos.y();
    pose_msg.pose.position.z = out_pos.z();
    Eigen::Quaterniond q_out(out_rot);
    pose_msg.pose.orientation.x = q_out.x();
    pose_msg.pose.orientation.y = q_out.y();
    pose_msg.pose.orientation.z = q_out.z();
    pose_msg.pose.orientation.w = q_out.w();
    target_pub_->publish(pose_msg);

    // Compute Jacobian DLS joint command & publish ONLY if execute:=true + has_js + passes safety checks!
    if (execute_ && has_js_ && motion_active && !safety_rejected) {
      const double max_dq = limits_.default_joint_speed_rad_s * dt * 2.0;
      const auto q_base = q_cmd_init_ ? q_cmd_int_ : q_live_;
      auto q_cmd = cs625_dls_ik_step(q_base, out_pos, out_rot, std::max(max_dq, 0.002), 0.04);
      for (size_t i = 0; i < 6; ++i) {
        q_cmd[i] = q_live_[i] + std::clamp(q_cmd[i] - q_live_[i], -0.025, 0.025);
      }
      std::string lim_reason;
      if (limits_.check_transition(q_live_, q_cmd, false, &lim_reason)) {
        q_cmd_int_ = q_cmd;
        q_cmd_init_ = true;
        std_msgs::msg::Float64MultiArray cmd;
        cmd.data.assign(q_cmd.begin(), q_cmd.end());
        joint_cmd_pub_->publish(cmd);
      } else {
        safety_rejected = true;
        reject_reason = lim_reason;
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Admittance joint command blocked: %s", lim_reason.c_str());
      }
    }

    // 20 Hz calibration trace JSONL logging when trace_jsonl_path is configured
    const uint64_t trace_div = std::max<uint64_t>(1, static_cast<uint64_t>(std::round(rate_hz_ / 20.0)));
    if (trace_ofs_.is_open() && (tick_count_ % trace_div == 0)) {
      trace_ofs_ << "{\"t\":" << t_now << ",\"state\":\"" << hmi_state
                 << "\",\"ctrl\":\"" << controller_mode_
                 << "\",\"depth_mm\":" << depth_mm
                 << ",\"lag_mm\":" << lag_mm
                 << ",\"tilt_deg\":" << tilt_deg
                 << ",\"off_x_mm\":" << off_x_mm
                 << ",\"off_y_mm\":" << off_y_mm
                 << ",\"F\":[" << ext[0] << "," << ext[1] << "," << ext[2]
                 << "],\"M\":[" << ext[3] << "," << ext[4] << "," << ext[5] << "]}\n";
    }

    // Publish /force_control/state & /cs625/admittance/status at ~25 Hz
    const uint64_t div = std::max<uint64_t>(1, static_cast<uint64_t>(std::round(rate_hz_ / 25.0)));
    if (++tick_count_ % div == 0) {
      const double wrench_age_ms = has_wrench_ ? (t_now - last_wrench_time_s_) * 1000.0 : 999.0;
      const double theta_max = std::max(1.5, 10.0 * (1.0 - std::clamp(depth_mm / 444.6, 0.0, 1.0)));
      std::ostringstream fs;
      fs << "{\"state\":\"" << hmi_state
         << "\",\"state_since\":" << state_since_s_
         << ",\"depth_mm\":" << depth_mm
         << ",\"depth_target\":444.6"
         << ",\"theta_deg\":" << std::abs(tilt_deg)
         << ",\"theta_max_deg\":" << theta_max
         << ",\"off_x_mm\":" << off_x_mm
         << ",\"off_y_mm\":" << off_y_mm
         << ",\"F\":[" << ext[0] << "," << ext[1] << "," << ext[2] << "]"
         << ",\"M\":[" << ext[3] << "," << ext[4] << "," << ext[5] << "]"
         << ",\"sum_tau\":" << sum_tau
         << ",\"joint_pct\":{"
         << "\"shoulder_pan_joint\":" << (eff_live_[0] / kEffortLimits[0] * 100.0)
         << ",\"shoulder_lift_joint\":" << (eff_live_[1] / kEffortLimits[1] * 100.0)
         << ",\"elbow_joint\":" << (eff_live_[2] / kEffortLimits[2] * 100.0)
         << ",\"wrist_1_joint\":" << (eff_live_[3] / kEffortLimits[3] * 100.0)
         << ",\"wrist_2_joint\":" << (eff_live_[4] / kEffortLimits[4] * 100.0)
         << ",\"wrist_3_joint\":" << (eff_live_[5] / kEffortLimits[5] * 100.0)
         << "},\"rate_hz\":" << rate_hz_
         << ",\"latency_ms\":" << wrench_age_ms
         << ",\"protect_alive\":" << (effort_ok ? "true" : "false")
         << ",\"execute\":" << (execute_ ? "true" : "false")
         << ",\"mode\":\"" << mode_ << "\""
         << ",\"reject_reason\":\"" << reject_reason << "\"}";
      std_msgs::msg::String msg;
      msg.data = fs.str();
      force_state_pub_->publish(msg);
      status_pub_->publish(msg);
    }
  }

  RealSafetyLimits limits_;
  std::string mode_;
  std::string controller_mode_ = "B";
  std::string policy_json_path_;
  std::string trace_jsonl_path_;
  std::ofstream trace_ofs_;
  double lag_tau_s_ = 0.22;
  double lag_base_margin_mm_ = 2.5;
  double last_alpha_mean_ = 1.0;
  int ft_hard_breach_ = 0;
  bool q_cmd_init_ = false;
  std::array<double, 6> q_cmd_int_{0.4363, -1.8326, -1.7453, -1.1345, 1.5708, 0.4363};
  PassiveMlpPolicy rl_policy_;
  double rate_hz_ = 125.0;
  bool execute_ = false;
  bool carrying_ = false;
  double sum_tau_limit_ = 45.0;
  bool has_js_ = false;
  bool has_wrench_ = false;
  bool tared_ = false;
  double last_js_time_s_ = 0.0;
  double last_wrench_time_s_ = 0.0;
  double state_since_s_ = 0.0;
  std::string last_hmi_state_ = "APPROACH";
  uint64_t tick_count_ = 0;

  std::array<double, 6> q_live_{0.4363, -1.8326, -1.7453, -1.1345, 1.5708, 0.4363};
  std::array<double, 6> eff_live_{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  Vec6 latest_wrench_ = Vec6::Zero();
  Vec6 tare_offset_ = Vec6::Zero();
  HandGuideCore hand_guide_;
  std::unique_ptr<PivotAdmittanceCore> pivot_ctrl_;

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr slot_sub_;
  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr deadman_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr tare_srv_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr target_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr joint_cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr force_state_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace cs625

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<cs625::RealtimeAdmittanceNode>());
  rclcpp::shutdown();
  return 0;
}
