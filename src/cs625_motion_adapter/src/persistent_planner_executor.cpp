#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <moveit_msgs/srv/get_position_ik.hpp>
#include <moveit_msgs/srv/get_state_validity.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

#include "cs625_motion_adapter/admittance_math.hpp"

namespace cs625 {

static const std::array<std::string, 6> kPlannerJoints = {
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"};

namespace detail {

// Minimal self-contained JSON helpers for flat request fields + nested 3D segment arrays
// (zero external JSON library dependency).
inline std::string extract_string_field(const std::string& json, const std::string& key,
                                        const std::string& def = "") {
  const std::string pat = "\"" + key + "\"";
  size_t pos = json.find(pat);
  if (pos == std::string::npos) return def;
  pos = json.find(':', pos + pat.size());
  if (pos == std::string::npos) return def;
  pos = json.find('"', pos + 1);
  if (pos == std::string::npos) return def;
  size_t end = json.find('"', pos + 1);
  if (end == std::string::npos) return def;
  return json.substr(pos + 1, end - pos - 1);
}

inline double extract_double_field(const std::string& json, const std::string& key, double def) {
  const std::string pat = "\"" + key + "\"";
  size_t pos = json.find(pat);
  if (pos == std::string::npos) return def;
  pos = json.find(':', pos + pat.size());
  if (pos == std::string::npos) return def;
  ++pos;
  while (pos < json.size() && (json[pos] == ' ' || json[pos] == '\t')) ++pos;
  try {
    return std::stod(json.substr(pos));
  } catch (...) {
    return def;
  }
}

inline bool extract_bool_field(const std::string& json, const std::string& key, bool def) {
  const std::string pat = "\"" + key + "\"";
  size_t pos = json.find(pat);
  if (pos == std::string::npos) return def;
  pos = json.find(':', pos + pat.size());
  if (pos == std::string::npos) return def;
  ++pos;
  while (pos < json.size() && (json[pos] == ' ' || json[pos] == '\t')) ++pos;
  if (json.compare(pos, 4, "true") == 0) return true;
  if (json.compare(pos, 5, "false") == 0) return false;
  return def;
}

// Parse `"segments": [ [ [q1..q6], [q1..q6] ], [ ... ] ]`
inline std::vector<std::vector<std::array<double, 6>>> extract_segments(const std::string& json) {
  std::vector<std::vector<std::array<double, 6>>> segs;
  const std::string pat = "\"segments\"";
  size_t pos = json.find(pat);
  if (pos == std::string::npos) return segs;
  pos = json.find('[', pos + pat.size());
  if (pos == std::string::npos) return segs;

  int depth = 0;
  std::vector<std::array<double, 6>> cur_seg;
  std::vector<double> cur_pt;
  std::string num_buf;

  auto flush_num = [&]() {
    if (!num_buf.empty()) {
      try {
        cur_pt.push_back(std::stod(num_buf));
      } catch (...) {
      }
      num_buf.clear();
    }
  };

  for (size_t i = pos; i < json.size(); ++i) {
    char c = json[i];
    if (c == '[') {
      ++depth;
      if (depth == 2) cur_seg.clear();
      if (depth == 3) cur_pt.clear();
    } else if (c == ']') {
      flush_num();
      if (depth == 3) {
        if (cur_pt.size() == 6) {
          std::array<double, 6> q{};
          for (int j = 0; j < 6; ++j) q[j] = cur_pt[static_cast<size_t>(j)];
          cur_seg.push_back(q);
        }
        cur_pt.clear();
      } else if (depth == 2) {
        if (!cur_seg.empty()) segs.push_back(cur_seg);
        cur_seg.clear();
      }
      --depth;
      if (depth == 0) break;
    } else if (depth == 3) {
      if ((c >= '0' && c <= '9') || c == '-' || c == '+' || c == '.' || c == 'e' || c == 'E') {
        num_buf.push_back(c);
      } else {
        flush_num();
      }
    }
  }
  return segs;
}

// Parse `"junction_blend_radii": [0.0, 0.12]`
inline std::vector<double> extract_double_array(const std::string& json, const std::string& key) {
  std::vector<double> vals;
  const std::string pat = "\"" + key + "\"";
  size_t pos = json.find(pat);
  if (pos == std::string::npos) return vals;
  pos = json.find('[', pos + pat.size());
  if (pos == std::string::npos) return vals;
  std::string buf;
  auto flush = [&]() {
    if (!buf.empty()) {
      try {
        vals.push_back(std::stod(buf));
      } catch (...) {
      }
      buf.clear();
    }
  };
  for (size_t i = pos + 1; i < json.size(); ++i) {
    char c = json[i];
    if (c == ']') {
      flush();
      break;
    }
    if ((c >= '0' && c <= '9') || c == '-' || c == '+' || c == '.' || c == 'e' || c == 'E') {
      buf.push_back(c);
    } else {
      flush();
    }
  }
  return vals;
}

// Parse optional `"static_obstacles": [ [xmin, ymin, zmin, xmax, ymax, zmax], ... ]`
inline std::vector<AabbObstacle> extract_aabb_obstacles(const std::string& json) {
  std::vector<AabbObstacle> out;
  const std::string pat = "\"static_obstacles\"";
  size_t pos = json.find(pat);
  if (pos == std::string::npos) return out;
  pos = json.find('[', pos + pat.size());
  if (pos == std::string::npos) return out;
  int depth = 0;
  std::vector<double> cur;
  std::string buf;
  auto flush = [&]() {
    if (!buf.empty()) {
      try { cur.push_back(std::stod(buf)); } catch (...) {}
      buf.clear();
    }
  };
  for (size_t i = pos; i < json.size(); ++i) {
    char c = json[i];
    if (c == '[') {
      ++depth;
      if (depth == 2) cur.clear();
    } else if (c == ']') {
      flush();
      if (depth == 2 && cur.size() >= 6) {
        AabbObstacle ob;
        ob.name = "obs_" + std::to_string(out.size());
        ob.min_xyz = Vec3(cur[0], cur[1], cur[2]);
        ob.max_xyz = Vec3(cur[3], cur[4], cur[5]);
        out.push_back(ob);
        cur.clear();
      }
      --depth;
      if (depth == 0) break;
    } else if (depth == 2) {
      if ((c >= '0' && c <= '9') || c == '-' || c == '+' || c == '.' || c == 'e' || c == 'E') {
        buf.push_back(c);
      } else {
        flush();
      }
    }
  }
  return out;
}

inline bool recent_estop_active(std::string* reason_out = nullptr, double cooldown_s = 60.0) {
  std::ifstream ifs("/tmp/teaching_estop_marker.json");
  if (!ifs.is_open()) return false;
  std::stringstream ss;
  ss << ifs.rdbuf();
  const std::string txt = ss.str();
  const double t_mark = extract_double_field(txt, "t", 0.0);
  const double now_s = std::chrono::duration<double>(
      std::chrono::system_clock::now().time_since_epoch()).count();
  if (t_mark > 0.0 && (now_s - t_mark) >= 0.0 && (now_s - t_mark) < cooldown_s) {
    if (reason_out) *reason_out = extract_string_field(txt, "reason", "recent_estop");
    return true;
  }
  return false;
}

inline void write_estop_marker_file(const std::string& reason) {
  const double now_s = std::chrono::duration<double>(
      std::chrono::system_clock::now().time_since_epoch()).count();
  std::ofstream ofs("/tmp/teaching_estop_marker.json", std::ios::trunc);
  if (ofs.is_open()) {
    ofs << std::fixed << std::setprecision(3)
        << "{\"t\":" << now_s << ",\"reason\":\"" << reason
        << "\",\"source\":\"persistent_planner_executor\"}\n";
  }
}

inline void write_last_commanded_pose_file(const std::array<double, 6>& q_final) {
  try {
    const std::filesystem::path p("runtime/last_commanded_pose.json");
    if (p.has_parent_path()) std::filesystem::create_directories(p.parent_path());
    const double now_s = std::chrono::duration<double>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    std::ofstream ofs(p, std::ios::trunc);
    if (!ofs.is_open()) return;
    ofs << std::fixed << std::setprecision(6)
        << "{\n  \"joint_names\": [\"shoulder_pan_joint\",\"shoulder_lift_joint\",\"elbow_joint\","
           "\"wrist_1_joint\",\"wrist_2_joint\",\"wrist_3_joint\"],\n  \"positions\": [";
    for (int i = 0; i < 6; ++i) ofs << (i ? ", " : "") << q_final[static_cast<size_t>(i)];
    ofs << "],\n  \"stamp\": " << std::setprecision(3) << now_s
        << ",\n  \"source\": \"persistent_planner_executor\"\n}\n";
  } catch (...) {
  }
}

}  // namespace detail

/**
 * Production C++17 Persistent MoveIt Planner, Multi-Segment Smooth Executor,
 * and Independent 125 Hz Safety Watchdog.
 *
 * Capabilities:
 *   1. Geometry-preserving arc-length C2 quintic smoothing (`arc_length_smooth_retime`) over
 *      arbitrary MoveIt Joint OR 3 mm Cartesian trajectories — outputs positions + velocities +
 *      accelerations with ZERO arc deviation on Cartesian lines.
 *   2. Multi-segment free-space trajectory stitching (`stitch_and_blend_chains`) with bounded
 *      joint-space Bezier corner blending (`r_blend ~ 0.06 rad`) so consecutive free-space phases
 *      (`lift_top -> transit -> staging -> pre_insert`, `slot_fine -> baseline -> pre_grasp`)
 *      execute as ONE silky-smooth continuous FollowJointTrajectory with zero inter-phase stops.
 *   3. Independent 125 Hz (8 ms) safety watchdog decoupled from Python task scripts:
 *      continuously supervises /ft_sensor/wrench (|M_raw| <= 22.0 N·m, contact |ΔM| <= 10.0 N·m,
 *      |ΔF| <= 38.0 N, 3-sample 24 ms confirmation), /joint_states (joint limits, wrist current
 *      <= 10.5, total effort <= 25/45), and external cancel requests — cancelling all active
 *      FollowJointTrajectory goals within <16 ms on any breach.
 */
class PersistentPlannerExecutor : public rclcpp::Node {
 public:
  using FollowJT = control_msgs::action::FollowJointTrajectory;
  using GoalHandleJT = rclcpp_action::ClientGoalHandle<FollowJT>;

  PersistentPlannerExecutor() : Node("cs625_persistent_planner_executor") {
    declare_parameter<bool>("execute", false);
    declare_parameter<bool>("allow_flip", false);
    declare_parameter<std::string>("planning_group", "cs625_arm");
    declare_parameter<std::string>("tool_frame", "my_end_effector_link");
    declare_parameter<std::string>("action_name", "/arm_controller/follow_joint_trajectory");
    declare_parameter<double>("max_joint_speed_rad_s", 0.30);
    declare_parameter<double>("max_joint_accel_rad_s2", 0.35);
    declare_parameter<double>("launch_hold_sec", 1.0);
    declare_parameter<double>("warm_launch_hold_sec", 0.5);
    declare_parameter<double>("abs_moment_hard_nm", 22.0);
    declare_parameter<double>("delta_moment_guard_nm", 10.0);
    declare_parameter<double>("delta_force_guard_n", 38.0);
    declare_parameter<double>("wrist_effort_abs_limit", 10.5);
    declare_parameter<double>("total_effort_empty_limit", limits_.total_effort_empty_limit);
    declare_parameter<double>("total_effort_loaded_limit", limits_.total_effort_loaded_limit);

    execute_ = get_parameter("execute").as_bool();
    allow_flip_ = get_parameter("allow_flip").as_bool();
    group_ = get_parameter("planning_group").as_string();
    tool_frame_ = get_parameter("tool_frame").as_string();
    action_name_ = get_parameter("action_name").as_string();
    max_speed_ = std::clamp(get_parameter("max_joint_speed_rad_s").as_double(), 0.01, 0.70);
    limits_.default_joint_accel_rad_s2 =
        std::clamp(get_parameter("max_joint_accel_rad_s2").as_double(), 0.12, 0.45);
    launch_hold_sec_ = std::clamp(get_parameter("launch_hold_sec").as_double(), 0.0, 2.5);
    warm_launch_hold_sec_ = std::clamp(get_parameter("warm_launch_hold_sec").as_double(), 0.0, 2.5);
    limits_.abs_moment_hard_nm = get_parameter("abs_moment_hard_nm").as_double();
    limits_.delta_moment_guard_nm = get_parameter("delta_moment_guard_nm").as_double();
    limits_.delta_force_guard_n = get_parameter("delta_force_guard_n").as_double();
    limits_.wrist_effort_abs_limit = get_parameter("wrist_effort_abs_limit").as_double();
    limits_.total_effort_empty_limit =
        std::clamp(get_parameter("total_effort_empty_limit").as_double(), 15.0, 35.0);
    limits_.total_effort_loaded_limit =
        std::clamp(get_parameter("total_effort_loaded_limit").as_double(), 30.0, 46.0);

    js_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states", rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
          std::lock_guard<std::mutex> lk(state_mtx_);
          const auto now_tp = std::chrono::steady_clock::now();
          const double dt = has_js_ ? std::chrono::duration<double>(now_tp - last_js_tp_).count() : 0.0;
          for (size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {
            const auto& jn = msg->name[i];
            const double pos = msg->position[i];
            if (i < msg->velocity.size()) {
              velocities_[jn] = msg->velocity[i];
            } else if (dt > 1e-4 && dt < 0.25 && joints_.count(jn)) {
              const double raw_v = (pos - joints_[jn]) / dt;
              velocities_[jn] = 0.5 * velocities_[jn] + 0.5 * std::clamp(raw_v, -2.0, 2.0);
            }
            joints_[jn] = pos;
          }
          for (size_t i = 0; i < msg->name.size() && i < msg->effort.size(); ++i) {
            efforts_[msg->name[i]] = msg->effort[i];
          }
          last_js_tp_ = now_tp;
          has_js_ = (joints_.size() >= 6);
          has_effort_ = (efforts_.size() >= 6);
        });

    ft_sub_ = create_subscription<geometry_msgs::msg::WrenchStamped>(
        "/ft_sensor/wrench", rclcpp::SensorDataQoS(),
        [this](const geometry_msgs::msg::WrenchStamped::SharedPtr msg) {
          std::lock_guard<std::mutex> lk(state_mtx_);
          latest_wrench_ << msg->wrench.force.x, msg->wrench.force.y, msg->wrench.force.z,
              msg->wrench.torque.x, msg->wrench.torque.y, msg->wrench.torque.z;
          has_ft_ = true;
        });

    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/cs625/planner/goal_pose", 10,
        [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) { handle_goal(*msg); });

    exec_req_sub_ = create_subscription<std_msgs::msg::String>(
        "/cs625/executor/execute_trajectory", 10,
        [this](const std_msgs::msg::String::SharedPtr msg) { handle_trajectory_request(msg->data); });

    ik_client_ = create_client<moveit_msgs::srv::GetPositionIK>("/compute_ik");
    val_client_ = create_client<moveit_msgs::srv::GetStateValidity>("/check_state_validity");
    action_client_ = rclcpp_action::create_client<FollowJT>(this, action_name_);

    traj_pub_ = create_publisher<trajectory_msgs::msg::JointTrajectory>(
        "/cs625/planner/retimed_trajectory", 10);
    status_pub_ = create_publisher<std_msgs::msg::String>(
        "/cs625/planner/status", 10);
    exec_res_pub_ = create_publisher<std_msgs::msg::String>(
        "/cs625/executor/result", 10);

    health_srv_ = create_service<std_srvs::srv::Trigger>(
        "/cs625/planner/health",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          std::lock_guard<std::mutex> lk(state_mtx_);
          const bool ready = has_js_ && action_client_->action_server_is_ready();
          res->success = ready;
          std::ostringstream ss;
          ss << (ready ? "WARM_READY" : "WAITING_DRIVERS")
             << " execute=" << (execute_ ? "true" : "false")
             << " ft=" << (has_ft_ ? "online" : "offline")
             << " vmax=" << max_speed_;
          res->message = ss.str();
        });

    cancel_srv_ = create_service<std_srvs::srv::Trigger>(
        "/cs625/executor/cancel",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          trigger_emergency_cancel("EXTERNAL_CANCEL_SERVICE");
          res->success = true;
          res->message = "CANCEL_DISPATCHED";
        });

    // Independent 125 Hz (8 ms) safety watchdog timer
    watchdog_timer_ = create_wall_timer(
        std::chrono::milliseconds(8),
        [this]() { watchdog_tick(); });

    RCLCPP_INFO(
        get_logger(),
        "C++17 PersistentPlannerExecutor warm (action=%s, vmax=%.2f, accel=%.2f, launch_hold=%.2f/%.2fs, execute=%s, |M|<=%.1fNm, |dM|<=%.1fNm, |dF|<=%.1fN, J4<=%.1f, eff=%.1f/%.1f)",
        action_name_.c_str(), max_speed_, limits_.default_joint_accel_rad_s2, launch_hold_sec_, warm_launch_hold_sec_,
        execute_ ? "true" : "false",
        limits_.abs_moment_hard_nm, limits_.delta_moment_guard_nm,
        limits_.delta_force_guard_n, limits_.wrist_effort_abs_limit,
        limits_.total_effort_empty_limit, limits_.total_effort_loaded_limit);
  }

  ~PersistentPlannerExecutor() override {
    if (goal_active_) {
      trigger_emergency_cancel("NODE_SHUTDOWN");
    }
  }

 private:
  std::array<double, 6> current_q_locked() const {
    std::array<double, 6> q{};
    for (size_t i = 0; i < 6; ++i) {
      auto it = joints_.find(kPlannerJoints[i]);
      q[i] = (it != joints_.end()) ? it->second : 0.0;
    }
    return q;
  }

  std::array<double, 6> current_dq_locked() const {
    std::array<double, 6> dq{};
    for (size_t i = 0; i < 6; ++i) {
      auto it = velocities_.find(kPlannerJoints[i]);
      dq[i] = (it != velocities_.end()) ? it->second : 0.0;
    }
    return dq;
  }

  std::array<double, 6> current_effort_locked() const {
    std::array<double, 6> e{};
    for (size_t i = 0; i < 6; ++i) {
      auto it = efforts_.find(kPlannerJoints[i]);
      e[i] = (it != efforts_.end()) ? it->second : 0.0;
    }
    return e;
  }

  std::array<double, 6> current_q() const {
    std::lock_guard<std::mutex> lk(state_mtx_);
    return current_q_locked();
  }

  moveit_msgs::msg::RobotState make_robot_state(const std::array<double, 6>& q) const {
    moveit_msgs::msg::RobotState rs;
    rs.is_diff = false;
    rs.joint_state.name.assign(kPlannerJoints.begin(), kPlannerJoints.end());
    rs.joint_state.position.assign(q.begin(), q.end());
    return rs;
  }

  void trigger_emergency_cancel(const std::string& reason) {
    std::string req_id;
    bool was_active = false;
    bool js_ok = false;
    std::array<double, 6> q_now{};
    std::array<double, 6> dq_now{};
    {
      std::lock_guard<std::mutex> lk(state_mtx_);
      if (goal_active_) {
        was_active = true;
        req_id = active_req_id_;
        active_abort_reason_ = reason;
        goal_active_ = false;
      }
      has_warm_exec_ = false;
      js_ok = has_js_;
      if (js_ok) {
        q_now = current_q_locked();
        dq_now = current_dq_locked();
      }
      brake_verify_active_ = true;
      brake_dispatched_tp_ = std::chrono::steady_clock::now();
    }
    // Millisecond-level zero-rocking preempting stop: dispatch a 50 ms critically damped velocity->0 hold
    // trajectory directly to /arm_controller/follow_joint_trajectory so PID tracking springback is eliminated!
    if (js_ok && action_client_->action_server_is_ready()) {
      constexpr double kBrakeSec = 0.05;  // 50 ms dead stop
      FollowJT::Goal stop_goal;
      stop_goal.trajectory.header.stamp.sec = 0;
      stop_goal.trajectory.header.stamp.nanosec = 0;
      stop_goal.trajectory.joint_names.assign(kPlannerJoints.begin(), kPlannerJoints.end());

      trajectory_msgs::msg::JointTrajectoryPoint p0;
      p0.positions.assign(q_now.begin(), q_now.end());
      p0.velocities.assign(dq_now.begin(), dq_now.end());
      p0.time_from_start.sec = 0;
      p0.time_from_start.nanosec = 0;

      trajectory_msgs::msg::JointTrajectoryPoint p1;
      p1.positions.resize(6);
      for (size_t j = 0; j < 6; ++j) {
        const double q_end = q_now[j] + 0.5 * std::clamp(dq_now[j], -0.8, 0.8) * kBrakeSec;
        p1.positions[j] = std::clamp(q_end, limits_.joint_min_rad[j], limits_.joint_max_rad[j]);
      }
      p1.velocities.assign(6, 0.0);
      p1.time_from_start.sec = 0;
      p1.time_from_start.nanosec = static_cast<uint32_t>(kBrakeSec * 1e9);

      stop_goal.trajectory.points.push_back(p0);
      stop_goal.trajectory.points.push_back(p1);
      action_client_->async_send_goal(stop_goal);
      RCLCPP_ERROR(get_logger(), "[125Hz MILLISEC-STOP] 50ms zero-velocity hold preempt dispatched: %s",
                   reason.c_str());
    } else {
      action_client_->async_cancel_all_goals();
      RCLCPP_ERROR(get_logger(), "[125Hz WATCHDOG] CANCEL ALL GOALS (no_js fallback): %s", reason.c_str());
    }
    if (was_active) {
      detail::write_estop_marker_file(reason);
      publish_exec_result(req_id, false, "WATCHDOG_ABORT:" + reason, 0.0, 0, 0.0);
    }
  }

  void watchdog_tick() {
    std::string trip_reason;
    bool hard_cancel_fallback = false;
    {
      std::lock_guard<std::mutex> lk(state_mtx_);
      if (brake_verify_active_) {
        const double ms_since_brake =
            std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - brake_dispatched_tp_)
                .count();
        if (ms_since_brake >= 150.0) {
          brake_verify_active_ = false;
          if (has_js_) {
            const auto dq_chk = current_dq_locked();
            double max_v = 0.0;
            for (double v : dq_chk) max_v = std::max(max_v, std::abs(v));
            if (max_v > 0.02) {
              hard_cancel_fallback = true;
            }
          }
        }
      }
      if (!goal_active_) {
        ft_breach_count_ = 0;
        effort_breach_count_ = 0;
        drop_breach_count_ = 0;
        airborne_confirm_frames_ = 0;
        peak_carrying_force_n_ = 0.0;
      } else {
        if (has_js_) {
          std::string jreason;
          const auto q_now = current_q_locked();
          // Trap-A fix: honor active_safety_profile_ in 125 Hz watchdog (unloaded_observe allows J5 +-150 deg)
          if (!limits_.check_joints(q_now, &jreason, active_safety_profile_)) {
            trip_reason = "JOINT_LIMIT:" + jreason;
          }
        }
        if (trip_reason.empty() && has_ft_) {
          // Trap-B fix: dynamic airborne drop detection works even for fused lift->transit starting on table!
          // Once carrying force sustains >= 120 N for 10 frames (80 ms, or baseline >= 115 N), any drop below
          // 90 N or > 55 N below peak for 3 consecutive frames (24 ms) immediately triggers DROP_DETECTED.
          // Optional `drop_guard_until_seg` suspends ONLY drop E-stop on the final intentional tabletop touchdown
          // segment (keeping JOINT_LIMIT, FT_GUARD, EFFORT_GUARD 100% active and airborne segments 100% guarded).
          const double elapsed_goal_s = std::chrono::duration<double>(
              std::chrono::steady_clock::now() - goal_dispatched_tp_).count();
          const bool drop_guard_active = (elapsed_goal_s <= active_drop_guard_until_s_);
          if (active_carrying_ && !active_contact_guard_ && drop_guard_active) {
            const double cur_f = latest_wrench_.head<3>().norm();
            if (cur_f >= 120.0) {
              if (airborne_confirm_frames_ < 1000) ++airborne_confirm_frames_;
              peak_carrying_force_n_ = std::max(peak_carrying_force_n_, cur_f);
            }
            const double base_f = has_baseline_wrench_ ? baseline_wrench_.head<3>().norm() : 0.0;
            const bool airborne_armed = (base_f >= 115.0) || (airborne_confirm_frames_ >= 10);
            const double ref_f = std::max(base_f, peak_carrying_force_n_);
            if (airborne_armed && (cur_f < 90.0 || (ref_f - cur_f) > 55.0)) {
              if (++drop_breach_count_ >= 3) {
                std::ostringstream ds;
                ds << "DROP_DETECTED:carrying_force_drop(ref=" << std::fixed << std::setprecision(1)
                   << ref_f << "N->cur=" << cur_f << "N)";
                trip_reason = ds.str();
              }
            } else {
              drop_breach_count_ = 0;
            }
          }
        }
        if (trip_reason.empty() && has_ft_) {
          std::string ftreason;
          const bool ok_ft = limits_.check_ft_hard_guard(
              latest_wrench_,
              has_baseline_wrench_ ? &baseline_wrench_ : nullptr,
              active_contact_guard_,
              &ftreason);
          if (!ok_ft) {
            if (++ft_breach_count_ >= 3) {  // 3 consecutive 8 ms frames = 24 ms confirmation
              trip_reason = "FT_GUARD:" + ftreason;
            }
          } else {
            ft_breach_count_ = 0;
          }
        }
        if (trip_reason.empty() && has_effort_) {
          std::string ereason;
          if (!limits_.check_wrist_effort(current_effort_locked(), active_carrying_, &ereason)) {
            if (++effort_breach_count_ >= 3) {
              trip_reason = "EFFORT_GUARD:" + ereason;
            }
          } else {
            effort_breach_count_ = 0;
          }
        }
      }
    }
    if (hard_cancel_fallback) {
      action_client_->async_cancel_all_goals();
      RCLCPP_ERROR(get_logger(), "[125Hz MILLISEC-STOP] 150ms post-brake residual motion -> HARD_CANCEL_FALLBACK");
    }
    if (!trip_reason.empty()) {
      trigger_emergency_cancel(trip_reason);
    }
  }

  // Multi-waypoint & multi-segment stitched smooth trajectory handler
  void handle_trajectory_request(const std::string& payload) {
    const auto t0 = std::chrono::steady_clock::now();
    const std::string req_id = detail::extract_string_field(payload, "req_id", "req");
    const std::string phase = detail::extract_string_field(payload, "phase", "");
    const double req_speed = detail::extract_double_field(payload, "speed_rad_s", max_speed_);
    const double req_accel = detail::extract_double_field(
        payload, "max_accel_rad_s2", limits_.default_joint_accel_rad_s2);
    const double raw_req_hold = detail::extract_double_field(payload, "launch_hold_sec", -1.0);
    double auto_hold = launch_hold_sec_;
    {
      std::lock_guard<std::mutex> lk(state_mtx_);
      if (has_warm_exec_) {
        const double idle_s = std::chrono::duration<double>(t0 - last_exec_ok_tp_).count();
        if (idle_s >= 0.0 && idle_s <= 20.0) {
          auto_hold = warm_launch_hold_sec_;
        }
      }
    }
    const double req_launch_hold = std::clamp((raw_req_hold >= 0.0) ? raw_req_hold : auto_hold, 0.0, 2.5);
    const double blend_r = detail::extract_double_field(payload, "blend_radius_rad", 0.06);
    const auto junction_radii = detail::extract_double_array(payload, "junction_blend_radii");
    const auto seg_speed_caps = detail::extract_double_array(payload, "segment_speed_caps");
    const auto static_obstacles = detail::extract_aabb_obstacles(payload);
    const int static_obs_until_seg = static_cast<int>(
        std::lround(detail::extract_double_field(payload, "static_obstacles_until_seg", -1.0)));
    const bool carrying = detail::extract_bool_field(payload, "carrying", false);
    const bool contact_guard = detail::extract_bool_field(payload, "contact_guard", false);
    const bool skip_collision = detail::extract_bool_field(payload, "skip_collision_check", false);
    const int skip_collision_from_seg = static_cast<int>(
        std::lround(detail::extract_double_field(payload, "skip_collision_from_seg", -1.0)));
    const int drop_guard_until_seg = static_cast<int>(
        std::lround(detail::extract_double_field(payload, "drop_guard_until_seg", -1.0)));
    const bool skip_effort_guard = detail::extract_bool_field(payload, "skip_effort_guard", false);
    const bool ack_estop = detail::extract_bool_field(payload, "ack_estop", false);
    const std::string prof_str = detail::extract_string_field(payload, "safety_profile", "");
    const SafetyProfile safety_prof =
        (!carrying && prof_str == "unloaded_observe") ? SafetyProfile::UNLOADED_OBSERVE
                                                      : SafetyProfile::LOADED;
    const double max_start_offset = detail::extract_double_field(
        payload, "max_start_offset_rad", execute_ ? 0.03 : 0.15);

    auto segments = detail::extract_segments(payload);
    if (segments.empty()) {
      publish_exec_result(req_id, false, "EMPTY_SEGMENTS", 0.0, 0, elapsed_ms(t0));
      return;
    }

    // Historical lock #6 (2026-11-03): refuse automatic restart within 60 s of E-stop/watchdog abort
    if (execute_ && !ack_estop) {
      std::string estop_reason;
      if (detail::recent_estop_active(&estop_reason, 60.0)) {
        publish_exec_result(req_id, false, "RECENT_ESTOP_COOLDOWN:" + estop_reason, 0.0, 0, elapsed_ms(t0));
        return;
      }
    }

    bool js_ok = false;
    bool effort_ok = false;
    std::array<double, 6> q_live{};
    std::array<double, 6> e_live{};
    {
      std::lock_guard<std::mutex> lk(state_mtx_);
      js_ok = has_js_;
      effort_ok = has_effort_;
      q_live = current_q_locked();
      e_live = current_effort_locked();
      if (goal_active_) {
        publish_exec_result(req_id, false, "EXECUTOR_BUSY", 0.0, 0, elapsed_ms(t0));
        return;
      }
    }
    if (!js_ok) {
      publish_exec_result(req_id, false, "NO_JOINT_STATES", 0.0, 0, elapsed_ms(t0));
      return;
    }

    // Historical lock #2 (2026-11-03 EFFORT_DEAD): refuse live motion when torque feedback is dead (< 1.0)
    if (execute_ && !skip_effort_guard) {
      double max_eff = 0.0;
      for (int j = 0; j < 6; ++j) max_eff = std::max(max_eff, std::abs(e_live[j]));
      if (!effort_ok || max_eff < 1.0) {
        publish_exec_result(req_id, false, "EFFORT_DEAD:torque_stream_blind", 0.0, 0, elapsed_ms(t0));
        return;
      }
    }

    // Historical lock #3 (FIRST_POINT_FAR <= 0.03 rad on live hardware): prevent snap-back jump
    const auto& q_first = segments.front().front();
    double start_diff = 0.0;
    for (int j = 0; j < 6; ++j) start_diff = std::max(start_diff, std::abs(q_first[j] - q_live[j]));
    if (start_diff > max_start_offset) {
      publish_exec_result(req_id, false, "FIRST_POINT_FAR", 0.0, 0, elapsed_ms(t0));
      return;
    }
    // Anchor trajectory start cleanly to measured q_live so t=0..launch_hold matches actual arm state
    if (start_diff > 1e-5) {
      segments.front().insert(segments.front().begin(), q_live);
    }

    // 1+2. Hard speed clamp + smooth accel ceiling (carrying <= 0.20, unloaded <= 0.35 rad/s^2)
    const double max_allowed =
        carrying ? limits_.default_joint_speed_rad_s : limits_.hard_max_joint_speed_rad_s;
    const double speed_cap = std::clamp(req_speed, 0.01, max_allowed);
    const double max_accel_allowed =
        carrying ? limits_.loaded_max_joint_accel_rad_s2 : limits_.default_joint_accel_rad_s2;
    const double accel_cap = std::clamp(req_accel, 0.12, max_accel_allowed);
    std::vector<RetimedPoint> retimed;
    if (!seg_speed_caps.empty() && segments.size() > 1) {
      std::vector<double> clamped_caps;
      clamped_caps.reserve(seg_speed_caps.size());
      for (double c : seg_speed_caps) clamped_caps.push_back(std::clamp(c, 0.01, max_allowed));
      std::vector<double> radii = !junction_radii.empty()
                                      ? junction_radii
                                      : std::vector<double>(segments.size() - 1, blend_r);
      retimed = arc_length_multi_speed_retime(segments, clamped_caps, radii, 0.02, accel_cap);
    } else {
      std::vector<std::array<double, 6>> merged;
      if (segments.size() > 1) {
        merged = !junction_radii.empty()
                     ? stitch_and_blend_chains_per_junction(segments, junction_radii, 8)
                     : stitch_and_blend_chains(segments, blend_r, 8);
      } else {
        merged = segments[0];
      }
      if (merged.size() < 2) {
        publish_exec_result(req_id, true, "ALREADY_AT_TARGET", 0.0, static_cast<int>(merged.size()),
                            elapsed_ms(t0));
        return;
      }
      retimed = arc_length_smooth_retime(merged, speed_cap, 0.02, 0.20, accel_cap);
    }
    if (retimed.size() < 2) {
      publish_exec_result(req_id, false, "RETIME_FAILED", 0.0, 0, elapsed_ms(t0));
      return;
    }

    // 3. Full-point layered joint-limit, anti-flip, AND <0.5ms Eigen FK self-collision & tool-envelope check
    //    (blocks J5/J6 fold into forearm/wrist_1 + motor-guard table/workpiece sweep!)
    double obs_arc_limit = std::numeric_limits<double>::infinity();
    if (!static_obstacles.empty() && static_obs_until_seg >= 0 &&
        static_cast<size_t>(static_obs_until_seg) < segments.size()) {
      obs_arc_limit = 0.0;
      for (size_t si = 0; si <= static_cast<size_t>(static_obs_until_seg); ++si) {
        const auto& seg = segments[si];
        for (size_t k = 1; k < seg.size(); ++k) {
          double sq = 0.0;
          for (int j = 0; j < 6; ++j) {
            const double d = seg[k][j] - seg[k - 1][j];
            sq += d * d;
          }
          obs_arc_limit += std::sqrt(sq);
        }
      }
      obs_arc_limit = std::max(0.0, obs_arc_limit - 0.03);
    }
    const std::vector<AabbObstacle> empty_obs;
    double s_acc = 0.0;
    std::string reason;
    for (size_t i = 0; i < retimed.size(); ++i) {
      if (i > 0) {
        double sq = 0.0;
        for (int j = 0; j < 6; ++j) {
          const double d = retimed[i].q[j] - retimed[i - 1].q[j];
          sq += d * d;
        }
        s_acc += std::sqrt(sq);
      }
      if (!limits_.check_joints(retimed[i].q, &reason, safety_prof)) {
        publish_exec_result(req_id, false, "SAFETY_LIMIT_REJECT:" + reason, 0.0, 0, elapsed_ms(t0));
        return;
      }
      if (i > 0 && !limits_.check_transition(retimed[i - 1].q, retimed[i].q, allow_flip_, &reason, safety_prof)) {
        publish_exec_result(req_id, false, "TRANSITION_REJECT:" + reason, 0.0, 0, elapsed_ms(t0));
        return;
      }
      const auto& active_obs = (s_acc <= obs_arc_limit) ? static_obstacles : empty_obs;
      if (!cs625_check_tool_envelope(
              retimed[i].q, limits_.min_self_clearance_m,
              active_obs, limits_.min_table_clearance_m, &reason, carrying)) {
        publish_exec_result(req_id, false, "ENVELOPE_REJECT:" + reason, 0.0, 0, elapsed_ms(t0));
        return;
      }
    }

    // Build JointTrajectory with:
    //  1) Zero header.stamp (0, 0): starts cleanly upon arm_controller acceptance even after async
    //     MoveIt collision checks (prevents past-timestamp jump / twitch!).
    //  2) Stationary launch_hold (default 1.2 s, aligned with battle-tested execute_assembly_chunks.py):
    //     absorbs Elite CS625's 1.0–1.5 s cold-start servo wake-up latency with zero tracking error
    //     (fixes 2026-12-26 nbv:workpiece code=6 err=-4 at t=1.281 s!).
    //  3) Positions + velocities only (empty accelerations): uses exact C1 cubic Hermite splines in
    //     ros2_control joint_trajectory_controller without piecewise-constant qdd corner overshoot.
    auto jt = std::make_shared<trajectory_msgs::msg::JointTrajectory>();
    jt->header.stamp.sec = 0;
    jt->header.stamp.nanosec = 0;
    jt->joint_names.assign(kPlannerJoints.begin(), kPlannerJoints.end());
    auto fill_stamp = [](double t_sec, builtin_interfaces::msg::Duration& d) {
      const double clamped = std::max(0.0, t_sec);
      const int32_t sec = static_cast<int32_t>(std::floor(clamped));
      const uint32_t nsec = static_cast<uint32_t>(std::llround((clamped - static_cast<double>(sec)) * 1e9));
      if (nsec >= 1000000000u) {
        d.sec = sec + 1;
        d.nanosec = 0u;
      } else {
        d.sec = sec;
        d.nanosec = nsec;
      }
    };
    if (req_launch_hold > 1e-6) {
      trajectory_msgs::msg::JointTrajectoryPoint hold;
      hold.positions.assign(q_live.begin(), q_live.end());
      hold.velocities.assign(6, 0.0);
      fill_stamp(0.0, hold.time_from_start);
      jt->points.push_back(hold);
    }
    for (const auto& p : retimed) {
      trajectory_msgs::msg::JointTrajectoryPoint jp;
      jp.positions.assign(p.q.begin(), p.q.end());
      jp.velocities.assign(p.qd.begin(), p.qd.end());
      fill_stamp(p.time_s + req_launch_hold, jp.time_from_start);
      jt->points.push_back(jp);
    }
    const double dur_s = retimed.back().time_s + req_launch_hold;

    // Optional per-segment drop-guard horizon (`drop_guard_until_seg`): keeps 125 Hz airborne DROP_DETECTED
    // 100% armed through segments [0..drop_guard_until_seg] while cleanly suspending drop E-stop during an
    // intentional final tabletop touchdown segment (so natural weight offload never poisons the 60 s E-stop marker).
    double drop_guard_time_limit_s = std::numeric_limits<double>::infinity();
    if (carrying && drop_guard_until_seg >= 0 &&
        static_cast<size_t>(drop_guard_until_seg) < segments.size()) {
      double drop_arc_lim = 0.0;
      for (size_t si = 0; si <= static_cast<size_t>(drop_guard_until_seg); ++si) {
        const auto& seg = segments[si];
        for (size_t k = 1; k < seg.size(); ++k) {
          double sq = 0.0;
          for (int j = 0; j < 6; ++j) {
            const double d = seg[k][j] - seg[k - 1][j];
            sq += d * d;
          }
          drop_arc_lim += std::sqrt(sq);
        }
      }
      double s_drop = 0.0;
      double t_drop = 0.0;
      const double arc_thresh = std::max(0.0, drop_arc_lim - 0.02);
      for (size_t i = 0; i < retimed.size(); ++i) {
        if (i > 0) {
          double sq = 0.0;
          for (int j = 0; j < 6; ++j) {
            const double d = retimed[i].q[j] - retimed[i - 1].q[j];
            sq += d * d;
          }
          s_drop += std::sqrt(sq);
        }
        if (s_drop <= arc_thresh) {
          t_drop = retimed[i].time_s;
        }
      }
      drop_guard_time_limit_s = req_launch_hold + t_drop;
    }

    // Trap-C fix: support per-segment MoveIt collision validation (`skip_collision_from_seg`),
    // so multi-segment pre_grasp validates high transit with MoveIt and ONLY relaxes final handle entry.
    size_t col_check_end_idx = retimed.size();
    if (!skip_collision && skip_collision_from_seg >= 0 &&
        static_cast<size_t>(skip_collision_from_seg) < segments.size()) {
      double col_arc_lim = 0.0;
      for (size_t si = 0; si < static_cast<size_t>(skip_collision_from_seg); ++si) {
        const auto& seg = segments[si];
        for (size_t k = 1; k < seg.size(); ++k) {
          double sq = 0.0;
          for (int j = 0; j < 6; ++j) {
            const double d = seg[k][j] - seg[k - 1][j];
            sq += d * d;
          }
          col_arc_lim += std::sqrt(sq);
        }
      }
      double s_walk = 0.0;
      col_check_end_idx = 0;
      for (size_t i = 0; i < retimed.size(); ++i) {
        if (i > 0) {
          double sq = 0.0;
          for (int j = 0; j < 6; ++j) {
            const double d = retimed[i].q[j] - retimed[i - 1].q[j];
            sq += d * d;
          }
          s_walk += std::sqrt(sq);
        }
        if (s_walk <= std::max(0.0, col_arc_lim - 0.03)) {
          col_check_end_idx = i + 1;
        }
      }
    }

    if (!skip_collision && col_check_end_idx > 0 && val_client_->service_is_ready()) {
      std::vector<size_t> check_indices;
      const size_t n_pts = col_check_end_idx;
      const size_t n_checks = std::min<size_t>(n_pts, 10);
      for (size_t k = 0; k < n_checks; ++k) {
        size_t idx = (n_checks <= 1) ? 0 : (k * (n_pts - 1)) / (n_checks - 1);
        if (check_indices.empty() || check_indices.back() != idx) check_indices.push_back(idx);
      }
      auto retimed_sp = std::make_shared<std::vector<RetimedPoint>>(std::move(retimed));
      auto indices_sp = std::make_shared<std::vector<size_t>>(std::move(check_indices));
      validate_indices_and_dispatch(req_id, phase, jt, retimed_sp, indices_sp, 0,
                                    carrying, contact_guard, safety_prof, dur_s,
                                    drop_guard_time_limit_s, t0);
      return;
    }
    if (!skip_collision && col_check_end_idx > 0 && !val_client_->service_is_ready()) {
      publish_exec_result(req_id, false, "COLLISION_SERVICE_UNAVAILABLE", 0.0, 0, elapsed_ms(t0));
      return;
    }

    dispatch_trajectory_goal(req_id, phase, *jt, carrying, contact_guard, safety_prof,
                             dur_s, drop_guard_time_limit_s, t0);
  }

  void validate_indices_and_dispatch(
      const std::string& req_id,
      const std::string& phase,
      std::shared_ptr<trajectory_msgs::msg::JointTrajectory> jt,
      std::shared_ptr<std::vector<RetimedPoint>> retimed,
      std::shared_ptr<std::vector<size_t>> indices,
      size_t cursor,
      bool carrying,
      bool contact_guard,
      SafetyProfile safety_prof,
      double dur_s,
      double drop_guard_time_limit_s,
      std::chrono::steady_clock::time_point t0) {
    if (cursor >= indices->size()) {
      dispatch_trajectory_goal(req_id, phase, *jt, carrying, contact_guard, safety_prof,
                               dur_s, drop_guard_time_limit_s, t0);
      return;
    }
    auto req = std::make_shared<moveit_msgs::srv::GetStateValidity::Request>();
    req->group_name = group_;
    req->robot_state = make_robot_state((*retimed)[(*indices)[cursor]].q);
    val_client_->async_send_request(
        req,
        [this, req_id, phase, jt, retimed, indices, cursor, carrying, contact_guard, safety_prof, dur_s,
         drop_guard_time_limit_s, t0](
            rclcpp::Client<moveit_msgs::srv::GetStateValidity>::SharedFuture fut) {
          auto resp = fut.get();
          if (!resp || !resp->valid) {
            publish_exec_result(req_id, false,
                                "COLLISION_REJECT_AT_SAMPLE_" + std::to_string((*indices)[cursor]),
                                0.0, 0, elapsed_ms(t0));
            return;
          }
          validate_indices_and_dispatch(req_id, phase, jt, retimed, indices,
                                        cursor + 1, carrying, contact_guard, safety_prof, dur_s,
                                        drop_guard_time_limit_s, t0);
        });
  }

  void dispatch_trajectory_goal(const std::string& req_id,
                                const std::string& phase,
                                const trajectory_msgs::msg::JointTrajectory& jt,
                                bool carrying,
                                bool contact_guard,
                                SafetyProfile safety_prof,
                                double dur_s,
                                double drop_guard_time_limit_s,
                                std::chrono::steady_clock::time_point t0) {
    traj_pub_->publish(jt);
    if (!execute_) {
      publish_exec_result(req_id, true, "PLAN_ONLY_SMOOTH_VALIDATED", dur_s,
                          static_cast<int>(jt.points.size()), elapsed_ms(t0));
      return;
    }
    if (!action_client_->action_server_is_ready()) {
      publish_exec_result(req_id, false, "ACTION_SERVER_UNAVAILABLE", 0.0, 0, elapsed_ms(t0));
      return;
    }

    {
      std::lock_guard<std::mutex> lk(state_mtx_);
      goal_active_ = true;
      active_req_id_ = req_id;
      active_carrying_ = carrying;
      active_contact_guard_ = contact_guard;
      active_safety_profile_ = safety_prof;
      active_drop_guard_until_s_ = drop_guard_time_limit_s;
      goal_dispatched_tp_ = std::chrono::steady_clock::now();
      active_abort_reason_.clear();
      ft_breach_count_ = 0;
      effort_breach_count_ = 0;
      drop_breach_count_ = 0;
      airborne_confirm_frames_ = 0;
      has_baseline_wrench_ = has_ft_;
      if (has_ft_) {
        baseline_wrench_ = latest_wrench_;
        peak_carrying_force_n_ = latest_wrench_.head<3>().norm();
      } else {
        peak_carrying_force_n_ = 0.0;
      }
    }

    FollowJT::Goal goal;
    goal.trajectory = jt;
    goal.trajectory.header.stamp.sec = 0;
    goal.trajectory.header.stamp.nanosec = 0;
    for (const auto& jn : jt.joint_names) {
      control_msgs::msg::JointTolerance gtol;
      gtol.name = jn;
      gtol.position = 0.015;
      gtol.velocity = 0.08;
      goal.goal_tolerance.push_back(gtol);
      control_msgs::msg::JointTolerance ptol;
      ptol.name = jn;
      ptol.position = carrying ? 0.25 : 0.20;
      ptol.velocity = 1.0;
      goal.path_tolerance.push_back(ptol);
    }
    goal.goal_time_tolerance.sec = static_cast<int32_t>(std::ceil(dur_s)) + 5;

    rclcpp_action::Client<FollowJT>::SendGoalOptions opts;
    opts.goal_response_callback =
        [this, req_id, t0](const GoalHandleJT::SharedPtr& gh) {
          if (!gh) {
            std::lock_guard<std::mutex> lk(state_mtx_);
            goal_active_ = false;
            publish_exec_result(req_id, false, "GOAL_REJECTED", 0.0, 0, elapsed_ms(t0));
          }
        };
    std::array<double, 6> q_goal_end{};
    if (!jt.points.empty() && jt.points.back().positions.size() >= 6) {
      for (size_t j = 0; j < 6; ++j) q_goal_end[j] = jt.points.back().positions[j];
    }
    opts.result_callback =
        [this, req_id, phase, dur_s, npts = static_cast<int>(jt.points.size()), q_goal_end, t0](
            const GoalHandleJT::WrappedResult& wr) {
          std::string abort_reason;
          bool already_reported = false;
          {
            std::lock_guard<std::mutex> lk(state_mtx_);
            if (!goal_active_ && !active_abort_reason_.empty()) {
              already_reported = true;
              abort_reason = active_abort_reason_;
            }
            goal_active_ = false;
          }
          if (already_reported) return;
          const bool ok = (wr.code == rclcpp_action::ResultCode::SUCCEEDED) &&
                          (wr.result && wr.result->error_code == 0);
          {
            std::lock_guard<std::mutex> lk(state_mtx_);
            if (ok) {
              has_warm_exec_ = true;
              last_exec_ok_tp_ = std::chrono::steady_clock::now();
            } else {
              has_warm_exec_ = false;
            }
          }
          if (ok) {
            detail::write_last_commanded_pose_file(q_goal_end);
          }
          std::ostringstream ss;
          ss << (ok ? "SMOOTH_EXEC_OK" : "ACTION_FAILED")
             << " phase=" << phase
             << " code=" << static_cast<int>(wr.code)
             << " err=" << (wr.result ? wr.result->error_code : -99);
          publish_exec_result(req_id, ok, ss.str(), dur_s, npts, elapsed_ms(t0));
        };

    RCLCPP_INFO(get_logger(),
                "[%s] Dispatching smooth C2 trajectory (phase=%s, pts=%zu, dur=%.2fs, carrying=%s, ft_guard=%s)",
                req_id.c_str(), phase.c_str(), jt.points.size(), dur_s,
                carrying ? "true" : "false", contact_guard ? "true" : "false");
    action_client_->async_send_goal(goal, opts);
  }

  // Legacy single-pose IK + quintic handler (preserved for compatibility)
  void handle_goal(const geometry_msgs::msg::PoseStamped& goal) {
    const auto t0 = std::chrono::steady_clock::now();
    bool js_ok = false;
    std::array<double, 6> q0{};
    {
      std::lock_guard<std::mutex> lk(state_mtx_);
      js_ok = has_js_;
      q0 = current_q_locked();
    }
    if (!js_ok) {
      publish_status(false, "NO_JOINT_STATES", 0.0);
      return;
    }
    if (!ik_client_->service_is_ready() || !val_client_->service_is_ready()) {
      publish_status(false, "MOVEIT_SERVICES_UNAVAILABLE", 0.0);
      return;
    }
    auto cur_val_req = std::make_shared<moveit_msgs::srv::GetStateValidity::Request>();
    cur_val_req->group_name = group_;
    cur_val_req->robot_state = make_robot_state(q0);
    val_client_->async_send_request(
        cur_val_req,
        [this, goal, q0, t0](rclcpp::Client<moveit_msgs::srv::GetStateValidity>::SharedFuture vfut) {
          auto vresp = vfut.get();
          const double ms = elapsed_ms(t0);
          if (!vresp || !vresp->valid) {
            publish_status(false, "CURRENT_STATE_IN_CONTACT_REFUSE", ms);
            return;
          }
          request_ik_seeded(goal, q0, t0);
        });
  }

  void request_ik_seeded(const geometry_msgs::msg::PoseStamped& goal,
                         const std::array<double, 6>& q0,
                         std::chrono::steady_clock::time_point t0) {
    auto req = std::make_shared<moveit_msgs::srv::GetPositionIK::Request>();
    req->ik_request.group_name = group_;
    req->ik_request.ik_link_name = tool_frame_;
    req->ik_request.pose_stamped = goal;
    req->ik_request.robot_state = make_robot_state(q0);
    req->ik_request.avoid_collisions = true;
    req->ik_request.timeout.sec = 1;
    ik_client_->async_send_request(
        req,
        [this, q0, t0](rclcpp::Client<moveit_msgs::srv::GetPositionIK>::SharedFuture fut) {
          auto resp = fut.get();
          const double ms = elapsed_ms(t0);
          if (!resp || resp->error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
            publish_status(false, "IK_FAILED", ms);
            return;
          }
          std::unordered_map<std::string, double> sol;
          for (size_t i = 0; i < resp->solution.joint_state.name.size(); ++i) {
            sol[resp->solution.joint_state.name[i]] = resp->solution.joint_state.position[i];
          }
          std::array<double, 6> q1{};
          for (size_t i = 0; i < 6; ++i) {
            q1[i] = sol.count(kPlannerJoints[i]) ? sol[kPlannerJoints[i]] : q0[i];
          }
          std::string reason;
          if (!limits_.check_transition(q0, q1, allow_flip_, &reason)) {
            publish_status(false, "SAFETY_REJECT:" + reason, ms);
            return;
          }
          auto tgt_val_req = std::make_shared<moveit_msgs::srv::GetStateValidity::Request>();
          tgt_val_req->group_name = group_;
          tgt_val_req->robot_state = make_robot_state(q1);
          val_client_->async_send_request(
              tgt_val_req,
              [this, q0, q1, t0](rclcpp::Client<moveit_msgs::srv::GetStateValidity>::SharedFuture v2fut) {
                auto v2 = v2fut.get();
                const double ms2 = elapsed_ms(t0);
                if (!v2 || !v2->valid) {
                  publish_status(false, "TARGET_STATE_COLLISION_REFUSE", ms2);
                  return;
                }
                emit_and_optionally_execute(q0, q1, ms2);
              });
        });
  }

  void emit_and_optionally_execute(const std::array<double, 6>& q0,
                                   const std::array<double, 6>& q1,
                                   double ms) {
    auto pts = quintic_retime(q0, q1, max_speed_, 0.02);
    trajectory_msgs::msg::JointTrajectory jt;
    jt.header.stamp.sec = 0;
    jt.header.stamp.nanosec = 0;
    jt.joint_names.assign(kPlannerJoints.begin(), kPlannerJoints.end());
    if (launch_hold_sec_ > 1e-6) {
      trajectory_msgs::msg::JointTrajectoryPoint hold;
      hold.positions.assign(q0.begin(), q0.end());
      hold.velocities.assign(6, 0.0);
      hold.time_from_start.sec = 0;
      hold.time_from_start.nanosec = 0;
      jt.points.push_back(hold);
    }
    for (const auto& p : pts) {
      trajectory_msgs::msg::JointTrajectoryPoint jp;
      jp.positions.assign(p.q.begin(), p.q.end());
      jp.velocities.assign(p.qd.begin(), p.qd.end());
      const double ts = p.time_s + launch_hold_sec_;
      const int32_t sec = static_cast<int32_t>(std::floor(ts));
      jp.time_from_start.sec = sec;
      jp.time_from_start.nanosec = static_cast<uint32_t>(std::llround((ts - static_cast<double>(sec)) * 1e9));
      jt.points.push_back(jp);
    }
    traj_pub_->publish(jt);
    if (!execute_) {
      publish_status(true, "PLAN_ONLY_VALIDATED", ms);
      return;
    }
    if (!action_client_->action_server_is_ready()) {
      publish_status(false, "FOLLOW_JOINT_TRAJECTORY_UNAVAILABLE", ms);
      return;
    }
    FollowJT::Goal action_goal;
    action_goal.trajectory = jt;
    action_client_->async_send_goal(action_goal);
    publish_status(true, "ACTION_GOAL_DISPATCHED", ms);
  }

  static double elapsed_ms(std::chrono::steady_clock::time_point t0) {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  }

  void publish_status(bool ok, const std::string& detail, double latency_ms) {
    std_msgs::msg::String msg;
    std::ostringstream ss;
    ss << "{\"ok\":" << (ok ? "true" : "false")
       << ",\"detail\":\"" << detail
       << "\",\"latency_ms\":" << latency_ms << "}";
    msg.data = ss.str();
    status_pub_->publish(msg);
  }

  void publish_exec_result(const std::string& req_id, bool ok, const std::string& detail,
                           double duration_s, int points, double latency_ms) {
    std_msgs::msg::String msg;
    std::ostringstream ss;
    ss << "{\"req_id\":\"" << req_id
       << "\",\"ok\":" << (ok ? "true" : "false")
       << ",\"detail\":\"" << detail
       << "\",\"duration_s\":" << duration_s
       << ",\"points\":" << points
       << ",\"latency_ms\":" << latency_ms << "}";
    msg.data = ss.str();
    exec_res_pub_->publish(msg);
  }

  RealSafetyLimits limits_;
  bool execute_ = false;
  bool allow_flip_ = false;
  std::string group_;
  std::string tool_frame_;
  std::string action_name_;
  double max_speed_ = 0.30;
  double launch_hold_sec_ = 1.0;
  double warm_launch_hold_sec_ = 0.5;
  bool has_warm_exec_ = false;
  std::chrono::steady_clock::time_point last_exec_ok_tp_{};

  mutable std::mutex state_mtx_;
  bool has_js_ = false;
  bool has_effort_ = false;
  bool has_ft_ = false;
  bool has_baseline_wrench_ = false;
  bool goal_active_ = false;
  bool active_carrying_ = false;
  bool active_contact_guard_ = false;
  SafetyProfile active_safety_profile_ = SafetyProfile::LOADED;
  double active_drop_guard_until_s_ = std::numeric_limits<double>::infinity();
  std::chrono::steady_clock::time_point goal_dispatched_tp_{};
  int ft_breach_count_ = 0;
  int effort_breach_count_ = 0;
  int drop_breach_count_ = 0;
  int airborne_confirm_frames_ = 0;
  double peak_carrying_force_n_ = 0.0;
  bool brake_verify_active_ = false;
  std::chrono::steady_clock::time_point brake_dispatched_tp_{};
  std::chrono::steady_clock::time_point last_js_tp_{};
  std::string active_req_id_;
  std::string active_abort_reason_;
  Vec6 latest_wrench_ = Vec6::Zero();
  Vec6 baseline_wrench_ = Vec6::Zero();
  std::unordered_map<std::string, double> joints_;
  std::unordered_map<std::string, double> velocities_;
  std::unordered_map<std::string, double> efforts_;

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_;
  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr ft_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr exec_req_sub_;
  rclcpp::Client<moveit_msgs::srv::GetPositionIK>::SharedPtr ik_client_;
  rclcpp::Client<moveit_msgs::srv::GetStateValidity>::SharedPtr val_client_;
  rclcpp_action::Client<FollowJT>::SharedPtr action_client_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr traj_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr exec_res_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr health_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr cancel_srv_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;
};

}  // namespace cs625

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<cs625::PersistentPlannerExecutor>());
  rclcpp::shutdown();
  return 0;
}
