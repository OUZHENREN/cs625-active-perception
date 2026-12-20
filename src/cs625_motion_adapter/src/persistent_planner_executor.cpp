#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <moveit_msgs/srv/get_position_ik.hpp>
#include <moveit_msgs/srv/get_state_validity.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

#include <array>
#include <chrono>
#include <memory>
#include <sstream>
#include <string>
#include <unordered_map>

#include "cs625_motion_adapter/admittance_math.hpp"

namespace cs625 {

static const std::array<std::string, 6> kPlannerJoints = {
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"};

/**
 * Production C++17 Persistent MoveIt Planner & Continuous Quintic Retiming Executor.
 *
 * Safety contract (never bypass):
 *   1. Checks CURRENT state validity via /check_state_validity BEFORE planning (refuses if in contact!).
 *   2. Seeds /compute_ik with live current joints q0 to stay on the nearest continuous IK branch.
 *   3. Validates target state against RealSafetyLimits::check_transition (anti-flip, elbow branch, joint limits)
 *      AND /check_state_validity.
 *   4. Retimes as one smooth continuous C2 quintic trajectory (no 25-deg free-space chunking).
 *   5. Only sends FollowJointTrajectory action goal when execute:=true.
 */
class PersistentPlannerExecutor : public rclcpp::Node {
 public:
  using FollowJT = control_msgs::action::FollowJointTrajectory;

  PersistentPlannerExecutor() : Node("cs625_persistent_planner_executor") {
    declare_parameter<bool>("execute", false);
    declare_parameter<bool>("allow_flip", false);
    declare_parameter<std::string>("planning_group", "cs625_arm");
    declare_parameter<std::string>("tool_frame", "my_end_effector_link");
    declare_parameter<std::string>("action_name", "/scaled_joint_trajectory_controller/follow_joint_trajectory");
    declare_parameter<double>("max_joint_speed_rad_s", 0.20);

    execute_ = get_parameter("execute").as_bool();
    allow_flip_ = get_parameter("allow_flip").as_bool();
    group_ = get_parameter("planning_group").as_string();
    tool_frame_ = get_parameter("tool_frame").as_string();
    action_name_ = get_parameter("action_name").as_string();
    max_speed_ = std::clamp(get_parameter("max_joint_speed_rad_s").as_double(), 0.01, 0.70);

    js_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states", rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
          for (size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {
            joints_[msg->name[i]] = msg->position[i];
          }
          has_js_ = (joints_.size() >= 6);
        });

    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/cs625/planner/goal_pose", 10,
        [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) { handle_goal(*msg); });

    ik_client_ = create_client<moveit_msgs::srv::GetPositionIK>("/compute_ik");
    val_client_ = create_client<moveit_msgs::srv::GetStateValidity>("/check_state_validity");
    action_client_ = rclcpp_action::create_client<FollowJT>(this, action_name_);

    traj_pub_ = create_publisher<trajectory_msgs::msg::JointTrajectory>(
        "/cs625/planner/retimed_trajectory", 10);
    status_pub_ = create_publisher<std_msgs::msg::String>(
        "/cs625/planner/status", 10);

    health_srv_ = create_service<std_srvs::srv::Trigger>(
        "/cs625/planner/health",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          res->success = has_js_ && ik_client_->service_is_ready();
          res->message = res->success ? "WARM_READY" : "WAITING_JOINT_STATES_OR_MOVEIT";
        });

    RCLCPP_INFO(get_logger(),
                "C++17 PersistentPlannerExecutor warm (group=%s, tip=%s, action=%s, vmax=%.2f, execute=%s)",
                group_.c_str(), tool_frame_.c_str(), action_name_.c_str(), max_speed_,
                execute_ ? "true" : "false");
  }

 private:
  std::array<double, 6> current_q() const {
    std::array<double, 6> q{};
    for (size_t i = 0; i < 6; ++i) {
      auto it = joints_.find(kPlannerJoints[i]);
      q[i] = (it != joints_.end()) ? it->second : 0.0;
    }
    return q;
  }

  moveit_msgs::msg::RobotState make_robot_state(const std::array<double, 6>& q) const {
    moveit_msgs::msg::RobotState rs;
    rs.is_diff = false;
    rs.joint_state.name.assign(kPlannerJoints.begin(), kPlannerJoints.end());
    rs.joint_state.position.assign(q.begin(), q.end());
    return rs;
  }

  void handle_goal(const geometry_msgs::msg::PoseStamped& goal) {
    const auto t0 = std::chrono::steady_clock::now();
    if (!has_js_) {
      publish_status(false, "NO_JOINT_STATES", 0.0);
      return;
    }
    if (!ik_client_->service_is_ready() || !val_client_->service_is_ready()) {
      publish_status(false, "MOVEIT_SERVICES_UNAVAILABLE", 0.0);
      return;
    }

    const auto q0 = current_q();
    // Gate 1: Verify CURRENT robot state is collision-free before planning any motion!
    auto cur_val_req = std::make_shared<moveit_msgs::srv::GetStateValidity::Request>();
    cur_val_req->group_name = group_;
    cur_val_req->robot_state = make_robot_state(q0);

    val_client_->async_send_request(
        cur_val_req,
        [this, goal, q0, t0](rclcpp::Client<moveit_msgs::srv::GetStateValidity>::SharedFuture vfut) {
          auto vresp = vfut.get();
          const double ms = elapsed_ms(t0);
          if (!vresp->valid) {
            publish_status(false, "CURRENT_STATE_IN_CONTACT_REFUSE", ms);
            RCLCPP_ERROR(get_logger(), "REFUSE: current state reported invalid/in-contact by /check_state_validity");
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
    req->ik_request.robot_state = make_robot_state(q0);  // Seed with live q0 -> stays on nearest branch!
    req->ik_request.avoid_collisions = true;
    req->ik_request.timeout.sec = 1;

    ik_client_->async_send_request(
        req,
        [this, q0, t0](rclcpp::Client<moveit_msgs::srv::GetPositionIK>::SharedFuture fut) {
          auto resp = fut.get();
          const double ms = elapsed_ms(t0);
          if (resp->error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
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
          // Gate 2: Validate target state via /check_state_validity before publishing or executing
          auto tgt_val_req = std::make_shared<moveit_msgs::srv::GetStateValidity::Request>();
          tgt_val_req->group_name = group_;
          tgt_val_req->robot_state = make_robot_state(q1);
          val_client_->async_send_request(
              tgt_val_req,
              [this, q0, q1, t0](rclcpp::Client<moveit_msgs::srv::GetStateValidity>::SharedFuture v2fut) {
                auto v2 = v2fut.get();
                const double ms2 = elapsed_ms(t0);
                if (!v2->valid) {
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
    auto pts = quintic_retime(q0, q1, max_speed_, 0.008);
    trajectory_msgs::msg::JointTrajectory jt;
    jt.header.stamp = now();
    jt.joint_names.assign(kPlannerJoints.begin(), kPlannerJoints.end());
    for (const auto& p : pts) {
      trajectory_msgs::msg::JointTrajectoryPoint jp;
      jp.positions.assign(p.q.begin(), p.q.end());
      jp.velocities.assign(p.qd.begin(), p.qd.end());
      jp.time_from_start.sec = static_cast<int32_t>(p.time_s);
      jp.time_from_start.nanosec = static_cast<uint32_t>((p.time_s - jp.time_from_start.sec) * 1e9);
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

  RealSafetyLimits limits_;
  bool execute_ = false;
  bool allow_flip_ = false;
  bool has_js_ = false;
  std::string group_;
  std::string tool_frame_;
  std::string action_name_;
  double max_speed_ = 0.20;
  std::unordered_map<std::string, double> joints_;

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Client<moveit_msgs::srv::GetPositionIK>::SharedPtr ik_client_;
  rclcpp::Client<moveit_msgs::srv::GetStateValidity>::SharedPtr val_client_;
  rclcpp_action::Client<FollowJT>::SharedPtr action_client_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr traj_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr health_srv_;
};

}  // namespace cs625

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<cs625::PersistentPlannerExecutor>());
  rclcpp::shutdown();
  return 0;
}
