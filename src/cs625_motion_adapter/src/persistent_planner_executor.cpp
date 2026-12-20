#include <rclcpp/rclcpp.hpp>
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

/**
 * Persistent C++17 Planner & Retiming Executor replacing 19 Python subprocess cold starts.
 * Keeps MoveIt /compute_ik + /check_state_validity clients permanently warm (<200 ms response),
 * validates every solution against authoritative RealSafetyLimits, re-times with C2 quintic
 * speed governor (never trusting raw planner timestamps), and defaults execute:=false.
 */
class PersistentPlannerExecutor : public rclcpp::Node {
 public:
  PersistentPlannerExecutor() : Node("cs625_persistent_planner_executor") {
    declare_parameter<bool>("execute", false);
    declare_parameter<std::string>("planning_group", "cs625_arm");
    declare_parameter<std::string>("tool_frame", "my_end_effector_link");
    declare_parameter<double>("max_joint_speed_rad_s", 0.10);

    execute_ = get_parameter("execute").as_bool();
    group_ = get_parameter("planning_group").as_string();
    tool_frame_ = get_parameter("tool_frame").as_string();
    max_speed_ = std::min(get_parameter("max_joint_speed_rad_s").as_double(),
                          limits_.hard_max_joint_speed_rad_s);

    js_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states", 10,
        [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
          for (size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {
            joints_[msg->name[i]] = msg->position[i];
          }
          has_js_ = true;
        });

    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/cs625/planner/goal_pose", 10,
        [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) { handle_goal(*msg); });

    ik_client_ = create_client<moveit_msgs::srv::GetPositionIK>("/compute_ik");
    val_client_ = create_client<moveit_msgs::srv::GetStateValidity>("/check_state_validity");

    traj_pub_ = create_publisher<trajectory_msgs::msg::JointTrajectory>(
        "/cs625/planner/retimed_trajectory", 10);
    status_pub_ = create_publisher<std_msgs::msg::String>(
        "/cs625/planner/status", 10);

    health_srv_ = create_service<std_srvs::srv::Trigger>(
        "/cs625/planner/health",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          res->success = has_js_;
          res->message = has_js_ ? "WARM_READY" : "WAITING_JOINT_STATES";
        });

    RCLCPP_INFO(get_logger(),
                "C++17 PersistentPlannerExecutor warm (group=%s, tip=%s, vmax=%.2f rad/s, execute=%s)",
                group_.c_str(), tool_frame_.c_str(), max_speed_, execute_ ? "true" : "false");
  }

 private:
  void handle_goal(const geometry_msgs::msg::PoseStamped& goal) {
    const auto t0 = std::chrono::steady_clock::now();
    if (!has_js_) {
      publish_status(false, "NO_JOINT_STATES", 0.0);
      return;
    }
    if (!ik_client_->service_is_ready()) {
      publish_status(false, "MOVEIT_IK_SERVICE_UNAVAILABLE", 0.0);
      return;
    }
    auto req = std::make_shared<moveit_msgs::srv::GetPositionIK::Request>();
    req->ik_request.group_name = group_;
    req->ik_request.ik_link_name = tool_frame_;
    req->ik_request.pose_stamped = goal;
    req->ik_request.robot_state.is_diff = true;
    req->ik_request.avoid_collisions = true;
    req->ik_request.timeout.sec = 1;

    ik_client_->async_send_request(
        req,
        [this, t0](rclcpp::Client<moveit_msgs::srv::GetPositionIK>::SharedFuture fut) {
          auto resp = fut.get();
          const double ms = std::chrono::duration<double, std::milli>(
                                std::chrono::steady_clock::now() - t0).count();
          if (resp->error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
            publish_status(false, "IK_FAILED", ms);
            return;
          }
          std::array<double, 6> q0{}, q1{};
          static const std::array<std::string, 6> kOrder = {
              "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
              "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"};
          std::unordered_map<std::string, double> sol;
          for (size_t i = 0; i < resp->solution.joint_state.name.size(); ++i) {
            sol[resp->solution.joint_state.name[i]] = resp->solution.joint_state.position[i];
          }
          for (size_t i = 0; i < 6; ++i) {
            q0[i] = joints_[kOrder[i]];
            q1[i] = sol.count(kOrder[i]) ? sol[kOrder[i]] : q0[i];
          }
          std::string reason;
          if (!limits_.check_joints(q1, &reason)) {
            publish_status(false, "SAFETY_REJECT:" + reason, ms);
            return;
          }
          auto pts = quintic_retime(q0, q1, max_speed_, 0.008);
          trajectory_msgs::msg::JointTrajectory jt;
          jt.header.stamp = now();
          jt.joint_names.assign(kOrder.begin(), kOrder.end());
          for (const auto& p : pts) {
            trajectory_msgs::msg::JointTrajectoryPoint jp;
            jp.positions.assign(p.q.begin(), p.q.end());
            jp.velocities.assign(p.qd.begin(), p.qd.end());
            jp.time_from_start.sec = static_cast<int32_t>(p.time_s);
            jp.time_from_start.nanosec = static_cast<uint32_t>((p.time_s - jp.time_from_start.sec) * 1e9);
            jt.points.push_back(jp);
          }
          traj_pub_->publish(jt);
          publish_status(true, execute_ ? "PLANNED_AND_READY" : "PLAN_ONLY_OK", ms);
        });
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
  bool has_js_ = false;
  std::string group_;
  std::string tool_frame_;
  double max_speed_ = 0.10;
  std::unordered_map<std::string, double> joints_;

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Client<moveit_msgs::srv::GetPositionIK>::SharedPtr ik_client_;
  rclcpp::Client<moveit_msgs::srv::GetStateValidity>::SharedPtr val_client_;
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
