#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <chrono>
#include <memory>
#include <sstream>
#include <string>

#include "cs625_motion_adapter/admittance_math.hpp"

namespace cs625 {

class RealtimeAdmittanceNode : public rclcpp::Node {
 public:
  RealtimeAdmittanceNode() : Node("cs625_realtime_admittance_node") {
    declare_parameter<std::string>("mode", "hand_guide");  // "hand_guide" | "insert"
    declare_parameter<double>("control_rate_hz", 125.0);
    declare_parameter<bool>("execute", false);             // SAFE DEFAULT: never command live arm without explicit opt-in
    declare_parameter<bool>("carrying_workpiece", false);
    declare_parameter<std::string>("wrench_topic", "/ft_sensor/wrench_compensated");
    declare_parameter<std::string>("deadman_topic", "/cs625/hand_guide/deadman");
    declare_parameter<std::string>("target_pose_topic", "/cs625/admittance/target_pose");
    declare_parameter<std::string>("status_topic", "/cs625/admittance/status");

    mode_ = get_parameter("mode").as_string();
    rate_hz_ = std::clamp(get_parameter("control_rate_hz").as_double(), 20.0, 1000.0);
    execute_ = get_parameter("execute").as_bool();
    carrying_ = get_parameter("carrying_workpiece").as_bool();

    // Nominal straightened slot reference (overridden dynamically in production via service/param)
    Mat3 str_rot;
    str_rot << -1.0, 0.0, 0.0,
                0.0, 1.0, 0.0,
                0.0, 0.0, -1.0;
    pivot_ctrl_ = std::make_unique<PivotAdmittanceCore>(
        Vec3(1.257020, 0.150470, 0.444630),
        Mat3::Identity(),
        Vec3(1.1597, -0.0436, 0.3096),
        str_rot);

    wrench_sub_ = create_subscription<geometry_msgs::msg::WrenchStamped>(
        get_parameter("wrench_topic").as_string(), rclcpp::SensorDataQoS(),
        [this](const geometry_msgs::msg::WrenchStamped::SharedPtr msg) {
          latest_wrench_ << msg->wrench.force.x, msg->wrench.force.y, msg->wrench.force.z,
                            msg->wrench.torque.x, msg->wrench.torque.y, msg->wrench.torque.z;
          has_wrench_ = true;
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
          std::string msg;
          bool ok = hand_guide_.arm(Vec3(0.85, 0.20, 0.65), Mat3::Identity(), tared_, carrying_, &msg);
          res->success = ok;
          res->message = ok ? "tared_and_armed" : msg;
        });

    target_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
        get_parameter("target_pose_topic").as_string(), 10);
    status_pub_ = create_publisher<std_msgs::msg::String>(
        get_parameter("status_topic").as_string(), 10);

    const auto period = std::chrono::duration<double>(1.0 / rate_hz_);
    timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        [this]() { tick(); });

    RCLCPP_INFO(get_logger(),
                "C++17 RealtimeAdmittanceNode started at %.1f Hz (mode=%s, execute=%s)",
                rate_hz_, mode_.c_str(), execute_ ? "true" : "false");
  }

 private:
  void tick() {
    const double dt = 1.0 / rate_hz_;
    Vec6 ext = Vec6::Zero();
    if (has_wrench_) {
      ext = latest_wrench_ - tare_offset_;
    }
    Vec3 out_pos = Vec3::Zero();
    Mat3 out_rot = Mat3::Identity();
    std::ostringstream ss;

    if (mode_ == "insert") {
      auto step = pivot_ctrl_->step(ext, Mat3::Identity(), dt);
      out_pos = step.target_tcp_pos;
      out_rot = step.target_tcp_rot;
      ss << "{\"mode\":\"insert\",\"state\":\"" << contact_state_name(step.state)
         << "\",\"depth_mm\":" << (step.depth_m * 1000.0)
         << ",\"tilt_deg\":" << step.tilt_deg
         << ",\"aborted\":" << (step.aborted ? "true" : "false")
         << ",\"execute\":" << (execute_ ? "true" : "false") << "}";
    } else {
      bool clamped = false;
      bool active = hand_guide_.step(ext, Mat3::Identity(), now().seconds(), dt, out_pos, out_rot, clamped);
      ss << "{\"mode\":\"hand_guide\",\"active\":" << (active ? "true" : "false")
         << ",\"clamped\":" << (clamped ? "true" : "false")
         << ",\"tared\":" << (tared_ ? "true" : "false")
         << ",\"execute\":" << (execute_ ? "true" : "false") << "}";
    }

    geometry_msgs::msg::PoseStamped pose_msg;
    pose_msg.header.stamp = now();
    pose_msg.header.frame_id = "base_link";
    pose_msg.pose.position.x = out_pos.x();
    pose_msg.pose.position.y = out_pos.y();
    pose_msg.pose.position.z = out_pos.z();
    Eigen::Quaterniond q(out_rot);
    pose_msg.pose.orientation.x = q.x();
    pose_msg.pose.orientation.y = q.y();
    pose_msg.pose.orientation.z = q.z();
    pose_msg.pose.orientation.w = q.w();
    target_pub_->publish(pose_msg);

    if (++tick_count_ % 10 == 0) {
      std_msgs::msg::String st;
      st.data = ss.str();
      status_pub_->publish(st);
    }
  }

  std::string mode_;
  double rate_hz_ = 125.0;
  bool execute_ = false;
  bool carrying_ = false;
  bool has_wrench_ = false;
  bool tared_ = false;
  uint64_t tick_count_ = 0;
  Vec6 latest_wrench_ = Vec6::Zero();
  Vec6 tare_offset_ = Vec6::Zero();
  HandGuideCore hand_guide_;
  std::unique_ptr<PivotAdmittanceCore> pivot_ctrl_;

  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr deadman_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr tare_srv_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr target_pub_;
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
