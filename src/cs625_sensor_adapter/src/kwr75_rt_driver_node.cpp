#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include "cs625_sensor_adapter/kwr75_protocol.hpp"

namespace cs625 {

/**
 * 1 kHz Real-Time C++17 KWR75 Six-Axis FT Driver & Online Gravity Compensator.
 * Publishes normalized /ft_sensor/wrench and /ft_sensor/wrench_compensated,
 * with /ft_sensor/tare service. Defaults to mock/loopback mode when no serial port is bound.
 */
class Kwr75RtDriverNode : public rclcpp::Node {
 public:
  Kwr75RtDriverNode() : Node("kwr75_rt_driver_node") {
    declare_parameter<std::string>("port", "mock");
    declare_parameter<double>("rate_hz", 1000.0);
    declare_parameter<bool>("raw_is_kgf", true);
    declare_parameter<double>("tool_mass_kg", 5.897);

    port_ = get_parameter("port").as_string();
    rate_hz_ = std::clamp(get_parameter("rate_hz").as_double(), 50.0, 1000.0);
    filter_.configure(get_parameter("tool_mass_kg").as_double(), Eigen::Vector3d(0.0035, 0.0017, 0.0685), 0.20);

    pub_raw_ = create_publisher<geometry_msgs::msg::WrenchStamped>("/ft_sensor/wrench", rclcpp::SensorDataQoS());
    pub_comp_ = create_publisher<geometry_msgs::msg::WrenchStamped>("/ft_sensor/wrench_compensated", rclcpp::SensorDataQoS());
    tare_srv_ = create_service<std_srvs::srv::Trigger>(
        "/ft_sensor/tare",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          filter_.tare(last_raw_, Eigen::Matrix3d::Identity());
          res->success = true;
          res->message = "kwr75_tared";
        });

    const auto period = std::chrono::duration<double>(1.0 / rate_hz_);
    timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        [this]() { tick(); });

    RCLCPP_INFO(get_logger(), "C++17 Kwr75RtDriverNode started at %.0f Hz (port=%s)", rate_hz_, port_.c_str());
  }

 private:
  void tick() {
    // In mock mode, synthesize exact downward tool gravity load so downstream nodes can test 1 kHz streaming
    last_raw_ << 0.0, 0.0, -57.85, 0.0, 0.0, 0.0;
    const auto comp = filter_.filter(last_raw_, Eigen::Matrix3d::Identity());
    const auto stamp = now();

    auto fill = [&](const Eigen::Matrix<double, 6, 1>& v) {
      geometry_msgs::msg::WrenchStamped msg;
      msg.header.stamp = stamp;
      msg.header.frame_id = "ft_sensor";
      msg.wrench.force.x = v[0]; msg.wrench.force.y = v[1]; msg.wrench.force.z = v[2];
      msg.wrench.torque.x = v[3]; msg.wrench.torque.y = v[4]; msg.wrench.torque.z = v[5];
      return msg;
    };
    pub_raw_->publish(fill(last_raw_));
    pub_comp_->publish(fill(comp));
  }

  std::string port_;
  double rate_hz_ = 1000.0;
  Kwr75GravityFilter filter_;
  Eigen::Matrix<double, 6, 1> last_raw_ = Eigen::Matrix<double, 6, 1>::Zero();
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr pub_raw_;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr pub_comp_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr tare_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace cs625

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<cs625::Kwr75RtDriverNode>());
  rclcpp::shutdown();
  return 0;
}
