#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <sstream>
#include <string>

#include "cs625_sensor_adapter/kwr75_protocol.hpp"

namespace cs625 {

/**
 * Production C++17 1 kHz KWR75 Six-Axis FT Driver & Online TF2 Gravity Compensator.
 *
 * - Real POSIX termios RS485 serial reader (460800 8N1, continuous stream 0x48 0xAA 0x0D 0x0A,
 *   clean stop 0x43 0xAA 0x0D 0x0A on shutdown); falls back to mock ONLY when port:="mock".
 * - Live tf2_ros::Buffer lookup of base_link -> ft_sensor for orientation-accurate online gravity comp.
 * - Publishes /ft_sensor/wrench, /ft_sensor/wrench_compensated, and /ft_sensor/diagnostics JSON.
 * - Services: /ft_sensor/tare (Trigger) and /ft_sensor/set_carrying (SetBool: empty vs 9.85 kg workpiece).
 */
class Kwr75RtDriverNode : public rclcpp::Node {
 public:
  Kwr75RtDriverNode() : Node("kwr75_rt_driver_node") {
    declare_parameter<std::string>("port", "mock");          // e.g. "/dev/ttyUSB0" on real hardware
    declare_parameter<int>("baud", 460800);
    declare_parameter<double>("rate_hz", 1000.0);
    declare_parameter<bool>("raw_is_kgf", false);            // Verified 2026-12-15: sensor outputs N/Nm directly
    declare_parameter<double>("tool_mass_kg", 5.897);
    declare_parameter<double>("workpiece_mass_kg", 9.850);
    declare_parameter<std::string>("base_frame", "base_link");
    declare_parameter<std::string>("sensor_frame", "ft_sensor");

    port_ = get_parameter("port").as_string();
    baud_ = get_parameter("baud").as_int();
    rate_hz_ = std::clamp(get_parameter("rate_hz").as_double(), 50.0, 1000.0);
    raw_is_kgf_ = get_parameter("raw_is_kgf").as_bool();
    tool_mass_kg_ = get_parameter("tool_mass_kg").as_double();
    workpiece_mass_kg_ = get_parameter("workpiece_mass_kg").as_double();
    base_frame_ = get_parameter("base_frame").as_string();
    sensor_frame_ = get_parameter("sensor_frame").as_string();

    parser_ = Kwr75FrameParser(raw_is_kgf_);
    filter_.configure(tool_mass_kg_, Eigen::Vector3d(0.0035, 0.0017, 0.0685), 0.20);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    if (port_ != "mock") {
      if (!open_serial(port_, baud_)) {
        RCLCPP_ERROR(get_logger(), "Failed to open KWR75 serial port %s @ %d baud (check permissions/usbipd)",
                     port_.c_str(), baud_);
      }
    }

    pub_raw_ = create_publisher<geometry_msgs::msg::WrenchStamped>("/ft_sensor/wrench", rclcpp::SensorDataQoS());
    pub_comp_ = create_publisher<geometry_msgs::msg::WrenchStamped>("/ft_sensor/wrench_compensated", rclcpp::SensorDataQoS());
    pub_diag_ = create_publisher<std_msgs::msg::String>("/ft_sensor/diagnostics", 10);

    tare_srv_ = create_service<std_srvs::srv::Trigger>(
        "/ft_sensor/tare",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          filter_.tare(last_raw_, lookup_sensor_rot());
          res->success = true;
          res->message = "kwr75_tared_with_live_tf";
        });

    payload_srv_ = create_service<std_srvs::srv::SetBool>(
        "/ft_sensor/set_carrying",
        [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
               std::shared_ptr<std_srvs::srv::SetBool::Response> res) {
          if (req->data) {
            filter_.set_payload(tool_mass_kg_ + workpiece_mass_kg_, Eigen::Vector3d(-0.048, 0.001, 0.111));
            res->message = "payload_set_workpiece_15.747kg";
          } else {
            filter_.set_payload(tool_mass_kg_, Eigen::Vector3d(0.0035, 0.0017, 0.0685));
            res->message = "payload_set_empty_5.897kg";
          }
          res->success = true;
        });

    t_diag_ = now().seconds();
    const auto period = std::chrono::duration<double>(1.0 / rate_hz_);
    timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        [this]() { tick(); });

    RCLCPP_INFO(get_logger(),
                "C++17 Kwr75RtDriverNode live at %.0f Hz (port=%s, serial_open=%s, raw_is_kgf=%s)",
                rate_hz_, port_.c_str(), serial_fd_ >= 0 ? "true" : "false",
                raw_is_kgf_ ? "true" : "false");
  }

  ~Kwr75RtDriverNode() override {
    if (serial_fd_ >= 0) {
      ssize_t ignored = ::write(serial_fd_, kKwr75CmdStop.data(), kKwr75CmdStop.size());
      (void)ignored;
      ::close(serial_fd_);
      serial_fd_ = -1;
    }
  }

 private:
  bool open_serial(const std::string& dev, int baud) {
    int fd = ::open(dev.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) return false;
    struct termios tty{};
    if (::tcgetattr(fd, &tty) != 0) {
      ::close(fd);
      return false;
    }
    ::cfmakeraw(&tty);
    speed_t spd = B460800;
    if (baud == 115200) spd = B115200;
    else if (baud == 230400) spd = B230400;
    ::cfsetispeed(&tty, spd);
    ::cfsetospeed(&tty, spd);
    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~PARENB;
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 0;
    if (::tcsetattr(fd, TCSANOW, &tty) != 0) {
      ::close(fd);
      return false;
    }
    ::tcflush(fd, TCIOFLUSH);
    ssize_t wr = ::write(fd, kKwr75CmdStream.data(), kKwr75CmdStream.size());
    (void)wr;
    serial_fd_ = fd;
    return true;
  }

  Eigen::Matrix3d lookup_sensor_rot() {
    try {
      auto tf = tf_buffer_->lookupTransform(base_frame_, sensor_frame_, tf2::TimePointZero);
      Eigen::Quaterniond q(tf.transform.rotation.w, tf.transform.rotation.x,
                           tf.transform.rotation.y, tf.transform.rotation.z);
      last_R_bs_ = q.normalized().toRotationMatrix();
      tf_ok_ = true;
    } catch (...) {
      // Keep last valid orientation (or Identity before TF starts)
    }
    return last_R_bs_;
  }

  void publish_wrench(const Eigen::Matrix<double, 6, 1>& raw, const Eigen::Matrix3d& R_bs) {
    const auto comp = filter_.filter(raw, R_bs);
    const auto stamp = now();
    auto fill = [&](const Eigen::Matrix<double, 6, 1>& v) {
      geometry_msgs::msg::WrenchStamped msg;
      msg.header.stamp = stamp;
      msg.header.frame_id = sensor_frame_;
      msg.wrench.force.x = v[0]; msg.wrench.force.y = v[1]; msg.wrench.force.z = v[2];
      msg.wrench.torque.x = v[3]; msg.wrench.torque.y = v[4]; msg.wrench.torque.z = v[5];
      return msg;
    };
    pub_raw_->publish(fill(raw));
    pub_comp_->publish(fill(comp));
    ++frames_window_;
  }

  void tick() {
    const Eigen::Matrix3d R_bs = lookup_sensor_rot();
    if (serial_fd_ >= 0) {
      uint8_t buf[512];
      ssize_t n = ::read(serial_fd_, buf, sizeof(buf));
      if (n > 0) {
        auto frames = parser_.feed(buf, static_cast<size_t>(n));
        for (const auto& f : frames) {
          last_raw_ = f.wrench;
          publish_wrench(last_raw_, R_bs);
        }
      }
    } else if (port_ == "mock") {
      // Explicit offline mock mode: synthesize exact gravity load at current TF orientation
      last_raw_ = filter_.predict_gravity(R_bs);
      publish_wrench(last_raw_, R_bs);
    }

    const double t_now = now().seconds();
    if (t_now - t_diag_ >= 0.5) {
      const double meas_hz = static_cast<double>(frames_window_) / std::max(t_now - t_diag_, 1e-3);
      frames_window_ = 0;
      t_diag_ = t_now;
      std::ostringstream ss;
      ss << "{\"ok\":" << ((serial_fd_ >= 0 || port_ == "mock") ? "true" : "false")
         << ",\"port\":\"" << port_
         << "\",\"baud\":" << baud_
         << ",\"rate_hz\":" << meas_hz
         << ",\"frames\":" << parser_.good_frames()
         << ",\"bad\":" << parser_.bad_frames()
         << ",\"resyncs\":" << parser_.resyncs()
         << ",\"tf_ok\":" << (tf_ok_ ? "true" : "false")
         << ",\"tared\":" << (filter_.is_tared() ? "true" : "false")
         << ",\"mass_kg\":" << filter_.mass_kg() << "}";
      std_msgs::msg::String dmsg;
      dmsg.data = ss.str();
      pub_diag_->publish(dmsg);
    }
  }

  std::string port_;
  int baud_ = 460800;
  int serial_fd_ = -1;
  double rate_hz_ = 1000.0;
  bool raw_is_kgf_ = false;
  double tool_mass_kg_ = 5.897;
  double workpiece_mass_kg_ = 9.850;
  std::string base_frame_;
  std::string sensor_frame_;
  bool tf_ok_ = false;
  double t_diag_ = 0.0;
  uint64_t frames_window_ = 0;

  Kwr75FrameParser parser_;
  Kwr75GravityFilter filter_;
  Eigen::Matrix3d last_R_bs_ = Eigen::Matrix3d::Identity();
  Eigen::Matrix<double, 6, 1> last_raw_ = Eigen::Matrix<double, 6, 1>::Zero();

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr pub_raw_;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr pub_comp_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_diag_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr tare_srv_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr payload_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace cs625

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<cs625::Kwr75RtDriverNode>());
  rclcpp::shutdown();
  return 0;
}
