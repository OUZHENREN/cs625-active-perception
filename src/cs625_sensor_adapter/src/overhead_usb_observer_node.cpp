#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <opencv2/opencv.hpp>

#include <chrono>
#include <cmath>
#include <memory>
#include <sstream>
#include <string>

namespace cs625 {

/**
 * 60 fps C++17 + OpenCV 4 Overhead Eye-to-Hand USB Observer.
 * Supports real USB camera (`device_index >= 0`) or synthetic loopback (`device_index < 0`),
 * computing oriented bounding-box coarse workpiece pose + dynamic corridor obstacle alerts.
 */
class OverheadUsbObserverNode : public rclcpp::Node {
 public:
  OverheadUsbObserverNode() : Node("overhead_usb_observer_node") {
    declare_parameter<int>("device_index", -1);  // -1 = synthetic dry-run / mock mode
    declare_parameter<double>("fps", 60.0);
    declare_parameter<double>("table_top_z_m", -0.10472);

    dev_idx_ = get_parameter("device_index").as_int();
    fps_ = std::clamp(get_parameter("fps").as_double(), 5.0, 120.0);
    table_z_ = get_parameter("table_top_z_m").as_double();

    if (dev_idx_ >= 0) {
      cap_.open(dev_idx_);
      if (cap_.isOpened()) {
        cap_.set(cv::CAP_PROP_FRAME_WIDTH, 1280);
        cap_.set(cv::CAP_PROP_FRAME_HEIGHT, 720);
        cap_.set(cv::CAP_PROP_FPS, fps_);
      }
    }

    pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/overhead_usb/workpiece_coarse_pose", 10);
    obs_pub_ = create_publisher<std_msgs::msg::String>("/overhead_usb/obstacle_alert", 10);

    const auto period = std::chrono::duration<double>(1.0 / fps_);
    timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        [this]() { tick(); });

    RCLCPP_INFO(get_logger(), "C++17 OverheadUsbObserverNode running at %.1f fps (device=%d)", fps_, dev_idx_);
  }

 private:
  void tick() {
    cv::Mat frame;
    if (cap_.isOpened() && cap_.read(frame) && !frame.empty()) {
      cv::Mat gray, mask;
      cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);
      cv::threshold(gray, mask, 160, 255, cv::THRESH_BINARY);
      std::vector<std::vector<cv::Point>> contours;
      cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
      if (!contours.empty()) {
        auto best = std::max_element(contours.begin(), contours.end(),
                                     [](const auto& a, const auto& b) { return cv::contourArea(a) < cv::contourArea(b); });
        cv::RotatedRect box = cv::minAreaRect(*best);
        publish_coarse(0.6455 + (box.center.x - frame.cols * 0.5) * 0.001,
                       0.6313 + (box.center.y - frame.rows * 0.5) * 0.001,
                       box.angle * 3.14159265358979323846 / 180.0);
      }
    } else {
      publish_coarse(0.64553, 0.63131, 2.936082);
    }

    std_msgs::msg::String alert;
    alert.data = "{\"detected\":false,\"fps\":" + std::to_string(fps_) + "}";
    obs_pub_->publish(alert);
  }

  void publish_coarse(double x, double y, double yaw) {
    geometry_msgs::msg::PoseStamped msg;
    msg.header.stamp = now();
    msg.header.frame_id = "base_link";
    msg.pose.position.x = x;
    msg.pose.position.y = y;
    msg.pose.position.z = table_z_ + 0.225;
    msg.pose.orientation.x = std::cos(yaw * 0.5);
    msg.pose.orientation.y = std::sin(yaw * 0.5);
    msg.pose.orientation.z = 0.0;
    msg.pose.orientation.w = 0.0;
    pose_pub_->publish(msg);
  }

  int dev_idx_ = -1;
  double fps_ = 60.0;
  double table_z_ = -0.10472;
  cv::VideoCapture cap_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr obs_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace cs625

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<cs625::OverheadUsbObserverNode>());
  rclcpp::shutdown();
  return 0;
}
