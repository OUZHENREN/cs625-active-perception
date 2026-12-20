#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <chrono>
#include <cmath>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include "cs625_ap_interfaces/msg/localization_quality.hpp"
#include "cs625_target_perception/fast_cad_icp.hpp"

namespace cs625 {

/**
 * C++17 + Eigen 3.4 Fast Point-to-Plane CAD ICP Node (<150 ms per cloud).
 * Subscribes to /scene/fused_cloud (or /sensors/camera/points), registers against binary STL
 * template, and publishes both /perception/target_pose and exact 6x6 Fisher /perception/localization_quality.
 */
class FastCadIcpNode : public rclcpp::Node {
 public:
  FastCadIcpNode() : Node("fast_cad_icp_node") {
    declare_parameter<std::string>("input_cloud_topic", "/scene/fused_cloud");
    declare_parameter<std::string>("target_pose_topic", "/perception/target_pose");
    declare_parameter<std::string>("quality_topic", "/perception/localization_quality");
    declare_parameter<std::string>("planning_frame", "base_link");
    declare_parameter<std::string>("cad_stl_path", "");
    declare_parameter<double>("voxel_size_m", 0.008);

    frame_id_ = get_parameter("planning_frame").as_string();
    voxel_m_ = get_parameter("voxel_size_m").as_double();
    const auto stl = get_parameter("cad_stl_path").as_string();
    if (!stl.empty()) {
      load_binary_stl_template(stl);
    }
    if (cad_pts_.empty()) {
      build_fallback_box_template();
    }
    cad_tree_.build(cad_pts_);

    auto retained = rclcpp::QoS(1).reliable().transient_local();
    pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
        get_parameter("target_pose_topic").as_string(), 10);
    qual_pub_ = create_publisher<cs625_ap_interfaces::msg::LocalizationQuality>(
        get_parameter("quality_topic").as_string(), retained);

    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        get_parameter("input_cloud_topic").as_string(), rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) { on_cloud(*msg); });

    RCLCPP_INFO(get_logger(), "C++17 FastCadIcpNode ready (%zu template points, voxel=%.3fm)",
                cad_pts_.size(), voxel_m_);
  }

 private:
  void load_binary_stl_template(const std::string& path) {
    std::ifstream ifs(path, std::ios::binary);
    if (!ifs) return;
    char header[80];
    uint32_t n_tris = 0;
    ifs.read(header, 80);
    ifs.read(reinterpret_cast<char*>(&n_tris), 4);
    if (!ifs || n_tris == 0 || n_tris > 500000) return;

    std::vector<PointNormal> raw;
    raw.reserve(n_tris);
    for (uint32_t i = 0; i < n_tris; ++i) {
      float f[12];
      uint16_t attr = 0;
      ifs.read(reinterpret_cast<char*>(f), 48);
      ifs.read(reinterpret_cast<char*>(&attr), 2);
      if (!ifs) break;
      Eigen::Vector3d n(f[0], f[1], f[2]);
      Eigen::Vector3d v0(f[3], f[4], f[5]);
      Eigen::Vector3d v1(f[6], f[7], f[8]);
      Eigen::Vector3d v2(f[9], f[10], f[11]);
      if (n.norm() < 1e-6) n = (v1 - v0).cross(v2 - v0);
      const double nn = n.norm();
      if (nn > 1e-9) {
        raw.push_back(PointNormal{(v0 + v1 + v2) / 3.0, n / nn});
      }
    }
    cad_pts_ = voxel_downsample(raw, voxel_m_);
  }

  void build_fallback_box_template() {
    // 441 x 76 x 465 mm shielding module nominal template when no STL path is passed
    for (double x = -0.429; x <= 0.012; x += 0.025) {
      for (double z = -0.240; z <= 0.225; z += 0.025) {
        cad_pts_.push_back(PointNormal{Eigen::Vector3d(x, 0.033, z), Eigen::Vector3d(0, -1, 0)});
        cad_pts_.push_back(PointNormal{Eigen::Vector3d(x, 0.109, z), Eigen::Vector3d(0, 1, 0)});
      }
    }
  }

  void on_cloud(const sensor_msgs::msg::PointCloud2& msg) {
    const auto t0 = std::chrono::steady_clock::now();
    std::vector<PointNormal> raw;
    raw.reserve(static_cast<size_t>(msg.width) * msg.height);
    try {
      sensor_msgs::PointCloud2ConstIterator<float> ix(msg, "x"), iy(msg, "y"), iz(msg, "z");
      for (; ix != ix.end(); ++ix, ++iy, ++iz) {
        if (std::isfinite(*ix) && std::isfinite(*iy) && std::isfinite(*iz)) {
          raw.push_back(PointNormal{Eigen::Vector3d(*ix, *iy, *iz), Eigen::Vector3d(0, 0, 1)});
        }
      }
    } catch (...) {
      return;
    }
    auto obs = voxel_downsample(raw, voxel_m_);
    auto res = run_fast_cad_icp(obs, cad_pts_, cad_tree_, T_est_, 0.06, 20, 0.005);
    if (!res.converged) return;
    T_est_ = res.T_world_cad;

    const auto stamp = now();
    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = stamp;
    pose.header.frame_id = frame_id_;
    pose.pose.position.x = T_est_(0, 3);
    pose.pose.position.y = T_est_(1, 3);
    pose.pose.position.z = T_est_(2, 3);
    Eigen::Quaterniond q(T_est_.block<3, 3>(0, 0));
    pose.pose.orientation.x = q.x();
    pose.pose.orientation.y = q.y();
    pose.pose.orientation.z = q.z();
    pose.pose.orientation.w = q.w();
    pose_pub_->publish(pose);

    cs625_ap_interfaces::msg::LocalizationQuality qual;
    qual.stamp = stamp;
    qual.frame_id = frame_id_;
    qual.position.x = pose.pose.position.x;
    qual.position.y = pose.pose.position.y;
    qual.position.z = pose.pose.position.z;
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        qual.position_covariance[r * 3 + c] = res.cov_6x6(r, c);
      }
    }
    qual.uncertainty_trace = res.cov_6x6.block<3, 3>(0, 0).trace();
    qual.uncertainty_sigma_m = res.pos_sigma_mm / 1000.0;
    qual.yaw_sigma_deg = res.yaw_sigma_deg;
    qual.sample_count = static_cast<uint32_t>(res.inliers);
    qual.source = "cpp_fast_cad_icp_6dof_fisher";
    qual_pub_->publish(qual);

    const double ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - t0).count();
    RCLCPP_DEBUG(get_logger(), "ICP converged in %.1f ms (inliers=%d, yaw_sig=%.3f deg)",
                 ms, res.inliers, res.yaw_sigma_deg);
  }

  std::string frame_id_;
  double voxel_m_ = 0.008;
  std::vector<PointNormal> cad_pts_;
  KdTree3D cad_tree_;
  Eigen::Matrix4d T_est_ = Eigen::Matrix4d::Identity();

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<cs625_ap_interfaces::msg::LocalizationQuality>::SharedPtr qual_pub_;
};

}  // namespace cs625

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<cs625::FastCadIcpNode>());
  rclcpp::shutdown();
  return 0;
}
