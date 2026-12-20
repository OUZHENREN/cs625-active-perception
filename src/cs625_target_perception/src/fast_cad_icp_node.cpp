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
 * Production C++17 + Eigen 3.4 Fast Point-to-Plane CAD ICP Node (<20 ms per cloud).
 *
 * - Estimates real surface normals via local k-NN PCA (no hardcoded (0,0,1) normal stub!);
 * - Subscribes to coarse pose prior (/overhead_usb/workpiece_coarse_pose or /perception/coarse_pose);
 * - Runs two-stage coarse-to-fine Huber point-to-plane CAD ICP + exact 6x6 Fisher uncertainty,
 *   publishing /perception/target_pose and /perception/localization_quality.
 */
class FastCadIcpNode : public rclcpp::Node {
 public:
  FastCadIcpNode() : Node("fast_cad_icp_node") {
    declare_parameter<std::string>("input_cloud_topic", "/scene/fused_cloud");
    declare_parameter<std::string>("coarse_prior_topic", "/overhead_usb/workpiece_coarse_pose");
    declare_parameter<std::string>("target_pose_topic", "/perception/target_pose");
    declare_parameter<std::string>("quality_topic", "/perception/localization_quality");
    declare_parameter<std::string>("planning_frame", "base_link");
    declare_parameter<std::string>("cad_stl_path", "");
    declare_parameter<double>("voxel_size_m", 0.008);
    declare_parameter<int>("normal_knn", 12);

    frame_id_ = get_parameter("planning_frame").as_string();
    voxel_m_ = get_parameter("voxel_size_m").as_double();
    normal_knn_ = get_parameter("normal_knn").as_int();

    // Nominal real-cell workpiece prior before overhead USB or coarse measurement arrives
    T_est_ = Eigen::Matrix4d::Identity();
    T_est_.block<3, 3>(0, 0) =
        Eigen::AngleAxisd(2.936082, Eigen::Vector3d::UnitZ()).toRotationMatrix() *
        Eigen::AngleAxisd(3.14159265358979323846, Eigen::Vector3d::UnitX()).toRotationMatrix();
    T_est_.block<3, 1>(0, 3) = Eigen::Vector3d(0.64553, 0.63131, 0.12028);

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

    prior_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        get_parameter("coarse_prior_topic").as_string(), 10,
        [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
          Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
          Eigen::Quaterniond q(msg->pose.orientation.w, msg->pose.orientation.x,
                               msg->pose.orientation.y, msg->pose.orientation.z);
          if (q.norm() > 1e-6) {
            T.block<3, 3>(0, 0) = q.normalized().toRotationMatrix();
          }
          T(0, 3) = msg->pose.position.x;
          T(1, 3) = msg->pose.position.y;
          T(2, 3) = msg->pose.position.z;
          T_prior_ = T;
          has_prior_ = true;
        });

    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        get_parameter("input_cloud_topic").as_string(), rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) { on_cloud(*msg); });

    RCLCPP_INFO(get_logger(), "C++17 FastCadIcpNode live (%zu template pts, voxel=%.3fm, PCA k=%d)",
                cad_pts_.size(), voxel_m_, normal_knn_);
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
    for (double x = -0.429; x <= 0.012; x += 0.020) {
      for (double z = -0.240; z <= 0.225; z += 0.020) {
        cad_pts_.push_back(PointNormal{Eigen::Vector3d(x, 0.033, z), Eigen::Vector3d(0, -1, 0)});
        cad_pts_.push_back(PointNormal{Eigen::Vector3d(x, 0.109, z), Eigen::Vector3d(0, 1, 0)});
      }
    }
    for (double y = 0.033; y <= 0.109; y += 0.015) {
      for (double z = -0.240; z <= 0.225; z += 0.020) {
        cad_pts_.push_back(PointNormal{Eigen::Vector3d(-0.429, y, z), Eigen::Vector3d(-1, 0, 0)});
        cad_pts_.push_back(PointNormal{Eigen::Vector3d(0.012, y, z), Eigen::Vector3d(1, 0, 0)});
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
          raw.push_back(PointNormal{Eigen::Vector3d(*ix, *iy, *iz), Eigen::Vector3d::Zero()});
        }
      }
    } catch (...) {
      return;
    }
    auto obs = voxel_downsample(raw, voxel_m_);
    if (obs.size() < 20) return;

    // Estimate genuine local PCA normals oriented toward typical wrist viewpoint above robot side
    estimate_normals_pca(obs, Eigen::Vector3d(0.65, 0.15, 0.70), normal_knn_);

    const Eigen::Matrix4d T_init = has_prior_ ? T_prior_ : T_est_;
    auto r1 = run_fast_cad_icp(obs, cad_pts_, cad_tree_, T_init, 0.10, 20, 0.005);
    auto res = run_fast_cad_icp(obs, cad_pts_, cad_tree_, r1.T_world_cad, 0.02, 25, 0.005);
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
    qual.source = "cpp_fast_cad_icp_pca_6dof_fisher";
    qual_pub_->publish(qual);

    const double ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - t0).count();
    RCLCPP_DEBUG(get_logger(), "PCA+ICP converged in %.1f ms (inliers=%d, yaw_sig=%.3f deg)",
                 ms, res.inliers, res.yaw_sigma_deg);
  }

  std::string frame_id_;
  double voxel_m_ = 0.008;
  int normal_knn_ = 12;
  std::vector<PointNormal> cad_pts_;
  KdTree3D cad_tree_;
  Eigen::Matrix4d T_est_ = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d T_prior_ = Eigen::Matrix4d::Identity();
  bool has_prior_ = false;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr prior_sub_;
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
