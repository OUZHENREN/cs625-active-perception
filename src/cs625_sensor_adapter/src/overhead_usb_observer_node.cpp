#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <opencv2/opencv.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

namespace cs625 {

namespace {

// Nominal workpiece CAD outer box extents in local object frame: L=0.455m (X), W=0.131m (Y), H=0.465m (Z)
constexpr double kWorkpieceLengthM = 0.455;
constexpr double kWorkpieceWidthM = 0.131;
constexpr double kWorkpieceHeightM = 0.465;

// Exact CS625 link-chain FK (matching admittance_math.hpp) for corridor arm self-masking & IN-HAND FK
struct ArmChainPoints {
  std::array<cv::Vec3d, 7> pts{};  // base, shoulder, elbow, wrist1, wrist2, wrist3, tool0_tip
  cv::Matx44d T_base_tcp = cv::Matx44d::eye();
  cv::Vec3d tcp_world{0.0, 0.0, 0.0};
};

inline cv::Matx44d _rigid_xyz_rx_44(double x, double y, double z, double rx) {
  const double c = std::cos(rx), s = std::sin(rx);
  return cv::Matx44d(
      1, 0, 0, x,
      0, c, -s, y,
      0, s, c, z,
      0, 0, 0, 1);
}

inline cv::Matx44d _rot_z_44(double a) {
  const double c = std::cos(a), s = std::sin(a);
  return cv::Matx44d(
      c, -s, 0, 0,
      s, c, 0, 0,
      0, 0, 1, 0,
      0, 0, 0, 1);
}

inline ArmChainPoints compute_cs625_arm_chain(const std::array<double, 6>& q) {
  static constexpr double kRx[6] = {0.0, 1.5707999, 0.0, 0.0, 1.5707999, -1.5707999};
  static constexpr double kTx[6] = {0.0, 0.0, -0.7505170, -0.6230980, 0.0, 0.0};
  static constexpr double kTy[6] = {0.0, 0.0, 0.0, 0.0, -0.1279060, 0.1274780};
  static constexpr double kTz[6] = {0.2310070, 0.0, 0.0, 0.1711440, 0.0, 0.0};
  ArmChainPoints out;
  cv::Matx44d T = cv::Matx44d::eye();
  out.pts[0] = cv::Vec3d(0.0, 0.0, 0.10);
  for (int i = 0; i < 6; ++i) {
    T = T * _rigid_xyz_rx_44(kTx[i], kTy[i], kTz[i], kRx[i]) * _rot_z_44(q[static_cast<size_t>(i)]);
    if (i < 5) {
      out.pts[static_cast<size_t>(i + 1)] = cv::Vec3d(T(0, 3), T(1, 3), T(2, 3));
    }
  }
  const cv::Matx44d T_tip = T * _rigid_xyz_rx_44(0.02, 0.0, 0.18, 0.0);
  out.pts[6] = cv::Vec3d(T_tip(0, 3), T_tip(1, 3), T_tip(2, 3));
  out.T_base_tcp = T * _rigid_xyz_rx_44(-0.0305, 0.0, 0.0995, 0.0);
  out.tcp_world = cv::Vec3d(out.T_base_tcp(0, 3), out.T_base_tcp(1, 3), out.T_base_tcp(2, 3));
  return out;
}

// Authoritative inv(T_wp_tcp) from config/tasks/common.yaml:grasp_in_workpiece_frame
// (cad_stl_handle_symmetry_20261226: t = [-0.208500, 0.012464, -0.099000], q = [0, 0, -0.707107, 0.707107])
inline cv::Matx44d build_T_tcp_to_wp() {
  // R_wp_tcp = Rz(-90 deg) = [[0, 1, 0], [-1, 0, 0], [0, 0, 1]]
  // => R_tcp_wp = R_wp_tcp^T = [[0, -1, 0], [1, 0, 0], [0, 0, 1]]
  // => t_tcp_wp = -R_tcp_wp * t_wp_tcp = [+0.012464, +0.208500, +0.099000]
  return cv::Matx44d(
      0.0, -1.0, 0.0, 0.012464,
      1.0,  0.0, 0.0, 0.208500,
      0.0,  0.0, 1.0, 0.099000,
      0.0,  0.0, 0.0, 1.0);
}

// Load outer-envelope vertices from binary STL (converted to meters and centered around bbox midpoint)
// Fallback: true 16-vertex chamfered workpiece outer shell (accurately bevels top/bottom corners & handle lugs).
inline std::vector<cv::Vec3d> load_workpiece_stl_outline(const std::string& stl_path) {
  std::vector<cv::Vec3d> pts;
  if (!stl_path.empty()) {
    std::ifstream ifs(stl_path, std::ios::binary);
    if (ifs.is_open()) {
      char hdr[80];
      uint32_t n_tris = 0;
      ifs.read(hdr, 80);
      ifs.read(reinterpret_cast<char*>(&n_tris), 4);
      if (ifs.good() && n_tris > 12 && n_tris < 2000000) {
        std::vector<cv::Vec3d> raw;
        raw.reserve(std::min<size_t>(static_cast<size_t>(n_tris) * 3, 24000));
        const uint32_t step = std::max<uint32_t>(1, n_tris / 4000);
        cv::Vec3d lo(1e9, 1e9, 1e9), hi(-1e9, -1e9, -1e9);
        for (uint32_t ti = 0; ti < n_tris; ++ti) {
          float buf[12];
          uint16_t attr = 0;
          ifs.read(reinterpret_cast<char*>(buf), 48);
          ifs.read(reinterpret_cast<char*>(&attr), 2);
          if (!ifs.good()) break;
          if (ti % step != 0) continue;
          for (int k = 1; k <= 3; ++k) {
            const cv::Vec3d v(buf[3 * k + 0], buf[3 * k + 1], buf[3 * k + 2]);
            for (int a = 0; a < 3; ++a) {
              lo[a] = std::min(lo[a], v[a]);
              hi[a] = std::max(hi[a], v[a]);
            }
            raw.push_back(v);
          }
        }
        if (raw.size() >= 24) {
          const double max_span = std::max({hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]});
          const double unit_scale = (max_span > 5.0) ? 0.001 : 1.0;  // mm -> m auto-detect
          const cv::Vec3d mid = 0.5 * (lo + hi);
          // Angular-bucket extreme outer vertices (~120 hull-defining points, <0.05 ms to project!)
          std::unordered_map<int, std::pair<double, cv::Vec3d>> buckets;
          for (const auto& v : raw) {
            const cv::Vec3d c = (v - mid) * unit_scale;
            const double r2 = c[0] * c[0] + c[1] * c[1] + c[2] * c[2];
            const int az = static_cast<int>(std::floor((std::atan2(c[1], c[0]) + M_PI) * 9.0 / M_PI));
            const int el = static_cast<int>(std::floor((std::atan2(c[2], std::hypot(c[0], c[1])) + 0.5 * M_PI) * 6.0 / M_PI));
            const int key = az * 32 + el;
            auto it = buckets.find(key);
            if (it == buckets.end() || r2 > it->second.first) {
              buckets[key] = {r2, c};
            }
          }
          pts.reserve(buckets.size());
          for (const auto& kv : buckets) pts.push_back(kv.second.second);
          if (pts.size() >= 16) return pts;
        }
      }
    }
  }
  // Built-in 16-vertex chamfered workpiece outer shell (22 mm end chamfers on X/Z corners)
  const double hx = 0.5 * kWorkpieceLengthM;
  const double hy = 0.5 * kWorkpieceWidthM;
  const double hz = 0.5 * kWorkpieceHeightM;
  const double ch = 0.022;
  for (double sy : {-hy, hy}) {
    pts.emplace_back(-hx + ch, sy, -hz);
    pts.emplace_back( hx - ch, sy, -hz);
    pts.emplace_back( hx,      sy, -hz + ch);
    pts.emplace_back( hx,      sy,  hz - ch);
    pts.emplace_back( hx - ch, sy,  hz);
    pts.emplace_back(-hx + ch, sy,  hz);
    pts.emplace_back(-hx,      sy,  hz - ch);
    pts.emplace_back(-hx,      sy, -hz + ch);
  }
  return pts;
}

// 12 edges of a 3D unit cube indexed by bitmask (sx in {0,1}, sy in {0,1}, sz in {0,1}) -> corner = sx*4 + sy*2 + sz
constexpr std::array<std::pair<int, int>, 12> kBoxEdges = {{
    {0, 1}, {2, 3}, {4, 5}, {6, 7},
    {0, 2}, {1, 3}, {4, 6}, {5, 7},
    {0, 4}, {1, 5}, {2, 6}, {3, 7},
}};

struct PlacementModeSpec {
  std::string name;
  // Dimensions of the oriented box resting on support plane: (dim_x, dim_y, height_z)
  double dim_x = kWorkpieceLengthM;
  double dim_y = kWorkpieceWidthM;
  double height_z = kWorkpieceHeightM;
  // Base rotation R_rest mapping CAD local axes -> resting frame (before yaw around world Z)
  // Upright: local -Z -> world +Z => diag(1, -1, -1)
  // Flat_xy: lying flat on large face (local +Y -> world +Z, height=0.131m)
  // Side_xz: resting on short edge (local +X -> world +Z, height=0.455m)
  std::array<double, 9> R_rest = {1, 0, 0, 0, -1, 0, 0, 0, -1};
};

std::vector<PlacementModeSpec> default_placement_modes() {
  return {
      {"upright", kWorkpieceLengthM, kWorkpieceWidthM, kWorkpieceHeightM,
       {1, 0, 0, 0, -1, 0, 0, 0, -1}},
      {"flat_xy", kWorkpieceLengthM, kWorkpieceHeightM, kWorkpieceWidthM,
       {1, 0, 0, 0, 0, 1, 0, -1, 0}},
      {"side_xz", kWorkpieceHeightM, kWorkpieceWidthM, kWorkpieceLengthM,
       {0, 0, 1, 0, 1, 0, -1, 0, 0}},
  };
}

cv::Mat derive_plane_homography(const cv::Mat& K, const cv::Mat& T_base_cam, double plane_z) {
  cv::Mat T_cb = T_base_cam.inv();
  cv::Mat M(3, 3, CV_64F);
  for (int r = 0; r < 3; ++r) {
    M.at<double>(r, 0) = T_cb.at<double>(r, 0);
    M.at<double>(r, 1) = T_cb.at<double>(r, 1);
    M.at<double>(r, 2) = T_cb.at<double>(r, 2) * plane_z + T_cb.at<double>(r, 3);
  }
  cv::Mat KM = K * M;
  cv::Mat H = KM.inv();
  const double s = H.at<double>(2, 2);
  if (std::abs(s) > 1e-12) H /= s;
  return H;
}

// Project 8 wireframe corners + true chamfered STL outer silhouette convex hull (any placement mode + tilt)
bool project_mode_box(
    const cv::Mat& K,
    const cv::Mat& T_cam_base,
    const PlacementModeSpec& mode,
    double cx,
    double cy,
    double yaw_rad,
    double tilt_rad,
    double table_z,
    std::array<cv::Point2f, 8>& out_uv,
    std::vector<cv::Point>& out_hull,
    const std::vector<cv::Vec3d>* stl_verts_centered = nullptr) {
  const double hx = 0.5 * mode.dim_x;
  const double hy = 0.5 * mode.dim_y;
  const double hz = mode.height_z;
  const double cyaw = std::cos(yaw_rad);
  const double syaw = std::sin(yaw_rad);
  const double ct = std::cos(tilt_rad);
  const double st = std::sin(tilt_rad);

  const double fx = K.at<double>(0, 0);
  const double fy = K.at<double>(1, 1);
  const double u0 = K.at<double>(0, 2);
  const double v0 = K.at<double>(1, 2);

  auto project_local_centered = [&](double lx0, double ly0, double lz0, cv::Point2f& uv_out) -> bool {
    const double lx = ct * lx0 + st * lz0;
    const double ly = ly0;
    const double lz = -st * lx0 + ct * lz0 + 0.5 * hz;
    const double bx = cx + cyaw * lx - syaw * ly;
    const double by = cy + syaw * lx + cyaw * ly;
    const double bz = table_z + lz;
    const double px = T_cam_base.at<double>(0, 0) * bx + T_cam_base.at<double>(0, 1) * by +
                      T_cam_base.at<double>(0, 2) * bz + T_cam_base.at<double>(0, 3);
    const double py = T_cam_base.at<double>(1, 0) * bx + T_cam_base.at<double>(1, 1) * by +
                      T_cam_base.at<double>(1, 2) * bz + T_cam_base.at<double>(1, 3);
    const double pz = T_cam_base.at<double>(2, 0) * bx + T_cam_base.at<double>(2, 1) * by +
                      T_cam_base.at<double>(2, 2) * bz + T_cam_base.at<double>(2, 3);
    if (pz <= 0.15) return false;
    uv_out = cv::Point2f(static_cast<float>(fx * (px / pz) + u0),
                         static_cast<float>(fy * (py / pz) + v0));
    return true;
  };

  std::vector<cv::Point2f> uv_vec;
  int idx = 0;
  for (int sx : {0, 1}) {
    for (int sy : {0, 1}) {
      for (int sz : {0, 1}) {
        cv::Point2f pt;
        if (!project_local_centered(sx ? hx : -hx, sy ? hy : -hy, (sz ? hz : 0.0) - 0.5 * hz, pt)) return false;
        out_uv[static_cast<size_t>(idx++)] = pt;
        if (!stl_verts_centered || stl_verts_centered->empty()) uv_vec.push_back(pt);
      }
    }
  }
  if (stl_verts_centered && !stl_verts_centered->empty()) {
    uv_vec.reserve(stl_verts_centered->size());
    const auto& Rr = mode.R_rest;
    for (const auto& v : *stl_verts_centered) {
      // Rotate CAD centered vertex into resting frame via mode.R_rest
      const double rx = Rr[0] * v[0] + Rr[1] * v[1] + Rr[2] * v[2];
      const double ry = Rr[3] * v[0] + Rr[4] * v[1] + Rr[5] * v[2];
      const double rz = Rr[6] * v[0] + Rr[7] * v[1] + Rr[8] * v[2];
      cv::Point2f pt;
      if (project_local_centered(rx, ry, rz, pt)) uv_vec.push_back(pt);
    }
  }
  if (uv_vec.size() < 3) return false;
  std::vector<cv::Point2f> hull_f;
  cv::convexHull(uv_vec, hull_f);
  out_hull.clear();
  out_hull.reserve(hull_f.size());
  for (const auto& p : hull_f) {
    out_hull.emplace_back(static_cast<int>(std::lround(p.x)), static_cast<int>(std::lround(p.y)));
  }
  return out_hull.size() >= 3;
}

double score_hull_iou_on_mask(const cv::Mat& fg_small, const std::vector<cv::Point>& hull_full, double scale) {
  if (hull_full.size() < 3) return 0.0;
  std::vector<cv::Point> pts;
  pts.reserve(hull_full.size());
  for (const auto& p : hull_full) {
    pts.emplace_back(static_cast<int>(std::lround(p.x * scale)),
                     static_cast<int>(std::lround(p.y * scale)));
  }
  cv::Mat proj = cv::Mat::zeros(fg_small.size(), CV_8U);
  cv::fillConvexPoly(proj, pts, cv::Scalar(255));
  cv::Mat inter, uni;
  cv::bitwise_and(proj, fg_small, inter);
  cv::bitwise_or(proj, fg_small, uni);
  const double u_cnt = static_cast<double>(cv::countNonZero(uni));
  if (u_cnt < 1.0) return 0.0;
  return static_cast<double>(cv::countNonZero(inter)) / u_cnt;
}

// Evaluate mean edge residual (px in full-res coords) by sampling the 2D silhouette hull boundary on Canny distance transform
double score_edge_residual_px(const cv::Mat& dist_small, const std::vector<cv::Point>& hull_full, double scale) {
  if (dist_small.empty() || hull_full.size() < 3) return 25.0;
  const int W = dist_small.cols;
  const int H = dist_small.rows;
  double sum_d = 0.0;
  int cnt = 0;
  const size_t n = hull_full.size();
  for (size_t i = 0; i < n; ++i) {
    const cv::Point2f a(static_cast<float>(hull_full[i].x * scale), static_cast<float>(hull_full[i].y * scale));
    const cv::Point2f b(static_cast<float>(hull_full[(i + 1) % n].x * scale), static_cast<float>(hull_full[(i + 1) % n].y * scale));
    const int steps = std::max(4, std::min(16, static_cast<int>(cv::norm(b - a) / 3.0)));
    for (int k = 0; k < steps; ++k) {
      const float t = static_cast<float>(k) / static_cast<float>(steps);
      const int x = static_cast<int>(std::lround(a.x + t * (b.x - a.x)));
      const int y = static_cast<int>(std::lround(a.y + t * (b.y - a.y)));
      if (x >= 0 && x < W && y >= 0 && y < H) {
        sum_d += std::min(12.0, static_cast<double>(dist_small.at<float>(y, x)));
        ++cnt;
      }
    }
  }
  if (cnt < 6) return 25.0;
  return (sum_d / static_cast<double>(cnt)) / std::max(scale, 1e-3);
}

// Convert 3x3 rotation matrix to (x, y, z, w) unit quaternion
std::array<double, 4> rot3_to_quat_xyzw(const std::array<double, 9>& R) {
  const double tr = R[0] + R[4] + R[8];
  double w = 1.0, x = 0.0, y = 0.0, z = 0.0;
  if (tr > 0.0) {
    const double s = std::sqrt(tr + 1.0) * 2.0;
    w = 0.25 * s;
    x = (R[7] - R[5]) / s;
    y = (R[2] - R[6]) / s;
    z = (R[3] - R[1]) / s;
  } else if (R[0] > R[4] && R[0] > R[8]) {
    const double s = std::sqrt(1.0 + R[0] - R[4] - R[8]) * 2.0;
    w = (R[7] - R[5]) / s;
    x = 0.25 * s;
    y = (R[1] + R[3]) / s;
    z = (R[2] + R[6]) / s;
  } else if (R[4] > R[8]) {
    const double s = std::sqrt(1.0 + R[4] - R[0] - R[8]) * 2.0;
    w = (R[2] - R[6]) / s;
    x = (R[1] + R[3]) / s;
    y = 0.25 * s;
    z = (R[5] + R[7]) / s;
  } else {
    const double s = std::sqrt(1.0 + R[8] - R[0] - R[4]) * 2.0;
    w = (R[3] - R[1]) / s;
    x = (R[2] + R[6]) / s;
    y = (R[5] + R[7]) / s;
    z = 0.25 * s;
  }
  const double n = std::sqrt(x * x + y * y + z * z + w * w);
  if (n > 1e-12) { x /= n; y /= n; z /= n; w /= n; }
  return {x, y, z, w};
}

std::array<double, 9> mat3_mul(const std::array<double, 9>& A, const std::array<double, 9>& B) {
  std::array<double, 9> C{};
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      C[3 * r + c] = A[3 * r + 0] * B[0 + c] + A[3 * r + 1] * B[3 + c] + A[3 * r + 2] * B[6 + c];
    }
  }
  return C;
}

}  // namespace

/**
 * Production 30-60 fps C++17 + OpenCV 4 Overhead / Tilted Eye-to-Hand USB 6-DOF Contour Tracker.
 *
 * Supports BOTH:
 *   - Windows host 60 fps MJPEG HTTP bridge (`stream_url:="http://127.0.0.1:8090/stream"`), AND
 *   - Direct WSL2 V4L2/UVC (`device_index:=0`).
 *
 * Model-based CAD contour tracking (Benchy / RBOT-inspired):
 *   1. Multi-placement-mode competition (`auto`: upright / flat_xy / side_xz + local tilt refinement);
 *   2. Joint Silhouette IoU + Canny Distance-Transform edge residual (px) + inter-frame LK optical flow;
 *   3. Publishes:
 *        - /overhead_usb/workpiece_coarse_pose (PoseStamped, full 6-DOF quaternion, 30-60 Hz)
 *        - /overhead_usb/corridor_obstacle     (Float64, estimated obstacle top Z in m, 0.0 when clear)
 *        - /overhead_usb/obstacle_alert        (String JSON: mode, IoU, edge_px, flow_pts, obstacle)
 *        - /overhead_usb/image_raw             (sensor_msgs/Image bgr8, raw feed)
 *        - /overhead_usb/image_overlay         (sensor_msgs/Image bgr8, cyan 3D wireframe + HUD for HMI)
 */
class OverheadUsbObserverNode : public rclcpp::Node {
 public:
  OverheadUsbObserverNode() : Node("overhead_usb_observer_node") {
    declare_parameter<int>("device_index", -1);
    declare_parameter<std::string>("stream_url", "");
    declare_parameter<std::string>("placement_mode", "upright");  // upright (default) | auto | flat_xy | side_xz
    declare_parameter<double>("fps", 30.0);
    declare_parameter<double>("image_pub_fps", 15.0);
    declare_parameter<int>("width", 1280);
    declare_parameter<int>("height", 720);
    declare_parameter<double>("table_top_z_m", -0.10472);
    declare_parameter<std::string>("homography_yaml", "");
    declare_parameter<double>("obstacle_diff_thresh", 30.0);
    declare_parameter<double>("obstacle_min_area_px", 1800.0);
    declare_parameter<double>("obstacle_est_height_m", 0.43);
    declare_parameter<std::vector<double>>("corridor_roi_norm", {0.25, 0.20, 0.50, 0.60});
    declare_parameter<std::vector<double>>("workpiece_roi_norm", {0.05, 0.05, 0.90, 0.90});
    declare_parameter<std::string>("background_image_path", "");
    declare_parameter<std::string>("runtime_background_path", "runtime/overhead_empty_bg.png");
    declare_parameter<std::string>("workpiece_stl_path", "");
    declare_parameter<std::string>("slot_latest_json_path", "runtime/measurements/slot_latest.json");
    declare_parameter<int>("jpeg_quality", 82);
    declare_parameter<bool>("enable_corridor_obstacle", true);

    dev_idx_ = get_parameter("device_index").as_int();
    stream_url_ = get_parameter("stream_url").as_string();
    placement_mode_cfg_ = get_parameter("placement_mode").as_string();
    fps_ = std::clamp(get_parameter("fps").as_double(), 5.0, 120.0);
    cap_ema_fps_.store(fps_);
    ema_fps_ = std::min(fps_, 30.0);
    enable_corridor_obstacle_.store(get_parameter("enable_corridor_obstacle").as_bool());
    img_pub_period_s_ = 1.0 / std::clamp(get_parameter("image_pub_fps").as_double(), 1.0, 30.0);
    width_ = get_parameter("width").as_int();
    height_ = get_parameter("height").as_int();
    table_z_ = get_parameter("table_top_z_m").as_double();
    diff_thresh_ = get_parameter("obstacle_diff_thresh").as_double();
    min_area_px_ = get_parameter("obstacle_min_area_px").as_double();
    obs_est_height_m_ = get_parameter("obstacle_est_height_m").as_double();
    corridor_roi_norm_ = get_parameter("corridor_roi_norm").as_double_array();
    workpiece_roi_norm_ = get_parameter("workpiece_roi_norm").as_double_array();
    slot_latest_json_path_ = get_parameter("slot_latest_json_path").as_string();
    jpeg_quality_ = std::clamp<int>(static_cast<int>(get_parameter("jpeg_quality").as_int()), 45, 95);

    std::string stl_p = get_parameter("workpiece_stl_path").as_string();
    if (stl_p.empty()) {
      const char* home = std::getenv("HOME");
      if (home) {
        std::string cand = std::string(home) + "/cs625_rvs_archive/models_20261023/弹仓_装配导出.STL";
        if (std::filesystem::exists(cand)) stl_p = cand;
      }
    }
    stl_outline_verts_ = load_workpiece_stl_outline(stl_p);
    clahe_ = cv::createCLAHE(2.0, cv::Size(8, 8));
    maybe_reload_slot_latest_json();

    const auto all_modes = default_placement_modes();
    if (placement_mode_cfg_ == "auto") {
      modes_ = all_modes;
    } else {
      for (const auto& m : all_modes) {
        if (m.name == placement_mode_cfg_) modes_.push_back(m);
      }
      if (modes_.empty()) modes_.push_back(all_modes.front());
    }

    H_table_ = cv::Mat::eye(3, 3, CV_64F);
    H_mid_ = cv::Mat::eye(3, 3, CV_64F);
    const std::string hyaml = get_parameter("homography_yaml").as_string();
    if (!hyaml.empty()) {
      load_calibration(hyaml);
    }
    bg_img_path_ = get_parameter("background_image_path").as_string();
    runtime_bg_path_ = get_parameter("runtime_background_path").as_string();
    std::string fallback_bg_path = bg_img_path_;
    if (fallback_bg_path.empty() && !hyaml.empty()) {
      const auto pos = hyaml.find_last_of('/');
      if (pos != std::string::npos) {
        fallback_bg_path = hyaml.substr(0, pos + 1) + "overhead_empty_bg.png";
      }
    }
    // Load priority: explicit background_image_path -> runtime/overhead_empty_bg.png -> config/real fallback.
    // Runtime /capture_background writes ONLY to runtime_bg_path_ so tracked config/real/ never dirties git!
    std::string load_bg_path;
    if (!bg_img_path_.empty() && std::filesystem::exists(bg_img_path_)) {
      load_bg_path = bg_img_path_;
    } else if (!runtime_bg_path_.empty() && std::filesystem::exists(runtime_bg_path_)) {
      load_bg_path = runtime_bg_path_;
    } else if (!fallback_bg_path.empty() && std::filesystem::exists(fallback_bg_path)) {
      load_bg_path = fallback_bg_path;
    }
    if (!load_bg_path.empty()) {
      cv::Mat saved_bg = cv::imread(load_bg_path, cv::IMREAD_COLOR);
      if (!saved_bg.empty()) {
        cv::Mat bgr_b;
        cv::GaussianBlur(saved_bg, bgr_b, cv::Size(7, 7), 1.5);
        bg_bgr_ = bgr_b;
        cv::cvtColor(bgr_b, bg_gray_, cv::COLOR_BGR2GRAY);
        RCLCPP_INFO(get_logger(), "Loaded persisted empty wooden-table background (BGR): %s (%dx%d)",
                    load_bg_path.c_str(), saved_bg.cols, saved_bg.rows);
      }
    }

    pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/overhead_usb/workpiece_coarse_pose", 10);
    obs_pub_ = create_publisher<std_msgs::msg::String>("/overhead_usb/obstacle_alert", 10);
    corridor_z_pub_ = create_publisher<std_msgs::msg::Float64>("/overhead_usb/corridor_obstacle", 10);
    image_pub_ = create_publisher<sensor_msgs::msg::Image>("/overhead_usb/image_raw", rclcpp::SensorDataQoS());
    overlay_pub_ = create_publisher<sensor_msgs::msg::Image>("/overhead_usb/image_overlay", rclcpp::SensorDataQoS());
    image_jpg_pub_ = create_publisher<sensor_msgs::msg::CompressedImage>(
        "/overhead_usb/image_raw/compressed", rclcpp::SensorDataQoS());
    overlay_jpg_pub_ = create_publisher<sensor_msgs::msg::CompressedImage>(
        "/overhead_usb/image_overlay/compressed", rclcpp::SensorDataQoS());

    // Live slot_origin subscription (eliminates hardcoded slot coordinates!)
    slot_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/perception/slot_origin", 10,
        [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
          std::lock_guard<std::mutex> lk(state_mtx_);
          slot_origin_ = {msg->pose.position.x, msg->pose.position.y, msg->pose.position.z};
          const double qx = msg->pose.orientation.x, qy = msg->pose.orientation.y,
                       qz = msg->pose.orientation.z, qw = msg->pose.orientation.w;
          const double n = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
          if (n > 1e-6) {
            const double x = qx / n, y = qy / n, z = qz / n, w = qw / n;
            slot_rot_ = {
                1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
                2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
                2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y),
            };
          }
        });

    // Live /joint_states subscription for FK corridor robot-arm self-masking (zero arm false positives!)
    js_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states", rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
          static const std::array<std::string, 6> kJ = {
              "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
              "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"};
          std::unordered_map<std::string, size_t> idx;
          for (size_t i = 0; i < msg->name.size(); ++i) idx[msg->name[i]] = i;
          std::array<double, 6> q{};
          for (size_t k = 0; k < 6; ++k) {
            auto it = idx.find(kJ[k]);
            if (it == idx.end() || it->second >= msg->position.size()) return;
            q[k] = msg->position[it->second];
          }
          std::lock_guard<std::mutex> lk(state_mtx_);
          q_live_ = q;
          has_js_ = true;
        });
    bg_srv_ = create_service<std_srvs::srv::Trigger>(
        "/overhead_usb/capture_background",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          bg_gray_.release();
          bg_bgr_.release();
          save_next_bg_ = true;
          track_locked_ = false;
          lost_lock_frames_ = 0;
          cand_confirm_count_ = 0;
          obs_confirm_count_ = 0;
          res->success = true;
          res->message = "next_frame_will_lock_and_persist_to_" + runtime_bg_path_;
        });

    corridor_obs_srv_ = create_service<std_srvs::srv::SetBool>(
        "/overhead_usb/set_corridor_obstacle_enabled",
        [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
               std::shared_ptr<std_srvs::srv::SetBool::Response> res) {
          enable_corridor_obstacle_.store(req->data);
          if (!req->data) obs_confirm_count_ = 0;
          res->success = true;
          res->message = req->data ? "corridor_obstacle_enabled" : "corridor_obstacle_disabled";
          RCLCPP_INFO(get_logger(), "Corridor obstacle detection %s via service",
                      req->data ? "ENABLED" : "DISABLED");
        });

    param_cb_handle_ = add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter>& params) {
          rcl_interfaces::msg::SetParametersResult result;
          result.successful = true;
          for (const auto& p : params) {
            if (p.get_name() == "enable_corridor_obstacle" && p.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) {
              enable_corridor_obstacle_.store(p.as_bool());
              if (!p.as_bool()) obs_confirm_count_ = 0;
            }
          }
          return result;
        });

    // Carrying state events for IN-HAND FK real-time projection & slip check
    grasp_evt_sub_ = create_subscription<std_msgs::msg::String>(
        "/cs625/grasp_state_event", 10,
        [this](const std_msgs::msg::String::SharedPtr msg) {
          std::string ev = msg->data;
          std::transform(ev.begin(), ev.end(), ev.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
          if (ev.find("workpiece_detached") != std::string::npos ||
              ev.find("carrying:false") != std::string::npos ||
              ev.find("release") != std::string::npos ||
              ev.find("detached") != std::string::npos) {
            carrying_.store(false);
            // Unconditionally clear any stale ARM_OCCL / tabletop lock on release/detach (even if prev_carrying_ was false)
            reset_tracker_req_.store(true);
          } else if (ev.find("workpiece_attached") != std::string::npos ||
                     ev.find("carrying:true") != std::string::npos ||
                     ev.find("grasp_confirmed") != std::string::npos ||
                     ev.find("attached") != std::string::npos) {
            carrying_.store(true);
          }
        });
    carrying_bool_sub_ = create_subscription<std_msgs::msg::Bool>(
        "/cs625/carrying_state", 10,
        [this](const std_msgs::msg::Bool::SharedPtr msg) {
          carrying_.store(msg->data);
          if (!msg->data) {
            reset_tracker_req_.store(true);
          }
        });

    const auto period = std::chrono::duration<double>(1.0 / std::min(fps_, 30.0));
    timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        [this]() { tick(); });

    if (!stream_url_.empty() || dev_idx_ >= 0) {
      capture_thread_ = std::thread([this]() { capture_loop(); });
    }

    RCLCPP_INFO(
        get_logger(),
        "C++17 OverheadUsbObserverNode live at target %.1f fps (dedicated capture thread, stream='%s', dev=%d, mode=%s, extrinsics_3d=%s)",
        fps_, stream_url_.c_str(), dev_idx_,
        placement_mode_cfg_.c_str(), has_extrinsics_ ? "active(multi-mode+edge+LK)" : "disabled");
  }

  ~OverheadUsbObserverNode() override {
    stop_capture_.store(true);
    if (capture_thread_.joinable()) {
      capture_thread_.join();
    }
    cap_.release();
  }

 private:
  void capture_loop() {
    auto last_cap_tp = std::chrono::steady_clock::now();
    while (!stop_capture_.load()) {
      if (!cap_.isOpened()) {
        const auto now_tp = std::chrono::steady_clock::now();
        if (std::chrono::duration<double>(now_tp - last_reconnect_tp_).count() > 2.0) {
          last_reconnect_tp_ = now_tp;
          open_capture();
          last_cap_tp = std::chrono::steady_clock::now();
        } else {
          std::this_thread::sleep_for(std::chrono::milliseconds(50));
          continue;
        }
      }
      if (!cap_.isOpened()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        continue;
      }
      cv::Mat local_frame;
      bool ok = false;
      try {
        ok = cap_.read(local_frame) && !local_frame.empty();
      } catch (const cv::Exception& e) {
        ok = false;
        ++consec_read_fails_;
        if (consec_read_fails_ == 1 || (consec_read_fails_ % 30) == 0) {
          RCLCPP_WARN(get_logger(), "Transient MJPG decode glitch skipped (fails=%d): %s",
                      consec_read_fails_, e.what());
        }
      }
      if (ok) {
        consec_read_fails_ = 0;
        const auto tp = std::chrono::steady_clock::now();
        const double dt = std::chrono::duration<double>(tp - last_cap_tp).count();
        last_cap_tp = tp;
        if (dt > 1e-4 && dt < 1.0) {
          const double inst = 1.0 / dt;
          double cur = cap_ema_fps_.load();
          cap_ema_fps_.store(0.90 * cur + 0.10 * inst);
        }
        {
          std::lock_guard<std::mutex> lk(frame_mtx_);
          latest_raw_frame_ = std::move(local_frame);
          ++frame_seq_;
        }
      } else if (++consec_read_fails_ >= 25) {
        RCLCPP_WARN(get_logger(), "Overhead USB read failed %d times in a row; releasing for reconnect",
                    consec_read_fails_);
        cap_.release();
        consec_read_fails_ = 0;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
    }
    cap_.release();
  }
  void open_capture() {
    cap_.release();
    if (!stream_url_.empty()) {
      cap_.open(stream_url_, cv::CAP_FFMPEG);
      if (!cap_.isOpened()) cap_.open(stream_url_);
      if (cap_.isOpened()) {
        cap_.set(cv::CAP_PROP_BUFFERSIZE, 1);
      }
    } else if (dev_idx_ >= 0) {
      cap_.open(dev_idx_, cv::CAP_V4L2);
      if (!cap_.isOpened()) cap_.open(dev_idx_);
      if (cap_.isOpened()) {
        cap_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
        cap_.set(cv::CAP_PROP_FRAME_WIDTH, width_);
        cap_.set(cv::CAP_PROP_FRAME_HEIGHT, height_);
        // Must set FPS BEFORE first cap_.read(), and keep >=3 V4L2 mmap buffers so usbipd never drops alternate frames!
        cap_.set(cv::CAP_PROP_FPS, fps_);
        cap_.set(cv::CAP_PROP_BUFFERSIZE, 4);
        // Lock focus, gain, and sharpness, but keep hardware AUTO_WB=1!
        // Real hardware 2026-12-26 confirmed VID_0C45&PID_6370 turns neon-green under manual AUTO_WB=0 / 4600K,
        // while AUTO_WB=1 settles cleanly to neutral natural RGB.
        cap_.set(cv::CAP_PROP_AUTOFOCUS, 0);
        cap_.set(cv::CAP_PROP_FOCUS, 50);
        cap_.set(cv::CAP_PROP_GAIN, 0);
        cap_.set(cv::CAP_PROP_SHARPNESS, 3);
        cap_.set(cv::CAP_PROP_AUTO_WB, 1);
        cap_.set(cv::CAP_PROP_AUTO_EXPOSURE, 1);  // V4L2 manual exposure mode
        // Startup 1-shot 3-table ROI adaptive exposure lock (<= 10.5 ms -> guarantees smooth 30 fps day & night!)
        int chosen_exp = 100;
        double best_cost = 1e9;
        for (int ev : {45, 70, 85, 100}) {
          cap_.set(cv::CAP_PROP_EXPOSURE, ev);
          cv::Mat probe;
          for (int k = 0; k < 4; ++k) {
            try {
              cap_.read(probe);
            } catch (const cv::Exception&) {
              probe.release();
            }
          }
          if (probe.empty()) continue;
          const int rx0 = static_cast<int>(probe.cols * 0.25);
          const int rx1 = static_cast<int>(probe.cols * 0.85);
          const int ry0 = static_cast<int>(probe.rows * 0.06);
          const int ry1 = static_cast<int>(probe.rows * 0.86);
          cv::Mat roi_gray;
          cv::cvtColor(probe(cv::Rect(rx0, ry0, std::max(1, rx1 - rx0), std::max(1, ry1 - ry0))),
                       roi_gray, cv::COLOR_BGR2GRAY);
          const double mean_luma = cv::mean(roi_gray)[0];
          cv::Mat hi_mask;
          cv::compare(roi_gray, 248, hi_mask, cv::CMP_GE);
          const double hi_pct = 100.0 * static_cast<double>(cv::countNonZero(hi_mask)) /
                                std::max(1.0, static_cast<double>(roi_gray.total()));
          const double cost = std::abs(mean_luma - 108.0) + 8.0 * std::max(0.0, hi_pct - 2.5);
          if (cost < best_cost) {
            best_cost = cost;
            chosen_exp = ev;
          }
        }
        cap_.set(cv::CAP_PROP_EXPOSURE, chosen_exp);
        // Brief AWB settle read (~0.5 s at 30 fps) and log settled RGB channel means
        cv::Mat wb_probe;
        for (int k = 0; k < 15; ++k) {
          try {
            cap_.read(wb_probe);
          } catch (const cv::Exception&) {
            wb_probe.release();
          }
        }
        double mean_b = 0.0, mean_g = 0.0, mean_r = 0.0, cast_ratio = 1.0;
        if (!wb_probe.empty()) {
          const int rx0 = static_cast<int>(wb_probe.cols * 0.28);
          const int rx1 = static_cast<int>(wb_probe.cols * 0.78);
          const int ry0 = static_cast<int>(wb_probe.rows * 0.12);
          const int ry1 = static_cast<int>(wb_probe.rows * 0.75);
          const cv::Scalar m = cv::mean(wb_probe(cv::Rect(rx0, ry0, std::max(1, rx1 - rx0), std::max(1, ry1 - ry0))));
          mean_b = m[0]; mean_g = m[1]; mean_r = m[2];
          const double mn = std::max(1.0, std::min({mean_b, mean_g, mean_r}));
          const double mx = std::max({mean_b, mean_g, mean_r});
          cast_ratio = mx / mn;
        }
        RCLCPP_INFO(get_logger(),
                    "Overhead USB startup locked: exp=%d (%.1f ms), fps=%.0f, AUTO_WB=ON (ROI BGR=[%.1f,%.1f,%.1f] cast=%.2f), AF=OFF, Gain=0",
                    chosen_exp, chosen_exp * 0.1, fps_, mean_b, mean_g, mean_r, cast_ratio);
      }
    }
  }

  void load_calibration(const std::string& path) {
    try {
      cv::FileStorage fs(path, cv::FileStorage::READ);
      if (!fs.isOpened()) return;
      if (!fs["table_top_z_m"].empty()) fs["table_top_z_m"] >> table_z_;
      cv::Mat h;
      fs["homography_img_to_table"] >> h;
      if (h.empty()) fs["H"] >> h;
      if (h.rows == 3 && h.cols == 3) {
        h.convertTo(H_table_, CV_64F);
        H_mid_ = H_table_.clone();
        has_homography_ = true;
      }
      cv::Mat hm;
      fs["homography_img_to_mid"] >> hm;
      if (hm.rows == 3 && hm.cols == 3) hm.convertTo(H_mid_, CV_64F);
      cv::Mat tbo, ko, dist;
      fs["T_base_overhead"] >> tbo;
      fs["K_overhead"] >> ko;
      fs["dist_overhead"] >> dist;
      if (tbo.rows == 4 && tbo.cols == 4 && ko.rows == 3 && ko.cols == 3) {
        tbo.convertTo(T_base_overhead_, CV_64F);
        T_overhead_base_ = T_base_overhead_.inv();
        ko.convertTo(K_overhead_, CV_64F);
        has_extrinsics_ = true;
        if (hm.empty()) {
          H_mid_ = derive_plane_homography(K_overhead_, T_base_overhead_, table_z_ + 0.5 * kWorkpieceHeightM);
        }
        if (!has_homography_) {
          H_table_ = derive_plane_homography(K_overhead_, T_base_overhead_, table_z_);
          has_homography_ = true;
        }
      }
      if (!dist.empty()) {
        dist.convertTo(dist_overhead_, CV_64F);
        has_dist_ = (cv::norm(dist_overhead_) > 1e-9);
        if (has_extrinsics_ && has_dist_) {
          cv::initUndistortRectifyMap(
              K_overhead_, dist_overhead_, cv::Mat(), K_overhead_,
              cv::Size(width_, height_), CV_16SC2, undistort_map1_, undistort_map2_);
        }
      }
    } catch (const std::exception& e) {
      RCLCPP_WARN(get_logger(), "Could not load calibration YAML %s: %s", path.c_str(), e.what());
    }
  }

  static cv::Point2d apply_homography(const cv::Mat& H, double u, double v) {
    const double x = H.at<double>(0, 0) * u + H.at<double>(0, 1) * v + H.at<double>(0, 2);
    const double y = H.at<double>(1, 0) * u + H.at<double>(1, 1) * v + H.at<double>(1, 2);
    const double w = H.at<double>(2, 0) * u + H.at<double>(2, 1) * v + H.at<double>(2, 2);
    if (std::abs(w) < 1e-9) return cv::Point2d(0.6455, 0.6313);
    return cv::Point2d(x / w, y / w);
  }

  cv::Point2d pixel_to_plane(const cv::Mat& H, double u, double v) const {
    if (!has_homography_) {
      return cv::Point2d(0.6455 + (u - width_ * 0.5) * 0.001,
                         0.6313 + (v - height_ * 0.5) * 0.001);
    }
    return apply_homography(H, u, v);
  }

  void publish_bgr(const rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr& pub, const cv::Mat& bgr) {
    if (bgr.empty()) return;
    sensor_msgs::msg::Image msg;
    msg.header.stamp = now();
    msg.header.frame_id = "overhead_usb_optical_frame";
    msg.height = static_cast<uint32_t>(bgr.rows);
    msg.width = static_cast<uint32_t>(bgr.cols);
    msg.encoding = "bgr8";
    msg.is_bigendian = 0;
    msg.step = static_cast<uint32_t>(bgr.cols * 3);
    msg.data.resize(static_cast<size_t>(bgr.rows) * static_cast<size_t>(bgr.cols) * 3);
    if (bgr.isContinuous()) {
      std::memcpy(msg.data.data(), bgr.data, msg.data.size());
    } else {
      for (int r = 0; r < bgr.rows; ++r) {
        std::memcpy(msg.data.data() + static_cast<size_t>(r) * msg.step, bgr.ptr(r), msg.step);
      }
    }
    pub->publish(msg);
  }

  void publish_compressed_jpeg(
      const rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr& pub,
      const cv::Mat& bgr) {
    if (bgr.empty() || !pub) return;
    std::vector<uchar> buf;
    const std::vector<int> params = {cv::IMWRITE_JPEG_QUALITY, jpeg_quality_};
    if (!cv::imencode(".jpg", bgr, buf, params)) return;
    sensor_msgs::msg::CompressedImage msg;
    msg.header.stamp = now();
    msg.header.frame_id = "overhead_usb_optical_frame";
    msg.format = "jpeg";
    msg.data = std::move(buf);
    pub->publish(msg);
  }

  void maybe_reload_slot_latest_json() {
    if (slot_latest_json_path_.empty()) return;
    std::error_code ec;
    if (!std::filesystem::exists(slot_latest_json_path_, ec)) return;
    const auto mt = std::filesystem::last_write_time(slot_latest_json_path_, ec);
    if (ec || mt == last_slot_json_mtime_) return;
    last_slot_json_mtime_ = mt;
    std::ifstream ifs(slot_latest_json_path_);
    if (!ifs.is_open()) return;
    std::ostringstream ss;
    ss << ifs.rdbuf();
    const std::string txt = ss.str();
    auto parse_arr = [&](const std::string& key, int count, double* out) -> bool {
      const auto p = txt.find("\"" + key + "\"");
      if (p == std::string::npos) return false;
      const auto lb = txt.find('[', p);
      const auto rb = (lb != std::string::npos) ? txt.find(']', lb) : std::string::npos;
      if (lb == std::string::npos || rb == std::string::npos) return false;
      int got = 0;
      size_t pos = lb + 1;
      while (pos < rb && got < count) {
        while (pos < rb && (txt[pos] == ' ' || txt[pos] == ',' || txt[pos] == '\n' || txt[pos] == '\r' || txt[pos] == '\t')) ++pos;
        if (pos >= rb) break;
        char* endp = nullptr;
        double v = std::strtod(txt.c_str() + pos, &endp);
        if (endp == txt.c_str() + pos) break;
        out[got++] = v;
        pos = static_cast<size_t>(endp - txt.c_str());
      }
      return got == count;
    };
    double tr[3], qv[4];
    if (parse_arr("translation", 3, tr)) {
      std::lock_guard<std::mutex> lk(state_mtx_);
      slot_origin_ = {tr[0], tr[1], tr[2]};
      if (parse_arr("quaternion", 4, qv)) {
        const double n = std::sqrt(qv[0] * qv[0] + qv[1] * qv[1] + qv[2] * qv[2] + qv[3] * qv[3]);
        if (n > 1e-6) {
          const double x = qv[0] / n, y = qv[1] / n, z = qv[2] / n, w = qv[3] / n;
          slot_rot_ = {
              1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
              2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
              2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y),
          };
        }
      }
    }
  }

  void apply_arm_self_mask(cv::Mat& fg_mask, cv::Mat* out_arm_mask = nullptr,
                           cv::Vec3d* out_tcp_world = nullptr) const {
    if (!has_extrinsics_) return;
    std::array<double, 6> q{};
    bool ok_js = false;
    {
      std::lock_guard<std::mutex> lk(state_mtx_);
      q = q_live_;
      ok_js = has_js_;
    }
    if (!ok_js) return;
    const auto chain = compute_cs625_arm_chain(q);
    if (out_tcp_world) *out_tcp_world = chain.tcp_world;
    if (out_arm_mask && (out_arm_mask->empty() || out_arm_mask->size() != fg_mask.size())) {
      *out_arm_mask = cv::Mat::zeros(fg_mask.size(), CV_8U);
    }
    const double fx = K_overhead_.at<double>(0, 0), fy = K_overhead_.at<double>(1, 1);
    const double u0 = K_overhead_.at<double>(0, 2), v0 = K_overhead_.at<double>(1, 2);
    std::array<cv::Point, 7> uv{};
    std::array<bool, 7> valid{};
    for (size_t i = 0; i < 7; ++i) {
      const double wx = chain.pts[i][0], wy = chain.pts[i][1], wz = chain.pts[i][2];
      const double cx = T_overhead_base_.at<double>(0, 0) * wx + T_overhead_base_.at<double>(0, 1) * wy +
                        T_overhead_base_.at<double>(0, 2) * wz + T_overhead_base_.at<double>(0, 3);
      const double cy = T_overhead_base_.at<double>(1, 0) * wx + T_overhead_base_.at<double>(1, 1) * wy +
                        T_overhead_base_.at<double>(1, 2) * wz + T_overhead_base_.at<double>(1, 3);
      const double cz = T_overhead_base_.at<double>(2, 0) * wx + T_overhead_base_.at<double>(2, 1) * wy +
                        T_overhead_base_.at<double>(2, 2) * wz + T_overhead_base_.at<double>(2, 3);
      if (cz > 0.15) {
        uv[i] = cv::Point(static_cast<int>(std::lround(fx * (cx / cz) + u0)),
                          static_cast<int>(std::lround(fy * (cy / cz) + v0)));
        valid[i] = true;
      }
    }
    static constexpr int kWidths[6] = {96, 84, 72, 64, 60, 110};
    for (size_t i = 0; i < 6; ++i) {
      if (valid[i] && valid[i + 1]) {
        cv::line(fg_mask, uv[i], uv[i + 1], cv::Scalar(0), kWidths[i], cv::LINE_8);
        if (out_arm_mask) {
          cv::line(*out_arm_mask, uv[i], uv[i + 1], cv::Scalar(255), kWidths[i], cv::LINE_8);
        }
      }
    }
  }

  // Real-time IN-HAND FK workpiece silhouette projection + Canny DT edge residual (< 1 ms)
  bool project_in_hand_workpiece_fk(
      const cv::Mat& gray_full,
      std::array<cv::Point2f, 8>& out_uv,
      std::vector<cv::Point>& out_hull,
      double& out_edge_px) const {
    if (!has_extrinsics_) return false;
    std::array<double, 6> q{};
    bool ok_js = false;
    {
      std::lock_guard<std::mutex> lk(state_mtx_);
      q = q_live_;
      ok_js = has_js_;
    }
    if (!ok_js) return false;
    const auto chain = compute_cs625_arm_chain(q);
    const cv::Matx44d T_base_wp = chain.T_base_tcp * build_T_tcp_to_wp();
    cv::Matx44d T_ov_base;
    for (int r = 0; r < 4; ++r) {
      for (int c = 0; c < 4; ++c) {
        T_ov_base(r, c) = T_overhead_base_.at<double>(r, c);
      }
    }
    const cv::Matx44d T_ov_wp = T_ov_base * T_base_wp;
    const double fx = K_overhead_.at<double>(0, 0), fy = K_overhead_.at<double>(1, 1);
    const double u0 = K_overhead_.at<double>(0, 2), v0 = K_overhead_.at<double>(1, 2);

    auto proj_wp_pt = [&](double x, double y, double z, cv::Point2f& uv_out) -> bool {
      const double cx = T_ov_wp(0, 0) * x + T_ov_wp(0, 1) * y + T_ov_wp(0, 2) * z + T_ov_wp(0, 3);
      const double cy = T_ov_wp(1, 0) * x + T_ov_wp(1, 1) * y + T_ov_wp(1, 2) * z + T_ov_wp(1, 3);
      const double cz = T_ov_wp(2, 0) * x + T_ov_wp(2, 1) * y + T_ov_wp(2, 2) * z + T_ov_wp(2, 3);
      if (cz <= 0.15) return false;
      uv_out = cv::Point2f(static_cast<float>(fx * (cx / cz) + u0),
                           static_cast<float>(fy * (cy / cz) + v0));
      return true;
    };

    // Exact STL bbox in workpiece frame: [-0.4358, -0.0220, -0.2400] .. [+0.0188, +0.1090, +0.2250]
    static constexpr double kLo[3] = {-0.4358, -0.0220, -0.2400};
    static constexpr double kHi[3] = { 0.0188,  0.1090,  0.2250};
    static constexpr double kMid[3] = {-0.2085,  0.0435, -0.0075};

    std::vector<cv::Point2f> uv_vec;
    int idx = 0;
    for (int sx : {0, 1}) {
      for (int sy : {0, 1}) {
        for (int sz : {0, 1}) {
          cv::Point2f pt;
          if (!proj_wp_pt(sx ? kHi[0] : kLo[0], sy ? kHi[1] : kLo[1], sz ? kHi[2] : kLo[2], pt)) {
            return false;
          }
          out_uv[static_cast<size_t>(idx++)] = pt;
          if (stl_outline_verts_.empty()) uv_vec.push_back(pt);
        }
      }
    }
    if (!stl_outline_verts_.empty()) {
      uv_vec.reserve(stl_outline_verts_.size());
      for (const auto& v : stl_outline_verts_) {
        cv::Point2f pt;
        if (proj_wp_pt(v[0] + kMid[0], v[1] + kMid[1], v[2] + kMid[2], pt)) uv_vec.push_back(pt);
      }
    }
    if (uv_vec.size() < 3) return false;
    std::vector<cv::Point2f> hull_f;
    cv::convexHull(uv_vec, hull_f);
    out_hull.clear();
    out_hull.reserve(hull_f.size());
    for (const auto& p : hull_f) {
      out_hull.emplace_back(static_cast<int>(std::lround(p.x)), static_cast<int>(std::lround(p.y)));
    }
    if (out_hull.size() < 3) return false;

    const double scale = 0.50;
    cv::Mat gray_small, eq_small, edges_small, inv_edges, dist_small;
    cv::resize(gray_full, gray_small, cv::Size(), scale, scale, cv::INTER_AREA);
    if (clahe_) clahe_->apply(gray_small, eq_small);
    else eq_small = gray_small;
    const double med = std::max(30.0, cv::mean(eq_small)[0]);
    const double lo_th = std::clamp(0.45 * med, 28.0, 70.0);
    const double hi_th = std::clamp(1.25 * med, 85.0, 175.0);
    cv::Canny(eq_small, edges_small, lo_th, hi_th);
    cv::bitwise_not(edges_small, inv_edges);
    cv::distanceTransform(inv_edges, dist_small, cv::DIST_L2, 3);
    out_edge_px = score_edge_residual_px(dist_small, out_hull, scale);
    return true;
  }

  // Multi-placement-mode (upright/flat_xy/side_xz) chamfered STL silhouette + CLAHE Canny DT tracker
  bool track_or_init_box_6dof(
      const cv::Mat& fg_full,
      const cv::Mat& gray_full,
      double seed_x,
      double seed_y,
      int& out_mode_idx,
      double& out_x,
      double& out_y,
      double& out_yaw,
      double& out_tilt,
      double& out_iou,
      double& out_edge_px,
      std::array<cv::Point2f, 8>& out_uv,
      bool commit_lock = true) {
    if (!has_extrinsics_ || modes_.empty()) return false;
    const double scale = 0.50;
    cv::Mat fg_small, gray_small, eq_small, edges_small, inv_edges, dist_small;
    cv::resize(fg_full, fg_small, cv::Size(), scale, scale, cv::INTER_NEAREST);
    cv::resize(gray_full, gray_small, cv::Size(), scale, scale, cv::INTER_AREA);
    // Harbin day/night exposure-resilient CLAHE + adaptive Canny thresholds
    if (clahe_) {
      clahe_->apply(gray_small, eq_small);
    } else {
      eq_small = gray_small;
    }
    const double med = std::max(30.0, cv::mean(eq_small)[0]);
    const double lo_th = std::clamp(0.45 * med, 28.0, 70.0);
    const double hi_th = std::clamp(1.25 * med, 85.0, 175.0);
    cv::Canny(eq_small, edges_small, lo_th, hi_th);
    cv::bitwise_not(edges_small, inv_edges);
    cv::distanceTransform(inv_edges, dist_small, cv::DIST_L2, 3);

    auto eval_pose = [&](int mi, double x, double y, double yaw, double tilt,
                         double& iou, double& edge_px, std::array<cv::Point2f, 8>& uv_tmp) -> double {
      std::vector<cv::Point> hull;
      if (!project_mode_box(K_overhead_, T_overhead_base_, modes_[static_cast<size_t>(mi)],
                            x, y, yaw, tilt, table_z_, uv_tmp, hull, &stl_outline_verts_)) {
        iou = 0.0;
        edge_px = 25.0;
        return -1e6;
      }
      iou = score_hull_iou_on_mask(fg_small, hull, scale);
      edge_px = score_edge_residual_px(dist_small, hull, scale);
      // Joint Benchy-style score: chamfered STL silhouette IoU + sharp Canny edge snap
      return iou - 0.055 * std::min(edge_px, 15.0);
    };

    double best_score = -1e9;
    int best_mi = track_locked_ ? track_mode_idx_ : 0;
    double best_x = track_locked_ ? track_x_ : seed_x;
    double best_y = track_locked_ ? track_y_ : seed_y;
    double best_yaw = track_locked_ ? track_yaw_ : 0.0;
    double best_tilt = track_locked_ ? track_tilt_ : 0.0;
    double best_iou = 0.0;
    double best_edge = 25.0;
    std::array<cv::Point2f, 8> best_uv{};

    // Fast tracking pass around locked pose (takes <3 ms!)
    if (track_locked_) {
      double iou = 0.0, ep = 25.0;
      std::array<cv::Point2f, 8> uv_tmp{};
      best_score = eval_pose(best_mi, best_x, best_y, best_yaw, best_tilt, iou, ep, uv_tmp);
      best_iou = iou;
      best_edge = ep;
      best_uv = uv_tmp;
      // Local refinement (dx/dy ±15mm -> ±5mm, dyaw ±6° -> ±2°)
      for (const auto& [sxy, sdeg] : std::array<std::pair<double, int>, 2>{{{0.015, 6}, {0.005, 2}}}) {
        const double bx = best_x, by = best_y, byaw = best_yaw;
        for (double dx : {-sxy, 0.0, sxy}) {
          for (double dy : {-sxy, 0.0, sxy}) {
            for (int dd : {-sdeg, 0, sdeg}) {
              const double sc = eval_pose(best_mi, bx + dx, by + dy, byaw + dd * M_PI / 180.0, best_tilt, iou, ep, uv_tmp);
              if (sc > best_score) {
                best_score = sc; best_x = bx + dx; best_y = by + dy; best_yaw = byaw + dd * M_PI / 180.0;
                best_iou = iou; best_edge = ep; best_uv = uv_tmp;
              }
            }
          }
        }
      }
      // Tighten hysteresis: release lock promptly within 4 frames (~0.13 s) when workpiece is removed
      if (best_iou < 0.30 || best_edge > 9.0) {
        if (++lost_lock_frames_ >= 4) {
          track_locked_ = false;
          lost_lock_frames_ = 0;
          cand_confirm_count_ = 0;
          best_score = -1e9;
        }
      } else {
        lost_lock_frames_ = 0;
      }
    }

    // Full multi-placement-mode acquisition (competes upright / flat_xy / side_xz across 360°)
    if (!track_locked_) {
      for (int mi = 0; mi < static_cast<int>(modes_.size()); ++mi) {
        // Gentle physical prior (+0.04) favoring upright when top-down silhouette is nearly identical to side_xz
        const double mode_prior = (modes_[static_cast<size_t>(mi)].name == "upright") ? 0.04 : 0.0;
        for (int deg = -90; deg < 90; deg += 10) {
          double iou = 0.0, ep = 25.0;
          std::array<cv::Point2f, 8> uv_tmp{};
          const double yaw = static_cast<double>(deg) * M_PI / 180.0;
          const double sc = eval_pose(mi, seed_x, seed_y, yaw, 0.0, iou, ep, uv_tmp) + mode_prior;
          if (sc > best_score) {
            best_score = sc; best_mi = mi; best_x = seed_x; best_y = seed_y;
            best_yaw = yaw; best_tilt = 0.0; best_iou = iou; best_edge = ep; best_uv = uv_tmp;
          }
        }
      }
      if (best_iou < 0.22) return false;
      for (const auto& [sxy, sdeg] : std::array<std::pair<double, int>, 3>{{{0.070, 8}, {0.025, 4}, {0.008, 1}}}) {
        const double bx = best_x, by = best_y, byaw = best_yaw;
        for (double dx : {-sxy, 0.0, sxy}) {
          for (double dy : {-sxy, 0.0, sxy}) {
            for (int dd : {-sdeg, 0, sdeg}) {
              double iou = 0.0, ep = 25.0;
              std::array<cv::Point2f, 8> uv_tmp{};
              const double sc = eval_pose(best_mi, bx + dx, by + dy, byaw + dd * M_PI / 180.0, 0.0, iou, ep, uv_tmp);
              if (sc > best_score) {
                best_score = sc; best_x = bx + dx; best_y = by + dy; best_yaw = byaw + dd * M_PI / 180.0;
                best_iou = iou; best_edge = ep; best_uv = uv_tmp;
              }
            }
          }
        }
      }
    }

    // Strict initial acquisition gate: rejects shadow/curtain false locks (e.g. IoU 40.3%, Edge 6.7 px)
    // while cleanly passing real workpieces (measured IoU 55–80%, Edge 1.4–2.5 px).
    if (!track_locked_ && (best_iou < 0.48 || best_edge > 4.5)) return false;
    if (track_locked_) {
      if (commit_lock) {
        // Smooth EMA temporal filter so the locked 3D wireframe stays rock-steady with zero jitter!
        constexpr double kAlpha = 0.22;
        double dyaw = best_yaw - track_yaw_;
        while (dyaw > M_PI) dyaw -= 2.0 * M_PI;
        while (dyaw < -M_PI) dyaw += 2.0 * M_PI;
        track_x_ = (1.0 - kAlpha) * track_x_ + kAlpha * best_x;
        track_y_ = (1.0 - kAlpha) * track_y_ + kAlpha * best_y;
        track_yaw_ = track_yaw_ + kAlpha * dyaw;
        track_tilt_ = (1.0 - kAlpha) * track_tilt_ + kAlpha * best_tilt;
        std::vector<cv::Point> hull_s;
        project_mode_box(K_overhead_, T_overhead_base_, modes_[static_cast<size_t>(track_mode_idx_)],
                         track_x_, track_y_, track_yaw_, track_tilt_, table_z_, best_uv, hull_s, &stl_outline_verts_);
        best_mi = track_mode_idx_;
        best_x = track_x_; best_y = track_y_; best_yaw = track_yaw_; best_tilt = track_tilt_;
      }
    } else if (commit_lock) {
      track_locked_ = true;
      lost_lock_frames_ = 0;
      track_mode_idx_ = best_mi;
      track_x_ = best_x;
      track_y_ = best_y;
      track_yaw_ = best_yaw;
      track_tilt_ = best_tilt;
    }

    out_mode_idx = best_mi;
    out_x = best_x;
    out_y = best_y;
    out_yaw = best_yaw;
    out_tilt = best_tilt;
    out_iou = best_iou;
    out_edge_px = best_edge;
    out_uv = best_uv;
    return true;
  }

  void update_optical_flow(const cv::Mat& gray, const cv::Mat& wp_mask) {
    last_flow_pts_ = 0;
    if (prev_gray_.empty() || prev_gray_.size() != gray.size()) {
      prev_gray_ = gray.clone();
      cv::goodFeaturesToTrack(gray, prev_flow_pts_, 60, 0.05, 8.0, wp_mask);
      return;
    }
    if (prev_flow_pts_.size() < 12) {
      cv::goodFeaturesToTrack(prev_gray_, prev_flow_pts_, 60, 0.05, 8.0, wp_mask);
    }
    if (prev_flow_pts_.size() >= 6) {
      std::vector<cv::Point2f> next_pts;
      std::vector<uchar> status;
      std::vector<float> err;
      cv::calcOpticalFlowPyrLK(prev_gray_, gray, prev_flow_pts_, next_pts, status, err);
      std::vector<cv::Point2f> good_next;
      double sum_du = 0.0, sum_dv = 0.0;
      for (size_t i = 0; i < status.size(); ++i) {
        if (status[i] && err[i] < 12.0f) {
          good_next.push_back(next_pts[i]);
          sum_du += (next_pts[i].x - prev_flow_pts_[i].x);
          sum_dv += (next_pts[i].y - prev_flow_pts_[i].y);
        }
      }
      last_flow_pts_ = static_cast<int>(good_next.size());
      if (track_locked_ && last_flow_pts_ >= 8 && has_homography_) {
        const double du = sum_du / static_cast<double>(last_flow_pts_);
        const double dv = sum_dv / static_cast<double>(last_flow_pts_);
        if (std::hypot(du, dv) < 40.0) {
          const cv::Point2d p0 = pixel_to_plane(H_mid_, width_ * 0.5, height_ * 0.5);
          const cv::Point2d p1 = pixel_to_plane(H_mid_, width_ * 0.5 + du, height_ * 0.5 + dv);
          track_x_ += (p1.x - p0.x);
          track_y_ += (p1.y - p0.y);
        }
      }
      prev_flow_pts_ = good_next;
    }
    prev_gray_ = gray.clone();
  }

  std::vector<cv::Point> project_aabb_to_poly_uv(
      double x0, double x1, double y0, double y1, double z0, double z1, int cols, int rows) const {
    std::vector<cv::Point> pts;
    if (!has_extrinsics_) return pts;
    const double fx = K_overhead_.at<double>(0, 0), fy = K_overhead_.at<double>(1, 1);
    const double u0 = K_overhead_.at<double>(0, 2), v0 = K_overhead_.at<double>(1, 2);
    for (double bx : {x0, x1}) {
      for (double by : {y0, y1}) {
        for (double bz : {z0, z1}) {
          const double cx = T_overhead_base_.at<double>(0, 0) * bx + T_overhead_base_.at<double>(0, 1) * by +
                            T_overhead_base_.at<double>(0, 2) * bz + T_overhead_base_.at<double>(0, 3);
          const double cy = T_overhead_base_.at<double>(1, 0) * bx + T_overhead_base_.at<double>(1, 1) * by +
                            T_overhead_base_.at<double>(1, 2) * bz + T_overhead_base_.at<double>(1, 3);
          const double cz = T_overhead_base_.at<double>(2, 0) * bx + T_overhead_base_.at<double>(2, 1) * by +
                            T_overhead_base_.at<double>(2, 2) * bz + T_overhead_base_.at<double>(2, 3);
          if (cz > 0.1) {
            const int u = std::clamp(static_cast<int>(std::lround(fx * (cx / cz) + u0)), 0, std::max(0, cols - 1));
            const int v = std::clamp(static_cast<int>(std::lround(fy * (cy / cz) + v0)), 0, std::max(0, rows - 1));
            pts.emplace_back(u, v);
          }
        }
      }
    }
    std::vector<cv::Point> hull;
    if (pts.size() >= 3) cv::convexHull(pts, hull);
    return hull;
  }

  void ensure_three_table_polygons(int cols, int rows) {
    if (!has_extrinsics_ || (!table_poly_uv_.empty() && poly_img_cols_ == cols && poly_img_rows_ == rows)) return;
    poly_img_cols_ = cols;
    poly_img_rows_ = rows;
    // 1. Wooden workpiece table full active volume (Y up to 1.38 m; maroon curtain rejected by metallic HSV S<=95 filter)
    //    and front counterweight/base-table lip (Y < 0.46 m)
    table_poly_uv_ = project_aabb_to_poly_uv(-0.35, 1.44, 0.46, 1.38, table_z_, table_z_ + 0.46, cols, rows);
    // 1b. Core unobstructed wooden tabletop surface (Y in [0.50, 1.15]) for exposure/WB reference,
    //     keeping the dark rear maroon curtain out of white-balance and luminance scaling.
    table_wb_poly_uv_ = project_aabb_to_poly_uv(-0.25, 1.35, 0.50, 1.15, table_z_, table_z_ + 0.02, cols, rows);
    // 2. Slot table tight surface footprint (keeps chairs/floor out of white-balance ROI)
    slot_table_poly_uv_ = project_aabb_to_poly_uv(0.49, 1.72, -0.45, 0.39, -0.04, 0.05, cols, rows);
    // 3. Robot base table rear silver+blue counterweight exclusion zone (measured top rim reaches Y=0.487 m at Z=0.085 m)
    counterweight_poly_uv_ = project_aabb_to_poly_uv(-0.15, 0.32, 0.08, 0.495, 0.00, 0.095, cols, rows);
    // 4. Aluminum slot-table front rail & inter-table seam exclusion band (Y in [0.35, 0.43], Z in [-0.06, 0.04])
    slot_front_edge_poly_uv_ = project_aabb_to_poly_uv(0.49, 1.72, 0.35, 0.43, -0.06, 0.04, cols, rows);
    // 5. Pure aerial inter-table air corridor ROI (strictly above aluminum front edge & disjoint from table seam)
    corridor_poly_uv_ = project_aabb_to_poly_uv(0.50, 1.04, 0.16, 0.36, 0.06, 0.46, cols, rows);
  }

  void draw_overlay(cv::Mat& vis, bool locked, const std::array<cv::Point2f, 8>& uv,
                    const std::string& mode_name, double iou, double edge_px, double live_fps,
                    double proc_fps, bool obs_det = false, bool bg_tinted = false,
                    bool arm_occl_hold = false, bool in_hand_mode = false,
                    bool corridor_enabled = true) const {
    // 1. Draw projected 3-table & strict corridor ROI boundaries (subtle guides)
    if (has_extrinsics_ && table_poly_uv_.size() >= 3) {
      cv::polylines(vis, table_poly_uv_, true, cv::Scalar(120, 190, 90), 1, cv::LINE_AA);
    }
    if (has_extrinsics_ && slot_table_poly_uv_.size() >= 3) {
      cv::polylines(vis, slot_table_poly_uv_, true, cv::Scalar(90, 145, 200), 1, cv::LINE_AA);
    }
    if (has_extrinsics_ && counterweight_poly_uv_.size() >= 3) {
      cv::polylines(vis, counterweight_poly_uv_, true, cv::Scalar(70, 70, 210), 1, cv::LINE_AA);
    }
    if (has_extrinsics_ && corridor_poly_uv_.size() >= 3) {
      cv::polylines(vis, corridor_poly_uv_, true,
                    obs_det ? cv::Scalar(40, 40, 255) : cv::Scalar(180, 110, 220), obs_det ? 2 : 1, cv::LINE_AA);
    }
    // 2. Project pure slot-body 3D CAD bounding box using LIVE slot_origin & slot_rot (amber)
    if (has_extrinsics_) {
      constexpr double sx0 = -0.1431, sx1 = 0.010, sy0 = -0.430, sy1 = 0.044, sz0 = -0.435, sz1 = 0.0;
      std::array<double, 3> so{};
      std::array<double, 9> sr{};
      {
        std::lock_guard<std::mutex> lk(state_mtx_);
        so = slot_origin_;
        sr = slot_rot_;
      }
      std::array<cv::Point2f, 8> suv{};
      bool slot_vis_ok = true;
      int idx = 0;
      for (double dx : {sx0, sx1}) {
        for (double dy : {sy0, sy1}) {
          for (double dz : {sz0, sz1}) {
            const double wx = so[0] + sr[0] * dx + sr[1] * dy + sr[2] * dz;
            const double wy = so[1] + sr[3] * dx + sr[4] * dy + sr[5] * dz;
            const double wz = so[2] + sr[6] * dx + sr[7] * dy + sr[8] * dz;
            const double cx = T_overhead_base_.at<double>(0, 0) * wx + T_overhead_base_.at<double>(0, 1) * wy +
                              T_overhead_base_.at<double>(0, 2) * wz + T_overhead_base_.at<double>(0, 3);
            const double cy = T_overhead_base_.at<double>(1, 0) * wx + T_overhead_base_.at<double>(1, 1) * wy +
                              T_overhead_base_.at<double>(1, 2) * wz + T_overhead_base_.at<double>(1, 3);
            const double cz = T_overhead_base_.at<double>(2, 0) * wx + T_overhead_base_.at<double>(2, 1) * wy +
                              T_overhead_base_.at<double>(2, 2) * wz + T_overhead_base_.at<double>(2, 3);
            if (cz <= 0.1) { slot_vis_ok = false; break; }
            const double u = K_overhead_.at<double>(0, 0) * (cx / cz) + K_overhead_.at<double>(0, 2);
            const double v = K_overhead_.at<double>(1, 1) * (cy / cz) + K_overhead_.at<double>(1, 2);
            suv[static_cast<size_t>(idx++)] = cv::Point2f(static_cast<float>(u), static_cast<float>(v));
          }
          if (!slot_vis_ok) break;
        }
        if (!slot_vis_ok) break;
      }
      if (slot_vis_ok) {
        const cv::Scalar amber(56, 180, 248);
        for (const auto& [i, j] : kBoxEdges) {
          cv::line(vis, suv[static_cast<size_t>(i)], suv[static_cast<size_t>(j)], amber, 2, cv::LINE_AA);
        }
        cv::putText(vis, "SLOT 6DOF", suv[0] + cv::Point2f(4, -6), cv::FONT_HERSHEY_SIMPLEX, 0.45, amber, 1, cv::LINE_AA);
      }
    }
    // 3. Draw live 6-DOF workpiece 3D CAD bounding box (IN-HAND amber-green / HOLD pale cyan / LOCK vivid cyan)
    if (in_hand_mode) {
      const cv::Scalar inhand_col(90, 232, 160);
      for (const auto& [i, j] : kBoxEdges) {
        cv::line(vis, uv[static_cast<size_t>(i)], uv[static_cast<size_t>(j)], inhand_col, 2, cv::LINE_AA);
      }
      for (const auto& p : uv) {
        cv::circle(vis, p, 3, cv::Scalar(120, 245, 185), -1, cv::LINE_AA);
      }
      std::ostringstream wtag;
      wtag << std::fixed << std::setprecision(1) << "IN-HAND FK | Edge " << edge_px << "px";
      cv::putText(vis, wtag.str(), uv[0] + cv::Point2f(4, -6), cv::FONT_HERSHEY_SIMPLEX, 0.48, inhand_col, 1, cv::LINE_AA);
    } else if (locked) {
      const cv::Scalar box_col = arm_occl_hold ? cv::Scalar(225, 215, 130) : cv::Scalar(248, 224, 56);
      const cv::Scalar dot_col = arm_occl_hold ? cv::Scalar(210, 200, 120) : cv::Scalar(71, 224, 253);
      for (const auto& [i, j] : kBoxEdges) {
        cv::line(vis, uv[static_cast<size_t>(i)], uv[static_cast<size_t>(j)], box_col, 2, cv::LINE_AA);
      }
      for (const auto& p : uv) {
        cv::circle(vis, p, 3, dot_col, -1, cv::LINE_AA);
      }
      std::ostringstream wtag;
      wtag << std::fixed << std::setprecision(0)
           << (arm_occl_hold ? "HOLD [ARM_OCCL] [" : "WP [")
           << (track_x_ * 1000.0) << "," << (track_y_ * 1000.0)
           << "]mm " << (track_yaw_ * 180.0 / M_PI) << "deg";
      cv::putText(vis, wtag.str(), uv[0] + cv::Point2f(4, -6), cv::FONT_HERSHEY_SIMPLEX, 0.48, box_col, 1, cv::LINE_AA);
    }
    std::ostringstream hud;
    hud << std::fixed << std::setprecision(1);
    if (in_hand_mode) {
      hud << "IN-HAND FK | Edge " << edge_px << " px";
    } else if (arm_occl_hold) {
      hud << "HOLD [ARM_OCCL] | IoU " << (iou * 100.0) << "% | Edge " << edge_px << " px";
    } else {
      hud << (locked ? ("LOCK [" + mode_name + "]") : "SEARCHING")
          << " | IoU " << (iou * 100.0) << "% | Edge " << edge_px << " px | LK "
          << last_flow_pts_ << " pts";
    }
    hud << " | cam " << live_fps << "/proc " << proc_fps << " FPS";
    if (bg_tinted) {
      hud << " | BG_TINT · OBS_MUTED";
    } else if (!corridor_enabled) {
      hud << " | OBS_OFF";
    }
    const int hud_w = std::min(vis.cols - 8, (bg_tinted || !corridor_enabled) ? 800 : 660);
    cv::rectangle(vis, cv::Point(8, 8), cv::Point(hud_w, 34), cv::Scalar(15, 23, 42), -1);
    const cv::Scalar hud_col = in_hand_mode
        ? cv::Scalar(90, 232, 160)
        : (arm_occl_hold ? cv::Scalar(225, 215, 130)
                         : (locked ? cv::Scalar(248, 224, 56) : cv::Scalar(148, 163, 184)));
    cv::putText(vis, hud.str(), cv::Point(14, 26), cv::FONT_HERSHEY_SIMPLEX, 0.50, hud_col, 1, cv::LINE_AA);
  }

  void tick() {
    const auto tp_now = std::chrono::steady_clock::now();
    if (last_tick_tp_.time_since_epoch().count() > 0) {
      const double dt = std::chrono::duration<double>(tp_now - last_tick_tp_).count();
      if (dt > 1e-4) ema_fps_ = 0.85 * ema_fps_ + 0.15 * (1.0 / dt);
    }
    last_tick_tp_ = tp_now;

    bool obstacle_detected = false;
    double obs_area = 0.0;
    double last_wp_iou = track_locked_ ? last_wp_iou_ : 0.0;
    double last_edge_px = track_locked_ ? last_edge_px_ : 25.0;
    std::string active_mode = modes_.empty() ? "upright" : modes_.front().name;
    cv::Point2d obs_xy(0.0, 0.0);
    bool bg_tinted = last_bg_tinted_;
    bool arm_occl_hold = last_arm_occl_hold_;
    double arm_occl_ratio = last_arm_occl_ratio_;
    const bool carrying_now = carrying_.load();
    const bool force_reset = reset_tracker_req_.exchange(false);
    if ((prev_carrying_ && !carrying_now) || (force_reset && !carrying_now)) {
      // Carrying falling edge or explicit release/detach event: unconditionally clear latched IN-HAND FK,
      // ARM_OCCL hold, and stale tabletop lock so the detector cleanly reacquires the placed workpiece.
      last_in_hand_mode_ = false;
      last_in_hand_edge_px_ = 25.0;
      last_arm_occl_hold_ = false;
      last_arm_occl_ratio_ = 0.0;
      arm_occl_active_ = false;
      track_locked_ = false;
      lost_lock_frames_ = 0;
      cand_confirm_count_ = 0;
      last_wp_iou_ = 0.0;
      last_edge_px_ = 25.0;
      last_locked_wp_hull_.clear();
      RCLCPP_INFO(get_logger(), "Tracker reset (release/detach/carrying=false): cleared IN-HAND FK, ARM_OCCL & stale lock");
    }
    prev_carrying_ = carrying_now;
    bool in_hand_mode = carrying_now ? last_in_hand_mode_ : false;
    double in_hand_edge_px = in_hand_mode ? last_in_hand_edge_px_ : 25.0;
    const bool corridor_enabled = enable_corridor_obstacle_.load();
    if (in_hand_mode) {
      active_mode = "in_hand_fk";
      last_edge_px = in_hand_edge_px;
    } else if (track_locked_ && !modes_.empty()) {
      active_mode = modes_[static_cast<size_t>(std::min<int>(track_mode_idx_, static_cast<int>(modes_.size()) - 1))].name;
    }

    cv::Mat raw_frame;
    bool got_frame = false;
    {
      std::lock_guard<std::mutex> lk(frame_mtx_);
      if (frame_seq_ != last_processed_seq_ && !latest_raw_frame_.empty()) {
        raw_frame = latest_raw_frame_.clone();
        last_processed_seq_ = frame_seq_;
        got_frame = true;
      }
    }

    if (got_frame) {
      cv::Mat frame;
      if (has_extrinsics_ && has_dist_ && !undistort_map1_.empty()) {
        if (raw_frame.cols != width_ || raw_frame.rows != height_) {
          cv::initUndistortRectifyMap(
              K_overhead_, dist_overhead_, cv::Mat(), K_overhead_,
              raw_frame.size(), CV_16SC2, undistort_map1_, undistort_map2_);
        }
        cv::remap(raw_frame, frame, undistort_map1_, undistort_map2_, cv::INTER_LINEAR);
      } else {
        frame = raw_frame;
      }

      cv::Mat bgr_blur, gray, blur;
      cv::GaussianBlur(frame, bgr_blur, cv::Size(7, 7), 1.5);
      cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);
      cv::cvtColor(bgr_blur, blur, cv::COLOR_BGR2GRAY);

      std::array<cv::Point2f, 8> box_uv{};
      bool ok_3d = false;
      bg_tinted = false;
      arm_occl_hold = false;
      arm_occl_ratio = 0.0;
      in_hand_mode = false;
      in_hand_edge_px = 25.0;
      cv::Mat fg;
      if (bg_bgr_.empty() || bg_bgr_.size() != bgr_blur.size()) {
        // Wait >= 15 frames (~0.5 s at 30 fps) on fresh boot before persisting runtime background
        // so USB AWB/AE settles; writes ONLY to gitignored runtime_bg_path_ (never mutates config/real/).
        if (!save_next_bg_ || frame_seq_ >= 15) {
          bg_bgr_ = bgr_blur.clone();
          bg_gray_ = blur.clone();
          cv::cvtColor(bg_bgr_, bg_lab_, cv::COLOR_BGR2Lab);
          if (save_next_bg_ && !runtime_bg_path_.empty()) {
            try {
              const std::filesystem::path p(runtime_bg_path_);
              if (p.has_parent_path()) std::filesystem::create_directories(p.parent_path());
              cv::imwrite(runtime_bg_path_, frame);
              RCLCPP_INFO(get_logger(), "Persisted AWB-settled empty wooden-table background -> %s",
                          runtime_bg_path_.c_str());
            } catch (const std::exception& e) {
              RCLCPP_WARN(get_logger(), "Failed to persist runtime background %s: %s",
                          runtime_bg_path_.c_str(), e.what());
            }
            save_next_bg_ = false;
          }
        }
      } else {
        ensure_three_table_polygons(frame.cols, frame.rows);
        // Gray-world ROI white-balance neutralization on BOTH bg and cur inside static core table+slot ROI:
        // neutralizes even severe cold-boot AWB tint shifts (e.g., green cast) without drowning real obstacles!
        cv::Mat wb_roi;
        const auto& wb_table_poly = table_wb_poly_uv_.size() >= 3 ? table_wb_poly_uv_ : table_poly_uv_;
        if (has_extrinsics_ && wb_table_poly.size() >= 3 && slot_table_poly_uv_.size() >= 3) {
          wb_roi = cv::Mat::zeros(bgr_blur.size(), CV_8U);
          cv::fillConvexPoly(wb_roi, wb_table_poly, cv::Scalar(255));
          cv::fillConvexPoly(wb_roi, slot_table_poly_uv_, cv::Scalar(255));
        }
        auto wb_neutralize = [&](const cv::Mat& src, double* out_cast_ratio) -> cv::Mat {
          const cv::Scalar m = wb_roi.empty() ? cv::mean(src) : cv::mean(src, wb_roi);
          const double gray_m = std::max(10.0, (m[0] + m[1] + m[2]) / 3.0);
          if (out_cast_ratio) {
            const double mn = std::max(1.0, std::min({m[0], m[1], m[2]}));
            const double mx = std::max({m[0], m[1], m[2]});
            *out_cast_ratio = mx / mn;
          }
          cv::Mat ch_in[3];
          cv::split(src, ch_in);
          for (int c = 0; c < 3; ++c) {
            const double gain = std::clamp(gray_m / std::max(m[c], 5.0), 0.45, 2.20);
            ch_in[c].convertTo(ch_in[c], CV_8U, gain);
          }
          cv::Mat dst;
          cv::merge(ch_in, 3, dst);
          return dst;
        };
        double bg_cast_ratio = 1.0;
        const cv::Mat bg_norm = wb_neutralize(bg_bgr_, &bg_cast_ratio);
        bg_tinted = (bg_cast_ratio > 1.80);
        double cur_cast_ratio = 1.0;
        const cv::Mat cur_wb_check = wb_neutralize(bgr_blur, &cur_cast_ratio);
        (void)cur_wb_check;

        // Precompute metallic low-saturation mask once when live AWB is clean (reused by exposure ROI & wp_fg)
        cv::Mat low_sat_mask;
        cv::Mat exp_roi = wb_roi;
        if (cur_cast_ratio <= 1.60) {
          cv::Mat hsv_cur, hsv_ch[3], red_h_lo, red_h_hi, red_hue, red_sat, red_clutter, not_red, bright_ok;
          cv::cvtColor(bgr_blur, hsv_cur, cv::COLOR_BGR2HSV);
          cv::split(hsv_cur, hsv_ch);
          cv::compare(hsv_ch[1], cv::Scalar(95), low_sat_mask, cv::CMP_LE);
          cv::compare(hsv_ch[0], cv::Scalar(14), red_h_lo, cv::CMP_LE);
          cv::compare(hsv_ch[0], cv::Scalar(162), red_h_hi, cv::CMP_GE);
          cv::bitwise_or(red_h_lo, red_h_hi, red_hue);
          cv::compare(hsv_ch[1], cv::Scalar(65), red_sat, cv::CMP_GT);
          cv::bitwise_and(red_hue, red_sat, red_clutter);
          cv::bitwise_not(red_clutter, not_red);
          cv::bitwise_and(low_sat_mask, not_red, low_sat_mask);
          if (!wb_roi.empty()) {
            // Exclude vivid colored / dark cloth pixels from luminance scaling so touching red cloth
            // never drags table brightness estimation down.
            cv::compare(hsv_ch[2], cv::Scalar(55), bright_ok, cv::CMP_GE);
            cv::Mat exp_cand;
            cv::bitwise_and(wb_roi, low_sat_mask, exp_cand);
            cv::bitwise_and(exp_cand, bright_ok, exp_cand);
            if (cv::countNonZero(exp_cand) >= 5000) {
              exp_roi = exp_cand;
            }
          }
        }

        cv::Mat combined_diff;
        if (bg_tinted) {
          // Severely channel-crushed legacy background (e.g., Dec 24 cold-boot neon-green bg B=23, G=148):
          // 3-channel gray-world gain clamping explodes on the crushed channel; fall back cleanly to the
          // well-exposed dominant channel luminance-matched inside exp_roi until clean bg is recaptured.
          const cv::Scalar mb = exp_roi.empty() ? cv::mean(bg_bgr_) : cv::mean(bg_bgr_, exp_roi);
          const cv::Scalar mc = exp_roi.empty() ? cv::mean(bgr_blur) : cv::mean(bgr_blur, exp_roi);
          int dom_c = 1;
          if (mb[0] >= mb[1] && mb[0] >= mb[2]) dom_c = 0;
          else if (mb[2] >= mb[0] && mb[2] >= mb[1]) dom_c = 2;
          cv::Mat bg_ch[3], cur_ch[3], bg_dom_norm;
          cv::split(bg_bgr_, bg_ch);
          cv::split(bgr_blur, cur_ch);
          const double scale_dom = std::clamp(mc[dom_c] / std::max(mb[dom_c], 5.0), 0.40, 2.50);
          bg_ch[dom_c].convertTo(bg_dom_norm, CV_8U, scale_dom);
          cv::absdiff(cur_ch[dom_c], bg_dom_norm, combined_diff);
        } else {
          cv::Mat bgr_norm = wb_neutralize(bgr_blur, nullptr);
          // Match overall luminance inside exp_roi
          cv::Mat bg_ng, cu_ng;
          cv::cvtColor(bg_norm, bg_ng, cv::COLOR_BGR2GRAY);
          cv::cvtColor(bgr_norm, cu_ng, cv::COLOR_BGR2GRAY);
          const double l_bg = exp_roi.empty() ? cv::mean(bg_ng)[0] : cv::mean(bg_ng, exp_roi)[0];
          const double l_cu = exp_roi.empty() ? cv::mean(cu_ng)[0] : cv::mean(cu_ng, exp_roi)[0];
          bgr_norm.convertTo(bgr_norm, CV_8U, std::clamp(l_bg / std::max(l_cu, 5.0), 0.50, 2.00));

          cv::Mat diff_bgr, ch[3], diff_max;
          cv::absdiff(bgr_norm, bg_norm, diff_bgr);
          cv::split(diff_bgr, ch);
          cv::max(ch[0], ch[1], diff_max);
          cv::max(diff_max, ch[2], diff_max);

          // Lab chroma boost when background itself has clean WB (cast_ratio <= 1.35)
          if (bg_cast_ratio <= 1.35) {
            cv::Mat bg_nlab, cur_lab, diff_lab, lch[3], chroma_diff;
            cv::cvtColor(bg_norm, bg_nlab, cv::COLOR_BGR2Lab);
            cv::cvtColor(bgr_norm, cur_lab, cv::COLOR_BGR2Lab);
            cv::absdiff(cur_lab, bg_nlab, diff_lab);
            cv::split(diff_lab, lch);
            cv::addWeighted(lch[1], 1.1, lch[2], 1.1, 0.0, chroma_diff);
            cv::max(diff_max, chroma_diff, combined_diff);
          } else {
            combined_diff = diff_max;
          }
        }

        const double eff_thresh = bg_tinted ? std::min(diff_thresh_, 24.0) : std::min(diff_thresh_, 28.0);
        cv::threshold(combined_diff, fg, eff_thresh, 255, cv::THRESH_BINARY);
        cv::Mat k_open = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5));
        cv::Mat k_close = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(13, 13));
        cv::morphologyEx(fg, fg, cv::MORPH_OPEN, k_open);
        cv::morphologyEx(fg, fg, cv::MORPH_CLOSE, k_close);

        maybe_reload_slot_latest_json();

        // 1. Multi-mode 6-DOF workpiece tracking FIRST (restricted strictly to projected wooden table,
        //    excluding counterweight & robot arm; scores top-5 contours instead of blindly trusting max area!).
        //    2026-12-28 Anti-clutter metallic low-saturation filter (applied ONLY to wp_mask, never corridor):
        //    Rejects vivid colored clutter of ANY hue (HSV S > 95) plus red/magenta fabric shadow fringes
        //    (S > 65 & H in [0..14] U [162..180]), while preserving raw silver Al (S~13-39), dark anodized
        //    6061-T6 (S<45), and warm overhead-lamp specular reflections on Al (H~18-35, S<=95).
        cv::Mat wp_fg;
        cv::threshold(combined_diff, wp_fg, eff_thresh, 255, cv::THRESH_BINARY);
        if (!low_sat_mask.empty()) {
          cv::bitwise_and(wp_fg, low_sat_mask, wp_fg);
        }
        cv::Mat k_wp_open = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5));
        cv::Mat k_wp_close = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(11, 11));
        cv::morphologyEx(wp_fg, wp_fg, cv::MORPH_OPEN, k_wp_open);
        cv::morphologyEx(wp_fg, wp_fg, cv::MORPH_CLOSE, k_wp_close);

        cv::Mat wp_mask = cv::Mat::zeros(wp_fg.size(), CV_8U);
        if (has_extrinsics_ && table_poly_uv_.size() >= 3) {
          cv::Mat poly_mask = cv::Mat::zeros(wp_fg.size(), CV_8U);
          cv::fillConvexPoly(poly_mask, table_poly_uv_, cv::Scalar(255));
          if (counterweight_poly_uv_.size() >= 3) {
            cv::fillConvexPoly(poly_mask, counterweight_poly_uv_, cv::Scalar(0));
          }
          cv::bitwise_and(wp_fg, poly_mask, wp_mask);
        } else {
          const int wx = std::clamp(static_cast<int>(workpiece_roi_norm_[0] * wp_fg.cols), 0, wp_fg.cols - 1);
          const int wy = std::clamp(static_cast<int>(workpiece_roi_norm_[1] * wp_fg.rows), 0, wp_fg.rows - 1);
          const int ww = std::clamp(static_cast<int>(workpiece_roi_norm_[2] * wp_fg.cols), 1, wp_fg.cols - wx);
          const int wh = std::clamp(static_cast<int>(workpiece_roi_norm_[3] * wp_fg.rows), 1, wp_fg.rows - wy);
          wp_fg(cv::Rect(wx, wy, ww, wh)).copyTo(wp_mask(cv::Rect(wx, wy, ww, wh)));
        }
        cv::Mat arm_mask;
        cv::Vec3d tcp_world(0.0, 0.0, 0.0);
        bool has_js_now = false;
        {
          std::lock_guard<std::mutex> lk(state_mtx_);
          has_js_now = has_js_;
        }
        apply_arm_self_mask(wp_mask, &arm_mask, &tcp_world);

        std::vector<cv::Point> locked_wp_hull;
        if (carrying_now && has_js_now && has_extrinsics_) {
          // 1a. IN-HAND FK real-time projection & slip check (never run tabletop homography search while carrying!)
          std::array<cv::Point2f, 8> ih_uv{};
          std::vector<cv::Point> ih_hull;
          double ih_edge = 25.0;
          if (project_in_hand_workpiece_fk(gray, ih_uv, ih_hull, ih_edge)) {
            in_hand_mode = true;
            in_hand_edge_px = ih_edge;
            last_edge_px = ih_edge;
            box_uv = ih_uv;
            locked_wp_hull = std::move(ih_hull);
            active_mode = "in_hand_fk";
            cand_confirm_count_ = 0;
            lost_lock_frames_ = 0;
          }
        } else {
          // 1b. Arm occlusion freeze check (HOLD [ARM_OCCL]) while locked on wooden table
          if (track_locked_ && has_js_now && has_extrinsics_) {
            if (!arm_mask.empty() && last_locked_wp_hull_.size() >= 3) {
              cv::Mat wp_hull_mask = cv::Mat::zeros(arm_mask.size(), CV_8U);
              cv::fillConvexPoly(wp_hull_mask, last_locked_wp_hull_, cv::Scalar(255));
              const double hull_px = static_cast<double>(cv::countNonZero(wp_hull_mask));
              if (hull_px >= 1.0) {
                cv::Mat overlap;
                cv::bitwise_and(arm_mask, wp_hull_mask, overlap);
                arm_occl_ratio = static_cast<double>(cv::countNonZero(overlap)) / hull_px;
              }
            }
            const bool tcp_over_wooden_table = (tcp_world[1] > 0.45 && tcp_world[2] < 0.70);
            if (arm_occl_ratio >= 0.12 || tcp_over_wooden_table) {
              if (!arm_occl_active_) {
                arm_occl_start_tp_ = tp_now;
                arm_occl_active_ = true;
              }
              const double occl_sec = std::chrono::duration<double>(tp_now - arm_occl_start_tp_).count();
              if (occl_sec >= 8.0) {
                // Expire stale ARM_OCCL freeze after 8.0 s so a moved/removed workpiece never stays ghost-locked!
                arm_occl_hold = false;
                arm_occl_active_ = false;
                track_locked_ = false;
                lost_lock_frames_ = 0;
                cand_confirm_count_ = 0;
                last_wp_iou_ = 0.0;
                last_edge_px_ = 25.0;
                last_locked_wp_hull_.clear();
                RCLCPP_INFO(get_logger(), "ARM_OCCL hold expired after %.1f s -> cleared stale lock for fresh search", occl_sec);
              } else {
                // Visual HUD hold ONLY: NEVER publish /overhead_usb/workpiece_coarse_pose while occluded!
                arm_occl_hold = true;
                lost_lock_frames_ = 0;
                ok_3d = true;
                box_uv = last_locked_box_uv_;
                locked_wp_hull = last_locked_wp_hull_;
                active_mode = modes_[static_cast<size_t>(track_mode_idx_)].name;
                last_wp_iou = last_wp_iou_;
                last_edge_px = last_edge_px_;
              }
            } else {
              arm_occl_active_ = false;
            }
          } else {
            arm_occl_active_ = false;
          }

          if (!arm_occl_hold) {
            update_optical_flow(gray, wp_mask);
            std::vector<std::vector<cv::Point>> contours;
            cv::findContours(wp_mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
            std::sort(contours.begin(), contours.end(),
                      [](const auto& a, const auto& b) { return cv::contourArea(a) > cv::contourArea(b); });
            const size_t max_cands = std::min<size_t>(contours.size(), 5);
            double best_cand_score = -1e9;
            int best_mi = 0;
            double best_ex = 0.0, best_ey = 0.0, best_eyaw = 0.0, best_etilt = 0.0;
            double best_ciou = 0.0, best_cedge = 25.0;
            std::array<cv::Point2f, 8> best_cuv{};
            std::vector<cv::Point> best_hull;
            for (size_t ci = 0; ci < max_cands; ++ci) {
              if (cv::contourArea(contours[ci]) < 1200.0) break;
              cv::Mat solid_wp = cv::Mat::zeros(wp_mask.size(), CV_8U);
              std::vector<cv::Point> cand_hull;
              cv::convexHull(contours[ci], cand_hull);
              cv::fillConvexPoly(solid_wp, cand_hull, cv::Scalar(255));
              cv::Moments m = cv::moments(contours[ci]);
              const double cu = (m.m00 > 1e-6) ? (m.m10 / m.m00) : 0.0;
              const double cv_p = (m.m00 > 1e-6) ? (m.m01 / m.m00) : 0.0;
              cv::Point2d p_mid = pixel_to_plane(H_mid_, cu, cv_p);

              int mode_idx = 0;
              double est_x = p_mid.x, est_y = p_mid.y, est_yaw = 0.0, est_tilt = 0.0;
              double c_iou = 0.0, c_edge = 25.0;
              std::array<cv::Point2f, 8> c_uv{};
              const bool c_ok = track_or_init_box_6dof(solid_wp, gray, p_mid.x, p_mid.y,
                                                       mode_idx, est_x, est_y, est_yaw, est_tilt,
                                                       c_iou, c_edge, c_uv, /*commit_lock=*/false);
              if (c_ok && est_x >= -0.35 && est_x <= 1.38 && est_y >= 0.54 && est_y <= 1.32 &&
                  std::hypot(est_x, est_y) <= 1.42) {
                const double sc = c_iou - 0.055 * std::min(c_edge, 15.0);
                if (sc > best_cand_score) {
                  best_cand_score = sc;
                  best_mi = mode_idx;
                  best_ex = est_x; best_ey = est_y; best_eyaw = est_yaw; best_etilt = est_tilt;
                  best_ciou = c_iou; best_cedge = c_edge;
                  best_cuv = c_uv;
                  best_hull = std::move(cand_hull);
                }
              }
            }
            if (best_cand_score > -1e8) {
              if (track_locked_) {
                lost_lock_frames_ = 0;
                constexpr double kAlpha = 0.22;
                double dyaw = best_eyaw - track_yaw_;
                while (dyaw > M_PI) dyaw -= 2.0 * M_PI;
                while (dyaw < -M_PI) dyaw += 2.0 * M_PI;
                track_x_ = (1.0 - kAlpha) * track_x_ + kAlpha * best_ex;
                track_y_ = (1.0 - kAlpha) * track_y_ + kAlpha * best_ey;
                track_yaw_ = track_yaw_ + kAlpha * dyaw;
                track_tilt_ = (1.0 - kAlpha) * track_tilt_ + kAlpha * best_etilt;
                std::vector<cv::Point> hull_s;
                project_mode_box(K_overhead_, T_overhead_base_, modes_[static_cast<size_t>(track_mode_idx_)],
                                 track_x_, track_y_, track_yaw_, track_tilt_, table_z_, best_cuv, hull_s, &stl_outline_verts_);
                best_mi = track_mode_idx_;
                best_ex = track_x_; best_ey = track_y_; best_eyaw = track_yaw_; best_etilt = track_tilt_;
                if (hull_s.size() >= 3) best_hull = std::move(hull_s);
                ok_3d = true;
              } else {
                // Require 3 spatially consistent consecutive frames (<=35 mm, <=10 deg) before committing lock
                double c_dyaw = best_eyaw - cand_yaw_;
                while (c_dyaw > M_PI) c_dyaw -= 2.0 * M_PI;
                while (c_dyaw < -M_PI) c_dyaw += 2.0 * M_PI;
                const bool consistent =
                    (cand_confirm_count_ > 0) &&
                    (best_mi == cand_mi_) &&
                    (std::hypot(best_ex - cand_x_, best_ey - cand_y_) <= 0.035) &&
                    (std::abs(c_dyaw) <= 10.0 * M_PI / 180.0);
                if (consistent) {
                  ++cand_confirm_count_;
                } else {
                  cand_confirm_count_ = 1;
                }
                cand_mi_ = best_mi;
                cand_x_ = best_ex;
                cand_y_ = best_ey;
                cand_yaw_ = best_eyaw;
                if (cand_confirm_count_ >= 3) {
                  track_locked_ = true;
                  lost_lock_frames_ = 0;
                  track_mode_idx_ = best_mi;
                  track_x_ = best_ex; track_y_ = best_ey; track_yaw_ = best_eyaw; track_tilt_ = best_etilt;
                  ok_3d = true;
                }
              }
              if (ok_3d) {
                last_wp_iou = best_ciou;
                last_edge_px = best_cedge;
                last_wp_iou_ = best_ciou;
                last_edge_px_ = best_cedge;
                box_uv = best_cuv;
                active_mode = modes_[static_cast<size_t>(best_mi)].name;
                locked_wp_hull = std::move(best_hull);
                last_locked_wp_hull_ = locked_wp_hull;
                last_locked_box_uv_ = box_uv;
                publish_coarse_6dof(modes_[static_cast<size_t>(best_mi)], best_ex, best_ey, best_eyaw, best_etilt);
              }
            } else {
              cand_confirm_count_ = 0;
              if (track_locked_ && ++lost_lock_frames_ >= 4) {
                track_locked_ = false;
                lost_lock_frames_ = 0;
                last_wp_iou_ = 0.0;
                last_edge_px_ = 25.0;
                last_locked_wp_hull_.clear();
              }
            }
          }
        }

        // 2. Dynamic corridor obstacle check STRICTLY inside pure aerial corridor ROI:
        //    - HARD-MUTED whenever bg_tinted==true or enable_corridor_obstacle==false!
        //    - Subtracts counterweight, aluminum front rail / inter-table seam, arm mask, AND tracked/in-hand workpiece hull;
        //    - Requires 3 consecutive consistent frames (center drift <= 80 mm) to eliminate single-frame flicker.
        if (bg_tinted || !corridor_enabled) {
          obstacle_detected = false;
          obs_area = 0.0;
          obs_confirm_count_ = 0;
        } else {
          cv::Mat fg_corridor = cv::Mat::zeros(fg.size(), CV_8U);
          if (has_extrinsics_ && corridor_poly_uv_.size() >= 3) {
            cv::Mat corr_mask = cv::Mat::zeros(fg.size(), CV_8U);
            cv::fillConvexPoly(corr_mask, corridor_poly_uv_, cv::Scalar(255));
            if (counterweight_poly_uv_.size() >= 3) {
              cv::fillConvexPoly(corr_mask, counterweight_poly_uv_, cv::Scalar(0));
            }
            if (slot_front_edge_poly_uv_.size() >= 3) {
              cv::fillConvexPoly(corr_mask, slot_front_edge_poly_uv_, cv::Scalar(0));
            }
            cv::bitwise_and(fg, corr_mask, fg_corridor);
          } else {
            const int rx = std::clamp(static_cast<int>(corridor_roi_norm_[0] * fg.cols), 0, fg.cols - 1);
            const int ry = std::clamp(static_cast<int>(corridor_roi_norm_[1] * fg.rows), 0, fg.rows - 1);
            const int rw = std::clamp(static_cast<int>(corridor_roi_norm_[2] * fg.cols), 1, fg.cols - rx);
            const int rh = std::clamp(static_cast<int>(corridor_roi_norm_[3] * fg.rows), 1, fg.rows - ry);
            fg(cv::Rect(rx, ry, rw, rh)).copyTo(fg_corridor(cv::Rect(rx, ry, rw, rh)));
          }
          apply_arm_self_mask(fg_corridor);
          if (locked_wp_hull.size() >= 3) {
            cv::Mat wp_excl = cv::Mat::zeros(fg_corridor.size(), CV_8U);
            cv::fillConvexPoly(wp_excl, locked_wp_hull, cv::Scalar(255));
            cv::dilate(wp_excl, wp_excl, cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(25, 25)));
            fg_corridor.setTo(0, wp_excl);
          }
          std::vector<std::vector<cv::Point>> obs_cnts;
          cv::findContours(fg_corridor, obs_cnts, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
          double cand_area = 0.0;
          bool has_cand = false;
          cv::Point2d cand_xy(0.0, 0.0);
          for (const auto& c : obs_cnts) {
            const double area = cv::contourArea(c);
            if (area < min_area_px_) continue;
            std::vector<cv::Point> oh;
            cv::convexHull(c, oh);
            const double solidity = area / std::max(1.0, cv::contourArea(oh));
            if (solidity < 0.38) continue;  // reject thin specular/floor reflection streaks
            if (area > cand_area) {
              cand_area = area;
              has_cand = true;
              cv::Moments m = cv::moments(c);
              if (m.m00 > 1e-6) {
                cand_xy = pixel_to_plane(H_table_, m.m10 / m.m00, m.m01 / m.m00);
              }
            }
          }
          if (has_cand) {
            if (obs_confirm_count_ > 0 &&
                std::hypot(cand_xy.x - obs_cand_xy_.x, cand_xy.y - obs_cand_xy_.y) <= 0.080) {
              ++obs_confirm_count_;
            } else {
              obs_confirm_count_ = 1;
            }
            obs_cand_xy_ = cand_xy;
            if (obs_confirm_count_ >= 3) {
              obstacle_detected = true;
              obs_area = cand_area;
              obs_xy = cand_xy;
            }
          } else {
            obs_confirm_count_ = 0;
          }
        }

        last_bg_tinted_ = bg_tinted;
        last_arm_occl_hold_ = arm_occl_hold;
        last_arm_occl_ratio_ = arm_occl_ratio;
        last_in_hand_mode_ = in_hand_mode;
        last_in_hand_edge_px_ = in_hand_edge_px;
        last_obstacle_detected_ = obstacle_detected;
        last_obs_area_ = obs_area;
        last_obs_xy_ = obs_xy;
      }

      const double dt_pub = std::chrono::duration<double>(tp_now - last_img_pub_).count();
      if (dt_pub >= img_pub_period_s_) {
        last_img_pub_ = tp_now;
        publish_bgr(image_pub_, frame);
        publish_compressed_jpeg(image_jpg_pub_, frame);
        cv::Mat overlay = frame.clone();
        draw_overlay(overlay, ok_3d, box_uv, active_mode, last_wp_iou, last_edge_px,
                     cap_ema_fps_.load(), ema_fps_, obstacle_detected, bg_tinted,
                     arm_occl_hold, in_hand_mode, corridor_enabled);
        publish_bgr(overlay_pub_, overlay);
        publish_compressed_jpeg(overlay_jpg_pub_, overlay);
      }
    } else if (dev_idx_ < 0 && stream_url_.empty()) {
      publish_coarse_6dof(modes_.front(), 0.64553, 0.63131, 2.936082, 0.0);
    } else {
      // Carry forward latched state between frames so obstacle_alert never flickers on non-new ticks
      obstacle_detected = (bg_tinted || !corridor_enabled) ? false : last_obstacle_detected_;
      obs_area = obstacle_detected ? last_obs_area_ : 0.0;
      obs_xy = obstacle_detected ? last_obs_xy_ : cv::Point2d(0.0, 0.0);
    }

    std_msgs::msg::Float64 cz_msg;
    cz_msg.data = obstacle_detected ? obs_est_height_m_ : 0.0;
    corridor_z_pub_->publish(cz_msg);

    std::ostringstream ss;
    ss << "{\"detected\":" << (obstacle_detected ? "true" : "false")
       << ",\"bg_tinted\":" << (bg_tinted ? "true" : "false")
       << ",\"corridor_obs_enabled\":" << (corridor_enabled ? "true" : "false")
       << ",\"obs_confirm_count\":" << obs_confirm_count_
       << ",\"area_px\":" << obs_area
       << ",\"center_xy_m\":[" << obs_xy.x << "," << obs_xy.y << "]"
       << ",\"homography_calibrated\":" << (has_homography_ ? "true" : "false")
       << ",\"extrinsics_3d\":" << (has_extrinsics_ ? "true" : "false")
       << ",\"placement_mode\":\"" << active_mode << "\""
       << ",\"track_locked\":" << ((track_locked_ && (lost_lock_frames_ == 0 || arm_occl_hold)) ? "true" : "false")
       << ",\"arm_occl_hold\":" << (arm_occl_hold ? "true" : "false")
       << ",\"arm_occl_ratio\":" << arm_occl_ratio
       << ",\"carrying\":" << (carrying_now ? "true" : "false")
       << ",\"in_hand\":" << (in_hand_mode ? "true" : "false")
       << ",\"in_hand_edge_px\":" << in_hand_edge_px
       << ",\"silhouette_iou\":" << last_wp_iou
       << ",\"edge_residual_px\":" << last_edge_px
       << ",\"flow_points\":" << last_flow_pts_
       << ",\"fps\":" << cap_ema_fps_.load()
       << ",\"proc_fps\":" << ema_fps_ << "}";
    std_msgs::msg::String alert;
    alert.data = ss.str();
    obs_pub_->publish(alert);
  }

  void publish_coarse_6dof(const PlacementModeSpec& mode, double x, double y, double yaw, double tilt) {
    const double c = std::cos(yaw), s = std::sin(yaw);
    const double ct = std::cos(tilt), st = std::sin(tilt);
    const std::array<double, 9> Rz = {c, -s, 0, s, c, 0, 0, 0, 1};
    const std::array<double, 9> Ry = {ct, 0, st, 0, 1, 0, -st, 0, ct};
    const std::array<double, 9> R_full = mat3_mul(mat3_mul(Rz, Ry), mode.R_rest);
    const auto q = rot3_to_quat_xyzw(R_full);

    geometry_msgs::msg::PoseStamped msg;
    msg.header.stamp = now();
    msg.header.frame_id = "base_link";
    msg.pose.position.x = x;
    msg.pose.position.y = y;
    msg.pose.position.z = table_z_ + 0.5 * mode.height_z;
    msg.pose.orientation.x = q[0];
    msg.pose.orientation.y = q[1];
    msg.pose.orientation.z = q[2];
    msg.pose.orientation.w = q[3];
    pose_pub_->publish(msg);
  }

  int dev_idx_ = -1;
  std::string stream_url_;
  std::string placement_mode_cfg_ = "upright";
  std::vector<PlacementModeSpec> modes_;
  double fps_ = 30.0;
  double ema_fps_ = 30.0;
  double img_pub_period_s_ = 1.0 / 15.0;
  int width_ = 1280;
  int height_ = 720;
  double table_z_ = -0.10472;
  double diff_thresh_ = 30.0;
  double min_area_px_ = 1800.0;
  double obs_est_height_m_ = 0.43;
  std::vector<double> corridor_roi_norm_{0.25, 0.20, 0.50, 0.60};
  std::vector<double> workpiece_roi_norm_{0.05, 0.05, 0.90, 0.90};
  cv::Mat H_table_;
  cv::Mat H_mid_;
  cv::Mat T_base_overhead_;
  cv::Mat T_overhead_base_;
  cv::Mat K_overhead_;
  cv::Mat dist_overhead_;
  cv::Mat undistort_map1_;
  cv::Mat undistort_map2_;
  bool has_homography_ = false;
  bool has_extrinsics_ = false;
  bool has_dist_ = false;
  bool track_locked_ = false;
  int track_mode_idx_ = 0;
  double track_x_ = 0.0, track_y_ = 0.0, track_yaw_ = 0.0, track_tilt_ = 0.0;
  double last_wp_iou_ = 0.0, last_edge_px_ = 25.0;
  int last_flow_pts_ = 0;
  cv::Mat bg_gray_;
  cv::Mat bg_bgr_;
  cv::Mat bg_lab_;
  cv::Mat prev_gray_;
  std::string bg_img_path_;
  std::string runtime_bg_path_ = "runtime/overhead_empty_bg.png";
  bool save_next_bg_ = false;
  int lost_lock_frames_ = 0;
  int cand_confirm_count_ = 0;
  int cand_mi_ = 0;
  double cand_x_ = 0.0, cand_y_ = 0.0, cand_yaw_ = 0.0;
  int obs_confirm_count_ = 0;
  cv::Point2d obs_cand_xy_{0.0, 0.0};
  bool last_bg_tinted_ = false;
  bool last_arm_occl_hold_ = false;
  double last_arm_occl_ratio_ = 0.0;
  bool last_in_hand_mode_ = false;
  double last_in_hand_edge_px_ = 25.0;
  bool last_obstacle_detected_ = false;
  double last_obs_area_ = 0.0;
  cv::Point2d last_obs_xy_{0.0, 0.0};
  std::vector<cv::Point> last_locked_wp_hull_;
  std::array<cv::Point2f, 8> last_locked_box_uv_{};
  int poly_img_cols_ = 0;
  int poly_img_rows_ = 0;
  std::vector<cv::Point> table_poly_uv_;
  std::vector<cv::Point> table_wb_poly_uv_;
  std::vector<cv::Point> slot_table_poly_uv_;
  std::vector<cv::Point> counterweight_poly_uv_;
  std::vector<cv::Point> slot_front_edge_poly_uv_;
  std::vector<cv::Point> corridor_poly_uv_;
  std::vector<cv::Point2f> prev_flow_pts_;
  cv::VideoCapture cap_;
  std::thread capture_thread_;
  std::atomic<bool> stop_capture_{false};
  std::atomic<bool> enable_corridor_obstacle_{true};
  std::atomic<bool> carrying_{false};
  std::atomic<bool> reset_tracker_req_{false};
  bool prev_carrying_ = false;
  bool arm_occl_active_ = false;
  std::chrono::steady_clock::time_point arm_occl_start_tp_{};
  std::atomic<double> cap_ema_fps_{30.0};
  std::mutex frame_mtx_;
  cv::Mat latest_raw_frame_;
  uint64_t frame_seq_ = 0;
  uint64_t last_processed_seq_ = 0;
  int consec_read_fails_ = 0;
  std::chrono::steady_clock::time_point last_img_pub_{};
  std::chrono::steady_clock::time_point last_tick_tp_{};
  std::chrono::steady_clock::time_point last_reconnect_tp_{};

  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr obs_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr corridor_z_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr overlay_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr image_jpg_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr overlay_jpg_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr slot_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr grasp_evt_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr carrying_bool_sub_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr corridor_obs_srv_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr bg_srv_;
  rclcpp::TimerBase::SharedPtr timer_;

  mutable std::mutex state_mtx_;
  std::array<double, 3> slot_origin_{1.257020, 0.150470, 0.444630};
  std::array<double, 9> slot_rot_{1, 0, 0, 0, 1, 0, 0, 0, 1};
  std::array<double, 6> q_live_{0.4363, -1.8326, -1.7453, -1.1345, 1.5708, 0.4363};
  bool has_js_ = false;
  std::string slot_latest_json_path_;
  std::filesystem::file_time_type last_slot_json_mtime_{};
  int jpeg_quality_ = 82;
  std::vector<cv::Vec3d> stl_outline_verts_;
  cv::Ptr<cv::CLAHE> clahe_;
};

}  // namespace cs625

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<cs625::OverheadUsbObserverNode>());
  rclcpp::shutdown();
  return 0;
}
