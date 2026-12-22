#include <Eigen/Dense>
#include <chrono>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "cs625_target_perception/fast_cad_icp.hpp"

namespace {

bool load_xyz_bin(const std::string& path, std::vector<cs625::PointNormal>& out) {
  std::ifstream f(path, std::ios::binary | std::ios::ate);
  if (!f.is_open()) return false;
  const std::streamsize bytes = f.tellg();
  if (bytes <= 0 || (bytes % static_cast<std::streamsize>(3 * sizeof(double))) != 0) return false;
  f.seekg(0, std::ios::beg);
  const size_t n = static_cast<size_t>(bytes) / (3 * sizeof(double));
  std::vector<double> buf(n * 3);
  if (!f.read(reinterpret_cast<char*>(buf.data()), bytes)) return false;
  out.resize(n);
  for (size_t i = 0; i < n; ++i) {
    out[i].p = Eigen::Vector3d(buf[3 * i], buf[3 * i + 1], buf[3 * i + 2]);
    out[i].n = Eigen::Vector3d::Zero();
  }
  return true;
}

bool load_mat4_txt(const std::string& path, Eigen::Matrix4d& T) {
  std::ifstream f(path);
  if (!f.is_open()) return false;
  for (int r = 0; r < 4; ++r) {
    for (int c = 0; c < 4; ++c) {
      if (!(f >> T(r, c))) return false;
    }
  }
  return true;
}

}  // namespace

// CLI: fast_cad_icp_cli <obs_xyz.bin> <cad_xyz.bin> <init_T_4x4.txt> [voxel_m] [max_corr_m] [camera_frame]
int main(int argc, char** argv) {
  if (argc < 4) {
    std::cerr << "Usage: fast_cad_icp_cli <obs.bin> <cad.bin> <init_T.txt> [voxel_m] [max_corr_m] [camera_frame]\n";
    return 2;
  }
  const auto t0 = std::chrono::steady_clock::now();
  std::vector<cs625::PointNormal> obs_raw, cad_raw;
  Eigen::Matrix4d T_init = Eigen::Matrix4d::Identity();
  if (!load_xyz_bin(argv[1], obs_raw) || !load_xyz_bin(argv[2], cad_raw) || !load_mat4_txt(argv[3], T_init)) {
    std::cerr << "Failed to load input binary clouds or init transform\n";
    return 3;
  }
  const double voxel_m = (argc >= 5) ? std::stod(argv[4]) : 0.004;
  const double max_corr_m = (argc >= 6) ? std::stod(argv[5]) : 0.015;
  const bool camera_frame = (argc >= 7) ? (std::stoi(argv[6]) != 0) : false;

  auto obs = cs625::voxel_downsample(obs_raw, voxel_m);
  auto cad = cs625::voxel_downsample(cad_raw, std::max(0.003, voxel_m));
  if (obs.size() < 20 || cad.size() < 20) {
    std::cout << "{\"converged\":false,\"inliers\":0}\n";
    return 1;
  }

  // Orient observed normals toward sensor origin: (0,0,0) in camera optical frame, or above centroid in world frame
  Eigen::Vector3d obs_c = Eigen::Vector3d::Zero();
  for (const auto& pt : obs) obs_c += pt.p;
  obs_c /= static_cast<double>(obs.size());
  const Eigen::Vector3d sensor_origin =
      camera_frame ? Eigen::Vector3d(0.0, 0.0, 0.0) : (obs_c + Eigen::Vector3d(0.0, 0.0, 0.8));
  cs625::estimate_normals_pca(obs, sensor_origin, 12);

  // Orient CAD normals outward from CAD centroid
  Eigen::Vector3d cad_c = Eigen::Vector3d::Zero();
  for (const auto& pt : cad) cad_c += pt.p;
  cad_c /= static_cast<double>(cad.size());
  cs625::estimate_normals_pca(cad, cad_c, 12);
  for (auto& pt : cad) {
    if (pt.n.dot(pt.p - cad_c) < 0.0) pt.n = -pt.n;
  }

  cs625::KdTree3D tree;
  tree.build(cad);

  // Three-stage coarse-to-fine C++17 point-to-plane CAD ICP (mirrors multiscale_icp)
  auto r1 = cs625::run_fast_cad_icp(obs, cad, tree, T_init, max_corr_m, 25, 0.004);
  const Eigen::Matrix4d t1 = (r1.inliers >= 20) ? r1.T_world_cad : T_init;
  auto r2 = cs625::run_fast_cad_icp(obs, cad, tree, t1, std::min(0.015, max_corr_m * 0.5), 25, 0.003);
  const Eigen::Matrix4d t2 = (r2.inliers >= 20) ? r2.T_world_cad : t1;
  auto r3 = cs625::run_fast_cad_icp(obs, cad, tree, t2, std::min(0.008, max_corr_m * 0.35), 25, 0.002);
  const auto& res = (r3.inliers >= 20) ? r3 : ((r2.inliers >= 20) ? r2 : r1);
  const double elapsed_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();

  std::cout << std::fixed << std::setprecision(7)
            << "{\"converged\":" << (res.converged ? "true" : "false")
            << ",\"inliers\":" << res.inliers
            << ",\"iterations\":" << res.iterations
            << ",\"rmse_m\":" << res.rmse_m
            << ",\"pos_sigma_mm\":" << res.pos_sigma_mm
            << ",\"yaw_sigma_deg\":" << res.yaw_sigma_deg
            << ",\"lambda_min\":" << res.lambda_min
            << ",\"elapsed_ms\":" << elapsed_ms
            << ",\"T_world_cad\":[";
  for (int r = 0; r < 4; ++r) {
    std::cout << "[";
    for (int c = 0; c < 4; ++c) {
      std::cout << res.T_world_cad(r, c) << (c < 3 ? "," : "");
    }
    std::cout << "]" << (r < 3 ? "," : "");
  }
  std::cout << "]}\n";
  return 0;
}
