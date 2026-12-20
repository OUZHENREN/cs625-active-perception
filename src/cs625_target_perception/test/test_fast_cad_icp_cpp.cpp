#include <cassert>
#include <chrono>
#include <cmath>
#include <iostream>
#include <vector>

#include "cs625_target_perception/fast_cad_icp.hpp"

int main() {
  using namespace cs625;

  // Build synthetic shielding-module CAD template (441 x 76 x 465 mm)
  std::vector<PointNormal> cad;
  for (double x = -0.429; x <= 0.012; x += 0.015) {
    for (double z = -0.240; z <= 0.225; z += 0.015) {
      cad.push_back(PointNormal{Eigen::Vector3d(x, 0.033, z), Eigen::Vector3d(0, -1, 0)});
      cad.push_back(PointNormal{Eigen::Vector3d(x, 0.109, z), Eigen::Vector3d(0, 1, 0)});
    }
  }
  for (double y = 0.033; y <= 0.109; y += 0.012) {
    for (double z = -0.240; z <= 0.225; z += 0.015) {
      cad.push_back(PointNormal{Eigen::Vector3d(-0.429, y, z), Eigen::Vector3d(-1, 0, 0)});
      cad.push_back(PointNormal{Eigen::Vector3d(0.012, y, z), Eigen::Vector3d(1, 0, 0)});
    }
  }
  for (double x = -0.429; x <= 0.012; x += 0.015) {
    for (double y = 0.033; y <= 0.109; y += 0.012) {
      cad.push_back(PointNormal{Eigen::Vector3d(x, y, -0.240), Eigen::Vector3d(0, 0, -1)});
    }
  }

  KdTree3D tree;
  tree.build(cad);

  // Ground-truth pose T_true
  Eigen::Matrix4d T_true = Eigen::Matrix4d::Identity();
  T_true.block<3, 3>(0, 0) = Eigen::AngleAxisd(0.25, Eigen::Vector3d::UnitZ()).toRotationMatrix() *
                             Eigen::AngleAxisd(-0.08, Eigen::Vector3d::UnitY()).toRotationMatrix();
  T_true.block<3, 1>(0, 3) = Eigen::Vector3d(0.645, 0.631, 0.120);

  // Partial front + left-edge + top observed cloud WITHOUT pre-supplied normals (tests real PCA normals!)
  std::vector<PointNormal> obs;
  for (const auto& pt : cad) {
    if (pt.n.y() < -0.5 || pt.n.x() < -0.5 || pt.n.z() < -0.5) {
      Eigen::Vector3d pw = T_true.block<3, 3>(0, 0) * pt.p + T_true.block<3, 1>(0, 3);
      obs.push_back(PointNormal{pw, Eigen::Vector3d::Zero()});
    }
  }

  // Perturbed initial guess (+30 mm, +12 deg yaw)
  Eigen::Matrix4d T_init = T_true;
  T_init.block<3, 3>(0, 0) = Eigen::AngleAxisd(12.0 * 3.14159265 / 180.0, Eigen::Vector3d::UnitZ()).toRotationMatrix() *
                             T_true.block<3, 3>(0, 0);
  T_init.block<3, 1>(0, 3) += Eigen::Vector3d(0.025, -0.015, 0.012);

  auto t0 = std::chrono::steady_clock::now();
  // Sensor origin positioned on the visible front-left-top side
  estimate_normals_pca(obs, Eigen::Vector3d(0.10, -0.20, -0.50), 12);
  auto r1 = run_fast_cad_icp(obs, cad, tree, T_init, 0.12, 20, 0.004);
  auto r2 = run_fast_cad_icp(obs, cad, tree, r1.T_world_cad, 0.02, 25, 0.004);
  double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();

  double pos_err_mm = (r2.T_world_cad.block<3, 1>(0, 3) - T_true.block<3, 1>(0, 3)).norm() * 1000.0;
  Eigen::AngleAxisd aa(T_true.block<3, 3>(0, 0).transpose() * r2.T_world_cad.block<3, 3>(0, 0));
  double rot_err_deg = std::abs(aa.angle()) * 180.0 / 3.14159265358979323846;

  std::cout << "[test_fast_cad_icp_cpp] PASS | PCA+ICP time=" << ms << " ms"
            << " pos_err=" << pos_err_mm << " mm"
            << " rot_err=" << rot_err_deg << " deg"
            << " yaw_sig=" << r2.yaw_sigma_deg << " deg"
            << " lambda_min=" << r2.lambda_min << "\n";

  assert(r2.converged);
  assert(ms < 150.0);
  assert(pos_err_mm < 0.5);
  assert(rot_err_deg < 0.1);
  assert(r2.lambda_min > 100.0);
  return 0;
}
