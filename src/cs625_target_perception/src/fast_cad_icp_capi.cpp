#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#ifdef _OPENMP
#include <omp.h>
#endif

#include "cs625_target_perception/fast_cad_icp.hpp"

namespace {

struct CadCloudHandle {
  std::vector<Eigen::Vector3d> pts;
  double voxel_m = 0.005;
};

struct ObsIndexHandle {
  std::vector<cs625::PointNormal> obs_pts;
  cs625::KdTree3D tree;
  double voxel_m = 0.004;
};

// OpenMP-accelerated Point-to-Plane ICP registering source=CAD onto target=observed cloud
// (exact geometric direction as Open3D registration_icp(template, observed), immune to
// tabletop/background outlier pull and concave CAD normal flips).
cs625::IcpResult6D run_cad_to_obs_stage(
    const std::vector<Eigen::Vector3d>& cad_pts,
    const std::vector<cs625::PointNormal>& obs_pts,
    const cs625::KdTree3D& obs_tree,
    const Eigen::Matrix4d& T_init,
    double max_corr_dist_m,
    int max_iters) {
  cs625::IcpResult6D res;
  res.T_world_cad = T_init;
  if (cad_pts.size() < 20 || obs_pts.size() < 20) return res;

  Eigen::Matrix4d T = T_init;
  const double max_d2 = max_corr_dist_m * max_corr_dist_m;
  const int n_cad = static_cast<int>(cad_pts.size());
  double prev_rmse = 1e9;

  for (int it = 0; it < max_iters; ++it) {
    res.iterations = it + 1;
    Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
    Eigen::Matrix<double, 6, 1> b = Eigen::Matrix<double, 6, 1>::Zero();
    double sq_err = 0.0;
    int inliers = 0;

    const Eigen::Matrix3d R_cur = T.block<3, 3>(0, 0);
    const Eigen::Vector3d t_cur = T.block<3, 1>(0, 3);

#ifdef _OPENMP
#pragma omp parallel
#endif
    {
      Eigen::Matrix<double, 6, 6> H_loc = Eigen::Matrix<double, 6, 6>::Zero();
      Eigen::Matrix<double, 6, 1> b_loc = Eigen::Matrix<double, 6, 1>::Zero();
      double sq_loc = 0.0;
      int inl_loc = 0;

#ifdef _OPENMP
#pragma omp for schedule(static) nowait
#endif
      for (int i = 0; i < n_cad; ++i) {
        const Eigen::Vector3d q = R_cur * cad_pts[static_cast<size_t>(i)] + t_cur;
        double d2 = 0.0;
        const int idx = obs_tree.nearest(q, d2);
        if (idx < 0 || d2 > max_d2) continue;

        const auto& y = obs_pts[static_cast<size_t>(idx)];
        const double r = y.n.dot(q - y.p);
        // Point-to-plane Jacobian under left SE(3) update T' = exp(xi) * T:
        // q' = q + dt + dw x q  =>  n.(q' - y) = r + n.dt + (q x n).dw
        Eigen::Matrix<double, 6, 1> J;
        J.head<3>() = y.n;
        J.tail<3>() = q.cross(y.n);
        H_loc.noalias() += J * J.transpose();
        b_loc.noalias() -= r * J;
        sq_loc += r * r;
        ++inl_loc;
      }

#ifdef _OPENMP
#pragma omp critical
#endif
      {
        H += H_loc;
        b += b_loc;
        sq_err += sq_loc;
        inliers += inl_loc;
      }
    }

    if (inliers < 20) break;
    res.inliers = inliers;
    res.rmse_m = std::sqrt(sq_err / static_cast<double>(inliers));

    // Levenberg-Marquardt damping + trust-region step clamp keeps 2-plane starts strictly stable
    Eigen::Matrix<double, 6, 6> H_reg = H;
    H_reg.diagonal().head<3>().array() += 1.0;
    H_reg.diagonal().tail<3>().array() += 0.2;
    Eigen::Matrix<double, 6, 1> dx = H_reg.ldlt().solve(b);
    if (!dx.allFinite()) break;
    const double dt_norm = dx.head<3>().norm();
    if (dt_norm > 0.025) dx.head<3>() *= (0.025 / dt_norm);
    const double dw_norm = dx.tail<3>().norm();
    if (dw_norm > 0.12) dx.tail<3>() *= (0.12 / dw_norm);
    T = cs625::se3_exp(dx) * T;

    if ((dx.head<3>().norm() < 1e-5 && dx.tail<3>().norm() < 1e-5) ||
        std::abs(prev_rmse - res.rmse_m) < 1e-6) {
      res.converged = true;
      break;
    }
    prev_rmse = res.rmse_m;
  }

  res.T_world_cad = T;
  if (res.inliers >= 20 && res.rmse_m < 0.025) res.converged = true;
  return res;
}

}  // namespace

extern "C" {

void* cs625_icp_create_cad(const double* cad_xyz, int n_cad, double voxel_m) {
  if (!cad_xyz || n_cad < 20) return nullptr;
  auto* h = new CadCloudHandle();
  h->voxel_m = std::max(0.002, voxel_m);
  std::vector<cs625::PointNormal> raw(static_cast<size_t>(n_cad));
  for (int i = 0; i < n_cad; ++i) {
    raw[static_cast<size_t>(i)].p = Eigen::Vector3d(cad_xyz[3 * i], cad_xyz[3 * i + 1], cad_xyz[3 * i + 2]);
    raw[static_cast<size_t>(i)].n = Eigen::Vector3d::Zero();
  }
  auto ds = cs625::voxel_downsample(raw, h->voxel_m);
  if (ds.size() < 20) {
    delete h;
    return nullptr;
  }
  h->pts.reserve(ds.size());
  for (const auto& pt : ds) h->pts.push_back(pt.p);
  return static_cast<void*>(h);
}

void cs625_icp_destroy_cad(void* handle) {
  delete static_cast<CadCloudHandle*>(handle);
}

void* cs625_icp_prepare_obs(const double* obs_xyz, int n_obs, double voxel_m, int camera_frame) {
  if (!obs_xyz || n_obs < 20) return nullptr;
  auto* h = new ObsIndexHandle();
  h->voxel_m = std::max(0.002, voxel_m);
  std::vector<cs625::PointNormal> raw(static_cast<size_t>(n_obs));
  for (int i = 0; i < n_obs; ++i) {
    raw[static_cast<size_t>(i)].p = Eigen::Vector3d(obs_xyz[3 * i], obs_xyz[3 * i + 1], obs_xyz[3 * i + 2]);
    raw[static_cast<size_t>(i)].n = Eigen::Vector3d::Zero();
  }
  h->obs_pts = cs625::voxel_downsample(raw, h->voxel_m);
  if (h->obs_pts.size() < 20) {
    delete h;
    return nullptr;
  }
  Eigen::Vector3d c = Eigen::Vector3d::Zero();
  for (const auto& pt : h->obs_pts) c += pt.p;
  c /= static_cast<double>(h->obs_pts.size());
  const Eigen::Vector3d sensor_origin =
      (camera_frame != 0) ? Eigen::Vector3d(0.0, 0.0, 0.0) : (c + Eigen::Vector3d(0.0, 0.0, 0.8));
  // Build KD-tree once for both k-NN PCA normals (k=24 ~15mm radius) and all multi-start ICP stages
  h->tree.build(h->obs_pts);
  const int n_pts = static_cast<int>(h->obs_pts.size());
  const int kk = std::min<int>(24, n_pts);
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
  for (int i = 0; i < n_pts; ++i) {
    auto nbrs = h->tree.k_nearest(h->obs_pts[static_cast<size_t>(i)].p, kk);
    if (nbrs.size() < 3) continue;
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    for (int idx : nbrs) mean += h->obs_pts[static_cast<size_t>(idx)].p;
    mean /= static_cast<double>(nbrs.size());
    Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
    for (int idx : nbrs) {
      const Eigen::Vector3d d = h->obs_pts[static_cast<size_t>(idx)].p - mean;
      cov.noalias() += d * d.transpose();
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov);
    Eigen::Vector3d n = es.eigenvectors().col(0);
    const double nn = n.norm();
    if (nn > 1e-9) {
      n /= nn;
      if (n.dot(sensor_origin - h->obs_pts[static_cast<size_t>(i)].p) < 0.0) n = -n;
      h->obs_pts[static_cast<size_t>(i)].n = n;
    }
  }
  return static_cast<void*>(h);
}

void cs625_icp_destroy_obs(void* obs_handle) {
  delete static_cast<ObsIndexHandle*>(obs_handle);
}

int cs625_icp_run_multiscale(
    void* cad_handle,
    void* obs_handle,
    const double* T_init_16,
    const double* scales,
    int n_scales,
    double* T_out_16,
    int* out_inliers,
    double* out_rmse) {
  if (!cad_handle || !obs_handle || !T_init_16 || !T_out_16 || n_scales <= 0) return 0;
  auto* cad = static_cast<CadCloudHandle*>(cad_handle);
  auto* obs = static_cast<ObsIndexHandle*>(obs_handle);

  Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
  for (int r = 0; r < 4; ++r) {
    for (int c = 0; c < 4; ++c) {
      T(r, c) = T_init_16[4 * r + c];
    }
  }

  cs625::IcpResult6D last;
  for (int s = 0; s < n_scales; ++s) {
    const double sc = std::max(0.002, scales[s]);
    auto r = run_cad_to_obs_stage(cad->pts, obs->obs_pts, obs->tree, T, sc, 60);
    if (r.inliers >= 20) {
      T = r.T_world_cad;
      last = r;
    }
  }
  if (last.inliers < 20) return 0;

  for (int r = 0; r < 4; ++r) {
    for (int c = 0; c < 4; ++c) {
      T_out_16[4 * r + c] = T(r, c);
    }
  }
  if (out_inliers) *out_inliers = last.inliers;
  if (out_rmse) *out_rmse = last.rmse_m;
  return last.converged ? 1 : 0;
}

}  // extern "C"
