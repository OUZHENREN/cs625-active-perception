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
  std::vector<cs625::PointNormal> pn;
  cs625::KdTree3D tree;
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
    int max_iters,
    bool parallel_inner = true) {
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
#pragma omp parallel if(parallel_inner)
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
        const int idx = obs_tree.nearest_within(q, max_d2, d2);
        if (idx < 0) continue;

        const auto& y = obs_pts[static_cast<size_t>(idx)];
        const double r = y.n.dot(q - y.p);
        const double abs_r = std::abs(r);
        const double w = (abs_r <= 0.006) ? 1.0 : (0.006 / abs_r);
        // Point-to-plane Jacobian under left SE(3) update T' = exp(xi) * T:
        // q' = q + dt + dw x q  =>  n.(q' - y) = r + n.dt + (q x n).dw
        Eigen::Matrix<double, 6, 1> J;
        J.head<3>() = y.n;
        J.tail<3>() = q.cross(y.n);
        H_loc.noalias() += w * (J * J.transpose());
        b_loc.noalias() -= (w * r) * J;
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

void score_candidate_pose(
    const CadCloudHandle& cad,
    const ObsIndexHandle& obs,
    const Eigen::Matrix4d& T_cam_cad,
    double cov_thresh_m,
    double bg_reject_m,
    const std::vector<Eigen::Vector3d>& feat_pts,
    double feat_thresh_m,
    double& out_cov,
    double& out_rmse_m,
    double& out_feat_cov) {
  const Eigen::Matrix3d R_inv = T_cam_cad.block<3, 3>(0, 0).transpose();
  const Eigen::Vector3d t = T_cam_cad.block<3, 1>(0, 3);
  const double cov_d2 = cov_thresh_m * cov_thresh_m;
  const double bg_d2 = bg_reject_m * bg_reject_m;

  int near_cnt = 0;
  int inl_cnt = 0;
  double sq_sum = 0.0;
  int all_inl = 0;
  double all_sq = 0.0;
  const int n_obs = static_cast<int>(obs.obs_pts.size());
  const int stride = std::max(1, n_obs / 6000);
  int sampled_obs = 0;
  for (int i = 0; i < n_obs; i += stride) {
    ++sampled_obs;
    const Eigen::Vector3d p_obj = R_inv * (obs.obs_pts[static_cast<size_t>(i)].p - t);
    double d2 = 0.0;
    const int idx = cad.tree.nearest_within(p_obj, bg_d2, d2);
    if (idx < 0) continue;
    ++near_cnt;
    if (d2 <= cov_d2) {
      ++inl_cnt;
      sq_sum += d2;
      ++all_inl;
      all_sq += d2;
    }
  }
  if (near_cnt >= std::min(300, sampled_obs / 3)) {
    out_cov = static_cast<double>(inl_cnt) / static_cast<double>(std::max(1, near_cnt));
    out_rmse_m = (inl_cnt > 0) ? std::sqrt(sq_sum / static_cast<double>(inl_cnt)) : 0.099;
  } else {
    out_cov = static_cast<double>(all_inl) / static_cast<double>(std::max(1, sampled_obs));
    out_rmse_m = (all_inl > 0) ? std::sqrt(all_sq / static_cast<double>(all_inl)) : 0.099;
  }

  if (feat_pts.size() >= 10) {
    const Eigen::Matrix3d R_c = T_cam_cad.block<3, 3>(0, 0);
    const double fd2 = feat_thresh_m * feat_thresh_m;
    int f_hit = 0;
    for (const auto& fp : feat_pts) {
      const Eigen::Vector3d q = R_c * fp + t;
      double d2 = 0.0;
      const int idx = obs.tree.nearest_within(q, fd2, d2);
      if (idx >= 0) ++f_hit;
    }
    out_feat_cov = static_cast<double>(f_hit) / static_cast<double>(feat_pts.size());
  } else {
    out_feat_cov = out_cov;
  }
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
  h->pn = std::move(ds);
  h->tree.build(h->pn);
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

// 24-core OpenMP batch 6-DOF multi-candidate ICP + obs->CAD coverage + object-local feature scoring (<45 ms for 24 cands)
int cs625_icp_eval_batch(
    void* cad_handle,
    void* obs_handle,
    const double* T_inits_16N,
    int n_cands,
    const double* scales,
    int n_scales,
    double cov_thresh_m,
    double bg_reject_m,
    const double* feat_bbox_6,
    double feat_thresh_m,
    double* T_outs_16N,
    double* out_obs_cov,
    double* out_rmse_m,
    double* out_feat_cov,
    int* out_converged) {
  if (!cad_handle || !obs_handle || !T_inits_16N || !T_outs_16N || n_cands <= 0 || n_scales <= 0) return 0;
  auto* cad = static_cast<CadCloudHandle*>(cad_handle);
  auto* obs = static_cast<ObsIndexHandle*>(obs_handle);

  // Extract CAD points inside optional object-local asymmetric feature AABB once (invariant to upright/flat/tilted!)
  std::vector<Eigen::Vector3d> feat_pts;
  if (feat_bbox_6) {
    const double x0 = feat_bbox_6[0], y0 = feat_bbox_6[1], z0 = feat_bbox_6[2];
    const double x1 = feat_bbox_6[3], y1 = feat_bbox_6[4], z1 = feat_bbox_6[5];
    for (const auto& p : cad->pts) {
      if (p.x() >= x0 && p.x() <= x1 && p.y() >= y0 && p.y() <= y1 && p.z() >= z0 && p.z() <= z1) {
        feat_pts.push_back(p);
      }
    }
  }

  int ok_count = 0;
#ifdef _OPENMP
#pragma omp parallel for schedule(dynamic) reduction(+:ok_count)
#endif
  for (int ci = 0; ci < n_cands; ++ci) {
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    const double* src = T_inits_16N + 16 * ci;
    for (int r = 0; r < 4; ++r) {
      for (int c = 0; c < 4; ++c) {
        T(r, c) = src[4 * r + c];
      }
    }
    const int stage_iters = (scales[0] >= 0.025) ? 18 : 40;
    cs625::IcpResult6D last;
    for (int s = 0; s < n_scales; ++s) {
      const double sc = std::max(0.002, scales[s]);
      auto r = run_cad_to_obs_stage(cad->pts, obs->obs_pts, obs->tree, T, sc, stage_iters, false);
      if (r.inliers >= 20) {
        T = r.T_world_cad;
        last = r;
      }
    }
    double* dst = T_outs_16N + 16 * ci;
    for (int r = 0; r < 4; ++r) {
      for (int c = 0; c < 4; ++c) {
        dst[4 * r + c] = T(r, c);
      }
    }
    double cov = 0.0, rmse = 0.099, fcov = 0.0;
    if (last.inliers >= 20) {
      score_candidate_pose(*cad, *obs, T, cov_thresh_m, bg_reject_m, feat_pts, feat_thresh_m, cov, rmse, fcov);
      if (feat_pts.size() < 10) {
        // Bidirectional CAD->obs overlap breaks 180-deg frame flips on symmetric-wall fixtures (e.g. slot body)
        const double cad_cov = static_cast<double>(last.inliers) / static_cast<double>(std::max<size_t>(1, cad->pts.size()));
        fcov = cad_cov;
      }
    }
    if (out_obs_cov) out_obs_cov[ci] = cov;
    if (out_rmse_m) out_rmse_m[ci] = rmse;
    if (out_feat_cov) out_feat_cov[ci] = fcov;
    const int conv = (last.converged && last.inliers >= 20) ? 1 : 0;
    if (out_converged) out_converged[ci] = conv;
    ok_count += conv;
  }
  return ok_count;
}

// Fast C++17 table-plane RANSAC removal + 3D PCA principal frame (<5 ms on 20k pts)
// Returns number of surviving foreground points written to out_fg_xyz (max_fg_out capacity)
// and writes centroid_out[3] + pca_rot_out[9] (row-major SO(3) eigenvectors sorted descending).
int cs625_icp_remove_table_and_pca(
    const double* pts_xyz,
    int n_pts,
    double plane_dist_m,
    int ransac_iters,
    double* out_fg_xyz,
    int max_fg_out,
    double* centroid_out,
    double* pca_rot_out,
    double* plane_abcd_out) {
  if (!pts_xyz || n_pts < 30 || !out_fg_xyz || max_fg_out < 20) return 0;
  std::vector<Eigen::Vector3d> pts;
  pts.reserve(static_cast<size_t>(n_pts));
  for (int i = 0; i < n_pts; ++i) {
    const double x = pts_xyz[3 * i], y = pts_xyz[3 * i + 1], z = pts_xyz[3 * i + 2];
    if (std::isfinite(x) && std::isfinite(y) && std::isfinite(z)) {
      pts.emplace_back(x, y, z);
    }
  }
  const int N = static_cast<int>(pts.size());
  if (N < 30) return 0;

  const int iters = std::clamp(ransac_iters, 20, 200);
  const double thresh = std::max(0.002, plane_dist_m);
  const int stride = std::max(1, N / 2500);
  Eigen::Vector3d best_n(0.0, 0.0, 1.0);
  double best_d = 0.0;
  int best_cnt = -1;

  // Deterministic LCG for reproducible zero-allocation RANSAC across threads
  uint64_t rng = 20261225ULL;
  auto next_idx = [&](int mod) -> int {
    rng = rng * 6364136223846793005ULL + 1442695040888963407ULL;
    return static_cast<int>((rng >> 16) % static_cast<uint64_t>(mod));
  };

  for (int it = 0; it < iters; ++it) {
    const Eigen::Vector3d& p0 = pts[static_cast<size_t>(next_idx(N))];
    const Eigen::Vector3d& p1 = pts[static_cast<size_t>(next_idx(N))];
    const Eigen::Vector3d& p2 = pts[static_cast<size_t>(next_idx(N))];
    Eigen::Vector3d n = (p1 - p0).cross(p2 - p0);
    const double nn = n.norm();
    if (nn < 1e-6) continue;
    n /= nn;
    const double d = -n.dot(p0);
    int cnt = 0;
    for (int i = 0; i < N; i += stride) {
      if (std::abs(n.dot(pts[static_cast<size_t>(i)]) + d) <= thresh) ++cnt;
    }
    if (cnt > best_cnt) {
      best_cnt = cnt;
      best_n = n;
      best_d = d;
    }
  }
  if (plane_abcd_out) {
    plane_abcd_out[0] = best_n.x();
    plane_abcd_out[1] = best_n.y();
    plane_abcd_out[2] = best_n.z();
    plane_abcd_out[3] = best_d;
  }

  std::vector<Eigen::Vector3d> fg;
  fg.reserve(static_cast<size_t>(N));
  for (int i = 0; i < N; ++i) {
    if (std::abs(best_n.dot(pts[static_cast<size_t>(i)]) + best_d) > thresh) {
      fg.push_back(pts[static_cast<size_t>(i)]);
    }
  }
  if (fg.size() < 20) fg = pts;

  Eigen::Vector3d mean = Eigen::Vector3d::Zero();
  for (const auto& p : fg) mean += p;
  mean /= static_cast<double>(fg.size());

  Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
  for (const auto& p : fg) {
    const Eigen::Vector3d q = p - mean;
    cov.noalias() += q * q.transpose();
  }
  cov /= static_cast<double>(fg.size());
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov);
  Eigen::Matrix3d V;
  V.col(0) = es.eigenvectors().col(2);
  V.col(1) = es.eigenvectors().col(1);
  V.col(2) = es.eigenvectors().col(0);
  if (V.determinant() < 0.0) V.col(2) = -V.col(2);

  if (centroid_out) {
    centroid_out[0] = mean.x();
    centroid_out[1] = mean.y();
    centroid_out[2] = mean.z();
  }
  if (pca_rot_out) {
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        pca_rot_out[3 * r + c] = V(r, c);
      }
    }
  }
  const int n_out = std::min<int>(static_cast<int>(fg.size()), max_fg_out);
  const int out_stride = std::max(1, static_cast<int>(fg.size()) / std::max(1, n_out));
  int written = 0;
  for (size_t i = 0; i < fg.size() && written < max_fg_out; i += static_cast<size_t>(out_stride)) {
    out_fg_xyz[3 * written + 0] = fg[i].x();
    out_fg_xyz[3 * written + 1] = fg[i].y();
    out_fg_xyz[3 * written + 2] = fg[i].z();
    ++written;
  }
  return written;
}

}  // extern "C"
