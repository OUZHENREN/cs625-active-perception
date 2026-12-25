#pragma once

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numeric>
#include <unordered_map>
#include <vector>

namespace cs625 {

struct PointNormal {
  Eigen::Vector3d p;
  Eigen::Vector3d n;
};

struct IcpResult6D {
  bool converged = false;
  Eigen::Matrix4d T_world_cad = Eigen::Matrix4d::Identity();
  Eigen::Matrix<double, 6, 6> fisher_H = Eigen::Matrix<double, 6, 6>::Identity();
  Eigen::Matrix<double, 6, 6> cov_6x6 = Eigen::Matrix<double, 6, 6>::Identity();
  double rmse_m = 0.0;
  double pos_sigma_mm = 0.0;
  double yaw_sigma_deg = 0.0;
  double lambda_min = 0.0;
  int inliers = 0;
  int iterations = 0;
};

// Lightweight zero-dependency 3D KD-tree over PointNormal arrays
class KdTree3D {
 public:
  void build(const std::vector<PointNormal>& pts) {
    pts_ = &pts;
    indices_.resize(pts.size());
    std::iota(indices_.begin(), indices_.end(), 0);
    nodes_.clear();
    nodes_.reserve(pts.size());
    if (!pts.empty()) {
      root_ = build_rec(0, static_cast<int>(pts.size()), 0);
    } else {
      root_ = -1;
    }
  }

  int nearest(const Eigen::Vector3d& q, double& best_dist2) const {
    best_dist2 = std::numeric_limits<double>::max();
    int best_idx = -1;
    if (root_ >= 0) {
      search_rec(root_, q, best_idx, best_dist2);
    }
    return best_idx;
  }

  // Radius-bounded exact nearest neighbor: prunes all subtrees beyond max_dist2 (100x+ speedup on non-overlapping candidates)
  int nearest_within(const Eigen::Vector3d& q, double max_dist2, double& best_dist2) const {
    best_dist2 = max_dist2;
    int best_idx = -1;
    if (root_ >= 0) {
      search_rec(root_, q, best_idx, best_dist2);
    }
    return best_idx;
  }

  std::vector<int> k_nearest(const Eigen::Vector3d& q, int k) const {
    std::vector<std::pair<double, int>> heap;
    heap.reserve(static_cast<size_t>(k) + 1);
    if (root_ >= 0 && k > 0) {
      knn_rec(root_, q, k, heap);
    }
    std::vector<int> out;
    out.reserve(heap.size());
    for (const auto& kv : heap) out.push_back(kv.second);
    return out;
  }

 private:
  struct Node {
    int pt_idx = -1;
    int axis = 0;
    int left = -1;
    int right = -1;
  };

  int build_rec(int l, int r, int depth) {
    if (l >= r) return -1;
    const int axis = depth % 3;
    const int mid = l + (r - l) / 2;
    std::nth_element(indices_.begin() + l, indices_.begin() + mid, indices_.begin() + r,
                     [this, axis](int a, int b) { return (*pts_)[a].p[axis] < (*pts_)[b].p[axis]; });
    const int node_id = static_cast<int>(nodes_.size());
    nodes_.push_back(Node{indices_[mid], axis, -1, -1});
    const int left = build_rec(l, mid, depth + 1);
    const int right = build_rec(mid + 1, r, depth + 1);
    nodes_[node_id].left = left;
    nodes_[node_id].right = right;
    return node_id;
  }

  void search_rec(int nid, const Eigen::Vector3d& q, int& best_idx, double& best_d2) const {
    if (nid < 0) return;
    const Node& nd = nodes_[nid];
    const Eigen::Vector3d& p = (*pts_)[nd.pt_idx].p;
    const double d2 = (q - p).squaredNorm();
    if (d2 < best_d2) {
      best_d2 = d2;
      best_idx = nd.pt_idx;
    }
    const double diff = q[nd.axis] - p[nd.axis];
    const int first = diff < 0.0 ? nd.left : nd.right;
    const int second = diff < 0.0 ? nd.right : nd.left;
    search_rec(first, q, best_idx, best_d2);
    if (diff * diff < best_d2) {
      search_rec(second, q, best_idx, best_d2);
    }
  }

  void knn_rec(int nid, const Eigen::Vector3d& q, int k,
               std::vector<std::pair<double, int>>& heap) const {
    if (nid < 0) return;
    const Node& nd = nodes_[nid];
    const Eigen::Vector3d& p = (*pts_)[nd.pt_idx].p;
    const double d2 = (q - p).squaredNorm();
    if (static_cast<int>(heap.size()) < k) {
      heap.push_back({d2, nd.pt_idx});
      std::push_heap(heap.begin(), heap.end());
    } else if (d2 < heap.front().first) {
      std::pop_heap(heap.begin(), heap.end());
      heap.back() = {d2, nd.pt_idx};
      std::push_heap(heap.begin(), heap.end());
    }
    const double diff = q[nd.axis] - p[nd.axis];
    const int first = diff < 0.0 ? nd.left : nd.right;
    const int second = diff < 0.0 ? nd.right : nd.left;
    knn_rec(first, q, k, heap);
    if (static_cast<int>(heap.size()) < k || diff * diff < heap.front().first) {
      knn_rec(second, q, k, heap);
    }
  }

  const std::vector<PointNormal>* pts_ = nullptr;
  std::vector<int> indices_;
  std::vector<Node> nodes_;
  int root_ = -1;
};

// Voxel-grid downsampling in O(N)
inline std::vector<PointNormal> voxel_downsample(const std::vector<PointNormal>& in, double voxel_m) {
  struct KeyHash {
    size_t operator()(const std::array<int64_t, 3>& k) const noexcept {
      return static_cast<size_t>(k[0] * 73856093LL ^ k[1] * 19349663LL ^ k[2] * 83492791LL);
    }
  };
  struct Accum {
    Eigen::Vector3d p = Eigen::Vector3d::Zero();
    Eigen::Vector3d n = Eigen::Vector3d::Zero();
    Eigen::Vector3d ref_n = Eigen::Vector3d::Zero();
    int count = 0;
    int n_count = 0;
    bool corner_mixed = false;
  };
  std::unordered_map<std::array<int64_t, 3>, Accum, KeyHash> grid;
  grid.reserve(in.size() / 2 + 16);
  const double inv = 1.0 / std::max(voxel_m, 1e-4);
  for (const auto& pt : in) {
    std::array<int64_t, 3> key{
        static_cast<int64_t>(std::floor(pt.p.x() * inv)),
        static_cast<int64_t>(std::floor(pt.p.y() * inv)),
        static_cast<int64_t>(std::floor(pt.p.z() * inv))};
    auto& a = grid[key];
    a.p += pt.p;
    ++a.count;
    const double n2 = pt.n.squaredNorm();
    if (n2 > 0.25) {
      const Eigen::Vector3d nu = pt.n / std::sqrt(n2);
      if (a.n_count == 0) {
        a.ref_n = nu;
        a.n = nu;
        a.n_count = 1;
      } else {
        // Hemisphere-aligned accumulation: non-orientable SolidWorks STLs have ~48% inverted
        // triangle windings on the SAME flat face; flipping into ref_n hemisphere prevents +n+(-n)=0!
        // If two triangles inside one voxel meet at >40 deg (sharp corner/bevel), flag corner_mixed
        // and zero the voxel normal so sharp corners never bias sub-mm point-to-plane ICP.
        const double d = a.ref_n.dot(nu);
        if (std::abs(d) < 0.76) {
          a.corner_mixed = true;
        } else {
          a.n += (d < 0.0) ? Eigen::Vector3d(-nu) : nu;
          ++a.n_count;
        }
      }
    }
  }
  std::vector<PointNormal> out;
  out.reserve(grid.size());
  for (const auto& kv : grid) {
    Eigen::Vector3d p = kv.second.p / static_cast<double>(kv.second.count);
    Eigen::Vector3d n = Eigen::Vector3d::Zero();
    if (!kv.second.corner_mixed && kv.second.n_count > 0) {
      const double norm = kv.second.n.norm();
      if (norm > 1e-6) n = kv.second.n / norm;
    }
    out.push_back(PointNormal{p, n});
  }
  return out;
}

// Local k-NN PCA surface normal estimation oriented toward sensor_origin (zero PCL dependency!)
inline void estimate_normals_pca(
    std::vector<PointNormal>& pts,
    const Eigen::Vector3d& sensor_origin = Eigen::Vector3d(0.0, 0.0, 1.0),
    int k = 12) {
  if (pts.size() < 6) return;
  KdTree3D tree;
  tree.build(pts);
  const int kk = std::min<int>(k, static_cast<int>(pts.size()));
  for (size_t i = 0; i < pts.size(); ++i) {
    auto nbrs = tree.k_nearest(pts[i].p, kk);
    if (nbrs.size() < 3) continue;
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    for (int idx : nbrs) mean += pts[static_cast<size_t>(idx)].p;
    mean /= static_cast<double>(nbrs.size());

    Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
    for (int idx : nbrs) {
      const Eigen::Vector3d d = pts[static_cast<size_t>(idx)].p - mean;
      cov.noalias() += d * d.transpose();
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov);
    Eigen::Vector3d n = es.eigenvectors().col(0);
    const double nn = n.norm();
    if (nn > 1e-9) {
      n /= nn;
      if (n.dot(sensor_origin - pts[i].p) < 0.0) n = -n;
      pts[i].n = n;
    }
  }
}

inline Eigen::Matrix4d se3_exp(const Eigen::Matrix<double, 6, 1>& xi) {
  // xi = [tx, ty, tz, wx, wy, wz]
  Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
  const Eigen::Vector3d w = xi.tail<3>();
  const double theta = w.norm();
  if (theta > 1e-12) {
    T.block<3, 3>(0, 0) = Eigen::AngleAxisd(theta, w / theta).toRotationMatrix();
  }
  T.block<3, 1>(0, 3) = xi.head<3>();
  return T;
}

/**
 * Pure C++17 + Eigen 3.4 Point-to-Plane CAD ICP with 6x6 Fisher Information Matrix.
 * Registers observed partial cloud (`obs_world`) onto full CAD template (`cad_template`),
 * then inverts to obtain T_world_cad (immune to unseen-backface bias!).
 */
inline IcpResult6D run_fast_cad_icp(
    const std::vector<PointNormal>& obs_world,
    const std::vector<PointNormal>& cad_template,
    const KdTree3D& cad_tree,
    const Eigen::Matrix4d& T_world_cad_init,
    double max_corr_dist_m = 0.06,
    int max_iters = 25,
    double sigma_m = 0.004) {
  IcpResult6D res;
  if (obs_world.size() < 20 || cad_template.empty()) return res;

  Eigen::Matrix4d T_cad_world = T_world_cad_init.inverse();
  const double max_d2 = max_corr_dist_m * max_corr_dist_m;
  const double inv_var = 1.0 / (sigma_m * sigma_m);

  for (int it = 0; it < max_iters; ++it) {
    res.iterations = it + 1;
    Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
    Eigen::Matrix<double, 6, 1> b = Eigen::Matrix<double, 6, 1>::Zero();
    double sq_err = 0.0;
    int inliers = 0;

    const Eigen::Matrix3d R_cw = T_cad_world.block<3, 3>(0, 0);
    const Eigen::Vector3d t_cw = T_cad_world.block<3, 1>(0, 3);

    for (const auto& pt : obs_world) {
      const Eigen::Vector3d p_c = R_cw * pt.p + t_cw;
      double d2 = 0.0;
      const int idx = cad_tree.nearest(p_c, d2);
      if (idx < 0 || d2 > max_d2) continue;

      const auto& q = cad_template[idx];
      // Reject opposite-facing surface correspondences (prevents thin-plate front/back face flip!)
      if (pt.n.squaredNorm() > 0.25 && (R_cw * pt.n).dot(q.n) < 0.25) continue;
      const double r = q.n.dot(p_c - q.p);
      // Huber robust weight against outliers/glare artifacts
      const double abs_r = std::abs(r);
      const double w = (abs_r <= 0.008) ? 1.0 : (0.008 / abs_r);

      Eigen::Matrix<double, 6, 1> J;
      J.head<3>() = q.n;
      J.tail<3>() = p_c.cross(q.n);
      H.noalias() += (w * inv_var) * (J * J.transpose());
      b.noalias() -= (w * inv_var * r) * J;
      sq_err += r * r;
      ++inliers;
    }

    if (inliers < 15) break;
    res.inliers = inliers;
    res.rmse_m = std::sqrt(sq_err / static_cast<double>(inliers));

    // Levenberg-Marquardt damping for well-conditioned 6-DOF solve
    Eigen::Matrix<double, 6, 6> H_reg = H;
    H_reg.diagonal().head<3>().array() += 1e2;
    H_reg.diagonal().tail<3>().array() += 1e1;
    const Eigen::Matrix<double, 6, 1> dx = H_reg.ldlt().solve(b);
    T_cad_world = se3_exp(dx) * T_cad_world;

    if (dx.head<3>().norm() < 1e-5 && dx.tail<3>().norm() < 1e-5) {
      res.converged = true;
      break;
    }
  }

  res.T_world_cad = T_cad_world.inverse();

  // Compute final 6x6 Fisher information matrix in world frame around observed centroid
  Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
  for (const auto& pt : obs_world) centroid += pt.p;
  centroid /= static_cast<double>(obs_world.size());

  Eigen::Matrix<double, 6, 6> H_w = Eigen::Matrix<double, 6, 6>::Zero();
  H_w.diagonal().head<3>().array() = 1e2;
  H_w.diagonal().tail<3>().array() = 1e1;
  const Eigen::Matrix3d R_wc = res.T_world_cad.block<3, 3>(0, 0);
  const Eigen::Matrix3d R_cw = T_cad_world.block<3, 3>(0, 0);
  const Eigen::Vector3d t_cw = T_cad_world.block<3, 1>(0, 3);
  for (const auto& pt : obs_world) {
    const Eigen::Vector3d p_c = R_cw * pt.p + t_cw;
    double d2 = 0.0;
    const int idx = cad_tree.nearest(p_c, d2);
    if (idx < 0 || d2 > max_d2) continue;
    const Eigen::Vector3d n_w = R_wc * cad_template[idx].n;
    Eigen::Matrix<double, 6, 1> J;
    J.head<3>() = n_w;
    J.tail<3>() = (pt.p - centroid).cross(n_w);
    H_w.noalias() += inv_var * (J * J.transpose());
  }

  res.fisher_H = H_w;
  res.cov_6x6 = H_w.inverse();
  res.pos_sigma_mm = std::sqrt(std::max(0.0, res.cov_6x6.block<3, 3>(0, 0).trace())) * 1000.0;
  res.yaw_sigma_deg = std::sqrt(std::max(0.0, res.cov_6x6(5, 5))) * 180.0 / 3.14159265358979323846;
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> es(H_w);
  res.lambda_min = es.eigenvalues().minCoeff();
  if (res.inliers >= 15 && res.rmse_m < 0.015) res.converged = true;
  return res;
}

}  // namespace cs625
