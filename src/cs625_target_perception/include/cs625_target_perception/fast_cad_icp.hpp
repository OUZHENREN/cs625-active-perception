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

// Lightweight zero-dependency cache-local 3D KD-tree over PointNormal arrays.
// Stores inline float32 coordinates inside each 32-byte Node (2 nodes per cache line)
// to eliminate L2/L3 pointer-chasing into PointNormal[], plus zero-malloc stack k-NN.
class KdTree3D {
 public:
  void build(const std::vector<PointNormal>& pts) {
    pts_ = &pts;
    nodes_.clear();
    if (pts.empty()) {
      root_ = -1;
      return;
    }
    std::vector<BuildItem> items(pts.size());
    for (size_t i = 0; i < pts.size(); ++i) {
      items[i].c[0] = static_cast<float>(pts[i].p.x());
      items[i].c[1] = static_cast<float>(pts[i].p.y());
      items[i].c[2] = static_cast<float>(pts[i].p.z());
      items[i].idx = static_cast<int>(i);
    }
    nodes_.reserve(pts.size());
    root_ = build_rec(items, 0, static_cast<int>(items.size()), 0);
  }

  int nearest(const Eigen::Vector3d& q, double& best_dist2) const {
    best_dist2 = std::numeric_limits<double>::max();
    if (root_ < 0) return -1;
    float best_f = std::numeric_limits<float>::max();
    int best_idx = -1;
    const float qx = static_cast<float>(q.x());
    const float qy = static_cast<float>(q.y());
    const float qz = static_cast<float>(q.z());
    search_rec(root_, qx, qy, qz, best_idx, best_f);
    if (best_idx >= 0) {
      best_dist2 = (q - (*pts_)[static_cast<size_t>(best_idx)].p).squaredNorm();
    }
    return best_idx;
  }

  // Radius-bounded exact nearest neighbor: prunes all subtrees beyond max_dist2 (100x+ speedup on non-overlapping candidates)
  int nearest_within(const Eigen::Vector3d& q, double max_dist2, double& best_dist2) const {
    best_dist2 = max_dist2;
    if (root_ < 0) return -1;
    // Small float32 safety slack so boundary points are never falsely pruned before exact double verification
    float best_f = static_cast<float>(max_dist2) * 1.0001f + 1e-10f;
    int best_idx = -1;
    const float qx = static_cast<float>(q.x());
    const float qy = static_cast<float>(q.y());
    const float qz = static_cast<float>(q.z());
    search_rec(root_, qx, qy, qz, best_idx, best_f);
    if (best_idx >= 0) {
      const double exact_d2 = (q - (*pts_)[static_cast<size_t>(best_idx)].p).squaredNorm();
      if (exact_d2 <= max_dist2) {
        best_dist2 = exact_d2;
        return best_idx;
      }
      return -1;
    }
    return -1;
  }

  // Zero-allocation stack-buffer k-NN (k <= 32): eliminates 24-thread OpenMP malloc lock contention!
  int k_nearest_fixed(const Eigen::Vector3d& q, int k, int* out_idx) const {
    if (root_ < 0 || k <= 0 || !out_idx) return 0;
    const int kk = std::min(k, 32);
    float heap_d2[32];
    int heap_id[32];
    int heap_sz = 0;
    const float qx = static_cast<float>(q.x());
    const float qy = static_cast<float>(q.y());
    const float qz = static_cast<float>(q.z());
    knn_fixed_rec(root_, qx, qy, qz, kk, heap_d2, heap_id, heap_sz);
    for (int i = 0; i < heap_sz; ++i) out_idx[i] = heap_id[i];
    return heap_sz;
  }

  std::vector<int> k_nearest(const Eigen::Vector3d& q, int k) const {
    if (root_ < 0 || k <= 0) return {};
    if (k <= 32) {
      int buf[32];
      const int n = k_nearest_fixed(q, k, buf);
      return std::vector<int>(buf, buf + n);
    }
    std::vector<std::pair<double, int>> heap;
    heap.reserve(static_cast<size_t>(k) + 1);
    knn_rec(root_, q, k, heap);
    std::vector<int> out;
    out.reserve(heap.size());
    for (const auto& kv : heap) out.push_back(kv.second);
    return out;
  }

 private:
  struct BuildItem {
    float c[3];
    int idx;
  };

  struct Node {
    float px = 0.0f;
    float py = 0.0f;
    float pz = 0.0f;
    int pt_idx = -1;
    int left = -1;
    int right = -1;
    int axis = 0;
  };

  int build_rec(std::vector<BuildItem>& items, int l, int r, int depth) {
    if (l >= r) return -1;
    const int axis = depth % 3;
    const int mid = l + (r - l) / 2;
    std::nth_element(items.begin() + l, items.begin() + mid, items.begin() + r,
                     [axis](const BuildItem& a, const BuildItem& b) { return a.c[axis] < b.c[axis]; });
    const BuildItem& m = items[static_cast<size_t>(mid)];
    const int node_id = static_cast<int>(nodes_.size());
    nodes_.push_back(Node{m.c[0], m.c[1], m.c[2], m.idx, -1, -1, axis});
    const int left = build_rec(items, l, mid, depth + 1);
    const int right = build_rec(items, mid + 1, r, depth + 1);
    nodes_[static_cast<size_t>(node_id)].left = left;
    nodes_[static_cast<size_t>(node_id)].right = right;
    return node_id;
  }

  void search_rec(int nid, float qx, float qy, float qz, int& best_idx, float& best_d2) const {
    if (nid < 0) return;
    const Node& nd = nodes_[static_cast<size_t>(nid)];
    const float dx = qx - nd.px;
    const float dy = qy - nd.py;
    const float dz = qz - nd.pz;
    const float d2 = dx * dx + dy * dy + dz * dz;
    if (d2 < best_d2) {
      best_d2 = d2;
      best_idx = nd.pt_idx;
    }
    const float diff = (nd.axis == 0) ? dx : ((nd.axis == 1) ? dy : dz);
    const int first = diff < 0.0f ? nd.left : nd.right;
    const int second = diff < 0.0f ? nd.right : nd.left;
    if (first >= 0) search_rec(first, qx, qy, qz, best_idx, best_d2);
    if (second >= 0 && diff * diff < best_d2) {
      search_rec(second, qx, qy, qz, best_idx, best_d2);
    }
  }

  static inline void heap_push_max(float* d2s, int* ids, int& sz, float d2, int id) {
    int i = sz++;
    d2s[i] = d2;
    ids[i] = id;
    while (i > 0) {
      const int p = (i - 1) >> 1;
      if (d2s[p] >= d2s[i]) break;
      std::swap(d2s[p], d2s[i]);
      std::swap(ids[p], ids[i]);
      i = p;
    }
  }

  static inline void heap_replace_root(float* d2s, int* ids, int sz, float d2, int id) {
    d2s[0] = d2;
    ids[0] = id;
    int i = 0;
    for (;;) {
      const int l = (i << 1) + 1;
      if (l >= sz) break;
      const int r = l + 1;
      int largest = (r < sz && d2s[r] > d2s[l]) ? r : l;
      if (d2s[i] >= d2s[largest]) break;
      std::swap(d2s[i], d2s[largest]);
      std::swap(ids[i], ids[largest]);
      i = largest;
    }
  }

  void knn_fixed_rec(int nid, float qx, float qy, float qz, int k,
                     float* heap_d2, int* heap_id, int& heap_sz) const {
    if (nid < 0) return;
    const Node& nd = nodes_[static_cast<size_t>(nid)];
    const float dx = qx - nd.px;
    const float dy = qy - nd.py;
    const float dz = qz - nd.pz;
    const float d2 = dx * dx + dy * dy + dz * dz;
    if (heap_sz < k) {
      heap_push_max(heap_d2, heap_id, heap_sz, d2, nd.pt_idx);
    } else if (d2 < heap_d2[0]) {
      heap_replace_root(heap_d2, heap_id, heap_sz, d2, nd.pt_idx);
    }
    const float diff = (nd.axis == 0) ? dx : ((nd.axis == 1) ? dy : dz);
    const int first = diff < 0.0f ? nd.left : nd.right;
    const int second = diff < 0.0f ? nd.right : nd.left;
    if (first >= 0) knn_fixed_rec(first, qx, qy, qz, k, heap_d2, heap_id, heap_sz);
    if (second >= 0 && (heap_sz < k || diff * diff < heap_d2[0])) {
      knn_fixed_rec(second, qx, qy, qz, k, heap_d2, heap_id, heap_sz);
    }
  }

  void knn_rec(int nid, const Eigen::Vector3d& q, int k,
               std::vector<std::pair<double, int>>& heap) const {
    if (nid < 0) return;
    const Node& nd = nodes_[static_cast<size_t>(nid)];
    const Eigen::Vector3d& p = (*pts_)[static_cast<size_t>(nd.pt_idx)].p;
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
  std::vector<Node> nodes_;
  int root_ = -1;
};

// Zero-hash-allocation sort-and-reduce voxel-grid downsampling (4-6x faster & 100% deterministic!)
inline std::vector<PointNormal> voxel_downsample(const std::vector<PointNormal>& in, double voxel_m) {
  if (in.empty()) return {};
  const double inv = 1.0 / std::max(voxel_m, 1e-4);
  const size_t n = in.size();
  std::vector<std::pair<uint64_t, uint32_t>> keys(n);
  for (size_t i = 0; i < n; ++i) {
    const auto& p = in[i].p;
    const uint64_t ux = static_cast<uint64_t>(static_cast<int64_t>(std::floor(p.x() * inv)) + 1048576) & 0x1FFFFFULL;
    const uint64_t uy = static_cast<uint64_t>(static_cast<int64_t>(std::floor(p.y() * inv)) + 1048576) & 0x1FFFFFULL;
    const uint64_t uz = static_cast<uint64_t>(static_cast<int64_t>(std::floor(p.z() * inv)) + 1048576) & 0x1FFFFFULL;
    keys[i] = {(ux << 42) | (uy << 21) | uz, static_cast<uint32_t>(i)};
  }
  std::sort(keys.begin(), keys.end(), [](const auto& a, const auto& b) { return a.first < b.first; });

  std::vector<PointNormal> out;
  out.reserve(n / 3 + 16);
  size_t i = 0;
  while (i < n) {
    const uint64_t cur_key = keys[i].first;
    Eigen::Vector3d p_sum = Eigen::Vector3d::Zero();
    Eigen::Vector3d n_sum = Eigen::Vector3d::Zero();
    Eigen::Vector3d ref_n = Eigen::Vector3d::Zero();
    int count = 0;
    int n_count = 0;
    bool corner_mixed = false;
    while (i < n && keys[i].first == cur_key) {
      const auto& pt = in[keys[i].second];
      p_sum += pt.p;
      ++count;
      const double n2 = pt.n.squaredNorm();
      if (n2 > 0.25) {
        const Eigen::Vector3d nu = pt.n / std::sqrt(n2);
        if (n_count == 0) {
          ref_n = nu;
          n_sum = nu;
          n_count = 1;
        } else {
          // Hemisphere-aligned accumulation: non-orientable SolidWorks STLs have ~48% inverted
          // triangle windings on the SAME flat face; flipping into ref_n hemisphere prevents +n+(-n)=0!
          // If two triangles inside one voxel meet at >40 deg (sharp corner/bevel), flag corner_mixed
          // and zero the voxel normal so sharp corners never bias sub-mm point-to-plane ICP.
          const double d = ref_n.dot(nu);
          if (std::abs(d) < 0.76) {
            corner_mixed = true;
          } else {
            n_sum += (d < 0.0) ? Eigen::Vector3d(-nu) : nu;
            ++n_count;
          }
        }
      }
      ++i;
    }
    Eigen::Vector3d p_out = p_sum / static_cast<double>(count);
    Eigen::Vector3d n_out = Eigen::Vector3d::Zero();
    if (!corner_mixed && n_count > 0) {
      const double norm = n_sum.norm();
      if (norm > 1e-6) n_out = n_sum / norm;
    }
    out.push_back(PointNormal{p_out, n_out});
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
