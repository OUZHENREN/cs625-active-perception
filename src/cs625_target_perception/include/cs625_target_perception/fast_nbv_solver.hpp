#pragma once

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace cs625_nbv {

using Vec3 = Eigen::Vector3d;
using Vec6 = Eigen::Matrix<double, 6, 1>;
using Mat3 = Eigen::Matrix3d;
using Mat4 = Eigen::Matrix4d;
using Mat6 = Eigen::Matrix<double, 6, 6>;

static constexpr double kPi = 3.14159265358979323846;
static constexpr double kDeg2Rad = kPi / 180.0;
static constexpr double kRad2Deg = 180.0 / kPi;

struct NbvFk {
  Mat4 T_flange = Mat4::Identity();
  Mat4 T_ft = Mat4::Identity();
  Mat4 T_tcp = Mat4::Identity();
  std::array<Mat4, 6> link_frames{};
  std::array<Vec3, 6> joint_origins{};
  std::array<Vec3, 6> joint_axes{};
};

inline Mat4 rigid_xyz_rx(double x, double y, double z, double rx) {
  Mat4 T = Mat4::Identity();
  if (std::abs(rx) > 1e-12) {
    T.block<3, 3>(0, 0) = Eigen::AngleAxisd(rx, Vec3::UnitX()).toRotationMatrix();
  }
  T(0, 3) = x;
  T(1, 3) = y;
  T(2, 3) = z;
  return T;
}

inline Mat4 rot_z(double a) {
  Mat4 T = Mat4::Identity();
  T.block<3, 3>(0, 0) = Eigen::AngleAxisd(a, Vec3::UnitZ()).toRotationMatrix();
  return T;
}

inline NbvFk fk_cs625(const std::array<double, 6>& q) {
  static constexpr double kRx[6] = {0.0, 1.5707999, 0.0, 0.0, 1.5707999, -1.5707999};
  static constexpr double kTx[6] = {0.0, 0.0, -0.7505170, -0.6230980, 0.0, 0.0};
  static constexpr double kTy[6] = {0.0, 0.0, 0.0, 0.0, -0.1279060, 0.1274780};
  static constexpr double kTz[6] = {0.2310070, 0.0, 0.0, 0.1711440, 0.0, 0.0};
  NbvFk r;
  Mat4 T = Mat4::Identity();
  for (int i = 0; i < 6; ++i) {
    T = T * rigid_xyz_rx(kTx[i], kTy[i], kTz[i], kRx[i]);
    r.joint_origins[i] = T.block<3, 1>(0, 3);
    r.joint_axes[i] = T.block<3, 1>(0, 2);
    T = T * rot_z(q[i]);
    r.link_frames[i] = T;
  }
  r.T_flange = T;
  Mat4 T_ft = Mat4::Identity();
  T_ft(2, 3) = 0.045;
  r.T_ft = T * T_ft;
  Mat4 T_tcp = Mat4::Identity();
  T_tcp(0, 3) = -0.0305;
  T_tcp(2, 3) = 0.0995;
  r.T_tcp = T * T_tcp;
  return r;
}

inline double pt_seg_dist(const Vec3& p, const Vec3& a, const Vec3& b) {
  const Vec3 ab = b - a;
  const double d2 = ab.squaredNorm();
  if (d2 <= 1e-12) return (p - a).norm();
  const double t = std::clamp((p - a).dot(ab) / d2, 0.0, 1.0);
  return (p - (a + t * ab)).norm();
}

// Exact 1:1 tool0/camera/motor-guard/finger self-collision clearance (meters) matching admittance_math.hpp
inline double tool_self_clearance_m(const NbvFk& fk) {
  const Mat3 R_t = fk.T_ft.block<3, 3>(0, 0);
  const Vec3 p_t = fk.T_ft.block<3, 1>(0, 3);
  static const std::array<Vec3, 20> kPts = {{
      Vec3(0.1271, -0.1190, 0.005), Vec3(0.1271, -0.1190, 0.090),
      Vec3(0.1271,  0.0600, 0.005), Vec3(0.1271,  0.0600, 0.090),
      Vec3(0.0650, -0.1190, 0.045), Vec3(0.0950,  0.0860, 0.005),
      Vec3(0.0950,  0.0860, 0.085), Vec3(0.0950, -0.0860, 0.005),
      Vec3(0.0950, -0.0860, 0.085), Vec3(-0.0495, 0.0860, 0.045),
      Vec3(-0.0495,-0.0860, 0.045), Vec3(0.0200,  0.0860, 0.1845),
      Vec3(0.0200, -0.0860, 0.1845), Vec3(-0.0500, 0.0860, 0.1845),
      Vec3(-0.0500,-0.0860, 0.1845), Vec3(-0.0150, 0.0000, 0.1845),
      Vec3(-0.0320, 0.1200, 0.1050), Vec3(-0.0320,-0.1200, 0.1050),
      Vec3(-0.0490, 0.0960, 0.1275), Vec3(-0.0490,-0.0960, 0.1275),
  }};
  auto xf = [](const Mat4& M, const Vec3& v) -> Vec3 {
    return M.block<3, 3>(0, 0) * v + M.block<3, 1>(0, 3);
  };
  const Vec3 up_a = xf(fk.link_frames[1], Vec3(0.0, 0.0, 0.2233));
  const Vec3 up_b = xf(fk.link_frames[1], Vec3(-0.7505, 0.0, 0.2233));
  const Vec3 fa_a = xf(fk.link_frames[2], Vec3(0.02, 0.0, 0.0502));
  const Vec3 fa_b = xf(fk.link_frames[2], Vec3(-0.6231, 0.0, 0.0502));
  const Vec3 fa_s = xf(fk.link_frames[2], Vec3(-0.6231, 0.0, 0.1450));
  const Vec3 pw1 = fk.link_frames[3].block<3, 1>(0, 3);
  const Vec3 pw2 = fk.link_frames[4].block<3, 1>(0, 3);

  double min_c = 10.0;
  for (const auto& lp : kPts) {
    const Vec3 pw = p_t + R_t * lp;
    const double d_up = pt_seg_dist(pw, up_a, up_b) - 0.085;
    const double d_fa = std::min(pt_seg_dist(pw, fa_a, fa_b) - 0.068,
                                 pt_seg_dist(pw, fa_b, fa_s) - 0.058);
    const double d_w1 = (pw - pw1).norm() - 0.058;
    const double d_w2 = (pw - pw2).norm() - 0.052;
    const double d_bs = pt_seg_dist(pw, Vec3(0, 0, 0), Vec3(0, 0, 0.23)) - 0.105;
    min_c = std::min(min_c, std::min({d_up, d_fa, d_w1, d_w2, d_bs}));
  }
  return min_c;
}

// Check tool0/camera/motor-guard stays above tables & outside target AABB
inline bool tool_env_clear(const NbvFk& fk, const Vec3& target_center, double min_z_table = 0.02) {
  const Mat3 R_t = fk.T_ft.block<3, 3>(0, 0);
  const Vec3 p_t = fk.T_ft.block<3, 1>(0, 3);
  static const std::array<Vec3, 8> kPts = {{
      Vec3(0.1271, -0.1190, 0.045), Vec3(0.1271, 0.0600, 0.045),
      Vec3(0.0200,  0.0860, 0.1845), Vec3(0.0200,-0.0860, 0.1845),
      Vec3(-0.0500, 0.0860, 0.1845), Vec3(-0.0500,-0.0860, 0.1845),
      Vec3(-0.0320, 0.1200, 0.1050), Vec3(-0.0320,-0.1200, 0.1050),
  }};
  for (const auto& lp : kPts) {
    const Vec3 pw = p_t + R_t * lp;
    if (pw.z() < min_z_table) return false;
    if ((pw - target_center).norm() < 0.24) return false;  // Keep physical tool clear of workpiece/slot body
  }
  return true;
}

inline Mat3 look_at_optical_rot(const Vec3& cam_pos, const Vec3& target, const Vec3& up_hint = Vec3(0, 0, 1)) {
  Vec3 z = target - cam_pos;
  const double zn = z.norm();
  if (zn < 1e-6) return Mat3::Identity();
  z /= zn;
  Vec3 up = up_hint;
  if (std::abs(z.dot(up)) > 0.96) up = Vec3(1, 0, 0);
  // ROS optical convention: +Z forward, +Y down, +X right
  Vec3 x = z.cross(up);
  x.normalize();
  Vec3 y = z.cross(x);
  y.normalize();
  Mat3 R;
  R.col(0) = x;
  R.col(1) = y;
  R.col(2) = z;
  return R;
}

struct NbvIkResult {
  bool ok = false;
  std::array<double, 6> q{};
  double self_clearance_m = 0.0;
};

// Fast multi-seed DLS-IK strictly inside layered unloaded_observe bounds + >=20mm self-clearance
inline NbvIkResult solve_nbv_ik(
    const Vec3& target_tcp_pos,
    const Mat3& target_tcp_rot,
    const std::array<double, 6>& q_ref,
    const std::array<double, 6>& j_min,
    const std::array<double, 6>& j_max,
    const Vec3& target_center,
    double min_self_clearance_m = 0.020) {
  static const std::array<std::array<double, 6>, 6> kSeedsDeg = {{
      { 35.0, -55.0, -115.0, -70.0, 115.0,  75.0},   // standby_dual_table (2026-12-25 3-table sync)
      {105.0, -95.0, -125.0, -50.0,  90.0, 105.0},   // left-table right-3/4 J1>110 seed
      { 43.1, -57.4, -146.3,  14.3,  92.8,  89.8},   // workpiece_coarse_efficient
      { 35.0, -95.0,  -95.0, -80.0,  90.0,  35.0},   // workpiece mid
      {  6.8, -87.9,  -91.9, -50.5,  94.4,  91.2},   // baseline
      {-18.0, -95.0, -105.0, -65.0,  90.0, -15.0},   // slot side
  }};

  std::array<std::array<double, 6>, 8> seeds{};
  seeds[0] = q_ref;
  seeds[1] = q_ref;
  seeds[1][0] = std::clamp(std::atan2(target_tcp_pos.y(), target_tcp_pos.x()), j_min[0] + 0.05, j_max[0] - 0.05);
  for (int k = 0; k < 6; ++k) {
    for (int j = 0; j < 6; ++j) seeds[k + 2][j] = kSeedsDeg[k][j] * kDeg2Rad;
  }

  NbvIkResult best;
  double best_dist = 1e9;
  for (int si = 0; si < 8; ++si) {
    auto q = seeds[si];
    for (int j = 0; j < 6; ++j) q[j] = std::clamp(q[j], j_min[j], j_max[j]);

    bool conv = false;
    NbvFk fk{};
    for (int it = 0; it < 38; ++it) {
      fk = fk_cs625(q);
      const Vec3 ep = target_tcp_pos - fk.T_tcp.block<3, 1>(0, 3);
      const Mat3 Re = target_tcp_rot * fk.T_tcp.block<3, 3>(0, 0).transpose();
      Eigen::AngleAxisd aa(Re);
      Vec3 er = Vec3::Zero();
      if (std::isfinite(aa.angle()) && std::abs(aa.angle()) > 1e-9) er = aa.axis() * aa.angle();
      const double pn = ep.norm();
      const double rn = er.norm();
      if (pn < 0.0008 && rn < 0.003) {
        conv = true;
        break;
      }
      Mat6 J = Mat6::Zero();
      const Vec3 ptcp = fk.T_tcp.block<3, 1>(0, 3);
      for (int i = 0; i < 6; ++i) {
        J.block<3, 1>(0, i) = fk.joint_axes[i].cross(ptcp - fk.joint_origins[i]);
        J.block<3, 1>(3, i) = fk.joint_axes[i];
      }
      Vec6 err;
      err.head<3>() = ep;
      err.tail<3>() = er;
      const double lam = 0.025 + 0.08 * std::min(pn + rn, 0.5);
      const Mat6 JJt = J * J.transpose() + (lam * lam) * Mat6::Identity();
      Vec6 dq = J.transpose() * JJt.ldlt().solve(err);
      const double pk = dq.cwiseAbs().maxCoeff();
      if (pk > 0.35) dq *= (0.35 / pk);
      for (int j = 0; j < 6; ++j) q[j] = std::clamp(q[j] + dq[j], j_min[j], j_max[j]);
    }
    if (!conv) continue;
    // Check joint bounds, low-shoulder table-sweep guard, wrist3 flip, self-collision >= 20 mm, env clear
    if (std::abs(q[5] * kRad2Deg) > 170.0) continue;
    if (q[1] * kRad2Deg > -20.0 && std::abs(q[2] * kRad2Deg) > 100.0) continue;
    const double sclr = tool_self_clearance_m(fk);
    if (sclr < min_self_clearance_m) continue;
    if (!tool_env_clear(fk, target_center)) continue;

    // Prefer continuous branch near q_ref
    double travel = 0.0;
    for (int j = 0; j < 6; ++j) travel += std::abs(q[j] - q_ref[j]);
    if (travel < best_dist) {
      best_dist = travel;
      best.ok = true;
      best.q = q;
      best.self_clearance_m = sclr;
      if (si == 0 && travel < 1.8) break;  // Continuity seed succeeded directly!
    }
  }
  return best;
}

// Compute 6x6 scaled Fisher Information Matrix (D+E optimal) for a candidate camera pose over oriented surface samples
struct FisherScore {
  int visible_pts = 0;
  double logdet = 0.0;
  double lmin = 0.0;
  double yaw_sigma_deg = 99.0;
  double score = -1e9;
};

inline FisherScore evaluate_fisher_6dof(
    const Vec3& cam_pos,
    const Mat3& cam_rot,
    const Vec3& obj_pos,
    const Mat3& obj_rot,
    const std::vector<Vec3>& tpl_pts_obj,
    const std::vector<Vec3>& tpl_nrms_obj,
    const Mat6& H_prior,
    double fx, double fy, double cx, double cy, int width, int height,
    const std::array<double, 6>& q_ref,
    const std::array<double, 6>& q_cand,
    double optical_prior) {
  FisherScore out;
  const Mat3 R_cam_inv = cam_rot.transpose();
  Mat6 dH = Mat6::Zero();
  int vis = 0;
  constexpr double kInvVar = 1.0 / (0.002 * 0.002);  // 2 mm depth sigma

  const size_t n = tpl_pts_obj.size();
  for (size_t i = 0; i < n; ++i) {
    const Vec3 pw = obj_rot * tpl_pts_obj[i] + obj_pos;
    const Vec3 nw = obj_rot * tpl_nrms_obj[i];
    const Vec3 pc = R_cam_inv * (pw - cam_pos);
    const double z = pc.z();
    if (z < 0.45 || z > 1.35) continue;
    const double u = fx * pc.x() / z + cx;
    const double v = fy * pc.y() / z + cy;
    if (u < 20.0 || u > width - 20.0 || v < 20.0 || v > height - 20.0) continue;

    const Vec3 ray = (cam_pos - pw).normalized();
    const double cos_inc = nw.dot(ray);
    if (cos_inc < 0.18) continue;  // Grazing (>80 deg) or back-facing

    // Brushed aluminum empirical signal quality: peaks at ~35-62 deg incidence, drops on specular <15 deg
    const double inc_deg = std::acos(std::clamp(cos_inc, -1.0, 1.0)) * kRad2Deg;
    double w_opt = cos_inc;
    if (inc_deg < 22.0) w_opt *= 0.45;  // Penalize head-on laser specular glare on brushed Al

    Vec6 J;
    J.head<3>() = nw;
    J.tail<3>() = (pw - obj_pos).cross(nw);
    dH.noalias() += (w_opt * kInvVar) * (J * J.transpose());
    ++vis;
  }
  out.visible_pts = vis;
  if (vis < 30) return out;

  Mat6 H = H_prior + dH;
  // Scale rotation block to comparable metric lever arm (0.20 m)
  Mat6 S = Mat6::Identity();
  S.diagonal().tail<3>().array() = 1.0 / 0.20;
  Mat6 Hs = S * H * S;
  Eigen::SelfAdjointEigenSolver<Mat6> es(Hs);
  if (es.info() != Eigen::Success) return out;
  const auto ev = es.eigenvalues();
  double lmin = std::max(ev[0], 1.0);
  double ld = 0.0;
  for (int i = 0; i < 6; ++i) ld += std::log(std::max(ev[i], 1.0));
  out.logdet = ld;
  out.lmin = lmin;
  Mat6 cov = H.ldlt().solve(Mat6::Identity());
  out.yaw_sigma_deg = std::sqrt(std::max(0.0, cov(5, 5))) * kRad2Deg;

  double dq_arm = 0.0;
  for (int j = 0; j < 6; ++j) dq_arm += std::abs(q_cand[j] - q_ref[j]);
  const double dq_wrist = std::hypot(q_cand[4] - q_ref[4], q_cand[5] - q_ref[5]) * kRad2Deg;

  // D-opt + E-opt + optical cone prior - smooth motion & wrist twist penalty
  out.score = 0.55 * ld + 0.90 * std::log(lmin) + 2.50 * optical_prior
              - 0.35 * dq_arm - 0.012 * dq_wrist;
  return out;
}

}  // namespace cs625_nbv
