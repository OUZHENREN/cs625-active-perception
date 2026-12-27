#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

#ifdef _OPENMP
#include <omp.h>
#endif

#include "cs625_target_perception/fast_nbv_solver.hpp"

namespace {

using namespace cs625_nbv;

bool check_workpiece_optical_cone(
    const Vec3& cam_pos,
    const Mat3& cam_rot,
    const Vec3& obj_pos,
    const Mat3& obj_rot,
    double d_min, double d_max,
    double el_min, double el_max,
    double inc_min, double inc_max,
    double fx, double fy, double cx, double cy, int width, int height,
    double& out_prior, double& out_dist, double& out_elev) {
  const Vec3 center = obj_pos + obj_rot * Vec3(-0.2085, 0.0634, -0.0184);
  const Vec3 v = cam_pos - center;
  const double dist = v.norm();
  if (dist < d_min || dist > d_max) return false;
  const double horiz = std::hypot(v.x(), v.y());
  const double elev = std::atan2(v.z(), std::max(horiz, 1e-6)) * kRad2Deg;
  if (elev < el_min || elev > el_max) return false;

  // 8-corner workpiece AABB projection must lie strictly inside 1280x960 PS800-E1 FOV with margin
  static const double kXs[2] = {-0.432, 0.015};
  static const double kYs[2] = {-0.022, 0.110};
  static const double kZs[2] = {-0.240, 0.225};
  const Mat3 R_inv = cam_rot.transpose();
  const double mx = 0.025 * width;
  const double my = 0.025 * height;
  for (double ox : kXs) {
    for (double oy : kYs) {
      for (double oz : kZs) {
        const Vec3 pw = obj_pos + obj_rot * Vec3(ox, oy, oz);
        const Vec3 pc = R_inv * (pw - cam_pos);
        if (pc.z() < 0.35) return false;
        const double u = fx * pc.x() / pc.z() + cx;
        const double vv = fy * pc.y() / pc.z() + cy;
        if (u < mx || u > width - mx || vv < my || vv > height - my) return false;
      }
    }
  }

  // Evaluate 3 orthogonal face incidence angles (front/back Y, side X, top Z)
  const Vec3 ray = v / dist;
  const double inc_y = std::acos(std::clamp(std::abs(ray.dot(obj_rot.col(1))), 0.0, 1.0)) * kRad2Deg;
  const double inc_x = std::acos(std::clamp(std::abs(ray.dot(obj_rot.col(0))), 0.0, 1.0)) * kRad2Deg;
  const double inc_z = std::acos(std::clamp(std::abs(ray.dot(obj_rot.col(2))), 0.0, 1.0)) * kRad2Deg;
  int good_faces = 0;
  for (double inc : {inc_y, inc_x, inc_z}) {
    if (inc >= inc_min && inc <= inc_max) ++good_faces;
  }
  if (good_faces < 2) return false;

  // Smooth Gaussian optical quality prior centered on empirical PS800-E1 golden cone (d~0.75m, elev~38 deg)
  const double e_d = (dist - 0.75) / 0.08;
  const double e_el = (elev - 38.5) / 8.0;
  out_prior = 0.45 * static_cast<double>(good_faces) / 3.0 +
              0.55 * std::exp(-0.5 * (e_d * e_d + e_el * e_el));
  out_dist = dist;
  out_elev = elev;
  return true;
}

}  // namespace

extern "C" {

// 24-core OpenMP station-free 6-DOF workpiece NBV solver (<40 ms).
// Uses layered unloaded_observe joint bounds + >=20mm tool0/camera/motor-guard self-collision guard.
// Returns 1 on success, 0 on failure.
int cs625_nbv_solve_workpiece(
    const double* obj_pose_16,
    const double* T_tcp_cam_16,
    const double* q_ref_6,
    const double* j_min_6,
    const double* j_max_6,
    const double* tpl_pts_3N,
    const double* tpl_nrms_3N,
    int n_tpl,
    const double* intrinsics_6,  // [fx, fy, cx, cy, width, height]
    double min_self_clearance_m,
    double* out_tcp_3,
    double* out_quat_xyzw_4,
    double* out_q_6,
    double* out_metrics_6) {     // [score, dist_m, elev_deg, logdet, lmin, yaw_sigma_deg]
  if (!obj_pose_16 || !T_tcp_cam_16 || !q_ref_6 || !j_min_6 || !j_max_6 ||
      !tpl_pts_3N || !tpl_nrms_3N || n_tpl < 30 || !intrinsics_6 ||
      !out_tcp_3 || !out_quat_xyzw_4 || !out_q_6) {
    return 0;
  }

  Mat4 T_obj = Mat4::Identity();
  Mat4 T_tc = Mat4::Identity();
  for (int r = 0; r < 4; ++r) {
    for (int c = 0; c < 4; ++c) {
      T_obj(r, c) = obj_pose_16[4 * r + c];
      T_tc(r, c) = T_tcp_cam_16[4 * r + c];
    }
  }
  const Vec3 obj_pos = T_obj.block<3, 1>(0, 3);
  const Mat3 obj_rot = T_obj.block<3, 3>(0, 0);
  const Mat4 T_ct = T_tc.inverse();
  const Vec3 target_center = obj_pos + obj_rot * Vec3(-0.2085, 0.0634, -0.0184);

  std::array<double, 6> q_ref{}, j_min{}, j_max{};
  for (int j = 0; j < 6; ++j) {
    q_ref[j] = q_ref_6[j];
    j_min[j] = j_min_6[j];
    j_max[j] = j_max_6[j];
  }

  // Subsample template to <= 600 points for ~0.05 ms Fisher scoring per candidate
  const int stride = std::max(1, n_tpl / 600);
  std::vector<Vec3> pts, nrms;
  pts.reserve(static_cast<size_t>(n_tpl / stride + 1));
  nrms.reserve(static_cast<size_t>(n_tpl / stride + 1));
  for (int i = 0; i < n_tpl; i += stride) {
    pts.emplace_back(tpl_pts_3N[3 * i], tpl_pts_3N[3 * i + 1], tpl_pts_3N[3 * i + 2]);
    nrms.emplace_back(tpl_nrms_3N[3 * i], tpl_nrms_3N[3 * i + 1], tpl_nrms_3N[3 * i + 2]);
  }

  const double fx = intrinsics_6[0], fy = intrinsics_6[1];
  const double cx = intrinsics_6[2], cy = intrinsics_6[3];
  const int W = static_cast<int>(intrinsics_6[4]), H_img = static_cast<int>(intrinsics_6[5]);
  const bool non_upright = std::abs(obj_rot(2, 2)) < 0.70;

  Mat6 H_prior = Mat6::Zero();
  H_prior.diagonal().head<3>().array() = 1e2;
  H_prior.diagonal().tail<3>().array() = 1e1;

  struct CandInput {
    double az, el, rad, prior, dist, elev;
  };
  struct CandResult {
    bool ok = false;
    double score = -1e9;
    double dist = 0.0, elev = 0.0, logdet = 0.0, lmin = 0.0, yaw_sig = 99.0;
    Vec3 tcp = Vec3::Zero();
    Mat3 R_tcp = Mat3::Identity();
    std::array<double, 6> q{};
  };

  CandResult best;

  // Stage A (tight brushed-Al cone) -> Stage B (wide hemisphere fallback for arbitrary desk poses)
  for (int stage = 0; stage < 2 && !best.ok; ++stage) {
    const bool wide = (stage == 1);
    const double d_min = wide ? 0.60 : 0.68;
    const double d_max = wide ? 0.92 : 0.84;
    const double el_min = wide ? 26.0 : 33.0;
    const double el_max = non_upright ? (wide ? 72.0 : 62.0) : (wide ? 52.0 : 45.0);
    const double inc_min = wide ? 22.0 : 28.0;
    const double inc_max = wide ? 72.0 : 66.0;
    const double az_step = wide ? 10.0 : 12.0;

    std::vector<double> el_vals;
    for (double el = el_min + 2.0; el <= el_max - 1.0; el += (wide ? 7.0 : 4.0)) el_vals.push_back(el);
    std::vector<double> r_vals = wide ? std::vector<double>{0.66, 0.74, 0.82, 0.88}
                                      : std::vector<double>{0.71, 0.76, 0.81};

    std::vector<CandInput> pre;
    for (double az = -180.0; az < 180.0; az += az_step) {
      const double ar = az * kDeg2Rad;
      const double ca = std::cos(ar), sa = std::sin(ar);
      for (double el : el_vals) {
        const double er = el * kDeg2Rad;
        const double ce = std::cos(er), se = std::sin(er);
        for (double rad : r_vals) {
          const Vec3 cam_pos = target_center + Vec3(rad * ce * ca, rad * ce * sa, rad * se);
          if (cam_pos.z() < 0.44 || cam_pos.z() > 1.32) continue;
          const double br = std::hypot(cam_pos.x(), cam_pos.y());
          if (br < 0.25 || br > 1.42) continue;
          const Mat3 cam_rot0 = look_at_optical_rot(cam_pos, target_center);
          double prior = 0.0, dm = 0.0, eld = 0.0;
          if (!check_workpiece_optical_cone(cam_pos, cam_rot0, obj_pos, obj_rot,
                                            d_min, d_max, el_min, el_max, inc_min, inc_max,
                                            fx, fy, cx, cy, W, H_img, prior, dm, eld)) {
            continue;
          }
          pre.push_back({az, el, rad, prior, dm, eld});
        }
      }
    }
    if (pre.empty()) continue;

    // Parallel OpenMP evaluation across all 24 cores (IK + >=20mm self-collision + 6-DOF Fisher!)
    const int nc = static_cast<int>(pre.size());
    std::vector<CandResult> results(static_cast<size_t>(nc));
    static constexpr double kRolls[6] = {0.0, -60.0, 60.0, -90.0, 90.0, 180.0};

#ifdef _OPENMP
#pragma omp parallel for schedule(dynamic)
#endif
    for (int i = 0; i < nc; ++i) {
      const auto& ci = pre[static_cast<size_t>(i)];
      const double ar = ci.az * kDeg2Rad, er = ci.el * kDeg2Rad;
      const Vec3 cam_pos = target_center + Vec3(ci.rad * std::cos(er) * std::cos(ar),
                                                ci.rad * std::cos(er) * std::sin(ar),
                                                ci.rad * std::sin(er));
      const Mat3 cam_rot0 = look_at_optical_rot(cam_pos, target_center);

      for (double roll_deg : kRolls) {
        const Mat3 cam_rot = (roll_deg == 0.0)
                                 ? cam_rot0
                                 : Mat3(cam_rot0 * Eigen::AngleAxisd(roll_deg * kDeg2Rad, Vec3::UnitZ()).toRotationMatrix());
        Mat4 T_w_cam = Mat4::Identity();
        T_w_cam.block<3, 3>(0, 0) = cam_rot;
        T_w_cam.block<3, 1>(0, 3) = cam_pos;
        const Mat4 T_w_tcp = T_w_cam * T_ct;
        const Vec3 tcp = T_w_tcp.block<3, 1>(0, 3);
        if (tcp.z() < 0.42 || tcp.z() > 1.10) continue;

        auto ik = solve_nbv_ik(tcp, T_w_tcp.block<3, 3>(0, 0), q_ref, j_min, j_max,
                               target_center, min_self_clearance_m);
        if (!ik.ok) continue;

        auto fs = evaluate_fisher_6dof(cam_pos, cam_rot, obj_pos, obj_rot, pts, nrms, H_prior,
                                       fx, fy, cx, cy, W, H_img, q_ref, ik.q, ci.prior);
        if (fs.visible_pts < 40) continue;

        auto& out = results[static_cast<size_t>(i)];
        out.ok = true;
        out.score = fs.score - (roll_deg == 0.0 ? 0.0 : 0.15);
        out.dist = ci.dist;
        out.elev = ci.elev;
        out.logdet = fs.logdet;
        out.lmin = fs.lmin;
        out.yaw_sig = fs.yaw_sigma_deg;
        out.tcp = tcp;
        out.R_tcp = T_w_tcp.block<3, 3>(0, 0);
        out.q = ik.q;
        break;
      }
    }

    for (const auto& r : results) {
      if (r.ok && r.score > best.score) best = r;
    }
  }

  if (!best.ok) return 0;
  for (int i = 0; i < 3; ++i) out_tcp_3[i] = best.tcp[i];
  Eigen::Quaterniond qxyzw(best.R_tcp);
  qxyzw.normalize();
  out_quat_xyzw_4[0] = qxyzw.x();
  out_quat_xyzw_4[1] = qxyzw.y();
  out_quat_xyzw_4[2] = qxyzw.z();
  out_quat_xyzw_4[3] = qxyzw.w();
  for (int j = 0; j < 6; ++j) out_q_6[j] = best.q[j];
  if (out_metrics_6) {
    out_metrics_6[0] = best.score;
    out_metrics_6[1] = best.dist;
    out_metrics_6[2] = best.elev;
    out_metrics_6[3] = best.logdet;
    out_metrics_6[4] = best.lmin;
    out_metrics_6[5] = best.yaw_sig;
  }
  return 1;
}

// 24-core OpenMP dynamic nearest collision-free slot_fine viewpoint solver (<20 ms).
// Eliminates fixed hardcoded observe.slot_fine pose: computes shortest-travel reachable view
// looking squarely into the slot mouth/front-side datum faces with >=20mm self-clearance.
int cs625_nbv_solve_slot(
    const double* slot_origin_16,
    const double* T_tcp_cam_16,
    const double* q_ref_6,
    const double* j_min_6,
    const double* j_max_6,
    double min_self_clearance_m,
    double* out_tcp_3,
    double* out_quat_xyzw_4,
    double* out_q_6,
    double* out_metrics_4) {  // [score, dist_m, elev_deg, travel_rad]
  if (!slot_origin_16 || !T_tcp_cam_16 || !q_ref_6 || !j_min_6 || !j_max_6 ||
      !out_tcp_3 || !out_quat_xyzw_4 || !out_q_6) {
    return 0;
  }
  Mat4 T_slot = Mat4::Identity();
  Mat4 T_tc = Mat4::Identity();
  for (int r = 0; r < 4; ++r) {
    for (int c = 0; c < 4; ++c) {
      T_slot(r, c) = slot_origin_16[4 * r + c];
      T_tc(r, c) = T_tcp_cam_16[4 * r + c];
    }
  }
  const Mat4 T_ct = T_tc.inverse();
  const Vec3 slot_pos = T_slot.block<3, 1>(0, 3);
  const Mat3 slot_rot = T_slot.block<3, 3>(0, 0);
  // Slot fixture visual center in slot_origin frame: X~-0.06, Y~-0.19, Z~-0.22
  const Vec3 slot_center = slot_pos + slot_rot * Vec3(-0.06, -0.19, -0.22);

  std::array<double, 6> q_ref{}, j_min{}, j_max{};
  for (int j = 0; j < 6; ++j) {
    q_ref[j] = q_ref_6[j];
    j_min[j] = j_min_6[j];
    j_max[j] = j_max_6[j];
  }

  // Candidate views on the robot-facing side of the slot (-X_slot hemisphere, elev 36..64 deg, near high-res d=0.56..0.68 m)
  struct SlotCand { double az_slot, el, rad; };
  std::vector<SlotCand> cands;
  for (double az = 125.0; az <= 235.0; az += 10.0) {  // Around -X_slot (180 deg)
    for (double el = 36.0; el <= 64.0; el += 7.0) {
      for (double rad : {0.56, 0.62, 0.68}) {
        cands.push_back({az, el, rad});
      }
    }
  }

  struct Res {
    bool ok = false;
    double score = -1e9, dist = 0.0, elev = 0.0, travel = 99.0;
    Vec3 tcp = Vec3::Zero();
    Mat3 R_tcp = Mat3::Identity();
    std::array<double, 6> q{};
  };
  const int nc = static_cast<int>(cands.size());
  std::vector<Res> out(static_cast<size_t>(nc));

#ifdef _OPENMP
#pragma omp parallel for schedule(dynamic)
#endif
  for (int i = 0; i < nc; ++i) {
    const auto& c = cands[static_cast<size_t>(i)];
    const double ar = c.az_slot * kDeg2Rad, er = c.el * kDeg2Rad;
    const Vec3 local_off(c.rad * std::cos(er) * std::cos(ar),
                         c.rad * std::cos(er) * std::sin(ar),
                         c.rad * std::sin(er));
    const Vec3 cam_pos = slot_center + slot_rot * local_off;
    if (cam_pos.z() < 0.50 || cam_pos.z() > 1.25) continue;
    const double br = std::hypot(cam_pos.x(), cam_pos.y());
    if (br < 0.30 || br > 1.38) continue;

    const Mat3 cam_rot = look_at_optical_rot(cam_pos, slot_center);
    Mat4 T_w_cam = Mat4::Identity();
    T_w_cam.block<3, 3>(0, 0) = cam_rot;
    T_w_cam.block<3, 1>(0, 3) = cam_pos;
    const Mat4 T_w_tcp = T_w_cam * T_ct;
    const Vec3 tcp = T_w_tcp.block<3, 1>(0, 3);
    if (tcp.z() < 0.50 || tcp.z() > 1.05) continue;

    auto ik = solve_nbv_ik(tcp, T_w_tcp.block<3, 3>(0, 0), q_ref, j_min, j_max,
                           slot_center, min_self_clearance_m);
    if (!ik.ok) continue;

    double travel = 0.0;
    for (int j = 0; j < 6; ++j) travel += std::abs(ik.q[j] - q_ref[j]);
    // Prefer slight oblique angle (~150..210 deg) so side walls + top rim + front face are all visible
    const double az_dev = std::abs(c.az_slot - 180.0);
    const double oblique_bonus = (az_dev >= 15.0 && az_dev <= 45.0) ? 0.6 : 0.2;
    const double dist_pen = 1.5 * std::abs(c.rad - 0.62);
    const double score = oblique_bonus - dist_pen - 0.55 * travel;

    out[static_cast<size_t>(i)] = {true, score, c.rad, c.el, travel, tcp, T_w_tcp.block<3, 3>(0, 0), ik.q};
  }

  Res best;
  for (const auto& r : out) {
    if (r.ok && r.score > best.score) best = r;
  }
  if (!best.ok) return 0;

  for (int i = 0; i < 3; ++i) out_tcp_3[i] = best.tcp[i];
  Eigen::Quaterniond qxyzw(best.R_tcp);
  qxyzw.normalize();
  out_quat_xyzw_4[0] = qxyzw.x();
  out_quat_xyzw_4[1] = qxyzw.y();
  out_quat_xyzw_4[2] = qxyzw.z();
  out_quat_xyzw_4[3] = qxyzw.w();
  for (int j = 0; j < 6; ++j) out_q_6[j] = best.q[j];
  if (out_metrics_4) {
    out_metrics_4[0] = best.score;
    out_metrics_4[1] = best.dist;
    out_metrics_4[2] = best.elev;
    out_metrics_4[3] = best.travel;
  }
  return 1;
}

}  // extern "C"
