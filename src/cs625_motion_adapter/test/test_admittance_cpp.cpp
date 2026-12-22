#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <vector>

#include "cs625_motion_adapter/admittance_math.hpp"

#define CS625_REQUIRE(cond)                                                              \
  do {                                                                                   \
    if (!(cond)) {                                                                       \
      std::cerr << "[test_admittance_cpp] FAIL at line " << __LINE__ << ": " #cond "\n"; \
      std::exit(1);                                                                      \
    }                                                                                    \
  } while (0)

int main() {
  using namespace cs625;

  // 1. Real safety limits + nearest-branch anti-flip transition checks
  RealSafetyLimits lim;
  std::array<double, 6> q_ok{0.5, -1.5, -1.5, -0.8, 1.5, 0.5};
  CS625_REQUIRE(lim.check_joints(q_ok));
  std::array<double, 6> q_flip{0.5, -1.5, -1.5, -0.8, 1.5, 3.05};  // 174.7 deg
  std::string reason;
  CS625_REQUIRE(!lim.check_joints(q_flip, &reason));

  // Reject >90 deg wrist_1 branch flip and elbow-sign flip
  std::array<double, 6> q_w1_jump{0.5, -1.5, -1.5, 1.2, 1.5, 0.5};  // |dJ4| = 114.6 deg
  CS625_REQUIRE(!lim.check_transition(q_ok, q_w1_jump, false, &reason));
  std::array<double, 6> q_elbow_jump{0.5, -1.5, 1.5, -0.8, 1.5, 0.5};
  CS625_REQUIRE(!lim.check_transition(q_ok, q_elbow_jump, false, &reason));

  // 2. Exact CS625 Eigen FK vs MuJoCo verified reference pose [25, -105, -100, -65, 90, 25] deg
  const double d2r = RealSafetyLimits::kDegToRad;
  std::array<double, 6> q_ref{25.0 * d2r, -105.0 * d2r, -100.0 * d2r, -65.0 * d2r, 90.0 * d2r, 25.0 * d2r};
  Cs625FkResult fk = cs625_fk(q_ref);
  Vec3 tcp_ref(0.87611, 0.25019, 0.46564);
  Vec3 piv_ref(0.87611, 0.26569, 0.18964);
  double fk_tcp_err_mm = (fk.T_tcp.block<3, 1>(0, 3) - tcp_ref).norm() * 1000.0;
  double fk_piv_err_mm = (fk.T_pivot.block<3, 1>(0, 3) - piv_ref).norm() * 1000.0;
  CS625_REQUIRE(fk_tcp_err_mm < 0.2);
  CS625_REQUIRE(fk_piv_err_mm < 0.2);

  // 3. Geometric 6x6 Jacobian finite-difference verification & DLS IK convergence
  Mat6 J = cs625_jacobian_tcp(fk);
  const double eps = 1e-6;
  double max_jac_err = 0.0;
  for (int i = 0; i < 6; ++i) {
    auto qp = q_ref; qp[i] += eps;
    auto qm = q_ref; qm[i] -= eps;
    Vec3 dp = (cs625_fk(qp).T_tcp.block<3, 1>(0, 3) - cs625_fk(qm).T_tcp.block<3, 1>(0, 3)) / (2.0 * eps);
    max_jac_err = std::max(max_jac_err, (dp - J.block<3, 1>(0, i)).norm());
  }
  CS625_REQUIRE(max_jac_err < 1e-5);

  Vec3 tgt_pos = fk.T_tcp.block<3, 1>(0, 3) + Vec3(0.015, -0.010, -0.012);
  Mat3 tgt_rot = fk.T_tcp.block<3, 3>(0, 0);
  auto q_dls = q_ref;
  for (int it = 0; it < 25; ++it) {
    q_dls = cs625_dls_ik_step(q_dls, tgt_pos, tgt_rot, 0.05, 0.02);
  }
  double dls_err_mm = (cs625_fk(q_dls).T_tcp.block<3, 1>(0, 3) - tgt_pos).norm() * 1000.0;
  CS625_REQUIRE(dls_err_mm < 0.2);

  // 4. Quintic minimum-jerk speed governor & ArcLengthSmoothTrajectory + StitchAndBlend
  std::array<double, 6> q1{0.9, -1.2, -1.3, -0.5, 1.5, 0.8};
  auto traj = quintic_retime(q_ok, q1, 0.20, 0.008);
  CS625_REQUIRE(traj.size() > 10);
  double max_qd = 0.0;
  for (const auto& pt : traj) {
    for (double v : pt.qd) max_qd = std::max(max_qd, std::abs(v));
  }
  CS625_REQUIRE(max_qd <= 0.201);

  // 4b. Geometry-preserving arc-length C2 smoothing over 3 mm Cartesian straight-line waypoints
  {
    std::vector<std::array<double, 6>> line_pts;
    Vec3 p_start = fk.T_tcp.block<3, 1>(0, 3);
    Mat3 R_const = fk.T_tcp.block<3, 3>(0, 0);
    Vec3 p_end = p_start + Vec3(0.0, 0.0, -0.060);  // 60 mm vertical straight line
    auto q_iter = q_ref;
    for (int k = 0; k <= 20; ++k) {
      double f = static_cast<double>(k) / 20.0;
      Vec3 pk = p_start + f * (p_end - p_start);
      for (int it = 0; it < 12; ++it) q_iter = cs625_dls_ik_step(q_iter, pk, R_const, 0.03, 0.02);
      line_pts.push_back(q_iter);
    }
    auto smooth = arc_length_smooth_retime(line_pts, 0.08, 0.02, 0.20);
    CS625_REQUIRE(smooth.size() >= 20);
    double peak_v = 0.0;
    double max_lat_err_mm = 0.0;
    for (const auto& sp : smooth) {
      for (double v : sp.qd) peak_v = std::max(peak_v, std::abs(v));
      Vec3 p_sp = cs625_fk(sp.q).T_tcp.block<3, 1>(0, 3);
      double lat = std::hypot(p_sp.x() - p_start.x(), p_sp.y() - p_start.y()) * 1000.0;
      max_lat_err_mm = std::max(max_lat_err_mm, lat);
    }
    CS625_REQUIRE(peak_v <= 0.081);
    CS625_REQUIRE(max_lat_err_mm < 0.20);  // Strict Cartesian straight-line fidelity!
    for (int j = 0; j < 6; ++j) {
      CS625_REQUIRE(std::abs(smooth.front().qd[j]) < 1e-9);
      CS625_REQUIRE(std::abs(smooth.back().qd[j]) < 1e-9);
    }
  }

  // 4c. Multi-segment free-space chain stitching with bounded corner blend
  {
    std::vector<std::array<double, 6>> seg1{
        {0.0, -1.5, -1.5, -0.8, 1.5, 0.0},
        {0.2, -1.5, -1.5, -0.8, 1.5, 0.0},
        {0.4, -1.5, -1.5, -0.8, 1.5, 0.0}};
    std::vector<std::array<double, 6>> seg2{
        {0.4, -1.5, -1.5, -0.8, 1.5, 0.0},
        {0.4, -1.3, -1.5, -0.8, 1.5, 0.0},
        {0.4, -1.1, -1.5, -0.8, 1.5, 0.0}};
    auto blended = stitch_and_blend_chains({seg1, seg2}, 0.06, 8);
    CS625_REQUIRE(blended.size() > 6);
    // Start & end boundaries remain exact
    CS625_REQUIRE(std::abs(blended.front()[0] - 0.0) < 1e-9);
    CS625_REQUIRE(std::abs(blended.back()[1] - (-1.1)) < 1e-9);
    // Corner (0.4, -1.5) is smoothly rounded without exceeding blend radius 0.06 rad
    double min_corner_dist = 999.0;
    for (const auto& bp : blended) {
      min_corner_dist = std::min(min_corner_dist, std::hypot(bp[0] - 0.4, bp[1] - (-1.5)));
    }
    CS625_REQUIRE(min_corner_dist > 0.005 && min_corner_dist <= 0.061);
  }

  // 4d. Calibrated KWR75D three-tier FT & Elite wrist current guards
  {
    Vec6 base_w; base_w << 20.0, 24.0, 155.0, 0.5, 10.2, 0.2;
    Vec6 healthy_w; healthy_w << 35.0, 24.0, 150.0, 0.6, 13.4, 0.3;  // Healthy perturbed peak 13.4 Nm
    Vec6 hard_m_w; hard_m_w << 95.0, 25.0, 140.0, 1.0, 22.8, 0.5;   // Hard |M_raw| > 22.0 Nm
    Vec6 delta_m_w; delta_m_w << 40.0, 25.0, 140.0, 0.5, 20.8, 0.2; // |dM| = 10.6 > 10.0 Nm
    CS625_REQUIRE(lim.check_ft_hard_guard(healthy_w, &base_w, true, &reason));
    CS625_REQUIRE(!lim.check_ft_hard_guard(hard_m_w, &base_w, false, &reason));
    CS625_REQUIRE(!lim.check_ft_hard_guard(delta_m_w, &base_w, true, &reason));
    std::array<double, 6> eff_ok{2.0, 8.0, 5.0, 4.5, 2.0, 1.0};
    std::array<double, 6> eff_j4{2.0, 8.0, 5.0, 11.2, 2.0, 1.0};
    CS625_REQUIRE(lim.check_wrist_effort(eff_ok, true, &reason));
    CS625_REQUIRE(!lim.check_wrist_effort(eff_j4, true, &reason));
  }

  // 5. Hand-guiding interlocks & hard 0.08 m/s cap & virtual wall
  HandGuideCore hg;
  CS625_REQUIRE(!hg.arm(Vec3(0.8, 0.2, 0.6), Mat3::Identity(), true, true));
  CS625_REQUIRE(!hg.arm(Vec3(0.8, 0.2, 0.6), Mat3::Identity(), false, false));
  CS625_REQUIRE(hg.arm(Vec3(0.8, 0.2, 0.6), Mat3::Identity(), true, false));
  Vec3 p_out; Mat3 r_out; bool clamped = false;
  Vec6 push; push << 0.0, 25.0, 0.0, 0.0, 0.0, 0.0;
  for (int i = 0; i < 200; ++i) {
    double t = i * 0.008;
    hg.heartbeat(t);
    CS625_REQUIRE(hg.step(push, Mat3::Identity(), t, 0.008, p_out, r_out, clamped));
  }
  CS625_REQUIRE(p_out.y() > 0.25);
  CS625_REQUIRE(!hg.step(push, Mat3::Identity(), 5.0, 0.008, p_out, r_out, clamped));
  (void)clamped;

  // 6. Pivot admittance: true -10 deg inclined baseline + locked-pivot pure +10 deg straighten + 1 kHz benchmark
  Mat3 str_rot;
  str_rot << -1, 0, 0, 0, 1, 0, 0, 0, -1;
  PivotAdmittanceCore ctrl(Vec3(1.257, 0.150, 0.445), Mat3::Identity(),
                           Vec3(1.159, -0.044, 0.310), str_rot);
  CS625_REQUIRE(std::abs(ctrl.nominal_tilt_deg(0.0) - (-10.0)) < 1e-9);
  CS625_REQUIRE(std::abs(ctrl.nominal_tilt_deg(0.4446) - (-10.0)) < 1e-9);
  CS625_REQUIRE(ctrl.max_rotational_play_deg(0.0) > ctrl.max_rotational_play_deg(0.4446));
  CS625_REQUIRE(std::abs(ctrl.max_rotational_play_deg(0.4446) - 1.5) < 1e-6);

  // 6b. Anti-early-straighten interlock & 6-DOF Rx/Rz slot-frame sign consistency
  {
    PivotAdmittanceCore guard_ctrl(Vec3(1.257, 0.150, 0.445), Mat3::Identity(),
                                   Vec3(1.159, -0.044, 0.310), str_rot);
    Vec6 torque_up; torque_up << 0.0, 0.0, 0.0, 0.0, 12.0, 0.0;
    PivotAdmittanceOutput gout;
    for (int i = 0; i < 60; ++i) {
      gout = guard_ctrl.step(torque_up, Mat3::Identity(), 0.02, 1.0);
    }
    // Before depth >= 0.432 m, tilt must remain <= -6.5 deg so middle lugs clear slot upper rollers
    CS625_REQUIRE(gout.depth_m < 0.432);
    CS625_REQUIRE(gout.tilt_deg <= -6.49);

    // Positive Mx and Mz must rotate target_tcp_rot positively around slot +X and +Z (no TCP diag(-1,+1,-1) sign flip!)
    PivotAdmittanceCore rx_ctrl(Vec3(1.257, 0.150, 0.445), Mat3::Identity(),
                                Vec3(1.159, -0.044, 0.310), str_rot);
    auto o0 = rx_ctrl.step(Vec6::Zero(), Mat3::Identity(), 0.02, 1.0);
    Vec6 mx_pos; mx_pos << 0.0, 0.0, 0.0, 8.0, 0.0, 0.0;
    PivotAdmittanceOutput ox;
    for (int i = 0; i < 40; ++i) ox = rx_ctrl.step(mx_pos, Mat3::Identity(), 0.02, 1.0);
    Mat3 dR_x = ox.target_tcp_rot * o0.target_tcp_rot.transpose();
    Eigen::AngleAxisd aa_x(dR_x);
    Vec3 rv_x = aa_x.axis() * aa_x.angle();
    CS625_REQUIRE(rv_x.x() > 0.002);

    PivotAdmittanceCore rz_ctrl(Vec3(1.257, 0.150, 0.445), Mat3::Identity(),
                                Vec3(1.159, -0.044, 0.310), str_rot);
    auto z0 = rz_ctrl.step(Vec6::Zero(), Mat3::Identity(), 0.02, 1.0);
    Vec6 mz_pos; mz_pos << 0.0, 0.0, 0.0, 0.0, 0.0, 8.0;
    PivotAdmittanceOutput oz;
    for (int i = 0; i < 40; ++i) oz = rz_ctrl.step(mz_pos, Mat3::Identity(), 0.02, 1.0);
    Mat3 dR_z = oz.target_tcp_rot * z0.target_tcp_rot.transpose();
    Eigen::AngleAxisd aa_z(dR_z);
    Vec3 rv_z = aa_z.axis() * aa_z.angle();
    CS625_REQUIRE(rv_z.z() > 0.002);
  }

  // 6c. Monotone C2 PCHIP spline + contact-aware 3-tier feed + 4-axis damping step_multi
  {
    PivotAdmittanceConfig scfg;
    scfg.entry_tilt_deg = -9.5;
    scfg.air_feed_m_s = 0.012;
    scfg.slot_cruise_feed_m_s = 0.008;
    scfg.nominal_feed_m_s = 0.0028;
    scfg.nominal_spline_knots = {
        {0.0, 0.0, 0.0, -9.5},
        {225.0, -4.3, 0.1, -9.85},
        {444.6, 0.0, 0.0, -9.5},
    };
    PivotAdmittanceCore sctrl(Vec3(1.257, 0.150, 0.445), Mat3::Identity(),
                              Vec3(1.159, -0.044, 0.310), str_rot, scfg);
    double dx0 = 9.0, dy0 = 9.0, t0 = 0.0;
    sctrl.eval_nominal_spline(0.0, dx0, dy0, t0);
    CS625_REQUIRE(std::abs(dx0) < 1e-9 && std::abs(t0 - (-9.5)) < 1e-6);
    double dxm = 0.0, dym = 0.0, tm = 0.0;
    sctrl.eval_nominal_spline(0.225, dxm, dym, tm);
    CS625_REQUIRE(std::abs(dxm - (-0.0043)) < 1e-5 && std::abs(tm - (-9.85)) < 1e-4);
    auto out_free = sctrl.step_multi6(Vec6::Zero(), Mat3::Identity(), 0.02, 1.0, 1.0, 1.0, 0.7, 1.4, 1.0);
    CS625_REQUIRE(out_free.depth_m > 0.0002);  // Free-air 12 mm/s feed advances smoothly

    // 6d. RIM_SEARCH top-rim impact triggers lift + -sign(Mx) lateral Y shift while freezing e_rx
    PivotAdmittanceCore rim_ctrl(Vec3(1.257, 0.150, 0.445), Mat3::Identity(),
                                 Vec3(1.159, -0.044, 0.310), str_rot);
    for (int i = 0; i < 40; ++i) rim_ctrl.step(Vec6::Zero(), Mat3::Identity(), 0.02, 1.0);
    Vec6 rim_hit; rim_hit << 0.0, 0.0, 15.0, 4.0, 0.0, 0.0;  // +Fz=15N, +Mx=4Nm => shift -Y!
    auto r1 = rim_ctrl.step(rim_hit, Mat3::Identity(), 0.02, 1.0);
    auto r2 = rim_ctrl.step(rim_hit, Mat3::Identity(), 0.02, 1.0);
    CS625_REQUIRE(r2.state == ContactState::RIM_SEARCH);
    double d_at_hit = r2.depth_m;
    PivotAdmittanceOutput r_done = r2;
    for (int i = 0; i < 45; ++i) {
      r_done = rim_ctrl.step(Vec6::Zero(), Mat3::Identity(), 0.02, 1.0);
      if (r_done.state == ContactState::ENTRY_GUIDE) break;
    }
    CS625_REQUIRE(r_done.state == ContactState::ENTRY_GUIDE);
    CS625_REQUIRE(r_done.depth_m < d_at_hit - 0.003);  // Lifted ~4 mm
    CS625_REQUIRE(r_done.corr_xyz_m.y() < -0.0015);    // Shifted -2 mm in Y away from +Y rim
    (void)r1;
  }

  Vec6 ext; ext << 3.0, -2.5, 4.0, 0.1, 0.6, 0.0;
  std::vector<double> us;
  us.reserve(10000);
  for (int i = 0; i < 10000; ++i) {
    auto t0 = std::chrono::steady_clock::now();
    auto out = ctrl.step(ext, Mat3::Identity(), 0.001, 1.0);
    auto t1 = std::chrono::steady_clock::now();
    us.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
    (void)out;
  }
  std::sort(us.begin(), us.end());
  double p50 = us[5000], p99 = us[9900];
  std::cout << "[test_admittance_cpp] PASS | FK_err=" << fk_tcp_err_mm << " mm"
            << " Jac_err=" << max_jac_err << " DLS_err=" << dls_err_mm << " mm"
            << " | 10k steps: p50=" << p50 << " us, p99=" << p99 << " us\n";
  CS625_REQUIRE(p99 < 100.0);
  return 0;
}
