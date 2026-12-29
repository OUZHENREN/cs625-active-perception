#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

#include "cs625_motion_adapter/admittance_math.hpp"

#define CS625_REQUIRE(cond)                                                              \
  do {                                                                                   \
    if (!(cond)) {                                                                       \
      std::cerr << "[test_admittance_cpp] FAIL at line " << __LINE__ << ": " #cond "\n"; \
      std::exit(1);                                                                      \
    }                                                                                    \
  } while (0)

int main(int argc, char** argv) {
  using namespace cs625;

  // Optional zero-mock JSON parity CLI: --eval-json <path> prints 3 deterministic rollout steps of 7 outputs
  if (argc >= 3 && std::string(argv[1]) == "--eval-json") {
    PassiveMlpPolicy pol;
    std::string perr;
    if (!pol.load_json_file(argv[2], &perr)) {
      std::cerr << "[test_admittance_cpp] load_json_file failed: " << perr << "\n";
      return 2;
    }
    std::cout << std::fixed << std::setprecision(10);
    for (int step = 0; step < 3; ++step) {
      std::array<double, 22> obs{};
      for (size_t i = 0; i < 22; ++i) {
        obs[i] = std::sin(0.37 * static_cast<double>(i + 1) + 0.91 * static_cast<double>(step + 1)) * 0.85;
      }
      auto out = pol.step(obs, 0.02);
      for (size_t k = 0; k < 7; ++k) {
        if (k > 0) std::cout << ",";
        std::cout << out[k];
      }
      std::cout << "\n";
    }
    return 0;
  }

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

    // 4c-2. Per-junction blend radii: junction 0 = 0.0 (exact Cartesian corner) + junction 1 = 0.12 (high free-space blend)
    std::vector<std::array<double, 6>> seg3{
        {0.4, -1.1, -1.5, -0.8, 1.5, 0.0},
        {0.4, -1.1, -1.3, -0.8, 1.5, 0.0},
        {0.4, -1.1, -1.1, -0.8, 1.5, 0.0}};
    auto per_j = stitch_and_blend_chains_per_junction({seg1, seg2, seg3}, {0.0, 0.12}, 8);
    double d_j0 = 999.0, d_j1 = 999.0;
    for (const auto& bp : per_j) {
      d_j0 = std::min(d_j0, std::hypot(bp[0] - 0.4, bp[1] - (-1.5)));
      d_j1 = std::min(d_j1, std::hypot(bp[1] - (-1.1), bp[2] - (-1.5)));
    }
    CS625_REQUIRE(d_j0 < 1e-6);                   // Exact zero-blend corner near workpiece/table!
    CS625_REQUIRE(d_j1 > 0.005 && d_j1 <= 0.121); // Smooth high-altitude corner blend!

    // 4c-3. C2 S-curve acceleration & velocity bounds + faster cruise plateau than pure quintic
    auto sc = arc_length_smooth_retime(per_j, 0.20, 0.02, 0.20, 0.35);
    CS625_REQUIRE(sc.size() >= 10);
    double max_v_sc = 0.0, max_a_sc = 0.0;
    for (const auto& sp : sc) {
      for (int j = 0; j < 6; ++j) {
        max_v_sc = std::max(max_v_sc, std::abs(sp.qd[j]));
        max_a_sc = std::max(max_a_sc, std::abs(sp.qdd[j]));
      }
    }
    CS625_REQUIRE(max_v_sc <= 0.201);
    CS625_REQUIRE(max_a_sc <= 0.355);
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
    std::array<double, 6> eff_empty_far_ok{1.0, 15.5, 8.0, 1.5, 0.5, 0.5};    // sum=27.0 <= 30.0 empty cap
    std::array<double, 6> eff_empty_over{2.0, 16.5, 9.0, 2.0, 1.0, 0.5};      // sum=31.0 > 30.0 empty cap
    CS625_REQUIRE(lim.check_wrist_effort(eff_ok, true, &reason));
    CS625_REQUIRE(!lim.check_wrist_effort(eff_j4, true, &reason));
    CS625_REQUIRE(lim.check_wrist_effort(eff_empty_far_ok, false, &reason));
    CS625_REQUIRE(!lim.check_wrist_effort(eff_empty_over, false, &reason));
  }

  // 4e. Layered safety limits + <3 us Eigen FK tool0/camera/motor-guard self-collision & table sweep
  {
    std::array<double, 6> q_grasp{43.69 * d2r, -124.52 * d2r, -99.07 * d2r, -46.30 * d2r, 90.07 * d2r, 55.70 * d2r};
    std::array<double, 6> q_base{6.80 * d2r, -87.90 * d2r, -91.90 * d2r, -50.50 * d2r, 94.40 * d2r, 91.20 * d2r};
    std::array<double, 6> q_obs{43.10 * d2r, -57.40 * d2r, -146.30 * d2r, 14.30 * d2r, 92.80 * d2r, 89.80 * d2r};
    std::array<double, 6> q_fold_today{30.0 * d2r, -85.0 * d2r, -100.0 * d2r, -45.0 * d2r, 141.36 * d2r, 90.0 * d2r};
    std::array<double, 6> q_fold_160{30.0 * d2r, -85.0 * d2r, -100.0 * d2r, -45.0 * d2r, 160.0 * d2r, 45.0 * d2r};
    std::array<double, 6> q_unloaded_safe{30.0 * d2r, -85.0 * d2r, -100.0 * d2r, -45.0 * d2r, 135.0 * d2r, -45.0 * d2r};

    // Loaded profile blocks J5=135, unloaded_observe allows J5=135 when self-clearance >= 20 mm
    CS625_REQUIRE(!lim.check_joints(q_unloaded_safe, &reason, SafetyProfile::LOADED));
    CS625_REQUIRE(lim.check_joints(q_unloaded_safe, &reason, SafetyProfile::UNLOADED_OBSERVE));

    std::string pair;
    CS625_REQUIRE(cs625_tool_self_clearance_m(q_grasp, &pair) > 0.050);
    CS625_REQUIRE(cs625_tool_self_clearance_m(q_base, &pair) > 0.050);
    CS625_REQUIRE(cs625_tool_self_clearance_m(q_obs, &pair) > 0.050);
    // Today's near-collision fold (J5=141.36, J6=90) and extreme J5=160 MUST be rejected (< 20 mm)!
    CS625_REQUIRE(cs625_tool_self_clearance_m(q_fold_today, &pair) < 0.020);
    CS625_REQUIRE(cs625_tool_self_clearance_m(q_fold_160, &pair) < 0.020);
    CS625_REQUIRE(!cs625_check_tool_envelope(q_fold_today, 0.020, {}, 0.005, &reason));

    // Static workpiece AABB placed right under motor guard at q_grasp MUST fail envelope sweep check
    const auto fk_g = cs625_fk(q_grasp);
    const Vec3 p_mg = fk_g.T_ft.block<3, 1>(0, 3) + fk_g.T_ft.block<3, 3>(0, 0) * Vec3(-0.015, 0.0, 0.1845);
    AabbObstacle fake_wp{"static_workpiece", p_mg - Vec3(0.05, 0.05, 0.05), p_mg + Vec3(0.05, 0.05, 0.05)};
    CS625_REQUIRE(!cs625_check_tool_envelope(q_grasp, 0.020, {fake_wp}, 0.005, &reason));

    // 4f. Single-shot multi-speed continuous retimer (0.28 -> 0.10 -> 0.045 rad/s, ZERO pauses!)
    std::vector<std::array<double, 6>> s1{{0.0, -1.5, -1.5, -0.8, 1.5, 0.0}, {0.4, -1.5, -1.5, -0.8, 1.5, 0.0}};
    std::vector<std::array<double, 6>> s2{{0.4, -1.5, -1.5, -0.8, 1.5, 0.0}, {0.4, -1.3, -1.5, -0.8, 1.5, 0.0}};
    std::vector<std::array<double, 6>> s3{{0.4, -1.3, -1.5, -0.8, 1.5, 0.0}, {0.4, -1.2, -1.5, -0.8, 1.5, 0.0}};
    auto ms = arc_length_multi_speed_retime({s1, s2, s3}, {0.28, 0.10, 0.045}, {0.06, 0.0}, 0.02, 0.45);
    CS625_REQUIRE(ms.size() > 20);
    double peak_all = 0.0, peak_tail = 0.0;
    for (size_t i = 0; i < ms.size(); ++i) {
      if (i > 0) CS625_REQUIRE(ms[i].time_s > ms[i - 1].time_s);
      double v = 0.0;
      for (double qd : ms[i].qd) v = std::max(v, std::abs(qd));
      peak_all = std::max(peak_all, v);
      if (i > (ms.size() * 85) / 100) peak_tail = std::max(peak_tail, v);
    }
    CS625_REQUIRE(peak_all <= 0.285 && peak_all > 0.15);
    CS625_REQUIRE(peak_tail <= 0.052);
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

  // 6. Pivot admittance: true -9.5 deg inclined baseline (2026-12-28) + locked-pivot straighten + 1 kHz benchmark
  Mat3 str_rot;
  str_rot << -1, 0, 0, 0, 1, 0, 0, 0, -1;
  PivotAdmittanceCore ctrl(Vec3(1.257, 0.150, 0.445), Mat3::Identity(),
                           Vec3(1.159, -0.044, 0.310), str_rot);
  CS625_REQUIRE(std::abs(ctrl.nominal_tilt_deg(0.0) - (-9.5)) < 1e-9);
  CS625_REQUIRE(std::abs(ctrl.nominal_tilt_deg(0.4446) - (-9.5)) < 1e-9);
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
    // Before depth >= 0.438 m, tilt must remain <= -6.0 deg so middle lugs clear slot upper rollers
    CS625_REQUIRE(gout.depth_m < 0.438);
    CS625_REQUIRE(gout.tilt_deg <= -5.99);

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

    // 6e. PassiveMlpPolicy v6 (423 params, decoupled alpha_x/alpha_y + 406 lift) & feed_throttle check
    PassiveMlpPolicy pol;
    std::array<double, 22> obs{};
    obs[0] = 0.25; obs[1] = -0.15; obs[2] = 0.35; obs[6] = 0.5;
    auto id_out = pol.step(obs, 0.02);
    for (int i = 0; i < 7; ++i) {
      CS625_REQUIRE(std::abs(id_out[static_cast<size_t>(i)] - 1.0) < 1e-12);
    }
    // Verify legacy 406-param v4/v5.1 weights lift cleanly into 423-param v6 with alpha_x == alpha_y
    std::vector<double> w_old(PassiveMlpPolicy::kLegacyV4ParamDim, 0.25);
    CS625_REQUIRE(pol.set_weights(w_old));
    auto lift_out = pol.step(obs, 0.02);
    CS625_REQUIRE(std::abs(lift_out[0] - lift_out[1]) < 1e-12);

    std::vector<double> w(PassiveMlpPolicy::kParamDim, 0.35);
    CS625_REQUIRE(pol.set_weights(w));
    auto prev = pol.step(obs, 0.008);
    obs[2] = 1.5;
    auto next = pol.step(obs, 0.008);
    for (int i = 0; i < 6; ++i) {
      const double lo_i = (i == 4) ? PassiveMlpPolicy::kAlphaRxMin : PassiveMlpPolicy::kAlphaMin;
      CS625_REQUIRE(next[static_cast<size_t>(i)] >= lo_i - 1e-9);
      CS625_REQUIRE(next[static_cast<size_t>(i)] <= PassiveMlpPolicy::kAlphaMax + 1e-9);
      const double rate = std::abs(next[static_cast<size_t>(i)] - prev[static_cast<size_t>(i)]) / 0.008;
      CS625_REQUIRE(rate <= PassiveMlpPolicy::kMaxRatePerS + 1e-6);
    }
    CS625_REQUIRE(next[6] >= PassiveMlpPolicy::kBetaMin - 1e-9 && next[6] <= PassiveMlpPolicy::kBetaMax + 1e-9);

    // 6f. Mechanism 1 & 2: In-slot Y micro-centering + unfrozen STRAIGHTEN Y (optional ablation switches)
    {
      PivotAdmittanceConfig ycfg;
      ycfg.nominal_feed_m_s = 0.030;
      ycfg.air_feed_m_s = 0.030;
      ycfg.slot_cruise_feed_m_s = 0.030;
      ycfg.B_xyz = Vec3(820.0, 1250.0, 726.9);
      ycfg.in_slot_y_center_enabled = true;
      ycfg.straighten_y_center_enabled = true;
      PivotAdmittanceCore yctrl(Vec3(1.257, 0.150, 0.445), Mat3::Identity(),
                                Vec3(1.159, -0.044, 0.310), str_rot, ycfg);
      // Advance into mid-slot (~200 mm)
      for (int i = 0; i < 340; ++i) yctrl.step(Vec6::Zero(), Mat3::Identity(), 0.02, 1.0);
      CS625_REQUIRE(yctrl.depth_m() >= 0.16);
      // Apply unilateral +Fy=5N + Fz=11N binding -> must shift Y positively (~+0.5 mm) within +-2 mm budget
      Vec6 bind_w; bind_w << 0.0, 5.0, 11.0, 0.0, 2.5, 0.0;
      PivotAdmittanceOutput yo;
      for (int i = 0; i < 15; ++i) yo = yctrl.step(bind_w, Mat3::Identity(), 0.02, 1.0);
      CS625_REQUIRE(yo.corr_xyz_m.y() > 0.0003 && yo.corr_xyz_m.y() <= 0.0035);

      // Advance to bottom & enter STRAIGHTEN, then inject 203431-like +Fy=5N + My=-2.8 Nm pinch:
      // STRAIGHTEN must NOT freeze Y and must NOT falsely trigger back_wall_flush when Fx=0!
      for (int i = 0; i < 900; ++i) {
        auto o = yctrl.step(Vec6::Zero(), Mat3::Identity(), 0.02, 1.0);
        if (o.depth_m >= 0.440) break;
      }
      Vec6 floor_w; floor_w << 0.0, 0.0, 18.0, 0.0, 0.0, 0.0;
      PivotAdmittanceOutput so;
      for (int i = 0; i < 25; ++i) {
        so = yctrl.step(floor_w, Mat3::Identity(), 0.02, 1.0);
        if (so.state == ContactState::STRAIGHTEN) break;
      }
      CS625_REQUIRE(so.state == ContactState::STRAIGHTEN);
      const double y_at_str = so.corr_xyz_m.y();
      Vec6 pinch_w; pinch_w << 0.0, 5.0, 10.0, 0.0, -3.2, 0.0;
      for (int i = 0; i < 12; ++i) so = yctrl.step(pinch_w, Mat3::Identity(), 0.02, 1.0);
      CS625_REQUIRE(so.state == ContactState::STRAIGHTEN);
      CS625_REQUIRE(so.corr_xyz_m.y() > y_at_str + 0.00025);
    }

    // 6g. 2026-12-28 audit fixes: (1) STRAIGHTEN Z relief 38N -> 35N has ZERO downward step-clamp jump;
    //     (2) v_rx roll leveling is active at 150 mm (>= rim_search_max_depth_m=110 mm) even when Fz > 6.5 N.
    {
      PivotAdmittanceConfig zcfg;
      zcfg.nominal_feed_m_s = 0.030;
      zcfg.air_feed_m_s = 0.030;
      zcfg.slot_cruise_feed_m_s = 0.030;
      PivotAdmittanceCore zctrl(Vec3(1.257, 0.150, 0.445), Mat3::Identity(),
                                Vec3(1.159, -0.044, 0.310), str_rot, zcfg);
      for (int i = 0; i < 280; ++i) {
        auto o = zctrl.step(Vec6::Zero(), Mat3::Identity(), 0.02, 1.0);
        if (o.depth_m >= 0.150) break;
      }
      CS625_REQUIRE(zctrl.depth_m() >= 0.150 && zctrl.depth_m() < 0.250);
      // Apply Mx=+4.0 Nm with Fz=+10 N at 150 mm -> roll must NOT be frozen!
      Vec6 roll_w; roll_w << 0.0, 0.0, 10.0, 4.0, 0.0, 0.0;
      auto r_before = zctrl.step(Vec6::Zero(), Mat3::Identity(), 0.02, 1.0);
      auto r_after = r_before;
      for (int i = 0; i < 25; ++i) r_after = zctrl.step(roll_w, Mat3::Identity(), 0.02, 1.0);
      Eigen::AngleAxisd aa_r(r_after.target_tcp_rot * r_before.target_tcp_rot.transpose());
      CS625_REQUIRE(std::abs(aa_r.angle()) > 0.0005);

      // Drive to bottom & enter STRAIGHTEN, lift above 0.20 mm via Fz=38 N, then drop to Fz=35 N: zero step jump!
      for (int i = 0; i < 1000; ++i) {
        auto o = zctrl.step(Vec6::Zero(), Mat3::Identity(), 0.02, 1.0);
        if (o.depth_m >= 0.442) break;
      }
      Vec6 floor_w; floor_w << 0.0, 0.0, 18.0, 0.0, 0.0, 0.0;
      PivotAdmittanceOutput so;
      for (int i = 0; i < 30; ++i) {
        so = zctrl.step(floor_w, Mat3::Identity(), 0.02, 1.0);
        if (so.state == ContactState::STRAIGHTEN) break;
      }
      CS625_REQUIRE(so.state == ContactState::STRAIGHTEN);
      Vec6 crush_hi; crush_hi << 0.0, 0.0, 38.0, 0.0, 0.0, 0.0;
      for (int i = 0; i < 30; ++i) so = zctrl.step(crush_hi, Mat3::Identity(), 0.02, 1.0);
      const double z_hi = so.corr_xyz_m.z();
      CS625_REQUIRE(z_hi > 0.00025);  // Lifted above 0.20 mm under severe 38 N crush
      Vec6 crush_mid; crush_mid << 0.0, 0.0, 35.0, 0.0, 0.0, 0.0;
      auto so_next = zctrl.step(crush_mid, Mat3::Identity(), 0.02, 1.0);
      CS625_REQUIRE(so_next.corr_xyz_m.z() >= z_hi - 1e-6);  // Zero downward step-clamp slam!
    }

    // 6h. 2026-12-28 175343 fix: BOTTOM_CONTACT unilateral lug-pinch overdamped Y yield + 0.40 mm Z relief + 50 N abort
    {
      PivotAdmittanceConfig bcfg;
      bcfg.nominal_feed_m_s = 0.030;
      bcfg.air_feed_m_s = 0.030;
      bcfg.slot_cruise_feed_m_s = 0.030;
      CS625_REQUIRE(std::abs(bcfg.abort_force_n - 50.0) < 1e-9);
      PivotAdmittanceCore bctrl(Vec3(1.257, 0.150, 0.445), Mat3::Identity(),
                                Vec3(1.159, -0.044, 0.310), str_rot, bcfg);
      for (int i = 0; i < 1000; ++i) {
        auto o = bctrl.step(Vec6::Zero(), Mat3::Identity(), 0.02, 1.0);
        if (o.depth_m >= 0.442) break;
      }
      // Enter BOTTOM_CONTACT with pure roll unleveling (small Fy=1.0 N < 3.5 N, Mx=2.5 Nm > 2.0 Nm keeps it in BOTTOM_CONTACT)
      // -> c_y must stay strictly locked!
      Vec6 flat_w; flat_w << 0.0, 1.0, 20.0, 2.5, 0.0, 0.0;
      PivotAdmittanceOutput bo;
      for (int i = 0; i < 25; ++i) {
        bo = bctrl.step(flat_w, Mat3::Identity(), 0.02, 1.0);
        if (bo.state == ContactState::BOTTOM_CONTACT) break;
      }
      CS625_REQUIRE(bo.state == ContactState::BOTTOM_CONTACT);
      const double y_flat0 = bo.corr_xyz_m.y();
      for (int i = 0; i < 5; ++i) bo = bctrl.step(flat_w, Mat3::Identity(), 0.02, 1.0);
      CS625_REQUIRE(std::abs(bo.corr_xyz_m.y() - y_flat0) < 1e-9);

      // Now inject unilateral left-lug pinch (Fy=+8.0 N, sensor Mx=+6.0 Nm -> pivot Mx=+3.28 Nm, Fz=44 N < 50 N):
      // must NOT abort, must yield c_y positively (<= +2.5 mm), and relieve c_z up to +0.40 mm!
      Vec6 lug_w; lug_w << 0.0, 8.0, 44.0, 6.0, 0.0, 0.0;
      for (int i = 0; i < 20; ++i) bo = bctrl.step(lug_w, Mat3::Identity(), 0.02, 1.0);
      CS625_REQUIRE(!bo.aborted);
      CS625_REQUIRE(bo.corr_xyz_m.y() > y_flat0 + 0.0001);
      CS625_REQUIRE(bo.corr_xyz_m.y() <= y_flat0 + 0.0025 + 1e-6);
      CS625_REQUIRE(bo.corr_xyz_m.z() > 0.00018 && bo.corr_xyz_m.z() <= 0.00040 + 1e-6);
    }

    PivotAdmittanceCore th_ctrl(Vec3(1.257, 0.150, 0.445), Mat3::Identity(),
                                Vec3(1.159, -0.044, 0.310), str_rot);
    auto o_paused = th_ctrl.step_multi7(Vec6::Zero(), Mat3::Identity(), 0.02, 1, 1, 1, 1, 1, 1, 1.0, 0.0);
    CS625_REQUIRE(o_paused.depth_m < 1e-9);
    auto o_half = th_ctrl.step_multi7(Vec6::Zero(), Mat3::Identity(), 0.02, 1, 1, 1, 1, 1, 1, 1.0, 0.5);
    CS625_REQUIRE(o_half.depth_m > 1e-6);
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
