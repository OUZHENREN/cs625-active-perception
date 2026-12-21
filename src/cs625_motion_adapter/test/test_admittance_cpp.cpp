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

  // 4. Quintic minimum-jerk speed governor
  std::array<double, 6> q1{0.9, -1.2, -1.3, -0.5, 1.5, 0.8};
  auto traj = quintic_retime(q_ok, q1, 0.20, 0.008);
  CS625_REQUIRE(traj.size() > 10);
  double max_qd = 0.0;
  for (const auto& pt : traj) {
    for (double v : pt.qd) max_qd = std::max(max_qd, std::abs(v));
  }
  CS625_REQUIRE(max_qd <= 0.201);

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
