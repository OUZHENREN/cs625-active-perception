#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <iostream>
#include <vector>

#include "cs625_motion_adapter/admittance_math.hpp"

int main() {
  using namespace cs625;

  // 1. Real safety limits + nearest-branch anti-flip transition checks
  RealSafetyLimits lim;
  std::array<double, 6> q_ok{0.5, -1.5, -1.5, -0.8, 1.5, 0.5};
  assert(lim.check_joints(q_ok));
  std::array<double, 6> q_flip{0.5, -1.5, -1.5, -0.8, 1.5, 3.05};  // 174.7 deg
  std::string reason;
  assert(!lim.check_joints(q_flip, &reason));

  // Reject >90 deg wrist_1 branch flip and elbow-sign flip
  std::array<double, 6> q_w1_jump{0.5, -1.5, -1.5, 1.2, 1.5, 0.5};  // |dJ4| = 114.6 deg
  assert(!lim.check_transition(q_ok, q_w1_jump, false, &reason));
  std::array<double, 6> q_elbow_jump{0.5, -1.5, 1.5, -0.8, 1.5, 0.5};
  assert(!lim.check_transition(q_ok, q_elbow_jump, false, &reason));

  // 2. Exact CS625 Eigen FK vs MuJoCo verified reference pose [25, -105, -100, -65, 90, 25] deg
  const double d2r = RealSafetyLimits::kDegToRad;
  std::array<double, 6> q_ref{25.0 * d2r, -105.0 * d2r, -100.0 * d2r, -65.0 * d2r, 90.0 * d2r, 25.0 * d2r};
  Cs625FkResult fk = cs625_fk(q_ref);
  Vec3 tcp_ref(0.87611, 0.25019, 0.46564);
  Vec3 piv_ref(0.87611, 0.26569, 0.18964);
  double fk_tcp_err_mm = (fk.T_tcp.block<3, 1>(0, 3) - tcp_ref).norm() * 1000.0;
  double fk_piv_err_mm = (fk.T_pivot.block<3, 1>(0, 3) - piv_ref).norm() * 1000.0;
  assert(fk_tcp_err_mm < 0.2);
  assert(fk_piv_err_mm < 0.2);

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
  assert(max_jac_err < 1e-5);

  Vec3 tgt_pos = fk.T_tcp.block<3, 1>(0, 3) + Vec3(0.015, -0.010, -0.012);
  Mat3 tgt_rot = fk.T_tcp.block<3, 3>(0, 0);
  auto q_dls = q_ref;
  for (int it = 0; it < 25; ++it) {
    q_dls = cs625_dls_ik_step(q_dls, tgt_pos, tgt_rot, 0.05, 0.02);
  }
  double dls_err_mm = (cs625_fk(q_dls).T_tcp.block<3, 1>(0, 3) - tgt_pos).norm() * 1000.0;
  assert(dls_err_mm < 0.2);

  // 4. Quintic minimum-jerk speed governor
  std::array<double, 6> q1{0.9, -1.2, -1.3, -0.5, 1.5, 0.8};
  auto traj = quintic_retime(q_ok, q1, 0.20, 0.008);
  assert(traj.size() > 10);
  double max_qd = 0.0;
  for (const auto& pt : traj) {
    for (double v : pt.qd) max_qd = std::max(max_qd, std::abs(v));
  }
  assert(max_qd <= 0.201);

  // 5. Hand-guiding interlocks & hard 0.08 m/s cap & virtual wall
  HandGuideCore hg;
  assert(!hg.arm(Vec3(0.8, 0.2, 0.6), Mat3::Identity(), true, true));
  assert(!hg.arm(Vec3(0.8, 0.2, 0.6), Mat3::Identity(), false, false));
  assert(hg.arm(Vec3(0.8, 0.2, 0.6), Mat3::Identity(), true, false));
  Vec3 p_out; Mat3 r_out; bool clamped = false;
  Vec6 push; push << 0.0, 25.0, 0.0, 0.0, 0.0, 0.0;
  for (int i = 0; i < 200; ++i) {
    double t = i * 0.008;
    hg.heartbeat(t);
    assert(hg.step(push, Mat3::Identity(), t, 0.008, p_out, r_out, clamped));
  }
  assert(p_out.y() > 0.25);
  assert(!hg.step(push, Mat3::Identity(), 5.0, 0.008, p_out, r_out, clamped));

  // 6. Pivot admittance: true -10 deg inclined baseline + locked-pivot pure +10 deg straighten + 1 kHz benchmark
  Mat3 str_rot;
  str_rot << -1, 0, 0, 0, 1, 0, 0, 0, -1;
  PivotAdmittanceCore ctrl(Vec3(1.257, 0.150, 0.445), Mat3::Identity(),
                           Vec3(1.159, -0.044, 0.310), str_rot);
  assert(std::abs(ctrl.nominal_tilt_deg(0.0) - (-10.0)) < 1e-9);
  assert(std::abs(ctrl.nominal_tilt_deg(0.4446) - (-10.0)) < 1e-9);
  assert(ctrl.max_rotational_play_deg(0.0) > ctrl.max_rotational_play_deg(0.4446));
  assert(std::abs(ctrl.max_rotational_play_deg(0.4446) - 1.5) < 1e-6);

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
  assert(p99 < 100.0);
  return 0;
}
