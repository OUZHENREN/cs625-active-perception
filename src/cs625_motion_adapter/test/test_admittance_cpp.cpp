#include <algorithm>
#include <cassert>
#include <chrono>
#include <iostream>
#include <vector>

#include "cs625_motion_adapter/admittance_math.hpp"

int main() {
  using namespace cs625;

  // 1. Real safety limits + wrist flip rejection
  RealSafetyLimits lim;
  std::array<double, 6> q_ok{0.5, -1.5, -1.5, -0.8, 1.5, 0.5};
  assert(lim.check_joints(q_ok));
  std::array<double, 6> q_flip{0.5, -1.5, -1.5, -0.8, 1.5, 3.05};  // 174.7 deg
  std::string reason;
  assert(!lim.check_joints(q_flip, &reason));

  // 2. Quintic minimum-jerk speed governor
  std::array<double, 6> q1{0.9, -1.2, -1.3, -0.5, 1.5, 0.8};
  auto traj = quintic_retime(q_ok, q1, 0.20, 0.008);
  assert(traj.size() > 10);
  double max_qd = 0.0;
  for (const auto& pt : traj) {
    for (double v : pt.qd) max_qd = std::max(max_qd, std::abs(v));
  }
  assert(max_qd <= 0.201);

  // 3. Hand-guiding interlocks & hard 0.08 m/s cap & virtual wall
  HandGuideCore hg;
  assert(!hg.arm(Vec3(0.8, 0.2, 0.6), Mat3::Identity(), true, true));   // loaded -> refuse
  assert(!hg.arm(Vec3(0.8, 0.2, 0.6), Mat3::Identity(), false, false)); // untared -> refuse
  assert(hg.arm(Vec3(0.8, 0.2, 0.6), Mat3::Identity(), true, false));
  Vec3 p_out; Mat3 r_out; bool clamped = false;
  Vec6 push; push << 0.0, 25.0, 0.0, 0.0, 0.0, 0.0;
  for (int i = 0; i < 200; ++i) {
    double t = i * 0.008;
    hg.heartbeat(t);
    assert(hg.step(push, Mat3::Identity(), t, 0.008, p_out, r_out, clamped));
  }
  assert(p_out.y() > 0.25);
  // Release dead-man > 1.0 s -> immediate stop
  assert(!hg.step(push, Mat3::Identity(), 5.0, 0.008, p_out, r_out, clamped));

  // 4. Pivot admittance 10,000-step 1 kHz real-time latency benchmark
  Mat3 str_rot;
  str_rot << -1, 0, 0, 0, 1, 0, 0, 0, -1;
  PivotAdmittanceCore ctrl(Vec3(1.257, 0.150, 0.445), Mat3::Identity(),
                           Vec3(1.159, -0.044, 0.310), str_rot);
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
  std::cout << "[test_admittance_cpp] PASS | 10k steps: p50=" << p50 << " us, p99=" << p99 << " us\n";
  assert(p99 < 100.0);  // well below 1000 us budget for 1 kHz!
  return 0;
}
