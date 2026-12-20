#include <cassert>
#include <chrono>
#include <cmath>
#include <cstring>
#include <iostream>
#include <vector>

#include "cs625_sensor_adapter/kwr75_protocol.hpp"

int main() {
  using namespace cs625;
  Kwr75FrameParser parser(true);  // kgf -> N

  // Build valid 28-byte frame preceded by 3 junk bytes
  std::vector<uint8_t> stream = {0x00, 0xFF, 0x12, 0x48, 0xAA};
  float vals[6] = {1.0f, -2.0f, 10.0f, 0.5f, -0.25f, 0.0f};
  for (int i = 0; i < 6; ++i) {
    uint8_t b[4];
    std::memcpy(b, &vals[i], 4);
    stream.insert(stream.end(), b, b + 4);
  }
  stream.push_back(0x0D);
  stream.push_back(0x0A);

  auto frames = parser.feed(stream.data(), stream.size());
  assert(frames.size() == 1 && frames[0].valid);
  assert(std::abs(frames[0].wrench[0] - 9.80665) < 1e-4);
  assert(std::abs(frames[0].wrench[2] - 98.0665) < 1e-3);

  // Gravity filter tare & zero-drift check
  Kwr75GravityFilter gf;
  gf.configure(5.897, Eigen::Vector3d(0.0035, 0.0017, 0.0685), 0.25);
  auto g0 = gf.predict_gravity(Eigen::Matrix3d::Identity());
  gf.tare(g0, Eigen::Matrix3d::Identity());
  auto out = gf.filter(g0, Eigen::Matrix3d::Identity());
  assert(out.norm() < 1e-9);

  // 100k-frame parse throughput benchmark
  std::vector<uint8_t> single(stream.begin() + 3, stream.end());
  auto t0 = std::chrono::steady_clock::now();
  size_t parsed = 0;
  for (int i = 0; i < 100000; ++i) {
    parsed += parser.feed(single.data(), single.size()).size();
  }
  double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  assert(parsed == 100000);
  std::cout << "[test_kwr75_protocol_cpp] PASS | 100k frames parsed in " << ms << " ms\n";
  return 0;
}
