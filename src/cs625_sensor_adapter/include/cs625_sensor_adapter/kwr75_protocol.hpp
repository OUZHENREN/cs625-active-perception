#pragma once

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace cs625 {

constexpr double kKgfToNewton = 9.80665;
constexpr size_t kKwr75FrameBytes = 28;
constexpr std::array<uint8_t, 4> kKwr75CmdStream{0x48, 0xAA, 0x0D, 0x0A};
constexpr std::array<uint8_t, 4> kKwr75CmdStop{0x43, 0xAA, 0x0D, 0x0A};

struct Kwr75Frame {
  bool valid = false;
  uint8_t header = 0x48;
  Eigen::Matrix<double, 6, 1> wrench = Eigen::Matrix<double, 6, 1>::Zero();  // [Fx,Fy,Fz(N), Mx,My,Mz(Nm)]
};

// Exact 28-byte KWR75 binary protocol parser (header 0x48|0x49 + 0xAA, 6 little-endian floats, tail 0x0D 0x0A)
class Kwr75FrameParser {
 public:
  explicit Kwr75FrameParser(bool raw_is_kgf = false) : raw_is_kgf_(raw_is_kgf) {}

  std::vector<Kwr75Frame> feed(const uint8_t* data, size_t len) {
    buf_.insert(buf_.end(), data, data + len);
    std::vector<Kwr75Frame> out;
    size_t pos = 0;
    while (pos + kKwr75FrameBytes <= buf_.size()) {
      const bool hdr_ok = (buf_[pos] == 0x48 || buf_[pos] == 0x49) && (buf_[pos + 1] == 0xAA);
      if (hdr_ok && buf_[pos + 26] == 0x0D && buf_[pos + 27] == 0x0A) {
        Kwr75Frame f;
        f.header = buf_[pos];
        const double scale = raw_is_kgf_ ? kKgfToNewton : 1.0;
        bool finite_ok = true;
        for (int i = 0; i < 6; ++i) {
          float v = 0.0f;
          std::memcpy(&v, &buf_[pos + 2 + i * 4], sizeof(float));
          if (!std::isfinite(v)) {
            finite_ok = false;
            break;
          }
          f.wrench[i] = static_cast<double>(v) * scale;
        }
        if (finite_ok) {
          f.valid = true;
          ++good_frames_;
          out.push_back(f);
        } else {
          ++bad_frames_;
        }
        pos += kKwr75FrameBytes;
      } else {
        if (hdr_ok) {
          ++bad_frames_;
        } else {
          ++resyncs_;
        }
        ++pos;
      }
    }
    if (pos > 0) {
      buf_.erase(buf_.begin(), buf_.begin() + static_cast<std::ptrdiff_t>(pos));
    }
    if (buf_.size() > 4096) {
      buf_.clear();
      ++resyncs_;
    }
    return out;
  }

  uint64_t good_frames() const { return good_frames_; }
  uint64_t bad_frames() const { return bad_frames_; }
  uint64_t resyncs() const { return resyncs_; }

 private:
  bool raw_is_kgf_ = false;  // Measured real KWR75 outputs N / N·m directly (2026-12-15 calibration)
  std::vector<uint8_t> buf_;
  uint64_t good_frames_ = 0;
  uint64_t bad_frames_ = 0;
  uint64_t resyncs_ = 0;
};

// Online Eigen gravity compensation + low-pass filter for KWR75
class Kwr75GravityFilter {
 public:
  void configure(double mass_kg, const Eigen::Vector3d& com_sensor_m, double alpha = 0.20) {
    mass_kg_ = mass_kg;
    com_m_ = com_sensor_m;
    alpha_ = std::clamp(alpha, 0.01, 1.0);
  }

  void set_payload(double mass_kg, const Eigen::Vector3d& com_sensor_m) {
    mass_kg_ = mass_kg;
    com_m_ = com_sensor_m;
  }

  double mass_kg() const { return mass_kg_; }
  bool is_tared() const { return tared_; }

  Eigen::Matrix<double, 6, 1> predict_gravity(const Eigen::Matrix3d& R_world_sensor) const {
    const Eigen::Vector3d g_s = R_world_sensor.transpose() * Eigen::Vector3d(0.0, 0.0, -9.80665);
    Eigen::Matrix<double, 6, 1> w;
    w.head<3>() = mass_kg_ * g_s;
    w.tail<3>() = com_m_.cross(w.head<3>());
    return w;
  }

  void tare(const Eigen::Matrix<double, 6, 1>& raw, const Eigen::Matrix3d& R_world_sensor) {
    const Eigen::Matrix<double, 6, 1> g = predict_gravity(R_world_sensor);
    tare_ = raw - g;
    filtered_.setZero();
    tared_ = true;
  }

  Eigen::Matrix<double, 6, 1> filter(const Eigen::Matrix<double, 6, 1>& raw,
                                     const Eigen::Matrix3d& R_world_sensor) {
    if (!tared_) tare(raw, R_world_sensor);
    const Eigen::Matrix<double, 6, 1> g = predict_gravity(R_world_sensor);
    const Eigen::Matrix<double, 6, 1> ext = raw - g - tare_;
    filtered_ = alpha_ * ext + (1.0 - alpha_) * filtered_;
    return filtered_;
  }

 private:
  double mass_kg_ = 5.897;
  Eigen::Vector3d com_m_{0.0035, 0.0017, 0.0685};
  double alpha_ = 0.20;
  bool tared_ = false;
  Eigen::Matrix<double, 6, 1> tare_ = Eigen::Matrix<double, 6, 1>::Zero();
  Eigen::Matrix<double, 6, 1> filtered_ = Eigen::Matrix<double, 6, 1>::Zero();
};

}  // namespace cs625
