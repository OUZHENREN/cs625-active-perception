#pragma once

#include <Eigen/Dense>
#include <array>
#include <cstdint>
#include <cstring>
#include <vector>

namespace cs625 {

constexpr double kKgfToNewton = 9.80665;
constexpr size_t kKwr75FrameBytes = 28;

struct Kwr75Frame {
  bool valid = false;
  Eigen::Matrix<double, 6, 1> wrench = Eigen::Matrix<double, 6, 1>::Zero();  // [Fx,Fy,Fz(N), Mx,My,Mz(Nm)]
};

// Exact 28-byte KWR75 binary protocol parser (header 0x48 0xAA, 6 little-endian floats, tail 0x0D 0x0A)
class Kwr75FrameParser {
 public:
  explicit Kwr75FrameParser(bool raw_is_kgf = true) : raw_is_kgf_(raw_is_kgf) {}

  std::vector<Kwr75Frame> feed(const uint8_t* data, size_t len) {
    buf_.insert(buf_.end(), data, data + len);
    std::vector<Kwr75Frame> out;
    size_t pos = 0;
    while (pos + kKwr75FrameBytes <= buf_.size()) {
      if (buf_[pos] == 0x48 && buf_[pos + 1] == 0xAA &&
          buf_[pos + 26] == 0x0D && buf_[pos + 27] == 0x0A) {
        Kwr75Frame f;
        f.valid = true;
        const double scale = raw_is_kgf_ ? kKgfToNewton : 1.0;
        for (int i = 0; i < 6; ++i) {
          float v = 0.0f;
          std::memcpy(&v, &buf_[pos + 2 + i * 4], sizeof(float));
          f.wrench[i] = static_cast<double>(v) * scale;
        }
        out.push_back(f);
        pos += kKwr75FrameBytes;
      } else {
        ++pos;
      }
    }
    if (pos > 0) {
      buf_.erase(buf_.begin(), buf_.begin() + static_cast<std::ptrdiff_t>(pos));
    }
    if (buf_.size() > 4096) {
      buf_.clear();
    }
    return out;
  }

 private:
  bool raw_is_kgf_ = true;
  std::vector<uint8_t> buf_;
};

// 2nd-order Butterworth low-pass filter + online Eigen gravity compensation for KWR75
class Kwr75GravityFilter {
 public:
  void configure(double empty_mass_kg, const Eigen::Vector3d& com_sensor_m, double alpha = 0.20) {
    mass_kg_ = empty_mass_kg;
    com_m_ = com_sensor_m;
    alpha_ = std::clamp(alpha, 0.01, 1.0);
  }

  Eigen::Matrix<double, 6, 1> predict_gravity(const Eigen::Matrix3d& R_world_sensor) const {
    const Eigen::Vector3d g_s = R_world_sensor.transpose() * Eigen::Vector3d(0.0, 0.0, -9.81);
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
