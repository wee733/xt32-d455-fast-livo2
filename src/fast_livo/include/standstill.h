#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

// Compare with a fixed scan, never a rolling reference that follows slow motion.
class Standstill {
  using Vector = std::array<double, 3>;
  std::vector<float> ranges_ = std::vector<float>(2000 * 181);
  Vector acceleration_{}, displacement_{};
  int support_ = 0;
  double since_ = -1;
  bool quiet_ = false;
  int samples_ = 0, overlap_ = 0, close_ = 0;

public:
  void begin(double speed) {
    // A long parallel wall can give identical ranges while moving along it.
    quiet_ = speed < 0.12;
    displacement_ = {};
    support_ = 0;
    samples_ = overlap_ = close_ = 0;
    if (since_ < 0) std::fill(ranges_.begin(), ranges_.end(), 0.f);
  }

  void imu(double gyro_norm, Vector a) {
    if (since_ < 0 && !samples_) acceleration_ = a;
    ++samples_;
    const double delta = std::hypot(a[0]-acceleration_[0], a[1]-acceleration_[1], a[2]-acceleration_[2]);
    quiet_ &= gyro_norm < 0.025 && delta < 0.09 && std::abs(std::hypot(a[0],a[1],a[2])-9.81) < 0.3;
  }

  void ray(double x, double y, double z) {
    if (!quiet_) return;
    constexpr double pi = 3.141592653589793;
    const double xy = std::sqrt(x*x+y*y);
    const double range = std::sqrt(xy*xy+z*z);
    const int az = (std::lround(std::atan2(y,x)*1000/pi)+2000)%2000;
    const int el = std::lround(std::atan2(z,xy)*180/pi)+90;
    auto &ref = ranges_[el*2000 + az];
    if (since_ < 0) {
      if (ref == 0) ++overlap_;
      ref = range;
    } else if (ref > 0) {
      ++overlap_;
      const double delta = range-ref;
      close_ += std::abs(delta) < 0.0121;
      // Range changes on opposite sides have opposite signs under translation.
      // Project onto the ray so coherent motion adds while range noise cancels.
      if (std::abs(delta) < 0.03) {
        ++support_;
        displacement_[0] += delta*x/range;
        displacement_[1] += delta*y/range;
        displacement_[2] += delta*z/range;
      }
    }
  }

  bool detected(double stamp) {
    if (!quiet_ || samples_ < 10 || overlap_ < 1000 ||
        (since_ >= 0 && (close_ < 0.8*overlap_ ||
          std::hypot(displacement_[0],displacement_[1],displacement_[2]) > 0.0035*support_))) {
      since_ = -1;
      return false;
    }
    if (since_ < 0) since_ = stamp;
    return stamp-since_ >= 0.49;
  }
};
