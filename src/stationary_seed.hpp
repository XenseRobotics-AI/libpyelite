#pragma once

#include "pink_ik.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace libpyelite {

// The encoder can report isolated velocity spikes at rest. Keep the speed
// limit on the actual seed frame and check position across the entire dwell.
class StationarySeedWindow {
 public:
  static constexpr double dwell_s = 0.040;

  explicit StationarySeedWindow(double speed_limit) : speed_limit_(speed_limit) {}

  bool observe(double stamp, const PinkArmVector &q, const PinkArmVector &velocity) {
    if (!std::isfinite(stamp) || stamp <= 0 || (samples_ && stamp <= last_stamp_))
      throw std::runtime_error("Invalid or non-advancing RTSI timestamp during servo initialization");

    if (!samples_) restart(stamp, q);
    double widest_span = 0;
    size_t span_axis = 0;
    peak_axis_ = 0;
    for (size_t i = 0; i < q.size(); ++i) {
      if (!std::isfinite(q[i]) || !std::isfinite(velocity[i]))
        throw std::runtime_error("Invalid servo seed feedback for J" + std::to_string(i + 1) +
                                 ": q=" + std::to_string(q[i]) + " rad, speed=" +
                                 std::to_string(velocity[i]) + " rad/s");
      lower_[i] = std::min(lower_[i], q[i]);
      upper_[i] = std::max(upper_[i], q[i]);
      if (upper_[i] - lower_[i] > widest_span) {
        widest_span = upper_[i] - lower_[i];
        span_axis = i;
      }
      if (std::abs(velocity[i]) > std::abs(velocity[peak_axis_])) peak_axis_ = i;
    }
    peak_speed_ = velocity[peak_axis_];
    if (widest_span > speed_limit_ * dwell_s) {
      last_span_ = widest_span;
      last_span_axis_ = span_axis;
      restart(stamp, q);
    }
    last_stamp_ = stamp;
    ++samples_;
    return samples_ >= 3 && stamp - start_ >= dwell_s && std::abs(peak_speed_) <= speed_limit_;
  }

  std::string diagnostic() const {
    std::string reason = "last peak speed J" + std::to_string(peak_axis_ + 1) + "=" +
        std::to_string(peak_speed_) + " rad/s, limit=" + std::to_string(speed_limit_) + " rad/s";
    if (last_span_ > 0)
      reason += ", last position window reset by J" + std::to_string(last_span_axis_ + 1) +
          " span=" + std::to_string(last_span_) + " rad, limit=" + std::to_string(speed_limit_ * dwell_s) + " rad";
    return reason;
  }

 private:
  void restart(double stamp, const PinkArmVector &q) {
    start_ = stamp;
    samples_ = 0;
    lower_ = upper_ = q;
  }

  const double speed_limit_;
  double start_{}, last_stamp_{}, peak_speed_{}, last_span_{};
  size_t samples_{}, peak_axis_{}, last_span_axis_{};
  PinkArmVector lower_{}, upper_{};
};
}
