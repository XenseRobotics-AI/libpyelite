#pragma once
#include "native_controller.hpp"

#include <functional>

namespace libpyelite {
// A host filters the pair after planning and before either sender sees the step.
struct JointStep {
  bool active{}, joint_motion_limits{};
  double intercepted_translation_gap{};  // target-to-TCP distance in metres when over the limit, else zero
  PinkArmVector previous{}, candidate{}, lower{}, upper{}, max_velocity{}, max_acceleration{}, max_jerk{};
};
using JointPair = std::array<PinkArmVector, 2>;
using StepFilter = std::function<std::pair<JointPair, bool>(const std::array<JointStep, 2> &, double)>;

class PairedServo {
 public:
  PairedServo(NativeDriver &left, NativeDriver &right, std::shared_ptr<ELITE::RtsiIOInterface> left_feed,
              std::shared_ptr<ELITE::RtsiIOInterface> right_feed);
  ~PairedServo();
  void tick(const StepFilter &filter);

 private:
  std::array<NativeDriver *, 2> drivers_;
  std::array<std::shared_ptr<ELITE::RtsiIOInterface>, 2> feeds_;
  std::array<std::uint64_t, 2> consumed_{};
  std::mutex tick_mutex_;
};
}
