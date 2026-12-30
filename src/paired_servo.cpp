#include "paired_servo.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace libpyelite {
PairedServo::PairedServo(NativeDriver &left, NativeDriver &right,
                         std::shared_ptr<ELITE::RtsiIOInterface> left_feed,
                         std::shared_ptr<ELITE::RtsiIOInterface> right_feed)
    : drivers_{{&left, &right}}, feeds_{{std::move(left_feed), std::move(right_feed)}} {
  if(&left == &right || !feeds_[0] || !feeds_[1] || left.config_.servoj_time != right.config_.servoj_time)
    throw std::invalid_argument("PairedServo requires two distinct drivers and feeds with one servo period");
  std::scoped_lock lifecycle(left.lifecycle_mutex_, right.lifecycle_mutex_);
  if(left.running_ || right.running_ || left.external_planning_ || right.external_planning_)
    throw std::logic_error("PairedServo requires two stopped, unclaimed drivers");
  for(auto *driver : drivers_) driver->external_planning_ = true;
}

PairedServo::~PairedServo() {
  std::scoped_lock lifecycle(drivers_[0]->lifecycle_mutex_, drivers_[1]->lifecycle_mutex_);
  for(auto *driver : drivers_) {
    driver->stopServoLocked();
    driver->external_planning_ = false;
  }
}

void PairedServo::tick(const StepFilter &filter) {
  std::lock_guard<std::mutex> single_tick(tick_mutex_);
  using Clock = std::chrono::steady_clock;
  std::array<std::unique_lock<std::mutex>, 2> locks;
  std::array<NativeDriver::Target, 2> targets;
  std::array<JointStep, 2> steps;
  const double period = drivers_[0]->planner_.config().period;
  try {
    for(std::size_t i=0; i<2; ++i) {
      auto &driver = *drivers_[i];
      auto &step = steps[i];
      locks[i] = std::unique_lock<std::mutex>(driver.lifecycle_mutex_, std::try_to_lock);
      const auto status = driver.status();
      if(!status.error.empty()) throw std::runtime_error(status.error);
      if(status.running && !locks[i].owns_lock()) return;
      step.active = status.running;
      if(!step.active) {
        step.previous = step.candidate = feeds_[i]->getActualJointPositions();
        continue;
      }
      const auto timeout = std::chrono::duration_cast<Clock::duration>(
          std::chrono::duration<double>(driver.config_.planner_timeout));
      if(!driver.command_handoff_.waitFor(timeout)) throw std::runtime_error("Sender acknowledgement failed");
    }
    if(!steps[0].active && !steps[1].active) return;  // MoveJ runs in the controller
    const double now = std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
    for(std::size_t i=0; i<2; ++i) {
      auto &step = steps[i];
      if(!step.active) continue;
      auto &driver = *drivers_[i];
      driver.consumeTarget(consumed_[i], targets[i]);
      auto &planner = driver.planner_;
      const auto &config = planner.config();
      step.previous = planner.q();
      step.intercepted_translation_gap = planner.interceptedTranslationGap();
      step.candidate = planner.tick(now);
      step.lower = planner.model().commandLowerLimits();
      step.upper = planner.model().commandUpperLimits();
      step.joint_motion_limits = config.joint_motion_limits;
      step.max_velocity = config.max_joint_velocity;
      if(!config.joint_motion_limits) {
        step.max_velocity = planner.model().velocityLimits();
        for(auto &v : step.max_velocity) v *= config.velocity_scale;
      }
      step.max_acceleration = config.max_joint_acceleration;
      step.max_jerk = config.max_joint_jerk;
    }

    const auto [accepted, hold] = filter(steps, period);
    for(std::size_t i=0; i<2; ++i) {
      if(!steps[i].active) continue;
      auto &planner = drivers_[i]->planner_;
      const auto &q = accepted[i];
      PinkArmVector lo{}, hi{}, velocity = planner.status().joint_velocity;
      for(std::size_t j=0; j<q.size(); ++j) {
        const double from = steps[i].previous[j], delta = q[j]-from;
        const double slack = 32*std::numeric_limits<double>::epsilon()*(1+std::abs(from)+std::abs(q[j]));
        if(!std::isfinite(q[j]) || q[j]<steps[i].lower[j] || q[j]>steps[i].upper[j] ||
           std::abs(delta)>steps[i].max_velocity[j]*period+slack)
          throw std::runtime_error("Filtered step violates joint position or velocity limits");
        lo[j] = std::min(from,q[j]); hi[j] = std::max(from,q[j]);
        velocity[j] += (q[j]-steps[i].candidate[j])/period;
      }
      if(!planner.model().configurationBoxValid(lo,hi))
        throw std::runtime_error("Filtered step violates the saved configuration");
      if(hold) planner.intercept(q);
      else if(q!=steps[i].candidate) planner.reanchor(q, velocity, planner.status().joint_acceleration);
    }
    for(std::size_t i=0; i<2; ++i) {
      if(!steps[i].active) continue;
      auto &driver = *drivers_[i];
      if(hold) {
        std::lock_guard<std::mutex> lock(driver.mutex_);
        // A reference queued while the filter ran belongs to the interrupted stream.
        if(!driver.target_.cancel) consumed_[i] = driver.target_.sequence;
        ++driver.status_.intercepted_steps;
        driver.status_.last_seed_reason="paired_hold";
      }
      driver.publish(targets[i], now);
    }
  } catch(const std::exception &exc) {
    for(auto *driver : drivers_) driver->fail(exc.what());
    throw;
  }
}
}
