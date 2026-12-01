// c++ -std=c++17 tests/test_stationary_seed.cpp -o /tmp/test_stationary_seed
#include "../src/stationary_seed.hpp"
#include <cassert>
#include <limits>

using libpyelite::PinkArmVector;
using libpyelite::StationarySeedWindow;

int main() {
  constexpr double speed_limit = 0.02;
  constexpr double period = 0.004;
  PinkArmVector q{}, velocity{};
  StationarySeedWindow noisy(speed_limit);
  for (int frame = 0; frame < 20; ++frame) {
    q[4] = frame % 2 ? 0.00009 : -0.00009;
    velocity[4] = frame % 2 ? 0.054 : -0.054;
    assert(!noisy.observe(1 + frame * period, q, velocity));
  }
  assert(noisy.diagnostic().find("J5=") != std::string::npos);
  velocity = {};
  assert(noisy.observe(1.080, q, velocity));

  // Position feedback catches slow drift even when the reported speed is zero.
  StationarySeedWindow moving(speed_limit);
  for (int frame = 0; frame < 100; ++frame) {
    q[2] = frame * period * 0.025;
    assert(!moving.observe(1 + frame * period, q, velocity));
  }
  assert(moving.diagnostic().find("reset by J3") != std::string::npos);
  bool settled = false;
  for (int frame = 100; frame <= 111; ++frame)
    settled = moving.observe(1 + frame * period, q, velocity);
  assert(settled);

  // An excursion and return inside the observation window is still motion.
  StationarySeedWindow reversal(speed_limit);
  for (int frame = 0; frame < 32; ++frame) {
    q[1] = (frame % 10 == 4) ? 0.002 : 0;
    assert(!reversal.observe(1 + frame * period, q, velocity));
  }

  StationarySeedWindow sparse(speed_limit);
  assert(!sparse.observe(1.0, q, velocity));
  assert(!sparse.observe(1.05, q, velocity));
  assert(sparse.observe(1.06, q, velocity));
  for (double bad_stamp : {1.06, 1.0, std::numeric_limits<double>::quiet_NaN()}) {
    try {
      sparse.observe(bad_stamp, q, velocity);
      assert(false);
    } catch (const std::runtime_error &error) {
      assert(std::string(error.what()).find("timestamp") != std::string::npos);
    }
  }
  for (PinkArmVector *field : {&q, &velocity}) {
    (*field)[5] = std::numeric_limits<double>::infinity();
    try {
      sparse.observe(1.07, q, velocity);
      assert(false);
    } catch (const std::runtime_error &error) {
      assert(std::string(error.what()).find("J6") != std::string::npos);
    }
    (*field)[5] = 0;
  }
}
