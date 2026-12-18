#include "carla_plan/geometry.hpp"

#include <cmath>

namespace carla_plan {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;
}  // namespace

double wrap_angle(double angle) {
  double a = std::fmod(angle + kPi, kTwoPi);  // fmod keeps the sign of the input
  if (a < 0.0) a += kTwoPi;                   // so shift negatives into [0, 2pi)
  return a - kPi;
}

}  // namespace carla_plan
