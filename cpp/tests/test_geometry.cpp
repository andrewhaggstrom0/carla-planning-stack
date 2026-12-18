#include <gtest/gtest.h>

#include <cmath>

#include "carla_plan/geometry.hpp"

using carla_plan::wrap_angle;
constexpr double kPi = 3.14159265358979323846;
constexpr double kTol = 1e-12;

TEST(WrapAngle, InRangeUnchanged) {
  EXPECT_NEAR(wrap_angle(0.0), 0.0, kTol);
  EXPECT_NEAR(wrap_angle(1.0), 1.0, kTol);
  EXPECT_NEAR(wrap_angle(-1.0), -1.0, kTol);
}

TEST(WrapAngle, PiMapsToMinusPi) {  // half-open interval [-pi, pi)
  EXPECT_NEAR(wrap_angle(kPi), -kPi, kTol);
  EXPECT_NEAR(wrap_angle(-kPi), -kPi, kTol);
}

TEST(WrapAngle, MultipleTurns) {
  EXPECT_NEAR(wrap_angle(2.0 * kPi + 0.1), 0.1, 1e-9);
  EXPECT_NEAR(wrap_angle(-1.5 * kPi), 0.5 * kPi, 1e-9);
  EXPECT_NEAR(wrap_angle(7.0 * kPi), -kPi, 1e-9);
}

TEST(WrapAngle, OutputAlwaysInRange) {
  for (double a = -50.0; a <= 50.0; a += 0.37) {
    const double w = wrap_angle(a);
    EXPECT_GE(w, -kPi);
    EXPECT_LT(w, kPi);
    EXPECT_NEAR(std::sin(w), std::sin(a), 1e-9);  // same physical angle
    EXPECT_NEAR(std::cos(w), std::cos(a), 1e-9);
  }
}
