#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

#include "carla_plan/polynomial.hpp"

using namespace carla_plan;

TEST(Quintic, MatchesBothBoundaryStates) {
  const double T = 3.7;
  auto p = quintic(1.2, -0.4, 0.3, -2.5, 0.8, -0.6, T);
  EXPECT_NEAR(p.x(0), 1.2, 1e-12);
  EXPECT_NEAR(p.dx(0), -0.4, 1e-12);
  EXPECT_NEAR(p.ddx(0), 0.3, 1e-12);
  EXPECT_NEAR(p.x(T), -2.5, 1e-9);
  EXPECT_NEAR(p.dx(T), 0.8, 1e-9);
  EXPECT_NEAR(p.ddx(T), -0.6, 1e-9);
}

TEST(Quintic, RestToRestIsTheMinimumJerkProfile) {
  // lane change 0 -> 3.5 m in 4 s: x = D (10 u^3 - 15 u^4 + 6 u^5), u = t / T
  const double D = 3.5, T = 4.0;
  auto p = quintic(0, 0, 0, D, 0, 0, T);
  for (double t = 0.0; t <= T; t += 0.1) {
    const double u = t / T;
    EXPECT_NEAR(p.x(t), D * (10 * u * u * u - 15 * u * u * u * u + 6 * std::pow(u, 5)), 1e-9);
  }
  EXPECT_NEAR(p.dx(T / 2), 15.0 / 8.0 * D / T, 1e-9);  // peak lateral speed at the midpoint
  EXPECT_NEAR(p.ddx(T / 2), 0.0, 1e-9);
}

TEST(Quartic, ReachesTargetSpeedWithFreeEndPosition) {
  const double T = 4.0;
  auto p = quartic(10.0, 5.0, 0.0, 8.0, 0.0, T);
  EXPECT_NEAR(p.x(0), 10.0, 1e-12);
  EXPECT_NEAR(p.dx(T), 8.0, 1e-9);
  EXPECT_NEAR(p.ddx(T), 0.0, 1e-9);
  EXPECT_NEAR(p.x(T) - 10.0, 0.5 * (5.0 + 8.0) * T, 1e-9);  // symmetric speed ramp
  double prev = p.dx(0);
  for (double t = 0.1; t <= T; t += 0.1) {  // speeds up monotonically, no overshoot
    EXPECT_GE(p.dx(t), prev - 1e-12);
    prev = p.dx(t);
  }
}

TEST(Poly, SquaredJerkIntegralMatchesNumeric) {
  auto p = quintic(0.3, 1.0, -0.5, 2.0, -0.2, 0.4, 2.5);
  double num = 0.0;
  const int n = 20000;
  const double h = p.duration() / n;
  for (int i = 0; i < n; ++i) {
    const double j = p.dddx((i + 0.5) * h);  // midpoint rule
    num += j * j * h;
  }
  EXPECT_NEAR(p.squared_jerk_integral(), num, 1e-6 * std::max(1.0, num));
}

TEST(Poly, FasterLaneChangeCostsMoreJerk) {
  // jerk integral of a rest-to-rest move scales as 720 D^2 / T^5
  const double D = 3.5;
  for (double T : {2.0, 3.0, 5.0}) {
    EXPECT_NEAR(quintic(0, 0, 0, D, 0, 0, T).squared_jerk_integral(), 720.0 * D * D / std::pow(T, 5), 1e-8);
  }
}

TEST(Poly, RejectsNonPositiveDuration) {
  EXPECT_THROW(quintic(0, 0, 0, 1, 0, 0, 0.0), std::invalid_argument);
  EXPECT_THROW(quartic(0, 1, 0, 2, 0, -1.0), std::invalid_argument);
}
