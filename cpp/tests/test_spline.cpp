#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>
#include <vector>

#include "carla_plan/spline.hpp"

using carla_plan::CubicSpline1D;

TEST(CubicSpline1D, PassesThroughKnots) {
  std::vector<double> x{0, 1, 2.5, 4, 7}, y{1, -2, 0.5, 3, 3};
  CubicSpline1D s(x, y);
  for (std::size_t i = 0; i < x.size(); ++i) EXPECT_NEAR(s.eval(x[i]), y[i], 1e-12);
}

TEST(CubicSpline1D, ReproducesLineExactly) {  // a line has zero curvature everywhere
  std::vector<double> x{0, 1, 3, 4, 8}, y;
  for (double xi : x) y.push_back(2.0 * xi - 1.0);
  CubicSpline1D s(x, y);
  for (double t = 0.0; t <= 8.0; t += 0.13) {
    EXPECT_NEAR(s.eval(t), 2.0 * t - 1.0, 1e-12);
    EXPECT_NEAR(s.d1(t), 2.0, 1e-12);
    EXPECT_NEAR(s.d2(t), 0.0, 1e-12);
  }
}

TEST(CubicSpline1D, NaturalBoundaryHasZeroCurvatureAtEnds) {
  std::vector<double> x{0, 1, 2, 3}, y{0, 1, 0, 1};
  CubicSpline1D s(x, y);
  EXPECT_NEAR(s.d2(0.0), 0.0, 1e-12);
  EXPECT_NEAR(s.d2(3.0), 0.0, 1e-12);
}

TEST(CubicSpline1D, ApproximatesSineAndDerivatives) {
  std::vector<double> x, y;
  for (int i = 0; i <= 100; ++i) {
    x.push_back(i * 0.1);
    y.push_back(std::sin(i * 0.1));
  }
  CubicSpline1D s(x, y);
  // stay away from the ends, where the natural boundary condition bends things
  for (double t = 1.0; t <= 9.0; t += 0.037) {
    EXPECT_NEAR(s.eval(t), std::sin(t), 1e-5);
    EXPECT_NEAR(s.d1(t), std::cos(t), 1e-3);
    EXPECT_NEAR(s.d2(t), -std::sin(t), 2e-2);
  }
}

TEST(CubicSpline1D, ClampsOutsideRange) {
  CubicSpline1D s({0, 1, 2}, {0, 1, 4});
  EXPECT_NEAR(s.eval(-5.0), 0.0, 1e-12);
  EXPECT_NEAR(s.eval(10.0), 4.0, 1e-12);
}

TEST(CubicSpline1D, RejectsBadInput) {
  EXPECT_THROW(CubicSpline1D({0}, {1}), std::invalid_argument);
  EXPECT_THROW(CubicSpline1D({0, 1}, {1}), std::invalid_argument);
  EXPECT_THROW(CubicSpline1D({0, 1, 1}, {0, 1, 2}), std::invalid_argument);
}
