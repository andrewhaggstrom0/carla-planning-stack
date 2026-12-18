#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>
#include <vector>

#include "carla_plan/geometry.hpp"
#include "carla_plan/reference_path.hpp"

using carla_plan::ReferencePath;
using carla_plan::wrap_angle;
constexpr double kPi = 3.14159265358979323846;

TEST(ReferencePath, StraightDiagonal) {
  std::vector<double> xs, ys;
  for (int i = 0; i <= 10; ++i) { xs.push_back(i); ys.push_back(i); }
  ReferencePath p(xs, ys);
  EXPECT_NEAR(p.length(), 10.0 * std::sqrt(2.0), 1e-9);
  for (double s = 0.0; s <= p.length(); s += 0.5) {
    EXPECT_NEAR(p.heading(s), kPi / 4.0, 1e-9);
    EXPECT_NEAR(p.curvature(s), 0.0, 1e-9);
    EXPECT_NEAR(p.position(s).x(), s / std::sqrt(2.0), 1e-9);
  }
}

TEST(ReferencePath, CircleHasCurvatureOneOverR) {
  const double R = 20.0;
  std::vector<double> xs, ys;
  const int n = 200;
  for (int i = 0; i < n; ++i) {  // 3/4 of a circle, counter-clockwise toward +y
    const double th = 1.5 * kPi * i / (n - 1);
    xs.push_back(R * std::cos(th));
    ys.push_back(R * std::sin(th));
  }
  ReferencePath p(xs, ys);
  EXPECT_NEAR(p.length(), 1.5 * kPi * R, 1e-2);
  // interior only: natural spline boundary pulls curvature to 0 at the ends
  for (double s = 0.2 * p.length(); s <= 0.8 * p.length(); s += 0.7) {
    EXPECT_NEAR(p.curvature(s), 1.0 / R, 1e-3);
    EXPECT_NEAR(p.position(s).norm(), R, 1e-3);
    const double th = s / R;
    EXPECT_NEAR(wrap_angle(p.heading(s) - (th + kPi / 2.0)), 0.0, 1e-3);
    EXPECT_NEAR(p.tangent(s).norm(), 1.0, 1e-12);
  }
}

TEST(ReferencePath, CurvatureSignFollowsTurnDirection) {
  std::vector<double> xs, ys_left, ys_right;
  for (int i = 0; i <= 40; ++i) {
    const double x = i * 0.5;
    xs.push_back(x);
    ys_left.push_back(0.02 * x * x);    // bends toward +y
    ys_right.push_back(-0.02 * x * x);  // bends toward -y
  }
  ReferencePath pl(xs, ys_left), pr(xs, ys_right);
  const double mid = 0.5 * pl.length();
  EXPECT_GT(pl.curvature(mid), 0.0);
  EXPECT_LT(pr.curvature(mid), 0.0);
}

TEST(ReferencePath, DropsDuplicatePoints) {
  ReferencePath p({0, 1, 1, 2, 2, 2, 3}, {0, 0, 0, 0, 0, 0, 0});
  EXPECT_EQ(p.s_knots().size(), 4u);
  EXPECT_NEAR(p.length(), 3.0, 1e-12);
}

TEST(ReferencePath, RejectsDegenerateInput) {
  EXPECT_THROW(ReferencePath({1, 1}, {2, 2}), std::invalid_argument);
  EXPECT_THROW(ReferencePath({0, 1}, {0}), std::invalid_argument);
}
