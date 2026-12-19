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

// ---------------- Frenet ----------------
TEST(Frenet, StraightPathSigns) {
  ReferencePath p({0, 5, 10}, {0, 0, 0});  // along +x
  auto f = p.to_frenet(4.0, 2.0);
  EXPECT_NEAR(f.s, 4.0, 1e-9);
  EXPECT_NEAR(f.d, 2.0, 1e-9);   // +y side -> d > 0 (RIGHT in CARLA)
  f = p.to_frenet(7.0, -1.5);
  EXPECT_NEAR(f.s, 7.0, 1e-9);
  EXPECT_NEAR(f.d, -1.5, 1e-9);
}

TEST(Frenet, ClampsBeyondEnds) {
  ReferencePath p({0, 5, 10}, {0, 0, 0});
  EXPECT_NEAR(p.project(-3.0, 1.0), 0.0, 1e-12);
  EXPECT_NEAR(p.project(14.0, -1.0), 10.0, 1e-12);
}

TEST(Frenet, RoundTripOnCircle) {
  const double R = 20.0;
  std::vector<double> xs, ys;
  for (int i = 0; i < 200; ++i) {
    const double th = 1.5 * kPi * i / 199;
    xs.push_back(R * std::cos(th));
    ys.push_back(R * std::sin(th));
  }
  ReferencePath p(xs, ys);
  for (double s = 5.0; s < p.length() - 5.0; s += 3.3) {
    for (double d : {-3.0, -1.0, 0.0, 0.5, 2.5}) {
      const Eigen::Vector2d q = p.to_cartesian(s, d);
      const auto f = p.to_frenet(q.x(), q.y());
      EXPECT_NEAR(f.s, s, 1e-6) << "s=" << s << " d=" << d;
      EXPECT_NEAR(f.d, d, 1e-6) << "s=" << s << " d=" << d;
    }
  }
}

TEST(Frenet, WindowPicksCorrectBranchOnHairpin) {
  // +x leg at y=0 (0..20), half-circle radius 3 around (20,3), -x leg at y=6 (20..0)
  std::vector<double> xs, ys;
  for (double x = 0.0; x < 20.0; x += 1.0) { xs.push_back(x); ys.push_back(0.0); }
  for (int i = 0; i <= 12; ++i) {
    const double th = -kPi / 2 + kPi * i / 12.0;
    xs.push_back(20.0 + 3.0 * std::cos(th));
    ys.push_back(3.0 + 3.0 * std::sin(th));
  }
  for (double x = 19.0; x >= 0.0; x -= 1.0) { xs.push_back(x); ys.push_back(6.0); }
  ReferencePath p(xs, ys);

  // (10, 2) is 2 m from the first leg and 4 m from the return leg
  const auto global = p.to_frenet(10.0, 2.0);
  EXPECT_NEAR(global.s, 10.0, 0.05);
  EXPECT_NEAR(global.d, 2.0, 0.05);

  // the car is known to be on the return leg -> window there
  const double s_return = p.length() - 10.0;
  const auto local = p.to_frenet(10.0, 2.0, s_return - 5.0, s_return + 5.0);
  EXPECT_NEAR(local.s, s_return, 0.1);
  EXPECT_NEAR(std::abs(local.d), 4.0, 0.05);
}
