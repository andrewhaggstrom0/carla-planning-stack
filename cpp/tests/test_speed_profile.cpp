#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>
#include <vector>

#include "carla_plan/reference_path.hpp"
#include "carla_plan/speed_profile.hpp"

using namespace carla_plan;
constexpr double kPi = 3.14159265358979323846;

namespace {
ReferencePath straight(double L) { return ReferencePath({0.0, L / 2, L}, {0.0, 0.0, 0.0}); }
}  // namespace

TEST(SpeedProfile, StraightReachesCruiseAndRespectsAccelLimits) {
  SpeedLimits lim{10.0, 2.5, 1.5, 3.0};
  SpeedProfile sp(straight(300.0), lim, 0.0, 0.0);
  EXPECT_NEAR(sp.speed(0.0), 0.0, 1e-12);
  EXPECT_NEAR(sp.speed(300.0), 0.0, 1e-12);
  EXPECT_NEAR(sp.speed(150.0), 10.0, 1e-9);  // 33 m to accelerate, 17 m to brake
  const auto& s = sp.s_grid();
  const auto& v = sp.v_grid();
  for (std::size_t i = 0; i + 1 < v.size(); ++i) {
    const double a = (v[i + 1] * v[i + 1] - v[i] * v[i]) / (2.0 * (s[i + 1] - s[i]));
    EXPECT_LE(a, lim.a_accel + 1e-9);
    EXPECT_GE(a, -lim.a_decel - 1e-9);
  }
}

TEST(SpeedProfile, CircleSettlesAtLateralLimit) {
  const double R = 20.0;
  std::vector<double> xs, ys;
  for (int i = 0; i <= 180; ++i) {  // full half circle, 1 degree steps
    const double th = kPi * i / 180.0;
    xs.push_back(R * std::cos(th));
    ys.push_back(R * std::sin(th));
  }
  ReferencePath p(xs, ys);
  SpeedLimits lim{15.0, 2.0, 1.5, 3.0};
  SpeedProfile sp(p, lim, 0.0, 0.0);
  const double v_expected = std::sqrt(lim.a_lat_max * R);  // sqrt(40) ~ 6.32 m/s
  EXPECT_NEAR(sp.speed(0.5 * p.length()), v_expected, 0.05);
}

TEST(SpeedProfile, NeverExceedsLateralLimit) {
  std::vector<double> xs, ys;
  for (int i = 0; i <= 200; ++i) {
    const double x = i * 0.5;
    xs.push_back(x);
    ys.push_back(5.0 * std::sin(x / 8.0));  // wiggly road
  }
  ReferencePath p(xs, ys);
  SpeedLimits lim{12.0, 2.5, 1.5, 3.0};
  SpeedProfile sp(p, lim, 3.0, 0.0);
  for (double s = 0.0; s <= p.length(); s += 0.2) {
    const double v = sp.speed(s);
    EXPECT_LE(v * v * std::abs(p.curvature(s)), lim.a_lat_max + 0.05) << "s=" << s;
  }
}

TEST(SpeedProfile, ShortPathGivesTriangle) {
  // can't reach cruise: peak^2 = 2 L a_acc a_dec / (a_acc + a_dec)
  SpeedLimits lim{30.0, 2.5, 2.0, 3.0};
  const double L = 20.0;
  SpeedProfile sp(straight(L), lim, 0.0, 0.0);
  double peak = 0.0;
  for (double v : sp.v_grid()) peak = std::max(peak, v);
  EXPECT_NEAR(peak, std::sqrt(2.0 * L * 2.0 * 3.0 / 5.0), 0.2);  // ~6.93 m/s
}

TEST(SpeedProfile, AccelFeedforwardSigns) {
  SpeedLimits lim{10.0, 2.5, 1.5, 3.0};
  SpeedProfile sp(straight(300.0), lim, 0.0, 0.0);
  EXPECT_NEAR(sp.accel(5.0), 1.5, 1e-9);    // ramping up
  EXPECT_NEAR(sp.accel(150.0), 0.0, 1e-9);  // cruising
  EXPECT_NEAR(sp.accel(295.0), -3.0, 1e-9); // braking to the goal
}

TEST(SpeedProfile, RejectsBadLimits) {
  EXPECT_THROW(SpeedProfile(straight(10.0), SpeedLimits{0.0, 2.5, 1.5, 3.0}), std::invalid_argument);
  EXPECT_THROW(SpeedProfile(straight(10.0), SpeedLimits{}, -1.0), std::invalid_argument);
}
