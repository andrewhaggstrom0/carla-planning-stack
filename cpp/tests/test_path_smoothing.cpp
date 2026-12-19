#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "carla_plan/path_smoothing.hpp"
#include "carla_plan/reference_path.hpp"

using namespace carla_plan;
constexpr double kPi = 3.14159265358979323846;

namespace {
double max_abs_curvature(const Polyline& p) {
  ReferencePath path(p.first, p.second);
  double m = 0.0;
  for (double s = 0.0; s <= path.length(); s += 0.25) m = std::max(m, std::abs(path.curvature(s)));
  return m;
}
Polyline lane_change_step() {  // y=0 up to x=50, y=3.5 from x=52 (jump over 2 m)
  Polyline p;
  for (double x = 0.0; x <= 50.0; x += 2.0) { p.first.push_back(x); p.second.push_back(0.0); }
  for (double x = 52.0; x <= 100.0; x += 2.0) { p.first.push_back(x); p.second.push_back(3.5); }
  return p;
}
}  // namespace

TEST(Resample, UniformSpacingAndEndpoints) {
  auto r = resample_polyline({0, 10, 10}, {0, 0, 10}, 1.0);
  ASSERT_EQ(r.first.size(), 21u);
  for (std::size_t i = 1; i < r.first.size(); ++i) {
    const double ds = std::hypot(r.first[i] - r.first[i - 1], r.second[i] - r.second[i - 1]);
    EXPECT_NEAR(ds, 1.0, 1e-9);
  }
  EXPECT_NEAR(r.first.back(), 10.0, 1e-12);
  EXPECT_NEAR(r.second.back(), 10.0, 1e-12);
}

TEST(Smooth, StraightLineUnchanged) {  // second differences of a line are zero
  auto s = smooth_polyline({0, 30, 60}, {0, 15, 30}, 8.0, 1.0);
  for (std::size_t i = 0; i < s.first.size(); ++i) EXPECT_NEAR(s.second[i], 0.5 * s.first[i], 1e-6);
}

TEST(Smooth, EndpointsPinned) {
  auto p = lane_change_step();
  auto s = smooth_polyline(p.first, p.second, 6.0, 1.0);
  EXPECT_NEAR(s.first.front(), 0.0, 1e-4);
  EXPECT_NEAR(s.second.front(), 0.0, 1e-4);
  EXPECT_NEAR(s.first.back(), 100.0, 1e-4);
  EXPECT_NEAR(s.second.back(), 3.5, 1e-4);
}

TEST(Smooth, ZeroLengthIsJustResample) {
  auto p = lane_change_step();
  auto r = resample_polyline(p.first, p.second, 1.0);
  auto s = smooth_polyline(p.first, p.second, 0.0, 1.0);
  ASSERT_EQ(r.first.size(), s.first.size());
  for (std::size_t i = 0; i < r.first.size(); ++i) EXPECT_NEAR(r.second[i], s.second[i], 1e-12);
}

TEST(Smooth, LaneChangeGetsGentlerWithLittleOvershoot) {
  auto p = lane_change_step();
  const double k_raw = max_abs_curvature(resample_polyline(p.first, p.second, 1.0));
  auto s3 = smooth_polyline(p.first, p.second, 3.0, 1.0);
  auto s8 = smooth_polyline(p.first, p.second, 8.0, 1.0);
  const double k3 = max_abs_curvature(s3), k8 = max_abs_curvature(s8);
  EXPECT_LT(k3, 0.5 * k_raw);
  EXPECT_LT(k8, k3);
  for (double y : s8.second) {  // small ringing allowed, never close to the next lane over
    EXPECT_GE(y, -0.2);
    EXPECT_LE(y, 3.7);
  }
}

TEST(Smooth, CircleDoesNotShrink) {  // the bug in the first smoother: ~1.4 m inward at L=6, R=25
  const double R = 25.0;
  std::vector<double> xs, ys;
  for (int i = 0; i <= 90; ++i) {  // half circle, 2-degree spacing (~0.87 m)
    const double th = kPi * i / 90.0;
    xs.push_back(R * std::cos(th));
    ys.push_back(R * std::sin(th));
  }
  auto s = smooth_polyline(xs, ys, 6.0, 1.0);
  const std::size_t n = s.first.size();
  // middle third: the free-slope pinned ends dip ~0.5 m inward, the interior ~0.08 m (= L^4/R^3)
  for (std::size_t i = n / 3; i < 2 * n / 3; ++i) {
    EXPECT_NEAR(std::hypot(s.first[i], s.second[i]), R, 0.12) << "i=" << i;
  }
}
