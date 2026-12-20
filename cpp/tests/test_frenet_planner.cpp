#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include "carla_plan/frenet_planner.hpp"
#include "carla_plan/reference_path.hpp"

using namespace carla_plan;
constexpr double kPi = 3.14159265358979323846;

namespace {
ReferencePath straight_x(double L = 300.0) {
  std::vector<double> xs, ys;
  for (double x = 0.0; x <= L; x += 5.0) { xs.push_back(x); ys.push_back(0.0); }
  return ReferencePath(xs, ys);
}
ReferencePath circle(double R) {  // counter-clockwise, normal points toward the centre
  std::vector<double> xs, ys;
  for (int i = 0; i <= 300; ++i) {
    const double th = kPi * i / 180.0;
    xs.push_back(R * std::cos(th));
    ys.push_back(R * std::sin(th));
  }
  return ReferencePath(xs, ys);
}
const Trajectory& find(const std::vector<Trajectory>& trs, double d, double T, double v) {
  for (const auto& tr : trs)
    if (std::abs(tr.d_target - d) < 1e-9 && std::abs(tr.T - T) < 1e-9 && std::abs(tr.v_target - v) < 1e-9)
      return tr;
  throw std::runtime_error("candidate not found");
}
}  // namespace

TEST(FrenetPlanner, GeneratesFullLattice) {
  FrenetPlanner planner(LatticeParams{});
  FrenetState st;
  st.s = 10.0;
  st.s_d = 8.0;
  auto trs = planner.generate(straight_x(), st, 8.0);
  EXPECT_EQ(trs.size(), 5u * 3u * 3u);
  for (const auto& tr : trs) EXPECT_EQ(tr.points.size(), 51u);  // 5 s at 0.1 s
}

TEST(FrenetPlanner, EveryCandidateStartsAtTheCurrentState) {
  FrenetPlanner planner(LatticeParams{});
  FrenetState st{20.0, 7.0, 0.5, 0.8, -0.3, 0.1};
  for (const auto& tr : planner.generate(straight_x(), st, 8.0)) {
    EXPECT_NEAR(tr.points[0].s, 20.0, 1e-12);
    EXPECT_NEAR(tr.points[0].d, 0.8, 1e-12);
    EXPECT_NEAR(tr.lat.dx(0), -0.3, 1e-12);
    EXPECT_NEAR(tr.lon.dx(0), 7.0, 1e-12);
    EXPECT_NEAR(tr.points[0].x, 20.0, 1e-9);  // straight along x: x = s, y = d
    EXPECT_NEAR(tr.points[0].y, 0.8, 1e-9);
  }
}

TEST(FrenetPlanner, KeepLaneOnStraightIsAStraightLine) {
  FrenetPlanner planner(LatticeParams{});
  FrenetState st;
  st.s = 10.0;
  st.s_d = 8.0;
  const auto& tr = find(planner.generate(straight_x(), st, 8.0), 0.0, 4.0, 8.0);
  for (const auto& p : tr.points) {
    EXPECT_NEAR(p.y, 0.0, 1e-9);
    EXPECT_NEAR(p.yaw, 0.0, 1e-9);
    EXPECT_NEAR(p.kappa, 0.0, 1e-6);
    EXPECT_NEAR(p.v, 8.0, 1e-9);
  }
  EXPECT_NEAR(tr.points.back().x, 10.0 + 8.0 * 5.0, 1e-9);
}

TEST(FrenetPlanner, LaneChangeShapeAndHold) {
  FrenetPlanner planner(LatticeParams{});
  FrenetState st;
  st.s = 10.0;
  st.s_d = 8.0;
  const auto& tr = find(planner.generate(straight_x(), st, 8.0), 3.5, 4.0, 8.0);
  const auto& mid = tr.points[20];  // t = 2 s, the steepest point of the move
  EXPECT_NEAR(mid.y, 1.75, 1e-9);
  EXPECT_NEAR(mid.yaw, std::atan2(15.0 / 8.0 * 3.5 / 4.0, 8.0), 1e-9);  // heading = atan(d_dot / s_dot)
  for (std::size_t i = 41; i < tr.points.size(); ++i) {                // after T = 4 s: held
    EXPECT_NEAR(tr.points[i].y, 3.5, 1e-9);
    EXPECT_NEAR(tr.points[i].v, 8.0, 1e-9);
  }
}

TEST(FrenetPlanner, OffsetOnCircleHasTighterRadiusAndSlowerSpeed) {
  // d = +2 on a CCW circle of R = 20 is the inner lane: radius 18, speed scaled by (1 - kappa d)
  const double R = 20.0;
  auto path = circle(R);
  LatticeParams lp;
  lp.d_targets = {0.0, 2.0};
  FrenetPlanner planner(lp);
  FrenetState st;
  st.s = 20.0;
  st.s_d = 6.0;
  st.d = 2.0;
  const auto& tr = find(planner.generate(path, st, 6.0), 2.0, 4.0, 6.0);
  for (std::size_t i = 5; i + 5 < tr.points.size(); ++i) {
    EXPECT_NEAR(tr.points[i].kappa, 1.0 / (R - 2.0), 2e-3) << "i=" << i;
    EXPECT_NEAR(tr.points[i].v, 6.0 * (R - 2.0) / R, 1e-3) << "i=" << i;
    EXPECT_NEAR(std::hypot(tr.points[i].x, tr.points[i].y), R - 2.0, 1e-3);
  }
}

TEST(FrenetPlanner, SpeedTargetsAreClampedAtZero) {
  FrenetPlanner planner(LatticeParams{});
  FrenetState st;
  st.s_d = 1.0;
  for (const auto& tr : planner.generate(straight_x(), st, 1.0)) EXPECT_GE(tr.v_target, 0.0);
}

TEST(FrenetState, FromCartesianOnCircle) {
  const double R = 20.0;
  auto path = circle(R);
  // car on the inner offset d = 1.5 at angle 0.5 rad, heading tangent, speed 6
  const double th = 0.5, r = R - 1.5;
  auto st = cartesian_to_frenet_state(path, r * std::cos(th), r * std::sin(th), th + kPi / 2, 6.0,
                                      0.0, 0.0, 1e9);
  EXPECT_NEAR(st.s, R * th, 1e-3);
  EXPECT_NEAR(st.d, 1.5, 1e-3);
  EXPECT_NEAR(st.d_d, 0.0, 1e-3);
  EXPECT_NEAR(st.s_d, 6.0 / (1.0 - 1.5 / R), 1e-3);  // inner lane covers more path-s per metre
}
