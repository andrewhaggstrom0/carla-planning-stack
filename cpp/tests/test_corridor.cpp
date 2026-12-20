#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "carla_plan/trajectory_selection.hpp"

using namespace carla_plan;

namespace {
ReferencePath straight_x(double L = 400.0) {
  std::vector<double> xs, ys;
  for (double x = 0.0; x <= L; x += 5.0) { xs.push_back(x); ys.push_back(0.0); }
  return ReferencePath(xs, ys);
}
FrenetState cruising(double s, double v) {
  FrenetState st;
  st.s = s;
  st.s_d = v;
  return st;
}
// our lane only (ego centre within +-0.7) until s = 60, then a same-direction lane opens on the left
Corridor left_lane_opens_at_60() {
  Corridor c;
  c.s = {0.0, 59.99, 60.0, 400.0};
  c.lo = {-0.7, -0.7, -4.2, -4.2};
  c.hi = {0.7, 0.7, 0.7, 0.7};
  return c;
}
const Trajectory& best(const PlanResult& r) { return r.candidates.at(static_cast<std::size_t>(r.best)); }
}  // namespace

TEST(Corridor, InterpolatesAndClamps) {
  Corridor c;
  c.s = {10.0, 20.0};
  c.lo = {-1.0, -3.0};
  c.hi = {1.0, 2.0};
  double lo = 0, hi = 0;
  c.bounds(15.0, lo, hi);
  EXPECT_NEAR(lo, -2.0, 1e-12);
  EXPECT_NEAR(hi, 1.5, 1e-12);
  c.bounds(0.0, lo, hi);    // before the first sample: first values
  EXPECT_NEAR(lo, -1.0, 1e-12);
  c.bounds(99.0, lo, hi);   // after the last: last values
  EXPECT_NEAR(hi, 2.0, 1e-12);
}

TEST(Corridor, EmptyCorridorChangesNothing) {
  FrenetPlanner planner(LatticeParams{});
  auto a = plan(planner, straight_x(), cruising(10, 8), 8.0, 0.0, {}, {});
  auto b = plan(planner, straight_x(), cruising(10, 8), 8.0, 0.0, {}, {}, NAN, {}, {}, Corridor{});
  EXPECT_EQ(a.best, b.best);
  EXPECT_EQ(a.n_feasible, b.n_feasible);
}

TEST(Corridor, NoLaneChangeBeforeTheLaneExists) {
  // asked to be in the left lane (d_ref = -3.5) but it only opens at s = 60: from s = 10 every
  // left-lane candidate leaves our lane too early and is rejected as LateralBound
  FrenetPlanner planner(LatticeParams{});
  auto r = plan(planner, straight_x(), cruising(10, 8), 8.0, -3.5, {}, {}, NAN, {}, {},
                left_lane_opens_at_60());
  ASSERT_GE(r.best, 0);
  EXPECT_EQ(best(r).d_target, 0.0);
  for (std::size_t i = 0; i < r.candidates.size(); ++i)
    if (r.candidates[i].d_target == -3.5) EXPECT_EQ(r.evals[i].reason, Reject::LateralBound);
}

TEST(Corridor, LaneChangeOnceTheLaneIsThere) {
  // from s = 55 the lateral move only crosses our lane line after s = 60: now it is allowed
  FrenetPlanner planner(LatticeParams{});
  auto r = plan(planner, straight_x(), cruising(55, 8), 8.0, -3.5, {}, {}, NAN, {}, {},
                left_lane_opens_at_60());
  ASSERT_GE(r.best, 0);
  EXPECT_EQ(best(r).d_target, -3.5);
}

TEST(Corridor, OvertakesABlockingCarOnlyIntoTheAllowedLane) {
  // parked car in our lane; same-direction lane on the left, nothing on the right
  FrenetPlanner planner(LatticeParams{});
  ObstacleState o;
  o.id = 1; o.x = 40; o.y = 0;
  Corridor c;
  c.s = {0.0, 400.0};
  c.lo = {-4.2, -4.2};
  c.hi = {0.7, 0.7};
  auto r = plan(planner, straight_x(), cruising(10, 8), 8.0, 0.0, {}, {}, NAN,
                {predict(o, PredictionParams{})}, {}, c);
  ASSERT_GE(r.best, 0);
  EXPECT_EQ(best(r).d_target, -3.5);
  for (std::size_t i = 0; i < r.candidates.size(); ++i)
    if (r.candidates[i].d_target > 0.7) EXPECT_EQ(r.evals[i].reason, Reject::LateralBound);
}
