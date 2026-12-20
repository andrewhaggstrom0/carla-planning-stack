#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "carla_plan/collision.hpp"
#include "carla_plan/trajectory_selection.hpp"

using namespace carla_plan;

namespace {
ReferencePath straight_x(double L = 400.0) {
  std::vector<double> xs, ys;
  for (double x = 0.0; x <= L; x += 5.0) { xs.push_back(x); ys.push_back(0.0); }
  return ReferencePath(xs, ys);
}
FrenetState cruising(double v) {
  FrenetState st;
  st.s = 10.0;
  st.s_d = v;
  return st;
}
Prediction obstacle(double x, double y, double yaw, double v, int id = 1) {
  ObstacleState o;
  o.id = id; o.x = x; o.y = y; o.yaw = yaw; o.v = v;
  return predict(o, PredictionParams{});  // CTRV with zero yaw rate = straight line
}
// the lattice candidate with this lateral target that keeps 8 m/s over 3 s
const Trajectory& keeper(const PlanResult& r, double d, std::size_t* idx = nullptr) {
  for (std::size_t i = 0; i < r.candidates.size(); ++i) {
    const auto& c = r.candidates[i];
    if (!c.stopping && c.d_target == d && c.T == 3.0 && c.v_target == 8.0) {
      if (idx) *idx = i;
      return c;
    }
  }
  throw std::runtime_error("candidate not found");
}
}  // namespace

TEST(Footprint, CirclesCoverTheWholeRectangle) {
  const CollisionParams p;
  const Footprint fp = make_footprint(p);
  ASSERT_EQ(fp.offsets.size(), 3u);
  // every point of the body rectangle (rear axle at the origin, heading +x) is inside some circle
  const double x0 = p.rear_to_center - p.ego_length / 2, x1 = p.rear_to_center + p.ego_length / 2;
  for (double x = x0; x <= x1 + 1e-9; x += 0.05)
    for (double y = -p.ego_width / 2; y <= p.ego_width / 2 + 1e-9; y += 0.05) {
      double best = 1e9;
      for (double off : fp.offsets) best = std::min(best, std::hypot(x - off, y));
      EXPECT_LE(best, fp.radius + 1e-9);
    }
}

TEST(Footprint, PointBoxDistance) {
  // 4 x 2 box at the origin rotated 90 deg: it extends +-1 in x and +-2 in y
  EXPECT_NEAR(point_box_distance(0, 0, 0, 0, M_PI / 2, 4, 2), 0.0, 1e-12);   // inside
  EXPECT_NEAR(point_box_distance(3, 0, 0, 0, M_PI / 2, 4, 2), 2.0, 1e-12);   // beside the long side
  EXPECT_NEAR(point_box_distance(0, 5, 0, 0, M_PI / 2, 4, 2), 3.0, 1e-12);   // beyond the short side
  EXPECT_NEAR(point_box_distance(4, 6, 0, 0, M_PI / 2, 4, 2), 5.0, 1e-12);   // corner: 3-4-5
}

TEST(Collision, NoPredictionsMeansNoEffect) {
  FrenetPlanner planner(LatticeParams{});
  auto a = plan(planner, straight_x(), cruising(8.0), 8.0, 0.0, {}, {});
  auto b = plan(planner, straight_x(), cruising(8.0), 8.0, 0.0, {}, {}, NAN, {}, {});
  EXPECT_EQ(a.best, b.best);
  EXPECT_EQ(a.n_feasible, b.n_feasible);
}

TEST(Collision, StraightIntoAStoppedCarIsRejectedAtTheRightTime) {
  // ego rear axle at s=10, 8 m/s; parked car centred at x=40. Contact when the ego's front
  // (rear + 1.389 + 2.45) reaches the car's rear (40 - 2.25): rear axle ~33.9 m -> t ~ 3.0 s
  FrenetPlanner planner(LatticeParams{});
  auto r = plan(planner, straight_x(), cruising(8.0), 8.0, 0.0, {}, {}, NAN, {obstacle(40, 0, 0, 0)});
  std::size_t i = 0;
  keeper(r, 0.0, &i);
  EXPECT_EQ(r.evals[i].reason, Reject::Collision);
  EXPECT_EQ(r.evals[i].obstacle_id, 1);
  EXPECT_GE(r.evals[i].bad_index, 26);  // first hit within 2.6..3.1 s (margin 0.3 m)
  EXPECT_LE(r.evals[i].bad_index, 31);
}

TEST(Collision, CarInTheNextLaneIsPassedWithProximityCost) {
  // car right beside us, 3.5 m to the side, same speed: gap = 3.5 - 1.0 (its half width) - circle radius
  FrenetPlanner planner(LatticeParams{});
  auto r = plan(planner, straight_x(), cruising(8.0), 8.0, 0.0, {}, {}, NAN, {obstacle(10.0 + 1.389, 3.5, 0, 8.0)});
  std::size_t i = 0;
  keeper(r, 0.0, &i);
  const auto& e = r.evals[i];
  EXPECT_TRUE(e.feasible);
  EXPECT_NEAR(e.min_clearance, 3.5 - 1.0 - make_footprint(CollisionParams{}).radius, 1e-6);
  EXPECT_GT(e.c_prox, 0.0);  // 1.17 m < soft_distance 2.0
}

TEST(Collision, CarPullingAwayIsNotAThreat) {
  FrenetPlanner planner(LatticeParams{});
  auto r = plan(planner, straight_x(), cruising(8.0), 8.0, 0.0, {}, {}, NAN, {obstacle(25, 0, 0, 12.0)});
  std::size_t i = 0;
  keeper(r, 0.0, &i);
  EXPECT_TRUE(r.evals[i].feasible);
  EXPECT_EQ(r.candidates[static_cast<std::size_t>(r.best)].d_target, 0.0);
}

TEST(Collision, PlannerSwervesAroundABlockingCar) {
  FrenetPlanner planner(LatticeParams{});
  auto r = plan(planner, straight_x(), cruising(8.0), 8.0, 0.0, {}, {}, NAN, {obstacle(40, 0, 0, 0)});
  ASSERT_GE(r.best, 0);
  EXPECT_EQ(std::abs(r.candidates[static_cast<std::size_t>(r.best)].d_target), 3.5);
  EXPECT_TRUE(r.evals[static_cast<std::size_t>(r.best)].feasible);
}

TEST(Collision, ProximityCostPicksTheSideWithMoreRoom) {
  // the blocking car sits 0.8 m toward +d: both +3.5 and -3.5 get past, -3.5 with far more room
  FrenetPlanner planner(LatticeParams{});
  auto r = plan(planner, straight_x(), cruising(8.0), 8.0, 0.0, {}, {}, NAN, {obstacle(40, 0.8, 0, 0)});
  ASSERT_GE(r.best, 0);
  EXPECT_EQ(r.candidates[static_cast<std::size_t>(r.best)].d_target, -3.5);
}

TEST(Collision, StopsBehindABlockingCarWhenThereIsNoRoomToPass) {
  // corridor too narrow to pass, stop line set just behind the car: the planner must stop for it
  FrenetPlanner planner(LatticeParams{});
  FeasibilityLimits lim;
  lim.d_min = -0.5;
  lim.d_max = 0.5;
  const double s_stop = 40.0 - 2.25 - 1.389 - 2.45 - 1.0;  // rear axle 1 m short of contact
  auto r = plan(planner, straight_x(), cruising(8.0), 8.0, 0.0, lim, {}, s_stop, {obstacle(40, 0, 0, 0)});
  ASSERT_GE(r.best, 0);
  EXPECT_TRUE(r.candidates[static_cast<std::size_t>(r.best)].stopping);
}
