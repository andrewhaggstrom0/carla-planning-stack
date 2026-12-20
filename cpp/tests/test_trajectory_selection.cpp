#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "carla_plan/frenet_planner.hpp"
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
const Trajectory& best(const PlanResult& r) { return r.candidates.at(static_cast<std::size_t>(r.best)); }
int count(const PlanResult& r, Reject why) {
  int n = 0;
  for (const auto& e : r.evals) n += (e.reason == why) ? 1 : 0;
  return n;
}
}  // namespace

TEST(Selection, EmptyRoadKeepsLaneAtDesiredSpeed) {
  FrenetPlanner planner(LatticeParams{});
  auto r = plan(planner, straight_x(), cruising(8.0), 8.0, 0.0, {}, {});
  ASSERT_GE(r.best, 0);
  EXPECT_EQ(r.n_feasible, 45);
  EXPECT_NEAR(best(r).d_target, 0.0, 1e-12);
  EXPECT_NEAR(best(r).v_target, 8.0, 1e-12);
  EXPECT_NEAR(best(r).T, 3.0, 1e-12);  // nothing to change: zero jerk, so the shortest T wins
}

TEST(Selection, RequestedLaneChangePicksTheGentlestOne) {
  // d_ref = 3.5 asks for the next lane; jerk ~ 720 D^2 / T^5 makes T = 5 s cheapest
  FrenetPlanner planner(LatticeParams{});
  auto r = plan(planner, straight_x(), cruising(8.0), 8.0, 3.5, {}, {});
  ASSERT_GE(r.best, 0);
  EXPECT_NEAR(best(r).d_target, 3.5, 1e-12);
  EXPECT_NEAR(best(r).T, 5.0, 1e-12);
  EXPECT_NEAR(best(r).v_target, 8.0, 1e-12);
}

TEST(Selection, OffsetCostsMoreThanCentred) {
  FrenetPlanner planner(LatticeParams{});
  auto st = cruising(8.0);
  auto trs = planner.generate(straight_x(), st, 8.0);
  double c0 = -1, c1 = -1;
  for (const auto& tr : trs) {
    if (tr.T != 4.0 || tr.v_target != 8.0) continue;
    if (tr.d_target == 0.0) c0 = evaluate(tr, 8.0, 0.0, {}, {}).cost;
    if (tr.d_target == 1.0) c1 = evaluate(tr, 8.0, 0.0, {}, {}).cost;
  }
  EXPECT_LT(c0, c1);
}

TEST(Selection, TightCurvatureLimitRejectsFastLaneChanges) {
  // at 8 m/s a 3 s lane change needs |kappa| ~ 0.035; 5 s needs ~ 0.013
  FrenetPlanner planner(LatticeParams{});
  FeasibilityLimits lim;
  lim.kappa_max = 0.02;
  auto r = plan(planner, straight_x(), cruising(8.0), 8.0, 3.5, lim, {});
  EXPECT_GT(count(r, Reject::Curvature), 0);
  ASSERT_GE(r.best, 0);
  EXPECT_NEAR(best(r).T, 5.0, 1e-12);
  for (std::size_t i = 0; i < r.candidates.size(); ++i) {
    const auto& c = r.candidates[i];
    if (std::abs(c.d_target) == 3.5 && c.T == 3.0) EXPECT_FALSE(r.evals[i].feasible);
  }
}

TEST(Selection, SpeedCapAndCorridorBoundsReject) {
  FrenetPlanner planner(LatticeParams{});
  FeasibilityLimits lim;
  lim.v_max = 9.0;
  lim.d_min = -2.0;  // no lane on the left
  auto r = plan(planner, straight_x(), cruising(8.0), 10.0, 0.0, lim, {});
  for (std::size_t i = 0; i < r.candidates.size(); ++i) {
    const auto& c = r.candidates[i];
    if (c.v_target > 9.0) EXPECT_EQ(r.evals[i].reason, Reject::Speed);
    if (c.v_target <= 9.0 && c.d_target == -3.5) EXPECT_EQ(r.evals[i].reason, Reject::LateralBound);
  }
  ASSERT_GE(r.best, 0);
  EXPECT_LE(best(r).v_target, 9.0);
  EXPECT_GT(best(r).d_target, -2.0);
}

TEST(Selection, NoFeasibleCandidateGivesMinusOne) {
  FrenetPlanner planner(LatticeParams{});
  FeasibilityLimits lim;
  lim.v_max = 1.0;  // already going 8 m/s: nothing can satisfy this
  auto r = plan(planner, straight_x(), cruising(8.0), 8.0, 0.0, lim, {});
  EXPECT_EQ(r.best, -1);
  EXPECT_EQ(r.n_feasible, 0);
}

TEST(Selection, HardBrakingIsRejectedByAccelLimit) {
  // desired speed drops from 8 to 0: v_target 0 within 3 s needs ~ -4 m/s^2 peak -> reject at a_min=-3
  FrenetPlanner planner(LatticeParams{});
  FeasibilityLimits lim;
  lim.a_min = -3.0;
  auto r = plan(planner, straight_x(), cruising(8.0), 0.0, 0.0, lim, {});
  bool saw_accel_reject = false;
  for (std::size_t i = 0; i < r.candidates.size(); ++i) {
    const auto& c = r.candidates[i];
    if (c.v_target == 0.0 && c.T == 3.0) {
      EXPECT_EQ(r.evals[i].reason, Reject::Accel);
      saw_accel_reject = true;
    }
  }
  EXPECT_TRUE(saw_accel_reject);
}

TEST(Stopping, StopsExactlyAtTheStopLineAndNeverPassesIt) {
  // goal 30 m ahead at 8 m/s: keeping speed would overrun it; the planner must stop on the line
  FrenetPlanner planner(LatticeParams{});
  const double s_stop = 40.0;  // car at s = 10
  auto r = plan(planner, straight_x(), cruising(8.0), 8.0, 0.0, {}, {}, s_stop);
  ASSERT_GE(r.best, 0);
  const auto& b = best(r);
  EXPECT_TRUE(b.stopping);
  EXPECT_NEAR(b.d_target, 0.0, 1e-12);
  EXPECT_NEAR(b.lon.x(b.T), s_stop, 1e-6);  // the maneuver ends ON the line...
  EXPECT_NEAR(b.lon.dx(b.T), 0.0, 1e-6);    // ...at rest (may finish after the 5 s horizon)
  for (const auto& p : b.points) EXPECT_LE(p.s, s_stop + 1e-6);
  for (std::size_t i = 0; i < r.candidates.size(); ++i)  // full-speed keepers all overrun
    if (!r.candidates[i].stopping && r.candidates[i].v_target == 8.0)
      EXPECT_EQ(r.evals[i].reason, Reject::PastStop);
}

TEST(Stopping, AddsStopCandidatesPerLateralTargetStopDurationAndLateralDuration) {
  FrenetPlanner planner(LatticeParams{});
  auto with = planner.generate(straight_x(), cruising(8.0), 8.0, 60.0);
  auto without = planner.generate(straight_x(), cruising(8.0), 8.0);
  EXPECT_EQ(with.size(), without.size() + 5u * 6u * 3u);
}

TEST(Stopping, TooCloseToStopComfortablyIsRejectedNotReversed) {
  // 8 m/s and the line 5 m ahead: every stop needs > 4 m/s^2 or backs up -> nothing feasible
  FrenetPlanner planner(LatticeParams{});
  auto r = plan(planner, straight_x(), cruising(8.0), 8.0, 0.0, {}, {}, 15.0);
  EXPECT_EQ(r.best, -1);
}

TEST(Stopping, LateralCorrectionIsNotStretchedOverTheLongStop) {
  // 0.3 m off the path, stopping 30 m ahead: the stop takes ~7 s but the lateral return should not
  FrenetPlanner planner(LatticeParams{});
  FrenetState st = cruising(8.0);
  st.d = 0.3;
  auto r = plan(planner, straight_x(), st, 8.0, 0.0, {}, {}, 40.0);
  ASSERT_GE(r.best, 0);
  const auto& b = best(r);
  EXPECT_TRUE(b.stopping);
  EXPECT_GT(b.T, 5.0);                  // gentle stop...
  EXPECT_LE(b.T_lat, 5.0 + 1e-12);      // ...but a normal-length lateral maneuver
  EXPECT_NEAR(b.points[50].d, 0.0, 1e-9);  // back on the path by the end of the 5 s horizon
}
