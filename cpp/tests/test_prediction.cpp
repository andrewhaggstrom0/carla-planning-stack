#include <gtest/gtest.h>

#include <cmath>

#include "carla_plan/frenet_planner.hpp"
#include "carla_plan/prediction.hpp"

using namespace carla_plan;

namespace {
ObstacleState car(double x, double y, double yaw, double v, double yaw_rate = 0.0) {
  ObstacleState o;
  o.id = 7;
  o.x = x; o.y = y; o.yaw = yaw; o.v = v; o.yaw_rate = yaw_rate;
  return o;
}
PredictionParams params(MotionModel m, double decay = 0.0, double align = 0.0) {
  PredictionParams p;
  p.model = m;
  p.yaw_rate_decay = decay;  // the exact-CTRV tests use the classic constant turn rate
  p.lane_align = align;
  return p;
}
}  // namespace

TEST(Prediction, UsesThePlannerTimeGrid) {
  // every trajectory point at time t must have an obstacle pose at the same t
  const LatticeParams lp;
  const auto pr = predict(car(0, 0, 0, 10), params(MotionModel::ConstantVelocity));
  ASSERT_EQ(pr.poses.size(), static_cast<std::size_t>(std::round(lp.horizon / lp.dt)) + 1);
  for (std::size_t i = 0; i < pr.poses.size(); ++i) EXPECT_NEAR(pr.poses[i].t, i * lp.dt, 1e-12);
  EXPECT_EQ(pr.id, 7);
  EXPECT_DOUBLE_EQ(pr.length, 4.5);
}

TEST(Prediction, ConstantVelocityIsAStraightLine) {
  const auto pr = predict(car(1, 2, M_PI / 2, 10, 0.5), params(MotionModel::ConstantVelocity));
  const auto& e = pr.poses.back();  // t = 5 s; the yaw rate is ignored by this model
  EXPECT_NEAR(e.x, 1.0, 1e-9);
  EXPECT_NEAR(e.y, 52.0, 1e-9);
  EXPECT_NEAR(e.yaw, M_PI / 2, 1e-12);
}

TEST(Prediction, StationaryObstacleStaysPut) {
  for (auto m : {MotionModel::ConstantVelocity, MotionModel::CTRV}) {
    const auto pr = predict(car(3, 4, 0.3, 0.0, 0.2), params(m));
    for (const auto& q : pr.poses) {
      EXPECT_NEAR(q.x, 3.0, 1e-12);
      EXPECT_NEAR(q.y, 4.0, 1e-12);
    }
  }
}

TEST(Prediction, CtrvFollowsACircle) {
  // 5 m/s at 0.5 rad/s -> radius 10 m, centre 10 m to the +y side (positive turn rate)
  const auto pr = predict(car(0, 0, 0, 5.0, 0.5), params(MotionModel::CTRV));
  for (const auto& q : pr.poses) {
    EXPECT_NEAR(std::hypot(q.x - 0.0, q.y - 10.0), 10.0, 1e-9);
    // arc length travelled = v t, heading turned = w t
    EXPECT_NEAR(std::cos(q.yaw), std::cos(0.5 * q.t), 1e-9);
    EXPECT_NEAR(std::sin(q.yaw), std::sin(0.5 * q.t), 1e-9);
  }
}

TEST(Prediction, CtrvWithTinyYawRateMatchesConstantVelocity) {
  const auto a = predict(car(5, -2, 0.7, 8.0, 1e-6), params(MotionModel::CTRV));
  const auto b = predict(car(5, -2, 0.7, 8.0, 0.0), params(MotionModel::ConstantVelocity));
  for (std::size_t i = 0; i < a.poses.size(); ++i) {
    EXPECT_NEAR(a.poses[i].x, b.poses[i].x, 1e-4);
    EXPECT_NEAR(a.poses[i].y, b.poses[i].y, 1e-4);
  }
}

TEST(Prediction, CtrvClampsNoisyYawRate) {
  // 3 rad/s is noise (or a spin); clamped to 1 rad/s it is a 5 m radius at 5 m/s
  const auto pr = predict(car(0, 0, 0, 5.0, 3.0), params(MotionModel::CTRV));
  for (const auto& q : pr.poses) EXPECT_NEAR(std::hypot(q.x, q.y - 5.0), 5.0, 1e-9);
}

TEST(Prediction, DecayingTurnStopsTurning) {
  // 5 m/s, 0.3 rad/s, tau 1 s: heading turns by at most w * tau = 0.3 rad; classic CTRV circles back
  const auto pr = predict(car(0, 0, 0, 5.0, 0.3), params(MotionModel::CTRV, 1.0));
  const auto classic = predict(car(0, 0, 0, 5.0, 0.3), params(MotionModel::CTRV));
  EXPECT_NEAR(pr.poses.back().yaw, 0.3 * (1.0 - std::exp(-5.0)), 1e-4);
  for (std::size_t i = 1; i < pr.poses.size(); ++i)  // speed preserved along the path
    EXPECT_NEAR(std::hypot(pr.poses[i].x - pr.poses[i - 1].x, pr.poses[i].y - pr.poses[i - 1].y), 0.5, 1e-3);
  EXPECT_GT(pr.poses.back().x, 22.0);
  EXPECT_LT(classic.poses.back().x, 17.0);
}

TEST(Prediction, LaneChangeEndsParallelToTheLane) {
  // merging: heading 0.3 rad off a lane along +x, turning further at 0.3 rad/s. Pulled to the lane
  // heading it ends parallel to it after a bounded sideways move (classic CTRV: ~15 m sideways)
  auto o = car(0, 0, 0.3, 5.0, 0.3);
  o.lane_yaw = 0.0;
  const auto pr = predict(o, params(MotionModel::CTRV, 1.0, 1.0));
  EXPECT_NEAR(pr.poses.back().yaw, 0.0, 0.05);
  EXPECT_LT(pr.poses.back().y, 4.0);
  EXPECT_NEAR(pr.poses.back().y - pr.poses[pr.poses.size() - 11].y, 0.0, 0.3);  // last second ~parallel
}

TEST(Prediction, DefaultsDecayAndAlign) {
  auto o = car(0, 0, 0.3, 5.0, 0.0);
  o.lane_yaw = 0.0;
  const auto pr = predict(o, PredictionParams{});
  EXPECT_NEAR(pr.poses.back().yaw, 0.0, 0.05);           // aligns even with no measured turn rate
  const auto walker = predict(car(0, 0, 0.3, 1.5, 0.0), PredictionParams{});
  EXPECT_NEAR(walker.poses.back().yaw, 0.3, 1e-12);       // no lane: unchanged straight line
}

TEST(Prediction, PredictAllKeepsOrderAndIds) {
  std::vector<ObstacleState> obs{car(0, 0, 0, 1), car(10, 0, 0, 2)};
  obs[1].id = 42;
  const auto prs = predict_all(obs, params(MotionModel::CTRV));
  ASSERT_EQ(prs.size(), 2u);
  EXPECT_EQ(prs[0].id, 7);
  EXPECT_EQ(prs[1].id, 42);
  EXPECT_NEAR(prs[1].poses.back().x, 20.0, 1e-9);
}
