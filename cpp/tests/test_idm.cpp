#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>

#include "carla_plan/idm.hpp"

using namespace carla_plan;
static const double kInf = std::numeric_limits<double>::infinity();

TEST(Idm, FreeRoadAccelerates) {
    IdmParams p;
    EXPECT_NEAR(idm_accel(5.0, 0.0, kInf, p), p.a * (1.0 - std::pow(0.5, 4.0)), 1e-9);
}

TEST(Idm, ZeroAccelAtDesiredSpeed) {
    IdmParams p;
    EXPECT_NEAR(idm_accel(p.v0, 0.0, kInf, p), 0.0, 1e-9);
}

TEST(Idm, ZeroAccelAtEquilibriumGap) {
    IdmParams p;
    const double v = 6.0;
    const double gap = (p.s0 + v * p.T) / std::sqrt(1.0 - std::pow(v / p.v0, p.delta));
    EXPECT_NEAR(idm_accel(v, v, gap, p), 0.0, 1e-9);
}

TEST(Idm, ClosingOnStoppedCarBrakesHardAndClamps) {
    IdmParams p;
    EXPECT_LT(idm_accel(10.0, 0.0, 20.0, p), -p.b);
    EXPECT_DOUBLE_EQ(idm_accel(10.0, 0.0, 3.0, p), p.a_min);
}

TEST(Idm, StopsBehindStoppedCarAtStandstillGap) {
    IdmParams p;
    const auto r = idm_rollout(0.0, 8.0, {60.0}, {0.0}, 40.0, 0.05, p);
    double min_gap = kInf;
    for (std::size_t k = 0; k < r.s.size(); ++k) {
        min_gap = std::min(min_gap, 60.0 - r.s[k]);
        EXPECT_GE(r.v[k], 0.0);
        if (k) EXPECT_GE(r.s[k], r.s[k - 1]);   // never reverses
    }
    EXPECT_LT(r.v.back(), 0.1);
    EXPECT_GT(min_gap, p.s0 - 0.2);
    EXPECT_LT(60.0 - r.s.back(), p.s0 + 1.0);
}

TEST(Idm, ConvergesBehindSlowerLead) {
    IdmParams p;
    const double dt = 0.1, vl = 5.0;
    std::vector<double> ls, lv;
    for (int k = 0; k <= 600; ++k) { ls.push_back(30.0 + vl * k * dt); lv.push_back(vl); }
    const auto r = idm_rollout(0.0, 8.0, ls, lv, 60.0, dt, p);
    const double gap_eq = (p.s0 + vl * p.T) / std::sqrt(1.0 - std::pow(vl / p.v0, p.delta));
    EXPECT_NEAR(r.v.back(), vl, 0.1);
    EXPECT_NEAR(ls.back() - r.s.back(), gap_eq, 0.5);
}

TEST(Idm, InvalidArgumentsThrow) {
    IdmParams p;
    EXPECT_THROW(idm_rollout(0.0, 5.0, {10.0, 11.0}, {0.0}, 5.0, 0.1, p), std::invalid_argument);
    EXPECT_THROW(idm_rollout(0.0, 5.0, {}, {}, 5.0, 0.0, p), std::invalid_argument);
    EXPECT_THROW(idm_rollout(0.0, 5.0, {}, {}, -1.0, 0.1, p), std::invalid_argument);
}
