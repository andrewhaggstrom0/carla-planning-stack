#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "carla_plan/mpc.hpp"
#include "carla_plan/reference_path.hpp"
#include "carla_plan/speed_profile.hpp"

using namespace carla_plan;
constexpr double kPi = 3.14159265358979323846;

namespace {
ReferencePath straight_x(double L = 300.0) {
  std::vector<double> xs, ys;
  for (double x = 0.0; x <= L; x += 5.0) { xs.push_back(x); ys.push_back(0.0); }
  return ReferencePath(xs, ys);
}
ReferencePath circle(double R, double deg) {
  std::vector<double> xs, ys;
  for (int i = 0; i <= static_cast<int>(deg); ++i) {
    const double th = kPi * i / 180.0;
    xs.push_back(R * std::cos(th));
    ys.push_back(R * std::sin(th));
  }
  return ReferencePath(xs, ys);
}

struct Bicycle { double xr, yr, th; };  // rear-axle state

struct Trace { std::vector<double> ey, delta; bool all_solved = true; double max_ms = 0.0; };

Trace run_closed_loop(const ReferencePath& path, Bicycle b, double v, double T, MpcController& c,
                      double dt = 0.05) {
  const double L = c.vehicle().wheelbase;
  double s_prev = 0.0;
  Trace tr;
  for (int i = 0; i < static_cast<int>(T / dt); ++i) {
    const auto out = c.compute(path, nullptr, b.xr, b.yr, b.th, v, s_prev - 5.0, s_prev + 20.0);
    s_prev = out.s;
    tr.ey.push_back(out.ey);
    tr.delta.push_back(out.delta);
    tr.all_solved = tr.all_solved && out.solved;
    tr.max_ms = std::max(tr.max_ms, out.solve_ms);
    b.xr += v * std::cos(b.th) * dt;
    b.yr += v * std::sin(b.th) * dt;
    b.th += v / L * std::tan(out.delta) * dt;
  }
  return tr;
}
}  // namespace

TEST(Mpc, OnPathStraightCommandsZero) {
  MpcController c({2.875, 1.22}, {});
  auto out = c.compute(straight_x(), nullptr, 10.0, 0.0, 0.0, 5.0, 0.0, 1e9);
  EXPECT_TRUE(out.solved);
  EXPECT_NEAR(out.delta, 0.0, 1e-4);
  ASSERT_EQ(static_cast<int>(out.pred_ey.size()), 15);
}

TEST(Mpc, SteersBackTowardPath) {
  MpcController left({2.875, 1.22}, {}), right({2.875, 1.22}, {});
  auto a = left.compute(straight_x(), nullptr, 10.0, 1.0, 0.0, 5.0, 0.0, 1e9);   // d = +1
  auto b = right.compute(straight_x(), nullptr, 10.0, -1.0, 0.0, 5.0, 0.0, 1e9); // d = -1
  EXPECT_LT(a.delta, 0.0);
  EXPECT_GT(b.delta, 0.0);
  EXPECT_NEAR(a.delta, -b.delta, 1e-4);
}

TEST(Mpc, RespectsSteerRateLimit) {
  MpcParams p;
  MpcController c({2.875, 1.22}, p);
  auto tr = run_closed_loop(straight_x(), {0.0, 3.0, 0.0}, 5.0, 4.0, c);
  double prev = 0.0;
  for (double d : tr.delta) {
    EXPECT_LE(std::abs(d - prev), p.max_steer_rate * p.ctrl_dt + 1e-4);
    prev = d;
  }
}

TEST(Mpc, ClosedLoopConvergesOnStraight) {
  MpcController c({2.875, 1.22}, {});
  auto tr = run_closed_loop(straight_x(), {0.0, 2.0, 0.0}, 5.0, 12.0, c);
  EXPECT_TRUE(tr.all_solved);
  EXPECT_LT(std::abs(tr.ey.back()), 0.01);
  EXPECT_GT(*std::min_element(tr.ey.begin(), tr.ey.end()), -0.1);  // no real overshoot
}

TEST(Mpc, ClosedLoopTracksCircleWithoutSteadyOffset) {
  const double R = 20.0;
  MpcController c({2.875, 1.22}, {});
  auto tr = run_closed_loop(circle(R, 270), {R, 0.0, kPi / 2}, 5.0, 12.0, c);
  EXPECT_TRUE(tr.all_solved);
  for (std::size_t i = tr.ey.size() / 2; i < tr.ey.size(); ++i) {
    EXPECT_LT(std::abs(tr.ey[i]), 0.05) << "i=" << i;
  }
}

TEST(Mpc, AnticipatesCurveBeforeReachingIt) {
  // straight 30 m then a right-hand (+y) arc: MPC should already steer toward +y before s = 30
  std::vector<double> xs, ys;
  for (double x = 0.0; x < 30.0; x += 1.0) { xs.push_back(x); ys.push_back(0.0); }
  for (int i = 0; i <= 90; ++i) {
    const double th = -kPi / 2 + kPi * i / 180.0;  // quarter circle radius 15 centred (30, 15)
    xs.push_back(30.0 + 15.0 * std::cos(th));
    ys.push_back(15.0 + 15.0 * std::sin(th));
  }
  ReferencePath path(xs, ys);
  MpcController c({2.875, 1.22}, {});
  auto out = c.compute(path, nullptr, 26.0, 0.0, 0.0, 6.0, 0.0, 1e9);  // 4 m before the arc
  // the plan turns in BEFORE the arc starts (k=5 -> 0.5 s ahead, still ~1 m short of s=30)...
  EXPECT_GT(out.deltas[5], 0.02);
  // ...and ends at the arc's steady steer atan(L / R)
  EXPECT_NEAR(out.deltas.back(), std::atan(2.875 / 15.0), 0.02);
}

TEST(Mpc, SolvesFast) {
  MpcController c({2.875, 1.22}, {});
  auto tr = run_closed_loop(straight_x(), {0.0, 1.0, 0.0}, 5.0, 3.0, c);
  EXPECT_LT(tr.max_ms, 20.0);  // budget per 50 ms tick
}

// Plant with understeer: the tires deliver delta - K_plant * a_lat, a_lat = v * yaw_rate.
TEST(Mpc, UndersteerGainRemovesSteadyCurveOffset) {
  const double R = 25.0, v = 8.0, K_plant = 0.011, L = 2.875, dt = 0.05;
  auto run = [&](double K_ctrl) {
    MpcParams p;
    p.understeer_gain = K_ctrl;
    MpcController c({L, 1.22}, p);
    auto path = circle(R, 359);
    Bicycle b{R, 0.0, kPi / 2};
    double s_prev = 0.0, yaw_rate = 0.0, worst = 0.0;
    for (int i = 0; i < static_cast<int>(14.0 / dt); ++i) {
      const auto out = c.compute(path, nullptr, b.xr, b.yr, b.th, v, s_prev - 5.0, s_prev + 20.0);
      s_prev = out.s;
      if (i * dt > 10.0) worst = std::max(worst, std::abs(out.ey));
      const double delta_eff = out.delta - K_plant * v * yaw_rate;
      yaw_rate = v / L * std::tan(delta_eff);
      // exact arc integration (forward Euler spirals outward at this speed and fakes an offset)
      const double th1 = b.th + yaw_rate * dt;
      if (std::abs(yaw_rate) > 1e-9) {
        b.xr += v / yaw_rate * (std::sin(th1) - std::sin(b.th));
        b.yr -= v / yaw_rate * (std::cos(th1) - std::cos(b.th));
      } else {
        b.xr += v * std::cos(b.th) * dt;
        b.yr += v * std::sin(b.th) * dt;
      }
      b.th = th1;
    }
    return worst;
  };
  const double without = run(0.0), with = run(K_plant);
  EXPECT_GT(without, 0.07);        // model mismatch -> car runs wide (~0.10 m here)
  EXPECT_LT(with, 0.01);           // matched feedforward removes it
}
