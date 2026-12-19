#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "carla_plan/control.hpp"
#include "carla_plan/reference_path.hpp"

using namespace carla_plan;
constexpr double kPi = 3.14159265358979323846;

namespace {
ReferencePath straight_x(double L = 200.0) {
  std::vector<double> xs, ys;
  for (double x = 0.0; x <= L; x += 5.0) { xs.push_back(x); ys.push_back(0.0); }
  return ReferencePath(xs, ys);
}

// Kinematic bicycle, state at the rear axle; Stanley sees the front axle.
struct Bicycle {
  double xr, yr, th;
};

std::vector<double> run_closed_loop(const ReferencePath& path, Bicycle b, double v, double T,
                                    const StanleyController& c, double dt = 0.05) {
  const double L = c.vehicle().wheelbase;
  double s_prev = 0.0;
  std::vector<double> cte;
  for (int i = 0; i < static_cast<int>(T / dt); ++i) {
    const double fx = b.xr + L * std::cos(b.th), fy = b.yr + L * std::sin(b.th);
    const auto out = c.compute(path, fx, fy, b.th, v, s_prev - 5.0, s_prev + 20.0);
    s_prev = out.s;
    cte.push_back(out.cte);
    const double delta = out.steer * c.vehicle().max_steer;
    b.xr += v * std::cos(b.th) * dt;
    b.yr += v * std::sin(b.th) * dt;
    b.th += v / L * std::tan(delta) * dt;
  }
  return cte;
}
}  // namespace

TEST(Stanley, SteersBackTowardPath) {
  StanleyController c({2.875, 1.22}, {1.0, 1.0});
  auto path = straight_x();
  auto left_of = c.compute(path, 5.0, 1.0, 0.0, 5.0, 0.0, 1e9);   // d = +1 (+y side)
  auto right_of = c.compute(path, 5.0, -1.0, 0.0, 5.0, 0.0, 1e9); // d = -1
  EXPECT_NEAR(left_of.cte, 1.0, 1e-9);
  EXPECT_LT(left_of.steer, 0.0);   // steer toward -y
  EXPECT_GT(right_of.steer, 0.0);  // steer toward +y
  EXPECT_NEAR(left_of.steer, -right_of.steer, 1e-12);
}

TEST(Stanley, CorrectsHeadingError) {
  StanleyController c({2.875, 1.22}, {1.0, 1.0});
  auto out = c.compute(straight_x(), 5.0, 0.0, 0.2, 5.0, 0.0, 1e9);  // on path, yawed +0.2 rad
  EXPECT_NEAR(out.heading_err, 0.2, 1e-9);
  EXPECT_NEAR(out.delta, -0.2, 1e-9);
}

TEST(Stanley, SaturatesAtFullLock) {
  StanleyController c({2.875, 1.22}, {1.0, 1.0});
  auto out = c.compute(straight_x(), 5.0, 0.0, 3.0, 5.0, 0.0, 1e9);  // facing almost backwards
  EXPECT_NEAR(out.steer, -1.0, 1e-12);
}

TEST(Stanley, ClosedLoopConvergesOnStraight) {
  StanleyController c({2.875, 1.22}, {1.0, 1.0});
  auto cte = run_closed_loop(straight_x(), {0.0, 2.0, 0.0}, 5.0, 12.0, c);
  EXPECT_LT(std::abs(cte.back()), 0.01);
  EXPECT_GT(*std::min_element(cte.begin(), cte.end()), -0.1);  // no real overshoot to the other side
}

TEST(Stanley, ClosedLoopTracksCircleWithoutSteadyOffset) {
  const double R = 20.0;
  std::vector<double> xs, ys;
  for (int i = 0; i <= 270; ++i) {
    const double th = kPi * i / 180.0;
    xs.push_back(R * std::cos(th));
    ys.push_back(R * std::sin(th));
  }
  ReferencePath path(xs, ys);
  StanleyController c({2.875, 1.22}, {1.0, 1.0});
  // rear axle at (R, -L) heading +y -> front axle starts at the path start (R, 0)
  auto cte = run_closed_loop(path, {R, -2.875, kPi / 2}, 5.0, 12.0, c);
  for (std::size_t i = cte.size() / 2; i < cte.size(); ++i) {
    EXPECT_LT(std::abs(cte[i]), 0.1) << "i=" << i;  // with atan(L*kappa) feedforward this sits near 0.8 m
  }
}

TEST(Pid, ReachesTargetWithoutOvershoot) {
  LongitudinalPid pid({0.5, 0.1, 0.15, 0.5});
  double v = 0.0, v_max = 0.0;
  const double dt = 0.05;
  for (int i = 0; i < static_cast<int>(10.0 / dt); ++i) {  // plant: dv/dt = 3u - 0.1v
    const double u = pid.step(5.0, 0.0, v, dt);
    EXPECT_LE(std::abs(u), 1.0);
    v += (3.0 * u - 0.1 * v) * dt;
    v_max = std::max(v_max, v);
  }
  EXPECT_NEAR(v, 5.0, 0.1);
  EXPECT_LT(v_max, 5.25);
}

TEST(Pid, HoldsBrakeWhenStopped) {
  LongitudinalPid pid({0.5, 0.1, 0.15, 0.5});
  EXPECT_DOUBLE_EQ(pid.step(0.0, 0.0, 0.2, 0.05), -1.0);
  EXPECT_DOUBLE_EQ(pid.integral(), 0.0);
}

TEST(Pid, AntiWindupFreezesIntegralAtSaturation) {
  LongitudinalPid pid({0.5, 0.1, 0.15, 0.5});
  for (int i = 0; i < 200; ++i) pid.step(20.0, 0.0, 0.0, 0.05);  // huge error, output pinned at +1
  EXPECT_DOUBLE_EQ(pid.integral(), 0.0);
}
