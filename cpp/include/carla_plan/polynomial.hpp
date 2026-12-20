#pragma once

#include <array>

namespace carla_plan {

// 1D polynomial trajectory x(t) = c0 + c1 t + ... + c5 t^5 on t in [0, T].
// Built by quintic() (both ends fully specified: lateral moves) or quartic() (end position free:
// longitudinal speed changes). Queries outside [0, T] evaluate the polynomial as-is; callers decide
// what happens after T (the Frenet planner holds the end state).
class PolyTrajectory {
 public:
  PolyTrajectory() = default;
  PolyTrajectory(const std::array<double, 6>& c, double T) : c_(c), T_(T) {}

  double x(double t) const;      // position
  double dx(double t) const;     // velocity
  double ddx(double t) const;    // acceleration
  double dddx(double t) const;   // jerk
  double duration() const { return T_; }
  const std::array<double, 6>& coeffs() const { return c_; }

  // integral of jerk^2 over [0, T], closed form (comfort cost)
  double squared_jerk_integral() const;

 private:
  std::array<double, 6> c_{};
  double T_ = 0.0;
};

// Minimum-jerk move between two fully specified states (position, velocity, acceleration).
PolyTrajectory quintic(double x0, double v0, double a0, double x1, double v1, double a1, double T);

// Minimum-jerk speed change: start state plus end velocity/acceleration; end position is free.
PolyTrajectory quartic(double x0, double v0, double a0, double v1, double a1, double T);

}  // namespace carla_plan
