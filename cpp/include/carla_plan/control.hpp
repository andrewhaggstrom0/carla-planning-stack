#pragma once

#include "carla_plan/reference_path.hpp"

namespace carla_plan {

struct VehicleParams {
  double wheelbase = 2.875;  // m, front-to-rear axle (read from CARLA physics at runtime)
  double max_steer = 1.22;   // rad, road-wheel angle at steer command = 1
};

// Front-axle Stanley. Sign convention: delta > 0 turns toward +normal (yaw increasing),
// which in CARLA is a right turn (matches VehicleControl.steer > 0).
// No curvature feedforward: with a front-axle reference the heading-error term already
// supplies the steady-state steer (atan(L / R_rear)); adding atan(L * kappa) double counts
// it and leaves a steady offset of (k_soft + v) * L / (k * R).
struct StanleyGains {
  double k = 1.0;       // cross-track gain [1/s]
  double k_soft = 1.0;  // m/s, keeps the correction bounded at low speed
};

struct StanleyOutput {
  double steer = 0.0;        // normalized command in [-1, 1]
  double delta = 0.0;        // road-wheel angle before saturation [rad]
  double cte = 0.0;          // front-axle Frenet d [m]
  double heading_err = 0.0;  // vehicle yaw - path heading [rad]
  double s = 0.0;            // front-axle Frenet s [m]
};

class StanleyController {
 public:
  StanleyController(VehicleParams vehicle, StanleyGains gains) : vp_(vehicle), g_(gains) {}
  StanleyOutput compute(const ReferencePath& path, double front_x, double front_y, double yaw,
                        double v, double s_lo, double s_hi) const;
  const VehicleParams& vehicle() const { return vp_; }
  const StanleyGains& gains() const { return g_; }

 private:
  VehicleParams vp_;
  StanleyGains g_;
};

struct PidGains {
  double kp = 0.5;    // per m/s of speed error
  double ki = 0.1;    // per m of accumulated error
  double kff = 0.15;  // per m/s^2 of planned acceleration
  double i_max = 0.5; // clamp on the integral's contribution
};

// Speed controller: u = kff * a_ref + kp * e + I, clamped to [-1, 1]; u > 0 throttle, u < 0 brake.
// Conditional integration (anti-windup): the integral freezes while u is saturated in the
// direction of the error. Holds full brake when asked to stop and nearly stopped.
class LongitudinalPid {
 public:
  explicit LongitudinalPid(PidGains gains) : g_(gains) {}
  double step(double v_ref, double a_ref, double v, double dt);
  void reset() { integ_ = 0.0; }
  double integral() const { return integ_; }

 private:
  PidGains g_;
  double integ_ = 0.0;
};

}  // namespace carla_plan
