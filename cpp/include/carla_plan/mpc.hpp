#pragma once

#include <vector>

#include "carla_plan/control.hpp"
#include "carla_plan/reference_path.hpp"
#include "carla_plan/speed_profile.hpp"

namespace carla_plan {

// Lateral MPC on a path-relative error model at the REAR axle (kinematic bicycle):
//   state x = [e_y, e_psi]  (Frenet d and heading error),  input u = delta (road-wheel angle)
//   e_y'   = v * e_psi
//   e_psi' = v/L * tan(delta) - v*kappa  ~=  (v * c / L) * (delta - delta_ff),
//   delta_ff = atan(L*kappa) + K*v^2*kappa,  c = 1 + (L*kappa)^2   (linearized around the feedforward;
//   K = understeer gradient: real tires need extra steer proportional to lateral acceleration)
// Discretized with zero-order hold; QP solved with OSQP every call.
//   min  sum_k x_k' Q x_k  +  r_delta * (delta_k - delta_ff_k)^2  +  r_rate * (delta_k - delta_{k-1})^2
//   s.t. dynamics, |delta| <= max_steer, |delta_k - delta_{k-1}| <= max_steer_rate * dt
// Sign convention matches StanleyController: delta > 0 turns toward +normal (yaw increasing).
struct MpcParams {
  int horizon = 15;              // steps
  double dt = 0.1;               // s per prediction step (horizon covers 1.5 s)
  double ctrl_dt = 0.05;         // s between calls (limits the first step's steer change)
  double q_ey = 1.0;             // per m^2 lateral error
  double q_epsi = 1.0;           // per rad^2 heading error
  double q_terminal = 5.0;       // multiplier on the last state's cost
  double r_delta = 0.5;          // per rad^2 deviation from feedforward steer
  double r_rate = 20.0;          // per rad^2 steer change between steps
  double max_steer_rate = 1.0;   // rad/s road-wheel angle
  double v_min = 1.0;            // m/s floor for the model (B ~ v vanishes at standstill)
  double understeer_gain = 0.0;  // K [rad per m/s^2]: extra steer K * v^2 * kappa (fit from logs)
};

struct MpcOutput {
  double steer = 0.0;       // normalized command in [-1, 1]
  double delta = 0.0;       // first optimal road-wheel angle [rad]
  double ey = 0.0;          // rear-axle Frenet d [m]
  double epsi = 0.0;        // yaw - path heading [rad]
  double s = 0.0;           // rear-axle Frenet s [m]
  bool solved = false;      // false -> fell back to feedforward + previous command
  double solve_ms = 0.0;
  std::vector<double> deltas;    // planned road-wheel angles over the horizon
  std::vector<double> pred_ey;   // predicted lateral error over the horizon
};

class MpcController {
 public:
  MpcController(VehicleParams vehicle, MpcParams params) : vp_(vehicle), p_(params) {}

  // prof may be null: then the current speed is held over the horizon.
  MpcOutput compute(const ReferencePath& path, const SpeedProfile* prof, double rear_x,
                    double rear_y, double yaw, double v, double s_lo, double s_hi);

  void reset() { prev_delta_ = 0.0; }
  const VehicleParams& vehicle() const { return vp_; }
  const MpcParams& params() const { return p_; }

 private:
  VehicleParams vp_;
  MpcParams p_;
  double prev_delta_ = 0.0;
};

}  // namespace carla_plan
