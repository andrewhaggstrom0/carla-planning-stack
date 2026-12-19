#include "carla_plan/control.hpp"

#include <algorithm>
#include <cmath>

#include "carla_plan/geometry.hpp"

namespace carla_plan {

StanleyOutput StanleyController::compute(const ReferencePath& path, double front_x, double front_y,
                                         double yaw, double v, double s_lo, double s_hi) const {
  StanleyOutput out;
  const Frenet f = path.to_frenet(front_x, front_y, s_lo, s_hi);
  out.s = f.s;
  out.cte = f.d;
  out.heading_err = wrap_angle(yaw - path.heading(f.s));
  out.delta = -out.heading_err - std::atan2(g_.k * f.d, g_.k_soft + std::abs(v));
  out.steer = std::clamp(out.delta / vp_.max_steer, -1.0, 1.0);
  return out;
}

double LongitudinalPid::step(double v_ref, double a_ref, double v, double dt) {
  if (v_ref < 0.05 && v < 0.5) {  // asked to stop and (almost) stopped: hold the brake
    integ_ = 0.0;
    return -1.0;
  }
  const double e = v_ref - v;
  const double integ_new = std::clamp(integ_ + g_.ki * e * dt, -g_.i_max, g_.i_max);
  const double u_try = g_.kff * a_ref + g_.kp * e + integ_new;
  const bool saturated_same_way = std::abs(u_try) > 1.0 && ((u_try > 0.0) == (e > 0.0));
  if (!saturated_same_way) integ_ = integ_new;  // anti-windup: freeze while pushing the limit
  return std::clamp(g_.kff * a_ref + g_.kp * e + integ_, -1.0, 1.0);
}

}  // namespace carla_plan
