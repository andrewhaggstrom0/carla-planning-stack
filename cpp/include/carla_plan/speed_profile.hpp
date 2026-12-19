#pragma once

#include <vector>

#include "carla_plan/reference_path.hpp"

namespace carla_plan {

struct SpeedLimits {
  double v_max = 8.33;      // m/s cruise cap
  double a_lat_max = 2.5;   // m/s^2 lateral (comfort ~2-3)
  double a_accel = 1.5;     // m/s^2 max longitudinal acceleration
  double a_decel = 3.0;     // m/s^2 max comfortable braking (positive number)
};

// Time-optimal speed along a path under lateral, acceleration and braking limits:
//   v_lim(s) = min(v_max, sqrt(a_lat_max / |kappa(s)|)), then a forward accel pass from
//   v_start and a backward braking pass to v_end. Sampled every ~ds, linearly interpolated.
class SpeedProfile {
 public:
  SpeedProfile(const ReferencePath& path, const SpeedLimits& limits,
               double v_start = 0.0, double v_end = 0.0, double ds = 0.5);

  double speed(double s) const;  // target speed [m/s], s clamped to [0, length]
  double accel(double s) const;  // planned dv/dt [m/s^2] on the segment containing s
  const std::vector<double>& s_grid() const { return s_; }
  const std::vector<double>& v_grid() const { return v_; }

 private:
  std::size_t index(double s) const;
  std::vector<double> s_, v_;
  double h_ = 0.0;
};

}  // namespace carla_plan
