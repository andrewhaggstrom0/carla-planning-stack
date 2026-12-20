#pragma once

#include <limits>
#include <vector>

#include "carla_plan/polynomial.hpp"
#include "carla_plan/reference_path.hpp"

namespace carla_plan {

// Vehicle state in the Frenet frame of a ReferencePath. Time derivatives (not s-derivatives):
// this is the high-speed formulation where d(t) and s(t) are planned independently.
// (At a crawl, d(t) can ask for sideways moves the car cannot make; the curvature check rejects them.)
struct FrenetState {
  double s = 0.0, s_d = 0.0, s_dd = 0.0;  // arc length, speed along path, accel along path
  double d = 0.0, d_d = 0.0, d_dd = 0.0;  // lateral offset (+ toward path normal), its rates
};

struct TrajectoryPoint {
  double t = 0.0;
  double s = 0.0, d = 0.0;
  double x = 0.0, y = 0.0, yaw = 0.0;  // world pose
  double kappa = 0.0;                  // curvature of the driven curve [1/m]
  double v = 0.0, a = 0.0;             // speed and tangential accel along the driven curve
};

struct Trajectory {
  double d_target = 0.0, v_target = 0.0, T = 0.0;  // the lattice sample that produced it
  double T_lat = 0.0;                               // lateral duration (== T unless stopping)
  bool stopping = false;                            // s(t) is a quintic that stops at s_stop
  PolyTrajectory lat, lon;                          // d(t) on [0, T_lat], s(t) on [0, T]
  std::vector<TrajectoryPoint> points;              // sampled every dt over the full horizon
};

struct LatticeParams {
  std::vector<double> d_targets{-3.5, -1.0, 0.0, 1.0, 3.5};  // m, absolute offsets from the path
  std::vector<double> durations{3.0, 4.0, 5.0};             // s, time to reach the target
  std::vector<double> speed_deltas{-3.0, -1.5, 0.0};        // m/s added to the desired speed
  std::vector<double> stop_durations{3.0, 4.0, 5.0, 6.0, 7.0, 8.0};  // s, stopping maneuvers
                                    // (a quintic that must END at the line needs longer T than a
                                    //  speed change to stay comfortable; T > horizon is fine)
  double horizon = 5.0;                                     // s, every trajectory spans this long
  double dt = 0.1;                                          // s between points
};

// Frenet state of a vehicle at (x, y, yaw) moving at speed v with tangential accel a.
// Second derivatives ignore path-curvature-rate terms (fine for replanning from measurements).
FrenetState cartesian_to_frenet_state(const ReferencePath& path, double x, double y, double yaw,
                                      double v, double a, double s_lo, double s_hi);

class FrenetPlanner {
 public:
  explicit FrenetPlanner(LatticeParams params) : p_(std::move(params)) {}

  // One trajectory per (d_target, duration, speed target). Each starts exactly at `start`;
  // after its duration T it holds d = d_target and v = v_target to the end of the horizon.
  // If s_stop is finite, also one STOPPING trajectory per (d_target, stop duration, lateral
  // duration): a quintic s(t) that arrives at s_stop with zero speed and acceleration, then stays
  // there. Its lateral quintic uses the normal `durations`, NOT the (long) stop duration: tied to a
  // 7 s stop, every replan would restart a 7 s lateral move and the car would barely correct.
  std::vector<Trajectory> generate(const ReferencePath& path, const FrenetState& start,
                                   double v_desired,
                                   double s_stop = std::numeric_limits<double>::quiet_NaN()) const;

  const LatticeParams& params() const { return p_; }

 private:
  LatticeParams p_;
};

}  // namespace carla_plan
