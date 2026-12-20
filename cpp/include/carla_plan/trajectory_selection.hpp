#pragma once

#include <limits>
#include <vector>

#include "carla_plan/collision.hpp"
#include "carla_plan/frenet_planner.hpp"
#include "carla_plan/prediction.hpp"

namespace carla_plan {

// Hard limits: a candidate violating any of them at any point is discarded.
struct FeasibilityLimits {
  double v_max = 12.0;      // m/s
  double a_max = 2.0;       // m/s^2 tangential acceleration
  double a_min = -4.0;      // m/s^2 tangential (braking is negative)
  double kappa_max = 0.2;   // 1/m, ~ the car's tightest turn
  double a_lat_max = 4.0;   // m/s^2, v^2 * |kappa| (hard limit; the speed profile plans 2.5)
  double d_min = -4.5;      // m, drivable corridor around the reference path
  double d_max = 4.5;
};

// Lane-aware lateral bounds that change along the route (Step 7): at route arc length s the
// planned d must stay within [lo(s), hi(s)] (linear interpolation, clamped at the ends).
// Empty = not used (only FeasibilityLimits::d_min / d_max apply).
struct Corridor {
  std::vector<double> s, lo, hi;
  bool empty() const { return s.empty(); }
  void bounds(double s_query, double& lo_out, double& hi_out) const;
};

// Werling-style cost: lateral and longitudinal parts, each = jerk + time + target-deviation terms,
// plus a proximity term for passing close to obstacles.
struct CostWeights {
  double k_jerk = 0.1;       // per (m/s^3)^2 * s, squared-jerk integral
  double k_time = 0.1;       // per s of maneuver duration T (favours finishing sooner)
  double k_offset = 1.0;     // per m^2 of (d_target - d_ref)^2
  double k_speed = 1.0;      // per (m/s)^2 of (v_target - v_desired)^2
  double k_lat = 1.0;        // weight of the lateral part
  double k_lon = 1.0;        // weight of the longitudinal part
  double k_proximity = 1.0;  // per m^2 * s of clearance below CollisionParams::soft_distance
};

enum class Reject { None = 0, Speed, Accel, Curvature, LateralAccel, LateralBound, Reverse, PastStop,
                    Collision };

struct Evaluation {
  bool feasible = false;
  Reject reason = Reject::None;
  int bad_index = -1;  // first point that violated a limit
  double cost = 0.0;
  double c_lat = 0.0, c_lon = 0.0;  // the two parts, before k_lat / k_lon weighting
  double c_prox = 0.0;              // proximity cost, before k_proximity weighting
  double min_clearance = std::numeric_limits<double>::infinity();  // m, to the nearest obstacle
  int obstacle_id = -1;             // obstacle hit (reason == Collision)
};

// s_stop (optional): no candidate may pass it, and a non-stopping candidate must still be able to
// brake for it after its horizon ends. Stopping candidates pay no speed-deviation cost.
// predictions (optional): obstacles on the same time grid; a candidate that comes within
// CollisionParams::safety_margin of one is rejected, closer than soft_distance pays k_proximity.
// corridor (optional): s-dependent lateral bounds; leaving them is Reject::LateralBound.
Evaluation evaluate(const Trajectory& tr, double v_desired, double d_ref,
                    const FeasibilityLimits& lim, const CostWeights& w,
                    double s_stop = std::numeric_limits<double>::quiet_NaN(),
                    const std::vector<Prediction>& predictions = {},
                    const CollisionParams& cp = {}, const Corridor& corridor = {});

struct PlanResult {
  std::vector<Trajectory> candidates;
  std::vector<Evaluation> evals;  // same order as candidates
  int best = -1;                  // index into candidates, -1 if none feasible
  int n_feasible = 0;
};

// Generate the lattice, evaluate every candidate, keep the cheapest feasible one.
PlanResult plan(const FrenetPlanner& planner, const ReferencePath& path, const FrenetState& start,
                double v_desired, double d_ref, const FeasibilityLimits& lim, const CostWeights& w,
                double s_stop = std::numeric_limits<double>::quiet_NaN(),
                const std::vector<Prediction>& predictions = {}, const CollisionParams& cp = {},
                const Corridor& corridor = {});

}  // namespace carla_plan
