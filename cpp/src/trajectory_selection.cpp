#include "carla_plan/trajectory_selection.hpp"

#include <cmath>
#include <limits>

namespace carla_plan {

Evaluation evaluate(const Trajectory& tr, double v_desired, double d_ref,
                    const FeasibilityLimits& lim, const CostWeights& w) {
  Evaluation ev;
  const auto& pts = tr.points;
  for (std::size_t i = 0; i < pts.size(); ++i) {
    const auto& p = pts[i];
    Reject r = Reject::None;
    if (p.v > lim.v_max + 1e-6) {
      r = Reject::Speed;
    } else if (i > 0 && (p.a > lim.a_max + 1e-6 || p.a < lim.a_min - 1e-6)) {
      r = Reject::Accel;  // point 0's accel comes from the measured state, not the plan
    } else if (p.v > 0.5 && std::abs(p.kappa) > lim.kappa_max) {
      r = Reject::Curvature;  // curvature is meaningless when (nearly) stopped
    } else if (p.v * p.v * std::abs(p.kappa) > lim.a_lat_max + 1e-6) {
      r = Reject::LateralAccel;
    } else if (p.d < lim.d_min - 1e-6 || p.d > lim.d_max + 1e-6) {
      r = Reject::LateralBound;
    }
    if (r != Reject::None) {
      ev.reason = r;
      ev.bad_index = static_cast<int>(i);
      return ev;
    }
  }
  ev.feasible = true;
  const double dd = tr.d_target - d_ref, dv = tr.v_target - v_desired;
  ev.c_lat = w.k_jerk * tr.lat.squared_jerk_integral() + w.k_time * tr.T + w.k_offset * dd * dd;
  ev.c_lon = w.k_jerk * tr.lon.squared_jerk_integral() + w.k_time * tr.T + w.k_speed * dv * dv;
  ev.cost = w.k_lat * ev.c_lat + w.k_lon * ev.c_lon;
  return ev;
}

PlanResult plan(const FrenetPlanner& planner, const ReferencePath& path, const FrenetState& start,
                double v_desired, double d_ref, const FeasibilityLimits& lim, const CostWeights& w) {
  PlanResult res;
  res.candidates = planner.generate(path, start, v_desired);
  res.evals.reserve(res.candidates.size());
  double best_cost = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < res.candidates.size(); ++i) {
    res.evals.push_back(evaluate(res.candidates[i], v_desired, d_ref, lim, w));
    const auto& ev = res.evals.back();
    if (!ev.feasible) continue;
    ++res.n_feasible;
    if (ev.cost < best_cost) {
      best_cost = ev.cost;
      res.best = static_cast<int>(i);
    }
  }
  return res;
}

}  // namespace carla_plan
