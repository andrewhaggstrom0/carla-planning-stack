#include "carla_plan/trajectory_selection.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace carla_plan {

void Corridor::bounds(double sq, double& lo_out, double& hi_out) const {
  if (sq <= s.front()) { lo_out = lo.front(); hi_out = hi.front(); return; }
  if (sq >= s.back()) { lo_out = lo.back(); hi_out = hi.back(); return; }
  const auto it = std::upper_bound(s.begin(), s.end(), sq);
  const std::size_t k = static_cast<std::size_t>(it - s.begin());  // s[k-1] <= sq < s[k]
  const double w = (sq - s[k - 1]) / (s[k] - s[k - 1]);
  lo_out = lo[k - 1] + w * (lo[k] - lo[k - 1]);
  hi_out = hi[k - 1] + w * (hi[k] - hi[k - 1]);
}

Evaluation evaluate(const Trajectory& tr, double v_desired, double d_ref,
                    const FeasibilityLimits& lim, const CostWeights& w, double s_stop,
                    const std::vector<Prediction>& predictions, const CollisionParams& cp,
                    const Corridor& corridor) {
  Evaluation ev;
  const auto& pts = tr.points;
  const bool stop = std::isfinite(s_stop);
  const bool lanes = !corridor.empty();
  for (std::size_t i = 0; i < pts.size(); ++i) {
    const auto& p = pts[i];
    Reject r = Reject::None;
    double c_lo = lim.d_min, c_hi = lim.d_max;
    if (lanes) {  // the corridor can only narrow the global limits, never widen them
      corridor.bounds(p.s, c_lo, c_hi);
      c_lo = std::max(c_lo, lim.d_min);
      c_hi = std::min(c_hi, lim.d_max);
    }
    if (p.v > lim.v_max + 1e-6) {
      r = Reject::Speed;
    } else if (i > 0 && (p.a > lim.a_max + 1e-6 || p.a < lim.a_min - 1e-6)) {
      r = Reject::Accel;  // point 0's accel comes from the measured state, not the plan
    } else if (p.v > 0.5 && std::abs(p.kappa) > lim.kappa_max) {
      r = Reject::Curvature;  // curvature is meaningless when (nearly) stopped
    } else if (p.v * p.v * std::abs(p.kappa) > lim.a_lat_max + 1e-6) {
      r = Reject::LateralAccel;
    } else if (p.d < c_lo - 1e-6 || p.d > c_hi + 1e-6) {
      r = Reject::LateralBound;
    } else if (i > 0 && p.s < pts[i - 1].s - 1e-3) {
      r = Reject::Reverse;  // a stopping quintic squeezed into too short a T backs up
    } else if (stop && p.s > s_stop + 0.3) {
      r = Reject::PastStop;
    }
    if (r != Reject::None) {
      ev.reason = r;
      ev.bad_index = static_cast<int>(i);
      return ev;
    }
  }
  if (stop && !tr.stopping) {
    // a non-stopping plan must still be able to stop for the line after its horizon ends,
    // otherwise it is a plan that only looks safe because it ends too soon
    const auto& e = pts.back();
    const double brake = -lim.a_min;
    if (brake > 0.0 && e.s + e.v * e.v / (2.0 * brake) > s_stop + 0.3) {
      ev.reason = Reject::PastStop;
      ev.bad_index = static_cast<int>(pts.size()) - 1;
      return ev;
    }
  }
  // obstacles last: the most expensive check, only for kinematically valid candidates
  const CollisionResult col = check_collisions(tr, predictions, cp);
  ev.min_clearance = col.min_clearance;
  if (col.collides) {
    ev.reason = Reject::Collision;
    ev.bad_index = col.index;
    ev.obstacle_id = col.obstacle_id;
    return ev;
  }
  ev.feasible = true;
  ev.c_prox = col.cost;
  const double dd = tr.d_target - d_ref;
  const double dv = tr.stopping ? 0.0 : tr.v_target - v_desired;
  ev.c_lat = w.k_jerk * tr.lat.squared_jerk_integral() + w.k_time * tr.T_lat + w.k_offset * dd * dd;
  ev.c_lon = w.k_jerk * tr.lon.squared_jerk_integral() + w.k_time * tr.T + w.k_speed * dv * dv;
  ev.cost = w.k_lat * ev.c_lat + w.k_lon * ev.c_lon + w.k_proximity * ev.c_prox;
  return ev;
}

PlanResult plan(const FrenetPlanner& planner, const ReferencePath& path, const FrenetState& start,
                double v_desired, double d_ref, const FeasibilityLimits& lim, const CostWeights& w,
                double s_stop, const std::vector<Prediction>& predictions,
                const CollisionParams& cp, const Corridor& corridor) {
  PlanResult res;
  res.candidates = planner.generate(path, start, v_desired, s_stop);
  res.evals.reserve(res.candidates.size());
  double best_cost = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < res.candidates.size(); ++i) {
    res.evals.push_back(evaluate(res.candidates[i], v_desired, d_ref, lim, w, s_stop, predictions, cp, corridor));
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
