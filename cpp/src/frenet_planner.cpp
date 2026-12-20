#include "carla_plan/frenet_planner.hpp"

#include <algorithm>
#include <cmath>

#include "carla_plan/geometry.hpp"

namespace carla_plan {

FrenetState cartesian_to_frenet_state(const ReferencePath& path, double x, double y, double yaw,
                                      double v, double a, double s_lo, double s_hi) {
  const Frenet f = path.to_frenet(x, y, s_lo, s_hi);
  const double dth = wrap_angle(yaw - path.heading(f.s));
  const double one_minus_kd = std::max(1e-3, 1.0 - path.curvature(f.s) * f.d);
  FrenetState st;
  st.s = f.s;
  st.d = f.d;
  st.s_d = v * std::cos(dth) / one_minus_kd;
  st.d_d = v * std::sin(dth);
  st.s_dd = a * std::cos(dth) / one_minus_kd;
  st.d_dd = a * std::sin(dth);
  return st;
}

namespace {

// Fill world pose, speed, accel and curvature for one trajectory's (t, s, d, s_d, d_d) samples.
void to_cartesian(const ReferencePath& path, const std::vector<double>& s_d,
                  const std::vector<double>& d_d, Trajectory& tr) {
  auto& pts = tr.points;
  const std::size_t n = pts.size();
  for (std::size_t i = 0; i < n; ++i) {
    auto& p = pts[i];
    const Eigen::Vector2d xy = path.to_cartesian(p.s, p.d);
    p.x = xy.x();
    p.y = xy.y();
    const double one_minus_kd = 1.0 - path.curvature(p.s) * p.d;
    const double vs = one_minus_kd * s_d[i];          // speed component along the path direction
    p.yaw = wrap_angle(path.heading(p.s) + std::atan2(d_d[i], vs));
    p.v = std::hypot(vs, d_d[i]);
  }
  for (std::size_t i = 0; i < n; ++i) {  // accel and curvature by central differences
    const std::size_t a = (i == 0) ? 0 : i - 1, b = (i + 1 == n) ? i : i + 1;
    if (a == b) continue;
    pts[i].a = (pts[b].v - pts[a].v) / (pts[b].t - pts[a].t);
    const double ds = std::hypot(pts[b].x - pts[a].x, pts[b].y - pts[a].y);
    pts[i].kappa = ds > 1e-3 ? wrap_angle(pts[b].yaw - pts[a].yaw) / ds
                             : (i > 0 ? pts[i - 1].kappa : 0.0);
  }
}

}  // namespace

std::vector<Trajectory> FrenetPlanner::generate(const ReferencePath& path, const FrenetState& st,
                                                double v_desired, double s_stop) const {
  const bool stop = std::isfinite(s_stop);
  std::vector<Trajectory> out;
  out.reserve(p_.d_targets.size() *
              p_.durations.size() *
              (p_.speed_deltas.size() + (stop ? p_.stop_durations.size() : 0)));
  const int n = static_cast<int>(std::round(p_.horizon / p_.dt)) + 1;

  auto build = [&](const PolyTrajectory& lon, double T, double T_lat, double v_target,
                   bool stopping, double d_target) {
    Trajectory tr;
    tr.d_target = d_target;
    tr.v_target = v_target;
    tr.T = T;
    tr.T_lat = T_lat;
    tr.stopping = stopping;
    tr.lat = quintic(st.d, st.d_d, st.d_dd, d_target, 0.0, 0.0, T_lat);
    tr.lon = lon;
    tr.points.resize(n);
    std::vector<double> s_d(n), d_d(n);
    for (int i = 0; i < n; ++i) {
      const double t = i * p_.dt;
      auto& p = tr.points[i];
      p.t = t;
      if (t <= T) {
        p.s = lon.x(t);
        s_d[i] = lon.dx(t);
      } else {  // hold the end state: cruising at v_target (0 if stopped)
        p.s = lon.x(T) + v_target * (t - T);
        s_d[i] = v_target;
      }
      if (t <= T_lat) {
        p.d = tr.lat.x(t);
        d_d[i] = tr.lat.dx(t);
      } else {  // settled at d_target
        p.d = d_target;
        d_d[i] = 0.0;
      }
    }
    to_cartesian(path, s_d, d_d, tr);
    out.push_back(std::move(tr));
  };

  for (double T : p_.durations) {
    for (double dv : p_.speed_deltas) {  // velocity keeping: quartic to a target speed
      const double v_target = std::max(0.0, v_desired + dv);
      const PolyTrajectory lon = quartic(st.s, st.s_d, st.s_dd, v_target, 0.0, T);
      for (double d_target : p_.d_targets) build(lon, T, T, v_target, false, d_target);
    }
  }
  if (stop) {
    for (double T : p_.stop_durations) {  // stopping: quintic to (s_stop, 0, 0)
      const PolyTrajectory lon = quintic(st.s, st.s_d, st.s_dd, s_stop, 0.0, 0.0, T);
      for (double T_lat : p_.durations)
        for (double d_target : p_.d_targets) build(lon, T, T_lat, 0.0, true, d_target);
    }
  }
  return out;
}

}  // namespace carla_plan
