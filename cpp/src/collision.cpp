#include "carla_plan/collision.hpp"

#include <algorithm>
#include <cmath>

namespace carla_plan {

Footprint make_footprint(const CollisionParams& p) {
  Footprint fp;
  const int n = std::max(1, p.n_circles);
  const double seg = p.ego_length / n;  // each circle covers one length segment of the rectangle
  fp.radius = std::hypot(seg / 2.0, p.ego_width / 2.0);
  for (int k = 0; k < n; ++k)
    fp.offsets.push_back(p.rear_to_center - p.ego_length / 2.0 + seg * (k + 0.5));
  return fp;
}

double point_box_distance(double px, double py, double bx, double by, double byaw, double length,
                          double width) {
  const double c = std::cos(byaw), s = std::sin(byaw);
  const double dx = px - bx, dy = py - by;
  const double lx = c * dx + s * dy;   // point in the box frame
  const double ly = -s * dx + c * dy;
  const double ex = std::max(std::abs(lx) - length / 2.0, 0.0);
  const double ey = std::max(std::abs(ly) - width / 2.0, 0.0);
  return std::hypot(ex, ey);
}

double clearance(const Footprint& fp, double x, double y, double yaw, const PredictedPose& ob,
                 double ob_length, double ob_width) {
  const double c = std::cos(yaw), s = std::sin(yaw);
  double best = std::numeric_limits<double>::infinity();
  for (double off : fp.offsets) {
    const double d = point_box_distance(x + off * c, y + off * s, ob.x, ob.y, ob.yaw, ob_length,
                                        ob_width);
    best = std::min(best, d - fp.radius);
  }
  return best;
}

CollisionResult check_collisions(const Trajectory& tr, const std::vector<Prediction>& predictions,
                                 const CollisionParams& p) {
  CollisionResult res;
  if (predictions.empty()) return res;
  const Footprint fp = make_footprint(p);
  // broad phase: beyond this centre distance nothing can be within soft_distance
  const double ego_reach = std::max(std::abs(fp.offsets.front()), std::abs(fp.offsets.back())) + fp.radius;
  const auto& pts = tr.points;
  for (std::size_t i = 0; i < pts.size(); ++i) {
    const auto& q = pts[i];
    const double dt = i + 1 < pts.size() ? pts[i + 1].t - q.t : (i > 0 ? q.t - pts[i - 1].t : 0.0);
    for (const auto& pr : predictions) {
      if (i >= pr.poses.size()) continue;
      const auto& ob = pr.poses[i];
      const double ob_reach = 0.5 * std::hypot(pr.length, pr.width);
      if (std::hypot(ob.x - q.x, ob.y - q.y) > ego_reach + ob_reach + p.soft_distance) continue;
      const double c = clearance(fp, q.x, q.y, q.yaw, ob, pr.length, pr.width);
      if (c < res.min_clearance) res.min_clearance = c;
      if (c < p.safety_margin && !res.collides) {
        res.collides = true;
        res.index = static_cast<int>(i);
        res.obstacle_id = pr.id;
      }
      if (c < p.soft_distance) {
        const double g = p.soft_distance - std::max(c, 0.0);
        res.cost += g * g * dt;
      }
    }
  }
  return res;
}

}  // namespace carla_plan
