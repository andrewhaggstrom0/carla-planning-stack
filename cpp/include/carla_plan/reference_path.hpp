#pragma once

#include <Eigen/Core>
#include <limits>
#include <vector>

#include "carla_plan/spline.hpp"

namespace carla_plan {

struct Frenet {
  double s;  // arc length along the path
  double d;  // signed lateral offset; d > 0 on the side normal(s) points to
};

// Smooth 2D path x(s), y(s) parameterized by (approximate) arc length s.
// Frame: whatever frame the input points are in (CARLA world: x forward, y RIGHT).
// heading(s) = atan2(dy/ds, dx/ds); curvature > 0 means turning toward +y.
// normal(s) = tangent rotated +90 deg (toward +y for heading 0), so in CARLA
// d > 0 means RIGHT of the path.
class ReferencePath {
 public:
  ReferencePath(const std::vector<double>& xs, const std::vector<double>& ys);

  double length() const { return s_.back(); }
  Eigen::Vector2d position(double s) const;
  Eigen::Vector2d tangent(double s) const;
  Eigen::Vector2d normal(double s) const;
  double heading(double s) const;
  double curvature(double s) const;
  const std::vector<double>& s_knots() const { return s_; }

  // Closest-point arc length for (x, y), searching only s in [s_lo, s_hi].
  double project(double x, double y, double s_lo = 0.0,
                 double s_hi = std::numeric_limits<double>::infinity()) const;

  Frenet to_frenet(double x, double y, double s_lo = 0.0,
                   double s_hi = std::numeric_limits<double>::infinity()) const;
  Eigen::Vector2d to_cartesian(double s, double d) const;

 private:
  std::vector<double> s_;
  CubicSpline1D sx_, sy_;
};

}  // namespace carla_plan
