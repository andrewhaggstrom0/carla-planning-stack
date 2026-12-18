#pragma once

#include <Eigen/Core>
#include <vector>

#include "carla_plan/spline.hpp"

namespace carla_plan {

// Smooth 2D path x(s), y(s) parameterized by (approximate) arc length s.
// Frame: whatever frame the input points are in (CARLA world: x forward, y RIGHT).
// heading(s) = atan2(dy/ds, dx/ds); curvature > 0 means turning toward +y.
class ReferencePath {
 public:
  ReferencePath(const std::vector<double>& xs, const std::vector<double>& ys);

  double length() const { return s_.back(); }
  Eigen::Vector2d position(double s) const;
  Eigen::Vector2d tangent(double s) const;  // unit vector along the path
  double heading(double s) const;
  double curvature(double s) const;
  const std::vector<double>& s_knots() const { return s_; }

 private:
  std::vector<double> s_;
  CubicSpline1D sx_, sy_;
};

}  // namespace carla_plan
