#pragma once

#include <cstddef>
#include <vector>

namespace carla_plan {

// Natural cubic spline y(x) through (x_i, y_i). x must be strictly increasing.
// Queries outside [x_front, x_back] are clamped to the end points.
class CubicSpline1D {
 public:
  CubicSpline1D() = default;
  CubicSpline1D(std::vector<double> x, std::vector<double> y);

  double eval(double t) const;  // y(t)
  double d1(double t) const;    // dy/dx
  double d2(double t) const;    // d2y/dx2

  double x_min() const { return x_.front(); }
  double x_max() const { return x_.back(); }
  std::size_t size() const { return x_.size(); }

 private:
  // Returns segment index i with x_[i] <= t <= x_[i+1], and writes the clamped t.
  std::size_t segment(double& t) const;

  std::vector<double> x_, y_, m_;  // m_ = second derivatives at knots
};

}  // namespace carla_plan
