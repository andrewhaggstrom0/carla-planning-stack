#include "carla_plan/reference_path.hpp"

#include <cmath>
#include <stdexcept>

namespace carla_plan {

ReferencePath::ReferencePath(const std::vector<double>& xs, const std::vector<double>& ys) {
  if (xs.size() != ys.size()) {
    throw std::invalid_argument("ReferencePath: xs and ys must be the same length");
  }
  constexpr double kMinStep = 1e-3;  // drop near-duplicate points (zero-length segments)
  std::vector<double> px, py;
  for (std::size_t i = 0; i < xs.size(); ++i) {
    if (px.empty() || std::hypot(xs[i] - px.back(), ys[i] - py.back()) > kMinStep) {
      px.push_back(xs[i]);
      py.push_back(ys[i]);
    }
  }
  if (px.size() < 2) {
    throw std::invalid_argument("ReferencePath: need >= 2 distinct points");
  }

  s_.assign(px.size(), 0.0);  // cumulative chord length approximates arc length
  for (std::size_t i = 1; i < px.size(); ++i) {
    s_[i] = s_[i - 1] + std::hypot(px[i] - px[i - 1], py[i] - py[i - 1]);
  }
  sx_ = CubicSpline1D(s_, px);
  sy_ = CubicSpline1D(s_, py);
}

Eigen::Vector2d ReferencePath::position(double s) const {
  return {sx_.eval(s), sy_.eval(s)};
}

Eigen::Vector2d ReferencePath::tangent(double s) const {
  Eigen::Vector2d t(sx_.d1(s), sy_.d1(s));
  return t.normalized();
}

double ReferencePath::heading(double s) const {
  return std::atan2(sy_.d1(s), sx_.d1(s));
}

double ReferencePath::curvature(double s) const {
  const double dx = sx_.d1(s), dy = sy_.d1(s);
  const double ddx = sx_.d2(s), ddy = sy_.d2(s);
  const double denom = std::pow(dx * dx + dy * dy, 1.5);
  return denom > 1e-12 ? (dx * ddy - dy * ddx) / denom : 0.0;
}

}  // namespace carla_plan
