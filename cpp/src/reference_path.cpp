#include "carla_plan/reference_path.hpp"

#include <algorithm>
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

Eigen::Vector2d ReferencePath::normal(double s) const {
  const Eigen::Vector2d t = tangent(s);
  return {-t.y(), t.x()};
}

double ReferencePath::project(double x, double y, double s_lo, double s_hi) const {
  s_lo = std::max(0.0, s_lo);
  s_hi = std::min(length(), s_hi);
  if (s_hi < s_lo) s_hi = s_lo;
  const Eigen::Vector2d q(x, y);

  // 1) coarse: nearest knot inside the window (fall back to window midpoint)
  double best_s = 0.5 * (s_lo + s_hi);
  double best_d2 = (position(best_s) - q).squaredNorm();
  for (double sk : s_) {
    if (sk < s_lo || sk > s_hi) continue;
    const double d2 = (position(sk) - q).squaredNorm();
    if (d2 < best_d2) { best_d2 = d2; best_s = sk; }
  }

  // 2) Newton on f(s) = (p(s) - q) . p'(s) = 0, kept inside the window
  double s = best_s;
  for (int it = 0; it < 15; ++it) {
    const Eigen::Vector2d p = position(s) - q;
    const Eigen::Vector2d d1(sx_.d1(s), sy_.d1(s));
    const Eigen::Vector2d d2(sx_.d2(s), sy_.d2(s));
    const double f = p.dot(d1);
    const double fp = d1.squaredNorm() + p.dot(d2);
    if (fp <= 1e-9) break;  // point beyond the centre of curvature; keep coarse answer
    const double step = f / fp;
    s = std::clamp(s - step, s_lo, s_hi);
    if (std::abs(step) < 1e-10) break;
  }
  return s;
}

Frenet ReferencePath::to_frenet(double x, double y, double s_lo, double s_hi) const {
  const double s = project(x, y, s_lo, s_hi);
  const Eigen::Vector2d offset = Eigen::Vector2d(x, y) - position(s);
  return {s, offset.dot(normal(s))};
}

Eigen::Vector2d ReferencePath::to_cartesian(double s, double d) const {
  return position(s) + d * normal(s);
}

}  // namespace carla_plan
