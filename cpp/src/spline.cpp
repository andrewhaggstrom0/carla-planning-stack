#include "carla_plan/spline.hpp"

#include <algorithm>
#include <stdexcept>

namespace carla_plan {

CubicSpline1D::CubicSpline1D(std::vector<double> x, std::vector<double> y)
    : x_(std::move(x)), y_(std::move(y)) {
  const std::size_t n = x_.size();
  if (n < 2 || y_.size() != n) {
    throw std::invalid_argument("CubicSpline1D: need >= 2 points and equal-length x, y");
  }
  for (std::size_t i = 0; i + 1 < n; ++i) {
    if (!(x_[i + 1] > x_[i])) {
      throw std::invalid_argument("CubicSpline1D: x must be strictly increasing");
    }
  }

  m_.assign(n, 0.0);  // natural boundary: m_0 = m_{n-1} = 0
  if (n == 2) return;  // straight line

  // Interior equations i = 1..n-2:
  //   h_{i-1} m_{i-1} + 2(h_{i-1}+h_i) m_i + h_i m_{i+1}
  //     = 6 [ (y_{i+1}-y_i)/h_i - (y_i-y_{i-1})/h_{i-1} ]
  const std::size_t k = n - 2;
  std::vector<double> sub(k), diag(k), sup(k), rhs(k);
  for (std::size_t j = 0; j < k; ++j) {
    const std::size_t i = j + 1;
    const double h0 = x_[i] - x_[i - 1];
    const double h1 = x_[i + 1] - x_[i];
    sub[j] = h0;
    diag[j] = 2.0 * (h0 + h1);
    sup[j] = h1;
    rhs[j] = 6.0 * ((y_[i + 1] - y_[i]) / h1 - (y_[i] - y_[i - 1]) / h0);
  }

  // Thomas algorithm: forward sweep, then back substitution. O(n).
  for (std::size_t j = 1; j < k; ++j) {
    const double w = sub[j] / diag[j - 1];
    diag[j] -= w * sup[j - 1];
    rhs[j] -= w * rhs[j - 1];
  }
  m_[k] = rhs[k - 1] / diag[k - 1];
  for (std::size_t j = k - 1; j-- > 0;) {
    m_[j + 1] = (rhs[j] - sup[j] * m_[j + 2]) / diag[j];
  }
}

std::size_t CubicSpline1D::segment(double& t) const {
  t = std::clamp(t, x_.front(), x_.back());
  auto it = std::upper_bound(x_.begin(), x_.end(), t);
  std::size_t i = (it == x_.begin()) ? 0 : static_cast<std::size_t>(it - x_.begin()) - 1;
  return std::min(i, x_.size() - 2);
}

double CubicSpline1D::eval(double t) const {
  const std::size_t i = segment(t);
  const double h = x_[i + 1] - x_[i], a = x_[i + 1] - t, b = t - x_[i];
  return m_[i] * a * a * a / (6 * h) + m_[i + 1] * b * b * b / (6 * h) +
         (y_[i] / h - m_[i] * h / 6) * a + (y_[i + 1] / h - m_[i + 1] * h / 6) * b;
}

double CubicSpline1D::d1(double t) const {
  const std::size_t i = segment(t);
  const double h = x_[i + 1] - x_[i], a = x_[i + 1] - t, b = t - x_[i];
  return -m_[i] * a * a / (2 * h) + m_[i + 1] * b * b / (2 * h) -
         (y_[i] / h - m_[i] * h / 6) + (y_[i + 1] / h - m_[i + 1] * h / 6);
}

double CubicSpline1D::d2(double t) const {
  const std::size_t i = segment(t);
  const double h = x_[i + 1] - x_[i], a = x_[i + 1] - t, b = t - x_[i];
  return (m_[i] * a + m_[i + 1] * b) / h;
}

}  // namespace carla_plan
