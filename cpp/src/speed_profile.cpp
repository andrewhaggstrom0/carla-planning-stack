#include "carla_plan/speed_profile.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace carla_plan {

SpeedProfile::SpeedProfile(const ReferencePath& path, const SpeedLimits& lim, double v_start,
                           double v_end, double ds) {
  if (!(lim.v_max > 0 && lim.a_lat_max > 0 && lim.a_accel > 0 && lim.a_decel > 0)) {
    throw std::invalid_argument("SpeedProfile: all limits must be > 0");
  }
  if (!(ds > 0) || v_start < 0 || v_end < 0) {
    throw std::invalid_argument("SpeedProfile: need ds > 0 and non-negative boundary speeds");
  }
  const double L = path.length();
  const std::size_t n = std::max<std::size_t>(2, static_cast<std::size_t>(std::ceil(L / ds)) + 1);
  h_ = L / static_cast<double>(n - 1);
  s_.resize(n);
  v_.resize(n);

  // 1) curvature limit
  for (std::size_t i = 0; i < n; ++i) {
    s_[i] = static_cast<double>(i) * h_;
    const double k = std::abs(path.curvature(s_[i]));
    v_[i] = k > 1e-6 ? std::min(lim.v_max, std::sqrt(lim.a_lat_max / k)) : lim.v_max;
  }
  v_.front() = std::min(v_.front(), v_start);
  v_.back() = std::min(v_.back(), v_end);

  // 2) forward pass: can't gain speed faster than a_accel allows
  for (std::size_t i = 1; i < n; ++i) {
    v_[i] = std::min(v_[i], std::sqrt(v_[i - 1] * v_[i - 1] + 2.0 * lim.a_accel * h_));
  }
  // 3) backward pass: must be able to brake down to every later speed
  for (std::size_t i = n - 1; i-- > 0;) {
    v_[i] = std::min(v_[i], std::sqrt(v_[i + 1] * v_[i + 1] + 2.0 * lim.a_decel * h_));
  }
}

std::size_t SpeedProfile::index(double s) const {
  if (h_ <= 0.0) return 0;
  const double c = std::clamp(s, s_.front(), s_.back());
  return std::min(static_cast<std::size_t>(c / h_), s_.size() - 2);
}

double SpeedProfile::speed(double s) const {
  const std::size_t i = index(s);
  const double a = std::clamp((s - s_[i]) / h_, 0.0, 1.0);
  return v_[i] + a * (v_[i + 1] - v_[i]);
}

double SpeedProfile::accel(double s) const {
  const std::size_t i = index(s);
  return (v_[i + 1] * v_[i + 1] - v_[i] * v_[i]) / (2.0 * h_);  // a = d(v^2/2)/ds
}

}  // namespace carla_plan
