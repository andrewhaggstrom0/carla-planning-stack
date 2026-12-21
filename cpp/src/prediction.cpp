#include "carla_plan/prediction.hpp"

#include <algorithm>
#include <cmath>

#include "carla_plan/geometry.hpp"

namespace carla_plan {

Prediction predict(const ObstacleState& ob, const PredictionParams& p) {
  Prediction out;
  out.id = ob.id;
  out.length = ob.length;
  out.width = ob.width;
  const int n = static_cast<int>(std::round(p.horizon / p.dt)) + 1;
  out.poses.resize(n);

  double w = 0.0;
  if (p.model == MotionModel::CTRV)
    w = std::clamp(ob.yaw_rate, -p.max_yaw_rate, p.max_yaw_rate);
  const bool straight = std::abs(w) < 1e-4;  // CTRV's arc formula divides by w

  const double c0 = std::cos(ob.yaw), s0 = std::sin(ob.yaw);
  const double tau = p.yaw_rate_decay;
  const bool to_lane = std::isfinite(ob.lane_yaw) && p.lane_align > 0.0;
  if (p.model == MotionModel::CTRV && ((!straight && tau > 0.0) || to_lane)) {
    // heading rate = decaying turn rate - pull toward the lane heading; integrated with sub-steps
    constexpr int kSub = 10;
    const double lane = ob.yaw - wrap_angle(ob.yaw - ob.lane_yaw);  // lane heading unwrapped near yaw
    double x = ob.x, y = ob.y, th = ob.yaw, t_prev = 0.0;
    for (int i = 0; i < n; ++i) {
      const double t = i * p.dt, h = (t - t_prev) / kSub;
      for (int k = 0; k < kSub; ++k) {
        const double tm = t_prev + (k + 0.5) * h;
        const double wr = tau > 0.0 ? w * std::exp(-tm / tau) : w;
        const double dth = wr - (to_lane ? (th - lane) / p.lane_align : 0.0);
        const double th_mid = th + 0.5 * h * dth;
        x += ob.v * h * std::cos(th_mid);
        y += ob.v * h * std::sin(th_mid);
        th += h * dth;
      }
      t_prev = t;
      auto& q = out.poses[i];
      q.t = t;
      q.x = x;
      q.y = y;
      q.yaw = wrap_angle(th);
    }
    return out;
  }
  for (int i = 0; i < n; ++i) {
    const double t = i * p.dt;
    auto& q = out.poses[i];
    q.t = t;
    if (straight) {
      q.x = ob.x + ob.v * t * c0;
      q.y = ob.y + ob.v * t * s0;
      q.yaw = ob.yaw;
    } else {  // exact arc of radius v / w
      const double yaw_t = ob.yaw + w * t;
      q.x = ob.x + ob.v / w * (std::sin(yaw_t) - s0);
      q.y = ob.y + ob.v / w * (c0 - std::cos(yaw_t));
      q.yaw = wrap_angle(yaw_t);
    }
  }
  return out;
}

std::vector<Prediction> predict_all(const std::vector<ObstacleState>& obs, const PredictionParams& p) {
  std::vector<Prediction> out;
  out.reserve(obs.size());
  for (const auto& ob : obs) out.push_back(predict(ob, p));
  return out;
}

}  // namespace carla_plan
