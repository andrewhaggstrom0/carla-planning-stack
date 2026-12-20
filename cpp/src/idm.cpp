#include "carla_plan/idm.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace carla_plan {

double idm_desired_gap(double v, double v_lead, const IdmParams& p) {
    v = std::max(0.0, v);
    const double dv = v - v_lead;
    return p.s0 + std::max(0.0, v * p.T + v * dv / (2.0 * std::sqrt(p.a * p.b)));
}

double idm_accel(double v, double v_lead, double gap, const IdmParams& p) {
    v = std::max(0.0, v);
    double acc = p.a * (1.0 - std::pow(v / std::max(p.v0, 1e-3), p.delta));
    if (std::isfinite(gap)) {
        const double ratio = idm_desired_gap(v, v_lead, p) / std::max(gap, 0.1);
        acc -= p.a * ratio * ratio;
    }
    return std::clamp(acc, p.a_min, p.a);
}

IdmRollout idm_rollout(double s_ego_front, double v_ego, const std::vector<double>& lead_s,
                       const std::vector<double>& lead_v, double horizon, double dt,
                       const IdmParams& p) {
    if (lead_s.size() != lead_v.size()) throw std::invalid_argument("idm_rollout: lead_s/lead_v size mismatch");
    if (!(dt > 0.0)) throw std::invalid_argument("idm_rollout: dt must be > 0");
    if (!(horizon >= 0.0)) throw std::invalid_argument("idm_rollout: horizon must be >= 0");

    const int n = static_cast<int>(std::round(horizon / dt)) + 1;
    IdmRollout r;
    r.t.reserve(n); r.s.reserve(n); r.v.reserve(n); r.a.reserve(n);
    double s = s_ego_front, v = std::max(0.0, v_ego);
    for (int k = 0; k < n; ++k) {
        double gap = std::numeric_limits<double>::infinity(), vl = v;
        if (!lead_s.empty()) {
            const std::size_t j = std::min<std::size_t>(k, lead_s.size() - 1);
            gap = lead_s[j] - s;
            vl = lead_v[j];
        }
        const double acc = idm_accel(v, vl, gap, p);
        r.t.push_back(k * dt); r.s.push_back(s); r.v.push_back(v); r.a.push_back(acc);
        const double vn = std::max(0.0, v + acc * dt);   // semi-implicit, no reversing
        s += 0.5 * (v + vn) * dt;
        v = vn;
    }
    return r;
}

}  // namespace carla_plan
