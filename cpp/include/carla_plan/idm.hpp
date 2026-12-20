#pragma once
// Intelligent Driver Model (Treiber et al. 2000): car-following acceleration from own speed,
// lead speed and bumper-to-bumper gap. Used to generate the planner's following target.
#include <vector>

namespace carla_plan {

struct IdmParams {
    double v0 = 10.0;     // desired free-road speed [m/s]
    double T = 1.5;       // time headway [s]
    double s0 = 2.0;      // standstill gap [m]
    double a = 1.5;       // max acceleration [m/s^2]
    double b = 2.0;       // comfortable deceleration [m/s^2]
    double delta = 4.0;   // free-road exponent
    double a_min = -6.0;  // hard clamp on deceleration [m/s^2]
};

// Desired gap s* = s0 + max(0, v*T + v*(v - v_lead) / (2*sqrt(a*b))).
double idm_desired_gap(double v, double v_lead, const IdmParams& p);

// IDM acceleration, clamped to [a_min, a]. gap = +inf means no lead (free road).
double idm_accel(double v, double v_lead, double gap, const IdmParams& p);

struct IdmRollout {
    std::vector<double> t, s, v, a;   // ego front-bumper s, speed, accel at t = k*dt
};

// Roll the ego forward under IDM. lead_s[k] / lead_v[k] are the lead's rear-bumper s and speed
// at t = k*dt (held at the last value if shorter than the horizon); empty -> free road.
// Never reverses. Throws std::invalid_argument on mismatched sizes, dt <= 0 or horizon < 0.
IdmRollout idm_rollout(double s_ego_front, double v_ego, const std::vector<double>& lead_s,
                       const std::vector<double>& lead_v, double horizon, double dt,
                       const IdmParams& p);

}  // namespace carla_plan
