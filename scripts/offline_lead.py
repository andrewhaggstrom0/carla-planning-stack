"""Step 6.4 sanity check without CARLA: the planner loop behind a slower car driving the route."""
import math

import numpy as np
from carla_plan import (FeasibilityLimits, LongitudinalPid, MpcController, MpcParams, ObstacleState,
                        PidGains, PredictionParams, ReferencePath, SpeedLimits, SpeedProfile,
                        VehicleParams, predict_all, smooth_polyline)
from carla_plan.planning_loop import PlannerTracker
from carla_plan.actors import min_clearance
xs, ys = [], []
for x in np.arange(0, 60, 2): xs.append(x); ys.append(0.0)
for th in np.linspace(-math.pi/2, 0, 20): xs.append(60 + 10*math.cos(th)); ys.append(10 + 10*math.sin(th))
for y in np.arange(12, 72, 2): xs.append(70.0); ys.append(y)
for i in range(1, 40): xs.append(70 - 3*math.sin(i/40*math.pi)); ys.append(72 + 2*i)
sx, sy = smooth_polyline(xs, ys, 4.0, 1.0)
path = ReferencePath(sx, sy)
cruise = SpeedProfile(path, SpeedLimits(8.33, 2.5, 1.5, 3.0), 1.0, 8.33)
L, ms, dt = 2.86, 1.222, 0.05
mp = MpcParams(); mp.ctrl_dt = dt
lim = FeasibilityLimits(); lim.d_min, lim.d_max = -1.5, 1.5
for v_lead in (4.0, 2.0):
    trk = PlannerTracker(path, cruise, MpcController(VehicleParams(L, ms), mp), LongitudinalPid(PidGains()), limits=lim)
    xr, yr, th, v, ap, t = sx[0], sy[0], math.atan2(sy[1]-sy[0], sx[1]-sx[0]), 0.0, 0.0, 0.0
    s_lead = 25.0
    clear, gaps, stops, done = [], [], 0, False
    for i in range(int(80/dt)):
        s_lead = min(s_lead + v_lead*dt, path.length - 8.0)   # lead parks near the end
        vl = v_lead if s_lead < path.length - 8.0 else 0.0
        p = path.position(s_lead)
        ob = ObstacleState(id=3, x=float(p[0]), y=float(p[1]), yaw=path.heading(s_lead), v=vl,
                           yaw_rate=path.curvature(s_lead)*vl, length=4.7, width=1.9)
        st, thr, brk, info = trk.step(t, xr, yr, th, v, ap, dt, predict_all([ob], PredictionParams()))
        acc = 3.0*thr - 6.0*brk - 0.02*v*v
        if v <= 0 and acc < 0: acc = 0
        xr += v*math.cos(th)*dt; yr += v*math.sin(th)*dt; th += v/L*math.tan(st*ms)*dt
        v = max(0.0, v+acc*dt); ap = acc; t += dt
        clear.append(min_clearance(trk.collision, xr, yr, th, [ob]))
        if info["done"]: done = True; break
    s = trk.stats
    print(f"lead {v_lead} m/s: t={t:5.1f}s ego s={info['s_route']:6.1f} lead s={s_lead:6.1f} | min clearance {min(clear):.2f} m "
          f"| final gap {s_lead - info['s_route']:.1f} m | failed {s['failed']} obstacle-stops {s['obstacle_stops']} emergency {s['emergency_ticks']} | v_end {v:.2f}")
