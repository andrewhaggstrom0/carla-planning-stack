"""Step 6 sanity check without CARLA: the planner loop vs a parked car on a synthetic route."""
import math

import numpy as np

from carla_plan import (FeasibilityLimits, LongitudinalPid, MpcController, MpcParams, ObstacleState,
                        PidGains, PredictionParams, ReferencePath, SpeedLimits, SpeedProfile,
                        VehicleParams, predict_all, smooth_polyline)
from carla_plan.actors import min_clearance
from carla_plan.planning_loop import PlannerTracker

xs, ys = [], []
for x in np.arange(0, 60, 2): xs.append(x); ys.append(0.0)
for th in np.linspace(-math.pi / 2, 0, 20): xs.append(60 + 10 * math.cos(th)); ys.append(10 + 10 * math.sin(th))
for y in np.arange(12, 72, 2): xs.append(70.0); ys.append(y)
for i in range(1, 40): xs.append(70 - 3 * math.sin(i / 40 * math.pi)); ys.append(72 + 2 * i)
sx, sy = smooth_polyline(xs, ys, 4.0, 1.0)
path = ReferencePath(sx, sy)
cruise = SpeedProfile(path, SpeedLimits(8.33, 2.5, 1.5, 3.0), 1.0, 8.33)
L, max_steer, dt = 2.86, 1.222, 0.05
mp = MpcParams(); mp.ctrl_dt = dt
lim = FeasibilityLimits(); lim.d_min, lim.d_max = -1.5, 1.5

for s_ob, d_ob, label in ((40.0, 1.9, "parked, 1.9 m right (partly in lane)"),
                          (40.0, 0.0, "parked, blocking the lane")):
    pos = path.to_cartesian(s_ob, d_ob)
    ob = ObstacleState(id=9, x=float(pos[0]), y=float(pos[1]), yaw=path.heading(s_ob), length=4.7, width=1.9)
    trk = PlannerTracker(path, cruise, MpcController(VehicleParams(L, max_steer), mp),
                         LongitudinalPid(PidGains()), limits=lim)
    xr, yr, th, v, a_prev, t = sx[0], sy[0], math.atan2(sy[1] - sy[0], sx[1] - sx[0]), 0.0, 0.0, 0.0
    clear, d_left, done = [], 0.0, False
    for _ in range(1200):
        preds = predict_all([ob], PredictionParams())
        steer, thr, brk, info = trk.step(t, xr, yr, th, v, a_prev, dt, preds)
        acc = 3.0 * thr - 6.0 * brk - 0.02 * v * v
        if v <= 0 and acc < 0: acc = 0.0
        xr += v * math.cos(th) * dt; yr += v * math.sin(th) * dt
        th += v / L * math.tan(steer * max_steer) * dt
        v = max(0.0, v + acc * dt); a_prev = acc; t += dt
        clear.append(min_clearance(trk.collision, xr, yr, th, [ob]))
        d_left = min(d_left, info["d_route"])
        if info["done"]: done = True; break
    s = trk.stats
    print(f"{label:38s} done={done} t={t:5.1f}s s_end={info['s_route']:6.1f} | min clearance {min(clear):.2f} m "
          f"| most-left d {d_left:+.2f} | replans {s['replans']} failed {s['failed']} "
          f"obstacle-stops {s['obstacle_stops']} emergency {s['emergency_ticks']} | plan {np.mean(s['plan_ms']):.2f} ms")
