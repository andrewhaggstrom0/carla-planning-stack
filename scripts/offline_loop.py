"""Step 5.5 sanity check without CARLA: PlannerTracker driving a kinematic bicycle on a synthetic route."""
import math

import numpy as np

from carla_plan import (LongitudinalPid, MpcController, MpcParams, PidGains, ReferencePath,
                        SpeedLimits, SpeedProfile, VehicleParams, smooth_polyline)
from carla_plan.planning_loop import PlannerTracker

# route: 60 m straight, 90 deg right (toward +y) R=10, 60 m straight, then a gentle S
xs, ys = [], []
for x in np.arange(0, 60, 2): xs.append(x); ys.append(0.0)
for th in np.linspace(-math.pi / 2, 0, 20): xs.append(60 + 10 * math.cos(th)); ys.append(10 + 10 * math.sin(th))
for y in np.arange(12, 72, 2): xs.append(70.0); ys.append(y)
for i in range(1, 40): xs.append(70 - 3 * math.sin(i / 40 * math.pi)); ys.append(72 + 2 * i)
sx, sy = smooth_polyline(xs, ys, 4.0, 1.0)
path = ReferencePath(sx, sy)
lims = SpeedLimits(8.33, 2.5, 1.5, 3.0)
cruise = SpeedProfile(path, lims, 1.0, 8.33)   # no stop at the end: the planner stops for the goal

L, max_steer, dt = 2.86, 1.222, 0.05
mp = MpcParams(); mp.ctrl_dt = dt
trk = PlannerTracker(path, cruise, MpcController(VehicleParams(L, max_steer), mp), LongitudinalPid(PidGains()))

xr, yr, th, v, a_prev, t = sx[0], sy[0], math.atan2(sy[1] - sy[0], sx[1] - sx[0]), 0.0, 0.0, 0.0
errs, done = [], False
for _ in range(4000):
    steer, thr, brk, info = trk.step(t, xr, yr, th, v, a_prev, dt)
    acc = 3.0 * thr - 6.0 * brk - 0.02 * v * v          # crude powertrain + drag
    if v <= 0 and acc < 0: acc = 0.0
    delta = steer * max_steer
    xr += v * math.cos(th) * dt; yr += v * math.sin(th) * dt; th += v / L * math.tan(delta) * dt
    v = max(0.0, v + acc * dt); a_prev = acc; t += dt
    f = path.to_frenet(xr, yr, info["s_route"] - 5, info["s_route"] + 20)
    if 5 < f.s < path.length - 5: errs.append(abs(f.d))
    if info["done"]: done = True; break

stop_prof = SpeedProfile(path, lims, 1.0, 0.0)
ss = np.arange(0, path.length, 0.5); vv = np.array([stop_prof.speed(x) for x in ss])
est = np.sum(0.5 / np.maximum(0.5 * (vv[1:] + vv[:-1]), 1e-3))
st = trk.stats
print(f"done={done} t={t:.1f}s path={path.length:.0f}m profile-est={est:.1f}s "
      f"stop at s={f.s:.1f} (goal {path.length - 1:.1f}) | mean|d|={np.mean(errs):.3f} "
      f"p95={np.percentile(errs, 95):.3f} max={max(errs):.3f}")
print(f"replans={st['replans']} from_plan={st['from_plan']} from_measured={st['from_measured']} "
      f"failed={st['failed']} plan_ms mean={np.mean(st['plan_ms']):.2f} max={max(st['plan_ms']):.2f}")
