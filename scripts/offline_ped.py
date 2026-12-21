"""Pedestrian dart-out without CARLA: straight road, walker waits 5.9 m right of the route at x = 110 and
crosses left at 2 m/s once the ego reaches x = 96 (as SR's DynamicObjectCrossing does on our Town03 route).
Kinematic rear-axle ego. Prints the encounter every 0.25 s."""
import math

import numpy as np
from carla_plan import (FeasibilityLimits, LongitudinalPid, MpcController, MpcParams, ObstacleState,
                        PidGains, PredictionParams, ReferencePath, SpeedLimits, SpeedProfile,
                        VehicleParams, predict_all, smooth_polyline)
from carla_plan.actors import min_clearance
from carla_plan.lanes import LaneMap
from carla_plan.planning_loop import PlannerTracker, inflate_vrus

L, MS, DT = 2.86, 1.222, 0.05
xs = np.arange(0.0, 262.0, 2.0)
sx, sy = smooth_polyline(list(xs), [0.0] * len(xs), 4.0, 1.0)
path = ReferencePath(sx, sy)
S = np.arange(0.0, path.length + 1.0, 1.0); n = len(S)
nan, z, fz = np.full(n, np.nan), np.zeros(n), np.zeros(n, dtype=bool)
lm = LaneMap(s=S, width=np.full(n, 3.5), d_center=z.copy(), left_d=nan.copy(), left_w=z.copy(),
             left_same=fz.copy(), left_change=fz.copy(), right_d=nan.copy(), right_w=z.copy(),
             right_same=fz.copy(), right_change=fz.copy(), junction=fz.copy())
mp = MpcParams(); mp.ctrl_dt = DT
lim = FeasibilityLimits(); lim.d_min, lim.d_max = -10.0, 10.0
trk = PlannerTracker(path, SpeedProfile(path, SpeedLimits(8.33, 2.5, 1.5, 3.0), 1.0, 8.33),
                     MpcController(VehicleParams(L, MS), mp), LongitudinalPid(PidGains()), limits=lim)
trk.lane_map = lm
x, y, yaw, v, a, t = sx[0], sy[0], 0.0, 0.0, 0.0, 0.0
wx, wy, wv, walking = 110.0, 5.9, 2.0, False      # CARLA-style: +y is to the right of a +x heading
clear_min, done = math.inf, False
print("     t      x   speed  v_ref  v_lead |  walk_d  clear | emerg stand  d_ego")
while t < 60.0 and not done:
    if not walking and x >= 96.0:
        walking = True
    if walking and wy > -6.0:
        wy -= wv * DT
    o = ObstacleState()
    o.id, o.x, o.y, o.yaw, o.v, o.yaw_rate = 2, wx, wy, -math.pi / 2, (wv if walking and wy > -6.0 else 0.0), 0.0
    o.length, o.width = 0.38, 0.38
    obs = [o]
    clear = min_clearance(trk.collision, x, y, yaw, obs)
    clear_min = min(clear_min, clear)
    preds = predict_all(inflate_vrus(obs), PredictionParams())
    steer, thr, brk, info = trk.step(t, x, y, yaw, v, a, DT, preds)
    a = float(np.clip((info["v_ref"] - v) / 0.4, -4.0, 2.0))
    if brk > 0.5:
        a = -5.0
    v = max(0.0, v + a * DT)
    x += v * math.cos(yaw) * DT; y += v * math.sin(yaw) * DT
    yaw += v / L * math.tan(steer * MS) * DT
    if 80.0 <= x <= 125.0 and int(round(t / DT)) % 5 == 0:
        print(f"{t:6.2f} {x:6.1f} {v:6.2f} {info['v_ref']:6.2f} {getattr(trk, 'last_v_lead', math.nan):7.2f} | "
              f"{wy:7.2f} {clear:6.2f} | {int(trk.emergency):5d} {int(trk.standstill):5d} {info['d_route']:6.2f}")
    done = bool(info.get("done", False))
    t += DT
print(f"\ndone={done} t={t:.1f}s x={x:.1f} | min clearance {clear_min:.2f} m | failed {trk.stats['failed']} "
      f"emergency {trk.stats['emergency_ticks']} standstill holds {trk.stats['standstill_holds']}")
