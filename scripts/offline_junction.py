"""Step 7.5b check without CARLA: straight road, junction at s 100-120, a car crossing it at x = 110.
Kinematic rear-axle ego (speed follows v_ref with a short lag). Prints one line per case + the FSM log."""
import math

import numpy as np
from carla_plan import (FeasibilityLimits, LongitudinalPid, MpcController, MpcParams, ObstacleState,
                        PidGains, PredictionParams, ReferencePath, SpeedLimits, SpeedProfile,
                        VehicleParams, predict_all, smooth_polyline)
from carla_plan.actors import min_clearance
from carla_plan.lanes import LaneMap
from carla_plan.planning_loop import PlannerTracker

L, MS, DT = 2.86, 1.222, 0.05
xs = np.arange(0.0, 262.0, 2.0)
sx, sy = smooth_polyline(list(xs), [0.0] * len(xs), 4.0, 1.0)
path = ReferencePath(sx, sy)


def lane_map():
    S = np.arange(0.0, path.length + 1.0, 1.0)
    n = len(S)
    nan, z, f = np.full(n, np.nan), np.zeros(n), np.zeros(n, dtype=bool)
    return LaneMap(s=S, width=np.full(n, 3.5), d_center=z.copy(),
                   left_d=nan.copy(), left_w=z.copy(), left_same=f.copy(), left_change=f.copy(),
                   right_d=nan.copy(), right_w=z.copy(), right_same=f.copy(), right_change=f.copy(),
                   junction=(S >= 100.0) & (S <= 120.0))


def run(label, cross):
    mp = MpcParams(); mp.ctrl_dt = DT
    lim = FeasibilityLimits(); lim.d_min, lim.d_max = -10.0, 10.0
    trk = PlannerTracker(path, SpeedProfile(path, SpeedLimits(8.33, 2.5, 1.5, 3.0), 1.0, 8.33),
                         MpcController(VehicleParams(L, MS), mp), LongitudinalPid(PidGains()), limits=lim)
    trk.lane_map = lane_map()
    x, y, yaw, v, a, t = sx[0], sy[0], 0.0, 0.0, 0.0, 0.0
    cy, cv = cross if cross else (0.0, 0.0)
    clear, vmin, stopped, done, s_ego = math.inf, math.inf, 0.0, False, 0.0
    while t < 60.0 and not done:
        obs = []
        if cross:
            o = ObstacleState()
            o.id, o.x, o.y, o.yaw, o.v, o.yaw_rate = 1, 110.0, cy, math.pi / 2, cv, 0.0
            obs = [o]
        preds = predict_all(obs, PredictionParams()) if obs else []
        steer, thr, brk, info = trk.step(t, x, y, yaw, v, a, DT, preds)
        a = float(np.clip((info["v_ref"] - v) / 0.4, -4.0, 2.0))
        if brk > 0.5:
            a = -5.0
        v = max(0.0, v + a * DT)
        x += v * math.cos(yaw) * DT
        y += v * math.sin(yaw) * DT
        yaw += v / L * math.tan(steer * MS) * DT
        if obs:
            clear = min(clear, min_clearance(trk.collision, x, y, yaw, obs))
        s_ego = info["s_route"]
        if 80.0 <= s_ego <= 100.0:
            vmin = min(vmin, v)
            if v < 0.3:
                stopped += DT
        cy += cv * DT
        done = bool(info.get("done", False))
        t += DT
    print(f"{label:<38} done={done} t={t:5.1f}s s={s_ego:6.1f} | v_min before junction {vmin:4.2f} m/s "
          f"| stopped {stopped:4.1f} s | min clearance {clear:5.2f} m | failed {trk.stats['failed']} "
          f"emergency {trk.stats['emergency_ticks']}")
    for e in getattr(trk, "fsm", None).log if hasattr(trk, "fsm") else []:
        print(f"      {e[0]:5.1f}s {e[1]} -> {e[2]}: {e[3]}")


run("no crossing traffic", None)
run("car crossing at 6 m/s, conflicting", (-80.0, 6.0))
run("car crossing at 6 m/s, much later", (-200.0, 6.0))
