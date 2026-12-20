"""Step 7.2b sanity check without CARLA: lane-aware planner on a synthetic route with a lane map."""
import math
import numpy as np
from carla_plan import (LongitudinalPid, MpcController, MpcParams, ObstacleState, PidGains,
                        PredictionParams, ReferencePath, SpeedLimits, SpeedProfile, VehicleParams,
                        predict_all, smooth_polyline)
from carla_plan.actors import min_clearance
from carla_plan.lanes import LaneMap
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
NAN = float("nan")


def lane_map(left_on_second_straight):
    """3.5 m lanes. s 0-55: same-direction lane on the left. s 55-80: the curve, a junction.
    s 80-140: left lane per the argument (1 = same direction, 0 = oncoming). After: our lane only."""
    s = np.arange(0.0, path.length, 1.0)
    n = len(s)
    left_same = np.full(n, NAN)
    left_same[s < 55] = 1.0
    seg = (s >= 80) & (s < 140)
    left_same[seg] = left_on_second_straight
    junc = ((s >= 55) & (s < 80)).astype(float)
    has_left = ~np.isnan(left_same)
    return LaneMap(s=s, width=np.full(n, 3.5), d_center=np.zeros(n),
                   left_d=np.where(has_left, -3.5, NAN), left_w=np.where(has_left, 3.5, NAN),
                   left_same=left_same, left_change=has_left.astype(float),
                   right_d=np.full(n, NAN), right_w=np.full(n, NAN), right_same=np.full(n, NAN),
                   right_change=np.zeros(n), junction=junc)


def run(label, lm, obstacle_s=None, obstacle_d=0.0):
    mp = MpcParams(); mp.ctrl_dt = dt
    trk = PlannerTracker(path, cruise, MpcController(VehicleParams(L, max_steer), mp),
                         LongitudinalPid(PidGains()), lane_map=lm)
    obs = []
    if obstacle_s is not None:
        p = path.to_cartesian(obstacle_s, obstacle_d)
        obs = [ObstacleState(id=9, x=float(p[0]), y=float(p[1]), yaw=path.heading(obstacle_s), length=4.7, width=1.9)]
    xr, yr, th, v, a_prev, t = sx[0], sy[0], math.atan2(sy[1] - sy[0], sx[1] - sx[0]), 0.0, 0.0, 0.0
    clear, d_min, done = [], 0.0, False
    for _ in range(int(60 / dt)):
        steer, thr, brk, info = trk.step(t, xr, yr, th, v, a_prev, dt, predict_all(obs, PredictionParams()))
        acc = 3.0 * thr - 6.0 * brk - 0.02 * v * v
        if v <= 0 and acc < 0: acc = 0.0
        xr += v * math.cos(th) * dt; yr += v * math.sin(th) * dt
        th += v / L * math.tan(steer * max_steer) * dt
        v = max(0.0, v + acc * dt); a_prev = acc; t += dt
        if obs: clear.append(min_clearance(trk.collision, xr, yr, th, obs))
        d_min = min(d_min, info["d_route"])
        if info["done"]: done = True; break
    s = trk.stats
    cl = f"{min(clear):5.2f}" if clear else "  -  "
    print(f"{label:44s} done={done!s:5} t={t:5.1f}s s_end={info['s_route']:6.1f} | min clearance {cl} m "
          f"| most-left d {d_min:+.2f} | failed {s['failed']} obstacle-stops {s['obstacle_stops']} "
          f"emergency {s['emergency_ticks']} holds {s['standstill_holds']} | plan {np.mean(s['plan_ms']):.2f} ms")


run("no obstacle (lane map only)", lane_map(1.0))
run("blocking car s=110, left lane SAME direction", lane_map(1.0), 110.0, 0.0)
run("blocking car s=110, left lane ONCOMING", lane_map(0.0), 110.0, 0.0)
run("car 1.9 m right s=110, left lane ONCOMING", lane_map(0.0), 110.0, 1.9)
run("blocking car s=65 (inside the junction)", lane_map(1.0), 65.0, 0.0)
