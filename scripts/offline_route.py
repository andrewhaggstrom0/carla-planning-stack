"""Step 7.2b check without CARLA, on the REAL route: rebuilds the route from a run's reference.csv,
loads runs/lane_map.csv (from lane_check.py), and drives the planner loop past a parked car."""
import argparse
import csv
import math
from pathlib import Path

import numpy as np

from carla_plan import (LongitudinalPid, MpcController, MpcParams, ObstacleState, PidGains,
                        PredictionParams, ReferencePath, SpeedLimits, SpeedProfile, VehicleParams,
                        predict_all)
from carla_plan.actors import min_clearance
from carla_plan.lanes import LaneMap
from carla_plan.planning_loop import PlannerTracker


def latest_reference():
    runs = sorted(p for p in Path("runs").glob("*_planner*") if (p / "reference.csv").exists())
    if not runs:
        raise SystemExit("no runs/*_planner*/reference.csv: run run_route.py with the planner once")
    return runs[-1] / "reference.csv"


ap = argparse.ArgumentParser()
ap.add_argument("--reference", default=None)
ap.add_argument("--lanes", default="runs/lane_map.csv")
ap.add_argument("--obstacle_s", type=float, nargs="*", default=[180.0, 105.0])
ap.add_argument("--obstacle_d", type=float, default=0.0)
args = ap.parse_args()

ref = Path(args.reference) if args.reference else latest_reference()
rows = list(csv.DictReader(open(ref)))
xs = [float(r["x"]) for r in rows]
ys = [float(r["y"]) for r in rows]
path = ReferencePath(xs, ys)
lm = LaneMap.load_csv(args.lanes)
print(f"route from {ref} ({path.length:.1f} m), lanes from {args.lanes} ({lm.s[-1]:.0f} m)")
cruise = SpeedProfile(path, SpeedLimits(8.33, 2.5, 1.5, 3.0), 1.0, 8.33)
L, max_steer, dt = 2.86, 1.222, 0.05

for s_ob in [None] + list(args.obstacle_s):
    mp = MpcParams(); mp.ctrl_dt = dt
    trk = PlannerTracker(path, cruise, MpcController(VehicleParams(L, max_steer), mp),
                         LongitudinalPid(PidGains()), lane_map=lm)
    obs = []
    if s_ob is not None:
        p = path.to_cartesian(s_ob, args.obstacle_d)
        obs = [ObstacleState(id=9, x=float(p[0]), y=float(p[1]), yaw=path.heading(s_ob), length=4.8, width=2.1)]
    h0 = math.atan2(ys[1] - ys[0], xs[1] - xs[0])
    xr, yr, th, v, a_prev, t = xs[0], ys[0], h0, 0.0, 0.0, 0.0
    clear, d_lo, d_hi, done = [], 0.0, 0.0, False
    for _ in range(int(90 / dt)):
        steer, thr, brk, info = trk.step(t, xr, yr, th, v, a_prev, dt, predict_all(obs, PredictionParams()))
        acc = 3.0 * thr - 6.0 * brk - 0.02 * v * v
        if v <= 0 and acc < 0: acc = 0.0
        xr += v * math.cos(th) * dt; yr += v * math.sin(th) * dt
        th += v / L * math.tan(steer * max_steer) * dt
        v = max(0.0, v + acc * dt); a_prev = acc; t += dt
        if obs: clear.append(min_clearance(trk.collision, xr, yr, th, obs))
        d_lo, d_hi = min(d_lo, info["d_route"]), max(d_hi, info["d_route"])
        if info["done"]: done = True; break
    s = trk.stats
    label = "no obstacle" if s_ob is None else f"car at s={s_ob:.0f} d={args.obstacle_d:+.1f}"
    i = lm.index(s_ob if s_ob is not None else 0.0)
    lanes = "" if s_ob is None else f" (lanes there: {[round(d, 1) for d in lm.lane_centres(lm.s[i])]})"
    cl = f"{min(clear):5.2f}" if clear else "  -  "
    print(f"{label + lanes:42s} done={done!s:5} t={t:5.1f}s s_end={info['s_route']:6.1f} | min clearance {cl} m "
          f"| d range [{d_lo:+.2f}, {d_hi:+.2f}] | failed {s['failed']} obstacle-stops {s['obstacle_stops']} "
          f"emergency {s['emergency_ticks']} holds {s['standstill_holds']} | plan {np.mean(s['plan_ms']):.2f} ms")
