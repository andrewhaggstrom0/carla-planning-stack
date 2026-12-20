"""Where does a run's lateral error come from? Compares two runs bin by bin along the route.
  lat_err   : car centre vs the ROUTE (what run_route scores)
  cte_front : what the controller saw (MPC: rear axle vs the route; planner: rear axle vs the PLAN)
For the planner run, lat_err large but cte_front small  -> the plan itself leaves the route.
                     cte_front large too               -> the MPC tracks the local plan worse."""
import csv
import sys
from pathlib import Path

import numpy as np


def latest(suffix):
    runs = sorted(p for p in Path("runs").glob(f"*_{suffix}") if (p / "log.csv").exists())
    if not runs:
        raise SystemExit(f"no runs/*_{suffix} with a log.csv")
    return runs[-1]


def load(run):
    with open(run / "log.csv") as f:
        rows = list(csv.DictReader(f))
    col = lambda k: np.array([float(r[k]) for r in rows])
    s = col("s")
    keep = (s > 5.0) & (s < s.max() - 5.0)
    return dict(s=s[keep], d=col("lat_err")[keep], ey=col("cte_front")[keep], v=col("speed")[keep],
                t=col("t"))


def stats(x):
    x = np.abs(x)
    return f"mean {x.mean():.3f}  p95 {np.percentile(x, 95):.3f}  max {x.max():.3f}"


runs = [Path(a) for a in sys.argv[1:3]] if len(sys.argv) >= 3 else [latest("mpc"), latest("planner")]
data = [load(r) for r in runs]
for r, D in zip(runs, data):
    print(f"{r.name:38s} |lat_err| {stats(D['d'])} | |cte_front| {stats(D['ey'])} | time {D['t'][-1]:.1f} s")

print(f"\n{'s bin':>9} |" + "".join(f" {r.name.split('_')[-1]:>7}: mean|d| mean d |ey|   v  |" for r in runs))
L = min(D["s"].max() for D in data)
for a in np.arange(0, L, 20.0):
    line = f"{a:4.0f}-{a + 20:<4.0f} |"
    for D in data:
        m = (D["s"] >= a) & (D["s"] < a + 20)
        if not m.any():
            line += " " * 39 + "|"; continue
        d = D["d"][m]
        line += f" {np.abs(d).mean():16.3f} {np.mean(d):+6.2f} {np.abs(D['ey'][m]).mean():5.3f} {D['v'][m].mean():4.1f} |"
    print(line)
