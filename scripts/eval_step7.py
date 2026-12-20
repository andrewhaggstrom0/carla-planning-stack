"""Step 7.6 / Step 9: run the standard scenarios with one controller and write a metrics table.
Usage: python scripts/eval_step7.py [--controller planner] [--only empty,blocking,lead,crossing]
Output: runs/eval_<controller>.csv plus a printed table."""
import argparse
import ast
import csv
import math
import re
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

SCENARIOS = {
    "empty":    [],
    "blocking": ["scenario.obstacle=parked", "scenario.obstacle_d=0.0"],
    "lead":     ["scenario.obstacle=lead"],
    "crossing": ["scenario.obstacle=crossing"],
}
COLS = ["scenario", "goal", "time_s", "collisions", "min_clear_m", "a_lon_max", "a_lon_rms",
        "jerk_p95", "jerk_max", "a_ref_max", "jerk_ref_p95", "a_lat_p95", "a_lat_max", "failed", "emerg",
        "lane_changes", "yields", "yield_s"]


def parse_summary(text):
    out = {}
    for line in text.splitlines():
        m = re.match(r"^\s+(\w+):\s(.*)$", line)
        if m:
            k, v = m.groups()
            try:
                out[k] = ast.literal_eval(v)
            except (ValueError, SyntaxError):
                out[k] = v
    return out


def tick_log(run_dir):
    """Per-tick CSV of the run (the one with t and speed columns), as a dict of arrays."""
    for f in sorted(run_dir.glob("*.csv")):
        if f.name in ("reference.csv", "plan_trace.csv"):
            continue
        with open(f) as fh:
            header = fh.readline().strip().split(",")
        if "speed" in header and "t" in header:
            data = np.genfromtxt(f, delimiter=",", names=True)
            return {k: np.asarray(data[k], dtype=float) for k in data.dtype.names}
    return None


def _deriv_stats(t, v):
    """Smoothed (0.25 s moving average) accel and jerk of a speed signal, edges dropped."""
    dt = float(np.median(np.diff(t)))
    w = max(1, int(round(0.25 / dt)))
    k = np.ones(w) / w
    a = np.convolve(np.gradient(np.convolve(v, k, mode="same"), t), k, mode="same")
    j = np.gradient(a, t)
    core = slice(w, len(t) - w)
    return a[core], j[core]


def comfort(log):
    """Measured comfort (from speed: includes plant artifacts such as CARLA's launch jolt and the
    stick-then-lunge near 5.5 m/s) and commanded comfort (from v_ref: what our stack asked for)."""
    nan = float("nan")
    if log is None or len(log["t"]) < 10:
        return dict(a_lon_max=nan, a_lon_rms=nan, jerk_p95=nan, jerk_max=nan, a_ref_max=nan, jerk_ref_p95=nan)
    out = {}
    if "v_ref" in log:
        ar, jr = _deriv_stats(log["t"], log["v_ref"])
        out = dict(a_ref_max=float(np.max(np.abs(ar))), jerk_ref_p95=float(np.percentile(np.abs(jr), 95)))
    t, v = log["t"], log["speed"]
    dt = float(np.median(np.diff(t)))
    w = max(1, int(round(0.25 / dt)))
    k = np.ones(w) / w
    vs = np.convolve(v, k, mode="same")
    a = np.convolve(np.gradient(vs, t), k, mode="same")
    j = np.gradient(a, t)
    core = slice(w, len(t) - w)                 # drop the smoothing edges
    a, j = a[core], j[core]
    out.update(a_lon_max=float(np.max(np.abs(a))), a_lon_rms=float(np.sqrt(np.mean(a ** 2))),
               jerk_p95=float(np.percentile(np.abs(j), 95)), jerk_max=float(np.max(np.abs(j))))
    return out


def behavior(summ):
    log = summ.get("behavior_log", []) or []
    lc = sum(1 for e in log if re.search(r"Change(Left|Right)->LaneFollow: lane change complete", e))
    yields = sum(1 for e in log if "->JunctionYield" in e)
    ticks = summ.get("behavior_replans", {}) or {}
    return dict(lane_changes=lc, yields=yields, yield_s=0.1 * ticks.get("JunctionYield", 0))


def run(controller, name, extra):
    t0 = time.time()
    cmd = [sys.executable, "scripts/run_route.py", "--set", f"control.controller={controller}", *extra]
    print(f"== {name}: {' '.join(cmd[1:])}", flush=True)
    res = subprocess.run(cmd, capture_output=True, text=True, timeout=900)
    if res.returncode != 0:
        print(res.stdout[-2000:], res.stderr[-2000:])
        raise SystemExit(f"{name} failed")
    summ = parse_summary(res.stdout)
    runs = [d for d in Path("runs").iterdir() if d.is_dir() and d.stat().st_mtime >= t0 - 1]
    run_dir = max(runs, key=lambda d: d.stat().st_mtime) if runs else None
    row = dict(scenario=name, goal=summ.get("reached_goal"), time_s=summ.get("sim_time_s"),
               collisions=summ.get("collisions"), min_clear_m=summ.get("min_clearance_m"),
               a_lat_p95=summ.get("p95_abs_lat_accel"), a_lat_max=summ.get("max_abs_lat_accel"),
               failed=summ.get("replans_failed"), emerg=summ.get("emergency_ticks"))
    log = tick_log(run_dir) if run_dir else None
    if log is None:
        print(f"   (no per-tick log with t/speed found in {run_dir}; comfort columns left empty)")
    row.update(comfort(log))
    row.update(behavior(summ))
    row["run_dir"] = run_dir.name if run_dir else ""
    return row


def fmt(v):
    if isinstance(v, float):
        return "-" if math.isnan(v) else f"{v:.2f}"
    return "-" if v is None else str(v)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--controller", default="planner")
    ap.add_argument("--only", default=",".join(SCENARIOS))
    ap.add_argument("--recompute", action="store_true",
                    help="re-derive comfort columns from the runs listed in the existing CSV (no CARLA)")
    args = ap.parse_args()
    out = Path("runs") / f"eval_{args.controller}.csv"
    if args.recompute:
        rows = []
        for r in csv.DictReader(open(out)):
            r = {k: v for k, v in r.items()}
            r.update(comfort(tick_log(Path("runs") / r["run_dir"])))
            for k in COLS:
                try:
                    r[k] = float(r[k]) if k not in ("scenario", "goal") else r[k]
                except (TypeError, ValueError, KeyError):
                    pass
            rows.append(r)
    else:
        rows = [run(args.controller, n, SCENARIOS[n]) for n in args.only.split(",")]
    with open(out, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=COLS + ["run_dir"])
        w.writeheader()
        w.writerows(rows)
    widths = [max(len(c), 6) for c in COLS]
    print("\n" + " | ".join(c.rjust(wd) for c, wd in zip(COLS, widths)))
    for r in rows:
        print(" | ".join(fmt(r.get(c)).rjust(wd) for c, wd in zip(COLS, widths)))
    print(f"\nwritten: {out}")


if __name__ == "__main__":
    main()
