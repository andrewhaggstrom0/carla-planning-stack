"""Post-mortem of one SR run from its logs: SR criteria rows, our agent's own prints (route, traffic control,
warnings), the start of the drive (stall?), the end (where did we stop vs the route length), and the
traffic lights SR saw us run. Usage: python scripts/diag_run.py <scenario> [agent]"""
import csv
import re
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
scn = sys.argv[1]
agent = sys.argv[2] if len(sys.argv) > 2 else "planner"
log = (ROOT / "runs" / f"sr_{scn}_{agent}_0.log").read_text(errors="replace")
print(f"===== SR criteria ({scn}/{agent})")
for line in log.splitlines():
    if re.search(r"Test|Timeout|GLOBAL", line) and "│" in line:
        print("  " + re.sub(r"\s+", " ", line.strip())[:150])
print("===== our prints / warnings / errors")
for line in log.splitlines():
    if re.search(r"\[PlannerAgent\]|WARNING|Traceback|Error|red light|stop sign", line):
        print("  " + line.strip()[:240])
if agent != "planner":
    sys.exit()
row = next(r for r in csv.DictReader(open(ROOT / "runs/sr_runs.csv")) if r["scenario"] == scn and r["agent"] == agent)
own = sorted(p for p in (ROOT / "runs").iterdir()
             if p.is_dir() and re.fullmatch(r"sr_\d{8}-\d{6}", p.name) and p.name <= row["run_dir"][:18])[-1]
T = list(csv.DictReader(open(own / "ticks.csv")))
P = np.loadtxt(own / "route_points.csv", delimiter=",", skiprows=1)
L = float(np.sum(np.hypot(*np.diff(P, axis=0).T)))
print(f"===== our run dir {own.name}: {len(T)} ticks, route polyline {L:.1f} m from {len(P)} points")
print("  start of the drive (every 10 s until moving for a while):")
moving = 0
for k, r in enumerate(T):
    if k % 200 == 0:
        print(f"   t={float(r['t']):6.1f} v={float(r['speed']):5.2f} v_ref={float(r['v_ref']):5.2f} "
              f"s={float(r['s']):6.1f} d={float(r['d']):5.2f} thr={float(r['throttle']):.2f} brk={float(r['brake']):.2f} "
              f"n_obs={r['n_obs']} v_lead={r.get('v_lead', '')}")
    moving = moving + 1 if float(r["speed"]) > 2.0 else 0
    if moving > 200:
        break
print("  end of the drive:")
for r in T[-3:]:
    print(f"   t={float(r['t']):6.1f} v={float(r['speed']):5.2f} v_ref={float(r['v_ref']):5.2f} s={float(r['s']):6.1f} "
          f"(route {L:.0f} m)")
