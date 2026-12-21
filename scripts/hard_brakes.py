"""For each run in runs/sr_runs.csv: hard-brake episodes (smoothed decel > 4 m/s^2) with time and speeds,
plus our planner's FSM log, failed-replan reasons and cut-in lead count (from its own summary.json)."""
import csv
import json
import re
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
for r in csv.DictReader(open(ROOT / "runs/sr_runs.csv")):
    d = ROOT / "runs" / r["run_dir"]
    v = np.array([float(x["speed"]) for x in csv.DictReader(open(d / "ticks.csv"))])
    vs = np.convolve(v, np.ones(5) / 5, "valid"); a = np.gradient(vs, 0.05)
    eps = []
    for i in np.flatnonzero(a < -4.0):
        if eps and i - eps[-1][-1] <= 20:
            eps[-1].append(i)
        else:
            eps.append([i])
    own = sorted(p for p in (ROOT / "runs").iterdir()
                 if p.is_dir() and re.fullmatch(r"sr_\d{8}-\d{6}", p.name) and p.name <= r["run_dir"][:18])
    sm = json.loads((own[-1] / "summary.json").read_text()) if own and (own[-1] / "summary.json").exists() else {}
    print(f"== {r['scenario']}/{r['agent']}: {len(eps)} hard brake(s), cutin_leads={sm.get('cutin_leads')}")
    for e in eps:
        print(f"   t={(e[0] + 2) * 0.05:6.1f}s  v {vs[e[0]]:.2f} -> {vs[e[-1]]:.2f}  peak {-a[e].min():.1f} m/s^2")
    if sm.get("fail_at"):
        print("   fails: " + "; ".join(f"{x['t']}s s={x['s']} v={x['v']} d={x['d']} {x['why']}" for x in sm["fail_at"][:10]))
    print("   fsm: " + "; ".join(sm.get("behavior_log", [])))
