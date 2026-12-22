"""Post-mortem of the newest run_route run (optionally of one scenario.obstacle kind): goal, behavior log,
and s / speed / v_ref every 10 s. Usage: python scripts/diag_route.py [obstacle]"""
import csv
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
want = sys.argv[1] if len(sys.argv) > 1 else None
runs = sorted((p for p in (ROOT / "runs").iterdir() if (p / "summary.json").exists() and (p / "log.csv").exists()),
              key=lambda p: p.stat().st_mtime)
runs = [p for p in runs if want is None or json.loads((p / "summary.json").read_text()).get("obstacle") == want]
d = runs[-1]
sm = json.loads((d / "summary.json").read_text())
print(f"===== {d.name}: goal={sm['reached_goal']} t={sm['sim_time_s']} s path={sm['path_length_m']} m "
      f"collisions={sm['collisions']} min_clear={sm.get('min_clearance_m')}")
print("  fsm: " + "; ".join(sm.get("behavior_log", [])))
rows = list(csv.DictReader(open(d / "log.csv")))
step = max(1, int(round(10.0 / max(float(rows[1]["t"]) - float(rows[0]["t"]), 1e-3))))
for r in rows[::step] + rows[-1:]:
    print(f"   t={float(r['t']):6.1f} s={float(r['s']):6.1f} v={float(r['speed']):5.2f} v_ref={float(r['v_ref']):5.2f}")
