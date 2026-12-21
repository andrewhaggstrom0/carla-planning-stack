"""Which traffic lights affected us in an SR run (CARLA's vehicle.get_traffic_light(), logged by the shared
TickLogger), their states while we were in their zone, and whether we moved on red. Compare with the
'traffic control:' line our planner printed (light ids it planned for). Usage: python scripts/lights_check.py <scenario> [agent]"""
import csv
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
scn = sys.argv[1]
agent = sys.argv[2] if len(sys.argv) > 2 else "planner"
row = next(r for r in csv.DictReader(open(ROOT / "runs/sr_runs.csv")) if r["scenario"] == scn and r["agent"] == agent)
log = (ROOT / "runs" / f"sr_{scn}_{agent}_0.log").read_text(errors="replace")
planned = next((l.strip() for l in log.splitlines() if "traffic control:" in l), "(no traffic control line)")
print(f"===== {scn}/{agent}\n  planned: {planned}")
T = list(csv.DictReader(open(ROOT / "runs" / row["run_dir"] / "ticks.csv")))
seg = []
for r in T:
    if r.get("tl"):
        if not seg or seg[-1]["tl"] != r["tl"] or float(r["t"]) - seg[-1]["t1"] > 1.0:
            seg.append(dict(tl=r["tl"], t0=float(r["t"]), t1=float(r["t"]), states=[], red_moving=0.0, vmin=99.0))
        sg = seg[-1]
        sg["t1"] = float(r["t"])
        sg["vmin"] = min(sg["vmin"], float(r["speed"]))
        if not sg["states"] or sg["states"][-1] != r["tl_state"]:
            sg["states"].append(r["tl_state"])
        if r["tl_state"] == "Red" and float(r["speed"]) > 0.5:
            sg["red_moving"] = max(sg["red_moving"], float(r["speed"]))
print("  lights CARLA says affected us:")
for sg in seg:
    planned_it = re.search(rf"tl {sg['tl']}\)", planned) is not None
    flag = f"  <-- MOVED ON RED (up to {sg['red_moving']:.1f} m/s)" if sg["red_moving"] else ""
    print(f"   tl {sg['tl']:>6} {'planned' if planned_it else 'NOT PLANNED'}: t {sg['t0']:6.1f}-{sg['t1']:6.1f} s, "
          f"min speed {sg['vmin']:.1f}, states {'->'.join(sg['states'])}{flag}")
if not seg:
    print("   none logged (old run without the tl columns?)")
