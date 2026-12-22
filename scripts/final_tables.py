"""Step 9.4: final result tables for the write-up, from the CSVs scripts/run_final_eval.sh leaves in results/.
Writes results/table1_scenarios.{csv,md}, table2_step7.{csv,md}, table3_progress.{csv,md}, results/RESULTS.md.
Usage: python scripts/final_tables.py"""
import csv
import math
import subprocess
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RES = ROOT / "results"
AGENT_NAME = {"planner": "ours", "npc": "BasicAgent", "behavior": "BehaviorAgent", "basic_agent": "BasicAgent"}
FAMILY_NAME = {"route": "route, light phase 0/15/30/45 s", "ped": "pedestrian dart-out 30/40/50 m",
               "cutin": "cut-in 40/60/80 m", "junction": "red-light runner R/L", "town04": "Town04 route (new map), delay 0/20 s"}


def num(x):
    try:
        v = float(x)
        return v if math.isfinite(v) else None
    except (TypeError, ValueError):
        return None


def fmt(v, nd=2):
    if v is None:
        return "-"
    if isinstance(v, str):                   # values read back from CSV are text: format numbers, keep words
        t = v.strip()
        if t == "":
            return "-"
        n = num(t)
        if n is None or t.lower() in ("true", "false", "nan", "inf"):
            return t
        return str(int(n)) if n.is_integer() and "." not in t and "e" not in t.lower() else f"{n:.{nd}f}"
    return f"{v:.{nd}f}" if isinstance(v, float) else str(v)


def read(path):
    return list(csv.DictReader(open(path))) if path.exists() else []


def write(name, cols, rows, title, note=""):
    with open(RES / f"{name}.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=cols); w.writeheader()
        w.writerows([{c: fmt(r.get(c)) for c in cols} for r in rows])
    md = [f"### {title}", ""] + ([note, ""] if note else [])
    md += ["| " + " | ".join(cols) + " |", "|" + "|".join("---" for _ in cols) + "|"]
    md += ["| " + " | ".join(fmt(r.get(c)) for c in cols) + " |" for r in rows]
    (RES / f"{name}.md").write_text("\n".join(md) + "\n")
    return "\n".join(md)


def scenario_table(runs):
    """Per family x agent over all its variants: clean-run rate, violations, worst-case safety, mean comfort."""
    rows, order = [], ["planner", "behavior", "npc"]
    fams = list(dict.fromkeys(r["family"] for r in runs))
    for fam in fams + ["all"]:
        for ag in order:
            rs = [r for r in runs if r["agent"] == ag and (fam == "all" or r["family"] == fam)]
            if not rs:
                continue
            g = lambda k: [v for v in (num(r.get(k)) for r in rs) if v is not None]
            mean = lambda k: (sum(g(k)) / len(g(k))) if g(k) else None
            rows.append({"scenario family": "**all**" if fam == "all" else FAMILY_NAME.get(fam, fam),
                         "agent": AGENT_NAME[ag], "runs": len(rs),
                         "clean": f"{sum(int(num(r.get('clean')) or 0) for r in rs)}/{len(rs)}",
                         "collisions": int(sum(g("collisions"))), "red-light": int(sum(g("redlight"))),
                         "stop-sign": int(sum(g("stop"))), "off-lane %": mean("offlane"),
                         "min clearance m": min(g("min_clear"), default=None),
                         "min TTC s": min(g("min_ttc"), default=None),
                         "accel p95 m/s2": mean("a_p95"), "jerk p95 m/s3": mean("jerk_p95"),
                         "hard brakes/run": mean("hard_brakes"), "time s": mean("time_s")})
    return rows


def main():
    RES.mkdir(exist_ok=True)
    commit = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=ROOT, capture_output=True, text=True).stdout.strip()
    sr = read(RES / "sr_runs_town03.csv") + read(RES / "sr_runs_town04.csv")
    parts = [f"# Results\n\nGenerated {time.strftime('%Y-%m-%d %H:%M')} from commit `{commit}` by "
             "`scripts/run_final_eval.sh` (CARLA 0.9.16, ScenarioRunner v0.9.16, sync 20 Hz, no background traffic). "
             "ScenarioRunner is deterministic in this setup, so robustness comes from scenario variants, not repeats.\n"]

    if sr:
        cols = ["scenario family", "agent", "runs", "clean", "collisions", "red-light", "stop-sign", "off-lane %",
                "min clearance m", "min TTC s", "accel p95 m/s2", "jerk p95 m/s3", "hard brakes/run", "time s"]
        parts.append(write("table1_scenarios", cols, scenario_table(sr),
                           "Table 1. ScenarioRunner routes: our stack vs CARLA's BehaviorAgent and BasicAgent",
                           "clean = 100% route, 0 collisions, 0 red-light and 0 stop-sign violations. Min clearance / "
                           "TTC are worst cases over the family (same logger and footprint for every agent; negative "
                           "clearance = footprints overlap). Comfort from smoothed speed while moving."))

    s7 = []
    for ag, f in (("planner", "step7_planner.csv"), ("basic_agent", "step7_basic_agent.csv")):
        for r in read(RES / f):
            r = dict(r); r["agent"] = AGENT_NAME[ag]
            if ag != "planner":                  # commanded-reference and replan columns exist for our planner only
                for k in ("a_ref_max", "jerk_ref_p95", "failed", "emerg"):
                    r[k] = None
            s7.append(r)
    if s7:
        cols = ["scenario", "agent", "goal", "time_s", "collisions", "min_clear_m", "a_lon_rms", "a_ref_max",
                "jerk_ref_p95", "a_lat_p95", "failed", "emerg", "lane_changes", "yields", "yield_s"]
        s7.sort(key=lambda r: (r["scenario"], r["agent"] != "ours"))
        parts.append(write("table2_step7", cols, s7, "Table 2. Closed-loop scenarios (run_route, Town03 route, 354 m)",
                           "empty road; blocking = parked car to pass; lead = slower car ahead; crossing = car with "
                           "priority at a two-way stop. a_ref / jerk_ref are the commanded reference (planner only). "
                           "BasicAgent (CARLA defaults) does not overtake: in blocking it waits behind the parked car "
                           "until the 150 s limit. The crossing car is released when the ego slows for the stop sign "
                           "before that junction, so for an agent that does not stop there the conflict never happens "
                           "(BasicAgent: no yield, 31 m clearance). Lights and stop signs are scored in Table 1."))

    old = {r["scenario"]: r for r in read(ROOT / "runs" / "sr_runs_9_1.csv") if r["agent"] == "planner" and r.get("rep", "0") == "0"}
    new = {r["scenario"].split("_")[0]: r for r in read(RES / "sr_runs_town03.csv") if r["agent"] == "planner"
           and r["scenario"] in ("route_d0", "ped_r40", "cutin_60", "junction_r")}
    if old and new:
        rows = []
        for scn in ("route", "ped", "cutin", "junction"):
            o, n = old.get(scn, {}), new.get(scn, {})
            for k, label in (("emerg", "emergency ticks"), ("hard_brakes", "hard brakes"), ("decel_max", "peak decel m/s2"),
                             ("a_ref_max", "commanded accel max m/s2"), ("jerk_ref_p95", "commanded jerk p95 m/s3"),
                             ("min_ttc", "min TTC s"), ("min_clear", "min clearance m")):
                rows.append({"scenario": scn, "metric": label, "Step 9.1": num(o.get(k)), "final": num(n.get(k))})
        parts.append(write("table3_progress", ["scenario", "metric", "Step 9.1", "final"], rows,
                           "Table 3. Our stack, Step 9.1 vs final (same four base scenarios)",
                           "9.2: jerk-limited reference + tapered stop profile, cut-in cars followed from predicted lane "
                           "entry, CTRV turn-rate decay + lane alignment. 9.3: dense SR route, lights matched like "
                           "ScenarioRunner judges them, stale-green rule. Commanded accel max includes the emergency "
                           "brake command where a genuine hazard required it (pedestrian dart-out, red-light runner)."))
    (RES / "RESULTS.md").write_text("\n\n".join(parts) + "\n")
    print("\n\n".join(parts))
    print(f"\nwritten: results/RESULTS.md and table*.csv/.md (commit {commit})")


if __name__ == "__main__":
    main()
