"""Our agent's SR rows: 9.1 baseline (runs/sr_runs_9_1.csv) vs the latest runs/sr_runs.csv."""
import csv
old = {r["scenario"]: r for r in csv.DictReader(open("runs/sr_runs_9_1.csv")) if r["agent"] == "planner" and r["rep"] == "0"}
new = {r["scenario"]: r for r in csv.DictReader(open("runs/sr_runs.csv")) if r["agent"] == "planner"}
cols = ["clean", "time_s", "min_clear", "min_ttc", "a_p95", "jerk_p95", "hard_brakes", "decel_max", "a_ref_max", "jerk_ref_p95", "failed", "emerg"]
def f(x):
    try:
        return f"{float(x):.2f}"
    except (TypeError, ValueError):
        return "-"
print(f"{'scenario':>9} | " + " | ".join(f"{c:>15}" for c in cols))
for s in new:
    print(f"{s:>9} | " + " | ".join(f"{f(old.get(s, {}).get(c)):>6} -> {f(new[s].get(c)):>6}" for c in cols))
