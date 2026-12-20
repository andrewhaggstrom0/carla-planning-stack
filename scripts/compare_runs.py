"""Side-by-side table of run summaries. Usage: compare_runs.py --last 2  |  compare_runs.py DIR DIR"""
import argparse
import json
from pathlib import Path

KEYS = ["controller", "reached_goal", "sim_time_s", "mean_abs_lat_err_m", "p95_abs_lat_err_m",
        "max_abs_lat_err_m", "mean_abs_heading_err_deg", "p95_abs_lat_accel", "max_abs_lat_accel",
        "mean_speed_mps", "mean_solve_ms", "max_solve_ms", "unsolved_ticks"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="*")
    ap.add_argument("--last", type=int, default=0)
    ap.add_argument("--out-dir", default="runs")
    args = ap.parse_args()
    dirs = [Path(r) for r in args.runs]
    if args.last:
        dirs += sorted(p for p in Path(args.out_dir).iterdir() if (p / "summary.json").exists())[-args.last:]
    sums = [json.loads((d / "summary.json").read_text()) for d in dirs]
    w = max(len(k) for k in KEYS)
    print(" " * w + "  " + "  ".join(f"{s['run_id'][-22:]:>22}" for s in sums))
    for k in KEYS:
        print(f"{k:<{w}}  " + "  ".join(f"{str(s.get(k, '-')):>22}" for s in sums))


if __name__ == "__main__":
    main()
