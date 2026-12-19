"""Where did a run deviate from its plan? Compares log.csv to reference.csv by arc length s."""
import argparse
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def load(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}


def latest_run(out_dir="runs"):
    return sorted(p for p in Path(out_dir).iterdir() if (p / "reference.csv").exists())[-1]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run", nargs="?", default=None)
    args = ap.parse_args()
    run = Path(args.run) if args.run else latest_run()
    log, ref = load(run / "log.csv"), load(run / "reference.csv")

    s = log["s"]
    v_plan = np.interp(s, ref["s"], ref["v_ref"])          # planned speed AT the car, no look-ahead
    kappa = np.interp(s, ref["s"], ref["curvature"])
    a_plan = log["speed"] ** 2 * kappa                      # lateral accel the path demands at actual speed
    over = log["speed"] - v_plan
    moving = log["speed"] > 0.5
    print(f"run {run.name}: {len(s)} ticks")

    def report(title, idx):
        i = int(idx)
        print(f"{title}: t={log['t'][i]:.2f}s s={s[i]:.1f}m | lat_err {log['lat_err'][i]:+.2f} m | "
              f"speed {log['speed'][i]:.2f} vs plan {v_plan[i]:.2f} m/s | "
              f"a_lat meas {log['a_lat'][i]:+.2f} vs v^2*k {a_plan[i]:+.2f} | "
              f"steer {log['steer'][i]:+.3f} | k {kappa[i]:+.3f}")

    report("max |lat_err|    ", np.argmax(np.abs(log["lat_err"])))
    a = np.where(np.arange(len(s)) > 20, np.abs(log["a_lat"]), 0.0)
    report("max |a_lat|      ", np.argmax(a))
    report("max over-speed   ", np.argmax(np.where(moving, over, -np.inf)))
    print(f"over-speed > 0.5 m/s on {np.sum(moving & (over > 0.5))} ticks; "
          f"steer saturated on {np.sum(np.abs(log['steer']) > 0.99)} ticks")
    d_steer = np.abs(np.diff(log["steer"])) / np.diff(log["t"])
    print(f"steer rate: p95 {np.percentile(d_steer, 95):.2f} /s, max {d_steer.max():.2f} /s at "
          f"t={log['t'][1:][np.argmax(d_steer)]:.2f}s")

    fig, ax = plt.subplots(4, 1, figsize=(10, 11), sharex=True)
    ax[0].plot(s, log["lat_err"]); ax[0].set_ylabel("lat err [m]"); ax[0].axhline(0, c="k", lw=0.5)
    ax[1].plot(s, v_plan, "--", label="plan"); ax[1].plot(s, log["speed"], label="actual")
    ax[1].set_ylabel("speed [m/s]"); ax[1].legend()
    ax[2].plot(s, a_plan, "--", label="v^2 * kappa"); ax[2].plot(s, log["a_lat"], lw=0.8, label="measured")
    ax[2].axhline(2.5, c="r", lw=0.6); ax[2].axhline(-2.5, c="r", lw=0.6)
    ax[2].set_ylabel("lat accel [m/s^2]"); ax[2].legend()
    ax[3].plot(s, log["steer"]); ax[3].set_ylabel("steer cmd"); ax[3].set_xlabel("s [m]")
    fig.tight_layout()
    out = run / "diagnose.png"
    fig.savefig(out, dpi=110)
    print("figure:", out.resolve())


if __name__ == "__main__":
    main()
