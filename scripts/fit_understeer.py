"""Estimate the understeer gradient K [rad per m/s^2] from a run:
   delta_used - atan(L * kappa) = K * v^2 * kappa   on steady, curved stretches.
delta_used comes from the steer command; kappa is the reference curvature at the car."""
import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def load(p):
    with open(p) as f:
        rows = list(csv.DictReader(f))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run", nargs="?", default=None)
    ap.add_argument("--min-kappa", type=float, default=0.02, help="1/m, only real curves")
    ap.add_argument("--max-steer-rate", type=float, default=0.05, help="1/s, only steady steering")
    args = ap.parse_args()
    run = Path(args.run) if args.run else sorted(Path("runs").glob("*_route_mpc"))[-1]
    log, ref = load(run / "log.csv"), load(run / "reference.csv")
    veh = json.loads((run / "summary.json").read_text())["vehicle"]
    L, max_steer = veh["wheelbase"], veh["max_steer"]

    kappa = np.interp(log["s"], ref["s"], ref["curvature"])
    v = log["speed"]
    delta = log["steer"] * max_steer
    steer_rate = np.abs(np.gradient(log["steer"], log["t"]))
    a = v * v * kappa                                   # planned lateral accel (signed)
    resid = delta - np.arctan(L * kappa)                # extra steer beyond kinematic

    m = (np.abs(kappa) > args.min_kappa) & (v > 3.0) & (steer_rate < args.max_steer_rate)
    m &= (log["s"] > 5.0) & (log["s"] < ref["s"][-1] - 5.0)
    if m.sum() < 20:
        raise SystemExit(f"only {m.sum()} usable ticks; loosen --min-kappa or --max-steer-rate")
    K = float(np.sum(a[m] * resid[m]) / np.sum(a[m] * a[m]))   # least squares through origin
    pred = K * a[m]
    r2 = 1.0 - np.sum((resid[m] - pred) ** 2) / np.sum((resid[m] - resid[m].mean()) ** 2)
    print(f"run {run.name}: {m.sum()} steady curved ticks (|kappa| > {args.min_kappa})")
    print(f"understeer gradient K = {K:.4f} rad/(m/s^2) = {np.degrees(K):.2f} deg/(m/s^2), R^2 = {r2:.2f}")
    print(f"=> at 2.5 m/s^2 the car needs {np.degrees(K * 2.5):.2f} deg extra road-wheel angle "
          f"({100 * K * 2.5 / max_steer:.1f}% of full steer command)")

    fig, ax = plt.subplots(figsize=(6, 5))
    ax.scatter(a[m], np.degrees(resid[m]), s=6, alpha=0.5, label="steady curved ticks")
    xs = np.linspace(a[m].min(), a[m].max(), 50)
    ax.plot(xs, np.degrees(K * xs), "r", label=f"K = {np.degrees(K):.2f} deg/(m/s^2)")
    ax.set_xlabel("v^2 * kappa [m/s^2]"); ax.set_ylabel("steer beyond atan(L*kappa) [deg]")
    ax.axhline(0, c="k", lw=0.5); ax.axvline(0, c="k", lw=0.5); ax.legend()
    fig.tight_layout()
    fig.savefig(run / "understeer_fit.png", dpi=110)
    print("figure:", (run / "understeer_fit.png").resolve())


if __name__ == "__main__":
    main()
