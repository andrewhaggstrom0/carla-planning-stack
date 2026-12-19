"""Step 3.4/3.5: raw vs smoothed ReferencePath on a real CARLA route.

Prints curvature stats, max shift of the smoothed path from the raw route, and the
peak lateral acceleration v^2*|k| at the configured target speed. Re-projects the
latest run's trajectory onto both paths and saves a figure in that run's folder.
"""
import argparse
import csv
from pathlib import Path

import carla
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from agents.navigation.global_route_planner import GlobalRoutePlanner

from carla_plan import ReferencePath, resample_polyline, smooth_polyline
from carla_plan.config import load_config


def latest_run(out_dir):
    runs = sorted(p for p in Path(out_dir).iterdir() if (p / "log.csv").exists())
    if not runs:
        raise SystemExit(f"no runs with log.csv under {out_dir}")
    return runs[-1]


def curvature_profile(path, ds=0.25):
    s = np.arange(0.0, path.length, ds)
    return s, np.array([path.curvature(v) for v in s])


def reproject(path, xs, ys):
    s_prev, out = 0.0, []
    for x, y in zip(xs, ys):
        f = path.to_frenet(x, y, s_prev - 5.0, s_prev + 30.0)
        s_prev = f.s
        out.append(f.d)
    return np.array(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default="configs/default.yaml")
    ap.add_argument("--set", nargs="*", default=[], metavar="KEY=VAL")
    ap.add_argument("--run", default=None, help="run folder (default: latest)")
    args = ap.parse_args()
    cfg = load_config(args.config, args.set)
    run_dir = Path(args.run) if args.run else latest_run(cfg.run.out_dir)

    client = carla.Client(cfg.server.host, cfg.server.port)
    client.set_timeout(30.0)
    cmap = client.get_world().get_map()
    spawns = cmap.get_spawn_points()
    route = GlobalRoutePlanner(cmap, cfg.route.sampling_resolution).trace_route(
        spawns[cfg.ego.spawn_index].location, spawns[cfg.route.goal_index].location)
    wx = [wp.transform.location.x for wp, _ in route]
    wy = [wp.transform.location.y for wp, _ in route]

    rx, ry = resample_polyline(wx, wy, cfg.route.resample_step)
    sx, sy = smooth_polyline(wx, wy, cfg.route.smoothing_length, cfg.route.resample_step)
    raw, smooth = ReferencePath(rx, ry), ReferencePath(sx, sy)

    v = cfg.route.target_speed_kmh / 3.6
    s_r, k_r = curvature_profile(raw)
    s_s, k_s = curvature_profile(smooth)
    fr = [smooth.to_frenet(x, y) for x, y in zip(wx, wy)]
    shift = np.array([abs(f.d) for f in fr])
    shift_s = np.array([f.s for f in fr])
    print(f"route {len(wx)} wps, length raw {raw.length:.1f} m / smoothed {smooth.length:.1f} m, "
          f"smoothing_length {cfg.route.smoothing_length} m")
    for name, s, k in (("raw     ", s_r, k_r), ("smoothed", s_s, k_s)):
        i = int(np.abs(k).argmax())
        print(f"{name}: max |k| {abs(k[i]):.3f} 1/m at s={s[i]:.0f} m (radius {1/abs(k[i]):.1f} m), "
              f"peak lat accel at {v:.1f} m/s = {v*v*abs(k[i]):.1f} m/s^2, "
              f"samples tighter than 5 m radius: {(np.abs(k) > 0.2).sum()}")
    print(f"smoothed path vs raw waypoints: mean {shift.mean():.2f} m, p95 {np.percentile(shift, 95):.2f} m, max {shift.max():.2f} m at s={shift_s[shift.argmax()]:.0f} m")

    with open(run_dir / "log.csv") as f:
        rows = list(csv.DictReader(f))
    t = np.array([float(r["t"]) for r in rows])
    ex = [float(r["x"]) for r in rows]
    ey = [float(r["y"]) for r in rows]
    lat_py = np.array([float(r["lat_err"]) for r in rows])
    d_raw, d_smooth = reproject(raw, ex, ey), reproject(smooth, ex, ey)
    print(f"run {run_dir.name}: |d| vs smoothed path mean {np.abs(d_smooth).mean():.3f} m, "
          f"p95 {np.percentile(np.abs(d_smooth), 95):.3f} m, max {np.abs(d_smooth).max():.3f} m")

    fig, ax = plt.subplots(3, 1, figsize=(9, 11))
    ax[0].plot(wx, wy, ".", ms=3, label="route waypoints")
    ax[0].plot(sx, sy, "-", lw=1.2, label="smoothed")
    ax[0].plot(ex, ey, "-", lw=0.8, label="ego (logged)")
    ax[0].set_aspect("equal"); ax[0].invert_yaxis(); ax[0].legend(loc="best")
    ax[0].set_title("Route, smoothed reference, driven path")
    ax[1].plot(s_r, k_r, lw=0.8, label="raw spline")
    ax[1].plot(s_s, k_s, lw=1.5, label=f"smoothed (l={cfg.route.smoothing_length} m)")
    ax[1].axhline(0.2, ls="--", c="r", lw=0.8); ax[1].axhline(-0.2, ls="--", c="r", lw=0.8)
    ax[1].set_xlabel("s [m]"); ax[1].set_ylabel("curvature [1/m]"); ax[1].legend()
    ax[1].set_title("Curvature (+ = toward +y / right)")
    ax[2].plot(t, lat_py, lw=0.8, label="Step-2 lat_err (nearest waypoint)")
    ax[2].plot(t, d_raw, lw=0.8, label="d vs raw spline")
    ax[2].plot(t, d_smooth, lw=1.5, label="d vs smoothed")
    ax[2].set_xlabel("t [s]"); ax[2].set_ylabel("lateral offset [m]"); ax[2].legend()
    fig.tight_layout()
    out = run_dir / "path_check.png"
    fig.savefig(out, dpi=110)
    print("figure:", out.resolve())


if __name__ == "__main__":
    main()
