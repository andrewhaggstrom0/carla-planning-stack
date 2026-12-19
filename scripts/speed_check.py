"""Step 4.1 check: speed profile on the real route. Prints limits actually achieved and
estimated drive time; saves runs/speed_check.png."""
import argparse
from pathlib import Path

import carla
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from carla_plan.config import load_config
from carla_plan.routing import plan_reference, plan_speed


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default="configs/default.yaml")
    ap.add_argument("--set", nargs="*", default=[], metavar="KEY=VAL")
    args = ap.parse_args()
    cfg = load_config(args.config, args.set)

    client = carla.Client(cfg.server.host, cfg.server.port)
    client.set_timeout(30.0)
    cmap = client.get_world().get_map()
    spawns = cmap.get_spawn_points()
    _, path = plan_reference(cmap, cfg, spawns[cfg.ego.spawn_index].location,
                             spawns[cfg.route.goal_index].location)
    prof = plan_speed(path, cfg)

    s = np.array(prof.s_grid())
    v = np.array(prof.v_grid())
    k = np.array([path.curvature(x) for x in s])
    a_lat = v * v * np.abs(k)
    a_lon = np.diff(v * v) / (2 * np.diff(s))
    v_mid = 0.5 * (v[1:] + v[:-1])
    t_total = float(np.sum(np.diff(s) / np.maximum(v_mid, 1e-3)))
    i_slow = int(np.argmin(np.where((s > 20) & (s < s[-1] - 20), v, np.inf)))

    print(f"path {path.length:.1f} m, cruise {cfg.route.target_speed_kmh / 3.6:.2f} m/s")
    print(f"slowest point (excluding start/stop): {v[i_slow]:.2f} m/s at s={s[i_slow]:.0f} m "
          f"(curvature {k[i_slow]:+.3f}, radius {1 / max(abs(k[i_slow]), 1e-6):.1f} m)")
    print(f"max lateral accel {a_lat.max():.2f} m/s^2 (limit {cfg.control.a_lat_max}), "
          f"max accel {a_lon.max():.2f} (limit {cfg.control.a_accel}), "
          f"max braking {-a_lon.min():.2f} (limit {cfg.control.a_decel})")
    print(f"estimated drive time {t_total:.1f} s (BasicAgent baseline took 44.8 s)")

    fig, ax = plt.subplots(2, 1, figsize=(9, 7), sharex=True)
    v_lim = np.minimum(cfg.route.target_speed_kmh / 3.6,
                       np.sqrt(cfg.control.a_lat_max / np.maximum(np.abs(k), 1e-6)))
    ax[0].plot(s, v_lim, "--", lw=0.8, label="curvature limit")
    ax[0].plot(s, v, lw=1.6, label="profile")
    ax[0].set_ylabel("speed [m/s]"); ax[0].legend()
    ax[1].plot(s, k, lw=1.0); ax[1].set_ylabel("curvature [1/m]"); ax[1].set_xlabel("s [m]")
    fig.tight_layout()
    out = Path(cfg.run.out_dir) / "speed_check.png"
    fig.savefig(out, dpi=110)
    print("figure:", out.resolve())


if __name__ == "__main__":
    main()
