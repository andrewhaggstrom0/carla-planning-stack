"""Step 7.1: read the lane layout along the route from CARLA and show it.
Writes runs/lane_map.csv (used offline by later steps) and runs/lane_map.png."""
import argparse
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from carla_plan.config import load_config
from carla_plan.lanes import build_lane_map
from carla_plan.routing import plan_reference
from carla_plan.sim import CarlaSession

EGO_HALF_WIDTH = 1.05


def tag(d, same, change):
    if np.isnan(same):
        return "   -       "
    return f"{d:+5.2f} {'same' if same == 1 else 'OPP '}{'*' if change == 1 else ' '}"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default="configs/default.yaml")
    ap.add_argument("--set", nargs="*", default=[], metavar="KEY=VAL")
    args = ap.parse_args()
    cfg = load_config(args.config, args.set)
    with CarlaSession(cfg) as sim:
        ego = sim.spawn_ego()
        goal = sim.map.get_spawn_points()[cfg.route.goal_index].location
        _, path = plan_reference(sim.map, cfg, ego.get_location(), goal)
        lm = build_lane_map(sim.map, path, step=1.0)

    out = Path("runs"); out.mkdir(exist_ok=True)
    lm.save_csv(out / "lane_map.csv")
    print(f"route {path.length:.1f} m, {len(lm.s)} samples -> runs/lane_map.csv")
    print("left/right: centre d, same = flows our way, OPP = oncoming, * = markings allow the change")
    print(f"{'s':>5} | {'width':>5} {'d_ctr':>6} | {'left':^12} | {'right':^12} | junc | corridor for ego centre")
    for i in range(0, len(lm.s), 10):
        s = lm.s[i]
        lo, hi = lm.corridor(s, EGO_HALF_WIDTH)
        print(f"{s:5.0f} | {lm.width[i]:5.2f} {lm.d_center[i]:+6.2f} | "
              f"{tag(lm.left_d[i], lm.left_same[i], lm.left_change[i])} | "
              f"{tag(lm.right_d[i], lm.right_same[i], lm.right_change[i])} | "
              f"{'  J ' if lm.junction[i] else '    '} | [{lo:+.2f}, {hi:+.2f}]")
    nj = lm.junction == 0
    frac = lambda m: 100.0 * np.mean(m[nj]) if nj.any() else 0.0
    print(f"\noutside junctions ({nj.sum()} m): same-dir LEFT lane {frac(lm.left_same == 1):.0f}% | "
          f"same-dir RIGHT lane {frac(lm.right_same == 1):.0f}% | oncoming on the left {frac(lm.left_same == 0):.0f}% "
          f"| in junctions {np.sum(lm.junction == 1)} m")
    i = lm.index(cfg.scenario.obstacle_s)
    print(f"at the test obstacle (s={cfg.scenario.obstacle_s:.0f}): lanes we may use, d = {lm.lane_centres(lm.s[i])}")

    fig, ax = plt.subplots(figsize=(13, 4))
    ax.fill_between(lm.s, lm.d_center - lm.width / 2, lm.d_center + lm.width / 2, color="tab:blue", alpha=0.25, label="our lane")
    for side, c in (("left", 0), ("right", 1)):
        d, w, same = getattr(lm, f"{side}_d"), getattr(lm, f"{side}_w"), getattr(lm, f"{side}_same")
        for val, col, lab in ((1, "tab:green", f"{side} lane, same direction"), (0, "tab:red", f"{side} lane, ONCOMING")):
            m = same == val
            if m.any():
                ax.fill_between(lm.s, np.where(m, d - w / 2, np.nan), np.where(m, d + w / 2, np.nan),
                                color=col, alpha=0.3, label=lab)
    lohi = np.array([lm.corridor(s, EGO_HALF_WIDTH) for s in lm.s])
    ax.plot(lm.s, lohi[:, 0], "k--", lw=1, label="corridor for ego centre")
    ax.plot(lm.s, lohi[:, 1], "k--", lw=1)
    for s0 in lm.s[lm.junction == 1]:
        ax.axvspan(s0 - 0.5, s0 + 0.5, color="0.7", alpha=0.5, lw=0)
    ax.axvline(cfg.scenario.obstacle_s, color="tab:orange", lw=2, label="test obstacle s")
    ax.axhline(0, color="k", lw=0.8)
    ax.set_xlabel("route s [m]  (grey = junction)")
    ax.set_ylabel("d [m]  (+ = right)")
    ax.invert_yaxis()   # left of the car drawn above, like looking down the route
    ax.legend(loc="upper right", fontsize=7, ncol=3)
    ax.set_title("Lane layout along the route")
    fig.tight_layout()
    fig.savefig(out / "lane_map.png", dpi=110)
    print("figure: runs/lane_map.png")


if __name__ == "__main__":
    main()
