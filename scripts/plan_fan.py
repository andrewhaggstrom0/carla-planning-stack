"""Step 5.4: run the Frenet lattice planner at a few situations on the real route and draw
every candidate (grey = rejected, coloured by cost = feasible, red = chosen). Saves runs/plan_fan.png."""
import argparse
import time
from collections import Counter
from pathlib import Path

import carla
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from carla_plan import CostWeights, FeasibilityLimits, FrenetPlanner, FrenetState, LatticeParams, plan
from carla_plan.config import load_config
from carla_plan.routing import desired_speed, plan_reference, plan_speed

LANE_W = 3.5  # m, assumed for the drawn lane lines only


def scenarios(prof):
    """(title, start FrenetState, d_ref). Start speed = the route's speed plan at that s."""
    def at(s, d=0.0, d_d=0.0):
        return FrenetState(s=s, s_d=max(prof.speed(s), 1.0), d=d, d_d=d_d)
    return [
        ("keep lane, gentle right curve (s=30)", at(30.0), 0.0),
        ("lane change requested (d_ref=+3.5)", at(30.0), LANE_W),
        ("recover from 1.2 m offset (s=180)", at(180.0, d=1.2, d_d=-0.2), 0.0),
        ("approaching the 6.6 m corner (s=85)", at(85.0), 0.0),
        ("late: 14 m before the corner (s=112)", at(112.0), 0.0),
    ]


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
    prof = plan_speed(path, cfg, v_start=1.0)
    lp = LatticeParams()
    planner, lim, w = FrenetPlanner(lp), FeasibilityLimits(), CostWeights()

    fig, axes = plt.subplots(2, 3, figsize=(18, 11))
    for ax, (title, st, d_ref) in zip(axes.flat, scenarios(prof)):
        v_des = desired_speed(prof, st.s, st.s_d, lp.horizon)
        t0 = time.perf_counter()
        for _ in range(50):
            r = plan(planner, path, st, v_des, d_ref, lim, w)
        ms = (time.perf_counter() - t0) / 50 * 1e3

        cands, evals = r.candidates, r.evals
        feas_costs = [e.cost for e in evals if e.feasible]
        cmin, cmax = (min(feas_costs), max(feas_costs)) if feas_costs else (0.0, 1.0)
        rejects = Counter(str(e.reason).split(".")[-1] for e in evals if not e.feasible)

        s_lo = st.s - 5.0
        s_hi = min(path.length, max(c.as_array()[-1, 1] for c in cands) + 5.0)
        ss = np.linspace(max(0.0, s_lo), s_hi, 200)
        for d_line, style in [(0.0, ":"), (LANE_W / 2, "--"), (-LANE_W / 2, "--"),
                              (1.5 * LANE_W, "--"), (-1.5 * LANE_W, "--")]:
            pts = np.array([path.to_cartesian(s, d_line) for s in ss])
            ax.plot(pts[:, 0], pts[:, 1], style, c="0.6", lw=0.8)

        for c, e in zip(cands, evals):
            a = c.as_array()
            if e.feasible:
                col = plt.cm.viridis((e.cost - cmin) / max(cmax - cmin, 1e-9))
                ax.plot(a[:, 3], a[:, 4], c=col, lw=1.0, alpha=0.8)
            else:
                ax.plot(a[:, 3], a[:, 4], c="0.75", lw=0.6, alpha=0.5)
        if r.best >= 0:
            bt = cands[r.best]
            b = bt.as_array()
            ax.plot(b[:, 3], b[:, 4], c="red", lw=2.5, label="chosen")
            best_txt = f"best d={bt.d_target:+.1f} T={bt.T:.0f}s v={bt.v_target:.1f}"
            peak_alat = float(np.max(b[:, 7] ** 2 * np.abs(b[:, 6])))
            best_txt += f" (peak a_lat {peak_alat:.1f})"
        else:
            best_txt = "NO FEASIBLE TRAJECTORY"
        start = path.to_cartesian(st.s, st.d)
        ax.plot(start[0], start[1], "ko", ms=6, label="start")
        ax.set_aspect("equal"); ax.invert_yaxis()  # CARLA y points right -> map view
        ax.set_title(f"{title}\nv now {st.s_d:.1f}, v_des {v_des:.1f} | feasible {r.n_feasible}/{len(cands)}\n"
                     f"{best_txt}", fontsize=9)
        ax.legend(loc="best", fontsize=8)
        print(f"{title:38s} v_now {st.s_d:4.1f} v_des {v_des:4.1f} | feasible {r.n_feasible:2d}/{len(cands)} | "
              f"{best_txt:44s} | rejects {dict(rejects) or '-'} | {ms:.2f} ms")
    axes.flat[-1].axis("off")

    fig.tight_layout()
    out = Path(cfg.run.out_dir) / "plan_fan.png"
    fig.savefig(out, dpi=100)
    print("figure:", out.resolve())


if __name__ == "__main__":
    main()
