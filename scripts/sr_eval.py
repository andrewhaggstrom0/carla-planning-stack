"""Step 9: run SR route scenarios with our agent and CARLA baselines, repeated; per-run and summary tables.
Usage: python scripts/sr_eval.py [--only route,ped,cutin,junction] [--agents planner,npc,behavior] [--repeats 1]
All agents log through scripts/sr_logger.py (same clearance / TTC / comfort code). Writes runs/sr_runs.csv
(every run) and runs/sr_summary.csv (per scenario x agent). CARLA server must be up."""
import argparse
import csv
import json
import os
import re
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from eval_step7 import comfort, tick_log  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
SR = Path.home() / "scenario_runner"
AGENTS = {"planner": "planner_logged_agent.py", "npc": "npc_gnss_agent.py", "behavior": "behavior_gnss_agent.py"}
ROUTES = {"route": "town03_route.xml", "ped": "town03_ped.xml", "cutin": "town03_cutin.xml",
          "junction": "town03_junction.xml"}
ROW = re.compile(r"│\s*(?:[^│]*?)│\s*([A-Za-z]+)(?: \(Req\.\))?\s*│\s*(SUCCESS|FAILURE)\s*│\s*([^│]*?)\s*│")
HARD_BRAKE = 4.0   # m/s^2 decel on smoothed speed counts as a hard-brake episode
NAN = float("nan")


def num(x, default=0.0):
    try:
        return float(x)
    except (TypeError, ValueError):
        return default


def common_comfort(path, dt=0.05):
    """Comfort from logged speed, identical for every agent: 5-tick (0.25 s) smoothing, stats while moving."""
    v = np.array([num(r["speed"]) for r in csv.DictReader(open(path))])
    if len(v) < 20:
        return {}
    k = np.ones(5) / 5
    vs = np.convolve(v, k, "valid")
    a = np.gradient(vs, dt)
    j = np.gradient(np.convolve(a, k, "valid"), dt)
    mv, mj = vs > 0.5, vs[2:-2] > 0.5
    hard = np.flatnonzero(a < -HARD_BRAKE)
    return dict(a_p95=float(np.percentile(np.abs(a[mv]), 95)) if mv.any() else NAN,
                decel_max=float(max(0.0, -a.min())),
                jerk_p95=float(np.percentile(np.abs(j[mj]), 95)) if mj.any() else NAN,
                hard_brakes=(1 + int(np.sum(np.diff(hard) > 20))) if len(hard) else 0)


def run_once(scn, agent, rep):
    t0 = time.time()
    env = dict(os.environ, SR_NO_BACKGROUND="1")
    cmd = ["timeout", "-s", "KILL", "600", sys.executable, "scenario_runner.py",
           "--route", str(ROOT / "scenarios" / ROUTES[scn]), "--route-id", "0",
           "--agent", str(ROOT / "scripts" / AGENTS[agent]), "--sync", "--timeout", "60", "--output"]
    print(f"== {scn} / {agent} / rep {rep}", flush=True)
    res = subprocess.run(cmd, cwd=SR, env=env, capture_output=True, text=True)
    out = res.stdout + res.stderr
    (ROOT / "runs" / f"sr_{scn}_{agent}_{rep}.log").write_text(out)
    crit = {name: (result, val) for name, result, val in ROW.findall(out) if name != "Criterion"}

    def fail_val(name, ok_value):
        r = crit.get(name)
        return None if r is None else (ok_value if r[0] == "SUCCESS" else num(r[1]))

    m = re.search(r"GLOBAL RESULT\W*(SUCCESS|FAILURE)", out)
    row = dict(scenario=scn, agent=agent, rep=rep, exit=res.returncode, glob=(m.group(1) if m else "?"),
               route=fail_val("RouteCompletionTest", 100.0), collisions=fail_val("CollisionTest", 0.0),
               offlane=fail_val("OutsideRouteLanesTest", 0.0), redlight=fail_val("RunningRedLightTest", 0.0),
               stop=fail_val("RunningStopTest", 0.0), blocked=fail_val("AgentBlockedTest", 0.0),
               time_s=num(crit.get("Timeout", (None, None))[1], NAN))
    row["clean"] = int(row["route"] == 100.0 and row["collisions"] == 0.0
                       and row["redlight"] == 0.0 and row["stop"] == 0.0)
    dirs = [d for d in (ROOT / "runs").glob("sr_2*") if d.is_dir() and d.stat().st_mtime >= t0 - 1]
    logd = sorted(d for d in dirs if d.name.endswith("_" + agent))
    own = sorted(d for d in dirs if not re.search(r"_(planner|npc|behavior)$", d.name))
    if logd:
        d = logd[-1]
        row["run_dir"] = d.name
        if (d / "summary.json").exists():
            sm = json.loads((d / "summary.json").read_text())
            row.update(min_clear=sm.get("min_clearance_m"), nearest=sm.get("nearest"),
                       min_ttc=sm.get("min_ttc_s"), ttc_actor=sm.get("ttc_actor"))
        if (d / "ticks.csv").exists():
            row.update(common_comfort(d / "ticks.csv"))
    if own and agent == "planner":
        d = own[-1]
        if (d / "summary.json").exists():
            sm = json.loads((d / "summary.json").read_text())
            row.update(failed=sm.get("replans_failed"), emerg=sm.get("emergency_ticks"))
        try:
            c = comfort(tick_log(d))
            row.update(a_ref_max=c.get("a_ref_max"), jerk_ref_p95=c.get("jerk_ref_p95"))
        except Exception as e:
            print("  (commanded comfort unavailable:", e, ")")
    row["error"] = next((l.strip()[:120] for l in out.splitlines() if "Traceback" in l or "Error" in l), "")
    return row


def summarize(rows):
    out = []
    for scn in dict.fromkeys(r["scenario"] for r in rows):
        for agent in dict.fromkeys(r["agent"] for r in rows):
            rs = [r for r in rows if r["scenario"] == scn and r["agent"] == agent]
            if not rs:
                continue
            g = lambda k: [num(r.get(k), NAN) for r in rs if r.get(k) is not None]
            m = lambda k: float(np.nanmean(g(k))) if g(k) else NAN
            s = lambda k: float(np.nansum(g(k))) if g(k) else NAN
            lo = lambda k: float(np.nanmin(g(k))) if g(k) and not np.all(np.isnan(g(k))) else NAN
            out.append(dict(scenario=scn, agent=agent, n=len(rs), clean=sum(int(r.get("clean", 0)) for r in rs),
                            route=m("route"), collide=s("collisions"), redlight=s("redlight"), stop=s("stop"),
                            offlane=m("offlane"), time_s=m("time_s"),
                            time_sd=(float(np.nanstd(g("time_s"))) if len(rs) > 1 else NAN),
                            min_clear=lo("min_clear"), min_ttc=lo("min_ttc"),
                            a_p95=m("a_p95"), jerk_p95=m("jerk_p95"), hard_brk=m("hard_brakes"),
                            failed=s("failed"), emerg=s("emerg")))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--only", default="route,ped,cutin,junction")
    ap.add_argument("--agents", default="planner,npc,behavior")
    ap.add_argument("--repeats", type=int, default=1)
    a = ap.parse_args()
    rows = [run_once(s, g, k) for k in range(a.repeats) for s in a.only.split(",") for g in a.agents.split(",")]
    cols = ["scenario", "agent", "rep", "exit", "glob", "clean", "route", "collisions", "offlane", "redlight", "stop",
            "blocked", "time_s", "min_clear", "nearest", "min_ttc", "ttc_actor", "a_p95", "decel_max", "jerk_p95",
            "hard_brakes", "a_ref_max", "jerk_ref_p95", "failed", "emerg", "run_dir", "error"]
    with open(ROOT / "runs/sr_runs.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=cols, extrasaction="ignore"); w.writeheader(); w.writerows(rows)
    summ = summarize(rows)
    scols = list(summ[0].keys())
    with open(ROOT / "runs/sr_summary.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=scols); w.writeheader(); w.writerows(summ)
    f = lambda v: f"{v:.2f}" if isinstance(v, float) and v == v else ("-" if isinstance(v, float) else str(v))
    print("\n" + " | ".join(f"{c:>8}" for c in scols))
    for r in summ:
        print(" | ".join(f"{f(r[c]):>8}" for c in scols))
    print()
    for r in rows:
        print(f"  {r['scenario']}/{r['agent']}/{r['rep']}: clear {r.get('min_clear')} ({r.get('nearest')}), "
              f"ttc {r.get('min_ttc')} ({r.get('ttc_actor')}), decel_max {f(r.get('decel_max', NAN))}"
              + (f"  ! {r['error']}" if r.get("error") else ""))
    print("\nwritten: runs/sr_runs.csv, runs/sr_summary.csv")


if __name__ == "__main__":
    main()
