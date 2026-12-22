"""Step 9: run SR route scenarios with our agent and CARLA baselines; per-run, per-variant, per-family tables.
Usage: python scripts/sr_eval.py [--suite base|sweep] [--only names-or-families] [--agents planner,npc,behavior]
       [--repeats 1]
--suite sweep varies the scenarios (SR is deterministic here, so repeats are identical): scenario parameters
written into runs/variants/<name>.xml, and START_DELAY (s held at the start, same for every agent), which
changes the traffic-light phase we meet.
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
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from eval_step7 import comfort, tick_log  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
SR = Path.home() / "scenario_runner"
AGENTS = {"planner": "planner_logged_agent.py", "npc": "npc_gnss_agent.py", "behavior": "behavior_gnss_agent.py"}
# name -> (base route file, scenario parameters to set, start delay s). Family = name before "_".
SUITES = {
    "base": {"route": ("town03_route.xml", {}, 0), "ped": ("town03_ped.xml", {}, 0),
             "cutin": ("town03_cutin.xml", {}, 0), "junction": ("town03_junction.xml", {}, 0)},
    "sweep": {
        "route_d0": ("town03_route.xml", {}, 0), "route_d15": ("town03_route.xml", {}, 15),
        "route_d30": ("town03_route.xml", {}, 30), "route_d45": ("town03_route.xml", {}, 45),
        "ped_r30": ("town03_ped.xml", {"distance": "30"}, 0), "ped_r40": ("town03_ped.xml", {}, 0),
        "ped_r50": ("town03_ped.xml", {"distance": "50"}, 0),
        # ped_l40 (walker from the left kerb) removed: SR's DynamicObjectCrossing hangs setting it up here
        "cutin_40": ("town03_cutin.xml", {"distance": "40"}, 0), "cutin_60": ("town03_cutin.xml", {}, 0),
        "cutin_80": ("town03_cutin.xml", {"distance": "80"}, 0),
        "junction_r": ("town03_junction.xml", {}, 0),
        "junction_l": ("town03_junction.xml", {"direction": "left"}, 0),
    },
    "town04": {"town04_route": ("town04_route.xml", {}, 0), "town04_d20": ("town04_route.xml", {}, 20)},
}


def variant_xml(name, base, params):
    """The base route file with scenario parameters overridden (written to runs/variants/)."""
    if not params:
        return ROOT / "scenarios" / base
    tree = ET.parse(ROOT / "scenarios" / base)
    sc = tree.getroot().find(".//scenario")
    for k, v in params.items():
        el = sc.find(k)
        if el is None:
            el = ET.SubElement(sc, k)
        el.set("value", str(v))
    out = ROOT / "runs" / "variants" / f"{name}.xml"
    out.parent.mkdir(parents=True, exist_ok=True)
    tree.write(out)
    return out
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


def reset_world():
    """Before every run: sync mode off and leftover sensors / vehicles / walkers destroyed, so a run that
    died mid-way can't leave an orphaned sensor stream (CARLA asserts 'session == _session.load()' when a
    new client hits one). Returns False if the server does not answer."""
    try:
        import carla
        c = carla.Client("localhost", 2000)
        c.set_timeout(20.0)
        w = c.get_world()
        st = w.get_settings()
        if st.synchronous_mode:
            st.synchronous_mode, st.fixed_delta_seconds = False, None
            w.apply_settings(st)
        left = [a for a in w.get_actors() if a.type_id.startswith(("sensor.", "vehicle.", "walker.", "controller."))]
        for a in left:
            if a.type_id.startswith("sensor.") and hasattr(a, "stop"):
                a.stop()
        if left:
            c.apply_batch_sync([carla.command.DestroyActor(a) for a in left], False)
            print(f"   (cleaned {len(left)} leftover actors)", flush=True)
        w.wait_for_tick(5.0)
        return True
    except Exception as e:
        print(f"   ! CARLA server not responding: {e}", flush=True)
        return False


def run_once(scn, spec, agent, rep):
    t0 = time.time()
    base, params, delay = spec
    env = dict(os.environ, SR_NO_BACKGROUND="1", START_DELAY=str(delay), SR_VARIANT=scn)
    env.setdefault("SR_SECONDS_PER_METER", "1.0")   # SR's 0.4 s/m budget can't absorb red-light waits
    # SIGINT first (SR's handler destroys its actors and sensors), SIGKILL only if still alive 30 s later
    cmd = ["timeout", "-k", "30", "-s", "INT", "480", sys.executable, "scenario_runner.py",
           "--route", str(variant_xml(scn, base, params)), "--route-id", "0",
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
    row = dict(scenario=scn, family=scn.split("_")[0], delay=delay, agent=agent, rep=rep, exit=res.returncode,
               glob=(m.group(1) if m else "?"),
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


def family_table(rows):
    """Per family x agent: clean-run rate and worst-case safety over all its variants, mean comfort."""
    out = []
    for fam in dict.fromkeys(r["family"] for r in rows):
        for agent in dict.fromkeys(r["agent"] for r in rows):
            rs = [r for r in rows if r["family"] == fam and r["agent"] == agent]
            if not rs:
                continue
            g = lambda k: [v for v in (num(r.get(k), NAN) for r in rs) if v == v]
            out.append(dict(family=fam, agent=agent, runs=len(rs),
                            clean=f"{sum(int(r.get('clean', 0)) for r in rs)}/{len(rs)}",
                            collide=sum(g("collisions")), redlight=sum(g("redlight")), stop=sum(g("stop")),
                            min_clear=min(g("min_clear"), default=NAN), min_ttc=min(g("min_ttc"), default=NAN),
                            a_p95=float(np.mean(g("a_p95"))) if g("a_p95") else NAN,
                            jerk_p95=float(np.mean(g("jerk_p95"))) if g("jerk_p95") else NAN,
                            hard_brk=float(np.mean(g("hard_brakes"))) if g("hard_brakes") else NAN,
                            emerg=sum(g("emerg")) if g("emerg") else NAN))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--suite", default="base", choices=sorted(SUITES))
    ap.add_argument("--only", default="", help="comma list of variant names or families (default: all)")
    ap.add_argument("--agents", default="planner,npc,behavior")
    ap.add_argument("--repeats", type=int, default=1)
    a = ap.parse_args()
    suite = SUITES[a.suite]
    want = set(filter(None, a.only.split(",")))
    names = [n for n in suite if not want or n in want or n.split("_")[0] in want]
    rows, jobs = [], [(s, g, k) for k in range(a.repeats) for s in names for g in a.agents.split(",")]
    for s, g, k in jobs:
        if not reset_world():
            print("!! stopping the sweep: restart CARLA (and load Town03), then rerun with --only "
                  "for the missing variants", flush=True)
            break
        rows.append(run_once(s, suite[s], g, k))
        r = rows[-1]
        print(f"   -> {r['glob']} clean={r['clean']} time={r['time_s']} exit={r['exit']}"
              + (f"  ! {r['error']}" if r.get("error") else ""), flush=True)
    if not rows:
        raise SystemExit("no runs completed")
    cols = ["scenario", "family", "delay", "agent", "rep", "exit", "glob", "clean", "route", "collisions", "offlane", "redlight", "stop",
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
    fam = family_table(rows)
    with open(ROOT / "runs/sr_family.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(fam[0].keys())); w.writeheader(); w.writerows(fam)
    print("\n" + " | ".join(f"{c:>9}" for c in fam[0]))
    for r in fam:
        print(" | ".join(f"{f(r[c]):>9}" for c in fam[0]))
    print("\nwritten: runs/sr_runs.csv, runs/sr_summary.csv, runs/sr_family.csv")


if __name__ == "__main__":
    main()
