"""Step 8.3: run SR route scenarios with our agent and the NPC baseline; collect SR's criteria + our summary.
Usage: python scripts/sr_eval.py [--only ped,cutin,junction] [--agents planner,npc]
Writes runs/sr_eval.csv. Needs the CARLA server up; uses SR_NO_BACKGROUND=1."""
import argparse
import csv
import json
import os
import re
import subprocess
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SR = Path.home() / "scenario_runner"
AGENTS = {"planner": ROOT / "scripts/planner_agent.py", "npc": ROOT / "scripts/npc_gnss_agent.py"}
ROW = re.compile(r"│\s*(?:[^│]*?)│\s*([A-Za-z]+)(?: \(Req\.\))?\s*│\s*(SUCCESS|FAILURE)\s*│\s*([^│]*?)\s*│")


def run(scn, agent):
    t0 = time.time()
    env = dict(os.environ, SR_NO_BACKGROUND="1")
    cmd = ["timeout", "-s", "KILL", "600", "python", "scenario_runner.py",
           "--route", str(ROOT / f"scenarios/town03_{scn}.xml"), "--route-id", "0",
           "--agent", str(AGENTS[agent]), "--sync", "--timeout", "60", "--output"]
    print(f"== {scn} / {agent}", flush=True)
    res = subprocess.run(cmd, cwd=SR, env=env, capture_output=True, text=True)
    out = res.stdout + res.stderr
    (ROOT / "runs").mkdir(exist_ok=True)
    (ROOT / "runs" / f"sr_{scn}_{agent}.log").write_text(out)
    row = dict(scenario=scn, agent=agent, exit=res.returncode)
    for name, result, val in ROW.findall(out):
        if name != "Criterion":
            row[name] = val if result == "FAILURE" else ("ok" if name != "Timeout" else val)
    if agent == "planner":
        runs = sorted(d for d in (ROOT / "runs").glob("sr_2*") if d.stat().st_mtime >= t0 - 1)
        if runs and (runs[-1] / "summary.json").exists():
            sm = json.loads((runs[-1] / "summary.json").read_text())
            row.update(failed=sm.get("replans_failed"), emerg=sm.get("emergency_ticks"),
                       min_clear=sm.get("min_clearance_m"),
                       fsm="; ".join(e for e in sm.get("behavior_log", []) if "Junction" not in e))
    for line in out.splitlines():
        if "Traceback" in line or "Error" in line:
            row.setdefault("error", line.strip()[:120])
    return row


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--only", default="ped,cutin,junction")
    ap.add_argument("--agents", default="planner,npc")
    a = ap.parse_args()
    rows = [run(s, g) for s in a.only.split(",") for g in a.agents.split(",")]
    cols = ["scenario", "agent", "exit", "RouteCompletionTest", "CollisionTest", "OutsideRouteLanesTest",
            "RunningRedLightTest", "RunningStopTest", "AgentBlockedTest", "Timeout", "min_clear", "failed", "emerg",
            "fsm", "error"]
    with open(ROOT / "runs/sr_eval.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=cols, extrasaction="ignore")
        w.writeheader(); w.writerows(rows)
    short = {"RouteCompletionTest": "route", "CollisionTest": "collide", "OutsideRouteLanesTest": "offlane",
             "RunningRedLightTest": "redlight", "RunningStopTest": "stop", "AgentBlockedTest": "blocked"}
    print("\n" + " | ".join(f"{h:>9}" for h in ["scenario", "agent", *short.values(), "time_s", "min_clear", "failed", "emerg"]))
    for r in rows:
        print(" | ".join(f"{str(r.get(k, '-')):>9}" for k in
                         ["scenario", "agent", *short, "Timeout", "min_clear", "failed", "emerg"]))
    for r in rows:
        if r.get("fsm"):
            print(f"\n{r['scenario']} / planner FSM: {r['fsm']}")
        if r.get("error"):
            print(f"\n{r['scenario']} / {r['agent']} ERROR: {r['error']}")
    print("\nwritten: runs/sr_eval.csv  (full logs: runs/sr_<scenario>_<agent>.log)")


if __name__ == "__main__":
    main()
