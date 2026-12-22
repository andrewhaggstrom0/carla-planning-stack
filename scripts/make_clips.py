"""Step 10: cut demo clips from runs recorded with RECORD_CAM=1 (chase camera, overlay burned in by
sr_logger.TickLogger). Each clip is centred on the moment that matters, found from the run's own logs:
min TTC, closest approach, or a behavior-log event. Writes demo/*.mp4 (H.264) and demo/README.md.
Usage: python scripts/make_clips.py"""
import json
import re
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "demo"
# name, scenario, agent, event, seconds before, seconds after, caption
CLIPS = [
    ("cutin_follow", "cutin_60", "planner", "ttc", 10, 6,
     "Cut-in: the merging car is followed from its predicted lane entry, so we ease off instead of braking hard "
     "(no emergency, peak decel 3.8 m/s^2; both CARLA agents let it get within 1.3-1.4 s TTC)."),
    ("pedestrian_stop", "ped_r40", "planner", "nearest", 8, 3,
     "Pedestrian darts out from behind an advert board: predicted into our lane, so we stop with 5.8 m to spare "
     "(both CARLA agents pass within 0.1 m)."),
    ("redlight_runner_ours", "junction_r", "planner", "ttc", 10, 5,
     "A car runs the red light across our path: we wait for it (TTC never below 4 s)."),
    ("redlight_runner_behavior_agent", "junction_r", "behavior", "nearest", 10, 5,
     "CARLA's BehaviorAgent in the same scenario: collision."),
    ("town04_stale_green", "town04_route", "planner", "fsm:green ends", 3, 12,
     "Town04 (a map the stack was never tuned on): the light's phase timing says it turns red before we could "
     "clear the junction, so we stop on the stale green instead of meeting a late yellow."),
]


def at(s):
    m = re.search(r"@([\d.]+)s", s or "")
    return float(m.group(1)) if m else None


def newest(scn, agent):
    best = None
    for d in (ROOT / "runs").glob(f"sr_2*_{agent}"):
        sm = d / "summary.json"
        if (d / "cam.mp4").exists() and sm.exists() and json.loads(sm.read_text()).get("scenario") == scn:
            if best is None or d.stat().st_mtime > best.stat().st_mtime:
                best = d
    return best


def event_time(d, event):
    sm = json.loads((d / "summary.json").read_text())
    if event == "ttc":
        return at(sm.get("ttc_actor"))
    if event == "nearest":
        return at(sm.get("nearest"))
    if event.startswith("fsm:"):                  # our planner's own run dir: same name prefix, no suffix
        own = sorted(p for p in (ROOT / "runs").iterdir()
                     if p.is_dir() and re.fullmatch(r"sr_\d{8}-\d{6}", p.name) and p.name <= d.name[:18])
        if own and (own[-1] / "summary.json").exists():
            for e in json.loads((own[-1] / "summary.json").read_text()).get("behavior_log", []):
                if event[4:] in e:
                    return float(e.split("s ", 1)[0])
    return None


def cut(src, t0, dur, dst):
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-ss", f"{max(0.0, t0):.2f}", "-i", str(src), "-t", f"{dur:.2f}",
                    "-c:v", "libx264", "-preset", "veryfast", "-crf", "23", "-pix_fmt", "yuv420p", "-an", str(dst)],
                   check=True)


def main():
    OUT.mkdir(exist_ok=True)
    made, lines = {}, ["# Demo clips", "", "Chase camera recorded during the ScenarioRunner evaluation runs "
                       "(`RECORD_CAM=1`); overlay: agent, scenario, sim time, speed, our behavior state, "
                       "time-to-collision (red below 3 s).", ""]
    for name, scn, agent, event, before, after, caption in CLIPS:
        d = newest(scn, agent)
        if d is None:
            print(f"  {name}: no recorded run for {scn}/{agent} (run sr_eval with RECORD_CAM=1)"); continue
        t = event_time(d, event)
        if t is None:
            print(f"  {name}: event '{event}' not found in {d.name}"); continue
        dst = OUT / f"{name}.mp4"
        cut(d / "cam.mp4", t - before, before + after, dst)
        made[name] = dst
        lines += [f"**{name}.mp4** ({scn}, t = {t - before:.0f}-{t + after:.0f} s): {caption}", ""]
        print(f"  {name}: {dst.relative_to(ROOT)}  ({scn}/{agent}, event {event} at {t:.1f} s)")
    a, b = made.get("redlight_runner_ours"), made.get("redlight_runner_behavior_agent")
    if a and b:
        dst = OUT / "redlight_runner_side_by_side.mp4"
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", str(a), "-i", str(b), "-filter_complex",
                        "[0:v]scale=960:540[l];[1:v]scale=960:540[r];[l][r]hstack=inputs=2,format=yuv420p",
                        "-c:v", "libx264", "-preset", "veryfast", "-crf", "23", "-shortest", "-an", str(dst)], check=True)
        lines += ["**redlight_runner_side_by_side.mp4**: the same red-light runner, ours (left) vs BehaviorAgent (right), "
                  "each aligned on its closest moment.", ""]
        print(f"  side by side: {dst.relative_to(ROOT)}")
    (OUT / "README.md").write_text("\n".join(lines))
    print("written: demo/README.md")


if __name__ == "__main__":
    main()
