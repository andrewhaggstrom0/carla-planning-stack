"""Step 10: cut demo clips. Two sources:
  RECORD_VIEW=1 runs + a Windows Game Bar capture of the CARLA window (default): the run logs the wall clock at
    its t = 0 (wall_t0), the capture's start is its file time minus its duration, so each event is found in it;
  RECORD_CAM=1 runs (cam.mp4 per run; needs a GPU that copes with an extra camera).
Each clip is centred on the moment that matters, from the run's own logs: min TTC, closest approach, or a
behavior-log event. Writes demo/*.mp4 (H.264) and demo/README.md.
Usage: python scripts/make_clips.py [--captures DIR]   (default: your Windows Videos/Captures folder)"""
import argparse
import glob
import json
import os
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


TITLES = {
    "cutin_follow": "Ours: a car cuts in - followed from its predicted lane entry",
    "pedestrian_stop": "Ours: pedestrian darts out from behind an advert board",
    "redlight_runner_ours": "Ours: a car runs the red light across our path",
    "redlight_runner_behavior_agent": "CARLA BehaviorAgent: the same red-light runner",
    "town04_stale_green": "Ours on Town04: the light turns red before we could clear it - stop",
}
STYLE = ("FontName=DejaVu Sans,FontSize=17,PrimaryColour=&H00FFFFFF,OutlineColour=&H00000000,BorderStyle=3,"
         "Outline=6,Shadow=0,MarginV=20,Alignment=2")


def at(s):
    m = re.search(r"@([\d.]+)s", s or "")
    return float(m.group(1)) if m else None


def newest(scn, agent):
    best = None
    for d in (ROOT / "runs").glob(f"sr_2*_{agent}"):
        sm = d / "summary.json"
        if not sm.exists():
            continue
        js = json.loads(sm.read_text())
        if js.get("scenario") == scn and ((d / "cam.mp4").exists() or js.get("wall_t0")):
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


def own_summary(d):
    """Our planner's own summary.json for this logger dir (same name prefix, no agent suffix), or {}."""
    own = sorted(p for p in (ROOT / "runs").iterdir()
                 if p.is_dir() and re.fullmatch(r"sr_\d{8}-\d{6}", p.name) and p.name <= d.name[:18])
    return json.loads((own[-1] / "summary.json").read_text()) if own and (own[-1] / "summary.json").exists() else {}


def subtitles(d, agent, t0, dur, title, path):
    """SRT for the clip from the run's own logs: the title plus, every 0.5 s, speed, our behavior state and TTC
    (CARLA's in-world debug text is too small to read in the capture)."""
    import csv
    ticks = list(csv.DictReader(open(d / "ticks.csv")))
    trans = []
    if agent == "planner":
        for e in own_summary(d).get("behavior_log", []):
            m = re.match(r"([\d.]+)s \w+->(\w+):", e)
            if m:
                trans.append((float(m.group(1)), m.group(2)))
    ts = lambda x: f"{int(x // 3600):02d}:{int(x % 3600 // 60):02d}:{int(x % 60):02d},{int(round((x % 1) * 1000)) % 1000:03d}"
    out, k, n = [], 0, int(dur / 0.5)
    for i in range(n):
        t = t0 + i * 0.5
        while k + 1 < len(ticks) and float(ticks[k + 1]["t"]) <= t:
            k += 1
        r = ticks[k] if ticks else {}
        live = f"{float(r.get('speed') or 0) * 3.6:3.0f} km/h"
        if trans:
            st = [s for tt, s in trans if tt <= t]
            live += f"     behavior: {st[-1] if st else 'LaneFollow'}"
        try:
            ttc = float(r.get("ttc") or "nan")
        except ValueError:
            ttc = float("nan")
        if ttc == ttc:
            live += f"     TTC {ttc:.1f} s"
        out.append(f"{i + 1}\n{ts(i * 0.5)} --> {ts(i * 0.5 + 0.5)}\n{title}\n{live}\n")
    Path(path).write_text("\n".join(out))


def cut(src, t0, dur, dst, srt=None):
    vf = ["-vf", f"subtitles={srt}:force_style='{STYLE}'"] if srt else []
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-ss", f"{max(0.0, t0):.2f}", "-i", str(src), "-t", f"{dur:.2f}",
                    *vf, "-c:v", "libx264", "-preset", "veryfast", "-crf", "23", "-pix_fmt", "yuv420p", "-an", str(dst)],
                   check=True)


def duration(f):
    r = subprocess.run(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", str(f)],
                       capture_output=True, text=True)
    try:
        return float(r.stdout.strip())
    except ValueError:
        return None


def windows_skew():
    """Windows clock minus WSL clock in s (WSL2 can drift, e.g. after sleep); 0 if Windows is not reachable."""
    import time
    try:
        t0 = time.time()
        r = subprocess.run(["powershell.exe", "-NoProfile", "-Command",
                            "[DateTimeOffset]::UtcNow.ToUnixTimeMilliseconds()"], capture_output=True, text=True, timeout=20)
        t1 = time.time()
        return float(r.stdout.strip()) / 1000.0 - (t0 + t1) / 2.0
    except Exception:
        return 0.0


def captures(folder, skew=0.0):
    """Game Bar captures as (file, start, end) on the WSL clock: end = file time - skew, start = end - duration."""
    out = []
    for f in glob.glob(os.path.join(folder, "*.mp4")):
        dur = duration(f)
        if dur:
            end = os.path.getmtime(f) - skew
            out.append((f, end - dur, end))
    return out


def source(d, t_ev, before, after, caps):
    """(video file, offset in it of t_ev - before) for this run's event."""
    if (d / "cam.mp4").exists() and (d / "cam.mp4").stat().st_size > 1000:
        return d / "cam.mp4", t_ev - before
    w0 = json.loads((d / "summary.json").read_text()).get("wall_t0")
    if w0 is None:
        return None, None
    a = w0 + t_ev - before
    for f, start, end in caps:
        if start - 1.0 <= a and a + before + after <= end + 1.0:
            return f, a - start
    return None, None


def main():
    ap = argparse.ArgumentParser()
    users = glob.glob("/mnt/c/Users/*/Videos/Captures")
    ap.add_argument("--captures", default=users[0] if users else "")
    args = ap.parse_args()
    skew = windows_skew() if args.captures.startswith("/mnt/") else 0.0
    caps = captures(args.captures, skew) if args.captures else []
    print(f"Game Bar captures: {len(caps)} in {args.captures or '(none)'}  (Windows - WSL clock: {skew:+.2f} s)")
    OUT.mkdir(exist_ok=True)
    made, lines = {}, ["# Demo clips", "", "ScenarioRunner runs with the CARLA window's view chasing our car "
                       "(`RECORD_VIEW=1`, captured with the Windows Game Bar). Subtitles come from the run's own logs: speed, "
                       "our behavior state, and time-to-collision to whatever is in our path.", ""]
    for name, scn, agent, event, before, after, caption in CLIPS:
        d = newest(scn, agent)
        if d is None:
            print(f"  {name}: no recorded run for {scn}/{agent} (record it with RECORD_VIEW=1)"); continue
        t = event_time(d, event)
        if t is None:
            print(f"  {name}: event '{event}' not found in {d.name}"); continue
        src, off = source(d, t, before, after, caps)
        if src is None:
            print(f"  {name}: no capture covers {scn}/{agent} at t={t:.1f} s (was the Game Bar recording?)"); continue
        dst = OUT / f"{name}.mp4"
        srt = f"/tmp/{name}.srt"
        subtitles(d, agent, t - before, before + after, TITLES.get(name, name), srt)
        cut(src, off, before + after, dst, srt)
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
