#!/usr/bin/env bash
# Step 10: record the demo runs with the CARLA window's view chasing our car (RECORD_VIEW=1, real-time pacing,
# HUD drawn in the world), captured by the Windows Game Bar, then cut the clips with make_clips.py.
# Usage: ./scripts/record_demo.sh            (all five runs)
#        ./scripts/record_demo.sh cutin_60:planner:sweep junction_r:behavior:sweep   (only these)
set -u
cd "$(dirname "$0")/.."

RUNS=("$@")
if [ ${#RUNS[@]} -eq 0 ]; then
  RUNS=(cutin_60:planner:sweep ped_r40:planner:sweep junction_r:planner:sweep
        junction_r:behavior:sweep town04_route:planner:town04)
fi

# ---- preflight -------------------------------------------------------------------------------------
grep -q RECORD_VIEW scripts/sr_logger.py || { echo "!! sr_logger.py has no RECORD_VIEW: apply patch10b first"; exit 1; }
grep -q windows_skew scripts/make_clips.py || { echo "!! make_clips.py is the old version: apply patch10b first"; exit 1; }
CAPS=$(ls -d /mnt/c/Users/*/Videos/Captures 2>/dev/null | head -1)
[ -n "$CAPS" ] || { echo "!! no Windows Videos/Captures folder found (record one short Game Bar clip once to create it)"; exit 1; }
pkill -INT -f scenario_runner.py 2>/dev/null; sleep 1; pkill -KILL -f scenario_runner.py 2>/dev/null
timeout 30 python -c "import carla; c=carla.Client('localhost',2000); c.set_timeout(20); print('server ok:', c.get_world().get_map().name)" \
  || { echo "!! CARLA server not responding: start it in PowerShell first"; exit 1; }
unset RECORD_CAM
echo "captures folder: $CAPS"
echo "runs: ${RUNS[*]}"

# ---- start recording ---------------------------------------------------------------------------------
echo
echo ">>> Click the CARLA window, press Win+Alt+R to START the Game Bar recording,"
read -r -p ">>> then come back here and press Enter... " _
T_START=$(date +%s)

# ---- the runs ----------------------------------------------------------------------------------------
export RECORD_VIEW=1
for spec in "${RUNS[@]}"; do
  IFS=: read -r scn agent suite <<< "$spec"
  echo "===== $scn / $agent  ($(date +%H:%M:%S))"
  python -u scripts/sr_eval.py --suite "$suite" --only "$scn" --agents "$agent" 2>&1 | grep -E "^== |^   ->|^!!|! CARLA"
done
unset RECORD_VIEW

# ---- stop recording, wait for the file -----------------------------------------------------------------
echo
echo ">>> Click the CARLA window, press Win+Alt+R to STOP the recording,"
read -r -p ">>> then come back here and press Enter... " _
echo "waiting for the Game Bar to finish writing the capture ..."
NEW=""
for k in $(seq 1 60); do
  NEW=$(find "$CAPS" -maxdepth 1 -name "*.mp4" -newermt "@$T_START" 2>/dev/null | head -1)
  if [ -n "$NEW" ]; then
    s1=$(stat -c %s "$NEW"); sleep 3; s2=$(stat -c %s "$NEW")
    [ "$s1" = "$s2" ] && break
  else
    sleep 2
  fi
done
if [ -z "$NEW" ]; then
  echo "!! no new capture in $CAPS since the runs started: was the Game Bar recording? (files there:)"
  ls -lt "$CAPS" | head -5
  exit 1
fi
echo "capture: $NEW ($(du -h "$NEW" | cut -f1))"

# ---- clips -------------------------------------------------------------------------------------------
python scripts/make_clips.py --captures "$CAPS"
ls -la demo/
explorer.exe "$(wslpath -w demo)" 2>/dev/null || true
echo
read -r -p ">>> Clips look right? Commit them (y/n)? " yn
if [ "$yn" = "y" ]; then
  git add scripts demo && git commit -qm "10.1: demo clips (RECORD_VIEW + Game Bar capture) + record_demo.sh" && git push -q && git log --oneline -1
fi
