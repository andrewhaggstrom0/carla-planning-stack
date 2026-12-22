#!/usr/bin/env bash
# Step 9.4: every number in results/ from one commit. CARLA server up; ~2.5 h. Each stage keeps its CSV in
# results/, so a stage can be re-run alone and final_tables.py re-run at the end.
cd "$(dirname "$0")/.."
mkdir -p results
stage() { echo "===== $1 ($(date +%H:%M))"; }
stage "1/4 ScenarioRunner Town03 sweep: 12 variants x 3 agents"
python scripts/sr_eval.py --suite sweep && cp runs/sr_runs.csv results/sr_runs_town03.csv
stage "2/4 ScenarioRunner Town04: 2 variants x 3 agents"
python scripts/sr_eval.py --suite town04 && cp runs/sr_runs.csv results/sr_runs_town04.csv
stage "3/4 closed-loop scenarios, our stack"
python scripts/eval_step7.py && cp runs/eval_planner.csv results/step7_planner.csv
stage "4/4 closed-loop scenarios, BasicAgent"
python scripts/eval_step7.py --controller basic_agent && cp runs/eval_basic_agent.csv results/step7_basic_agent.csv \
  || echo "(BasicAgent closed-loop run failed: table 2 shows our stack only)"
stage "tables"
python scripts/final_tables.py
