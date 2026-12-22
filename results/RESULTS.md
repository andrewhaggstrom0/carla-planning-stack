# Results

Generated 2026-12-21 20:25 from commit `38f60c9` by `scripts/run_final_eval.sh` (CARLA 0.9.16, ScenarioRunner v0.9.16, sync 20 Hz, no background traffic). ScenarioRunner is deterministic in this setup, so robustness comes from scenario variants, not repeats.


### Table 1. ScenarioRunner routes: our stack vs CARLA's BehaviorAgent and BasicAgent

clean = 100% route, 0 collisions, 0 red-light and 0 stop-sign violations. Min clearance / TTC are worst cases over the family (same logger and footprint for every agent; negative clearance = footprints overlap). Comfort from smoothed speed while moving.

| scenario family | agent | runs | clean | collisions | red-light | stop-sign | off-lane % | min clearance m | min TTC s | accel p95 m/s2 | jerk p95 m/s3 | hard brakes/run | time s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| route, light phase 0/15/30/45 s | ours | 4 | 4/4 | 0 | 0 | 0 | 0.00 | - | - | 2.08 | 9.31 | 0.50 | 110.45 |
| route, light phase 0/15/30/45 s | BehaviorAgent | 4 | 0/4 | 0 | 0 | 4 | 1.12 | - | - | 3.15 | 13.81 | 0.75 | 93.09 |
| route, light phase 0/15/30/45 s | BasicAgent | 4 | 0/4 | 0 | 0 | 4 | 1.46 | - | - | 3.98 | 14.26 | 1.00 | 90.81 |
| pedestrian dart-out 30/40/50 m | ours | 3 | 3/3 | 0 | 0 | 0 | 0.00 | 5.58 | 12.79 | 2.30 | 11.25 | 1.33 | 117.55 |
| pedestrian dart-out 30/40/50 m | BehaviorAgent | 3 | 0/3 | 1 | 0 | 3 | 1.46 | -0.21 | - | 3.47 | 14.07 | 1.00 | 92.75 |
| pedestrian dart-out 30/40/50 m | BasicAgent | 3 | 0/3 | 0 | 0 | 3 | 1.46 | 0.03 | - | 4.03 | 14.66 | 1.00 | 90.55 |
| cut-in 40/60/80 m | ours | 3 | 3/3 | 0 | 0 | 0 | 0.00 | 1.07 | 1.53 | 1.91 | 7.24 | 1.00 | 111.90 |
| cut-in 40/60/80 m | BehaviorAgent | 3 | 0/3 | 1 | 0 | 3 | 1.46 | -0.61 | 0.00 | 4.21 | 16.62 | 2.00 | 94.62 |
| cut-in 40/60/80 m | BasicAgent | 3 | 0/3 | 0 | 0 | 3 | 1.46 | 1.08 | 0.72 | 4.33 | 18.53 | 2.00 | 91.58 |
| red-light runner R/L | ours | 2 | 2/2 | 0 | 0 | 0 | 0.00 | 5.97 | 6.36 | 2.06 | 10.09 | 1.00 | 111.33 |
| red-light runner R/L | BehaviorAgent | 2 | 0/2 | 1 | 0 | 2 | 1.02 | -0.70 | 0.00 | 3.84 | 16.32 | 1.50 | 93.38 |
| red-light runner R/L | BasicAgent | 2 | 0/2 | 1 | 0 | 2 | 1.46 | -0.50 | 0.00 | 4.15 | 17.76 | 1.50 | 91.83 |
| Town04 route (new map), delay 0/20 s | ours | 2 | 2/2 | 0 | 0 | 0 | 0.00 | - | - | 1.83 | 6.43 | 1.50 | 255.25 |
| Town04 route (new map), delay 0/20 s | BehaviorAgent | 2 | 0/2 | 2 | 2 | 2 | 0.33 | - | - | 4.39 | 17.82 | 4.50 | 91.18 |
| Town04 route (new map), delay 0/20 s | BasicAgent | 2 | 0/2 | 2 | 2 | 2 | 1.98 | - | - | 4.07 | 16.43 | 2.50 | 89.70 |
| **all** | ours | 14 | 14/14 | 0 | 0 | 0 | 0.00 | 1.07 | 1.53 | 2.05 | 8.98 | 1.00 | 133.09 |
| **all** | BehaviorAgent | 14 | 0/14 | 5 | 2 | 14 | 1.14 | -0.70 | 0.00 | 3.72 | 15.40 | 1.71 | 93.11 |
| **all** | BasicAgent | 14 | 0/14 | 3 | 2 | 14 | 1.53 | -0.50 | 0.00 | 4.10 | 16.07 | 1.50 | 90.91 |

### Table 2. Closed-loop scenarios (run_route, Town03 route, 354 m)

empty road; blocking = parked car to pass; lead = slower car ahead; crossing = car with priority at a two-way stop. a_ref / jerk_ref are the commanded reference (planner only).

| scenario | agent | goal | time_s | collisions | min_clear_m | a_lon_rms | a_ref_max | jerk_ref_p95 | a_lat_p95 | failed | emerg | lane_changes | yields | yield_s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| blocking | ours | True | 111.65 | 0 | 1.21 | 0.7881614523250706 | 2.503742826030805 | 2.6024604112923484 | 2.2 | 0 | 0 | 2 | 0 | 0.0 |
| blocking | BasicAgent | False | 150.0 | 0 | 2.236 | 0.932516595215101 | 8.526512829121203e-15 | 0.0 | 1.1 |  |  | 0 | 0 | 0.0 |
| crossing | ours | True | 113.75 | 0 | 7.594 | 0.770854140498669 | 2.173578623437871 | 2.5167312698005646 | 2.12 | 0 | 0 | 0 | 1 | 2.1 |
| crossing | BasicAgent | True | 44.8 | 0 | 30.926 | 1.2614603186774545 | 8.526512829121203e-15 | 0.0 | 3.26 |  |  | 0 | 0 | 0.0 |
| empty | ours | True | 114.4 | 0 |  | 0.7810453962558221 | 2.418825407737016 | 3.3105729769610592 | 2.09 | 0 | 0 | 0 | 0 | 0.0 |
| empty | BasicAgent | True | 44.85 | 0 |  | 1.273274983459117 | 8.526512829121203e-15 | 0.0 | 3.33 |  |  | 0 | 0 | 0.0 |
| lead | ours | True | 112.3 | 0 | 17.105 | 0.7773262954019945 | 1.8086855773868877 | 2.2343842563246303 | 2.08 | 0 | 0 | 0 | 0 | 0.0 |
| lead | BasicAgent | True | 67.3 | 0 | 5.292 | 1.8877200291283616 | 8.526512829121203e-15 | 0.0 | 2.55 |  |  | 0 | 0 | 0.0 |

### Table 3. Our stack, Step 9.1 vs final (same four base scenarios)

9.2: jerk-limited reference + tapered stop profile, cut-in cars followed from predicted lane entry, CTRV turn-rate decay + lane alignment. 9.3: dense SR route, lights matched like ScenarioRunner judges them, stale-green rule.

| scenario | metric | Step 9.1 | final |
|---|---|---|---|
| route | emergency ticks | 0.00 | 0.00 |
| route | hard brakes | 0.00 | 0.00 |
| route | peak decel m/s2 | 2.58 | 3.66 |
| route | commanded accel max m/s2 | 2.83 | 2.11 |
| route | commanded jerk p95 m/s3 | 3.36 | 2.31 |
| route | min TTC s | - | - |
| route | min clearance m | - | - |
| ped | emergency ticks | 12.00 | 12.00 |
| ped | hard brakes | 1.00 | 1.00 |
| ped | peak decel m/s2 | 23.76 | 23.89 |
| ped | commanded accel max m/s2 | 29.86 | 29.73 |
| ped | commanded jerk p95 m/s3 | 4.22 | 2.51 |
| ped | min TTC s | - | - |
| ped | min clearance m | 5.64 | 5.76 |
| cutin | emergency ticks | 8.00 | 0.00 |
| cutin | hard brakes | 3.00 | 0.00 |
| cutin | peak decel m/s2 | 10.98 | 3.76 |
| cutin | commanded accel max m/s2 | 17.26 | 1.88 |
| cutin | commanded jerk p95 m/s3 | 3.50 | 2.23 |
| cutin | min TTC s | - | 2.49 |
| cutin | min clearance m | 1.08 | 1.08 |
| junction | emergency ticks | 4.00 | 4.00 |
| junction | hard brakes | 1.00 | 2.00 |
| junction | peak decel m/s2 | 10.96 | 11.38 |
| junction | commanded accel max m/s2 | 11.35 | 12.32 |
| junction | commanded jerk p95 m/s3 | 3.80 | 2.61 |
| junction | min TTC s | 6.96 | 8.46 |
| junction | min clearance m | 5.88 | 5.97 |
