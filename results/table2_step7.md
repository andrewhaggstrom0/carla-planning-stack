### Table 2. Closed-loop scenarios (run_route, Town03 route, 354 m)

empty road; blocking = parked car to pass; lead = slower car ahead; crossing = car with priority at a two-way stop. a_ref / jerk_ref are the commanded reference (planner only). BasicAgent (CARLA defaults) does not overtake: in blocking it waits behind the parked car until the 150 s limit. The crossing car is released when the ego slows for the stop sign before that junction, so for an agent that does not stop there the conflict never happens (BasicAgent: no yield, 31 m clearance). Lights and stop signs are scored in Table 1.

| scenario | agent | goal | time_s | collisions | min_clear_m | a_lon_rms | a_ref_max | jerk_ref_p95 | a_lat_p95 | failed | emerg | lane_changes | yields | yield_s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| blocking | ours | True | 111.65 | 0 | 1.21 | 0.79 | 2.50 | 2.60 | 2.20 | 0 | 0 | 2 | 0 | 0.00 |
| blocking | BasicAgent | False | 150.00 | 0 | 2.24 | 0.93 | - | - | 1.10 | - | - | 0 | 0 | 0.00 |
| crossing | ours | True | 113.75 | 0 | 7.59 | 0.77 | 2.17 | 2.52 | 2.12 | 0 | 0 | 0 | 1 | 2.10 |
| crossing | BasicAgent | True | 44.80 | 0 | 30.93 | 1.26 | - | - | 3.26 | - | - | 0 | 0 | 0.00 |
| empty | ours | True | 114.40 | 0 | - | 0.78 | 2.42 | 3.31 | 2.09 | 0 | 0 | 0 | 0 | 0.00 |
| empty | BasicAgent | True | 44.85 | 0 | - | 1.27 | - | - | 3.33 | - | - | 0 | 0 | 0.00 |
| lead | ours | True | 112.30 | 0 | 17.11 | 0.78 | 1.81 | 2.23 | 2.08 | 0 | 0 | 0 | 0 | 0.00 |
| lead | BasicAgent | True | 67.30 | 0 | 5.29 | 1.89 | - | - | 2.55 | - | - | 0 | 0 | 0.00 |
