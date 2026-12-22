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
