### Table 3. Our stack, Step 9.1 vs final (same four base scenarios)

9.2: jerk-limited reference + tapered stop profile, cut-in cars followed from predicted lane entry, CTRV turn-rate decay + lane alignment. 9.3: dense SR route, lights matched like ScenarioRunner judges them, stale-green rule. Commanded accel max includes the emergency brake command where a genuine hazard required it (pedestrian dart-out, red-light runner).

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
