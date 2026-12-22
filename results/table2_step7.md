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
