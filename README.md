# CARLA Planning and Control Stack

A from-scratch autonomous driving planning and control stack evaluated in the CARLA simulator (0.9.16).
C++17 core (planning, control, geometry) exposed to a Python harness through pybind11.

## Status
- [x] Simulator harness: synchronous mode at 20 Hz, config-driven runs, per-tick logging, CARLA recorder
- [x] Reference path: arc-length cubic splines, curvature, Cartesian/Frenet conversion with windowed projection, bending-energy path smoothing
- [x] Controllers: curvature-limited speed profile, Stanley + PID, kinematic MPC (OSQP) with data-fit understeer feedforward
- [ ] Frenet lattice planner with collision checking and prediction
- [ ] Behavior state machine (lane follow, car following, lane change, junction yield)
- [ ] ScenarioRunner evaluation: cut-in, lead braking, pedestrian crossing, unprotected left

## Layout
- `cpp/` C++ core: `include/carla_plan/` headers, `src/` implementations, `tests/` GoogleTest, `bindings/` pybind11 module
- `python/carla_plan/` harness: config loading, CARLA session management, run logging
- `scripts/` runnable entry points
- `configs/` YAML run configs
- `third_party/agents/` CARLA's route planner and agents (MIT, see LICENSE_CARLA)

## Build
Requires CMake 3.22+, Eigen 3.4, GoogleTest, pybind11, and a Python 3.10 environment with `carla==0.9.16`.

```bash
cmake -S . -B build -G Ninja -DPython_EXECUTABLE="$(which python)" -Dpybind11_DIR="$(python -m pybind11 --cmakedir)"
cmake --build build
ctest --test-dir build --output-on-failure
```

## Run
With a CARLA 0.9.16 server running:

```bash
python scripts/run_route.py                      # drive a route, writes runs/<id>/
python scripts/inspect_path.py                   # reference path and tracking check
python scripts/run_route.py --set world.town=Town05 route.goal_index=20
```

## Results: path tracking (Town03, 355 m route with junction turns and a lane change)
All controllers are scored the same way: car-centre lateral offset from the smoothed reference path,
over steady driving (first and last 5 m excluded). Lateral acceleration is a 0.25 s moving mean of the
measured value. Speed plan for our stack: 30 km/h cruise, 2.5 m/s^2 lateral, 1.5 m/s^2 accel, 3.0 m/s^2 braking.

| Controller | Mean lat. error | p95 lat. error | Max lat. error | p95 lat. accel | Max lat. accel | Time |
|---|---|---|---|---|---|---|
| CARLA BasicAgent (baseline) | 0.300 m | 0.775 m | 1.658 m | 3.33 m/s^2 | 11.63 m/s^2 | 44.8 s |
| Stanley + PID | 0.094 m | 0.288 m | 0.318 m | 2.56 m/s^2 | 3.28 m/s^2 | 50.3 s |
| MPC + PID | 0.070 m | 0.197 m | 0.402 m | 2.73 m/s^2 | 3.82 m/s^2 | 50.3 s |
| MPC + understeer feedforward | **0.041 m** | **0.120 m** | 0.330 m | 2.72 m/s^2 | 3.92 m/s^2 | 50.2 s |

MPC solves a 15-step (1.5 s) QP with OSQP every 50 ms tick: 0.14 ms mean, 0.43 ms max, 0 failed solves.

Findings along the way:
- Front-axle Stanley must not get the usual atan(L*kappa) feedforward: its heading term already supplies the
  steady-state steer, and adding it leaves a (k_soft + v) * L / (k * R) offset (0.82 m on a 20 m circle in test).
- A plain speed look-ahead made the car re-accelerate mid-curve; targeting the minimum planned speed over the
  look-ahead window fixed lateral acceleration overshoot (p95 2.86 to 2.56 m/s^2).
- Both controllers ran wide on every curve with the error sign following curvature: understeer versus the
  kinematic model. A gradient fit from logs (K = 0.64 deg per m/s^2, scripts/fit_understeer.py) added to the MPC
  feedforward cut mean error 41%.
- Known limitation: about 0.3 m at the tightest corner exit (6.6 m radius), from yaw and actuator lag a kinematic
  model does not capture. A dynamic bicycle model or delay compensation would address it.
