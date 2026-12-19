# CARLA Planning and Control Stack

A from-scratch autonomous driving planning and control stack evaluated in the CARLA simulator (0.9.16).
C++17 core (planning, control, geometry) exposed to a Python harness through pybind11.

## Status
- [x] Simulator harness: synchronous mode at 20 Hz, config-driven runs, per-tick logging, CARLA recorder
- [x] Reference path: arc-length cubic splines, curvature, Cartesian/Frenet conversion with windowed projection, bending-energy path smoothing
- [ ] Controllers: curvature-limited speed profile, Stanley + PID, kinematic MPC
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
