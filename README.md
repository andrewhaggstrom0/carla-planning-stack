# CARLA Planning and Control Stack

A from-scratch autonomous driving stack (behavior state machine, Frenet lattice planner, prediction, MPC/PID control)
built and evaluated in CARLA 0.9.16. The planning and control core is C++17 (13 modules, 103 GoogleTests) exposed to a
Python harness through pybind11; behavior, traffic rules and evaluation are Python (41 tests).

**Headline result.** On 14 ScenarioRunner routes across two maps (a Town03 scenario sweep plus a Town04 route the stack
was never tuned on), this stack finished **14/14 clean**: full route, **0 collisions, 0 red-light and 0 stop-sign
violations**. CARLA's own BehaviorAgent and BasicAgent finished **0/14** (5 and 3 collisions, every stop sign rolled).
Worst-case pedestrian clearance was 5.6 m versus contact for both baselines, worst cut-in time-to-collision 1.53 s versus
0.72 s and 0, and the ride used about half the baselines' acceleration and jerk.

| | ours | CARLA BehaviorAgent | CARLA BasicAgent |
|---|---|---|---|
| clean runs (route done, 0 collisions, 0 violations) | **14/14** | 0/14 | 0/14 |
| collisions | **0** | 5 | 3 |
| red-light / stop-sign violations | **0 / 0** | 2 / 14 | 2 / 14 |
| worst min clearance | **1.07 m** | -0.70 m (contact) | -0.50 m (contact) |
| worst min time-to-collision | **1.53 s** | 0 | 0 |
| accel p95 / jerk p95 | **2.05 m/s² / 8.98 m/s³** | 3.72 / 15.40 | 4.10 / 16.07 |

Full tables: [`results/RESULTS.md`](results/RESULTS.md). Demo clips: [`demo/`](demo/README.md).

![Red-light runner: ours (left) waits, BehaviorAgent (right) is hit](demo/redlight_runner_side_by_side.gif)

## Demo clips

Recorded from the evaluation runs; subtitles are generated from each run's own logs (speed, behavior state, TTC).

- [`cutin_follow.mp4`](demo/cutin_follow.mp4): a parked car pulls out in front of us. It is followed from its *predicted*
  lane entry, so we ease off (peak 3.8 m/s²) instead of emergency braking.
- [`pedestrian_stop.mp4`](demo/pedestrian_stop.mp4): a pedestrian darts out from behind an advert board; predicted into our
  lane, we stop with 5.8 m to spare. Both CARLA agents pass within 0.1 m.
- [`redlight_runner_side_by_side.mp4`](demo/redlight_runner_side_by_side.mp4): a car runs the red light across our path.
  We wait; BehaviorAgent is hit.
- [`town04_stale_green.mp4`](demo/town04_stale_green.mp4): on Town04, CARLA's light timing says it turns red before we
  could clear the junction, so we stop on the "stale" green rather than meet a late yellow.

## Architecture

```mermaid
flowchart LR
  subgraph World["CARLA 0.9.16 (sync, 20 Hz)"]
    MAP["Map, lights, stop signs"]
    ACT["Other actors"]
  end
  subgraph Py["Python: perception and decisions"]
    TRK["Obstacle tracker<br/>pose, speed, yaw rate,<br/>lane heading"]
    LANES["Lane map + corridor"]
    TC["Traffic control<br/>lights, stop signs,<br/>time to red"]
    JX["Junction gap acceptance"]
    FSM["Behavior FSM<br/>11 states"]
  end
  subgraph Core["C++ core (pybind11)"]
    PRED["Prediction<br/>CV / CTRV, turn-rate decay,<br/>lane alignment"]
    LAT["Frenet lattice planner<br/>quintic d(t), quartic s(t)"]
    COL["Collision check<br/>3-circle footprint vs<br/>predicted boxes"]
    SEL["Trajectory selection"]
    IDM["IDM car following"]
    MPC["Kinematic MPC, OSQP<br/>15 steps x 0.1 s"]
    PID["Speed PID"]
  end
  ACT --> TRK --> PRED
  MAP --> LANES & TC
  TRK --> JX
  LANES & TC & JX & PRED --> FSM
  FSM -- "target lane, stop line,<br/>speed cap" --> LAT
  PRED --> COL
  LAT --> COL --> SEL
  IDM --> SEL
  SEL -- "reference path + v_ref" --> MPC & PID
  MPC -- steer --> World
  PID -- "throttle / brake" --> World
```

**Behavior FSM** (`python/carla_plan/behavior.py`): `LaneFollow`, `Follow`, `ChangeLeft/Right`, `StopForObstacle`,
`EmergencyStop`, `JunctionApproach/Yield/Cross`, `TrafficLightStop`, `StopSign`. Each tick it emits a directive: target
lateral offset, allowed lanes, a stop line and a speed cap. Passing a blocker, returning to the route lane, junction gap
acceptance (4.5 s critical gap), red/yellow lights, a "stale green" rule (stop if the light's phase timing says red comes
before our tail clears the line, latched until it goes red) and full stops at stop signs all live here.

**Planner** (`cpp/src/frenet_planner.cpp`, `trajectory_selection.cpp`, `planning_loop.py`): a lattice of quintic lateral and
quartic longitudinal polynomials in the Frenet frame of a smoothed route, filtered for curvature, acceleration and the
lane corridor, checked against predicted obstacles, and ranked by cost. The speed reference goes through a time-optimal,
jerk-limited slew and a tapered stop-line profile, with IDM car following on top. A merging car is followed as a lead from
its predicted lane entry.

**Prediction** (`cpp/src/prediction.cpp`): constant velocity or CTRV, with the turn rate decaying (tau 1 s) and, for
vehicles in a known lane, the heading relaxing to the lane's. Plain CTRV holds a merging car's turn rate for the whole
horizon and sends it circling through our lane, which made the planner find no safe plan during every cut-in.

**Control** (`cpp/src/mpc.cpp`, `control.cpp`): a 15-step kinematic bicycle MPC solved with OSQP every tick (0.14 ms mean),
with an understeer feedforward fitted from logs, plus a speed PID with anti-windup.

## Evaluation

All numbers in `results/` come from one commit via `scripts/run_final_eval.sh`.

- **ScenarioRunner (v0.9.16, route mode).** Four Town03 scenario families with variants: the plain route at four
  traffic-light phases (start delay 0/15/30/45 s), a pedestrian dart-out at 30/40/50 m, a cut-in at 40/60/80 m, and a
  red-light runner from the right and left; plus a 411 m Town04 route with 4 lights. Every agent (ours, BehaviorAgent,
  BasicAgent) uses only a GNSS sensor plus ground truth, and the same logger computes clearance (our 3-circle footprint),
  time-to-collision and comfort for all of them. With background traffic off, ScenarioRunner is deterministic here, so
  robustness comes from the variants, not from repeats.
- **Closed-loop scenarios** (`scripts/eval_step7.py`, Town03, 354 m route): empty road, a parked car to pass, a slower lead
  car, and a crossing car with priority at a two-way stop.

Table 1 is above; Tables 2 and 3 (closed loop vs BasicAgent, and this stack before and after the Step 9 fixes) are in
[`results/RESULTS.md`](results/RESULTS.md). The price of the clean record is time: about 20 s slower than the baselines per
Town03 run, mostly from actually stopping at the stop sign and slowing for junctions.

### Path tracking (Town03, 355 m route with junction turns and a lane change)

| Controller | Mean lat. error | p95 lat. error | Max lat. error | p95 lat. accel |
|---|---|---|---|---|
| CARLA BasicAgent (baseline) | 0.300 m | 0.775 m | 1.658 m | 3.33 m/s² |
| Stanley + PID | 0.094 m | 0.288 m | 0.318 m | 2.56 m/s² |
| MPC + PID | 0.070 m | 0.197 m | 0.402 m | 2.73 m/s² |
| MPC + understeer feedforward | **0.041 m** | **0.120 m** | 0.330 m | 2.72 m/s² |

## Problems worth telling

- **The route that looped.** Our ScenarioRunner agent called `CarlaDataProvider.get_ego_vehicle_route()`, which does not
  exist in v0.9.16; a `try/except` hid it and a fallback re-planned between downsampled route points 1 m apart, so CARLA's
  route planner drove around the block whenever a point fell slightly behind the last. On Town03 a loop-cutting
  workaround happened to recover a usable path; on Town04 it produced 1197 m of junk for a 411 m route. Fix: keep the dense
  route ScenarioRunner passes to `set_global_plan`.
- **Lights inside junctions.** A Town04 light's stop line sits inside a junction complex where connector lanes overlap, so
  matching it to our lane by road and lane id failed. Lights are now found the way ScenarioRunner judges them (trigger
  volume walked to the junction entry) and matched by geometry; near misses are reported with a reason.
- **Stale greens.** CARLA's short yellows turned late-yellow commits into red-light violations. Using the light's phase
  timing, the FSM stops on a green that will end before we clear; the first version flip-flopped as the car sped up, so
  the decision is now latched until the light goes red.
- **A jerk limiter that made things worse.** A naive jerk clamp on the speed reference overshot and sat in a limit cycle at
  plus/minus the limit; a time-optimal limiter (only as fast as the rate can still be brought back to zero) with a small
  deadband fixed it.
- **Evaluation infrastructure.** ScenarioRunner's route time budget (0.4 s/m) cannot absorb red-light waits; Town04
  keypoints written at z = 0 snapped to roads under overpasses; CARLA's Traffic Manager went stale after ScenarioRunner
  runs and froze scripted cars; an extra RGB camera froze this laptop's GPU, so demo clips are captured from the CARLA
  window with the spectator chasing the car.

## Limitations

- Pedestrians darting out inside braking distance still need an emergency stop (correct, but harsh).
- One late conflict at a stop-sign junction (cut-in at 80 m) still triggers a brief emergency stop; the run stays clean.
- Measured jerk partly reflects CARLA's drivetrain (a throttle lunge near 6 m/s), not the planner.
- The left-kerb pedestrian variant cannot be set up by ScenarioRunner on this road, so it is not in the sweep.
- Background traffic is off, and two maps is still a small sample.

## Layout

- `cpp/`: C++ core (`include/carla_plan/`, `src/`, `tests/` GoogleTest, `bindings/` pybind11)
- `python/carla_plan/`: planning loop, behavior FSM, lanes, junctions, traffic control, obstacle tracking, CARLA session
- `scripts/`: `run_route.py` (closed loop), `eval_step7.py`, ScenarioRunner agents (`planner_logged_agent.py`,
  `behavior_gnss_agent.py`, `npc_gnss_agent.py`), `sr_eval.py`, `final_tables.py`, `run_final_eval.sh`, `record_demo.sh`,
  `make_clips.py`, diagnostics (`lights_check.py`, `hard_brakes.py`, `diag_run.py`, `diag_route.py`)
- `scenarios/`: ScenarioRunner route files; `configs/`: YAML run configs; `patches/`: the two ScenarioRunner patches
- `results/`: final CSV and markdown tables; `demo/`: clips

## Build and run

Requires CMake 3.22+, Eigen 3.4, GoogleTest, pybind11, Python 3.10 with `carla==0.9.16`, and a CARLA 0.9.16 server.

```bash
cmake -S . -B build -G Ninja -DPython_EXECUTABLE="$(which python)" -Dpybind11_DIR="$(python -m pybind11 --cmakedir)"
cmake --build build
ctest --test-dir build --output-on-failure      # 103 C++ tests
python -m pytest -q python/tests                # 41 Python tests

python scripts/run_route.py                      # drive the Town03 route closed loop, writes runs/<id>/
python scripts/eval_step7.py                     # the four closed-loop scenarios
```

ScenarioRunner: check out tag `v0.9.16` next to this repo, apply `patches/scenario_runner_v0.9.16_no_background.patch`
(turns off background traffic with `SR_NO_BACKGROUND=1` and makes the route time budget configurable), then:

```bash
python scripts/sr_eval.py --suite base           # 4 scenarios x 3 agents
./scripts/run_final_eval.sh                      # everything in results/ (about 25 min)
./scripts/record_demo.sh                         # demo runs for the clips (Windows Game Bar capture)
```
