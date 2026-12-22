# Planning and Control Stack in CARLA

**What:** a from-scratch autonomous driving stack in the CARLA simulator: a behavior state machine, a Frenet lattice
planner with prediction and collision checking, and MPC/PID control. The planning and control core is C++17 with
pybind11 bindings; behavior, traffic rules and evaluation are Python.

**Result:** on 14 ScenarioRunner routes across two maps, including one the stack was never tuned on, it finished all 14
cleanly (no collisions, no red-light or stop-sign violations). CARLA's built-in BehaviorAgent and BasicAgent finished
none of them, with 8 collisions between them. Our worst pedestrian clearance was 5.6 m against contact for both
baselines, and the ride used about half their acceleration and jerk.

**How it works:** each tick an 11-state behavior machine (lane follow, car following, lane changes, junction gap
acceptance, traffic lights, stop signs, emergency stop) sets a target lane, stop line and speed cap. The planner samples
quintic and quartic trajectories in the road's Frenet frame, rejects those that collide with predicted obstacles, and
hands the best one to a 15-step MPC solved with OSQP in about 0.14 ms.

**What I learned:** most of the hard problems were not in the textbook parts. A merging car's prediction kept turning
forever and circled through our lane until the turn rate was made to decay and align with the lane. CARLA's short yellow
lights needed a "stale green" rule driven by the light's phase timing. A silently failing API call in the evaluation
agent made routes loop around city blocks. Each was found by building diagnostics that pointed at the cause instead of
guessing.

**Stack:** C++17, Eigen, OSQP, pybind11, GoogleTest, Python, CARLA 0.9.16, ScenarioRunner, ffmpeg.
Code: github.com/andrewhaggstrom0/carla-planning-stack
