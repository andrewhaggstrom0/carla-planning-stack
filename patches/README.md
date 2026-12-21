# ScenarioRunner patches (applied to the v0.9.16 tag)
- scenario_runner_v0.9.16_no_background.patch: `SR_NO_BACKGROUND=1` replaces route background traffic with an
  idle never-ending node (deterministic runs; avoids a BackgroundActivity crash on Town03 complex junctions).
  Apply: `cd ~/scenario_runner && git checkout v0.9.16 && git apply ~/carla_plan/patches/scenario_runner_v0.9.16_no_background.patch`
