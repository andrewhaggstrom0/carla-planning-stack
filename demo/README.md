# Demo clips

ScenarioRunner runs with the CARLA window's view chasing our car (`RECORD_VIEW=1`, captured with the Windows Game Bar). Subtitles come from the run's own logs: speed, our behavior state, and time-to-collision to whatever is in our path.

**cutin_follow.mp4** (cutin_60, t = 73-89 s): Cut-in: the merging car is followed from its predicted lane entry, so we ease off instead of braking hard (no emergency, peak decel 3.8 m/s^2; both CARLA agents let it get within 1.3-1.4 s TTC).

**pedestrian_stop.mp4** (ped_r40, t = 69-80 s): Pedestrian darts out from behind an advert board: predicted into our lane, so we stop with 5.8 m to spare (both CARLA agents pass within 0.1 m).

**redlight_runner_ours.mp4** (junction_r, t = 85-100 s): A car runs the red light across our path: we wait for it (TTC never below 4 s).

**redlight_runner_behavior_agent.mp4** (junction_r, t = 71-86 s): CARLA's BehaviorAgent in the same scenario: collision.

**town04_stale_green.mp4** (town04_route, t = 20-35 s): Town04 (a map the stack was never tuned on): the light's phase timing says it turns red before we could clear the junction, so we stop on the stale green instead of meeting a late yellow.

**redlight_runner_side_by_side.mp4**: the same red-light runner, ours (left) vs BehaviorAgent (right), each aligned on its closest moment.
