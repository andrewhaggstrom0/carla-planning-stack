"""Step 2.6: drive a global route with a placeholder follower and log tracking error per tick."""
import argparse
import math

import carla
import numpy as np
from agents.navigation.basic_agent import BasicAgent
from agents.navigation.global_route_planner import GlobalRoutePlanner

from carla_plan import wrap_angle
from carla_plan.config import load_config
from carla_plan.runlog import RunLogger
from carla_plan.sim import CarlaSession


def route_arrays(route):
    xy = np.array([[wp.transform.location.x, wp.transform.location.y] for wp, _ in route])
    yaw = np.radians([wp.transform.rotation.yaw for wp, _ in route])
    return xy, yaw


def tracking_error(x, y, yaw, xy, ryaw, hint):
    """Nearest route point (searched in a window ahead of the last one) -> signed errors.
    lat_err > 0 means the ego is to the RIGHT of the path (CARLA's y axis points right)."""
    lo, hi = max(0, hint - 5), min(len(xy), hint + 40)
    i = lo + int(np.argmin(np.hypot(xy[lo:hi, 0] - x, xy[lo:hi, 1] - y)))
    dx, dy = x - xy[i, 0], y - xy[i, 1]
    lat = -math.sin(ryaw[i]) * dx + math.cos(ryaw[i]) * dy
    return lat, wrap_angle(yaw - ryaw[i]), i


def follow_spectator(world, tf):
    back = tf.get_forward_vector() * -8.0
    loc = tf.location + carla.Location(x=back.x, y=back.y, z=4.0)
    world.get_spectator().set_transform(carla.Transform(loc, carla.Rotation(pitch=-15, yaw=tf.rotation.yaw)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default="configs/default.yaml")
    ap.add_argument("--set", nargs="*", default=[], metavar="KEY=VAL")
    args = ap.parse_args()
    cfg = load_config(args.config, args.set)
    log = RunLogger(cfg)
    print("run dir:", log.dir)

    with CarlaSession(cfg) as sim:
        ego = sim.spawn_ego()
        grp = GlobalRoutePlanner(sim.map, cfg.route.sampling_resolution)
        goal = sim.map.get_spawn_points()[cfg.route.goal_index].location
        route = grp.trace_route(ego.get_location(), goal)
        xy, ryaw = route_arrays(route)
        print(f"route: {len(route)} waypoints")

        for wp, _ in route:  # draw the reference path in the sim window
            sim.world.debug.draw_point(wp.transform.location + carla.Location(z=0.3),
                                       size=0.08, color=carla.Color(0, 200, 255), life_time=200.0)

        agent = BasicAgent(ego, target_speed=cfg.route.target_speed_kmh,
                           opt_dict={"ignore_traffic_lights": True, "ignore_stop_signs": True})
        agent.set_global_plan(route, stop_waypoint_creation=True, clean_queue=True)

        if cfg.run.record:
            sim.client.start_recorder(f"{log.run_id}.log")

        idx, reached, tick = 0, False, 0
        lats, speeds = [], []
        try:
            for tick in range(cfg.run.max_ticks):
                control = agent.run_step()
                ego.apply_control(control)
                frame = sim.tick()

                tf, v = ego.get_transform(), ego.get_velocity()
                speed = math.hypot(v.x, v.y)
                yaw = math.radians(tf.rotation.yaw)
                lat, herr, idx = tracking_error(tf.location.x, tf.location.y, yaw, xy, ryaw, idx)
                lats.append(lat)
                speeds.append(speed)
                log.log(dict(frame=frame, t=round(tick * cfg.world.fixed_delta_seconds, 3),
                             x=tf.location.x, y=tf.location.y, yaw=yaw, speed=speed,
                             steer=control.steer, throttle=control.throttle, brake=control.brake,
                             lat_err=lat, heading_err=herr, route_idx=idx))
                follow_spectator(sim.world, tf)

                if agent.done():
                    reached = True
                    break
        finally:
            if cfg.run.record:
                sim.client.stop_recorder()

    lat_abs = np.abs(lats) if lats else np.array([0.0])
    summary = dict(
        run_id=log.run_id, reached_goal=reached, ticks=tick + 1,
        sim_time_s=round((tick + 1) * cfg.world.fixed_delta_seconds, 2),
        route_waypoints=len(xy), mean_abs_lat_err_m=round(float(lat_abs.mean()), 3),
        p95_abs_lat_err_m=round(float(np.percentile(lat_abs, 95)), 3),
        max_abs_lat_err_m=round(float(lat_abs.max()), 3),
        mean_speed_mps=round(float(np.mean(speeds)) if speeds else 0.0, 2),
        recorder_file=f"{log.run_id}.log (server side)" if cfg.run.record else None,
    )
    log.close(summary)
    for k, val in summary.items():
        print(f"  {k}: {val}")


if __name__ == "__main__":
    main()
