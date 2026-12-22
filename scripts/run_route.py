"""Drive a route with one of four controllers, scored the same way (car-centre
Frenet d vs the smoothed path, steady driving only, s in [5 m, L - 5 m]):
  stanley      front-axle Stanley + PID on our speed profile
  mpc          rear-axle lateral MPC (OSQP) + the same PID and speed profile
  planner      Frenet lattice planner at 10 Hz; MPC + PID track the chosen trajectory
  basic_agent  CARLA's BasicAgent baseline
Optional test obstacle (scenario.obstacle=parked): a parked car at route s = scenario.obstacle_s,
offset scenario.obstacle_d (+ = right). The planner sees every vehicle/walker via ground truth."""
import argparse
import csv
import math

import carla
import numpy as np
from agents.navigation.basic_agent import BasicAgent

from carla_plan import (CollisionParams, FeasibilityLimits, LongitudinalPid, MotionModel,
                        MpcController, MpcParams, PidGains, PredictionParams, SpeedLimits,
                        SpeedProfile, StanleyController, StanleyGains, VehicleParams, predict_all,
                        wrap_angle)
from carla_plan.actors import ObstacleTracker, min_clearance
from carla_plan.config import load_config
from carla_plan.lanes import build_lane_map
from carla_plan.traffic_control import TrafficControl
from carla_plan.planning_loop import PlannerTracker, inflate_vrus
from carla_plan.routing import plan_reference, plan_speed
from carla_plan.runlog import RunLogger
from carla_plan.sim import CarlaSession

CONTROLLERS = ("stanley", "mpc", "planner", "basic_agent")
SCORE_MARGIN_M = 5.0   # skip spawn transient and final stop when scoring
CREEP_SPEED = 1.0      # m/s; profile starts here so the min-over-window target is never 0 at rest


def vehicle_geometry(ego):
    """Wheelbase, max road-wheel angle, and axle offsets along the heading, from CARLA physics."""
    wheels = ego.get_physics_control().wheels
    raw = [np.array([w.position.x, w.position.y]) for w in wheels]
    scale = 0.01 if np.linalg.norm((raw[0] + raw[1]) / 2 - (raw[2] + raw[3]) / 2) > 50 else 1.0  # cm?
    pos = [p * scale for p in raw]
    front, rear = (pos[0] + pos[1]) / 2, (pos[2] + pos[3]) / 2
    tf = ego.get_transform()
    yaw = math.radians(tf.rotation.yaw)
    fwd = np.array([math.cos(yaw), math.sin(yaw)])
    loc = np.array([tf.location.x, tf.location.y])
    return dict(wheelbase=float(np.linalg.norm(front - rear)),
                max_steer=math.radians(wheels[0].max_steer_angle),
                front_offset=float((front - loc) @ fwd),
                rear_offset=float((rear - loc) @ fwd),
                wheel_units="cm" if scale == 0.01 else "m")


def save_reference(run_dir, path, prof):
    with open(run_dir / "reference.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["s", "x", "y", "heading", "curvature", "v_ref"])
        for s in np.arange(0.0, path.length, 0.5):
            p = path.position(s)
            w.writerow([round(s, 2), p[0], p[1], path.heading(s), path.curvature(s), prof.speed(s)])


def speed_target(prof, s_from, s_to, n=6):
    """Slowest planned speed between the front axle and the look-ahead point: brake early for a
    curve, but never speed back up until the whole window has cleared it."""
    window = np.linspace(s_from, s_to, n)
    v_win = [prof.speed(x) for x in window]
    k = int(np.argmin(v_win))
    return v_win[k], prof.accel(window[k])


def follow_spectator(world, tf):
    back = tf.get_forward_vector() * -8.0
    loc = tf.location + carla.Location(x=back.x, y=back.y, z=4.0)
    world.get_spectator().set_transform(carla.Transform(loc, carla.Rotation(pitch=-15, yaw=tf.rotation.yaw)))


def draw_plan(world, arr, life_time):
    """Chosen trajectory as orange dots (every 3rd point) slightly above the road."""
    for row in arr[::3]:
        world.debug.draw_point(carla.Location(x=float(row[3]), y=float(row[4]), z=0.5), size=0.06,
                               color=carla.Color(255, 120, 0), life_time=life_time)


def spawn_parked_car(sim, path, s, d):
    """A parked car (hand brake on) centred at route (s, d), facing along the route."""
    p = path.position(s) if d == 0.0 else path.to_cartesian(s, d)
    wp = sim.map.get_waypoint(carla.Location(x=float(p[0]), y=float(p[1]), z=0.0), project_to_road=True)
    tf = carla.Transform(carla.Location(x=float(p[0]), y=float(p[1]), z=wp.transform.location.z + 0.3),
                         carla.Rotation(yaw=math.degrees(path.heading(s))))
    bp = sim.world.get_blueprint_library().find("vehicle.tesla.model3")
    car = sim.world.try_spawn_actor(bp, tf)
    if car is None:
        raise SystemExit(f"could not spawn the parked car at s={s}, d={d} (spot occupied?)")
    car.apply_control(carla.VehicleControl(hand_brake=True))
    return car


def spawn_lead_car(sim, path, s, speed_kmh):
    """A car on the route at s, driven by CARLA's Traffic Manager along OUR route at speed_kmh."""
    p = path.position(s)
    wp = sim.map.get_waypoint(carla.Location(x=float(p[0]), y=float(p[1]), z=0.0), project_to_road=True)
    tf = carla.Transform(carla.Location(x=float(p[0]), y=float(p[1]), z=wp.transform.location.z + 0.3),
                         carla.Rotation(yaw=math.degrees(path.heading(s))))
    car = sim.world.try_spawn_actor(sim.world.get_blueprint_library().find("vehicle.tesla.model3"), tf)
    if car is None:
        raise SystemExit(f"could not spawn the lead car at s={s} (spot occupied?)")
    tm = sim.tm                      # the session's own Traffic Manager (fresh port per process)
    tm.set_synchronous_mode(True)
    car.set_autopilot(True, tm.get_port())
    tm.set_desired_speed(car, float(speed_kmh))
    tm.ignore_lights_percentage(car, 100.0)   # our stack ignores lights too
    tm.auto_lane_change(car, False)
    tm.ignore_lights_percentage(car, 100.0)
    tm.ignore_signs_percentage(car, 100.0)
    route_pts = [path.position(x) for x in np.arange(s + 10.0, path.length, 10.0)]
    tm.set_path(car, [carla.Location(x=float(q[0]), y=float(q[1]), z=wp.transform.location.z)
                      for q in route_pts])
    return car, tm


def spawn_crossing_car(sim, path, s_j, approach, speed_kmh):
    """A car on a lane that CROSSES our route inside the junction near route s_j (the connection
    closest to 90 deg). It waits on its hand brake `approach` m before that lane's junction entry
    until release_crossing_car(); then the Traffic Manager drives it through at speed_kmh, ignoring
    lights, signs and other vehicles, us included: we must yield."""
    route = [(sv, np.asarray(path.position(sv)))
             for sv in np.arange(max(0.0, s_j - 25.0), min(path.length, s_j + 25.0), 0.5)]
    jwp = None
    for sv, q in sorted(route, key=lambda r: abs(r[0] - s_j)):
        w = sim.map.get_waypoint(carla.Location(x=float(q[0]), y=float(q[1]), z=0.0), project_to_road=True)
        if w.is_junction:
            jwp = w
            break
    if jwp is None:
        raise SystemExit(f"no junction within 25 m of route s={s_j}")
    best = None
    for entry, exit_ in jwp.get_junction().get_waypoints(carla.LaneType.Driving):
        pts, w = [], entry
        for _ in range(300):
            pts.append(w)
            if w.transform.location.distance(exit_.transform.location) < 1.0:
                break
            nxt = w.next(0.5)
            if not nxt:
                break
            w = nxt[0]
        hit = None
        for k, w in enumerate(pts):
            loc = w.transform.location
            dmin, s_hit = min((math.hypot(loc.x - q[0], loc.y - q[1]), sv) for sv, q in route)
            if dmin < 1.0:
                hit = (k, s_hit, w)
                break
        if hit is None:
            continue
        k, s_hit, w = hit
        ang = abs((math.radians(w.transform.rotation.yaw) - path.heading(s_hit) + math.pi) % (2 * math.pi) - math.pi)
        if 0.785 < ang < math.pi - 0.785:
            score = abs(ang - math.pi / 2)
            if best is None or score < best[0]:
                best = (score, entry, pts, 0.5 * k, s_hit, ang)
    if best is None:
        raise SystemExit(f"no lane crosses our route in the junction near s={s_j}")
    _, entry, pts, l_c, s_c, ang = best
    back = entry.previous(approach)
    start = back[0] if back else entry
    tf = start.transform
    tf.location.z += 0.3
    car = sim.world.try_spawn_actor(sim.world.get_blueprint_library().find("vehicle.tesla.model3"), tf)
    if car is None:
        raise SystemExit("could not spawn the crossing car (spot occupied?)")
    car.apply_control(carla.VehicleControl(hand_brake=True, brake=1.0))
    locs, w = [p_.transform.location for p_ in pts[::4]], pts[-1]
    for _ in range(20):                                  # 40 m past the junction exit
        nxt = w.next(2.0)
        if not nxt:
            break
        w = nxt[0]
        locs.append(w.transform.location)
    print(f"crossing car: conflict at route s={s_c:.1f}, {approach + l_c:.0f} m from it, "
          f"crossing angle {math.degrees(ang):.0f} deg")
    return dict(car=car, released=False, s_conflict=s_c, dist=approach + l_c, speed=speed_kmh, locs=locs)


def release_crossing_car(sim, cr):
    tm = sim.tm                      # the session's own Traffic Manager (fresh port per process)
    tm.set_synchronous_mode(True)
    car = cr["car"]
    car.apply_control(carla.VehicleControl(hand_brake=False))
    car.set_autopilot(True, tm.get_port())
    tm.set_desired_speed(car, float(cr["speed"]))
    tm.ignore_lights_percentage(car, 100.0)
    tm.ignore_signs_percentage(car, 100.0)
    tm.ignore_vehicles_percentage(car, 100.0)
    tm.auto_lane_change(car, False)
    tm.set_path(car, cr["locs"])
    cr["released"] = True


def main():
    import os as _os0
    _os0.environ.setdefault("CARLA_TM_PORT", str(8100 + _os0.getpid() % 800))
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default="configs/default.yaml")
    ap.add_argument("--set", nargs="*", default=[], metavar="KEY=VAL")
    args = ap.parse_args()
    cfg = load_config(args.config, args.set)
    c = cfg.control
    ctrl = c.controller
    if ctrl not in CONTROLLERS:
        raise SystemExit(f"control.controller must be one of {CONTROLLERS}, got {ctrl!r}")
    sc = cfg.scenario
    cfg.run.name = f"{cfg.run.name}_{ctrl}" + ("" if sc.obstacle == "none" else f"_{sc.obstacle}")
    log = RunLogger(cfg)
    print("run dir:", log.dir)
    dt = cfg.world.fixed_delta_seconds

    with CarlaSession(cfg) as sim:
        ego = sim.spawn_ego()
        geo = vehicle_geometry(ego)
        print("vehicle:", {k: (round(v, 3) if isinstance(v, float) else v) for k, v in geo.items()})

        goal = sim.map.get_spawn_points()[cfg.route.goal_index].location
        route, path = plan_reference(sim.map, cfg, ego.get_location(), goal)
        prof = plan_speed(path, cfg, v_start=CREEP_SPEED)
        save_reference(log.dir, path, prof)
        print(f"path {path.length:.1f} m")
        for s in np.arange(0.0, path.length, 2.0):
            p = path.position(s)
            sim.world.debug.draw_point(carla.Location(x=p[0], y=p[1], z=0.3), size=0.08,
                                       color=carla.Color(0, 200, 255), life_time=200.0)

        vp = VehicleParams(wheelbase=geo["wheelbase"], max_steer=geo["max_steer"])
        pid = LongitudinalPid(PidGains(kp=c.pid_kp, ki=c.pid_ki, kff=c.pid_kff, i_max=c.pid_i_max))
        if ctrl == "stanley":
            stanley = StanleyController(vp, StanleyGains(k=c.stanley_k, k_soft=c.stanley_k_soft))
        elif ctrl in ("mpc", "planner"):
            mp = MpcParams()
            mp.horizon, mp.dt, mp.ctrl_dt = int(c.mpc_horizon), c.mpc_dt, dt
            mp.q_ey, mp.q_epsi, mp.q_terminal = c.mpc_q_ey, c.mpc_q_epsi, c.mpc_q_terminal
            mp.r_delta, mp.r_rate, mp.max_steer_rate = c.mpc_r_delta, c.mpc_r_rate, c.mpc_max_steer_rate
            mp.understeer_gain = c.mpc_understeer_gain
            mpc = MpcController(vp, mp)
            if ctrl == "planner":
                # cruise profile: same curvature/accel limits, but no stop at the end of the route;
                # the planner's stopping maneuvers bring the car to rest at the goal
                v_max = cfg.route.target_speed_kmh / 3.6
                cruise = SpeedProfile(path, SpeedLimits(v_max, c.a_lat_max, c.a_accel, c.a_decel),
                                      CREEP_SPEED, v_max)
                tracker = PlannerTracker(path, cruise, mpc, pid, limits=FeasibilityLimits())
                print(f"planner: stop line at s = {tracker.s_stop:.1f} m (rear axle)")
        else:
            agent = BasicAgent(ego, target_speed=cfg.route.target_speed_kmh,
                               opt_dict={"ignore_traffic_lights": True, "ignore_stop_signs": True})
            agent.set_global_plan(route, stop_waypoint_creation=True, clean_queue=True)

        # ---- other road users (Step 6) ----
        extras = []                      # actors we spawn here and must destroy before leaving
        autopilots = []                  # (actor, traffic manager) to switch off before destroying
        crossing = None
        if sc.obstacle == "parked":
            extras.append(spawn_parked_car(sim, path, sc.obstacle_s, sc.obstacle_d))
            print(f"parked car at s={sc.obstacle_s} d={sc.obstacle_d:+.1f}")
        elif sc.obstacle == "lead":
            lead, lead_tm = spawn_lead_car(sim, path, sc.lead_s, sc.lead_speed_kmh)
            extras.append(lead)
            autopilots.append((lead, lead_tm))
            print(f"lead car at s={sc.lead_s} driving the route at {sc.lead_speed_kmh} km/h")
        elif sc.obstacle == "crossing":
            import os as _os
            c_s = float(_os.environ.get("CROSS_S", 260.0))
            c_v = float(_os.environ.get("CROSS_SPEED", 25.0))
            crossing = spawn_crossing_car(sim, path, c_s, float(_os.environ.get("CROSS_APPROACH", 25.0)), c_v)
            # release so both reach the conflict point together (us at the 5 m/s junction approach)
            crossing["release_s"] = (crossing["s_conflict"] - crossing["dist"] * 5.0 / (c_v / 3.6)
                                     + float(_os.environ.get("CROSS_LEAD", -15.0)))   # TM needs ~2 s to get going
            # "slow" (default): release when we drop below CROSS_V within 35 m of the conflict point, i.e.
            # while stopping at the stop sign: it then arrives ~3 s after our full stop ends -> we must yield.
            # "pos": the old position trigger (release_s), from before stop signs were obeyed.
            crossing["release_mode"] = _os.environ.get("CROSS_RELEASE", "slow")
            crossing["release_v"] = float(_os.environ.get("CROSS_V", 3.0))
            extras.append(crossing["car"])
        elif sc.obstacle != "none":
            raise SystemExit(f"scenario.obstacle must be none, parked, lead or crossing, got {sc.obstacle!r}")
        bb = ego.bounding_box
        cp = CollisionParams()
        cp.ego_length, cp.ego_width = 2.0 * bb.extent.x, 2.0 * bb.extent.y
        cp.rear_to_center = bb.location.x - geo["rear_offset"]
        obs_tracker = ObstacleTracker(sim.world, ego.id, max_range=cfg.planner.obstacle_range)
        pp = PredictionParams()
        pp.model = MotionModel.CTRV if cfg.planner.prediction == "ctrv" else MotionModel.CONSTANT_VELOCITY
        collisions = []
        col_sensor = sim.world.spawn_actor(sim.world.get_blueprint_library().find("sensor.other.collision"),
                                           carla.Transform(), attach_to=ego)
        col_sensor.listen(lambda e: collisions.append((e.frame, e.other_actor.type_id)))
        extras.append(col_sensor)
        cp.safety_margin = cfg.planner.safety_margin
        if ctrl == "planner":
            tracker.collision = cp
            if cfg.planner.use_lanes:
                tracker.lane_map = build_lane_map(sim.map, path)
                tracker._tc = TrafficControl(sim.world, sim.map, path)
                print('planner: traffic control:', tracker._tc.summary())
                tracker.limits.d_min, tracker.limits.d_max = -10.0, 10.0   # the lane corridor decides
                print("planner: lane-aware corridor from the CARLA map")
            else:
                tracker.limits.d_min, tracker.limits.d_max = cfg.planner.d_min, cfg.planner.d_max
        sim.tick()                       # let the parked car settle before driving

        if cfg.run.record:
            sim.client.start_recorder(f"{log.run_id}.log")

        s_ctrl, s_center, reached, tick = 0.0, 0.0, False, 0
        lat, herr_abs, alat, speeds, s_hist, solve_ms, unsolved = [], [], [], [], [], [], 0
        clearances = []
        try:
            for tick in range(cfg.run.max_ticks):
                tf = ego.get_transform()
                vel = ego.get_velocity()
                v = math.hypot(vel.x, vel.y)
                yaw = math.radians(tf.rotation.yaw)
                cx, cy = tf.location.x, tf.location.y
                cyaw, syaw = math.cos(yaw), math.sin(yaw)

                rx, ry = cx + geo["rear_offset"] * cyaw, cy + geo["rear_offset"] * syaw
                obstacles = obs_tracker.update(tick * dt, cx, cy)
                if obstacles:
                    clearances.append(min_clearance(cp, rx, ry, yaw, obstacles))

                fc = path.to_frenet(cx, cy, s_center - 5.0, s_center + 20.0)  # scoring
                s_center = fc.s
                herr = wrap_angle(yaw - path.heading(fc.s))
                if crossing is not None and not crossing["released"] and (
                        fc.s >= crossing["release_s"] if crossing["release_mode"] == "pos" else
                        (crossing["s_conflict"] - 35.0 <= fc.s < crossing["s_conflict"]
                         and v < crossing["release_v"])):
                    release_crossing_car(sim, crossing)
                    print(f"crossing car released at ego s={fc.s:.1f}")
                if (crossing is not None and crossing["released"] and fc.s < crossing["s_conflict"] + 5.0
                        and __import__("os").environ.get("CROSS_DEBUG")):
                    crossing.setdefault("k", 0)
                    crossing["k"] += 1
                    if crossing["k"] % 20 == 1:          # once a second at 20 Hz
                        cl, cv = crossing["car"].get_location(), crossing["car"].get_velocity()
                        cp_ = path.position(crossing["s_conflict"])
                        print(f"   ego s={fc.s:6.1f} | crossing car v={math.hypot(cv.x, cv.y):4.1f} m/s, "
                              f"{math.hypot(cl.x - cp_[0], cl.y - cp_[1]):5.1f} m from the conflict point")

                if ctrl in ("stanley", "mpc"):
                    if ctrl == "stanley":
                        fx, fy = cx + geo["front_offset"] * cyaw, cy + geo["front_offset"] * syaw
                        out = stanley.compute(path, fx, fy, yaw, v, s_ctrl - 5.0, s_ctrl + 20.0)
                        s_ctrl, cte_ctrl, steer = out.s, out.cte, out.steer
                        s_front = s_ctrl
                    else:
                        out = mpc.compute(path, prof, rx, ry, yaw, v, s_ctrl - 5.0, s_ctrl + 20.0)
                        s_ctrl, cte_ctrl, steer = out.s, out.ey, out.steer
                        s_front = s_ctrl + geo["wheelbase"]
                        solve_ms.append(out.solve_ms)
                        unsolved += 0 if out.solved else 1
                    s_look = s_front + max(2.0, v * c.speed_preview_s)
                    v_ref, a_ref = speed_target(prof, s_front, s_look)
                    u = pid.step(v_ref, a_ref, v, dt)
                    control = carla.VehicleControl(throttle=max(u, 0.0), brake=max(-u, 0.0), steer=steer)
                    done = v_ref < 0.05 and v < 0.2  # plan says stop here, and we have stopped
                elif ctrl == "planner":
                    acc = ego.get_acceleration()
                    a_long = acc.x * cyaw + acc.y * syaw
                    replans_before = tracker.stats["replans"]
                    preds = predict_all(inflate_vrus(obstacles), pp) if obstacles else []
                    if getattr(tracker, '_tc', None) is not None:
                        tracker.traffic = tracker._tc.query(tracker.s_route)
                    steer, throttle, brake, info = tracker.step(tick * dt, rx, ry, yaw, v, a_long, dt,
                                                                preds)
                    if tracker.stats["replans"] > replans_before and tracker.arr is not None \
                            and tick % 10 == 0:
                        draw_plan(sim.world, tracker.arr, life_time=0.5)
                    v_ref, cte_ctrl = info["v_ref"], info["ey"]
                    solve_ms.append(info["solve_ms"])
                    unsolved += 0 if info["solved"] else 1
                    control = carla.VehicleControl(throttle=throttle, brake=brake, steer=steer)
                    done = info["done"]
                else:
                    control = agent.run_step()
                    v_ref, cte_ctrl = cfg.route.target_speed_kmh / 3.6, float("nan")
                    done = agent.done()

                ego.apply_control(control)
                frame = sim.tick()

                acc = ego.get_acceleration()
                right = tf.get_right_vector()
                a_lat = acc.x * right.x + acc.y * right.y
                lat.append(fc.d); herr_abs.append(abs(herr)); alat.append(abs(a_lat))
                speeds.append(v); s_hist.append(fc.s)
                log.log(dict(frame=frame, t=round(tick * dt, 3), x=cx, y=cy, yaw=yaw, speed=v,
                             s=fc.s, v_ref=v_ref, cte_front=cte_ctrl, a_lat=a_lat,
                             steer=control.steer, throttle=control.throttle, brake=control.brake,
                             lat_err=fc.d, heading_err=herr, route_idx=-1))
                follow_spectator(sim.world, tf)
                if done:
                    reached = True
                    break
        finally:
            if cfg.run.record:
                sim.client.stop_recorder()
            col_sensor.stop()
            for a, tm in autopilots:     # autopilot off and one tick BEFORE destroy (Step 1 lesson)
                a.set_autopilot(False, tm.get_port())
            if autopilots:
                sim.tick()
            for a in reversed(extras):
                a.destroy()
            sim.tick()

    s_arr = np.array(s_hist)
    scored = (s_arr > SCORE_MARGIN_M) & (s_arr < path.length - SCORE_MARGIN_M)
    if not scored.any():
        scored[:] = True
    la = np.abs(np.array(lat))[scored]
    a_smooth = np.convolve(np.array(alat), np.ones(5) / 5, mode="same")  # 0.25 s moving mean
    aa = a_smooth[scored]
    summary = dict(
        run_id=log.run_id, controller=ctrl, reached_goal=reached, ticks=tick + 1,
        sim_time_s=round((tick + 1) * dt, 2), path_length_m=round(path.length, 1),
        scored_ticks=int(scored.sum()),
        mean_abs_lat_err_m=round(float(la.mean()), 3),
        p95_abs_lat_err_m=round(float(np.percentile(la, 95)), 3),
        max_abs_lat_err_m=round(float(la.max()), 3),
        mean_abs_heading_err_deg=round(math.degrees(float(np.mean(np.array(herr_abs)[scored]))), 2),
        p95_abs_lat_accel=round(float(np.percentile(aa, 95)), 2),
        max_abs_lat_accel=round(float(aa.max()), 2),
        mean_speed_mps=round(float(np.mean(speeds)), 2),
        mean_solve_ms=round(float(np.mean(solve_ms)), 3) if solve_ms else None,
        max_solve_ms=round(float(np.max(solve_ms)), 3) if solve_ms else None,
        unsolved_ticks=unsolved if ctrl in ("mpc", "planner") else None,
        obstacle=sc.obstacle,
        collisions=len(collisions),
        collided_with=sorted({c[1] for c in collisions}) or None,
        min_clearance_m=round(float(min(clearances)), 3) if clearances else None,
        vehicle=geo,
    )
    if ctrl == "planner":
        st = tracker.stats
        summary.update(
            replans=st["replans"], replans_from_plan=st["from_plan"], replans_from_mixed=st["from_mixed"],
            replans_from_measured=st["from_measured"], replans_failed=st["failed"],
            mean_plan_ms=round(float(np.mean(st["plan_ms"])), 3) if st["plan_ms"] else None,
            obstacle_stop_replans=st["obstacle_stops"], emergency_ticks=st["emergency_ticks"],
            standstill_holds=st["standstill_holds"],
            lateral_resets=st["lat_resets"],
            behavior_replans=st.get("behavior_replans", {}),
            behavior_log=([f"{t:.1f}s {x}->{y}: {why}" for t, x, y, why in tracker.fsm.log]
                          if hasattr(locals().get("tracker"), "fsm") else []),
            max_plan_ms=round(float(np.max(st["plan_ms"])), 3) if st["plan_ms"] else None,
            final_s_rear=round(tracker.s_route, 2), stop_line_s=round(tracker.s_stop, 2),
            fail_at=st["fail_at"] or None)
    log.close(summary)
    for k, val in summary.items():
        if k != "vehicle" and val is not None:
            print(f"  {k}: {val}")


if __name__ == "__main__":
    main()
