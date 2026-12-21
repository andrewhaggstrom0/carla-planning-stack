"""ScenarioRunner agent wrapping our stack (Frenet lattice + MPC + IDM + behavior FSM).
Run from ~/scenario_runner:
  SR_NO_BACKGROUND=1 python scenario_runner.py --route <routes.xml> --route-id 0 \
      --agent ~/carla_plan/scripts/planner_agent.py --sync --output
Builds the stack on the first tick exactly as scripts/run_route.py does (it imports run_route's helpers),
uses SR's own dense route as our reference path, and logs runs/sr_<time>/{ticks.csv, summary.json}."""
import csv
import json
import math
import time
from pathlib import Path

import carla
import numpy as np
from srunner.autoagents.autonomous_agent import AutonomousAgent
from srunner.scenariomanager.carla_data_provider import CarlaDataProvider

import run_route as rr                       # scripts/ is on sys.path (SR adds the agent's folder)
from carla_plan import (CollisionParams, FeasibilityLimits, LongitudinalPid, MotionModel, MpcController,
                        MpcParams, PidGains, PredictionParams, ReferencePath, SpeedLimits, SpeedProfile,
                        VehicleParams, predict_all, smooth_polyline)
from carla_plan.actors import ObstacleTracker
from carla_plan.config import load_config
from carla_plan.lanes import build_lane_map
from carla_plan.planning_loop import PlannerTracker

ROOT = Path(__file__).resolve().parents[1]


class PlannerAgent(AutonomousAgent):

    def setup(self, path_to_conf_file):
        self.cfg = load_config(str(ROOT / "configs/default.yaml"), ["control.controller=planner"])
        self.ready, self.tick = False, 0
        self.run_dir = ROOT / "runs" / time.strftime("sr_%Y%m%d-%H%M%S")
        self.run_dir.mkdir(parents=True, exist_ok=True)
        self._csv = open(self.run_dir / "ticks.csv", "w", newline="")
        self._w = csv.writer(self._csv)
        self._w.writerow(["t", "speed", "v_ref", "s", "d", "steer", "throttle", "brake"])

    def sensors(self):
        return [{'type': 'sensor.other.gnss', 'x': 0.0, 'y': 0.0, 'z': 0.0, 'id': 'GNSS'}]

    # ---- build the stack once the hero exists ------------------------------------------------------
    def _route_points(self):
        pts = []
        try:
            for item in CarlaDataProvider.get_ego_vehicle_route() or []:
                loc = item[0].location if hasattr(item[0], "location") else item[0]
                pts.append((loc.x, loc.y))
        except Exception:
            pts = []
        if len(pts) < 2:                     # fallback: trace SR's sparse plan with CARLA's route planner
            from agents.navigation.global_route_planner import GlobalRoutePlanner
            grp = GlobalRoutePlanner(CarlaDataProvider.get_map(), 2.0)
            wps = [tf.location for tf, _ in self._global_plan_world_coord]
            for a, b in zip(wps[:-1], wps[1:]):
                pts += [(w.transform.location.x, w.transform.location.y) for w, _ in grp.trace_route(a, b)]
        out = [pts[0]]
        for p in pts[1:]:
            if math.hypot(p[0] - out[-1][0], p[1] - out[-1][1]) > 0.3:
                out.append(p)
        # A route can pass its goal and loop around the block to reach the end point from the other side
        # (the end point snaps to the opposite-direction lane). SR's completion test measures against the
        # LAST route point, so cut the first pass at the point closest to it, plus 3 m so we stop on it.
        P = np.array(out)
        cum = np.r_[0.0, np.cumsum(np.hypot(*np.diff(P, axis=0).T))]
        target = P[-1]
        dist = np.hypot(*(P - target).T)
        first = np.flatnonzero((dist < 10.0) & (cum > 20.0) & (cum < cum[-1] - 30.0))
        if len(first):
            run = first[: np.argmax(np.diff(np.r_[first, first[-1] + 2]) > 1) + 1]   # first contiguous pass
            k = int(run[np.argmin(dist[run])])
            j = k
            while j + 1 < len(P) and cum[j + 1] - cum[k] <= 3.0:
                j += 1
            print(f"[PlannerAgent] WARNING: route passes its end point and loops ({cum[-1]:.0f} m); cutting the first "
                  f"pass at {cum[j]:.1f} m (closest approach {dist[k]:.1f} m to SR's end point, +3 m)")
            out = out[:j + 1]
        return out

    def _build(self, hero):
        cfg, c = self.cfg, self.cfg.control
        world, cmap = CarlaDataProvider.get_world(), CarlaDataProvider.get_map()
        self.hero, self.world = hero, world
        self.dt = world.get_settings().fixed_delta_seconds or cfg.world.fixed_delta_seconds
        self.geo = rr.vehicle_geometry(hero)
        pts = self._route_points()
        P = np.array(pts)
        np.savetxt(self.run_dir / "route_points.csv", P, delimiter=",", header="x,y", comments="", fmt="%.3f")
        seg = np.diff(P, axis=0)
        L = np.hypot(seg[:, 0], seg[:, 1])
        ang = np.degrees(np.abs(np.angle(np.exp(1j * np.diff(np.arctan2(seg[:, 1], seg[:, 0]))))))
        print(f"[PlannerAgent] route points {len(P)}, polyline length {L.sum():.1f} m, "
              f"jumps>5m at {list(np.flatnonzero(L > 5.0))[:10]}, reversals>120deg at {list(np.flatnonzero(ang > 120))[:10]}")
        sx, sy = smooth_polyline([p[0] for p in pts], [p[1] for p in pts], 4.0, 1.0)
        self.path = ReferencePath(sx, sy)

        vp = VehicleParams(wheelbase=self.geo["wheelbase"], max_steer=self.geo["max_steer"])
        pid = LongitudinalPid(PidGains(kp=c.pid_kp, ki=c.pid_ki, kff=c.pid_kff, i_max=c.pid_i_max))
        mp = MpcParams()
        mp.horizon, mp.dt, mp.ctrl_dt = int(c.mpc_horizon), c.mpc_dt, self.dt
        mp.q_ey, mp.q_epsi, mp.q_terminal = c.mpc_q_ey, c.mpc_q_epsi, c.mpc_q_terminal
        mp.r_delta, mp.r_rate, mp.max_steer_rate = c.mpc_r_delta, c.mpc_r_rate, c.mpc_max_steer_rate
        mp.understeer_gain = c.mpc_understeer_gain
        v_max = cfg.route.target_speed_kmh / 3.6
        cruise = SpeedProfile(self.path, SpeedLimits(v_max, c.a_lat_max, c.a_accel, c.a_decel),
                              rr.CREEP_SPEED, v_max)
        self.tracker = PlannerTracker(self.path, cruise, MpcController(vp, mp), pid, limits=FeasibilityLimits())

        bb = hero.bounding_box
        cp = CollisionParams()
        cp.ego_length, cp.ego_width = 2.0 * bb.extent.x, 2.0 * bb.extent.y
        cp.rear_to_center = bb.location.x - self.geo["rear_offset"]
        cp.safety_margin = cfg.planner.safety_margin
        self.tracker.collision = cp
        if cfg.planner.use_lanes:
            self.tracker.lane_map = build_lane_map(cmap, self.path)
            self.tracker.limits.d_min, self.tracker.limits.d_max = -10.0, 10.0
        else:
            self.tracker.limits.d_min, self.tracker.limits.d_max = cfg.planner.d_min, cfg.planner.d_max
        self.obs = ObstacleTracker(world, hero.id, max_range=cfg.planner.obstacle_range)
        self.pp = PredictionParams()
        self.pp.model = MotionModel.CTRV if cfg.planner.prediction == "ctrv" else MotionModel.CONSTANT_VELOCITY
        self.ready = True
        print(f"[PlannerAgent] path {self.path.length:.1f} m from {len(pts)} route points, "
              f"stop line s={self.tracker.s_stop:.1f}, logging to {self.run_dir}")

    # ---- one control step -------------------------------------------------------------------------
    def run_step(self, input_data, timestamp):
        if not self.ready:
            hero = next((a for a in CarlaDataProvider.get_world().get_actors()
                         if a.attributes.get('role_name') == 'hero'), None)
            if hero is None:
                return carla.VehicleControl()
            self._build(hero)
        t = self.tick * self.dt
        self.tick += 1
        tf, vel, acc = self.hero.get_transform(), self.hero.get_velocity(), self.hero.get_acceleration()
        v = math.hypot(vel.x, vel.y)
        yaw = math.radians(tf.rotation.yaw)
        cx, cy = tf.location.x, tf.location.y
        cyaw, syaw = math.cos(yaw), math.sin(yaw)
        rx, ry = cx + self.geo["rear_offset"] * cyaw, cy + self.geo["rear_offset"] * syaw
        a_long = acc.x * cyaw + acc.y * syaw
        obstacles = self.obs.update(t, cx, cy)
        preds = predict_all(obstacles, self.pp) if obstacles else []
        steer, throttle, brake, info = self.tracker.step(t, rx, ry, yaw, v, a_long, self.dt, preds)
        if info.get("done"):
            throttle, brake = 0.0, 1.0
        self._w.writerow([round(t, 3), v, info.get("v_ref", float("nan")), info.get("s_route", float("nan")),
                          info.get("d_route", float("nan")), steer, throttle, brake])
        return carla.VehicleControl(throttle=float(throttle), brake=float(brake), steer=float(steer))

    def destroy(self):
        try:
            self._csv.close()
            if getattr(self, "ready", False):
                st = self.tracker.stats
                fsm = getattr(self.tracker, "fsm", None)
                summary = dict(sim_time_s=round(self.tick * self.dt, 2), replans=st.get("replans"),
                               replans_failed=st.get("failed"), emergency_ticks=st.get("emergency_ticks"),
                               behavior_replans=st.get("behavior_replans", {}),
                               behavior_log=[f"{t:.1f}s {a}->{b}: {r}" for t, a, b, r in fsm.log] if fsm else [])
                (self.run_dir / "summary.json").write_text(json.dumps(summary, indent=1))
                print(f"[PlannerAgent] summary: failed {summary['replans_failed']}, "
                      f"emergency {summary['emergency_ticks']}, transitions {len(summary['behavior_log'])}")
        except Exception as e:                # never let logging break SR's cleanup
            print("[PlannerAgent] destroy error:", e)
