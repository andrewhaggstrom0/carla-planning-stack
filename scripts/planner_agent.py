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
from carla_plan.actors import ObstacleTracker, min_clearance
from carla_plan.config import load_config
from carla_plan.lanes import build_lane_map
from carla_plan.traffic_control import TrafficControl
from carla_plan.planning_loop import PlannerTracker, inflate_vrus

ROOT = Path(__file__).resolve().parents[1]


class PlannerAgent(AutonomousAgent):

    def setup(self, path_to_conf_file):
        self.cfg = load_config(str(ROOT / "configs/default.yaml"), ["control.controller=planner"])
        self.ready, self.tick = False, 0
        self.run_dir = ROOT / "runs" / time.strftime("sr_%Y%m%d-%H%M%S")
        self.run_dir.mkdir(parents=True, exist_ok=True)
        self._csv = open(self.run_dir / "ticks.csv", "w", newline="")
        self._w = csv.writer(self._csv)
        self._w.writerow(["t", "speed", "v_ref", "s", "d", "steer", "throttle", "brake", "clearance", "n_obs",
                          "vru_ds", "vru_d", "vru_len_obs", "vru_len_pred", "v_lead"])
        self.min_clear = float("inf")

    def sensors(self):
        return [{'type': 'sensor.other.gnss', 'x': 0.0, 'y': 0.0, 'z': 0.0, 'id': 'GNSS'}]

    def set_global_plan(self, global_plan_gps, global_plan_world_coord):
        """Keep SR's full dense route (its own 1 m interpolation of the keypoints) before the base class
        downsamples it: re-planning between downsampled points made the route planner loop around blocks."""
        super().set_global_plan(global_plan_gps, global_plan_world_coord)
        self._dense_route = [(tf.location.x, tf.location.y) for tf, _ in global_plan_world_coord]

    # ---- build the stack once the hero exists ------------------------------------------------------
    def _route_points(self):
        pts = list(getattr(self, "_dense_route", None) or [])
        if len(pts) >= 2:
            # segment joins can step back a little: drop short steps that point backwards (turns are kept)
            kept = [pts[0]]
            for p in pts[1:]:
                dx, dy = p[0] - kept[-1][0], p[1] - kept[-1][1]
                if len(kept) >= 2:
                    hx, hy = kept[-1][0] - kept[-2][0], kept[-1][1] - kept[-2][1]
                    dn, hn = math.hypot(dx, dy), math.hypot(hx, hy)
                    if dn < 3.0 and dx * hx + dy * hy < -0.2 * dn * hn:
                        continue
                kept.append(p)
            pts = kept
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
        self.tc = TrafficControl(world, cmap, self.path)
        print("[PlannerAgent] traffic control:", self.tc.summary())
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
        if obstacles:                       # SR parks scenario actors far below ground until they trigger:
            ez = tf.location.z              # our tracker is 2-D, so drop anything not on our level
            actors = {a.id: a for a in self.world.get_actors([o.id for o in obstacles])}
            keep, gone = [], []
            for o in obstacles:
                a = actors.get(o.id)
                if a is not None and abs(a.get_location().z - ez) > 4.0:
                    gone.append(f"{a.type_id} id={a.id} z={a.get_location().z:.1f}")
                else:
                    keep.append(o)
            if gone and not getattr(self, "_told_hidden", False):
                print(f"[PlannerAgent] ignoring actors off our level (ego z={ez:.1f}): {gone}")
                self._told_hidden = True
            obstacles = keep
        clear = min_clearance(self.tracker.collision, rx, ry, yaw, obstacles) if obstacles else float("nan")
        if obstacles:
            self.min_clear = min(self.min_clear, clear)
        preds = predict_all(inflate_vrus(obstacles), self.pp) if obstacles else []
        self.tracker.traffic = self.tc.query(self.tracker.s_route)
        steer, throttle, brake, info = self.tracker.step(t, rx, ry, yaw, v, a_long, self.dt, preds)
        if info.get("done"):
            throttle, brake = 0.0, 1.0
        self._w.writerow([round(t, 3), v, info.get("v_ref", float("nan")), info.get("s_route", float("nan")),
                          info.get("d_route", float("nan")), steer, throttle, brake, clear, len(obstacles),
                          *self._vru_debug(obstacles, preds, info)])
        return carla.VehicleControl(throttle=float(throttle), brake=float(brake), steer=float(steer))

    def _vru_debug(self, obstacles, preds, info):
        """Nearest small obstacle (pedestrian): ds ahead of us and d on our route, its tracked and predicted
        lengths, and the speed cap the tracker last used."""
        nan = float("nan")
        s_now = info.get("s_route", nan)
        best = None
        for k, o in enumerate(obstacles):
            if o.length < 3.0:
                f = self.path.to_frenet(o.x, o.y, max(0.0, s_now - 20.0), min(self.path.length, s_now + 60.0))
                if best is None or abs(f.s - s_now) < abs(best[0]):
                    pl = getattr(preds[k], "length", nan) if k < len(preds) else nan
                    best = (f.s - s_now, f.d, o.length, pl)
        v_lead = getattr(self.tracker, "last_v_lead", nan)
        return [*(best if best else (nan, nan, nan, nan)), v_lead]

    def destroy(self):
        try:
            self._csv.close()
            if getattr(self, "ready", False):
                st = self.tracker.stats
                fsm = getattr(self.tracker, "fsm", None)
                summary = dict(sim_time_s=round(self.tick * self.dt, 2), replans=st.get("replans"),
                               min_clearance_m=(round(self.min_clear, 2) if self.min_clear < 1e9 else None),
                               replans_failed=st.get("failed"), emergency_ticks=st.get("emergency_ticks"),
                               behavior_replans=st.get("behavior_replans", {}),
                               cutin_leads=getattr(self.tracker, "cutin_leads", 0),
                               fail_at=st.get("fail_at", [])[:30],
                               behavior_log=[f"{t:.1f}s {a}->{b}: {r}" for t, a, b, r in fsm.log] if fsm else [])
                (self.run_dir / "summary.json").write_text(json.dumps(summary, indent=1))
                print(f"[PlannerAgent] summary: failed {summary['replans_failed']}, "
                      f"emergency {summary['emergency_ticks']}, transitions {len(summary['behavior_log'])}")
        except Exception as e:                # never let logging break SR's cleanup
            print("[PlannerAgent] destroy error:", e)
