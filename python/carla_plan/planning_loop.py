"""Closed-loop planning (Step 5.5): Frenet lattice planner at 10 Hz, MPC + PID track the chosen plan.

Every `replan_every` ticks the planner runs from a start state taken from the PREVIOUS plan at the
current time (if the car is still close to it) or from the measured state (if it has drifted). The
chosen trajectory becomes a short local ReferencePath for the MPC; its speeds feed the PID.
The planning reference point is the REAR axle, the same point the MPC tracks.

Two speed profiles: `cruise_profile` (curvature + accel limits, no stop at the end) sets the
planner's desired speed; the goal is handled by the planner's stopping maneuvers (s_stop).

Step 6: obstacle predictions passed to step() are checked by the planner. If nothing can get past
an obstacle in our path, the planner stops block_gap behind it; if nothing at all is feasible, the
car brakes (emergency)."""
from __future__ import annotations

import time
from dataclasses import dataclass

import numpy as np

from ._core import (CollisionParams, CostWeights, FeasibilityLimits, FrenetPlanner, FrenetState,
                    LatticeParams, ReferencePath, cartesian_to_frenet_state, plan)
from .routing import desired_speed

T_, S_, D_, X_, Y_, YAW_, KAPPA_, V_, A_ = range(9)  # columns of Trajectory.as_array()


def state_on_trajectory(traj, t: float) -> FrenetState:
    """Frenet state the plan says the car has t seconds after the plan started.
    Lateral and longitudinal parts can have different durations (stopping maneuvers)."""
    lat, lon = traj.lat, traj.lon
    T_lat, T_lon = lat.duration, lon.duration
    if t <= T_lat:
        d, d_d, d_dd = lat.x(t), lat.dx(t), lat.ddx(t)
    else:
        d, d_d, d_dd = traj.d_target, 0.0, 0.0
    if t <= T_lon:
        s, s_d, s_dd = lon.x(t), lon.dx(t), lon.ddx(t)
    else:
        s, s_d, s_dd = lon.x(T_lon) + traj.v_target * (t - T_lon), traj.v_target, 0.0
    return FrenetState(s=s, s_d=s_d, s_dd=s_dd, d=d, d_d=d_d, d_dd=d_dd)


@dataclass
class TrackerConfig:
    replan_every: int = 2          # ticks; 2 x 50 ms = 10 Hz
    max_d_drift: float = 0.5       # m    } farther than any of these from the plan ->
    max_s_drift: float = 2.0       # m    } replan from the measured state instead
    max_v_drift: float = 1.5       # m/s  }
    speed_preview_s: float = 0.5   # s of look-ahead on the plan's speed (actuator lag)
    d_ref: float = 0.0             # preferred lateral offset (Step 7 will set this)
    back_extension: float = 3.0    # m of route kept behind the plan start in the MPC's local path
    local_step: float = 0.5        # m between local-path points (by arc length, not time)
    min_local_length: float = 10.0 # m: local path reaches at least this far ahead (even when stopping)
    stop_margin: float = 1.0       # m: stop this far before the end of the route
    block_gap: float = 2.0         # m left between our front bumper and an obstacle we stop for
    min_lead_speed: float = 1.0    # m/s: in-path obstacles faster than this cap our desired speed
    standstill_speed: float = 0.5  # m/s: below this, "no plan" just means keep standing still


class PlannerTracker:
    def __init__(self, route_path, cruise_profile, mpc, pid, lattice=None, limits=None,
                 weights=None, cfg=None, collision=None):
        self.path, self.prof, self.mpc, self.pid = route_path, cruise_profile, mpc, pid
        self.lattice = lattice or LatticeParams()
        self.planner = FrenetPlanner(self.lattice)
        self.limits = limits or FeasibilityLimits()
        self.weights = weights or CostWeights()
        self.cfg = cfg or TrackerConfig()
        self.collision = collision or CollisionParams()
        self.predictions = []     # obstacle predictions for the current tick (Step 6)
        self.traj = None          # chosen Trajectory
        self.arr = None           # its N x 9 array
        self.t_plan = 0.0         # sim time the plan started
        self.local_path = None    # ReferencePath through the plan (MPC tracks this)
        self.s_local = 0.0        # rear-axle s on local_path (projection window centre)
        self.s_route = 0.0        # rear-axle s on the route (projection window centre)
        self.tick = 0
        self.s_stop = route_path.length - self.cfg.stop_margin
        self.holding = False      # reached the goal stop line: stop replanning, hold the brake
        self.plan_s_stop = self.s_stop  # stop line the current plan was made for (goal or obstacle)
        self.emergency = False    # no feasible plan at all this cycle: brake to a stop
        self.standstill = False   # (nearly) stopped and no plan can move us: hold, not an emergency
        self.stats = dict(replans=0, from_plan=0, from_measured=0, failed=0, plan_ms=[],
                          obstacle_stops=0, emergency_ticks=0, standstill_holds=0,
                          fail_at=[],
                          plan_clearance=[])  # chosen plan's min clearance to obstacles, per replan

    # ---------------------------------------------------------------- planning
    def _replan(self, t: float, meas: FrenetState) -> None:
        c = self.cfg
        # A measured start must itself be plannable: every candidate begins with the start
        # acceleration, so a reading outside [a_min, a_max] (gear shift, hard braking, sensor
        # jolt) makes ALL of them fail the accel check at their first point. Clamp it inside.
        lim = self.limits
        meas = FrenetState(s=meas.s, s_d=meas.s_d,
                           s_dd=min(max(meas.s_dd, 0.9 * lim.a_min), 0.9 * lim.a_max),
                           d=meas.d, d_d=meas.d_d, d_dd=min(max(meas.d_dd, -2.0), 2.0))
        start, source = meas, "measured"
        if self.traj is not None:
            p = state_on_trajectory(self.traj, t - self.t_plan)
            if (abs(p.d - meas.d) < c.max_d_drift and abs(p.s - meas.s) < c.max_s_drift
                    and abs(p.s_d - meas.s_d) < c.max_v_drift):
                start, source = p, "plan"

        def run(st, s_stop):
            # look ahead as far as the SHORTEST maneuver covers: far enough to slow for a corner
            # in time, without crawling toward one that is still a full horizon away
            v_des = desired_speed(self.prof, st.s, st.s_d, min(self.lattice.durations))
            v_des = min(v_des, v_lead)   # never aim faster than a car we are stuck behind
            t0 = time.perf_counter()
            r = plan(self.planner, self.path, st, v_des, c.d_ref, self.limits, self.weights,
                     s_stop, self.predictions, self.collision)
            self.stats["plan_ms"].append((time.perf_counter() - t0) * 1e3)
            return r

        # 1) normal plan (goal stop line). 2) if nothing is feasible and something blocks our
        # path, a stop line just behind it. Each from the previous plan first, then from reality.
        s_block = self._blocking_stop(meas.s)
        v_lead = self._lead_speed(meas.s, meas.s_d)
        stops = [self.s_stop] + ([min(self.s_stop, s_block)] if s_block < self.s_stop else [])
        starts = [(start, source)] + ([(meas, "measured")] if source == "plan" else [])
        res = None
        for st, src in starts:
            for s_stop in stops:
                res = run(st, s_stop)
                if res.best >= 0:
                    start, source, used_stop = st, src, s_stop
                    break
            if res.best >= 0:
                break
        self.stats["replans"] += 1
        if res.best < 0 and meas.s_d < c.standstill_speed:
            # stopped (or creeping) at a stop line behind an obstacle: every candidate either moves
            # toward it or would have to back up. Holding still is the plan, not a failure.
            self.standstill = True
            self.emergency = False
            self.stats["standstill_holds"] += 1
            return
        self.standstill = False
        if res.best < 0:
            self.stats["failed"] += 1
            # with obstacles around, an unplannable moment means brake; on an empty road the
            # previous plan is still safe to follow, so keep it (the 5.5 behaviour)
            self.emergency = bool(self.predictions) or self.traj is None
            why = {}
            for ev in res.evals:
                k = str(ev.reason).split(".")[-1]
                why[k] = why.get(k, 0) + 1
            self.stats["fail_at"].append(dict(t=round(t, 2), s=round(meas.s, 1), v=round(meas.s_d, 2),
                                              d=round(meas.d, 2), d_d=round(meas.d_d, 2), why=why))
            return
        self.emergency = False
        if used_stop < self.s_stop:
            self.stats["obstacle_stops"] += 1
        self.plan_s_stop = used_stop
        self.stats["from_" + source] += 1

        if self.predictions:
            self.stats["plan_clearance"].append(res.evals[res.best].min_clearance)
        traj = res.best_trajectory()
        arr = traj.as_array()
        local = self._local_path(arr)
        self.traj, self.arr, self.t_plan = traj, arr, t
        if local is not None:
            self.local_path, self.s_local = local

    def _blocking_stop(self, s_now: float) -> float:
        """Route s where the rear axle must stop to stay block_gap behind the nearest obstacle that
        sits in our path right now (inf if none). Used only when no plan can get past."""
        cp, best = self.collision, float("inf")
        half_lane = cp.ego_width / 2.0 + cp.safety_margin
        for pr in self.predictions:
            q = pr.poses[0]
            f = self.path.to_frenet(q.x, q.y, s_now - 10.0, s_now + 80.0)
            if f.s <= s_now or abs(f.d) > pr.width / 2.0 + half_lane:
                continue
            s_stop = f.s - pr.length / 2.0 - (cp.rear_to_center + cp.ego_length / 2.0) - self.cfg.block_gap
            best = min(best, s_stop)
        return best

    def _lead_speed(self, s_now: float, v_now: float) -> float:
        """Speed of the slowest MOVING obstacle in our path within reach (inf if none). The planner's
        desired speed is capped at it, so velocity-keeping candidates can settle in behind a slower
        car instead of all colliding with it. (Gap keeping proper is the Step 7 IDM's job.)"""
        cp, best = self.collision, float("inf")
        half_lane = cp.ego_width / 2.0 + cp.safety_margin
        reach = max(30.0, v_now * self.lattice.horizon + 10.0)
        for pr in self.predictions:
            q0, q1 = pr.poses[0], pr.poses[1]
            f = self.path.to_frenet(q0.x, q0.y, s_now - 10.0, s_now + 80.0)
            if f.s <= s_now or f.s - s_now > reach or abs(f.d) > pr.width / 2.0 + half_lane:
                continue
            v = ((q1.x - q0.x) ** 2 + (q1.y - q0.y) ** 2) ** 0.5 / max(q1.t - q0.t, 1e-6)
            if v > self.cfg.min_lead_speed:  # stopped cars: pass them or stop behind (_blocking_stop)
                best = min(best, v)
        return best

    def _local_path(self, arr):
        """ReferencePath for the MPC: the ROUTE shifted sideways by the plan's d(s), sampled every
        local_step metres of s. Sampling by s (not by time) keeps the points evenly spaced even when
        the plan crawls or stops, and the part behind the car follows the route's own curvature."""
        c = self.cfg
        s_pl, d_pl = arr[:, S_], arr[:, D_]
        s0 = float(s_pl[0])
        s_lo = max(0.0, s0 - c.back_extension)
        s_hi = min(self.path.length, max(float(s_pl[-1]), s0 + c.min_local_length))
        n = int((s_hi - s_lo) / c.local_step) + 1
        if n < 4:
            return None
        ss = np.linspace(s_lo, s_hi, n)
        dd = np.interp(ss, s_pl, d_pl)    # before the plan: its first d; past its end: its last d
        xy = np.array([self.path.to_cartesian(float(s), float(d)) for s, d in zip(ss, dd)])
        try:
            return ReferencePath(xy[:, 0].tolist(), xy[:, 1].tolist()), s0 - s_lo
        except ValueError:
            return None

    # ---------------------------------------------------------------- control
    def step(self, t, rear_x, rear_y, yaw, v, a, dt, predictions=None):
        """predictions: obstacle Predictions made NOW (t = 0 of their grid = this tick)."""
        self.predictions = predictions or []
        meas = cartesian_to_frenet_state(self.path, rear_x, rear_y, yaw, v, a,
                                         self.s_route - 5.0, self.s_route + 20.0)
        self.s_route = meas.s
        if (meas.s >= self.s_stop - 0.5 and self.traj is not None and self.traj.stopping
                and self.plan_s_stop >= self.s_stop):
            self.holding = True
        if not self.holding and (self.traj is None or self.tick % self.cfg.replan_every == 0):
            self._replan(t, meas)
        self.tick += 1

        # lateral: MPC on the local path through the plan (route path until a plan exists)
        if self.local_path is not None:
            out = self.mpc.compute(self.local_path, None, rear_x, rear_y, yaw, v,
                                   self.s_local - 5.0, self.s_local + 20.0)
            self.s_local = out.s
        else:
            out = self.mpc.compute(self.path, None, rear_x, rear_y, yaw, v,
                                   self.s_route - 5.0, self.s_route + 20.0)

        # longitudinal: slowest planned speed over the next speed_preview_s of the plan
        if self.holding or self.standstill:
            v_ref, a_ref = 0.0, 0.0
        elif self.emergency:
            v_ref, a_ref = 0.0, self.limits.a_min   # full planned braking
            self.stats["emergency_ticks"] += 1
        elif self.arr is not None:
            tr = t - self.t_plan
            times = np.linspace(tr, tr + self.cfg.speed_preview_s, 6)
            v_win = np.interp(times, self.arr[:, T_], self.arr[:, V_])
            k = int(np.argmin(v_win))
            v_ref = float(v_win[k])
            a_ref = float(np.interp(times[k], self.arr[:, T_], self.arr[:, A_]))
        else:
            v_ref, a_ref = 0.0, 0.0
        u = self.pid.step(v_ref, a_ref, v, dt)
        stopped_at_goal = self.holding and v < 0.2
        info = dict(v_ref=v_ref, ey=out.ey, solved=out.solved, solve_ms=out.solve_ms,
                    s_route=meas.s, d_route=meas.d, done=stopped_at_goal,
                    d_target=self.traj.d_target if self.traj is not None else float("nan"),
                    stopping=bool(self.traj.stopping) if self.traj is not None else False,
                    emergency=self.emergency, obstacle_stop=self.plan_s_stop < self.s_stop)
        return out.steer, max(u, 0.0), max(-u, 0.0), info
