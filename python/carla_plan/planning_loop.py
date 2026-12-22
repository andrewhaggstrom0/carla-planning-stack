"""Closed-loop planning (Step 5.5): Frenet lattice planner at 10 Hz, MPC + PID track the chosen plan.

Every `replan_every` ticks the planner runs from a start state taken from the PREVIOUS plan at the
current time (if the car is still close to it) or from the measured state (if it has drifted). The
chosen trajectory becomes a short local ReferencePath for the MPC; its speeds feed the PID.
The planning reference point is the REAR axle, the same point the MPC tracks.

Two speed profiles: `cruise_profile` (curvature + accel limits, no stop at the end) sets the
planner's desired speed; the goal is handled by the planner's stopping maneuvers (s_stop).

Step 6: obstacle predictions passed to step() are checked by the planner. If nothing can get past
an obstacle in our path, the planner stops block_gap behind it; if nothing at all is feasible, the
car brakes (emergency), or simply holds if it is already (nearly) stopped.

Step 7: with a LaneMap, every replan gets a lane corridor (our lane + same-direction lanes) and
lateral targets at the lane centres, so passing a blocking car becomes a lane change."""
from __future__ import annotations

import time
from dataclasses import dataclass

import numpy as np

from ._core import (IdmParams, idm_rollout, CollisionParams, Corridor, CostWeights, FeasibilityLimits, FrenetPlanner,
                    FrenetState, LatticeParams, ReferencePath, cartesian_to_frenet_state, plan)
from .routing import desired_speed
import os as _os
from .behavior import BehaviorFSM, LaneGap, LaneOption, Observation, State
from .junctions import junction_spans, next_junction
_BDEBUG = _os.environ.get("BEHAVIOR_DEBUG") == "1"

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
    max_d_drift: float = 0.8       # m    } farther than any of these from the plan ->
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
    idm_T: float = 1.5             # s    IDM time headway
    idm_s0: float = 2.0            # m    IDM standstill gap (bumper to bumper)
    idm_a: float = 1.5             # m/s^2 IDM max acceleration
    idm_b: float = 2.0             # m/s^2 IDM comfortable deceleration
    idm_v0: float = 20.0           # m/s  high on purpose: the speed profile owns free-road speed
    idm_preview: float = 1.0       # s    IDM speed this far ahead caps the planner's desired speed
    v_ref_accel: float = 2.0       # m/s^2 } slew limits on the speed reference handed to the PID:
    v_ref_decel: float = 3.0       # m/s^2 } replans can step the 0.5 s preview (emergency bypasses)
    junction_stop_gap: float = 1.0 # m    front bumper stops this far before a junction entry
    vru_band: float = 3.5          # m    } pedestrians this close to our lane centre (lane + kerb)
    vru_lane: float = 2.5          # m    pedestrian this close to our lane centre is IN the lane: stop, wait
    vru_lookahead: float = 3.0     # s    ...or predicted to be in it within this long: stop, wait
    tl_stop_gap: float = 1.0       # m    front bumper stops this far before a traffic light's line
    line_decel: float = 2.0        # m/s^2 controller-enforced stopping profile to behavior stop lines
    line_decel_hard: float = 3.0   # m/s^2 safety cap applied after the jerk-limited slew (never exceeded)
    line_taper: float = 2.0        # m: inside this, the profile becomes k*d^(2/3): decel fades to 0 at the line
    line_lead: float = 0.3         # s: profile evaluated v*line_lead ahead (the car lags v_ref by ~this)
    v_ref_jerk: float = 5.0        # m/s^3 limit on how fast the slewed v_ref's rate may change
    v_ref_band: float = 0.1        # m/s: target changes smaller than this (replan noise) are not chased
    stop_brake: float = 0.3        # max brake while rolling to a stop at a line / goal (no snap at the end)
    cutin_lookahead: float = 3.0   # s: a moving car predicted to enter our lane within this is a lead NOW
    vru_range: float = 40.0        # m    } and this far ahead cap our speed at
    vru_speed: float = 3.0         # m/s  } sqrt(vru_speed^2 + 2*vru_decel*(gap - vru_buffer))
    vru_decel: float = 2.0         # m/s^2}
    vru_buffer: float = 6.0        # m    }
    standstill_speed: float = 0.5  # m/s: below this, "no plan" just means keep standing still
    # --- lanes (Step 7, used only when a LaneMap is given) ---
    lane_encroach: float = 0.5     # m we may cross a line into an ONCOMING lane (nudge past a car)
    lane_lookahead: float = 20.0   # m ahead where lateral targets (lane centres) are read
    nudge: float = 1.0             # m: extra lateral targets at our lane centre +- nudge
    start_taper: float = 15.0      # m over which the corridor is widened to include where we are


def inflate_vrus(obstacles, margin=0.5):
    """Pedestrians/cyclists (small footprints) get `margin` m more on every side before prediction,
    so collision checks and proximity costs keep more distance from them."""
    for o in obstacles:
        if o.length < 3.0:
            o.length += 2.0 * margin
            o.width += 2.0 * margin
    return obstacles


class PlannerTracker:
    def __init__(self, route_path, cruise_profile, mpc, pid, lattice=None, limits=None,
                 weights=None, cfg=None, collision=None, lane_map=None):
        self.path, self.prof, self.mpc, self.pid = route_path, cruise_profile, mpc, pid
        self.lattice = lattice or LatticeParams()
        self.planner = FrenetPlanner(self.lattice)
        self.limits = limits or FeasibilityLimits()
        self.weights = weights or CostWeights()
        self.cfg = cfg or TrackerConfig()
        if collision is None:
            collision = CollisionParams()
            collision.safety_margin = 0.5   # planned margin; tracking error eats ~0.1-0.2 m of it
        self.collision = collision
        self.predictions = []     # obstacle predictions for the current tick (Step 6)
        self.lane_map = lane_map  # LaneMap (Step 7): corridor + lane-centre targets; None = Step 6
        self.corridor = None      # Corridor used by the latest replan (for plots / debugging)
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
        self.stats = dict(replans=0, from_plan=0, from_mixed=0, from_measured=0, failed=0, plan_ms=[],
                          obstacle_stops=0, emergency_ticks=0, standstill_holds=0, lat_resets=0,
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
                           s_dd=(max(0.0, min(max(meas.s_dd, 0.9 * lim.a_min), 0.9 * lim.a_max))
                                 if meas.s_d < 0.3 else          # stopped: cannot be decelerating
                                 min(max(meas.s_dd, 0.9 * lim.a_min), 0.9 * lim.a_max)),
                           d=meas.d, d_d=meas.d_d, d_dd=min(max(meas.d_dd, -2.0), 2.0))
        start, source = meas, "measured"
        if self.traj is not None:
            # lateral and longitudinal continue from the plan INDEPENDENTLY: a speed lag must not
            # reset an on-track lane change (that kinks the lateral profile mid-maneuver)
            p = state_on_trajectory(self.traj, t - self.t_plan)
            # A lateral restart keeps the MEASURED offset but the PLANNED lateral rates. Taking the
            # measured rates too closes a loop: a car that overshoots sideways restarts the plan
            # with its own overshooting velocity, the new plan bends the same way, the controller
            # follows it, and the overshoot grows (seen in CARLA: 25 deg heading, 2 m past the lane
            # on the return from an overtake). The controller fixes heading errors; the plan stays
            # the intended motion.
            lat_ok = abs(p.d - meas.d) < c.max_d_drift
            d_d, d_dd = p.d_d, p.d_dd
            if not lat_ok:
                # The car is at a different point of the maneuver than the clock says (CARLA runs
                # ~0.75 m ahead of a lane change). Take the rates where the plan reaches the car's d.
                self.stats["lat_resets"] += 1
                d_d, d_dd = self._retimed_lateral_rates(meas.d, t - self.t_plan)
            meas = FrenetState(s=meas.s, s_d=meas.s_d, s_dd=meas.s_dd, d=meas.d, d_d=d_d, d_dd=d_dd)
            lon_ok = abs(p.s - meas.s) < c.max_s_drift and abs(p.s_d - meas.s_d) < c.max_v_drift
            if lat_ok or lon_ok:
                start = FrenetState(s=p.s if lon_ok else meas.s, s_d=p.s_d if lon_ok else meas.s_d,
                                    s_dd=p.s_dd if lon_ok else meas.s_dd,
                                    d=p.d if lat_ok else meas.d, d_d=p.d_d if lat_ok else meas.d_d,
                                    d_dd=p.d_dd if lat_ok else meas.d_dd)
                source = "plan" if (lat_ok and lon_ok) else "mixed"

        self.directive = (self._behavior(t, meas)
                          if self.lane_map is not None and not _os.environ.get("BEHAVIOR_OFF") else None)
        self._lane_ref_d = self.directive.d_target if self.directive is not None else 0.0
        planner, corridor, d_ref = self._lane_setup(meas)

        def run(st, s_stop):
            # look ahead as far as the SHORTEST maneuver covers: far enough to slow for a corner
            # in time, without crawling toward one that is still a full horizon away
            v_des = desired_speed(self.prof, st.s, st.s_d, min(self.lattice.durations))
            v_des = min(v_des, v_lead)   # never aim faster than a car we are stuck behind
            if self.directive is not None:
                v_des = min(v_des, self.directive.v_cap)   # junction approach / yield cap
            t0 = time.perf_counter()
            r = plan(planner, self.path, st, v_des, d_ref, self.limits, self.weights,
                     s_stop, self.predictions, self.collision, corridor)
            self.stats["plan_ms"].append((time.perf_counter() - t0) * 1e3)
            return r

        # 1) normal plan (goal stop line). 2) if nothing is feasible and something blocks our
        # path, a stop line just behind it. Each from the previous plan first, then from reality.
        s_block = self._blocking_stop(meas.s)
        v_lead = self._lead_speed(meas.s, meas.s_d)
        stops = [self.s_stop] + ([min(self.s_stop, s_block)] if s_block < self.s_stop else [])
        if self.directive is not None and self.directive.s_stop < self.s_stop:
            stops = [self.directive.s_stop] + stops      # StopForObstacle: its stop line first
        starts = [(start, source)] + ([(meas, "measured")] if source != "measured" else [])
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
            if self.emergency and _os.environ.get("STALE_DROP", "0") == "1":   # off: A/B showed it stalls restarts
                self.traj = None          # never resume a stale pre-emergency plan: restart from reality
            why = {}
            for ev in res.evals:
                k = str(ev.reason).split(".")[-1]
                why[k] = why.get(k, 0) + 1
            self.stats["fail_at"].append(dict(t=round(t, 2), s=round(meas.s, 1), v=round(meas.s_d, 2),
                                              d=round(meas.d, 2), d_d=round(meas.d_d, 2), why=why))
            if _BDEBUG and len(self.stats["fail_at"]) <= 12:
                dr = getattr(self, "directive", None)
                cor = getattr(self, "corridor", None)
                b = [tuple(round(x, 2) for x in cor.bounds(meas.s + ds)) for ds in (0.0, 10.0, 20.0)] if cor else None
                print(f"[fail] {self.stats['fail_at'][-1]} state={dr.state.value if dr else '-'} "
                      f"lanes={[round(x, 2) for x in dr.lanes] if dr else '-'} corridor@s,+10,+20={b}")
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
        local = self._local_path(arr, self.arr)
        self.traj, self.arr, self.t_plan = traj, arr, t
        if local is not None:
            self.local_path, self.s_local = local

    def _lane_setup(self, meas):
        """Planner, corridor and preferred offset for this replan. Without a LaneMap: the fixed
        lattice and limits of Step 6. With one: the corridor is our lane plus same-direction lanes
        (plus lane_encroach over a line into an oncoming lane), widened near the car so the
        current position is always inside, and the lateral targets are the lane centres ahead
        plus small nudges around our own lane centre."""
        c, lm = self.cfg, self.lane_map
        if lm is None:
            return self.planner, Corridor(), c.d_ref
        half_w = self.collision.ego_width / 2.0
        reach = max(30.0, meas.s_d * self.lattice.horizon + 10.0)
        ss = np.arange(max(0.0, meas.s - 2.0), min(self.path.length, meas.s + reach) + 1e-6, 1.0)
        lo, hi = np.empty_like(ss), np.empty_like(ss)
        for k, sv in enumerate(ss):
            lo[k], hi[k] = lm.corridor(sv, half_w)
            i = lm.index(sv)
            if not lm.junction[i]:
                if lm.left_same[i] == 0:      # oncoming lane on the left: may straddle the line
                    lo[k] -= c.lane_encroach
                if lm.right_same[i] == 0:
                    hi[k] += c.lane_encroach
        self._dir_ends = False
        if getattr(self, "directive", None) is not None:
            # behavior layer: only the lanes it allows, but only over the stretch it reasons about:
            # up to the first junction or the end of one of those lanes. lm's corridor beyond.
            ks = [self._lane_k(dc, meas.s) for dc in self.directive.lanes]
            for j, sv in enumerate(ss):
                if lm.junction[lm.index(sv)]:
                    break
                cs = [cc for cc in (self._lane_centre(kk, sv) for kk in ks) if cc is not None]
                if len(cs) < len(ks):
                    self._dir_ends = True
                    break
                W = float(lm.width[lm.index(sv)])
                nlo = max(lo[j], min(cs) - W / 2.0 + half_w - c.lane_encroach)
                nhi = min(hi[j], max(cs) + W / 2.0 - half_w + c.lane_encroach)
                if nlo < nhi:
                    lo[j], hi[j] = nlo, nhi
        a = np.clip(1.0 - (ss - meas.s) / c.start_taper, 0.0, 1.0)   # 1 at the car -> 0
        lo = lo + a * np.minimum(0.0, (meas.d - 0.3) - lo)
        hi = hi + a * np.maximum(0.0, (meas.d + 0.3) - hi)
        corridor = Corridor(ss.tolist(), lo.tolist(), hi.tolist())
        self.corridor = corridor

        s_ahead = min(meas.s + c.lane_lookahead, self.path.length)
        own = float(lm.d_center[lm.index(s_ahead)])
        jct = any(lm.junction[lm.index(sv)] for sv in np.arange(meas.s, s_ahead + 1e-6, 2.0))
        if getattr(self, "directive", None) is not None and not jct:   # near junctions: old targets
            ks = [self._lane_k(dc, meas.s) for dc in self.directive.lanes]
            cs = [cc for cc in (self._lane_centre(kk, s_ahead) for kk in ks) if cc is not None]
            tgt = self._lane_centre(self._lane_k(self.directive.d_target, meas.s), s_ahead)
            if tgt is not None and cs:
                if self._dir_ends:          # our lane ends within reach: let the planner merge back
                    cs = cs + [own]
                    tgt_ref = own
                else:
                    tgt_ref = tgt
                targets = sorted(set(round(d, 2) for d in cs + [tgt - c.nudge, tgt + c.nudge]))
                return FrenetPlanner(self._lattice_copy(targets, self.lattice.durations)), corridor, tgt_ref + c.d_ref
        targets = sorted(set(round(d, 2) for d in lm.lane_centres(s_ahead) + [own - c.nudge, own + c.nudge]))
        return FrenetPlanner(self._lattice_copy(targets, self.lattice.durations)), corridor, own + c.d_ref

    # ---- behavior layer (7.4) ----------------------------------------------------------------
    def _lane_centre(self, k, s):
        """Centre d of lane k at route s: 0 = the route's lane, -1 / +1 its left / right
        neighbour (None where that neighbour does not exist)."""
        lm = self.lane_map
        i = lm.index(s)
        if k == 0:
            return float(lm.d_center[i])
        if lm.junction[i]:        # junction lanes overlap (one per turn): no neighbours in there
            return None
        d, w = (lm.left_d[i], lm.left_w[i]) if k < 0 else (lm.right_d[i], lm.right_w[i])
        if not (np.isfinite(d) and w > 0) or abs(d - lm.d_center[i]) < 0.6 * lm.width[i]:
            return None
        return float(d)

    def _lane_k(self, d, s):
        """Index of the existing lane whose centre is nearest to offset d at route s."""
        best, bk = float("inf"), 0
        for k in (-1, 0, 1):
            cc = self._lane_centre(k, s)
            if cc is not None and abs(cc - d) < best:
                best, bk = abs(cc - d), k
        return bk

    def _behavior(self, t, meas):
        """Build the FSM's Observation (lanes, per-lane gaps, lead, blocker) and step it."""
        if not hasattr(self, "fsm"):
            self.fsm = BehaviorFSM()
        INF = float("inf")
        c, cp, lm = self.cfg, self.collision, self.lane_map
        i = lm.index(meas.s)
        k_car = self._lane_k(meas.d, meas.s)
        if k_car != 0 and abs(meas.d - self._lane_centre(k_car, meas.s)) > 0.4 * float(lm.width[i]):
            k_car = 0    # centres shift at junction exits: count a neighbour only when clearly in it
        centre = {k: self._lane_centre(k, meas.s) for k in (-1, 0, 1)}
        ego_c, half_len = meas.s + cp.rear_to_center, cp.ego_length / 2.0
        gaps = {k: LaneGap() for k in (-1, 0, 1)}
        lead_gap = lead_v = blocker_gap = blocker_stop = INF
        for pr in self.predictions:
            q0, q1 = pr.poses[0], pr.poses[1]
            f = self.path.to_frenet(q0.x, q0.y, meas.s - 40.0, meas.s + 80.0)
            if abs(f.s - ego_c) > 80.0:
                continue
            ko = self._lane_k(f.d, f.s)
            co = self._lane_centre(ko, f.s)
            W = float(lm.width[lm.index(f.s)])
            if co is None or abs(f.d - co) > W / 2.0 + 0.5:      # not in any lane we track
                continue
            v = ((q1.x - q0.x) ** 2 + (q1.y - q0.y) ** 2) ** 0.5 / max(q1.t - q0.t, 1e-6)
            g = gaps[ko]
            if f.s >= ego_c:
                gap = max(0.0, (f.s - pr.length / 2.0) - (ego_c + half_len))
                if gap < g.front_gap:
                    g.front_gap, g.front_v = gap, v
            else:
                gap = max(0.0, (ego_c - half_len) - (f.s + pr.length / 2.0))
                if gap < g.rear_gap:
                    g.rear_gap, g.rear_v = gap, v
            if ko != k_car or f.s < ego_c:
                continue
            gap = max(0.0, (f.s - pr.length / 2.0) - (ego_c + half_len))
            if v > c.min_lead_speed:
                if gap < lead_gap:
                    lead_gap, lead_v = gap, v
            else:
                # stopped: it blocks only if neither side leaves room to nudge past in our lane
                free = max((f.d - pr.width / 2.0) - (co - W / 2.0),
                           (co + W / 2.0) - (f.d + pr.width / 2.0)) + c.lane_encroach
                if free < cp.ego_width + 2.0 * cp.safety_margin and gap < blocker_gap:
                    blocker_gap = gap
                    blocker_stop = f.s - pr.length / 2.0 - (cp.rear_to_center + half_len) - c.block_gap
        junction_ahead = any(lm.junction[lm.index(sv)] for sv in np.arange(meas.s, meas.s + 20.0, 2.0))

        def option(k):
            changing = self.fsm.state in (State.CHANGE_LEFT, State.CHANGE_RIGHT)
            if k not in (-1, 0, 1) or centre[k] is None or (junction_ahead and not changing):
                return None
            if k_car == 0:
                same, chg = ((lm.left_same[i], lm.left_change[i]) if k < 0
                             else (lm.right_same[i], lm.right_change[i]))
                if not (same and chg):
                    return None
            elif k != 0:          # beside a neighbour lane we only know the route's lane
                return None
            return LaneOption(centre[k], gaps[k])

        # junctions (7.5): next entry stop line, are we inside, when crossing traffic reaches us
        if not hasattr(self, "_jspans"):
            self._jspans = junction_spans(list(lm.s), [bool(x) for x in lm.junction])
        nj = next_junction(self._jspans, meas.s)
        in_jct = bool(lm.junction[i])
        j_stop, t_conf = INF, INF
        if nj is not None:
            j_stop = nj[0] - c.junction_stop_gap - (cp.rear_to_center + half_len)
            if in_jct or j_stop - meas.s < 40.0:
                t_conf = self._junction_conflict(nj[0], nj[1])
        tc = getattr(self, 'traffic', None) or {}      # traffic lights / stop signs from the caller (8.5)
        own_lane_end = INF
        if k_car != 0:
            for sv in np.arange(meas.s, min(meas.s + 60.0, self.path.length), 2.0):
                if self._lane_centre(k_car, sv) is None:
                    own_lane_end = sv - meas.s
                    break
        v_des = desired_speed(self.prof, meas.s, meas.s_d, min(self.lattice.durations))
        o = Observation(t=t, s=meas.s, d=meas.d, v=meas.s_d, v_des=v_des,
                        own=LaneOption(centre[k_car], gaps[k_car]),
                        left=option(k_car - 1), right=option(k_car + 1), route_d=centre[0],
                        lead_gap=lead_gap, lead_v=lead_v, blocker_gap=blocker_gap,
                        blocker_stop_s=blocker_stop, own_lane_end=own_lane_end,
                        junction_stop_s=j_stop, in_junction=in_jct, conflict_time=t_conf,
                        tl_stop_s=tc.get('tl_line_s', INF) - (cp.rear_to_center + half_len) - c.tl_stop_gap,
                        tl_state=tc.get('tl_state', ''), tl_ttr=tc.get('tl_ttr', INF),
                        tl_clear=c.tl_stop_gap + cp.ego_length + 1.0,
                        sign_stop_s=tc.get('sign_s', INF) - cp.rear_to_center,
                        planner_emergency=bool(getattr(self, "emergency", False)))
        n_log = len(self.fsm.log)
        d = self.fsm.step(o)
        if _BDEBUG and len(self.fsm.log) > n_log:
            fmt = lambda op: "-" if op is None else (f"{op.d_center:+.2f} f{op.gap.front_gap:.0f}/r{op.gap.rear_gap:.0f}")
            print(f"[fsm] t={t:.1f} s={meas.s:.1f} d={meas.d:+.2f} k_car={k_car} "
                  f"centres={ {k: (None if v is None else round(v, 2)) for k, v in centre.items()} } "
                  f"L={fmt(o.left)} R={fmt(o.right)} lead={lead_gap:.0f}@{lead_v:.1f} "
                  f"block={blocker_gap:.0f} jct_ahead={junction_ahead} lane_end={own_lane_end:.0f} -> {self.fsm.log[-1]}")
        ticks = self.stats.setdefault("behavior_replans", {})
        ticks[d.state.value] = ticks.get(d.state.value, 0) + 1
        return d

    def _junction_conflict(self, s_in, s_out):
        """Seconds until any vehicle is predicted inside our lane's stretch through the junction
        (0 if one is there now, inf if none within the prediction horizon). Vehicles driving
        along our lane in our direction (leads, followers) are IDM's business and are skipped."""
        lm, best = self.lane_map, float("inf")
        lo, hi = max(0.0, s_in - 30.0), min(self.path.length, s_out + 30.0)
        for pr in self.predictions:
            q0, q1 = pr.poses[0], pr.poses[1]
            f0 = self.path.to_frenet(q0.x, q0.y, lo, hi)
            k0 = lm.index(f0.s)
            moved = np.hypot(q1.x - q0.x, q1.y - q0.y) > 0.02
            yaw0 = np.arctan2(q1.y - q0.y, q1.x - q0.x) if moved else getattr(q0, "yaw", None)
            if yaw0 is not None:          # standing still: fall back to its pose's yaw
                hdg = yaw0 - self.path.heading(f0.s)
                aligned = abs(np.arctan2(np.sin(hdg), np.cos(hdg))) < np.radians(30.0)
                if aligned and abs(f0.d - float(lm.d_center[k0])) < float(lm.width[k0]) / 2.0:
                    continue
            for q in pr.poses:
                f = self.path.to_frenet(q.x, q.y, lo, hi)
                k = lm.index(f.s)
                if (s_in - pr.length / 2.0 - 2.0 <= f.s <= s_out + pr.length / 2.0 + 2.0 and
                        abs(f.d - float(lm.d_center[k])) < float(lm.width[k]) / 2.0 + pr.width / 2.0):
                    best = min(best, q.t - q0.t)
                    break
        return best

    def _slew_v_ref(self, v_ref, dt):
        """Rate-limit the speed reference. A replan that swaps to another plan can step the 0.5 s
        preview by 0.4-1.8 m/s in one tick (seen approaching junctions and stopping at the goal);
        the PID would turn that into a jolt. Emergencies and stand-still holds pass unchanged."""
        prev = getattr(self, "_v_ref_prev", None)
        if prev is None or getattr(self, "emergency", False) or getattr(self, "standstill", False):
            self._v_ref_prev, self._a_slew = v_ref, 0.0
            return v_ref
        c = self.cfg
        a_prev = getattr(self, "_a_slew", 0.0)
        # rate needed to reach the target this tick, limited in size (accel/decel) and in how fast it
        # may change (jerk): a stop-line profile or a replan step then ramps in instead of stepping
        # time-optimal jerk-limited tracking: move only as fast as the rate can still be brought back to
        # zero on arrival (a naive jerk clamp overshoots and limit-cycles at +-jerk); replan noise inside
        # the deadband is not chased
        e = v_ref - prev
        e = 0.0 if abs(e) < c.v_ref_band else e - float(np.sign(e)) * c.v_ref_band
        rate = float(np.sign(e)) * (2.0 * c.v_ref_jerk * abs(e)) ** 0.5
        rate = min(max(rate, a_prev - c.v_ref_jerk * dt), a_prev + c.v_ref_jerk * dt)
        rate = min(max(rate, -c.v_ref_decel), c.v_ref_accel)
        v_ref = max(0.0, prev + rate * dt)
        self._a_slew = (v_ref - prev) / dt
        self._v_ref_prev = v_ref
        return v_ref

    def _line_profile(self, d, b):
        """Speed allowed d m before a stop point: sqrt(2*b*d), tapering to k*d^(2/3) inside line_taper
        (matched at the taper start). Following it, decel fades to 0 at the line: no end-of-stop snap."""
        d = max(0.0, d)
        dt_ = self.cfg.line_taper
        k = (2.0 * b * dt_) ** 0.5 / dt_ ** (2.0 / 3.0)
        return min((2.0 * b * d) ** 0.5, k * d ** (2.0 / 3.0))

    def _merges_in(self, pr, s_now, d_lane, half):
        """True if this obstacle's prediction enters our lane, ahead of us, within cutin_lookahead s."""
        q0 = pr.poses[0]
        for q in pr.poses:
            if q.t - q0.t > self.cfg.cutin_lookahead:
                break
            fq = self.path.to_frenet(q.x, q.y, s_now - 10.0, s_now + 80.0)
            if fq.s > s_now and abs(fq.d - d_lane) < half:
                return True
        return False

    def _lattice_copy(self, d_targets, durations):
        params = LatticeParams()
        params.d_targets = list(d_targets)
        params.durations = list(durations)
        params.speed_deltas = self.lattice.speed_deltas
        params.stop_durations = self.lattice.stop_durations
        params.horizon, params.dt = self.lattice.horizon, self.lattice.dt
        return params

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
        """IDM speed target behind MOVING obstacles in our path (inf if none, or if IDM would not
        slow us). The ego's front bumper is rolled forward under IDM behind each lead's predicted
        path (projected onto the route, rear bumper); the speed it reaches idm_preview s from now
        caps the planner's desired speed, so the car settles at the IDM gap s0 + v*T instead of
        merely matching the lead's speed. Stopped cars: overtake or _blocking_stop, as before."""
        c, cp, best = self.cfg, self.collision, float("inf")
        half_lane = cp.ego_width / 2.0 + cp.safety_margin
        reach = max(30.0, v_now * self.lattice.horizon + 10.0)
        p = IdmParams()
        p.v0, p.T, p.s0, p.a, p.b = c.idm_v0, c.idm_T, c.idm_s0, c.idm_a, c.idm_b
        front = s_now + cp.rear_to_center + cp.ego_length / 2.0
        d_lane = getattr(self, "_lane_ref_d", 0.0)   # behavior's target lane (route lane without one)
        for pr in self.predictions:
            q0, q1 = pr.poses[0], pr.poses[1]
            f = self.path.to_frenet(q0.x, q0.y, s_now - 10.0, s_now + 80.0)
            # pedestrians (small footprints) ahead: in our lane now or predicted in it within vru_lookahead
            # -> stop vru_buffer short and wait; merely beside the lane -> pass at vru_speed
            if pr.length < 3.0 and s_now < f.s and f.s - s_now < c.vru_range:
                near = abs(f.d - d_lane) < c.vru_band
                soon = False
                for q in pr.poses:
                    if q.t - q0.t > c.vru_lookahead:
                        break
                    fq = self.path.to_frenet(q.x, q.y, s_now - 10.0, s_now + 80.0)
                    if abs(fq.d - d_lane) < c.vru_lane and fq.s > s_now:
                        soon = True
                        break
                if near or soon:
                    gap = max(0.0, (f.s - pr.length / 2.0) - front)
                    v0 = 0.0 if soon else c.vru_speed
                    best = min(best, (v0 ** 2 + 2.0 * c.vru_decel * max(0.0, gap - c.vru_buffer)) ** 0.5)
            if f.s <= s_now or f.s - s_now > reach:
                continue
            merging = False
            if abs(f.d - d_lane) > pr.width / 2.0 + half_lane:
                # not in our lane yet: a vehicle predicted to enter it soon (cut-in) is followed already,
                # so we ease off early instead of the planner running out of safe plans
                if pr.length < 3.0 or not self._merges_in(pr, s_now, d_lane, pr.width / 2.0 + half_lane):
                    continue
                merging = True
            v = ((q1.x - q0.x) ** 2 + (q1.y - q0.y) ** 2) ** 0.5 / max(q1.t - q0.t, 1e-6)
            if v <= c.min_lead_speed:      # stopped cars: pass them or stop behind (_blocking_stop)
                continue
            lead_s, hint = [], f.s
            for q in pr.poses:
                fq = self.path.to_frenet(q.x, q.y, hint - 5.0, hint + 40.0)
                hint = fq.s
                lead_s.append(fq.s - pr.length / 2.0)
            ts = np.array([q.t - q0.t for q in pr.poses])
            if merging and (lead_s[-1] - lead_s[0]) < 0.5 * v * float(ts[-1]):
                continue                   # crossing, not merging: junction logic handles it
            if merging:
                self.cutin_leads = getattr(self, "cutin_leads", 0) + 1
            lead_v = np.maximum(np.gradient(np.array(lead_s), ts), 0.0).tolist()
            dt = float(ts[1])
            r_lead = idm_rollout(front, v_now, lead_s, lead_v, c.idm_preview, dt, p)
            r_free = idm_rollout(front, v_now, [], [], c.idm_preview, dt, p)
            if r_lead.v[-1] < r_free.v[-1] - 0.05:     # the lead actually constrains us
                best = min(best, r_lead.v[-1])
        self.last_v_lead = best          # debug: the speed cap this replan used (IDM + VRU)
        return best

    def _local_path(self, arr, prev_arr=None):
        """ReferencePath for the MPC: the ROUTE shifted sideways by the plan's d(s), sampled every
        local_step metres of s. Sampling by s (not by time) keeps the points evenly spaced even when
        the plan crawls or stops, and the part behind the car follows the route's own curvature."""
        c = self.cfg
        s_pl, d_pl = arr[:, S_], arr[:, D_]
        s0 = float(s_pl[0])
        if prev_arr is not None:
            # The new plan starts where the OLD plan says we are now, which can be a little ahead
            # of the car (it may lag the plan longitudinally). Between the car and s0 the path
            # must still be the old plan's d(s): holding d constant there would pull the car
            # sideways early in the middle of a lane change.
            m = (prev_arr[:, S_] < s0 - 0.05) & (prev_arr[:, S_] >= s0 - c.back_extension - 1.0)
            if m.any():
                s_pl = np.r_[prev_arr[m, S_], s_pl]
                d_pl = np.r_[prev_arr[m, D_], d_pl]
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
    def _retimed_lateral_rates(self, d_car, tau):
        """Lateral rate/accel of the current plan at the moment it passes d_car (the crossing nearest
        to plan time tau). Car beyond the plan's final d -> rest; before its start -> start rates."""
        arr = np.asarray(self.traj.as_array())
        tt, dd = arr[:, 0] - arr[0, 0], arr[:, 2]
        v = np.gradient(dd, tt)
        acc = np.gradient(v, tt)
        x = np.flatnonzero(np.diff(np.sign(dd - d_car)) != 0)      # samples where d crosses d_car
        if len(x):
            k = x[np.argmin(np.abs(tt[x] - tau))]
            w = (d_car - dd[k]) / (dd[k + 1] - dd[k]) if dd[k + 1] != dd[k] else 0.0
            return float(v[k] + w * (v[k + 1] - v[k])), float(acc[k] + w * (acc[k + 1] - acc[k]))
        direction = np.sign(dd[-1] - dd[0])
        if direction == 0 or (d_car - dd[-1]) * direction > 0:    # flat plan, or car past its end
            return 0.0, 0.0
        return float(v[0]), float(acc[0])

    def _log_plan(self, t, info):
        """Record the plan's d and d_dot at the car's s (for trace.py). Saved as plan_trace.csv
        in the newest run directory created after this tracker started; offline scripts save nothing."""
        if not hasattr(self, "plan_log"):
            import atexit, time
            self.plan_log, self._log_t0 = [], time.time()
            atexit.register(self._save_plan_log)
        nan = float("nan")
        traj = getattr(self, "traj", None)
        s_car = info.get("s_route", nan)
        dp = ddp = dpt = s0 = nan
        if traj is not None:
            arr = np.asarray(traj.as_array())            # t, s, d, x, y, yaw, kappa, v, a
            s0 = float(arr[0, 1])
            dp = float(np.interp(s_car, arr[:, 1], arr[:, 2]))    # plan d at the car's s (clamped)
            ddp = float(np.interp(s_car, arr[:, 1], np.gradient(arr[:, 2], arr[:, 0])))
            dpt = float(np.interp(t - self.t_plan, arr[:, 0], arr[:, 2]))  # plan d now (by time)
        self.plan_log.append((t, s_car, info.get("d_route", nan), dp, ddp, dpt, s0, info.get("ey", nan)))

    def _save_plan_log(self):
        from pathlib import Path
        runs = [r for r in Path("runs").glob("*_route_planner*")
                if r.is_dir() and r.stat().st_mtime >= self._log_t0 - 1]
        if not runs or not self.plan_log:
            return
        out = max(runs, key=lambda r: r.stat().st_mtime) / "plan_trace.csv"
        np.savetxt(out, np.array(self.plan_log), delimiter=",", fmt="%.4f",
                   header="t,s,d,d_plan,d_d_plan,d_plan_t,plan_s0,ey", comments="")
        print(f"plan trace -> {out}")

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
        # every branch that sets v_ref without the slew limiter resets its memory to 0, so the
        # reference ramps up from rest after a stop/hold instead of resuming the pre-stop speed
        hold_for_vru = getattr(self, "last_v_lead", float("inf")) <= 0.05 and v < 0.5
        # behavior stop lines (red light, stop sign, yield, obstacle) are enforced here, not only by the
        # plan: within braking range v_ref follows a line_decel stopping profile to the line, and at the
        # line the car holds until the FSM lifts it (plans can end with residual speed, or give up on a
        # stop that became infeasible close to the line and drive on)
        dr = getattr(self, "directive", None)
        line_cap, line_hard, at_line = float("inf"), float("inf"), False
        if dr is not None and np.isfinite(dr.s_stop):
            dist = dr.s_stop - meas.s
            if -1.5 < dist <= v * v / (2.0 * self.cfg.line_decel) + 8.0:
                d_eff = dist - 0.2 - v * self.cfg.line_lead
                line_cap = self._line_profile(d_eff, self.cfg.line_decel)        # through the slew
                line_hard = self._line_profile(d_eff, self.cfg.line_decel_hard)  # after it
            at_line = -1.5 < dist < 0.5 and v < 0.5
        if self.holding or self.standstill or hold_for_vru or at_line:
            v_ref, a_ref = 0.0, 0.0
            self._v_ref_prev, self._a_slew = 0.0, 0.0
        elif self.emergency:
            v_ref, a_ref = 0.0, self.limits.a_min   # full planned braking
            self._v_ref_prev, self._a_slew = 0.0, 0.0
            self.stats["emergency_ticks"] += 1
        elif self.arr is not None:
            tr = t - self.t_plan
            times = np.linspace(tr, tr + self.cfg.speed_preview_s, 6)
            v_win = np.interp(times, self.arr[:, T_], self.arr[:, V_])
            k = int(np.argmin(v_win))
            v_ref = min(float(v_win[k]), line_cap)   # stop-line profile enters jerk-limited
            v_ref = self._slew_v_ref(v_ref, dt)
            if v_ref > line_hard:                # safety: the slew may lag; never exceed the hard profile
                v_ref = line_hard
                self._v_ref_prev = v_ref
            a_ref = float(np.interp(times[k], self.arr[:, T_], self.arr[:, A_]))
            if v_ref < float(v_win[k]) - 0.05:   # profile/slew is in charge: feed forward its decel
                a_ref = min(a_ref, getattr(self, "_a_slew", a_ref))
        else:
            v_ref, a_ref = 0.0, 0.0
            self._v_ref_prev, self._a_slew = 0.0, 0.0
        u = self.pid.step(v_ref, a_ref, v, dt)
        stopped_at_goal = self.holding and v < 0.2
        info = dict(v_ref=v_ref, ey=out.ey, solved=out.solved, solve_ms=out.solve_ms,
                    s_route=meas.s, d_route=meas.d, done=stopped_at_goal,
                    d_target=self.traj.d_target if self.traj is not None else float("nan"),
                    stopping=bool(self.traj.stopping) if self.traj is not None else False,
                    emergency=self.emergency, obstacle_stop=self.plan_s_stop < self.s_stop)
        self._log_plan(t, info)
        brake = max(-u, 0.0)
        if (not self.emergency and v > 0.1
                and (at_line or self.holding or (np.isfinite(line_cap) and line_cap < 2.0 and v < 2.0))):
            brake = min(brake, self.cfg.stop_brake)
        info["brake_capped"] = brake < max(-u, 0.0)
        return out.steer, max(u, 0.0), brake, info
