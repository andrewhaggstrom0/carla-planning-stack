"""Behavior layer (Step 7.4): an explicit state machine above the lattice planner.

Each tick it reads an Observation (own lane, usable adjacent lanes with their nearest front/rear
vehicles, the in-lane lead and blocker, the planner's emergency flag) and returns a Directive:
which lane centre to aim for, which lanes the planner's corridor may use, and where to stop.
Every transition is logged with a reason, for metrics and the write-up. Gap keeping itself stays
with IDM in the planning loop; junctions come in 7.5. Lateral d is CARLA-style: negative = left.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum
from typing import List, Optional, Tuple

INF = math.inf


class State(str, Enum):
    LANE_FOLLOW = "LaneFollow"
    FOLLOW = "Follow"
    CHANGE_LEFT = "ChangeLeft"
    CHANGE_RIGHT = "ChangeRight"
    STOP_FOR_OBSTACLE = "StopForObstacle"
    EMERGENCY_STOP = "EmergencyStop"
    JUNCTION_APPROACH = "JunctionApproach"
    JUNCTION_YIELD = "JunctionYield"
    JUNCTION_CROSS = "JunctionCross"
    TRAFFIC_LIGHT_STOP = "TrafficLightStop"
    STOP_SIGN = "StopSign"


@dataclass
class LaneGap:
    """Nearest vehicles in one lane, relative to the ego (bumper gaps along the route)."""
    front_gap: float = INF
    front_v: float = INF
    rear_gap: float = INF
    rear_v: float = 0.0


@dataclass
class LaneOption:
    d_center: float
    gap: LaneGap = field(default_factory=LaneGap)


@dataclass
class Observation:
    t: float
    s: float
    d: float
    v: float
    v_des: float
    own: LaneOption
    left: Optional[LaneOption] = None     # same direction, change allowed, not a junction; else None
    right: Optional[LaneOption] = None
    route_d: float = 0.0                  # centre of the lane the route wants us in
    lead_gap: float = INF                 # moving lead in our lane (bumper gap)
    lead_v: float = INF
    blocker_gap: float = INF              # stopped obstacle in our lane
    blocker_stop_s: float = INF           # route s to stop at behind it
    own_lane_end: float = INF             # m until our current lane ends (INF on the route lane)
    junction_stop_s: float = INF          # route s of the stop line before the next junction
    in_junction: bool = False
    conflict_time: float = INF            # s until crossing traffic reaches our path through it
    tl_stop_s: float = INF                # route s (rear axle) to stop at for the next traffic light
    tl_state: str = ""                    # its state: Red / Yellow / Green / ...
    tl_ttr: float = INF                   # s until it shows red (CARLA phase timing; inf = unknown)
    tl_clear: float = 7.0                 # m past tl_stop_s our rear must travel to clear its line
    sign_stop_s: float = INF              # route s (rear axle) to stop at for the next stop sign
    planner_emergency: bool = False


@dataclass
class BehaviorParams:
    follow_range: float = 40.0       # m   lead closer than this -> Follow
    overtake_dv: float = 2.0         # m/s lead this much below v_des counts as slow
    overtake_patience: float = 3.0   # s   slow for this long before we try to pass
    blocker_range: float = 40.0      # m   stopped obstacle closer than this -> pass or stop
    min_front_gap: float = 8.0       # m   } gap check: front >= min + headway*v + ttc*closing
    front_headway: float = 1.0       # s   }
    min_rear_gap: float = 6.0        # m   } rear >= min + headway*v_rear + ttc*(v_rear - v)
    rear_headway: float = 1.0        # s   }
    ttc_min: float = 3.0             # s
    abort_scale: float = 0.5         # mid-change abort only if gaps fall below this x the need
    done_tol: float = 0.3            # m   change complete within this of the target centre
    change_timeout: float = 10.0     # s
    min_lane_time: float = 2.0       # s   settle this long in a lane before the next change
    emergency_clear: float = 0.5     # s   planner quiet this long -> leave EmergencyStop
    same_lane_tol: float = 1.0       # m   lane centres closer than this are the same lane
    stop_commit: float = 15.0        # m   } commit to stopping for a blocker only within
    b_comfort: float = 2.0           # m/s^2 } v^2/(2 b) + stop_commit; farther out keep driving
    lane_end_urgent: float = 40.0    # m   our lane ends within this -> return without settling
    junction_range: float = 30.0     # m   stop line closer than this -> junction logic
    v_junction: float = 5.0          # m/s approach / yield speed cap
    critical_gap: float = 4.5        # s   accept the junction if no conflict sooner than this
    accept_hold: float = 0.5         # s   from Yield, the gap must stay acceptable this long
    commit_margin: float = 2.0       # m   commit when within v^2/(2 b_comfort) + this of the line
    change_time: float = 3.5         # s   } a pass needs v*(2*change_time + pass_gain/dv) of road
    pass_gain: float = 25.0          # m   } before the next junction's stop line; a return needs
    return_margin: float = 5.0       # m   } v*change_time + return_margin (unless urgent)
    tl_range: float = 45.0           # m   traffic lights / stop signs closer than this are acted on
    sign_wait: float = 1.0           # s   standing still at a stop sign before moving on
    sign_tol: float = 1.5            # m   "at the line" tolerance for a stop sign
    tl_v_clear: float = 4.0          # m/s speed assumed to clear a light's line (we are slower when starting)
    tl_ttr_margin: float = 0.5       # s   stop on green if red comes before we clear + this (stale green)


@dataclass
class Directive:
    state: State
    d_target: float                  # lane centre to aim for
    lanes: List[float]               # lane centres the planner's corridor may use
    s_stop: float = INF
    reason: str = ""
    v_cap: float = INF               # speed cap (junction approach / yield)


def gap_ok(g: LaneGap, v: float, p: BehaviorParams, scale: float = 1.0) -> Tuple[bool, str]:
    """Is there room to move into a lane with these neighbours? Returns (ok, explanation)."""
    front_need = scale * (p.min_front_gap + p.front_headway * v + p.ttc_min * max(0.0, v - g.front_v))
    rear_need = scale * (p.min_rear_gap + p.rear_headway * g.rear_v + p.ttc_min * max(0.0, g.rear_v - v))
    if g.front_gap < front_need:
        return False, f"front gap {g.front_gap:.1f} < {front_need:.1f} m"
    if g.rear_gap < rear_need:
        return False, f"rear gap {g.rear_gap:.1f} < {rear_need:.1f} m"
    return True, "gaps ok"


class BehaviorFSM:
    def __init__(self, params: Optional[BehaviorParams] = None):
        self.p = params or BehaviorParams()
        self.state = State.LANE_FOLLOW
        self.log: List[Tuple[float, str, str, str]] = []   # (t, from, to, reason)
        self._origin_d = self._target_d = 0.0
        self._change_t0 = -INF
        self._lane_t0 = 0.0          # when we settled in the current lane
        self._slow_since: Optional[float] = None
        self._quiet_since: Optional[float] = None
        self._ok_since: Optional[float] = None
        self._inside = False         # JunctionCross: have we been inside the junction yet
        self._sign_done: Optional[float] = None   # stop line of the last stop sign we fully stopped at
        self._sign_since: Optional[float] = None
        self._tl_go: Optional[float] = None       # light line we committed to on yellow
        self._tl_stale: Optional[float] = None    # light line we decided to stop at on a stale green

    # -- helpers --------------------------------------------------------------------------------
    def _go(self, t: float, new: State, reason: str) -> None:
        if new != self.state:
            self.log.append((round(t, 2), self.state.value, new.value, reason))
            self.state = new

    def _keep_lane(self, o: Observation, s_stop: float = INF, reason: str = "") -> Directive:
        return Directive(self.state, o.own.d_center, [o.own.d_center], s_stop, reason)

    def _start_change(self, o: Observation, side: State, target_d: float, reason: str) -> Directive:
        self._origin_d, self._target_d, self._change_t0 = o.own.d_center, target_d, o.t
        self._go(o.t, side, reason)
        return Directive(self.state, target_d, [self._origin_d, target_d], INF, reason)

    def _settle(self, t: float) -> None:
        self._lane_t0, self._slow_since = t, None

    # -- main -----------------------------------------------------------------------------------
    def step(self, o: Observation) -> Directive:
        p = self.p

        # 1. emergency: the planner found no safe plan
        if o.planner_emergency:
            self._quiet_since = None
            self._go(o.t, State.EMERGENCY_STOP, "planner found no safe plan")
            return self._keep_lane(o, o.blocker_stop_s, "emergency")
        if self.state == State.EMERGENCY_STOP:
            if self._quiet_since is None:
                self._quiet_since = o.t
            if o.t - self._quiet_since < p.emergency_clear:
                return self._keep_lane(o, o.blocker_stop_s, "emergency (clearing)")
            self._go(o.t, State.LANE_FOLLOW, "planner recovered")
            self._settle(o.t)

        # 2. lane change in progress
        if self.state in (State.CHANGE_LEFT, State.CHANGE_RIGHT):
            return self._continue_change(o)

        # 2b. traffic lights and stop signs (before junction gap acceptance, which follows on green)
        td = self._traffic(o)
        if td is not None:
            return td

        # 3. junctions: approach slowly, yield at the line until the gap is acceptable, commit
        jd = self._junction(o)
        if jd is not None:
            return jd

        # 4. a reason to pass?
        slow = o.lead_gap < p.follow_range and o.lead_v < o.v_des - p.overtake_dv
        if slow:
            if self._slow_since is None:
                self._slow_since = o.t
        else:
            self._slow_since = None
        blocked = o.blocker_gap < p.blocker_range
        impatient = slow and o.t - self._slow_since >= p.overtake_patience - 1e-9
        settled = o.t - self._lane_t0 >= p.min_lane_time - 1e-9
        to_junction = o.junction_stop_s - o.s
        dv = max(0.5, o.v - (0.0 if blocked else o.lead_v))
        room_to_pass = to_junction > o.v * (2.0 * p.change_time + p.pass_gain / dv)
        if (blocked or impatient) and settled and room_to_pass:
            why = "pass stopped obstacle" if blocked else f"pass slow lead ({o.lead_v:.1f} m/s)"
            for side, opt in ((State.CHANGE_LEFT, o.left), (State.CHANGE_RIGHT, o.right)):
                if opt is not None and gap_ok(opt.gap, o.v, p)[0]:
                    return self._start_change(o, side, opt.d_center, why)
        if blocked and o.blocker_gap < o.v ** 2 / (2.0 * p.b_comfort) + p.stop_commit:
            self._go(o.t, State.STOP_FOR_OBSTACLE, "blocked, no safe lane change")
            return self._keep_lane(o, o.blocker_stop_s, "stop behind obstacle")

        # 4. back to the route's lane when we are off it
        urgent = o.own_lane_end < p.lane_end_urgent
        room_to_return = urgent or to_junction > o.v * p.change_time + p.return_margin
        if (settled or urgent) and room_to_return and abs(o.own.d_center - o.route_d) > p.same_lane_tol:
            side, opt = ((State.CHANGE_LEFT, o.left) if o.route_d < o.own.d_center
                         else (State.CHANGE_RIGHT, o.right))
            if opt is not None and abs(opt.d_center - o.route_d) < p.same_lane_tol \
                    and gap_ok(opt.gap, o.v, p)[0]:
                return self._start_change(o, side, opt.d_center,
                                          "lane ends, return to route lane" if urgent and not settled
                                          else "return to route lane")

        # 5. follow / lane follow (IDM does the gap keeping)
        if o.lead_gap < p.follow_range:
            self._go(o.t, State.FOLLOW, f"lead at {o.lead_gap:.0f} m")
        else:
            self._go(o.t, State.LANE_FOLLOW,
                     "obstacle ahead, waiting for a lane change" if blocked else "lane clear")
        return self._keep_lane(o)

    def _traffic(self, o: Observation) -> Optional[Directive]:
        p, own = self.p, o.own.d_center
        near = o.blocker_gap < o.v ** 2 / (2.0 * p.b_comfort) + p.stop_commit
        b_stop = o.blocker_stop_s if near else INF
        # stop sign: one full stop at the line, then normal logic (junction gap acceptance) continues
        done = self._sign_done is not None and abs(o.sign_stop_s - self._sign_done) < 1.0
        if math.isfinite(o.sign_stop_s) and not done:
            dist = o.sign_stop_s - o.s
            if dist < -p.sign_tol:                   # past it without stopping: never stop inside
                self._sign_done = o.sign_stop_s
            elif dist < p.tl_range:
                if abs(dist) <= p.sign_tol and o.v < 0.1:
                    if self._sign_since is None:
                        self._sign_since = o.t
                    if o.t - self._sign_since >= p.sign_wait - 1e-9:
                        self._sign_done, self._sign_since = o.sign_stop_s, None
                        self._go(o.t, State.LANE_FOLLOW, "stop sign: full stop made")
                        return None
                else:
                    self._sign_since = None
                self._go(o.t, State.STOP_SIGN, f"stop sign in {max(dist, 0.0):.0f} m")
                return Directive(self.state, own, [own], min(o.sign_stop_s, b_stop), "stop sign", p.v_junction)
        # stale green: the light turns red before our tail can clear its line (CARLA's short yellows make
        # a late-yellow commit a red-light violation) -> stop now while that is still comfortable
        if math.isfinite(o.tl_stop_s) and o.tl_state == "Green" and math.isfinite(o.tl_ttr):
            dist = o.tl_stop_s - o.s
            committed = self._tl_go is not None and abs(self._tl_go - o.tl_stop_s) < 1.0
            t_clear = (max(dist, 0.0) + o.tl_clear) / max(o.v, p.tl_v_clear)
            comfortable = dist > o.v ** 2 / (2.0 * p.b_comfort) - 0.5
            # once decided, keep stopping for this line (hysteresis): t_clear uses our current speed, so
            # re-deciding while we still accelerate would release the stop and meet the yellow too close
            latched = self._tl_stale is not None and abs(self._tl_stale - o.tl_stop_s) < 1.0
            if -0.5 < dist < p.tl_range and not committed and (
                    latched or (comfortable and o.tl_ttr < t_clear + p.tl_ttr_margin)):
                if not latched:
                    self._tl_stale = o.tl_stop_s
                    self._go(o.t, State.TRAFFIC_LIGHT_STOP, f"green ends in {o.tl_ttr:.1f} s, before we clear")
                return Directive(self.state, own, [own], min(o.tl_stop_s, b_stop), "traffic light")
        # traffic light: red -> stop; yellow -> stop only if a comfortable stop is still possible,
        # otherwise commit to this line (a yellow->red flip a moment later must not cause a panic stop)
        if math.isfinite(o.tl_stop_s) and o.tl_state in ("Red", "Yellow"):
            if o.tl_state == "Red":
                self._tl_stale = None                # the stale green ended: normal red/green from here
            dist = o.tl_stop_s - o.s
            committed = self._tl_go is not None and abs(self._tl_go - o.tl_stop_s) < 1.0
            comfortable = dist > o.v ** 2 / (2.0 * p.b_comfort) - 0.5
            if -0.5 < dist < p.tl_range and not committed:
                if o.tl_state == "Red" or comfortable or self.state == State.TRAFFIC_LIGHT_STOP:
                    self._go(o.t, State.TRAFFIC_LIGHT_STOP, f"{o.tl_state.lower()} light in {max(dist, 0.0):.0f} m")
                    return Directive(self.state, own, [own], min(o.tl_stop_s, b_stop), "traffic light")
                self._tl_go = o.tl_stop_s            # yellow, too close to stop comfortably: go
        if self.state == State.TRAFFIC_LIGHT_STOP:
            self._go(o.t, State.LANE_FOLLOW, "light turned green" if o.tl_state not in ("Red", "Yellow")
                     else "passed the stop line while " + o.tl_state.lower())
        elif self.state == State.STOP_SIGN:
            self._go(o.t, State.LANE_FOLLOW, "stop sign handled")
        return None

    def _junction(self, o: Observation) -> Optional[Directive]:
        p, own = self.p, o.own.d_center
        # a stopped car only sets a stop line here once we would have to start braking for it
        near = o.blocker_gap < o.v ** 2 / (2.0 * p.b_comfort) + p.stop_commit
        b_stop = o.blocker_stop_s if near else INF
        if self.state == State.JUNCTION_CROSS:
            if o.in_junction:
                self._inside = True
            if o.in_junction or not self._inside:      # committed: drive through, never stop inside
                return Directive(self.state, own, [own], b_stop, "crossing")
            self._go(o.t, State.LANE_FOLLOW, "junction cleared")   # no lane change: keep the settle clock
            self._inside = False
        if o.in_junction:                              # inside without a decision (e.g. started there)
            self._inside = True
            self._go(o.t, State.JUNCTION_CROSS, "already in junction")
            return Directive(self.state, own, [own], b_stop, "crossing")
        if abs(own - o.route_d) > p.same_lane_tol and o.own_lane_end < p.lane_end_urgent:
            # our lane ends before the junction: get back to the route's lane first
            self._ok_since = None
            return None
        dist = o.junction_stop_s - o.s
        if not dist < p.junction_range:
            self._ok_since = None
            return None
        ok_now = o.conflict_time >= p.critical_gap
        if ok_now:
            if self._ok_since is None:
                self._ok_since = o.t
        else:
            self._ok_since = None
        hold = p.accept_hold if self.state == State.JUNCTION_YIELD else 0.0
        ok = ok_now and o.t - self._ok_since >= hold - 1e-9
        if ok and dist < o.v ** 2 / (2.0 * p.b_comfort) + p.commit_margin:
            self._inside = False
            self._go(o.t, State.JUNCTION_CROSS,
                     f"gap accepted ({o.conflict_time:.1f} s)" if math.isfinite(o.conflict_time)
                     else "no crossing traffic")
            return Directive(self.state, own, [own], b_stop, "crossing")
        if ok:
            self._go(o.t, State.JUNCTION_APPROACH, "approaching junction")
            return Directive(self.state, own, [own], b_stop, "approach", p.v_junction)
        self._go(o.t, State.JUNCTION_YIELD, f"yield: traffic in {o.conflict_time:.1f} s")
        return Directive(self.state, own, [own], min(o.junction_stop_s, b_stop), "yield",
                         p.v_junction)

    def _continue_change(self, o: Observation) -> Directive:
        p = self.p
        span = [self._origin_d, self._target_d]
        if abs(o.d - self._target_d) < p.done_tol:
            self._go(o.t, State.LANE_FOLLOW, "lane change complete")
            self._settle(o.t)
            return Directive(self.state, self._target_d, [self._target_d], INF, "change complete")
        crossed = abs(o.d - self._origin_d) > abs(self._target_d - self._origin_d) / 2.0
        if not crossed:
            match = [op for op in (o.own, o.left, o.right)
                     if op is not None and abs(op.d_center - self._target_d) < p.same_lane_tol]
            if not match:
                ok, why = False, "target lane no longer available"
            elif match[0] is o.own:       # already counted as in the target lane: just finish
                ok, why = True, ""
            else:
                ok, why = gap_ok(match[0].gap, o.v, p, p.abort_scale)
            if not ok or o.t - self._change_t0 > p.change_timeout:
                self._go(o.t, State.LANE_FOLLOW, f"abort: {why if not ok else 'timeout'}")
                self._settle(o.t)
                return Directive(self.state, self._origin_d, [self._origin_d], INF, "abort")
        elif o.t - self._change_t0 > p.change_timeout:   # past halfway: finish into the target lane
            self._go(o.t, State.LANE_FOLLOW, "timeout past halfway, settling in target lane")
            self._settle(o.t)
            return Directive(self.state, self._target_d, [self._target_d], INF, "timeout")
        return Directive(self.state, self._target_d, span, INF, "changing")
