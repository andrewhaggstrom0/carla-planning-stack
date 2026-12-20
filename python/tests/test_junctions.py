"""Tests for junction helpers and the FSM's junction states (Step 7.5a).
Run: python python/tests/test_junctions.py (or pytest)."""
import math
from types import SimpleNamespace as NS

from carla_plan.behavior import BehaviorFSM, LaneOption, Observation, State
from carla_plan.junctions import conflict_arrival, junction_spans, next_junction

INF = math.inf


def pred(x0, y0, vx, vy, n=51, dt=0.1, length=4.5):
    return NS(id=7, length=length,
              poses=[NS(x=x0 + vx * k * dt, y=y0 + vy * k * dt, t=k * dt) for k in range(n)])


def test_spans_and_next():
    s = list(range(0, 20))
    j = [0, 0, 1, 1, 1, 0, 0, 1, 0, 0, 1, 1, 1, 1, 0, 0, 0, 0, 1, 1]
    sp = junction_spans(s, [bool(v) for v in j])
    assert sp == [(2, 4), (10, 13), (18, 19)] or sp == [(2, 4), (10, 13)]   # 1-sample run at 7 dropped
    assert (7, 7) not in sp
    assert next_junction(sp, 0) == (2, 4)
    assert next_junction(sp, 3) == (2, 4)          # inside it
    assert next_junction(sp, 5) == (10, 13)


def test_conflict_crossing_car():
    zone = [(x, 0.0) for x in range(0, 21)]        # our path through the junction: y = 0, x 0..20
    t, who = conflict_arrival(zone, [pred(10.0, -30.0, 0.0, 6.0)])   # 30 m away at 6 m/s
    # enters within 2.25 + 1.5 = 3.75 m of the zone at y = -3.75 -> (30 - 3.75) / 6 = 4.375 s
    assert who == 7 and abs(t - 4.4) < 0.11


def test_conflict_none_and_inside():
    zone = [(x, 0.0) for x in range(0, 21)]
    assert conflict_arrival(zone, [pred(10.0, -10.0, 0.0, -6.0)])[0] == INF   # driving away
    assert conflict_arrival(zone, [pred(10.0, -50.0, 0.0, 6.0)])[0] == INF    # beyond 5 s horizon
    assert conflict_arrival(zone, [pred(10.0, 1.0, 0.0, 6.0)])[0] == 0.0      # in the zone now
    assert conflict_arrival([], [pred(10.0, 1.0, 0.0, 6.0)])[0] == INF


def jobs(t, s, v=8.0, **kw):
    base = dict(t=t, s=s, d=0.0, v=v, v_des=8.0, own=LaneOption(0.0), junction_stop_s=120.0)
    base.update(kw)
    return Observation(**base)


def test_far_junction_is_ignored():
    f = BehaviorFSM()
    assert f.step(jobs(0.0, 80.0)).state == State.LANE_FOLLOW      # 40 m > 30 m range


def test_clear_junction_approach_then_commit():
    f = BehaviorFSM()
    dr = f.step(jobs(0.0, 100.0))                   # 20 m out; commit distance 8^2/4 + 2 = 18 m
    assert dr.state == State.JUNCTION_APPROACH and dr.v_cap == 5.0 and dr.s_stop == INF
    dr = f.step(jobs(0.3, 103.0))
    assert dr.state == State.JUNCTION_CROSS and "no crossing traffic" in f.log[-1][3]


def test_far_blocker_beyond_junction_sets_no_stop():
    f = BehaviorFSM()
    dr = f.step(jobs(0.0, 100.0, blocker_gap=60.0, blocker_stop_s=170.0))
    assert dr.state == State.JUNCTION_APPROACH and dr.s_stop == INF
    dr = f.step(jobs(0.1, 100.0, blocker_gap=20.0, blocker_stop_s=125.0))   # 20 < 16 + 15: brake for it
    assert dr.s_stop == 125.0


def test_off_route_lane_returns_before_junction_logic():
    f = BehaviorFSM()
    f._lane_t0 = -10.0
    side = dict(d=-3.5, own=LaneOption(-3.5), right=LaneOption(0.0), route_d=0.0)
    dr = f.step(jobs(0.0, 100.0, own_lane_end=15.0, **side))      # lane ends: return first
    assert dr.state == State.CHANGE_RIGHT and dr.d_target == 0.0
    g = BehaviorFSM(); g._lane_t0 = -10.0
    dr = g.step(jobs(0.0, 100.0, **side))                          # lane continues: junction logic here
    assert dr.state == State.JUNCTION_APPROACH and dr.d_target == -3.5


def test_no_pass_when_junction_too_close():
    f = BehaviorFSM()
    kw = dict(lead_gap=20.0, lead_v=4.0, left=LaneOption(-3.5))
    for k in range(40):                     # slow lead for 4 s; junction 60 m ahead (< 8*(7+25/4) = 106)
        dr = f.step(Observation(t=0.1 * k, s=0.0, d=0.0, v=8.0, v_des=8.0, own=LaneOption(0.0),
                                junction_stop_s=60.0, **kw))
    assert dr.state == State.FOLLOW
    f2 = BehaviorFSM()
    for k in range(40):                     # same, junction 200 m ahead: pass
        dr = f2.step(Observation(t=0.1 * k, s=0.0, d=0.0, v=8.0, v_des=8.0, own=LaneOption(0.0),
                                 junction_stop_s=200.0, **kw))
    assert dr.state == State.CHANGE_LEFT


def test_return_deferred_near_junction_unless_urgent():
    base = dict(d=-3.5, own=LaneOption(-3.5), right=LaneOption(0.0), route_d=0.0)
    f = BehaviorFSM(); f._lane_t0 = -10.0
    dr = f.step(Observation(t=0.0, s=0.0, v=8.0, v_des=8.0, junction_stop_s=31.0 + 30.0, **base))
    assert dr.state == State.CHANGE_RIGHT                    # 61 m > 8*3.5 + 5 = 33 m (and outside range)
    f = BehaviorFSM(); f._lane_t0 = -10.0
    dr = f.step(Observation(t=0.0, s=0.0, v=8.0, v_des=8.0, junction_stop_s=45.0, **base))
    assert dr.state == State.CHANGE_RIGHT                    # 45 > 33: still fine
    f = BehaviorFSM(); f._lane_t0 = -10.0
    f.p.junction_range = 10.0                                # keep junction logic out of this test
    dr = f.step(Observation(t=0.0, s=0.0, v=8.0, v_des=8.0, junction_stop_s=20.0, **base))
    assert dr.state != State.CHANGE_RIGHT                    # 20 < 33: wait until after the junction
    f = BehaviorFSM(); f._lane_t0 = -10.0
    f.p.junction_range = 10.0
    dr = f.step(Observation(t=0.0, s=0.0, v=8.0, v_des=8.0, junction_stop_s=20.0,
                            own_lane_end=15.0, **base))
    assert dr.state == State.CHANGE_RIGHT                    # lane ends: go anyway


def test_yield_then_go_after_hold():
    f = BehaviorFSM()
    dr = f.step(jobs(0.0, 100.0, conflict_time=2.0))
    assert dr.state == State.JUNCTION_YIELD and dr.s_stop == 120.0 and dr.v_cap == 5.0
    dr = f.step(jobs(4.0, 119.8, v=0.0, conflict_time=2.0))        # waiting at the line
    assert dr.state == State.JUNCTION_YIELD
    dr = f.step(jobs(5.0, 119.8, v=0.0, conflict_time=6.0))        # gap opens
    assert dr.state == State.JUNCTION_YIELD                         # hold 0.5 s first
    dr = f.step(jobs(5.5, 119.8, v=0.0, conflict_time=6.0))
    assert dr.state == State.JUNCTION_CROSS and "gap accepted" in f.log[-1][3]


def test_committed_does_not_stop_and_clears():
    f = BehaviorFSM()
    f.step(jobs(0.0, 103.0))                                        # commit at once (17 m < 18 m)
    assert f.state == State.JUNCTION_CROSS
    dr = f.step(jobs(0.5, 110.0, conflict_time=1.0))               # new conflict after committing
    assert dr.state == State.JUNCTION_CROSS and dr.s_stop == INF
    assert f.step(jobs(1.5, 125.0, in_junction=True)).state == State.JUNCTION_CROSS
    dr = f.step(jobs(3.0, 140.0, in_junction=False, junction_stop_s=300.0))
    assert dr.state == State.LANE_FOLLOW and f.log[-1][3] == "junction cleared"


if __name__ == "__main__":
    tests = [(n, f) for n, f in sorted(globals().items()) if n.startswith("test_")]
    for n, f in tests:
        f()
        print(f"ok  {n}")
    print(f"{len(tests)} junction tests passed")
