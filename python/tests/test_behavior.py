"""Unit tests for the behavior FSM (Step 7.4a). Run: python python/tests/test_behavior.py (or pytest)."""
import math

from carla_plan.behavior import (BehaviorFSM, LaneGap, LaneOption, Observation, State, gap_ok,
                                 BehaviorParams)

INF = math.inf


def obs(t, **kw):
    base = dict(t=t, s=100.0 + 8 * t, d=0.0, v=8.0, v_des=8.0, own=LaneOption(0.0))
    base.update(kw)
    return Observation(**base)


def test_free_road_lane_follow():
    f = BehaviorFSM()
    dr = f.step(obs(0.0))
    assert dr.state == State.LANE_FOLLOW and dr.d_target == 0.0 and dr.lanes == [0.0] and dr.s_stop == INF


def test_lead_at_desired_speed_is_followed_not_passed():
    f = BehaviorFSM()
    for k in range(100):
        dr = f.step(obs(0.1 * k, lead_gap=30.0, lead_v=8.0, left=LaneOption(-3.5)))
    assert dr.state == State.FOLLOW


def test_slow_lead_passed_after_patience():
    f = BehaviorFSM()
    states = [f.step(obs(0.1 * k, lead_gap=20.0, lead_v=3.0, left=LaneOption(-3.5))).state
              for k in range(31)]
    assert all(s == State.FOLLOW for s in states[:30])          # t < 3 s: still following
    assert states[30] == State.CHANGE_LEFT                      # t = 3 s: go
    assert f.log[-1][2] == "ChangeLeft" and "slow lead" in f.log[-1][3]


def test_blocked_with_busy_left_lane_stops_then_changes_when_clear():
    f = BehaviorFSM()
    busy = LaneOption(-3.5, LaneGap(rear_gap=5.0, rear_v=10.0))
    far = f.step(obs(4.9, v=3.0, blocker_gap=40.0, blocker_stop_s=175.0, left=busy))
    assert far.state == State.LANE_FOLLOW and far.s_stop == INF     # beyond 3^2/4 + 15 m: keep going
    dr = f.step(obs(5.0, v=3.0, blocker_gap=15.0, blocker_stop_s=150.0, left=busy))
    assert dr.state == State.STOP_FOR_OBSTACLE and dr.s_stop == 150.0 and dr.lanes == [0.0]
    dr = f.step(obs(5.1, v=3.0, blocker_gap=14.0, blocker_stop_s=150.0, left=LaneOption(-3.5)))
    assert dr.state == State.CHANGE_LEFT and dr.d_target == -3.5 and dr.lanes == [0.0, -3.5]


def test_change_completes_then_returns_to_route_lane():
    f = BehaviorFSM()
    f.step(obs(5.0, blocker_gap=25.0, blocker_stop_s=150.0, left=LaneOption(-3.5)))
    assert f.state == State.CHANGE_LEFT
    dr = f.step(obs(6.0, d=-3.4, own=LaneOption(-3.5), right=LaneOption(0.0)))
    assert dr.state == State.LANE_FOLLOW and dr.d_target == -3.5
    passed = LaneOption(0.0, LaneGap(rear_gap=10.0, rear_v=0.0))   # the stopped car, now behind us
    dr = f.step(obs(6.5, d=-3.5, own=LaneOption(-3.5), right=passed))
    assert dr.state == State.LANE_FOLLOW                         # not settled for 2 s yet
    dr = f.step(obs(8.1, d=-3.5, own=LaneOption(-3.5), right=passed))
    assert dr.state == State.CHANGE_RIGHT and dr.d_target == 0.0 and "return" in f.log[-1][3]


def test_lane_ending_forces_early_return():
    f = BehaviorFSM()
    f.step(obs(5.0, blocker_gap=25.0, blocker_stop_s=150.0, left=LaneOption(-3.5)))
    f.step(obs(6.0, d=-3.4, own=LaneOption(-3.5), right=LaneOption(0.0)))      # change complete
    dr = f.step(obs(6.5, d=-3.5, own=LaneOption(-3.5), right=LaneOption(0.0), own_lane_end=30.0))
    assert dr.state == State.CHANGE_RIGHT and "lane ends" in f.log[-1][3]


def test_route_lane_still_occupied_ahead_waits():
    f = BehaviorFSM()
    f._lane_t0 = -10.0
    ahead = LaneOption(0.0, LaneGap(front_gap=10.0, front_v=4.0))   # slow car still ahead there
    dr = f.step(obs(0.0, d=-3.5, own=LaneOption(-3.5), right=ahead))
    assert dr.state == State.LANE_FOLLOW and dr.d_target == -3.5


def test_abort_before_halfway_when_gap_closes():
    f = BehaviorFSM()
    f.step(obs(5.0, blocker_gap=25.0, blocker_stop_s=150.0, left=LaneOption(-3.5)))
    closing = LaneOption(-3.5, LaneGap(rear_gap=3.0, rear_v=12.0))
    dr = f.step(obs(5.2, d=-0.5, blocker_gap=23.0, blocker_stop_s=150.0, left=closing))
    assert dr.state == State.LANE_FOLLOW and dr.d_target == 0.0 and "abort" in f.log[-1][3]


def test_target_counted_as_own_lane_does_not_abort():
    f = BehaviorFSM()
    f.step(obs(5.0, blocker_gap=25.0, blocker_stop_s=150.0, left=LaneOption(-3.5)))
    # d = -1.5 is short of halfway, but the tracker already places us in the target lane
    dr = f.step(obs(5.4, d=-1.5, own=LaneOption(-3.5), right=LaneOption(0.0)))
    assert dr.state == State.CHANGE_LEFT and dr.d_target == -3.5


def test_past_halfway_does_not_abort():
    f = BehaviorFSM()
    f.step(obs(5.0, blocker_gap=25.0, blocker_stop_s=150.0, left=LaneOption(-3.5)))
    closing = LaneOption(0.0, LaneGap(rear_gap=3.0, rear_v=12.0))
    dr = f.step(obs(5.5, d=-2.2, own=LaneOption(-3.5), right=closing))
    assert dr.state == State.CHANGE_LEFT and dr.d_target == -3.5


def test_no_usable_lane_stops_for_obstacle():
    f = BehaviorFSM()
    dr = f.step(obs(3.0, blocker_gap=20.0, blocker_stop_s=140.0, left=None, right=None))
    assert dr.state == State.STOP_FOR_OBSTACLE and dr.s_stop == 140.0


def test_emergency_and_recovery():
    f = BehaviorFSM()
    assert f.step(obs(1.0, planner_emergency=True)).state == State.EMERGENCY_STOP
    assert f.step(obs(1.1)).state == State.EMERGENCY_STOP
    assert f.step(obs(1.4)).state == State.EMERGENCY_STOP       # quiet 0.3 s
    assert f.step(obs(1.7)).state == State.LANE_FOLLOW          # quiet 0.6 s
    assert [e[2] for e in f.log] == ["EmergencyStop", "LaneFollow"]


def test_gap_ok_numbers():
    p = BehaviorParams()
    assert gap_ok(LaneGap(), 8.0, p)[0]
    ok, why = gap_ok(LaneGap(front_gap=10.0, front_v=4.0), 8.0, p)     # needs 8 + 8 + 12 = 28 m
    assert not ok and "front" in why and "28.0" in why
    ok, why = gap_ok(LaneGap(rear_gap=20.0, rear_v=12.0), 8.0, p)      # needs 6 + 12 + 12 = 30 m
    assert not ok and "rear" in why and "30.0" in why


if __name__ == "__main__":
    tests = [(n, f) for n, f in sorted(globals().items()) if n.startswith("test_")]
    for n, f in tests:
        f()
        print(f"ok  {n}")
    print(f"{len(tests)} behavior tests passed")
