"""Tests for traffic-light and stop-sign handling in the behavior FSM (Step 8.5)."""
import math

from carla_plan.behavior import BehaviorFSM, LaneOption, Observation, State

INF = math.inf


def o(t, s, v=8.0, **kw):
    base = dict(t=t, s=s, d=0.0, v=v, v_des=8.0, own=LaneOption(0.0))
    base.update(kw)
    return Observation(**base)


def test_red_light_stops_green_goes():
    f = BehaviorFSM()
    dr = f.step(o(0.0, 100.0, tl_stop_s=120.0, tl_state="Red"))
    assert dr.state == State.TRAFFIC_LIGHT_STOP and dr.s_stop == 120.0
    dr = f.step(o(0.1, 100.8, tl_stop_s=120.0, tl_state="Green"))
    assert dr.state == State.LANE_FOLLOW and dr.s_stop == INF and f.log[-1][3] == "light turned green"


def test_yellow_far_stops_near_goes_and_stays_committed():
    f = BehaviorFSM()
    assert f.step(o(0.0, 100.0, tl_stop_s=130.0, tl_state="Yellow")).state == State.TRAFFIC_LIGHT_STOP  # 30 > 16
    g = BehaviorFSM()
    dr = g.step(o(0.0, 100.0, tl_stop_s=105.0, tl_state="Yellow"))      # 5 m < 8^2/4 = 16 m: go
    assert dr.state != State.TRAFFIC_LIGHT_STOP and dr.s_stop == INF
    dr = g.step(o(0.1, 100.8, tl_stop_s=105.0, tl_state="Red"))         # flips red: committed, keep going
    assert dr.state != State.TRAFFIC_LIGHT_STOP and dr.s_stop == INF


def test_red_line_already_passed_is_ignored():
    f = BehaviorFSM()
    assert f.step(o(0.0, 121.0, tl_stop_s=120.0, tl_state="Red")).state != State.TRAFFIC_LIGHT_STOP


def test_stop_sign_full_stop_wait_then_go_once():
    f = BehaviorFSM()
    dr = f.step(o(0.0, 100.0, sign_stop_s=120.0))
    assert dr.state == State.STOP_SIGN and dr.s_stop == 120.0 and dr.v_cap == 5.0
    assert f.step(o(5.0, 119.6, v=0.0, sign_stop_s=120.0)).state == State.STOP_SIGN      # stopped: wait 1 s
    assert f.step(o(5.5, 119.6, v=0.0, sign_stop_s=120.0)).state == State.STOP_SIGN
    dr = f.step(o(6.0, 119.6, v=0.0, sign_stop_s=120.0))
    assert dr.state == State.LANE_FOLLOW and f.log[-1][3] == "stop sign: full stop made"
    dr = f.step(o(6.5, 120.2, v=1.0, sign_stop_s=120.0))                                 # same sign: no re-stop
    assert dr.state != State.STOP_SIGN and dr.s_stop == INF


def test_stop_sign_overshoot_does_not_stop_inside():
    f = BehaviorFSM()
    dr = f.step(o(0.0, 122.0, v=5.0, sign_stop_s=120.0))
    assert dr.state != State.STOP_SIGN and dr.s_stop == INF
    assert f.step(o(0.1, 122.5, v=5.0, sign_stop_s=120.0)).state != State.STOP_SIGN


def test_moving_at_the_line_is_not_a_stop():
    f = BehaviorFSM()
    f.step(o(0.0, 100.0, sign_stop_s=120.0))
    for k in range(30):                        # rolling through slowly at 0.5 m/s: never counts as stopped
        dr = f.step(o(1.0 + 0.1 * k, 119.0 + 0.02 * k, v=0.5, sign_stop_s=120.0))
    assert dr.state == State.STOP_SIGN


def test_no_traffic_control_changes_nothing():
    f = BehaviorFSM()
    assert f.step(o(0.0, 100.0)).state == State.LANE_FOLLOW


if __name__ == "__main__":
    tests = [(n, fn) for n, fn in sorted(globals().items()) if n.startswith("test_")]
    for n, fn in tests:
        fn()
        print(f"ok  {n}")
    print(f"{len(tests)} traffic tests passed")


def test_stale_green_stops_when_red_comes_before_we_clear():
    f = BehaviorFSM()
    # 15 m out at 6 m/s: clearing takes (15 + 7) / 6 = 3.7 s; red in 2 s -> stop now (15 m > 9 m comfortable)
    dr = f.step(o(0.0, 100.0, v=6.0, tl_stop_s=115.0, tl_state="Green", tl_ttr=2.0))
    assert dr.state == State.TRAFFIC_LIGHT_STOP and dr.s_stop == 115.0 and "green ends" in f.log[-1][3]


def test_fresh_green_goes_and_unknown_timing_goes():
    f = BehaviorFSM()
    assert f.step(o(0.0, 100.0, v=6.0, tl_stop_s=115.0, tl_state="Green", tl_ttr=12.0)).state != State.TRAFFIC_LIGHT_STOP
    g = BehaviorFSM()
    assert g.step(o(0.0, 100.0, v=6.0, tl_stop_s=115.0, tl_state="Green")).state != State.TRAFFIC_LIGHT_STOP


def test_stale_green_too_close_to_stop_comfortably_goes():
    f = BehaviorFSM()
    # 3 m out at 8 m/s: a comfortable stop needs 16 m -> keep going even though red comes soon
    assert f.step(o(0.0, 100.0, tl_stop_s=103.0, tl_state="Green", tl_ttr=1.0)).state != State.TRAFFIC_LIGHT_STOP


def test_stale_green_waits_at_the_line_then_goes_on_the_next_green():
    f = BehaviorFSM()
    f.step(o(0.0, 100.0, v=6.0, tl_stop_s=115.0, tl_state="Green", tl_ttr=2.0))
    assert f.step(o(5.0, 114.8, v=0.0, tl_stop_s=115.0, tl_state="Red", tl_ttr=0.0)).state == State.TRAFFIC_LIGHT_STOP
    dr = f.step(o(30.0, 114.8, v=0.0, tl_stop_s=115.0, tl_state="Green", tl_ttr=13.0))
    assert dr.state == State.LANE_FOLLOW and f.log[-1][3] == "light turned green"


def test_stale_green_decision_holds_while_we_still_accelerate():
    f = BehaviorFSM()
    # decided at 2 m/s, 40 m out: clearing (40 + 7) / 4 = 11.8 s > red in 8 s -> stop
    assert f.step(o(0.0, 100.0, v=2.0, tl_stop_s=140.0, tl_state="Green", tl_ttr=8.0)).state == State.TRAFFIC_LIGHT_STOP
    # a moment later we are faster: alone this would say (35 + 7) / 8 = 5.3 s < 7 s, i.e. "go" -- but we hold
    dr = f.step(o(1.0, 105.0, v=8.0, tl_stop_s=140.0, tl_state="Green", tl_ttr=7.0))
    assert dr.state == State.TRAFFIC_LIGHT_STOP and dr.s_stop == 140.0
    assert f.step(o(5.0, 125.0, v=3.0, tl_stop_s=140.0, tl_state="Yellow", tl_ttr=2.0)).state == State.TRAFFIC_LIGHT_STOP
    assert f.step(o(9.0, 139.8, v=0.0, tl_stop_s=140.0, tl_state="Red", tl_ttr=0.0)).state == State.TRAFFIC_LIGHT_STOP
    dr = f.step(o(40.0, 139.8, v=0.0, tl_stop_s=140.0, tl_state="Green", tl_ttr=13.0))   # fresh green: go
    assert dr.state == State.LANE_FOLLOW and f.log[-1][3] == "light turned green"
