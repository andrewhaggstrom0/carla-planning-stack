"""Route -> smoothed ReferencePath -> SpeedProfile, shared by all run scripts."""
from __future__ import annotations

import numpy as np
from agents.navigation.global_route_planner import GlobalRoutePlanner

from ._core import ReferencePath, SpeedLimits, SpeedProfile, smooth_polyline


def plan_reference(cmap, cfg, start_location, goal_location):
    """Returns (raw CARLA route, smoothed ReferencePath)."""
    route = GlobalRoutePlanner(cmap, cfg.route.sampling_resolution).trace_route(
        start_location, goal_location)
    wx = [wp.transform.location.x for wp, _ in route]
    wy = [wp.transform.location.y for wp, _ in route]
    sx, sy = smooth_polyline(wx, wy, cfg.route.smoothing_length, cfg.route.resample_step)
    return route, ReferencePath(sx, sy)


def speed_limits(cfg) -> SpeedLimits:
    return SpeedLimits(v_max=cfg.route.target_speed_kmh / 3.6,
                       a_lat_max=cfg.control.a_lat_max,
                       a_accel=cfg.control.a_accel,
                       a_decel=cfg.control.a_decel)


def plan_speed(path, cfg, v_start: float = 0.0) -> SpeedProfile:
    return SpeedProfile(path, speed_limits(cfg), v_start=v_start, v_end=0.0)


def desired_speed(prof, s: float, v_now: float, horizon_s: float = 5.0, n: int = 25) -> float:
    """Planner's target speed from the speed plan over the distance the next horizon_s seconds cover.
    - Slowdowns ahead (corners): the slowest planned speed in that window, so they show up in time.
    - Speed-ups (pulling away, leaving a corner): the planned speed at the far end of the window;
      the stretch where the plan is still rising from the car's position is skipped, otherwise the
      car would only ever target the (low) speed it already has and lag the plan."""
    reach = max(10.0, max(v_now, prof.speed(s)) * horizon_s)
    vs = [prof.speed(x) for x in np.linspace(s, s + reach, n)]
    k = 0
    while k + 1 < n and vs[k + 1] >= vs[k] - 1e-6:
        k += 1
    return min(vs[k:])
