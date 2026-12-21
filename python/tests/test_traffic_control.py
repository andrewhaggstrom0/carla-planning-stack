"""TrafficControl finds lights the way ScenarioRunner judges them (Step 9.3b): a light whose
get_stop_waypoints() misses our lane is still found from its trigger volume."""
import math

import numpy as np

from carla_plan import ReferencePath
from carla_plan.traffic_control import TrafficControl


class Loc:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = x, y, z


class Rot:
    def __init__(self, yaw):
        self.yaw = yaw


class TF:
    def __init__(self, loc, yaw=0.0):
        self.location, self.rotation = loc, Rot(yaw)

    def transform(self, local):          # rotation about z by yaw, then translation
        c, s = math.cos(math.radians(self.rotation.yaw)), math.sin(math.radians(self.rotation.yaw))
        return Loc(self.location.x + c * local.x - s * local.y, self.location.y + s * local.x + c * local.y,
                   self.location.z + local.z)


class WP:
    """A straight road along +x: road 1 lane -1 before x=50, junction (road 99) 50..70, road 2 after."""
    def __init__(self, x, y=0.0):
        self.x = x
        self.road_id, self.lane_id = (1, -1) if x < 50 else ((99, -1) if x < 70 else (2, -1))
        self.is_junction = 50 <= x < 70
        self.transform = TF(Loc(x, y), 0.0)

    def next(self, d):
        return [WP(self.x + d)]


class Map:
    def get_waypoint(self, loc):
        return WP(loc.x) if abs(loc.y) < 3.5 else None


class Box:
    def __init__(self, loc, ext):
        self.location, self.extent = loc, ext


class Light:
    def __init__(self, id_, tf, trig_loc, trig_ext, stop_wps):
        self.id, self._tf, self._stops = id_, tf, stop_wps
        self.trigger_volume = Box(trig_loc, trig_ext)

    def get_transform(self):
        return self._tf

    def get_stop_waypoints(self):
        return self._stops


class Actors(list):
    def filter(self, pat):
        return Actors(a for a in self if pat.startswith("traffic.traffic_light"))


class World:
    def __init__(self, actors):
        self._a = Actors(actors)

    def get_actors(self):
        return self._a


def path():
    xs = np.arange(0.0, 120.0, 1.0)
    return ReferencePath(list(xs), [0.0] * len(xs))


def light_without_stop_waypoints():
    # pole beside the road at (44, -5), yawed 90 deg: its trigger box (local x = across the road) sits on our lane
    return Light(7, TF(Loc(44.0, -5.0), 90.0), Loc(5.0, 0.0, 0.0), Loc(1.5, 3.0, 1.0), stop_wps=[])


def test_light_found_from_trigger_volume_at_junction_entry():
    tc = TrafficControl(World([light_without_stop_waypoints()]), Map(), path())
    assert len(tc.lights) == 1
    s, tl = tc.lights[0]
    assert tl.id == 7 and 49.0 <= s <= 50.0          # walked to the junction entry like SR


def test_stop_waypoint_still_used_and_earliest_wins():
    lt = light_without_stop_waypoints()
    lt._stops = [WP(46.0)]
    tc = TrafficControl(World([lt]), Map(), path())
    assert len(tc.lights) == 1 and abs(tc.lights[0][0] - 46.0) < 0.5


def test_opposite_direction_stop_line_ignored():
    lt = light_without_stop_waypoints()
    lt.trigger_volume = Box(Loc(500.0, 0.0, 0.0), Loc(1.0, 1.0, 1.0))   # trigger off our road
    back = WP(46.0)
    back.transform = TF(Loc(46.0, 0.0), 180.0)       # a stop line facing the other way
    lt._stops = [back]
    tc = TrafficControl(World([lt]), Map(), path())
    assert tc.lights == []


class JunctionMap(Map):
    """Inside the junction, a point off the lane centre snaps to an overlapping connector (other lane id)."""
    def get_waypoint(self, loc):
        w = WP(loc.x, loc.y)
        if w.is_junction and abs(loc.y) > 0.01:
            w.lane_id = -2
        return w if abs(loc.y) < 3.5 else None


def test_light_inside_junction_found_by_geometry_despite_lane_id():
    # pole at (55, -5): its trigger volume is inside the junction (x 50..70); the snapped point's lane id
    # differs from our path's, but it lies on our lane geometrically
    lt = Light(9, TF(Loc(55.0, -5.0), 90.0), Loc(5.0, 0.0, 0.0), Loc(1.5, 3.0, 1.0), stop_wps=[])
    tc = TrafficControl(World([lt]), JunctionMap(), path())
    assert len(tc.lights) == 1 and abs(tc.lights[0][0] - 55.0) < 0.6 and tc.rejected == []


def test_crossing_traffic_line_rejected_and_reported():
    lt = light_without_stop_waypoints()
    lt.trigger_volume = Box(Loc(500.0, 0.0, 0.0), Loc(1.0, 1.0, 1.0))
    cross = WP(60.0)
    cross.transform = TF(Loc(60.0, 1.0), 90.0)       # a line for traffic crossing our path
    lt._stops = [cross]
    tc = TrafficControl(World([lt]), Map(), path())
    assert tc.lights == [] and tc.rejected and tc.rejected[0][3] == "direction"
    assert "near-miss" in tc.summary()
