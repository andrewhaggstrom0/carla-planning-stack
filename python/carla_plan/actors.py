"""Other road users -> planner obstacles (Step 6.3).

ObstacleTracker reads CARLA ground truth each tick (vehicles and pedestrians near the ego) and
returns ObstacleState objects at the CENTRE of each actor's bounding box. Yaw rate comes from the
change in yaw between ticks (no dependence on CARLA's angular-velocity sign convention), lightly
low-pass filtered because CTRV extrapolates it for 5 s.

min_clearance() measures the same quantity the planner uses (ego circles vs obstacle boxes), so
logged clearances and planned clearances are directly comparable."""
from __future__ import annotations

import math

from ._core import ObstacleState


def _wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class ObstacleTracker:
    def __init__(self, world, ego_id: int, max_range: float = 60.0, yaw_rate_alpha: float = 0.3):
        self.world, self.ego_id, self.max_range, self.alpha = world, ego_id, max_range, yaw_rate_alpha
        self._prev = {}   # actor id -> (t, yaw, filtered yaw rate)
        self._map = None  # for lane headings (prediction aligns lane changes with the lane)

    def update(self, t: float, ego_x: float, ego_y: float) -> list:
        out, seen = [], {}
        actors = self.world.get_actors()
        for a in list(actors.filter("vehicle.*")) + list(actors.filter("walker.pedestrian.*")):
            if a.id == self.ego_id:
                continue
            tf = a.get_transform()
            bb = a.bounding_box
            c = tf.transform(bb.location)              # bbox centre in the world
            if math.hypot(c.x - ego_x, c.y - ego_y) > self.max_range:
                continue
            yaw = math.radians(tf.rotation.yaw)
            vel = a.get_velocity()
            v = max(0.0, vel.x * math.cos(yaw) + vel.y * math.sin(yaw))  # reversing not modelled
            w = 0.0
            if a.id in self._prev:
                t0, yaw0, w0 = self._prev[a.id]
                if t > t0:
                    w = (1 - self.alpha) * w0 + self.alpha * _wrap(yaw - yaw0) / (t - t0)
            seen[a.id] = (t, yaw, w)
            out.append(ObstacleState(id=a.id, x=c.x, y=c.y, yaw=yaw, v=v, yaw_rate=w,
                                     length=2.0 * bb.extent.x, width=2.0 * bb.extent.y,
                                     lane_yaw=self._lane_yaw(a, c, yaw)))
        self._prev = seen
        return out


    def _lane_yaw(self, actor, c, yaw):
        """Heading of the driving lane a vehicle is in (NaN for walkers, inside junctions where lanes
        overlap, or when the lane runs against the car's heading by more than 60 deg)."""
        if not actor.type_id.startswith("vehicle."):
            return math.nan
        if self._map is None:
            self._map = self.world.get_map()
        wp = self._map.get_waypoint(c)
        if wp is None or wp.is_junction:
            return math.nan
        ly = math.radians(wp.transform.rotation.yaw)
        return ly if abs(_wrap(yaw - ly)) < math.radians(60.0) else math.nan


def footprint(cp):
    """Same circles as the C++ make_footprint: (offsets from the rear axle, radius)."""
    n = max(1, int(cp.n_circles))
    seg = cp.ego_length / n
    r = math.hypot(seg / 2.0, cp.ego_width / 2.0)
    return [cp.rear_to_center - cp.ego_length / 2.0 + seg * (k + 0.5) for k in range(n)], r


def _point_box(px, py, ob):
    c, s = math.cos(ob.yaw), math.sin(ob.yaw)
    dx, dy = px - ob.x, py - ob.y
    lx, ly = c * dx + s * dy, -s * dx + c * dy
    return math.hypot(max(abs(lx) - ob.length / 2.0, 0.0), max(abs(ly) - ob.width / 2.0, 0.0))


def min_clearance(cp, rear_x, rear_y, yaw, obstacles) -> float:
    """Smallest gap between the ego (rear-axle pose) and any obstacle box right now."""
    offs, r = footprint(cp)
    c, s = math.cos(yaw), math.sin(yaw)
    best = math.inf
    for ob in obstacles:
        for o in offs:
            best = min(best, _point_box(rear_x + o * c, rear_y + o * s, ob) - r)
    return best
