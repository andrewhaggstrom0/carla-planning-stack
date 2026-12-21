"""Traffic lights and stop signs along our route (Step 8.5), read from CARLA. Built once per route:
a light counts if one of its stop waypoints lies on the same road and lane as our route there (BasicAgent's
test); a stop sign counts if its trigger volume does. query(s) gives the next ones ahead (light state live)."""
from __future__ import annotations

import math


class TrafficControl:
    def __init__(self, world, cmap, path, max_d=3.5):
        self.path = path
        self.lights, self.signs = [], []
        L = path.length

        def same_lane(loc, s):
            p = path.position(s)
            w_route = cmap.get_waypoint(type(loc)(x=float(p[0]), y=float(p[1]), z=loc.z))
            w_obj = cmap.get_waypoint(loc)
            return (w_route is not None and w_obj is not None and w_route.road_id == w_obj.road_id
                    and w_route.lane_id == w_obj.lane_id)

        for tl in world.get_actors().filter("traffic.traffic_light*"):
            for wp in tl.get_stop_waypoints():
                loc = wp.transform.location
                f = path.to_frenet(loc.x, loc.y, 0.0, L)
                if 0.0 < f.s < L and abs(f.d) < max_d and same_lane(loc, f.s):
                    self.lights.append((f.s, tl))
        for sg in world.get_actors().filter("traffic.stop*"):
            c = sg.get_transform().transform(sg.trigger_volume.location)
            f = path.to_frenet(c.x, c.y, 0.0, L)
            if 0.0 < f.s < L and abs(f.d) < max_d and same_lane(c, f.s):
                self.signs.append(f.s)
        self.lights.sort(key=lambda x: x[0])
        self.signs.sort()

    def query(self, s_now, horizon=60.0):
        """Next light line ahead (route s, state 'Red'/'Yellow'/'Green'/...) and next stop sign (route s)."""
        out = dict(tl_line_s=math.inf, tl_state="", sign_s=math.inf)
        for s, tl in self.lights:
            if s > s_now - 1.0 and s - s_now < horizon:
                out["tl_line_s"], out["tl_state"] = s, str(tl.get_state()).split(".")[-1]
                break
        for s in self.signs:
            if s > s_now - 3.0 and s - s_now < horizon:
                out["sign_s"] = s
                break
        return out

    def summary(self):
        return f"{len(self.lights)} light stop lines at s={[f'{s:.0f}(tl {tl.id})' for s, tl in self.lights]}, " \
               f"{len(self.signs)} stop signs at s={[round(s) for s in self.signs]}"
