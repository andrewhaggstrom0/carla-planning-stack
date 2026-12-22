"""Traffic lights and stop signs along our route (Step 8.5), read from CARLA. Built once per route:
a light counts if one of its stop waypoints lies on the same road and lane as our route there (BasicAgent's
test); a stop sign counts if its trigger volume does. query(s) gives the next ones ahead (light state live)."""
from __future__ import annotations

import math


class TrafficControl:
    def __init__(self, world, cmap, path, max_d=3.5):
        self.path = path
        self.lights, self.signs, self.rejected = [], [], []
        L = path.length

        def same_lane(loc, s):
            p = path.position(s)
            w_route = cmap.get_waypoint(type(loc)(x=float(p[0]), y=float(p[1]), z=loc.z))
            w_obj = cmap.get_waypoint(loc)
            return (w_route is not None and w_obj is not None and w_route.road_id == w_obj.road_id
                    and w_route.lane_id == w_obj.lane_id)

        def sr_waypoints(tl):
            """ScenarioRunner's stop lines for a light (RunningRedLightTest.get_traffic_light_waypoints):
            points across the trigger volume snapped to lanes, each walked forward to the junction entry.
            Some lights have no usable get_stop_waypoints() for a lane their trigger volume covers."""
            tf = tl.get_transform()
            yaw = math.radians(tf.rotation.yaw)
            c, ext = tf.transform(tl.trigger_volume.location), tl.trigger_volume.extent
            ini, x = [], -0.9 * ext.x
            while x < 0.9 * ext.x:
                w = cmap.get_waypoint(type(c)(x=c.x + x * math.cos(yaw), y=c.y + x * math.sin(yaw), z=c.z))
                if w is not None and (not ini or (ini[-1].road_id, ini[-1].lane_id) != (w.road_id, w.lane_id)):
                    ini.append(w)
                x += 1.0
            out = []
            for w in ini:
                for _ in range(400):
                    if w.is_junction:
                        break
                    nx = w.next(0.5)
                    if not nx or nx[0].is_junction:
                        break
                    w = nx[0]
                out.append(w)
            return out

        for tl in world.get_actors().filter("traffic.traffic_light*"):
            best, near = None, None
            for wp in list(tl.get_stop_waypoints()) + sr_waypoints(tl):
                loc = wp.transform.location
                f = path.to_frenet(loc.x, loc.y, 0.0, L)
                if not 0.0 < f.s < L:
                    continue
                why = None
                if abs(f.d) >= max_d:
                    why = "off path"
                elif math.cos(math.radians(wp.transform.rotation.yaw) - path.heading(f.s)) <= 0.5:
                    why = "direction"                 # opposite or crossing traffic's line
                elif not (abs(f.d) < 0.5 * max_d      # on our lane by geometry (lane ids are ambiguous
                          or same_lane(loc, f.s)      # where junction connectors overlap)
                          or same_lane(loc, max(0.0, f.s - 1.0))):
                    why = "lane"
                if why is None:
                    best = f.s if best is None else min(best, f.s)
                elif abs(f.d) < 6.0 and (near is None or abs(f.d) < abs(near[1])):
                    near = (f.s, f.d, why)
            if best is not None:
                self.lights.append((best, tl))
            elif near is not None:
                self.rejected.append((tl.id,) + near)
        for sg in world.get_actors().filter("traffic.stop*"):
            c = sg.get_transform().transform(sg.trigger_volume.location)
            f = path.to_frenet(c.x, c.y, 0.0, L)
            if 0.0 < f.s < L and abs(f.d) < max_d and same_lane(c, f.s):
                self.signs.append(f.s)
        self.lights.sort(key=lambda x: x[0])
        self.signs.sort()

    def query(self, s_now, horizon=60.0):
        """Next light line ahead (route s, state 'Red'/'Yellow'/'Green'/...) and next stop sign (route s)."""
        out = dict(tl_line_s=math.inf, tl_state="", tl_ttr=math.inf, sign_s=math.inf)
        for s, tl in self.lights:
            if s > s_now - 1.0 and s - s_now < horizon:
                out["tl_line_s"], out["tl_state"] = s, str(tl.get_state()).split(".")[-1]
                out["tl_ttr"] = self.time_to_red(tl, out["tl_state"])
                break
        for s in self.signs:
            if s > s_now - 3.0 and s - s_now < horizon:
                out["sign_s"] = s
                break
        return out

    @staticmethod
    def time_to_red(tl, state):
        """Seconds until this light shows red, from CARLA's phase timing (inf if unknown)."""
        try:
            el = tl.get_elapsed_time()
            if state == "Green":
                return max(0.0, tl.get_green_time() - el) + tl.get_yellow_time()
            if state == "Yellow":
                return max(0.0, tl.get_yellow_time() - el)
            if state == "Red":
                return 0.0
        except Exception:
            pass
        return math.inf

    def summary(self):
        return f"{len(self.lights)} light stop lines at s={[f'{s:.0f}(tl {tl.id})' for s, tl in self.lights]}, " \
               f"{len(self.signs)} stop signs at s={[round(s) for s in self.signs]}" + \
               (f"; near-miss lights {[(i, round(s), round(d, 1), why) for i, s, d, why in self.rejected[:6]]}"
                if self.rejected else "")
