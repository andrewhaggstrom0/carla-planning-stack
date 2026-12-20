"""Lane layout along the route, read from the CARLA map (Step 7.1).

For every metre of route s we record the lane the route is in (width, centre offset d) and its
immediate left and right neighbours: do they exist, are they drivable, do they flow OUR way, may we
change into them (road markings), and where their centres are (d along our route, + = right).
From that, corridor() gives the lateral band the planner may use and lane_centres() the lateral
targets. Neighbours with opposite traffic are never part of the corridor.

OpenDRIVE convention used by CARLA: lanes with the same sign of lane_id flow the same direction."""
from __future__ import annotations

import csv
import math
from dataclasses import dataclass, fields
from pathlib import Path

import numpy as np

NAN = float("nan")


@dataclass
class LaneMap:
    s: np.ndarray             # route arc length, every `step` m
    width: np.ndarray         # own lane width
    d_center: np.ndarray      # own lane centre, d along the route (~0: the route follows it)
    left_d: np.ndarray        # left neighbour centre d (nan: no drivable neighbour)
    left_w: np.ndarray
    left_same: np.ndarray     # 1 = flows our way, 0 = oncoming, nan = none
    left_change: np.ndarray   # 1 = markings allow changing into it from our lane
    right_d: np.ndarray
    right_w: np.ndarray
    right_same: np.ndarray
    right_change: np.ndarray
    junction: np.ndarray      # 1 = inside a junction (neighbours not meaningful there)

    def index(self, s: float) -> int:
        return int(np.clip(np.searchsorted(self.s, s), 0, len(self.s) - 1))

    def corridor(self, s: float, ego_half_width: float = 0.0, allow_neighbours: bool = True):
        """(d_min, d_max) for the ego CENTRE at s: our lane, plus same-direction neighbours."""
        i = self.index(s)
        lo = self.d_center[i] - self.width[i] / 2.0
        hi = self.d_center[i] + self.width[i] / 2.0
        if allow_neighbours and not self.junction[i]:
            if self.left_same[i] == 1:
                lo = self.left_d[i] - self.left_w[i] / 2.0
            if self.right_same[i] == 1:
                hi = self.right_d[i] + self.right_w[i] / 2.0
        return lo + ego_half_width, hi - ego_half_width

    def lane_centres(self, s: float):
        """d of every lane we may drive in at s: ours first, then same-direction neighbours."""
        i = self.index(s)
        out = [float(self.d_center[i])]
        if not self.junction[i]:
            if self.left_same[i] == 1:
                out.append(float(self.left_d[i]))
            if self.right_same[i] == 1:
                out.append(float(self.right_d[i]))
        return out

    def save_csv(self, path):
        names = [f.name for f in fields(self)]
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(names)
            for row in zip(*(getattr(self, n) for n in names)):
                w.writerow([round(float(v), 3) if not math.isnan(v) else "nan" for v in row])

    @staticmethod
    def load_csv(path) -> "LaneMap":
        with open(path) as f:
            rows = list(csv.DictReader(f))
        return LaneMap(**{fl.name: np.array([float(r[fl.name]) for r in rows]) for fl in fields(LaneMap)})


def build_lane_map(carla_map, path, step: float = 1.0) -> LaneMap:
    import carla  # only needed here, so LaneMap itself works offline from a csv

    def d_of(loc, s):
        return path.to_frenet(loc.x, loc.y, s - 6.0, s + 6.0).d

    def neighbour(wp, nb, s):
        """(d, width, same_dir) of a drivable neighbour, or nans."""
        if nb is None or nb.lane_type != carla.LaneType.Driving:
            return NAN, NAN, NAN
        same = 1.0 if (nb.lane_id > 0) == (wp.lane_id > 0) else 0.0
        return d_of(nb.transform.location, s), nb.lane_width, same

    cols = {f.name: [] for f in fields(LaneMap)}
    for s in np.arange(0.0, path.length, step):
        p = path.position(s)
        wp = carla_map.get_waypoint(carla.Location(x=float(p[0]), y=float(p[1]), z=0.0),
                                    project_to_road=True, lane_type=carla.LaneType.Driving)
        junction = 1.0 if wp.is_junction else 0.0
        lc = wp.lane_change
        if junction:   # overlapping lanes: keep a nominal lane on the route, no neighbours
            vals = dict(width=wp.lane_width, d_center=0.0, left_d=NAN, left_w=NAN, left_same=NAN,
                        left_change=0.0, right_d=NAN, right_w=NAN, right_same=NAN, right_change=0.0)
        else:
            ld, lw, ls = neighbour(wp, wp.get_left_lane(), s)
            rd, rw, rs = neighbour(wp, wp.get_right_lane(), s)
            vals = dict(width=wp.lane_width, d_center=d_of(wp.transform.location, s),
                        left_d=ld, left_w=lw, left_same=ls,
                        left_change=1.0 if lc in (carla.LaneChange.Left, carla.LaneChange.Both) else 0.0,
                        right_d=rd, right_w=rw, right_same=rs,
                        right_change=1.0 if lc in (carla.LaneChange.Right, carla.LaneChange.Both) else 0.0)
        cols["s"].append(s)
        cols["junction"].append(junction)
        for k, v in vals.items():
            cols[k].append(v)
    return LaneMap(**{k: np.array(v, dtype=float) for k, v in cols.items()})
