"""Trigger points for SR route scenarios: x, y, yaw and the lane situation at given s along our route.
Usage: python scripts/route_point.py 120 150 200 ..."""
import math
import sys
from pathlib import Path

import numpy as np

ref = sorted(Path("runs").glob("*_route_planner*/reference.csv"))[-1]
R = np.genfromtxt(ref, delimiter=",", names=True)
lm = np.genfromtxt("runs/lane_map.csv", delimiter=",", names=True)
names = lm.dtype.names
for sv in map(float, sys.argv[1:]):
    i = int(np.argmin(abs(R["s"] - sv)))
    j = int(np.argmin(abs(lm["s"] - sv)))
    lane = {k: (round(float(lm[k][j]), 2) if isinstance(lm[k][j], (float, np.floating)) else lm[k][j])
            for k in names if k in ("left_same", "left_change", "right_same", "right_change", "junction", "left_d", "right_d")}
    print(f's={sv:6.1f}  <trigger_point x="{R["x"][i]:.1f}" y="{R["y"][i]:.1f}" z="0.0" yaw="{math.degrees(R["heading"][i]):.1f}"/>  lanes {lane}')
