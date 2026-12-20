"""Zoom in on the start and end of a route run (the low-speed parts) in 2 m bins of car-centre s.
Per bin: speed, the speed the controller was asked for (v_ref), the route speed profile, route
curvature, car-centre d, REAR-axle d (the point the MPC tracks) and heading error.
  centre d large but rear d ~0 -> the rear axle is on the path and the body is angled (geometry)
  rear d large too            -> the plan / local path itself is off the route"""
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np


def load(run):
    rows = list(csv.DictReader(open(run / "log.csv")))
    L = {k: np.array([float(r[k]) for r in rows]) for k in ("s", "x", "y", "yaw", "speed", "v_ref", "lat_err")}
    ref = list(csv.DictReader(open(run / "reference.csv")))
    R = {k: np.array([float(r[k]) for r in ref]) for k in ("s", "x", "y", "heading", "curvature", "v_ref")}
    veh = json.load(open(run / "summary.json")).get("vehicle", {})
    return L, R, veh.get("rear_offset", -1.389)


def project(R, x, y, i0):
    """Signed lateral offset (+ = right, toward +y side of heading) and index of nearest ref point."""
    lo, hi = max(0, i0 - 20), min(len(R["x"]), i0 + 40)
    k = lo + int(np.argmin((R["x"][lo:hi] - x) ** 2 + (R["y"][lo:hi] - y) ** 2))
    h = R["heading"][k]
    dx, dy = x - R["x"][k], y - R["y"][k]
    return -math.sin(h) * dx + math.cos(h) * dy, k


def table(run):
    L, R, rear_off = load(run)
    k = 0
    rear_d, herr = [], []
    for x, y, yaw in zip(L["x"], L["y"], L["yaw"]):
        rx, ry = x + rear_off * math.cos(yaw), y + rear_off * math.sin(yaw)
        d, k = project(R, rx, ry, k)
        rear_d.append(d)
        herr.append(math.degrees((yaw - R["heading"][k] + math.pi) % (2 * math.pi) - math.pi))
    rear_d, herr = np.array(rear_d), np.array(herr)
    smax = L["s"].max()
    print(f"\n{run.name}  (rear offset {rear_off:.3f} m)")
    print(f"{'s bin':>9} |   v  v_ref prof |  kappa | centre d  rear d | herr deg")
    for a in list(np.arange(0, 20, 2.0)) + list(np.arange(math.floor(smax) - 30, smax, 2.0)):
        m = (L["s"] >= a) & (L["s"] < a + 2)
        if not m.any():
            continue
        sm = L["s"][m].mean()
        prof = np.interp(sm, R["s"], R["v_ref"])
        kap = np.interp(sm, R["s"], R["curvature"])
        print(f"{a:4.0f}-{a + 2:<4.0f} | {L['speed'][m].mean():4.1f} {L['v_ref'][m].mean():5.1f} {prof:4.1f} |"
              f" {kap:+.3f} | {L['lat_err'][m].mean():+8.3f} {rear_d[m].mean():+7.3f} | {herr[m].mean():+6.2f}")


runs = [Path(a) for a in sys.argv[1:]]
for r in runs:
    table(r)
