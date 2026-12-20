"""Print a run's log around a stretch of route: where is the car, where is it heading, how far off
its own plan (MPC ey), how fast, how hard is it steering. Default: latest *_parked run, s 150-215."""
import csv
import sys
from pathlib import Path

import numpy as np

run = Path(sys.argv[1]) if len(sys.argv) > 1 else sorted(Path("runs").glob("*_parked"))[-1]
s_lo, s_hi = (float(sys.argv[2]), float(sys.argv[3])) if len(sys.argv) > 3 else (150.0, 215.0)
rows = list(csv.DictReader(open(run / "log.csv")))
col = lambda k: np.array([float(r[k]) for r in rows])
t, s, d, ey, v, st, herr = col("t"), col("s"), col("lat_err"), col("cte_front"), col("speed"), col("steer"), col("heading_err")
print(run.name)
print(f"{'t':>6} {'s':>6} | {'d':>6} {'d_dot':>6} | {'ey':>6} | {'v':>4} | {'steer':>6} | {'herr':>6}")
last = -1e9
for i in range(len(s)):
    if s_lo <= s[i] <= s_hi and s[i] - last >= 1.0:
        dd = (d[min(i + 1, len(d) - 1)] - d[max(i - 1, 0)]) / max(t[min(i + 1, len(t) - 1)] - t[max(i - 1, 0)], 1e-6)
        print(f"{t[i]:6.2f} {s[i]:6.1f} | {d[i]:+6.2f} {dd:+6.2f} | {ey[i]:+6.2f} | {v[i]:4.1f} | {st[i]:+6.3f} | {np.degrees(herr[i]):+6.1f}")
        last = s[i]
