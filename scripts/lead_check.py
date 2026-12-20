"""One-line lane-change tracking summary from a run's plan_trace.csv (overtake at s~180).
Usage: python scripts/lead_check.py [run_dir] [label]"""
import sys
from pathlib import Path
import numpy as np

run = Path(sys.argv[1]) if len(sys.argv) > 1 else sorted(Path("runs").glob("*_parked"))[-1]
label = sys.argv[2] if len(sys.argv) > 2 else run.name
P = np.genfromtxt(run / "plan_trace.csv", delimiter=",", names=True)
s, d, dp = P["s"], P["d"], P["d_plan"]
w = (s > 150) & (s < 215)
lead = d[w] - dp[w]
k = np.argmax(np.abs(lead))
out = d[(s > 150) & (s < 180)].min()
ret = d[(s > 190) & (s < 215)].max()
print(f"{label:<14} worst lead {lead[k]:+5.2f} m at s={s[w][k]:5.1f} | out peak {out:+5.2f} (target -3.5)"
      f" | return overshoot {ret:+5.2f} (target 0)")
