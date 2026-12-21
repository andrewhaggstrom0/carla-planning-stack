"""Diagnose a_lon spikes in SR tick logs: tick timing, top raw |dv/dt| spikes, and |a| on 5-tick smoothed speed."""
import csv
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
rows = list(csv.DictReader(open(ROOT / "runs/sr_runs.csv")))
print(f"{'run':<20} {'dt min/max':>11} {'dup':>4} {'raw max':>8} {'p99':>6} {'smooth max':>10}  top spikes  t: v0->v1 [thr/brk]")
for r in rows:
    name = f"{r['scenario']}/{r['agent']}"
    f = ROOT / "runs" / (r.get("run_dir") or "_none") / "ticks.csv"
    if not f.exists():
        print(f"{name:<20} no ticks"); continue
    data = list(csv.DictReader(open(f)))
    t = np.array([float(x["t"]) for x in data]); v = np.array([float(x["speed"]) for x in data])
    dt = np.diff(t); ok = dt > 1e-6
    a = np.diff(v)[ok] / dt[ok]; j0 = np.arange(len(v) - 1)[ok]
    vs = np.convolve(v, np.ones(5) / 5, mode="valid"); a_s = np.diff(vs) / 0.05
    spikes = []
    for k in np.argsort(-np.abs(a))[:3]:
        j = j0[k]
        extra = f" [{float(data[j+1]['throttle']):.2f}/{float(data[j+1]['brake']):.2f}]" if "brake" in data[j + 1] else ""
        spikes.append(f"{t[j+1]:.2f}: {v[j]:.2f}->{v[j+1]:.2f}{extra}")
    print(f"{name:<20} {dt.min():.3f}/{dt.max():.3f} {int((~ok).sum()):>4} {np.abs(a).max():8.2f} "
          f"{np.percentile(np.abs(a), 99):6.2f} {np.abs(a_s).max():10.2f}  " + "; ".join(spikes))
