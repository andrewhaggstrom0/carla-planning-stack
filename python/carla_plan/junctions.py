"""Junction helpers (Step 7.5): where the route enters and leaves junctions, and when other
traffic is predicted to reach our path through one (input to the behavior layer's gap acceptance)."""
from __future__ import annotations

import math
from typing import Iterable, List, Optional, Sequence, Tuple

import numpy as np


def junction_spans(s: Sequence[float], junction: Sequence[bool], min_len: float = 2.0) -> List[Tuple[float, float]]:
    """(s_in, s_out) of each run of consecutive junction samples along the route (runs shorter
    than min_len are dropped as map noise)."""
    spans, start, prev = [], None, None
    for sv, j in zip(s, junction):
        if j and start is None:
            start = sv
        elif not j and start is not None:
            spans.append((start, prev))
            start = None
        prev = sv
    if start is not None:
        spans.append((start, prev))
    return [(a, b) for a, b in spans if b - a >= min_len - 1e-9]


def next_junction(spans: Sequence[Tuple[float, float]], s: float) -> Optional[Tuple[float, float]]:
    """First span we have not yet left (we may be inside it), or None."""
    for a, b in spans:
        if b > s:
            return a, b
    return None


def conflict_arrival(zone_xy, predictions: Iterable, margin: float = 1.5) -> Tuple[float, Optional[int]]:
    """Earliest predicted time any vehicle comes within (its half length + margin) of our path
    through the junction. zone_xy: N x 2 points along that path. Returns (t, id): 0 if a vehicle
    is in the zone now, inf if none reaches it within the prediction horizon."""
    Z = np.asarray(zone_xy, dtype=float).reshape(-1, 2)
    best, who = math.inf, None
    if len(Z) == 0:
        return best, who
    for pr in predictions:
        reach = getattr(pr, "length", 4.5) / 2.0 + margin
        t0 = pr.poses[0].t
        for q in pr.poses:
            if float(np.min(np.hypot(Z[:, 0] - q.x, Z[:, 1] - q.y))) < reach:
                t = q.t - t0
                if t < best:
                    best, who = t, getattr(pr, "id", None)
                break
    return best, who
