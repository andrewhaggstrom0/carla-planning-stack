"""Per-run output folder: config snapshot, per-tick CSV, summary JSON."""
from __future__ import annotations

import csv
import json
import time
from pathlib import Path

import yaml

from .config import to_dict


class RunLogger:
    FIELDS = ["frame", "t", "x", "y", "yaw", "speed", "s", "v_ref", "cte_front", "a_lat",
              "steer", "throttle", "brake", "lat_err", "heading_err", "route_idx"]

    def __init__(self, cfg):
        stamp = time.strftime("%Y%m%d-%H%M%S")
        self.run_id = f"{stamp}_{cfg.run.name}"
        self.dir = Path(cfg.run.out_dir) / self.run_id
        self.dir.mkdir(parents=True, exist_ok=False)
        with open(self.dir / "config.yaml", "w") as f:
            yaml.safe_dump(to_dict(cfg), f, sort_keys=False)
        self._f = open(self.dir / "log.csv", "w", newline="")
        self._w = csv.DictWriter(self._f, fieldnames=self.FIELDS)
        self._w.writeheader()

    def log(self, row: dict) -> None:
        self._w.writerow(row)

    def close(self, summary: dict) -> None:
        self._f.close()
        with open(self.dir / "summary.json", "w") as f:
            json.dump(summary, f, indent=2)
