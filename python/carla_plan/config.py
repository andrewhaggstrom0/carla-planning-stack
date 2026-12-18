"""Load a YAML run config into attribute-style namespaces, with key=value overrides."""
from __future__ import annotations

import copy
from pathlib import Path
from types import SimpleNamespace
from typing import Iterable

import yaml


def _to_ns(obj):
    if isinstance(obj, dict):
        return SimpleNamespace(**{k: _to_ns(v) for k, v in obj.items()})
    return obj


def to_dict(ns) -> dict:
    """Namespace back to plain dict (for saving alongside run logs)."""
    if isinstance(ns, SimpleNamespace):
        return {k: to_dict(v) for k, v in vars(ns).items()}
    return ns


def _apply_override(d: dict, assignment: str) -> None:
    key, sep, raw = assignment.partition("=")
    if not sep:
        raise ValueError(f"override must look like a.b=value, got {assignment!r}")
    *parents, leaf = key.split(".")
    node = d
    for p in parents:
        if p not in node or not isinstance(node[p], dict):
            raise KeyError(f"unknown config section {p!r} in {key!r}")
        node = node[p]
    if leaf not in node:
        raise KeyError(f"unknown config key {key!r}")
    node[leaf] = yaml.safe_load(raw)  # "3" -> 3, "true" -> True, "Town05" -> "Town05"


def load_config(path: str | Path, overrides: Iterable[str] = ()) -> SimpleNamespace:
    with open(path) as f:
        raw = yaml.safe_load(f)
    raw = copy.deepcopy(raw)
    for ov in overrides:
        _apply_override(raw, ov)
    return _to_ns(raw)
