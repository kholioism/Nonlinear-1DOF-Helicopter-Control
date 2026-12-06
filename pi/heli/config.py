"""Load default.yaml and deep-merge an optional user override file."""
from __future__ import annotations

import copy
import os

import yaml

PI_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_PATH = os.path.join(PI_DIR, "config", "default.yaml")


def _merge(base: dict, over: dict) -> dict:
    for k, v in (over or {}).items():
        if isinstance(v, dict) and isinstance(base.get(k), dict):
            _merge(base[k], v)
        else:
            base[k] = v
    return base


def load_config(path: str | None = None) -> dict:
    with open(DEFAULT_PATH) as f:
        cfg = yaml.safe_load(f)
    if path:
        with open(path) as f:
            _merge(cfg, yaml.safe_load(f) or {})
    cfg["_source"] = path or DEFAULT_PATH
    return cfg


def save_overrides(path: str, cfg: dict, keys: list[str]) -> None:
    """Write selected top-level sections (e.g. gains, calibration) to a YAML override file."""
    existing = {}
    if os.path.exists(path):
        with open(path) as f:
            existing = yaml.safe_load(f) or {}
    for k in keys:
        existing[k] = copy.deepcopy(cfg[k])
    with open(path, "w") as f:
        yaml.safe_dump(existing, f, sort_keys=False)
