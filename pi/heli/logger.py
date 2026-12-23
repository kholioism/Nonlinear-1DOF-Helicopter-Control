"""One CSV per run plus a JSON sidecar with the full config and every live gain change."""
from __future__ import annotations

import csv
import json
import os
import time

COLUMNS = ["t", "seq", "state", "ctrl", "theta_pot", "theta_acc", "theta_abs", "theta", "omega", "x3", "r", "rd",
           "u", "esc_us", "s", "u_eq", "u_sw", "dt_ms", "rtt_ms", "flags", "alpha"]


class RunLogger:
    def __init__(self, log_dir: str):
        self.dir = log_dir
        os.makedirs(log_dir, exist_ok=True)
        self.f = None
        self.w = None
        self.meta = None
        self.path = None

    @property
    def active(self) -> bool:
        return self.f is not None

    def start(self, cfg: dict, ctrl: str, gains: dict, note: str = "") -> str:
        self.stop()
        stamp = time.strftime("%Y%m%d_%H%M%S")
        base = os.path.join(self.dir, f"{stamp}_{ctrl}")
        self.path = base + ".csv"
        self.f = open(self.path, "w", newline="")
        self.w = csv.writer(self.f)
        self.w.writerow(COLUMNS)
        self.meta = {"started": stamp, "controller": ctrl, "gains": gains, "note": note,
                     "config": {k: v for k, v in cfg.items() if not k.startswith("_")},
                     "events": []}
        self._meta_path = base + ".json"
        self._flush_meta()
        return self.path

    def event(self, t: float, what: str, data=None) -> None:
        if self.meta is not None:
            self.meta["events"].append({"t": round(t, 4), "event": what, "data": data})
            self._flush_meta()

    def row(self, d: dict) -> None:
        if self.w:
            self.w.writerow([_fmt(d.get(c, "")) for c in COLUMNS])

    def stop(self) -> None:
        if self.f:
            self.f.close()
            self._flush_meta()
        self.f = self.w = None
        self.meta = None

    def _flush_meta(self):
        with open(self._meta_path, "w") as f:
            json.dump(self.meta, f, indent=1)


def _fmt(v):
    return f"{v:.6g}" if isinstance(v, float) else v
