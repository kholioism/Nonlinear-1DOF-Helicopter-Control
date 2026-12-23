"""Controller plug-in interface.

A controller is a class with:
  NAME    - registry key
  PARAMS  - {name: (default, min, max, step, help)}  -> GUI builds tuning fields from this
            a choice: (default_str, (option, ...), None, None, help)  -> GUI drop-down
  update(x, ref, dt) -> (u, diag)   ref: Reference (r and its first three derivatives)   u in [0, 1] normalised motor-speed command
                                   diag: dict of extra signals to log / plot (e.g. 's')
  reset()  - called every time the controller is (re)started

x is a ControllerInput with theta, omega, x3 (estimates).
Add a new controller: drop a file in this folder, subclass Controller, add it to REGISTRY.
"""
from __future__ import annotations

from dataclasses import dataclass


@dataclass
class ControllerInput:
    theta: float      # rad
    omega: float      # rad/s
    x3: float         # estimated normalised motor speed
    u_prev: float     # last command sent
    alpha: float = float("nan")  # measured theta_ddot (rad/s^2) if available, else nan


@dataclass
class Reference:
    r: float = 0.0     # rad
    rd: float = 0.0    # rad/s
    rdd: float = 0.0   # rad/s^2
    rddd: float = 0.0  # rad/s^3


class Controller:
    NAME = "base"
    PARAMS: dict = {}

    def __init__(self, model: dict, gains: dict | None = None):
        self.m = dict(model)
        self.g = {k: v[0] for k, v in self.PARAMS.items()}
        if gains:
            self.set_params(gains)

    def set_params(self, gains: dict) -> dict:
        """Apply (validated, clipped) gains; returns the gains actually applied."""
        for k, v in gains.items():
            if k not in self.PARAMS:
                continue
            d, lo, hi, _step, _h = self.PARAMS[k]
            if isinstance(d, bool):
                self.g[k] = bool(v)
            elif isinstance(d, str):
                if str(v) in lo:
                    self.g[k] = str(v)
            else:
                self.g[k] = min(hi, max(lo, float(v)))
        return dict(self.g)

    def set_model(self, model: dict) -> None:
        self.m = dict(model)

    def reset(self) -> None:
        pass

    def update(self, x: ControllerInput, ref: Reference, dt: float):
        raise NotImplementedError

    @classmethod
    def schema(cls) -> dict:
        out = {}
        for k, v in cls.PARAMS.items():
            if isinstance(v[0], str):
                out[k] = {"default": v[0], "options": list(v[1]), "help": v[4]}
            else:
                out[k] = {"default": v[0], "min": v[1], "max": v[2], "step": v[3], "help": v[4]}
        return out
