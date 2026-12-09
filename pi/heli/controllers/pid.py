"""PID baseline with balancing feed-forward, for comparison against the SMC.

    u = u_ff(r) + kp e + ki int(e) - kd (omega - r')      e = r - theta
    u_ff(r) = sqrt(Mg sin r / (L Fmax))                     (balancing condition; r = 90 deg horizontal)
Derivative acts on the gyro rate (no derivative kick). Integrator has anti-windup (clamping).
"""
from __future__ import annotations

import math

from .base import Controller, ControllerInput, Reference


class PID(Controller):
    NAME = "pid"
    PARAMS = {
        "kp": (1.2, 0.0, 20.0, 0.05, "per rad"),
        "ki": (0.6, 0.0, 20.0, 0.05, "per rad s"),
        "kd": (0.35, 0.0, 10.0, 0.01, "per rad/s"),
        "ff": (True, 0, 1, 1, "add balancing feed-forward u_eq(r)"),
    }

    def reset(self):
        self.i = 0.0

    def __init__(self, model, gains=None):
        super().__init__(model, gains)
        self.i = 0.0

    def update(self, x: ControllerInput, ref: Reference, dt: float):
        m, g = self.m, self.g
        e = ref.r - x.theta
        ff = math.sqrt(max(0.0, m["Mg"] * math.sin(ref.r) / (m["L"] * m["Fmax"]))) if g["ff"] else 0.0
        p = g["kp"] * e
        d = -g["kd"] * (x.omega - ref.rd)
        u_unsat = ff + p + g["ki"] * self.i + d
        # conditional integration: don't integrate further into saturation
        if not ((u_unsat >= 1.0 and e > 0) or (u_unsat <= 0.0 and e < 0)):
            self.i += e * dt
        u = max(0.0, min(1.0, ff + p + g["ki"] * self.i + d))
        return u, {"e": e, "i": self.i, "ff": ff}
