"""Setpoint generator: constant / square / sine profiles, smoothed by a 3rd-order prefilter
wr^3/(s+wr)^3 so the SMC gets a reference with continuous r, r', r'' and bounded r'''."""
from __future__ import annotations

import math

from .controllers import Reference


class ReferenceGenerator:
    def __init__(self, cfg: dict):
        self.wr = cfg["reference"]["bandwidth_rad_s"]
        # reference governor: the prefilter input never leads the measured angle by more than this
        # (0 = off). Stops r running away while the arm still sits on the stop / the motor spins up.
        self.max_lead = math.radians(cfg["reference"].get("max_lead_deg", 0.0))
        self.center = math.radians(cfg["reference"]["default_deg"])
        self.mode = "const"
        self.amp = math.radians(5.0)
        self.period = 8.0
        self.t = 0.0
        self.ref = Reference(self.center)

    def set(self, deg=None, mode=None, amp_deg=None, period_s=None, bandwidth=None):
        if deg is not None:
            self.center = math.radians(float(deg))
        if mode in ("const", "square", "sine"):
            self.mode = mode
            self.t = 0.0
        if amp_deg is not None:
            self.amp = math.radians(float(amp_deg))
        if period_s is not None:
            self.period = max(0.5, float(period_s))
        if bandwidth is not None:
            self.wr = max(0.1, float(bandwidth))

    def snap(self, theta: float) -> None:
        """Start the filter at the current angle so a start-up from the stop is smooth."""
        self.ref = Reference(theta)
        self.t = 0.0

    def target(self) -> float:
        if self.mode == "square":
            return self.center + (self.amp if (self.t % self.period) < self.period / 2 else -self.amp)
        if self.mode == "sine":
            return self.center + self.amp * math.sin(2 * math.pi * self.t / self.period)
        return self.center

    def update(self, dt: float, theta: float | None = None) -> Reference:
        self.t += dt
        rc = self.target()
        if self.max_lead > 0 and theta is not None:
            rc = min(theta + self.max_lead, max(theta - self.max_lead, rc))
        r, w = self.ref, self.wr
        n = 4
        h = dt / n
        for _ in range(n):
            rddd = w ** 3 * (rc - r.r) - 3 * w * w * r.rd - 3 * w * r.rdd
            r.rdd += h * rddd
            r.rd += h * r.rdd
            r.r += h * r.rd
            r.rddd = rddd
        return Reference(r.r, r.rd, r.rdd, r.rddd)
