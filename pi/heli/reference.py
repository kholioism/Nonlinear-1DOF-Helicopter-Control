"""Setpoint generator: constant / square / sine profiles, smoothed by a 3rd-order prefilter
wr^3/(s+wr)^3 so the SMC gets a reference with continuous r, r', r'' and bounded r'''.

Sine profile (exact_sine, default on): only the centre angle goes through the prefilter; the sine is
added afterwards with its exact derivatives. The SMC then gets the true r', r'', r''' of the sine as
feed-forward, so the arm follows the sine you asked for instead of a smaller, delayed copy of it.
"""
from __future__ import annotations

import math

from .controllers import Reference


class ReferenceGenerator:
    def __init__(self, cfg: dict):
        rc = cfg["reference"]
        self.wr = rc["bandwidth_rad_s"]
        # reference governor: the prefilter input never leads the measured angle by more than this
        # (0 = off). Stops r running away while the arm still sits on the stop / the motor spins up.
        self.max_lead = math.radians(rc.get("max_lead_deg", 0.0))
        self.exact_sine = bool(rc.get("exact_sine", True))
        # lift-off from rest: prefilter capped at this bandwidth until the arm first gets within 2 deg
        # of the setpoint (0 = off). Lets you use a fast prefilter for steps in the air without the
        # overshoot a fast reference causes when the motor is still spinning up on the stop.
        self.liftoff_wr = rc.get("liftoff_bandwidth_rad_s", 0.0)
        self.lifting = False
        # the governor only acts while the arm travels to a new setpoint (start-up or a setpoint change),
        # never during a hold: a push or a hand holding the arm must not drag the setpoint along
        self.governing = False
        self.center = math.radians(rc["default_deg"])
        self.mode = "const"
        self.amp = math.radians(5.0)
        self.period = 8.0
        self.t = 0.0
        self.ref = Reference(self.center)   # prefilter state

    def set(self, deg=None, mode=None, amp_deg=None, period_s=None, bandwidth=None):
        if mode is not None or amp_deg is not None or period_s is not None:
            # hand the current sine offset to the prefilter so r stays continuous when the sine changes
            sp = self._sine_part()
            self.ref = Reference(self.ref.r + sp[0], self.ref.rd + sp[1], self.ref.rdd + sp[2],
                                 self.ref.rddd + sp[3])
            self.t = 0.0
        if deg is not None:
            new = math.radians(float(deg))
            if abs(new - self.center) > 1e-9:
                self.governing = True
            self.center = new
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
        self.lifting = self.liftoff_wr > 0
        self.governing = True

    def target(self) -> float:
        if self.mode == "square":
            return self.center + (self.amp if (self.t % self.period) < self.period / 2 else -self.amp)
        if self.mode == "sine":
            return self.center + self.amp * math.sin(2 * math.pi * self.t / self.period)
        return self.center

    def _sine_part(self):
        """Exact sine offset and its first three derivatives (exact_sine), else zeros."""
        if self.mode != "sine" or not self.exact_sine:
            return 0.0, 0.0, 0.0, 0.0
        w = 2 * math.pi / self.period
        sn, cs = math.sin(w * self.t), math.cos(w * self.t)
        a = self.amp
        return a * sn, a * w * cs, -a * w * w * sn, -a * w ** 3 * cs

    def update(self, dt: float, theta: float | None = None) -> Reference:
        self.t += dt
        sp = self._sine_part()
        rc = self.center if (self.mode == "sine" and self.exact_sine) else self.target()
        if theta is not None and self.governing and abs(theta - sp[0] - rc) < math.radians(2.0):
            self.governing = False                       # arrived: hold without the governor
        if self.max_lead > 0 and theta is not None and (self.governing or self.mode == "square"):
            base = theta - sp[0]   # the governor acts on the filtered part only
            rc = min(base + self.max_lead, max(base - self.max_lead, rc))
        w = self.wr
        if self.lifting:
            if theta is not None and abs(theta - self.target()) < math.radians(2.0):
                self.lifting = False
            else:
                w = min(w, self.liftoff_wr)
        r = self.ref
        n = 4
        h = dt / n
        for _ in range(n):
            rddd = w ** 3 * (rc - r.r) - 3 * w * w * r.rd - 3 * w * r.rdd
            r.rdd += h * rddd
            r.rd += h * r.rdd
            r.r += h * r.rd
            r.rddd = rddd
        return Reference(r.r + sp[0], r.rd + sp[1], r.rdd + sp[2], r.rddd + sp[3])
