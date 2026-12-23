"""Super-twisting sliding-mode controller (second-order SMC) - a continuous-u alternative to smc.py.

Same sliding variable and the same s' = F(x) + G(x) u decomposition as the first-order SMC
(see smc.py), only the discontinuous switching term is replaced by the super-twisting algorithm:

    u = (-F + w) / G
    w = -k1 |s|^(1/2) sgn(s) + v
    v' = -k2 sgn(s)

w is continuous (the discontinuity is integrated into v), so the motor command no longer jumps
between rails when s changes sign: s and s' are driven to zero in finite time without the
bang-bang of k sgn(s). Sufficient gains for a perturbation of s' whose derivative is bounded by C
(Levant 1993): k2 > C and k1^2 >= 4 C (k2 + C) / (k2 - C). The defaults k1 = 20, k2 = 60 meet it for
C <= 31 rad/s^4. Lyapunov proof: Moreno & Osorio 2012.

Practical additions:
  phi    : small linear zone around s = 0. sqrt|s| has infinite slope at 0, which would amplify
           sensor noise; inside |s| < phi both terms use s/phi instead of sgn(s).
  v_max  : clamp on the integral term v (rad/s^3), plus anti-windup while u is saturated, so a
           long push on the rod does not wind v up and cause a big overshoot on release.
  ki, x3_min, acc_meas, u_lpf_hz : as in smc.py.
"""
from __future__ import annotations

import math

from .base import ControllerInput, Reference
from .smc import SMC, _sat


class SuperTwistingSMC(SMC):
    NAME = "sta"
    PARAMS = {
        "lam": (4.0, 0.2, 20.0, 0.1, "surface pole: e decays like (1 + lam t) e^-lam t on s = 0"),
        "k1": (20.0, 0.0, 200.0, 0.5, "gain on sqrt|s| sgn(s); Levant: k1^2 >= 4C(k2+C)/(k2-C)"),
        "k2": (60.0, 0.0, 2000.0, 1.0, "integral gain, v' = -k2 sgn(s); must exceed C = bound of |d/dt model error|"),
        "phi": (2.0, 0.0, 50.0, 0.1, "linear zone around s = 0 (noise), 0 = exact super-twisting"),
        "v_max": (150.0, 0.0, 1000.0, 5.0, "clamp on the integral term v (rad/s^3)"),
        "ki": (10.0, 0.0, 200.0, 0.1, "integral of e in s (removes steady offset), keep < 2 lam^3"),
        "x3_min": (0.25, 0.05, 0.9, 0.01, "clamp of motor-speed estimate inside G(x)"),
        "acc_meas": (0.0, 0.0, 1.0, 0.05, "weight of measured theta'' from the STM32 (0 = model only)"),
        "u_lpf_hz": (0.0, 0.0, 50.0, 0.5, "low-pass on the motor command u (0 = off)"),
    }

    def __init__(self, model, gains=None):
        super().__init__(model, gains)
        self.v = 0.0

    def reset(self):
        super().reset()
        self.v = 0.0

    def update(self, x: ControllerInput, ref: Reference, dt: float):
        g = self.g
        k1, k2, phi, vmax = g["k1"], g["k2"], g["phi"], g["v_max"]
        s, F, G, e = self._terms(x, ref)
        if phi > 0 and abs(s) < phi:
            sg = s / phi
            root = math.sqrt(phi) * sg          # continuous with sqrt|s| sgn(s) at |s| = phi
        else:
            sg = 1.0 if s > 0 else -1.0 if s < 0 else 0.0
            root = math.sqrt(abs(s)) * sg
        w_p = -k1 * root
        u_raw = (-F + w_p + self.v) / G
        # integral term: skip while saturated in the direction v is moving (anti-windup)
        dv = -k2 * _sat(sg) * dt
        if not ((u_raw >= 1.0 and dv > 0) or (u_raw <= 0.0 and dv < 0)):
            self.v = max(-vmax, min(vmax, self.v + dv))
        u = self._finish(u_raw, e, dt)
        return u, {"s": s, "u_eq": -F / G, "u_sw": (w_p + self.v) / G, "e": e, "v": self.v}
