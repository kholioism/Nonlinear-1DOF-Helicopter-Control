"""Sliding-mode angle controller - implements the derivation in
"Advanced Project Closed Loop SMC" (relative degree 3, input-output linearised form).

Angle convention: theta = 0 with the arm hanging straight down, 90 deg = horizontal,
increasing as the propeller end rises. (The report's angle from horizontal is theta - 90 deg,
so its cos(theta_report) is sin(theta) here.)

    e  = theta - r
    s  = e'' + 2 lam e' + lam^2 e                       (s = (d/dt + lam)^2 e)
    a  = x2' = (L Fmax x3^2 - Mg sin x1 - b x2) / J     (model angular acceleration)
    s' = F(x) + G(x) u
    F  = -2 L Fmax x3^2/(tau J) - Mg cos(x1) x2/J - b a/J + 2 lam (a - r'') + lam^2 (x2 - r') - r'''
    G  =  2 L Fmax x3 / (tau J)
    u  = -F/G - (k/G) sat(s/phi),   0 <= u <= 1

With a constant setpoint (r' = r'' = r''' = 0) this is exactly the law in the report.
NOTE: page 10 of the report writes u = +F/G - ...; from s' = F + G u = -k sgn(s) the first
term must be -F/G (page 9 has it right). This code uses -F/G.

Practical additions (all tunable; with ki = 0 and phi = 0 you get exactly the report's law):
  ki     : optional integral term in the surface, s = e'' + 2 lam e' + lam^2 e + ki int(e).
           The law uses the MODEL acceleration a(x) for e'', so any thrust/inertia error shows up
           as a constant bias in s and a steady-state angle offset. The integral removes it.
           Stable surface needs ki < 2 lam^3 (Routh). Adds ki*e to F.
  phi    : boundary layer, sat(s/phi) instead of sgn(s) -> no chattering on the ESC
  x3_min : G -> 0 as x3 -> 0 (loss of controllability, see report p.5); G uses max(x3, x3_min).
           The motor-drag feed-forward keeps the true x3, so below x3_min only the feedback shrinks
           (by x3/x3_min): a gain schedule that stops the loop gain rising at low throttle / low angles.
  acc_meas: 0..1 weight of the MEASURED theta'' (STM32 sends it in external_angle mode) against the
           model a(x). 1 = use the measurement: a wrong Fmax/J/Mg no longer biases e'' and s, which
           otherwise can cancel k and stall the arm below the setpoint. 0 = report's model-only law.
"""
from __future__ import annotations

import math

from .base import Controller, ControllerInput, Reference


def _sat(v: float) -> float:
    return max(-1.0, min(1.0, v))


def _switch(s: float, phi: float, kind: str, alpha: float) -> float:
    """Switching function multiplying -k/G.
    sat   : sat(s/phi)                 boundary layer, linear inside |s| < phi
    tanh  : tanh(s/phi)                smooth everywhere, same slope 1/phi at s = 0
    power : |s/phi|^alpha sgn(s)       power-rate reaching law (Gao & Hung): strong far from
                                       s = 0, vanishing gain near it; not capped at 1
    phi = 0 gives sgn(s) for sat and tanh, and |s|^alpha sgn(s) for power."""
    sg = 1.0 if s > 0 else -1.0 if s < 0 else 0.0
    if kind == "power":
        return sg * (abs(s) / phi if phi > 0 else abs(s)) ** alpha
    if phi <= 0:
        return sg
    if kind == "tanh":
        return math.tanh(s / phi)
    return _sat(s / phi)


class SMC(Controller):
    NAME = "smc"
    PARAMS = {
        "lam": (5.0, 0.2, 20.0, 0.1, "surface pole: e decays like (1 + lam t) e^-lam t on s = 0"),
        "k": (100.0, 0.0, 500.0, 0.5, "switching gain, must exceed model-error bound of s'"),
        "switch": ("sat", ("sat", "tanh", "power"), None, None,
                   "switching function: sat(s/phi) | tanh(s/phi) | power rate |s/phi|^alpha sgn(s)"),
        "phi": (10.0, 0.0, 100.0, 0.1, "boundary layer width on s (0 = pure sign); about 10 for sat/power, 7 for tanh"),
        "alpha": (0.7, 0.05, 1.0, 0.05, "power-rate exponent, 0 < alpha < 1 (switch = power)"),
        "ki": (15.0, 0.0, 200.0, 0.1, "integral term in s (0 = report's surface), keep < 2 lam^3"),
        "x3_min": (0.25, 0.05, 0.9, 0.01, "clamp of motor-speed estimate inside G(x)"),
        "acc_meas": (0.0, 0.0, 1.0, 0.05, "weight of measured theta'' from the STM32 (0 = model only)"),
        "u_lpf_hz": (10.0, 0.0, 50.0, 0.5, "low-pass on the motor command u (0 = off); smooths sensor-noise jitter"),
        "e_max_deg": (0.0, 0.0, 45.0, 0.5,
                      "clamp on the angle error inside s (0 = off): after a big push the arm returns at about "
                      "lam*e_max/2 deg/s instead of at full thrust, so weak braking can still stop it"),
    }

    def __init__(self, model, gains=None):
        super().__init__(model, gains)
        self.z = 0.0  # integral of e
        self.u_f = None  # low-passed u (u_lpf_hz)

    def reset(self):
        self.z = 0.0
        self.u_f = None

    def _terms(self, x: ControllerInput, ref: Reference):
        """Sliding variable s and the s' = F + G u decomposition (shared with the super-twisting law)."""
        m, g = self.m, self.g
        L, Fm, J, Mg, b, tau = m["L"], m["Fmax"], m["J"], m["Mg"], m["b"], m["tau_m"]
        lam = g["lam"]
        th, w, x3 = x.theta, x.omega, x.x3

        a = (L * Fm * x3 * x3 - Mg * math.sin(th) - b * w) / J
        wm = g.get("acc_meas", 0.0)
        if wm > 0 and math.isfinite(x.alpha):   # measured theta'' removes the model bias from e''
            a = wm * x.alpha + (1 - wm) * a
        e, ed, edd = th - ref.r, w - ref.rd, a - ref.rdd
        # Approach-speed limit: with |e| clamped at e_max the surface s = e'' + 2 lam e' + lam^2 e_max
        # makes e' -> -lam e_max / 2, a fixed return speed after a big push. The integral sees the
        # clamped error too, so it does not wind up while the arm is far away.
        e_max = math.radians(g.get("e_max_deg", 0.0))
        clamped = e_max > 0 and abs(e) > e_max
        if clamped:
            e = math.copysign(e_max, e)
        ki = min(g["ki"], 1.9 * lam ** 3)
        s = edd + 2 * lam * ed + lam * lam * e + ki * self.z

        F = (-2 * L * Fm * x3 * x3 / (tau * J) - Mg * math.cos(th) * w / J - b * a / J
             + 2 * lam * (a - ref.rdd) + (0.0 if clamped else lam * lam * ed) - ref.rddd + ki * e)
        x3c = max(x3, g["x3_min"])
        G = 2 * L * Fm * x3c / (tau * J)
        # Below x3_min keep the motor-drag feed-forward exact: -F/G then contains x3 (the speed the
        # motor already has) instead of x3^2/x3_min, so x3_min only scales the FEEDBACK by x3/x3_min.
        # Raising x3_min to the hover throttle of the highest angle therefore gives low angles
        # (lower throttle) the same loop gain as high ones, without biasing u and s.
        F += 2 * L * Fm * x3 * (x3 - x3c) / (tau * J)
        return s, F, G, e

    def _finish(self, u_raw: float, e: float, dt: float) -> float:
        """Clamp to [0, 1], optional low-pass on u, integral anti-windup."""
        u = max(0.0, min(1.0, u_raw))
        fc = self.g.get("u_lpf_hz", 0.0)
        if fc > 0:
            if self.u_f is None:
                self.u_f = u
            self.u_f += (1 - math.exp(-2 * math.pi * fc * dt)) * (u - self.u_f)
            u = self.u_f
        # anti-windup: stop integrating while saturated (e < 0 means arm too low -> wants more u)
        if not ((u_raw >= 1.0 and e < 0) or (u_raw <= 0.0 and e > 0)):
            self.z += e * dt
        return u

    def update(self, x: ControllerInput, ref: Reference, dt: float):
        k, phi = self.g["k"], self.g["phi"]
        s, F, G, e = self._terms(x, ref)
        sw = _switch(s, phi, self.g.get("switch", "sat"), self.g.get("alpha", 0.7))
        u_eq = -F / G
        u_sw = -k * sw / G
        u = self._finish(u_eq + u_sw, e, dt)
        return u, {"s": s, "u_eq": u_eq, "u_sw": u_sw, "e": e}
