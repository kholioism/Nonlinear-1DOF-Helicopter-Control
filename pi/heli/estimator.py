"""Raw sensor conversion and state estimation.

States the SMC needs:  x1 = theta, x2 = theta_dot, x3 = q (motor speed, NOT measured)
  * theta     : complementary filter, pot (low freq) + integrated gyro (high freq)
  * theta_dot : gyro rate (bias removed) - no differentiation of the noisy pot
  * q         : open-loop observer of the motor model  q' = (u - q)/tau_m,
                driven by the command the STM32 reports it actually applied
"""
from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass
class Measurement:
    theta_pot: float   # rad
    omega_gyro: float  # rad/s (bias removed)
    pot_raw: int
    gyro_raw: int


class SensorModel:
    def __init__(self, cfg: dict):
        self.cfg = cfg
        self.gyro_bias = 0.0
        self._bias_acc = []
        self.bias_ready = False

    def start_bias_calibration(self):
        self._bias_acc = []
        self.bias_ready = False

    def feed_bias(self, gyro_raw: int) -> bool:
        """Call while the rig is still. Returns True when the bias estimate is done."""
        n = self.cfg["sensors"]["imu"]["bias_samples"]
        if self.bias_ready:
            return True
        self._bias_acc.append(gyro_raw)
        if len(self._bias_acc) >= n:
            self.gyro_bias = sum(self._bias_acc) / len(self._bias_acc)
            self.bias_ready = True
        return self.bias_ready

    def convert(self, pkt) -> Measurement:
        pot = self.cfg["sensors"]["pot"]
        imu = self.cfg["sensors"]["imu"]
        deg = pot["sign"] * (pkt.pot_raw - pot["raw_zero"]) * pot["deg_per_count"]
        graw = pkt.gyro[imu["axis"]]
        w = imu["sign"] * math.radians((graw - self.gyro_bias) / imu["lsb_per_dps"])
        return Measurement(math.radians(deg), w, pkt.pot_raw, graw)


class Estimator:
    def __init__(self, cfg: dict):
        self.cfg = cfg
        self.theta = None
        self.omega = 0.0
        self.x3 = 0.0
        self._pot_prev = None
        self._dpot = 0.0

    def reset(self, theta: float | None = None):
        self.theta = theta
        self.omega = 0.0
        self._pot_prev = None

    def update(self, m: Measurement, dt: float, u_applied: float) -> None:
        e = self.cfg["estimator"]
        tau_m = self.cfg["model"]["tau_m"]
        if self.theta is None:
            self.theta = m.theta_pot
        if e["use_gyro"]:
            a = e["cf_tau_s"] / (e["cf_tau_s"] + dt)
            self.theta = a * (self.theta + m.omega_gyro * dt) + (1 - a) * m.theta_pot
            self.omega = m.omega_gyro
        else:
            if self._pot_prev is None:
                self._pot_prev = m.theta_pot
            raw = (m.theta_pot - self._pot_prev) / dt
            self._pot_prev = m.theta_pot
            alpha = 1 - math.exp(-2 * math.pi * e["diff_lpf_hz"] * dt)
            self._dpot += alpha * (raw - self._dpot)
            self.theta, self.omega = m.theta_pot, self._dpot
        # motor-speed observer, exact discretisation of first-order lag
        self.x3 += (1 - math.exp(-dt / tau_m)) * (u_applied - self.x3)
