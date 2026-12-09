"""Raw sensor conversion and state estimation.

States the SMC needs:  x1 = theta, x2 = theta_dot, x3 = q (motor speed, NOT measured)
Angle convention: theta = 0 with the arm hanging straight down, 90 deg = horizontal,
increasing as the propeller end rises.
  * theta     : complementary filter. The absolute (low-frequency) reference is either
                the MPU6050 accelerometer (sensors.angle_source: accel, the default) or
                the pivot potentiometer (angle_source: pot). The integrated gyro carries
                the high-frequency part.
  * theta_dot : gyro rate (bias removed) - no differentiation of a noisy angle signal
  * q         : open-loop observer of the motor model  q' = (u - q)/tau_m,
                driven by the command the STM32 reports it actually applied

Accelerometer angle. An accelerometer at distance r from the pivot on the arm measures
specific force; with e = theta - 90 deg the elevation above horizontal:
    f_r = g sin(e) = -g cos(theta) - r omega^2   (axis along the arm, pointing to the motor)
    f_n = g cos(e) =  g sin(theta) + r omega_dot (axis normal to the arm, up when horizontal)
so  theta_acc = 90 deg + atan2(f_r + r omega^2, f_n - r omega_dot) - zero_offset.
The centripetal term uses the gyro; the tangential term uses a low-passed gyro derivative.
Observability (gyro + f_r): det O = -2 g kF x3 sin(theta) != 0 for q > 0, 0 < theta < 180 deg.

Your own IMU calibration/filtering (sensors.imu_processing):
  pi              default: the Pi does gyro bias, "Zero angle" offset, centripetal/tangential
                  correction and the complementary filter (everything above)
  external_axes   your firmware code already calibrated + filtered the axes; they still arrive
                  in raw units (8192 LSB/g, 65.5 LSB/(deg/s)). Pi only converts units:
                  theta = atan2(f_r, f_n), theta_dot = gyro. No bias, zero, correction or filter.
  external_angle  your firmware code computes theta and theta_dot itself and sends them in the
                  STATE packet: accel[0] = theta in 0.01 deg (9000 = horizontal), gyro[0] = theta_dot in 0.01 deg/s
                  (firmware/src/main.c, the default). Pi uses them as they are.
  python          your filter runs on the Pi: heli/user_imu.py process() gets the raw axes and
                  returns (theta_rad, theta_dot_rad_s). Pi uses them as they are.
In every mode the q observer still runs, and the IMU_OK flag still drives the dropout cut.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

G = 9.80665


@dataclass
class Measurement:
    theta_abs: float   # rad, absolute angle from the configured source (accel or pot)
    omega_gyro: float  # rad/s (bias removed)
    theta_pot: float   # rad (nan when no pot is fitted)
    theta_acc: float   # rad (nan when the IMU is not ok)
    pot_raw: int
    gyro_raw: int
    direct: bool = False  # theta_abs / omega_gyro are final (external filter): no complementary filter
    alpha: float = float("nan")  # rad/s^2, measured angular acceleration (external_angle: from the STM32)


class SensorModel:
    def __init__(self, cfg: dict):
        self.cfg = cfg
        self.gyro_bias = 0.0
        self._bias_acc = []
        self.bias_ready = False
        self._omega_prev = None
        self._alpha = 0.0  # low-passed angular acceleration for the tangential correction
        self._user = None
        if self.mode != "pi":           # the external filter owns calibration: nothing to do here
            self.bias_ready = True
        if self.mode == "python":
            from . import user_imu
            self._user = user_imu.UserImu(cfg)

    @property
    def mode(self) -> str:
        return self.cfg["sensors"].get("imu_processing", "pi")

    @property
    def source(self) -> str:
        return self.cfg["sensors"].get("angle_source", "accel")

    def start_bias_calibration(self):
        if self.mode != "pi":
            return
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

    def accel_angle_raw(self, pkt, omega: float, alpha: float) -> float:
        """Accelerometer elevation above horizontal, before the zero offset, in rad."""
        a = self.cfg["sensors"]["accel"]
        fr = a["radial_sign"] * pkt.accel[a["radial_axis"]] / a["lsb_per_g"] * G
        fn = a["normal_sign"] * pkt.accel[a["normal_axis"]] / a["lsb_per_g"] * G
        r = a["r_m"]
        fr += r * omega * omega
        if a.get("tangential_correction", True):
            fn -= r * alpha
        return math.atan2(fr, fn)

    def _convert_external(self, pkt, dt: float) -> Measurement:
        s = self.cfg["sensors"]
        imu_ok = bool(pkt.flags & 0x04)
        nan = float("nan")
        alpha = nan
        if not imu_ok:
            th, w = nan, 0.0
        elif self.mode == "external_angle":
            ex = s.get("external_angle", {})
            th = math.radians(pkt.accel[0] * ex.get("theta_scale_deg", 0.01))
            w = math.radians(pkt.gyro[0] * ex.get("omega_scale_dps", 0.01))
            alpha = math.radians(pkt.accel[2] * ex.get("alpha_scale_dps2", 0.1))   # main.c: theta_ddot
        elif self.mode == "python":
            th, w = self._user.process(tuple(pkt.accel), tuple(pkt.gyro), dt)
        else:  # external_axes: unit conversion only
            a, imu = s["accel"], s["imu"]
            th = math.pi / 2 + math.atan2(a["radial_sign"] * pkt.accel[a["radial_axis"]],
                                          a["normal_sign"] * pkt.accel[a["normal_axis"]])
            w = imu["sign"] * math.radians(pkt.gyro[imu["axis"]] / imu["lsb_per_dps"])
        pot = s["pot"]
        th_pot = math.radians(90.0 + pot["sign"] * (pkt.pot_raw - pot["raw_zero"]) * pot["deg_per_count"]) \
            if pot.get("fitted", False) else nan
        return Measurement(th, w, th_pot, th, pkt.pot_raw, pkt.gyro[0], direct=True, alpha=alpha)

    def convert(self, pkt, dt: float = 0.005) -> Measurement:
        if self.mode != "pi":
            return self._convert_external(pkt, dt)
        s = self.cfg["sensors"]
        pot, imu, acc = s["pot"], s["imu"], s["accel"]
        graw = pkt.gyro[imu["axis"]]
        w = imu["sign"] * math.radians((graw - self.gyro_bias) / imu["lsb_per_dps"])
        if self._omega_prev is not None and dt > 0:
            k = 1 - math.exp(-2 * math.pi * acc.get("alpha_lpf_hz", 10) * dt)
            self._alpha += k * ((w - self._omega_prev) / dt - self._alpha)
        self._omega_prev = w

        th_pot = math.radians(90.0 + pot["sign"] * (pkt.pot_raw - pot["raw_zero"]) * pot["deg_per_count"]) \
            if pot.get("fitted", True) else float("nan")
        imu_ok = bool(pkt.flags & 0x04)
        th_acc = math.pi / 2 + self.accel_angle_raw(pkt, w, self._alpha) - math.radians(acc["zero_deg"]) \
            if imu_ok else float("nan")
        th_abs = th_acc if self.source == "accel" else th_pot
        return Measurement(th_abs, w, th_pot, th_acc, pkt.pot_raw, graw)


class Estimator:
    def __init__(self, cfg: dict):
        self.cfg = cfg
        self.theta = None
        self.omega = 0.0
        self.x3 = 0.0
        self.alpha = float("nan")   # measured theta_ddot (rad/s^2), nan if the sensor mode has none
        self._abs_prev = None
        self._dabs = 0.0

    def reset(self, theta: float | None = None):
        self.theta = theta
        self.omega = 0.0
        self._abs_prev = None

    def update(self, m: Measurement, dt: float, u_applied: float) -> None:
        e = self.cfg["estimator"]
        tau_m = self.cfg["model"]["tau_m"]
        th_abs = m.theta_abs
        self.alpha = m.alpha
        if m.direct and not math.isnan(th_abs):   # external filter: use its output as it is
            self.theta, self.omega = th_abs, m.omega_gyro
        elif math.isnan(th_abs):          # absolute sensor missing this tick: coast on the gyro
            if self.theta is not None:
                self.theta += m.omega_gyro * dt
                self.omega = m.omega_gyro
        else:
            if self.theta is None:
                self.theta = th_abs
            if e["use_gyro"]:
                a = e["cf_tau_s"] / (e["cf_tau_s"] + dt)
                self.theta = a * (self.theta + m.omega_gyro * dt) + (1 - a) * th_abs
                self.omega = m.omega_gyro
            else:
                if self._abs_prev is None:
                    self._abs_prev = th_abs
                raw = (th_abs - self._abs_prev) / dt
                self._abs_prev = th_abs
                alpha = 1 - math.exp(-2 * math.pi * e["diff_lpf_hz"] * dt)
                self._dabs += alpha * (raw - self._dabs)
                self.theta, self.omega = th_abs, self._dabs
        # motor-speed observer, exact discretisation of first-order lag
        self.x3 += (1 - math.exp(-dt / tau_m)) * (u_applied - self.x3)
