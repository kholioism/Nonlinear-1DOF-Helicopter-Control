"""Plant back-ends with one interface, so the control stack can't tell them apart.

    read_state(timeout) -> StatePacket | None    (blocks until the next tick)
    send_command(CommandPacket)
    close()

SerialPlant talks to the STM32.  SimPlant emulates the STM32 firmware (arming, watchdog,
raw sensor units, noise, quantisation) on top of the nonlinear model, so the whole pipeline
- calibration, estimator, controller, supervisor, GUI - runs unchanged without hardware.
"""
from __future__ import annotations

import collections
import math
import random
import time

from . import protocol as P


class SerialPlant:
    def __init__(self, port: str, baud: int):
        import serial  # pyserial; imported here so --sim works without it
        self.ser = serial.Serial(port, baud, timeout=0.002)
        self.ser.reset_input_buffer()
        self.reader = P.FrameReader()
        self.pending: collections.deque = collections.deque()
        self.dropped = 0  # state packets skipped because we fell behind
        self.rx_bytes = 0  # every byte received, valid or not (link diagnostics)

    @property
    def crc_errors(self) -> int:
        return self.reader.errors

    def read_state(self, timeout: float):
        deadline = time.monotonic() + timeout
        while True:
            n = self.ser.in_waiting
            chunk = self.ser.read(n if n else 1)
            self.rx_bytes += len(chunk)
            for pkt in self.reader.feed(chunk):
                if isinstance(pkt, P.StatePacket):
                    self.pending.append(pkt)
            if self.pending and self.ser.in_waiting == 0:
                # use the newest sample; older ones are stale for control
                while len(self.pending) > 1:
                    self.pending.popleft()
                    self.dropped += 1
                return self.pending.popleft()
            if time.monotonic() > deadline:
                return None

    def send_command(self, cmd: P.CommandPacket) -> None:
        self.ser.write(P.encode_frame(cmd.pack()))

    def close(self) -> None:
        try:
            self.ser.close()
        except Exception:
            pass


class SimPlant:
    """Nonlinear 1-DOF helicopter + emulated STM32 firmware."""

    PWM_MAX_US = 1250  # firmware hard ceiling (PWM_MAX_US in firmware/src/main.c)

    def __init__(self, cfg: dict, realtime: bool | None = None, seed: int = 1):
        s = cfg["sim"]
        m = cfg["model"]
        mm = s.get("mismatch", {})
        self.p = {k: m[k] * mm.get(k, 1.0) for k in ("L", "J", "Mg", "b", "Fmax", "tau_m")}
        self.dt = 1.0 / s["rate_hz"]
        self.realtime = s["realtime"] if realtime is None else realtime
        self.rng = random.Random(seed)
        self.cfg = cfg
        self.esc = cfg["esc"]
        self.pot = cfg["sensors"]["pot"]
        self.imu = cfg["sensors"]["imu"]
        self.stop_min = math.radians(s["stop_min_deg"])
        self.stop_max = math.radians(s["stop_max_deg"])
        # physical state
        self.th = math.radians(s["theta0_deg"])
        self.w = 0.0
        self.q = 0.0
        # emulated firmware state
        self.t_us = 0
        self.seq = 0
        self.esc_us = self.esc["us_off"]
        self.armed = False
        self.arming_ticks = 0
        self.arm_ticks_needed = int(s["arm_time_s"] / self.dt)
        self.fault_wd = False
        self.ticks_since_cmd = 0
        self.watchdog_ticks = max(1, round(0.1 / self.dt))  # WATCHDOG_MS = 100 in firmware
        self.last_cmd_seq = 0
        self.gyro_bias = s["gyro_bias_lsb"]
        if cfg["sensors"].get("imu_processing", "pi") == "external_axes":
            self.gyro_bias = 0  # your calibration already removed bias and mounting tilt
        self._next_wall = time.monotonic()
        self.crc_errors = 0
        self.dropped = 0
        self._alpha_f = 0.0     # emulated STM32 theta_ddot filter state (deg/s^2)
        self.keypad_deg = 0.0   # emulated keypad setpoint request (1 -> 90, 2 -> 70)
        self.key_stop = False   # emulated '*' press
        self.disturbance = 0.0  # N m, can be poked from the GUI for robustness tests

    # --- what the ESC does to a pulse width -> commanded normalised speed
    def _us_to_u(self, us: int) -> float:
        e = self.esc
        if us <= e["us_min"]:
            return 0.0
        return min(1.0, (us - e["us_min"]) / (e["us_max"] - e["us_min"]))

    def _deriv(self, th, w, q, u):
        p = self.p
        dth = w
        dw = (p["L"] * p["Fmax"] * q * q - p["Mg"] * math.sin(th) - p["b"] * w + self.disturbance) / p["J"]
        dq = (u - q) / p["tau_m"]
        return dth, dw, dq

    def _physics(self, u: float) -> None:
        n = 4
        h = self.dt / n
        for _ in range(n):  # RK4
            th, w, q = self.th, self.w, self.q
            k1 = self._deriv(th, w, q, u)
            k2 = self._deriv(th + h / 2 * k1[0], w + h / 2 * k1[1], q + h / 2 * k1[2], u)
            k3 = self._deriv(th + h / 2 * k2[0], w + h / 2 * k2[1], q + h / 2 * k2[2], u)
            k4 = self._deriv(th + h * k3[0], w + h * k3[1], q + h * k3[2], u)
            self.th += h / 6 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0])
            self.w += h / 6 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1])
            self.q += h / 6 * (k1[2] + 2 * k2[2] + 2 * k3[2] + k4[2])
            # mechanical stops (inelastic)
            if self.th <= self.stop_min and self.w < 0:
                self.th, self.w = self.stop_min, 0.0
            if self.th >= self.stop_max and self.w > 0:
                self.th, self.w = self.stop_max, 0.0

    def read_state(self, timeout: float):
        if self.realtime:
            self._next_wall += self.dt
            delay = self._next_wall - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                self._next_wall = time.monotonic()
        # firmware: watchdog
        self.ticks_since_cmd += 1
        if self.armed and self.ticks_since_cmd > self.watchdog_ticks:
            self.fault_wd, self.armed, self.esc_us = True, False, self.esc["us_off"]
        # actuator + physics over one tick
        self._physics(self._us_to_u(self.esc_us) if self.armed else 0.0)
        self.t_us = (self.t_us + int(self.dt * 1e6)) & 0xFFFFFFFF
        self.seq = (self.seq + 1) & 0xFFFF
        # sensors in raw units (inverse of the calibration in sensors.py)
        deg = math.degrees(self.th) - 90.0   # pot raw_zero is the horizontal (90 deg) reading
        pot = self.pot["raw_zero"] + self.pot["sign"] * deg / self.pot["deg_per_count"]
        pot = int(round(pot + self.rng.gauss(0, self.cfg["sim"]["pot_noise_counts"])))
        pot = max(0, min(65520, pot))
        gyro = [0, 0, 0]
        g = self.imu["sign"] * math.degrees(self.w) * self.imu["lsb_per_dps"] + self.gyro_bias
        gyro[self.imu["axis"]] = int(round(g + self.rng.gauss(0, self.cfg["sim"]["gyro_noise_lsb"])))
        for i in range(3):
            if i != self.imu["axis"]:
                gyro[i] = int(self.rng.gauss(0, self.cfg["sim"]["gyro_noise_lsb"]))
        gyro = [max(-32768, min(32767, v)) for v in gyro]
        accel = self._accel()
        flags_extra = 0
        mode = self.cfg["sensors"].get("imu_processing", "pi")
        if mode == "external_angle":   # emulate firmware/src/main.c: fused theta / theta_dot from the STM32
            ex = self.cfg["sensors"].get("external_angle", {})
            th = math.degrees(self.th) + self.rng.gauss(0, 0.1)
            w = math.degrees(self.w) + self.rng.gauss(0, 0.2)
            gyro_only = self.armed and self.esc_us > self.esc["us_off"]
            th_acc = math.degrees(self.th) + self.rng.gauss(0, 0.3 + 3.0 * self.q ** 2)
            # theta_ddot as main.c makes it: low-passed derivative of the low-passed gyro rate
            u_now = self._us_to_u(self.esc_us) if self.armed else 0.0
            wdot = self._deriv(self.th, self.w, self.q, u_now)[1]
            if (self.th <= self.stop_min and wdot < 0) or (self.th >= self.stop_max and wdot > 0):
                wdot = 0.0
            k = self.dt / (0.08 + self.dt)
            self._alpha_f += k * (math.degrees(wdot) + self.rng.gauss(0, 15.0) - self._alpha_f)
            accel = (int(round(th / ex.get("theta_scale_deg", 0.01))), int(round(th_acc * 100)),
                     max(-32768, min(32767, int(round(self._alpha_f * 10)))))
            gyro = [max(-32768, min(32767, int(round(w / ex.get("omega_scale_dps", 0.01))))),
                    0 if gyro_only else 1000, 0]
            pot = int(self.keypad_deg * 100)
            if gyro_only:
                flags_extra |= P.SF_GYRO_ONLY
        flags = P.SF_IMU_OK | flags_extra
        if self.key_stop:
            flags |= P.SF_KEY_STOP
        if self.armed:
            flags |= P.SF_ARMED
        if self.arming_ticks:
            flags |= P.SF_ARMING
        if self.fault_wd:
            flags |= P.SF_WATCHDOG
        self.last_accel = accel
        return P.StatePacket(self.seq, self.t_us, pot, tuple(gyro), accel, self.esc_us, flags,
                             self.last_cmd_seq)

    def _accel(self):
        """MPU6050 accelerometer on the arm at r_m: specific force in the arm frame, raw LSB."""
        a = self.cfg["sensors"]["accel"]
        s = self.cfg["sim"]
        u = self._us_to_u(self.esc_us) if self.armed else 0.0
        wdot = self._deriv(self.th, self.w, self.q, u)[1]
        if (self.th <= self.stop_min and wdot < 0) or (self.th >= self.stop_max and wdot > 0):
            wdot = 0.0  # resting on a mechanical stop: the stop takes the torque
        g, r = 9.80665, a["r_m"]
        ext = self.cfg["sensors"].get("imu_processing", "pi") == "external_axes"
        tilt = 0.0 if ext else math.radians(s.get("accel_tilt_deg", 0.0))
        el = self.th - math.pi / 2 + tilt     # arm elevation from horizontal
        fr = g * math.sin(el) - r * self.w ** 2
        fn = g * math.cos(el) + r * wdot
        sd = s.get("accel_noise_lsb", 0) + s.get("accel_vib_lsb", 0) * self.q ** 2
        if ext:
            sd *= 0.1  # your filter already removed most of the vibration
        out = [0, 0, 0]
        k = a["lsb_per_g"] / g
        out[a["radial_axis"]] = a["radial_sign"] * fr * k
        out[a["normal_axis"]] = a["normal_sign"] * fn * k
        return tuple(max(-32768, min(32767, int(round(v + self.rng.gauss(0, sd))))) for v in out)

    def send_command(self, cmd: P.CommandPacket) -> None:
        # firmware command handling (mirrors handle_command() in firmware/src/main.c)
        self.ticks_since_cmd = 0
        self.last_cmd_seq = cmd.seq
        if cmd.flags & P.CF_CLEAR_FAULT:
            self.fault_wd = False
            self.key_stop = False
        if not (cmd.flags & P.CF_ARM) or self.fault_wd or self.key_stop:
            self.armed, self.arming_ticks, self.esc_us = False, 0, self.esc["us_off"]
            return
        if not self.armed:
            self.arming_ticks += 1
            self.esc_us = self.esc["us_off"]
            if self.arming_ticks >= self.arm_ticks_needed:
                self.armed, self.arming_ticks = True, 0
            return
        self.esc_us = max(self.esc["us_off"], min(self.PWM_MAX_US, cmd.esc_us))

    def press_key(self, key: str) -> None:
        """Emulate the rig keypad: '1' -> 90 deg, '2' -> 70 deg, '*' -> latched stop."""
        if key == "*":
            self.key_stop = True
            self.armed, self.arming_ticks, self.esc_us = False, 0, self.esc["us_off"]
        elif key in ("1", "2") and not self.key_stop:
            self.keypad_deg = 90.0 if key == "1" else 70.0

    def close(self) -> None:
        pass
