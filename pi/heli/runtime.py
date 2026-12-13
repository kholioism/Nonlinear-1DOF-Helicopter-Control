"""The control loop and its safety state machine.

The loop is clocked by the STM32: every state packet triggers exactly one
  convert -> estimate -> reference -> control -> supervise -> command -> log
cycle, so Linux scheduling jitter only shifts the compute, it does not accumulate.

States
  DISARMED --arm--> ARMING --(STM32 reports armed)--> ARMED --start--> RUNNING
  RUNNING --stop--> ARMED        any --disarm--> DISARMED
  any armed state --fault--> FAULT --reset--> DISARMED
Faults: angle outside limits, link timeout, STM32 watchdog / angle-limit flag,
IMU lost while running with the accelerometer as the angle source.
"""
from __future__ import annotations

import math
import os
import queue
import time

from . import protocol as P
from .config import PI_DIR, save_overrides
from .controllers import REGISTRY, ControllerInput
from .estimator import Estimator, SensorModel
from .logger import RunLogger
from .reference import ReferenceGenerator

DISARMED, ARMING, ARMED, RUNNING, FAULT = "DISARMED", "ARMING", "ARMED", "RUNNING", "FAULT"


class ControlLoop:
    def __init__(self, cfg: dict, plant, tel_queue=None):
        self.cfg = cfg
        self.plant = plant
        self.tel_q = tel_queue
        self.sensors = SensorModel(cfg)
        self.est = Estimator(cfg)
        self.refgen = ReferenceGenerator(cfg)
        self.ctrls = {n: c(cfg["model"], cfg["controllers"].get(n)) for n, c in REGISTRY.items()}
        self.ctrl_name = cfg.get("controller", "smc")
        log_dir = cfg["log"]["dir"]
        if not os.path.isabs(log_dir):
            log_dir = os.path.join(PI_DIR, log_dir)
        self.log = RunLogger(log_dir)
        self.state = DISARMED
        self.fault_msg = ""
        self.clear_fault_pending = False
        self._keypad_raw = 0
        self.seq = 0
        self.sent_at = {}
        self.last_t_us = None
        self.t = 0.0
        self.u = 0.0
        self.diag = {}
        self.rtt_ms = float("nan")
        self.dt_hist = []
        self.compute_ms = 0.0
        self.tick = 0
        self._zero_acc = None
        self._imu_bad_ticks = 0
        self.last_meas = None
        self.last_pkt = None
        self.ref = self.refgen.ref
        self.messages = []
        self._first_pkt_t = None    # loop time of the first state packet
        self._echo_last = None      # last cmd_seq_echo seen from the STM32
        self._echo_t = None         # loop time when cmd_seq_echo last changed
        self._arming_t = 0.0
        self.sensors.start_bias_calibration()

    # ------------------------------------------------------------------ helpers
    @property
    def ctrl(self):
        return self.ctrls[self.ctrl_name]

    def _u_to_us(self, u: float) -> int:
        e = self.cfg["esc"]
        return int(round(e["us_min"] + u * (e["us_max"] - e["us_min"])))

    def _us_to_u(self, us: int) -> float:
        e = self.cfg["esc"]
        if us <= e["us_min"]:
            return 0.0
        return min(1.0, (us - e["us_min"]) / (e["us_max"] - e["us_min"]))

    def _msg(self, text: str) -> None:
        self.messages.append(f"[{self.t:7.2f}] {text}")
        self.messages = self.messages[-30:]
        self.log.event(self.t, "msg", text)

    def stm32_hears_us(self) -> bool:
        """True if the STM32 echoed a new command sequence number in the last 0.5 s."""
        return self._echo_t is not None and self.t - self._echo_t < 0.5

    def _arm_fail_reason(self, pkt) -> str:
        if not self.stm32_hears_us():
            return ("the STM32 is not receiving the Pi's commands (rtt shows -). "
                    "Check the wire Pi pin 8 (GPIO14 TXD) -> STM32 PA10, and GND")
        if not pkt.flags & P.SF_IMU_OK:
            return "the STM32 refuses to arm without a good IMU reading (IMU_OK flag is off)"
        if pkt.flags & P.SF_ARMING:
            return "the STM32 started arming but did not finish"
        return "the STM32 ignored ARM. Is firmware/src/main.c from this repo flashed?"

    def fault(self, why: str) -> None:
        if self.state != FAULT:
            self.state = FAULT
            self.fault_msg = why
            self._msg("FAULT: " + why)
            self._leave_running()

    def _enter_running(self):
        self.ctrl.reset()
        self.refgen.snap(self.est.theta)
        self.state = RUNNING
        if self.cfg["log"].get("auto", True) and not self.log.active:
            path = self.log.start(self.cfg, self.ctrl_name, dict(self.ctrl.g))
            self._msg("logging -> " + os.path.basename(path))
        self.log.event(self.t, "start", {"ctrl": self.ctrl_name, "gains": dict(self.ctrl.g)})

    def _leave_running(self):
        if self.log.active and self.cfg["log"].get("auto", True):
            self.log.stop()
            self._msg("log closed")

    # ------------------------------------------------------------------ commands
    def handle(self, c: dict) -> None:
        cmd = c.get("cmd")
        st = self.state
        if cmd == "arm":
            if st != DISARMED:
                return self._msg("arm ignored: state " + st)
            if not self.sensors.bias_ready:
                return self._msg("arm ignored: gyro bias calibration still running (keep rig still)")
            if self.cfg["estimator"]["use_gyro"] and not (self.last_pkt and self.last_pkt.flags & P.SF_IMU_OK):
                return self._msg("arm ignored: IMU not detected (fix wiring or set estimator.use_gyro: false)")
            if self.est.theta is None:
                return self._msg("arm ignored: no absolute angle yet (check sensors.angle_source and the sensor)")
            if self._first_pkt_t is not None and self.t - self._first_pkt_t > 0.5 and not self.stm32_hears_us():
                return self._msg("arm ignored: " + self._arm_fail_reason(self.last_pkt))
            self.state = ARMING
            self._arming_t = self.t
            self._msg("arming ESC")
        elif cmd == "disarm":
            if st == RUNNING:
                self._leave_running()
            if st != FAULT:
                self.state = DISARMED
                self._msg("disarmed")
        elif cmd == "start":
            if st != ARMED:
                return self._msg("start ignored: arm first (state " + st + ")")
            self._enter_running()
            self._msg(f"RUNNING {self.ctrl_name} {self.ctrl.g}")
        elif cmd == "stop":
            if st == RUNNING:
                self._leave_running()
                self.state = ARMED
                self._msg("stopped (still armed)")
        elif cmd == "reset":
            if st == FAULT:
                self.state = DISARMED
                self.fault_msg = ""
                self.clear_fault_pending = True
                self._msg("fault cleared")
        elif cmd == "select":
            name = c.get("name")
            if name not in self.ctrls:
                return self._msg(f"unknown controller {name}")
            if st == RUNNING:
                return self._msg("stop before switching controller")
            self.ctrl_name = name
            self._msg("controller -> " + name)
        elif cmd == "set_params":
            name = c.get("name", self.ctrl_name)
            applied = self.ctrls[name].set_params(c.get("params", {}))
            self.cfg["controllers"][name] = applied
            self.log.event(self.t, "gains", {"ctrl": name, "gains": applied})
            self._msg(f"{name} gains {applied}")
        elif cmd == "set_model":
            for k, v in c.get("params", {}).items():
                if k in self.cfg["model"]:
                    self.cfg["model"][k] = float(v)
            for ctl in self.ctrls.values():
                ctl.set_model(self.cfg["model"])
            self.log.event(self.t, "model", dict(self.cfg["model"]))
            self._msg(f"model {self.cfg['model']}")
        elif cmd == "ref":
            self.refgen.set(c.get("deg"), c.get("mode"), c.get("amp_deg"), c.get("period_s"),
                            c.get("bandwidth"))
            self.log.event(self.t, "ref", {k: v for k, v in c.items() if k != "cmd"})
        elif cmd in ("zero_pot", "zero_angle"):
            if self.sensors.mode != "pi":
                return self._msg("Zero angle is off: imu_processing is " + self.sensors.mode + " (your calibration)")
            if st == RUNNING:
                return self._msg("stop before zeroing the angle")
            self._zero_acc = []
            self._msg(f"zeroing {self.sensors.source} angle: hold the arm horizontal and still")
        elif cmd == "cal_gyro":
            if self.sensors.mode != "pi":
                return self._msg("Gyro bias is off: imu_processing is " + self.sensors.mode + " (your calibration)")
            if st == RUNNING:
                return self._msg("stop before gyro calibration")
            self.sensors.start_bias_calibration()
            self._msg("gyro bias calibration: keep the rig still")
        elif cmd == "log_start":
            path = self.log.start(self.cfg, self.ctrl_name, dict(self.ctrl.g), c.get("note", ""))
            self._msg("logging -> " + os.path.basename(path))
        elif cmd == "log_stop":
            self.log.stop()
            self._msg("log closed")
        elif cmd == "save_config":
            path = os.path.join(PI_DIR, "config", "local.yaml")
            self.cfg["controller"] = self.ctrl_name
            save_overrides(path, self.cfg, ["model", "sensors", "controllers", "controller"])
            self._msg("saved gains/calibration -> config/local.yaml")
        elif cmd == "disturb":  # sim only: torque disturbance in N m
            if hasattr(self.plant, "disturbance"):
                self.plant.disturbance = float(c.get("nm", 0.0))
                self.log.event(self.t, "disturbance", self.plant.disturbance)

    # ------------------------------------------------------------------ one tick
    def step(self) -> None:
        pkt = self.plant.read_state(self.cfg["link"]["timeout_s"])
        if pkt is None:
            if self.state in (ARMING, ARMED, RUNNING):
                self.fault("link timeout (no state packet from STM32)")
            self._send(self.cfg["esc"]["us_off"])  # keep the STM32 watchdog fed while disarmed
            return
        t0 = time.perf_counter()
        dt = 1.0 / 200 if self.last_t_us is None else ((pkt.t_us - self.last_t_us) & 0xFFFFFFFF) * 1e-6
        dt = min(max(dt, 1e-4), 0.05)
        self.last_t_us = pkt.t_us
        self.t += dt
        self.tick += 1
        self.dt_hist.append(dt)
        if len(self.dt_hist) > 200:
            self.dt_hist.pop(0)
        if pkt.cmd_seq_echo in self.sent_at:
            self.rtt_ms = (time.perf_counter() - self.sent_at.pop(pkt.cmd_seq_echo)) * 1e3
        if self._first_pkt_t is None:
            self._first_pkt_t = self.t
        if self._echo_last is not None and pkt.cmd_seq_echo != self._echo_last:
            self._echo_t = self.t
        self._echo_last = pkt.cmd_seq_echo

        meas = self.sensors.convert(pkt, dt)
        self.last_meas, self.last_pkt = meas, pkt
        if not self.sensors.bias_ready and self.state in (DISARMED, FAULT):
            if self.sensors.feed_bias(meas.gyro_raw):
                self._msg(f"gyro bias = {self.sensors.gyro_bias:.1f} LSB")
                meas = self.sensors.convert(pkt, dt)
        if self._zero_acc is not None:
            accel_src = self.sensors.source == "accel"
            if accel_src:
                if not math.isnan(meas.theta_acc):   # raw accel angle = measured + current offset
                    self._zero_acc.append(math.degrees(meas.theta_acc) - 90.0 + self.cfg["sensors"]["accel"]["zero_deg"])
            else:
                self._zero_acc.append(pkt.pot_raw)
            if len(self._zero_acc) >= 200:
                z = sum(self._zero_acc) / len(self._zero_acc)
                if accel_src:
                    self.cfg["sensors"]["accel"]["zero_deg"] = round(z, 3)
                    self._msg(f"accel zero = {z:.2f} deg mounting offset (Save to keep it)")
                else:
                    self.cfg["sensors"]["pot"]["raw_zero"] = round(z, 1)
                    self._msg(f"pot zero = {z:.1f} counts (Save to keep it)")
                self._zero_acc = None
                self.est.reset()
                meas = self.sensors.convert(pkt, dt)

        armed_hw = bool(pkt.flags & P.SF_ARMED)
        u_applied = self._us_to_u(pkt.esc_us) if armed_hw else 0.0
        self.est.update(meas, dt, u_applied)

        # ---- supervision
        if pkt.flags & P.SF_WATCHDOG and self.state not in (FAULT,) and not self.clear_fault_pending:
            if self.state != DISARMED:
                self.fault("STM32 watchdog tripped (commands stopped arriving)")
        if pkt.flags & P.SF_ANGLE_LIMIT and self.state != FAULT and not self.clear_fault_pending:
            th = f"{math.degrees(self.est.theta):.1f} deg" if self.est.theta is not None else "unknown angle"
            self.fault(f"STM32 angle limit / IMU fault (motor cut on the STM32) at {th}, "
                       f"IMU {'ok' if pkt.flags & P.SF_IMU_OK else 'NOT ok'}. "
                       "The STM32 limits are ANGLE_LIMIT_MIN_DEG / MAX_DEG in main.c (20..160 deg)")
        if pkt.flags & P.SF_KEY_STOP and self.state != FAULT and not self.clear_fault_pending:
            self.fault("stopped from keypad * (press Reset to clear)")
        if self.sensors.mode == "external_angle" and pkt.pot_raw and pkt.pot_raw != self._keypad_raw:
            self.refgen.set(pkt.pot_raw / 100.0)   # keypad 1 / 2 on the rig sets the setpoint
            self._msg(f"keypad setpoint {pkt.pot_raw / 100:.0f} deg")
        self._keypad_raw = pkt.pot_raw
        if self.state == ARMING and armed_hw:
            self.state = ARMED
            self._msg("ESC armed")
        if self.state == ARMING and self.t - self._arming_t > 4.0:   # firmware ARM_MS is 2 s
            self.fault("arm failed after 4 s: " + self._arm_fail_reason(pkt))
        if self.state in (ARMED, RUNNING) and not armed_hw and self.tick % 10 == 0:
            self.fault("STM32 disarmed unexpectedly")
        if self.sensors.source == "accel" and not pkt.flags & P.SF_IMU_OK:
            self._imu_bad_ticks += 1
            if self.state in (ARMING, ARMED, RUNNING) and self._imu_bad_ticks > 10:
                self.fault("IMU lost (accelerometer is the angle source)")
        else:
            self._imu_bad_ticks = 0
        lim = self.cfg["limits"]
        th_deg = math.degrees(self.est.theta) if self.est.theta is not None else float("nan")
        if self.state == RUNNING and not (lim["theta_min_deg"] <= th_deg <= lim["theta_max_deg"]):
            self.fault(f"angle {th_deg:.1f} deg outside [{lim['theta_min_deg']}, {lim['theta_max_deg']}]")

        # ---- control
        if self.state == RUNNING:
            self.ref = self.refgen.update(dt)
            x = ControllerInput(self.est.theta, self.est.omega, self.est.x3, self.u, self.est.alpha)
            u, self.diag = self.ctrl.update(x, self.ref, dt)
            self.u = min(u, lim["u_max"])
            us = self._u_to_us(self.u)
        else:
            if self.est.theta is not None:
                self.refgen.snap(self.est.theta)
            self.ref = self.refgen.ref
            self.u, self.diag = 0.0, {}
            us = self.cfg["esc"]["us_off"]
        self._send(us)
        if pkt.flags & (P.SF_WATCHDOG | P.SF_ANGLE_LIMIT | P.SF_KEY_STOP) == 0:
            self.clear_fault_pending = False
        self.compute_ms = (time.perf_counter() - t0) * 1e3

        # ---- log + telemetry
        row = self._row(pkt, meas, dt)
        if self.log.active:
            self.log.row(row)
        if self.tel_q is not None:
            every = max(1, round(1 / (dt * self.cfg["gui"]["telemetry_hz"])))
            if self.tick % every == 0:
                _put(self.tel_q, ("sample", row))
            if self.tick % 40 == 0:
                _put(self.tel_q, ("status", self.status()))

    def _send(self, us: int) -> None:
        flags = P.CF_ARM if self.state in (ARMING, ARMED, RUNNING) else 0
        if self.clear_fault_pending:
            flags |= P.CF_CLEAR_FAULT
        self.seq = (self.seq + 1) & 0xFFFF
        self.sent_at[self.seq] = time.perf_counter()
        if len(self.sent_at) > 50:
            self.sent_at.pop(next(iter(self.sent_at)))
        self.plant.send_command(P.CommandPacket(self.seq, us, flags))

    def _row(self, pkt, meas, dt) -> dict:
        return {"t": self.t, "seq": pkt.seq, "state": self.state, "ctrl": self.ctrl_name,
                "theta_pot": math.degrees(meas.theta_pot), "theta_acc": math.degrees(meas.theta_acc),
                "theta_abs": math.degrees(meas.theta_abs),
                "theta": math.degrees(self.est.theta) if self.est.theta is not None else float("nan"),
                "omega": math.degrees(self.est.omega), "x3": self.est.x3,
                "r": math.degrees(self.ref.r), "rd": math.degrees(self.ref.rd), "u": self.u,
                "esc_us": pkt.esc_us, "s": self.diag.get("s", float("nan")),
                "u_eq": self.diag.get("u_eq", float("nan")), "u_sw": self.diag.get("u_sw", float("nan")),
                "dt_ms": dt * 1e3, "rtt_ms": self.rtt_ms, "flags": pkt.flags}

    def status(self) -> dict:
        h = self.dt_hist or [0.005]
        mean = sum(h) / len(h)
        return {"state": self.state, "fault": self.fault_msg, "ctrl": self.ctrl_name,
                "controllers": {n: {"schema": c.schema(), "gains": c.g} for n, c in self.ctrls.items()},
                "model": self.cfg["model"], "rate_hz": 1 / mean, "dt_max_ms": max(h) * 1e3,
                "rtt_ms": self.rtt_ms, "compute_ms": self.compute_ms,
                "crc_errors": getattr(self.plant, "crc_errors", 0),
                "dropped": getattr(self.plant, "dropped", 0),
                "bias_ready": self.sensors.bias_ready, "gyro_bias": self.sensors.gyro_bias,
                "pot_zero": self.cfg["sensors"]["pot"]["raw_zero"],
                "angle_source": self.sensors.source if self.sensors.mode == "pi" else self.sensors.mode,
                "accel_zero": self.cfg["sensors"]["accel"]["zero_deg"],
                "theta_acc": (math.degrees(self.last_meas.theta_acc)
                              if self.last_meas and not math.isnan(self.last_meas.theta_acc) else None),
                "pot_raw": self.last_pkt.pot_raw if self.last_pkt else None,
                "imu_ok": bool(self.last_pkt and self.last_pkt.flags & P.SF_IMU_OK),
                "logging": os.path.basename(self.log.path) if self.log.active else "",
                "ref": {"deg": math.degrees(self.refgen.center), "mode": self.refgen.mode,
                        "amp_deg": math.degrees(self.refgen.amp), "period_s": self.refgen.period,
                        "bandwidth": self.refgen.wr},
                "sim": hasattr(self.plant, "disturbance"),
                "messages": self.messages[-12:]}

    def close(self):
        self.log.stop()
        self.plant.close()


def _put(q, item):
    try:
        q.put_nowait(item)
    except queue.Full:
        pass


def _try_realtime():
    """Best effort: pin to core 3 and use SCHED_FIFO (needs sudo or CAP_SYS_NICE)."""
    notes = []
    try:
        if os.cpu_count() and os.cpu_count() >= 4:
            os.sched_setaffinity(0, {3})
            notes.append("pinned to CPU3")
    except Exception:
        pass
    try:
        os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(50))
        notes.append("SCHED_FIFO 50")
    except Exception:
        notes.append("normal priority (run with sudo for SCHED_FIFO)")
    return ", ".join(notes)


def control_process(cfg: dict, sim: bool, cmd_q, tel_q, stop_evt):
    """Entry point of the control process (spawned by the GUI or the CLI)."""
    from .plant import SerialPlant, SimPlant
    note = _try_realtime()
    plant = SimPlant(cfg) if sim else SerialPlant(cfg["link"]["port"], cfg["link"]["baud"])
    loop = ControlLoop(cfg, plant, tel_q)
    loop._msg(("SIMULATION" if sim else f"serial {cfg['link']['port']} @ {cfg['link']['baud']}") + "; " + note)
    try:
        while not stop_evt.is_set():
            while True:
                try:
                    loop.handle(cmd_q.get_nowait())
                except queue.Empty:
                    break
            loop.step()
    finally:
        loop.state = DISARMED
        for _ in range(3):
            loop._send(cfg["esc"]["us_off"])
        loop.close()
