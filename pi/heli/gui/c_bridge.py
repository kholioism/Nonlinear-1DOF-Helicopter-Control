"""Web GUI on top of the C controller (pi_c/build/heli_ctl).

    python -m heli gui --core c [--sim] [-c config/local.yaml]

All control runs in C. This bridge starts heli_ctl with --udp, forwards the GUI's button presses
and gain changes to it as text commands (UDP 127.0.0.1:5600, the same commands you can type in
its console) and turns its JSON telemetry (UDP 127.0.0.1:5601) into the samples and status the
Python control process would send, so the page works unchanged.
"""
from __future__ import annotations

import copy
import json
import os
import queue
import socket
import subprocess
import threading

from ..config import DEFAULT_PATH, PI_DIR, save_overrides
from ..controllers import REGISTRY

C_CONTROLLERS = ("smc", "sta", "manual")      # the C version has no pid
EXE = os.path.join(os.path.dirname(PI_DIR), "pi_c", "build", "heli_ctl")


def _same(a, b) -> bool:
    if isinstance(a, bool) or isinstance(b, bool) or isinstance(a, str) or isinstance(b, str):
        return str(a).lower() == str(b).lower()
    try:
        return abs(float(a) - float(b)) <= 1e-9 * max(1.0, abs(float(a)))
    except (TypeError, ValueError):
        return False


def translate(c: dict, last_status: dict) -> list[str]:
    """One GUI command (JSON) -> heli_ctl console lines."""
    cmd = c.get("cmd")
    if cmd in ("arm", "start", "stop", "reset", "disarm"):
        return [cmd]
    if cmd == "select":
        return [f"ctrl {c.get('name')}"]
    if cmd == "set_params":             # the page sends every gain; forward only the changed ones
        name = c.get("name") or last_status.get("ctrl", "smc")
        cur = (last_status.get("gains") or {}).get(name, {})
        return [f"set controllers.{name}.{k} {v}" for k, v in (c.get("params") or {}).items()
                if not _same(cur.get(k), v)]
    if cmd == "set_model":
        cur = last_status.get("model") or {}
        return [f"set model.{k} {v}" for k, v in (c.get("params") or {}).items() if not _same(cur.get(k), v)]
    if cmd == "ref":
        out = []
        if c.get("deg") is not None:
            out.append(f"r {float(c['deg'])}")
        if any(c.get(k) is not None for k in ("mode", "amp_deg", "period_s")):
            cur = last_status.get("ref") or {}
            mode = c.get("mode") or cur.get("mode", "const")
            amp = c.get("amp_deg") if c.get("amp_deg") is not None else cur.get("amp_deg", 5.0)
            per = c.get("period_s") if c.get("period_s") is not None else cur.get("period_s", 8.0)
            out.append(f"mode {mode} {float(amp)} {float(per)}")
        if c.get("bandwidth") is not None:
            out.append(f"bw {float(c['bandwidth'])}")
        return out
    if cmd == "disturb":
        return [f"disturb {float(c.get('nm', 0.0))}"]
    if cmd == "log_start":
        return [("log start " + str(c.get("note", ""))).strip()]
    if cmd == "log_stop":
        return ["log stop"]
    return []


class CCore:
    """Runs heli_ctl and relays between it and the GUI's command / telemetry queues."""

    def __init__(self, cfg: dict, sim: bool, cmd_q, tel_q, exe: str = EXE,
                 cmd_port: int = 5600, tel_port: int = 5601):
        if not os.path.exists(exe):
            raise SystemExit(f"{exe} not found: build the C controller first (make -C pi_c)")
        self.cfg, self.cmd_q, self.tel_q = cfg, cmd_q, tel_q
        self.cmd_addr = ("127.0.0.1", cmd_port)
        self.last = {}
        self.last_theta = None
        self.notes = []                 # bridge messages shown under the C core's messages
        self.stopping = False
        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx.bind(("127.0.0.1", tel_port))
        self.rx.settimeout(0.5)
        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        args = [exe, "--udp", str(cmd_port), str(tel_port), "--quiet"]
        if sim:
            args.append("--sim")
        src = cfg.get("_source")
        if src and os.path.abspath(src) != os.path.abspath(DEFAULT_PATH):
            args += ["-c", os.path.abspath(src)]
        if not sim:
            args += ["--port", cfg["link"]["port"]]
        self.proc = subprocess.Popen(args, stdin=subprocess.DEVNULL)
        threading.Thread(target=self._rx_loop, daemon=True).start()
        threading.Thread(target=self._tx_loop, daemon=True).start()

    # ---------------------------------------------------------------- GUI -> C
    def send(self, line: str) -> None:
        self.tx.sendto(line.encode(), self.cmd_addr)

    def _tx_loop(self):
        while not self.stopping:
            try:
                c = self.cmd_q.get(timeout=0.5)
            except queue.Empty:
                continue
            if c.get("cmd") == "save_config":
                self._save()
                continue
            if c.get("cmd") in ("zero_angle", "zero_pot", "cal_gyro"):
                self._note("angle zero and gyro bias are done by the STM32 firmware (at power-up)")
                continue
            for line in translate(c, self.last):
                self.send(line)

    def _save(self):
        """Same as the Python GUI's Save: model, gains and controller -> config/local.yaml."""
        if not self.last:
            return
        cfg = copy.deepcopy(self.cfg)
        cfg["model"].update(self.last.get("model", {}))
        for name, gains in self.last.get("gains", {}).items():
            cfg["controllers"].setdefault(name, {}).update(gains)
        cfg["controller"] = self.last.get("ctrl", cfg.get("controller", "smc"))
        save_overrides(os.path.join(PI_DIR, "config", "local.yaml"), cfg, ["model", "controllers", "controller"])
        self._note("saved gains -> config/local.yaml")

    def _note(self, text: str) -> None:
        self.notes = (self.notes + ["[gui] " + text])[-4:]
        if self.last:
            self._put(("status", self._status(self.last)))

    # ---------------------------------------------------------------- C -> GUI
    def _status(self, s: dict) -> dict:
        """C status -> the dict the page expects (runtime.ControlLoop.status)."""
        out = dict(s)
        out.pop("type", None)
        out["controllers"] = {n: {"schema": REGISTRY[n].schema(), "gains": s.get("gains", {}).get(n, {})}
                              for n in C_CONTROLLERS}
        out.update({"bias_ready": True, "gyro_bias": 0.0, "angle_source": "external_angle",
                    "pot_zero": self.cfg["sensors"]["pot"]["raw_zero"], "pot_raw": 0,
                    "accel_zero": self.cfg["sensors"]["accel"]["zero_deg"], "theta_acc": self.last_theta,
                    "core": "C (heli_ctl)", "messages": (s.get("messages") or [])[-12:] + self.notes})
        return out

    def _put(self, item):
        try:
            self.tel_q.put_nowait(item)
        except queue.Full:
            pass

    def _rx_loop(self):
        while not self.stopping:
            try:
                data, _ = self.rx.recvfrom(65536)
            except socket.timeout:
                rc = self.proc.poll()
                if rc is not None and not self.stopping:
                    st = self._status(self.last) if self.last else {"controllers": {}, "model": {}}
                    st.update({"state": "FAULT", "fault": f"heli_ctl exited (code {rc}); see the terminal"})
                    self._put(("status", st))
                continue
            try:
                d = json.loads(data)
            except ValueError:
                continue
            if d.get("type") == "sample":
                d.pop("type")
                self.last_theta = d.get("theta")
                self._put(("sample", d))
            elif d.get("type") == "status":
                self.last = d
                self._put(("status", self._status(d)))

    def close(self):
        self.stopping = True
        try:
            self.send("quit")          # heli_ctl disarms the STM32 and closes the log
            self.proc.wait(timeout=3)
        except Exception:  # noqa: BLE001
            self.proc.kill()
        self.rx.close()
        self.tx.close()
