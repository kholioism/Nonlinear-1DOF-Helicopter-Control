"""Checks the C controller (pi_c) against the Python framework (pi/heli).

  1. the C SMC, super-twisting SMC and reference generator give the same numbers as the Python
     classes for the same input sequences (build/parity drives the C functions);
  2. heli_ctl --sim holds a setpoint and rejects a push (C plant emulator, socketpair link);
  3. heli_ctl talks to the Python STM32 emulator (SimPlant) over a pseudo-terminal: real termios
     serial code, Python framing on the other side;
  4. the web GUI bridge (python -m heli gui --core c) drives heli_ctl with the page's commands.

Run:  make -C pi_c test     (or: cd pi && python -m pytest -q ../pi_c/tests)
"""
import csv
import glob
import math
import os
import queue
import random
import select
import subprocess
import sys
import time
import tty

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
PI_C = os.path.dirname(HERE)
PI = os.path.join(os.path.dirname(PI_C), "pi")
sys.path.insert(0, PI)

from heli import protocol as P  # noqa: E402
from heli.config import load_config  # noqa: E402
from heli.controllers import Reference  # noqa: E402
from heli.controllers.base import ControllerInput  # noqa: E402
from heli.controllers.smc import SMC  # noqa: E402
from heli.controllers.sta import SuperTwistingSMC  # noqa: E402
from heli.plant import SimPlant  # noqa: E402
from heli.reference import ReferenceGenerator  # noqa: E402

CTL = os.path.join(PI_C, "build", "heli_ctl")
PARITY = os.path.join(PI_C, "build", "parity")


@pytest.fixture(scope="session", autouse=True)
def build():
    subprocess.run(["make", "-s", "-C", PI_C, "build/heli_ctl", "build/parity"], check=True)


class Parity:
    def __init__(self, args):
        self.p = subprocess.Popen([PARITY] + args, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)

    def ask(self, line):
        self.p.stdin.write(line + "\n")
        self.p.stdin.flush()
        out = self.p.stdout.readline().split()
        return [float(v) for v in out] if out and out[0] != "ok" else None

    def close(self):
        self.p.stdin.close()
        self.p.wait(timeout=5)


def close(a, b, tol=1e-9):
    if math.isnan(a) or math.isnan(b):
        return math.isnan(a) and math.isnan(b)
    return abs(a - b) <= tol * max(1.0, abs(a), abs(b))


RIG_2351 = {"lam": 10, "k": 250, "switch": "tanh", "phi": 18, "ki": 60, "e_max_deg": 5,
            "acc_meas": 0.65, "x3_min": 0.25, "u_lpf_hz": 10}
MODEL = {"L": 0.72, "J": 0.0753, "Mg": 1.188, "b": 0.06, "Fmax": 4.0, "tau_m": 0.16}


@pytest.mark.parametrize("name,gains", [
    ("smc", {}),                                                     # default.yaml gains, sat
    ("smc", RIG_2351),                                               # 23:51 rig set
    ("smc", {"switch": "power", "phi": 10, "alpha": 0.7, "ki": 0}),
    ("smc", {"phi": 0, "ki": 0, "u_lpf_hz": 0}),                    # the report's law
    ("sta", {}),
    ("sta", {"acc_meas": 0.5, "u_lpf_hz": 10, "phi": 0.5}),
])
def test_controllers_match_python(name, gains):
    args = [f"model.{k}={v}" for k, v in MODEL.items()] + [f"{name}.{k}={v}" for k, v in gains.items()]
    c = Parity(args)
    py = (SMC if name == "smc" else SuperTwistingSMC)(MODEL, gains)
    rnd = random.Random(7)
    th, w, x3 = 1.2, 0.0, 0.3
    for i in range(3000):
        # a wandering state (so the integrators, filters and clamps all get exercised)
        th = min(2.8, max(0.4, th + rnd.gauss(0, 0.02)))
        w = max(-3, min(3, w + rnd.gauss(0, 0.2)))
        x3 = min(1, max(0, x3 + rnd.gauss(0, 0.03)))
        alpha = float("nan") if i % 7 == 0 else rnd.gauss(0, 5)
        ref = Reference(1.57 + 0.3 * math.sin(i * 0.01), 0.003 * math.cos(i * 0.01), 0.0, 0.0)
        dt = 0.01 if i % 13 else 0.012
        u, d = py.update(ControllerInput(th, w, x3, 0.0, alpha), ref, dt)
        out = c.ask(f"{name} {th!r} {w!r} {x3!r} {alpha!r} {ref.r!r} {ref.rd!r} {ref.rdd!r} {ref.rddd!r} {dt!r}")
        for a, b in zip(out, (u, d["s"], d["u_eq"], d["u_sw"])):
            assert close(a, b), (i, out, (u, d))
    c.close()


def test_reference_matches_python():
    cfg = load_config()
    py = ReferenceGenerator(cfg)
    c = Parity([])
    rnd = random.Random(3)
    th = math.radians(40)

    def both(cline, fn):
        c.ask(cline)
        fn()

    both(f"snap {th!r}", lambda: py.snap(th))
    script = {0: ("center 110", lambda: py.set(deg=110)),
              400: ("profile square 8 4", lambda: py.set(mode="square", amp_deg=8, period_s=4)),
              900: ("bw 4", lambda: py.set(bandwidth=4)),
              1200: ("profile sine 10 6", lambda: py.set(mode="sine", amp_deg=10, period_s=6)),
              1800: ("center 80", lambda: py.set(deg=80)),
              2300: ("profile const nan nan", lambda: py.set(mode="const"))}
    for i in range(2800):
        if i in script:
            both(*script[i])
        theta = None if i % 50 == 7 else th
        r = py.update(0.01, theta)
        out = c.ask(f"ref 0.01 {'nan' if theta is None else repr(theta)}")
        for a, b in zip(out, (r.r, r.rd, r.rdd, r.rddd)):
            assert close(a, b), (i, out, r)
        th += 0.6 * (r.r - th) + rnd.gauss(0, 0.002)   # an arm that follows r loosely
    c.close()


def read_log(log_dir):
    path = sorted(glob.glob(os.path.join(log_dir, "*.csv")))[-1]
    with open(path) as f:
        return [r for r in csv.DictReader(f) if r["state"] == "RUNNING"]


def test_sim_holds_setpoint_and_rejects_push(tmp_path):
    res = subprocess.run([CTL, "--sim", "--fast", "--quiet", "--set", f"log.dir={tmp_path}",
                          "--run", "30", "--deg", "90", "--at", "15", "push 0.4 0.3"],
                         capture_output=True, text=True, timeout=120)
    assert res.returncode == 0, res.stdout + res.stderr
    rows = read_log(str(tmp_path))
    t = [float(r["t"]) for r in rows]
    t0 = t[0]
    err = [float(r["theta"]) - float(r["r"]) for r in rows]
    before = [abs(e) for tt, e in zip(t, err) if 12 < tt - t0 < 15]
    after = [abs(e) for tt, e in zip(t, err) if 25 < tt - t0 < 30]
    peak = max(abs(e) for tt, e in zip(t, err) if 15 < tt - t0 < 20)
    assert max(before) < 1.0 and max(after) < 1.0, (max(before), max(after))
    assert 2.0 < peak < 30.0, peak
    assert abs(float(rows[-1]["r"]) - 90) < 0.5
    # every tick logged, no gaps: the logger thread kept up
    seqs = [int(r["seq"]) for r in rows]
    assert all((b - a) % 65536 == 1 for a, b in zip(seqs, seqs[1:]))


def test_c_core_with_python_stm32_over_pty(tmp_path):
    """Python SimPlant emulates the STM32 on a pty; heli_ctl uses its real serial code path."""
    master, slave = os.openpty()
    tty.setraw(slave)          # no echo of what we write before heli_ctl configures the port
    port = os.ttyname(slave)
    cfg = load_config()
    plant = SimPlant(cfg, realtime=False)
    proc = subprocess.Popen([CTL, "--port", port, "--quiet", "--set", f"log.dir={tmp_path}",
                             "--run", "12", "--deg", "80"], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            text=True)
    reader = P.FrameReader()
    cmds = 0
    try:
        deadline = time.time() + 60
        while proc.poll() is None and time.time() < deadline:
            pkt = plant.read_state(0)
            os.write(master, P.encode_frame(pkt.pack()))
            got = False
            end = time.time() + 0.2
            while not got and time.time() < end:      # lock-step: wait for the answer
                r, _, _ = select.select([master], [], [], 0.05)
                if not r:
                    continue
                for c in reader.feed(os.read(master, 256)):
                    if isinstance(c, P.CommandPacket):
                        plant.send_command(c)
                        cmds += 1
                        got = True
        out = proc.communicate(timeout=10)[0]
    finally:
        if proc.poll() is None:
            proc.kill()
        os.close(master)
        os.close(slave)
    assert proc.returncode == 0, out
    assert reader.errors == 0 and cmds > 1000
    rows = read_log(str(tmp_path))
    last = rows[-200:]
    assert max(abs(float(r["theta"]) - 80) for r in last) < 1.0
    assert not plant.armed     # heli_ctl disarmed the "STM32" on exit


def test_gui_bridge_drives_c_core():
    """The GUI's JSON commands reach heli_ctl and its telemetry comes back in the Python format."""
    from heli.gui.c_bridge import CCore
    cfg = load_config(None)
    cmd_q, tel_q = queue.Queue(), queue.Queue()
    core = CCore(cfg, True, cmd_q, tel_q, exe=CTL, cmd_port=5710, tel_port=5711)
    last = {}

    def wait(pred, timeout):
        end = time.time() + timeout
        while time.time() < end:
            try:
                kind, d = tel_q.get(timeout=0.5)
            except queue.Empty:
                continue
            last[kind] = d
            if pred(kind, d):
                return d
        raise AssertionError(f"timeout; last status {last.get('status')}")

    try:
        st = wait(lambda k, d: k == "status", 5)
        assert set(st["controllers"]) == {"smc", "sta", "manual"}
        assert st["controllers"]["smc"]["schema"] and st["angle_source"] == "external_angle"
        cmd_q.put({"cmd": "set_params", "name": "smc", "params": RIG_2351})
        cmd_q.put({"cmd": "set_model", "params": {"Fmax": 4.0}})
        cmd_q.put({"cmd": "ref", "deg": 80, "mode": "const", "amp_deg": 5, "period_s": 8, "bandwidth": 2})
        cmd_q.put({"cmd": "arm"})
        wait(lambda k, d: k == "status" and d["state"] == "ARMED", 6)
        st = last["status"]
        assert all(close(float(st["controllers"]["smc"]["gains"][k]), float(v)) if not isinstance(v, str)
                   else st["controllers"]["smc"]["gains"][k] == v for k, v in RIG_2351.items())
        assert st["model"]["Fmax"] == 4.0 and st["ref"]["deg"] == 80 and st["ref"]["bandwidth"] == 2
        cmd_q.put({"cmd": "start"})
        wait(lambda k, d: k == "sample" and d["state"] == "RUNNING" and abs(d["theta"] - 80) < 1.0
             and abs(d["r"] - 80) < 0.2, 40)
        cmd_q.put({"cmd": "disarm"})
        wait(lambda k, d: k == "status" and d["state"] == "DISARMED", 3)
    finally:
        core.close()
    assert core.proc.returncode == 0
