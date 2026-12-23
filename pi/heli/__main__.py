"""Command line entry point.

  python -m heli gui  [--sim] [-c config/local.yaml]       web GUI on http://<pi>:8080
  python -m heli gui  --core c [--sim] [-c ...]             same GUI, control loop in C (pi_c/build/heli_ctl)
  python -m heli run  [--sim] [-c ...] --ctrl smc --deg 80 --seconds 20 [--mode square --amp 8]
                                                             headless experiment -> logs/*.csv
  python -m heli monitor [-c ...]                            print raw packets (wiring check)
"""
from __future__ import annotations

import argparse
import math
import sys
import time

from .config import load_config


def _common(p):
    p.add_argument("-c", "--config", help="YAML override file (e.g. config/local.yaml)")
    p.add_argument("--sim", action="store_true", help="use the simulated plant instead of the STM32")
    p.add_argument("--port", help="serial port override")


def cmd_gui(a, cfg):
    from .gui.server import serve
    serve(cfg, a.sim, a.core)


def cmd_run(a, cfg):
    from .plant import SerialPlant, SimPlant
    from .runtime import ARMED, ARMING, FAULT, ControlLoop
    if a.sim and a.fast:
        cfg["sim"]["realtime"] = False
    plant = SimPlant(cfg) if a.sim else SerialPlant(cfg["link"]["port"], cfg["link"]["baud"])
    loop = ControlLoop(cfg, plant)
    loop.handle({"cmd": "select", "name": a.ctrl})
    loop.handle({"cmd": "ref", "deg": a.deg, "mode": a.mode, "amp_deg": a.amp, "period_s": a.period})
    try:
        # wait for the gyro bias (rig still) and the first angle: with imu_processing
        # external_angle the bias is ready at once, but arm needs a STATE packet first
        while not loop.sensors.bias_ready or loop.est.theta is None:
            loop.step()
        loop.handle({"cmd": "arm"})
        if loop.state != ARMING:
            raise SystemExit(loop.messages[-1] if loop.messages else "arm refused")
        while loop.state != ARMED:
            loop.step()
            if loop.state == FAULT:
                raise SystemExit(loop.fault_msg)
        loop.handle({"cmd": "start"})
        t_end = loop.t + a.seconds
        last = 0
        while loop.t < t_end and loop.state != FAULT:
            loop.step()
            if loop.t - last >= 1.0:
                last = loop.t
                print(f"t={loop.t:6.2f}  theta={math.degrees(loop.est.theta):7.2f}  "
                      f"r={math.degrees(loop.ref.r):7.2f}  u={loop.u:5.3f}  "
                      f"s={loop.diag.get('s', float('nan')):8.3f}")
        path = loop.log.path
    finally:
        loop.handle({"cmd": "disarm"})
        for _ in range(5):
            loop.step()
        loop.close()
    print("fault:", loop.fault_msg) if loop.fault_msg else None
    print("log:", path)


def cmd_monitor(a, cfg):
    from . import protocol as P
    from .plant import SerialPlant
    plant = SerialPlant(cfg["link"]["port"], cfg["link"]["baud"])
    seq = 0
    t_last = time.time()
    try:
        while True:
            pkt = plant.read_state(0.5)
            seq += 1
            plant.send_command(P.CommandPacket(seq, cfg["esc"]["us_off"], 0))  # disarmed keep-alive
            if pkt is None:
                print("no packet (check wiring / baud / firmware)")
                continue
            if time.time() - t_last > 0.2:
                t_last = time.time()
                print(f"seq={pkt.seq:5d} t_us={pkt.t_us:10d} pot={pkt.pot_raw:5d} gyro={pkt.gyro} "
                      f"accel={pkt.accel} esc={pkt.esc_us} flags=0x{pkt.flags:02x} crc_err={plant.crc_errors}")
    except KeyboardInterrupt:
        pass


def main(argv=None):
    ap = argparse.ArgumentParser(prog="python -m heli")
    sub = ap.add_subparsers(dest="cmd", required=True)
    g = sub.add_parser("gui")
    _common(g)
    g.add_argument("--core", choices=["python", "c"], default="python",
                   help="c: run the control loop in the C program pi_c/build/heli_ctl (build it with make -C pi_c)")
    r = sub.add_parser("run")
    _common(r)
    r.add_argument("--ctrl", default="smc")
    r.add_argument("--deg", type=float, default=70.0)
    r.add_argument("--mode", default="const", choices=["const", "square", "sine"])
    r.add_argument("--amp", type=float, default=5.0)
    r.add_argument("--period", type=float, default=8.0)
    r.add_argument("--seconds", type=float, default=20.0)
    r.add_argument("--fast", action="store_true", help="(sim) run faster than real time")
    m = sub.add_parser("monitor")
    _common(m)
    a = ap.parse_args(argv)
    cfg = load_config(a.config)
    if getattr(a, "port", None):
        cfg["link"]["port"] = a.port
    {"gui": cmd_gui, "run": cmd_run, "monitor": cmd_monitor}[a.cmd](a, cfg)


if __name__ == "__main__":
    sys.exit(main())
