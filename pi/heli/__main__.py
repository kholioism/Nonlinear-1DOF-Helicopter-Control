"""Command line entry point.

  python -m heli gui  [--sim] [-c config/local.yaml]       web GUI on http://<pi>:8080
  python -m heli run  [--sim] [-c ...] --ctrl smc --deg 80 --seconds 20 [--mode square --amp 8]
                                                             headless experiment -> logs/*.csv
  python -m heli monitor [-c ...] [--raw]                    print packets (wiring check); --raw = hex bytes
  python -m heli loopback [-c ...]                           Pi UART self-test, pin 8 jumpered to pin 10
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
    serve(cfg, a.sim)


def cmd_run(a, cfg):
    from .plant import SerialPlant, SimPlant
    from .runtime import ARMED, FAULT, ControlLoop
    if a.sim and a.fast:
        cfg["sim"]["realtime"] = False
    plant = SimPlant(cfg) if a.sim else SerialPlant(cfg["link"]["port"], cfg["link"]["baud"])
    loop = ControlLoop(cfg, plant)
    loop.handle({"cmd": "select", "name": a.ctrl})
    loop.handle({"cmd": "ref", "deg": a.deg, "mode": a.mode, "amp_deg": a.amp, "period_s": a.period})
    try:
        while not loop.sensors.bias_ready:       # gyro bias, rig still
            loop.step()
        loop.handle({"cmd": "arm"})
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
    from . import linkcheck
    from . import protocol as P
    from .plant import SerialPlant
    port, baud = cfg["link"]["port"], cfg["link"]["baud"]
    print(f"port {port} at {baud} baud")
    for w in linkcheck.preflight(port):
        print("WARNING:", w)
    if a.raw:
        linkcheck.raw_dump(port, baud)
        return
    plant = SerialPlant(port, baud)
    seq = 0
    t_last = time.time()
    n_pkt, last_seq = 0, None
    echo_mark = None
    bytes_mark, err_mark = 0, 0
    try:
        while True:
            pkt = plant.read_state(0.5)
            seq += 1
            plant.send_command(P.CommandPacket(seq, cfg["esc"]["us_off"], 0))  # disarmed keep-alive
            if pkt is None:
                print("no packet in 0.5 s: " + linkcheck.no_packet_hint(plant.rx_bytes - bytes_mark,
                                                                          plant.crc_errors - err_mark))
                bytes_mark, err_mark = plant.rx_bytes, plant.crc_errors
                continue
            # count STM32 ticks from its own sequence number (the reader keeps only the newest packet)
            n_pkt += 1 if last_seq is None else (pkt.seq - last_seq) & 0xFFFF
            last_seq = pkt.seq
            if time.time() - t_last > 0.2:
                rate = n_pkt / (time.time() - t_last)
                t_last = time.time()
                n_pkt = 0
                bytes_mark, err_mark = plant.rx_bytes, plant.crc_errors
                # the STM32 echoes the seq of the last command it decoded: it must keep changing
                deaf = echo_mark is not None and pkt.cmd_seq_echo == echo_mark
                echo_mark = pkt.cmd_seq_echo
                print(f"{rate:5.0f} pkt/s seq={pkt.seq:5d} t_us={pkt.t_us:10d} pot={pkt.pot_raw:5d} gyro={pkt.gyro} "
                      f"accel={pkt.accel} esc={pkt.esc_us} flags=0x{pkt.flags:02x} crc_err={plant.crc_errors} "
                      f"echo={pkt.cmd_seq_echo}"
                      + ("  <- STM32 is not receiving commands: Pi pin 8 (TXD) -> PA10" if deaf else ""))
    except KeyboardInterrupt:
        pass
    finally:
        plant.close()


def cmd_loopback(a, cfg):
    from . import linkcheck
    ok = linkcheck.loopback(cfg["link"]["port"], cfg["link"]["baud"])
    return 0 if ok else 1


def main(argv=None):
    ap = argparse.ArgumentParser(prog="python -m heli")
    sub = ap.add_subparsers(dest="cmd", required=True)
    g = sub.add_parser("gui")
    _common(g)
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
    m.add_argument("--raw", action="store_true", help="print the received bytes in hex, no decoding")
    lb = sub.add_parser("loopback", help="Pi UART self-test: unplug the STM32, jumper pin 8 to pin 10")
    _common(lb)
    a = ap.parse_args(argv)
    cfg = load_config(a.config)
    if getattr(a, "port", None):
        cfg["link"]["port"] = a.port
    return {"gui": cmd_gui, "run": cmd_run, "monitor": cmd_monitor, "loopback": cmd_loopback}[a.cmd](a, cfg)


if __name__ == "__main__":
    sys.exit(main())
