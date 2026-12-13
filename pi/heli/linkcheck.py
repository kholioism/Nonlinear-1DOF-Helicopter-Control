"""Serial link diagnostics for `python -m heli monitor` and `python -m heli loopback`.

Everything here only reads the system state and the port; nothing is changed.
"""
from __future__ import annotations

import os
import re
import subprocess
import time


def preflight(port: str, cmdline: str | None = None) -> list[str]:
    """Warnings about the Pi's serial setup that stop packets from arriving."""
    warns = []
    if not os.path.exists(port):
        return [f"{port} does not exist: enable the UART (raspi-config -> Interface -> Serial Port: "
                "login shell No, hardware Yes; enable_uart=1 in /boot/firmware/config.txt) and reboot"]
    real = os.path.realpath(port)
    dev = os.path.basename(real)
    if dev == "ttyS0":
        warns.append(f"{port} -> {real} is the mini UART. It works, but its baud rate follows the CPU clock: "
                     "add dtoverlay=disable-bt to /boot/firmware/config.txt, "
                     "run sudo systemctl disable hciuart, and reboot")
    if cmdline is None:
        try:
            with open("/proc/cmdline") as f:
                cmdline = f.read()
        except OSError:
            cmdline = ""
    names = {os.path.basename(port), dev, "serial0"}
    for m in re.finditer(r"console=([^,\s]+)", cmdline):
        if m.group(1) in names:
            warns.append(f"the Linux serial console is on {m.group(1)} and reads the STM32's bytes: "
                         "raspi-config -> Interface -> Serial Port -> login shell No, then reboot")
            break
    try:
        r = subprocess.run(["systemctl", "is-active", f"serial-getty@{dev}.service"],
                           capture_output=True, text=True, timeout=2)
        if r.stdout.strip() == "active":
            warns.append(f"a login prompt (serial-getty@{dev}) is running on the port: "
                         f"sudo systemctl disable --now serial-getty@{dev}.service")
    except (OSError, subprocess.SubprocessError):
        pass
    if not os.access(real, os.R_OK | os.W_OK):
        warns.append(f"no read/write permission on {real}: sudo usermod -aG dialout $USER, "
                     "log out and in again (or run with sudo)")
    return warns


def no_packet_hint(nbytes: int, nbad: int) -> str:
    """What 'no valid packet in the window' means, given what did arrive."""
    if nbytes == 0:
        return ("nothing received. The STM32 sends nothing for ~6 s after reset (IMU calibration); "
                "after that check: firmware from this repo flashed and running (PC13 LED blinks once a "
                "second), BOOT0 jumper at 0, STM32 PA9 -> Pi pin 10, GND to GND, serial console off")
    if nbad:
        return (f"{nbytes} bytes but {nbad} bad frames: baud mismatch (UART_BAUD in main.c vs link.baud), "
                "a different firmware, or noise. Look at the bytes with: python -m heli monitor --raw")
    return (f"{nbytes} bytes but no frame end (0x00) yet: wrong firmware or baud. "
            "Look at the bytes with: python -m heli monitor --raw")


def raw_dump(port: str, baud: int, period: float = 0.5) -> None:
    """Print every byte that arrives, in hex, without decoding. Ctrl+C to stop."""
    import serial
    ser = serial.Serial(port, baud, timeout=period)
    ser.reset_input_buffer()
    print(f"raw bytes from {port} at {baud} baud, one line per {period:g} s (Ctrl+C to stop). "
          f"A healthy STM32 gives about {round(3100 * period)} B per line: 31-byte frames, "
          "each ending in 00, with 01 as the second byte.")
    try:
        while True:
            t0 = time.monotonic()
            data = bytearray()
            while time.monotonic() - t0 < period:
                data += ser.read(max(1, ser.in_waiting))
            shown = data[:96].hex(" ")
            more = f" ... (+{len(data) - 96})" if len(data) > 96 else ""
            print(f"{len(data):5d} B  {shown}{more}" if data else "    0 B  (nothing)")
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()


def loopback(port: str, baud: int) -> bool:
    """With Pi pin 8 (TXD) jumpered to pin 10 (RXD) and the STM32 unplugged, bytes must come back."""
    import serial
    for w in preflight(port):
        print("WARNING:", w)
    ser = serial.Serial(port, baud, timeout=0.5)
    try:
        ser.reset_input_buffer()
        pattern = bytes(range(1, 256)) + b"\x00heli-loopback\x00"
        ser.write(pattern)
        got = bytearray()
        deadline = time.monotonic() + 1.0
        while len(got) < len(pattern) and time.monotonic() < deadline:
            got += ser.read(len(pattern) - len(got))
    finally:
        ser.close()
    if bytes(got) == pattern:
        print(f"PASS: {len(pattern)} bytes came back unchanged. The Pi's UART and {port} work; "
              "if monitor still gets nothing, the problem is on the STM32 side or its wires.")
        return True
    if not got:
        print("FAIL: nothing came back. Check the jumper is on pin 8 and pin 10, then the UART setup "
              "(warnings above): enable_uart=1, serial console off, /dev/serial0 present.")
    else:
        print(f"FAIL: sent {len(pattern)} bytes, got {len(got)} back, "
              f"{sum(a != b for a, b in zip(pattern, got))} different. Something else is reading or "
              "writing the port (serial console / getty), or the jumper is loose.")
    return False
