"""Pi <-> STM32 binary protocol.

Frame on the wire:  COBS( type | payload | crc16_le )  0x00
  * COBS removes every 0x00 from the frame, so 0x00 is a reliable delimiter.
  * CRC16-CCITT (poly 0x1021, init 0xFFFF) over type+payload, little-endian.
  * All multi-byte fields are little-endian (native on both Cortex-M3 and ARM Linux).

Must stay byte-identical to firmware/include/protocol.h.  See docs/protocol.md.
"""
from __future__ import annotations

import struct
from dataclasses import dataclass

# ---------------------------------------------------------------- message types
MSG_STATE = 0x01    # STM32 -> Pi, every control tick (100 Hz)
MSG_COMMAND = 0x02  # Pi -> STM32, one reply per state packet

# STATE flags (STM32 -> Pi)
SF_ARMED = 1 << 0
SF_WATCHDOG = 1 << 1      # no valid command for WATCHDOG_MS -> motor cut, latched
SF_IMU_OK = 1 << 2
SF_ANGLE_LIMIT = 1 << 3   # angle outside firmware hard limits, or IMU lost while armed -> motor cut, latched
SF_ARMING = 1 << 4        # ESC arming sequence in progress
SF_KEY_STOP = 1 << 5      # '*' pressed on the rig keypad -> motor cut, latched
SF_GYRO_ONLY = 1 << 6     # STM32 motor-aware fusion is running on the gyro alone

# COMMAND flags (Pi -> STM32)
CF_ARM = 1 << 0           # keep high to stay armed; low = disarm immediately
CF_CLEAR_FAULT = 1 << 1   # clears latched watchdog / angle-limit / keypad-stop faults

_STATE_FMT = "<BHIH3h3hHBH"   # type seq t_us pot gyro[3] accel[3] esc_us flags cmd_seq_echo
_CMD_FMT = "<BHHB"            # type seq esc_us flags
STATE_LEN = struct.calcsize(_STATE_FMT)   # 26
CMD_LEN = struct.calcsize(_CMD_FMT)       # 6


@dataclass
class StatePacket:
    seq: int
    t_us: int
    pot_raw: int  # firmware/src/main.c: keypad setpoint request, 0.01 deg (0 = none)
    gyro: tuple   # main.c: [theta_dot 0.01 deg/s, fusion trust 0..1000, accel clip count]
    accel: tuple  # main.c: [theta 0.01 deg, accel-only theta 0.01 deg, theta_ddot 0.1 deg/s^2]
    esc_us: int   # pulse width actually being output
    flags: int
    cmd_seq_echo: int  # seq of the last valid command received (for round-trip timing)

    def pack(self) -> bytes:
        return struct.pack(_STATE_FMT, MSG_STATE, self.seq & 0xFFFF, self.t_us & 0xFFFFFFFF,
                           self.pot_raw, *self.gyro, *self.accel, self.esc_us, self.flags,
                           self.cmd_seq_echo & 0xFFFF)


@dataclass
class CommandPacket:
    seq: int
    esc_us: int
    flags: int

    def pack(self) -> bytes:
        return struct.pack(_CMD_FMT, MSG_COMMAND, self.seq & 0xFFFF, self.esc_us, self.flags)


# ---------------------------------------------------------------- CRC16-CCITT
def crc16(data: bytes, crc: int = 0xFFFF) -> int:
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else (crc << 1)
            crc &= 0xFFFF
    return crc


# ---------------------------------------------------------------- COBS
def cobs_encode(data: bytes) -> bytes:
    out = bytearray([0])
    code_idx, code = 0, 1
    for b in data:
        if b == 0:
            out[code_idx] = code
            code_idx, code = len(out), 1
            out.append(0)
        else:
            out.append(b)
            code += 1
            if code == 0xFF:
                out[code_idx] = code
                code_idx, code = len(out), 1
                out.append(0)
    out[code_idx] = code
    return bytes(out)


def cobs_decode(data: bytes) -> bytes:
    out = bytearray()
    idx = 0
    n = len(data)
    while idx < n:
        code = data[idx]
        if code == 0:
            raise ValueError("zero byte inside COBS frame")
        idx += 1
        end = idx + code - 1
        if end > n:
            raise ValueError("COBS block overruns frame")
        out += data[idx:end]
        idx = end
        if code != 0xFF and idx < n:
            out.append(0)
    return bytes(out)


# ---------------------------------------------------------------- framing
def encode_frame(body: bytes) -> bytes:
    """body = type+payload; returns COBS frame including the 0x00 delimiter."""
    return cobs_encode(body + struct.pack("<H", crc16(body))) + b"\x00"


def decode_frame(frame: bytes):
    """frame = bytes between delimiters. Returns a packet object or raises ValueError."""
    raw = cobs_decode(frame)
    if len(raw) < 3:
        raise ValueError("frame too short")
    body, crc_rx = raw[:-2], struct.unpack("<H", raw[-2:])[0]
    if crc16(body) != crc_rx:
        raise ValueError("CRC mismatch")
    t = body[0]
    if t == MSG_STATE and len(body) == STATE_LEN:
        f = struct.unpack(_STATE_FMT, body)
        return StatePacket(seq=f[1], t_us=f[2], pot_raw=f[3], gyro=f[4:7], accel=f[7:10],
                           esc_us=f[10], flags=f[11], cmd_seq_echo=f[12])
    if t == MSG_COMMAND and len(body) == CMD_LEN:
        f = struct.unpack(_CMD_FMT, body)
        return CommandPacket(seq=f[1], esc_us=f[2], flags=f[3])
    raise ValueError(f"unknown message type 0x{t:02x} / length {len(body)}")


class FrameReader:
    """Incremental decoder: feed() arbitrary byte chunks, get complete packets back."""

    def __init__(self, max_frame: int = 64):
        self.buf = bytearray()
        self.max_frame = max_frame
        self.errors = 0

    def feed(self, chunk: bytes) -> list:
        packets = []
        for b in chunk:
            if b == 0:
                if self.buf:
                    try:
                        packets.append(decode_frame(bytes(self.buf)))
                    except ValueError:
                        self.errors += 1
                    self.buf.clear()
            else:
                self.buf.append(b)
                if len(self.buf) > self.max_frame:  # lost sync, drop
                    self.buf.clear()
                    self.errors += 1
        return packets
