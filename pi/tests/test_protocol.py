import os, random, sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from heli import protocol as P


def test_cobs_roundtrip_random():
    rng = random.Random(0)
    for n in list(range(0, 300)) + [253, 254, 255, 508]:
        data = bytes(rng.choice([0, 0, 1, 7, 255, rng.randrange(256)]) for _ in range(n))
        enc = P.cobs_encode(data)
        assert 0 not in enc
        assert P.cobs_decode(enc) == data


def test_crc_known_vector():
    assert P.crc16(b"123456789") == 0x29B1  # CRC-16/CCITT-FALSE


def test_state_and_command_frames():
    st = P.StatePacket(65535, 4294967295, 0, (-32768, 0, 32767), (1, -1, 0), 1500, 0x15, 42)
    cm = P.CommandPacket(7, 1234, P.CF_ARM)
    r = P.FrameReader()
    stream = P.encode_frame(st.pack()) + b"\x13\x37\x00" + P.encode_frame(cm.pack())  # junk frame in between
    out = []
    for i in range(0, len(stream), 3):
        out += r.feed(stream[i:i + 3])
    assert out[0] == st and out[-1] == cm
    assert r.errors == 1  # the junk frame


def test_corrupt_frame_rejected():
    f = bytearray(P.encode_frame(P.CommandPacket(1, 1500, 1).pack()))
    f[3] ^= 0x40
    assert P.FrameReader().feed(bytes(f)) == []
