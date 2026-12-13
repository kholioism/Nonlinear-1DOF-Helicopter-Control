import os, sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from heli import linkcheck


def test_missing_port_says_enable_uart(tmp_path):
    w = linkcheck.preflight(str(tmp_path / "serial0"), cmdline="")
    assert len(w) == 1 and "enable_uart" in w[0]


def test_mini_uart_and_serial_console_are_flagged(tmp_path):
    (tmp_path / "ttyS0").write_bytes(b"")
    link = tmp_path / "serial0"
    os.symlink(tmp_path / "ttyS0", link)
    w = linkcheck.preflight(str(link), cmdline="console=tty1 console=ttyS0,115200 root=/dev/mmcblk0p2")
    assert any("mini UART" in x for x in w)
    assert any("serial console" in x for x in w)


def test_clean_setup_has_no_warnings(tmp_path):
    (tmp_path / "ttyAMA0").write_bytes(b"")
    link = tmp_path / "serial0"
    os.symlink(tmp_path / "ttyAMA0", link)
    assert linkcheck.preflight(str(link), cmdline="console=tty1 root=/dev/mmcblk0p2") == []


def test_no_packet_hint_tells_silence_from_garbage():
    assert "nothing received" in linkcheck.no_packet_hint(0, 0)
    assert "bad frames" in linkcheck.no_packet_hint(1500, 24)
    assert "no frame end" in linkcheck.no_packet_hint(40, 0)
