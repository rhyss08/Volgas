import sys
import types

import volgas_hub_hid as hh
from volgas_wheel_ota import FrameReader, build_frame


class FakeDevice:
    def __init__(self):
        self.written = []
        self.incoming = []
        self.opened = None
        self.closed = False

    def open_path(self, path):
        self.opened = path

    def set_nonblocking(self, on):
        pass

    def read(self, n):
        return self.incoming.pop(0) if self.incoming else []

    def write(self, data):
        assert len(data) == 64
        self.written.append(data)
        return len(data)

    def close(self):
        self.closed = True


def fake_hid(monkeypatch, entries=()):
    dev = FakeDevice()
    mod = types.SimpleNamespace(device=lambda: dev, enumerate=lambda vid, pid: list(entries))
    monkeypatch.setitem(sys.modules, "hid", mod)
    return dev


def test_finds_only_the_hubs_vendor_part(monkeypatch):
    fake_hid(monkeypatch, [{"usage_page": 1, "path": b"joystick"}])
    assert hh.find_hub_hid() is None
    fake_hid(monkeypatch, [{"usage_page": 1, "path": b"joystick"}, {"usage_page": 0xFF00, "path": b"\\\\?\\hid#col02"}])
    port = hh.find_hub_hid()
    assert hh.is_hid_port(port) and not hh.is_hid_port("COM9")
    dev = fake_hid(monkeypatch)
    hh.HubHidPort(port)
    assert dev.opened == b"\\\\?\\hid#col02"


def test_a_long_frame_goes_out_in_reports_of_62_bytes(monkeypatch):
    dev = fake_hid(monkeypatch)
    port = hh.HubHidPort(hh.HID_PREFIX + "x")
    frame = build_frame(0x4B, bytes(range(200)))
    port.write(frame)
    assert [r[0] for r in dev.written] == [hh.OUT_ID] * 4
    assert [r[1] for r in dev.written] == [62, 62, 62, len(frame) - 186]
    assert b"".join(bytes(r[2:2 + r[1]]) for r in dev.written) == frame


def test_reports_from_the_hub_join_back_into_frames(monkeypatch):
    dev = fake_hid(monkeypatch)
    port = hh.HubHidPort(hh.HID_PREFIX + "x")
    frame = build_frame(0x54, bytes(range(48)))
    dev.incoming = [[hh.IN_ID, 30] + list(frame[:30]) + [0] * 32,
                    [1, 0, 0, 0, 0, 0, 0],                               # a steering report: not ours
                    [hh.IN_ID, len(frame) - 30] + list(frame[30:]) + [0] * 40]
    assert port.in_waiting == len(frame)
    assert FrameReader().feed(port.read(port.in_waiting)) == [(0x54, bytes(range(48)))]
    assert port.read(10) == b""


def test_reset_drops_what_arrived(monkeypatch):
    dev = fake_hid(monkeypatch)
    port = hh.HubHidPort(hh.HID_PREFIX + "x")
    dev.incoming = [[hh.IN_ID, 3, 1, 2, 3]]
    port.reset_input_buffer()
    assert port.in_waiting == 0
    port.close()
    assert dev.closed
