import hashlib
import os
import random
import re
import struct

import pytest

import volgas_dash_bridge as bridge_mod
import volgas_hub_update as upd
import volgas_wheel_ota as ota

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")


def read(*parts):
    with open(os.path.join(ROOT, *parts), encoding="utf-8") as f:
        return f.read()


def test_usb_ids_match_the_hub_firmware():
    ino = {n: int(v, 16) for n, v in re.findall(r"#define (USB_HUB_OTA_\w+)\s+(0x[0-9A-Fa-f]+)", read("hub_s3", "hub_s3.ino"))}
    for name in ("USB_HUB_OTA_BEGIN", "USB_HUB_OTA_DATA", "USB_HUB_OTA_END", "USB_HUB_OTA_ABORT", "USB_HUB_OTA_ACK"):
        assert ino[name] == getattr(upd, name), name


def test_status_codes_match_the_hub_firmware():
    enum = re.search(r"enum : uint8_t \{([^}]*)\}", read("hub_s3", "hub_ota.h")).group(1)
    codes = {n: int(v) for n, v in re.findall(r"(\w+) = (\d+)", enum)}
    for name in ("OK", "BEGIN_FAILED", "WRITE_FAILED", "VERIFY_FAILED", "NOT_STARTED", "DONE"):
        assert codes[name] == getattr(upd, name), name


def test_only_esp32_images_that_fit():
    with pytest.raises(upd.HubUpdateError):
        upd.check_image(b"\x00" * 4096)
    with pytest.raises(upd.HubUpdateError):
        upd.check_image(b"\xE9" + b"\x00" * upd.SLOT_SIZE)
    assert upd.check_image(b"\xE9" + b"\x00" * 4095)


class FakeSer:
    def write(self, data):
        pass


class FakeHub:
    """The hub as the PC sees it during its own update; drops some answers after acting on them."""

    def __init__(self, drop=0.0):
        self.ser = FakeSer()
        self.written = None
        self.next = 0
        self.md5 = None
        self.drop = drop
        self.rng = random.Random(2)

    def wheel_status(self):
        return {"linked": True, "fw": 0x0504, "hub_fw": 0x0100}

    def close(self):
        pass

    def request(self, msg_type, payload, want, timeout):
        assert want == upd.USB_HUB_OTA_ACK
        if msg_type == upd.USB_HUB_OTA_BEGIN:
            size = struct.unpack("<I", payload[:4])[0]
            self.md5 = payload[4:].decode()
            self.written, self.next, st = bytearray(size), 0, upd.OK
        elif msg_type == upd.USB_HUB_OTA_DATA:
            off = struct.unpack("<I", payload[:4])[0]
            if off == self.next:
                self.written[off:off + len(payload) - 4] = payload[4:]
                self.next += len(payload) - 4
            st = upd.OK
        elif msg_type == upd.USB_HUB_OTA_END:
            ok = self.next == len(self.written) and hashlib.md5(bytes(self.written)).hexdigest() == self.md5
            st = upd.DONE if ok else upd.VERIFY_FAILED
        else:
            st = upd.OK
        if msg_type == upd.USB_HUB_OTA_DATA and self.rng.random() < self.drop:
            return None
        return bytes([msg_type, st]) + struct.pack("<I", self.next)


@pytest.mark.parametrize("drop", [0.0, 0.2])
def test_an_update_arrives_whole_even_with_lost_answers(monkeypatch, drop):
    hub = FakeHub(drop)
    monkeypatch.setattr(upd, "Hub", lambda port: hub)
    monkeypatch.setattr(upd, "_hub_version", lambda port, timeout: 0x0101)
    monkeypatch.setattr(upd.time, "sleep", lambda s: None)
    image = b"\xE9" + bytes(random.Random(3).randrange(256) for _ in range(5000))
    seen = []
    assert upd.update_hub(image, port="COM9", progress=lambda d, t: seen.append(d), log=lambda m: None) == \
        (0x0100, 0x0101)
    assert bytes(hub.written) == image and seen[-1] == len(image)


def test_versions_reported_by_the_hub():
    br = bridge_mod.DashBridge()
    status = struct.pack("<BBHBbII", 1, 1, 0x0506, 12, -50, 0, 0) + struct.pack("<H", 0x0100)
    br._on_hub_frame(ota.USB_WHEEL_STATUS, status)
    assert br.hub_status[1]["hub_fw"] == 0x0100
    br._on_hub_frame(ota.USB_WHEEL_STATUS, status[:14])   # an older hub
    assert br.hub_status[1]["hub_fw"] == 0
    feel = struct.pack(bridge_mod.HUB_WB_FEEL_FMT, 0, 0, 0, 0, 0, 0, 0)
    values = struct.pack(bridge_mod.HUB_WB_STATUS_FMT, 900, 100, 0, 150, 1, 2, 0, 0.0, 0.0, 8, 0, 0, 0, 0, 0)
    br._on_hub_frame(ota.USB_WB_STATUS, values + struct.pack("<H", 1000) + feel + struct.pack("<hhH", 400, -32768, 0x0100))
    assert br.hub_wheelbase[1]["odesc_fw"] == 0x0100
