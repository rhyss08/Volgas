import os
import random
import re
import struct

import pytest

import volgas_odesc_update as upd

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")


def read(*parts):
    with open(os.path.join(ROOT, *parts), encoding="utf-8") as f:
        return f.read()


def test_usb_ids_match_the_hub_firmware():
    ino = {n: int(v, 16) for n, v in re.findall(r"#define (USB_ODESC_\w+)\s+(0x[0-9A-Fa-f]+)", read("hub_s3", "hub_s3.ino"))}
    for name in ("USB_ODESC_BEGIN", "USB_ODESC_DATA", "USB_ODESC_END", "USB_ODESC_ABORT", "USB_ODESC_ACK"):
        assert ino[name] == getattr(upd, name), name


def test_bootloader_protocol_copies_match():
    assert read("hub_s3", "odesc_boot_protocol.h") == read("odesc_bootloader", "odesc_boot_protocol.h")


def test_status_codes_match_the_protocol():
    h = {n: int(v) for n, v in re.findall(r"#define (BL_\w+) (\d+)\b", read("odesc_bootloader", "odesc_boot_protocol.h"))}
    for name in ("BL_OK", "BL_BAD_ARG", "BL_ERASE_FAILED", "BL_WRITE_FAILED", "BL_CRC_FAILED", "BL_WRONG_OFFSET",
                 "BL_NOT_BEGUN"):
        assert h[name] == getattr(upd, name), name
    assert upd.BLOCK <= h["BL_BLOCK_MAX"] and upd.BLOCK % 8 == 0


def test_crc_known_value():
    # CRC-32/MPEG-2 of one little-endian word 0x00000000 (what the STM32 CRC unit gives)
    assert upd.stm32_crc(b"\x00\x00\x00\x00") == 0xC704DD7B


class FakeSer:
    def write(self, data):
        pass


class FakeHub:
    """The hub + bootloader as the PC sees them; drops some answers after acting on them."""

    def __init__(self, drop=0.0):
        self.ser = FakeSer()
        self.flash = None
        self.next = 0
        self.crc = None
        self.valid = False
        self.drop = drop
        self.rng = random.Random(1)

    def request(self, msg_type, payload, want, timeout):
        assert want == upd.USB_ODESC_ACK
        if msg_type == upd.USB_ODESC_BEGIN:
            size, self.crc = struct.unpack("<II", payload)
            self.flash = bytearray(b"\xFF" * size)
            self.next, st = 0, upd.BL_OK
        elif msg_type == upd.USB_ODESC_DATA:
            off = struct.unpack("<I", payload[:4])[0]
            data = payload[4:]
            if off == self.next:
                self.flash[off:off + len(data)] = data
                self.next += len(data)
                st = upd.BL_OK
            elif off + len(data) == self.next and self.flash[off:off + len(data)] == data:
                st = upd.BL_OK
            else:
                st = upd.BL_WRONG_OFFSET
        elif msg_type == upd.USB_ODESC_END:
            self.valid = self.next == len(self.flash) and upd.stm32_crc(bytes(self.flash)) == self.crc
            st = upd.BL_OK if self.valid else upd.BL_CRC_FAILED
        else:
            st = upd.BL_OK
        if msg_type == upd.USB_ODESC_DATA and self.rng.random() < self.drop:
            return None
        return bytes([msg_type, st]) + struct.pack("<I", self.next)


def image(n=5000):
    rng = random.Random(7)
    body = bytes(rng.randrange(256) for _ in range(n - 8))
    return struct.pack("<II", 0x20020000, 0x080081C1) + body


def test_update_completes_with_lost_answers():
    hub = FakeHub(drop=0.2)
    img = image()
    upd.update_odesc(img, hub=hub, log=lambda *a: None)
    assert hub.valid
    assert bytes(hub.flash) == upd.check_image(img)


def test_rejects_an_image_not_linked_for_the_bootloader():
    bad = struct.pack("<II", 0x20020000, 0x080001C1) + b"\x00" * 64
    with pytest.raises(upd.OdescUpdateError):
        upd.update_odesc(bad, hub=FakeHub(), log=lambda *a: None)
