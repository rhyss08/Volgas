"""Firmware update for the ODESC (wheelbase motor board) over CAN, through the hub.

The ODESC must already have the Volgas CAN bootloader (odesc_bootloader/, installed once over its USB
with odesc-full.bin). The PC sends the ODrive image (odesc-app.bin, linked at 0x08008000) to the hub
over USB serial in 240-byte blocks; the hub restarts ODrive into the bootloader and passes each block
on over CAN, answering with the offset the bootloader wants next. A cut-off update leaves the
bootloader waiting, so it can simply be run again. ODrive's settings (flash sectors 10/11) are kept.

Volgas's dash bridge holds the hub's port while Volgas runs, so close Volgas before updating.
Don't turn the wheel during the update: the motor board's protection isn't running then.

Usage: python volgas_odesc_update.py <odesc-app.bin> [--port COMx]
"""
import argparse
import struct
import sys
import time

import serial

from volgas_wheel_ota import Hub, OtaError, build_frame, find_hub_port

USB_ODESC_BEGIN, USB_ODESC_DATA, USB_ODESC_END, USB_ODESC_ABORT = 0x4A, 0x4B, 0x4C, 0x4D   # PC -> hub
USB_ODESC_ACK = 0x55                                                                      # hub -> PC
BLOCK = 240
APP_MAX = 0x080C0000 - 0x08008000

BL_OK, BL_BAD_ARG, BL_ERASE_FAILED, BL_WRITE_FAILED, BL_CRC_FAILED, BL_WRONG_OFFSET, BL_NOT_BEGUN = range(7)
UPD_NO_BOOTLOADER, UPD_NO_ANSWER = 0x80, 0x81
STATUS_TEXT = {
    BL_BAD_ARG: "the bootloader refused the request (image size?)",
    BL_ERASE_FAILED: "the ODESC couldn't erase its flash",
    BL_WRITE_FAILED: "the ODESC couldn't write its flash",
    BL_CRC_FAILED: "the firmware arrived damaged (CRC check failed)",
    BL_NOT_BEGUN: "the bootloader lost track of the update",
    UPD_NO_BOOTLOADER: "the ODESC didn't start its bootloader (is the bootloader installed, the ODESC powered and "
                       "the CAN cable in?)",
    UPD_NO_ANSWER: "the ODESC's bootloader stopped answering on CAN",
}


class OdescUpdateError(Exception):
    pass


def stm32_crc(data):
    """The STM32 CRC unit: CRC-32 poly 0x04C11DB7, init 0xFFFFFFFF, no reflection, little-endian words."""
    crc = 0xFFFFFFFF
    for (w,) in struct.iter_unpack("<I", data):
        crc ^= w
        for _ in range(32):
            crc = ((crc << 1) ^ 0x04C11DB7) & 0xFFFFFFFF if crc & 0x80000000 else (crc << 1) & 0xFFFFFFFF
    return crc


def check_image(image):
    if len(image) % 8:
        image += b"\xFF" * (-len(image) % 8)
    if not 8 <= len(image) <= APP_MAX:
        raise OdescUpdateError(f"the image is {len(image)} bytes; it must fit in {APP_MAX}")
    sp, reset = struct.unpack("<II", image[:8])
    if not 0x20000000 <= sp <= 0x20020000 or not 0x08008000 <= reset < 0x080C0000:
        raise OdescUpdateError("this isn't an ODrive image linked for the bootloader (0x08008000) - "
                               "use odesc-app.bin from odesc_bootloader/build")
    return image


def _ack(hub, msg_type, payload=b"", timeout=1.0, tries=3):
    """Send one update command until the hub answers; returns (status, next_offset)."""
    for _ in range(tries):
        p = hub.request(msg_type, payload, USB_ODESC_ACK, timeout)
        if p is not None and len(p) >= 6 and p[0] == msg_type:
            return p[1], struct.unpack("<I", p[2:6])[0]
    raise OdescUpdateError("the hub stopped answering")


def update_odesc(image, port=None, progress=lambda done, total: None, log=print, hub=None):
    image = check_image(image)
    own = hub is None
    if own:
        port = port or find_hub_port()
        if not port:
            raise OdescUpdateError("no hub found (is Volgas closed? it holds the hub's port)")
        hub = Hub(port)
    try:
        crc = stm32_crc(image)
        log(f"ODrive image {len(image)} bytes, crc {crc:08X}; starting the bootloader and erasing...")
        st, _ = _ack(hub, USB_ODESC_BEGIN, struct.pack("<II", len(image), crc), timeout=45, tries=1)
        if st != BL_OK:
            raise OdescUpdateError(STATUS_TEXT.get(st, f"the update didn't start (status {st})"))

        offset, started, last_report = 0, time.monotonic(), 0.0
        while offset < len(image):
            # the hub retries a block on CAN for up to ~1.2 s before answering
            st, nxt = _ack(hub, USB_ODESC_DATA, struct.pack("<I", offset) + image[offset:offset + BLOCK], timeout=2.0)
            if st not in (BL_OK, BL_WRONG_OFFSET):
                raise OdescUpdateError(STATUS_TEXT.get(st, f"the ODESC stopped the update (status {st})"))
            if nxt <= offset and st != BL_OK:
                raise OdescUpdateError(f"the ODESC wants offset {nxt}, not {offset}")
            offset = nxt
            progress(offset, len(image))
            if time.monotonic() - last_report > 2:
                log(f"  {offset * 100 // len(image)}%  ({offset} / {len(image)} bytes)")
                last_report = time.monotonic()
        log(f"sent in {time.monotonic() - started:.1f} s; checking...")

        st, _ = _ack(hub, USB_ODESC_END, timeout=5, tries=1)
        if st != BL_OK:
            raise OdescUpdateError(STATUS_TEXT.get(st, f"the ODESC rejected the firmware (status {st})"))
        log("done: ODrive is starting (the hub will find and calibrate it again)")
    except Exception:
        try:
            hub.ser.write(build_frame(USB_ODESC_ABORT))
        except (serial.SerialException, OSError, AttributeError):
            pass
        raise
    finally:
        if own:
            hub.close()


def main():
    ap = argparse.ArgumentParser(description="Update the ODESC's ODrive firmware over CAN through the hub.")
    ap.add_argument("image", help="odesc-app.bin from odesc_bootloader/build")
    ap.add_argument("--port", help="the hub's COM port (found automatically if left out)")
    args = ap.parse_args()
    with open(args.image, "rb") as f:
        image = f.read()
    try:
        update_odesc(image, args.port)
    except (OdescUpdateError, OtaError, serial.SerialException, OSError) as e:
        sys.exit(f"update failed: {e}")


if __name__ == "__main__":
    main()
