"""The hub updating its own firmware (hub_s3 hub_ota.h), driven from Volgas.

The PC sends the hub's app image (the .bin arduino-cli builds, written at 0x10000) over the hub's usual link a chunk
at a time; the hub writes it to its spare firmware slot, checks the MD5, switches to it and restarts. The new
firmware is on probation until the hub's USB is up again (otherwise the hub goes back to the old one by itself).
The motor is switched off for the duration, and the hub (and its game controller) restart at the end.

Volgas's dash bridge holds the hub's port while Volgas runs, so close Volgas (or pause the bridge) first.

Usage: python volgas_hub_update.py <hub_s3.ino.bin> [--port COMx]
"""
import argparse
import hashlib
import struct
import sys
import time

import serial

from volgas_devices import format_wheel_version as fw_text
from volgas_wheel_ota import Hub, OtaError, build_frame, find_hub_port

USB_HUB_OTA_BEGIN, USB_HUB_OTA_DATA, USB_HUB_OTA_END, USB_HUB_OTA_ABORT = 0x58, 0x59, 0x5A, 0x5B   # PC -> hub
USB_HUB_OTA_ACK = 0x5C                                                                           # hub -> PC
CHUNK = 240
SLOT_SIZE = 0x300000   # app0/app1 in the hub's partition table (app3M_fat9M_16MB)
OK, BEGIN_FAILED, WRITE_FAILED, VERIFY_FAILED, NOT_STARTED, DONE = 0, 2, 3, 4, 5, 6
STATUS_TEXT = {
    BEGIN_FAILED: "the hub couldn't start the update (does the image fit?)",
    WRITE_FAILED: "the hub couldn't write the firmware",
    VERIFY_FAILED: "the firmware arrived damaged or isn't a valid image (MD5/image check failed)",
    NOT_STARTED: "the hub lost track of the update",
}


class HubUpdateError(Exception):
    pass


def check_image(image):
    if len(image) < 1024 or image[0] != 0xE9:
        raise HubUpdateError("this isn't an ESP32 firmware image (use hub_s3.ino.bin from the hub's build)")
    if len(image) > SLOT_SIZE:
        raise HubUpdateError(f"the image is {len(image)} bytes; the hub's firmware slot holds {SLOT_SIZE}")
    return image


def _ack(hub, msg_type, payload=b"", timeout=1.0, tries=5):
    """Send one update command until the hub answers; returns (status, next_offset)."""
    for _ in range(tries):
        p = hub.request(msg_type, payload, USB_HUB_OTA_ACK, timeout)
        if p is not None and len(p) >= 6 and p[0] == msg_type:
            return p[1], struct.unpack("<I", p[2:6])[0]
    raise HubUpdateError("the hub stopped answering")


def _hub_version(port, timeout):
    """The hub's firmware version once it answers on `port` again (None if it doesn't within timeout)."""
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        try:
            hub = Hub(port)
        except (serial.SerialException, OSError):
            time.sleep(0.5)
            continue
        try:
            s = hub.wheel_status()
            if s is not None:
                return s.get("hub_fw", 0)
        except (serial.SerialException, OSError):
            pass
        finally:
            hub.close()
        time.sleep(0.5)
    return None


def update_hub(image, port=None, progress=lambda done, total: None, log=print):
    """Send `image` to the hub and wait for it to come back on it. Returns (old_version, new_version), raw
    16-bit (format with volgas_devices.format_wheel_version)."""
    image = check_image(image)
    port = port or find_hub_port()
    if not port:
        raise HubUpdateError("no hub found (is Volgas closed? it holds the hub's port)")
    hub = Hub(port)
    try:
        status = hub.wheel_status()
        old = status.get("hub_fw", 0) if status else 0
        log(f"hub on {port}, firmware {fw_text(old) or 'older than 1.0'}; sending {len(image)} bytes")
        md5 = hashlib.md5(image).hexdigest().encode("ascii")
        st, _ = _ack(hub, USB_HUB_OTA_BEGIN, struct.pack("<I", len(image)) + md5, timeout=5.0, tries=3)
        if st != OK:
            raise HubUpdateError(STATUS_TEXT.get(st, f"the hub refused the update (status {st})"))
        offset, started, last_report = 0, time.monotonic(), 0.0
        while offset < len(image):
            st, nxt = _ack(hub, USB_HUB_OTA_DATA, struct.pack("<I", offset) + image[offset:offset + CHUNK])
            if st != OK:
                raise HubUpdateError(STATUS_TEXT.get(st, f"the hub stopped the update (status {st})"))
            offset = nxt
            progress(offset, len(image))
            if time.monotonic() - last_report > 2:
                log(f"  {offset * 100 // len(image)}%  ({offset} / {len(image)} bytes)")
                last_report = time.monotonic()
        log(f"sent in {time.monotonic() - started:.1f} s; checking...")
        st, _ = _ack(hub, USB_HUB_OTA_END, timeout=5.0, tries=2)
        if st != DONE:
            raise HubUpdateError(STATUS_TEXT.get(st, f"the hub rejected the firmware (status {st})"))
    except Exception:
        try:
            hub.ser.write(build_frame(USB_HUB_OTA_ABORT))
        except (serial.SerialException, OSError):
            pass
        raise
    finally:
        hub.close()
    log("the hub is restarting...")
    time.sleep(2)
    new = _hub_version(port, 30)
    if new is None:
        raise HubUpdateError("the hub didn't come back after the update (unplug it and plug it in again; it goes "
                             "back to its previous firmware if the new one doesn't start)")
    log(f"the hub is back on firmware {fw_text(new)}")
    return old, new


def main():
    ap = argparse.ArgumentParser(description="Update the hub's own firmware over its USB.")
    ap.add_argument("image", help="hub_s3.ino.bin built by arduino-cli")
    ap.add_argument("--port", help="the hub's COM port (found automatically if left out)")
    args = ap.parse_args()
    with open(args.image, "rb") as f:
        image = f.read()
    try:
        old, new = update_hub(image, args.port)
    except (HubUpdateError, OtaError, serial.SerialException, OSError) as e:
        sys.exit(f"update failed: {e}")
    print(f"done: firmware {fw_text(old) or 'older than 1.0'} -> {fw_text(new)}")


if __name__ == "__main__":
    main()
