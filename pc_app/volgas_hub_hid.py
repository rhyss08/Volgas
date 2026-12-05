"""Volgas's link to the hub over its game controller (hub_s3 wheel_hid.h, since 2026-12-01).

The hub's USB serial port kept locking up for good (its send side jammed) while its game controller kept working, so
Volgas moved to a vendor-defined part of the game controller: output report 0x31 to the hub, input report 0x30 back,
each a length byte and up to 62 bytes of the same AA 55 frames the serial port carried. Then the game controller's
sending jammed the same way, freezing the steering in games too, so Volgas went back to preferring the serial port and
uses this only when there's no serial port (2026-12-01).

HubHidPort has the parts of pyserial's interface the bridge and the update code use (write, read, in_waiting,
reset_input_buffer, close), so they take either. Its "port" name is HID_PREFIX + the device path. A hub that predates
this, or the wheel plugged in by its own USB (same VID:PID), has no such part and is still used over serial.
"""
import time

HUB_VID, HUB_PID = 0x303A, 0x1001
VENDOR_USAGE_PAGE = 0xFF00
IN_ID, OUT_ID = 0x30, 0x31
CHUNK = 62
HID_PREFIX = "HID:"


def find_hub_hid():
    try:
        import hid
    except ImportError:
        return None
    for d in hid.enumerate(HUB_VID, HUB_PID):
        if d.get("usage_page") == VENDOR_USAGE_PAGE:
            return HID_PREFIX + d["path"].decode("latin-1")
    return None


def is_hid_port(port):
    return isinstance(port, str) and port.startswith(HID_PREFIX)


class HubHidPort:
    def __init__(self, port, timeout=0.02):
        import hid
        self.timeout = timeout
        self._buf = bytearray()
        self._dev = hid.device()
        self._dev.open_path(port[len(HID_PREFIX):].encode("latin-1"))
        self._dev.set_nonblocking(1)

    def _drain(self):
        while True:
            r = self._dev.read(64)
            if not r:
                return
            if r[0] == IN_ID and len(r) >= 2:
                self._buf += bytes(r[2:2 + min(r[1], CHUNK)])

    @property
    def in_waiting(self):
        self._drain()
        return len(self._buf)

    def read(self, size=1):
        end = time.perf_counter() + self.timeout
        self._drain()
        while not self._buf and time.perf_counter() < end:
            time.sleep(0.001)
            self._drain()
        out = bytes(self._buf[:size])
        del self._buf[:size]
        return out

    def write(self, data):
        for i in range(0, len(data), CHUNK):
            part = bytes(data[i:i + CHUNK])
            if self._dev.write([OUT_ID, len(part)] + list(part) + [0] * (CHUNK - len(part))) < 0:
                raise OSError("the hub's game controller didn't take the data")
        return len(data)

    def reset_input_buffer(self):
        self._drain()
        self._buf.clear()

    def close(self):
        self._dev.close()
