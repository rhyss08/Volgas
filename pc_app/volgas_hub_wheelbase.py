"""The wheelbase the hub drives (hub_s3: wheelbase.h, ffb.h), with the same interface as
volgas_ffbeast_api.FFBeastWheel so Volgas's wheelbase worker can use either.

The hub's serial port belongs to the dash bridge, so this goes through it: settings are sent with
DashBridge.send_to_hub() and the hub's answers (USB_WB_STATUS, asked for every 20 ms) land in
DashBridge.hub_wheelbase.

Settings use FFBeast's field names, so the Wheelbase page and Home's controls work unchanged:
  MotionRange             steering range, degrees
  TotalEffectStrength     strength, % of the game's forces
  StaticDampeningStrength damping, %
  PowerLimit              max torque, % of MAX_TORQUE_NM (15 = 1.5 Nm)
  ForceEnabled            forces on/off
Changes are stored by the hub straight away, so save_and_reboot() has nothing to do.
"""

import struct
import time

from volgas_wheel_ota import USB_WB_SET, USB_WB_CENTRE

MAX_TORQUE_NM = 10.0          # the hub's ceiling (wheel_config.h MAX_TORQUE_LIMIT_NM); PowerLimit 100 = this
STALE_S = 1.0                 # no status from the hub for this long -> not connected
FIELDS = ("MotionRange", "TotalEffectStrength", "StaticDampeningStrength", "PowerLimit", "ForceEnabled")


class HubWheelbaseError(Exception):
    pass


def settings_from_status(status):
    return {
        "MotionRange": status["range"],
        "TotalEffectStrength": status["strength"],
        "StaticDampeningStrength": status["damping"],
        "PowerLimit": round(status["max_torque_cnm"] / (MAX_TORQUE_NM * 100) * 100),
        "ForceEnabled": status["enabled"],
    }


def set_payload(settings):
    torque_cnm = round(settings["PowerLimit"] / 100 * MAX_TORQUE_NM * 100)
    return struct.pack("<HBBHB", settings["MotionRange"], settings["TotalEffectStrength"],
                       settings["StaticDampeningStrength"], max(10, torque_cnm), 1 if settings["ForceEnabled"] else 0)


def power_limit_nm(pct):
    return pct / 100 * MAX_TORQUE_NM


class HubWheelbase:
    """Not thread-safe: one thread (Volgas's wheelbase worker) should own an instance."""

    kind = "hub"

    def __init__(self, bridge):
        self._bridge = bridge
        self._settings = None
        self._last_state_t = None
        self._sent_at = 0.0

    def _status(self):
        s = self._bridge.hub_wheelbase if self._bridge is not None else None
        if s is None or time.monotonic() - s[0] > STALE_S:
            return None
        return s

    @property
    def connected(self):
        return self._settings is not None

    def connect(self):
        s = self._status()
        if s is None:
            return False
        self._settings = settings_from_status(s[1])
        self._last_state_t = None
        return True

    def close(self):
        self._settings = None

    def _require(self):
        if self._settings is None:
            raise HubWheelbaseError("not connected")
        s = self._status()
        if s is None:
            self._settings = None
            raise HubWheelbaseError("the hub stopped reporting the wheelbase")
        return s

    def _settings_now(self):
        t, st = self._require()
        # A status older than the last change doesn't have it yet; after that the hub's answer wins.
        if t > self._sent_at:
            self._settings = settings_from_status(st)
        return dict(self._settings)

    def read_effect_settings(self):
        return self._settings_now()

    def read_hardware_settings(self):
        return {}

    def read_state(self, timeout_ms=100):
        """Position like FFBeast's DeviceStateTypeDef (-10000..10000 across the steering range), once per new
        status from the hub; None if none arrived within the timeout."""
        end = time.monotonic() + timeout_ms / 1000
        while True:
            t, st = self._require()
            if t != self._last_state_t:
                self._last_state_t = t
                half = max(1, st["range"]) / 2
                return {"Position": max(-32767, min(32767, round(st["angle"] / half * 10000))),
                        "Torque": st["torque"], "Firmware": "hub", "State": st["state"], "MotorOn": st["motor_on"],
                        "Errors": (st["board_err"], st["axis_err"], st["motor_err"], st["encoder_err"],
                                   st["controller_err"])}
            if time.monotonic() >= end:
                return None
            time.sleep(0.005)

    def send_setting(self, name, value):
        self._require()
        if name not in FIELDS:
            return
        self._settings[name] = int(value)
        self._sent_at = time.monotonic()
        self._bridge.send_to_hub(USB_WB_SET, set_payload(self._settings))

    def reset_center(self):
        self._require()
        self._bridge.send_to_hub(USB_WB_CENTRE)

    def save_and_reboot(self):
        pass
