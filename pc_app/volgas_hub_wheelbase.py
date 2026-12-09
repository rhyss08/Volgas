"""The wheelbase the hub drives (hub_s3: wheelbase.h, ffb.h), with the same interface as
volgas_ffbeast_api.FFBeastWheel so Volgas's wheelbase worker can use either.

The hub's link (volgas_hub_hid, or USB serial from an older hub) belongs to the dash bridge, so this goes through it: settings are sent with
DashBridge.send_to_hub() and the hub's answers (USB_WB_STATUS, asked for every 20 ms) land in
DashBridge.hub_wheelbase.

Settings use FFBeast's field names, so the Wheelbase page and Home's controls work unchanged:
  MotionRange             steering range, degrees
  TotalEffectStrength     strength, % of the game's forces
  StaticDampeningStrength damping, %
  PowerLimit              max torque, % of MAX_TORQUE_NM (10 = 1.5 Nm)
  ForceEnabled            forces on/off
  LockStrength            the lock's own strength, % of MAX_TORQUE_NM (only from a hub that reports it)
  Friction, Inertia, SpeedDamping, SmallForceBoost, Smoothing, Centring (%), MaxWheelSpeed (deg/s, 0 = off):
                          the feel settings (see FEEL; only from a hub that reports them)
Changes are stored by the hub straight away, so save_and_reboot() has nothing to do.

The wheel angle for the picture comes from the hub's game-controller steering axis (SteeringAxis), which the hub
sends to Windows up to 500 times a second anyway: asking the hub's serial for it as often overloaded the hub's USB
(2026-12-01). That axis stops at full lock, and that's all the picture shows (user's choice).
"""

import struct
import threading
import time

from volgas_wheel_ota import USB_WB_SET, USB_WB_CENTRE

MAX_TORQUE_NM = 15.0          # the hub's ceiling (wheel_config.h MAX_TORQUE_LIMIT_NM); PowerLimit 100 = this
STALE_S = 1.0                 # no status from the hub for this long -> not connected
CONFIRM_S = 1.0               # after a change, statuses that don't show it yet are ignored for this long
SEND_GAP_S = 0.05             # at most 20 changes a second to the hub; a fast slider drag sends the latest value
                              # (one per step overloaded the hub's USB serial, 2026-11-30)
FIELDS = ("MotionRange", "TotalEffectStrength", "StaticDampeningStrength", "PowerLimit", "ForceEnabled",
          "LockStrength")
# Feel settings (hub_s3 wheel_config.h), in the order the hub sends and takes them; MaxWheelSpeed in deg/s, 0 = off,
# the rest in %. Only sent to a hub that reported them.
FEEL = (("Friction", "friction"), ("Inertia", "inertia"), ("SpeedDamping", "speed_damping"),
        ("SmallForceBoost", "small_force_boost"), ("Smoothing", "smoothing"), ("Centring", "centring"),
        ("MaxWheelSpeed", "max_speed"))
FIELDS += tuple(name for name, _key in FEEL)
MIN_MAX_SPEED = 180   # the hub's lowest max wheel speed (below it: off)
HUB_VID, HUB_PID = 0x303A, 0x1001
ODESC_WARN_C, ODESC_HOT_C = 80.0, 95.0   # ODrive starts cutting the current at 100 degC (its FET thermistor default)
MOTOR_WARN_C, MOTOR_HOT_C = 65.0, 80.0   # the motor's magnets can weaken for good above ~80 degC
AXIS_FULL = 32767     # the steering axis at full lock, from centre (hub_s3 wheel_hid.h report 1: uint32 buttons, X)
UNSIGNED_AXIS_FW = 0x0101   # hub firmware 1.1 sends X as uint16 0..65535 (centre 32768); before, int16 (F1 misread it)
AXIS_FRESH_S = 0.2    # a steering report older than this isn't used


class SteeringAxis:
    """Reads the hub's steering axis (HID report 1) on a background thread; `sample` = (monotonic time, X)."""

    def __init__(self):
        self.sample = None
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="hub-axis", daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()

    def _run(self):
        try:
            import hid
        except ImportError:
            return
        while not self._stop.is_set():
            path = next((d["path"] for d in hid.enumerate(HUB_VID, HUB_PID) if d.get("usage_page") == 1), None)
            if path is None:
                self._stop.wait(1.0)
                continue
            dev = hid.device()
            try:
                dev.open_path(path)
                while not self._stop.is_set():
                    r = dev.read(64, 100)
                    if r and r[0] == 1 and len(r) >= 7:
                        self.sample = (time.monotonic(), struct.unpack("<H", bytes(r[5:7]))[0])   # raw
            except (OSError, IOError, ValueError):
                self._stop.wait(1.0)
            finally:
                try:
                    dev.close()
                except Exception:
                    pass


def temp_level(fet_c, motor_c):
    """"hot", "warn" or "ok" for the ODESC's and the motor's temperature (None = unknown)."""
    fet, motor = fet_c or 0, motor_c or 0
    if fet >= ODESC_HOT_C or motor >= MOTOR_HOT_C:
        return "hot"
    if fet >= ODESC_WARN_C or motor >= MOTOR_WARN_C:
        return "warn"
    return "ok"


class HubWheelbaseError(Exception):
    pass


def axis_position(raw, hub_fw):
    """The steering axis's raw 16-bit X as -AXIS_FULL..AXIS_FULL, from either hub firmware's format."""
    if (hub_fw or 0) >= UNSIGNED_AXIS_FW:
        return raw - 32768
    return raw - 65536 if raw >= 32768 else raw


def _pct(cnm):
    return round(cnm / (MAX_TORQUE_NM * 100) * 100)


def _cnm(pct):
    return round(pct / 100 * MAX_TORQUE_NM * 100)


def settings_from_status(status):
    s = {
        "MotionRange": status["range"],
        "TotalEffectStrength": status["strength"],
        "StaticDampeningStrength": status["damping"],
        "PowerLimit": _pct(status["max_torque_cnm"]),
        "ForceEnabled": status["enabled"],
        # the hub's exact values: a % step is 0.15 Nm, so sending the % back would nudge them (set_payload)
        "_max_cnm": status["max_torque_cnm"],
    }
    if status.get("lock_cnm") is not None:
        s["LockStrength"] = _pct(status["lock_cnm"])
        s["_lock_cnm"] = status["lock_cnm"]
    for name, key in FEEL:
        if status.get(key) is not None:
            s[name] = status[key]
    return s


def _exact_cnm(settings, pct_name, cnm_name):
    """The hub's exact value while the % slider still shows it, else the slider's value."""
    cnm = settings.get(cnm_name)
    return cnm if cnm is not None and _pct(cnm) == settings[pct_name] else _cnm(settings[pct_name])


def set_payload(settings):
    payload = struct.pack("<HBBHB", settings["MotionRange"], settings["TotalEffectStrength"],
                          settings["StaticDampeningStrength"], max(10, _exact_cnm(settings, "PowerLimit", "_max_cnm")),
                          1 if settings["ForceEnabled"] else 0)
    if "LockStrength" in settings:
        payload += struct.pack("<H", max(100, _exact_cnm(settings, "LockStrength", "_lock_cnm")))
        if all(name in settings for name, _key in FEEL):
            v = [int(settings[name]) for name, _key in FEEL]
            if 0 < v[-1] < MIN_MAX_SPEED:
                v[-1] = MIN_MAX_SPEED
            payload += struct.pack("<BBBBBBH", *v)
    return payload


def power_limit_nm(pct):
    return pct / 100 * MAX_TORQUE_NM


class HubWheelbase:
    """Not thread-safe: one thread (Volgas's wheelbase worker) should own an instance."""

    kind = "hub"

    def __init__(self, bridge, axis_factory=SteeringAxis):
        self._bridge = bridge
        self._axis_factory = axis_factory
        self._axis = None
        self._last_axis_t = None
        self._settings = None
        self._last_state_t = None
        self._sent_at = 0.0
        self._pending = None   # (settings sent, deadline) until a status from the hub shows them
        self._unsent = False   # a change waiting for SEND_GAP_S since the last send
        self._last_send = 0.0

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
        if self._axis is None and self._axis_factory is not None:
            self._axis = self._axis_factory()
        return True

    def close(self):
        self._settings = None
        if self._axis is not None:
            self._axis.stop()
            self._axis = None

    def _require(self):
        if self._settings is None:
            raise HubWheelbaseError("not connected")
        s = self._status()
        if s is None:
            self._settings = None
            raise HubWheelbaseError("the hub stopped reporting the wheelbase")
        return s

    def _flush(self):
        if self._unsent and time.monotonic() - self._last_send >= SEND_GAP_S:
            self._unsent = False
            self._last_send = time.monotonic()
            self._bridge.send_to_hub(USB_WB_SET, set_payload(self._settings))

    def _settings_now(self):
        t, st = self._require()
        self._flush()
        # Statuses keep coming every 20 ms, so one the hub sent before it handled a change can still arrive
        # after the change was sent: until one shows the change (or CONFIRM_S passes), keep what was sent.
        if t > self._sent_at:
            hub = settings_from_status(st)
            if self._pending is not None:
                sent, deadline = self._pending
                if any(hub.get(k, v) != v for k, v in sent.items() if not k.startswith("_")) \
                        and time.monotonic() < deadline:
                    return dict(self._settings)
                self._pending = None
            self._settings = hub
        return dict(self._settings)

    def wait_confirmed(self, timeout=CONFIRM_S):
        """After a change: wait until a status shows it or CONFIRM_S has passed (then the hub's own values,
        i.e. a refusal, are what read_effect_settings returns). False if `timeout` ran out first."""
        end = time.monotonic() + timeout
        while True:
            self._settings_now()
            if self._pending is None:
                return True
            if time.monotonic() >= end:
                return False
            time.sleep(0.01)

    def read_effect_settings(self):
        return self._settings_now()

    def read_hardware_settings(self):
        return {}

    def read_state(self, timeout_ms=100):
        """Position like FFBeast's DeviceStateTypeDef (-10000..10000 across the steering range), from the hub's
        steering axis whenever it has a new report (stops at full lock), else once per new hub status; None if
        neither arrived within the timeout."""
        end = time.monotonic() + timeout_ms / 1000
        while True:
            t, st = self._require()
            self._flush()
            axis = self._axis.sample if self._axis is not None else None
            if axis is not None and time.monotonic() - axis[0] < AXIS_FRESH_S:
                if axis[0] != self._last_axis_t:
                    self._last_axis_t = axis[0]
                    hub = getattr(self._bridge, "hub_status", None)
                    hub_fw = hub[1].get("hub_fw", 0) if hub else 0
                    x = max(-AXIS_FULL, min(AXIS_FULL, axis_position(axis[1], hub_fw)))
                    return self._state(st, round(x / AXIS_FULL * 10000))
            elif t != self._last_state_t:   # no steering reports (yet): the hub's status, ~20 a second
                self._last_state_t = t
                half = max(1, st["range"]) / 2
                # capped at full lock like the axis: past it the axis goes quiet and this slower source would
                # show the wheel moving on, laggily (user: show nothing past the lock)
                return self._state(st, max(-10000, min(10000, round(st["angle"] / half * 10000))))
            if time.monotonic() >= end:
                return None
            time.sleep(0.002)

    @staticmethod
    def _state(st, position):
        return {"Position": position, "Torque": st["torque"], "Firmware": "hub", "State": st["state"],
                "MotorOn": st["motor_on"], "FetTemp": st.get("fet_temp"), "MotorTemp": st.get("motor_temp"),
                "Errors": (st["board_err"], st["axis_err"], st["motor_err"], st["encoder_err"], st["controller_err"])}

    def send_setting(self, name, value):
        self._require()
        if name not in FIELDS:
            return
        self._settings[name] = int(value)
        self._sent_at = time.monotonic()
        self._pending = (dict(self._settings), self._sent_at + CONFIRM_S)
        self._unsent = True
        self._flush()   # now, or from read_state/_settings_now once SEND_GAP_S has passed

    def reset_center(self):
        self._require()
        self._bridge.send_to_hub(USB_WB_CENTRE)

    def save_and_reboot(self):
        pass
