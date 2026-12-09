import struct
import time

import pytest

import volgas_dash_bridge as bridge_mod
import volgas_hub_wheelbase as hw
import volgas_wheel_ota as ota


def status_payload(range_deg=900, strength=100, damping=0, cnm=150, enabled=1, state=2, motor_on=0, angle=0.0,
                   torque=0.0, bits=0x08, errors=(0, 0, 0, 0, 0)):
    return struct.pack(bridge_mod.HUB_WB_STATUS_FMT, range_deg, strength, damping, cnm, enabled, state, motor_on,
                       angle, torque, bits, *errors)


class FakeBridge:
    def __init__(self):
        self.hub_wheelbase = None
        self.sent = []

    def send_to_hub(self, msg_type, payload=b""):
        self.sent.append((msg_type, bytes(payload)))

    def report(self, **kw):
        values = struct.unpack(bridge_mod.HUB_WB_STATUS_FMT, status_payload(**kw))
        self.hub_wheelbase = (time.monotonic(), dict(zip(bridge_mod.HUB_WB_KEYS, values)))


def test_bridge_decodes_the_hub_wheelbase_status():
    br = bridge_mod.DashBridge()
    br._on_hub_frame(ota.USB_WB_STATUS, status_payload(range_deg=1080, cnm=250, angle=-12.5, motor_on=1))
    st = br.hub_wheelbase[1]
    assert (st["range"], st["max_torque_cnm"], st["motor_on"]) == (1080, 250, 1)
    assert st["angle"] == pytest.approx(-12.5)
    br._on_hub_frame(ota.USB_WB_STATUS, b"short")   # an older or garbled frame is ignored
    assert br.hub_wheelbase[1]["range"] == 1080


def test_not_connected_until_the_hub_reports():
    b = FakeBridge()
    wb = hw.HubWheelbase(b, axis_factory=None)
    assert not wb.connect()
    b.report()
    assert wb.connect() and wb.connected


def test_settings_use_ffbeast_names_and_power_is_a_share_of_15_nm():
    b = FakeBridge()
    b.report(range_deg=540, strength=80, damping=5, cnm=150, enabled=1)
    wb = hw.HubWheelbase(b, axis_factory=None)
    wb.connect()
    assert wb.read_effect_settings() == {"MotionRange": 540, "TotalEffectStrength": 80,
                                         "StaticDampeningStrength": 5, "PowerLimit": 10, "ForceEnabled": 1,
                                         "_max_cnm": 150}
    assert wb.read_hardware_settings() == {}
    assert hw.power_limit_nm(10) == pytest.approx(1.5)


def test_a_change_sends_every_setting_and_is_kept_until_the_hub_answers():
    b = FakeBridge()
    b.report(range_deg=900, cnm=150)
    wb = hw.HubWheelbase(b, axis_factory=None)
    wb.connect()
    wb.send_setting("PowerLimit", 30)
    msg_type, payload = b.sent[-1]
    assert msg_type == ota.USB_WB_SET
    assert struct.unpack("<HBBHB", payload) == (900, 100, 0, 450, 1)
    assert wb.read_effect_settings()["PowerLimit"] == 30     # the hub's older status doesn't undo it
    time.sleep(0.02)
    b.report(range_deg=900, cnm=450)
    assert wb.read_effect_settings()["PowerLimit"] == 30
    wb.send_setting("IntegralGain", 5)                         # not a hub setting: nothing sent
    assert len(b.sent) == 1


def test_lock_strength_from_a_hub_that_reports_it():
    br = bridge_mod.DashBridge()
    br._on_hub_frame(ota.USB_WB_STATUS, status_payload(cnm=370) + struct.pack("<H", 1500))
    assert br.hub_wheelbase[1]["lock_cnm"] == 1500
    b = FakeBridge()
    b.hub_wheelbase = br.hub_wheelbase
    wb = hw.HubWheelbase(b, axis_factory=None)
    wb.connect()
    assert wb.read_effect_settings()["LockStrength"] == 100
    wb.send_setting("LockStrength", 60)
    assert struct.unpack("<HBBHBH", b.sent[-1][1])[3:] == (370, 1, 900)


def test_a_status_sent_before_the_change_doesnt_undo_it():
    b = FakeBridge()
    b.report(cnm=370)
    b.hub_wheelbase[1]["lock_cnm"] = 1500
    wb = hw.HubWheelbase(b, axis_factory=None)
    wb.connect()
    wb.send_setting("LockStrength", 60)
    time.sleep(0.03)
    b.report(cnm=370)                          # the hub hadn't handled it yet
    b.hub_wheelbase[1]["lock_cnm"] = 1500
    assert wb.read_effect_settings()["LockStrength"] == 60
    assert not wb.wait_confirmed(timeout=0.05)
    b.report(cnm=370)
    b.hub_wheelbase[1]["lock_cnm"] = 900       # now it has
    assert wb.wait_confirmed(timeout=0.05)
    assert wb.read_effect_settings()["LockStrength"] == 60


def test_a_change_the_hub_really_refuses_shows_after_the_wait():
    b = FakeBridge()
    b.report(cnm=370)
    b.hub_wheelbase[1]["lock_cnm"] = 1500
    wb = hw.HubWheelbase(b, axis_factory=None)
    wb.connect()
    wb.send_setting("LockStrength", 60)
    wb._pending = (wb._pending[0], time.monotonic() + 0.05)
    time.sleep(0.03)   # time.monotonic() ticks every ~16 ms on Windows
    b.report(cnm=370)
    b.hub_wheelbase[1]["lock_cnm"] = 1500
    wb.wait_confirmed(timeout=0.2)
    assert wb.read_effect_settings()["LockStrength"] == 100   # the hub's value once the grace period is over


def test_a_fast_drag_sends_only_the_latest_value_now_and_then():
    b = FakeBridge()
    b.report(cnm=370)
    wb = hw.HubWheelbase(b, axis_factory=None)
    wb.connect()
    for v in range(20, 40):
        wb.send_setting("PowerLimit", v)        # a drag: 20 steps at once
    assert len(b.sent) == 1                     # the first goes straight away, the rest wait
    time.sleep(hw.SEND_GAP_S + 0.03)   # time.monotonic() ticks every ~16 ms on Windows
    wb.read_state(timeout_ms=1)
    assert len(b.sent) == 2
    assert struct.unpack("<HBBHB", b.sent[-1][1])[3] == 585   # the latest value, 39 % of 15 Nm


def test_exact_torque_is_kept_when_another_slider_moves():
    b = FakeBridge()
    b.report(cnm=370)                                         # 3.70 Nm shows as 25 % of 15 Nm (= 3.75)
    b.hub_wheelbase[1]["lock_cnm"] = 1000
    wb = hw.HubWheelbase(b, axis_factory=None)
    wb.connect()
    wb.send_setting("MotionRange", 540)
    assert struct.unpack("<HBBHBH", b.sent[-1][1])[3] == 370   # not nudged to 375
    assert struct.unpack("<HBBHBH", b.sent[-1][1])[5] == 1000


def test_feel_settings_round_trip():
    feel = struct.pack(bridge_mod.HUB_WB_FEEL_FMT, 10, 20, 30, 40, 50, 60, 900)
    br = bridge_mod.DashBridge()
    br._on_hub_frame(ota.USB_WB_STATUS, status_payload(cnm=370) + struct.pack("<H", 800) + feel)
    st = br.hub_wheelbase[1]
    assert (st["friction"], st["centring"], st["max_speed"]) == (10, 60, 900)
    b = FakeBridge()
    b.hub_wheelbase = br.hub_wheelbase
    wb = hw.HubWheelbase(b, axis_factory=None)
    wb.connect()
    s = wb.read_effect_settings()
    assert (s["Friction"], s["Inertia"], s["SpeedDamping"], s["SmallForceBoost"], s["Smoothing"], s["Centring"],
            s["MaxWheelSpeed"]) == (10, 20, 30, 40, 50, 60, 900)
    wb.send_setting("Inertia", 25)
    payload = b.sent[-1][1]
    assert len(payload) == 17
    assert struct.unpack_from("<BBBBBBH", payload, 9) == (10, 25, 30, 40, 50, 60, 900)


def test_a_hub_with_lock_but_no_feel_settings_gets_the_short_payload():
    br = bridge_mod.DashBridge()
    br._on_hub_frame(ota.USB_WB_STATUS, status_payload() + struct.pack("<H", 1000))
    assert br.hub_wheelbase[1]["friction"] is None
    b = FakeBridge()
    b.hub_wheelbase = br.hub_wheelbase
    wb = hw.HubWheelbase(b, axis_factory=None)
    wb.connect()
    assert "Friction" not in wb.read_effect_settings()
    wb.send_setting("PowerLimit", 20)
    assert len(b.sent[-1][1]) == 9


def test_an_older_hub_without_lock_strength():
    br = bridge_mod.DashBridge()
    br._on_hub_frame(ota.USB_WB_STATUS, status_payload())
    assert br.hub_wheelbase[1]["lock_cnm"] is None
    b = FakeBridge()
    b.hub_wheelbase = br.hub_wheelbase
    wb = hw.HubWheelbase(b, axis_factory=None)
    wb.connect()
    assert "LockStrength" not in wb.read_effect_settings()
    wb.send_setting("PowerLimit", 20)
    assert len(b.sent[-1][1]) == 7   # the old payload, which an older hub expects


def test_set_centre_and_position_like_ffbeast():
    b = FakeBridge()
    b.report(range_deg=900, angle=225.0)
    wb = hw.HubWheelbase(b, axis_factory=None)
    wb.connect()
    state = wb.read_state(timeout_ms=10)
    assert state["Position"] == 5000          # 225 deg of a 900 deg range = half of one side
    assert wb.read_state(timeout_ms=10) is None   # nothing new from the hub yet
    wb.reset_center()
    assert b.sent[-1] == (ota.USB_WB_CENTRE, b"")


class FakeAxis:
    def __init__(self):
        self.sample = None
        self.stopped = False

    def stop(self):
        self.stopped = True


def test_position_comes_from_the_steering_axis_when_it_reports():
    b = FakeBridge()
    b.report(range_deg=360, angle=10.0)
    axis = FakeAxis()
    wb = hw.HubWheelbase(b, axis_factory=lambda: axis)
    wb.connect()
    axis.sample = (time.monotonic(), hw.AXIS_FULL // 2)           # a 1.0 hub: signed X
    assert wb.read_state(timeout_ms=10)["Position"] == 5000      # half the axis = half of one side
    assert wb.read_state(timeout_ms=10) is None                    # nothing new from the axis
    axis.sample = (time.monotonic() + 0.001, 65536 - hw.AXIS_FULL)   # -32767 as the raw 16 bits
    assert wb.read_state(timeout_ms=10)["Position"] == -10000     # full lock
    wb.close()
    assert axis.stopped


def test_without_steering_reports_the_hub_status_is_used():
    b = FakeBridge()
    b.report(range_deg=360, angle=90.0)
    axis = FakeAxis()
    wb = hw.HubWheelbase(b, axis_factory=lambda: axis)
    wb.connect()
    axis.sample = (time.monotonic() - 1.0, 1234)                  # stale
    assert wb.read_state(timeout_ms=10)["Position"] == 5000
    time.sleep(0.03)
    b.report(range_deg=360, angle=400.0)                          # past the lock: shown at full lock
    assert wb.read_state(timeout_ms=10)["Position"] == 10000


def test_a_silent_hub_disconnects():
    b = FakeBridge()
    b.report()
    wb = hw.HubWheelbase(b, axis_factory=None)
    wb.connect()
    b.hub_wheelbase = (time.monotonic() - 5, b.hub_wheelbase[1])
    with pytest.raises(hw.HubWheelbaseError):
        wb.read_state(timeout_ms=10)
    assert not wb.connected


class FakePort:
    in_waiting = 0

    def __init__(self):
        self.written = []

    def write(self, data):
        self.written.append(bytes(data))


def test_a_hub_that_goes_quiet_gets_its_port_reopened():
    br = bridge_mod.DashBridge()
    reader = ota.FrameReader()
    br._service_hub(FakePort(), reader)          # nothing heard yet (e.g. the wheel on its own USB): no reopen
    br._on_hub_frame(ota.USB_WB_STATUS, status_payload())
    br._service_hub(FakePort(), reader)          # answering: fine
    br._last_hub_frame = time.monotonic() - bridge_mod.HUB_SILENT_REOPEN_S - 0.1
    with pytest.raises(bridge_mod.HubSilent):
        br._service_hub(FakePort(), reader)


def test_temperatures_from_a_hub_that_reports_them():
    feel = struct.pack(bridge_mod.HUB_WB_FEEL_FMT, 0, 0, 0, 0, 0, 0, 0)
    br = bridge_mod.DashBridge()
    br._on_hub_frame(ota.USB_WB_STATUS, status_payload() + struct.pack("<H", 1000) + feel +
                     struct.pack("<hh", 425, bridge_mod.HUB_TEMP_UNKNOWN))
    st = br.hub_wheelbase[1]
    assert st["fet_temp"] == pytest.approx(42.5) and st["motor_temp"] is None
    b = FakeBridge()
    b.hub_wheelbase = br.hub_wheelbase
    wb = hw.HubWheelbase(b, axis_factory=None)
    wb.connect()
    state = wb.read_state(timeout_ms=10)
    assert state["FetTemp"] == pytest.approx(42.5) and state["MotorTemp"] is None
    br._on_hub_frame(ota.USB_WB_STATUS, status_payload() + struct.pack("<H", 1000) + feel)   # older hub
    assert br.hub_wheelbase[1]["fet_temp"] is None


def test_temperature_levels():
    assert hw.temp_level(None, None) == "ok"
    assert hw.temp_level(60, None) == "ok"
    assert hw.temp_level(hw.ODESC_WARN_C, None) == "warn"
    assert hw.temp_level(40, hw.MOTOR_WARN_C) == "warn"
    assert hw.temp_level(hw.ODESC_HOT_C, 20) == "hot"


def test_steering_axis_formats():
    assert hw.axis_position(0, 0x0100) == 0                     # 1.0 hub: signed
    assert hw.axis_position(65535 - 32766, 0x0100) == -32767
    assert hw.axis_position(32768, 0x0101) == 0                 # 1.1 hub: unsigned, centre 32768
    assert hw.axis_position(1, 0x0101) == -32767
    assert hw.axis_position(65535, 0x0101) == 32767
