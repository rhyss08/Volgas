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
    wb = hw.HubWheelbase(b)
    assert not wb.connect()
    b.report()
    assert wb.connect() and wb.connected


def test_settings_use_ffbeast_names_and_power_is_a_share_of_10_nm():
    b = FakeBridge()
    b.report(range_deg=540, strength=80, damping=5, cnm=150, enabled=1)
    wb = hw.HubWheelbase(b)
    wb.connect()
    assert wb.read_effect_settings() == {"MotionRange": 540, "TotalEffectStrength": 80,
                                         "StaticDampeningStrength": 5, "PowerLimit": 15, "ForceEnabled": 1}
    assert wb.read_hardware_settings() == {}
    assert hw.power_limit_nm(15) == pytest.approx(1.5)


def test_a_change_sends_every_setting_and_is_kept_until_the_hub_answers():
    b = FakeBridge()
    b.report(range_deg=900, cnm=150)
    wb = hw.HubWheelbase(b)
    wb.connect()
    wb.send_setting("PowerLimit", 30)
    msg_type, payload = b.sent[-1]
    assert msg_type == ota.USB_WB_SET
    assert struct.unpack("<HBBHB", payload) == (900, 100, 0, 300, 1)
    assert wb.read_effect_settings()["PowerLimit"] == 30     # the hub's older status doesn't undo it
    time.sleep(0.02)
    b.report(range_deg=900, cnm=300)
    assert wb.read_effect_settings()["PowerLimit"] == 30
    wb.send_setting("IntegralGain", 5)                         # not a hub setting: nothing sent
    assert len(b.sent) == 1


def test_set_centre_and_position_like_ffbeast():
    b = FakeBridge()
    b.report(range_deg=900, angle=225.0)
    wb = hw.HubWheelbase(b)
    wb.connect()
    state = wb.read_state(timeout_ms=10)
    assert state["Position"] == 5000          # 225 deg of a 900 deg range = half of one side
    assert wb.read_state(timeout_ms=10) is None   # nothing new from the hub yet
    wb.reset_center()
    assert b.sent[-1] == (ota.USB_WB_CENTRE, b"")


def test_a_silent_hub_disconnects():
    b = FakeBridge()
    b.report()
    wb = hw.HubWheelbase(b)
    wb.connect()
    b.hub_wheelbase = (time.monotonic() - 5, b.hub_wheelbase[1])
    with pytest.raises(hw.HubWheelbaseError):
        wb.read_state(timeout_ms=10)
    assert not wb.connected
