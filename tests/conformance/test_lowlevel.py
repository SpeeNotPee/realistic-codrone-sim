"""conformance: the library's low-level and helper calls.

manual receive mode (Drone(flagCheckBackground=False) plus check()), raw frames,
event handlers, and the remaining send* calls. for packets the drone doesn't
act on in a visible way, the check is that the link keeps working afterwards.
"""

import pytest

from cde_harness import assert_duration

MANUAL = ["check", "checkDetail", "getHeader", "getData", "getCount", "setEventHandler",
          "makeTransferDataArray", "transfer", "sendRequest"]


@pytest.mark.covers(*MANUAL)
def test_manual_receive_mode_and_raw_frames(cde):
    r = cde.run('''
drone.pair()  # nothing processes replies yet, so pair() can't see Ready (expected here)

def pump(kind, limit=2.0):
    end = time.time() + limit
    while time.time() < end:
        drone.sendRequest(DeviceType.Drone, kind)
        time.sleep(0.02)
        while True:
            got = drone.check()
            if got == DataType.None_:
                break
            if got == kind:
                return True
    return False

report("state", ok=pump(DataType.State), flight=drone.getData(DataType.State).modeFlight,
       header_from=drone.getHeader(DataType.State).from_, count=drone.getCount(DataType.State))
drone.sendRequest(DeviceType.Drone, DataType.Altitude)
time.sleep(0.05)
detail = (None, None)
for _ in range(200):
    detail = drone.checkDetail()
    if detail[0] is not None and detail[0].dataType == DataType.Altitude:
        break
    time.sleep(0.005)
report("detail", kind=detail[0].dataType if detail[0] else None, size=len(detail[1] or b""))
fronts = []
drone.setEventHandler(DataType.Range, lambda rng: fronts.append(rng.front))
report("range", ok=pump(DataType.Range), fronts=fronts)
header = Header()
header.dataType = DataType.Request
header.length = Request.getSize()
header.from_ = DeviceType.Base
header.to_ = DeviceType.Drone
body = Request()
body.dataType = DataType.State
frame = drone.makeTransferDataArray(header, body)
sent = drone.transfer(header, body)
report("frame", frame=bytes(frame), sent=bytes(sent), bad=drone.makeTransferDataArray(None, body))
drone.close()
''', setup="drone = track(Drone(flagCheckBackground=False))\n", allow=("Could not connect",))
    state = r.event("state")
    assert state["ok"] and state["flight"] == "Ready" and state["header_from"] == "Drone"
    assert state["count"] >= 1
    detail = r.event("detail")
    assert detail["kind"] == "Altitude" and detail["size"] == 16
    rng = r.event("range")
    assert rng["ok"] and rng["fronts"], "the custom Range handler never ran"
    frame = r.event("frame")
    # 0A 55, Request (0x04), length 1, Base 0x70 -> Drone 0x10, State 0x40, CRC16 (protocol.md)
    assert frame["frame"].startswith("0a5504017010" + "40") and frame["frame"] == frame["sent"]
    assert frame["bad"] is None


MISC = ["sendPing", "sendPairing", "sendCommand", "sendSetDefault", "sendWeight", "sendLostConnection",
        "sendBacklight", "dummy_function", "percent_error"]


@pytest.mark.covers(*MISC)
def test_remaining_senders_keep_the_link_alive(cde, sim):
    r = cde.run('''
drone.pair()
drone.sendPing(DeviceType.Drone)
drone.sendPing(DeviceType.Controller)
time.sleep(0.1)
report("after_ping", flight=drone.get_flight_state())
drone.sendCommand(CommandType.ControlSpeed, 1)
time.sleep(0.05)
report("command", speed=drone.get_control_speed(), rejected=drone.sendCommand(4, 1))
drone.sendWeight(5.0)
drone.sendLostConnection(1000, 2000, 3000)
drone.sendBacklight(True)
drone.sendBacklight(False)
report("backlight_rejected", value=drone.sendBacklight(1))
drone.sendPairing(DeviceType.Drone, 1, 2, 3, 4, 5, 6, 7, 8)
time.sleep(0.1)
report("after_pairing", flight=drone.get_flight_state(), battery=drone.get_battery())
drone.sendSetDefault(DeviceType.Drone)
time.sleep(0.3)
report("after_default", flight=drone.get_flight_state())
report("pure", none=drone.dummy_function(), err=drone.percent_error(50, 80), capped=drone.percent_error(0, 500),
       cm=drone.convert_meter(1.234), mm=drone.convert_millimeter(1234, "m"))
drone.close()
''')
    assert r.event("after_ping")["flight"] == "Ready"
    assert r.event("command")["speed"] == 1
    assert r.event("command")["rejected"] is None  # a plain int isn't a CommandType
    assert r.event("backlight_rejected")["value"] is None
    # the emulator logs pairing but never re-pairs (protocol.md packet table)
    assert r.event("after_pairing")["flight"] == "Ready"
    assert r.event("after_default")["flight"] == "Ready"
    pure = r.event("pure")
    assert pure["none"] is None and pure["err"] == 30 and pure["capped"] == 100
    assert pure["cm"] == 123.4 and pure["mm"] == 1.234
    assert sim.snapshot(1)["speed_level"] == 1


@pytest.mark.covers("sendControlleLinkMode", "update_joystick_data")
def test_link_mode_pushes_joystick_data(cde):
    r = cde.run('''
drone.pair()
before = drone.joystick_data[0]
time.sleep(0.5)
idle = drone.joystick_data[0]
drone.sendControlleLinkMode()
time.sleep(1.0)
pushed = drone.joystick_data[0]
report("joystick", before=before, idle=idle, pushed=pushed)
timed("one_second", time.sleep, 1.0)
report("rate", first=pushed, last=drone.joystick_data[0])
drone.close()
''')
    js = r.event("joystick")
    # hardware-notes: silent before LINK, then ~25 Joystick packets a second, unrequested
    assert js["idle"] == js["before"], "joystick data arrived before LINK mode"
    assert js["pushed"] > js["idle"], "no joystick push in LINK mode"
    assert_duration(r.event("one_second"), 1.0, 1.05, "a plain sleep")
