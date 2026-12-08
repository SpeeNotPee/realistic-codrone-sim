"""hw_spike framing, crc and decoders checked against the real codrone_edu library.

the library is only read and called here (pip installed in the venv), never copied.
its send functions are called with a stub self whose transfer() just returns the
bytes the library built, so we compare against exactly what the library would write.
"""

import binascii
import random
import types

import pytest

import hw_spike

lib = pytest.importorskip("codrone_edu.drone", reason="codrone-edu is not installed")
from codrone_edu import protocol as P  # noqa: E402
from codrone_edu import system as S  # noqa: E402
from codrone_edu.crc import CRC16  # noqa: E402
from codrone_edu.receiver import Receiver, StateLoading  # noqa: E402

Drone = lib.Drone


def lib_frame(header_type, src, dst, data):
    """a frame built by the library's own makeTransferDataArray"""
    header = P.Header()
    header.dataType = header_type
    header.length = len(data.toArray())
    header.from_ = src
    header.to_ = dst
    return bytes(Drone.makeTransferDataArray(None, header, data))


def lib_stub():
    """lets us call Drone.sendX(stub, ...) and get the bytes back instead of writing them"""
    return types.SimpleNamespace(transfer=lambda h, d: bytes(Drone.makeTransferDataArray(None, h, d)))


def parse_one(raw):
    frames = hw_spike.FrameParser().feed(raw, 0.0)
    assert len(frames) == 1
    return frames[0]


# -- crc ---------------------------------------------------------------------

def test_crc_check_value():
    assert hw_spike.crc16(b"123456789") == 0x31C3   # crc16 ccitt / xmodem check value


def test_crc_matches_library_and_stdlib():
    rng = random.Random(7)
    for n in list(range(0, 40)) + [128, 133]:
        data = bytes(rng.randrange(256) for _ in range(n))
        assert hw_spike.crc16(data) == CRC16.calc(data, 0) == binascii.crc_hqx(data, 0)


# -- frames we send ---------------------------------------------------------------

@pytest.mark.parametrize("dst", [S.DeviceType.Controller, S.DeviceType.Drone])
@pytest.mark.parametrize("dtype", [P.DataType.Joystick, P.DataType.Information, P.DataType.State])
def test_request_matches_library_send_request(dst, dtype):
    expected = Drone.sendRequest(lib_stub(), dst, dtype)
    assert hw_spike.request_frame(dst.value, dtype.value) == expected


def test_link_mode_matches_library_send_controlle_link_mode():
    assert hw_spike.mode_frame(hw_spike.MODE_LINK) == Drone.sendControlleLinkMode(lib_stub())


def test_control_mode_matches_library_command():
    # the library never sends 0x10 to the controller, so build it from its own classes
    cmd = P.Command()
    cmd.commandType = P.CommandType.ModeController
    cmd.option = S.ModeController.Control.value
    expected = lib_frame(P.DataType.Command, S.DeviceType.Base, S.DeviceType.Controller, cmd)
    assert hw_spike.mode_frame(hw_spike.MODE_CONTROL) == expected


def test_library_receiver_accepts_our_frames():
    for raw in (hw_spike.request_frame(0x20, 0x71), hw_spike.mode_frame(0x80), hw_spike.mode_frame(0x10)):
        rx = Receiver()
        states = [rx.call(b) for b in raw]
        assert states[-1] == StateLoading.Loaded
        assert rx.header.dataType.value == raw[2]
        assert rx.header.from_ == S.DeviceType.Base
        assert bytes(rx.data) == raw[6:-2]


def test_constants_match_library():
    assert hw_spike.DEV_DRONE == S.DeviceType.Drone.value
    assert hw_spike.DEV_CONTROLLER == S.DeviceType.Controller.value
    assert hw_spike.DEV_BASE == S.DeviceType.Base.value
    assert hw_spike.CMD_MODE_CONTROLLER == P.CommandType.ModeController.value
    assert hw_spike.MODE_LINK == S.ModeController.Link.value
    assert hw_spike.MODE_CONTROL == S.ModeController.Control.value
    for ours, theirs in [(hw_spike.DT_REQUEST, "Request"), (hw_spike.DT_COMMAND, "Command"),
                         (hw_spike.DT_JOYSTICK, "Joystick"), (hw_spike.DT_BUTTON, "Button"),
                         (hw_spike.DT_INFORMATION, "Information"), (hw_spike.DT_STATE, "State"),
                         (hw_spike.DT_ACK, "Ack"), (hw_spike.DT_ERROR, "Error")]:
        assert ours == P.DataType[theirs].value


def test_name_tables_match_library():
    for member in P.DataType:
        if member.name in ("None_", "EndOfType"):
            continue
        assert hw_spike.DATA_TYPE_NAMES[member.value] == member.name
    assert set(hw_spike.DATA_TYPE_NAMES) == {m.value for m in P.DataType} - {0x00, 0xDC}
    for member in S.DeviceType:
        assert hw_spike.DEVICE_NAMES[member.value] == member.name.rstrip("_")
    flags = {m.value for m in P.ButtonFlagController if m.value}
    assert set(hw_spike.BUTTON_NAMES) == flags
    for value, name in hw_spike.BUTTON_EVENTS.items():
        assert P.ButtonEvent(value).name.rstrip("_") == name
    for value, name in hw_spike.MODE_FLIGHT.items():
        assert S.ModeFlight(value).name == name
    for value, label in hw_spike.MODEL_NAMES.items():
        assert S.ModelNumber(value).name in label


# -- frames we receive (built by the library, decoded by us) ---------------------------

def test_decode_library_joystick():
    js = P.Joystick()
    js.left.x, js.left.y = -100, 37
    js.left.direction, js.left.event = P.JoystickDirection.TL, P.JoystickEvent.In
    js.right.x, js.right.y = 100, -1
    js.right.direction, js.right.event = P.JoystickDirection.CN, P.JoystickEvent.Stay
    raw = lib_frame(P.DataType.Joystick, S.DeviceType.Controller, S.DeviceType.Base, js)
    f = parse_one(raw)
    assert (f.dtype, f.src, f.dst) == (0x71, 0x20, 0x70)
    d = hw_spike.decode(f.dtype, f.payload)
    assert d == {"left_x": -100, "left_y": 37, "left_dir": 0x11, "left_event": 1,
                 "right_x": 100, "right_y": -1, "right_dir": 0x22, "right_event": 2}


@pytest.mark.parametrize("flag,event", [(P.ButtonFlagController.FrontLeftTop, P.ButtonEvent.Down),
                                        (P.ButtonFlagController.BottomRight, P.ButtonEvent.Press),
                                        (P.ButtonFlagController.MidDown, P.ButtonEvent.Up),
                                        (P.ButtonFlagController.TopLeft, P.ButtonEvent.EndContinuePress)])
def test_decode_library_button(flag, event):
    b = P.Button()
    b.button = flag.value
    b.event = event
    f = parse_one(lib_frame(P.DataType.Button, S.DeviceType.Controller, S.DeviceType.Base, b))
    d = hw_spike.decode(f.dtype, f.payload)
    assert d["code"] == flag.value
    assert d["event"] == event.value
    assert d["event_name"] == event.name


def test_button_names_match_library_helpers():
    # the library's l1_pressed() checks code 1, r1 4, h 16, up 64, p 2048
    assert [hw_spike.button_names(c) for c in (1, 4, 16, 64, 2048)] == ["L1", "R1", "H", "Up", "P"]
    assert hw_spike.button_names(1 | 4) == "L1+R1"
    assert hw_spike.button_names(0x1000) == "0x1000"


def test_decode_library_information():
    info = P.Information()
    info.modeUpdate = S.ModeUpdate.RunApplication
    info.modelNumber = S.ModelNumber.Drone_4_Controller_P3
    info.version.build, info.version.minor, info.version.major = 1, 2, 25
    info.year, info.month, info.day = 2025, 3, 4
    f = parse_one(lib_frame(P.DataType.Information, S.DeviceType.Controller, S.DeviceType.Base, info))
    d = hw_spike.decode(f.dtype, f.payload)
    assert d["model_number"] == "0x00042003"
    assert d["device_kind"] == "Controller"
    assert d["firmware"] == lib.format_firmware_version(info.version).strip() == "25.2.1"
    assert d["release_date"] == "2025-03-04"


def test_decode_library_state():
    st = P.State()
    st.modeSystem, st.modeFlight = S.ModeSystem.Running, S.ModeFlight.Ready
    st.modeControlFlight, st.modeMovement = S.ModeControlFlight.Position, S.ModeMovement.Ready
    st.headless, st.controlSpeed = S.Headless.Normal, 2
    st.sensorOrientation, st.battery = S.SensorOrientation.Normal, 77
    f = parse_one(lib_frame(P.DataType.State, S.DeviceType.Drone, S.DeviceType.Base, st))
    d = hw_spike.decode(f.dtype, f.payload)
    assert (d["mode_system"], d["mode_flight"], d["battery_pct"]) == ("Running", "Ready", 77)
    assert d["mode_control_flight"] == "0x11"


def test_decode_library_ack():
    ack = P.Ack()
    ack.systemTime, ack.dataType, ack.crc16 = 99, P.DataType.Command, 0xBEEF
    f = parse_one(lib_frame(P.DataType.Ack, S.DeviceType.Controller, S.DeviceType.Base, ack))
    assert hw_spike.decode(f.dtype, f.payload) == {"system_time": 99, "acked_type": "Command", "crc16": "0xBEEF"}


# -- parser robustness ---------------------------------------------------------------

def test_parser_resyncs_after_junk_and_bad_crc():
    good = hw_spike.build_frame(0x71, 0x20, 0x70, bytes(8))
    bad = bytearray(good)
    bad[-1] ^= 0xFF
    parser = hw_spike.FrameParser()
    frames = parser.feed(b"\x00\x0a\x0a" + bytes(bad) + b"hello" + good, 1.0)
    assert len(frames) == 1 and frames[0].payload == bytes(8)
    assert parser.crc_errors == 1
    assert parser.garbage > 0


def test_parser_handles_split_chunks():
    good = hw_spike.build_frame(0x70, 0x20, 0x70, b"\x01\x00\x01")
    parser = hw_spike.FrameParser()
    got = []
    for i, byte in enumerate(good + good):
        got += parser.feed(bytes([byte]), float(i))
    assert len(got) == 2
    assert got[0].t == len(good) - 1   # stamped when the last byte came in


def test_decode_wrong_length_is_reported_not_raised():
    assert "error" in hw_spike.decode(0x71, b"\x00\x01")
