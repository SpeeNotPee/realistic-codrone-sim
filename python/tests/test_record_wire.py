"""codrone_sim.record.wire: the csv view of telemetry payloads and the names in commands.csv.

the column lists are pinned by the m6 contract (section 4) and generated on the rust side
into crates/calibration/tests/fixtures/columns.json; both are checked here.
"""

import json
import os
import re
import struct
from types import SimpleNamespace

import pytest

import support
from codrone_sim.record import wire

REPO = os.path.dirname(support.PYTHON_DIR)
COLUMNS_JSON = os.path.join(REPO, "crates", "calibration", "tests", "fixtures", "columns.json")
IDS_RS = os.path.join(REPO, "crates", "cde-protocol", "src", "ids.rs")

CONTRACT_COLUMNS = {
    "State": "mode_system,mode_flight,mode_control_flight,mode_movement,headless,control_speed,"
             "sensor_orientation,battery",
    "Attitude": "roll,pitch,yaw",
    "Position": "x,y,z",
    "Altitude": "temperature,pressure,altitude,range_height",
    "Motion": "accel_x,accel_y,accel_z,gyro_roll,gyro_pitch,gyro_yaw,angle_roll,angle_pitch,angle_yaw",
    "RawMotion": "accel_x,accel_y,accel_z,gyro_roll,gyro_pitch,gyro_yaw",
    "RawFlow": "x,y",
    "Range": "left,front,right,rear,top,bottom",
    "Trim": "roll,pitch,yaw,throttle",
    "Count": "time_system,time_flight,count_take_off,count_landing,count_accident",
    "CardColor": "hsvl_0_0,hsvl_0_1,hsvl_0_2,hsvl_0_3,hsvl_1_0,hsvl_1_1,hsvl_1_2,hsvl_1_3,color_0,color_1,card",
    "Joystick": "left_x,left_y,left_direction,left_event,right_x,right_y,right_direction,right_event",
    "Button": "button,event",
}


def test_column_lists_are_the_contract_ones():
    assert sorted(wire.COLUMNS) == sorted(CONTRACT_COLUMNS)
    for name, cols in CONTRACT_COLUMNS.items():
        assert wire.COLUMNS[name] == cols.split(","), name


def test_column_lists_match_the_rust_generated_columns_json():
    if not os.path.exists(COLUMNS_JSON):
        pytest.skip("columns.json not generated yet (M6 agent L): {}".format(COLUMNS_JSON))
    with open(COLUMNS_JSON, encoding="utf-8") as f:
        rust = json.load(f)
    for name, cols in wire.COLUMNS.items():
        assert rust.get(name) == cols, name


def test_every_struct_layout_fits_its_columns():
    for name, (fmt, _floats) in wire.LAYOUTS.items():
        assert len(struct.unpack(fmt, bytes(struct.calcsize(fmt)))) == len(wire.COLUMNS[name]), name


def test_data_type_names_are_the_cde_protocol_names():
    if not os.path.exists(IDS_RS):
        pytest.skip("not in the repo checkout")
    with open(IDS_RS, encoding="utf-8") as f:
        text = f.read()
    block = text[text.index("DataType: u8 {"):text.index("DeviceType: u8 {")]
    rust = {int(v, 16): k for k, v in re.findall(r"^\s+(\w+) = (0x[0-9A-Fa-f]+),", block, re.M)}
    assert wire.DATA_TYPES == rust
    block = text[text.index("DeviceType: u8 {"):]
    rust = {int(v, 16): k for k, v in re.findall(r"^\s+(\w+) = (0x[0-9A-Fa-f]+),", block, re.M)}
    assert wire.DEVICE_TYPES == rust


def test_state_decodes_to_raw_wire_integers():
    payload = bytes([0x12, 0x13, 0x11, 0x02, 0x02, 2, 0x01, 87])
    assert wire.decode(0x40, payload) == ("State", [0x12, 0x13, 0x11, 0x02, 0x02, 2, 0x01, 87])


def test_signed_fields_stay_signed():
    payload = struct.pack("<hhh", -5, 3, -179)
    assert wire.decode(0x41, payload) == ("Attitude", [-5, 3, -179])
    joy = struct.pack("<bbBBbbBB", -100, 100, 0x22, 2, 7, -7, 0x12, 1)
    assert wire.decode(0x71, joy) == ("Joystick", [-100, 100, 0x22, 2, 7, -7, 0x12, 1])


def test_card_color_is_flattened_front_then_rear():
    payload = struct.pack("<8h2BB", 10, 20, 30, 40, 11, 21, 31, 41, 2, 6, 0x26)
    name, values = wire.decode(0x93, payload)
    assert name == "CardColor"
    assert dict(zip(wire.COLUMNS["CardColor"], values)) == {
        "hsvl_0_0": 10, "hsvl_0_1": 20, "hsvl_0_2": 30, "hsvl_0_3": 40,
        "hsvl_1_0": 11, "hsvl_1_1": 21, "hsvl_1_2": 31, "hsvl_1_3": 41,
        "color_0": 2, "color_1": 6, "card": 0x26}


def test_wrong_sized_payloads_and_unknown_kinds_are_not_telemetry():
    # the controller's own State reply is 23 bytes; the library ignores it too
    assert wire.decode(0x40, bytes(23)) is None
    assert wire.decode(0x07, bytes(13)) is None  # Information: not a telemetry csv
    assert wire.decode(0x40, b"") is None


def test_f32_values_print_like_the_rust_writer():
    # L's rule (status 12:26): the shortest decimal that reads back as the same f32, as python repr
    payload = struct.pack("<ffff", 0.76, -1.25, 0.0, 1e-5)
    values = list(struct.unpack("<ffff", payload))
    cells = [wire._f32_cell(v) for v in values] + [wire._f32_cell(struct.unpack("<f", struct.pack("<f", 101325))[0])]
    assert cells == ["0.76", "-1.25", "0.0", "1e-05", "101325.0"]
    for cell, v in zip(cells, values):
        assert struct.unpack("<f", struct.pack("<f", float(cell)))[0] == v


RUST_SESSIONS = os.path.join(REPO, "crates", "calibration", "tests", "fixtures", "sessions")


@pytest.mark.skipif(not os.path.isdir(RUST_SESSIONS), reason="no rust-written sample sessions")
def test_every_cell_of_the_rust_written_sample_sessions_prints_the_same_here():
    import csv as csv_mod
    import glob

    checked = 0
    for path in sorted(glob.glob(os.path.join(RUST_SESSIONS, "*", "*.csv"))):
        stem = os.path.splitext(os.path.basename(path))[0]
        kind = {wire.file_stem(k): k for k in wire.LAYOUTS}.get(stem)
        if kind is None:
            continue
        floats = wire.LAYOUTS[kind][1]
        with open(path, newline="", encoding="utf-8") as f:
            reader = csv_mod.reader(f)
            next(reader)
            for row in reader:
                assert wire.fmt_t(float(row[0])) == row[0]
                if row[1]:
                    assert wire.fmt_t(float(row[1])) == row[1]
                for i, cell in enumerate(row[2:]):
                    if i in floats and cell:
                        v = struct.unpack("<f", struct.pack("<f", float(cell)))[0]
                        assert wire._f32_cell(v) == cell, (path, cell)
                        checked += 1
    assert checked > 1000


def test_integer_fields_print_as_integers():
    assert wire.format_row("State", [18, 16, 17, 1, 2, 2, 1, 87]) == ["18", "16", "17", "1", "2", "2", "1", "87"]


def test_non_finite_f32_prints_empty_or_inf():
    assert wire.format_row("RawFlow", [float("nan"), float("inf")]) == ["", "inf"]


@pytest.mark.parametrize("t,text", [(0.0, "0"), (1.5, "1.5"), (12.3456789, "12.345679"),
                                    (3.0000001, "3"), (0.000001, "0.000001")])
def test_times_have_up_to_six_decimals(t, text):
    assert wire.fmt_t(t) == text


@pytest.mark.parametrize("name,stem", [("State", "state"), ("RawFlow", "raw_flow"),
                                       ("RawMotion", "raw_motion"), ("CardColor", "card_color")])
def test_file_stems(name, stem):
    assert wire.file_stem(name) == stem


def test_information_gives_model_and_firmware():
    payload = struct.pack("<BIHBBHBB", 0x06, 0x00081003, 1, 2, 25, 2026, 12, 8)
    info = wire.decode_information(payload)
    assert info == {"model_number": 0x00081003, "device": "Drone", "firmware": [25, 2, 1]}
    payload = struct.pack("<BIHBBHBB", 0x06, 0x00042003, 7, 3, 25, 2026, 12, 8)
    assert wire.decode_information(payload)["device"] == "Controller"
    assert wire.decode_information(bytes(5)) is None


# ---------------------------------------------------------------- commands.csv summaries

def _library_frame(fn, *args):
    """the exact payload a library send* function produces, without a port."""
    cde = pytest.importorskip("codrone_edu.drone")
    out = {}

    def transfer(header, data):
        frame = cde.Drone.makeTransferDataArray(None, header, data)
        out["frame"] = bytes(frame)
        return frame

    stub = SimpleNamespace(transfer=transfer, _control=cde.ControlQuad8(), _swarm=False,
                           information_data=[0, 0, "", 0, ""])
    fn(stub, *args)
    frame = out["frame"]
    return frame[2], frame[5], frame[6:-2]


def test_summaries_of_library_packets():
    cde = pytest.importorskip("codrone_edu.drone")
    from codrone_edu.protocol import DataType, DeviceType
    dtype, to, payload = _library_frame(cde.Drone.sendRequest, DeviceType.Drone, DataType.State)
    assert (wire.DATA_TYPES[dtype], wire.DEVICE_TYPES[to], payload) == ("Request", "Drone", b"\x40")
    assert wire.summary(dtype, payload) == "request State"
    dtype, to, payload = _library_frame(cde.Drone.sendControl, 10, -20, 30, -40)
    assert wire.summary(dtype, payload) == "control roll=10 pitch=-20 yaw=30 throttle=-40"
    dtype, to, payload = _library_frame(cde.Drone.sendTakeOff)
    assert wire.summary(dtype, payload) == "command FlightEvent TakeOff"
    dtype, to, payload = _library_frame(cde.Drone.sendStop)
    assert wire.summary(dtype, payload) == "command Stop"
    dtype, to, payload = _library_frame(cde.Drone.sendControlPosition, 1.0, 0, 0, 0.5, 0, 0)
    assert wire.summary(dtype, payload) == "position x=1 y=0 z=0 m, 0.5 m/s, heading 0, 0 deg/s"


def test_summary_never_fails_on_odd_payloads():
    assert wire.summary(0x10, b"\x01") == "Control 1 byte(s)"
    assert wire.summary(0xEE, b"") == "0xEE 0 byte(s)"
