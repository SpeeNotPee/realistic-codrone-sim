"""the csv view of codrone payloads: telemetry columns, decoders, names and summaries.

the session format (docs/log-format.md) logs raw wire values. the layouts below are the
cde-protocol wire structs (crates/cde-protocol/src/packets.rs) in wire order, flattened
the way the contract pins them (nested structs with `_`, arrays with `_0`, `_1`). the
rust side writes the same lists to crates/calibration/tests/fixtures/columns.json and a
test compares the two.

no codrone_edu import here: everything works on the raw frame bytes.
"""

import math
import struct

# DataType byte -> cde-protocol DataType::name() (crates/cde-protocol/src/ids.rs)
DATA_TYPES = {
    0x00: "None", 0x01: "Ping", 0x02: "Ack", 0x03: "Error", 0x04: "Request", 0x05: "Message",
    0x06: "Address", 0x07: "Information", 0x08: "Update", 0x09: "UpdateLocation", 0x0A: "Encrypt",
    0x0B: "SystemCount", 0x0C: "SystemInformation", 0x0D: "Registration", 0x0E: "Administrator",
    0x0F: "Monitor", 0x10: "Control", 0x11: "Command", 0x12: "Pairing", 0x13: "Rssi",
    0x14: "TimeSync", 0x15: "TransmissionPower", 0x16: "Configuration", 0x17: "Echo",
    0x1E: "CpuId", 0x1F: "Battle", 0x20: "LightManual", 0x21: "LightMode", 0x22: "LightEvent",
    0x23: "LightDefault", 0x24: "LedRainbow", 0x25: "LedFlicker", 0x26: "LedRandom",
    0x27: "LedIndividual", 0x30: "RawMotion", 0x31: "RawFlow", 0x40: "State", 0x41: "Attitude",
    0x42: "Position", 0x43: "Altitude", 0x44: "Motion", 0x45: "Range", 0x46: "Flow", 0x50: "Count",
    0x51: "Bias", 0x52: "Trim", 0x53: "Weight", 0x54: "LostConnection", 0x60: "Motor",
    0x61: "MotorSingle", 0x62: "Buzzer", 0x63: "Vibrator", 0x64: "Battery", 0x70: "Button",
    0x71: "Joystick", 0x80: "DisplayClear", 0x81: "DisplayInvert", 0x82: "DisplayDrawPoint",
    0x83: "DisplayDrawLine", 0x84: "DisplayDrawRect", 0x85: "DisplayDrawCircle",
    0x86: "DisplayDrawString", 0x87: "DisplayDrawStringAlign", 0x88: "DisplayDrawImage",
    0x90: "CardClassify", 0x91: "CardRange", 0x92: "CardRaw", 0x93: "CardColor", 0x94: "CardList",
    0x95: "CardFunctionList", 0xA0: "InformationAssembledForController",
    0xA1: "InformationAssembledForEntry", 0xA2: "InformationAssembledForByBlocks",
    0xD0: "NavigationTarget", 0xD1: "NavigationLocation", 0xD2: "NavigationMonitor",
    0xD3: "NavigationHeading", 0xD4: "NavigationCounter", 0xD5: "NavigationSatellite",
    0xD6: "NavigationLocationAdjust", 0xD8: "NavigationTargetEcef", 0xD9: "NavigationLocationEcef",
    0xDA: "GpsRtkNavigationState", 0xDB: "GpsRtkExtendedRawMeasurementData", 0xDC: "EndOfType",
}
DATA_TYPE_BYTES = {name: value for value, name in DATA_TYPES.items()}

# DeviceType byte -> name
DEVICE_TYPES = {
    0x00: "None", 0x10: "Drone", 0x20: "Controller", 0x30: "Link", 0x31: "LinkServer",
    0x32: "BleClient", 0x33: "BleServer", 0x40: "Range", 0x70: "Base", 0x80: "ByScratch",
    0x81: "Scratch", 0x82: "Entry", 0xA0: "Tester", 0xA1: "Monitor", 0xA2: "Updater",
    0xA3: "Encrypter", 0xFE: "Whispering", 0xFF: "Broadcasting",
}

# telemetry kind -> (struct format, the f32 field indexes)
LAYOUTS = {
    "State": ("<8B", ()),
    "Attitude": ("<3h", ()),
    "Position": ("<3f", (0, 1, 2)),
    "Altitude": ("<4f", (0, 1, 2, 3)),
    "Motion": ("<9h", ()),
    "RawMotion": ("<6h", ()),
    "RawFlow": ("<2f", (0, 1)),
    "Range": ("<6h", ()),
    "Trim": ("<4h", ()),
    "Count": ("<IIHHH", ()),
    "CardColor": ("<8h2BB", ()),
    "Joystick": ("<bbBBbbBB", ()),
    "Button": ("<HB", ()),
}

# the pinned column lists, `t,t_ask` not included
COLUMNS = {
    "State": ["mode_system", "mode_flight", "mode_control_flight", "mode_movement", "headless",
              "control_speed", "sensor_orientation", "battery"],
    "Attitude": ["roll", "pitch", "yaw"],
    "Position": ["x", "y", "z"],
    "Altitude": ["temperature", "pressure", "altitude", "range_height"],
    "Motion": ["accel_x", "accel_y", "accel_z", "gyro_roll", "gyro_pitch", "gyro_yaw",
               "angle_roll", "angle_pitch", "angle_yaw"],
    "RawMotion": ["accel_x", "accel_y", "accel_z", "gyro_roll", "gyro_pitch", "gyro_yaw"],
    "RawFlow": ["x", "y"],
    "Range": ["left", "front", "right", "rear", "top", "bottom"],
    "Trim": ["roll", "pitch", "yaw", "throttle"],
    "Count": ["time_system", "time_flight", "count_take_off", "count_landing", "count_accident"],
    "CardColor": ["hsvl_0_0", "hsvl_0_1", "hsvl_0_2", "hsvl_0_3", "hsvl_1_0", "hsvl_1_1",
                  "hsvl_1_2", "hsvl_1_3", "color_0", "color_1", "card"],
    "Joystick": ["left_x", "left_y", "left_direction", "left_event", "right_x", "right_y",
                 "right_direction", "right_event"],
    "Button": ["button", "event"],
}

# flight state (ModeFlight) and movement (ModeMovement) values the recorder looks at
FLIGHT_READY, FLIGHT_TAKEOFF, FLIGHT_FLIGHT, FLIGHT_LANDING, FLIGHT_STOP = 0x10, 0x12, 0x13, 0x14, 0x20
FLIGHT_NAMES = {0x00: "None", 0x10: "Ready", 0x11: "Start", 0x12: "TakeOff", 0x13: "Flight",
                0x14: "Landing", 0x15: "Flip", 0x16: "Reverse", 0x20: "Stop", 0x30: "Accident",
                0x31: "Error", 0x40: "Test"}
MOVEMENT_MOVING = 0x03

COMMAND_TYPES = {0x00: "None", 0x01: "Stop", 0x02: "ModeControlFlight", 0x03: "Headless",
                 0x04: "ControlSpeed", 0x05: "ClearBias", 0x06: "ClearTrim", 0x07: "FlightEvent",
                 0x08: "SetDefault", 0x09: "Backlight", 0x0A: "ModeController", 0x0B: "Link",
                 0x0C: "LoadDefaultColor", 0x0D: "Trim", 0xA0: "ClearCounter"}
FLIGHT_EVENTS = {0x00: "None", 0x10: "Stop", 0x11: "TakeOff", 0x12: "Landing", 0x13: "Reverse",
                 0x14: "FlipFront", 0x15: "FlipRear", 0x16: "FlipLeft", 0x17: "FlipRight",
                 0x18: "Return", 0x90: "Shot", 0x91: "UnderAttack", 0xA0: "ResetHeading"}
CMD_STOP, CMD_FLIGHT_EVENT, CMD_MODE_CONTROLLER = 0x01, 0x07, 0x0A

T_DECIMALS = 6


def file_stem(name):
    """'RawMotion' -> 'raw_motion' (session::file_stem in rust)."""
    out = []
    for i, ch in enumerate(name):
        if ch.isupper():
            if i > 0:
                out.append("_")
            out.append(ch.lower())
        else:
            out.append(ch)
    return "".join(out)


def decode(dtype, payload):
    """(kind name, raw values) for a telemetry payload, or None if it isn't one of ours."""
    name = DATA_TYPES.get(dtype)
    layout = LAYOUTS.get(name)
    if layout is None or len(payload) != struct.calcsize(layout[0]):
        return None
    return name, list(struct.unpack(layout[0], bytes(payload)))


def decode_information(payload):
    """model number, device and firmware [major, minor, build] from an Information reply."""
    if len(payload) != struct.calcsize("<BIHBBHBB"):
        return None
    _mode, model, build, minor, major, _y, _m, _d = struct.unpack("<BIHBBHBB", bytes(payload))
    device = DEVICE_TYPES.get((model >> 8) & 0xFF, "0x{:02X}".format((model >> 8) & 0xFF))
    return {"model_number": model, "device": device, "firmware": [major, minor, build]}


def _f32_text(v):
    """the shortest decimal text that reads back as the same f32."""
    if math.isnan(v):
        return ""
    if math.isinf(v):
        return "inf" if v > 0 else "-inf"
    for digits in range(1, 10):
        text = "{:.{}g}".format(v, digits)
        if struct.unpack("<f", struct.pack("<f", float(text)))[0] == v:
            return text
    return repr(v)


def _f32_cell(v):
    """the csv cell of an f32 field, the rust writer's rule (session::f32_value): the shortest
    decimal that reads back as the same f32, printed as python repr (0.76, 101325.0, 1e-05)."""
    if math.isnan(v):
        return ""
    return repr(float(_f32_text(v)))


def format_row(name, values):
    """the csv cells for one decoded telemetry row (integers as integers, f32 as decimals)."""
    floats = LAYOUTS[name][1]
    return [_f32_cell(v) if i in floats else str(int(v)) for i, v in enumerate(values)]


def fmt_t(t):
    """seconds with up to six decimals, trailing zeros dropped."""
    text = "{:.{}f}".format(t, T_DECIMALS).rstrip("0").rstrip(".")
    return "0" if text in ("", "-0") else text


def _num(v):
    return _f32_text(v) if isinstance(v, float) else str(v)


def summary(dtype, payload):
    """a short human description of a packet the pc sent (commands.csv, ignored on load)."""
    payload = bytes(payload)
    name = DATA_TYPES.get(dtype, "0x{:02X}".format(dtype))
    try:
        if name == "Request" and len(payload) == 1:
            return "request {}".format(DATA_TYPES.get(payload[0], "0x{:02X}".format(payload[0])))
        if name == "Control" and len(payload) == 4:
            r, p, y, t = struct.unpack("<4b", payload)
            return "control roll={} pitch={} yaw={} throttle={}".format(r, p, y, t)
        if name == "Control" and len(payload) == 20:
            x, y, z, v, heading, rot = struct.unpack("<4f2h", payload)
            return "position x={} y={} z={} m, {} m/s, heading {}, {} deg/s".format(
                _num(x), _num(y), _num(z), _num(v), heading, rot)
        if name == "Command" and len(payload) >= 2:
            ctype, option = payload[0], payload[1]
            cname = COMMAND_TYPES.get(ctype, "0x{:02X}".format(ctype))
            if ctype == CMD_STOP:
                return "command Stop"
            if ctype == CMD_FLIGHT_EVENT:
                return "command FlightEvent {}".format(FLIGHT_EVENTS.get(option, "0x{:02X}".format(option)))
            return "command {} 0x{:02X}".format(cname, option)
    except struct.error:
        pass
    return "{} {} byte(s)".format(name, len(payload))


def is_zero_control(dtype, payload):
    return dtype == DATA_TYPE_BYTES["Control"] and bytes(payload) == bytes(4)


def is_stop(dtype, payload):
    return dtype == DATA_TYPE_BYTES["Command"] and len(payload) >= 1 and payload[0] == CMD_STOP
