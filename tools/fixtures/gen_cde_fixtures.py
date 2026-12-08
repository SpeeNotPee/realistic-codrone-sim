#!/usr/bin/env python3
# builds codrone packets with the installed codrone_edu library's own encoders
# (protocol classes' toArray + Drone.makeTransferDataArray) and writes them to
# crates/cde-protocol/tests/fixtures/library_packets.json for the rust tests.
#
# every packet is cross checked against the library itself:
# - the library's Receiver must accept the frame
# - if a Drone.send*/helper function sends it, its bytes must match exactly
# - if the library has a parser for it, the parsed fields must match
# the library is only called, never copied. python 3.9+.
#
#   .venv/bin/python tools/fixtures/gen_cde_fixtures.py [--out PATH]

import argparse
import enum
import importlib
import importlib.metadata
import json
import random
import re
import struct
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
DEFAULT_OUT = REPO / "crates" / "cde-protocol" / "tests" / "fixtures" / "library_packets.json"

F32_MAX = 3.4028234663852886e38
F32_TINY = 1.401298464324817e-45  # smallest subnormal


class Lib:
    """the codrone_edu modules we use, imported on demand"""

    def __init__(self):
        self.P = importlib.import_module("codrone_edu.protocol")
        self.drone_mod = importlib.import_module("codrone_edu.drone")
        self.receiver = importlib.import_module("codrone_edu.receiver")
        self.storage = importlib.import_module("codrone_edu.storage")
        self.version = importlib.metadata.version("codrone-edu")


class CaptureSerial:
    """stands in for pyserial: records every write, never opens a port"""

    def __init__(self):
        self.out = []
        self.open = True

    def isOpen(self):
        return self.open

    def write(self, data):
        self.out.append(bytes(data))

    def close(self):
        self.open = False


def make_drone(lib):
    # Drone() doesn't touch serial ports, only pair()/open() do
    drone = lib.drone_mod.Drone(flagShowDepLibraryVersion=False)
    drone._serialport = CaptureSerial()
    return drone


# ---------------------------------------------------------------- the cases


def case(variant, cls, dt, frm, to, desc, attrs, send=None, pack=None):
    # pack: struct format to use when the library's toArray is broken
    return {
        "variant": variant,
        "cls": cls,
        "dt": dt,
        "frm": frm,
        "to": to,
        "desc": desc,
        "attrs": attrs,
        "send": send,
        "pack": pack,
    }


def common_cases(P):
    D, DT = P.DeviceType, P.DataType
    B, DR, CO = D.Base, D.Drone, D.Controller
    return [
        case("Ping", "Ping", DT.Ping, B, DR, "ping, library sends 0", {"systemTime": 0},
             send=("sendPing", (DR,))),
        case("Ping", "Ping", DT.Ping, DR, B, "ping max time", {"systemTime": 2**64 - 1}),
        case("Ack", "Ack", DT.Ack, DR, B, "ack for a control packet",
             {"systemTime": 123456, "dataType": DT.Control, "crc16": 0x2435}),
        case("Ack", "Ack", DT.Ack, DR, B, "ack max",
             {"systemTime": 2**64 - 1, "dataType": DT.EndOfType, "crc16": 0xFFFF}),
        case("Error", "Error", DT.Error, DR, B, "error, calibrating + low battery",
             {"systemTime": 1000, "errorFlagsForSensor": 0x08, "errorFlagsForState": 0x08}),
        case("Error", "Error", DT.Error, DR, B, "error all bits",
             {"systemTime": 2**64 - 1, "errorFlagsForSensor": 2**32 - 1, "errorFlagsForState": 2**32 - 1}),
        case("Request", "Request", DT.Request, B, DR, "get_state_data request", {"dataType": DT.State},
             send=("sendRequest", (DR, DT.State))),
        case("Request", "Request", DT.Request, B, DR, "get_joystick_data asks the drone", {"dataType": DT.Joystick},
             send=("sendRequest", (DR, DT.Joystick))),
        case("Request", "Request", DT.Request, B, CO, "get_lostconnection_data asks the controller",
             {"dataType": DT.LostConnection}, send=("sendRequest", (CO, DT.LostConnection))),
        case("Request", "Request", DT.Request, B, CO, "controller information request",
             {"dataType": DT.Information}, send=("sendRequest", (CO, DT.Information))),
        case("Request", "Request", DT.Request, B, DR, "request None_", {"dataType": DT.None_}),
        case("RequestOption", "RequestOption", DT.Request, B, DR, "request with option (unused)",
             {"dataType": DT.Motion, "option": 2**32 - 1}),
        case("Message", "Message", DT.Message, DR, B, "message text", {"message": "hello drone"}),
        case("Message", "Message", DT.Message, DR, B, "empty message", {"message": ""}),
        case("Address", "Address", DT.Address, DR, B, "edu address 16 bytes", {"address": bytes(range(16))}),
        case("Address", "Address", DT.Address, CO, B, "jrotc address 5 bytes", {"address": b"\xff\x00\x10\x20\x30"}),
        case("Information", "Information", DT.Information, DR, B, "edu drone 25.2.1",
             {"modeUpdate": P.ModeUpdate.RunApplication, "modelNumber": P.ModelNumber.Drone_8_Drone_P3,
              "version": {"build": 1, "minor": 2, "major": 25}, "year": 2025, "month": 2, "day": 1}),
        case("Information", "Information", DT.Information, CO, B, "edu controller",
             {"modeUpdate": P.ModeUpdate.RunApplication, "modelNumber": P.ModelNumber.Drone_4_Controller_P3,
              "version": {"build": 65535, "minor": 255, "major": 255}, "year": 65535, "month": 12, "day": 31}),
        case("Information", "Information", DT.Information, DR, B, "jrotc drone",
             {"modeUpdate": P.ModeUpdate.Ready, "modelNumber": P.ModelNumber.Drone_12_Drone_P1,
              "version": {"build": 0, "minor": 0, "major": 0}, "year": 0, "month": 0, "day": 0}),
        case("UpdateLocation", "UpdateLocation", DT.UpdateLocation, DR, B, "update location",
             {"indexBlockNext": 513}),
        case("SystemInformation", "SystemInformation", DT.SystemInformation, DR, B, "crc32s",
             {"crc32bootloader": 0xDEADBEEF, "crc32application": 0}),
        case("Registration", "RegistrationInformation", DT.Registration, DR, B, "registration",
             {"address": bytes(range(100, 116)), "year": 2024, "month": 7, "key": 255, "flagValid": True}),
        case("CpuId", "CpuID", DT.CpuID, DR, B, "cpu id", {"cpu_id": bytes(range(0xF0, 0xFC))}),
        case("Pairing", "Pairing", DT.Pairing, B, DR, "pairing",
             {"address0": 1, "address1": 0x1234, "address2": 0xFFFF, "scramble": 7,
              "channel0": 10, "channel1": 20, "channel2": 30, "channel3": 255},
             send=("sendPairing", (DR, 1, 0x1234, 0xFFFF, 7, 10, 20, 30, 255))),
        case("PairingCdep", "PairingCDEP", DT.Pairing, B, DR, "plus pairing layout",
             {"connectorDeviceType": D.Controller, "address": bytearray(b"\x01\x02\x03\x04\x05"),
              "channelArray": bytearray(range(8))}),
        case("Rssi", "Rssi", DT.Rssi, CO, B, "rssi -60 dBm", {"rssi": -60}),
        case("Rssi", "Rssi", DT.Rssi, CO, B, "rssi extremes", {"rssi": -128}),
        case("Rssi", "Rssi", DT.Rssi, CO, B, "rssi max", {"rssi": 127}),
    ]


def command_cases(P):
    D, DT, CT = P.DeviceType, P.DataType, P.CommandType
    B, DR, CO = D.Base, D.Drone, D.Controller
    FE = P.FlightEvent

    def cmd(desc, ctype, option, send=None, frm=B, to=DR):
        return case("Command", "Command", DT.Command, frm, to, desc,
                    {"commandType": ctype, "option": option}, send=send)

    return [
        cmd("takeoff", CT.FlightEvent, FE.TakeOff.value, ("sendTakeOff", ())),
        cmd("landing (after a zero control)", CT.FlightEvent, FE.Landing.value, ("sendLanding", ())),
        cmd("stop", CT.Stop, 0, ("sendStop", ())),
        cmd("emergency_stop ends with stop", CT.Stop, 0, ("emergency_stop", ())),
        cmd("flip front", CT.FlightEvent, FE.FlipFront.value, ("sendFlip", (FE.FlipFront,))),
        cmd("flip rear", CT.FlightEvent, FE.FlipRear.value, ("sendFlightEvent", (FE.FlipRear,))),
        cmd("speed level 2 (pair)", CT.ControlSpeed, 2, ("speed_change", (2,))),
        cmd("speed level 3", CT.ControlSpeed, 3, ("sendCommand", (CT.ControlSpeed, 3))),
        cmd("position mode (pair)", CT.ModeControlFlight, P.ModeControlFlight.Position.value,
            ("control_change", (P.ModeControlFlight.Position,))),
        cmd("attitude mode", CT.ModeControlFlight, P.ModeControlFlight.Attitude.value,
            ("sendModeControlFlight", (P.ModeControlFlight.Attitude,))),
        cmd("headless normal (pair)", CT.Headless, P.Headless.Normal.value, ("headless_change", (P.Headless.Normal,))),
        cmd("headless on", CT.Headless, P.Headless.Headless.value, ("sendHeadless", (P.Headless.Headless,))),
        cmd("clear bias", CT.ClearBias, 0, ("sendClearBias", ())),
        cmd("clear trim, from Tester", CT.ClearTrim, 0, ("sendClearTrim", ()), frm=D.Tester),
        cmd("set default", CT.SetDefault, 0, ("sendSetDefault", (DR,))),
        cmd("backlight on", CT.Backlight, 1, ("sendBacklight", (True,)), to=CO),
        cmd("controller LINK mode", CT.ModeController, 0x80, ("sendControlleLinkMode", ()), to=CO),
        cmd("ModeController via sendCommand goes to the drone", CT.ModeController, 0x80,
            ("sendCommand", (CT.ModeController, 0x80))),
        cmd("remote control mode (0x10), built by hand", CT.ModeController, 0x10, to=CO),
        cmd("reset heading", CT.FlightEvent, FE.ResetHeading.value, ("sendFlightEvent", (FE.ResetHeading,))),
        cmd("command max", CT.EndOfType, 255),
        case("CommandLightEvent", "CommandLightEvent", DT.Command, B, DR, "command + light event",
             {"command": {"commandType": CT.FlightEvent, "option": FE.TakeOff.value},
              "event": {"event": P.LightModeDrone.BodyFlicker.value, "interval": 500, "repeat": 3}},
             send=("sendCommandLightEvent", (CT.FlightEvent, FE.TakeOff.value, P.LightModeDrone.BodyFlicker, 500, 3))),
        case("CommandLightEventColor", "CommandLightEventColor", DT.Command, B, CO, "command + light event + rgb",
             {"command": {"commandType": CT.Stop, "option": 0},
              "event": {"event": P.LightModeController.BodyDimming.value, "interval": 65535, "repeat": 255},
              "color": {"r": 255, "g": 128, "b": 0}},
             send=("sendCommandLightEventColor",
                   (CT.Stop, 0, P.LightModeController.BodyDimming, 65535, 255, 255, 128, 0))),
        case("CommandLightEventColors", "CommandLightEventColors", DT.Command, B, DR,
             "command + light event + named colour",
             {"command": {"commandType": CT.ClearBias, "option": 0},
              "event": {"event": 0x22, "interval": 1, "repeat": 0}, "colors": P.Colors.YellowGreen},
             send=("sendCommandLightEventColors", (CT.ClearBias, 0, 0x22, 1, 0, P.Colors.YellowGreen))),
    ]


def control_cases(P):
    D, DT = P.DeviceType, P.DataType
    B, DR = D.Base, D.Drone

    def quad(desc, r, p, y, t, send=True):
        return case("ControlQuad8", "ControlQuad8", DT.Control, B, DR, desc,
                    {"roll": r, "pitch": p, "yaw": y, "throttle": t},
                    send=("sendControl", (r, p, y, t)) if send else None)

    def pos(desc, x, y, z, v, h, rv, send=None):
        return case("ControlPosition", "ControlPosition", DT.Control, B, DR, desc,
                    {"positionX": x, "positionY": y, "positionZ": z, "velocity": v,
                     "heading": h, "rotationalVelocity": rv}, send=send)

    return [
        quad("sticks mixed", 1, -2, 3, -100),
        quad("sticks zero (hover)", 0, 0, 0, 0),
        quad("sticks max", 100, 100, 100, 100),
        quad("sticks wire extremes (library clamps set_* to 100)", -128, 127, -128, 127),
        case("ControlQuad8", "ControlQuad8", DT.Control, B, DR, "hover(0)",
             {"roll": 0, "pitch": 0, "yaw": 0, "throttle": 0}, send=("hover", (0,))),
        case("ControlQuad8AndRequestData", "ControlQuad8AndRequestData", DT.Control, B, DR,
             "sticks + request (unused, library packs data type as signed)",
             {"roll": -100, "pitch": 50, "yaw": 0, "throttle": 100, "dataType": 0x40}),
        case("ControlPosition16", "ControlPosition16", DT.Control, B, DR, "int16 position (unused)",
             {"positionX": -32768, "positionY": 32767, "positionZ": 0, "velocity": 100,
              "heading": -90, "rotationalVelocity": 30}),
        pos("move 0.5 m forward", 0.5, 0.0, 0.0, 0.5, 0, 0,
            send=("sendControlPosition", (0.5, 0, 0, 0.5, 0, 0))),
        pos("move with turn", 0.5, -0.25, 0.0, 0.5, 90, 30,
            send=("sendControlPosition", (0.5, -0.25, 0, 0.5, 90, 30))),
        pos("0.1 rounds to f32", 0.1, -0.1, 1.7, 2.0, -360, 360,
            send=("sendControlPosition", (0.1, -0.1, 1.7, 2.0, -360, 360))),
        pos("float extremes", F32_MAX, -F32_MAX, F32_TINY, -0.0, 32767, -32768),
    ]


def light_cases(P):
    D, DT = P.DeviceType, P.DataType
    B, DR, CO = D.Base, D.Drone, D.Controller
    LMD, LMC = P.LightModeDrone, P.LightModeController

    def mode_color(variant, dt, to, desc, mode, interval, rgb, send=None):
        return case(variant, "LightModeColor", dt, B, to, desc,
                    {"mode": {"mode": mode, "interval": interval},
                     "color": {"r": rgb[0], "g": rgb[1], "b": rgb[2]}}, send=send)

    def five(variant, cls, dt, desc, rgb, interval):
        return case(variant, cls, dt, B, DR, desc,
                    {"color": {"r": rgb[0], "g": rgb[1], "b": rgb[2]}, "interval": interval})

    return [
        case("LightManual", "LightManual", DT.LightManual, B, DR, "manual body red",
             {"flags": 0x0002, "brightness": 200}, send=("sendLightManual", (DR, 0x0002, 200))),
        case("LightManual", "LightManual", DT.LightManual, B, CO, "manual max",
             {"flags": 0xFFFF, "brightness": 255}, send=("sendLightManual", (CO, 0xFFFF, 255))),
        case("LightMode", "LightMode", DT.LightMode, B, DR, "plain light mode (no sender)",
             {"mode": LMD.BodyRainbow.value, "interval": 7}),
        mode_color("LightModeColor", DT.LightMode, DR, "light mode colour (int mode only)",
                   0x22, 10, (1, 2, 3), send=("sendLightModeColor", (0x22, 10, 1, 2, 3))),
        case("LightModeColors", "LightModeColors", DT.LightMode, B, DR, "light mode named colour",
             {"mode": {"mode": LMD.BodyHold.value, "interval": 100}, "colors": P.Colors.Red},
             send=("sendLightModeColors", (LMD.BodyHold, 100, P.Colors.Red))),
        case("LightModeColors", "LightModeColors", DT.LightMode, B, CO, "controller named colour",
             {"mode": {"mode": LMC.BodyFlicker.value, "interval": 65535}, "colors": P.Colors.AliceBlue},
             send=("sendLightModeColors", (LMC.BodyFlicker, 65535, P.Colors.AliceBlue))),
        case("LightEvent", "LightEvent", DT.LightEvent, B, DR, "plain light event (no sender)",
             {"event": LMD.BodyFlickerDouble.value, "interval": 600, "repeat": 2}),
        case("LightEventColor", "LightEventColor", DT.LightEvent, B, DR, "light event rgb",
             {"event": {"event": LMD.BodyFlicker.value, "interval": 300, "repeat": 5},
              "color": {"r": 0, "g": 255, "b": 0}},
             send=("sendLightEventColor", (LMD.BodyFlicker, 300, 5, 0, 255, 0))),
        case("LightEventColors", "LightEventColors", DT.LightEvent, B, CO, "light event named colour",
             {"event": {"event": LMC.BodyDimming.value, "interval": 0, "repeat": 255}, "colors": P.Colors.Black},
             send=("sendLightEventColors", (LMC.BodyDimming, 0, 255, P.Colors.Black))),
        mode_color("LightDefaultColor", DT.LightDefault, DR, "set_drone_LED red, brightness in interval",
                   LMD.BodyHold.value, 100, (255, 0, 0), send=("set_drone_LED", (255, 0, 0, 100))),
        mode_color("LightDefaultColor", DT.LightDefault, DR, "set_drone_LED_mode rainbow speed 5",
                   LMD.BodyRainbow.value, 42, (1, 2, 3), send=("set_drone_LED_mode", (1, 2, 3, "rainbow", 5))),
        mode_color("LightDefaultColor", DT.LightDefault, CO, "set_controller_LED",
                   LMC.BodyHold.value, 255, (0, 0, 255), send=("set_controller_LED", (0, 0, 255, 255))),
        mode_color("LightDefaultColor", DT.LightDefault, CO, "set_controller_LED_mode blink speed 1",
                   LMC.BodyFlicker.value, 1000, (9, 8, 7), send=("set_controller_LED_mode", (9, 8, 7, "blink", 1))),
        mode_color("LightDefaultColor", DT.LightDefault, DR, "drone_LED_off",
                   LMD.BodyHold.value, 0, (0, 0, 0), send=("drone_LED_off", ())),
        mode_color("LightDefaultColor", DT.LightDefault, CO, "controller_LED_off",
                   LMC.BodyHold.value, 0, (0, 0, 0), send=("controller_LED_off", ())),
        five("LightRainbow", "LightRainbow", DT.LED_rainbow, "plus rainbow", (10, 20, 30), 100),
        five("LightFlicker", "LightFlicker", DT.LED_flicker, "plus flicker", (255, 255, 255), 65535),
        five("LightRandom", "LightRandom", DT.LED_random, "plus random", (0, 0, 0), 0),
        case("LightIndividual", "LightIndividual", DT.LED_individual, B, DR, "plus individual leds",
             {"colors": [{"r": i, "g": 2 * i, "b": 255 - i} for i in range(5)], "interval": 500}),
    ]


def display_cases(P):
    D, DT = P.DeviceType, P.DataType
    B, CO = D.Base, D.Controller
    PX, LN = P.DisplayPixel, P.DisplayLine

    def disp(variant, cls, dt, desc, attrs, send=None):
        return case(variant, cls, dt, B, CO, desc, attrs, send=send)

    return [
        disp("DisplayClearAll", "DisplayClearAll", DT.DisplayClear, "clear screen white", {"pixel": PX.White},
             send=("controller_clear_screen", ())),
        disp("DisplayClearAll", "DisplayClearAll", DT.DisplayClear, "clear screen black", {"pixel": PX.Black},
             send=("sendDisplayClearAll", (PX.Black,))),
        disp("DisplayClear", "DisplayClear", DT.DisplayClear, "clear area",
             {"x": 10, "y": 5, "width": 50, "height": 20, "pixel": PX.Inverse},
             send=("sendDisplayClear", (10, 5, 50, 20, PX.Inverse))),
        disp("DisplayClear", "DisplayClear", DT.DisplayClear, "clear area extremes",
             {"x": -32768, "y": 32767, "width": -1, "height": 0, "pixel": PX.Outline}),
        disp("DisplayInvert", "DisplayInvert", DT.DisplayInvert, "invert",
             {"x": 0, "y": 0, "width": 127, "height": 63}, send=("sendDisplayInvert", (0, 0, 127, 63))),
        disp("DisplayDrawPoint", "DisplayDrawPoint", DT.DisplayDrawPoint, "point black",
             {"x": 126, "y": 62, "pixel": PX.Black}, send=("sendDisplayDrawPoint", (126, 62))),
        disp("DisplayDrawPoint", "DisplayDrawPoint", DT.DisplayDrawPoint, "point negative",
             {"x": -1, "y": -32768, "pixel": PX.White}, send=("sendDisplayDrawPoint", (-1, -32768, PX.White))),
        disp("DisplayDrawLine", "DisplayDrawLine", DT.DisplayDrawLine, "dashed line",
             {"x1": 0, "y1": 0, "x2": 127, "y2": 63, "pixel": PX.Black, "line": LN.Dashed},
             send=("sendDisplayDrawLine", (0, 0, 127, 63, PX.Black, LN.Dashed))),
        disp("DisplayDrawRect", "DisplayDrawRect", DT.DisplayDrawRect, "filled rect",
             {"x": 5, "y": 6, "width": 30, "height": 10, "pixel": PX.Black, "flagFill": True, "line": LN.Solid},
             send=("sendDisplayDrawRect", (5, 6, 30, 10, PX.Black, True, LN.Solid))),
        disp("DisplayDrawRect", "DisplayDrawRect", DT.DisplayDrawRect, "outline rect dotted",
             {"x": -5, "y": -6, "width": 300, "height": 100, "pixel": PX.White, "flagFill": False, "line": LN.Dotted},
             send=("sendDisplayDrawRect", (-5, -6, 300, 100, PX.White, False, LN.Dotted))),
        disp("DisplayDrawCircle", "DisplayDrawCircle", DT.DisplayDrawCircle, "filled circle",
             {"x": 64, "y": 32, "radius": 20, "pixel": PX.Black, "flagFill": True},
             send=("sendDisplayDrawCircle", (64, 32, 20))),
        disp("DisplayDrawCircle", "DisplayDrawCircle", DT.DisplayDrawCircle, "empty circle",
             {"x": 0, "y": 0, "radius": 32767, "pixel": PX.Inverse, "flagFill": False},
             send=("sendDisplayDrawCircle", (0, 0, 32767, PX.Inverse, False))),
        disp("DisplayDrawString", "DisplayDrawString", DT.DisplayDrawString, "short string",
             {"x": 1, "y": 2, "font": P.DisplayFont.LiberationMono5x8, "pixel": PX.Black, "message": "Hi"},
             send=("sendDisplayDrawString", (1, 2, "Hi"))),
        disp("DisplayDrawString", "DisplayDrawString", DT.DisplayDrawString, "empty string",
             {"x": 0, "y": 0, "font": P.DisplayFont.LiberationMono10x16, "pixel": PX.White, "message": ""},
             send=("sendDisplayDrawString", (0, 0, "", P.DisplayFont.LiberationMono10x16, PX.White))),
        disp("DisplayDrawString", "DisplayDrawString", DT.DisplayDrawString, "longest string that fits 128",
             {"x": -3, "y": 70, "font": P.DisplayFont.LiberationMono5x8, "pixel": PX.Black, "message": "x" * 122},
             send=("sendDisplayDrawString", (-3, 70, "x" * 122))),
        disp("DisplayDrawStringAlign", "DisplayDrawStringAlign", DT.DisplayDrawStringAlign, "centered",
             {"x_start": 0, "x_end": 127, "y": 30, "align": P.DisplayAlign.Center,
              "font": P.DisplayFont.LiberationMono5x8, "pixel": PX.Black, "message": "Score 12"},
             send=("sendDisplayDrawStringAlign", (0, 127, 30, "Score 12"))),
        disp("DisplayDrawStringAlign", "DisplayDrawStringAlign", DT.DisplayDrawStringAlign, "right aligned",
             {"x_start": -10, "x_end": 200, "y": -1, "align": P.DisplayAlign.Right,
              "font": P.DisplayFont.LiberationMono10x16, "pixel": PX.White, "message": "S2"},
             send=("sendDisplayDrawStringAlign",
                   (-10, 200, -1, "S2", P.DisplayAlign.Right, P.DisplayFont.LiberationMono10x16, PX.White))),
        disp("DisplayImage", "DisplayImage", DT.DisplayDrawImage, "image bytes (no library sender)",
             {"x": 0, "y": 0, "width": 8, "height": 2, "image": bytearray([0xFF, 0x00])}),
    ]


def device_cases(P):
    D, DT = P.DeviceType, P.DataType
    B, DR, CO, T = D.Base, D.Drone, D.Controller, D.Tester
    BM, VM = P.BuzzerMode, P.VibratorMode

    def buzz(desc, frm, to, mode, value, time, send=None):
        return case("Buzzer", "Buzzer", DT.Buzzer, frm, to, desc,
                    {"mode": mode, "value": value, "time": time}, send=send)

    def vib(desc, mode, on, off, total, send):
        return case("Vibrator", "Vibrator", DT.Vibrator, B, CO, desc,
                    {"mode": mode, "on": on, "off": off, "total": total}, send=send)

    return [
        buzz("controller buzzer hz", B, CO, BM.Hz, 440, 100, ("sendBuzzer", (BM.Hz, 440, 100))),
        buzz("controller_buzzer note", B, CO, BM.Scale, P.Note.A4.value, 1, ("controller_buzzer", (P.Note.A4, 1))),
        buzz("drone_buzzer hz, from Tester", T, DR, BM.Hz, 440, 1, ("drone_buzzer", (440, 1))),
        buzz("start_drone_buzzer, time 65535", T, DR, BM.Scale, P.Note.C4.value, 65535,
             ("start_drone_buzzer", (P.Note.C4,))),
        buzz("stop_drone_buzzer", T, DR, BM.Mute, BM.Mute.value, 1, ("stop_drone_buzzer", ())),
        buzz("start_controller_buzzer", T, CO, BM.Hz, 880, 65535, ("start_controller_buzzer", (880,))),
        buzz("stop_controller_buzzer", T, CO, BM.Mute, 1, 1, ("stop_controller_buzzer", ())),
        buzz("mute", B, CO, BM.Mute, P.BuzzerScale.Mute.value, 50, ("sendBuzzerMute", (50,))),
        buzz("mute reserve", B, CO, BM.MuteReserve, P.BuzzerScale.Mute.value, 0, ("sendBuzzerMuteReserve", (0,))),
        buzz("scale", B, CO, BM.Scale, P.BuzzerScale.C4.value, 100, ("sendBuzzerScale", (P.BuzzerScale.C4, 100))),
        buzz("scale reserve", B, CO, BM.ScaleReserve, P.BuzzerScale.B8.value, 65535,
             ("sendBuzzerScaleReserve", (P.BuzzerScale.B8, 65535))),
        buzz("hz reserve max", B, CO, BM.HzReserve, 65535, 65535, ("sendBuzzerHzReserve", (65535, 65535))),
        buzz("hz zero", B, CO, BM.Hz, 0, 0, ("sendBuzzerHz", (0, 0))),
        vib("vibrate", VM.Instantally, 100, 50, 500, ("sendVibrator", (100, 50, 500))),
        vib("vibrate reserve max", VM.Continually, 65535, 65535, 65535, ("sendVibratorReserve", (65535, 65535, 65535))),
        case("Button", "Button", DT.Button, CO, B, "L1 down", {"button": 0x0001, "event": P.ButtonEvent.Down}),
        case("Button", "Button", DT.Button, CO, B, "P press", {"button": 0x0800, "event": P.ButtonEvent.Press}),
        case("Button", "Button", DT.Button, CO, B, "power up", {"button": 0x0020, "event": P.ButtonEvent.Up}),
        case("Button", "Button", DT.Button, CO, B, "all bits, end continue press",
             {"button": 0xFFFF, "event": P.ButtonEvent.EndContinuePress}),
        case("Joystick", "Joystick", DT.Joystick, CO, B, "sticks centred",
             {"left": {"x": 0, "y": 0, "direction": P.JoystickDirection.CN, "event": P.JoystickEvent.Stay},
              "right": {"x": 0, "y": 0, "direction": P.JoystickDirection.CN, "event": P.JoystickEvent.None_}}),
        case("Joystick", "Joystick", DT.Joystick, CO, B, "sticks corners",
             {"left": {"x": -100, "y": 100, "direction": P.JoystickDirection.TL, "event": P.JoystickEvent.In},
              "right": {"x": 100, "y": -100, "direction": P.JoystickDirection.BR, "event": P.JoystickEvent.Out}}),
        case("Joystick", "Joystick", DT.Joystick, CO, B, "wire extremes",
             {"left": {"x": -128, "y": 127, "direction": P.JoystickDirection.None_, "event": P.JoystickEvent.EndOfType},
              "right": {"x": 127, "y": -128, "direction": P.JoystickDirection.BM, "event": P.JoystickEvent.None_}}),
        case("Motor", "Motor", DT.Motor, B, DR, "set_motor_speed",
             {"motor": [{"value": v} for v in (1, 2, 3, 4)]}, send=("set_motor_speed", (1, 2, 3, 4, 0))),
        case("Motor", "Motor", DT.Motor, B, DR, "motor extremes",
             {"motor": [{"value": v} for v in (-32768, 32767, 0, -1)]}, send=("sendMotor", (-32768, 32767, 0, -1))),
        case("MotorSingle", "MotorSingle", DT.MotorSingle, B, DR, "one motor",
             {"target": 3, "value": 2000}, send=("sendMotorSingle", (3, 2000))),
        case("MotorSingle", "MotorSingle", DT.MotorSingle, B, DR, "one motor negative",
             {"target": 255, "value": -32768}, send=("sendMotorSingle", (255, -32768))),
    ]


def sensor_cases(P):
    D, DT = P.DeviceType, P.DataType
    B, DR, CO = D.Base, D.Drone, D.Controller

    def reply(variant, cls, desc, attrs, frm=DR):
        return case(variant, cls, getattr(DT, variant), frm, B, desc, attrs)

    def six(names, values):
        return dict(zip(names, values))

    raw6 = ("accelX", "accelY", "accelZ", "gyroRoll", "gyroPitch", "gyroYaw")
    motion9 = raw6 + ("angleRoll", "anglePitch", "angleYaw")
    range6 = ("left", "front", "right", "rear", "top", "bottom")
    state_ready = {
        "modeSystem": P.ModeSystem.Running, "modeFlight": P.ModeFlight.Ready,
        "modeControlFlight": P.ModeControlFlight.Position, "modeMovement": P.ModeMovement.Ready,
        "headless": P.Headless.Normal, "controlSpeed": 2,
        "sensorOrientation": P.SensorOrientation.Normal, "battery": 87,
    }
    state_moving = dict(state_ready, modeFlight=P.ModeFlight.Flight, modeMovement=P.ModeMovement.Moving,
                        controlSpeed=3, battery=100)
    state_zero = dict(state_ready, modeSystem=P.ModeSystem.None_, modeFlight=P.ModeFlight.None_,
                      modeControlFlight=P.ModeControlFlight.None_, modeMovement=P.ModeMovement.None_,
                      headless=P.Headless.None_, controlSpeed=0, sensorOrientation=P.SensorOrientation.None_,
                      battery=0)
    state_max = dict(state_ready, modeSystem=P.ModeSystem.Error, modeFlight=P.ModeFlight.EndOfType,
                     modeControlFlight=P.ModeControlFlight.EndOfType, modeMovement=P.ModeMovement.EndOfType,
                     headless=P.Headless.EndOfType, controlSpeed=255,
                     sensorOrientation=P.SensorOrientation.EndOfType, battery=255)
    return [
        reply("RawMotion", "RawMotion", "raw motion", six(raw6, (1, -1, 4096, -32768, 32767, 0))),
        reply("RawFlow", "RawFlow", "raw flow", {"x": 0.012, "y": -0.5}),
        reply("RawFlow", "RawFlow", "raw flow extremes", {"x": F32_MAX, "y": -F32_TINY}),
        reply("State", "State", "ready after pair", state_ready),
        reply("State", "State", "flying and moving", state_moving),
        reply("State", "State", "all None_", state_zero),
        reply("State", "State", "highest enum values", state_max),
        reply("Attitude", "Attitude", "attitude", {"roll": -180, "pitch": 45, "yaw": 179}),
        reply("Attitude", "Attitude", "attitude extremes", {"roll": -32768, "pitch": 32767, "yaw": 0}),
        reply("Position", "Position", "position m", {"x": 1.37, "y": -0.25, "z": 0.75}),
        reply("Position", "Position", "position zero and -0", {"x": 0.0, "y": -0.0, "z": F32_TINY}),
        reply("Altitude", "Altitude", "altitude",
              {"temperature": 31.5, "pressure": 100512.25, "altitude": 68.4, "rangeHeight": 0.76}),
        reply("Altitude", "Altitude", "altitude extremes",
              {"temperature": -F32_MAX, "pressure": F32_MAX, "altitude": -0.0, "rangeHeight": 0.0}),
        reply("Motion", "Motion", "motion at rest", six(motion9, (0, 0, 98, 0, 0, 0, 0, 0, 0))),
        reply("Motion", "Motion", "motion extremes",
              six(motion9, (-12, 3, 98, -2000, 2000, 0, -180, 45, 179))),
        reply("Motion", "Motion", "motion wire limits",
              six(motion9, (-32768, 32767, -1, 1, -32768, 32767, 0, -32768, 32767))),
        reply("Range", "Range", "front nothing in view 9999 mm, landed bottom 0",
              six(range6, (0, 9999, 0, 0, 0, 0))),
        reply("Range", "Range", "range extremes", six(range6, (-32768, 32767, -1, 1000, 0, 760))),
        reply("Flow", "Flow", "flow (library class unusable, built with to_array)",
              {"x": 0.5, "y": -0.5, "z": 1.0}),
        reply("Count", "Count", "counters",
              {"timeSystem": 3600, "timeFlight": 125, "countTakeOff": 42, "countLanding": 41, "countAccident": 1}),
        reply("Count", "Count", "counters max",
              {"timeSystem": 2**32 - 1, "timeFlight": 2**32 - 1, "countTakeOff": 65535,
               "countLanding": 65535, "countAccident": 65535}),
        reply("Bias", "Bias", "bias", six(raw6, (-5, 5, -32768, 32767, 0, 1))),
        reply("Trim", "Trim", "trim reply", {"roll": 5, "pitch": -5, "yaw": 0, "throttle": 0}),
        case("Trim", "Trim", DT.Trim, B, DR, "set_trim(5, -5)", {"roll": 5, "pitch": -5, "yaw": 0, "throttle": 0},
             send=("set_trim", (5, -5))),
        case("Trim", "Trim", DT.Trim, B, DR, "reset_trim", {"roll": 0, "pitch": 0, "yaw": 0, "throttle": 0},
             send=("reset_trim", ())),
        case("Trim", "Trim", DT.Trim, B, DR, "trim extremes",
             {"roll": -32768, "pitch": 32767, "yaw": -1, "throttle": 100}, send=("sendTrim", (-32768, 32767, -1, 100))),
        case("Weight", "Weight", DT.Weight, B, DR, "weight", {"weight": 54.8}, send=("sendWeight", (54.8,))),
        case("LostConnection", "LostConnection", DT.LostConnection, B, DR, "lost connection settings",
             {"timeNeutral": 1000, "timeLanding": 3000, "timeStop": 10000},
             send=("sendLostConnection", (1000, 3000, 10000))),
        reply("LostConnection", "LostConnection", "lost connection reply max",
              {"timeNeutral": 65535, "timeLanding": 0, "timeStop": 2**32 - 1}, frm=CO),
        reply("InformationAssembledForController", "InformationAssembledForController", "assembled for controller",
              {"angleRoll": -10, "anglePitch": 20, "angleYaw": 179, "rpm": 65535, "positionX": -100,
               "positionY": 100, "positionZ": 75, "speedX": -128, "speedY": 127, "rangeHeight": 255, "rssi": -60}),
        reply("InformationAssembledForEntry", "InformationAssembledForEntry", "assembled for entry",
              {"angleRoll": 1, "anglePitch": -1, "angleYaw": -32768, "positionX": 32767, "positionY": 0,
               "positionZ": -5, "rangeHeight": 760, "altitude": 68.4}),
    ]


def card_cases(P):
    D, DT = P.DeviceType, P.DataType
    B, DR = D.Base, D.Drone
    cc = [[[k * 6 + j * 2 + i - 18 for i in range(2)] for j in range(3)] for k in range(6)]
    # CardColor.toArray is broken in the library (it reads attributes that don't
    # exist), so those payloads are packed with CardColor.parse's own format and
    # then must parse back through the library to the same fields
    color_fmt = "<hhhhhhhhBBB"
    return [
        case("CardClassify", "CardClassify", DT.CardClassify, DR, B, "classify table",
             {"index": -128, "cc": cc, "l": [127, -1]}),
        case("CardRange", "CardRange", DT.CardRange, DR, B, "card range",
             {"range": [[[-32768, 32767], [0, 1], [-1, 100]], [[5, 6], [7, 8], [9, 10]]]}),
        case("CardRaw", "CardRaw", DT.CardRaw, DR, B, "card raw rgb", {"rgbRaw": [[1, 2, 3], [-1, -32768, 32767]]}),
        case("CardColor", "CardColor", DT.CardColor, DR, B, "red pad under both sensors",
             {"hsvl": [[355, 80, 70, 40], [2, 78, 65, 38]], "color": [2, 2], "card": 0x22}, pack=color_fmt),
        case("CardColor", "CardColor", DT.CardColor, DR, B, "unknown colours, edge hsvl",
             {"hsvl": [[0, 0, 0, 0], [360, 100, 100, 100]], "color": [0, 8], "card": 0x00}, pack=color_fmt),
        case("CardColor", "CardColor", DT.CardColor, DR, B, "light blue / black",
             {"hsvl": [[-1, -32768, 32767, 1], [200, 50, 50, 50]], "color": [5, 8], "card": 0x58}, pack=color_fmt),
        case("CardList", "CardList", DT.CardList, DR, B, "card list", {"index": 1, "size": 3, "cardIndex": 2,
             "card": [0x11, 0x22, 0x33] + [0] * 9}),
        case("CardFunctionList", "CardList", DT.CardFunctionList, DR, B, "card function list (CardList layout)",
             {"index": 255, "size": 12, "cardIndex": 0, "card": list(range(1, 13))}),
    ]


def all_cases(P):
    return (common_cases(P) + command_cases(P) + control_cases(P) + light_cases(P)
            + display_cases(P) + device_cases(P) + sensor_cases(P) + card_cases(P))


# ---------------------------------------------------------------- building


def fill(obj, attrs):
    """sets attributes on a protocol object, dicts and lists of dicts go into sub objects"""
    for name, value in attrs.items():
        current = getattr(obj, name)
        if isinstance(value, dict):
            fill(current, value)
        elif isinstance(value, list) and value and isinstance(value[0], dict):
            for item, sub in zip(current, value):
                fill(item, sub)
        else:
            setattr(obj, name, value)
    return obj


def payload_of(obj):
    # Flow only has to_array (the library never uses it), everything else toArray
    if hasattr(obj, "toArray"):
        return bytes(obj.toArray())
    return bytes(obj.to_array())


def flat(value):
    """field values in wire order, nested lists and dicts flattened"""
    if isinstance(value, dict):
        return [x for v in value.values() for x in flat(v)]
    if isinstance(value, list):
        return [x for v in value for x in flat(v)]
    return [value]


def build_payload(obj, pack):
    """(payload, how it was built)"""
    if pack is not None:
        return struct.pack(pack, *flat(fields_of(obj))), "struct.pack, library toArray is broken"
    if hasattr(obj, "toArray"):
        return payload_of(obj), "toArray"
    return payload_of(obj), "to_array"


def frame_bytes(lib, drone, data_type, frm, to, payload):
    header = lib.P.Header()
    header.dataType = data_type
    header.length = len(payload)
    header.from_ = frm
    header.to_ = to
    return bytes(drone.makeTransferDataArray(header, bytearray(payload)))


def snake(name):
    return re.sub(r"(?<=[a-z0-9])([A-Z])", r"_\1", name).lower()


def f32(value):
    return struct.unpack("<f", struct.pack("<f", value))[0]


CARD_COLOR_NAMES = ("Unknown", "white", "red", "yellow", "green", "light blue", "blue", "purple", "black",
                    "EndofType")


def field_value(value):
    """a library attribute as fixture json: ints, f32 floats, hex bytes, lists, dicts"""
    if isinstance(value, enum.Enum):
        if isinstance(value.value, str):  # CardColor colours come back as names
            return CARD_COLOR_NAMES.index(value.value)
        return value.value
    if isinstance(value, bool):
        return int(value)
    if isinstance(value, int):
        return value
    if isinstance(value, float):
        return f32(value)
    if isinstance(value, (bytes, bytearray)):
        return bytes(value).hex()
    if isinstance(value, str):
        return value.encode("ascii", "ignore").hex()
    if isinstance(value, list):
        return [field_value(v) for v in value]
    return fields_of(value)


def fields_of(obj):
    out = {}
    for name, value in vars(obj).items():
        if type(obj).__name__ == "Version" and name == "v":
            continue  # computed by Version.parse, not on the wire
        out[snake(name)] = field_value(value)
    return out


def check_receiver(lib, frame):
    """the library's own receiver must accept the frame unchanged"""
    receiver = lib.receiver.Receiver()
    state = None
    for byte in frame:
        state = receiver.call(byte)
    assert state == lib.receiver.StateLoading.Loaded, receiver.message
    assert bytes(receiver.data) == frame[6:-2]


def library_parse(lib, data_type, payload):
    """(status, fields) from the library's own parser for this data type.
    status: "no parser", "rejects this layout" or "matches" (checked by caller)"""
    parse = lib.storage.Parser().d.get(data_type)
    if parse is None:
        return "no parser", None
    parsed = parse(bytearray(payload))
    if parsed is None:
        return "rejects this layout", None
    if isinstance(parsed, str):
        # Message.parse returns a bare "" for an empty payload
        return "matches", {"message": parsed.encode("ascii").hex()}
    return "matches", fields_of(parsed)


def format_call(send):
    name, args = send

    def arg(a):
        if isinstance(a, enum.Enum):
            return "{}.{}".format(type(a).__name__, a.name)
        if isinstance(a, str) and len(a) > 12:
            return "{!r}*{}".format(a[0], len(a)) if len(set(a)) == 1 else repr(a)
        return repr(a)

    return "{}({})".format(name, ", ".join(arg(a) for a in args))


def check_sender(drone, send, frame):
    """the library's own send function must write exactly these bytes last"""
    name, args = send
    drone._serialport.out.clear()
    getattr(drone, name)(*args)
    written = drone._serialport.out
    assert written, "{} wrote nothing".format(format_call(send))
    assert written[-1] == frame, "{}: {} != {}".format(format_call(send), written[-1].hex(), frame.hex())


def build_packet(lib, drone, c):
    obj = fill(getattr(lib.P, c["cls"])(), c["attrs"])
    payload, built_with = build_payload(obj, c["pack"])
    frame = frame_bytes(lib, drone, c["dt"], c["frm"], c["to"], payload)
    check_receiver(lib, frame)
    fields = fields_of(obj)
    status, parsed = library_parse(lib, c["dt"], payload)
    if parsed is not None:
        assert parsed == fields, "{}: library parse {} != {}".format(c["desc"], parsed, fields)
    if c["pack"] is not None:
        assert status == "matches", "hand packed payloads must be confirmed by the library parser"
    entry = {
        "description": c["desc"],
        "variant": c["variant"],
        "library_class": c["cls"],
        "data_type": c["dt"].value,
        "from": c["frm"].value,
        "to": c["to"].value,
        "hex": frame.hex(),
        "fields": fields,
        "built_with": built_with,
        "library_parser": status,
    }
    if c["send"] is not None:
        check_sender(drone, c["send"], frame)
        entry["sent_by"] = format_call(c["send"])
    return entry


def monitor_packets(lib, drone):
    """Monitor has no single class: MonitorType + Monitor0/4/8 + f32 values"""
    P = lib.P
    out = []
    specs = [
        (P.MonitorHeaderType.Monitor0, P.Monitor0, {}, 0, [1.5]),
        (P.MonitorHeaderType.Monitor4, P.Monitor4, {"systemTime": 2**32 - 1}, 3, [-2.25, 100.0]),
        (P.MonitorHeaderType.Monitor8, P.Monitor8, {"systemTime": 1234}, 34, [0.1, F32_MAX, -0.0]),
    ]
    for kind, cls, extra, index, values in specs:
        head = fill(P.MonitorType(), {"monitorHeaderType": kind})
        sub = fill(cls(), dict(extra, monitorDataType=P.MonitorDataType.F32, index=index))
        data = b"".join(struct.pack("<f", v) for v in values)
        payload = payload_of(head) + payload_of(sub) + data
        frame = frame_bytes(lib, drone, P.DataType.Monitor, P.DeviceType.Drone, P.DeviceType.Base, payload)
        check_receiver(lib, frame)
        check_monitor_handler(lib, drone, payload, index, values)
        out.append({
            "description": "monitor {} with {} f32 values".format(kind.name, len(values)),
            "variant": "Monitor",
            "library_class": "MonitorType+{}".format(cls.__name__),
            "data_type": P.DataType.Monitor.value,
            "from": P.DeviceType.Drone.value,
            "to": P.DeviceType.Base.value,
            "hex": frame.hex(),
            "fields": {
                "header_type": kind.value,
                "system_time": extra.get("systemTime", 0),
                "monitor_data_type": P.MonitorDataType.F32.value,
                "index": index,
                "data": data.hex(),
            },
            "built_with": "MonitorType.toArray + {}.toArray + f32 values".format(cls.__name__),
            "library_parser": "matches",
        })
    return out


def check_monitor_handler(lib, drone, payload, index, values):
    # Drone._runHandlerForMonitor is the library's only Monitor decoder. it
    # keeps 36 slots and drops values that would land past the end
    header = lib.P.Header()
    header.dataType = lib.P.DataType.Monitor
    drone._runHandlerForMonitor(header, bytearray(payload))
    kept = [f32(v) for v in values][:max(0, len(drone.monitorData) - index)]
    assert drone.monitorData[index:index + len(kept)] == kept, (drone.monitorData, values)


# ---------------------------------------------------------------- streams


def receiver_frames(lib, drone, stream):
    """runs the library Receiver over a byte stream like Drone.check() does"""
    receiver = lib.receiver.Receiver()
    found = []
    for byte in stream:
        if receiver.call(byte) == lib.receiver.StateLoading.Loaded:
            frame = drone.makeTransferDataArray(receiver.header, bytearray(receiver.data))
            found.append(bytes(frame))
            receiver.checked()
    return found


def garbage(rng, n):
    # no 0x0A or 0x55, so garbage can't fake a start (see docs/protocol.md)
    return bytes(rng.choice([b for b in range(256) if b not in (0x0A, 0x55)]) for _ in range(n))


def noisy_stream(frames, seed):
    """frames mixed with garbage, crc corrupted frames and truncated frames"""
    rng = random.Random(seed)
    out = bytearray()
    for frame in frames:
        roll = rng.random()
        out += garbage(rng, rng.randrange(0, 6))
        if roll < 0.15:
            bad = bytearray(frame)
            spot = rng.randrange(6, len(bad))  # payload or crc only
            bad[spot] ^= 1 << rng.randrange(8)
            out += bad
        elif roll < 0.25:
            out += frame[:rng.randrange(1, len(frame))]
            out += garbage(rng, 140)  # enough for the cut frame to fail its crc
        else:
            out += frame
    return bytes(out)


def build_streams(lib, drone, packets):
    # zero length payloads stay out: receiver.py only clears its payload buffer
    # when length > 0, so it hands back the previous frame's payload for them
    # (a library bug, see docs/protocol.md). our decoder doesn't copy that
    frames = [bytes.fromhex(p["hex"]) for p in packets]
    frames = [f for f in frames if f[3] > 0]
    streams = []
    for seed in (11, 22):
        stream = noisy_stream(frames, seed)
        found = receiver_frames(lib, drone, stream)
        streams.append({
            "description": "fixture frames with garbage, corrupted and cut frames (seed {})".format(seed),
            "hex": stream.hex(),
            "frames": [f.hex() for f in found],
        })
    return streams


# ---------------------------------------------------------------- output

# enums the rust crate mirrors (crates/cde-protocol/src/ids.rs and enums.rs)
MIRRORED_ENUMS = (
    "DataType", "DeviceType", "CommandType", "ModeSystem", "ModeFlight", "ModeControlFlight",
    "ModeMovement", "FlightEvent", "Headless", "SensorOrientation", "ModeController", "ModeUpdate",
    "LightModeDrone", "LightModeController", "BuzzerMode", "VibratorMode", "DisplayPixel",
    "DisplayFont", "DisplayAlign", "DisplayLine", "ButtonEvent", "JoystickDirection", "JoystickEvent",
    "MonitorHeaderType", "MonitorDataType", "CardColorIndex",
)


def library_enums(lib):
    """{enum name: {member: value}} straight from the library"""
    out = {}
    for name in MIRRORED_ENUMS:
        cls = getattr(lib.P, name)
        out[name] = {member.name: member.value for member in cls}
    return out


def generate(lib):
    drone = make_drone(lib)
    try:
        packets = [build_packet(lib, drone, c) for c in all_cases(lib.P)]
        packets += monitor_packets(lib, drone)
        streams = build_streams(lib, drone, packets)
    finally:
        drone._serialport.close()
    return {
        "about": "codrone packets built by the real codrone_edu library, see tools/fixtures/gen_cde_fixtures.py",
        "library": "codrone-edu {}".format(lib.version),
        "enums": library_enums(lib),
        "packets": packets,
        "streams": streams,
    }


def dump(data):
    # one packet / enum per line keeps diffs readable
    lines = ["{"]
    lines.append(' "about": {},'.format(json.dumps(data["about"])))
    lines.append(' "library": {},'.format(json.dumps(data["library"])))
    lines.append(' "enums": {')
    enums = ["  {}: {}".format(json.dumps(k), json.dumps(v)) for k, v in data["enums"].items()]
    lines.append(",\n".join(enums))
    lines.append(" },")
    lines.append(' "packets": [')
    packets = [json.dumps(p, sort_keys=False) for p in data["packets"]]
    lines.append(",\n".join("  " + p for p in packets))
    lines.append(" ],")
    lines.append(' "streams": [')
    streams = [json.dumps(s, sort_keys=False) for s in data["streams"]]
    lines.append(",\n".join("  " + s for s in streams))
    lines.append(" ]")
    lines.append("}")
    return "\n".join(lines) + "\n"


def main(argv=None):
    parser = argparse.ArgumentParser(description="write codrone_edu packet fixtures for cde-protocol")
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT)
    args = parser.parse_args(argv)
    data = generate(Lib())
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(dump(data), encoding="utf-8")
    print("wrote {} packets, {} streams to {}".format(len(data["packets"]), len(data["streams"]), args.out))
    return 0


if __name__ == "__main__":
    sys.exit(main())
