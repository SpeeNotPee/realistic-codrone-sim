# pytest: regenerates the cde-protocol fixtures from the installed codrone_edu
# and checks they match the committed file, so a library change shows up in ci.
# skipped when codrone_edu isn't installed.

import json
import sys
from pathlib import Path

import pytest

pytest.importorskip("codrone_edu")

sys.path.insert(0, str(Path(__file__).resolve().parent))
import gen_cde_fixtures as gen  # noqa: E402


@pytest.fixture(scope="module")
def regenerated(tmp_path_factory):
    out = tmp_path_factory.mktemp("fixtures") / "library_packets.json"
    assert gen.main(["--out", str(out)]) == 0
    return out


def test_committed_fixtures_match_the_installed_library(regenerated):
    committed = gen.DEFAULT_OUT.read_text(encoding="utf-8")
    fresh = regenerated.read_text(encoding="utf-8")
    assert fresh == committed, (
        "codrone_edu output changed, rerun tools/fixtures/gen_cde_fixtures.py and review the diff"
    )


def test_fixtures_are_valid_json_with_packets_and_streams(regenerated):
    data = json.loads(regenerated.read_text(encoding="utf-8"))
    assert data["library"].startswith("codrone-edu ")
    assert len(data["packets"]) > 150
    for packet in data["packets"]:
        frame = bytes.fromhex(packet["hex"])
        assert frame[:2] == b"\x0a\x55"
        assert frame[2] == packet["data_type"]
        assert frame[3] == len(frame) - 8
        assert (frame[4], frame[5]) == (packet["from"], packet["to"])
    assert all(s["frames"] for s in data["streams"])


def test_library_send_functions_were_cross_checked(regenerated):
    data = json.loads(regenerated.read_text(encoding="utf-8"))
    senders = {p["sent_by"].split("(")[0] for p in data["packets"] if "sent_by" in p}
    # the core functions a script hits: flight, sticks, moves, requests, display, sound
    for name in ("sendTakeOff", "sendLanding", "sendStop", "sendControl", "sendControlPosition",
                 "sendRequest", "speed_change", "control_change", "headless_change", "set_trim",
                 "set_drone_LED", "sendDisplayDrawString", "sendBuzzer", "sendVibrator"):
        assert name in senders, name


def test_zero_length_payload_quirk_of_receiver_py_still_exists():
    # docs/protocol.md relies on this: receiver.py returns the previous payload
    # for a zero length frame, so the emulator must never send empty payloads
    lib = gen.Lib()
    drone = gen.make_drone(lib)
    try:
        dt, dev = lib.P.DataType, lib.P.DeviceType
        first = gen.frame_bytes(lib, drone, dt.Message, dev.Drone, dev.Base, b"stale")
        empty = gen.frame_bytes(lib, drone, dt.Message, dev.Drone, dev.Base, b"")
        found = gen.receiver_frames(lib, drone, first + empty)
    finally:
        drone._serialport.close()
    assert len(found) == 2
    assert found[1][6:-2] == b"stale"
