"""codrone_sim.record.link: every packet out is paced and logged, every reply in is logged.

these run the real codrone_edu Drone with only its port replaced (fake_recorder_drone).
"""

import csv
import struct
import threading
import time

import pytest

import support
from codrone_sim.record import link as link_mod
from codrone_sim.record import session, wire

pytestmark = support.needs_codrone_edu

fake_drone = pytest.importorskip("fake_recorder_drone")


def read_csv(path):
    with open(str(path), newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


@pytest.fixture
def rig(tmp_path):
    """(fake, drone, writer, link) with the link installed."""
    made = []

    def make(**fake_kw):
        fake = fake_drone.FakeDrone(**fake_kw)
        drone = fake_drone.attach(fake)
        meta = session.new_meta("sim", session.drone_info("t"), session.venue("x"), {})
        writer = session.SessionWriter.create(tmp_path / "s{}".format(len(made)), meta)
        lk = link_mod.RecorderLink(drone, writer)
        lk.install()
        made.append((fake, drone, writer, lk))
        return fake, drone, writer, lk

    yield make
    for fake, drone, writer, lk in made:
        lk.stop_poller()
        fake_drone.detach(drone)
        writer.close()


def enums():
    from codrone_edu.protocol import DataType, DeviceType
    return DataType, DeviceType


def test_every_packet_sent_is_logged_with_its_exact_payload(rig):
    fake, drone, writer, lk = rig()
    DataType, DeviceType = enums()
    drone.sendControl(10, -20, 30, -40)
    drone.sendRequest(DeviceType.Drone, DataType.State)
    drone.sendTakeOff()
    drone.sendControlPosition(1.0, 0, 0, 0.5, 0, 0)
    drone.sendStop()
    writer.close()
    rows = read_csv(writer.folder + "/commands.csv")
    got = [(r["data_type"], r["to"], r["payload"]) for r in rows]
    sent = [(wire.DATA_TYPES[p.dtype], wire.DEVICE_TYPES[p.dst], p.payload.hex()) for p in fake.sent()]
    assert got == sent
    assert [g[0] for g in got] == ["Control", "Request", "Command", "Control", "Command"]


def test_packets_leave_at_least_6_ms_apart_even_from_two_threads(rig):
    fake, drone, writer, lk = rig()
    DataType, DeviceType = enums()

    def sticks():
        for _ in range(15):
            drone.sendControl(0, 0, 0, 0)

    def asks():
        for _ in range(15):
            drone.sendRequest(DeviceType.Drone, DataType.Position)

    threads = [threading.Thread(target=sticks), threading.Thread(target=asks)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    pkts = fake.sent()
    assert len(pkts) == 30
    assert not any(p.dropped for p in pkts)
    gaps = [b.t - a.t for a, b in zip(pkts, pkts[1:])]
    assert min(gaps) >= link_mod.GAP_S - 0.0005, min(gaps)
    logged = [float(r["t"]) for r in read_csv(writer.folder + "/commands.csv")]
    assert min(b - a for a, b in zip(logged, logged[1:])) >= link_mod.GAP_S - 0.000001


def test_replies_are_logged_with_arrival_and_ask_times(rig):
    fake, drone, writer, lk = rig()
    sample = lk.ask("State")
    assert sample is not None
    assert sample.t_ask is not None and sample.t > sample.t_ask
    assert sample.t - sample.t_ask == pytest.approx(fake.latency_s, abs=0.01)
    assert sample.get("battery") == 90
    writer.close()
    cmds = read_csv(writer.folder + "/commands.csv")
    states = read_csv(writer.folder + "/state.csv")
    assert states[0]["t_ask"] == cmds[-1]["t"]
    assert cmds[-1]["summary"] == "request State"


def test_pushed_frames_have_no_ask_time(rig):
    fake, drone, writer, lk = rig()
    fake.push(fake_drone.JOYSTICK, struct.pack("<bbBBbbBB", 5, 0, 0x22, 0, 0, 0, 0x22, 0))
    sample = lk.wait_for("Joystick", -1.0, 1.0)
    assert sample is not None and sample.t_ask is None and sample.get("left_x") == 5


def test_the_library_caches_still_update(rig):
    fake, drone, writer, lk = rig()
    assert lk.ask("Position") is not None
    fake.pos = [0.5, 0.0, 0.0]
    lk.ask("Position")
    time.sleep(0.02)
    assert drone.position_data[1] == pytest.approx(0.5)


def test_information_replies_give_both_firmwares(rig):
    fake, drone, writer, lk = rig(firmware=(25, 3, 7))
    lk.read_information()
    assert lk.info["Drone"]["firmware"] == [25, 3, 7]
    assert lk.info["Drone"]["model_number"] == fake_drone.DRONE_MODEL
    assert lk.info["Controller"]["firmware"] == [25, 3, 7]


def test_a_reply_the_library_cant_parse_does_not_stop_the_logging(rig):
    fake, drone, writer, lk = rig()
    # flight mode 0x99 is no ModeFlight: the library's parser raises inside its receive thread
    fake.push(fake_drone.STATE, bytes([0x12, 0x99, 0x11, 0x01, 0x02, 2, 0x01, 50]), src=fake_drone.DRONE)
    bad = lk.wait_for("State", -1.0, 1.0)
    assert bad is not None and bad.get("mode_flight") == 0x99
    good = lk.ask("State")
    assert good is not None and good.get("mode_flight") == fake_drone.READY
    assert drone._thread.is_alive()
    assert lk.library_errors == 1


def test_the_poller_asks_one_kind_at_a_time_in_the_contract_order(rig):
    fake, drone, writer, lk = rig()
    lk.start_poller()
    time.sleep(0.6)
    lk.stop_poller()
    asked = [wire.DATA_TYPES[k] for k, _dst in fake.requests()]
    order = list(link_mod.POLL_KINDS)
    assert order == ["State", "Position", "Attitude", "Motion", "Range", "Altitude", "RawFlow"]
    assert len(asked) >= 21
    assert asked[:14] == order + order
    # one at a time: each request goes out only after the previous reply came in
    replies = {k: read_csv(writer.folder + "/" + wire.file_stem(k) + ".csv") for k in order}
    assert all(len(rows) >= 3 for rows in replies.values())
    arrivals = sorted(float(r["t"]) for rows in replies.values() for r in rows)
    asks = sorted(float(r["t_ask"]) for rows in replies.values() for r in rows)
    for ask, arrival, next_ask in zip(asks, arrivals, asks[1:]):
        assert ask < arrival <= next_ask


def test_a_lost_reply_times_out_after_30_ms_and_polling_goes_on(rig):
    fake, drone, writer, lk = rig(lose=lambda kind: kind == fake_drone.POSITION)
    t0 = time.perf_counter()
    assert lk.ask("Position") is None
    waited = time.perf_counter() - t0
    assert link_mod.REPLY_TIMEOUT_S <= waited < link_mod.REPLY_TIMEOUT_S + 0.05
    lk.start_poller()
    time.sleep(0.4)
    lk.stop_poller()
    kinds = [wire.DATA_TYPES[k] for k, _ in fake.requests()]
    assert kinds.count("Position") >= 2 and kinds.count("RawFlow") >= 2


def test_after_an_estop_only_stops_requests_and_centred_sticks_can_leave(rig):
    fake, drone, writer, lk = rig()
    DataType, DeviceType = enums()
    lk.estop("test")
    for send in (drone.sendTakeOff, lambda: drone.sendControl(10, 0, 0, 0),
                 lambda: drone.sendControlPosition(1.0, 0, 0, 0.5, 0, 0), drone.sendLanding):
        before = len(fake.sent())
        with pytest.raises(link_mod.EStopped):
            send()
        assert all(p.dtype != fake_drone.COMMAND or p.is_stop() for p in fake.sent()[before:])
    drone.sendRequest(DeviceType.Drone, DataType.State)
    drone.sendControl(0, 0, 0, 0)
    drone.sendStop()
    kinds = [(p.dtype, p.payload) for p in fake.sent()]
    assert (fake_drone.CONTROL, bytes([10, 0, 0, 0])) not in kinds


def test_after_an_estop_the_controller_can_be_given_back_but_nothing_else(rig):
    # pilot mode switches the controller to LINK; after an e-stop it must still be able to switch
    # it back, or the person's controller stays dead. that packet goes to the controller and moves
    # nothing; every other command, and LINK itself, stays refused.
    fake, drone, writer, lk = rig()
    lk.estop("test")
    allowed = []
    for ctype in range(256):
        for option in range(256):
            for to in (0x10, 0x20):
                if link_mod._allowed_after_estop(0x11, to, bytes([ctype, option])):
                    allowed.append((ctype, option, to))
    assert set(allowed) == ({(0x01, o, to) for o in range(256) for to in (0x10, 0x20)}   # Stop
                            | {(0x0A, 0x10, 0x20)})                                    # remote control
    before = len(fake.sent())
    lk.controller_mode(0x10)
    assert fake.sent()[before:][-1].payload == bytes([0x0A, 0x10])
    with pytest.raises(link_mod.EStopped):
        lk.controller_mode(0x80)


def test_estop_sends_stop_three_times_then_the_library_emergency_stop(rig):
    fake, drone, writer, lk = rig()
    lk.estop("Space")
    pkts = fake.sent()
    assert [p.is_stop() for p in pkts[:3]] == [True, True, True]
    assert [p.is_zero_control() for p in pkts[3:6]] == [True, True, True]  # reset_move_values
    assert pkts[-1].is_stop()
    assert not any(p.dropped for p in pkts)
    gaps = [b.t - a.t for a, b in zip(pkts, pkts[1:])]
    assert min(gaps) >= link_mod.GAP_S - 0.0005
    writer.close()
    events = read_csv(writer.folder + "/events.csv")
    assert [(e["kind"], e["detail"]) for e in events] == [("estop", "Space")]


def test_estop_tells_the_flight_code_only_after_the_stops_are_out(rig):
    # regression: listeners ran first, so a phase could end (and a cli close the port)
    # while the key thread was still sending the Stops
    fake, drone, writer, lk = rig()
    seen = []
    lk.add_estop_listener(lambda why: seen.append(sum(1 for p in fake.sent() if p.is_stop())))
    lk.estop("Space")
    assert seen == [link_mod.STOP_COPIES + 1]
    assert lk.estop_reason == "Space" and lk.wait_estop_done(0)


def test_stop_is_the_last_thing_the_drone_hears_while_a_thread_holds_sticks(rig):
    fake, drone, writer, lk = rig()
    stop = threading.Event()
    errors = []

    def stick_loop():
        while not stop.is_set():
            try:
                drone.sendControl(50, 0, 0, 0)
            except link_mod.EStopped:
                errors.append("estopped")
                return
            time.sleep(0.005)

    t = threading.Thread(target=stick_loop)
    t.start()
    time.sleep(0.1)
    lk.estop("Space")
    time.sleep(0.05)
    stop.set()
    t.join()
    assert errors == ["estopped"]
    pkts = [p for p in fake.sent() if not p.dropped]
    first_stop = next(i for i, p in enumerate(pkts) if p.is_stop())
    after = pkts[first_stop:]
    assert all(p.is_stop() or p.is_zero_control() for p in after)
    assert after[-1].is_stop()


def test_an_allowlist_refuses_before_anything_is_written(rig):
    fake, drone, writer, lk = rig()
    lk.allowlist = link_mod.no_motion_allowed
    with pytest.raises(link_mod.UnsafePacket):
        drone.sendTakeOff()
    with pytest.raises(link_mod.UnsafePacket):
        drone.sendControl(1, 0, 0, 0)
    assert fake.sent() == []
    drone.sendControl(0, 0, 0, 0)
    assert len(fake.sent()) == 1


def test_no_motion_allowlist_against_every_command_and_data_type():
    allowed = set()
    for dtype in range(256):
        for payload in (b"", bytes(1), bytes(4), b"\x01\x00\x00\x00", bytes(20)):
            if link_mod.no_motion_allowed(dtype, 0x10, payload):
                allowed.add((dtype, payload))
    assert allowed == {(0x04, bytes(1)), (0x10, bytes(4))}
    commands = set()
    for ctype in range(256):
        for option in range(256):
            for to in (0x10, 0x20):
                if link_mod.no_motion_allowed(0x11, to, bytes([ctype, option])):
                    commands.add((ctype, option, to))
    expected = {(0x01, 0, 0x10)}                                          # Stop is always fine
    expected |= {(0x02, 0x11, 0x10)}                                     # Position control (pair)
    expected |= {(0x03, 0x02, 0x10)}                                     # headless Normal (pair)
    expected |= {(0x04, o, 0x10) for o in (1, 2, 3)}                     # speed level (pair)
    expected |= {(0x0A, o, 0x20) for o in (0x10, 0x80)}                  # controller link mode
    assert commands == expected
