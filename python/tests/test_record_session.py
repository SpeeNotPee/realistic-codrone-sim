"""codrone_sim.record.session: the session folder writer (contract section 4, docs/log-format.md)."""

import csv
import datetime
import json
import os
import threading

import pytest

from codrone_sim.record import session, wire

SESSION_META_KEYS = ["format", "source", "created", "drone", "venue", "software", "sim", "routine",
                     "phases", "segments", "truth", "captures", "notes"]
DRONE_KEYS = ["name", "battery_id", "edition", "firmware", "controller_firmware", "model_number"]
VENUE_KEYS = ["floor", "lighting", "lux", "temperature_c", "elevation_m", "humidity_pct", "notes"]


class Clock(object):
    def __init__(self, t=100.0):
        self.t = t

    def __call__(self):
        return self.t


def make_meta(**kw):
    drone = session.drone_info(kw.pop("name", "team-drone-a"), battery_id="B2")
    venue = session.venue(floor="gym_hardwood", lighting="normal", temperature_c=21.5, elevation_m=180.0)
    return session.new_meta("real", drone, venue, software={"codrone_sim": "0.1.0"},
                            created=kw.pop("created", "2026-12-15T14:03:22.250000-06:00"), **kw)


def read_csv(path):
    with open(str(path), newline="", encoding="utf-8") as f:
        return list(csv.reader(f))


def test_session_folder_name_is_local_time_and_drone():
    when = datetime.datetime(2026, 12, 15, 14, 3, 22)
    assert session.session_name(when, "team-drone-a") == "2026-12-15_140322_team-drone-a"
    # nothing that could escape the sessions folder or upset a file system
    assert session.session_name(when, "../A b:c") == "2026-12-15_140322_A-b-c"
    assert session.session_name(when, "") == "2026-12-15_140322_drone"


def test_meta_has_the_session_rs_shape():
    meta = make_meta()
    assert list(meta) == SESSION_META_KEYS
    assert list(meta["drone"]) == DRONE_KEYS
    assert list(meta["venue"]) == VENUE_KEYS
    assert meta["format"] == 1 and meta["source"] == "real"
    assert meta["sim"] is None and meta["phases"] == [] and meta["notes"] == ""


def test_sim_meta_carries_the_sim_info():
    drone = session.drone_info("sim-drone")
    meta = session.new_meta("sim", drone, session.venue("sim"), software={},
                            sim={"profile": "codrone-sim app", "realism": "ideal", "seed": 0})
    assert meta["source"] == "sim"
    assert meta["sim"] == {"profile": "codrone-sim app", "realism": "ideal", "seed": 0}


def test_editions_from_the_model_number():
    assert session.edition(0x00081003) == "standard"
    assert session.edition(0x000C1003) == "jrotc"
    assert session.edition(None) == "unknown"


def test_writer_writes_every_file_with_its_header(tmp_path):
    clock = Clock()
    w = session.SessionWriter.create(tmp_path / "s1", make_meta(), clock=clock)
    clock.t += 0.0125
    w.command(w.now(), 0x10, 0x10, bytes(4))
    clock.t += 0.006
    w.command(w.now(), 0x04, 0x10, b"\x40")
    clock.t += 0.0065
    w.telemetry("State", w.now(), 0.0185, [18, 16, 17, 1, 2, 2, 1, 87])
    w.telemetry("Position", 0.04, None, [0.76, 0.0, -0.25])
    w.event(0.05, "note", "hello, world")
    w.close()

    files = sorted(os.listdir(str(tmp_path / "s1")))
    assert files == ["commands.csv", "events.csv", "position.csv", "session.json", "state.csv"]
    cmds = read_csv(tmp_path / "s1" / "commands.csv")
    assert cmds[0] == ["t", "data_type", "to", "payload", "summary"]
    assert cmds[1] == ["0.0125", "Control", "Drone", "00000000", "control roll=0 pitch=0 yaw=0 throttle=0"]
    assert cmds[2] == ["0.0185", "Request", "Drone", "40", "request State"]
    state = read_csv(tmp_path / "s1" / "state.csv")
    assert state[0] == ["t", "t_ask"] + wire.COLUMNS["State"]
    assert state[1] == ["0.025", "0.0185", "18", "16", "17", "1", "2", "2", "1", "87"]
    pos = read_csv(tmp_path / "s1" / "position.csv")
    assert pos[1][:2] == ["0.04", ""]  # pushed / unasked: empty t_ask
    events = read_csv(tmp_path / "s1" / "events.csv")
    assert events == [["t", "kind", "detail"], ["0.05", "note", "hello, world"]]
    with open(str(tmp_path / "s1" / "events.csv"), encoding="utf-8") as f:
        assert '"hello, world"' in f.read()  # quoted because of the comma


def test_session_json_is_pretty_and_reloads(tmp_path):
    w = session.SessionWriter.create(tmp_path / "s", make_meta(), clock=Clock())
    w.meta["phases"].append(session.phase_record("hover", 1.0, 2.0, ended="done"))
    w.save_meta()
    with open(str(tmp_path / "s" / "session.json"), encoding="utf-8") as f:
        text = f.read()
    assert text.startswith("{\n  \"format\": 1,\n")
    assert json.loads(text)["phases"][0] == {"id": "hover", "t_start": 1.0, "t_end": 2.0,
                                             "battery_start": None, "battery_end": None,
                                             "ended": "done", "notes": ""}
    w.close()


def test_records_have_the_session_rs_fields():
    seg = session.segment_record("hover.hold", "hover", "hover", {"duration_s": 20}, 1.0, 21.0, True)
    assert list(seg) == ["id", "phase", "kind", "params", "t_start", "t_end", "ok", "notes"]
    truth = session.truth_record("moves.fwd", 30.0, [100.0, 0.0, 0.0], [97.0, 3.0, 0.0], None, "skipped")
    assert list(truth) == ["segment", "t", "commanded_cm", "estimated_cm", "measured_cm", "notes"]
    cap = session.capture_record("color", "pad_red", 1.0, 11.0, {"surface": "red"})
    assert list(cap) == ["kind", "label", "t_start", "t_end", "params"]


def test_unknown_telemetry_kinds_are_refused(tmp_path):
    w = session.SessionWriter.create(tmp_path / "s", make_meta(), clock=Clock())
    with pytest.raises(KeyError):
        w.telemetry("Information", 0.1, None, [1, 2])
    w.close()


def test_create_refuses_an_existing_session(tmp_path):
    session.SessionWriter.create(tmp_path / "s", make_meta(), clock=Clock()).close()
    with pytest.raises(session.SessionError):
        session.SessionWriter.create(tmp_path / "s", make_meta(), clock=Clock())


def test_resume_appends_and_keeps_the_clock_going(tmp_path):
    created = datetime.datetime(2026, 12, 15, 14, 0, 0, 500000).astimezone()
    meta = make_meta(created=created.isoformat(timespec="microseconds"))
    w = session.SessionWriter.create(tmp_path / "s", meta, clock=Clock())
    w.telemetry("State", 0.5, 0.49, [18, 16, 17, 1, 2, 2, 1, 87])
    w.meta["phases"].append(session.phase_record("hover", 0.1, 0.9, ended="done"))
    w.save_meta()
    w.close()

    later = created + datetime.timedelta(seconds=600.25)
    clock = Clock(5.0)
    w2 = session.SessionWriter.resume(tmp_path / "s", clock=clock, wall_now=later)
    assert w2.now() == pytest.approx(600.25)
    clock.t += 1.0
    assert w2.now() == pytest.approx(601.25)
    assert [p["id"] for p in w2.meta["phases"]] == ["hover"]
    w2.telemetry("State", w2.now(), None, [18, 16, 17, 1, 2, 2, 1, 80])
    w2.close()
    rows = read_csv(tmp_path / "s" / "state.csv")
    assert [r[0] for r in rows] == ["t", "0.5", "601.25"]  # one header, rows appended


def test_resume_refuses_a_folder_that_is_not_a_session(tmp_path):
    (tmp_path / "x").mkdir()
    with pytest.raises(session.SessionError):
        session.SessionWriter.resume(tmp_path / "x", clock=Clock())


def test_resume_refuses_a_newer_format(tmp_path):
    meta = make_meta()
    meta["format"] = 2
    folder = tmp_path / "s"
    folder.mkdir()
    (folder / "session.json").write_text(json.dumps(meta), encoding="utf-8")
    with pytest.raises(session.SessionError, match="format 2"):
        session.SessionWriter.resume(folder, clock=Clock())


def test_writes_from_many_threads_stay_whole_lines(tmp_path):
    w = session.SessionWriter.create(tmp_path / "s", make_meta(), clock=Clock())

    def spam(i):
        for k in range(200):
            w.telemetry("Range", i + k / 1000.0, None, [0, 999, 0, 0, 0, 750])
            w.command(i + k / 1000.0, 0x04, 0x10, b"\x45")

    threads = [threading.Thread(target=spam, args=(i,)) for i in range(4)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    w.close()
    rows = read_csv(tmp_path / "s" / "range.csv")
    assert len(rows) == 1 + 800 and all(len(r) == 8 for r in rows)
    assert len(read_csv(tmp_path / "s" / "commands.csv")) == 1 + 800


def test_list_sessions_reads_each_folders_meta(tmp_path):
    base = tmp_path / "sessions"
    w = session.SessionWriter.create(base / "2026-12-15_140322_a", make_meta(name="a"), clock=Clock())
    w.meta["phases"].append(session.phase_record("hover", 0.1, 0.9, ended="done"))
    w.meta["captures"].append(session.capture_record("color", "pad_red", 1.0, 11.0, {}))
    w.save_meta()
    w.close()
    (base / "not-a-session").mkdir()
    (base / "broken").mkdir()
    (base / "broken" / "session.json").write_text("{nope", encoding="utf-8")
    found = session.list_sessions(str(base))
    assert [s["name"] for s in found] == ["2026-12-15_140322_a", "broken"]
    assert found[0]["drone"] == "a" and found[0]["source"] == "real"
    assert found[0]["phases"] == ["hover"] and found[0]["captures"] == 1
    assert "error" in found[1]
    assert session.list_sessions(str(tmp_path / "missing")) == []


def test_default_sessions_folder_is_in_the_user_data_folder():
    env = {"XDG_DATA_HOME": "/data"}
    assert session.sessions_dir(platform="linux", env=env, home="/home/u") == "/data/codrone-sim/sessions"
    win = session.sessions_dir(platform="win32", env={"APPDATA": "C:\\Users\\u\\AppData\\Roaming"}, home="C:\\Users\\u")
    assert win == "C:\\Users\\u\\AppData\\Roaming\\CoDroneSim\\sessions"
