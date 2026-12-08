"""the safety allowlist: only mode switches and data requests can leave hw_spike.

three angles: check_outgoing() against every data type and command type, a source
scan proving Link.send() is the only place that writes to the port, and a full run
against the fake where every byte that reached the 'controller' is inspected.
"""

import ast
import inspect
import struct
from pathlib import Path

import pytest

import hw_spike
from fake_controller import FakeController, split_frames
from spike_helpers import ScriptedUI, quick_config, run_fake

ALLOWED_REQUESTS = {0x71, 0x07, 0x40}


@pytest.mark.parametrize("dtype", [t for t in range(256) if t not in (hw_spike.DT_REQUEST, hw_spike.DT_COMMAND)])
def test_every_other_data_type_is_refused(dtype):
    for dst in (0x10, 0x20, 0xFF):
        for payload in (b"", bytes(4), bytes(range(8)), bytes(16)):
            with pytest.raises(hw_spike.UnsafePacket):
                hw_spike.check_outgoing(hw_spike.build_frame(dtype, 0x70, dst, payload))


def test_requests_only_for_read_only_types_and_real_targets():
    for wanted in range(256):
        for dst in range(256):
            frame = hw_spike.build_frame(hw_spike.DT_REQUEST, 0x70, dst, bytes([wanted]))
            if wanted in ALLOWED_REQUESTS and dst in (0x10, 0x20):
                hw_spike.check_outgoing(frame)
            else:
                with pytest.raises(hw_spike.UnsafePacket):
                    hw_spike.check_outgoing(frame)


def test_commands_only_mode_switches_to_the_controller():
    allowed = 0
    for ctype in range(256):
        for option in range(256):
            for dst in (0x10, 0x20):
                frame = hw_spike.build_frame(hw_spike.DT_COMMAND, 0x70, dst, bytes([ctype, option]))
                ok = ctype == 0x0A and option in (0x10, 0x80) and dst == 0x20
                if ok:
                    hw_spike.check_outgoing(frame)
                    allowed += 1
                else:
                    with pytest.raises(hw_spike.UnsafePacket):
                        hw_spike.check_outgoing(frame)
    assert allowed == 2


@pytest.mark.parametrize("make", [
    lambda: hw_spike.request_frame(0x20, 0x71) + hw_spike.build_frame(0x10, 0x70, 0x10, bytes(8)),  # smuggled 2nd frame
    lambda: hw_spike.request_frame(0x20, 0x71)[:-1],                         # truncated
    lambda: hw_spike.request_frame(0x20, 0x71)[:-2] + b"\x00\x00",           # bad crc
    lambda: b"\x00" + hw_spike.request_frame(0x20, 0x71),                    # junk in front
    lambda: hw_spike.build_frame(hw_spike.DT_REQUEST, 0x20, 0x20, b"\x71"),  # not from Base
    lambda: hw_spike.build_frame(hw_spike.DT_REQUEST, 0x70, 0x20, b"\x71\x00"),   # wrong length
    lambda: hw_spike.build_frame(hw_spike.DT_COMMAND, 0x70, 0x20, b"\x0a\x80\x00"),
    lambda: b"",
])
def test_malformed_or_padded_frames_are_refused(make):
    with pytest.raises(hw_spike.UnsafePacket):
        hw_spike.check_outgoing(make())


def test_link_send_refuses_before_writing(fake):
    link = hw_spike.Link(fake, clock=fake.now, sleep=fake.sleep)
    control = hw_spike.build_frame(0x10, 0x70, 0x10, struct.pack("<bbbb", 0, 0, 0, 0))
    takeoff = hw_spike.build_frame(hw_spike.DT_COMMAND, 0x70, 0x10, bytes([0x07, 0x11]))
    for frame in (control, takeoff):
        with pytest.raises(hw_spike.UnsafePacket):
            link.send(frame)
    assert fake.writes == []
    assert link.sent == []


def test_link_send_is_the_only_write_in_the_script():
    """no other code path in hw_spike.py calls .write() / .writelines() on anything"""
    tree = ast.parse(Path(inspect.getsourcefile(hw_spike)).read_text())
    writers = []
    for cls in [n for n in ast.walk(tree) if isinstance(n, ast.ClassDef)] + [tree]:
        for fn in ast.walk(cls):
            if not isinstance(fn, ast.FunctionDef):
                continue
            for node in ast.walk(fn):
                if (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
                        and node.func.attr in ("write", "writelines")):
                    owner = cls.name if isinstance(cls, ast.ClassDef) else "<module>"
                    writers.append((owner, fn.name))
    assert set(writers) == {("Link", "send"), ("<module>", "send")}   # same function seen from both walks
    send_src = inspect.getsource(hw_spike.Link.send)
    assert send_src.index("check_outgoing(frame)") < send_src.index(".write(")


def test_only_allowed_packets_reach_the_controller_in_a_full_run():
    fake = FakeController(lose_every=5)
    cfg = quick_config(steps=hw_spike.STEP_ORDER)
    windows = {name: 0.3 for name in cfg.windows}
    cfg.windows = windows
    cfg.mode_side_s = 0.3
    run_fake(fake, cfg, ScriptedUI())
    raw = b"".join(data for _, data in fake.writes)
    frames, junk = split_frames(raw)
    assert junk == b""
    assert len(frames) == len(fake.writes) > 100   # one frame per write, and plenty of them
    kinds = set()
    for dtype, src, dst, payload in frames:
        assert src == 0x70
        if dtype == hw_spike.DT_REQUEST:
            assert payload[0] in ALLOWED_REQUESTS and dst in (0x10, 0x20)
            kinds.add(("request", payload[0], dst))
        else:
            assert (dtype, dst, payload[0]) == (hw_spike.DT_COMMAND, 0x20, 0x0A)
            assert payload[1] in (0x10, 0x80)
            kinds.add(("mode", payload[1]))
    assert ("mode", 0x80) in kinds and ("mode", 0x10) in kinds
    assert ("request", 0x71, 0x20) in kinds and ("request", 0x71, 0x10) in kinds
