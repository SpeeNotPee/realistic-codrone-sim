"""unit tests for the pyserial hook: port listing, the socket-backed Serial, refusals."""

import threading
import time

import pytest
import serial
import serial.tools.list_ports as list_ports
from serial.serialutil import PortNotOpenError, SerialException
from serial.tools.list_ports_common import ListPortInfo

import support
from codrone_sim import hook


def real_controller_port():
    info = ListPortInfo("/dev/ttyACM0", skip_link_detection=True)
    info.vid, info.pid = 1155, 0x5740
    info.description = "STM32 Virtual ComPort in FS Mode"
    info.hwid = info.usb_info()
    return info


@pytest.fixture
def real_port_present(monkeypatch):
    """pretend a real CoDrone EDU controller is plugged in."""
    monkeypatch.setattr(list_ports, "comports", lambda include_links=False: [real_controller_port()])


def devices():
    return [p.device for p in list_ports.comports()]


# ---------------------------------------------------------------- comports

def test_comports_lists_the_simulated_drones_and_hides_the_real_controller(real_port_present):
    assert devices() == ["/dev/ttyACM0"]
    hook.install([(1, 1111), (2, 2222)])
    ports = list_ports.comports()
    assert [p.device for p in ports] == ["SIM-DRONE-1", "SIM-DRONE-2"]
    assert all(p.vid == 1155 and p.pid == 0x5740 for p in ports)
    assert ports[0].description == "CoDrone EDU simulator drone 1"
    assert ports[1].description == "CoDrone EDU simulator drone 2"
    assert list(list_ports.grep("ttyACM")) == []
    hook.uninstall()
    assert devices() == ["/dev/ttyACM0"]


def test_only_exposes_one_drone_so_plain_pair_picks_it(real_port_present):
    hook.install([(1, 1111), (2, 2222)], only=2)
    assert devices() == ["SIM-DRONE-2"]
    first_vid_1155 = next(p.device for p in list_ports.comports() if p.vid == 1155)
    assert first_vid_1155 == "SIM-DRONE-2"


def test_install_rejects_a_drone_that_is_not_running():
    with pytest.raises(ValueError, match="drone 3 is not running"):
        hook.install([(1, 1111)], only=3)
    assert not hook.is_installed()


def test_platform_list_ports_module_is_patched_too(real_port_present):
    import importlib
    name = "serial.tools.list_ports_windows" if support.sys.platform.startswith("win") \
        else "serial.tools.list_ports_posix"
    module = importlib.import_module(name)
    hook.install([(1, 1111)])
    assert [p.device for p in module.comports()] == ["SIM-DRONE-1"]
    hook.uninstall()
    assert module.comports is not hook.comports


def test_port_names_round_trip():
    assert hook.port_name(2) == "SIM-DRONE-2"
    assert hook.parse_port_name("SIM-DRONE-2") == 2
    assert hook.parse_port_name("sim-drone-1") == 1
    for bad in ("COM3", "/dev/ttyACM0", "SIM-DRONE-", "SIM-DRONE-x", None, 5):
        assert hook.parse_port_name(bad) is None


# ---------------------------------------------------------------- refusing real ports

@pytest.mark.parametrize("name", ["/dev/ttyACM0", "COM3", "SIM-DRONE-3"])
def test_serial_refuses_anything_but_a_running_sim_drone(name, capsys):
    hook.install([(1, support.free_port())])
    with pytest.raises(SerialException):
        serial.Serial(port=name, baudrate=57600)
    err = capsys.readouterr().err
    assert "[codrone-sim] Refusing to open {}".format(name) in err
    assert hook.current().open_errors


def test_serial_refuses_the_drone_hidden_by_only(capsys):
    hook.install([(1, 1111), (2, 2222)], only=2)
    with pytest.raises(SerialException):
        serial.Serial("SIM-DRONE-1")
    assert "drone 1 is not available" in capsys.readouterr().err


def test_serial_for_url_follows_the_same_rules(raw_peer):
    hook.install([(1, raw_peer.port)])
    with pytest.raises(SerialException):
        serial.serial_for_url("/dev/ttyUSB0")
    s = serial.serial_for_url("SIM-DRONE-1", baudrate=57600)
    assert s.is_open
    s.close()


def test_blocker_lists_nothing_and_refuses_everything(real_port_present, capsys):
    hook.install_blocker("strict mode says no.")
    assert devices() == []
    with pytest.raises(SerialException):
        serial.Serial("/dev/ttyACM0")
    with pytest.raises(SerialException):
        serial.Serial("SIM-DRONE-1")
    assert "strict mode says no." in capsys.readouterr().err


def test_connecting_to_a_dead_simulator_gives_a_clear_error(capsys):
    hook.install([(1, support.free_port())])
    with pytest.raises(SerialException):
        serial.Serial("SIM-DRONE-1")
    err = capsys.readouterr().err
    assert "Could not reach the simulator's drone 1" in err
    assert hook.current().opened == []


# ---------------------------------------------------------------- the Serial object

def test_serial_without_a_port_stays_closed():
    # codrone_edu's _open_desktop starts with `serial.Serial(); ser.close()`
    hook.install([(1, 1111)])
    s = serial.Serial()
    assert not s.is_open
    assert not s.isOpen()
    s.close()


def test_open_prints_the_banner_once(raw_peer, capsys):
    hook.install([(1, raw_peer.port)])
    s = serial.Serial(port="SIM-DRONE-1", baudrate=57600)
    out = capsys.readouterr().out
    assert out.count("[codrone-sim] Flying the SIMULATOR (drone 1)") == 1
    assert hook.BANNER.format(drone=2) == "[codrone-sim] Flying the SIMULATOR (drone 2)"
    s.close()


def test_serial_api_used_by_the_library(raw_peer):
    hook.install([(1, raw_peer.port)])
    s = serial.Serial(port="SIM-DRONE-1", baudrate=57600)
    assert isinstance(s, serial.SerialBase)
    assert s.is_open and s.isOpen()
    assert s.port == "SIM-DRONE-1" and s.name == "SIM-DRONE-1"
    assert s.baudrate == 57600 and s.timeout is None
    assert s.write(b"\x0a\x55abc") == 5
    assert s.write(bytearray(b"de")) == 2
    s.flush()
    assert raw_peer.recv_exactly(7) == b"\x0a\x55abcde"
    raw_peer.conn.sendall(b"xyz")
    assert s.read() == b"x"  # read(size=1), blocking, like the library's receive thread
    deadline = time.time() + 2
    while s.in_waiting < 2 and time.time() < deadline:
        time.sleep(0.01)
    assert s.in_waiting == 2
    assert s.read(2) == b"yz"
    assert s.out_waiting == 0
    s.close()
    assert not s.is_open and not s.isOpen()


def test_read_timeouts(raw_peer):
    hook.install([(1, raw_peer.port)])
    s = serial.Serial("SIM-DRONE-1", timeout=0.2)
    raw_peer.wait()
    t0 = time.monotonic()
    assert s.read(1) == b""
    assert 0.15 <= time.monotonic() - t0 < 1.0
    raw_peer.conn.sendall(b"ab")
    time.sleep(0.05)
    t0 = time.monotonic()
    assert s.read(5) == b"ab"  # partial read once the timeout runs out
    assert time.monotonic() - t0 < 1.0
    s.timeout = 0
    t0 = time.monotonic()
    assert s.read(1) == b""  # non-blocking
    assert time.monotonic() - t0 < 0.1
    raw_peer.conn.sendall(b"q")
    time.sleep(0.05)
    assert s.read(1) == b"q"
    s.close()


def test_reset_input_buffer_and_read_all(raw_peer):
    hook.install([(1, raw_peer.port)])
    s = serial.Serial("SIM-DRONE-1", timeout=0.5)
    raw_peer.wait().sendall(b"old bytes")
    time.sleep(0.1)
    s.reset_input_buffer()
    assert s.in_waiting == 0
    raw_peer.conn.sendall(b"new")
    time.sleep(0.1)
    assert s.read_all() == b"new"
    s.close()


def test_closed_port_raises_like_pyserial(raw_peer):
    hook.install([(1, raw_peer.port)])
    s = serial.Serial("SIM-DRONE-1")
    s.close()
    s.close()  # twice is fine
    with pytest.raises(PortNotOpenError):
        s.read()
    with pytest.raises(PortNotOpenError):
        s.write(b"x")
    with pytest.raises(PortNotOpenError):
        s.in_waiting


def test_blocking_read_returns_when_the_port_is_closed(raw_peer):
    """the library joins its receive thread, then closes the port it is blocked on."""
    hook.install([(1, raw_peer.port)])
    s = serial.Serial("SIM-DRONE-1")
    raw_peer.wait()
    result = {}

    def reader():
        try:
            result["data"] = s.read()
        except Exception as e:  # noqa: BLE001
            result["error"] = e

    t = threading.Thread(target=reader, daemon=True)
    t.start()
    time.sleep(0.2)
    assert t.is_alive()
    s.close()
    t.join(2)
    assert not t.is_alive()
    assert result == {"data": b""}


def test_read_raises_when_the_simulator_hangs_up(raw_peer, capsys):
    hook.install([(1, raw_peer.port)])
    s = serial.Serial("SIM-DRONE-1")
    raw_peer.hang_up()
    with pytest.raises(SerialException):
        s.read()
    assert "The simulator closed the connection to drone 1" in capsys.readouterr().err
    with pytest.raises(SerialException):  # and it keeps raising, it never blocks forever
        s.read()


def test_write_fails_once_the_simulator_is_gone(raw_peer):
    hook.install([(1, raw_peer.port)])
    s = serial.Serial("SIM-DRONE-1")
    raw_peer.hang_up()
    raw_peer.listener.close()
    with pytest.raises(SerialException):
        for _ in range(200):
            s.write(b"\x0a\x55" + b"x" * 64)
            time.sleep(0.005)


def test_a_burst_of_frames_arrives_whole_and_in_order(raw_peer):
    """controller_draw_image sends ~16000 small frames back to back."""
    hook.install([(1, raw_peer.port)])
    s = serial.Serial("SIM-DRONE-1")
    frames = [bytes([0x0A, 0x55, 0x82, 5, 0x70, 0x20, i % 256, i // 256, 0, 0, 0, 0, 0]) for i in range(16000)]
    expected = b"".join(frames)
    got = {}
    t = threading.Thread(target=lambda: got.setdefault("data", raw_peer.recv_exactly(len(expected))))
    t.start()
    for f in frames:
        s.write(f)
    t.join(20)
    assert got["data"] == expected
    s.close()


def test_uninstall_puts_pyserial_back():
    original_serial, original_comports = serial.Serial, list_ports.comports
    hook.install([(1, 1111)])
    assert serial.Serial is hook.SimSerial
    assert list_ports.comports is hook.comports
    hook.uninstall()
    assert serial.Serial is original_serial
    assert list_ports.comports is original_comports
    assert not hook.is_installed()


# ---------------------------------------------------------------- codrone_edu import order

PATCH_CHECK = """
import sys
{first}
{second}
import codrone_edu.drone as d
print(sorted(p.device for p in d.comports()))
print(d.serial.Serial.__name__)
"""


@support.needs_codrone_edu
@pytest.mark.parametrize("order", ["hook first", "library first"])
def test_library_sees_the_hook_whatever_the_import_order(order):
    install = "from codrone_sim import hook; hook.install([(1, 1111), (2, 2222)])"
    library = "import codrone_edu.drone"
    first, second = (install, library) if order == "hook first" else (library, install)
    r = support.run_python(PATCH_CHECK.format(first=first, second=second))
    assert r.returncode == 0, r.stderr
    lines = r.stdout.strip().splitlines()
    assert lines[-2] == "['SIM-DRONE-1', 'SIM-DRONE-2']"
    assert lines[-1] == "SimSerial"
