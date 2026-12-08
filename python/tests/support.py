"""helpers for the unit tests: a raw socket peer, the fake simulator, subprocess runners."""

import importlib.util
import os
import socket
import subprocess
import sys
import threading

import pytest

import fakesim

HERE = os.path.dirname(os.path.abspath(__file__))
PYTHON_DIR = os.path.dirname(HERE)


class FakeSim(object):
    """fake drone ports + control port + discovery file in a temp folder."""

    def __init__(self, tmp_path, drones=1, capture=True):
        self.drones = [fakesim.FakeDroneServer() for _ in range(drones)]
        self.control = fakesim.FakeControlServer()
        self.discovery = tmp_path / "running.json"
        fakesim.write_discovery(self.discovery, [d.port for d in self.drones], self.control.port,
                                capture=capture)

    @property
    def pairs(self):
        return [(i + 1, d.port) for i, d in enumerate(self.drones)]

    def close(self):
        for d in self.drones:
            d.close()
        self.control.close()


class RawPeer(object):
    """the simulator end of one drone socket, for byte-level tests."""

    def __init__(self):
        self.listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.listener.bind(("127.0.0.1", 0))
        self.listener.listen(1)
        self.port = self.listener.getsockname()[1]
        self.conn = None
        self._accepted = threading.Event()
        threading.Thread(target=self._accept, daemon=True).start()

    def _accept(self):
        try:
            self.conn, _ = self.listener.accept()
        except OSError:
            return
        self._accepted.set()

    def wait(self, timeout=5):
        assert self._accepted.wait(timeout), "the hook never connected"
        return self.conn

    def recv_exactly(self, n, timeout=10):
        conn = self.wait()
        conn.settimeout(timeout)
        data = b""
        while len(data) < n:
            chunk = conn.recv(min(65536, n - len(data)))
            if not chunk:
                break
            data += chunk
        return data

    def hang_up(self):
        conn = self.wait()
        try:
            conn.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        conn.close()

    def close(self):
        if self.conn is not None:
            try:
                self.conn.close()
            except OSError:
                pass
        self.listener.close()


def free_port():
    """a localhost port with nothing listening on it (closed right away)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


def has_codrone_edu():
    return importlib.util.find_spec("codrone_edu") is not None


needs_codrone_edu = pytest.mark.skipif(not has_codrone_edu(), reason="codrone-edu is not installed")


def _env(extra):
    env = dict(os.environ)
    env["PYTHONUNBUFFERED"] = "1"
    env["PYTHONDONTWRITEBYTECODE"] = "1"
    env.update(extra or {})
    return env


def run_cli(args, env=None, cwd=None, timeout=60):
    """run `python -m codrone_sim ...` in a subprocess."""
    return subprocess.run([sys.executable, "-m", "codrone_sim"] + list(args), capture_output=True,
                          text=True, env=_env(env), cwd=cwd, timeout=timeout)


def run_python(code, env=None, cwd=None, timeout=60, python=None):
    return subprocess.run([python or sys.executable, "-c", code], capture_output=True, text=True,
                          env=_env(env), cwd=cwd, timeout=timeout)


def write(path, text):
    with open(str(path), "w", encoding="utf-8") as f:
        f.write(text)
    return str(path)
