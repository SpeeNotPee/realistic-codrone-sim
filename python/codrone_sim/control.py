"""talking to a running simulator over its control port.

the control port speaks newline-delimited json, one object per line each way:

    -> {"cmd": "snapshot", "drone": 1}
    <- {"ok": true, ...}          or   {"ok": false, "error": "..."}

the cli uses it to check the simulator is alive (doctor, run, the .pth hook)
and the conformance suite uses it to read the simulated world and inject
sticks, buttons, walls and so on.
"""

import json
import socket
import threading

HOST = "127.0.0.1"
CMD_KEY = "cmd"


class ControlError(Exception):
    """the simulator answered {"ok": false} or something that isn't json."""


class ControlClient(object):
    """one connection to the control port. thread-safe, one call at a time."""

    def __init__(self, port, host=HOST, timeout=5.0):
        self.port = int(port)
        self._sock = socket.create_connection((host, self.port), timeout=timeout)
        self._sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self._reader = self._sock.makefile("rb")
        self._lock = threading.Lock()

    def call(self, cmd, **params):
        """send one command and return the reply dict. raises ControlError on ok:false."""
        message = dict(params)
        message[CMD_KEY] = cmd
        line = (json.dumps(message) + "\n").encode("utf-8")
        with self._lock:
            self._sock.sendall(line)
            raw = self._reader.readline()
        if not raw:
            raise ControlError("the simulator closed the control connection")
        try:
            reply = json.loads(raw.decode("utf-8"))
        except ValueError:
            raise ControlError("the simulator sent something that isn't json: {!r}".format(raw[:200]))
        if not isinstance(reply, dict) or reply.get("ok") is not True:
            error = reply.get("error") if isinstance(reply, dict) else reply
            raise ControlError("{} failed: {}".format(cmd, error))
        return reply

    def close(self):
        for thing in (self._reader, self._sock):
            try:
                thing.close()
            except OSError:
                pass

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
