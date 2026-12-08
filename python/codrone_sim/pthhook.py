"""`codrone-sim enable` / `disable`: the .pth file in a python environment.

python runs every `import ...` line in a site-packages *.pth file when it
starts. ours is one line that arms codrone_sim.autohook inside a try block,
so a broken or uninstalled codrone-sim costs one stderr line, never a crash.
the zz_ prefix makes it load after other .pth files, including the ones that
put editable installs on sys.path.
"""

import json
import os
import subprocess
import sysconfig

PTH_NAME = "zz_codrone_sim_hook.pth"
MARKER = "codrone_sim.autohook"

_QUERY = (
    "import json, sysconfig\n"
    "try:\n"
    "    import codrone_sim\n"
    "    version = codrone_sim.__version__\n"
    "except Exception:\n"
    "    version = None\n"
    "print(json.dumps({'site': sysconfig.get_paths()['purelib'], 'codrone_sim': version}))\n"
)


class EnableError(Exception):
    """enable/disable can't do what was asked; the message says why."""


def pth_line(strict=False):
    """the single line written to the .pth file."""
    inner = ("try:\n"
             "    import codrone_sim.autohook\n"
             "    codrone_sim.autohook.arm(strict={strict})\n"
             "except Exception as e:\n"
             "    sys.stderr.write('[codrone-sim] The simulator hook could not load: %s\\n' % e)\n"
             ).format(strict=bool(strict))
    return "import sys; exec({!r})\n".format(inner)


def current_site_dir():
    return sysconfig.get_paths()["purelib"]


def query_python(python):
    """ask another interpreter for its site-packages and its codrone-sim version."""
    try:
        out = subprocess.run([python, "-c", _QUERY], capture_output=True, text=True, timeout=60)
    except (OSError, subprocess.SubprocessError) as e:
        raise EnableError("Could not run {}: {}".format(python, e))
    if out.returncode != 0:
        raise EnableError("{} failed: {}".format(python, out.stderr.strip()[-400:]))
    try:
        return json.loads(out.stdout.strip().splitlines()[-1])
    except (ValueError, IndexError):
        raise EnableError("{} gave an answer I can't read: {!r}".format(python, out.stdout[-200:]))


def resolve_site_dir(python=None, site_dir=None):
    """which site-packages folder to use, checking codrone-sim is importable there."""
    if site_dir:
        return site_dir
    if not python:
        return current_site_dir()
    info = query_python(python)
    if not info.get("codrone_sim"):
        raise EnableError(
            "codrone-sim is not installed in {py}, so the hook would fail there. "
            "Install it first: {py} -m pip install codrone-sim".format(py=python))
    return info["site"]


def pth_path(site_dir):
    return os.path.join(site_dir, PTH_NAME)


def enable(site_dir, strict=False):
    """write the .pth file. returns its path."""
    path = pth_path(site_dir)
    try:
        os.makedirs(site_dir, exist_ok=True)
        with open(path, "w", encoding="utf-8") as f:
            f.write(pth_line(strict))
    except OSError as e:
        raise EnableError("Could not write {}: {}. Use a virtual environment you own, "
                          "or run the command with permission to write there.".format(path, e))
    return path


def disable(site_dir):
    """remove the .pth file. returns its path, or None if it wasn't there."""
    path = pth_path(site_dir)
    if not os.path.exists(path):
        return None
    try:
        os.remove(path)
    except OSError as e:
        raise EnableError("Could not remove {}: {}".format(path, e))
    return path


def read_state(site_dir):
    """None if not enabled, else {"path": ..., "strict": bool}."""
    path = pth_path(site_dir)
    try:
        with open(path, "r", encoding="utf-8") as f:
            text = f.read()
    except OSError:
        return None
    return {"path": path, "strict": "strict=True" in text, "ours": MARKER in text}
