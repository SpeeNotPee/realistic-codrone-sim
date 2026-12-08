"""the coverage gate: every public Drone method has a conformance test or a written reason.

the list of methods comes from introspecting the installed codrone_edu, so a
new library release with new functions fails here until someone covers them.
covered names come from the @pytest.mark.covers(...) markers in this folder
(read with ast, so this test needs no simulator). the cde fixture separately
checks that each scenario really called every method its marker claims.
"""

import ast
import inspect
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent

# public methods that get no scenario, and why
SKIPPED = {
    "add_callback": "emscripten-only: registers browser UI callbacks and returns at once on desktop",
    "initialize_data": "swarm-only: returns an asyncio task for Drone(swarm=True), which the "
                       "desktop path and this suite don't use (protocol.md, Unsupported paths)",
    "controller_preview_canvas": "opens an image viewer window on the PC; sends nothing to the "
                                 "controller (it shows the library's preview canvas)",
    "update_lostconnection_data": "never runs on the desktop: the library's Parser (storage.py) has no "
                                  "LostConnection entry, so the reply is dropped before this handler. "
                                  "test_sensors checks the controller answers and the data stays [0, 0]",
}


def public_drone_methods():
    drone = pytest.importorskip("codrone_edu.drone")
    return sorted(n for n, v in inspect.getmembers(drone.Drone) if not n.startswith("_") and callable(v))


def _string_list(node, constants):
    if isinstance(node, ast.Constant) and isinstance(node.value, str):
        return [node.value]
    if isinstance(node, ast.Starred) and isinstance(node.value, ast.Name):
        return list(constants.get(node.value.id, []))
    return []


def _module_constants(tree):
    constants = {}
    for node in tree.body:
        if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name):
            value = node.value
            if isinstance(value, (ast.List, ast.Tuple)):
                items = [e.value for e in value.elts if isinstance(e, ast.Constant) and isinstance(e.value, str)]
                if items:
                    constants[node.targets[0].id] = items
    return constants


def _is_covers(decorator):
    func = decorator.func if isinstance(decorator, ast.Call) else None
    return isinstance(func, ast.Attribute) and func.attr == "covers"


def covered_methods():
    """{method name: [test names]} from the covers() markers."""
    found = {}
    for path in sorted(HERE.glob("test_*.py")):
        tree = ast.parse(path.read_text(encoding="utf-8"))
        constants = _module_constants(tree)
        for node in ast.walk(tree):
            if not isinstance(node, ast.FunctionDef):
                continue
            for decorator in node.decorator_list:
                if not _is_covers(decorator):
                    continue
                for arg in decorator.args:
                    for name in _string_list(arg, constants):
                        found.setdefault(name, []).append("{}::{}".format(path.name, node.name))
    return found


def test_every_public_method_is_covered_or_skipped_with_a_reason():
    methods = set(public_drone_methods())
    covered = covered_methods()
    missing = sorted(methods - set(covered) - set(SKIPPED))
    assert not missing, "public Drone methods with no conformance test and no skip reason: {}".format(missing)


def test_covers_markers_name_real_methods():
    methods = set(public_drone_methods())
    unknown = sorted(set(covered_methods()) - methods)
    assert not unknown, "covers() names that aren't Drone methods (typo?): {}".format(unknown)


def test_skips_are_real_methods_with_reasons_and_not_also_covered():
    methods = set(public_drone_methods())
    assert set(SKIPPED) <= methods
    assert all(len(reason) > 20 for reason in SKIPPED.values())
    assert not set(SKIPPED) & set(covered_methods())


def test_report_coverage_numbers(capsys):
    methods = public_drone_methods()
    covered = [m for m in methods if m in covered_methods()]
    with capsys.disabled():
        print("\nconformance coverage: {} of {} public Drone methods covered, {} skipped with a reason".format(
            len(covered), len(methods), len(SKIPPED)))
