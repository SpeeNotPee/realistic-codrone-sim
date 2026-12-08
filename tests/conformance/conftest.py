"""fixtures for the protocol conformance suite (SPEC: Testing and validation, layer 2).

every test gets its own codrone-sim-headless (fresh ports, seed from the test
id), so the suite is parallel-safe: `pytest -n auto` with pytest-xdist works.

the binary comes from CODRONE_SIM_HEADLESS, else target/release, else
target/debug. without it every test here is skipped with a loud reason,
unless CODRONE_SIM_REQUIRE=1 (CI), which turns the skip into a failure.
"""

import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import cde_harness  # noqa: E402

REQUIRE = os.environ.get("CODRONE_SIM_REQUIRE") == "1"


def pytest_configure(config):
    config.addinivalue_line("markers", "covers(*names): Drone methods this conformance test exercises")
    config.addinivalue_line("markers", "drones(n): how many drones the simulator runs (default 1)")
    config.addinivalue_line("markers", "edition(name): standard or jrotc")


@pytest.hookimpl(hookwrapper=True)
def pytest_runtest_makereport(item, call):
    outcome = yield
    report = outcome.get_result()
    setattr(item, "rep_" + report.when, report)


def pytest_terminal_summary(terminalreporter):
    # checked here and not via the fixture, so it also shows under pytest-xdist
    if cde_harness.find_binary() is None:
        terminalreporter.write_sep("!", "conformance suite skipped", red=True, bold=True)
        terminalreporter.write_line(cde_harness.missing_binary_message(), red=True, bold=True)


@pytest.fixture(scope="session")
def headless_binary():
    binary = cde_harness.find_binary()
    if binary is None:
        if REQUIRE:
            pytest.fail(cde_harness.missing_binary_message() + " (CODRONE_SIM_REQUIRE=1)", pytrace=False)
        pytest.skip(cde_harness.missing_binary_message())
    return binary


@pytest.fixture
def realism():
    """override with @pytest.mark.parametrize("realism", ["ideal", "realistic"])."""
    return "ideal"


@pytest.fixture
def sim(headless_binary, request, tmp_path, realism):
    drones = request.node.get_closest_marker("drones")
    edition = request.node.get_closest_marker("edition")
    s = cde_harness.Sim(headless_binary, tmp_path / "headless.log",
                        drones=drones.args[0] if drones else 1, realism=realism,
                        seed=cde_harness.seed_for(request.node.nodeid),
                        edition=edition.args[0] if edition else None)
    s.start()
    yield s
    s.stop()
    failed = getattr(request.node, "rep_call", None)
    if failed is not None and failed.failed:
        sys.stderr.write("\n--- codrone-sim-headless log ({}) ---\n{}\n".format(
            request.node.nodeid, s.log_tail()))


@pytest.fixture
def cde(sim, tmp_path, request):
    """runs scenario scripts; afterwards checks the covers() marker against real calls."""
    runner = cde_harness.Runner(sim, tmp_path, monitor_drones=tuple(range(1, sim.drones + 1)))
    yield runner
    rep = getattr(request.node, "rep_call", None)
    if rep is None or not rep.passed:
        return
    marker = request.node.get_closest_marker("covers")
    claimed = set(marker.args) if marker else set()
    never_called = sorted(claimed - runner.called)
    assert not never_called, "covers() lists methods the scenarios never called: {}".format(never_called)
