"""probe/viewer: the viser viewer builds from a result, serves, reports what it shows, and stops. No browser.

ACCEPTANCE (frozen 2026-12-02 before the code; implementers never edit this file). Skipped where viser is not
installed (it is an extra; the house viewer `viser_3d_viewer` pins viser 1.1.1). The result is the hand-built one
(tests/probe_fixture.py), so the viewer is proven before any real result exists, and again from a saved folder.

What is held: the handle's contract (url, state(), set_view(), stop()) and the command line's (exactly one READY line,
serves, exits on SIGTERM). What it LOOKS like is not judged here: that is the headless-viser screenshot review.

    env -u VIRTUAL_ENV PYTHONPATH=<worktrees>/src:... <a python with viser> -m pytest -q tests/test_probe_viewer.py
"""

from __future__ import annotations

import os
import queue
import re
import signal
import socket
import subprocess
import sys
import threading
import time
import urllib.request
from pathlib import Path

import pytest

pytest.importorskip("viser")

from probe_fixture import CONTACTS, SURFACES, synthetic_result  # noqa: E402
from sim2real.probe.result import ProbeSurfacesResult  # noqa: E402
from sim2real.probe.viewer import LAYERS, VIEWS, view  # noqa: E402

READY = re.compile(r"^READY http://127\.0\.0\.1:(\d+)/$")


def _get(url: str) -> int:
    with urllib.request.urlopen(url, timeout=10) as response:
        return response.status


def _port(url: str) -> int:
    match = re.fullmatch(r"http://127\.0\.0\.1:(\d+)/", url)
    assert match, url
    return int(match.group(1))


def _port_is_free(port: int, within_s: float = 10.0) -> bool:
    """True once nothing accepts connections on the port any more (polled, a stop may take a moment)."""
    deadline = time.monotonic() + within_s
    while time.monotonic() < deadline:
        try:
            socket.create_connection(("127.0.0.1", port), timeout=0.5).close()
        except OSError:
            return True
        time.sleep(0.1)
    return False


@pytest.fixture
def result() -> ProbeSurfacesResult:
    return synthetic_result()


def _check_state(state: dict, expected_view: str) -> None:
    assert set(state) >= {"view", "contacts", "surfaces", "layers"}
    assert state["view"] == expected_view
    assert state["contacts"] == CONTACTS
    assert state["surfaces"] == list(SURFACES)
    assert set(state["layers"]) >= set(LAYERS) and all(isinstance(on, bool) for on in state["layers"].values())
    assert state["layers"]["contacts"] is True                      # the probe points are shown before AND after
    assert state["layers"]["nominal" if expected_view == "before" else "fitted"] is True


def test_the_view_names_are_before_and_after():
    """The viewer has exactly two views, before and after, and a fixed set of layers a state reports."""
    assert VIEWS == ("before", "after")
    assert {"nominal", "fitted", "contacts"} <= set(LAYERS)


def test_view_serves_a_result_reports_what_it_shows_and_stops(result):
    """view(result) returns at once with a running viewer: its page answers 200, its state has the fixture's 16
    contacts on its 3 surfaces, it opens on "after", set_view flips to "before" and back, and stop() frees the port."""
    handle = view(result, port=0)
    try:
        port = _port(handle.url)
        assert port > 0 and _get(handle.url) == 200
        _check_state(handle.state(), "after")
        handle.set_view("before")
        _check_state(handle.state(), "before")
        handle.set_view("after")
        _check_state(handle.state(), "after")
        with pytest.raises(ValueError):
            handle.set_view("sideways")
        assert handle.state()["view"] == "after"                    # a refused name changes nothing
        assert _get(handle.url) == 200                              # still serving after the switches
    finally:
        handle.stop()
    assert _port_is_free(port)
    handle.stop()                                                   # stopping twice is safe


def test_the_result_is_not_changed_by_being_viewed(result):
    """Viewing reads the result; the value handed in is the same afterwards."""
    before = result.to_dict()
    handle = result.view(port=0)                                    # the result's own door to the same viewer
    try:
        handle.set_view("before")
        assert handle.state()["contacts"] == CONTACTS
    finally:
        handle.stop()
    assert result.to_dict() == before


def test_a_result_loaded_from_a_saved_folder_views_the_same(result, tmp_path):
    """save -> load -> view shows what view(result) shows: the same contacts, surfaces and layers."""
    result.save(tmp_path / "run")
    loaded = ProbeSurfacesResult.load(tmp_path / "run")
    first, second = view(result, port=0), view(loaded, port=0)
    try:
        assert first.url != second.url                              # two viewers, two free ports
        assert _get(second.url) == 200
        _check_state(second.state(), "after")
        assert second.state() == first.state()
    finally:
        first.stop()
        second.stop()


def test_a_result_with_no_robot_and_no_truth_still_views(result):
    """A real-cell result has no hidden truth, and a result may come without a RobotView: the viewer shows what there
    is and reports those layers off."""
    from dataclasses import replace

    handle = view(replace(result, robot=None, truth=None), port=0)
    try:
        state = handle.state()
        assert state["contacts"] == CONTACTS and state["view"] == "after"
        assert state["layers"]["robot"] is False and state["layers"]["truth"] is False
    finally:
        handle.stop()


def test_the_command_prints_one_ready_line_serves_and_exits_on_sigterm(result, tmp_path):
    """`python -m sim2real.probe view <folder> --port 0` prints exactly one `READY http://127.0.0.1:<port>/` line,
    answers on that port, and exits when it is sent SIGTERM."""
    folder = tmp_path / "run"
    result.save(folder)
    process = subprocess.Popen([sys.executable, "-m", "sim2real.probe", "view", str(folder), "--port", "0"],
                               stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, env=dict(os.environ),
                               cwd=str(Path(__file__).resolve().parent))
    # the command's output (stderr folded in) is read on a thread, so a viewer that never prints READY fails the test
    # instead of hanging it, and a chatty one never blocks on a full pipe
    seen: queue.Queue[str | None] = queue.Queue()

    def pump() -> None:
        for line in process.stdout:
            seen.put(line.rstrip("\n"))
        seen.put(None)

    threading.Thread(target=pump, daemon=True).start()
    lines: list[str] = []
    try:
        deadline = time.monotonic() + 60.0
        url = None
        while url is None and time.monotonic() < deadline:
            try:
                line = seen.get(timeout=0.5)
            except queue.Empty:
                continue
            if line is None:
                break                                               # the command ended before it was ready
            lines.append(line)
            if READY.match(line):
                url = line.removeprefix("READY ")
        if url is None:
            pytest.fail(f"no READY line within 60 s; the command printed {lines!r}")
        assert _get(url) == 200
        process.send_signal(signal.SIGTERM)
        try:
            process.wait(timeout=20.0)
        except subprocess.TimeoutExpired:
            pytest.fail("the viewer did not exit within 20 s of SIGTERM")
        while (line := seen.get(timeout=5.0)) is not None:          # what it printed while stopping
            lines.append(line)
        assert sum(1 for line in lines if line.startswith("READY")) == 1, lines
        assert _port_is_free(_port(url))
    finally:
        if process.poll() is None:
            process.kill()
            process.wait()
