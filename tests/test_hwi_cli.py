"""The `hwi` command: one line, from any cwd, launches a hardware folder on a backend and shows the live table.

    BAM_LANE_NO_DEVICES=1 uv run --frozen --directory /home/bam/sim2real --extra sim --extra test pytest -q -p no:cacheprovider tests/test_hwi_cli.py

Run as subprocesses from /tmp (not the repo), through `python -m sim2real.hwi` (the fallback spelling, always there) and once through the
installed `hwi` script, as a person would type it.
"""

from __future__ import annotations

import math
import os
import subprocess
import sys
from pathlib import Path

import pytest

pytest.importorskip("mujoco", reason="the mjcf backend needs the sim extra")

from sim2real.hardware import conformance  # noqa: E402
from sim2real.hwi import backends, table  # noqa: E402
from sim2real.hwi.cli import resolve_folder  # noqa: E402

FOLDER = "pendulum_can11"
JOINT = "can11_hinge"
ENV = {**os.environ, "BAM_LANE_NO_DEVICES": "1"}
CWD = "/tmp"


def hwi(*args: str, timeout: float = 240.0) -> subprocess.CompletedProcess:
    return subprocess.run([sys.executable, "-m", "sim2real.hwi", *args], cwd=CWD, env=ENV, capture_output=True, text=True,
                          timeout=timeout)


def _backends() -> list[str]:
    return [b for b in backends.names(resolve_folder(FOLDER)) if b != "real"]


@pytest.mark.parametrize("backend", _backends())
def test_launch_once_prints_the_table(backend):
    run = hwi("launch", FOLDER, "--backend", backend, "--once")
    assert run.returncode == 0, run.stderr + run.stdout
    out = run.stdout
    assert JOINT in out and "position" in out and "°" in out, out
    header = next(line for line in out.splitlines() if "component" in line)
    for column in ("component", "channel", "field", "value", "unit", "age"):
        assert column in header, header


def test_the_installed_hwi_script_runs_from_any_cwd():
    script = Path(sys.executable).parent / "hwi"
    assert script.is_file(), f"{script} is not installed: re-sync sim2real once (uv run without --no-sync)"
    run = subprocess.run([str(script), "launch", FOLDER, "--backend", "kinematic", "--once"], cwd=CWD, env=ENV,
                         capture_output=True, text=True, timeout=240)
    assert run.returncode == 0, run.stderr
    assert JOINT in run.stdout


def test_check_exits_zero():
    run = hwi("check", FOLDER, "--backend", "kinematic")
    assert run.returncode == 0, run.stderr + run.stdout
    for gate in conformance.GATES:
        assert gate in run.stdout


def test_check_exits_nonzero_when_a_gate_fails(tmp_path):
    # a copy of the folder whose record says another cap than the backend runs: G3 must FAIL and the exit code say so
    import shutil

    from robot_msgs.control import write_lock

    copy = tmp_path / "pendulum_copy"
    shutil.copytree(resolve_folder(FOLDER), copy)
    import re

    source = (copy / "hardware.py").read_text()
    # WHY a pattern and not the literal (2026-12-10): the folder's cap_nm moved from 4.0 to the parts' datasheet cap; this test is
    # about a setting the backend does not declare, whatever the cap of record is
    settings = re.compile(r'settings=\{"period_s": 0\.01, "cap_nm": ([0-9.]+)\}')
    assert len(settings.findall(source)) == 1
    (copy / "hardware.py").write_text(settings.sub(r'settings={"period_s": 0.01, "cap_nm": \1, "no_such_setting": 1.0}', source))
    write_lock(copy)
    run = hwi("check", str(copy), "--backend", "kinematic")
    assert run.returncode != 0, run.stdout
    assert "FAIL" in run.stdout


def test_lock_check_exits_zero():
    run = hwi("lock", FOLDER, "--check")
    assert run.returncode == 0, run.stderr + run.stdout


def test_launch_real_is_refused_without_devices():
    run = hwi("launch", FOLDER, "--backend", "real", "--once")
    assert run.returncode != 0
    assert "BackendUnavailable" in run.stderr and "BAM_LANE_NO_DEVICES" in run.stderr


def test_launch_runs_do_steps_through_the_verbs():
    run = hwi("launch", FOLDER, "--backend", "kinematic", "--once", "--do", f"jog {JOINT} +2deg")
    assert run.returncode == 0, run.stderr + run.stdout
    row = next(line for line in run.stdout.splitlines() if JOINT in line and " position " in f" {line} " and "state" in line)
    value = float(row.split()[3])
    assert math.isclose(value, 2.0, abs_tol=1e-6), row  # kinematic: measured = commanded, shown in degrees


def test_table_shows_angles_in_degrees_and_si_elsewhere():
    from robot_msgs.control import Sample

    rows = [Sample(JOINT, "state", "position", math.pi / 2, "rad", JOINT, 0.0, 10.0),
            Sample(JOINT, "state", "velocity", math.pi, "rad/s", JOINT, 0.0, 10.0),
            Sample(JOINT, "state", "effort", 1.5, "N·m", JOINT, 0.0, 9.5)]
    text = table.render(rows, now=10.25)
    lines = text.splitlines()
    assert "90" in next(line for line in lines if "position" in line) and "°" in text
    assert "180" in next(line for line in lines if "velocity" in line) and "°/s" in text
    assert "1.5" in next(line for line in lines if "effort" in line) and "N·m" in text
    assert "0.75" in next(line for line in lines if "effort" in line)  # age = now - wall_s
