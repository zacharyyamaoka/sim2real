"""docs/homing_replay.py: the event it marks (pure, any Python) and a loadable Rerun recording from a short episode (data_recorder's venv,
which has the house Rerun; skipped where Rerun or robot_msgs.viz.rerun is missing).

    env -u VIRTUAL_ENV /home/bam/data_recorder/.venv/bin/python -m pytest tests/test_homing_replay.py
"""

from __future__ import annotations

import importlib.util
import math
import subprocess
import sys
from pathlib import Path

import pytest

TOOL = Path(__file__).resolve().parents[1] / "docs" / "homing_replay.py"
ROLES = ["J1", "J2", "C1", "W1", "W2", "W3", "CLAW"]
URDF = """<?xml version="1.0"?>
<robot name="two_link">
  <link name="base_link"><visual><geometry><box size="0.1 0.1 0.1"/></geometry></visual></link>
  <link name="l1"><visual><origin xyz="0 0 -0.15"/><geometry><box size="0.03 0.03 0.3"/></geometry></visual></link>
  <link name="moving_finger"><visual><geometry><box size="0.02 0.02 0.08"/></geometry></visual></link>
  <joint name="revolute_6" type="continuous"><parent link="base_link"/><child link="l1"/><axis xyz="0 1 0"/></joint>
  <joint name="revolute_5" type="continuous"><origin xyz="0 0 -0.3"/><parent link="l1"/><child link="moving_finger"/>
    <axis xyz="1 0 0"/></joint>
</robot>
"""


def _tool():
    spec = importlib.util.spec_from_file_location("homing_replay", TOOL)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def short_episode(urdf: str = "", outcome: str = "aborted: W1 sprang free") -> dict:
    """A 2 s episode at 50 Hz: W1 accelerates through its 85.9 deg/s ceiling at t 1.5 s while powered."""
    n = 101
    t = [k * 0.02 for k in range(n)]
    w1 = [40.0 + 60.0 * s for s in t]
    rows = lambda value: [[value(k, i) for i in range(7)] for k in range(n)]  # noqa: E731
    speed = rows(lambda k, i: w1[k] if i == 3 else 0.0)
    return {"seed": 1, "index": 0, "row": "stock", "start": "test start", "roles": ROLES, "t": t,
            "step": ["W1 park touch" if s < 1.0 else "W1 parks back" for s in t],
            "setpoint_deg": rows(lambda k, i: 10.0 * t[k] if i == 3 else None), "motor_deg": rows(lambda k, i: 9.0 * t[k]),
            "link_deg": rows(lambda k, i: 9.0 * t[k]), "velocity_deg_s": speed, "effort_nm": rows(lambda k, i: 0.5),
            "cap_nm": rows(lambda k, i: 1.02 if i == 3 else None), "belt": [[] for _ in t], "self_contact": [[] for _ in t],
            "urdf_joints": {"revolute_6": [math.radians(30.0 * s) for s in t], "revolute_5": [0.0] * n},
            "base_in_world": {"position_m": [0.0, 0.0, 0.65], "quat_wxyz": [0.0, 0.0, 0.0, 1.0]},
            "belt_box_world": {"centre_m": [0.0, 0.0, -0.05], "half_m": [0.3, 0.2, 0.05]}, "urdf": urdf,
            "report": {"outcome": outcome, "outcome_class": "aborted", "peak_speed_deg_s": {"W1": 161.0}, "speed_ceiling_deg_s": dict.fromkeys(ROLES, 85.9), "stalls": []}}


def test_the_event_is_the_first_powered_sample_over_the_ceiling():
    trace = short_episode()
    t, text, joint = _tool().find_event(trace)
    assert joint == "W1"
    assert t == pytest.approx(2.0)  # the worst sample: 40 + 60 t peaks at the end
    assert "85.9 deg/s" in text and "first over at t 0.78 s" in text and "W1 parks back" in text


def test_a_named_step_wins_and_a_trip_brings_its_own_time():
    tool = _tool()
    assert tool.find_event(short_episode(), "W1 parks back")[0] == pytest.approx(1.0)
    trace = short_episode(outcome="tripped: runaway: J2 at 91 deg/s powered, over 86 deg/s at t 1.40 s in step 'C1 seeks'")
    trace["cap_nm"] = [[None] * 7 for _ in trace["t"]]  # nothing powered over its ceiling: the trip's own time
    assert tool.find_event(trace)[0] == pytest.approx(1.40) and tool.find_event(trace)[2] == "J2"


def test_render_writes_a_recording_rerun_loads(tmp_path):
    rr = pytest.importorskip("rerun")
    pytest.importorskip("robot_msgs.viz.rerun")
    urdf = tmp_path / "two_link.urdf"
    urdf.write_text(URDF)
    out = tmp_path / "short.rrd"
    marked = _tool().render(short_episode(str(urdf)), out, caption="test episode", joints=["W1"])
    assert marked["joint"] == "W1" and out.stat().st_size > 0
    # the viewer's own loader: the CLI beside the SDK verifies the file and lists what it holds
    binary = Path(sys.executable).parent / "rerun"
    if not binary.exists():
        pytest.skip(f"no rerun CLI beside {sys.executable} (rerun-sdk {rr.__version__})")
    verified = subprocess.run([str(binary), "rrd", "verify", str(out)], capture_output=True, text=True, timeout=120)
    assert verified.returncode == 0, verified.stderr[-800:]
    printed = subprocess.run([str(binary), "rrd", "print", str(out)], capture_output=True, text=True, timeout=120).stdout
    for must in ("/plots/speed/3/speed", "/plots/torque/3/cap_", "/events", "/world/twin/event", "/notes/now", "/world/twin/robot",
                 "/world/twin/belt"):
        assert must in printed, must
