"""The One Dof Test Rack's hard-stop stations on their twins of record: the body turns through its arc and stops AT each stop.

    env -u VIRTUAL_ENV /home/bam/bam_ws/src/dev/bam_rack_twin/.venv/bin/python -m pytest -q -p no:cacheprovider /home/bam/sim2real/tests/test_rack_hardstops.py

WHY (2026-11-30, Zach on the rack: "I haven't seen the rest of the rack moving yet"): the two hard-stop stations, CAN 13 (the JMC60
stop plate, CAD revolute_6) and CAN 1 (the GIM43 disc with a pin), had no simulator with a stop in it. Every rack twin of record is a
bare hinge with no range, so the stock seek (robot_msgs find_hardstop, what robot_skills' HomeHardstops plays) turned straight
through the stop: before this, CAN 13's plate went from -172 deg to -545 deg and the seek ended "no contact within max_travel".

What is measured here is the twin's TRUE joint angle (GroundTruth), tick by tick, never the plan's own report: the body must cover its
arc, reach each stop, and never pass it by more than the stop's measured give under the seek's torque cap.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

mujoco = pytest.importorskip("mujoco", reason="the MuJoCo backend needs the sim extra")

from sim2real.hardware.mujoco import STOP_SOLIMP, STOP_SOLREF, with_stops  # noqa: E402

BUNDLE = Path.home() / ".cache" / "cad2robot-build" / "bundles" / "a7b1095" / "fixtures" / "cad2robot" / "one_dof_test_rack"
DEG = math.pi / 180.0
# How close "reached" must be, and how far past a stop the body may go: the stop's give under the seek's cap (measured below,
# < 0.1 deg for both stations) plus the board's following lag at the touch; 0.5 deg is a fifth of a 10:1 rotor's 36 deg turn / 14.
REACH_RAD = 0.5 * DEG


def _bare(joint: str) -> str:
    return f"""<mujoco model="{joint}_bare_hinge">
  <option timestep="0.0002" gravity="0 0 0"/>
  <worldbody>
    <body name="{joint}_link">
      <inertial pos="0 0 0" mass="1e-6" diaginertia="1e-9 1e-9 1e-9"/>
      <joint name="{joint}" type="hinge" axis="0 0 1" armature="0.00342" damping="0.15"/>
    </body>
  </worldbody>
</mujoco>
"""


def test_with_stops_limits_a_bare_hinge_in_radians() -> None:
    """The stop is a joint limit in radians (a bare hinge has no compiler element, so MuJoCo would read degrees) with cad2robot's
    stiffness, and a torque pressing past it is held there."""
    xml = with_stops(_bare("j"), "j", (-6.004219, 0.0))
    model = mujoco.MjModel.from_xml_string(xml)
    joint = model.joint("j")
    assert bool(model.jnt_limited[joint.id])
    assert list(model.jnt_range[joint.id]) == pytest.approx([-6.004219, 0.0])
    assert list(model.jnt_solref[joint.id]) == pytest.approx(list(STOP_SOLREF))
    assert list(model.jnt_solimp[joint.id]) == pytest.approx(list(STOP_SOLIMP))
    data = mujoco.MjData(model)
    data.qpos[0] = -0.1
    data.qfrc_applied[0] = 2.5
    for _ in range(5000):  # 1 s
        mujoco.mj_step(model, data)
    assert -REACH_RAD < float(data.qpos[0]) < REACH_RAD
    one_sided = mujoco.MjModel.from_xml_string(with_stops(_bare("j"), "j", (None, 0.0)))
    assert one_sided.jnt_range[0][0] < -1000.0
    with pytest.raises(ValueError):
        with_stops(_bare("j"), "j", (0.0, -1.0))
    with pytest.raises(ValueError):
        with_stops(_bare("j"), "other", (-1.0, 1.0))


def _cad_stops(cad_joint: str) -> tuple[float, float]:
    """The rack export's own stops (cad2robot hardstops.json, the fcl sweep of the CAD meshes), never typed here."""
    path = BUNDLE / "hardstops.json"
    if not path.is_file():
        pytest.skip(f"the rack's Fusion export a7b1095 is not in the bundle cache ({path})")
    entry = json.loads(path.read_text())["joints"][cad_joint]
    return float(entry["lower"]["q_rad"]), float(entry["upper"]["q_rad"])


# station joint, CAN id, where the stops come from, seek speed (rad/s), seek torque cap (N.m): bam_ws src/deployments/one_dof_test_rack
# config/homing.py's HomeHardstops values for each station
STATIONS = {
    # the JMC60 stop plate: the export's revolute_6, stops [-344.016, 0] deg
    "shoulder_hardstop": (13, lambda: _cad_stops("revolute_6"), 0.3, 2.5),
    # the GIM43 disc's pin: not in the export (Revolute 22 failed to export), so its two contacts as measured on the rack at the
    # 2026-11-15 bring-up (records/one-dof-test-rack/pendulum_stations.json, board frame): 24.6 deg pin, 335.4 deg free arc
    "wrist_hardstop": (1, lambda: (-3.1166, 2.7374), 0.5, 0.4),
}


def seek_both_stops(joint: str, *, stops: tuple[float, float] | None, start_rad: float, speed: float, effort: float):
    """CAN `joint`'s twin of record behind its board gains of record, the stock seek down then up. Returns (run, [(t, q_true)])."""
    from bam_rack_twin import schedule
    from bam_rack_twin.stations import LIVE_RECORD_PATH, load_stations
    from robot_msgs.control import HardwareInterface, JointCommandSequence, JointTable, Servo, run_sequence
    from robot_msgs.control.helpers import find_hardstop, step
    from robot_msgs.robot import RobotConfig

    from sim2real.hardware.mujoco import MujocoConfig

    can = STATIONS[joint][0]
    pid = next(s for s in load_stations(LIVE_RECORD_PATH) if s.can_id == can).output_pid()
    _label, twin = schedule.record_twin(can)
    config = RobotConfig.for_hardware(joint, JointTable(bus="sim", joints={joint: Servo(can_id=can)}), {"sim": "none"})
    travel = 6.5  # more than either arc (344 and 335.4 deg), so a seek that misses its stop runs out of travel instead of hanging
    sequence = JointCommandSequence(name=f"{joint}: both stops", steps=[
        step("lower stop", find_hardstop(joint, -1, speed, effort, travel)),
        step("upper stop", find_hardstop(joint, +1, speed, effort, travel)),
    ])
    rows: list[tuple[float, float]] = []
    backend = MujocoConfig(initial_rad=start_rad, pid=pid, cap_nm=effort, stops_rad=stops)
    with HardwareInterface.from_robot_description(None, backend, config=config, parameters=twin) as hw:
        run = run_sequence(hw, sequence, on_tick=lambda _tick, state: rows.append((float(state.header.stamp), float(state.truth.position[0]))))
    return run, rows


@pytest.mark.parametrize("joint", sorted(STATIONS))
def test_rack_hardstop_station_moves_through_its_arc_and_stops_at_each_stop(joint: str) -> None:
    pytest.importorskip("bam_rack_twin", reason="the rack twins of record run under bam_rack_twin's venv")
    _can, stops_of, speed, effort = STATIONS[joint]
    lower, upper = stops_of()
    run, rows = seek_both_stops(joint, stops=(lower, upper), start_rad=0.5 * (lower + upper), speed=speed, effort=effort)
    q = [row[1] for row in rows]
    assert run.status == "done", run.result.reason
    # the body covered its arc: it was at (or a hair past) each stop
    assert min(q) <= lower + REACH_RAD, f"never reached the lower stop {lower / DEG:.2f} deg: lowest {min(q) / DEG:.2f}"
    assert max(q) >= upper - REACH_RAD, f"never reached the upper stop {upper / DEG:.2f} deg: highest {max(q) / DEG:.2f}"
    # ...and was stopped there: never past a stop by more than its give
    assert min(q) >= lower - REACH_RAD, f"ran {(lower - min(q)) / DEG:.2f} deg past the lower stop"
    assert max(q) <= upper + REACH_RAD, f"ran {(max(q) - upper) / DEG:.2f} deg past the upper stop"
    # it ends held against the upper stop, where the second seek left it
    assert abs(q[-1] - upper) <= REACH_RAD
    # the plan's own touches (one per seek, lower then upper) agree with the truth (a sim copy: sign +1, offset 0)
    touches = run.result.hardstops[joint].touches
    assert len(touches) == 2
    assert touches[0] == pytest.approx(lower, abs=REACH_RAD) and touches[1] == pytest.approx(upper, abs=REACH_RAD)


def test_without_stops_the_same_seek_turns_through_the_stop() -> None:
    """The ruler's other side: the twin of record as written (no stops) is what the rack had, and the seek runs out of travel."""
    pytest.importorskip("bam_rack_twin", reason="the rack twins of record run under bam_rack_twin's venv")
    lower, upper = _cad_stops("revolute_6")
    run, rows = seek_both_stops("shoulder_hardstop", stops=None, start_rad=0.5 * (lower + upper), speed=0.3, effort=2.5)
    assert run.status == "fault" and "no contact" in run.result.reason
    assert min(row[1] for row in rows) < lower - 10 * DEG
