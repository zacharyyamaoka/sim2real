"""probe/result, probe/robot_view, the command line's shape, and the hand-built fixture the viewer is developed on.

ACCEPTANCE (frozen 2026-12-02 before the code; implementers never edit this file). These are the TYPES: they pass
before any planner, executor or fit exists, because tests/probe_fixture.py builds its ProbeSurfacesResult by hand.
The expected numbers are the fixture's own made-up ones and tests/probe_oracle.py's geometry.

    env -u VIRTUAL_ENV PYTHONPATH=<worktrees>/src:... sim2real/.venv/bin/python -m pytest -q tests/test_probe_result.py
"""

from __future__ import annotations

import json
import math
from dataclasses import replace

import numpy as np
import pytest

import probe_fixture as fixture
from probe_oracle import box_face, rigidly_moved
from robot_msgs.geometry import Pose
from sim2real.probe import ProbeSurfacesResult, RobotView, probe_surfaces
from sim2real.probe import result as result_module
from sim2real.probe.__main__ import parser

MM = 1e-3


@pytest.fixture(scope="module")
def result() -> ProbeSurfacesResult:
    return fixture.synthetic_result()


# ── the fixture is what its docstring says ─────────────────────────────────────────────────────────────────────────


def test_the_fixture_builds_a_whole_result_by_hand(result):
    """The synthetic result has a plan, contacts, a fit, a robot and a truth, with the counts its docstring gives."""
    assert len(result.contacts.contacts) == fixture.CONTACTS == 16
    assert result.contacts.surfaces == fixture.SURFACES
    assert result.contacts.missed == fixture.MISSED
    assert len(result.plan.taps) == 14 and len(result.plan.swipes) == 1 and result.plan.ok
    assert len(result.plan.skipped) == 3 and all(skip.reason for skip in result.plan.skipped)
    assert {c.how for c in result.contacts.contacts} == {"tap", "follow"}
    assert result.plan.scene_digest == result.nominal.digest() != result.fit.scene.digest()
    assert result.fitted is result.fit.scene
    assert result.fit.model is not None and result.fit.parts is not None
    assert list(result.fit.planes) == list(fixture.SURFACES) == list(result.fit.verdicts)
    assert result.fit.status == "yellow" and result.fit.verdict["surface"] == "table:p0:-x"
    assert result.robot.urdf == fixture.UR5E_URDF and result.robot.joint_names == result.contacts.joint_names
    assert result.truth is not None and result.name == "synthetic"


def test_the_fixtures_contacts_rest_on_the_fitted_faces_and_not_on_the_nominal_ones(result):
    """Every contact is a ball resting on a face of the FITTED scene (to the made-up scatter), millimetres off the
    nominal one: a viewer has a real before and after to show."""
    for contact in result.contacts.contacts:
        after = box_face(result.fit.scene, contact.element, contact.face).height(contact.center_xyz_m) - 0.010
        before = box_face(result.nominal, contact.element, contact.face).height(contact.center_xyz_m) - 0.010
        assert abs(after) < 0.05 * MM, contact.name
        assert result.fit.after_m[contact.name] == pytest.approx(after, abs=1e-12)
        assert result.fit.before_m[contact.name] == pytest.approx(before, abs=1e-12)
    for surface, (before_rms, after_rms) in result.surface_rms_m().items():
        assert before_rms > 1.0 * MM > 0.05 * MM > after_rms, surface
    assert list(result.surface_rms_m()) == list(fixture.SURFACES)


def test_the_fixtures_joints_put_the_tool_on_every_contact_and_tap(result):
    """The joint angles on each contact and each tap are a UR5e's for that point: its forward kinematics lands
    within a micrometre (so a viewer posing the URDF at them shows the tool on the point)."""
    assert result.contacts.joint_names == fixture.JOINT_NAMES == result.plan.joint_names
    for contact in result.contacts.contacts:
        assert contact.joints is not None and len(contact.joints) == 6
        assert np.linalg.norm(fixture.ur5e_tool0(contact.joints) - np.asarray(contact.center_xyz_m)) < 1e-6
        assert all(abs(angle) < 2 * math.pi for angle in contact.joints)
    for tap in result.plan.taps:
        assert np.linalg.norm(fixture.ur5e_tool0(tap.joints) - np.asarray(tap.start_xyz_m)) < 1e-6


def test_the_fixture_is_the_same_every_time(result):
    """Building it twice gives equal results: nothing in it is random."""
    assert fixture.synthetic_result().to_dict() == result.to_dict()


# ── ProbeSurfacesResult ────────────────────────────────────────────────────────────────────────────────────────────


def test_a_result_round_trips_through_json(result):
    """to_dict is plain JSON (no NaN) under schema bam-probe-surfaces/1, and from_dict gives the same result back."""
    data = result.to_dict()
    assert data["schema"] == result_module.SCHEMA == "bam-probe-surfaces/1"
    again = ProbeSurfacesResult.from_dict(json.loads(json.dumps(data, allow_nan=False)))
    assert again.to_dict() == data
    assert again.plan == result.plan and again.contacts == result.contacts and again.robot == result.robot
    assert again.nominal.digest() == result.nominal.digest() and again.truth.digest() == result.truth.digest()
    with pytest.raises(ValueError):
        ProbeSurfacesResult.from_dict({**data, "schema": "bam-touch-scene/1"})
    bare = replace(result, robot=None, truth=None)
    assert ProbeSurfacesResult.from_dict(json.loads(json.dumps(bare.to_dict()))).to_dict() == bare.to_dict()


def test_save_writes_result_json_in_the_folder_and_load_reads_the_folder_or_the_file(result, tmp_path):
    """save(folder) writes folder/result.json and returns it; load takes the folder or the file; saving again
    replaces the file whole and leaves nothing else behind."""
    folder = tmp_path / "runs" / "synthetic"
    path = result.save(folder)
    assert path == folder / "result.json" and path.is_file()
    assert json.loads(path.read_text())["schema"] == "bam-probe-surfaces/1"
    assert ProbeSurfacesResult.load(folder).to_dict() == result.to_dict()
    assert ProbeSurfacesResult.load(path).to_dict() == result.to_dict()
    assert ProbeSurfacesResult.load(str(folder)).to_dict() == result.to_dict()
    renamed = replace(result, name="second")
    assert renamed.save(folder) == path and ProbeSurfacesResult.load(folder).name == "second"
    assert [item.name for item in folder.iterdir()] == ["result.json"]
    with pytest.raises(FileNotFoundError):
        ProbeSurfacesResult.load(tmp_path / "nowhere")


def test_the_summary_is_one_line_with_the_counts_the_worst_surface_and_the_verdict(result):
    """summary() says, in one line: how many surfaces and contacts, the worst surface before -> after in mm, and
    the verdict with its gate."""
    line = result.summary()
    assert "\n" not in line and line.startswith("synthetic: ")
    assert "3 surfaces, 16 contacts" in line
    rms = result.surface_rms_m()
    worst = max(rms, key=lambda surface: rms[surface][1])
    assert f"worst surface {worst} {rms[worst][0] * 1e3:.3f} mm -> {rms[worst][1] * 1e3:.3f} mm" in line
    assert line.endswith("verdict yellow (unobserved)")
    assert "PASS" not in line and "FAIL" not in line


def test_truth_errors_are_the_fitted_pose_minus_the_true_pose(result):
    """In a simulation the result scores itself against the hidden scene: per element, metres and degrees, fitted
    minus true; without a truth it refuses."""
    errors = result.truth_errors()
    assert set(errors) == {"table", "post", "floor"} and tuple(errors["table"]) == ("x", "y", "z", "roll", "pitch", "yaw")
    assert errors["table"]["x"] == pytest.approx(0.05 * MM, abs=1e-9)          # the fixture's truth: 0.05 mm away
    assert errors["post"]["y"] == pytest.approx(-0.03 * MM, abs=1e-9)
    for element, name in (("table", "y"), ("table", "z"), ("post", "x"), ("post", "z"), ("floor", "x")):
        assert errors[element][name] == pytest.approx(0.0, abs=1e-9)
    for element in errors:
        assert all(abs(errors[element][name]) < 1e-5 for name in ("roll", "pitch", "yaw"))
    # a truth that is TURNED from the fit: the error is minus that turn, as a rotation vector in degrees
    table = result.fit.scene.element("table")
    turn_deg = np.array([0.10, -0.20, 0.30])
    turned = table.moved(rigidly_moved(table.pose, (0.0, 0.0, 0.0), np.radians(turn_deg), table.pose.to_matrix()[:3, 3]))
    scored = replace(result, truth=result.fit.scene.with_elements([turned])).truth_errors()["table"]
    assert [scored[name] for name in ("roll", "pitch", "yaw")] == pytest.approx(list(-turn_deg), abs=1e-5)
    assert [scored[name] for name in ("x", "y", "z")] == pytest.approx([0.0, 0.0, 0.0], abs=1e-9)
    with pytest.raises(ValueError):
        replace(result, truth=None).truth_errors()


# ── RobotView ──────────────────────────────────────────────────────────────────────────────────────────────────────


def test_robot_view_round_trips_and_refuses_nonsense():
    """A RobotView is data: it survives JSON with its base pose and probe offset, and cannot be built without a
    URDF, without joints, with a joint named twice, or with a probe of no size."""
    view = RobotView(urdf=fixture.UR5E_URDF, joint_names=fixture.JOINT_NAMES,
                     base_pose=Pose.from_xyz_rpy(0.1, -0.2, 0.3, 0.0, 0.0, 0.5), tool_link="tool0",
                     probe_offset_xyz_m=[0.0, 0.0, 0.12], probe_radius_m=0.008)
    again = RobotView.from_dict(json.loads(json.dumps(view.to_dict(), allow_nan=False)))
    assert again == view and again.probe_offset_xyz_m == (0.0, 0.0, 0.12) and again.joint_names == fixture.JOINT_NAMES
    default = RobotView(urdf="arm.urdf", joint_names=("a", "b"))
    assert (default.tool_link, default.probe_offset_xyz_m, default.probe_radius_m) == ("tool0", (0.0, 0.0, 0.0), 0.010)
    assert default.base_pose == Pose()
    for bad in (dict(urdf=""), dict(joint_names=()), dict(joint_names=("a", "a")), dict(probe_radius_m=0.0),
                dict(probe_offset_xyz_m=(0.0, 0.0))):
        with pytest.raises(ValueError):
            RobotView(**{"urdf": "arm.urdf", "joint_names": ("a", "b"), **bad})


# ── the one call and the command line, as shapes ───────────────────────────────────────────────────────────────────


def test_probe_surfaces_is_the_packages_front_door():
    """`from sim2real.probe import probe_surfaces, ProbeSurfacesResult, RobotView` is the one import a caller needs."""
    import sim2real.probe.run

    assert probe_surfaces is sim2real.probe.run.probe_surfaces


def test_the_command_line_has_a_demo_and_a_view():
    """`python -m sim2real.probe demo --out <folder> [--taps N] [--noise-mm X] [--seed S]` and
    `… view <folder> [--port 0] [--host 127.0.0.1]`, with those defaults."""
    demo = parser().parse_args(["demo", "--out", "runs/cell"])
    assert (demo.command, str(demo.out), demo.taps, demo.noise_mm, demo.seed) == ("demo", "runs/cell", 9, 0.05, 0)
    tuned = parser().parse_args(["demo", "--out", "x", "--taps", "32", "--noise-mm", "0.1", "--seed", "7"])
    assert (tuned.taps, tuned.noise_mm, tuned.seed) == (32, 0.1, 7)
    look = parser().parse_args(["view", "runs/cell"])
    assert (look.command, str(look.folder), look.port, look.host) == ("view", "runs/cell", 0, "127.0.0.1")
    assert parser().parse_args(["view", "runs/cell", "--port", "8123", "--host", "0.0.0.0"]).port == 8123
    for bad in (["demo"], ["view"], [], ["probe"]):
        with pytest.raises(SystemExit):
            parser().parse_args(bad)
