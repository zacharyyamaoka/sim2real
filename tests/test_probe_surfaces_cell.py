"""The conveyor cell, end to end in the kinematic sim: plan -> touch a HIDDEN truth -> fit, with a UR5e.

ACCEPTANCE (frozen 2026-12-02 before the code; implementers never edit this file). Zach's concrete application: "a UR
arm above a conveyor belt with posts, and a wall closing off 1 side. Touch the conveyor surface, the inside railing
surface, the top railing surface, the walls and the posts."

Written against the seams, not the numbers: sim2real.probe.cell (the nominal cell, its hidden truth, what to probe),
sim2real.probe.arm (the UR5e copy), sim2real.probe.run (the one call) and sim2real.sim.probe_world (the executor).
The oracle is tests/probe_oracle.py: a face's centre and normal from an element's pose and box size, in ANY scene. It
finds each kind of surface by geometry (the belt's top is the belt's most upward face; a rail's inside face is the
one that looks at the belt), so no face name here comes from the code under test.

Gates, set a priori (the contract's table), at 0.05 mm of contact noise and a fixed seed:
  (a) contacts on the belt's top, each rail's inside face and top, the wall face that looks at the belt, and at least
      one face of at least two posts
  (b) at every planned tap's seed point (and each end of every swipe) the FITTED scene's face is within 0.3 mm of the
      TRUE face, along the true normal
  (c) every surface with 3 or more contacts that are not in one line: the fitted scene's face normal within 0.1 deg
      of the true normal, and its own plane fit within 0.2 mm / 0.1 deg of the true face
  (d) the NOMINAL scene fails gate (b) on every probed element (the truth really is hidden and different)
  (e) the plan is ok and says what it skipped: every face asked for is planned or named in `skipped` with a reason
  (f) on the belt's top, 32 taps are no worse than 3 (the error averaged over 20 noise seeds)
  (g) the result saves and loads to an equal result
  (h) every contact carries joints, and those joints put the probe on the contact (by the arm's own tool_position,
      and by the UR5e's published DH parameters through the result's RobotView)

    env -u VIRTUAL_ENV PYTHONPATH=<worktrees>/src:... sim2real/.venv/bin/python -m pytest -q tests/test_probe_surfaces_cell.py
"""

from __future__ import annotations

import math
from dataclasses import replace
from importlib.util import find_spec

import numpy as np
import pytest

from probe_fixture import ur5e_tool0_frame
from probe_oracle import BOX_FACES, Face, angle_deg, box_face, grid
from robot_msgs.shape import Plane, SolidPrimitive
from robot_skills.skills.calibrate.probe_surfaces import Surface, Taps
from sim2real.probe import cell
from sim2real.probe.arm import UR5E_JOINT_NAMES, UR5E_URDF, Ur5eProbeArm
from sim2real.probe.result import ProbeSurfacesResult
from sim2real.probe.run import probe_surfaces
from sim2real.sim.probe_world import geometric_executor

MM = 1e-3
NOISE_M, SEED = 0.05 * MM, 1
FACE_GATE_M = 0.3 * MM                     # (b)
NORMAL_GATE_DEG = 0.1                      # (c) the fitted scene's face
PLANE_GATE_M, PLANE_GATE_DEG = 0.2 * MM, 0.1      # (c) the surface's own plane fit
HIDDEN_AT_LEAST_M = 1.0 * MM               # (d) "each off by mm"
IN_ONE_LINE_M = 1.0 * MM                   # contacts whose spread across their best line is under this are a line
SOLIDS = ("belt", "rail_near", "rail_far", "wall", "post_a", "post_b", "post_c", "post_d")
POSTS = ("post_a", "post_b", "post_c", "post_d")
SKIP_REASONS = ("unreachable", "occluded", "in_collision", "outside_band")


# ── the oracle's reading of the cell ───────────────────────────────────────────────────────────────────────────────


def _face_looking(scene, element: str, direction) -> str:
    """The name of the element's box face whose outward normal points most along `direction`."""
    direction = np.asarray(direction, float)
    return max((f"p0:{name}" for name in BOX_FACES), key=lambda face: float(box_face(scene, element, face).normal @ direction))


def _centre(scene, element: str) -> np.ndarray:
    return scene.element(element).pose.to_matrix()[:3, 3]


def _kinds(scene) -> dict[str, str]:
    """The five kinds of surface Zach named, as resolved surface keys, found by geometry in `scene`."""
    kinds = {"the belt's top": f"belt:{_face_looking(scene, 'belt', (0, 0, 1))}"}
    for rail in ("rail_near", "rail_far"):
        to_belt = _centre(scene, "belt") - _centre(scene, rail)
        to_belt[2] = 0.0
        kinds[f"{rail}'s inside face"] = f"{rail}:{_face_looking(scene, rail, to_belt)}"
        kinds[f"{rail}'s top"] = f"{rail}:{_face_looking(scene, rail, (0, 0, 1))}"
    to_belt = _centre(scene, "belt") - _centre(scene, "wall")
    to_belt[2] = 0.0
    kinds["the wall face that looks at the belt"] = f"wall:{_face_looking(scene, 'wall', to_belt)}"
    return kinds


def _error_along_true_normal(scene, truth, element: str, face: str, point) -> float:
    """From `point` put on the TRUE face: how far along the true normal `scene`'s same face is (signed, metres)."""
    return box_face(truth, element, face).along_normal_to(box_face(scene, element, face), point)


def _probe_points(plan) -> list[tuple[str, str, str, np.ndarray]]:
    """(name, element, face, nominal surface point) for every planned tap and both ends of every swipe."""
    points = [(tap.name, tap.element, tap.face, np.asarray(tap.seed_point_xyz_m)) for tap in plan.taps]
    for swipe in plan.swipes:
        points.append((f"{swipe.name} start", swipe.element, swipe.face, np.asarray(swipe.start_xyz_m)))
        points.append((f"{swipe.name} end", swipe.element, swipe.face, np.asarray(swipe.end_xyz_m)))
    return points


def _spread_across_best_line(points) -> float:
    """rms distance of points from the best line through them (0 for one or two points)."""
    points = np.asarray(points, float)
    if len(points) < 3:
        return 0.0
    singular = np.linalg.svd(points - points.mean(axis=0), compute_uv=False)
    return float(math.sqrt((singular[1] ** 2 + singular[2] ** 2) / len(points)))


def _plane_as_face(plane: Plane, like: Face) -> Face:
    """A fitted Plane as an (unbounded) oracle Face, so the same along-the-normal measure applies to it."""
    normal = plane.normal.as_array()
    on_plane = like.centre - plane.distance(like.centre) * normal
    return Face(like.element, like.face, on_plane, normal, like.u, like.v, like.half_u, like.half_v)


# ── the run ────────────────────────────────────────────────────────────────────────────────────────────────────────


@pytest.fixture(scope="module")
def nominal():
    return cell.conveyor_cell()


@pytest.fixture(scope="module")
def truth():
    return cell.conveyor_cell_truth()


@pytest.fixture(scope="module")
def arm(nominal):
    if find_spec("robot_reach") is None or not UR5E_URDF.exists():
        pytest.skip(f"the UR5e copy needs robot_reach and the gallery URDF ({UR5E_URDF})")
    return Ur5eProbeArm(nominal)


@pytest.fixture(scope="module")
def run(nominal, truth, arm) -> ProbeSurfacesResult:
    """THE demo: the cell's surfaces, planned with the UR5e on the nominal scene, touched on the hidden truth with
    0.05 mm of noise, the conveyor fitted as one model and then part by part."""
    return probe_surfaces(nominal, cell.CELL_SURFACES,
                          execute=geometric_executor(truth, robot=arm, noise_m=NOISE_M, seed=SEED), robot=arm,
                          model=cell.CELL_MODEL, robot_view=arm.view(), truth=truth, name="conveyor-cell")


# ── the cell itself ────────────────────────────────────────────────────────────────────────────────────────────────


def test_nothing_asked_is_never_green(nominal, truth):
    """With every input missing the gate cannot pass: no surfaces means nothing planned, no contacts, a red verdict
    (or a refusal to run at all)."""
    try:
        result = probe_surfaces(nominal, (), execute=geometric_executor(truth, noise_m=NOISE_M, seed=SEED))
    except ValueError:
        return                                        # refusing to probe nothing is failing closed too
    assert not result.plan.ok and result.contacts.contacts == ()
    assert result.fit.verdict["status"] == "red" and not any(v["status"] == "green" for v in result.fit.verdicts.values())


def test_the_cell_is_the_contracts_layout(nominal, truth):
    """The nominal cell has the fixed element ids, one box each plus the floor plane, laid out as the contract says:
    the belt's top 0.10 m below the arm's base, 0.40 m wide, centred 0.55 m in front, running along y; a rail each
    side, the wall beyond the far rail. The truth has the same parts in other places."""
    assert cell.CELL_ELEMENTS == (*SOLIDS, "floor")
    assert set(nominal.ids) == set(cell.CELL_ELEMENTS) == set(truth.ids)
    assert cell.conveyor_cell().digest() == nominal.digest() != truth.digest()
    for element in SOLIDS:
        for scene in (nominal, truth):
            (shape,) = scene.element(element).primitives
            assert shape.type == SolidPrimitive.BOX and scene.element(element).shape_count == 1, element
        assert np.allclose(nominal.element(element).primitives[0].dimensions,
                           truth.element(element).primitives[0].dimensions), element
    assert len(nominal.element("floor").planes) == 1 and nominal.element("floor").shape_count == 1
    top = box_face(nominal, "belt", _face_looking(nominal, "belt", (0, 0, 1)))
    assert top.centre[0] == pytest.approx(0.55, abs=1e-9) and top.centre[2] == pytest.approx(-0.10, abs=1e-9)
    assert angle_deg(top.normal, (0, 0, 1)) < 1e-6
    width_x = 2 * (abs(top.u[0]) * top.half_u + abs(top.v[0]) * top.half_v)
    length_y = 2 * (abs(top.u[1]) * top.half_u + abs(top.v[1]) * top.half_v)
    assert width_x == pytest.approx(0.40, abs=1e-9) and length_y > width_x
    xs = {element: float(_centre(nominal, element)[0]) for element in ("rail_near", "belt", "rail_far", "wall")}
    assert xs["rail_near"] < xs["belt"] < xs["rail_far"] < xs["wall"]
    assert set(cell.CELL_MODEL) == {"belt", "rail_near", "rail_far", *POSTS}
    assert cell.CELL_SURFACES and all(isinstance(surface, Surface) and surface.element in SOLIDS
                                      for surface in cell.CELL_SURFACES)


# ── the gates ──────────────────────────────────────────────────────────────────────────────────────────────────────


def test_a_every_kind_of_surface_was_touched(run, nominal):
    """(a) Contacts exist on the belt's top, each rail's inside face and top, the wall face that looks at the belt,
    and at least one face of at least two posts."""
    for kind, surface in _kinds(nominal).items():
        assert len(run.contacts.for_surface(surface)) >= 1, f"no contact on {kind} ({surface})"
    touched_posts = {contact.element for contact in run.contacts.contacts if contact.element in POSTS}
    assert len(touched_posts) >= 2, touched_posts
    assert run.contacts.executor == "geometric" and not run.contacts.aborted
    assert run.nominal.digest() == nominal.digest() == run.plan.scene_digest
    assert run.fit.verdict["status"] in ("green", "yellow"), run.fit.verdict


def test_b_the_fitted_faces_are_where_the_true_faces_are(run, truth):
    """(b) At every planned tap's seed point, and each end of every swipe, the fitted scene's face is within 0.3 mm
    of the true face along the true normal."""
    points = _probe_points(run.plan)
    assert points
    errors = {name: abs(_error_along_true_normal(run.fit.scene, truth, element, face, point))
              for name, element, face, point in points}
    worst = max(errors, key=errors.get)
    assert errors[worst] < FACE_GATE_M, f"{worst}: {errors[worst] * 1e3:.3f} mm"


def test_c_every_fully_probed_plane_is_right_to_a_tenth_of_a_degree(run, truth, nominal):
    """(c) Every surface with 3 or more contacts not in one line: the fitted scene's face normal is within 0.1 deg of
    the true normal, and the surface's own plane fit is within 0.2 mm / 0.1 deg of the true face (and says it saw the
    whole plane). The belt's top and the wall's face are two of them."""
    judged = []
    for surface in run.contacts.surfaces:
        contacts = run.contacts.for_surface(surface)
        if len(contacts) < 3 or _spread_across_best_line([c.center_xyz_m for c in contacts]) < IN_ONE_LINE_M:
            continue
        judged.append(surface)
        element, face = contacts[0].element, contacts[0].face
        true_face = box_face(truth, element, face)
        assert angle_deg(box_face(run.fit.scene, element, face).normal, true_face.normal) < NORMAL_GATE_DEG, surface
        plane = run.fit.planes[surface]
        assert plane.ok and plane.fully_observed, (surface, plane.why, plane.unobserved)
        assert angle_deg(plane.plane.normal.as_array(), true_face.normal) < PLANE_GATE_DEG, surface
        fitted_plane = _plane_as_face(plane.plane, true_face)
        for contact in contacts:
            on_true_face = np.asarray(contact.center_xyz_m) - contact.probe_radius_m * true_face.normal
            assert abs(true_face.along_normal_to(fitted_plane, on_true_face)) < PLANE_GATE_M, contact.name
    # the two big flat surfaces must be among them: a belt or a wall touched along one line is not a plane measured
    assert _kinds(nominal)["the belt's top"] in judged, judged
    assert _kinds(nominal)["the wall face that looks at the belt"] in judged, judged


def test_d_the_nominal_scene_fails_the_same_gate_on_every_probed_element(run, truth, nominal):
    """(d) The mutation that must not pass: scored exactly as (b), the NOMINAL scene is more than a millimetre off
    on every probed element. The truth is hidden and different, so (b) is a recovery, not a free pass."""
    worst: dict[str, float] = {}
    for _, element, face, point in _probe_points(run.plan):
        error = abs(_error_along_true_normal(nominal, truth, element, face, point))
        worst[element] = max(worst.get(element, 0.0), error)
    assert worst
    for element, error in worst.items():
        assert error > HIDDEN_AT_LEAST_M, f"{element} is only {error * 1e3:.3f} mm from its nominal face"
    assert max(worst.values()) > 10 * FACE_GATE_M


def test_e_the_plan_is_ok_and_says_what_it_skipped(run):
    """(e) The plan is ok (something planned, every leg clear) and nothing asked for vanished: every face of every
    surface in CELL_SURFACES is either planned or named in `skipped` with one of the planner's reasons."""
    plan = run.plan
    assert plan.ok is True
    assert isinstance(plan.skipped, tuple)
    for skip in plan.skipped:
        assert skip.element in SOLIDS and skip.face.startswith("p0:") and skip.reason
        assert any(reason in skip.reason for reason in SKIP_REASONS), skip
    planned = {item.surface for item in (*plan.taps, *plan.swipes)}
    skipped = {f"{skip.element}:{skip.face}" for skip in plan.skipped}
    for surface in cell.CELL_SURFACES:
        if surface.face == "*":
            faces = [f"p0:{name}" for name in BOX_FACES]
        else:
            faces = [surface.face if surface.face.startswith("p") and ":" in surface.face else f"p0:{surface.face}"]
        for face in faces:
            key = f"{surface.element}:{face}"
            assert key in planned or key in skipped, f"{key} was asked for and is neither planned nor skipped"
    assert set(plan.order) == {item.name for item in (*plan.taps, *plan.swipes)}
    assert run.contacts.missed == () and dict(run.contacts.failed) == {}, (run.contacts.missed, run.contacts.failed)


def test_f_thirty_two_taps_are_no_worse_than_three(nominal, truth):
    """(f) More touches help: over 20 noise seeds the belt top's error (rms over a fixed grid of the true face) with
    Taps(32) is no larger than with Taps(3). The belt's own entry in CELL_SURFACES is used (its inset), with only the
    number of taps changed; no robot, so this is the plan, the geometry and the fit alone."""
    face_name = _face_looking(nominal, "belt", (0, 0, 1))
    asked = [surface for surface in cell.CELL_SURFACES if surface.element == "belt"]
    assert asked, "CELL_SURFACES has no entry for the belt"
    belt_top = replace(asked[0], face=face_name.removeprefix("p0:"))
    true_top = box_face(truth, "belt", face_name)
    checks = [true_top.point(a, b) for a, b in grid(0.8 * true_top.half_u, 0.8 * true_top.half_v, 5, 5)]

    def error(count: int, seed: int) -> float:
        result = probe_surfaces(nominal, (replace(belt_top, probe=Taps(count)),),
                                execute=geometric_executor(truth, noise_m=NOISE_M, seed=seed))
        landed = len(result.contacts.contacts)
        assert landed == 3 if count == 3 else landed >= 24, f"Taps({count}) on the belt's top gave {landed} contacts"
        fitted_top = box_face(result.fit.scene, "belt", face_name)
        return math.sqrt(sum(true_top.along_normal_to(fitted_top, point) ** 2 for point in checks) / len(checks))

    three = float(np.mean([error(3, seed) for seed in range(20)]))
    thirty_two = float(np.mean([error(32, seed) for seed in range(20)]))
    assert thirty_two <= three, f"32 taps {thirty_two * 1e3:.4f} mm vs 3 taps {three * 1e3:.4f} mm"
    assert three < 20 * NOISE_M              # and three touches already find the plane


def test_g_the_result_saves_and_loads_equal(run, tmp_path):
    """(g) save / load of the real result gives an equal to_dict(), from the folder and from the file."""
    path = run.save(tmp_path / "cell")
    assert path == tmp_path / "cell" / "result.json"
    assert ProbeSurfacesResult.load(tmp_path / "cell").to_dict() == run.to_dict()
    assert ProbeSurfacesResult.load(path).truth.digest() == run.truth.digest()
    line = run.summary()
    assert "\n" not in line and f"{len(run.contacts.contacts)} contacts" in line


def test_h_every_contact_carries_joints_that_put_the_probe_on_it(run, arm):
    """(h) Joint angles are the record: every contact has them, the arm's own tool_position gives its centre back
    within 1e-6 m, and so do the UR5e's published DH parameters through the result's RobotView (an oracle that is
    not the arm's code)."""
    view = run.robot
    assert view == arm.view() and view.joint_names == UR5E_JOINT_NAMES == run.contacts.joint_names == arm.joint_names
    assert view.urdf == str(UR5E_URDF) and view.tool_link == "tool0"
    base = view.base_pose.to_matrix()
    offset = np.array([*view.probe_offset_xyz_m, 1.0])
    assert run.contacts.contacts
    for contact in run.contacts.contacts:
        assert contact.joints is not None and len(contact.joints) == 6, contact.name
        centre = np.asarray(contact.center_xyz_m)
        assert np.linalg.norm(np.asarray(arm.tool_position(contact.joints)) - centre) < 1e-6, contact.name
        by_dh = (base @ ur5e_tool0_frame(contact.joints) @ offset)[:3]
        assert np.linalg.norm(by_dh - centre) < 1e-5, contact.name
    assert all(tap.joints is not None and len(tap.joints) == 6 for tap in run.plan.taps)
