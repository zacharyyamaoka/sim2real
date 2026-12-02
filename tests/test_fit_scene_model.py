"""fit/scene_model and fit/probed_surfaces: a CAD model fitted as one body, then each part, against a HIDDEN truth.

ACCEPTANCE (frozen 2026-12-02 before the code; implementers never edit this file). A small conveyor (belt, two rails,
a post) is moved rigidly by a hidden shift and turn about a stated origin; the contacts are analytic balls resting on
the TRUE faces (tests/probe_oracle.py), and every expected number is that oracle's own geometry. Gates, set a priori:
the group's motion recovered within 0.1 mm / 0.02 deg; a part's own offset on top of it recovered within the same.

    env -u VIRTUAL_ENV PYTHONPATH=<worktrees>/src:... sim2real/.venv/bin/python -m pytest -q tests/test_fit_scene_model.py
"""

from __future__ import annotations

import json
import math

import numpy as np
import pytest

from probe_oracle import (angle_deg, box_element, box_face, contacts_on, grid, moved_scene, pose_error,
                          rigidly_moved)
from robot_msgs.geometry import Pose
from robot_msgs.manipulation.collision_scene import CollisionScene
from robot_msgs.shape import Plane
from sim2real.fit.probed_surfaces import (GATE_STATUS, GATES, SCHEMA, STATUSES, ProbedSurfacesFit,
                                          fit_probed_surfaces, worst_verdict)
from sim2real.fit.scene_model import MODEL_DOF, ModelFit, fit_scene_model
from sim2real.fit.scene_objects import ObjectFit, SceneObjectFit, fit_scene_objects
from sim2real.fit.surface_planes import SurfacePlaneFit

R = 0.010
MM, DEG = 1e-3, math.pi / 180.0
SHIFT_GATE_M, TURN_GATE_DEG = 0.1 * MM, 0.02
NOISE_M = 0.05 * MM

# the nominal mini conveyor: every box square to the scene, the belt running along y
NOMINAL = CollisionScene(name="mini-conveyor", elements=(
    box_element("belt", (0.40, 1.20, 0.05), Pose.from_xyz_rpy(0.55, 0.0, -0.125, 0.0, 0.0, 0.0)),
    box_element("rail_near", (0.03, 1.20, 0.08), Pose.from_xyz_rpy(0.335, 0.0, -0.085, 0.0, 0.0, 0.0)),
    box_element("rail_far", (0.03, 1.20, 0.08), Pose.from_xyz_rpy(0.765, 0.0, -0.085, 0.0, 0.0, 0.0)),
    box_element("post_a", (0.08, 0.08, 0.50), Pose.from_xyz_rpy(0.25, 0.45, 0.0, 0.0, 0.0, 0.0)),
    box_element("wall", (0.05, 1.20, 0.60), Pose.from_xyz_rpy(0.90, 0.0, 0.10, 0.0, 0.0, 0.0)),      # not in the model
))
GROUP = ("belt", "rail_near", "rail_far", "post_a")
ORIGIN = (0.55, 0.0, -0.10)
# the HIDDEN motion of the whole group: millimetres, and a rotation vector in degrees about the scene's x, y, z
HIDDEN_SHIFT_M = (3.0 * MM, -2.0 * MM, 4.0 * MM)
HIDDEN_TURN_DEG = (0.20, -0.15, 0.40)
HIDDEN = dict(zip(MODEL_DOF, (*HIDDEN_SHIFT_M, *HIDDEN_TURN_DEG), strict=True))
TRUTH = moved_scene(NOMINAL, GROUP, HIDDEN_SHIFT_M, np.array(HIDDEN_TURN_DEG) * DEG, ORIGIN)

# what is probed: (element, face, rows along v, cols along u, fraction of the half extents the spots reach)
SIDES_AND_TOPS = (("belt", "p0:+z", 3, 3, 0.75), ("rail_near", "p0:+x", 2, 5, 0.75), ("rail_near", "p0:+z", 5, 1, 0.75),
                  ("rail_far", "p0:-x", 2, 5, 0.75), ("rail_far", "p0:+z", 5, 1, 0.75),
                  ("post_a", "p0:-x", 2, 2, 0.6), ("post_a", "p0:-y", 2, 2, 0.6))
TOPS_ONLY = (("belt", "p0:+z", 3, 3, 0.75), ("rail_near", "p0:+z", 5, 1, 0.75), ("rail_far", "p0:+z", 5, 1, 0.75),
             ("post_a", "p0:+z", 2, 2, 0.5))
WALL_FACE = (("wall", "p0:-x", 2, 2, 0.6),)


def _contacts(truth: CollisionScene, layout, *, noise_m: float = 0.0, seed: int = 0) -> list[dict]:
    """A ball of radius R resting on each probed face of the TRUE scene, at a grid of spots on that face."""
    rng = np.random.default_rng(seed)
    records: list[dict] = []
    for element, face_name, rows, cols, reach in layout:
        face = box_face(truth, element, face_name)
        records += contacts_on(face, grid(reach * face.half_u, reach * face.half_v, rows, cols), radius_m=R, rng=rng,
                               noise_m=noise_m)
    return records


def _unmoved(scene: CollisionScene, element: str) -> bool:
    """Is this element's pose in `scene` exactly its nominal pose (not merely close)?"""
    return bool(np.array_equal(scene.element(element).pose.as_array(), NOMINAL.element(element).pose.as_array()))


def _worst_face_error(fitted: CollisionScene, truth: CollisionScene, records) -> float:
    """At every contact's true surface point: how far the fitted scene's face is from the true face along the true
    normal (the oracle's own arithmetic on the two scenes); the largest, in metres."""
    worst = 0.0
    for record in records:
        true_face = box_face(truth, record["element"], record["face"])
        fitted_face = box_face(fitted, record["element"], record["face"])
        surface_point = np.asarray(record["center_xyz_m"]) - R * true_face.normal
        worst = max(worst, abs(true_face.along_normal_to(fitted_face, surface_point)))
    return worst


# ── the types (these pass before any fit exists) ───────────────────────────────────────────────────────────────────


def _model_fit(**changes) -> ModelFit:
    fields = dict(elements=GROUP, origin_xyz_m=ORIGIN, delta={**HIDDEN, "yaw": 0.0},
                  interval={**dict.fromkeys(MODEL_DOF, 1e-5), "yaw": None}, observed=MODEL_DOF[:5], unobserved=("yaw",),
                  points=40, dropped={"rail_far/p0:+z/4": "past the face's edge by 1.40 mm"},
                  residuals_m={"belt/p0:+z/0": 2e-5, "belt/p0:+z/1": -3e-5}, before_rms_m=0.0042, rms_m=3e-5,
                  converged=True, ok=True, why="", scene=TRUTH)
    fields.update(changes)
    return ModelFit(**fields)


def _object_fit(element: str, rms_m: float = 2e-5, ok: bool = True) -> ObjectFit:
    pose = NOMINAL.element(element).pose
    return ObjectFit(element, pose, TRUTH.element(element).pose, dict(HIDDEN), {**dict.fromkeys(MODEL_DOF, 2e-5), "y": None},
                     ("x", "z", "roll", "pitch", "yaw"), ("y",), 4, {}, {f"{element}/p0:-x/0": 1e-5}, rms_m, True, ok,
                     "" if ok else "no DOF observed (no usable touches)")


def _plane(surface: str, unobserved=()) -> SurfacePlaneFit:
    element, _, face = surface.partition(":")
    nominal, true = box_face(NOMINAL, element, face), box_face(TRUTH, element, face)
    return SurfacePlaneFit(surface=surface, element=element, face=face, points=9,
                           nominal=Plane.from_point_normal(nominal.centre, nominal.normal),
                           plane=Plane.from_point_normal(true.centre, true.normal), offset_m=0.004, tilt_deg=0.25,
                           observed=tuple(d for d in ("offset", "tilt_u", "tilt_v") if d not in unobserved),
                           unobserved=tuple(unobserved), before_rms_m=0.004, rms_m=2e-5, residuals_m={"a": 1e-5},
                           leave_one_out_m={"a": 3e-5}, ok=True)


GREEN = {"status": "green", "gate": "fitted", "why": ""}
YELLOW = {"status": "yellow", "gate": "unobserved", "why": "unobserved: tilt_u"}
RED = {"status": "red", "gate": "rms", "why": "rms 2.100 mm after the fit"}


def _hand_built_fit(verdicts=None, verdict=None, **changes) -> ProbedSurfacesFit:
    verdicts = {"belt:p0:+z": GREEN, "rail_near:p0:+z": YELLOW} if verdicts is None else verdicts
    fields = dict(nominal=NOMINAL, planes={"belt:p0:+z": _plane("belt:p0:+z"),
                                           "rail_near:p0:+z": _plane("rail_near:p0:+z", ("tilt_u",))},
                  model=_model_fit(),
                  parts=SceneObjectFit(TRUTH, {"belt": _object_fit("belt"),
                                               "post_a": _object_fit("post_a", rms_m=math.nan, ok=False)}),
                  scene=TRUTH, before_m={"a": 0.004, "b": -0.003}, after_m={"a": 2e-5, "b": -1e-5},
                  verdicts=verdicts, verdict=worst_verdict(verdicts) if verdict is None else verdict)
    fields.update(changes)
    return ProbedSurfacesFit(**fields)


def test_model_fit_round_trips_through_json_and_refuses_an_impossible_value():
    """A model fit survives json.dumps / from_dict with its scene; it cannot claim ok with nothing observed, name a
    DOF it does not have, or name an element its scene lacks."""
    fit = _model_fit()
    again = ModelFit.from_dict(json.loads(json.dumps(fit.to_dict(), allow_nan=False)))
    assert again == fit and again.to_dict() == fit.to_dict()
    assert again.scene.digest() == TRUTH.digest()
    with pytest.raises(ValueError):
        _model_fit(observed=(), unobserved=MODEL_DOF, ok=True)
    with pytest.raises(ValueError):
        _model_fit(observed=MODEL_DOF[:5], unobserved=("spin",))
    with pytest.raises(ValueError):
        _model_fit(elements=(*GROUP, "ghost"))
    with pytest.raises(TypeError):
        ModelFit(GROUP, ORIGIN, dict(HIDDEN), dict.fromkeys(MODEL_DOF, 1e-5), MODEL_DOF, (), 40, {}, {}, 0.004, 3e-5,
                 True, True, "", TRUTH)                              # the scene is given by keyword


def test_the_verdict_words_are_fixed_and_the_worst_surface_decides():
    """green / yellow / red with a named gate: the overall verdict is the worst surface's, the first of equals."""
    assert STATUSES == ("green", "yellow", "red")
    assert set(GATE_STATUS.values()) == set(STATUSES) and GATES == tuple(GATE_STATUS)
    assert GATE_STATUS["fitted"] == "green" and GATE_STATUS["no_contacts"] == "red"
    assert worst_verdict({"a": GREEN, "b": YELLOW, "c": GREEN}) == {**YELLOW, "surface": "b"}
    assert worst_verdict({"a": YELLOW, "b": RED, "c": RED}) == {**RED, "surface": "b"}
    assert worst_verdict({"a": GREEN}) == {**GREEN, "surface": "a"}


def test_no_surfaces_is_red_and_a_fit_cannot_read_better_than_its_surfaces():
    """Fail closed, in the value itself: nothing measured is red / no_contacts, and a ProbedSurfacesFit that says
    green over a yellow or red surface, or over no contacts, cannot be built."""
    assert worst_verdict({}) == {"status": "red", "gate": "no_contacts", "why": "no contacts", "surface": ""}
    assert _hand_built_fit().status == "yellow"
    with pytest.raises(ValueError):
        _hand_built_fit(verdict={**GREEN, "surface": "belt:p0:+z"})                # green over a yellow surface
    with pytest.raises(ValueError):
        _hand_built_fit(verdicts={"belt:p0:+z": RED}, verdict={**YELLOW, "surface": "belt:p0:+z"})
    with pytest.raises(ValueError):
        _hand_built_fit(verdicts={}, verdict={**GREEN, "surface": ""}, before_m={}, after_m={}, planes={})
    with pytest.raises(ValueError):
        _hand_built_fit(verdicts={"belt:p0:+z": GREEN}, before_m={}, after_m={})   # a green surface with no contacts
    with pytest.raises(ValueError):
        _hand_built_fit(verdicts={"belt:p0:+z": {"status": "green", "gate": "rms", "why": ""}})    # rms is a red gate
    with pytest.raises(ValueError):
        _hand_built_fit(verdicts={"belt:p0:+z": {"status": "PASS", "gate": "fitted", "why": ""}})
    with pytest.raises(ValueError):
        _hand_built_fit(after_m={"a": 2e-5})                                        # b has a before and no after


def test_probed_surfaces_fit_round_trips_through_json():
    """The whole fit (planes, the model, the parts with an un-fitted one, the scenes, the verdicts) survives
    json.dumps / from_dict unchanged."""
    fit = _hand_built_fit()
    data = fit.to_dict()
    assert data["schema"] == SCHEMA == "bam-probed-surfaces-fit/1"
    again = ProbedSurfacesFit.from_dict(json.loads(json.dumps(data, allow_nan=False)))
    assert again.to_dict() == data
    assert again.scene.digest() == fit.scene.digest() and again.nominal.digest() == fit.nominal.digest()
    assert again.model == fit.model and again.planes == fit.planes
    assert math.isnan(again.parts.objects["post_a"].rms_m) and not again.parts.objects["post_a"].ok
    assert again.before_rms_m == pytest.approx(math.sqrt((0.004 ** 2 + 0.003 ** 2) / 2))
    assert again.after_rms_m < again.before_rms_m
    with pytest.raises(ValueError):
        ProbedSurfacesFit.from_dict({**data, "schema": "bam-something-else/1"})
    bare = _hand_built_fit(model=None, parts=None)
    assert ProbedSurfacesFit.from_dict(json.loads(json.dumps(bare.to_dict()))).to_dict() == bare.to_dict()


# ── fit_scene_model ────────────────────────────────────────────────────────────────────────────────────────────────


def test_no_contacts_on_the_group_moves_nothing_and_is_not_ok():
    """With nothing touched on the model nothing moves, every DOF is unobserved and the fit is not ok (contacts on
    an element outside the group do not count)."""
    for records in ([], _contacts(TRUTH, WALL_FACE)):
        fit = fit_scene_model(NOMINAL, records, element_ids=GROUP, origin_xyz_m=ORIGIN)
        assert not fit.ok and fit.why
        assert fit.unobserved == MODEL_DOF and fit.observed == () and fit.points == 0
        assert all(fit.delta[name] == 0.0 for name in MODEL_DOF)
        assert all(_unmoved(fit.scene, element) for element in NOMINAL.ids)


@pytest.mark.parametrize("noise_m", [0.0, NOISE_M])
def test_a_hidden_rigid_motion_of_the_group_is_recovered(noise_m):
    """Four boxes moved together by a hidden shift and turn about a stated origin: contacts on several faces of each
    give that motion back within 0.1 mm / 0.02 deg, as a NEW scene; the nominal scene and the wall are untouched."""
    records = _contacts(TRUTH, SIDES_AND_TOPS + WALL_FACE, noise_m=noise_m, seed=11)
    digest = NOMINAL.digest()
    fit = fit_scene_model(NOMINAL, records, element_ids=GROUP, origin_xyz_m=ORIGIN)
    assert fit.ok and fit.converged, fit.why
    assert fit.elements == GROUP and fit.origin_xyz_m == ORIGIN
    assert fit.unobserved == () and fit.observed == MODEL_DOF
    for name in ("x", "y", "z"):
        assert abs(fit.delta[name] - HIDDEN[name]) < SHIFT_GATE_M, (name, fit.delta)
        assert fit.interval[name] is not None and 0.0 < fit.interval[name] < 1.0 * MM
    for name in ("roll", "pitch", "yaw"):
        assert abs(fit.delta[name] - HIDDEN[name]) < TURN_GATE_DEG, (name, fit.delta)       # degrees
    for element in GROUP:
        shift, turn = pose_error(fit.scene.element(element).pose, TRUTH.element(element).pose)
        assert shift < SHIFT_GATE_M and turn < TURN_GATE_DEG, element
    assert _worst_face_error(fit.scene, TRUTH, [r for r in records if r["element"] in GROUP]) < SHIFT_GATE_M
    # a new scene; nothing given was changed; what is outside the group did not move
    assert NOMINAL.digest() == digest and fit.scene.digest() != digest
    assert _unmoved(fit.scene, "wall")
    assert fit.points == len([r for r in records if r["element"] in GROUP]) and dict(fit.dropped) == {}
    assert set(fit.residuals_m) == {r["touch"] for r in records if r["element"] in GROUP}
    assert fit.before_rms_m > 1.0 * MM and fit.rms_m < 2 * noise_m + 1e-6
    # the mutation that must not pass: the nominal scene is millimetres from this truth
    assert _worst_face_error(NOMINAL, TRUTH, [r for r in records if r["element"] in GROUP]) > 20 * SHIFT_GATE_M


def test_the_default_origin_is_the_mean_of_the_groups_origins_and_gives_the_same_scene():
    """Without a stated origin the turn is about the mean of the group's element origins; the fitted SCENE is the
    same whichever point the delta is written about."""
    records = _contacts(TRUTH, SIDES_AND_TOPS)
    fit = fit_scene_model(NOMINAL, records, element_ids=GROUP)
    mean = np.mean([NOMINAL.element(e).pose.to_matrix()[:3, 3] for e in GROUP], axis=0)
    assert np.allclose(fit.origin_xyz_m, mean, atol=1e-12)
    for element in GROUP:
        shift, turn = pose_error(fit.scene.element(element).pose, TRUTH.element(element).pose)
        assert shift < SHIFT_GATE_M and turn < TURN_GATE_DEG, element
    for name in ("roll", "pitch", "yaw"):
        assert abs(fit.delta[name] - HIDDEN[name]) < TURN_GATE_DEG


def test_only_top_faces_leave_x_y_and_yaw_unobserved_and_held():
    """Touching only tops cannot see the group slide or spin on the floor: x, y and yaw are named unobserved and
    stay 0, while the height and the two tilts are still recovered."""
    records = _contacts(TRUTH, TOPS_ONLY)
    fit = fit_scene_model(NOMINAL, records, element_ids=GROUP, origin_xyz_m=ORIGIN)
    assert set(fit.unobserved) == {"x", "y", "yaw"} and set(fit.observed) == {"z", "roll", "pitch"}
    for name in ("x", "y", "yaw"):
        assert abs(fit.delta[name]) < 1e-12 and fit.interval[name] is None        # held, as fit_scene_objects holds z
    assert abs(fit.delta["z"] - HIDDEN["z"]) < SHIFT_GATE_M
    assert abs(fit.delta["roll"] - HIDDEN["roll"]) < TURN_GATE_DEG
    assert abs(fit.delta["pitch"] - HIDDEN["pitch"]) < TURN_GATE_DEG
    assert fit.ok, fit.why
    assert _worst_face_error(fit.scene, TRUTH, records) < SHIFT_GATE_M        # the tops themselves are right
    # the mutation that must not pass: this truth DID slide and spin, by far more than the gate
    assert abs(HIDDEN["x"]) > 20 * SHIFT_GATE_M and abs(HIDDEN["yaw"]) > 10 * TURN_GATE_DEG


def test_contacts_labelled_with_the_wrong_rail_are_not_ok():
    """The two rails' contacts swapped (0.43 m apart) cannot be one rigid motion of the model: the fit refuses."""
    honest = _contacts(TRUTH, SIDES_AND_TOPS)
    assert fit_scene_model(NOMINAL, honest, element_ids=GROUP, origin_xyz_m=ORIGIN).ok          # the gate CAN pass
    other = {"rail_near": "rail_far", "rail_far": "rail_near"}
    swapped = [dict(r, element=other.get(r["element"], r["element"]),
                    surface=f"{other.get(r['element'], r['element'])}:{r['face']}") for r in honest]
    fit = fit_scene_model(NOMINAL, swapped, element_ids=GROUP, origin_xyz_m=ORIGIN)
    assert not fit.ok and fit.why


def test_the_group_must_exist():
    """An element the scene does not have is an error, and so is an empty group."""
    with pytest.raises(KeyError):
        fit_scene_model(NOMINAL, [], element_ids=("belt", "ghost"))
    with pytest.raises(ValueError):
        fit_scene_model(NOMINAL, [], element_ids=())


# ── fit_probed_surfaces ────────────────────────────────────────────────────────────────────────────────────────────


def test_with_no_contacts_the_verdict_is_red_and_no_surface_is_green():
    """Fail closed: nothing probed means nothing fitted, nothing moved, and a red verdict."""
    for model in (None, GROUP):
        fit = fit_probed_surfaces(NOMINAL, [], model=model)
        assert fit.verdict["status"] == "red" and fit.verdict["gate"] == "no_contacts"
        assert not any(v["status"] == "green" for v in fit.verdicts.values())
        assert dict(fit.planes) == {} and dict(fit.before_m) == {} and dict(fit.after_m) == {}
        assert all(_unmoved(fit.scene, element) for element in NOMINAL.ids)


def test_without_a_model_the_poses_are_fit_scene_objects_own():
    """model=None, parts=True is today's fit_scene_objects on the same records: the same elements, the same poses."""
    records = _contacts(TRUTH, SIDES_AND_TOPS + WALL_FACE, noise_m=NOISE_M, seed=3)
    alone = fit_scene_objects(NOMINAL, records)
    fit = fit_probed_surfaces(NOMINAL, records)
    assert fit.model is None and fit.parts is not None
    assert list(fit.parts.objects) == list(alone.objects)
    for element in NOMINAL.ids:
        assert np.allclose(fit.scene.element(element).pose.as_array(), alone.scene.element(element).pose.as_array(),
                           atol=1e-12), element
    assert fit.nominal.digest() == NOMINAL.digest()


def test_parts_after_the_model_recover_a_parts_own_offset():
    """The group is moved by the hidden motion and ONE rail has its own extra offset on top. Fitting the model and
    then each part puts every probed face within 0.1 mm of the truth, and the rail's correction relative to the
    assembly is its own offset; the model alone does not get that rail right."""
    own_shift, own_yaw_deg = (2.0 * MM, 0.0, -1.0 * MM), 0.30
    rail = TRUTH.element("rail_near")
    truth = TRUTH.with_elements([rail.moved(rigidly_moved(rail.pose, own_shift, (0.0, 0.0, own_yaw_deg * DEG),
                                                          rail.pose.to_matrix()[:3, 3]))])
    records = _contacts(truth, SIDES_AND_TOPS)
    fit = fit_probed_surfaces(NOMINAL, records, model=GROUP, origin_xyz_m=ORIGIN)
    assert fit.model is not None and fit.parts is not None
    assert _worst_face_error(fit.scene, truth, records) < SHIFT_GATE_M
    near, far = fit.parts.objects["rail_near"], fit.parts.objects["rail_far"]
    # both rails are corrected relative to the SAME fitted assembly, and only one has an offset of its own
    assert (near.delta["x"] - far.delta["x"]) == pytest.approx(own_shift[0], abs=SHIFT_GATE_M)
    assert (near.delta["yaw"] - far.delta["yaw"]) == pytest.approx(own_yaw_deg, abs=TURN_GATE_DEG)
    # the mutation that must not pass: the model alone leaves the odd rail's inside face off by more than the gate
    model_only = fit_probed_surfaces(NOMINAL, records, model=GROUP, parts=False, origin_xyz_m=ORIGIN)
    assert model_only.parts is None
    odd = [r for r in records if r["surface"] == "rail_near:p0:+x"]
    assert _worst_face_error(model_only.scene, truth, odd) > 5 * SHIFT_GATE_M
    assert _worst_face_error(fit.scene, truth, odd) < SHIFT_GATE_M


def test_what_a_parts_own_contacts_cannot_see_comes_from_the_model():
    """The belt is touched only on top, so its own contacts cannot place it sideways; fitted after the model it is
    where the assembly put it (the whole pose within 0.1 mm / 0.02 deg), and its own fit starts from there. Without
    the model the belt's slide and spin stay at their nominal, millimetres off."""
    records = _contacts(TRUTH, SIDES_AND_TOPS)
    fit = fit_probed_surfaces(NOMINAL, records, model=GROUP, origin_xyz_m=ORIGIN)
    for element in GROUP:
        shift, turn = pose_error(fit.scene.element(element).pose, TRUTH.element(element).pose)
        assert shift < SHIFT_GATE_M and turn < TURN_GATE_DEG, element
    belt = fit.parts.objects["belt"]
    assert set(belt.unobserved) == {"x", "y", "yaw"}
    assert np.allclose(belt.seed_pose.as_array(), fit.model.scene.element("belt").pose.as_array(), atol=1e-12)
    assert math.hypot(belt.delta["x"], belt.delta["y"], belt.delta["z"]) < SHIFT_GATE_M       # nothing left to correct
    # the mutation that must not pass: parts alone leave the belt where the nominal had it, sideways
    alone = fit_probed_surfaces(NOMINAL, records)
    shift, turn = pose_error(alone.scene.element("belt").pose, TRUTH.element("belt").pose)
    assert shift > 20 * SHIFT_GATE_M and turn > 10 * TURN_GATE_DEG


def test_elements_with_no_contacts_never_move():
    """An element nothing touched, outside the model group, keeps its nominal pose exactly, with or without a model."""
    records = _contacts(TRUTH, SIDES_AND_TOPS)                         # nothing on the wall
    for model in (None, GROUP):
        fit = fit_probed_surfaces(NOMINAL, records, model=model)
        assert _unmoved(fit.scene, "wall") and "wall" not in fit.parts.objects
        assert not _unmoved(fit.scene, "belt")                          # while what WAS touched did move
    untouched_post = [r for r in records if r["element"] != "post_a"]
    fit = fit_probed_surfaces(NOMINAL, untouched_post)
    assert _unmoved(fit.scene, "post_a") and "post_a" not in fit.parts.objects


def test_before_and_after_have_an_entry_per_contact_and_after_is_smaller():
    """Every contact gets its distance to its face before (the nominal scene) and after (the refit scene), each the
    oracle's own number, and the fit makes them smaller."""
    records = _contacts(TRUTH, SIDES_AND_TOPS + WALL_FACE, noise_m=NOISE_M, seed=8)
    fit = fit_probed_surfaces(NOMINAL, records, model=GROUP)
    names = [r["touch"] for r in records]
    assert sorted(fit.before_m) == sorted(names) and sorted(fit.after_m) == sorted(names)
    for record in records:
        before = box_face(NOMINAL, record["element"], record["face"]).height(record["center_xyz_m"]) - R
        after = box_face(fit.scene, record["element"], record["face"]).height(record["center_xyz_m"]) - R
        assert fit.before_m[record["touch"]] == pytest.approx(before, abs=1e-9)
        assert fit.after_m[record["touch"]] == pytest.approx(after, abs=1e-9)
    assert fit.after_rms_m < 0.2 * MM < 1.0 * MM < fit.before_rms_m


def test_a_clean_fit_is_green_on_every_surface():
    """Contacts that fit, on layouts that see the whole plane, are green; the overall verdict is green / fitted."""
    layout = tuple(entry for entry in SIDES_AND_TOPS if entry[3] > 1)        # the faces probed on a 2-D grid
    records = _contacts(TRUTH, layout, noise_m=NOISE_M, seed=6)
    fit = fit_probed_surfaces(NOMINAL, records, model=GROUP)
    assert list(fit.verdicts) == [f"{element}:{face}" for element, face, *_ in layout]
    assert {surface: v["status"] for surface, v in fit.verdicts.items()} == dict.fromkeys(fit.verdicts, "green")
    assert fit.verdict["status"] == "green" and fit.verdict["gate"] == "fitted"
    assert list(fit.planes) == list(fit.verdicts)
    assert all(plane.ok and plane.fully_observed for plane in fit.planes.values())


def test_a_surface_with_collinear_contacts_is_yellow_and_names_what_is_unobserved():
    """A face touched along one line is usable but not fully seen: yellow, with the unobserved tilt named; a face
    touched twice is yellow for having too few contacts. Neither is green and neither is red."""
    records = _contacts(TRUTH, SIDES_AND_TOPS, noise_m=NOISE_M, seed=6)
    fit = fit_probed_surfaces(NOMINAL, records, model=GROUP)
    for surface in ("rail_near:p0:+z", "rail_far:p0:+z"):               # five touches along the rail's centre line
        verdict = fit.verdicts[surface]
        assert (verdict["status"], verdict["gate"]) == ("yellow", "unobserved")
        assert "tilt_v" in verdict["why"]                               # the tilt about the line (it runs along v)
        assert fit.planes[surface].unobserved == ("tilt_v",)
    assert fit.verdicts["belt:p0:+z"]["status"] == "green"
    assert fit.verdict["status"] == "yellow" and fit.verdict["surface"] == "rail_near:p0:+z"
    two = [r for r in records if r["surface"] != "belt:p0:+z"] + \
        contacts_on(box_face(TRUTH, "belt", "p0:+z"), [(-0.10, 0.0), (0.10, 0.2)], radius_m=R)
    few = fit_probed_surfaces(NOMINAL, two, model=GROUP).verdicts["belt:p0:+z"]
    assert (few["status"], few["gate"]) == ("yellow", "few_contacts")


@pytest.mark.parametrize("model", [None, GROUP])
def test_a_surface_whose_contacts_were_swapped_is_red(model):
    """The belt top's contacts labelled as the post's side, and the post's as the belt top: both surfaces are red
    (with one of the red gates), the overall verdict is red, and the same contacts labelled honestly are not."""
    honest = _contacts(TRUTH, SIDES_AND_TOPS)
    assert fit_probed_surfaces(NOMINAL, honest, model=model).verdict["status"] != "red"           # the gate CAN pass
    swap = {"belt:p0:+z": ("post_a", "p0:-x"), "post_a:p0:-x": ("belt", "p0:+z")}
    swapped = []
    for record in honest:
        element, face = swap.get(record["surface"], (record["element"], record["face"]))
        swapped.append(dict(record, element=element, face=face, surface=f"{element}:{face}"))
    fit = fit_probed_surfaces(NOMINAL, swapped, model=model)
    for surface in swap:
        verdict = fit.verdicts[surface]
        assert verdict["status"] == "red" and GATE_STATUS[verdict["gate"]] == "red" and verdict["why"], surface
    assert fit.verdict["status"] == "red"
    assert not any(fit.verdicts[surface]["status"] == "green" for surface in swap)


def test_the_gates_reach_their_stages_and_an_unknown_one_is_refused():
    """A gate given to fit_probed_surfaces reaches the stage that owns it (a 1 mm offset limit turns a 4 mm-off plane
    red for moving past its limit); a name no stage has is a TypeError; planes and parts can be switched off."""
    records = _contacts(TRUTH, SIDES_AND_TOPS)
    tight = fit_probed_surfaces(NOMINAL, records, model=GROUP, max_offset_m=1.0 * MM)
    assert not tight.planes["belt:p0:+z"].ok
    assert (tight.verdicts["belt:p0:+z"]["status"], tight.verdicts["belt:p0:+z"]["gate"]) == ("red", "moved_past_limit")
    with pytest.raises(TypeError):
        fit_probed_surfaces(NOMINAL, records, model=GROUP, max_wobble_m=1.0)
    no_planes = fit_probed_surfaces(NOMINAL, records, model=GROUP, planes=False)
    assert dict(no_planes.planes) == {} and set(no_planes.verdicts) == {r["surface"] for r in records}
    planes_only = fit_probed_surfaces(NOMINAL, records, parts=False)
    assert planes_only.model is None and planes_only.parts is None
    assert planes_only.scene.digest() == NOMINAL.digest()
    assert planes_only.after_m == planes_only.before_m
    assert abs(planes_only.planes["belt:p0:+z"].tilt_deg - angle_deg(box_face(TRUTH, "belt", "p0:+z").normal,
                                                                      box_face(NOMINAL, "belt", "p0:+z").normal)) < 0.02


def test_a_real_fit_round_trips_through_json():
    """What fit_probed_surfaces returns survives json.dumps / from_dict unchanged."""
    records = _contacts(TRUTH, SIDES_AND_TOPS + WALL_FACE, noise_m=NOISE_M, seed=2)
    fit = fit_probed_surfaces(NOMINAL, records, model=GROUP)
    data = fit.to_dict()
    again = ProbedSurfacesFit.from_dict(json.loads(json.dumps(data, allow_nan=False)))
    assert again.to_dict() == data
    assert again.scene.digest() == fit.scene.digest()
