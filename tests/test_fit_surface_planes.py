"""fit/surface_planes: the plane of each probed face, against a HIDDEN true face.

ACCEPTANCE (frozen 2026-12-02 before the code; implementers never edit this file). The contacts are analytic: points
on a TRUE face (the nominal face moved by a hidden offset and tilt), each contact the centre of a ball of the probe's
radius resting on it, from tests/probe_oracle.py. The expected numbers are that oracle's closed forms; nothing here
calls the fit to learn what the fit should say. Gates (set a priori): offset within 0.05 mm and tilt within 0.02 deg
without noise; within 3 standard errors with 0.05 mm of noise.

    env -u VIRTUAL_ENV PYTHONPATH=<worktrees>/src:... sim2real/.venv/bin/python -m pytest -q tests/test_fit_surface_planes.py
"""

from __future__ import annotations

import json
import math

import numpy as np
import pytest

from probe_oracle import angle_deg, box_element, box_face, contact_record, contacts_on, grid, tilted_face
from robot_msgs.geometry import Pose
from robot_msgs.manipulation.collision_scene import CollisionElement, CollisionScene
from robot_msgs.shape import Plane, SolidPrimitive
from sim2real.fit.contact_records import RECORD_KEYS, contact_records
from sim2real.fit.surface_planes import PLANE_DOF, SurfacePlaneFit, fit_surface_planes

R = 0.010
MM, DEG = 1e-3, math.pi / 180.0
OFFSET_GATE_M, TILT_GATE_DEG = 0.05 * MM, 0.02
NOISE_M = 0.05 * MM

# a table that is NOT square to the scene (so a frame mix-up shows), a shelf whose top is 50 mm lower, and a post
TABLE_POSE = Pose.from_xyz_rpy(0.50, 0.10, -0.15, 3.0 * DEG, -2.0 * DEG, 25.0 * DEG)
SCENE = CollisionScene(name="planes-test", elements=(
    box_element("table", (0.40, 0.30, 0.10), TABLE_POSE),
    box_element("shelf", (0.40, 0.30, 0.10), TABLE_POSE @ Pose.from_xyz_rpy(0.0, 0.0, -0.050, 0.0, 0.0, 0.0)),
    CollisionElement(id="post", source="scene", pose=Pose.from_xyz_rpy(0.30, -0.40, 0.10, 0.0, 0.0, 0.0),
                     primitives=(SolidPrimitive.cylinder(0.50, 0.06),), primitive_poses=(Pose(),)),
))
# the hidden truth of each probed face: (offset along the nominal normal, tilt about u, tilt about v)
HIDDEN = {"p0:+z": (6.0 * MM, 0.35 * DEG, -0.25 * DEG), "p0:-x": (-4.0 * MM, -0.20 * DEG, 0.30 * DEG),
          "p0:+y": (2.5 * MM, 0.15 * DEG, 0.40 * DEG)}


def _truth(face_name: str, element: str = "table"):
    nominal = box_face(SCENE, element, face_name)
    return nominal, tilted_face(nominal, *HIDDEN[face_name])


def _spots(face, rows=4, cols=4):
    return grid(0.75 * face.half_u, 0.75 * face.half_v, rows, cols)


def _true_tilt_deg(face_name: str) -> float:
    _, about_u, about_v = HIDDEN[face_name]
    return math.hypot(about_u, about_v) / DEG


# ── the types ──────────────────────────────────────────────────────────────────────────────────────────────────────


def test_contact_records_reads_records_and_anything_with_for_fit():
    """The fit's input is plain records: a list of them, or any object whose for_fit() returns them, with the
    missing optional keys filled in and nothing changed in place."""
    nominal, true = _truth("p0:+z")
    records = contacts_on(true, _spots(true), radius_m=R)
    bare = [{"touch": r["touch"], "element": r["element"], "face": r["face"], "center_xyz_m": r["center_xyz_m"],
             "probe_radius_m": R} for r in records]              # touch_scene's older records: no surface / how

    class Carrier:
        def for_fit(self):
            return bare

    before = json.dumps(bare)
    out = contact_records(Carrier())
    assert json.dumps(bare) == before and out is not bare
    assert all(tuple(r) == RECORD_KEYS for r in out)
    assert out[0]["surface"] == "table:p0:+z" and out[0]["how"] == "tap" and out[0]["approach"] is None
    assert contact_records(records) == [dict(r) for r in records]
    assert contact_records([]) == []


def test_contact_records_refuses_what_it_cannot_key():
    """A record without its face, or two records with one name, is an error, never a silently dropped contact."""
    nominal, true = _truth("p0:+z")
    records = contacts_on(true, _spots(true), radius_m=R)
    with pytest.raises(KeyError):
        contact_records([{k: v for k, v in records[0].items() if k != "face"}])
    with pytest.raises(ValueError):
        contact_records([records[0], dict(records[1], touch=records[0]["touch"])])
    with pytest.raises(TypeError):
        contact_records(records[0])                                # one record is not a sequence of records


def _plane_fit(**changes) -> SurfacePlaneFit:
    nominal, true = _truth("p0:+z")
    fields = dict(surface="table:p0:+z", element="table", face="p0:+z", points=3,
                  nominal=Plane.from_point_normal(nominal.centre, nominal.normal),
                  plane=Plane.from_point_normal(true.centre, true.normal), offset_m=0.006, tilt_deg=0.43,
                  observed=PLANE_DOF, unobserved=(), before_rms_m=0.0061, rms_m=2e-5,
                  residuals_m={"a": 1e-5, "b": -2e-5, "c": 1e-5}, leave_one_out_m={"a": 3e-5, "b": -5e-5, "c": 2e-5},
                  ok=True, why="")
    fields.update(changes)
    return SurfacePlaneFit(**fields)


def test_surface_plane_fit_round_trips_through_json_and_knows_its_worst_leave_one_out():
    """A plane fit survives json.dumps / from_dict unchanged, nan included, and reports its largest leave-one-out."""
    fit = _plane_fit()
    again = SurfacePlaneFit.from_dict(json.loads(json.dumps(fit.to_dict(), allow_nan=False)))
    assert again == fit and again.to_dict() == fit.to_dict()
    assert fit.fully_observed and fit.worst_leave_one_out_m == pytest.approx(5e-5)
    empty = _plane_fit(points=0, residuals_m={}, leave_one_out_m={}, rms_m=math.nan, before_rms_m=math.nan,
                       observed=(), unobserved=PLANE_DOF, ok=False, why="no contacts")
    text = json.dumps(empty.to_dict(), allow_nan=False)            # nan is written as null, which IS json
    assert math.isnan(SurfacePlaneFit.from_dict(json.loads(text)).rms_m)
    assert SurfacePlaneFit.from_dict(json.loads(text)).to_dict() == empty.to_dict()


def test_surface_plane_fit_refuses_an_impossible_value():
    """The type itself fails closed: observed and unobserved must split the plane's three DOF, and a fit with no
    contacts cannot be ok."""
    with pytest.raises(ValueError):
        _plane_fit(observed=("offset",), unobserved=("tilt_u",))                 # tilt_v is nowhere
    with pytest.raises(ValueError):
        _plane_fit(observed=("offset", "tilt_u", "tilt_v"), unobserved=("yaw",))
    with pytest.raises(ValueError):
        _plane_fit(points=0, residuals_m={}, leave_one_out_m={}, ok=True)


# ── the fit ────────────────────────────────────────────────────────────────────────────────────────────────────────


def test_no_contacts_gives_no_planes():
    """With nothing probed there is no plane to report: an empty mapping, not a nominal plane dressed as a fit."""
    assert fit_surface_planes(SCENE, []) == {}


@pytest.mark.parametrize("face_name", sorted(HIDDEN))
@pytest.mark.parametrize("spots", ["grid", "triangle"])
def test_a_hidden_offset_and_tilt_are_recovered_from_exact_contacts(face_name, spots):
    """Contacts of a ball on the true face give that face's offset within 0.05 mm and tilt within 0.02 deg, on any
    face of a box that is not square to the scene, from a 4 x 4 grid or from three touches in a triangle."""
    nominal, true = _truth(face_name)
    where = _spots(true) if spots == "grid" else [(-0.7 * true.half_u, -0.6 * true.half_v),
                                                  (0.7 * true.half_u, -0.5 * true.half_v), (0.1 * true.half_u, 0.7 * true.half_v)]
    records = contacts_on(true, where, radius_m=R)
    fits = fit_surface_planes(SCENE, records)
    assert list(fits) == [nominal.surface]
    fit = fits[nominal.surface]
    assert (fit.surface, fit.element, fit.face, fit.points) == (nominal.surface, "table", face_name, len(where))
    # the nominal plane is the scene's face, outward
    assert angle_deg(fit.nominal.normal.as_array(), nominal.normal) < 1e-6
    assert abs(fit.nominal.distance(nominal.centre)) < 1e-9
    # the hidden truth, recovered
    assert abs(fit.offset_m - HIDDEN[face_name][0]) < OFFSET_GATE_M
    assert abs(fit.tilt_deg - _true_tilt_deg(face_name)) < TILT_GATE_DEG
    assert angle_deg(fit.plane.normal.as_array(), true.normal) < TILT_GATE_DEG          # outward, and the true one
    for along_u, along_v in ((true.half_u, true.half_v), (-true.half_u, true.half_v), (0.0, -true.half_v)):
        assert abs(fit.plane.distance(true.point(along_u, along_v))) < OFFSET_GATE_M     # the SURFACE, radius removed
    assert set(fit.observed) == set(PLANE_DOF) and fit.unobserved == ()
    assert fit.rms_m < 1e-6 and fit.ok, fit.why
    assert set(fit.residuals_m) == set(fit.leave_one_out_m) == {r["touch"] for r in records}
    # the mutation that must not pass: the nominal face is not within the gate of this truth
    assert abs(HIDDEN[face_name][0]) > 10 * OFFSET_GATE_M and _true_tilt_deg(face_name) > 10 * TILT_GATE_DEG


def test_before_rms_is_the_closed_form_distance_to_the_nominal_face():
    """before_rms_m is the rms gap between each ball and the NOMINAL face, the radius taken off."""
    nominal, true = _truth("p0:+z")
    records = contacts_on(true, _spots(true), radius_m=R)
    gaps = [nominal.height(r["center_xyz_m"]) - R for r in records]
    fit = fit_surface_planes(SCENE, records)[nominal.surface]
    assert fit.before_rms_m == pytest.approx(math.sqrt(sum(g * g for g in gaps) / len(gaps)), abs=1e-9)
    assert fit.before_rms_m > 5 * MM > 100 * fit.rms_m               # millimetres before, nothing after


def test_sixteen_noisy_contacts_land_within_three_standard_errors():
    """With 0.05 mm of contact noise on 16 touches the offset and the normal are inside 3 standard errors of the
    truth (the errors a least-squares plane through that grid must have), and the rms reads the noise."""
    nominal, true = _truth("p0:+z")
    spots = _spots(true)
    records = contacts_on(true, spots, radius_m=R, rng=np.random.default_rng(12), noise_m=NOISE_M)
    fit = fit_surface_planes(SCENE, records)[nominal.surface]
    offset_se = NOISE_M / math.sqrt(len(spots))
    slope_se_u = NOISE_M / math.sqrt(sum(a * a for a, _ in spots))              # rad, the slope along u
    slope_se_v = NOISE_M / math.sqrt(sum(b * b for _, b in spots))
    normal_se_deg = math.hypot(slope_se_u, slope_se_v) / DEG
    assert abs(fit.offset_m - HIDDEN["p0:+z"][0]) < 3 * offset_se
    assert angle_deg(fit.plane.normal.as_array(), true.normal) < 3 * normal_se_deg
    assert abs(fit.tilt_deg - _true_tilt_deg("p0:+z")) < 3 * normal_se_deg
    assert 0.4 * NOISE_M < fit.rms_m < 1.6 * NOISE_M
    assert fit.ok and fit.unobserved == ()
    assert 3 * offset_se < OFFSET_GATE_M                              # this grid is good enough for the contract's gate


def test_leave_one_out_has_an_entry_per_contact_and_is_larger_than_the_residuals():
    """Each contact gets its error against the plane fitted without it, and those errors are larger on average than
    the fit's own residuals (a fit always flatters the points it was fitted to)."""
    nominal, true = _truth("p0:+z")
    records = contacts_on(true, _spots(true), radius_m=R, rng=np.random.default_rng(5), noise_m=NOISE_M)
    fit = fit_surface_planes(SCENE, records)[nominal.surface]
    names = {r["touch"] for r in records}
    assert len(names) == 16 and set(fit.residuals_m) == names and set(fit.leave_one_out_m) == names
    inside = np.mean([abs(v) for v in fit.residuals_m.values()])
    left_out = np.mean([abs(v) for v in fit.leave_one_out_m.values()])
    assert left_out > inside
    assert left_out < 5 * NOISE_M                                      # and still the size of the noise


@pytest.mark.parametrize(("line_along", "unseen"), [("u", "tilt_u"), ("v", "tilt_v")])
def test_collinear_contacts_report_the_tilt_about_their_line_unobserved_and_keep_it_nominal(line_along, unseen):
    """Touches in one line see the offset and the tilt that turns the line; the tilt ABOUT the line is named
    unobserved and stays the nominal face's, even though the hidden face is tilted that way too."""
    nominal, true = _truth("p0:+z")
    steps = np.linspace(-0.7, 0.7, 5)
    where = [(s * true.half_u, 0.0) for s in steps] if line_along == "u" else [(0.0, s * true.half_v) for s in steps]
    line = true.u if line_along == "u" else true.v                    # the contacts' line, exactly
    records = contacts_on(true, where, radius_m=R)
    fit = fit_surface_planes(SCENE, records)[nominal.surface]
    assert fit.unobserved == (unseen,)
    assert set(fit.observed) == set(PLANE_DOF) - {unseen}
    # closed form: the plane that contains the line and is otherwise as near the nominal as it can be
    expected_normal = nominal.normal - (nominal.normal @ line) * line
    expected_normal /= np.linalg.norm(expected_normal)
    on_plane = true.centre + R * true.normal - R * expected_normal    # a point of the line of centres, radius removed
    expected_offset = float(((on_plane - nominal.centre) @ expected_normal) / (nominal.normal @ expected_normal))
    fitted_normal = fit.plane.normal.as_array()
    assert angle_deg(fitted_normal, expected_normal) < TILT_GATE_DEG
    assert abs(fit.offset_m - expected_offset) < OFFSET_GATE_M
    assert abs(fit.tilt_deg - angle_deg(expected_normal, nominal.normal)) < TILT_GATE_DEG
    # held at nominal about the line: the fitted normal, the nominal normal and the line lie in one plane
    assert abs(float(np.linalg.det(np.stack([fitted_normal, nominal.normal, line])))) < 1e-6
    assert fit.rms_m < 1e-6 and fit.ok, fit.why                       # the plane contains every contact
    # the mutation that must not pass: the hidden face IS tilted about the line, by more than the gate
    assert angle_deg(expected_normal, true.normal) > 5 * TILT_GATE_DEG


def test_two_contacts_are_a_line_too():
    """Two touches are always in one line: offset and one tilt, the other named unobserved."""
    nominal, true = _truth("p0:+z")
    records = contacts_on(true, [(-0.6 * true.half_u, 0.0), (0.6 * true.half_u, 0.0)], radius_m=R)
    fit = fit_surface_planes(SCENE, records)[nominal.surface]
    assert fit.points == 2 and fit.unobserved == ("tilt_u",)


def test_a_single_contact_gives_the_offset_only():
    """One touch moves the face along its nominal normal and nothing else: both tilts are unobserved and nominal."""
    nominal, true = _truth("p0:+z")
    record = contact_record(true, 0.3 * true.half_u, -0.2 * true.half_v, radius_m=R, name="only")
    fit = fit_surface_planes(SCENE, [record])[nominal.surface]
    expected_offset = nominal.height(record["center_xyz_m"]) - R        # the ball's centre, one radius back
    assert fit.points == 1
    assert fit.observed == ("offset",) and set(fit.unobserved) == {"tilt_u", "tilt_v"}
    assert fit.offset_m == pytest.approx(expected_offset, abs=1e-9)
    assert fit.tilt_deg == pytest.approx(0.0, abs=1e-9)
    assert angle_deg(fit.plane.normal.as_array(), nominal.normal) < 1e-6
    assert list(fit.leave_one_out_m) == ["only"] and math.isfinite(fit.leave_one_out_m["only"])
    assert fit.ok, fit.why
    assert abs(expected_offset) > 4 * MM                                # the truth is not the nominal


def test_contacts_relabelled_onto_a_parallel_surface_fail_the_offset_gate():
    """Touches of the table's top labelled as the shelf's top (50 mm lower) are not ok: the plane sits too far from
    the face it is said to be."""
    nominal, true = _truth("p0:+z")
    honest = contacts_on(true, _spots(true), radius_m=R)
    assert fit_surface_planes(SCENE, honest)[nominal.surface].ok       # the gate CAN pass
    wrong = [dict(r, element="shelf", surface="shelf:p0:+z") for r in honest]
    fit = fit_surface_planes(SCENE, wrong)["shelf:p0:+z"]
    assert not fit.ok and fit.why
    assert abs(fit.offset_m) > 0.030


def test_contacts_relabelled_onto_a_perpendicular_face_fail_the_tilt_gate():
    """Touches of the table's top labelled as its side are not ok: no small tilt turns a side into a top."""
    nominal, true = _truth("p0:+z")
    wrong = [dict(r, face="p0:-x", surface="table:p0:-x") for r in contacts_on(true, _spots(true), radius_m=R)]
    fit = fit_surface_planes(SCENE, wrong)["table:p0:-x"]
    assert not fit.ok and fit.why
    assert fit.tilt_deg > 5.0


def test_contacts_from_two_surfaces_under_one_label_fail_the_rms_gate():
    """Touches of two faces 5 mm apart under one label are not ok: no plane goes through both."""
    nominal = box_face(SCENE, "table", "p0:+z")
    raised = tilted_face(nominal, 5.0 * MM, 0.0, 0.0)
    spots = _spots(nominal)
    records = [contact_record(raised if (i // 4 + i % 4) % 2 else nominal, a, b, radius_m=R, name=f"mixed/{i}")
               for i, (a, b) in enumerate(spots)]                       # a checkerboard of the two heights
    fit = fit_surface_planes(SCENE, records)[nominal.surface]
    assert not fit.ok and fit.why
    assert fit.rms_m > 0.0005


def test_a_cylinder_side_is_skipped_and_its_cap_is_fitted():
    """A cylinder's side is not a plane, so it gets no plane fit; its cap does."""
    cap = box_face(SCENE, "post", "p0:+z")
    true_cap = tilted_face(cap, -3.0 * MM, 0.2 * DEG, -0.3 * DEG)
    on_cap = contacts_on(true_cap, [(0.03, 0.0), (-0.02, 0.025), (-0.02, -0.025), (0.0, 0.0)], radius_m=R)
    on_side = []
    for i, azimuth in enumerate((100.0, 140.0, 180.0)):
        outward = np.array([math.cos(azimuth * DEG), math.sin(azimuth * DEG), 0.0])
        centre = np.array([0.30, -0.40, 0.10]) + outward * (0.06 + R)
        on_side.append({"touch": f"post/side/{i}", "surface": f"post:p0:side@{azimuth:g}", "element": "post",
                        "face": f"p0:side@{azimuth:g}", "how": "tap", "center_xyz_m": centre.tolist(),
                        "approach": (-outward).tolist(), "probe_radius_m": R, "sigma_m": None})
    fits = fit_surface_planes(SCENE, on_side + on_cap)
    assert list(fits) == ["post:p0:+z"]
    assert abs(fits["post:p0:+z"].offset_m - (-3.0 * MM)) < OFFSET_GATE_M
    assert angle_deg(fits["post:p0:+z"].plane.normal.as_array(), true_cap.normal) < TILT_GATE_DEG
    assert fit_surface_planes(SCENE, on_side) == {}


def test_surfaces_come_back_in_first_seen_order_whatever_form_the_contacts_take():
    """Each probed surface gets its own plane, keyed in the order the contacts first name it, the same from a
    list of records and from an object with for_fit()."""
    records = []
    for face_name in ("p0:-x", "p0:+z", "p0:+y"):
        _, true = _truth(face_name)
        records += contacts_on(true, _spots(true, 3, 3), radius_m=R)

    class Carrier:
        def for_fit(self):
            return records

    fits = fit_surface_planes(SCENE, records)
    assert list(fits) == ["table:p0:-x", "table:p0:+z", "table:p0:+y"]
    for face_name in HIDDEN:
        assert abs(fits[f"table:{face_name}"].offset_m - HIDDEN[face_name][0]) < OFFSET_GATE_M
    carried = fit_surface_planes(SCENE, Carrier())
    assert {k: v.to_dict() for k, v in carried.items()} == {k: v.to_dict() for k, v in fits.items()}


def test_a_face_the_scene_does_not_have_is_an_error():
    """A contact on an element or a face the scene lacks raises; it is never quietly left out."""
    nominal, true = _truth("p0:+z")
    record = contact_record(true, 0.0, 0.0, radius_m=R, name="lost")
    with pytest.raises(KeyError):
        fit_surface_planes(SCENE, [dict(record, element="nowhere", surface="nowhere:p0:+z")])
    with pytest.raises(KeyError):
        fit_surface_planes(SCENE, [dict(record, face="p3:+z", surface="table:p3:+z")])
