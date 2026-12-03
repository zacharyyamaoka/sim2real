"""sim2real.fit.belt_keepout: the belt as a keep-out on the arm's joints, fitted from the joints measured at each contact.

A toy arm with a hidden kinematic ERROR proves the property the keep-out exists for: fitted through the NOMINAL FK of joints
measured where the real (erroneous) claw met the belt, its clearance is zero at every touched joint vector whatever the error,
and it picks the hull point that really touched on a tilted belt. The file round-trips in today's bam-belt-joint-space/1 shape.
"""

from __future__ import annotations

import json
import math

import numpy as np
import pytest

from sim2real.fit.belt_keepout import (SCHEMA, contact_instant, fit_belt_keepout, from_document, load, plane_through,
                                       plane_z)
from sim2real.fit.conveyor_model import ConveyorModel, ConveyorNominal

# a claw: a 40 x 20 mm block hanging 0.1 m under a point that the toy arm puts at (q0, q1, q2) metres; q3 tilts it
BLOCK = np.array([[x, y, z] for x in (-0.02, 0.02) for y in (-0.01, 0.01) for z in (-0.10, -0.08)])


def claw(q, error=(0.0, 0.0, 0.0)):
    c, s = math.cos(q["tilt"]), math.sin(q["tilt"])
    R = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    return BLOCK @ R.T + np.array([q["x"], q["y"], q["z"]]) + np.asarray(error)


def touch_down(x, y, n, d, error, tilt=0.0):
    """The joints at which the REAL claw (nominal + error) first meets the plane n . p = d, descending in z."""
    q = {"x": x, "y": y, "z": 0.5, "tilt": tilt}
    h = float(np.min(claw(q, error) @ n) - d)
    q["z"] -= h / n[2]
    return q


def test_plane_through_three_points_is_exact_and_up():
    n, d = plane_through([[0, 0, 1], [1, 0, 1.01], [0, 1, 0.99]])
    assert n[2] > 0 and np.allclose(np.array([[0, 0, 1], [1, 0, 1.01], [0, 1, 0.99]]) @ n - d, 0, atol=1e-12)
    assert plane_z(n, d, 1, 1) == pytest.approx(1.0)


def test_the_keepout_is_exact_at_every_touch_whatever_the_arm_error():
    tilt = math.radians(1.3)
    n_true = np.array([math.sin(tilt), 0.0, math.cos(tilt)])
    error = (0.002, -0.0015, 0.0028)              # the real arm is 2-3 mm off its nominal model
    contacts = {f"t{k}": touch_down(x, y, n_true, 0.30, error, tilt=0.05 * k)
                for k, (x, y) in enumerate([(0.2, -0.1), (0.4, -0.1), (0.3, 0.1), (0.25, 0.0), (0.38, 0.06)])}
    keep = fit_belt_keepout(contacts, claw, joint_order=("x", "y", "z", "tilt"))
    for q in contacts.values():
        assert keep.clearance(q, claw) == pytest.approx(0.0, abs=1e-9)    # nominal FK of the measured joints: 0
    assert keep.normal == pytest.approx(n_true, abs=1e-9)                   # a pure translation error keeps the tilt
    # 5 mm up from a touched joint vector reads 5 mm (along z, over the 1.3 deg belt)
    up = dict(contacts["t3"], z=contacts["t3"]["z"] + 0.005)
    assert keep.clearance(up, claw) == pytest.approx(0.005 * n_true[2], abs=1e-9)
    # the touching point is the hull's lowest ALONG the belt's normal, not in base z (the claw is tilted per touch)
    t4 = keep.hull["t4"]["touching"]
    assert np.min(claw(contacts["t4"]) @ n_true) == pytest.approx(np.asarray(t4) @ n_true)


def test_a_fitted_conveyor_model_is_the_keepout_when_given():
    nominal = ConveyorNominal(ref_xyz_m=(0.3, 0.0, 0.2), travel_yaw_rad=0.0, rail_inner_m=0.2, idler_pitch_m=None)
    model = ConveyorModel(nominal, height_m=0.001, crown_m=0.0015)
    hull = lambda q: np.array([[q["x"], q["y"], q["z"]]])   # noqa: E731  (a point claw)
    contacts = {f"t{k}": {"x": x, "y": y, "z": float(model.surface_z(x, y))}
                for k, (x, y) in enumerate([(0.2, -0.15), (0.4, -0.15), (0.3, 0.0), (0.2, 0.15), (0.4, 0.15)])}
    keep = fit_belt_keepout(contacts, hull, surface=model)
    for q in contacts.values():
        assert keep.clearance(q, hull) == pytest.approx(0.0, abs=1e-9)    # the crown is in it: every touch is on it
    plane_only = fit_belt_keepout(contacts, hull)
    assert abs(plane_only.clearance(contacts["t2"], hull)) > 5e-4           # a plane through a crowned belt misses its crest


def test_the_file_round_trips_in_the_real_shape(tmp_path):
    contacts = {"t35": {"revolute_3": -0.14, "revolute_6": 0.6}, "t40": {"revolute_3": -0.09, "revolute_6": 0.7},
                "t43": {"revolute_3": -0.08, "revolute_6": 0.5}}
    hull = lambda q: np.array([[q["revolute_3"], q["revolute_6"], q["revolute_3"] * 0.1 - 0.68]])   # noqa: E731
    keep = fit_belt_keepout(contacts, hull)
    doc = {"schema": SCHEMA, "joint_order": ["revolute_3", "revolute_6"], "keepout": keep.keepout_dict(under_xy=(-0.3, 0.0)),
           "touches": [{"touch": k, "q_contact_rad": q} for k, q in contacts.items()]}
    path = tmp_path / "belt_joint_space.json"
    path.write_text(json.dumps(doc))
    back = load(path)
    assert back.contact_q("t40") == contacts["t40"] and back.d_m == pytest.approx(keep.d_m)
    assert back.clearance(contacts["t35"], hull) == pytest.approx(0.0, abs=1e-12)
    for key in ("model", "chart", "normal_base", "d_m", "point_base_m", "tilt_from_base_z_deg", "z_at_under_c1_m",
                "under_c1_xy_m", "points", "dof_left"):
        assert key in doc["keepout"]
    with pytest.raises(ValueError):
        from_document({"schema": "other"})


def test_the_contact_instant_reads_the_running_maximum():
    s = np.array([0.0, 0.004, 0.008, 0.0079, 0.0095, 0.009])
    t, i = contact_instant(s, np.arange(6.0), 0.0085)
    assert i == 4 and t == pytest.approx(3.0 + (0.0085 - 0.008) / (0.0095 - 0.008))
    with pytest.raises(ValueError):
        contact_instant(s, np.arange(6.0), 0.02)
