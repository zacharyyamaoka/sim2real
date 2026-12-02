"""fit/scene_objects: touched points recover a HIDDEN object pose; what the touches cannot see stays at the seed.

Device-free: exact sphere-centre contacts generated from the hidden truth (plus noise), fitted from a seed that is off by
centimetres and degrees. robot_skills' tests/test_touch_scene.py runs the same fit on contacts from the UR5e twin.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from robot_msgs.geometry import Pose
from robot_msgs.manipulation.collision_scene import CollisionElement, CollisionScene
from robot_msgs.shape import SolidPrimitive
from sim2real.fit.scene_objects import fit_scene_objects

R = 0.010


def _scene(poses, kind="box"):
    shape = SolidPrimitive.box(0.08, 0.08, 0.70) if kind == "box" else SolidPrimitive.cylinder(0.70, 0.05)
    return CollisionScene(name="posts", elements=tuple(
        CollisionElement(id=name, source="scene", pose=pose, primitives=(shape,), primitive_poses=(Pose(),), label="post")
        for name, pose in poses.items()))


def _box_contacts(truth_pose, faces, element, rng, noise=0.0, heights=(-0.1, 0.1), across=(-0.02, 0.02)):
    """Sphere centres touching the TRUE box on each face at (height, across) grid points."""
    T = truth_pose.to_matrix()
    half = np.array([0.04, 0.04, 0.35])
    out = []
    for face in faces:
        axis = "xyz".index(face[1])
        sign = 1.0 if face[0] == "+" else -1.0
        others = [a for a in range(3) if a != axis]
        for h in heights:
            for a in across:
                local = np.zeros(3)
                local[axis] = sign * (half[axis] + R)
                local[2] = h if 2 in others else local[2]
                other = [o for o in others if o != 2][0]
                local[other] = a
                c = T[:3, :3] @ local + T[:3, 3]
                c = c + T[:3, :3][:, axis] * sign * noise * rng.standard_normal()
                out.append({"touch": f"{element}/{face}/{len(out)}", "element": element, "face": f"p0:{face}",
                            "center_xyz_m": c.tolist(), "probe_radius_m": R})
    return out


def _errors(fitted: Pose, truth: Pose):
    Tf, Tt = fitted.to_matrix(), truth.to_matrix()
    dp = Tf[:3, 3] - Tt[:3, 3]
    Rd = Tf[:3, :3] @ Tt[:3, :3].T
    yaw = math.degrees(math.atan2(Rd[1, 0], Rd[0, 0]))
    tilt = math.degrees(math.acos(np.clip(Tf[2, 2] * Tt[2, 2] + Tf[0, 2] * Tt[0, 2] + Tf[1, 2] * Tt[1, 2], -1, 1)))
    return dp, yaw, tilt


TRUTH = {"post_a": Pose.from_xyz_rpy(-0.70, 0.25, 0.35, 0.004, -0.003, math.radians(1.5)),
         "post_b": Pose.from_xyz_rpy(-0.68, -0.45, 0.35, 0.0, 0.0, math.radians(-2.0))}
SEED = {"post_a": Pose.from_xyz_rpy(-0.712, 0.236, 0.35, 0, 0, 0),
        "post_b": Pose.from_xyz_rpy(-0.662, -0.441, 0.35, 0, 0, 0)}


@pytest.mark.parametrize("noise", (0.0, 5e-5))
def test_side_touches_recover_x_y_tilt_and_yaw_and_leave_z_unobserved(noise):
    rng = np.random.default_rng(1)
    scene = _scene(SEED)
    points = []
    for name in TRUTH:
        points += _box_contacts(TRUTH[name], ("+x", "+y", "-y"), name, rng, noise)
    fit = fit_scene_objects(scene, points)
    assert fit.ok, {k: v.why for k, v in fit.objects.items()}
    for name, obj in fit.objects.items():
        assert obj.unobserved == ("z",), obj.unobserved
        assert obj.interval["z"] is None and abs(obj.delta["z"]) < 1e-12
        dp, yaw, tilt = _errors(obj.fitted_pose, TRUTH[name])
        seed_dp, seed_yaw, _ = _errors(SEED[name], TRUTH[name])
        assert np.linalg.norm(seed_dp[:2]) > 0.010
        assert np.linalg.norm(dp[:2]) < 2e-4 + 10 * noise, dp
        assert abs(yaw) < 0.05 + 300 * noise, yaw
        assert tilt < 0.05 + 300 * noise, tilt
    # a new scene, the input untouched
    assert scene.element("post_a").pose.as_array().tolist() == SEED["post_a"].as_array().tolist()
    assert fit.scene.element("post_a").pose.as_array().tolist() != SEED["post_a"].as_array().tolist()


def test_one_face_observes_only_its_normal_and_the_two_tilts_about_it():
    rng = np.random.default_rng(2)
    fit = fit_scene_objects(_scene(SEED), _box_contacts(TRUTH["post_a"], ("+x",), "post_a", rng))
    obj = fit.objects["post_a"]
    assert set(obj.unobserved) == {"y", "z", "roll"}, obj.unobserved


def test_no_points_moves_nothing_and_is_not_ok():
    fit = fit_scene_objects(_scene(SEED), [], element_ids=("post_a",))
    obj = fit.objects["post_a"]
    assert not obj.ok and obj.unobserved == ("x", "y", "z", "roll", "pitch", "yaw")
    assert fit.scene.element("post_a").pose.as_array().tolist() == SEED["post_a"].as_array().tolist()


def test_points_from_another_object_fail_the_shift_gate():
    rng = np.random.default_rng(3)
    wrong = [dict(p, element="post_a", touch="x" + p["touch"])
             for p in _box_contacts(TRUTH["post_b"], ("+x", "+y", "-y"), "post_b", rng)]
    fit = fit_scene_objects(_scene(SEED), wrong)
    assert not fit.objects["post_a"].ok and "not the seeded object" in fit.objects["post_a"].why


def test_a_contact_past_the_face_edge_is_dropped():
    rng = np.random.default_rng(4)
    points = _box_contacts(TRUTH["post_a"], ("+x", "+y", "-y"), "post_a", rng)
    edge = dict(points[0], touch="edge")
    # on the +x face's plane but 8 mm past its +y edge: the probe met the corner, not the face
    T = TRUTH["post_a"].to_matrix()
    edge["center_xyz_m"] = (T[:3, :3] @ np.array([0.04 + R, 0.048, 0.0]) + T[:3, 3] - T[:3, :3][:, 0] * 0.002).tolist()
    fit = fit_scene_objects(_scene(SEED), points + [edge])
    obj = fit.objects["post_a"]
    assert "edge" in obj.dropped and obj.ok


def test_a_cylinder_post_fits_its_axis_and_reports_its_spin_unobserved():
    truth = Pose.from_xyz_rpy(-0.70, 0.25, 0.35, 0.0, 0.0, 0.0)
    seed = Pose.from_xyz_rpy(-0.688, 0.262, 0.35, 0.0, 0.0, 0.0)
    points = []
    T = truth.to_matrix()
    for az in (100, 140, 180, 220, 260):
        for z in (-0.1, 0.1):
            n = np.array([math.cos(math.radians(az)), math.sin(math.radians(az)), 0.0])
            c = T[:3, 3] + n * (0.05 + R) + np.array([0, 0, z])
            points.append({"touch": f"c{az}{z}", "element": "post_a", "face": f"p0:side@{az}", "center_xyz_m": c.tolist(),
                           "probe_radius_m": R})
    fit = fit_scene_objects(_scene({"post_a": seed}, kind="cylinder"), points)
    obj = fit.objects["post_a"]
    assert set(obj.unobserved) == {"z", "yaw"}, obj.unobserved
    assert obj.ok and np.linalg.norm(obj.fitted_pose.to_matrix()[:2, 3] - T[:2, 3]) < 1e-4
