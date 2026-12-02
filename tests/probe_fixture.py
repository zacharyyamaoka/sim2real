"""A ProbeSurfacesResult built BY HAND, for developing and testing whatever reads one (the viewer first).

    from probe_fixture import synthetic_result
    result = synthetic_result()            # no planner, no executor, no fit is called: only the dataclasses
    result.save(folder); result.view()

FROZEN with the acceptance tests (2026-12-02; implementers never edit this file). SYNTHETIC: every number is made up
to be consistent, none is a measurement. What is in it, so a picture of it can be checked by eye:

- A UR5e at the origin (the gallery URDF), a table 0.40 x 0.60 m whose top is 0.10 m below the arm's base, a post
  beside it, and the floor. The "fitted" scene is the nominal one moved a few mm and a fraction of a degree: first
  both boxes together (the model), then each a little more on its own (the parts).
- 16 contacts, each a ball of 10 mm radius resting on a FITTED face (this file's own geometry, tests/probe_oracle.py)
  with tens of micrometres of made-up scatter: 6 taps (a 3 x 2 grid) and 3 follow contacts on the table's top, 3 taps
  in one line on the table's front face, 4 taps (2 x 2) on the post's side. One more tap, on the post's front face,
  missed. Two faces were skipped by the plan, with reasons.
- Every contact and every tap carries UR5e joint angles that really put `tool0` at that point (a small position-only
  inverse kinematics on the UR5e's nominal DH parameters, checked against the URDF to under a nanometre), so a
  viewer that poses the URDF at a contact's joints shows the tool on the contact.
- Verdicts: the table's top and the post's side are green; the table's front, touched along one line, is yellow
  (its tilt about that line is unobserved); so the overall verdict is yellow.
- `truth` is the fitted scene moved by 0.05 mm (table, x) and 0.03 mm (post, y): truth_errors() has known values.
"""

from __future__ import annotations

import math

import numpy as np

from probe_oracle import Face, box_element, box_face, moved_scene, rigidly_moved
from robot_msgs.geometry import Pose
from robot_msgs.manipulation.collision_scene import CollisionElement, CollisionScene
from robot_msgs.shape import Plane
from robot_skills.skills.calibrate.probe_surfaces import (Follow, ProbeContact, ProbeContacts, ProbeSurfacesPlan,
                                                          ProbeSwipe, ProbeTap, Surface, Taps)
from robot_skills.skills.calibrate.touch_scene import FreeSegment, Leg, SkippedFace
from sim2real.fit.probed_surfaces import ProbedSurfacesFit, worst_verdict
from sim2real.fit.scene_model import MODEL_DOF, ModelFit
from sim2real.fit.scene_objects import ObjectFit, SceneObjectFit
from sim2real.fit.surface_planes import SurfacePlaneFit
from sim2real.probe.result import ProbeSurfacesResult
from sim2real.probe.robot_view import RobotView

MM, DEG = 1e-3, math.pi / 180.0
UR5E_URDF = "/home/bam/robotdescription-website/gallery/data/ur5e/robot.urdf"
JOINT_NAMES = ("shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint",
               "wrist_3_joint")
RADIUS_M, STANDOFF_M, LIFT_M, MAX_TRAVEL_M = 0.010, 0.025, 0.030, 0.055
CONTACTS = 16
SURFACES = ("table:p0:+z", "table:p0:-x", "post:p0:-y")       # in first-seen order
MISSED = ("post/p0:-x/0",)

# ── the UR5e's nominal kinematics (so the joints in the fixture are real joints for its points) ────────────────────
_D1, _A2, _A3, _D4, _D5, _D6 = 0.1625, -0.425, -0.3922, 0.1333, 0.0997, 0.0996
_SEED = (0.0, -1.2, 1.6, -1.97, -1.57, 0.0)


def ur5e_tool0_frame(joints) -> np.ndarray:
    """tool0's 4x4 pose in the URDF's base_link frame for six joint angles (rad): the UR5e's nominal DH chain, behind
    the half turn about z that the URDF's base_link has against the DH base. Agrees with the gallery URDF's own
    chain to under a nanometre (checked against robot_reach's URDF arm when this file was frozen)."""
    frame = np.diag([-1.0, -1.0, 1.0, 1.0])
    for theta, d, a, alpha in zip(joints, (_D1, 0.0, 0.0, _D4, _D5, _D6), (0.0, _A2, _A3, 0.0, 0.0, 0.0),
                                  (math.pi / 2, 0.0, 0.0, math.pi / 2, -math.pi / 2, 0.0), strict=True):
        ct, st, ca, sa = math.cos(theta), math.sin(theta), math.cos(alpha), math.sin(alpha)
        frame = frame @ np.array([[ct, -st * ca, st * sa, a * ct], [st, ct * ca, -ct * sa, a * st],
                                  [0.0, sa, ca, d], [0.0, 0.0, 0.0, 1.0]])
    return frame


def ur5e_tool0(joints) -> np.ndarray:
    """tool0's position in the URDF's base_link frame (ur5e_tool0_frame's translation)."""
    return ur5e_tool0_frame(joints)[:3, 3]


def ur5e_joints(xyz, seed=_SEED) -> tuple[float, ...]:
    """Joint angles that put tool0 at `xyz` (position only, damped least squares from `seed`, to 1e-10 m)."""
    target = np.asarray(xyz, float)
    joints = np.asarray(seed, float).copy()
    for _ in range(400):
        error = target - ur5e_tool0(joints)
        if float(np.linalg.norm(error)) < 1e-10:
            return tuple(float(v) for v in joints)
        jacobian = np.empty((3, 6))
        for i in range(6):
            step = np.zeros(6)
            step[i] = 1e-6
            jacobian[:, i] = (ur5e_tool0(joints + step) - ur5e_tool0(joints - step)) / 2e-6
        move = jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + 1e-8 * np.eye(3), error)
        joints += move * min(1.0, 0.3 / max(float(np.linalg.norm(move)), 1e-12))
    raise RuntimeError(f"the fixture's UR5e cannot reach {target.tolist()}")


# ── the scenes ─────────────────────────────────────────────────────────────────────────────────────────────────────

ORIGIN = (0.50, 0.20, -0.10)
MODEL_SHIFT_M, MODEL_TURN_DEG = (2.0 * MM, -1.5 * MM, 3.0 * MM), (0.10, -0.08, 0.25)
OWN = {"table": ((0.6 * MM, 0.0, 0.8 * MM), (0.0, 0.0, 0.15)),          # each part's own shift (m) and turn (deg),
       "post": ((0.0, 1.2 * MM, 0.0), (0.20, 0.0, -0.40))}              # only in the DOF its contacts observe
PART_UNOBSERVED = {"table": ("y",), "post": ("x", "z", "pitch")}


def nominal_scene() -> CollisionScene:
    floor = CollisionElement(id="floor", source="scene", planes=(Plane([0.0, 0.0, 1.0, 0.60]),), plane_poses=(Pose(),))
    return CollisionScene(name="synthetic-probe-cell", elements=(
        box_element("table", (0.40, 0.60, 0.05), Pose.from_xyz_rpy(0.55, 0.0, -0.125, 0.0, 0.0, 0.0)),
        box_element("post", (0.08, 0.08, 0.40), Pose.from_xyz_rpy(0.40, 0.42, 0.05, 0.0, 0.0, 0.0)),
        floor))


def model_scene() -> CollisionScene:
    """After the model fit: both boxes moved together."""
    return moved_scene(nominal_scene(), ("table", "post"), MODEL_SHIFT_M, np.array(MODEL_TURN_DEG) * DEG, ORIGIN)


def fitted_scene() -> CollisionScene:
    """After the parts: each box moved a little more, about its own origin."""
    scene = model_scene()
    moved = []
    for element_id, (shift, turn_deg) in OWN.items():
        element = scene.element(element_id)
        moved.append(element.moved(rigidly_moved(element.pose, shift, np.array(turn_deg) * DEG,
                                                 element.pose.to_matrix()[:3, 3])))
    return scene.with_elements(moved)


def truth_scene() -> CollisionScene:
    scene = fitted_scene()
    table, post = scene.element("table"), scene.element("post")
    return scene.with_elements([table.moved(table.pose.shifted(-0.05 * MM, 0.0, 0.0)),
                                post.moved(post.pose.shifted(0.0, 0.03 * MM, 0.0))])


# ── the plan and the contacts ──────────────────────────────────────────────────────────────────────────────────────


def _scatter(index: int) -> float:
    """Made-up contact scatter along the approach, tens of micrometres, the same every time."""
    return 30e-6 * math.sin(1.7 * index + 0.3)


def _minus(direction) -> tuple[float, float, float]:
    """The opposite direction, with plain zeros (never -0.0, which would print oddly in a saved record)."""
    return tuple(0.0 - float(v) for v in direction)


def _meets(face: Face, start: np.ndarray, approach: np.ndarray) -> float:
    """How far a ball's centre travels from `start` along `approach` until it rests on `face`."""
    return float((RADIUS_M - (start - face.centre) @ face.normal) / (approach @ face.normal))


def synthetic_result() -> ProbeSurfacesResult:
    nominal, model, fitted = nominal_scene(), model_scene(), fitted_scene()
    taps: list[ProbeTap] = []
    swipes: list[ProbeSwipe] = []
    contacts: list[ProbeContact] = []
    free: list[FreeSegment] = []
    seed = _SEED
    spots = {"table:p0:+z": [(a, b) for b in (-0.18, 0.18) for a in (-0.12, 0.0, 0.12)],     # u = x, v = y
             "table:p0:-x": [(a, 0.0) for a in (-0.20, 0.0, 0.20)],                           # u = y: one line
             "post:p0:-y": [(a, b) for a in (-0.10, 0.10) for b in (-0.02, 0.02)]}            # u = z, v = x

    def touch(name, surface, how, start, approach):
        """One contact on the FITTED face: where the ball stops, with its scatter and its joints."""
        nonlocal seed
        element, _, face_name = surface.partition(":")
        travel = _meets(box_face(fitted, element, face_name), start, approach) + _scatter(len(contacts))
        centre = start + approach * travel
        seed = ur5e_joints(centre, seed)
        contacts.append(ProbeContact(name=name, surface=surface, element=element, face=face_name, how=how,
                                     center_xyz_m=tuple(centre), approach=tuple(approach), probe_radius_m=RADIUS_M,
                                     joints=seed, travel_m=travel, sigma_m=30e-6, samples=1))
        return centre

    for surface in SURFACES:
        element, _, face_name = surface.partition(":")
        face = box_face(nominal, element, face_name)
        for index, (along_u, along_v) in enumerate(spots[surface]):
            name = f"{element}/{face_name}/{index}"
            point = face.point(along_u, along_v)
            start = point + face.normal * (STANDOFF_M + RADIUS_M)
            seed = ur5e_joints(start, seed)
            taps.append(ProbeTap(name=name, surface=surface, element=element, face=face_name, start_xyz_m=tuple(start),
                                 approach=_minus(face.normal), seed_point_xyz_m=tuple(point), normal=tuple(face.normal),
                                 joints=seed))
            centre = touch(name, surface, "tap", start, np.asarray(_minus(face.normal)))
            free.append(FreeSegment(name, tuple(map(float, start)), tuple(map(float, centre)), RADIUS_M, "approach"))
        if surface == "table:p0:+z":        # one slide across the table's top, a contact every 0.20 m
            line_start, line_end = face.point(0.06, -0.20), face.point(0.06, 0.20)
            swipes.append(ProbeSwipe(name="table/p0:+z/s0", surface=surface, element="table", face="p0:+z",
                                     start_xyz_m=tuple(line_start), end_xyz_m=tuple(line_end),
                                     normal=tuple(face.normal), spacing_m=0.20, force_n=10.0, speed_m_s=0.05))
            for k in range(3):
                station = line_start + (line_end - line_start) * (k / 2.0)
                touch(f"table/p0:+z/s0/{k}", surface, "follow", station + face.normal * (STANDOFF_M + RADIUS_M),
                      np.asarray(_minus(face.normal)))
    # one tap that met nothing: the post's front face was planned 60 mm nearer than this run found anything
    front = box_face(nominal, "post", "p0:-x")
    start = front.centre + front.normal * (STANDOFF_M + RADIUS_M)
    taps.append(ProbeTap(name=MISSED[0], surface="post:p0:-x", element="post", face="p0:-x", start_xyz_m=tuple(start),
                         approach=_minus(front.normal), seed_point_xyz_m=tuple(front.centre), normal=tuple(front.normal),
                         via_xyz_m=(tuple(start + np.array([0.0, -0.10, 0.10])),), joints=ur5e_joints(start, seed)))
    free.append(FreeSegment(MISSED[0], tuple(map(float, start)), tuple(map(float, start - front.normal * MAX_TRAVEL_M)),
                            RADIUS_M, "miss"))

    order = [tap.name for tap in taps[:6]] + ["table/p0:+z/s0"] + [tap.name for tap in taps[6:]]
    legs = [Leg(a, b, True) for a, b in zip(order, order[1:], strict=False)]
    over = taps[9]                           # the move from the table's front up and over to the post goes by a waypoint
    legs[order.index(over.name) - 1] = Leg(order[order.index(over.name) - 1], over.name, True, "",
                                           ((0.33, 0.20, 0.12),))
    plan = ProbeSurfacesPlan(
        surfaces=(Surface("table", "+z", Taps(rows=2, cols=3)), Surface("table", "+z", Follow(lines=1, spacing_m=0.20)),
                  Surface("table", "-x", Taps(3)), Surface("post", "*", Taps(4))),
        taps=tuple(taps), swipes=tuple(swipes), order=tuple(order),
        skipped=(SkippedFace("post", "p0:+y", "occluded: the line from the arm's base passes through the object", 4),
                 SkippedFace("post", "p0:-z", "in_collision: the approach meets floor", 4),
                 SkippedFace("post", "p0:-x", "unreachable: no joint solution keeps the links clear of table", 3)),
        unobserved={"table": ("y",), "post": ("z", "pitch")}, legs=tuple(legs), probe_radius_m=RADIUS_M,
        standoff_m=STANDOFF_M, travel_m=LIFT_M, max_travel_m=MAX_TRAVEL_M, scene_digest=nominal.digest(),
        joint_names=JOINT_NAMES)
    probed = ProbeContacts(contacts=tuple(contacts), missed=MISSED, failed={}, free=tuple(free),
                           joint_names=JOINT_NAMES, kinematics="ur5e-dh-nominal",
                           executor="synthetic (hand-built fixture)")

    # ── the fit, by this file's own geometry ──────────────────────────────────────────────────────────────────────
    def gaps(scene: CollisionScene) -> dict[str, float]:
        return {c.name: box_face(scene, c.element, c.face).height(c.center_xyz_m) - RADIUS_M for c in contacts}

    before, between, after = gaps(nominal), gaps(model), gaps(fitted)

    def rms(values) -> float:
        values = list(values)
        return math.sqrt(sum(v * v for v in values) / len(values))

    planes = {}
    for surface in SURFACES:
        element, _, face_name = surface.partition(":")
        was, now = box_face(nominal, element, face_name), box_face(fitted, element, face_name)
        names = [c.name for c in contacts if c.surface == surface]
        normal, unobserved = now.normal, ()
        if surface == "table:p0:-x":          # one line along u: the plane holds the line and is otherwise nominal
            normal = was.normal - (was.normal @ now.u) * now.u
            normal, unobserved = normal / np.linalg.norm(normal), ("tilt_u",)
        offset = float(((now.centre - was.centre) @ normal) / (was.normal @ normal))
        planes[surface] = SurfacePlaneFit(
            surface=surface, element=element, face=face_name, points=len(names),
            nominal=Plane.from_point_normal(was.centre, was.normal), plane=Plane.from_point_normal(now.centre, normal),
            offset_m=offset, tilt_deg=math.degrees(math.acos(min(1.0, float(normal @ was.normal)))),
            observed=tuple(d for d in ("offset", "tilt_u", "tilt_v") if d not in unobserved), unobserved=unobserved,
            before_rms_m=rms(before[n] for n in names), rms_m=rms(after[n] for n in names),
            residuals_m={n: after[n] for n in names}, leave_one_out_m={n: 1.5 * after[n] for n in names}, ok=True)

    model_fit = ModelFit(
        elements=("table", "post"), origin_xyz_m=ORIGIN,
        delta=dict(zip(MODEL_DOF, (*MODEL_SHIFT_M, *MODEL_TURN_DEG), strict=True)),
        interval=dict(zip(MODEL_DOF, (3e-5, 3e-5, 3e-5, 0.01, 0.01, 0.01), strict=True)), observed=MODEL_DOF,
        unobserved=(), points=len(contacts), dropped={}, residuals_m=between, before_rms_m=rms(before.values()),
        rms_m=rms(between.values()), converged=True, ok=True, scene=model)
    parts = {}
    for element_id, (shift, turn_deg) in OWN.items():
        names = [c.name for c in contacts if c.element == element_id]
        unobserved = PART_UNOBSERVED[element_id]
        parts[element_id] = ObjectFit(
            element=element_id, seed_pose=model.element(element_id).pose, fitted_pose=fitted.element(element_id).pose,
            delta=dict(zip(MODEL_DOF, (*shift, *turn_deg), strict=True)),
            interval={d: None if d in unobserved else (2e-5 if d in "xyz" else 0.008) for d in MODEL_DOF},
            observed=tuple(d for d in MODEL_DOF if d not in unobserved), unobserved=unobserved, points=len(names),
            dropped={}, residuals_m={n: after[n] for n in names}, rms_m=rms(after[n] for n in names), converged=True,
            ok=True)
    verdicts = {"table:p0:+z": {"status": "green", "gate": "fitted", "why": ""},
                "table:p0:-x": {"status": "yellow", "gate": "unobserved", "why": "unobserved: tilt_u (3 contacts in "
                                                                                 "one line)"},
                "post:p0:-y": {"status": "green", "gate": "fitted", "why": ""}}
    fit = ProbedSurfacesFit(nominal=nominal, planes=planes, model=model_fit, parts=SceneObjectFit(fitted, parts),
                            scene=fitted, before_m=before, after_m=after, verdicts=verdicts,
                            verdict=worst_verdict(verdicts))
    robot = RobotView(urdf=UR5E_URDF, joint_names=JOINT_NAMES, probe_radius_m=RADIUS_M)
    return ProbeSurfacesResult(nominal=nominal, plan=plan, contacts=probed, fit=fit, robot=robot, truth=truth_scene(),
                               name="synthetic", stamp_utc="2026-12-02T00:00:00Z")
