"""Ur5eProbeArm: a UR5e copy for planning and the kinematic sim: where the probe is for these joints, and joints for
a probe position.

    arm = Ur5eProbeArm(scene)                              # the nominal scene its links must stay out of
    joints = arm.probe_joints(xyz, approach)               # the probe along `approach`, links clear of the scene
    arm.tool_position([joints[name] for name in arm.joint_names])      # the probe-sphere centre again
    arm.solutions(xyz, approach)                           # EVERY joint solution, each with what masks it
    arm.view()                                             # a RobotView for the result and the viewer

It is the planner's and the executor's robot duck type (robot_skills plan_probe_surfaces, sim2real.sim.probe_world):
`inverse_kinematics` is touch_scene's protocol; `probe_joints` is the richer one a 6-DOF copy offers.

Built on robot_reach's URDF arm (`robot_reach.urdf.arm_from_urdf`: real meshes and joint limits, the gallery UR5e
that `robot_reach.examples.UR5E_URDF` names), imported INSIDE the methods so `import sim2real.probe.arm` needs
neither robot_reach nor the URDF. No dynamics, no controller: this is geometry, for the plan and the kinematic sim.

The probe is a ball on a straight stylus: its centre PROBE_LENGTH_M out along the tool's +Z (the tool site of the
MuJoCo touch twin, robot_skills tests/touch_scene_sim.py), so the same plan runs on both.

How `probe_joints` answers (Zach, 2026-12-01: IK returns every branch; validity is a mask afterwards):
1. Every solution: the UR5e's closed-form IK (robot_reach `ur5e`, all 8 branches), each joint turned by whole
   turns to the angle nearest the seed that its limits allow. The ball is symmetric about the stylus, so the roll
   about the approach is free. With the ball ON wrist 3's axis (the stylus this module builds) a roll only turns
   wrist 3 and moves nothing else: the branches are asked once and wrist 3 keeps the seed's angle. With the ball off
   that axis a roll swings the whole wrist round the ball, so the branches are asked at every ROLL_STEP_DEG.
2. The masks, in order: joint limits (the URDF's), the URDF's own forward kinematics (a solution must put the ball
   on the target), then the links against the scene.
3. The valid solution nearest the seed (the ready posture when there is no seed).

WHAT THE LINK CHECK IS, AND IS NOT. Checked: points every LINK_SAMPLE_M on each moving link's COLLISION mesh, and
the stylus as a rod as thick as the ball, against every solid of the scene read as its bounding box grown by
`link_margin_m`, and every plane as a half-space (the rule touch_scene applies to the probe's own path:
conservative, never optimistic). The ball and the last 2 x `link_margin_m` of the stylus are left out: they are
the part that is meant to touch. Not checked: the arm against itself, the arm's fixed base, a mesh element of the
scene, anything the scene does not hold (the pedestal the arm stands on), and the MOVES between two answers (a
joint-space keep-out for whole moves is the next rung, not this one).
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

from robot_msgs.geometry import Pose
from robot_msgs.manipulation.collision_scene import CollisionScene
from robot_msgs.manipulation.ik_failure import IKFailure
from robot_msgs.shape import Plane, SolidPrimitive

from .robot_view import RobotView

__all__ = ["LINK_MARGIN_M", "PROBE_LENGTH_M", "PROBE_RADIUS_M", "READY_JOINTS", "UR5E_JOINT_NAMES", "UR5E_URDF",
           "Ur5eProbeArm"]

UR5E_URDF = Path("/home/bam/robotdescription-website/gallery/data/ur5e/robot.urdf")
UR5E_JOINT_NAMES = ("shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint",
                    "wrist_3_joint")
TOOL_LINK = "tool0"

# The probe: a 10 mm ball whose centre is 100 mm out along tool0's +Z. WHY these two numbers: they are the MuJoCo
# touch twin's probe (robot_skills tests/touch_scene_sim.py: PROBE_RADIUS_M, and its tool site 0.1 m out along
# wrist 3), so a plan made with this copy runs on that twin unchanged.
PROBE_LENGTH_M = 0.100
PROBE_RADIUS_M = 0.010

# The posture answers are nearest to when no seed is given: upper arm up, forearm forward, the stylus pointing
# straight down in front of the base (the UR's usual "ready"; tool0 at x 0.49, z 0.49 m).
READY_JOINTS = (0.0, -math.pi / 2, math.pi / 2, -math.pi / 2, -math.pi / 2, 0.0)

# How far the links stay from the scene. WHY 20 mm: the planner's default seed uncertainty, the distance the real
# faces may be from where the nominal scene has them (plan_probe_surfaces, seed_uncertainty_m).
LINK_MARGIN_M = 0.020
# A point on each link's collision mesh at least this often. Every point of the mesh is then within 0.58 x this of a
# checked point (a triangle's farthest point from its corners), so the true surface keeps at least
# link_margin_m - 6 mm from the grown scene.
LINK_SAMPLE_M = 0.010
# A ball OFF wrist 3's axis: the free roll about the approach is asked this often (24 rolls x 8 branches).
ROLL_STEP_DEG = 15.0

# The URDF's base_link is the UR's DH base turned half a turn about z (ROS-Industrial's convention): the closed-form
# IK works in the DH base, so targets cross this on the way in.
_DH_FROM_BASE_LINK = np.diag([-1.0, -1.0, 1.0, 1.0])
_UR5E_D6 = 0.0996             # the UR5e's DH d6: wrist 3's flange offset (UR's published DH table), for `branch`
_AGREEMENT_M = 1e-8           # the closed form and the URDF must be the same arm to this, or the arm is refused
_ON_TARGET_M = 1e-7           # what every answer is held to (the contract's tool_position bound)
_FULL_TURN = 2.0 * math.pi


@dataclass(frozen=True, eq=False)
class _LinkCloud:
    """One moving link as the scene check sees it: points on its surface in the link's own frame, the ball that
    holds them all, and how thick the link is around each point (0 for points ON a mesh; the stylus is a line of
    points with the ball's radius around them)."""

    link: str
    points: np.ndarray            # (P, 3) in the link frame
    centre: np.ndarray            # (3,) of the ball that holds every point
    radius_m: float
    thickness_m: float = 0.0


@dataclass(frozen=True, eq=False)
class _KeepOut:
    """One shape of the scene as the links must stay out of it: a solid as its bounding box (touch_scene's reading
    of every primitive: a cylinder or a sphere as the box around it), or a plane as the half-space under it."""

    element: str
    to_shape: np.ndarray          # (4, 4) scene frame -> the shape's own frame
    box_centre: np.ndarray        # (3,) the bounding box's centre in the shape frame
    box_half: np.ndarray          # (3,) its half extents
    plane: Plane | None           # a plane instead of a box
    margin_m: float               # the element's own margin, added to every pad (CollisionScene's rule)

    def within(self, points: np.ndarray, pad_m: np.ndarray | float) -> np.ndarray:
        """Is each of the (N, 3) scene-frame points within `pad_m` (one number, or one per point) of this shape?"""
        local = points @ self.to_shape[:3, :3].T + self.to_shape[:3, 3]
        pad = np.asarray(pad_m, float) + self.margin_m
        if self.plane is not None:
            return self.plane.distance(local) < pad
        return np.all(np.abs(local - self.box_centre) <= self.box_half + pad[..., None], axis=-1)


def _keep_outs(scene: CollisionScene) -> tuple[_KeepOut, ...]:
    """Every solid and plane of the scene, ready to test points against. A mesh element is left out (the planner's
    own segment test does not see meshes either): say so wherever a clear answer is shown for a scene with meshes."""
    keep_outs = []
    for element in scene.elements:
        for shape, frame in element.shapes():
            to_shape = np.linalg.inv(frame)
            if isinstance(shape, Plane):
                keep_outs.append(_KeepOut(element.id, to_shape, np.zeros(3), np.zeros(3), shape, element.margin))
            elif isinstance(shape, SolidPrimitive):
                low, high = (corner.as_array() for corner in shape.bounding_box())
                keep_outs.append(_KeepOut(element.id, to_shape, (low + high) / 2, (high - low) / 2, None,
                                          element.margin))
    return tuple(keep_outs)


def _surface_points(vertices: np.ndarray, faces: np.ndarray | None, spacing_m: float) -> np.ndarray:
    """Points on a triangle mesh such that no point of it is farther than 0.58 x `spacing_m` from one of them: every
    vertex, and the midpoint of the longest edge of every triangle that has an edge longer than `spacing_m`, cut
    there in two until none has (so a long thin triangle gets points along its length, not a grid across it)."""
    vertices = np.asarray(vertices, float)
    if faces is None or not len(faces):
        return vertices
    triangles = vertices[np.asarray(faces, int)]                               # (F, 3, 3): three corners each
    points = [vertices]
    while len(triangles):
        edges = np.linalg.norm(np.roll(triangles, -1, axis=1) - triangles, axis=2)       # edge k: corner k -> k + 1
        too_long = edges.max(axis=1) > spacing_m
        triangles, longest = triangles[too_long], edges[too_long].argmax(axis=1)
        each = np.arange(len(triangles))
        start, end, apex = (triangles[each, (longest + turn) % 3] for turn in range(3))
        middle = (start + end) / 2
        points.append(middle)
        triangles = np.concatenate([np.stack([start, middle, apex], axis=1), np.stack([middle, end, apex], axis=1)])
    # a midpoint is found once from each of the two triangles that share its edge: keep one (to a micron)
    return np.unique(np.round(np.concatenate(points), 6), axis=0)


def _cloud(link: str, points: np.ndarray, thickness_m: float = 0.0) -> _LinkCloud:
    centre = (points.min(axis=0) + points.max(axis=0)) / 2
    return _LinkCloud(link, points, centre, float(np.linalg.norm(points - centre, axis=1).max()), thickness_m)


def _nearest_turns(joints: np.ndarray, reference: np.ndarray, lower: np.ndarray, upper: np.ndarray,
                   ) -> tuple[np.ndarray, np.ndarray]:
    """Each (K, 6) joint angle moved by whole turns to the value nearest `reference` that its limits allow, and
    per solution whether every joint has such a value. (A UR's joints turn +-360 deg: an angle and the same angle a
    turn on are one posture and two different moves.)"""
    turned = joints[:, None, :] + _FULL_TURN * np.array([-1.0, 0.0, 1.0])[None, :, None]       # (K, 3, 6)
    allowed = (turned >= lower - 1e-9) & (turned <= upper + 1e-9)
    distance = np.where(allowed, np.abs(turned - reference), np.inf)
    best = np.argmin(distance, axis=1)                                                         # (K, 6)
    nearest = np.take_along_axis(turned, best[:, None, :], axis=1)[:, 0, :]
    return np.clip(nearest, lower, upper), allowed.any(axis=1).all(axis=1)


def _unit(vector: Sequence[float], what: str) -> np.ndarray:
    direction = np.asarray(vector, float).reshape(3)
    length = float(np.linalg.norm(direction))
    if not (length > 0.0 and math.isfinite(length)):
        raise ValueError(f"Ur5eProbeArm: {what} must be a non-zero finite direction, got {tuple(vector)!r}")
    return direction / length


class Ur5eProbeArm:
    """A UR5e holding a probe sphere, as geometry.

    - `scene`: the scene the arm's links must stay clear of in `probe_joints` (the NOMINAL scene: the arm never sees
      the truth). None: links are not checked.
    - `urdf`: the UR5e's URDF with meshes. `base_pose`: the URDF root in the scene frame (the demo cell's arm stands
      at the origin).
    - `probe_offset_xyz_m`: the probe-sphere centre in the `tool0` frame. `probe_radius_m`: its radius.
    - `link_margin_m`: how far the links stay from the scene (the module docstring says what is checked).

    Angles are radians everywhere here (code and data stay SI; a display converts to degrees).

    The URDF must be the nominal UR5e: the closed-form IK is the UR5e's, and it is checked against the URDF's own
    forward kinematics when the arm is built (ValueError when they are not the same arm), because the viewer draws
    the URDF at the joints this class returns."""

    joint_names: tuple[str, ...] = UR5E_JOINT_NAMES

    def __init__(self, scene: CollisionScene | None = None, *, urdf: str | Path = UR5E_URDF,
                 base_pose: Pose = Pose(), probe_offset_xyz_m: Sequence[float] = (0.0, 0.0, PROBE_LENGTH_M),
                 probe_radius_m: float = PROBE_RADIUS_M, link_margin_m: float = LINK_MARGIN_M) -> None:
        from robot_reach.robots import ur5e as closed_form_ur5e  # noqa: PLC0415  (see the module docstring)
        from robot_reach.urdf import arm_from_urdf  # noqa: PLC0415

        self._urdf = Path(urdf)
        self._base_pose = base_pose
        self._probe_offset = tuple(float(value) for value in probe_offset_xyz_m)
        if len(self._probe_offset) != 3:
            raise ValueError(f"Ur5eProbeArm: probe_offset_xyz_m needs 3 numbers, got {len(self._probe_offset)}")
        self._probe_radius = float(probe_radius_m)
        self._link_margin = float(link_margin_m)
        if not self._probe_radius > 0.0 or not self._link_margin >= 0.0:
            raise ValueError("Ur5eProbeArm: probe_radius_m must be > 0 and link_margin_m >= 0")

        probe_in_tool = np.eye(4)
        probe_in_tool[:3, 3] = self._probe_offset
        tool_in_probe = np.linalg.inv(probe_in_tool)
        self._tool_in_probe = tool_in_probe
        closed_form = closed_form_ur5e()

        def every_branch(probe_frames: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
            """robot_reach's Arm contract: probe frames (N, 4, 4) in base_link -> (joints (N, 8, 6), code (N, 8))."""
            return closed_form.ik(_DH_FROM_BASE_LINK @ probe_frames @ tool_in_probe)

        # the URDF arm: FK, joint limits and collision meshes from the URDF, the probe as its tool offset, and the
        # UR5e's closed form as its IK
        self._arm = arm_from_urdf(self._urdf, TOOL_LINK, tool_offset=probe_in_tool, meshes=True, ik=every_branch,
                                  name="UR5e + probe")
        if tuple(self._arm.joint_names) != self.joint_names:
            raise ValueError(f"{self._urdf}: its joints to {TOOL_LINK} are {self._arm.joint_names}, "
                             f"not the UR5e's {self.joint_names}")
        self._lower = np.asarray(self._arm.lower, float)
        self._upper = np.asarray(self._arm.upper, float)
        self._scene_from_base = base_pose.to_matrix()
        self._base_from_scene = np.linalg.inv(self._scene_from_base)
        self._check_closed_form_is_this_urdf(closed_form, probe_in_tool)
        self._roll_is_wrist_3 = self._last_joint_only_rolls_the_probe()
        self._clouds, self._cloud_meshes = self._link_clouds()
        self._keep_outs = () if scene is None else _keep_outs(scene)

    # ── forward ────────────────────────────────────────────────────────────────────────────────────────────────────

    def tool_position(self, joints: Sequence[float]) -> tuple[float, float, float]:
        """The probe-sphere centre in the scene frame for `joints` (rad, in `joint_names` order): forward kinematics
        of the URDF, the base pose and the probe offset. This is the function rederive_contacts takes."""
        centre = (self._scene_from_base @ self._arm.fk(self._row(joints))[0])[:3, 3]
        return float(centre[0]), float(centre[1]), float(centre[2])

    def tool_positions(self, joints: np.ndarray) -> np.ndarray:
        """tool_position for many postures at once: (N, 6) rad in `joint_names` order -> (N, 3) ball centres in the
        scene frame. WHY: robot_probe.trace asks it for every control-rate sample of a run (260 000 for the demo)."""
        rows = np.asarray(joints, float).reshape(-1, len(self.joint_names))
        frames = self._scene_from_base @ self._arm.fk(rows)
        return np.asarray(frames[:, :3, 3], float)

    def branch(self, joints: Sequence[float]) -> str:
        """Which of the UR5e's 8 closed-form IK branches `joints` (rad, `joint_names` order) is on, as three signs:
        "S+ E+ W-" = shoulder, elbow, wrist. Elbow is the sign of the elbow joint (the two elbow solutions are +/- the
        same angle), wrist the sign of wrist 2 (the two wrist solutions likewise), shoulder the side of the wrist
        centre the shoulder pan puts the upper arm on (the two shoulder solutions are the pan +/- the same offset
        about the wrist centre's azimuth, in the UR's DH base); each angle wrapped to (-180, 180] deg first. For robot_probe's plan.describe(branch=arm).
        WHY signs and not "left / up / flip" words: the signs are exact and checkable against the closed form; a
        word's meaning depends on the posture of the joints before it."""
        q = np.asarray(joints, float).reshape(-1)
        flange = self._arm.fk(q.reshape(1, -1))[0] @ self._tool_in_probe          # tool0 in base_link
        wrist_centre = _DH_FROM_BASE_LINK @ (flange @ np.array([0.0, 0.0, -_UR5E_D6, 1.0]))
        offset = math.remainder(q[0] - math.atan2(wrist_centre[1], wrist_centre[0]) - math.pi / 2, 2.0 * math.pi)
        # WHY wrapped first: joints come as the whole turns nearest a seed, and q - 2 pi flips the sign of an angle
        elbow, wrist = (math.remainder(float(q[index]), 2.0 * math.pi) for index in (2, 4))
        signs = ("+" if offset >= 0.0 else "-", "+" if elbow >= 0.0 else "-", "+" if wrist >= 0.0 else "-")
        return f"S{signs[0]} E{signs[1]} W{signs[2]}"

    def view(self) -> RobotView:
        """This arm as a RobotView (URDF path, joint_names, base pose, tool link, probe offset and radius) for a
        ProbeSurfacesResult and the viewer."""
        return RobotView(urdf=str(self._urdf), joint_names=self.joint_names, base_pose=self._base_pose,
                         tool_link=TOOL_LINK, probe_offset_xyz_m=self._probe_offset,
                         probe_radius_m=self._probe_radius)

    # ── inverse ────────────────────────────────────────────────────────────────────────────────────────────────────

    def inverse_kinematics(self, xyz: Sequence[float], seed: Mapping[str, float] | None = None) -> Mapping[str, float]:
        """Joint angles (name -> rad) that put the probe-sphere centre at `xyz` (scene frame), nearest `seed` when
        one is given; the probe's direction is free. Raises when out of reach (touch_scene's protocol:
        RuntimeError). tool_position of the answer is `xyz` to within 1e-7 m.

        Reach only: joint limits are kept, the links are NOT checked against the scene. WHY: the planner asks this
        for the far end of a touch, which lies inside the nominal solid, and for the waypoints of a move.

        How: damped least squares on the position alone from the seed (then, when that fails, from the ready
        posture), so of the many postures that reach a point the answer is the one a small move from the seed
        finds."""
        target = self._in_base(xyz)
        starts = [np.asarray(READY_JOINTS)] if seed is None else [self._ordered(seed), np.asarray(READY_JOINTS)]
        for start in starts:
            joints = self._step_to(target, start)
            if joints is not None:
                return self._answer(joints)
        raise RuntimeError(f"out of reach\n{IKFailure.UNREACHABLE.value}: no posture of the UR5e inside its joint "
                           f"limits puts the probe at {_millimetres(xyz)}")

    def probe_joints(self, xyz: Sequence[float], approach: Sequence[float],
                     seed: Mapping[str, float] | None = None) -> Mapping[str, float]:
        """Joint angles (name -> rad) that put the probe-sphere centre at `xyz` with the probe held along `approach`
        (the tool's +Z along it), inside the joint limits, with every link clear of `scene`; nearest `seed` when one
        is given. Raises RuntimeError saying which of these could not be met (out of reach, or the links meet
        "<element>"), so the planner can skip the point with the reason. tool_position of the answer is `xyz` to
        within 1e-7 m.

        The error's FIRST line is the cause in the same words every time ("out of reach", "outside the joint
        limits", "the links meet belt"), so a planner that counts skips by reason gets one line per cause; the point
        and the count of solutions each mask refused follow on the second line."""
        reference = np.asarray(READY_JOINTS) if seed is None else self._ordered(seed)
        candidates, refused = self._candidates(xyz, approach, reference)
        met: list[str] = []
        for joints in candidates[np.argsort(np.linalg.norm(candidates - reference, axis=1), kind="stable")]:
            element = self._links_meet(joints)
            if not element:
                return self._answer(joints)
            met.append(element)
        where = f"the probe at {_millimetres(xyz)} along {tuple(round(float(v), 3) for v in approach)}"
        if met:
            # WHY the nearest solution's obstacle names the cause: it is what stands in the way of the posture the
            # arm would have used; the far branches (elbow down, through the floor) are refused by whatever is big
            counts = ", ".join(f"{met.count(element)} meet {element}" for element in dict.fromkeys(met))
            raise RuntimeError(f"the links meet {met[0]}\n{IKFailure.SCENE_COLLISION.value}: {where}: of "
                               f"{len(met)} joint solutions, nearest first, {counts}")
        if refused:
            raise RuntimeError(f"outside the joint limits\n{IKFailure.JOINT_LIMITS.value}: {where}: {refused} joint "
                               f"solutions, none inside the limits")
        raise RuntimeError(f"out of reach\n{IKFailure.UNREACHABLE.value}: {where}: no joint solution at any roll "
                           f"about the probe")

    def solutions(self, xyz: Sequence[float], approach: Sequence[float],
                  seed: Mapping[str, float] | None = None) -> tuple[np.ndarray, tuple[str, ...]]:
        """EVERY joint solution for the probe at `xyz` along `approach`, with what masks each: ((K, 6) angles in
        `joint_names` order, K words). A word is "" for a valid solution, else "scene_collision: <element>"
        (robot_msgs IKFailure's names). Solutions outside the joint limits, and targets out of reach, are not in
        the list (K may be 0). Joint angles are the whole turns nearest `seed` (the ready posture without one), and
        the solutions come nearest first: `probe_joints` is the first one whose word is "".

        WHY this is public (Zach, 2026-12-01: IK returns every branch; validity is a mask afterwards): a viewer or a
        planner can show WHY a touch has no posture, and pick by another rule than nearest."""
        reference = np.asarray(READY_JOINTS) if seed is None else self._ordered(seed)
        candidates, _ = self._candidates(xyz, approach, reference)
        candidates = candidates[np.argsort(np.linalg.norm(candidates - reference, axis=1), kind="stable")]
        words = []
        for joints in candidates:
            element = self._links_meet(joints)
            words.append(f"{IKFailure.SCENE_COLLISION.value}: {element}" if element else "")
        return candidates, tuple(words)

    # ── the pieces ─────────────────────────────────────────────────────────────────────────────────────────────────

    def _candidates(self, xyz: Sequence[float], approach: Sequence[float], reference: np.ndarray,
                    ) -> tuple[np.ndarray, int]:
        """Every joint solution that puts the ball at `xyz` with the stylus along `approach`, inside the joint
        limits and true to the URDF's forward kinematics: ((K, 6), how many more the joint limits refused)."""
        target = self._in_base(xyz)
        along = self._base_from_scene[:3, :3] @ _unit(approach, "approach")
        # a frame per roll: z along the approach, x swept round it
        across = np.cross(along, np.eye(3)[int(np.argmin(np.abs(along)))])
        across /= np.linalg.norm(across)
        rolls = np.zeros(1) if self._roll_is_wrist_3 else np.radians(np.arange(0.0, 360.0, ROLL_STEP_DEG))
        x_axes = np.cos(rolls)[:, None] * across + np.sin(rolls)[:, None] * np.cross(along, across)
        frames = np.tile(np.eye(4), (len(rolls), 1, 1))
        frames[:, :3, 0], frames[:, :3, 1], frames[:, :3, 2] = x_axes, np.cross(along, x_axes), along
        frames[:, :3, 3] = target

        from robot_reach.codes import Code  # noqa: PLC0415

        joints, code = self._arm.inverse(frames)
        found = joints[code == Code.OK]
        if not len(found):
            return np.zeros((0, len(self.joint_names))), 0
        if self._roll_is_wrist_3:
            found[:, -1] = reference[-1]          # free: any angle of wrist 3 leaves the ball and the stylus in place
        found, inside = _nearest_turns(found, reference, self._lower, self._upper)
        kept = found[inside]
        # the solver's word is not enough: the URDF's own FK must put the ball on the target, along the approach
        reached = self._arm.fk(kept)
        true = ((np.linalg.norm(reached[:, :3, 3] - target, axis=1) < _ON_TARGET_M)
                & (reached[:, :3, 2] @ along > 1.0 - 1e-9))
        return kept[true], int(np.count_nonzero(~inside))

    def _links_meet(self, joints: np.ndarray) -> str:
        """The scene element some link comes within `link_margin_m` of at `joints`, or "" when every link is clear
        (the module docstring says what a link is here)."""
        if not self._keep_outs:
            return ""
        row = joints[None, :]
        frames = [self._arm.mesh_poses(row)[0, index] for index in self._cloud_meshes]
        frames.append(self._arm.fk(row)[0])                                    # the stylus, in the probe's frame
        frames = self._scene_from_base @ np.asarray(frames)
        centres = np.array([frame[:3, :3] @ cloud.centre + frame[:3, 3]
                            for cloud, frame in zip(self._clouds, frames, strict=True)])
        reach = np.array([cloud.radius_m + cloud.thickness_m for cloud in self._clouds]) + self._link_margin
        for keep_out in self._keep_outs:
            # first the ball that holds each link: most links are nowhere near most of the scene
            for index in np.flatnonzero(keep_out.within(centres, reach)):
                cloud, frame = self._clouds[index], frames[index]
                points = cloud.points @ frame[:3, :3].T + frame[:3, 3]
                if keep_out.within(points, cloud.thickness_m + self._link_margin).any():
                    return keep_out.element
        return ""

    def _link_clouds(self) -> tuple[tuple[_LinkCloud, ...], tuple[int, ...]]:
        """The moving links' collision meshes as point clouds (and which of the arm's meshes each is), with the
        stylus last. A link that does not move with the joints (the base) is left out: nothing can be done about it."""
        elsewhere = np.asarray(READY_JOINTS)[None, :] + 1.0
        moves = np.abs(self._arm.mesh_poses(np.zeros((1, 6)))[0] - self._arm.mesh_poses(elsewhere)[0]).max(axis=(1, 2))
        clouds, meshes = [], []
        for index in self._arm.surface_parts():
            if moves[index] > 1e-9:
                mesh = self._arm.meshes[index]
                clouds.append(_cloud(mesh.part, _surface_points(mesh.vertices, mesh.faces, LINK_SAMPLE_M)))
                meshes.append(index)
        if not clouds:
            raise ValueError(f"{self._urdf}: no collision mesh could be read, so the links cannot be kept clear of "
                             f"the scene ({self._arm.meta.get('mesh_note', '')})")
        # the stylus in the PROBE's frame: from tool0's origin (minus the offset) toward the ball, stopping
        # 2 x link_margin short of the ball's centre: nearer than that it is meant to be at the surface (the ball
        # rests on a face that may itself be a margin nearer than the scene says)
        offset = np.asarray(self._probe_offset)
        length = float(np.linalg.norm(offset))
        checked = length - 2.0 * self._link_margin
        if checked > 0.0:
            fractions = np.linspace(0.0, checked / length, max(int(math.ceil(checked / LINK_SAMPLE_M)), 1) + 1)
            clouds.append(_cloud("probe stylus", (fractions[:, None] - 1.0) * offset, self._probe_radius))
        else:
            clouds.append(_cloud("probe stylus", -offset[None, :], 0.0))       # too short to check: tool0's origin
        return tuple(clouds), tuple(meshes)

    def _step_to(self, target: np.ndarray, start: np.ndarray) -> np.ndarray | None:
        """Damped least squares on the ball's position from `start`: the joints that reach `target` (base frame),
        or None when the steps stop getting nearer (out of reach from here)."""
        joints = np.clip(start, self._lower, self._upper)
        best = math.inf
        for step in range(200):
            error = target - self._arm.fk(joints[None, :])[0, :3, 3]
            distance = float(np.linalg.norm(error))
            if distance < _ON_TARGET_M / 100:
                return joints
            if step % 10 == 0:
                # WHY stop on a stall (robot_reach's numeric IK does the same): a point out of reach is crept
                # toward for ever; ten steps that did not cut the error by a tenth are not going to arrive
                if distance > 0.9 * best:
                    return None
                best = distance
            jacobian = self._arm.jacobian(joints[None, :])[0, :3]
            move = jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + 1e-10 * np.eye(3), error)
            move *= min(1.0, 0.3 / max(float(np.max(np.abs(move))), 1e-300))    # at most 0.3 rad a step
            joints = np.clip(joints + move, self._lower, self._upper)
        return None

    def _check_closed_form_is_this_urdf(self, closed_form: Any, probe_in_tool: np.ndarray) -> None:
        """The joints this class returns come from the UR5e's closed form and are drawn on the URDF: at a spread of
        postures the two must put the probe in the same place."""
        postures = np.random.default_rng(0).uniform(self._lower, self._upper, (32, len(self.joint_names)))
        by_urdf = self._arm.fk(postures)
        by_closed_form = _DH_FROM_BASE_LINK @ closed_form.fk(postures) @ probe_in_tool
        apart = float(np.abs(by_urdf - by_closed_form).max())
        if not apart < _AGREEMENT_M:
            raise ValueError(f"{self._urdf} is not the nominal UR5e: its forward kinematics and the UR5e's closed "
                             f"form put the probe {apart * 1e3:.4f} mm apart, so the closed-form IK cannot serve it")

    def _last_joint_only_rolls_the_probe(self) -> bool:
        """Does turning the last joint leave the ball's centre and the stylus's direction where they are (the ball is
        on that joint's axis and the stylus along it)? Measured on the arm's own forward kinematics."""
        postures = np.random.default_rng(1).uniform(self._lower, self._upper, (8, len(self.joint_names)))
        turned = postures.copy()
        turned[:, -1] += 1.0
        here, there = self._arm.fk(postures), self._arm.fk(turned)
        return bool(np.abs(here[:, :3, 2:] - there[:, :3, 2:]).max() < _AGREEMENT_M)

    def _in_base(self, xyz: Sequence[float]) -> np.ndarray:
        point = np.asarray(xyz, float).reshape(3)
        return self._base_from_scene[:3, :3] @ point + self._base_from_scene[:3, 3]

    def _row(self, joints: Sequence[float]) -> np.ndarray:
        row = np.asarray(joints, float).reshape(1, -1)
        if row.shape[1] != len(self.joint_names):
            raise ValueError(f"Ur5eProbeArm: {len(self.joint_names)} joint angles needed "
                             f"({', '.join(self.joint_names)}), got {row.shape[1]}")
        return row

    def _ordered(self, seed: Mapping[str, float]) -> np.ndarray:
        missing = [name for name in self.joint_names if name not in seed]
        if missing:
            raise ValueError(f"Ur5eProbeArm: the seed has no angle for {missing}")
        return np.array([float(seed[name]) for name in self.joint_names])

    def _answer(self, joints: np.ndarray) -> dict[str, float]:
        return {name: float(angle) for name, angle in zip(self.joint_names, joints, strict=True)}


def _millimetres(xyz: Sequence[float]) -> str:
    """A point as a person reads it: millimetres (code and data stay metres)."""
    return "(" + ", ".join(f"{float(value) * 1e3:.1f}" for value in xyz) + ") mm"
