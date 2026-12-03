"""The kinematic probe world: run a probe plan against a HIDDEN true scene with geometry alone, milliseconds per touch.

    contacts = simulate_probe_plan(plan, true_scene, robot=arm, noise_m=5e-5, seed=1)
    execute = geometric_executor(true_scene, robot=arm)          # a Callable[[ProbeSurfacesPlan], ProbeContacts]
    travel, element = sphere_cast(scene, start_xyz_m, direction, radius_m, max_travel_m)

WHY a geometric world beside the MuJoCo contact twin (robot_skills tests/probe_surfaces_sim.py): the twin answers
"does the guarded press find the surface" at ~16 s of simulated time per touch; the questions the plan and the fit
ask (does 32 taps beat 3, which DOF does this layout see, does the fit recover a hidden pose) need hundreds of touches
and only the geometry. Both are executors behind the same seam: any Callable[[ProbeSurfacesPlan], ProbeContacts].

WHY a hidden truth (feedback_sim_ground_truth_first): the plan is made on the NOMINAL scene; the probe meets the TRUE
one, which the planner and the fit never see. A fit that recovers what it never saw, under noise, is the proof.

The probe is a sphere. A contact is the sphere's CENTRE when it first touches: one probe radius off the surface along
the surface's own normal there (not along the approach), so a tilted face, an edge and a corner are all met as a real
ball would meet them.

How the cast is computed: sphere tracing on exact signed distance functions. Each convex solid (box, cylinder,
sphere, plane half-space) has a closed-form signed distance d(p) (negative inside); the ball touches it when
d(centre) = radius. Stepping the centre forward by the smallest gap over every solid can never pass through a
surface (no solid is nearer than that gap), so the march converges on the FIRST contact along the line from below.
WHY this over per-shape analytic ray tests: one 5-line distance per shape kind covers faces, rounded edges, rounded
corners, cylinder rims and caps alike, exact to the march's tolerance, where analytic tests need a case per feature.

Layer note: sim/ may import fit/ and nothing to its right. The ProbeContacts this returns is robot_skills' type,
imported inside the function (as sim2real.twin reaches robot_skills), so importing sim2real.sim never loads it. The
plan and the robot are duck-typed: this module reads their attributes and never their types.
"""

from __future__ import annotations

import math
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass
from typing import Any

import numpy as np

from robot_msgs.manipulation.collision_scene import CollisionScene
from robot_msgs.shape import Plane, SolidPrimitive

__all__ = ["EXECUTOR", "geometric_executor", "simulate_probe_plan", "sphere_cast"]

EXECUTOR = "geometric"

# The march stops when the ball is this close to a surface. WHY 1e-12 m and not the contract's 1e-9 m: the travel
# error at the stop is the gap divided by the cosine between the cast line and the surface normal, so a picometre gap
# keeps an oblique cast (and the 1e-7 m closed-form tests) well inside a nanometre, and costs one or two extra steps.
CONTACT_GAP_M = 1e-12
# A cast that has not converged after this many steps is grazing a surface (each step is as long as the remaining
# gap, so a ball sliding past a rim takes ever shorter ones). It touches when the gap left is below GRAZE_GAP_M (a
# tangent touch), and misses otherwise: the line passes the surface by more than 10 nm. (An exact tangent to a
# 60 mm radius is still ~1 nm off after 10 000 steps, since the gap there shrinks as 1/steps²; its travel is then a
# few micrometres short along the line, while the ball is within GRAZE_GAP_M of touching.)
MAX_STEPS = 10_000
GRAZE_GAP_M = 1e-8
# Swipe stations: a station within this distance past the end of the nominal line still counts (float spacing).
STATION_SLACK_M = 1e-9
# a contact the arm could only reach by changing IK branch on the way (the robot copy's own words for a refusal)
BRANCH_CHANGE = "the arm would have to change IK branch mid-move"
# postures looked at between two answers to see the probe go straight: a branch change swings it decimetres away
CONTINUITY_SAMPLES = 16

_BOX, _CYLINDER, _SPHERE, _PLANE = "box", "cylinder", "sphere", "plane"
_SOLID_KINDS = {SolidPrimitive.BOX: _BOX, SolidPrimitive.CYLINDER: _CYLINDER, SolidPrimitive.SPHERE: _SPHERE}


# ── the solids a ball can meet ─────────────────────────────────────────────────────────────────────────────────────


@dataclass(frozen=True)
class _Solid:
    """One convex shape of one element, ready to measure: its kind, its dimensions and the transform from the scene
    frame into the shape's own frame. `reach_m` is how far its surface can be from its own origin (inf: a plane)."""

    element: str
    kind: str
    dimensions: tuple[float, ...]       # box: x y z extents; cylinder: height, radius; sphere: radius; plane: a b c d
    to_local_rotation: np.ndarray       # (3, 3) scene -> shape
    to_local_offset: np.ndarray         # (3,)
    origin_xyz_m: np.ndarray            # the shape's origin in the scene frame
    reach_m: float

    def signed_distance(self, point: np.ndarray) -> float:
        """Distance from `point` (scene frame) to this solid's surface: positive outside, negative inside. Exact."""
        local = self.to_local_rotation @ point + self.to_local_offset
        if self.kind == _BOX:
            return _box_distance(local, self.dimensions)
        if self.kind == _CYLINDER:
            return _cylinder_distance(local, *self.dimensions)
        if self.kind == _SPHERE:
            return float(np.linalg.norm(local)) - self.dimensions[0]
        return _plane_distance(local, self.dimensions)


def _box_distance(local: np.ndarray, extents: Sequence[float]) -> float:
    """Exact signed distance to a box centred on the origin: outside, the distance to its nearest face, edge or
    corner (so a ball meets the box rounded by its radius, never a bigger sharp box); inside, minus the depth."""
    beyond = np.abs(local) - 0.5 * np.asarray(extents, float)
    return float(np.linalg.norm(np.maximum(beyond, 0.0))) + min(float(np.max(beyond)), 0.0)


def _cylinder_distance(local: np.ndarray, height_m: float, radius_m: float) -> float:
    """Exact signed distance to a cylinder along z centred on the origin: its side, its caps and the rims between."""
    beyond = np.array([math.hypot(local[0], local[1]) - radius_m, abs(local[2]) - 0.5 * height_m])
    return float(np.linalg.norm(np.maximum(beyond, 0.0))) + min(float(np.max(beyond)), 0.0)


def _plane_distance(local: np.ndarray, coefficients: Sequence[float]) -> float:
    """Signed distance above a plane half-space (solid on the side opposite its normal, CollisionScene's rule)."""
    normal = np.asarray(coefficients[:3], float)
    return float((normal @ local + coefficients[3]) / np.linalg.norm(normal))


def _reach_m(kind: str, dimensions: Sequence[float]) -> float:
    """The radius of the smallest ball about a solid's own origin that holds the whole solid."""
    if kind == _BOX:
        return 0.5 * float(np.linalg.norm(dimensions))
    if kind == _CYLINDER:
        height, radius = dimensions
        return math.hypot(0.5 * height, radius)
    return float(dimensions[0])


def _solids_of(scene: CollisionScene) -> tuple[_Solid, ...]:
    """Every shape of every element that a ball can be cast against, in the scene frame (element pose @ shape pose).
    Meshes, cones and prisms are left out (no closed-form distance here yet); an element's margin is a planner's
    padding, not a surface, and is not part of any shape."""
    solids = []
    for element in scene.elements:
        for shape, frame in element.shapes():
            rotation, origin = frame[:3, :3], frame[:3, 3]
            if isinstance(shape, Plane):
                kind, dimensions, reach = _PLANE, tuple(float(c) for c in shape.coef), math.inf
            elif isinstance(shape, SolidPrimitive) and shape.type in _SOLID_KINDS:
                kind, dimensions = _SOLID_KINDS[shape.type], tuple(float(d) for d in shape.dimensions)
                reach = _reach_m(kind, dimensions)
            else:
                continue
            solids.append(_Solid(element.id, kind, dimensions, rotation.T, -(rotation.T @ origin), origin.copy(),
                                 reach))
    return tuple(solids)


def _could_meet(solid: _Solid, start: np.ndarray, unit: np.ndarray, length_m: float, radius_m: float) -> bool:
    """Whether a ball swept from `start` along `unit` for `length_m` can come within reach of `solid` at all: the
    solid lies inside a ball of `reach_m` about its origin, so a sweep that stays farther than reach + radius from
    that origin never touches it. A cheap, exact cull (never drops a solid the march could meet)."""
    if not math.isfinite(solid.reach_m):
        return True
    along = float(np.clip((solid.origin_xyz_m - start) @ unit, 0.0, length_m))
    nearest = float(np.linalg.norm(start + unit * along - solid.origin_xyz_m))
    return nearest <= solid.reach_m + radius_m + GRAZE_GAP_M


# ── the cast ───────────────────────────────────────────────────────────────────────────────────────────────────────


def sphere_cast(scene: CollisionScene, start_xyz_m: Sequence[float], direction: Sequence[float], radius_m: float,
                max_travel_m: float) -> tuple[float, str] | None:
    """How far a sphere of `radius_m` starting at `start_xyz_m` travels along `direction` before it touches an element
    of `scene` (boxes, cylinders, spheres, plane half-spaces): (travel_m, element id), or None when it meets nothing
    within `max_travel_m`. A start already in contact returns travel 0.

    - `direction` is any non-zero vector; it is normalised, and travel is in metres along it. A zero direction
      raises ValueError.
    - The sphere touches a solid when its centre is `radius_m` from the solid's surface: exact for faces, edges and
      corners (a box is met as the box rounded by the radius, never as a bigger sharp box), for a cylinder's side,
      caps and rims, and for a sphere. Answers agree with the closed form to 1e-7 m.
    - A Plane element is a half-space, solid on the side opposite its normal (CollisionScene's rule): the sphere
      touches it when its centre is `radius_m` above the plane.
    - Every shape of every element is cast against, in the scene frame (element pose @ shape pose); the nearest
      contact wins and its element's id is returned. Meshes, cones and prisms are not cast against (yet).
    - An element's `margin` is a planner's padding, not a surface: it is ignored here.
    - Contact exactly at `max_travel_m` counts; beyond it is a miss."""
    return _cast(_solids_of(scene), start_xyz_m, direction, radius_m, max_travel_m)


def _cast(all_solids: Sequence[_Solid], start_xyz_m: Sequence[float], direction: Sequence[float], radius_m: float,
          max_travel_m: float) -> tuple[float, str] | None:
    """sphere_cast on solids already read out of a scene (a plan's run reads its true scene once)."""
    start = np.asarray(start_xyz_m, float).reshape(3)
    heading = np.asarray(direction, float).reshape(3)
    length = float(np.linalg.norm(heading))
    if not (length > 0.0 and math.isfinite(length)):
        raise ValueError(f"sphere_cast needs a non-zero finite direction, got {tuple(direction)!r}")
    if not (radius_m >= 0.0 and math.isfinite(radius_m)):
        raise ValueError(f"sphere_cast needs a finite radius >= 0 m, got {radius_m!r}")
    if not (max_travel_m >= 0.0 and math.isfinite(max_travel_m)):
        raise ValueError(f"sphere_cast needs a finite max_travel_m >= 0 m, got {max_travel_m!r}")
    unit = heading / length
    solids = [solid for solid in all_solids if _could_meet(solid, start, unit, max_travel_m, radius_m)]
    if not solids:
        return None

    travel = 0.0
    for _ in range(MAX_STEPS):
        centre = start + unit * travel
        gap, element = min(((solid.signed_distance(centre) - radius_m, solid.element) for solid in solids),
                           key=lambda pair: pair[0])
        if gap <= CONTACT_GAP_M:
            return travel, element
        # no solid is nearer than `gap`, so the ball moves that far without touching anything
        travel += gap
        if travel > max_travel_m + CONTACT_GAP_M:
            return None
    return (travel, element) if gap <= GRAZE_GAP_M else None


# ── running a plan ─────────────────────────────────────────────────────────────────────────────────────────────────


@dataclass(frozen=True)
class _Press:
    """One guarded press as the world answered it: where the ball started, the unit direction it moved and, when it
    met something, the (noisy) travel and centre at contact."""

    start: np.ndarray
    approach: np.ndarray
    travel_m: float | None
    centre: np.ndarray | None

    @property
    def met(self) -> bool:
        return self.travel_m is not None


def _press(true_solids: Sequence[_Solid], start: Sequence[float], approach: Sequence[float], radius_m: float,
           max_travel_m: float, rng: np.random.Generator, noise_m: float) -> _Press:
    """Cast the ball and read the contact the way a sensor would: the travel plus one N(0, noise_m) draw, along the
    approach only. A miss draws nothing, so the noise stream is one draw per contact in run order."""
    begin = np.asarray(start, float)
    heading = np.asarray(approach, float)
    heading = heading / np.linalg.norm(heading)
    hit = _cast(true_solids, begin, heading, radius_m, max_travel_m)
    if hit is None:
        return _Press(begin, heading, None, None)
    travel = hit[0] + float(rng.standard_normal()) * noise_m
    return _Press(begin, heading, travel, begin + heading * travel)


class _ArmReader:
    """The caller's robot copy, asked for the joint angles at each contact.

    Prefers `probe_joints(xyz, approach, seed=...)` (holds the probe along the approach) over
    `inverse_kinematics(xyz, seed=...)`. A tap's answer is seeded with the joints the plan gave its start (the arm
    reaches the contact by one short straight move from there); anything else (a swipe's station, a tap planned
    without joints) with the previous contact's, as a real arm moves from one touch to the next. Joint order is the
    plan's `joint_names`, else the first answer's own order.

    It keeps the previous answer between calls (the seed); it is private to one simulate_probe_plan call."""

    def __init__(self, robot: Any, joint_names: Sequence[str], tolerance_m: float) -> None:
        self._robot = robot
        self.tolerance_m = float(tolerance_m)
        self.joint_names: tuple[str, ...] = tuple(joint_names)
        self._previous: Mapping[str, float] | None = None

    def joints_at(self, centre: np.ndarray, approach: np.ndarray, planned: Sequence[float] | None = None,
                  continuing: bool = False) -> tuple[float, ...]:
        """Joint angles that put the probe centre at `centre`, in `joint_names` order, nearest `planned` (the
        joints the plan gave the move's start, in `joint_names` order) when given, else the previous answer. Raises
        what the copy raises when it cannot reach (the caller turns that into `failed`).

        The move must be one the arm can make in contact: from `planned` (a tap's start), or from the previous
        answer when `continuing` (the next station of the same slide), the probe has to go straight to `centre`.
        When the copy can say where the probe is (`tool_position`), a posture it would only reach by changing IK
        branch on the way raises RuntimeError("the arm would have to change IK branch mid-move").

        WHY the planned start wins over the previous contact: a robot copy that returns every IK branch picks the
        one nearest its seed, and a 6-DOF arm usually has several valid ones. Seeded only from the last contact,
        the answer at a tap's contact can sit on another branch than the start the plan chose (a wrist flipped half
        a turn), which no 30 mm guarded move can do."""
        xyz = tuple(float(v) for v in centre)
        seed = self._previous
        if planned is not None and self.joint_names and len(planned) == len(self.joint_names):
            seed = dict(zip(self.joint_names, (float(angle) for angle in planned), strict=True))
        if hasattr(self._robot, "probe_joints"):
            answer = self._robot.probe_joints(xyz, tuple(float(v) for v in approach), seed=seed)
        else:
            answer = self._robot.inverse_kinematics(xyz, seed=seed)
        answer = dict(answer)
        if not self.joint_names:
            self.joint_names = tuple(answer)
        ordered = tuple(float(answer[name]) for name in self.joint_names)    # a missing joint is the copy's bug: raise
        moved_from = seed if (planned is not None or continuing) else None
        if moved_from is not None and not self._moves_straight(moved_from, answer):
            raise RuntimeError(BRANCH_CHANGE)
        self._previous = answer
        return ordered

    def _moves_straight(self, from_joints: Mapping[str, float], to_joints: Mapping[str, float]) -> bool:
        """Does moving every joint linearly between the two postures keep the probe within its radius of the straight
        line between them (sampled at CONTINUITY_SAMPLES)? True when the copy has no `tool_position` (it cannot be
        told). The rule robot_skills' planner holds a plan to (probe_surfaces._reach.moves_straight), so what the
        plan accepts, the executor can run."""
        tool_position = getattr(self._robot, "tool_position", None)
        names = tuple(getattr(self._robot, "joint_names", ()) or ())
        if tool_position is None or not names or any(name not in from_joints or name not in to_joints
                                                     for name in names):
            return True
        begin = np.array([float(from_joints[name]) for name in names])
        end = np.array([float(to_joints[name]) for name in names])
        first, last = np.asarray(tool_position(begin), float), np.asarray(tool_position(end), float)
        chord = last - first
        length_sq = float(chord @ chord)
        for fraction in np.linspace(0.0, 1.0, CONTINUITY_SAMPLES + 1)[1:-1]:
            here = np.asarray(tool_position(begin + (end - begin) * fraction), float)
            along = 0.0 if length_sq == 0.0 else float(np.clip((here - first) @ chord / length_sq, 0.0, 1.0))
            if float(np.linalg.norm(here - (first + along * chord))) > self.tolerance_m:
                return False
        return True


def _unreachable(error: Exception) -> str:
    return f"unreachable: {error}" if str(error) else f"unreachable: {type(error).__name__}"


def simulate_probe_plan(plan: Any, true_scene: CollisionScene, *, robot: Any = None, noise_m: float = 0.0,
                        seed: int = 0, kinematics: str = "nominal") -> Any:
    """Run `plan` (a robot_skills ProbeSurfacesPlan) against the HIDDEN true scene; returns a ProbeContacts.

    Taps and swipes run in `plan.order`.

    Each tap: sphere_cast(true_scene, tap.start_xyz_m, tap.approach, plan.probe_radius_m, plan.max_travel_m).
    - met something: one ProbeContact named for the tap, how "tap", with
      center_xyz_m = start + approach × (travel + N(0, noise_m)) and travel_m that same noisy travel; samples 1;
      sigma_m = noise_m (None when noise_m is 0).
    - met nothing: the tap's name goes in `missed`.
    Either way a FreeSegment is recorded for the space the probe swept (touch_scene's kinds): start -> the contact
    centre ("approach"), or start -> start + approach × max_travel_m ("miss").

    Each swipe: stations every `spacing_m` along the nominal line from start_xyz_m toward end_xyz_m (station 0 at the
    start; the last one at or before the end, a station within a nanometre of the end counting). At each station the
    probe is lowered along −normal onto the true surface: sphere_cast from
    station + normal × (plan.standoff_m + plan.probe_radius_m) along −normal for at most plan.max_travel_m. Station k
    that meets something gives a contact named "<swipe name>/<k>", how "follow", approach −normal, with the same
    noise rule. The swipe ENDS where the surface does: at the first station that meets
    nothing, and later stations are not tried. A swipe whose first station meets nothing is named in `failed`
    ("no contact"). Each station's lowering leaves a FreeSegment named "<swipe name>/<k>" like a tap's.

    The contact is recorded on the PLANNED surface (the tap's or swipe's surface, element and face), whatever element
    the sphere really met: a real runner does not know what it hit.

    Noise is one numpy Generator seeded with `seed`, drawn once per contact in run order: the same plan, scene, noise
    and seed give equal contacts; `noise_m = 0` is exact.

    `robot` (the planner's duck type: `inverse_kinematics(xyz, seed=None) -> Mapping[str, float]`, and
    `probe_joints(xyz, approach, seed=None)` preferred when the copy has it) fills `joints` at every contact, for the
    contact centre, ordered as `plan.joint_names` (the mapping's own order when the plan has none), and
    ProbeContacts.joint_names with that order. A tap's ask is seeded with the joints the plan gave its start (when
    it has them), every other ask with the previous contact's joints. A contact the
    robot cannot reach is named in `failed` ("unreachable: <why>") and not recorded; a swipe ends at such a station
    (a slide in contact cannot skip a stretch of its line). Without a robot, joints are None.

    executor = EXECUTOR ("geometric"); `kinematics` and plan.frame_id are passed through. Pure: neither `plan` nor
    `true_scene` is changed."""
    # inside the function: sim/ never loads robot_skills at import (tests/test_layers.py)
    from robot_skills.skills.calibrate.probe_surfaces import ProbeContact, ProbeContacts
    from robot_skills.skills.calibrate.touch_scene import FreeSegment

    if not (noise_m >= 0.0 and math.isfinite(noise_m)):
        raise ValueError(f"simulate_probe_plan needs a finite noise_m >= 0 m, got {noise_m!r}")
    radius = float(plan.probe_radius_m)
    max_travel = float(plan.max_travel_m)
    lift = float(plan.standoff_m) + radius
    true_solids = _solids_of(true_scene)     # every element of the truth can stop the probe, not only the planned one
    rng = np.random.default_rng(seed)
    arm = _ArmReader(robot, plan.joint_names, radius) if robot is not None else None
    taps = {tap.name: tap for tap in plan.taps}
    swipes = {swipe.name: swipe for swipe in plan.swipes}

    contacts: list[Any] = []
    missed: list[str] = []
    failed: dict[str, str] = {}
    free: list[Any] = []

    def sweep(name: str, press: _Press) -> None:
        """The space a press swept without contact: to the contact centre, or its whole travel on a miss."""
        end = press.centre if press.met else press.start + press.approach * max_travel
        free.append(FreeSegment(name, _triple(press.start), _triple(end), radius, "approach" if press.met else "miss"))

    def record(name: str, planned: Any, how: str, press: _Press, continuing: bool = False) -> bool:
        """The contact on the PLANNED surface, with the arm's joints when there is an arm; False when the arm cannot
        reach it (then it is in `failed`, not in `contacts`)."""
        joints = None
        if arm is not None:
            try:
                joints = arm.joints_at(press.centre, press.approach, getattr(planned, "joints", None), continuing)
            except Exception as error:  # noqa: BLE001  (a copy's IK raises its own type, touch_scene's protocol)
                failed[name] = _unreachable(error)
                return False
        contacts.append(ProbeContact(
            name=name, surface=planned.surface, element=planned.element, face=planned.face, how=how,
            center_xyz_m=_triple(press.centre), approach=_triple(press.approach), probe_radius_m=radius,
            joints=joints, travel_m=press.travel_m, sigma_m=noise_m if noise_m > 0.0 else None, samples=1))
        sweep(name, press)
        return True

    for name in plan.order:
        if name in taps:
            tap = taps[name]
            press = _press(true_solids, tap.start_xyz_m, tap.approach, radius, max_travel, rng, noise_m)
            if press.met:
                record(name, tap, "tap", press)
            else:
                missed.append(name)
                sweep(name, press)
        elif name in swipes:
            swipe = swipes[name]
            normal = np.asarray(swipe.normal, float)
            normal = normal / np.linalg.norm(normal)
            for index, station in enumerate(_stations(swipe.start_xyz_m, swipe.end_xyz_m, swipe.spacing_m)):
                station_name = f"{name}/{index}"
                press = _press(true_solids, station + normal * lift, -normal, radius, max_travel, rng, noise_m)
                if not press.met:
                    sweep(station_name, press)
                    if index == 0:
                        failed[name] = "no contact"
                    break               # WHY: the slide ends where the surface does; it never jumps to what lies beyond
                if not record(station_name, swipe, "follow", press, continuing=index > 0):
                    break
        else:
            raise KeyError(f"plan.order names {name!r}, which is neither a tap nor a swipe of the plan")

    return ProbeContacts(contacts=tuple(contacts), missed=tuple(missed), failed=failed, free=tuple(free),
                         joint_names=arm.joint_names if arm is not None else (), kinematics=kinematics,
                         frame_id=plan.frame_id, executor=EXECUTOR)


def _stations(start_xyz_m: Sequence[float], end_xyz_m: Sequence[float], spacing_m: float) -> list[np.ndarray]:
    """Points every `spacing_m` along the line from start to end: the start first, the last at or before the end
    (one within STATION_SLACK_M past it counts). A line of no length is its start alone."""
    if not (spacing_m > 0.0 and math.isfinite(spacing_m)):
        raise ValueError(f"a swipe's spacing must be a finite length > 0 m, got {spacing_m!r}")
    start, end = np.asarray(start_xyz_m, float), np.asarray(end_xyz_m, float)
    length = float(np.linalg.norm(end - start))
    if length == 0.0:
        return [start]
    along = (end - start) / length
    count = int(math.floor((length + STATION_SLACK_M) / spacing_m)) + 1
    return [start + along * (spacing_m * index) for index in range(count)]


def _triple(vector: np.ndarray) -> tuple[float, float, float]:
    return float(vector[0]), float(vector[1]), float(vector[2])


def geometric_executor(true_scene: CollisionScene, *, robot: Any = None, noise_m: float = 5e-5,
                       seed: int = 0) -> Callable[[Any], Any]:
    """An executor for probe_surfaces: `execute(plan)` is simulate_probe_plan(plan, true_scene, robot=robot,
    noise_m=noise_m, seed=seed). The default noise is 0.05 mm per contact, the noise the acceptance gates are set at
    (tests/test_probe_surfaces_cell.py)."""

    def execute(plan: Any) -> Any:
        return simulate_probe_plan(plan, true_scene, robot=robot, noise_m=noise_m, seed=seed)

    return execute
