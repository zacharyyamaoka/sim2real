"""sim/probe_world: the kinematic probe world against closed-form answers.

ACCEPTANCE (frozen 2026-12-02 before the code; implementers never edit this file). Every expected number here comes
from this file's own closed-form geometry (a plane, a cylinder, a sphere, a box edge met by a ball), never from
sphere_cast or anything it calls. The plan is built by hand from robot_skills' dataclasses, so no planner runs.

    env -u VIRTUAL_ENV PYTHONPATH=<worktrees>/src:... sim2real/.venv/bin/python -m pytest -q tests/test_probe_world.py
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from robot_msgs.geometry import Pose
from robot_msgs.manipulation.collision_scene import CollisionElement, CollisionScene
from robot_msgs.shape import Plane, SolidPrimitive
from robot_skills.skills.calibrate.probe_surfaces import ProbeSurfacesPlan, ProbeSwipe, ProbeTap, Surface, Taps
from sim2real.sim.probe_world import geometric_executor, simulate_probe_plan, sphere_cast

R = 0.010                # probe radius
EXACT = 1e-7             # m: "agrees with the closed form"
DOWN = (0.0, 0.0, -1.0)


# ── scenes ─────────────────────────────────────────────────────────────────────────────────────────────────────────


def _solid(element_id: str, shape: SolidPrimitive, pose: Pose = Pose(), shape_pose: Pose = Pose()) -> CollisionElement:
    return CollisionElement(id=element_id, source="scene", pose=pose, primitives=(shape,), primitive_poses=(shape_pose,))


def _scene(*elements: CollisionElement) -> CollisionScene:
    return CollisionScene(name="probe-world-test", elements=tuple(elements))


TABLE_SIZE = (0.40, 0.30, 0.10)
TABLE_POSE = Pose.from_xyz_rpy(0.50, 0.10, -0.15, 0.0, 0.0, 0.0)       # its top is the plane z = -0.10


def _table(pose: Pose = TABLE_POSE) -> CollisionElement:
    return _solid("table", SolidPrimitive.box(*TABLE_SIZE), pose)


def _travel_to_plane(start, direction, point_on_plane, normal, radius) -> float:
    """Closed form: how far a ball's centre moves along `direction` until it is `radius` off a plane."""
    start, direction = np.asarray(start, float), np.asarray(direction, float)
    direction = direction / np.linalg.norm(direction)
    normal = np.asarray(normal, float)
    return float((radius - (start - np.asarray(point_on_plane, float)) @ normal) / (direction @ normal))


def _top_plane(pose: Pose, size=TABLE_SIZE) -> tuple[np.ndarray, np.ndarray]:
    """A box's +z face from its pose and size: (centre, outward normal)."""
    matrix = pose.to_matrix()
    normal = matrix[:3, 2]
    return matrix[:3, 3] + normal * size[2] / 2, normal


# ── sphere_cast ────────────────────────────────────────────────────────────────────────────────────────────────────


def test_an_empty_scene_meets_nothing():
    """With nothing in the scene a cast never reports a contact."""
    assert sphere_cast(CollisionScene.empty(), (0.5, 0.1, 0.05), DOWN, R, 1.0) is None


def test_straight_down_onto_a_level_box_top_travels_the_gap_minus_the_radius():
    """A ball dropped on a level table stops one radius above its top."""
    hit = sphere_cast(_scene(_table()), (0.55, 0.12, 0.05), DOWN, R, 0.5)
    assert hit is not None
    travel, element = hit
    assert element == "table"
    assert travel == pytest.approx(0.15 - R, abs=EXACT)


def test_the_direction_is_normalised_and_a_zero_direction_is_refused():
    """Travel is metres along the direction whatever its length; no direction is an error, not a silent miss."""
    scene = _scene(_table())
    unit = sphere_cast(scene, (0.55, 0.12, 0.05), DOWN, R, 0.5)
    long = sphere_cast(scene, (0.55, 0.12, 0.05), (0.0, 0.0, -3.0), R, 0.5)
    assert unit is not None and long is not None and long[0] == pytest.approx(unit[0], abs=1e-12)
    with pytest.raises(ValueError):
        sphere_cast(scene, (0.55, 0.12, 0.05), (0.0, 0.0, 0.0), R, 0.5)


@pytest.mark.parametrize("direction", [DOWN, (0.20, -0.10, -1.0)])
def test_onto_a_tilted_box_top_matches_the_closed_form_along_the_cast_line(direction):
    """A ball meets a tilted face one radius off it along the FACE's normal, wherever the cast line comes from."""
    pose = Pose.from_xyz_rpy(0.50, 0.10, -0.15, math.radians(-4.0), math.radians(7.0), math.radians(20.0))
    start = np.array([0.62, 0.14, 0.06])
    centre, normal = _top_plane(pose)
    expected = _travel_to_plane(start, direction, centre, normal, R)
    # this file's own check that the closed form applies: the ball lands on the face, well inside its edges
    unit = np.asarray(direction, float) / np.linalg.norm(direction)
    foot = start + unit * expected - normal * R
    local = pose.to_matrix()[:3, :3].T @ (foot - pose.to_matrix()[:3, 3])
    assert abs(local[0]) < TABLE_SIZE[0] / 2 - 0.02 and abs(local[1]) < TABLE_SIZE[1] / 2 - 0.02
    hit = sphere_cast(_scene(_table(pose)), start, direction, R, 0.5)
    assert hit is not None and hit[1] == "table"
    assert hit[0] == pytest.approx(expected, abs=EXACT)
    # the mutation that must not pass: the level-table answer is a centimetre away
    assert abs(expected - (start[2] - (-0.10) - R)) > 0.010


def test_a_shape_pose_inside_the_element_is_composed_with_the_element_pose():
    """A box placed by its element pose and its own shape pose is met where the two poses together put it."""
    element_pose = Pose.from_xyz_rpy(0.30, -0.20, 0.05, 0.0, 0.0, math.radians(30.0))
    shape_pose = Pose.from_xyz_rpy(0.10, 0.05, -0.12, math.radians(5.0), 0.0, 0.0)
    both = _scene(_solid("table", SolidPrimitive.box(*TABLE_SIZE), element_pose, shape_pose))
    centre, normal = _top_plane(element_pose @ shape_pose)
    start = centre + np.array([0.01, -0.02, 0.12])
    hit = sphere_cast(both, start, DOWN, R, 0.5)
    assert hit is not None
    assert hit[0] == pytest.approx(_travel_to_plane(start, DOWN, centre, normal, R), abs=EXACT)


def test_sideways_onto_a_cylinder_side_matches_the_closed_form():
    """A ball rolling in sideways meets a post's round side where the two radii add up, off-centre included."""
    post_radius, height = 0.06, 0.50
    post = _solid("post", SolidPrimitive.cylinder(height, post_radius), Pose.from_xyz_rpy(0.60, 0.0, 0.10, 0, 0, 0))
    offset = 0.02                                   # the cast line passes 20 mm beside the axis
    start = (0.30, offset, 0.15)
    expected = (0.60 - math.sqrt((post_radius + R) ** 2 - offset ** 2)) - 0.30
    hit = sphere_cast(_scene(post), start, (1.0, 0.0, 0.0), R, 0.5)
    assert hit is not None and hit[1] == "post"
    assert hit[0] == pytest.approx(expected, abs=EXACT)
    # a line passing farther from the axis than both radii misses the post
    assert sphere_cast(_scene(post), (0.30, post_radius + R + 0.001, 0.15), (1.0, 0.0, 0.0), R, 0.5) is None


def test_down_onto_a_lying_cylinder_and_onto_a_cap():
    """The same closed form holds for a cylinder on its side, and a cap is met as a flat face."""
    radius, height = 0.05, 0.40
    lying = _solid("pipe", SolidPrimitive.cylinder(height, radius),
                   Pose.from_xyz_rpy(0.50, 0.0, -0.10, math.radians(90.0), 0.0, 0.0))      # axis along y
    offset = 0.03                                   # the cast line is 30 mm beside the axis, in x
    expected = 0.20 - (-0.10 + math.sqrt((radius + R) ** 2 - offset ** 2))
    hit = sphere_cast(_scene(lying), (0.50 + offset, 0.05, 0.20), DOWN, R, 0.5)
    assert hit is not None and hit[0] == pytest.approx(expected, abs=EXACT)
    upright = _solid("post", SolidPrimitive.cylinder(height, radius), Pose.from_xyz_rpy(0.50, 0.0, 0.0, 0, 0, 0))
    cap = sphere_cast(_scene(upright), (0.52, 0.01, 0.40), DOWN, R, 0.5)
    assert cap is not None and cap[0] == pytest.approx(0.40 - height / 2 - R, abs=EXACT)


def test_onto_a_sphere_matches_the_closed_form():
    """Two balls touch when their centres are the sum of their radii apart."""
    ball_radius = 0.08
    ball = _solid("ball", SolidPrimitive.sphere(ball_radius), Pose.from_xyz_rpy(0.40, 0.10, 0.0, 0, 0, 0))
    offset = 0.05
    expected = 0.30 - math.sqrt((ball_radius + R) ** 2 - offset ** 2)
    hit = sphere_cast(_scene(ball), (0.40 + offset, 0.10, 0.30), DOWN, R, 0.5)
    assert hit is not None and hit[1] == "ball"
    assert hit[0] == pytest.approx(expected, abs=EXACT)


def test_onto_a_plane_half_space_level_and_tilted():
    """A floor plane is met one radius above it; tilted, by the same closed form as a tilted face."""
    floor = CollisionElement(id="floor", source="scene", planes=(Plane([0.0, 0.0, 1.0, 0.20]),), plane_poses=(Pose(),))
    hit = sphere_cast(_scene(floor), (0.3, 0.2, 0.10), DOWN, R, 0.5)        # the plane is z = -0.20
    assert hit is not None and hit[1] == "floor"
    assert hit[0] == pytest.approx(0.30 - R, abs=EXACT)
    pose = Pose.from_xyz_rpy(0.0, 0.0, -0.20, math.radians(3.0), math.radians(-5.0), 0.0)
    ramp = CollisionElement(id="ramp", source="scene", pose=pose, planes=(Plane([0.0, 0.0, 1.0, 0.0]),),
                            plane_poses=(Pose(),))
    matrix = pose.to_matrix()
    start = (0.3, 0.2, 0.10)
    tilted = sphere_cast(_scene(ramp), start, DOWN, R, 0.5)
    assert tilted is not None
    assert tilted[0] == pytest.approx(_travel_to_plane(start, DOWN, matrix[:3, 3], matrix[:3, 2], R), abs=EXACT)


def test_a_plane_is_solid_below_and_open_above():
    """A half-space is touched from its open side only: moving away from it never meets it, starting inside it is contact."""
    floor = CollisionElement(id="floor", source="scene", planes=(Plane([0.0, 0.0, 1.0, 0.20]),), plane_poses=(Pose(),))
    assert sphere_cast(_scene(floor), (0.3, 0.2, 0.10), (0.0, 0.0, 1.0), R, 5.0) is None
    assert sphere_cast(_scene(floor), (0.3, 0.2, -0.50), (1.0, 0.0, 0.0), R, 0.5) == (0.0, "floor")


def test_a_miss_returns_none():
    """A cast that passes over the box, points away from it, or runs out of travel reports no contact."""
    scene = _scene(_table())
    assert sphere_cast(scene, (0.20, 0.10, 0.05), (1.0, 0.0, 0.0), R, 1.0) is None       # passes 0.15 m above the top
    assert sphere_cast(scene, (0.55, 0.12, 0.05), (0.0, 0.0, 1.0), R, 1.0) is None       # away from it
    assert sphere_cast(scene, (0.55, 0.12, 0.05), DOWN, R, 0.15 - R - 0.002) is None      # stops 2 mm short
    assert sphere_cast(scene, (0.55, 0.12, 0.05), DOWN, R, 0.15 - R + 0.002) is not None  # 2 mm more reaches it


def test_a_start_already_touching_returns_zero_travel():
    """A ball that starts in contact has nowhere to go: travel is 0, never negative."""
    scene = _scene(_table())
    assert sphere_cast(scene, (0.55, 0.12, -0.10 + R - 0.001), DOWN, R, 0.5) == (0.0, "table")      # pressed 1 mm in
    hit = sphere_cast(scene, (0.55, 0.12, -0.10 + R), DOWN, R, 0.5)                                  # just touching
    assert hit is not None and hit[1] == "table" and 0.0 <= hit[0] <= 1e-9


def test_the_nearest_of_two_elements_wins_and_its_id_is_returned():
    """With a block standing on the table the ball meets the block, whichever order the scene lists them in."""
    block = _solid("block", SolidPrimitive.box(0.06, 0.06, 0.04), Pose.from_xyz_rpy(0.55, 0.12, -0.08, 0, 0, 0))
    for elements in ((_table(), block), (block, _table())):
        hit = sphere_cast(_scene(*elements), (0.55, 0.12, 0.05), DOWN, R, 0.5)
        assert hit is not None and hit[1] == "block"
        assert hit[0] == pytest.approx(0.05 - (-0.06) - R, abs=EXACT)
    beside = sphere_cast(_scene(_table(), block), (0.65, 0.12, 0.05), DOWN, R, 0.5)       # 70 mm clear of the block
    assert beside is not None and beside[1] == "table"


def test_a_cast_past_a_box_edge_by_more_than_the_radius_misses_and_within_it_meets_the_edge():
    """A box is met as a box rounded by the ball: clear of the edge by more than a radius is a miss; within a radius
    the ball rests on the edge, lower than it would on the face."""
    scene = _scene(_table())
    edge_x = 0.50 + TABLE_SIZE[0] / 2
    assert sphere_cast(scene, (edge_x + R + 0.0005, 0.12, 0.05), DOWN, R, 0.14) is None
    beyond = 0.006                                   # the ball's centre is 6 mm outside the edge: it lands on the edge
    hit = sphere_cast(scene, (edge_x + beyond, 0.12, 0.05), DOWN, R, 0.5)
    assert hit is not None and hit[1] == "table"
    assert hit[0] == pytest.approx(0.15 - math.sqrt(R ** 2 - beyond ** 2), abs=EXACT)
    # the mutation that must not pass: a box simply grown by the radius would stop the ball at the face's height
    assert abs((0.15 - math.sqrt(R ** 2 - beyond ** 2)) - (0.15 - R)) > 1e-3


def test_an_elements_margin_is_not_a_surface():
    """A planner's padding does not move where a ball really touches."""
    padded = _table().with_margin(0.020)
    hit = sphere_cast(_scene(padded), (0.55, 0.12, 0.05), DOWN, R, 0.5)
    assert hit is not None and hit[0] == pytest.approx(0.15 - R, abs=EXACT)


# ── a hand-built plan ──────────────────────────────────────────────────────────────────────────────────────────────

STANDOFF, LIFT, MAX_TRAVEL = 0.025, 0.030, 0.055     # touch_scene's rule at 20 mm seed uncertainty
NOMINAL = _scene(_table())
NOMINAL_TOP_Z = -0.10
SURFACE = "table:p0:+z"


def _tap(index: int, x: float, y: float) -> ProbeTap:
    """A tap on the NOMINAL table top at (x, y): it starts standoff + radius above the seed point and moves down."""
    return ProbeTap(name=f"table/p0:+z/{index}", surface=SURFACE, element="table", face="p0:+z",
                    start_xyz_m=(x, y, NOMINAL_TOP_Z + STANDOFF + R), approach=DOWN,
                    seed_point_xyz_m=(x, y, NOMINAL_TOP_Z), normal=(0.0, 0.0, 1.0))


def _swipe(line: int, x0: float, x1: float, y: float, spacing: float) -> ProbeSwipe:
    return ProbeSwipe(name=f"table/p0:+z/s{line}", surface=SURFACE, element="table", face="p0:+z",
                      start_xyz_m=(x0, y, NOMINAL_TOP_Z), end_xyz_m=(x1, y, NOMINAL_TOP_Z), normal=(0.0, 0.0, 1.0),
                      spacing_m=spacing, force_n=10.0, speed_m_s=0.05)


def _plan(taps=(), swipes=(), joint_names=()) -> ProbeSurfacesPlan:
    taps, swipes = tuple(taps), tuple(swipes)
    return ProbeSurfacesPlan(surfaces=(Surface("table", "+z", Taps(max(1, len(taps)))),), taps=taps, swipes=swipes,
                             order=tuple(item.name for item in (*taps, *swipes)), skipped=(), unobserved={}, legs=(),
                             probe_radius_m=R, standoff_m=STANDOFF, travel_m=LIFT, max_travel_m=MAX_TRAVEL,
                             scene_digest=NOMINAL.digest(), joint_names=tuple(joint_names))


GRID = [(0.42 + 0.08 * i, 0.02 + 0.08 * j) for i in range(3) for j in range(3)]
# the HIDDEN table: shifted millimetres and tilted fractions of a degree from the nominal the plan was made on
TRUE_POSE = Pose.from_xyz_rpy(0.504, 0.097, -0.144, math.radians(0.4), math.radians(-0.3), math.radians(0.8))
TRUE = _scene(_table(TRUE_POSE))


def _expected_centre(tap: ProbeTap, pose: Pose = TRUE_POSE) -> tuple[np.ndarray, float]:
    centre, normal = _top_plane(pose)
    travel = _travel_to_plane(tap.start_xyz_m, tap.approach, centre, normal, R)
    return np.asarray(tap.start_xyz_m) + np.asarray(tap.approach) * travel, travel


class _Gantry:
    """A fake robot: three sliding joints whose angles ARE the probe position (so the expected joints are known)."""

    def inverse_kinematics(self, xyz, seed=None):
        x, y, z = (float(v) for v in xyz)
        return {"slide_z": z, "slide_y": y, "slide_x": x}       # deliberately not in the plan's joint order


class _GantryWithProbeJoints(_Gantry):
    """The richer copy: probe_joints is asked instead when the copy has it; its answer is marked by a 4th joint."""

    def probe_joints(self, xyz, approach, seed=None):
        return {**self.inverse_kinematics(xyz), "wrist": float(np.dot(approach, DOWN))}


# ── simulate_probe_plan ────────────────────────────────────────────────────────────────────────────────────────────


def test_nothing_to_touch_records_no_contact():
    """Fail closed: against an empty true scene every tap is missed and every swipe fails; an empty plan gives nothing."""
    plan = _plan([_tap(i, x, y) for i, (x, y) in enumerate(GRID)], [_swipe(0, 0.40, 0.60, 0.10, 0.02)])
    result = simulate_probe_plan(plan, CollisionScene.empty())
    assert result.contacts == ()
    assert set(result.missed) == {tap.name for tap in plan.taps}
    assert set(result.failed) == {"table/p0:+z/s0"}
    nothing = simulate_probe_plan(_plan(), TRUE)
    assert nothing.contacts == () and nothing.missed == () and dict(nothing.failed) == {}


def test_tap_contacts_equal_the_closed_form_on_the_hidden_scene():
    """With no noise each tap's contact centre is exactly where a ball on the TRUE (shifted, tilted) face would stop."""
    plan = _plan([_tap(i, x, y) for i, (x, y) in enumerate(GRID)])
    result = simulate_probe_plan(plan, TRUE, noise_m=0.0, kinematics="none")
    assert [c.name for c in result.contacts] == list(plan.order)
    assert result.missed == () and dict(result.failed) == {}
    assert result.executor == "geometric" and result.kinematics == "none" and result.frame_id == plan.frame_id
    worst_from_nominal = 0.0
    for tap, contact in zip(plan.taps, result.contacts, strict=True):
        expected, travel = _expected_centre(tap)
        assert np.allclose(contact.center_xyz_m, expected, atol=EXACT), tap.name
        assert contact.travel_m == pytest.approx(travel, abs=EXACT)
        assert (contact.surface, contact.element, contact.face, contact.how) == (SURFACE, "table", "p0:+z", "tap")
        assert tuple(contact.approach) == DOWN and contact.probe_radius_m == R
        assert contact.joints is None and contact.sigma_m is None
        worst_from_nominal = max(worst_from_nominal, abs(contact.center_xyz_m[2] - (NOMINAL_TOP_Z + R)))
    # the mutation that must not pass: answering with the NOMINAL face is millimetres off
    assert worst_from_nominal > 3e-3


def test_the_run_is_pure():
    """Simulating changes neither the plan nor the true scene."""
    plan = _plan([_tap(i, x, y) for i, (x, y) in enumerate(GRID)], [_swipe(0, 0.42, 0.58, 0.10, 0.02)])
    before_plan, before_scene = plan.to_dict(), TRUE.digest()
    simulate_probe_plan(plan, TRUE, noise_m=5e-5, seed=4)
    assert plan.to_dict() == before_plan and TRUE.digest() == before_scene


def test_noise_is_along_the_approach_reproducible_per_seed_and_as_wide_as_asked():
    """Contact noise moves a contact only along its approach, is the same for the same seed, and its spread is the
    sigma asked for."""
    sigma = 5e-5
    level = Pose.from_xyz_rpy(0.50, 0.10, -0.144, 0.0, 0.0, 0.0)
    big = _scene(_solid("table", SolidPrimitive.box(0.60, 0.60, 0.10), level))
    points = [(0.30 + 0.02 * i, -0.10 + 0.02 * j) for i in range(20) for j in range(20)]      # 400 taps
    plan = _plan([_tap(i, x, y) for i, (x, y) in enumerate(points)])
    exact_travel = (NOMINAL_TOP_Z + STANDOFF + R) - (-0.144 + 0.05) - R
    noisy = simulate_probe_plan(plan, big, noise_m=sigma, seed=3)
    again = simulate_probe_plan(plan, big, noise_m=sigma, seed=3)
    other = simulate_probe_plan(plan, big, noise_m=sigma, seed=4)
    assert len(noisy.contacts) == 400
    assert noisy.to_dict() == again.to_dict()
    assert noisy.to_dict() != other.to_dict()
    errors = []
    for tap, contact in zip(plan.taps, noisy.contacts, strict=True):
        offset = np.asarray(contact.center_xyz_m) - np.asarray(tap.start_xyz_m)
        assert np.linalg.norm(np.cross(offset, DOWN)) < 1e-12          # never sideways
        assert contact.travel_m == pytest.approx(float(offset @ np.asarray(DOWN)), abs=1e-12)
        assert contact.sigma_m == pytest.approx(sigma)
        errors.append(contact.travel_m - exact_travel)
    errors = np.asarray(errors)
    assert abs(float(np.std(errors)) / sigma - 1.0) < 0.15             # 4 sigma of a 400-sample spread
    assert abs(float(np.mean(errors))) < 4 * sigma / math.sqrt(400)
    exact = simulate_probe_plan(plan, big, noise_m=0.0, seed=3)
    assert max(abs(c.travel_m - exact_travel) for c in exact.contacts) < EXACT


def test_a_tap_past_its_travel_is_missed_and_its_sweep_is_recorded_free():
    """A tap that runs its whole travel and meets nothing is in `missed`, with the space it swept recorded as free."""
    low = _scene(_table(Pose.from_xyz_rpy(0.50, 0.10, -0.15 - 0.040, 0.0, 0.0, 0.0)))   # 40 mm lower than planned
    plan = _plan([_tap(0, 0.50, 0.10)])
    assert STANDOFF + 0.040 > MAX_TRAVEL                                                  # this file's own arithmetic
    result = simulate_probe_plan(plan, low)
    assert result.contacts == () and result.missed == ("table/p0:+z/0",)
    sweeps = [segment for segment in result.free if segment.touch == "table/p0:+z/0" and segment.kind == "miss"]
    assert len(sweeps) == 1
    start = np.asarray(plan.taps[0].start_xyz_m)
    assert np.allclose(sweeps[0].a, start, atol=1e-9)
    assert np.allclose(sweeps[0].b, start + np.asarray(DOWN) * MAX_TRAVEL, atol=1e-9)
    # 10 mm lower instead is inside the travel: a contact, not a miss
    near = _scene(_table(Pose.from_xyz_rpy(0.50, 0.10, -0.15 - 0.010, 0.0, 0.0, 0.0)))
    assert len(simulate_probe_plan(plan, near).contacts) == 1


def test_a_swipe_yields_a_contact_every_spacing_and_stops_at_the_surfaces_end():
    """A slide records a contact every spacing while the ball is on the true surface and ends where the surface does,
    even if something else lies farther along the line."""
    spacing = 0.020
    swipe = _swipe(0, 0.40, 0.60, 0.10, spacing)                 # 11 stations on the nominal top, x 0.40 … 0.60
    # the true table is 4 mm higher and ends 55 mm short of the line's far end: its top spans x 0.145 … 0.545, so
    # station 7 (x 0.54) is 5 mm inside the edge and station 8 (x 0.56) is 15 mm past it, more than the ball's radius
    table = _table(Pose.from_xyz_rpy(0.345, 0.10, -0.146, 0.0, 0.0, 0.0))
    # a separate block farther along the line, at the same height: a slide that kept going after losing the surface
    # would touch it at stations 9 and 10
    block = _solid("block", SolidPrimitive.box(0.03, 0.03, 0.10), Pose.from_xyz_rpy(0.60, 0.10, -0.146, 0, 0, 0))
    result = simulate_probe_plan(_plan(swipes=[swipe]), _scene(table, block))
    assert [c.name for c in result.contacts] == [f"table/p0:+z/s0/{k}" for k in range(8)]      # x 0.40 … 0.54
    for k, contact in enumerate(result.contacts):
        assert np.allclose(contact.center_xyz_m, (0.40 + spacing * k, 0.10, -0.096 + R), atol=EXACT)
        assert (contact.how, contact.surface, contact.element, contact.face) == ("follow", SURFACE, "table", "p0:+z")
        assert tuple(contact.approach) == DOWN
    assert result.missed == () and dict(result.failed) == {}


def test_a_contact_is_recorded_on_the_planned_surface_whatever_was_really_met():
    """A runner does not know what it hit: a block standing where the table was planned is recorded as the table."""
    block = _solid("block", SolidPrimitive.box(0.06, 0.06, 0.02), Pose.from_xyz_rpy(0.50, 0.10, -0.09, 0, 0, 0))
    plan = _plan([_tap(0, 0.50, 0.10)])
    result = simulate_probe_plan(plan, _scene(_table(), block))
    (contact,) = result.contacts
    assert (contact.surface, contact.element, contact.face) == (SURFACE, "table", "p0:+z")
    assert contact.center_xyz_m[2] == pytest.approx(-0.08 + R, abs=EXACT)       # the block's top, not the table's


def test_joints_are_filled_from_the_robot_in_the_plans_joint_order():
    """With a robot every contact carries the joint angles that put the probe there, ordered as the plan's joints."""
    names = ("slide_x", "slide_y", "slide_z")
    plan = _plan([_tap(i, x, y) for i, (x, y) in enumerate(GRID)], [_swipe(0, 0.42, 0.50, 0.10, 0.02)], names)
    result = simulate_probe_plan(plan, TRUE, robot=_Gantry(), noise_m=5e-5, seed=2)
    assert result.joint_names == names
    assert len(result.contacts) == len(GRID) + 5
    for contact in result.contacts:
        assert contact.joints is not None
        assert np.allclose(contact.joints, contact.center_xyz_m, atol=1e-12), contact.name
    without = simulate_probe_plan(plan, TRUE, noise_m=5e-5, seed=2)
    assert all(c.joints is None for c in without.contacts)


def test_probe_joints_is_asked_when_the_robot_has_it():
    """A copy that can hold the probe along the approach is asked with the approach (the planner's duck type)."""
    names = ("slide_x", "slide_y", "slide_z", "wrist")
    plan = _plan([_tap(0, 0.50, 0.10)], joint_names=names)
    (contact,) = simulate_probe_plan(plan, TRUE, robot=_GantryWithProbeJoints()).contacts
    assert np.allclose(contact.joints[:3], contact.center_xyz_m, atol=1e-12)
    assert contact.joints[3] == pytest.approx(1.0)              # the approach reached probe_joints


def test_geometric_executor_is_simulate_probe_plan_bound_to_the_true_scene():
    """The executor handed to probe_surfaces runs the plan against the hidden scene with the noise and seed it was
    made with (default 0.05 mm)."""
    plan = _plan([_tap(i, x, y) for i, (x, y) in enumerate(GRID)])
    execute = geometric_executor(TRUE, noise_m=2e-5, seed=9)
    assert execute(plan).to_dict() == simulate_probe_plan(plan, TRUE, noise_m=2e-5, seed=9).to_dict()
    assert geometric_executor(TRUE)(plan).to_dict() == simulate_probe_plan(plan, TRUE, noise_m=5e-5, seed=0).to_dict()
    assert geometric_executor(TRUE)(plan).to_dict() != simulate_probe_plan(plan, TRUE, noise_m=0.0).to_dict()
