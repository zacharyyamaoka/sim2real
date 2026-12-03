"""The demo cell: a UR5e above a conveyor belt with rails, posts, and a wall closing off one side.

    nominal = conveyor_cell()            # what the CAD says
    truth = conveyor_cell_truth()        # what the probe will really meet (hidden from the plan and the fit)
    CELL_SURFACES                        # what Zach asked to touch
    CELL_MODEL                           # the conveyor assembly, fitted as one CAD model first

Zach, 2026-12-02: "Concrete application: a UR arm above a conveyor belt with posts, and a wall closing off 1 side.
Touch the conveyor surface, the inside railing surface, the top railing surface, the walls and the posts."

THE DIMENSIONS ARE ASSUMED: this is the shape of the rig, not a measurement of it. Say so wherever they are shown.
The real cell's rail, post and wall sizes are written down nowhere; every number is in the one block below.

The layout follows robot_reach's `ready_example` (illustrative numbers too): the arm's base on a pedestal whose top
is z 0; the belt's top 0.10 m below it, running along y, 0.40 m wide, centred 0.55 m in front (x). Around it, as a
bench-top cell whose posts, wall and conveyor stand on the floor (the bench, 0.15 m below the arm's base; the
pedestal itself is not in the scene, so nothing keeps the arm's links off it):

    y ^   post_a [0.13..0.28]                       post_c [0.83..0.98]     y 0.61 .. 0.76
      |                                     wall face x 0.88 (0.05 thick, y -0.60 .. 0.60, top z 0.81)
      |               rail_near |== belt x 0.35..0.75 ==| rail_far          y -0.35 .. 0.35
      |   arm (0, 0)  x 0.28..0.35 (top z 0.08)          x 0.75..0.82
      |   post_b                                    post_d                  y -0.76 .. -0.61
      +------------------------------------------------------------------> x (m)

The rails are side guards along the belt's long edges, bolted to the conveyor's frame at the belt's level (the frame
under them is not modelled) and 0.18 m tall; the posts are 0.15 m square, 0.50 m above the belt. Every number is in
the one block below.

WHY THESE SIZES: they are what a 10 mm ball on a 100 mm straight stylus (sim2real.probe.arm) can touch, reasoned
from the arm, not tuned to a test.
- A side face is touched with the stylus level, so the UR5e's wrist (WRIST_RADIUS_M around the stylus's line) rides
  beside it. The ball must therefore touch WRIST_RADIUS_M + the arm's link margin above whatever lies below. That
  sets the rails' height (their inside faces are slid along 70 mm and 110 mm above the belt) and the lowest row on
  the wall (above the far rail). WHY the rails start at the belt and not the floor: standing on the floor, a rail
  whose inside face keeps that band (the inset is kept from every edge of a face) rises 0.23 m above the belt, and
  the UR5e's forearm, reaching over the near rail for the far rail's lower slide, then cannot keep one IK branch from
  one end of the slide to the other; the plan said so ("the arm would have to change IK branch mid-move"). A rail
  too low for the band needs a cranked stylus; the plan would say so ("unreachable: the links meet belt"), it
  would not pretend.
- The belt is tapped between the rails, the same distance clear of them (the wrist dips below their tops).
- A post's face is 0.15 m wide so that the six taps left when the row at its foot is refused (too near the floor)
  still spread 0.11 m across it: at 0.05 mm of contact noise that reads the face's lean across to 0.024 deg
  (noise / sqrt(4 x 0.055^2)), well inside the 0.1 deg a plane is judged to. The far posts stand beyond the arm's
  reach (about 1.1 m from its base, a UR5e reaches 0.85 m) on purpose: the plan must say so, not drop them.
- The wall is tapped on the 0.60 m x 0.36 m patch the arm reaches over the far rail (its Surface's inset): rows at
  z 0.15, 0.33 and 0.51 m.

Element ids are fixed (CELL_ELEMENTS). Every solid element is ONE box primitive (faces "p0:+x" … "p0:-z"); the floor
is a plane half-space, never probed. `rail_near` is the rail on the arm's side of the belt, `rail_far` the one beyond
it; the wall stands beyond `rail_far`.

THE HIDDEN TRUTH (conveyor_cell_truth) is the nominal cell moved in three layers, all inside the planner's 20 mm
seed uncertainty: the conveyor assembly (CELL_MODEL) as one rigid body (ASSEMBLY_ERROR), then each rail and post a
little more on its own (PART_ERRORS), and the wall on its own (it is the building's, not the conveyor's). The belt
has no error of its own: it is the body the assembly's error is the error of.
"""

from __future__ import annotations

import math

import numpy as np

from robot_msgs.geometry import Pose
from robot_msgs.manipulation.collision_scene import CollisionElement, CollisionScene
from robot_msgs.shape import Plane, SolidPrimitive
from robot_skills.skills.calibrate.probe_surfaces import Follow, Surface, Taps

from .arm import LINK_MARGIN_M  # what the arm keeps its links from the scene

__all__ = ["ASSEMBLY_ERROR", "ASSEMBLY_ORIGIN_XYZ_M", "CELL_ELEMENTS", "CELL_MODEL", "CELL_SURFACES", "PART_ERRORS",
           "cell_surfaces", "conveyor_cell", "conveyor_cell_truth"]

CELL_ELEMENTS = ("belt", "rail_near", "rail_far", "wall", "post_a", "post_b", "post_c", "post_d", "floor")

# the conveyor assembly that moves as one CAD model: belt + rails + posts (the wall and the floor are the building's)
CELL_MODEL: tuple[str, ...] = ("belt", "rail_near", "rail_far", "post_a", "post_b", "post_c", "post_d")

# ── the layout: ASSUMED dimensions, metres, in the arm's base frame (x in front of the arm, z up) ──────────────────

FLOOR_Z_M = -0.15                       # the bench everything stands on; the arm's pedestal is 0.15 m tall

BELT_TOP_Z_M = -0.10                    # robot_reach ready_example: the belt's top 0.10 m below the arm's base,
BELT_CENTRE_X_M = 0.55                  # centred 0.55 m in front,
BELT_WIDTH_M = 0.40                     # 0.40 m wide (x),
BELT_LENGTH_M = 0.70                    # and the 0.70 m of it that is the pick zone (y)

RAIL_WIDTH_M = 0.07                     # x: wide enough for two slides along its top, 30 mm apart
# the rails are side guards bolted to the conveyor's frame at the belt's level (the frame under them is not
# modelled); their height is set below, from what the probe needs

WALL_FACE_X_M = 0.88                    # the face that looks at the belt, 50 mm beyond the conveyor
WALL_THICKNESS_M = 0.05
WALL_LENGTH_M = 1.20                    # y
WALL_TOP_Z_M = 0.81

POST_WIDTH_M = 0.15                     # square
POST_TOP_Z_M = 0.35
POST_NEAR_X_M = 0.20                    # post_a, post_b: on the arm's side, clear of the conveyor
POST_FAR_X_M = 0.90                     # post_c, post_d: beside the wall's ends, beyond the arm's reach
POST_Y_M = 0.68                         # +y: post_a, post_c;  -y: post_b, post_d

# ── what the probe needs (see "WHY THESE SIZES") ───────────────────────────────────────────────────────────────────

WRIST_RADIUS_M = 0.045                  # the UR5e's wrist 3 around the tool axis (its collision mesh: 0.044)
# the least height above a neighbour at which a side face can be touched with a level stylus, with 5 mm to spare
SIDE_TOUCH_CLEAR_M = WRIST_RADIUS_M + LINK_MARGIN_M + 0.005

BELT_INSET_M = SIDE_TOUCH_CLEAR_M                       # from the rails: the wrist dips between them
RAIL_INSIDE_INSET_M = SIDE_TOUCH_CLEAR_M               # the lower slide 70 mm above the belt: the wrist clears it
# the two slides along a rail's inside face are this far apart: 2 x 47 contacts at 0.05 mm of noise read the
# face's lean across them to about 0.015 deg (noise / (sqrt(94) x 0.02 m)), and each slide keeps the inset from its
# edge of the face, so the rail stands 2 x the inset + this above the belt (0.18 m)
RAIL_SLIDE_SPREAD_M = 0.04
RAIL_TOP_Z_M = BELT_TOP_Z_M + 2.0 * RAIL_INSIDE_INSET_M + RAIL_SLIDE_SPREAD_M
# the wall's lowest row clears the far rail's top as a side touch must (the inset is kept from every edge, so the
# patch's top and ends are as far in): rows at z 0.15, 0.33, 0.51 m over y -0.30 .. 0.30 m
WALL_INSET_M = (RAIL_TOP_Z_M + SIDE_TOUCH_CLEAR_M) - FLOOR_Z_M


def cell_surfaces(taps: int = 9) -> tuple[Surface, ...]:
    """What to probe on the cell, in the order it runs, with `taps` touches on every tapped surface (Zach: "touching
    (3x, 9x, 16x, 32x etc)"). The flat, wide surfaces are tapped; the rails, long and narrow, are slid along (Zach,
    2026-12-01: "move your hand kind of along the railing side to side"), two slides a face so each face's lean is
    seen. The posts ask for every face: the plan keeps the ones the arm can touch and names the rest."""
    return (
        Surface("belt", "+z", Taps(taps), inset_m=BELT_INSET_M),
        Surface("rail_near", "+x", Follow(lines=2), inset_m=RAIL_INSIDE_INSET_M),      # its inside face
        Surface("rail_near", "+z", Follow(lines=2)),
        Surface("rail_far", "-x", Follow(lines=2), inset_m=RAIL_INSIDE_INSET_M),       # its inside face
        Surface("rail_far", "+z", Follow(lines=2)),
        Surface("wall", "-x", Taps(taps), inset_m=WALL_INSET_M),
        Surface("post_a", "*", Taps(taps)),
        Surface("post_b", "*", Taps(taps)),
        Surface("post_c", "*", Taps(taps)),
        Surface("post_d", "*", Taps(taps)),
    )


# belt top, each rail's inside face and top, the wall, the posts
CELL_SURFACES: tuple[Surface, ...] = cell_surfaces()


def _box(element_id: str, size_xyz_m: tuple[float, float, float], centre_xyz_m: tuple[float, float, float],
         label: str) -> CollisionElement:
    return CollisionElement(id=element_id, source="scene", pose=Pose.from_xyz_rpy(*centre_xyz_m, 0.0, 0.0, 0.0),
                            primitives=(SolidPrimitive.box(*size_xyz_m),), primitive_poses=(Pose(),), label=label,
                            why="sim2real.probe.cell: ASSUMED dimensions, the shape of the rig")


def conveyor_cell() -> CollisionScene:
    """The NOMINAL cell: belt, rail_near, rail_far, wall, post_a … post_d (each one box) and the floor plane, in the
    arm's base frame (CELL_ELEMENTS, the layout in the module docstring). A new, equal scene on every call."""
    belt_thickness = BELT_TOP_Z_M - FLOOR_Z_M
    rail_height = RAIL_TOP_Z_M - BELT_TOP_Z_M
    rail_z = BELT_TOP_Z_M + rail_height / 2
    rail_x = BELT_WIDTH_M / 2 + RAIL_WIDTH_M / 2                    # from the belt's centre line: beside its edge
    wall_height, post_height = WALL_TOP_Z_M - FLOOR_Z_M, POST_TOP_Z_M - FLOOR_Z_M
    post = (POST_WIDTH_M, POST_WIDTH_M, post_height)
    post_z = FLOOR_Z_M + post_height / 2
    return CollisionScene(name="conveyor cell (ASSUMED dimensions)", elements=(
        _box("belt", (BELT_WIDTH_M, BELT_LENGTH_M, belt_thickness),
             (BELT_CENTRE_X_M, 0.0, BELT_TOP_Z_M - belt_thickness / 2), "conveyor belt"),
        _box("rail_near", (RAIL_WIDTH_M, BELT_LENGTH_M, rail_height), (BELT_CENTRE_X_M - rail_x, 0.0, rail_z), "rail"),
        _box("rail_far", (RAIL_WIDTH_M, BELT_LENGTH_M, rail_height), (BELT_CENTRE_X_M + rail_x, 0.0, rail_z), "rail"),
        _box("wall", (WALL_THICKNESS_M, WALL_LENGTH_M, wall_height),
             (WALL_FACE_X_M + WALL_THICKNESS_M / 2, 0.0, FLOOR_Z_M + wall_height / 2), "wall"),
        _box("post_a", post, (POST_NEAR_X_M, POST_Y_M, post_z), "post"),
        _box("post_b", post, (POST_NEAR_X_M, -POST_Y_M, post_z), "post"),
        _box("post_c", post, (POST_FAR_X_M, POST_Y_M, post_z), "post"),
        _box("post_d", post, (POST_FAR_X_M, -POST_Y_M, post_z), "post"),
        CollisionElement(id="floor", source="scene", planes=(Plane([0.0, 0.0, 1.0, -FLOOR_Z_M]),),
                         plane_poses=(Pose(),), label="floor", why="the bench the cell stands on (ASSUMED height)"),
    ))


# ── the hidden truth: ONE table (millimetres and degrees here, for reading; SI in the scenes) ──────────────────────
#
# Each row: (shift x, y, z in mm), (turn about x, y, z in degrees, as one rotation vector). A part's turn is about
# its own origin (the box's centre); the assembly's is about ASSEMBLY_ORIGIN_XYZ_M.

ASSEMBLY_ORIGIN_XYZ_M = (BELT_CENTRE_X_M, 0.0, BELT_TOP_Z_M)          # the middle of the belt's top

ASSEMBLY_ERROR = ((3.0, -2.0, 2.5), (0.15, -0.10, 0.30))             # the whole conveyor: belt, rails, posts

PART_ERRORS = {
    "rail_near": ((-1.5, 0.0, 1.0), (0.00, 0.12, -0.08)),            # each part a little more on its own
    "rail_far": ((1.2, 0.0, -0.8), (0.00, -0.10, 0.10)),
    "post_a": ((2.0, -1.5, 0.0), (0.15, -0.10, 0.40)),
    "post_b": ((-1.5, 2.0, 0.0), (-0.12, 0.15, -0.30)),
    "post_c": ((1.0, 1.0, 0.0), (0.10, 0.10, 0.20)),                 # never touched: only the assembly's error can
    "post_d": ((-1.0, -2.0, 0.0), (-0.10, 0.05, -0.25)),             # be found for these two
    "wall": ((-4.0, 1.0, 0.0), (0.00, 0.15, 0.25)),                  # the building's: not part of the assembly
}


def _rotation(turn_deg: tuple[float, float, float]) -> np.ndarray:
    """The rotation matrix of a rotation vector given in degrees (Rodrigues)."""
    vector = np.radians(np.asarray(turn_deg, float))
    angle = float(np.linalg.norm(vector))
    if angle == 0.0:
        return np.eye(3)
    axis = vector / angle
    skew = np.array([[0.0, -axis[2], axis[1]], [axis[2], 0.0, -axis[0]], [-axis[1], axis[0], 0.0]])
    return np.eye(3) + math.sin(angle) * skew + (1.0 - math.cos(angle)) * (skew @ skew)


def _moved(pose: Pose, error: tuple[tuple[float, float, float], tuple[float, float, float]],
           about_xyz_m: tuple[float, float, float] | np.ndarray) -> Pose:
    """`pose` after one row of the truth table: turned about `about_xyz_m` (scene frame), then shifted."""
    shift_mm, turn_deg = error
    frame, turn, about = pose.to_matrix(), _rotation(turn_deg), np.asarray(about_xyz_m, float)
    moved = np.eye(4)
    moved[:3, :3] = turn @ frame[:3, :3]
    moved[:3, 3] = about + turn @ (frame[:3, 3] - about) + np.asarray(shift_mm, float) * 1e-3
    return Pose.from_matrix(moved)


def conveyor_cell_truth() -> CollisionScene:
    """The HIDDEN cell the executor touches: the same elements and sizes as conveyor_cell(), with the belt's height
    and tilt, each rail, each probed post and the wall each off by millimetres and fractions of a degree: every
    probed element more than 1 mm from its nominal face somewhere it is tapped, none past the plan's seed
    uncertainty. Only an executor and a score may read it; the plan and the fit never do.

    The errors are the module's one table: ASSEMBLY_ERROR on every element of CELL_MODEL together, then PART_ERRORS
    on each part about its own (already moved) origin."""
    nominal = conveyor_cell()
    moved = []
    for element in nominal.elements:
        pose = element.pose
        if element.id in CELL_MODEL:
            pose = _moved(pose, ASSEMBLY_ERROR, ASSEMBLY_ORIGIN_XYZ_M)
        if element.id in PART_ERRORS:
            pose = _moved(pose, PART_ERRORS[element.id], pose.to_matrix()[:3, 3])
        moved.append(element.moved(pose))
    return nominal.with_elements(moved)
