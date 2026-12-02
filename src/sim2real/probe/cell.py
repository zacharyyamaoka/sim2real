"""The demo cell: a UR5e above a conveyor belt with rails, posts, and a wall closing off one side.

    nominal = conveyor_cell()            # what the CAD says
    truth = conveyor_cell_truth()        # what the probe will really meet (hidden from the plan and the fit)
    CELL_SURFACES                        # what Zach asked to touch
    CELL_MODEL                           # the conveyor assembly, fitted as one CAD model first

Zach, 2026-12-02: "Concrete application: a UR arm above a conveyor belt with posts, and a wall closing off 1 side.
Touch the conveyor surface, the inside railing surface, the top railing surface, the walls and the posts."

THE DIMENSIONS ARE ASSUMED: this is the shape of the rig, not a measurement of it. Say so wherever they are shown.
The layout follows robot_reach's `ready_example` (illustrative numbers too): the arm's base on a pedestal whose top
is z 0; the belt's top 0.10 m below it, running along y, 0.40 m wide, centred 0.55 m in front (x); plus a rail along
each long edge of the belt, four posts, a wall along the far side, and the floor.

Element ids are fixed (CELL_ELEMENTS). Every solid element is ONE box primitive (faces "p0:+x" … "p0:-z"); the floor
is a plane half-space, never probed. `rail_near` is the rail on the arm's side of the belt, `rail_far` the one beyond
it; the wall stands beyond `rail_far`.
"""

from __future__ import annotations

from robot_msgs.manipulation.collision_scene import CollisionScene
from robot_skills.skills.calibrate.probe_surfaces import Surface

__all__ = ["CELL_ELEMENTS", "CELL_MODEL", "CELL_SURFACES", "conveyor_cell", "conveyor_cell_truth"]

CELL_ELEMENTS = ("belt", "rail_near", "rail_far", "wall", "post_a", "post_b", "post_c", "post_d", "floor")

# the conveyor assembly that moves as one CAD model: belt + rails + posts (the wall and the floor are the building's)
CELL_MODEL: tuple[str, ...] = ("belt", "rail_near", "rail_far", "post_a", "post_b", "post_c", "post_d")

# belt top, each rail's inside face and top, the wall, the posts.
# PLACEHOLDER: the integration lane fills this with the cell's Surface(...) entries once the geometry is set; the
# acceptance test (tests/test_probe_surfaces_cell.py) finds each kind by geometry, not by a face name written here.
CELL_SURFACES: tuple[Surface, ...] = ()


def conveyor_cell() -> CollisionScene:
    """The NOMINAL cell: belt, rail_near, rail_far, wall, post_a … post_d (each one box) and the floor plane, in the
    arm's base frame (CELL_ELEMENTS, the layout in the module docstring). A new, equal scene on every call."""
    raise NotImplementedError("probe: conveyor_cell (the nominal demo cell)")


def conveyor_cell_truth() -> CollisionScene:
    """The HIDDEN cell the executor touches: the same elements and sizes as conveyor_cell(), with the belt's height
    and tilt, each rail, each probed post and the wall each off by millimetres and fractions of a degree: every
    probed element more than 1 mm from its nominal face somewhere it is tapped, none past the plan's seed
    uncertainty. Only an executor and a score may read it; the plan and the fit never do."""
    raise NotImplementedError("probe: conveyor_cell_truth (the hidden demo cell)")
