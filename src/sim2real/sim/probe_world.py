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

Layer note: sim/ may import fit/ and nothing to its right. The ProbeContacts this returns is robot_skills' type,
imported inside the function (as sim2real.twin reaches robot_skills), so importing sim2real.sim never loads it.
"""

from __future__ import annotations

from collections.abc import Callable, Sequence
from typing import Any

from robot_msgs.manipulation.collision_scene import CollisionScene

__all__ = ["geometric_executor", "simulate_probe_plan", "sphere_cast"]

EXECUTOR = "geometric"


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
    raise NotImplementedError("world: sphere_cast (sphere against boxes, cylinders, spheres and plane half-spaces)")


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
    start; the last one at or before the end, a station within a nanometre of the end counting). At each station the probe is lowered along −normal onto the true
    surface: sphere_cast from station + normal × (plan.standoff_m + plan.probe_radius_m) along −normal for at most
    plan.max_travel_m. Station k that meets something gives a contact named "<swipe name>/<k>", how "follow", approach
    −normal, with the same noise rule. The swipe ENDS where the surface does: at the first station that meets
    nothing, and later stations are not tried. A swipe whose first station meets nothing is named in `failed`
    ("no contact").

    The contact is recorded on the PLANNED surface (the tap's or swipe's surface, element and face), whatever element
    the sphere really met: a real runner does not know what it hit.

    Noise is one numpy Generator seeded with `seed`, drawn once per contact in run order: the same plan, scene, noise
    and seed give equal contacts; `noise_m = 0` is exact.

    `robot` (the planner's duck type: `inverse_kinematics(xyz, seed=None) -> Mapping[str, float]`, and
    `probe_joints(xyz, approach, seed=None)` preferred when the copy has it) fills `joints` at every contact, for the
    contact centre, ordered as `plan.joint_names` (the mapping's own order when the plan has none), and
    ProbeContacts.joint_names with that order. A contact the robot cannot reach is named in `failed` and not recorded.
    Without a robot, joints are None.

    executor = EXECUTOR ("geometric"); `kinematics` and plan.frame_id are passed through. Pure: neither `plan` nor `true_scene`
    is changed."""
    raise NotImplementedError("world: simulate_probe_plan (taps and swipes against the hidden true scene)")


def geometric_executor(true_scene: CollisionScene, *, robot: Any = None, noise_m: float = 5e-5,
                       seed: int = 0) -> Callable[[Any], Any]:
    """An executor for probe_surfaces: `execute(plan)` is simulate_probe_plan(plan, true_scene, robot=robot,
    noise_m=noise_m, seed=seed). The default noise is 0.05 mm per contact, the noise the acceptance gates are set at
    (tests/test_probe_surfaces_cell.py)."""
    raise NotImplementedError("world: geometric_executor (simulate_probe_plan bound to a hidden true scene)")
