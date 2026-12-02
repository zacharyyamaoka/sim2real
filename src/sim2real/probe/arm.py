"""Ur5eProbeArm: a UR5e copy for planning and the kinematic sim: where the probe is for these joints, and joints for
a probe position.

    arm = Ur5eProbeArm(scene)                              # the nominal scene its links must stay out of
    joints = arm.probe_joints(xyz, approach)               # the probe along `approach`, links clear of the scene
    arm.tool_position([joints[name] for name in arm.joint_names])      # the probe-sphere centre again
    arm.view()                                             # a RobotView for the result and the viewer

It is the planner's and the executor's robot duck type (robot_skills plan_probe_surfaces, sim2real.sim.probe_world):
`inverse_kinematics` is touch_scene's protocol; `probe_joints` is the richer one a 6-DOF copy offers.

Built on robot_reach's URDF arm (`robot_reach.urdf.arm_from_urdf`: real meshes and joint limits, the gallery UR5e
that `robot_reach.examples.UR5E_URDF` names), imported INSIDE the methods so `import sim2real.probe.arm` needs
neither robot_reach nor the URDF. No dynamics, no controller: this is geometry, for the plan and the kinematic sim.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from pathlib import Path

from robot_msgs.geometry import Pose
from robot_msgs.manipulation.collision_scene import CollisionScene

from .robot_view import RobotView

__all__ = ["UR5E_JOINT_NAMES", "UR5E_URDF", "Ur5eProbeArm"]

UR5E_URDF = Path("/home/bam/robotdescription-website/gallery/data/ur5e/robot.urdf")
UR5E_JOINT_NAMES = ("shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint",
                    "wrist_3_joint")


class Ur5eProbeArm:
    """A UR5e holding a probe sphere, as geometry.

    - `scene`: the scene the arm's links must stay clear of in `probe_joints` (the NOMINAL scene: the arm never sees
      the truth). None: links are not checked.
    - `urdf`: the UR5e's URDF with meshes. `base_pose`: the URDF root in the scene frame (the demo cell's arm stands
      at the origin).
    - `probe_offset_xyz_m`: the probe-sphere centre in the `tool0` frame. `probe_radius_m`: its radius.

    Angles are radians everywhere here (code and data stay SI; a display converts to degrees)."""

    joint_names: tuple[str, ...] = UR5E_JOINT_NAMES

    def __init__(self, scene: CollisionScene | None = None, *, urdf: str | Path = UR5E_URDF,
                 base_pose: Pose = Pose(), probe_offset_xyz_m: Sequence[float] = (0.0, 0.0, 0.0),
                 probe_radius_m: float = 0.010) -> None:
        raise NotImplementedError("probe: Ur5eProbeArm (a UR5e copy on robot_reach's URDF arm)")

    def tool_position(self, joints: Sequence[float]) -> tuple[float, float, float]:
        """The probe-sphere centre in the scene frame for `joints` (rad, in `joint_names` order): forward kinematics
        of the URDF, the base pose and the probe offset. This is the function rederive_contacts takes."""
        raise NotImplementedError("probe: Ur5eProbeArm.tool_position")

    def inverse_kinematics(self, xyz: Sequence[float], seed: Mapping[str, float] | None = None) -> Mapping[str, float]:
        """Joint angles (name -> rad) that put the probe-sphere centre at `xyz` (scene frame), nearest `seed` when
        one is given; the probe's direction is free. Raises when out of reach (touch_scene's protocol:
        RuntimeError naming the point). tool_position of the answer is `xyz` to within 1e-7 m."""
        raise NotImplementedError("probe: Ur5eProbeArm.inverse_kinematics")

    def probe_joints(self, xyz: Sequence[float], approach: Sequence[float],
                     seed: Mapping[str, float] | None = None) -> Mapping[str, float]:
        """Joint angles (name -> rad) that put the probe-sphere centre at `xyz` with the probe held along `approach`
        (the tool's +Z along it), inside the joint limits, with every link clear of `scene`; nearest `seed` when one
        is given. Raises RuntimeError saying which of these could not be met (out of reach, or the links meet
        "<element>"), so the planner can skip the point with the reason. tool_position of the answer is `xyz` to
        within 1e-7 m."""
        raise NotImplementedError("probe: Ur5eProbeArm.probe_joints")

    def view(self) -> RobotView:
        """This arm as a RobotView (URDF path, joint_names, base pose, tool link, probe offset and radius) for a
        ProbeSurfacesResult and the viewer."""
        raise NotImplementedError("probe: Ur5eProbeArm.view")
