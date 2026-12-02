"""RobotView: what a viewer needs to draw the arm that probed, and nothing else."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from typing import Any

from robot_msgs.geometry import Pose

__all__ = ["RobotView"]


@dataclass(frozen=True)
class RobotView:
    """The arm as a picture: a URDF with meshes, the joint order the recorded angles are in, and where the probe
    sphere sits on it. A viewer poses the URDF at a contact's `joints` and draws the probe at the tool.

    WHY its own small type and not the planner's robot copy: the copy is code (IK, link checks) and cannot be saved;
    this is data, so a result folder opens in the viewer on another day with no arm object in hand."""

    urdf: str                                   # path to a URDF with meshes
    joint_names: tuple[str, ...]                # the order of ProbeContact.joints and ProbeTap.joints
    base_pose: Pose = Pose()                    # the URDF root in the scene frame
    tool_link: str = "tool0"
    probe_offset_xyz_m: tuple[float, float, float] = (0.0, 0.0, 0.0)    # probe-sphere centre in the tool link's frame
    probe_radius_m: float = 0.010

    def __post_init__(self) -> None:
        object.__setattr__(self, "urdf", str(self.urdf))
        object.__setattr__(self, "joint_names", tuple(str(name) for name in self.joint_names))
        object.__setattr__(self, "probe_offset_xyz_m", tuple(float(v) for v in self.probe_offset_xyz_m))
        if not self.urdf:
            raise ValueError("RobotView.urdf is empty")
        if not self.joint_names:
            raise ValueError("RobotView.joint_names is empty")
        if len(set(self.joint_names)) != len(self.joint_names):
            raise ValueError(f"RobotView.joint_names repeats a joint: {self.joint_names}")
        if len(self.probe_offset_xyz_m) != 3:
            raise ValueError(f"RobotView.probe_offset_xyz_m needs 3 numbers, got {len(self.probe_offset_xyz_m)}")
        if not self.probe_radius_m > 0:
            raise ValueError(f"RobotView.probe_radius_m must be positive, got {self.probe_radius_m}")

    def to_dict(self) -> dict[str, Any]:
        return {"urdf": self.urdf, "joint_names": list(self.joint_names), "base_pose": self.base_pose.to_dict(),
                "tool_link": self.tool_link, "probe_offset_xyz_m": list(self.probe_offset_xyz_m),
                "probe_radius_m": self.probe_radius_m}

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> RobotView:
        return cls(urdf=data["urdf"], joint_names=tuple(data["joint_names"]),
                   base_pose=Pose.from_dict(data["base_pose"]), tool_link=str(data.get("tool_link", "tool0")),
                   probe_offset_xyz_m=tuple(data.get("probe_offset_xyz_m", (0.0, 0.0, 0.0))),
                   probe_radius_m=float(data.get("probe_radius_m", 0.010)))
