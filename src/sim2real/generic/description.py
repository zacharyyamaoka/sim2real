"""A robot description built from generic parts only: no catalogue part, no unit, no device (robot_models PEP 0006)."""

from __future__ import annotations

from dataclasses import dataclass

from robot_msgs.control import JointTable, Servo
from robot_msgs.robot import RobotConfig

from .component import GenericComponent

SIM_BUS = "sim"  # WHY a bus key and no transport: a sim-only RobotConfig names no device (RobotConfig.transports WHY)


@dataclass(frozen=True)
class GenericDescription:
    """What `RobotTwin.from_robot_description` and `HardwareInterface.from_robot_description` read: `name`, `title`,
    `components`, `record` (None: no unit, so a twin plays the nominal world) and `robot_config()` (a sim-only copy)."""

    name: str
    title: str
    components: tuple[GenericComponent, ...]
    joints: tuple[str, ...]   # the actuated joints, in order: one per integrated_servo component
    record: None = None
    model: None = None
    source: str = "generic parts (robot_models.generic)"

    def __post_init__(self) -> None:
        object.__setattr__(self, "components", tuple(self.components))
        object.__setattr__(self, "joints", tuple(self.joints))

    @property
    def realness(self) -> str:
        """How real its parts are (PEP 0006): "generic" when every typed part is, else "catalogue + generic"."""
        typed = [component for component in self.components if component.type != "deployment"]
        return "generic" if all(component.is_generic for component in typed) else "catalogue + generic"

    @property
    def generic_components(self) -> tuple[str, ...]:
        return tuple(component.id for component in self.components if component.is_generic)

    def component(self, component_id: str) -> GenericComponent:
        for component in self.components:
            if component.id == component_id:
                return component
        raise KeyError(f"{self.name} has no component {component_id!r}")

    def robot_config(self) -> RobotConfig:
        """One simulated copy: each joint on the sim bus, servo ids in joint order."""
        table = JointTable(bus=SIM_BUS, joints={joint: Servo(can_id=index + 1) for index, joint in enumerate(self.joints)})
        return RobotConfig(name=self.name, components={"joints": table})
