"""A core reached over like_keras's attach socket: the HardwareInterface is a pipe to an always-on core that owns the hardware.

    hw = HardwareInterface.from_robot_description(rd, RemoteConfig("unix:/run/user/1000/like_keras/pendulum_can11.sock"),
                                                  config=pendulum.ROBOT_CONFIG)

WHY like_keras's AttachedBackend and never a second protocol (like_keras a6201f9; Zach, Daily Note 2026-11-28: "One hardware interface
can be just a remote connection to another hardware interface that already exists"): the core applies its own JointTable and guard,
once; this side only names joints. Both ends confirm the robot (name + joints + an optional description fingerprint) before the first
write; a core serving another robot is refused (like_keras DescriptionMismatch). `robot` None takes the RobotConfig's name.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

from robot_msgs.control import BackendUnavailable


@dataclass(frozen=True)
class RemoteConfig:
    address: str
    robot: str | None = None
    description: str | None = None
    lease_s: float = 0.25
    timeout_s: float = 2.0

    def build(self, rd: Any, config: Any, parameters: Any = None):
        if parameters is not None:
            # WHY refused: the core runs its own parameters (a sim core its twin, a real core the robot); a client cannot set them
            raise ValueError("RemoteConfig: the core owns its parameters; connect with parameters=None")
        try:
            from like_keras.hardware_interface import AttachedBackend, identity_table  # noqa: PLC0415
        except ImportError as error:
            raise BackendUnavailable(f"RemoteConfig needs like_keras on the path ({error})") from None
        # WHY an identity table over the config's joint names: the core applies the real table; applying it here too would map twice
        table = identity_table(config.joints.names)
        return _Attached(AttachedBackend(table, address=self.address, robot=self.robot or config.name, description=self.description,
                                         lease_s=self.lease_s, timeout_s=self.timeout_s), table, config.joints)


class _Attached:
    """AttachedBackend speaks the identity table's keys; the HardwareInterface in front speaks the RobotConfig's table. This re-keys
    between them, value for value (no sign, no offset: the core applied those)."""

    def __init__(self, inner: Any, identity: Any, table: Any) -> None:
        self.inner, self._identity, self._table = inner, identity, table
        self.simulated, self.period_s = inner.simulated, inner.period_s

    def read(self):
        state = self._identity.to_joints(self.inner.read())
        # joint-named values on the core's frame -> this table's servo keys with no mapping (the inverse of to_joints is to_servos)
        return state.replace(name=tuple(self._table.key(j) for j in state.name))

    def write(self, command, defines=None):
        joints = command.replace(name=tuple(self._table.joint_at(k) for k in command.name))
        servo_defines = None if not defines else {self._identity.key(self._table.joint_at(k)): v for k, v in defines.items()}
        return self.inner.write(self._identity.to_servos(joints), servo_defines)

    def close(self) -> None:
        self.inner.close()


__all__ = ["RemoteConfig"]
