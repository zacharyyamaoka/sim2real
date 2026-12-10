"""Two plants without MuJoCo behind a robot_msgs HardwareInterface: the closed-form pendulum (analytical) and measured = commanded
(kinematic). Copied from like_keras examples/hw_backends/backends.py @ 36ab53c (the bench; copied, never moved: the bench stays the
evidence it is), on sim2real's configs: the twin's values come in as `parameters`, the board gains from the deployment.

    hw = HardwareInterface.from_robot_description(rd, AnalyticalConfig(), config=pendulum.ROBOT_CONFIG, parameters=values)
    hw = HardwareInterface.from_robot_description(None, KinematicConfig(), config=pendulum.ROBOT_CONFIG)

WHY these beside MuJoCo (Zach, Daily Note 2026-11-28, the six backends): swapping the backend config is the only change between a
MuJoCo world, a host ODE and a perfect tracker; the calibrate code is the same (tests/test_hardware_interface.py). Both advance one
`period_s` per write and never on read, like every simulated backend here; both honour ServoCommand.mode (commands.py).
"""

from __future__ import annotations

import dataclasses
import math
from collections.abc import Mapping
from dataclasses import dataclass, field
from typing import Any

import numpy as np
from robot_msgs._core import FrozenDict
from robot_msgs.control import BackendUnavailable, GroundTruth, ServoCommand, ServoState
from robot_msgs.std import Header

from .commands import cap_setting, capped, optional, period_setting, servo_mode


class _Plant:
    simulated = True

    def __init__(self, config: Any, key: str, joint: str, q0: float) -> None:
        self.config, self.key, self.joint = config, key, joint
        self.period_s = float(config.period_s)
        self._q, self._qd, self._tau = float(q0), 0.0, 0.0
        self._t, self._seq = 0.0, 0

    def read(self) -> ServoState:
        self._seq += 1
        q = np.array([self._q])
        truth = GroundTruth(name=(self.joint,), position=q, velocity=np.array([self._qd]), effort=np.array([self._tau]),
                            source=type(self).__name__, header=Header(stamp=self._t))
        return ServoState(name=(self.key,), position=q, velocity=np.array([self._qd]), effort=np.array([self._tau]), seq=self._seq,
                          header=Header(stamp=self._t), truth=truth)

    def settings(self) -> dict[str, float]:
        """The configurable settings as this running backend uses them (HardwareInterface.configure's read back)."""
        out = {"period_s": float(self.period_s)}
        if hasattr(self.config, "cap_nm"):
            out["cap_nm"] = float(self.config.cap_nm)
        return out

    def close(self) -> None:
        pass


@dataclass(frozen=True)
class KinematicConfig:
    """Measured = commanded: no plant at all, on every joint of the copy. `initial_rad`: where each joint starts unless `initial` names
    it (joint -> rad); both in the joint frame, as MockConfig and MjcfConfig (a sim copy's servo frame is the same: sign 1, offset 0). `cap_nm`: the board's torque cap, which bounds the effort it reports
    (the command's feed-forward, capped like every backend here: min(cap, max_effort)); `caps` (joint -> N.m) overrides it per joint.

    WHY every joint (hardware_interface_agent I-034, the SPPM single-arm restart 2026-12-01): the kinematic back end of the SPPM ladder
    drives a UR5e and the BAM five-bar through the same HardwareInterface as the pendulum; refusing more than one joint left ruler v3's
    (e) cell `missing` for both arms although MockConfig built for them. One joint is the special case of the same rule.
    WHY `caps` per joint and no stock default for an arm: the 4 N.m board cap is the pendulum board's; a UR5e shoulder is 150 N.m
    (datasheet). The caller states an arm's caps from its description; an unnamed joint keeps `cap_nm`."""

    period_s: float = 0.01
    initial_rad: float = 0.0
    # WHY a cap on a plant with no torque (robot_models PEP 0005 conformance, hardware_interface_agent E004): every servo takes
    # settings, and the cap is the one every board has; here it bounds the reported effort, as AnalyticalConfig's bounds tau.
    cap_nm: float = 4.0
    initial: Mapping[str, float] = field(default_factory=FrozenDict)
    caps: Mapping[str, float] = field(default_factory=FrozenDict)
    # The declared ceiling of `cap_nm` (configure refuses above it): None = the board's maximum_torque (commands.BOARD_MAX_TORQUE_NM,
    # the old behaviour). WHY a field: sim2real.hwi passes the joint's datasheet limit from robotparts, never a number typed here.
    cap_high_nm: float | None = None
    cap_source: str = ""

    def __post_init__(self) -> None:
        object.__setattr__(self, "initial", FrozenDict({str(k): float(v) for k, v in dict(self.initial).items()}))
        object.__setattr__(self, "caps", FrozenDict({str(k): float(v) for k, v in dict(self.caps).items()}))
        for joint, cap in self.caps.items():
            if not (cap >= 0.0):
                raise ValueError(f"KinematicConfig.caps[{joint!r}] must be >= 0, got {cap!r}")

    def for_run(self, *, initial_rad: float, period_s: float) -> KinematicConfig:
        return dataclasses.replace(self, initial_rad=float(initial_rad), period_s=float(period_s))

    def settings(self) -> dict[str, Any]:
        """What HardwareInterface.configure may set, with its declared range (commands.py WHY)."""
        return {"cap_nm": _cap(self), "period_s": period_setting(self.period_s)}

    def build(self, rd: Any, config: Any, parameters: Any = None) -> KinematicBackend:
        names = tuple(config.joints.names)
        if not names:
            raise BackendUnavailable(f"KinematicConfig drives the copy's joints; {config.name!r} has none")
        unknown = sorted((set(self.initial) | set(self.caps)) - set(names))
        if unknown:
            raise ValueError(f"KinematicConfig names joints {unknown} that {config.name!r} does not have ({list(names)})")
        return KinematicBackend(self, config.joints)


class KinematicBackend:
    """Perfect tracking on every joint: the next read is the command (position, velocity; effort = its feed-forward, capped). A stop or
    a brake stays where it is, at rest: a stop's NaN position never reaches the state. A command names any subset of the servos (one
    joint of an arm, as robot_models' HardwareInterfaceServo writes); the rest hold. Servo-keyed state, joint-frame truth (MockBackend's
    rule, `joint = sign * servo + offset_rad`)."""

    simulated = True

    def __init__(self, config: KinematicConfig, table: Any) -> None:
        self.config, self.table = config, table
        self.period_s = float(config.period_s)
        self.joints = tuple(table.names)
        self.keys = tuple(table.key(j) for j in self.joints)
        if len(self.joints) == 1:  # the one-joint names callers already read
            self.joint, self.key = self.joints[0], self.keys[0]
        self._index = {key: i for i, key in enumerate(self.keys)}
        self._sign = np.array([float(table.joints[j].sign) for j in self.joints])
        self._offset = np.array([float(table.joints[j].offset_rad) for j in self.joints])
        self._cap = np.array([config.caps.get(j, float(config.cap_nm)) for j in self.joints])
        start = np.array([config.initial.get(j, float(config.initial_rad)) for j in self.joints], dtype=float)  # joint frame
        q = self._sign * (start - self._offset)  # servo frame
        self._q, self._qd, self._tau = q, np.zeros(len(q)), np.zeros(len(q))
        self._t, self._seq = 0.0, 0

    def read(self) -> ServoState:
        self._seq += 1
        stamp = Header(stamp=self._t)
        truth = GroundTruth(name=self.joints, position=self._sign * self._q + self._offset, velocity=self._sign * self._qd,
                            effort=self._sign * self._tau, source=type(self).__name__, header=stamp)
        return ServoState(name=self.keys, position=self._q.copy(), velocity=self._qd.copy(), effort=self._tau.copy(), seq=self._seq,
                          header=stamp, truth=truth)

    def write(self, command: ServoCommand, defines: Mapping[str, float] | None = None) -> None:
        for k, key in enumerate(command.name):
            if key not in self._index:
                raise ValueError(f"KinematicConfig has no servo {key!r}; it drives {list(self.keys)}")
            i = self._index[key]
            mode = servo_mode(command, k)
            if mode == "velocity":
                # WHY perfect tracking of the integrated target (commands.servo_mode): the board's control position runs at the velocity
                self._qd[i] = optional(command.velocity, k)
                self._q[i] += self._qd[i] * self.period_s
                self._tau[i] = 0.0
            elif mode == "position":
                cap = capped(command, float(self._cap[i]), k)
                self._q[i] = float(command.position[k])
                self._qd[i] = optional(command.velocity, k)
                self._tau[i] = max(-cap, min(cap, optional(command.feedforward_effort, k)))
            else:
                self._qd[i] = self._tau[i] = 0.0
        self._t += self.period_s

    def settings(self) -> dict[str, float]:
        """The configurable settings as this running backend uses them (HardwareInterface.configure's read back)."""
        return {"period_s": float(self.period_s), "cap_nm": float(self.config.cap_nm)}

    def close(self) -> None:
        pass


@dataclass(frozen=True)
class AnalyticalConfig:
    """``I q'' = tau - G sin(q - bottom) - b q' - Fc tanh(q' / 0.01)``, tau = the board's PD + ff capped, RK4 at `substeps` per period.
    `initial_rad` None = the gravity bottom; `pid` None = the deployment's board gains of record."""

    period_s: float = 0.01
    substeps: int = 20
    initial_rad: float | None = None
    cap_nm: float = 4.0
    pid: Any = None
    # WHY opt-in (2026-12-02, Rack Lane C): a moteus board in position mode advances its control position at the commanded velocity
    # between commands; holding the written position for the whole period instead lags a fast tape by velocity x period / 2 (CAN 15's
    # 20.9 rad/s rung at 5 ms: ~3 deg, the acceptance twin's whole P4 error). Default False keeps every existing result bit for bit.
    advance_setpoint: bool = False
    cap_high_nm: float | None = None  # KinematicConfig.cap_high_nm's rule: None = the board's maximum_torque
    cap_source: str = ""

    def for_run(self, *, initial_rad: float, period_s: float) -> AnalyticalConfig:
        return dataclasses.replace(self, initial_rad=float(initial_rad), period_s=float(period_s))

    def settings(self) -> dict[str, Any]:
        """What HardwareInterface.configure may set, with its declared range (commands.py WHY)."""
        return {"cap_nm": _cap(self), "period_s": period_setting(self.period_s)}

    def build(self, rd: Any, config: Any, parameters: Any = None) -> AnalyticalBackend:
        from . import pendulum  # noqa: PLC0415

        joint = _one_joint(config, "AnalyticalConfig")
        twin = parameters if hasattr(parameters, "joint_effects") else None
        values = None if twin is not None else pendulum.servo_values(rd if parameters is None else parameters)
        pick = (lambda name: float(getattr(twin, name) or 0.0)) if twin is not None else (lambda name: float(values.get(name) or 0.0))
        pid = self.pid if self.pid is not None else pendulum.board_pid()
        plant = {"gravity_nm": pick("gravity_nm"), "bottom_rad": pick("gravity_bottom_rad"), "inertia_kg_m2": pick("armature_kg_m2"),
                 "damping_nm_s_rad": pick("damping_nm_s_rad"), "coulomb_nm": pick("frictionloss_nm"),
                 "kp_nm_rad": float(pid.kp) / (2.0 * math.pi), "kd_nm_s_rad": float(pid.kd) / (2.0 * math.pi)}
        if plant["inertia_kg_m2"] <= 0.0:
            raise BackendUnavailable(f"AnalyticalConfig needs a positive armature_kg_m2, got {plant['inertia_kg_m2']}")
        return AnalyticalBackend(self, config.joints.key(joint), joint, plant)


class AnalyticalBackend(_Plant):
    def __init__(self, config: AnalyticalConfig, key: str, joint: str, plant: Mapping[str, float]) -> None:
        q0 = plant["bottom_rad"] if config.initial_rad is None else config.initial_rad
        super().__init__(config, key, joint, q0)
        self.plant = dict(plant)
        self._command: tuple[float, float, float, float, float, float] | None = None
        self._brake = False

    def _qdd(self, q: float, qd: float, elapsed_s: float = 0.0) -> tuple[float, float]:
        d = self.plant
        if self._command is None:
            tau = 0.0  # stopped until the first command
        else:
            position, velocity, effort, cap, kp, kd = self._command
            if self.config.advance_setpoint and math.isfinite(velocity):
                position = position + velocity * elapsed_s  # the board's control position at the commanded velocity (the field's WHY)
            if self._brake:  # windings shorted: damping only
                tau = max(-cap, min(cap, -kd * qd))
            else:
                tau = max(-cap, min(cap, kp * (position - q) + kd * (velocity - qd) + effort))
        friction = d["coulomb_nm"] * math.tanh(qd / 0.01) if d["coulomb_nm"] else 0.0
        return (tau - d["gravity_nm"] * math.sin(q - d["bottom_rad"]) - d["damping_nm_s_rad"] * qd - friction) / d["inertia_kg_m2"], tau

    def write(self, command: ServoCommand, defines: Mapping[str, float] | None = None) -> None:
        mode = servo_mode(command)
        if mode == "velocity":
            raise BackendUnavailable("AnalyticalConfig models no board control position to integrate a velocity-mode command; replay it on "
                                     "MujocoConfig, the rack twin")
        d = self.plant
        self._brake = mode == "brake"
        kp, kd = optional(command.stiffness, default=d["kp_nm_rad"]), optional(command.damping, default=d["kd_nm_s_rad"])
        cap = capped(command, self.config.cap_nm)
        if mode == "position":
            self._command = (float(command.position[0]), optional(command.velocity), optional(command.feedforward_effort), cap, kp, kd)
        elif mode == "brake":
            self._command = (self._q, 0.0, 0.0, cap, 0.0, kd)
        else:
            self._command = None  # stop: no torque
        h = self.period_s / self.config.substeps
        q, qd, tau = self._q, self._qd, 0.0
        for k in range(self.config.substeps):  # classic RK4 on (q, q')
            s = k * h  # the stage's time since this command (advance_setpoint)
            a1, tau = self._qdd(q, qd, s)
            a2, _ = self._qdd(q + 0.5 * h * qd, qd + 0.5 * h * a1, s + 0.5 * h)
            v2 = qd + 0.5 * h * a1
            a3, _ = self._qdd(q + 0.5 * h * v2, qd + 0.5 * h * a2, s + 0.5 * h)
            v3 = qd + 0.5 * h * a2
            a4, _ = self._qdd(q + h * v3, qd + h * a3, s + h)
            v4 = qd + h * a3
            q, qd = q + h * (qd + 2 * v2 + 2 * v3 + v4) / 6.0, qd + h * (a1 + 2 * a2 + 2 * a3 + a4) / 6.0
        self._q, self._qd, self._tau = q, qd, tau
        self._t += self.period_s


def _cap(config: Any):
    """`cap_nm` declared up to `cap_high_nm` (None = the board's maximum_torque, commands.BOARD_MAX_TORQUE_NM)."""
    if config.cap_high_nm is None:
        return cap_setting(config.cap_nm)
    return cap_setting(config.cap_nm, high=config.cap_high_nm, source=config.cap_source)


def _one_joint(config: Any, who: str) -> str:
    if len(config.joints) != 1:
        raise BackendUnavailable(f"{who} drives one joint; {config.name!r} has {list(config.joints.names)}")
    return config.joints.names[0]


__all__ = ["AnalyticalBackend", "AnalyticalConfig", "KinematicBackend", "KinematicConfig"]
