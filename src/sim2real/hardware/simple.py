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
from dataclasses import dataclass
from typing import Any

import numpy as np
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
    """Measured = commanded: no plant at all. `initial_rad`: where it starts. `cap_nm`: the board's torque cap, which bounds the
    effort it reports (the command's feed-forward, capped like every backend here: min(cap_nm, max_effort))."""

    period_s: float = 0.01
    initial_rad: float = 0.0
    # WHY a cap on a plant with no torque (robot_models PEP 0005 conformance, hardware_interface_agent E004): every servo takes
    # settings, and the cap is the one every board has; here it bounds the reported effort, as AnalyticalConfig's bounds tau.
    cap_nm: float = 4.0

    def for_run(self, *, initial_rad: float, period_s: float) -> KinematicConfig:
        return dataclasses.replace(self, initial_rad=float(initial_rad), period_s=float(period_s))

    def settings(self) -> dict[str, Any]:
        """What HardwareInterface.configure may set, with its declared range (commands.py WHY)."""
        return {"cap_nm": cap_setting(self.cap_nm), "period_s": period_setting(self.period_s)}

    def build(self, rd: Any, config: Any, parameters: Any = None) -> KinematicBackend:
        joint = _one_joint(config, "KinematicConfig")
        return KinematicBackend(self, config.joints.key(joint), joint, self.initial_rad)


class KinematicBackend(_Plant):
    """Perfect tracking: the next read is the command (position, velocity; effort = its feed-forward, capped). A stop or a brake stays where
    it is, at rest: a stop's NaN position never reaches the state."""

    def write(self, command: ServoCommand, defines: Mapping[str, float] | None = None) -> None:
        mode = servo_mode(command)
        if mode == "velocity":
            # WHY perfect tracking of the integrated target (commands.servo_mode): the board's control position runs at the velocity
            self._qd = optional(command.velocity)
            self._q += self._qd * self.period_s
            self._tau = 0.0
        elif mode == "position":
            cap = capped(command, self.config.cap_nm)
            effort = max(-cap, min(cap, optional(command.feedforward_effort)))
            self._q, self._qd, self._tau = float(command.position[0]), optional(command.velocity), effort
        else:
            self._qd = self._tau = 0.0
        self._t += self.period_s


@dataclass(frozen=True)
class AnalyticalConfig:
    """``I q'' = tau - G sin(q - bottom) - b q' - Fc tanh(q' / 0.01)``, tau = the board's PD + ff capped, RK4 at `substeps` per period.
    `initial_rad` None = the gravity bottom; `pid` None = the deployment's board gains of record."""

    period_s: float = 0.01
    substeps: int = 20
    initial_rad: float | None = None
    cap_nm: float = 4.0
    pid: Any = None

    def for_run(self, *, initial_rad: float, period_s: float) -> AnalyticalConfig:
        return dataclasses.replace(self, initial_rad=float(initial_rad), period_s=float(period_s))

    def settings(self) -> dict[str, Any]:
        """What HardwareInterface.configure may set, with its declared range (commands.py WHY)."""
        return {"cap_nm": cap_setting(self.cap_nm), "period_s": period_setting(self.period_s)}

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

    def _qdd(self, q: float, qd: float) -> tuple[float, float]:
        d = self.plant
        if self._command is None:
            tau = 0.0  # stopped until the first command
        else:
            position, velocity, effort, cap, kp, kd = self._command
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
        for _ in range(self.config.substeps):  # classic RK4 on (q, q')
            a1, tau = self._qdd(q, qd)
            a2, _ = self._qdd(q + 0.5 * h * qd, qd + 0.5 * h * a1)
            v2 = qd + 0.5 * h * a1
            a3, _ = self._qdd(q + 0.5 * h * v2, qd + 0.5 * h * a2)
            v3 = qd + 0.5 * h * a2
            a4, _ = self._qdd(q + h * v3, qd + h * a3)
            v4 = qd + h * a3
            q, qd = q + h * (qd + 2 * v2 + 2 * v3 + v4) / 6.0, qd + h * (a1 + 2 * a2 + 2 * a3 + a4) / 6.0
        self._q, self._qd, self._tau = q, qd, tau
        self._t += self.period_s


def _one_joint(config: Any, who: str) -> str:
    if len(config.joints) != 1:
        raise BackendUnavailable(f"{who} drives one joint; {config.name!r} has {list(config.joints.names)}")
    return config.joints.names[0]


__all__ = ["AnalyticalBackend", "AnalyticalConfig", "KinematicBackend", "KinematicConfig"]
