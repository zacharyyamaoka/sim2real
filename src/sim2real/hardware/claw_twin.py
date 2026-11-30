"""One hinge and a physical jaw contact plane for repeatable claw skill tests."""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass

import numpy as np
from dataclass_values import Value

from robot_msgs.control import GroundTruth, ServoCommand, ServoState
from robot_msgs.std import Header

from .fivebar_twin import _JointNames


@dataclass(frozen=True)
class ClawWorld:
    """Distances are metres. The bare aperture is jaw_reach_m * sin(angle above the bare close stop)."""

    closed_stop_rad: float = 0.0
    open_stop_rad: float = math.radians(87.6)
    pad_offset_m: float = 0.0  # per pad
    item_width_m: float | None = None
    jaw_reach_m: float = 0.06
    start_rad: float | None = None
    encoder_offset_rad: float = 0.0

    def __post_init__(self) -> None:
        span = self.open_stop_rad - self.closed_stop_rad
        if not (0.0 < span < math.pi and self.jaw_reach_m > 0 and self.pad_offset_m >= 0):
            raise ValueError("claw needs increasing stops within half a turn, positive reach and nonnegative pads")
        width = 0.0 if self.item_width_m is None else self.item_width_m
        if width < 0 or not 0 <= 2 * self.pad_offset_m + width < self.jaw_reach_m * math.sin(span):
            raise ValueError("claw pads and item must fit inside the open jaw")
        if not all(math.isfinite(value) for value in (
            self.closed_stop_rad, self.open_stop_rad, self.jaw_reach_m, self.encoder_offset_rad,
        )):
            raise ValueError("claw stops, reach and encoder offset must be finite")
        if self.start_rad is not None and not self.contact_angle_rad <= self.start_rad <= self.open_stop_rad:
            raise ValueError("claw start must be between its obstructed close and open angles")

    @property
    def contact_angle_rad(self) -> float:
        opening = 2 * self.pad_offset_m + (self.item_width_m or 0.0)
        return self.closed_stop_rad + math.asin(opening / self.jaw_reach_m)


_PHYSICS_DT_S = 0.00025
_HOST_PERIOD_S = 0.01
_TIP_RADIUS_M = 0.004
# Stock sim2real.sim.homing.fullarm_plant's claw PD and winding drag.
_KP_NM_PER_RAD, _KD_NM_S, _BRAKE_NM_S = 6.0, 0.05, 0.02
_MAX_NM = 0.3


def _mjcf(world: ClawWorld) -> str:
    contact = ""
    if world.item_width_m is not None or world.pad_offset_m:
        width = 2 * world.pad_offset_m + (world.item_width_m or 0.0)
        surface = "item" if world.item_width_m is not None else "pads"
        # WHY a scalar contact with a +y normal: the jaw closes along its aperture axis, and
        # this model measures obstruction width. Tangential friction is outside its 1-DOF fit.
        contact = (f'<geom name="{surface}" type="plane" pos="0 {width - _TIP_RADIUS_M} 0"'
                   f' quat="1 -1 0 0" size="0.1 0.1 0.01" condim="1"'
                   f' solref="0.002 1" solimp="0.99 0.999 0.0001" />')
    tip_x = world.jaw_reach_m * math.cos(world.closed_stop_rad)
    tip_y = -world.jaw_reach_m * math.sin(world.closed_stop_rad)
    return f"""
    <mujoco model="claw">
      <compiler angle="radian"/>
      <option gravity="0 0 0" timestep="{_PHYSICS_DT_S}" integrator="implicitfast"/>
      <worldbody>
        {contact}
        <body name="jaw">
          <inertial pos="0 0 0" mass="0.10" diaginertia="0.00018 0.00018 0.00032"/>
          <joint name="claw" type="hinge" axis="0 0 1"
                 range="{world.closed_stop_rad} {world.open_stop_rad}" damping="0.02"
                 solreflimit="0.002 1" solimplimit="0.99 0.999 0.0001"/>
          <geom name="tip" type="sphere" pos="{tip_x} {tip_y} 0" size="{_TIP_RADIUS_M}"
                condim="1" solref="0.002 1" solimp="0.99 0.999 0.0001" />
        </body>
      </worldbody>
    </mujoco>
    """


class _ClawTwin:
    simulated = True
    period_s = _HOST_PERIOD_S

    def __init__(self, names: _JointNames, world: ClawWorld, cap_nm: float = _MAX_NM) -> None:
        import mujoco

        self._mj, self._names, self.world = mujoco, names, world
        self._cap_nm = float(cap_nm)
        self.model = mujoco.MjModel.from_xml_string(_mjcf(world))
        self.data = mujoco.MjData(self.model)
        self.data.qpos[0] = world.open_stop_rad if world.start_rad is None else world.start_rad
        self._offset = world.encoder_offset_rad
        self._seq = 0
        mujoco.mj_forward(self.model, self.data)

    def read(self) -> ServoState:
        angle = float(self.data.qpos[0])
        velocity = float(self.data.qvel[0])
        effort = float(self.data.qfrc_applied[0])
        names = self._names.table.names
        stamp = Header(stamp=float(self.data.time), frame_id="claw")
        self._seq += 1
        evidence = {
            "pad_offset_m": self.world.pad_offset_m,
            "closed_stop_rad": self.world.closed_stop_rad,
            "open_stop_rad": self.world.open_stop_rad,
        }
        if self.world.item_width_m is not None:
            evidence["item_width_m"] = self.world.item_width_m
        truth = GroundTruth(
            name=names, position=[angle], velocity=[velocity], effort=[effort],
            stop_effort=[float(self.data.qfrc_constraint[0])], source="mujoco-claw", meta=evidence, header=stamp,
        )
        return self._names.table.to_servos(ServoState(
            name=names, position=[angle + self._offset], velocity=[velocity], effort=[effort],
            header=stamp, seq=self._seq, truth=truth,
        ))

    def write(self, command: ServoCommand, defines: Mapping[str, float] | None = None) -> None:
        logical = self._names.command(command)
        definition = self._names.defines(defines)
        if definition:
            self._offset = definition["claw"] - float(self.data.qpos[0])

        def channel(name: str, default: float) -> float:
            values = getattr(logical, name)
            return default if values is None or math.isnan(values[0]) else float(values[0])

        target = float(logical.position[0]) - self._offset if len(logical) else math.nan
        mode = logical.mode_of("claw") if len(logical) else "stop"
        if mode == "position":
            kp, kd = channel("stiffness", _KP_NM_PER_RAD), channel("damping", _KD_NM_S)
            velocity, feedforward = channel("velocity", 0.0), channel("feedforward_effort", 0.0)
            cap = min(channel("max_effort", self._cap_nm), self._cap_nm)
        else:
            target, kp, velocity, feedforward = math.nan, 0.0, 0.0, 0.0
            kd = _BRAKE_NM_S if mode == "brake" else 0.0
            cap = self._cap_nm
        for _ in range(round(self.period_s / _PHYSICS_DT_S)):
            torque = kd * (velocity - float(self.data.qvel[0])) + feedforward
            if math.isfinite(target):
                torque += kp * (target - float(self.data.qpos[0]))
            self.data.qfrc_applied[0] = float(np.clip(torque, -cap, cap))
            self._mj.mj_step(self.model, self.data)

    def settings(self) -> dict[str, float]:
        """The configurable settings as the running twin uses them (HardwareInterface.configure's read back)."""
        return {"cap_nm": self._cap_nm}

    def configure(self, *, cap_nm: float) -> None:
        """A runtime write, like the board's maximum_torque register: the jaw stays where it is."""
        self._cap_nm = float(cap_nm)


@dataclass(frozen=True)
class ClawTwinConfig:
    """`cap_nm`: the claw servo's torque cap, at most the 0.3 N.m claw_jog commands (sim.homing.fullarm_plant)."""

    world: ClawWorld
    # WHY a declared cap (robot_models PEP 0005 conformance, hardware_interface_agent E004): every servo takes settings, and
    # the cap is the one every board has; its ceiling is the twin's own _MAX_NM, so a cap above it is refused, never clamped.
    cap_nm: float = _MAX_NM

    def settings(self) -> dict[str, Value]:
        """What HardwareInterface.configure may set, with its declared range."""
        return {"cap_nm": Value(float(self.cap_nm), "N.m", low=0.0, high=_MAX_NM,
                                source="claw_jog's 0.3 N.m command cap (sim.homing.fullarm_plant)")}

    def build(self, rd, config, parameters=None):
        mapping = _JointNames(config.joints, ("claw",), {"revolute_5": "claw"})
        return _ClawTwin(mapping, self.world, self.cap_nm)
