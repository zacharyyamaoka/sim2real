"""Contact-rich five-bar, wrist and claw behind the stock homing simulation."""

from __future__ import annotations

import math
from collections.abc import Mapping
from copy import copy
from dataclasses import dataclass, field
from typing import TYPE_CHECKING

import numpy as np

from robot_msgs._core import FrozenDict
from robot_msgs.control import GroundTruth, ServoCommand, ServoState

from .fivebar_twin import BAM_JOINT_ROLES, _JointNames, _pose

if TYPE_CHECKING:
    from sim2real.sim.homing.fullarm_plant import ArmStart


@dataclass(frozen=True)
class FullArmContactWorld:
    """Stock homing world with optional physical contact and encoder offsets."""

    start: ArmStart | None = None
    kind: str = "B0"
    truth: str = "cad"
    belt_top_m: float | None = None
    belt_tilt_rad: tuple[float, float] = (0.0, 0.0)
    encoder_offset: Mapping[str, float] = field(default_factory=FrozenDict)
    settle_s: float = 0.5
    cogging: bool = True
    start_held: bool = False
    c1_contact_offset_rad: float = 0.0


@dataclass(frozen=True)
class _Push:
    joint: str
    torque_nm: float
    until_s: float


class _FullArmTwin:
    simulated = True

    def __init__(self, plant, names: _JointNames, model, world: FullArmContactWorld) -> None:
        from sim2real.sim.homing import fullarm_plant as stock

        self.plant, self._names, self._mj = plant, names, model
        self.period_s = stock.CONTROL_DT
        self._belt_id = plant.rig.model.geom(stock.BELT).id
        self._tool_id = model.mj_name2id(plant.rig.model, model.mjtObj.mjOBJ_SITE, "tool")
        self._tool_body = int(plant.rig.model.jnt_bodyid[plant.rig.model.joint(stock.CLAW).id])
        self._dof = {joint: plant.rig.dof_adr(role) if joint != stock.CLAW else plant.claw_dof
                     for joint, role in stock.ROLE.items()}
        self._brake_gain = {joint: stock.fh.WRIST_BRAKE_NM_S for joint in stock.JOINTS}
        for joint in stock.FIVEBAR:
            self._brake_gain[joint] = plant.sim.states[stock.ROLE[joint]].drive.config.kd / math.tau
        self._brake_gain[stock.CLAW] = stock.CLAW_BRAKE_NM_S
        self._board_cap = stock.BOARD_MAX_NM
        self._modes: dict[str, str] = {}
        self._efforts: dict[str, float] = {}
        self._pushes: list[_Push] = []
        self._truth_velocity = np.zeros(len(stock.JOINTS))
        self._seq = 0
        for joint, value in world.encoder_offset.items():
            tail = joint.rsplit("/", 1)[-1]
            axis = _STOCK_ALIAS.get(tail, tail)
            if axis not in plant.hidden or not math.isfinite(float(value)):
                raise ValueError(f"fullarm encoder offset requires a stock joint and finite radians: {joint!r}={value!r}")
            plant.hidden[axis] = -float(value)
        # WHY this hook: RigSim clears qfrc_applied on every physics step. Add external torque after
        # the stock contact model and board torques have populated this step.
        plant.sim.pre_step = self._pre_step

    def _pre_step(self, data) -> None:
        self.plant._pre_step(data)
        for joint, mode in self._modes.items():
            if mode == "brake":
                dof = self._dof[joint]
                data.qfrc_applied[dof] -= self._brake_gain[joint] * float(data.qvel[dof])
        for joint, torque in self._efforts.items():
            data.qfrc_applied[self._dof[joint]] += torque
        for push in self._pushes:
            if data.time < push.until_s and self._modes.get(push.joint, "stop") == "stop":
                data.qfrc_applied[self._dof[push.joint]] += push.torque_nm

    def push(self, joint: str, *, torque_nm: float, duration_s: float) -> None:
        """Schedule one joint-frame push, applied only to an unpowered, unbraked joint."""
        axis = self._names.to_plant[joint]
        torque, duration = float(torque_nm), float(duration_s)
        if not (math.isfinite(torque) and math.isfinite(duration) and duration > 0.0):
            raise ValueError("push needs finite torque and a finite positive duration")
        self._pushes.append(_Push(axis, torque, self.plant.time + duration))

    def _truth_positions(self) -> np.ndarray:
        return np.array([self.plant._link(axis) for axis in self.plant.joint_names])

    def read(self) -> ServoState:
        state = self.plant.state()
        axes = self._names.table.names
        rows = list(self._names.rows)
        self._seq += 1
        effort = np.array(state.effort, copy=True)
        for index, joint in enumerate(self.plant.joint_names):
            if joint in self._efforts:
                effort[index] = self._efforts[joint]
            elif self._modes.get(joint) == "brake":
                effort[index] = -self._brake_gain[joint] * float(self.plant.sim.data.qvel[self._dof[joint]])
        truth = GroundTruth(
            name=axes, position=self._truth_positions()[rows], velocity=self._truth_velocity[rows],
            effort=effort[rows], source="mujoco-fullarm-contact", header=state.header,
            meta={"belt_top_m": self.plant.belt_top_m,
                  "belt_contact": bool(self.plant.belt_contacts()),
                  "self_contact": bool(self.plant.self_contacts())},
        )
        return self._names.table.to_servos(ServoState(
            name=axes, position=state.position[rows], velocity=state.velocity[rows],
            effort=effort[rows], header=state.header, seq=self._seq, truth=truth,
        ))

    def write(self, command: ServoCommand, defines: Mapping[str, float] | None = None) -> None:
        logical = self._names.command(command)
        definitions = self._names.defines(defines)
        position = np.array(logical.position, copy=True)
        cap = np.full(len(logical), math.nan) if logical.max_effort is None else np.array(logical.max_effort, copy=True)
        self._modes.clear()
        self._efforts.clear()
        for row, (joint, mode) in enumerate(zip(logical.name, logical.mode or ("position",) * len(logical), strict=True)):
            if math.isnan(cap[row]):
                cap[row] = self._board_cap[joint]
            if mode != "position":
                position[row] = math.nan
                cap[row] = 0.0
            elif not math.isfinite(position[row]):
                applied = 0.0 if logical.feedforward_effort is None else float(logical.feedforward_effort[row])
                limit = min(cap[row], self._board_cap[joint])
                effort = float(np.clip(applied, -limit, limit))
                if effort != 0.0:
                    self._efforts[joint] = effort
                else:
                    mode = "stop"
            self._modes[joint] = mode
        before = self._truth_positions()
        self.plant.tick(logical.replace(position=position, max_effort=cap), self.period_s, definitions)
        self._truth_velocity = (self._truth_positions() - before) / self.period_s
        self._pushes = [push for push in self._pushes if push.until_s > self.plant.time]

    def belt_plane(self):
        """Physical belt-top plane in the simulation's base frame."""
        from robot_msgs.shape import Plane

        data = self.plant.sim.data
        normal = data.geom_xmat[self._belt_id].reshape(3, 3)[:, 2]
        point = data.geom_xpos[self._belt_id] + normal * self.plant.rig.model.geom_size[self._belt_id, 2]
        return Plane.from_point_normal(point, normal)

    def contacts(self) -> tuple[str, ...]:
        """Contact pairs from the stock contact scene at the current tick."""
        return tuple(self.plant.contacts())

    def tool_pose(self):
        """The simulated tool site, or the claw body frame when the stock scene has no site."""
        data = self.plant.sim.data
        if self._tool_id < 0:
            return _pose(data.xpos[self._tool_body], data.xquat[self._tool_body])
        quat = np.zeros(4)
        self._mj.mju_mat2Quat(quat, data.site_xmat[self._tool_id])
        return _pose(data.site_xpos[self._tool_id], quat)


_STOCK_ALIAS = FrozenDict({role: joint for joint, role in BAM_JOINT_ROLES.items()})


def _shift_c1_upper_stop(mujoco, model, name: str, angle: float) -> None:
    joint = model.joint(name)
    moving = model.geom(f"stopprim_{name}_upper_moving")
    if moving.bodyid[0] != joint.bodyid[0]:
        raise ValueError(f"{name} upper stop must be on the hinge body")

    # WHY rotate the moving surface backwards: the joint must travel the requested extra
    # angle to touch it, while the encoder, the linkage and the opposite stop stay put.
    rotation = np.empty(4)
    displacement = np.empty(3)
    orientation = np.empty(4)
    mujoco.mju_axisAngle2Quat(rotation, joint.axis, -angle)
    mujoco.mju_rotVecQuat(displacement, moving.pos - joint.pos, rotation)
    mujoco.mju_mulQuat(orientation, rotation, moving.quat)
    moving.pos[:] = joint.pos + displacement
    moving.quat[:] = orientation
    model.geom_sameframe[moving.id] = mujoco.mjtSameFrame.mjSAMEFRAME_NONE


@dataclass(frozen=True)
class FullArmContactTwinConfig:
    world: FullArmContactWorld

    def build(self, rd, config, parameters=None):
        import mujoco

        from sim2real.sim.homing import fullarm_plant as stock

        mapping = _JointNames(config.joints, stock.JOINTS, _STOCK_ALIAS)
        world = self.world
        plant = stock.FullArmHomingPlant(
            world.kind, world.truth, belt_top_m=world.belt_top_m,
            cogging=world.cogging, settle_s=world.settle_s,
            start_held=world.start_held, limp_brakes=False,
        )
        # WHY clone before reset: stock rigs are cached and reset writes the belt pose and contact parameters.
        plant.rig = copy(plant.rig)
        plant.rig.model = copy(plant.rig.model)
        model = plant.rig.model
        roll, pitch = map(float, world.belt_tilt_rad)
        if not (math.isfinite(roll) and math.isfinite(pitch)):
            raise ValueError("fullarm belt tilt must be finite")
        c1_offset = float(world.c1_contact_offset_rad)
        if not math.isfinite(c1_offset):
            raise ValueError("fullarm C1 contact offset must be finite")
        if c1_offset:
            _shift_c1_upper_stop(mujoco, model, stock.C1, c1_offset)
        # The stock contact scene compiles the belt flat with its top at zero.
        belt_relocated = world.belt_top_m not in (None, 0.0)
        if roll or pitch or belt_relocated:
            # WHY bypass the midphase only in this world: the compiled static tree still
            # bounds the stock belt pose and can discard overlapping pairs after relocation.
            model.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_MIDPHASE)
        if roll or pitch:
            belt = model.geom(stock.BELT)
            mujoco.mju_euler2Quat(belt.quat, np.array([roll, pitch, 0.0]), "XYZ")
            # WHY clear the compiled shortcut: this geom used to share its body's rotation.
            model.geom_sameframe[belt.id] = mujoco.mjtSameFrame.mjSAMEFRAME_NONE
        default_start = stock.ArmStart("near READY", 69.1, 127.4, (45.6, -91.7, 57.8), 14.8, j1_deg=-2.3)
        plant.reset(world.start or default_start)
        return _FullArmTwin(plant, mapping, mujoco, world)
