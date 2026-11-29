"""Closed-chain BAM five-bar twin, lifted from the pilot's device-free run at bam_ws c9014aeb5."""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass, field
from typing import Any

import numpy as np

from robot_msgs._core import FrozenDict
from robot_msgs.control import GroundTruth, ServoCommand, ServoState

# Bundle 09374d7 at bam_ws c9014aeb5, homing/bam_fb_v2.py. The local rack runtime predates that recipe.
PILOT_STOPS = FrozenDict({
    "j1": (-1.570313, 1.570368),
    "j2": (-1.571274, 2.181662),
    "c1": (-1.966836, 3.451798),
    "w1": (-2.964437, 2.964437),
    "w2": (-2.96442, 2.96442),
    "w3": (-2.96442, 2.96442),
})
BAM_JOINT_ROLES = FrozenDict(dict(zip(
    ("revolute_3", "revolute_6", "revolute_7", "revolute_11", "revolute_14", "revolute_17", "revolute_5"),
    ("j1", "j2", "c1", "w1", "w2", "w3", "claw"),
    strict=True,
)))


@dataclass(frozen=True)
class FivebarWorld:
    """Simulator truth in joint coordinates. The pilot model has stops but no claw or belt."""

    start_q: Mapping[str, float] = field(default_factory=FrozenDict)
    encoder_offset: Mapping[str, float] = field(default_factory=FrozenDict)
    stops: Mapping[str, tuple[float, float]] = field(default_factory=lambda: FrozenDict(PILOT_STOPS))
    truth: Any = None  # stock FivebarTruth, including per-link mass factors
    payload_kg: float = 0.0
    board_config: Any = None  # stock BoardConfig
    timing: Any = None  # stock HostTiming. The pilot ran 50 Hz.
    seed: int = 0


def _degrees(**degrees: float) -> FrozenDict:
    return FrozenDict({joint: math.radians(value) for joint, value in degrees.items()})


FIVEBAR_WORLDS = FrozenDict({
    "sleep": FivebarWorld(
        _degrees(j1=-2.0, j2=6.0, c1=98.0415, w1=-140.0, w2=90.0, w3=0.0),
        _degrees(j1=7.3, j2=-12.1, c1=36.0, w1=-36.0, w2=18.4, w3=-5.2),
    ),
    "stretched": FivebarWorld(
        _degrees(j1=-20.0, j2=-24.754, c1=-14.668, w1=40.0, w2=-60.0, w3=120.0),
        _degrees(j1=-36.0, j2=72.0, c1=-9.9, w1=12.0, w2=-36.0, w3=36.0),
    ),
})


class _JointNames:
    """JointTable owns wire addresses/signs; this mapping only names the plant's axes."""

    def __init__(self, table, plant_names, aliases=FrozenDict()) -> None:
        self.table = table
        self.to_plant = {}
        for joint in table.names:
            tail = joint.rsplit("/", 1)[-1]
            self.to_plant[joint] = aliases.get(tail, tail)
        self.to_joint = {plant: joint for joint, plant in self.to_plant.items()}
        if set(self.to_joint) != set(plant_names) or len(self.to_joint) != len(table.names):
            raise ValueError(f"twin expects plant joints {tuple(plant_names)}, got {tuple(table.names)}")
        self.rows = tuple(plant_names.index(self.to_plant[joint]) for joint in table.names)

    def command(self, wire: ServoCommand) -> ServoCommand:
        logical = self.table.to_joints(wire)
        return logical.replace(name=tuple(self.to_plant[name] for name in logical.name))

    def defines(self, wire: Mapping[str, float] | None) -> dict[str, float]:
        definitions = {}
        for key, value in (wire or {}).items():
            joint = self.table.joint_at(key)
            servo = self.table.joints[joint]
            logical = servo.sign * float(value) + servo.offset_rad
            if not math.isfinite(logical):
                raise ValueError(f"define for {joint!r} must be finite")
            definitions[self.to_plant[joint]] = logical
        return definitions


def _pose(position, wxyz):
    from robot_msgs.geometry import Point, Pose, Quaternion

    return Pose(position=Point(x=float(position[0]), y=float(position[1]), z=float(position[2])),
                orientation=Quaternion(x=float(wxyz[1]), y=float(wxyz[2]), z=float(wxyz[3]), w=float(wxyz[0])))


class _BenchTwin:
    """Use the stock plant's bus and sampled truth for both bench-based twins."""

    simulated = True

    def __init__(self, plant, names: _JointNames, world, timing, source: str) -> None:
        from robot_controllers.bench.types import Scene

        self.plant, self._names, self._source = plant, names, source
        axes = plant.joint_names
        for field_name in ("start_q", "encoder_offset", "stops"):
            unknown = set(getattr(world, field_name)) - set(axes)
            if unknown:
                raise ValueError(f"{source}: {field_name} names unknown axes {sorted(unknown)}")
        self._offset = np.array([float(world.encoder_offset.get(joint, 0.0)) for joint in axes])
        start = tuple(float(world.start_q.get(joint, nominal)) for joint, nominal in zip(axes, plant.home_q, strict=True))
        if not (np.isfinite(start).all() and np.isfinite(self._offset).all()):
            raise ValueError(f"{source}: starting angles and encoder offsets must be finite")
        stops = tuple((axes.index(joint), angle, side)
                      for joint, limits in world.stops.items()
                      for angle, side in zip(limits, ("lower", "upper"), strict=True))
        plant.reset(Scene(start_q=start, stops=stops, payload_kg=world.payload_kg), world.seed, timing=timing)
        self.period_s = timing.period_s
        # WHY start on a positive sample: the stock bus can reply with pre-roll rows before its first host tick.
        self._time = max(self.period_s, timing.reply_delay_s + plant._dt)
        plant.advance(self._time)
        self._index = {joint: index for index, joint in enumerate(axes)}
        self._brake_gain = np.asarray(plant.board_config.kd_nm_s_rad, dtype=float)

    def read(self) -> ServoState:
        sample = self.plant.read()
        return self._sample(sample)

    def _sample(self, sample: ServoState) -> ServoState:
        plant = self.plant
        rows = list(self._names.rows)
        # WHY index the plant's recorded row directly: samples() would copy the whole run on every read.
        tick = round(sample.header.stamp / plant._dt)
        truth = GroundTruth(
            name=self._names.table.names,
            position=plant._q[tick, rows],
            velocity=plant._qd[tick, rows],
            effort=plant._tau[tick, rows],
            stop_effort=plant._tau_stop[tick, rows] if plant._stops else None,
            source=self._source,
            meta=dict(zip(("tool_x_m", "tool_y_m", "tool_z_m"), plant._tool_pos[tick], strict=True)),
            header=sample.header,
        )
        logical = sample.replace(
            name=truth.name,
            position=(sample.position + self._offset)[rows],
            velocity=sample.velocity[rows],
            effort=sample.effort[rows],
            fault=sample.fault[rows],
            truth=truth,
        )
        return self._names.table.to_servos(logical)

    def write(self, command: ServoCommand, defines: Mapping[str, float] | None = None) -> None:
        logical = self._names.command(command)
        indices = np.array([self._index[joint] for joint in logical.name], dtype=int)
        size = len(indices)

        def values(field: str, default: float) -> np.ndarray:
            value = getattr(logical, field)
            return np.full(size, default) if value is None else np.array(value, copy=True)

        position = logical.position - self._offset[indices]
        velocity, effort = values("velocity", 0.0), values("feedforward_effort", 0.0)
        stiffness, damping, cap = values("stiffness", math.nan), values("damping", math.nan), values("max_effort", math.nan)
        # WHY translate here: the bench boards speak PD only. Winding shorting is passive damping.
        for row, mode in enumerate(logical.mode or ("position",) * size):
            if mode in ("stop", "brake"):
                position[row], velocity[row], effort[row], stiffness[row] = math.nan, 0.0, 0.0, 0.0
                damping[row] = self._brake_gain[indices[row]] if mode == "brake" else 0.0
                cap[row] = math.nan if mode == "brake" else 0.0
        mapped_defines = {j: q - self._offset[self._index[j]] for j, q in self._names.defines(defines).items()}
        self.plant.write(logical.replace(
            position=position, velocity=velocity, feedforward_effort=effort,
            stiffness=stiffness, damping=damping, max_effort=cap, mode=None,
            header=logical.header.replace(stamp=self._time),
        ), mapped_defines)
        self._time += self.period_s
        self.plant.advance(self._time)

    def tool_pose(self):
        """Current tool pose in the simulated robot's base frame, for camera truth."""
        plant = self.plant
        quat = np.zeros(4)
        plant._mujoco.mju_mat2Quat(quat, plant._data.site_xmat[plant._tool_site])
        return _pose(plant._data.site_xpos[plant._tool_site], quat)


@dataclass(frozen=True)
class FivebarTwinConfig:
    world: FivebarWorld

    def build(self, rd, config, parameters=None):
        from robot_controllers.bench.fivebar import FIVEBAR_JOINTS, FivebarPlant
        from robot_controllers.bench.types import HostTiming

        truth = {} if self.world.truth is None else {"truth": self.world.truth}
        plant = FivebarPlant(board_config=self.world.board_config, **truth)
        mapping = _JointNames(config.joints, FIVEBAR_JOINTS, BAM_JOINT_ROLES)
        return _BenchTwin(plant, mapping, self.world, self.world.timing or HostTiming(rate_hz=50.0), "mujoco-fivebar")
