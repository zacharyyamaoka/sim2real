"""A joint-named UR5e twin over robot_controllers' stock MuJoCo bench."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field
from typing import Any

from robot_msgs._core import FrozenDict

from .fivebar_twin import _BenchTwin, _JointNames


@dataclass(frozen=True)
class Ur5eWorld:
    """Hidden model, load, board and encoder values for a single simulated UR5e."""

    start_q: Mapping[str, float] = field(default_factory=FrozenDict)
    encoder_offset: Mapping[str, float] = field(default_factory=FrozenDict)
    stops: Mapping[str, tuple[float, float]] = field(default_factory=FrozenDict)
    truth: Any = None  # stock Ur5eTruth
    payload_kg: float = 0.0
    board_config: Any = None
    timing: Any = None  # stock HostTiming
    model_factory: Any = None  # stock Ur5ePlant's model_factory for controlled geometric offsets
    seed: int = 0


@dataclass(frozen=True)
class Ur5eTwinConfig:
    world: Ur5eWorld

    def build(self, rd, config, parameters=None):
        from robot_controllers.bench.types import HostTiming
        from robot_controllers.bench.ur5e import UR5E_JOINTS, Ur5ePlant

        truth = {} if self.world.truth is None else {"truth": self.world.truth}
        plant = Ur5ePlant(board_config=self.world.board_config, model_factory=self.world.model_factory, **truth)
        mapping = _JointNames(config.joints, UR5E_JOINTS)
        return _BenchTwin(plant, mapping, self.world, self.world.timing or HostTiming(), "mujoco-ur5e")
