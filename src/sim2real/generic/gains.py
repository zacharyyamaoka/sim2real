"""A simulated board's PD gains, in the units AnalyticalConfig's `pid` takes (per revolution)."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class Gains:
    """`kp` N·m per revolution of error, `kd` N·m·s per revolution: the board's own units, as `AnalyticalConfig.pid`
    reads them (it divides by 2π). A deployment sets these; a generic part never does (PEP 0004 DeploymentOnly)."""

    kp: float = 400.0
    kd: float = 10.0
