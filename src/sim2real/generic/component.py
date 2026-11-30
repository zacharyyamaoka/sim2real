"""One component of a description built from generic parts: what RobotTwin.from_robot_description reads by attribute."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field
from types import MappingProxyType
from typing import Any


@dataclass(frozen=True)
class GenericComponent:
    """A part placed in a robot: its id, its sim2real type, its parent, its values (robot_msgs Values) and its part id.

    `part` is robot_models' generic id (``generic/<type>``) for a generic part, so the label travels with the
    component into a twin (`Instance.part`) and a HardwareInterface (`.description`).
    """

    id: str
    title: str
    type: str                 # a sim2real type id, or "deployment" for the structural root
    parent: str | None
    parameters: Mapping[str, Any] = field(default_factory=dict)
    binds: Mapping[str, str] = field(default_factory=dict)
    part: str | None = None

    def __post_init__(self) -> None:
        object.__setattr__(self, "parameters", MappingProxyType(dict(self.parameters)))
        object.__setattr__(self, "binds", MappingProxyType(dict(self.binds)))

    @property
    def is_generic(self) -> bool:
        return bool(self.part) and str(self.part).startswith("generic/")
