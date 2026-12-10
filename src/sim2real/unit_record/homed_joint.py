"""One joint's zero as a homing run found it."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Mapping

from ._checks import fields, real, text, whole


@dataclass(frozen=True)
class HomedJoint:
    """``joint angle = sign * (board angle) + zero_offset_rad``, valid on the boot that measured it.

    ``spread_rad`` is max minus min of the repeated measurements (0 for a single one): how well the zero repeated, never its
    error against truth. ``method`` says in words how it was found. The fields mirror robot_models.homing.JointZero
    (offset_rad, spread_rad, n_evidence) so a HomingResult maps onto this without loss of what must survive.
    """

    joint: str
    zero_offset_rad: float
    spread_rad: float
    method: str
    n_evidence: int = 0

    def __post_init__(self) -> None:
        text(self.joint, "joint")
        object.__setattr__(self, "zero_offset_rad", real(self.zero_offset_rad, "zero_offset_rad"))
        object.__setattr__(self, "spread_rad", real(self.spread_rad, "spread_rad"))
        if self.spread_rad < 0:
            raise ValueError(f"spread_rad must not be negative, got {self.spread_rad}")
        text(self.method, "method")
        whole(self.n_evidence, "n_evidence")

    def to_dict(self) -> dict[str, Any]:
        return {"joint": self.joint, "zero_offset_rad": self.zero_offset_rad, "spread_rad": self.spread_rad, "method": self.method,
                "n_evidence": self.n_evidence}

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> HomedJoint:
        data = fields(data, ("joint", "zero_offset_rad", "spread_rad", "method", "n_evidence"), "homed joint")
        return cls(data["joint"], data["zero_offset_rad"], data["spread_rad"], data["method"], data["n_evidence"])
