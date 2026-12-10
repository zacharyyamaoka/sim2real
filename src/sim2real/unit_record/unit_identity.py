"""Which physical unit a record belongs to."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Mapping

from ._checks import fields, text


@dataclass(frozen=True)
class UnitIdentity:
    """One physical unit: the board that answers on the bus plus the parts bolted to it.

    ``unit_id`` is the Deployment DB's key (``"moteus:e68d08fb"``), ``board_uuid_prefix`` what the board itself reports
    (hardware.py ``identity["uuid_prefix"]``), ``part_ids`` the robotparts ids the hardware folder names.
    WHY the parts are part of the identity: a new gearbox on the same board is a different mechanism, so its friction,
    backlash and zero must be found again.
    """

    unit_id: str
    board_uuid_prefix: str
    part_ids: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        text(self.unit_id, "unit_id")
        text(self.board_uuid_prefix, "board_uuid_prefix")
        object.__setattr__(self, "part_ids", tuple(text(part, "part id") for part in self.part_ids))

    def difference(self, other: UnitIdentity) -> str:
        """In words, how ``other`` differs from this unit; empty when it is the same unit. Part order does not matter."""
        out = []
        if self.unit_id != other.unit_id:
            out.append(f"unit id {self.unit_id} is not {other.unit_id}")
        if self.board_uuid_prefix != other.board_uuid_prefix:
            out.append(f"board uuid {self.board_uuid_prefix} is not {other.board_uuid_prefix}")
        if sorted(self.part_ids) != sorted(other.part_ids):
            mine, theirs = set(self.part_ids), set(other.part_ids)
            out.append(f"parts differ: record has {sorted(mine - theirs)}, asked for {sorted(theirs - mine)}")
        return "; ".join(out)

    def to_dict(self) -> dict[str, Any]:
        return {"unit_id": self.unit_id, "board_uuid_prefix": self.board_uuid_prefix, "part_ids": list(self.part_ids)}

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> UnitIdentity:
        data = fields(data, ("unit_id", "board_uuid_prefix", "part_ids"), "unit")
        if not isinstance(data["part_ids"], list):
            raise ValueError("unit.part_ids must be a list")
        return cls(data["unit_id"], data["board_uuid_prefix"], tuple(data["part_ids"]))
