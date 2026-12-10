"""One value a calibration found."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Mapping

from ._checks import day, fields, real, text

# How the value was arrived at, strongest first (robot_msgs Basis uses the same words):
#   measured    read directly off the unit (an encoder reading at a known pose)
#   identified  fitted from the unit's recorded motion
#   estimated   derived from other values or a model, not from this unit's data
BASES = ("measured", "identified", "estimated")
# WHY refused at the door (Zach, 2026-11-11): data stays SI; a degree in a record is a unit bug waiting for a reader.
NOT_SI = ("deg", "degree", "degrees", "mrad", "mm", "rpm")


@dataclass(frozen=True)
class FittedValue:
    """``value`` in SI ``unit``, how it was arrived at (``basis``), the run that produced it and the day it did."""

    value: float
    unit: str
    basis: str
    source_run: str
    date: str

    def __post_init__(self) -> None:
        object.__setattr__(self, "value", real(self.value, "value"))
        text(self.unit, "unit")
        if any(part in NOT_SI for part in self.unit.replace("/", ".").split(".")):
            raise ValueError(f"unit {self.unit!r} is not SI: records hold radians, metres, seconds (degrees only at display)")
        if self.basis not in BASES:
            raise ValueError(f"basis must be one of {BASES}, got {self.basis!r}")
        text(self.source_run, "source_run")
        day(self.date, "date")

    def to_dict(self) -> dict[str, Any]:
        return {"value": self.value, "unit": self.unit, "basis": self.basis, "source_run": self.source_run, "date": self.date}

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> FittedValue:
        data = fields(data, ("value", "unit", "basis", "source_run", "date"), "fitted value")
        return cls(data["value"], data["unit"], data["basis"], data["source_run"], data["date"])
