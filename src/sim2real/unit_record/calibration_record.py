"""What a calibration found for one unit."""

from __future__ import annotations

from dataclasses import dataclass, field
from datetime import datetime
from types import MappingProxyType
from typing import Any, ClassVar, Mapping

from ._checks import fields, text, utc
from .fitted_value import FittedValue
from .parameter_names import JOINT_SIGN, UNITS, name_of
from .unit_identity import UnitIdentity


@dataclass(frozen=True)
class CalibrationRecord:
    """The values a calibration fitted for ONE unit, against ONE nominal description.

    ``values`` maps ``"<joint>.<name>"`` to a :class:`FittedValue` (names: ``parameter_names``). ``description_hash`` names the
    nominal description the values were fitted against: applied to any other description they are stale.
    A calibration outlives power cycles; whether the unit is homed on this boot is :class:`HomedRecord`'s question.
    """

    KIND: ClassVar[str] = "calibration"
    SCHEMA: ClassVar[str] = "sim2real.unit-calibration/1"

    unit: UnitIdentity
    description_hash: str
    created_utc: str
    values: Mapping[str, FittedValue]
    source_run: str = ""
    note: str = ""

    def __post_init__(self) -> None:
        if not isinstance(self.unit, UnitIdentity):
            raise TypeError("unit must be a UnitIdentity")
        text(self.description_hash, "description_hash")
        utc(self.created_utc, "created_utc")
        text(self.source_run, "source_run", empty_ok=True)
        text(self.note, "note", empty_ok=True)
        if not isinstance(self.values, Mapping):
            raise TypeError("values must map '<joint>.<name>' to a FittedValue")
        for key, item in self.values.items():
            text(key, "value key")
            if "." not in key or key.startswith(".") or key.endswith("."):
                raise ValueError(f"value key must be '<joint>.<name>', got {key!r}")
            if not isinstance(item, FittedValue):
                raise TypeError(f"{key} must be a FittedValue, got {type(item).__name__}")
            name = name_of(key)
            if name in UNITS and item.unit != UNITS[name]:
                raise ValueError(f"{key} is stored in {UNITS[name]!r}, got {item.unit!r}")
            if name == JOINT_SIGN and item.value not in (1.0, -1.0):
                raise ValueError(f"{key} must be +1 or -1, got {item.value!r}")
        # sorted + read-only: two records with the same values are equal and serialise to the same bytes
        object.__setattr__(self, "values", MappingProxyType({key: self.values[key] for key in sorted(self.values)}))

    @property
    def stamp(self) -> datetime:
        """When the record was made (UTC)."""
        return utc(self.created_utc, "created_utc")

    def overlay(self) -> dict[str, float]:
        """The plain ``key -> SI value`` pairs this record puts over a nominal parameter set."""
        return {key: item.value for key, item in self.values.items()}

    def to_dict(self) -> dict[str, Any]:
        return {"schema": self.SCHEMA, "unit": self.unit.to_dict(), "description_hash": self.description_hash,
                "created_utc": self.created_utc, "values": {key: item.to_dict() for key, item in self.values.items()},
                "source_run": self.source_run, "note": self.note}

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> CalibrationRecord:
        data = fields(data, ("schema", "unit", "description_hash", "created_utc", "values", "source_run", "note"), "calibration record")
        if data["schema"] != cls.SCHEMA:
            raise ValueError(f"not a {cls.SCHEMA} record: schema is {data['schema']!r}")
        if not isinstance(data["values"], Mapping):
            raise ValueError("values must be an object")
        return cls(unit=UnitIdentity.from_dict(data["unit"]), description_hash=data["description_hash"], created_utc=data["created_utc"],
                   values={key: FittedValue.from_dict(item) for key, item in data["values"].items()},
                   source_run=data["source_run"], note=data["note"])
