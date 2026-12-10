"""Whether, when and how one unit was homed."""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime
from typing import Any, ClassVar, Mapping

from ._checks import fields, text, utc, whole
from .homed_joint import HomedJoint
from .parameter_names import ENCODER_ZERO_OFFSET, key
from .unit_identity import UnitIdentity


@dataclass(frozen=True)
class HomedRecord:
    """Each joint's zero as the last homing found it, and the boot it was found on.

    WHY ``boot_id`` (Zach, 2026-11-14, "homed is state"): a homed zero is valid until the boards lose power, and only until
    then. ``boot_id`` is whatever identifies one power-up of the unit's boards (their uptime origin); a different boot id
    now means the zero is gone and the unit homes again, once. ``zero_generation`` counts how many times the zero has MOVED
    (robot_skills power_on.next_zero_generation): results taken under an older generation, such as a camera pose, are stale.
    """

    KIND: ClassVar[str] = "homed"
    SCHEMA: ClassVar[str] = "sim2real.unit-homed/1"

    unit: UnitIdentity
    description_hash: str
    boot_id: str
    zero_generation: int
    homed_utc: str
    joints: tuple[HomedJoint, ...]
    source_run: str = ""
    note: str = ""

    def __post_init__(self) -> None:
        if not isinstance(self.unit, UnitIdentity):
            raise TypeError("unit must be a UnitIdentity")
        text(self.description_hash, "description_hash")
        text(self.boot_id, "boot_id")
        whole(self.zero_generation, "zero_generation")
        utc(self.homed_utc, "homed_utc")
        text(self.source_run, "source_run", empty_ok=True)
        text(self.note, "note", empty_ok=True)
        joints = tuple(self.joints)
        if not joints or not all(isinstance(joint, HomedJoint) for joint in joints):
            raise ValueError("joints must hold at least one HomedJoint: a record with no zero says nothing was homed")
        names = [joint.joint for joint in joints]
        if len(set(names)) != len(names):
            raise ValueError(f"a joint appears twice: {names}")
        object.__setattr__(self, "joints", joints)

    @property
    def stamp(self) -> datetime:
        """When the unit was homed (UTC)."""
        return utc(self.homed_utc, "homed_utc")

    def overlay(self) -> dict[str, float]:
        """The plain ``key -> SI value`` pairs this record puts over a parameter set: each joint's zero offset."""
        return {key(joint.joint, ENCODER_ZERO_OFFSET): joint.zero_offset_rad for joint in self.joints}

    def to_dict(self) -> dict[str, Any]:
        return {"schema": self.SCHEMA, "unit": self.unit.to_dict(), "description_hash": self.description_hash, "boot_id": self.boot_id,
                "zero_generation": self.zero_generation, "homed_utc": self.homed_utc, "joints": [joint.to_dict() for joint in self.joints],
                "source_run": self.source_run, "note": self.note}

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> HomedRecord:
        data = fields(data, ("schema", "unit", "description_hash", "boot_id", "zero_generation", "homed_utc", "joints", "source_run", "note"),
                      "homed record")
        if data["schema"] != cls.SCHEMA:
            raise ValueError(f"not a {cls.SCHEMA} record: schema is {data['schema']!r}")
        if not isinstance(data["joints"], list):
            raise ValueError("joints must be a list")
        return cls(unit=UnitIdentity.from_dict(data["unit"]), description_hash=data["description_hash"], boot_id=data["boot_id"],
                   zero_generation=data["zero_generation"], homed_utc=data["homed_utc"],
                   joints=tuple(HomedJoint.from_dict(joint) for joint in data["joints"]), source_run=data["source_run"], note=data["note"])
