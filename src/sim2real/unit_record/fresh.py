"""May this record be used now, for this unit, on this description, on this boot?"""

from __future__ import annotations

from datetime import datetime, timedelta

from .calibration_record import CalibrationRecord
from .freshness import Freshness
from .homed_record import HomedRecord
from .loaded_record import LoadedRecord
from .unit_identity import UnitIdentity

# A record stamped a little ahead of the reader's clock is two clocks disagreeing; further ahead is a fault, not a fresh record.
CLOCK_SLACK = timedelta(minutes=5)


def is_fresh(record: CalibrationRecord | HomedRecord | LoadedRecord | None, unit: UnitIdentity, description_hash: str,
             max_age: timedelta | None, *, now: datetime, boot_id_now: str | None = None) -> Freshness:
    """A typed verdict with its reason. Fresh only when every check holds; anything missing is a no.

    ``record``: a record, what :func:`load_latest` returned, or None. ``unit`` / ``description_hash``: what the caller is
    running NOW. ``max_age``: None for no age limit. ``now``: timezone-aware. ``boot_id_now``: the boards' boot identity now;
    it is read for a :class:`HomedRecord` only (None there means the boards cannot tell, which counts as a power cycle) and
    plays no part in a calibration verdict.
    """
    if now.tzinfo is None:
        raise TypeError("now must be timezone-aware")
    if isinstance(record, LoadedRecord):
        if record.record is None:
            return Freshness(False, "corrupt" if record.code == "corrupt" else "missing", record.reason)
        record = record.record
    if record is None:
        return Freshness(False, "missing", "no record")
    if not isinstance(record, (CalibrationRecord, HomedRecord)):
        return Freshness(False, "corrupt", f"not a record: {type(record).__name__}")
    what = record.KIND
    difference = record.unit.difference(unit)
    if difference:
        return Freshness(False, "wrong_unit", f"the {what} record is for another unit ({difference})")
    if record.description_hash != description_hash:
        return Freshness(False, "description_changed",
                         f"the {what} record was made against description {record.description_hash}, this is {description_hash}")
    if isinstance(record, HomedRecord):
        # WHY (Zach, 2026-11-14): homed is state, valid until the next power loss; home once per power-up.
        if boot_id_now is None:
            return Freshness(False, "boot_unknown", f"the boards cannot tell their boot (homed on {record.boot_id}): counts as a power cycle")
        if str(boot_id_now) != record.boot_id:
            return Freshness(False, "new_boot", f"power cycled since homing: homed on boot {record.boot_id}, the boards are now on {boot_id_now}")
    age = now - record.stamp
    if age < -CLOCK_SLACK:
        return Freshness(False, "from_the_future", f"the {what} record is stamped {record.stamp.isoformat()}, after now ({now.isoformat()})")
    if max_age is not None and age > max_age:
        return Freshness(False, "too_old", f"the {what} record is {age} old, the limit is {max_age}")
    return Freshness(True, "fresh", f"the {what} record of {record.stamp.isoformat()} is for this unit, description and boot")
