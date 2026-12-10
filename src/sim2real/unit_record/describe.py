"""A record as lines a person reads: angles in degrees (Zach, 2026-11-11), everything else as stored."""

from __future__ import annotations

import math

from .calibration_record import CalibrationRecord
from .homed_record import HomedRecord


def shown(value: float, unit: str) -> str:
    """``value`` for display. Angle units become degrees; the stored value is untouched."""
    if unit == "rad":
        return f"{math.degrees(value):.3f} deg"
    if unit.endswith("/rad"):
        return f"{value * math.pi / 180:.6g} {unit[:-4]}/deg"
    return f"{value:.6g}" if unit == "1" else f"{value:.6g} {unit}"  # "1" marks a plain ratio or sign: no unit to show


def describe(record: CalibrationRecord | HomedRecord) -> str:
    """One line per value, with basis, run and date; for logs, reports and a terminal."""
    head = f"unit {record.unit.unit_id} (board {record.unit.board_uuid_prefix}; parts {', '.join(record.unit.part_ids) or 'none named'})"
    if isinstance(record, CalibrationRecord):
        lines = [f"calibration of {record.created_utc}, {head}"]
        lines += [f"  {key}: {shown(item.value, item.unit)}  [{item.basis}, {item.source_run}, {item.date}]" for key, item in record.values.items()]
        return "\n".join(lines)
    lines = [f"homed {record.homed_utc} on boot {record.boot_id} (zero generation {record.zero_generation}), {head}"]
    lines += [f"  {joint.joint}: zero offset {shown(joint.zero_offset_rad, 'rad')}, repeat spread {shown(joint.spread_rad, 'rad')} "
              f"over {joint.n_evidence} measurements; {joint.method}" for joint in record.joints]
    return "\n".join(lines)
