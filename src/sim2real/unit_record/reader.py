"""The one reader: a unit's ``calibration/`` folder in, "calibrated? homed? with which values?" out."""

from __future__ import annotations

import os
from datetime import datetime, timedelta

from .calibration_record import CalibrationRecord
from .fresh import is_fresh
from .homed_record import HomedRecord
from .store import load_latest
from .unit_identity import UnitIdentity
from .unit_state import UnitState


def read_state(folder: str | os.PathLike[str], unit: UnitIdentity, description_hash: str, *, now: datetime, boot_id_now: str | None,
               max_calibration_age: timedelta | None = None, max_homed_age: timedelta | None = None) -> UnitState:
    """Load both latest records from ``folder`` and judge each for this unit, description, boot and time.

    Fails closed: no folder, no pointer, a corrupt file, another unit's record or a changed description all read
    ``calibrated`` / ``homed`` false, and ``UnitState.params(nominal)`` is then the nominal itself.
    """
    calibration = load_latest(folder, CalibrationRecord)
    homed = load_latest(folder, HomedRecord)
    calibration_verdict = is_fresh(calibration, unit, description_hash, max_calibration_age, now=now)
    homed_verdict = is_fresh(homed, unit, description_hash, max_homed_age, now=now, boot_id_now=boot_id_now)
    return UnitState(calibration=calibration_verdict, homing=homed_verdict,
                     calibration_record=calibration.record if calibration_verdict.fresh else None,
                     homed_record=homed.record if homed_verdict.fresh else None)
