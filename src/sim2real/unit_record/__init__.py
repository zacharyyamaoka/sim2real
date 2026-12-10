"""Per-unit records: what a calibration found for ONE unit, and whether / when that unit was homed.

    from sim2real.unit_record import read_state, calibration_dir
    state = read_state(calibration_dir(hardware_folder), unit, description_hash, now=now, boot_id_now=boot_id)
    state.calibrated, state.homed          # plain booleans; state.calibration.reason says why not
    params = state.params(nominal)         # nominal, with whatever is fresh applied; nominal itself is untouched

One contract, one home on disk (``<hardware folder>/calibration/``: dated files + ``latest.json``), one reader (this
package). Standard library only, so any process can read a record. Decision record:
docs/peps/0002-per-unit-calibration-and-homed-record.md; gate: tests/test_unit_record.py.
"""

from __future__ import annotations

from .calibration_record import CalibrationRecord
from .describe import describe
from .fitted_value import BASES, FittedValue
from .fresh import is_fresh
from .freshness import Freshness
from .homed_joint import HomedJoint
from .homed_record import HomedRecord
from .loaded_record import LoadedRecord
from .overlay import apply, params_hash
from .parameter_names import (ARMATURE, BACKLASH, COULOMB_FRICTION, ENCODER_ZERO_OFFSET, GRAVITY_MOMENT, JOINT_SIGN, KT_SCALE, UNITS,
                              VISCOUS_FRICTION, key, unit_of)
from .reader import read_state
from .refused import RecordRefused
from .store import calibration_dir, load_latest, point_latest, write
from .unit_identity import UnitIdentity
from .unit_state import UnitState

__all__ = [
    "ARMATURE", "BACKLASH", "BASES", "COULOMB_FRICTION", "ENCODER_ZERO_OFFSET", "GRAVITY_MOMENT", "JOINT_SIGN", "KT_SCALE", "UNITS",
    "VISCOUS_FRICTION", "CalibrationRecord", "FittedValue", "Freshness", "HomedJoint", "HomedRecord", "LoadedRecord", "RecordRefused",
    "UnitIdentity", "UnitState", "apply", "calibration_dir", "describe", "is_fresh", "key", "load_latest", "params_hash", "point_latest",
    "read_state", "unit_of", "write",
]
