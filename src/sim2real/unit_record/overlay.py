"""Put a record's values over a nominal parameter set, without touching the nominal."""

from __future__ import annotations

import hashlib
import json
from typing import Mapping

from ._checks import real
from .calibration_record import CalibrationRecord
from .homed_record import HomedRecord
from .refused import RecordRefused


def params_hash(params: Mapping[str, float]) -> str:
    """``"sha256:<hex>"`` of a parameter set, independent of key order and exact to the last bit of every value.

    The default ``description_hash`` for a nominal held as plain ``"<joint>.<name>" -> SI value`` pairs. A caller with a
    richer description (a RobotDescription's own content hash) may pass that string instead: records only compare it.
    """
    exact = {str(key): real(value, str(key)).hex() for key, value in params.items()}
    return "sha256:" + hashlib.sha256(json.dumps(exact, sort_keys=True).encode()).hexdigest()


def apply(nominal: Mapping[str, float], record: CalibrationRecord | HomedRecord, *, description_hash: str | None = None) -> dict[str, float]:
    """A NEW parameter set: ``nominal`` with the record's values in place. ``nominal`` is not changed.

    Every record value must name a parameter in ``nominal``: one that does not raises KeyError naming it and nothing is
    applied (never a silent skip, as bam_robot_descriptions ``with_parameters``). What the record does not hold keeps its
    nominal value. Give ``description_hash`` (what ``nominal`` hashes to) and a record made against another description is
    refused. apply() does not check unit, age or boot: that is :func:`is_fresh`; :func:`read_state` does both in order.
    """
    if not isinstance(record, (CalibrationRecord, HomedRecord)):
        raise RecordRefused(f"not a record: {type(record).__name__}")
    if description_hash is not None and record.description_hash != description_hash:
        raise RecordRefused(f"the record was made against description {record.description_hash}, this is {description_hash}")
    overlay = record.overlay()
    unknown = sorted(set(overlay) - set(nominal))
    if unknown:
        raise KeyError(f"the record holds {unknown}, which the nominal parameters do not have (they have {sorted(nominal)})")
    out = dict(nominal)
    out.update(overlay)
    return out
