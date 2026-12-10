"""Everything the records say about one unit right now."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Mapping

from .calibration_record import CalibrationRecord
from .freshness import Freshness
from .homed_record import HomedRecord
from .overlay import apply


@dataclass(frozen=True)
class UnitState:
    """The two verdicts and, when fresh, the records behind them. Built by :func:`read_state`.

    A record that is not fresh is not carried: ``calibration_record`` / ``homed_record`` are None unless usable now.
    """

    calibration: Freshness
    homing: Freshness
    calibration_record: CalibrationRecord | None = None
    homed_record: HomedRecord | None = None

    def __post_init__(self) -> None:
        if (self.calibration_record is not None) is not self.calibration.fresh or (self.homed_record is not None) is not self.homing.fresh:
            raise ValueError("a record is carried exactly when its verdict is fresh")

    @property
    def calibrated(self) -> bool:
        return self.calibration.fresh

    @property
    def homed(self) -> bool:
        return self.homing.fresh

    def params(self, nominal: Mapping[str, float]) -> dict[str, float]:
        """A new parameter set: ``nominal``, then the calibration if fresh, then the homed zero if fresh.

        With no fresh record this is ``nominal``, value for value (a copy). WHY the homed zero goes on last: it is the newer
        statement about where zero is on THIS boot; the calibration's own offset is what holds when the unit is not homed.
        """
        out = dict(nominal)
        if self.calibration_record is not None:
            out = apply(out, self.calibration_record)
        if self.homed_record is not None:
            out = apply(out, self.homed_record)
        return out
