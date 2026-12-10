"""What reading the latest record from disk gave."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

from .calibration_record import CalibrationRecord
from .homed_record import HomedRecord


@dataclass(frozen=True)
class LoadedRecord:
    """``record`` when the pointer named a whole, valid file; otherwise None with ``code`` "missing" or "corrupt" and why."""

    record: CalibrationRecord | HomedRecord | None
    code: str  # "ok", "missing" or "corrupt"
    reason: str
    path: Path | None = None

    def __post_init__(self) -> None:
        if self.code not in ("ok", "missing", "corrupt"):
            raise ValueError(f"code must be ok, missing or corrupt, got {self.code!r}")
        if (self.record is not None) is not (self.code == "ok"):
            raise ValueError("a record is present exactly when code is 'ok'")
