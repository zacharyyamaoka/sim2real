"""Small validators shared by the record dataclasses (stdlib only)."""

from __future__ import annotations

import math
from datetime import date, datetime, timezone
from typing import Any, Mapping


def real(value: Any, what: str) -> float:
    """``value`` as a finite float. WHY bool and str are refused (sim2real d8cb2dd, the homing gate): JSON ``false`` once passed as
    a zero error of 0.0, and a numeric string is not a measurement."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise TypeError(f"{what} must be a number, got {type(value).__name__}: {value!r}")
    out = float(value)
    if not math.isfinite(out):
        raise ValueError(f"{what} must be finite, got {value!r}")
    return out


def whole(value: Any, what: str) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise TypeError(f"{what} must be an integer, got {type(value).__name__}: {value!r}")
    if value < 0:
        raise ValueError(f"{what} must not be negative, got {value}")
    return value


def text(value: Any, what: str, *, empty_ok: bool = False) -> str:
    if not isinstance(value, str):
        raise TypeError(f"{what} must be text, got {type(value).__name__}: {value!r}")
    if not value and not empty_ok:
        raise ValueError(f"{what} must not be empty")
    return value


def utc(value: Any, what: str) -> datetime:
    """Parse ``YYYY-MM-DDTHH:MM:SSZ`` (the one stamp form records use)."""
    text(value, what)
    try:
        return datetime.strptime(value, "%Y-%m-%dT%H:%M:%SZ").replace(tzinfo=timezone.utc)
    except ValueError as error:
        raise ValueError(f"{what} must look like 2026-12-10T18:20:00Z, got {value!r}") from error


def day(value: Any, what: str) -> str:
    """A calendar date ``YYYY-MM-DD``."""
    text(value, what)
    try:
        date.fromisoformat(value)
    except ValueError as error:
        raise ValueError(f"{what} must look like 2026-12-10, got {value!r}") from error
    if len(value) != 10:
        raise ValueError(f"{what} must look like 2026-12-10, got {value!r}")
    return value


def fields(data: Any, required: tuple[str, ...], what: str) -> Mapping[str, Any]:
    """``data`` as a mapping holding exactly ``required``: a missing or an unknown key is a corrupt record, never a default."""
    if not isinstance(data, Mapping):
        raise ValueError(f"{what} must be an object, got {type(data).__name__}")
    missing, unknown = sorted(set(required) - set(data)), sorted(set(data) - set(required))
    if missing or unknown:
        raise ValueError(f"{what}: missing {missing}, unknown {unknown}")
    return data
