"""The answer to "may I use this record now?"."""

from __future__ import annotations

from dataclasses import dataclass

# Every answer is_fresh can give. Only the first is a yes.
CODES = ("fresh", "missing", "corrupt", "wrong_unit", "description_changed", "new_boot", "boot_unknown", "from_the_future", "too_old")


@dataclass(frozen=True)
class Freshness:
    """``fresh``: use the record. Otherwise ``code`` (one of ``CODES``) and ``reason`` in words say why not."""

    fresh: bool
    code: str
    reason: str

    def __post_init__(self) -> None:
        if self.code not in CODES:
            raise ValueError(f"code must be one of {CODES}, got {self.code!r}")
        if self.fresh is not (self.code == "fresh"):
            raise ValueError("fresh is true exactly when code is 'fresh'")
        if not self.reason:
            raise ValueError("a verdict always says why")

    def __bool__(self) -> bool:
        # WHY: `if verdict:` on a dataclass is always true, so a refusal would read as a yes. Ask `.fresh`.
        raise TypeError("a Freshness is not a yes/no on its own: read .fresh (and .reason)")
