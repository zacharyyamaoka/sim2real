"""The live terminal table: one row per `Sample` (robot_msgs hwc/1), columns component · channel · field · value · unit · age.

    print(render(samples(hw), now=time.time()))
    live = Live(sys.stdout); live.draw(render(...))     # redrawn in place on a TTY, appended as plain text otherwise

WHY angles in degrees here and only here (Zach's angles-in-degrees rule): values stay SI underneath (Sample, the interface, the
gates); a row in rad or rad/s is shown in ° or °/s at display. Stdlib only, no curses: ANSI cursor-home + clear is enough for a
table this size, and a log file or a pipe gets plain text with no escape codes. Anything richer goes to stock Rerun / Foxglove
through like_keras's data recorder, never a custom viewer here (Zach, 2026-12-09).
"""

from __future__ import annotations

import math
from collections.abc import Iterable
from typing import Any, TextIO

COLUMNS = ("component", "channel", "field", "value", "unit", "age")
DEGREES = {"rad": "°", "rad/s": "°/s", "rad/s²": "°/s²"}


TEXT_WIDTH = 40  # a text value longer than this is cut with an explicit "…" (the full value: hwi show, or the Sample itself)


def display(value: Any, unit: str) -> tuple[str, str]:
    """(value text, unit text) as shown: rad -> °, rad/s -> °/s; floats to 6 significant digits; long text cut with "…"."""
    if unit in DEGREES and isinstance(value, (int, float)) and not isinstance(value, bool):
        return _number(math.degrees(float(value))), DEGREES[unit]
    if isinstance(value, float):
        return _number(value), unit
    text = str(value)
    # WHY an explicit ellipsis and never a silent clip (Zach's truthful-rendering rule): a hash or a log line is cut visibly
    return (text if len(text) <= TEXT_WIDTH else text[:TEXT_WIDTH - 1] + "…"), unit


def _number(value: float) -> str:
    if not math.isfinite(value):
        return str(value)
    return f"{value:.6g}"


def _age(seconds: float) -> str:
    if not math.isfinite(seconds):
        return "-"
    return f"{seconds:.3f}s" if seconds < 10 else f"{seconds:.0f}s"


def rows(samples: Iterable[Any], now: float) -> list[tuple[str, ...]]:
    out = []
    for sample in samples:
        value, unit = display(sample.value, sample.unit)
        out.append((sample.component, sample.channel, sample.field, value, unit or "-", _age(sample.age_s(now))))
    return out


def render(samples: Iterable[Any], now: float, *, title: str = "") -> str:
    """The table as text: a header line, a rule, one line per sample (values right-aligned)."""
    body = rows(samples, now)
    widths = [max([len(c)] + [len(r[i]) for r in body]) for i, c in enumerate(COLUMNS)]

    def line(cells: tuple[str, ...]) -> str:
        return "  ".join(cell.rjust(w) if i in (3, 5) else cell.ljust(w) for i, (cell, w) in enumerate(zip(cells, widths))).rstrip()

    lines = ([title] if title else []) + [line(COLUMNS), "  ".join("-" * w for w in widths)] + [line(r) for r in body]
    return "\n".join(lines)


class Live:
    """Draws frames to `stream`: in place (ANSI home + clear to end) on a TTY, else each frame as plain text after a blank line."""

    def __init__(self, stream: TextIO) -> None:
        self.stream = stream
        self.tty = bool(getattr(stream, "isatty", lambda: False)())
        self._drawn = False

    def draw(self, text: str) -> None:
        if self.tty:
            self.stream.write(("\x1b[H\x1b[J" if self._drawn else "\x1b[2J\x1b[H") + text + "\n")
        else:
            self.stream.write(("\n" if self._drawn else "") + text + "\n")
        self.stream.flush()
        self._drawn = True


__all__ = ["COLUMNS", "Live", "display", "render", "rows"]
