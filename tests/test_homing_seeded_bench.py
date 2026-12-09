"""tools/homing_seeded_bench.py's gate: a change may not put a start the reference homed cleanly over a ceiling, or time it out."""

from __future__ import annotations

import importlib.util
from pathlib import Path

TOOL = Path(__file__).resolve().parents[1] / "tools" / "homing_seeded_bench.py"
CEIL = {"J2": 85.9, "W1": 85.9}


def _tool():
    spec = importlib.util.spec_from_file_location("homing_seeded_bench", TOOL)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _line(i, outcome, **peaks):
    return {"index": i, "outcome_class": outcome, "outcome": outcome, "peak_speed_deg_s": {"J2": 10.0, "W1": 10.0, **peaks},
            "speed_ceiling_deg_s": CEIL, "worst_zero_deg": 0.01}


def test_the_gate_names_a_cleanly_homed_start_now_over_a_wrist_ceiling_or_timed_out():
    bench = _tool()
    before = [_line(1, "homed"), _line(2, "homed"), _line(3, "tripped", J2=120.0), _line(4, "homed", W1=100.0), _line(5, "homed")]
    after = [_line(1, "homed", W1=103.0), _line(2, "timeout"), _line(3, "homed", W1=90.0), _line(4, "homed", W1=110.0),
             _line(5, "homed")]
    bad = bench.regressions(before, after)
    assert len(bad) == 2 and bad[0].startswith("start 1:") and bad[1].startswith("start 2:"), bad
    assert bench.regressions(before, before) == []
