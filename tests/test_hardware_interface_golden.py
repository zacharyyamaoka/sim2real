"""Golden equivalence for the HardwareInterface migration: the sealed sim calibration gives the same numbers before and after.

    env -u VIRTUAL_ENV SIM2REAL_SLOW=1 PYTHONPATH=/home/bam/sim2real/src:/home/bam/dataclass_values/src /home/bam/bam_ws/src/dev/bam_rack_twin/.venv/bin/python -m pytest -q -s -p no:cacheprovider /home/bam/sim2real/tests/test_hardware_interface_golden.py

WHY (2026-11-28): every call sim2real makes to a robot (simulate, calibrate, evaluate; on sim and on real) moves onto one robot_msgs
HardwareInterface (Zach, Daily Note 2026-11-28: "completely agreed sim2real should be using the same hardware interface... actually
all the code should be"). The move must change no number. The fixture was written from main @ 7355462 by
tools/capture_hardware_interface_golden.py BEFORE any migration code existed, and this test was committed with it, ahead of the
migration; neither is edited by it (that would move the ruler).

Tolerance, stated before the migration ran: every fitted value, every rung value and every recovered row within 1e-6 relative
(1e-12 absolute near zero); the eval's floor and each model's held-out ratio within 1e-6 relative; the same rung, model, selection,
run count and every gate's pass/fail identical. WHY that tight: the migration replays the same twin through the same bam_sim adapter in
the same order of steps, so only floating-point re-association (a board gain sent as N.m/rad and read back as a scale) may differ.

Slow: one calibrate + evaluate is the tracer's ~15-27 min (SIM2REAL_SLOW=1).
"""

from __future__ import annotations

import json
import math
import os
from pathlib import Path

import pytest

pytest.importorskip("bam_rack_twin", reason="the pendulum oracle runs under bam_rack_twin's venv (sysid's runtime)")

FIXTURE = Path(__file__).parent / "fixtures" / "hardware_interface_golden_2026-11-28.json"
RTOL, ATOL = 1e-6, 1e-12
SLOW = os.environ.get("SIM2REAL_SLOW") == "1"


def close(a, b) -> bool:
    if a is None or b is None:
        return a is b
    if isinstance(a, bool) or isinstance(b, bool) or isinstance(a, str) or isinstance(b, str):
        return a == b
    return math.isclose(float(a), float(b), rel_tol=RTOL, abs_tol=ATOL)


def test_the_fixture_is_the_pre_migration_capture():
    golden = json.loads(FIXTURE.read_text())
    assert golden["sim2real"] == "7355462"  # main before the migration
    assert golden["calibration"]["passed"] and golden["evaluate"]["passed"]


@pytest.mark.skipif(not SLOW, reason="the tracer's full calibrate + evaluate (~15-27 min): SIM2REAL_SLOW=1")
def test_sealed_sim_calibration_matches_the_pre_migration_numbers(tmp_path):
    import sys

    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
    from capture_hardware_interface_golden import capture  # noqa: PLC0415

    golden, now = json.loads(FIXTURE.read_text()), capture()
    (tmp_path / "after.json").write_text(json.dumps(now, indent=1, default=float))
    print(now["summary"], flush=True)
    g, n = golden["calibration"], now["calibration"]
    assert (n["model"], n["rung"], n["passed"]) == (g["model"], g["rung"], g["passed"])
    assert set(n["values"]) == set(g["values"])
    bad = {k: (g["values"][k], n["values"][k]) for k in g["values"] if not close(g["values"][k], n["values"][k])}
    assert not bad, f"fitted values moved: {bad}"
    assert set(n["rungs"]) == set(g["rungs"])
    for rung in g["rungs"]:
        moved = {k: (v, n["rungs"][rung].get(k)) for k, v in g["rungs"][rung].items() if not close(v, n["rungs"][rung].get(k))}
        assert not moved, f"rung {rung} moved: {moved}"
    rows = {r["key"]: r for r in n["rows"]}
    for r in g["rows"]:
        assert close(r["recovered"], rows[r["key"]]["recovered"]) and r["pass"] == rows[r["key"]]["pass"], r["key"]
    ge, ne = golden["evaluate"], now["evaluate"]
    assert (ne["selected"], ne["runs"], ne["passed"]) == (ge["selected"], ge["runs"], ge["passed"])
    assert close(ge["floor_mrad"], ne["floor_mrad"])
    assert set(ne["ratios"]) == set(ge["ratios"])
    assert all(close(ge["ratios"][k], ne["ratios"][k]) for k in ge["ratios"]), (ge["ratios"], ne["ratios"])
    assert {k: v["passed"] for k, v in ne["gates"].items()} == {k: v["passed"] for k, v in ge["gates"].items()}
