"""The CAN 11 discriminating plan: built in the twin's Oct frame, shifted one rotor turn into today's board frame, and back exactly.

    python3 -m pytest -q /home/bam/sim2real/tools/tests/test_can11_discriminate.py
"""

from __future__ import annotations

import importlib.util
import json
import math
from pathlib import Path

import pytest

TOOL = Path(__file__).resolve().parents[1] / "can11_discriminate.py"
spec = importlib.util.spec_from_file_location("can11_discriminate", TOOL)
tool = importlib.util.module_from_spec(spec)
spec.loader.exec_module(tool)

pytestmark = pytest.mark.skipif(not tool.SOURCE_PLAN.is_file(), reason="11-29's plan lives on /archive")


@pytest.fixture(scope="module")
def built(tmp_path_factory):
    out = tmp_path_factory.mktemp("discriminate")
    receipt = tool.build(out)
    twin = json.loads((out / "plans" / "can11_discriminate_oct.json").read_text())
    real = json.loads((out / "plans" / "can11_discriminate.json").read_text())
    return receipt, twin, real


def test_the_shift_moves_only_absolute_angles_by_one_rotor_turn_and_round_trips(built):
    receipt, twin, real = built
    assert receipt["round_trip_equal"] and tool.shift(real, -tool.DELTA_RAD)[0] == twin
    assert tool.DELTA_RAD == pytest.approx(0.6283185307179586)
    moved = 0
    for a, b in zip(twin["steps"], real["steps"], strict=True):
        assert set(a) == set(b)
        for key in a:
            if key in tool.ABSOLUTE_KEYS and a[key] is not None:
                assert b[key] - a[key] == pytest.approx(tool.DELTA_RAD, abs=1e-6)
                moved += 1
            else:
                assert a[key] == b[key], key
    assert moved == receipt["moved"] > 0
    origins = {s["origin_rad"] for s in real["steps"] if s.get("origin_rad") is not None}
    assert all(0.2 < o < 0.3 for o in origins), "today's board frame: the bottom is about +0.26 rad"


def test_the_plan_has_only_the_runners_top_level_keys_and_the_session_it_names(built):
    _, _, real = built
    assert set(real) <= {"cameras", "camera_mode", "width", "height", "fps", "countdown_s", "steps", "escalate", "rate_hz"}
    runs = [s["schedule"]["run"] for s in real["steps"] if s["kind"] != "pause"]
    assert len(runs) == len(set(runs)) == 53
    assert sum(r.startswith("recenter/") for r in runs) == 14, "after each of the 12 friction steps and the 2 probes"
    for bracket in ("A", "B"):
        assert [r for r in runs if r.startswith(f"floor-s900x3/{bracket}/")] == [f"floor-s900x3/{bracket}/primer"] + [
            f"floor-s900x3/{bracket}/r{k}" for k in range(1, 6)]
    grid = [r for r in runs if r.endswith(("/ki0", "/ki1")) and not r.startswith("backlash")]
    assert len(grid) == 24 and {r.split("/")[0] for r in grid} == set(tool.GRID_TAPES)
    assert all(s["cap_nm"] == 4.0 for s in real["steps"] if s["kind"] != "pause")
    assert all(real["steps"][k]["kind"] == "pause" for k in range(1, len(real["steps"]), 2)), "a pause after every moving step"


def test_the_backlash_probe_is_a_slow_ff_triangle_from_rest(built):
    _, _, real = built
    probes = [s for s in real["steps"] if s.get("schedule", {}).get("split") == "backlash"]
    assert len(probes) == 2
    for step, sign in zip(probes, (1, -1), strict=True):
        q = step["samples_q"]
        assert q[0] == q[-1] == 0.0 and step.get("origin_rad") is None and step["ilimit_scale_cmd"] == 0.0 and step["kp_scale_cmd"] == 0.25
        speeds = [(b - a) * tool.RATE_HZ for a, b in zip(q, q[1:])]
        assert max(abs(v) for v in speeds) <= tool.PROBE_V * 1.001
        assert max(abs(v) * step["ff_viscous_nm_per_rad_s"] for v in speeds) == pytest.approx(tool.PROBE_FF_NM, rel=1e-2)
        assert sign * max(q, key=abs) == pytest.approx(tool.PROBE_V * tool.PROBE_P / 4, rel=1e-2)
        assert not math.isnan(sum(q))
