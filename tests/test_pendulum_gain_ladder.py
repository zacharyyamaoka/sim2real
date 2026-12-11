"""Acceptance: a CAN 11 pendulum twin must say what the real board said on the 2026-12-10 gain ladder (docs/peps/0003).

The real trial (PD + gravity feed-forward, ki 0, slow min-jerk moves; evidence /archive/datasets/bam_rig/rack_2026-12-10/m2_can11_config/):
127.3 and 254.6 N.m/rad quiet, 509.3 quiet at 5 deg/s and oscillating in 10 deg/s moves, 700 limit-cycling in its first 5 deg/s move.
Each rung's commands are replayed on the candidate (`pendulum_gain_ladder.replay`) and judged by the runner's own criterion.

A candidate passes when, on every rung of the fixture:
  1. its verdict is the real one, quiet or not (QUIET vs NOISY / STOPPED);
  2. at 127.3 and 254.6 N.m/rad its worst rest hold error is within HOLD_BAND (25 %) of the real one. WHY 25 %: repeats of one rung
     on the real board spread 10-20 % (254.6: 0.153 / 0.158 / 0.170 deg; 509.3: 0.070 / 0.087 deg);
  3. where the real oscillation has a frequency (700, and 509.3 in its 10 deg/s slew), the twin's is within FREQUENCY_BAND (20 %) of it.
     WHY 20 %: the real 700 limit cycle ran 12-13 Hz in its move and 9.5-10 Hz once its hold began.

No candidate passes yet: each is xfail(strict=True) with what it gets wrong, so the day one passes the marker must come off (a strict
xfail that passes is a failure). Slow (each candidate replays ~4 min of plan on MuJoCo at 30 kHz, in parallel): SIM2REAL_SLOW=1.

    env -u VIRTUAL_ENV MUJOCO_GL=egl SIM2REAL_SLOW=1 PYTHONPATH=/home/bam/sim2real/src:/home/bam/dataclass_values/src \
        /home/bam/bam_ws/src/dev/bam_rack_twin/.venv/bin/python -m pytest -q /home/bam/sim2real/tests/test_pendulum_gain_ladder.py
"""

from __future__ import annotations

import hashlib
import json
import math
import os
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
import pytest

from sim2real.hardware import pendulum_gain_ladder as ladder

HOLD_BAND = 0.25
FREQUENCY_BAND = 0.20
HOLD_GAINS = (127.32395, 254.6479)
SLOW = os.environ.get("SIM2REAL_SLOW") == "1"
FIXTURE = json.loads(ladder.FIXTURE.read_text())


# ── the fixture and the ruler's own pieces (fast, always) ─────────────────────────────────────────────────────────────────────


def test_fixture_cites_every_source_and_its_hash():
    for rung in FIXTURE["rungs"]:
        assert rung["source"].startswith("/archive/datasets/bam_rig/rack_2026-12-10/m2_can11_config/rungs/")
        assert len(rung["sha256"]) == 64
        path = Path(rung["source"])
        if path.is_file():  # the HDD is not on every machine; where it is, the file must still be the one cited
            assert hashlib.sha256(path.read_bytes()).hexdigest() == rung["sha256"], rung["key"]


def test_fixture_verdicts_are_the_real_ladder():
    rungs = ladder.load_rungs()
    quiet = {k for k, r in rungs.items() if r.expect_quiet}
    assert quiet == {"r1_127_5dps", "r2_255_5dps", "r2_255_10dps", "r2_255_10dps_10deg_ff_on", "r2_255_10dps_10deg_ff_off",
                     "r3_509_5dps", "r3_509_5dps_confirm"}
    for rung in rungs.values():
        assert rung.real["verdict"] == ("QUIET" if rung.expect_quiet else "STOPPED")


def test_rebuilt_commands_match_the_recorded_ones():
    """The runner's commands are a pure function of the plan; the fixture builder compared them with the recorded frames."""
    for rung in FIXTURE["rungs"]:
        check = rung["real"]["commands_check"]
        assert check["feedforward_worst_gap_nm"] < 1e-4, rung["key"]
        # the one known gap: a 106 ms late frame in the 509 ff-off run (the part's slew step follows the elapsed time)
        assert check["sent_worst_gap_deg"] < (0.11 if rung["key"] == "r3_509_10dps_ff_off" else 0.06), rung["key"]


def test_real_oscillation_is_12_5_hz_measured_from_the_rows():
    rungs = ladder.load_rungs()
    for key in ("r4_700_5dps", "r3_509_10dps_ff_off"):
        rows = rungs[key].real["oscillation_rows"]
        assert ladder.oscillation_hz([r["t_s"] for r in rows], [r["torque_nm"] for r in rows]) == pytest.approx(12.5, abs=0.5)
    # the 509 ff-on run was stopped within two cycles: too few to name a frequency
    assert rungs["r3_509_10dps_ff_on"].real["oscillation_hz"] is None


def test_oscillation_hz_reads_a_known_sine_and_ignores_a_quiet_trace():
    t = np.arange(0.0, 3.0, ladder.PERIOD_S)
    torque = np.where(t > 1.0, 3.0 * np.sin(2 * np.pi * 11.0 * t), 0.05 * np.sin(2 * np.pi * 1.0 * t))
    assert ladder.oscillation_hz(t, torque) == pytest.approx(11.0, rel=0.1)
    assert ladder.oscillation_hz(t, 0.05 * np.sin(2 * np.pi * 11.0 * t)) is None


def test_rest_window_criterion_is_the_runners():
    calm = [{"read_deg": 15.0, "target_deg": 15.1, "speed_deg_s": 0.2 * (-1) ** i, "torque_nm": 0.7} for i in range(150)]
    assert ladder.rest_window_stats(calm)["quiet"] is True
    buzz = [{**row, "torque_nm": 0.7 + 0.5 * (-1) ** i} for i, row in enumerate(calm)]
    assert ladder.rest_window_stats(buzz)["quiet"] is False  # torque std 0.5 > 0.25


def test_candidates_leave_the_record_alone():
    """Opt-in only: the record candidate is the twin of record, byte for byte (the default plant is unchanged)."""
    assert ladder.CANDIDATES["record"] == {}


# ── the acceptance (slow, needs bam_rack_twin) ─────────────────────────────────────────────────────────────────────────────────


def _replay(name: str, key: str) -> dict:
    scenes = Path(os.environ.get("TMPDIR", "/tmp")) / f"ladder-test-scenes-{os.getpid()}"
    rung = ladder.load_rungs()[key]
    return ladder.replay(rung, ladder.candidate_twin(name), scene_dir=str(scenes)).summary()


def failures(name: str) -> list[str]:
    """Every way candidate `name` misses the real ladder (empty = it passes)."""
    rungs = ladder.load_rungs()
    with ProcessPoolExecutor(min(len(rungs), int(os.environ.get("LADDER_WORKERS", "10")))) as pool:
        results = dict(zip(rungs, pool.map(_replay, [name] * len(rungs), list(rungs))))
    out = []
    for key, rung in rungs.items():
        got = results[key]
        if (got["verdict"] == "QUIET") != rung.expect_quiet:
            out.append(f"{key}: twin {got['verdict']} ({got['stop_reason']}), real {rung.real['verdict']}")
        if any(math.isclose(rung.kp_nm_rad, kp, rel_tol=1e-4) for kp in HOLD_GAINS):
            real, twin = rung.real["hold_error_worst_deg"], got["hold_error_worst_deg"]
            if twin is None or abs(twin - real) > HOLD_BAND * real:
                out.append(f"{key}: hold error {twin} deg, real {real} deg (band {HOLD_BAND:.0%})")
        real_hz = rung.real["oscillation_hz"]
        if real_hz is not None:
            twin_hz = got["oscillation_hz"]
            if twin_hz is None or abs(twin_hz - real_hz) > FREQUENCY_BAND * real_hz:
                out.append(f"{key}: oscillation {twin_hz} Hz, real {real_hz} Hz (band {FREQUENCY_BAND:.0%})")
    return out


KNOWN = {
    "record": "the twin of record holds every gain quietly (the optimism this ruler exists to catch) and is 31 % low on the 127 hold",
    "record_i20": "as the record: the board's 20 A current limit changes no ladder rung",
    "lag28": "noisy on the 509 slow return from 2.9 deg (real quiet); 31 % low on the 127 hold and 27 % on the 254.6 5 deg/s hold; its 700 onset is a runaway abort, not a limit cycle",
    "gap3_rotor12": "right verdicts, wrong signature: 700 oscillates at 2.94 Hz (6.25 Hz with the other current limit), the noisy rungs stop 40.7 / 43.6 / 7.6 s late; "
                    "31 % low on the 127 hold",
}


@pytest.mark.skipif(not SLOW, reason="replays every rung on MuJoCo: SIM2REAL_SLOW=1")
@pytest.mark.parametrize("name", [pytest.param(n, marks=pytest.mark.xfail(strict=True, reason=KNOWN[n])) for n in ladder.CANDIDATES])
def test_candidate_reproduces_the_real_gain_ladder(name):
    pytest.importorskip("bam_rack_twin")
    missed = failures(name)
    assert not missed, f"{name} misses the real ladder:\n  " + "\n  ".join(missed)
