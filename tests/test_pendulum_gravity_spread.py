"""Acceptance: a CAN 11 pendulum twin must give the slow calibration's gravity the run-to-run spread the real joint gives it.

The real joint (Milestone 2 waves 3 + 4; evidence /archive/datasets/bam_rig/rack_2026-12-10/m2_can11_config/friction_ff/ and
/archive/datasets/bam_rig/rack_2026-12-11/m2w4_bringup/): six runs of robot_skills' SlowCalibratePendulum at 254.6 N.m/rad, fitted
with robot_skills' fit_slow_sweep, gave gravity 4.06, 4.31, 4.04, 4.58, 4.52, 3.82 N.m: 7.1 % one standard deviation over the mean,
with a fit residual of 0.137 N.m RMS on average. The twin of record gives back its hidden gravity within 0.01 % at 0.001 N.m.

A candidate passes when its six copies (each replaying the real commands; `pendulum_gravity_spread`), fitted the same way, give:
  1. a gravity spread within SPREAD_FACTOR (2x) of the real one, either way. WHY 2x: six real runs are five degrees of freedom; the
     95 % interval of a standard deviation from five is 0.62x to 2.45x the sample's, so 2x is inside it on both sides.
  2. a mean fit residual RMS within RESIDUAL_BAND (30 %) of the real mean. WHY 30 %: the real runs' own residuals span 0.104 to
     0.173 N.m, -24 % to +26 % of their mean.
  3. every copy ran to the end (no tracking stop), as every real run did.

Slow (24 replays of ~50 s of plan on MuJoCo, in parallel, ~1 min on 12 cores): SIM2REAL_SLOW=1. Needs robot_skills (the fit).

    env -u VIRTUAL_ENV MUJOCO_GL=egl SIM2REAL_SLOW=1 PYTHONPATH=/home/bam/sim2real/src:/home/bam/dataclass_values/src:/home/bam/robot_skills/src \
        /home/bam/bam_ws/src/dev/bam_rack_twin/.venv/bin/python -m pytest -q /home/bam/sim2real/tests/test_pendulum_gravity_spread.py
"""

from __future__ import annotations

import hashlib
import math
import multiprocessing
import os
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
import pytest

from sim2real.hardware import pendulum_gravity_spread as spread

SPREAD_FACTOR = 2.0
RESIDUAL_BAND = 0.30
COPIES = 6
SLOW = os.environ.get("SIM2REAL_SLOW") == "1"
DATA = spread.load()


# ── the fixture (fast, always) ──────────────────────────────────────────────────────────────────────────────────────────────


def test_fixture_cites_every_source_and_its_hash():
    assert len(DATA["real_runs"]) == COPIES
    for run in DATA["real_runs"]:
        assert run["source"].startswith(("/archive/datasets/bam_rig/rack_2026-12-10/", "/archive/datasets/bam_rig/rack_2026-12-11/"))
        path = Path(run["source"])
        if path.is_file():  # the HDD is not on every machine; where it is, the file must still be the one cited
            assert hashlib.sha256(path.read_bytes()).hexdigest() == run["sha256"], run["key"]


def test_the_real_spread_is_the_six_fits():
    gravity = [r["gravity_nm"] for r in DATA["real_runs"]]
    assert gravity == pytest.approx([4.0637, 4.3058, 4.0362, 4.5821, 4.5225, 3.8224], abs=1e-3)
    assert spread.spread(gravity) == pytest.approx(DATA["real_summary"]["gravity_relative_std"], abs=1e-4)
    assert DATA["real_summary"]["gravity_relative_std"] == pytest.approx(0.071, abs=0.001)
    assert DATA["real_summary"]["residual_rms_mean_nm"] == pytest.approx(0.137, abs=0.001)


def test_the_commands_are_pd_only_inside_the_envelope():
    c = DATA["commands"]
    assert c["kp_nm_rad"] == pytest.approx(254.648, abs=1e-3) and c["cap_nm"] <= 4.0
    sent = np.array([t[1] for t in c["ticks"]])
    speed = np.array([t[2] for t in c["ticks"]])
    assert np.max(np.abs(sent - c["bottom_deg"])) <= 10.0 and np.max(np.abs(speed)) <= 10.0
    assert len(c["ticks"]) > 4000 and {t[0] for t in c["ticks"]} == set(range(len(c["plan"])))


# ── the candidates (slow) ───────────────────────────────────────────────────────────────────────────────────────────────────

def known(why: str):
    return pytest.mark.xfail(strict=True, reason=why)


# WHY each mark (results/gravity_spread/elimination_2026-12-11.json; docs/peps/0004): a strict xfail that starts passing fails the run
CANDIDATES = {
    "record": known("finds its hidden gravity on every copy: spread 0.00 %, residual 0.001 N.m"),
    "ripple_measured": known("spread 6.1 % passes; residual 0.090 N.m is 34 % under the real 0.137 without the reading noise"),
    "ripple_noise": None,
    "ripple_noise_friction": None,  # + the real joint's measured friction curve (PEP 0004, "Friction"): must keep the spread
    "noise_only": known("spread 0.70 %: white reading noise alone averages out over ~1,600 rows"),
    "ripple_fixed": known("spread 0.72 % with a -3.5 % bias: a ripple whose phase stays put biases gravity, it does not spread it"),
    "zero_error": known("spread 0.70 %, the same as noise_only: G = hypot(a, b) of the [sin, cos] fit does not move with the zero"),
}


@pytest.fixture(scope="module")
def results():
    if not SLOW:
        pytest.skip("SIM2REAL_SLOW=1 replays every candidate's copies on MuJoCo")
    pytest.importorskip("bam_rack_twin")
    pytest.importorskip("robot_skills")
    jobs = [(name, copy) for name in CANDIDATES for copy in range(COPIES)]
    with ProcessPoolExecutor(max_workers=min(len(jobs), os.cpu_count() or 1, 12), mp_context=multiprocessing.get_context("spawn")) as pool:
        found = list(pool.map(spread.copy_result, *zip(*jobs)))
    return {name: [f for f in found if f["candidate"] == name] for name in CANDIDATES}


def misses(copies: list[dict]) -> list[str]:
    real = DATA["real_summary"]
    out = []
    twin_spread = spread.spread([c["gravity_nm"] for c in copies])
    if not real["gravity_relative_std"] / SPREAD_FACTOR <= twin_spread <= real["gravity_relative_std"] * SPREAD_FACTOR:
        out.append(f"gravity spread {twin_spread:.4f} vs real {real['gravity_relative_std']:.4f}")
    residual = float(np.mean([c["residual_rms_nm"] for c in copies]))
    if abs(residual - real["residual_rms_mean_nm"]) > RESIDUAL_BAND * real["residual_rms_mean_nm"]:
        out.append(f"residual {residual:.3f} N.m vs real {real['residual_rms_mean_nm']:.3f}")
    out += [f"copy {c['copy']} stopped: {c['stop']}" for c in copies if c["stop"]]
    return out


@pytest.mark.parametrize("name", [pytest.param(name, marks=() if mark is None else (mark,)) for name, mark in CANDIDATES.items()])
def test_candidate_gives_the_real_gravity_spread(results, name):
    assert misses(results[name]) == [], {c["copy"]: round(c["gravity_nm"] / c["hidden_gravity_nm"] - 1.0, 4) for c in results[name]}


def test_misses_is_red_on_a_twin_that_recovers_gravity_exactly():
    """The ruler can fail: copies that all find their hidden gravity (the twin of record's behaviour) miss the spread."""
    exact = [{"copy": i, "gravity_nm": 4.661, "hidden_gravity_nm": 4.661, "residual_rms_nm": 0.001, "stop": None} for i in range(COPIES)]
    assert len(misses(exact)) == 2
    real = DATA["real_runs"]
    copied = [{"copy": i, "gravity_nm": r["gravity_nm"], "hidden_gravity_nm": 4.22, "residual_rms_nm": r["residual_rms_nm"], "stop": None}
              for i, r in enumerate(real)]
    assert misses(copied) == []  # the real runs themselves pass
    assert not math.isnan(spread.spread([c["gravity_nm"] for c in copied]))


# ── the measured friction curve (fast) ──────────────────────────────────────────────────────────────────────────────────────
# WHY (Zach, 2026-12-10: "make sure you are achiving everything perflect in sim first"): the realistic twin's friction was the twin
# of record's LuGre, static 0.60 rising to Coulomb 0.75 above a 17 deg/s Stribeck speed; the real joint is the opposite, strongest
# at the slowest speed and weakening (friction_ff/analysis/sweep_fit.json, pooled over 3 real runs: 0.7565 / 0.7417 / 0.7195 N.m
# at 3 / 5 / 8 deg/s, line intercept 0.7786). The measured curve must reproduce those numbers; the twin of record must not change.

REAL_FRICTION_AT_DEG_S = {3.0: 0.7565, 5.0: 0.7417, 8.0: 0.7195}
REAL_INTERCEPT_NM = 0.7786


def _record():
    pytest.importorskip("bam_rack_twin")
    from bam_rack_twin import schedule

    return schedule.record_twin(11)[1]


def test_the_measured_friction_reproduces_the_real_curve_at_the_sweep_speeds():
    twin = spread.with_measured_friction(_record())
    for speed_deg_s, real_nm in REAL_FRICTION_AT_DEG_S.items():
        assert spread.steady_friction_nm(twin, math.radians(speed_deg_s)) == pytest.approx(real_nm, abs=0.002), speed_deg_s
    assert spread.coulomb_at_sweep_speeds(twin, tuple(REAL_FRICTION_AT_DEG_S)) == pytest.approx(REAL_INTERCEPT_NM, abs=0.002)


def test_the_twin_of_record_is_unchanged_and_its_sweep_coulomb_is_its_static_friction():
    record = _record()
    assert (record.friction_lugre.static_nm, record.friction_lugre.coulomb_nm) == pytest.approx((0.59985, 0.74981), abs=1e-4)
    # inside the envelope the record meets its static 0.60, not its 0.75 asymptote (the wave 6 -21 %)
    assert spread.coulomb_at_sweep_speeds(record, (3.0, 5.0, 8.0)) == pytest.approx(0.588, abs=0.002)


def test_the_friction_candidate_is_ripple_noise_plus_the_measured_curve():
    pytest.importorskip("bam_rack_twin")
    plain, friction = spread.candidate("ripple_noise", 2), spread.candidate("ripple_noise_friction", 2)
    assert friction.twin.torque_ripple == plain.twin.torque_ripple and friction.reading_noise_nm == plain.reading_noise_nm
    assert friction.twin.friction_lugre == spread.with_measured_friction(plain.twin).friction_lugre
    assert friction.twin.friction_lugre != plain.twin.friction_lugre
