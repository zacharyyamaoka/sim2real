"""CAN 11's stiction model against the board's integrator reproduces a real stuck -> slip sequence better than the gap-0 refit.

    env -u VIRTUAL_ENV PYTHONPATH=/home/bam/sim2real/src:/home/bam/dataclass_values/src:/home/bam/like_keras/src /home/bam/bam_ws/src/dev/bam_rack_twin/.venv/bin/python -m pytest -q -p no:cacheprovider /home/bam/sim2real/tests/test_can11_stiction.py

WHY (2026-11-30, the discriminating session): with the integral off the twin's held-out error fell 32 % (41 % at kp 0.25), so the next
change named was a static friction above Coulomb that the board's integral must wind up to, fitted by output error on the low-kp,
integral-on runs, stuck rows included. The fixture is a real run that never trains that fit: plateaus-s900/fb/kp0.5/ki1 (session
disc-a3ed9e67-r2, step 45, unshifted to the Oct frame), velocity mode, kp x 0.5, integral on, six stuck -> slip breakaways.

The fitted values live in sysid/examples/pendulum_can11/stiction_fit.json (written by the fit); this test is red until that file exists
and its twin does better here than the gap-0 refit's.
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("bam_rack_twin", reason="the pendulum oracle runs under bam_rack_twin's venv (sysid's runtime)")
pytest.importorskip("mujoco", reason="the MuJoCo backend needs the sim extra")

REPO = Path(__file__).resolve().parents[1]
FIXTURE = REPO / "tests" / "fixtures" / "can11_stuck_slip_1130" / "s45_can11_friction.npz"
FIT = REPO / "sysid" / "examples" / "pendulum_can11" / "stiction_fit.json"
# the gap-0 refit of 2026-11-30 (ledger 20261130T054834599088Z-pendulum_can11): the model the stiction fit must beat
GAP0 = {"gravity_nm": 4.334722, "gravity_bottom_rad": -0.370213, "armature_kg_m2": 0.125916, "frictionloss_nm": 0.682013,
        "damping_nm_s_rad": 0.107831, "friction_stribeck_drop_nm": 8.6e-05, "friction_stribeck_speed_rad_s": 0.110352, "backlash_rad": 0.0}


def stuck_fraction(qd: np.ndarray) -> float:
    return float(np.mean(np.abs(qd) < 0.03))


@pytest.fixture(scope="module")
def replays():
    from sim2real import real

    sysid_describe, oracle, _, _ = real._sysid()
    module = oracle.example_module("pendulum_can11")
    meta, trajectory = real.run_files_module().load_run(FIXTURE)
    run = real.decode(meta, trajectory, module._rack()[2], npz_path=FIXTURE)
    assert FIT.is_file(), f"no stiction fit at {FIT}: the model this test judges has not been fitted"
    fitted = json.loads(FIT.read_text())
    twins = {"gap0": module.twin(GAP0, "gap0"), "stiction": module.stiction_twin(fitted["values"], "stiction")}
    out = module.replay({"run": run}, twins, workers=1)
    return run, {label: out[(label, "run")] for label in twins}


def test_the_stiction_twin_tracks_the_real_stuck_slip_run_better(replays):
    run, rp = replays
    err = {label: float(np.sqrt(np.mean((r.q - run.q) ** 2))) for label, r in rp.items()}
    assert err["stiction"] < 0.9 * err["gap0"], err


def test_the_stiction_twin_sticks_as_often_as_the_rack(replays):
    run, rp = replays
    real_stuck = stuck_fraction(run.qd)
    assert abs(stuck_fraction(rp["stiction"].qd) - real_stuck) < abs(stuck_fraction(rp["gap0"].qd) - real_stuck)
