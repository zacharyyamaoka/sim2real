"""The CAN 11 sealed-sim tracer plays its frozen schedule's board, whatever the live rack record says now (2026-12-01).

    env -u VIRTUAL_ENV PYTHONPATH=/home/bam/sim2real/src:/home/bam/dataclass_values/src /home/bam/bam_ws/src/dev/bam_rack_twin/.venv/bin/python -m pytest -q -p no:cacheprovider /home/bam/sim2real/tests/test_pendulum_board_pin.py

WHY (found 2026-12-01): tests/test_hardware_interface_golden.py and test_pendulum_schedule.py's slow gate went red in every cloud
cut of bam_ws origin/main (gravity 5.108 vs 5.066, M4 6.02x vs 1.34x, fidelity 1.95) while sim2real, robot_msgs, robot_skills,
numpy, scipy and mujoco were all unchanged. The cause: the pipeline's _rack() read CAN 11's board gains from the LIVE one-dof rack
record, and the real board was retuned on purpose (bam_ws da8a8bc9e 2026-11-28: kp 200 -> 400, kd 4 -> 8, current 4 -> 19.4 A,
timeout 0.1 -> 0.5 s; f6d9394ab 2026-11-30: kp 800, kd 12, ilimit 1.0). Those gains drive both the sealed truth's excitation runs
and every replay, so the ruler moved under the test. The fixture here is origin/main's record at f6d9394ab (CAN 11 only).

The ruler, written before the fix (red on main 0180edb):
1. Under the kp 800 record, the tracer's station is the board the description names (known.board_config_utc: the conf get of
   2026-10-29, kp 200 / kd 4 / ilimit 0.5, 4 A, 0.1 s timeout).
2. The first sealed-truth calibration run plays byte-identical to the golden capture's (its state hash under the 10-29 record).
"""

from __future__ import annotations

import hashlib
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("bam_rack_twin", reason="the CAN 11 pendulum runs in bam_rack_twin's venv (see the module docstring)")

FIXTURE = Path(__file__).parent / "fixtures" / "one_dof_rack_record_can11_f6d9394ab.json"
# the first calibration run (chirp-s900/fb/kp0.25) on the sealed truth: sha256 of its q, qd, tau as float64, measured 2026-12-01
# with the 10-29 record (the board the golden was captured under); under the f6d9394ab record it is d9db8b5fd77e149d
GOLDEN_FIRST_RUN = "3c4d9e2769dd240d"


@pytest.fixture
def kp800_record(monkeypatch):
    """The live record replaced by origin/main's kp 800 one, with the pipeline's once-per-process cache cleared around it."""
    from bam_rack_twin import stations  # noqa: PLC0415

    from sim2real.twin import _sysid  # noqa: PLC0415

    module = _sysid()[1].example_module("pendulum_can11")
    monkeypatch.setattr(stations, "DEFAULT_RECORD_PATH", FIXTURE)
    module._rack.cache_clear()
    yield module
    module._rack.cache_clear()


def test_the_tracer_plays_the_board_its_description_names(kp800_record):
    station = kp800_record._rack()[2]
    pid = station.board_pid
    got = {k: pid.get(k) for k in ("kp", "kd", "ki", "ilimit", "max_current_A", "default_timeout_s")}
    assert got == {"kp": 200.0, "kd": 4.0, "ki": 16000.0, "ilimit": 0.5, "max_current_A": 4.0, "default_timeout_s": 0.1}, got
    assert station.output_per_board == 1.0


def test_the_first_sealed_truth_run_is_the_golden_ones(kp800_record):
    import sim2real  # noqa: PLC0415
    import sim2real.hardware.tape as tape  # noqa: PLC0415

    class Played(Exception):
        pass

    def first_only(jobs, workers):
        raise Played(tape.run_on(*list(jobs)[0]))

    with pytest.MonkeyPatch.context() as patch:
        patch.setattr(tape, "run_all", first_only)
        with pytest.raises(Played) as played:
            sim2real.examples.pendulum_can11(workers=1).calibrate(on="sim", truth="sealed")
    states = played.value.args[0]
    q, qd, tau = (np.array([getattr(s, f)[0] for s in states]) for f in ("position", "velocity", "effort"))
    digest = hashlib.sha256(np.concatenate([q, qd, tau]).tobytes()).hexdigest()[:16]
    assert digest == GOLDEN_FIRST_RUN, f"the sealed truth's first run moved: {digest} (peak |tau| {abs(tau).max():.4f} N.m)"
