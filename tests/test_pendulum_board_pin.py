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


# --- the real rig reads the live record (2026-12-01) ----------------------------------------------------------------------------------
# WHY (the pin's other half): _rack()'s station is the sealed sim's frozen board, but the rack runner and the real backend apply every
# kp/kd/ilimit SCALE to the board's ACTUAL configured gains. A scale computed against the pinned kp 200 and sent to the kp 800 board is
# 4x the stiffness meant; a real run decoded on the pinned station replays at a quarter of the gains it ran under (Station.at returns
# itself for any time inside the record's newest entry, so the pinned station answers "kp 200" for a run recorded today). Everything
# that commands, checks or ingests the real rig reads the live record: pipeline._station_live().

NOW = "2026-12-01T00:00:00Z"  # inside the f6d9394ab record's newest entry (2026-11-30T09:22:59Z: kp 800 / kd 12 / ilimit 1.0 / 20 A)


def test_the_live_station_is_the_records_newest_and_the_sealed_sim_keeps_its_pin(kp800_record):
    live = kp800_record._station_live()
    got = {k: live.board_pid.get(k) for k in ("kp", "kd", "ilimit", "max_current_A")}
    assert got == {"kp": 800.0, "kd": 12.0, "ilimit": 1.0, "max_current_A": 20.0}, got
    assert live.output_pid().kp == 800.0 and live.output_pid().kd == 12.0
    assert kp800_record._rack()[2].output_pid().kp == 200.0, "the sealed-sim tracer still plays its description's board"
    # the trap the real paths fell into: the pinned station re-dated to a run recorded today is still the pinned one
    assert kp800_record._rack()[2].at(NOW).board_pid["kp"] == 200.0


def test_ingest_decodes_rig_runs_on_the_live_board_and_twin_runs_on_the_pinned_one(kp800_record, tmp_path):
    from sim2real import real  # noqa: PLC0415

    for transport, kp in ((real.RackTransport(tmp_path), 800.0), (real.HardwareTransport(None, tmp_path), 800.0), (real.TwinTransport(), 200.0)):
        station = real.ingest_station(transport, kp800_record)
        # decode -> evidence.to_output_frame re-dates the station to each run's own wall time (Station.at)
        assert station.at(NOW).output_pid().kp == kp, transport.name


def test_the_rack_transport_checks_the_live_station(kp800_record, tmp_path):
    from types import SimpleNamespace  # noqa: PLC0415

    from sim2real import real  # noqa: PLC0415

    station = real.RackTransport(tmp_path).station(SimpleNamespace(twin="pendulum_can11"))
    assert station.output_pid().kp == 800.0 and station.output_pid().ilimit == 1.0


def test_a_hardware_transport_plays_its_tape_on_the_live_board(kp800_record, tmp_path, monkeypatch):
    """The tape's stiffness is kp_scale x the pid handed to tape.play; the real backend divides it by the LIVE board's kp. Handing it the
    pinned kp 200 sent a quarter of the scale the schedule names (and logged the schedule's scale): the tape must be built on kp 800."""
    from types import SimpleNamespace  # noqa: PLC0415

    import sim2real.hardware.tape as tape  # noqa: PLC0415
    from sim2real import real  # noqa: PLC0415
    from sim2real.twin import _sysid  # noqa: PLC0415

    class Played(Exception):
        pass

    def capture(hw, run, *, pid, pace=False):
        raise Played(pid, run)

    d = _sysid()[0].load("pendulum_can11")
    submission = real.emit("pendulum_can11", kp800_record.plan(d), tmp_path / "sub", can_id=11, joint="can11_hinge")
    monkeypatch.setattr(tape, "play", capture)
    monkeypatch.setattr(real.HardwareTransport, "_approach", lambda *_args, **_kwargs: None)
    hw = SimpleNamespace(joint_names=("can11_hinge",), backend=SimpleNamespace(identity={"can_id": 11}), simulated=True, backend_name="fake")
    transport = real.HardwareTransport(hw, tmp_path / "sub", execute=True)
    key = next(k for k in submission.sessions if any(s.get("kind") != "pause" for s in submission.plan(k)["steps"]))
    with pytest.raises(Played) as played:
        transport._play_session(hw, submission, key)
    pid, run = played.value.args
    assert pid.kp == 800.0 and pid.kd == 12.0, pid
    assert run.station.output_pid().kp == 800.0, "the synthetic tape's station (feed-forward, frame) is the live board too"
