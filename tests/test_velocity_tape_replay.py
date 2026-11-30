"""A velocity-mode tape (the rack runner's `friction` kind: position NaN, the board integrates qd) replays through the HardwareInterface.

    env -u VIRTUAL_ENV PYTHONPATH=/home/bam/sim2real/src:/home/bam/dataclass_values/src:/home/bam/like_keras/src /home/bam/bam_ws/src/dev/bam_rack_twin/.venv/bin/python -m pytest -q -p no:cacheprovider /home/bam/sim2real/tests/test_velocity_tape_replay.py

WHY (2026-11-30, the first real CAN 11 calibrate(on="real")): the rack runner plays the schedule's `plateaus` family as velocity-mode
`friction` steps (bam_rack_twin.hardware.board sends position NaN), but sim2real.hardware.tape.commands refused any velocity-mode tape,
so refine_friction crashed on the first real fit and 12 friction runs (8 of them train) were moved out of the session by hand. The
sealed-twin rehearsal never hit it: TwinTransport wrote those runs as position `samples`. The fixture is one of the 12 refused real runs
(t49_can11_friction = plateaus-s900/fb/kp0.25, session fb-8983f9af, already unshifted to the twin's Oct frame), byte for byte.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("bam_rack_twin", reason="the pendulum oracle runs under bam_rack_twin's venv (sysid's runtime)")
pytest.importorskip("mujoco", reason="the MuJoCo backend needs the sim extra")

from robot_msgs.control import BackendUnavailable, HardwareInterface, ServoCommand  # noqa: E402

from sim2real.hardware.commands import servo_mode  # noqa: E402

FIXTURE = Path(__file__).resolve().parent / "fixtures" / "can11_friction_velocity_1129" / "t49_can11_friction.npz"


@pytest.fixture(scope="module")
def oracle():
    from sim2real.twin import _sysid

    sysid_describe, sysid_oracle, _, _ = _sysid()
    module = sysid_oracle.example_module("pendulum_can11")
    return module, sysid_describe.load("pendulum_can11")


@pytest.fixture(scope="module")
def real_friction_run(oracle):
    """The refused real run, read through the one door and framed exactly as ingest() frames it."""
    from sim2real import real

    module, _ = oracle
    meta, trajectory = real.run_files_module().load_run(FIXTURE)
    return real.decode(meta, trajectory, module._rack()[2], npz_path=FIXTURE)


def test_the_fixture_is_a_velocity_mode_tape(real_friction_run):
    run = real_friction_run
    assert run.run.kind == "friction" and run.run.semantics.command_mode == "velocity"
    assert np.isnan(run.q_target).all() and set(np.round(np.unique(run.qd_target), 6)) == {-0.05, 0.05}
    assert json.loads(FIXTURE.with_suffix(".json").read_text())["schedule"]["run"] == "plateaus-s900/fb/kp0.25"


def test_a_real_velocity_tape_replays_instead_of_being_refused(oracle, real_friction_run, tmp_path):
    """The refusal the first real fit crashed on (refine_friction -> replay -> tape.commands), reproduced on the real run itself."""
    module, d = oracle
    out = module.replay({"t49": real_friction_run}, {"nominal": module.twin(module.nominal_values(d), "nominal")}, workers=1)
    replay = out[("nominal", "t49")]
    assert replay.q.size == real_friction_run.t.size and np.isfinite(replay.q).all() and np.isfinite(replay.tau).all()


def test_velocity_replay_is_the_replayer_bit_for_bit(oracle, real_friction_run, tmp_path):
    """Faithful = what bam_rack_twin's own JointTwin.replay does with a velocity tape (mode "velocity": no position target, moteus
    integrates the control position from qd), channel for channel, on the hidden truth and on the nominal twin."""
    from bam_rack_twin.budget import Replayer

    from sim2real.hardware.tape import replay_runs

    module, d = oracle
    runs = {"t49": real_friction_run}
    twins = {"truth": module.RealWorld(d).twin(), "nominal": module.twin(module.nominal_values(d), "nominal")}
    pid = module._rack()[2].output_pid()
    old = Replayer(runs, module.JOINT, pid, tmp_path, 1, 0.0).replays(twins, sorted(runs))
    new = replay_runs(runs, twins, joint=module.JOINT, pid=pid, workers=1, scene_dir=tmp_path)
    assert set(old) == set(new)
    for key in old:
        for channel in ("t", "q", "qd", "tau", "mode"):
            np.testing.assert_array_equal(getattr(new[key], channel), getattr(old[key], channel), err_msg=f"{key} {channel}")


def test_velocity_replay_follows_the_commanded_plateaus(oracle, real_friction_run):
    """The physics, not just the plumbing: on the truth twin the hinge climbs on the +0.05 rad/s plateau (the real board climbed 65 mrad)
    and the board's torque turns with the plateau's sign, as a board integrating its control position does; a stop would do neither."""
    module, d = oracle
    rp = module.replay({"t49": real_friction_run}, {"truth": module.RealWorld(d).twin()}, workers=1)[("truth", "t49")]
    t, q, tau = rp.t, rp.q, rp.tau
    assert q[t < 2.0].max() - q[0] > 0.03
    assert tau[(t > 1.0) & (t < 2.0)].mean() > 0.3 and tau[(t > 3.4) & (t < 4.0)].mean() < -0.3


def test_servo_mode_reads_a_velocity_command_and_still_fails_closed():
    name = ("can11_hinge",)
    nan = np.array([np.nan])
    velocity = dict(position=nan, velocity=np.array([0.05]), max_effort=np.array([4.0]))
    assert servo_mode(ServoCommand(name=name, **velocity)) == "velocity"
    # each of these stays a stop (commands.py's fail-closed rule): no velocity, a NaN velocity, no cap, a NaN cap, a zero cap, mode stop
    assert servo_mode(ServoCommand(name=name, position=nan)) == "stop"
    assert servo_mode(ServoCommand(name=name, position=nan, velocity=nan, max_effort=np.array([4.0]))) == "stop"
    assert servo_mode(ServoCommand(name=name, position=nan, velocity=np.array([0.05]))) == "stop"
    assert servo_mode(ServoCommand(name=name, position=nan, velocity=np.array([0.05]), max_effort=nan)) == "stop"
    assert servo_mode(ServoCommand(name=name, position=nan, velocity=np.array([0.05]), max_effort=np.zeros(1))) == "stop"
    assert servo_mode(ServoCommand(name=name, **velocity, mode=("stop",))) == "stop"
    assert servo_mode(ServoCommand(name=name, position=np.array([0.1]), velocity=np.array([0.05]), max_effort=np.array([4.0]))) == "position"


def test_the_real_backend_refuses_a_velocity_command_before_sending_anything():
    """Velocity mode on hardware stays the rack runner's (its own guards); this backend refuses it, nothing is sent."""
    from test_hardware_interface import FakeRack, _open

    from sim2real.hardware import pendulum

    rack = FakeRack()
    hw = HardwareInterface(pendulum.ROBOT_CONFIG.joints, backend=_open(rack, cap_nm=3.0))
    before = list(rack.calls)
    with pytest.raises(BackendUnavailable, match="velocity"):
        hw.write(ServoCommand(name=("can11_hinge",), position=np.array([math.nan]), velocity=np.array([0.05]), max_effort=np.array([1.0])))
    assert [c for c in rack.calls[len(before):] if c.startswith(("set_", "position"))] == []
    hw.close()


def test_sim_backends_play_or_refuse_a_velocity_command_never_a_silent_stop():
    """KinematicConfig tracks the integrated target; AnalyticalConfig and MjcfConfig model no board control position, so they refuse."""
    import sim2real
    from sim2real.hardware import AnalyticalConfig, KinematicConfig

    twin = sim2real.examples.pendulum_can11(workers=1)
    command = dict(position=np.array([math.nan]), velocity=np.array([0.5]), max_effort=np.array([2.0]))
    with twin.connect(KinematicConfig()) as hw:
        q0 = float(hw.read().position[0])
        for _ in range(10):
            hw.write(ServoCommand(name=("can11_hinge",), **command))
        state = hw.read()
        assert float(state.velocity[0]) == 0.5 and float(state.position[0]) - q0 == pytest.approx(0.5 * 10 * hw.backend.period_s)
    with twin.connect(AnalyticalConfig()) as hw, pytest.raises(BackendUnavailable, match="velocity"):
        hw.write(ServoCommand(name=("can11_hinge",), **command))
