"""RobotTwin.calibrate as a delegate: robot_skills.calibration_sequence -> robot_msgs.control.run_sequence -> robot_skills.identify.

    env -u VIRTUAL_ENV MUJOCO_GL=egl PYTHONPATH=/home/bam/sim2real/src:/home/bam/dataclass_values/src /home/bam/bam_ws/src/dev/bam_rack_twin/.venv/bin/python -m pytest -q -p no:cacheprovider /home/bam/sim2real/tests/test_calibration_sequence.py

WHY (Zach, Daily Note 2026-11-28, after "## APi feedback"): "All of our skills basically will output a static description, they output
like a policy and then we pass that to the controllers or directly to the hardware interface... So the calibration skill should...
output a joint command sequence, which we pass the joint command controller... This is a classic tiered architecture."
Held here, with no hardware and no bus (the golden numbers are tests/test_hardware_interface_golden.py's, frozen):
- the excitation is data: the same description gives byte-identical sequences, in two separate processes too;
- the JointCommandController playing a sequence (MuJoCo, steps clock) reads exactly what the tape replay read (stamps clock), so the
  move changes no number;
- the same sequence runs on two backends through the one generic executor, changing only the BackendConfig;
- a fitted twin says how it was measured.
"""

from __future__ import annotations

import dataclasses
import hashlib
import json
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("bam_rack_twin", reason="the pendulum tracer runs under bam_rack_twin's venv (sysid's runtime)")
pytest.importorskip("mujoco", reason="the MuJoCo backend needs the sim extra")

from robot_msgs.control import HardwareInterface, JointCommandSequence, run_sequence  # noqa: E402

import sim2real  # noqa: E402
from sim2real.calibration.sequence import excitation_sequences, tapes  # noqa: E402
from sim2real.hardware import AnalyticalConfig, KinematicConfig  # noqa: E402
from sim2real.hardware import tape as T  # noqa: E402
from sim2real.twin import _robot_skills, _sysid  # noqa: E402

REPO = Path(__file__).resolve().parents[1]


def digest(sequences) -> str:
    return hashlib.sha256(b"".join(json.dumps(s.to_dict(), sort_keys=True).encode() for s in sequences)).hexdigest()


@pytest.fixture(scope="module")
def twin():
    return sim2real.examples.pendulum_can11(workers=2)


@pytest.fixture(scope="module")
def world():
    sysid_describe, oracle, _, _ = _sysid()
    module = oracle.example_module("pendulum_can11")
    d = sysid_describe.load("pendulum_can11")
    return module, module.RealWorld(d, workers=1)


@pytest.fixture(scope="module")
def sequences(twin):
    return _robot_skills().calibration_sequence(twin.description)


def test_the_skill_returns_one_sequence_per_planned_run(twin, sequences, world):
    module, real = world
    plan = module.plan(real.description)
    assert all(isinstance(s, JointCommandSequence) for s in sequences)
    assert [s.name for s in sequences] == sorted(r["run"] for r in plan.train + plan.held_out)
    assert {s.joint_names for s in sequences} == {(module.JOINT,)}
    runs = tapes(twin.description)
    first = sequences[0]
    follow = first.primitives[0].commands[0]
    assert follow.mode == "follow" and len(follow.trajectory.t) == runs[first.name].t.size - 1  # the last row is never sent
    assert float(follow.trajectory.max_effort[0][0]) == float(runs[first.name].maximum_torque_nm)  # the run's cap


def test_the_sequences_are_byte_identical_every_time_and_in_another_process(twin, sequences):
    assert digest(sequences) == digest(excitation_sequences(twin))
    code = ("import hashlib, json, sim2real; from sim2real.calibration.sequence import excitation_sequences; "
            "s = excitation_sequences(sim2real.examples.pendulum_can11()); "
            "print(hashlib.sha256(b''.join(json.dumps(x.to_dict(), sort_keys=True).encode() for x in s)).hexdigest())")
    done = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, timeout=600)
    assert done.returncode == 0, done.stderr[-2000:]
    assert done.stdout.strip().splitlines()[-1] == digest(sequences)


def test_a_sequence_on_the_controller_reads_what_the_tape_replay_read(sequences, world, twin):
    """Three runs (kp 0.25, 0.5, 1: the gains ride on the tape): every channel of every state identical, bit for bit."""
    module, real = world
    runs = tapes(twin.description)
    jobs, keys = T.replay_jobs(runs, {"truth": real.twin()}, joint=module.JOINT, pid=module._rack()[2].output_pid(), scene_dir=module.SCENES)
    picked = [s for s in sequences if s.name.startswith("chirp-s900/fb/kp")][:3]
    assert len(picked) == 3
    for sequence in picked:
        start, truth, run, joint, pid = jobs[keys[("truth", sequence.name)]]
        old = T._play_job(start, truth, run, joint, pid)
        new = T.replay_of(run.t, T.run_on(start, truth, joint, sequence))
        for channel in ("t", "q", "qd", "tau", "mode"):
            assert np.array_equal(getattr(old, channel), getattr(new, channel)), (sequence.name, channel)


def test_the_same_sequence_runs_on_two_backends_through_the_generic_executor(sequences, twin):
    sequence = sequences[0]
    run = tapes(twin.description)[sequence.name]
    reads = {}
    for backend in (KinematicConfig(period_s=0.01, initial_rad=float(run.q[0])),
                    AnalyticalConfig(period_s=0.01, initial_rad=float(run.q[0]), pid=T.board_pid(run, sim2real.hardware.pendulum.board_pid()))):
        with HardwareInterface.from_robot_description(twin, backend, config=sim2real.hardware.pendulum.ROBOT_CONFIG) as hw:
            done = run_sequence(hw, sequence)
        assert done.status == "done", (type(backend).__name__, done.result)
        assert len(done.states) == run.t.size  # one read per tape row
        reads[type(backend).__name__] = np.array([float(s.position[0]) for s in done.states])
    target = np.asarray(sequence.primitives[0].commands[0].trajectory.positions)[:, 0]
    assert np.array_equal(reads["KinematicConfig"][1:], target)              # a perfect tracker reads back the targets
    assert not np.array_equal(reads["AnalyticalConfig"][1:], target)         # a plant with inertia does not


def test_steps_clock_is_only_for_mujoco_tape_starts():
    mujoco = T.sequence_start(sim2real.hardware.MujocoConfig(clock="stamps"))
    assert mujoco.clock == "steps"
    kinematic = KinematicConfig()
    assert T.sequence_start(kinematic) is kinematic


def test_no_module_top_import_of_robot_skills_in_sim2real():
    """The delegate's upward call is lazy (twin._robot_skills); nothing imports robot_skills when sim2real loads."""
    code = "import sys, sim2real, sim2real.twin, sim2real.hardware.tape, sim2real.calibration.sequence; assert 'robot_skills' not in sys.modules"
    done = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, timeout=300)
    assert done.returncode == 0, done.stderr[-2000:]
