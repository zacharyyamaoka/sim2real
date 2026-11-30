"""MockConfig: state = command on N joints, a plan played in one jump that lands where KinematicConfig's tick loop lands, and injected
outcomes and faults.

    env -u VIRTUAL_ENV .venv/bin/python -m pytest -q tests/test_mock_backend.py      # from the sim2real checkout

WHY held to KinematicConfig tick for tick (hardware_interface_agent, ruler v3 column (e)): the mock only skips the ticks; what a skill or
a behaviour tree reads back (status, reason, when it ended, where the joint is) must be what the kinematic plant gives, or a tree
verified fast on the mock means nothing on the kinematic one.
"""

from __future__ import annotations

import math
import random
import time

import numpy as np
import pytest

from robot_msgs.control import HardwareInterface, JointCommand, JointCommandSequence, JointTable, Servo, run_sequence
from robot_msgs.control.helpers import hold, limp, move_by, move_to, wait
from robot_msgs.control.joint_command import Elapsed, Reached, Settled
from robot_msgs.control.primitives import Command, Condition, Record
from robot_msgs.robot import RobotConfig
from sim2real.hardware import Fault, KinematicConfig, MockConfig, Outcome, pendulum

J = pendulum.JOINT
SIX = ("shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint", "wrist_3_joint")


def open_mock(**options) -> HardwareInterface:
    return HardwareInterface.from_robot_description(None, MockConfig(**options), config=pendulum.ROBOT_CONFIG)


def open_kinematic(initial: float = 0.0) -> HardwareInterface:
    return HardwareInterface.from_robot_description(None, KinematicConfig(initial_rad=initial), config=pendulum.ROBOT_CONFIG)


def ended(run) -> float:
    return float(run.states[-1].header.stamp - run.states[0].header.stamp)


def random_plan(rng: random.Random, i: int) -> JointCommandSequence:
    steps = []
    for k in range(rng.randint(1, 7)):
        r, speed = rng.random(), rng.choice([0.3, 1.0, 2.5])
        if r < 0.25:
            steps += move_to(J, rng.uniform(-1, 1), speed, 3.0, tolerance=rng.choice([0.0175, 0.005, 0.05]))
        elif r < 0.4:
            steps += move_by(J, rng.uniform(-0.5, 0.5), speed, 3.0)
        elif r < 0.5:
            steps += hold(J, 3.0)
        elif r < 0.55:
            steps += limp(J)
        elif r < 0.65:
            steps += wait(rng.choice([0.0, 0.013, 0.25]))
        elif r < 0.75:
            settle = Settled(joints=(J,), speed=0.05, dwell=rng.choice([0.05, 0.3]), measure=rng.choice(["velocity", "position"]))
            steps.append(Condition((settle,), name=f"settle {k}"))
        elif r < 0.85:
            steps.append(Command((JointCommand.to(J, rng.uniform(-1, 1), speed=speed, max_effort=3.0),), name="preempt"))
        elif r < 0.93:
            steps.append(Condition((Elapsed(duration=rng.choice([0.02, 0.5])), Reached(joints=(J,), tolerance=0.0175)),
                                   mode=rng.choice(["any", "all"]), timeout=rng.choice([None, 0.3]), name="mixed"))
        else:
            steps.append(Condition((Reached(joints=(J,), tolerance=0.0175, dwell=rng.choice([0.05, 0.3])),),
                                   timeout=rng.choice([None, 0.2]), name="reach"))
    return JointCommandSequence(name=f"plan {i}", steps=steps)


def test_builds_from_a_robot_description_on_one_joint_and_on_six():
    hw = open_mock(initial={J: 0.25})
    assert hw.simulated and hw.joint_names == (J,) and hw.read().position[0] == pytest.approx(0.25)
    table = JointTable(joints={name: Servo(can_id=31 + i, sign=-1.0 if i % 2 else 1.0, offset_rad=0.19) for i, name in enumerate(SIX)})
    six = HardwareInterface.from_robot_description(None, MockConfig(initial={SIX[2]: -0.4}), config=RobotConfig.for_hardware("ur5e", table))
    state = six.read()
    assert state.name == SIX and state.position[2] == pytest.approx(-0.4) and state.truth.position[2] == pytest.approx(-0.4)
    run = run_sequence(six, JointCommandSequence(name="all six", steps=[move_to(j, 0.1 * i, 1.0, 3.0) for i, j in enumerate(SIX)]))
    assert run.status == "done" and run.pace["played"] is True
    np.testing.assert_allclose(six.read().position, [0.1 * i for i in range(6)], atol=1e-12)
    with pytest.raises(ValueError, match="does not have"):
        open_mock(initial={"elbow": 1.0})


def test_per_tick_it_is_state_equals_command():
    hw = open_mock()
    hw.write(_servo_command(0.3, ff=5.0, cap=2.0))
    state = hw.read()
    assert state.position[0] == pytest.approx(0.3) and state.effort[0] == pytest.approx(2.0) and state.header.stamp == pytest.approx(0.01)


def _servo_command(position: float, ff: float = 0.0, cap: float = 3.0):
    from robot_msgs.control import ServoCommand

    return ServoCommand(name=(J,), position=[position], velocity=[0.0], feedforward_effort=[ff], max_effort=[cap])


def test_a_jumped_plan_lands_where_the_kinematic_tick_loop_lands():
    rng = random.Random(20261130)
    mock, kinematic = open_mock(), open_kinematic()
    for i in range(80):
        plan = random_plan(rng, i)
        a, b = run_sequence(mock, plan), run_sequence(kinematic, plan)
        assert a.pace.get("played") is True, f"plan {i} was not jumped"
        assert (a.status, a.result.status, a.result.reason) == (b.status, b.result.status, b.result.reason), f"plan {i}"
        assert ended(a) == pytest.approx(ended(b), abs=1e-6), f"plan {i}: {ended(a)} vs {ended(b)}"
        assert a.states[-1].position[0] == pytest.approx(b.states[-1].position[0], abs=1e-9), f"plan {i}"
    assert mock.read().header.stamp == pytest.approx(kinematic.read().header.stamp, abs=1e-6)


def test_a_plan_it_does_not_model_is_ticked_and_gives_the_kinematic_answer():
    plan = JointCommandSequence(name="touch", steps=[*move_to(J, 0.4, 1.0, 3.0),
                                                     Condition((Elapsed(duration=0.1),), record=Record(J, "touch"), name="record")])
    mock, kinematic = open_mock(), open_kinematic()
    a, b = run_sequence(mock, plan), run_sequence(kinematic, plan)
    assert "played" not in a.pace and mock.backend.stats["plans_ticked"] == 1
    assert a.result.records["touch"] == b.result.records["touch"] and ended(a) == pytest.approx(ended(b))


def test_outcomes_are_a_queue_consumed_by_count_and_by_plan_name():
    hw = open_mock(outcomes=(Outcome(status="done", plan="pick"), Outcome(plan="pick", reason="dropped it"),
                             Outcome(plan="pick", reason="slipped", after_s=0.25), Outcome(plan="pick", status="done", duration_s=9.0)))
    pick = JointCommandSequence(name="pick", steps=[*move_to(J, 0.5, 1.0, 3.0), *wait(0.5)])
    other = JointCommandSequence(name="other", steps=wait(0.1))
    natural = ended(run_sequence(open_mock(initial={J: 0.5}), pick))  # every pick after the first starts at 0.5
    runs = [run_sequence(hw, plan) for plan in (other, pick, pick, pick, pick, pick)]
    assert [(r.status, r.result.reason if r.result else None) for r in runs[:3]] == [
        ("done", "finished all 1 primitives"), ("done", "finished all 3 primitives"), ("fault", "dropped it")]
    assert ended(runs[2]) == pytest.approx(natural)
    assert runs[3].result.reason == "slipped" and ended(runs[3]) == pytest.approx(0.25)
    assert runs[4].status == "done" and ended(runs[4]) == pytest.approx(9.0) and runs[4].states[-1].position[0] == pytest.approx(0.5)
    assert runs[5].status == "done" and ended(runs[5]) == pytest.approx(natural)  # the queue is empty: as written


def test_a_fault_ends_the_plan_running_at_its_time_on_the_mock_clock_once():
    hw = open_mock(faults=(Fault(at_s=1.0, reason="bus off"),))
    plan = JointCommandSequence(name="pick", steps=[*move_to(J, 0.5, 1.0, 3.0), *wait(0.3)])  # 0.86 s each
    first, second, third = (run_sequence(hw, plan) for _ in range(3))
    assert first.status == "done"
    assert second.status == "fault" and second.result.reason == "bus off"
    assert second.states[-1].header.stamp == pytest.approx(1.0)
    assert third.status == "done"


def test_a_fault_reaches_a_plan_the_mock_ticks():
    hw = open_mock(faults=(Fault(at_s=0.3, reason="bus off"),))
    plan = JointCommandSequence(name="touch", steps=[*move_to(J, 0.4, 1.0, 3.0),
                                                     Condition((Elapsed(duration=0.1),), record=Record(J, "touch"), name="record")])
    run = run_sequence(hw, plan)
    assert run.status == "fault" and run.result.reason == "bus off" and float(run.states[-1].header.stamp) == pytest.approx(0.3)


def test_max_seconds_stops_it_where_the_tick_loop_would():
    plan = JointCommandSequence(name="long", steps=[*move_to(J, 1.0, 0.5, 3.0)])
    a, b = run_sequence(open_mock(), plan, max_seconds=0.5), run_sequence(open_kinematic(), plan, max_seconds=0.5)
    assert a.status == b.status == "timeout" and ended(a) == pytest.approx(ended(b))
    assert a.states[-1].position[0] == pytest.approx(b.states[-1].position[0])


def test_realtime_factor_paces_the_jump():
    hw = open_mock(realtime_factor=20.0)
    plan = JointCommandSequence(name="pick", steps=[*move_to(J, 0.5, 1.0, 3.0), *wait(1.0)])
    started = time.perf_counter()
    run = run_sequence(hw, plan)
    wall = time.perf_counter() - started
    assert ended(run) / wall == pytest.approx(20.0, rel=0.25)


def test_it_runs_orders_of_magnitude_faster_than_the_tick_loop():
    plan = JointCommandSequence(name="pick", steps=[*move_to(J, 1.0, 0.5, 3.0), *wait(5.0), *move_to(J, -1.0, 0.5, 3.0)])
    speeds = {}
    for name, hw in (("mock", open_mock()), ("kinematic", open_kinematic())):
        started = time.perf_counter()
        run = run_sequence(hw, plan)
        speeds[name] = ended(run) / (time.perf_counter() - started)
    assert speeds["mock"] > 100 * speeds["kinematic"], speeds
    assert not math.isnan(speeds["mock"])
