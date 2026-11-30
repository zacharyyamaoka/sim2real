"""A gymnasium Env over any robot_msgs HardwareInterface (sim2real.gym): gymnasium's own env checker passes, a random rollout runs,
and nothing in it knows what robot it drives.

    env -u VIRTUAL_ENV PYTHONPATH=/home/bam/sim2real/src /home/bam/bam_ws/src/deployments/pendulum_can11/.venv/bin/python -m pytest -q -p no:cacheprovider /home/bam/sim2real/tests/test_gym_env.py
"""

from __future__ import annotations

import numpy as np
import pytest

gymnasium = pytest.importorskip("gymnasium", reason="the gym extra")
pytest.importorskip("robot_models.generic")

from gymnasium.utils.env_checker import check_env  # noqa: E402
from robot_models.generic import generic  # noqa: E402
from robot_msgs.control import HardwareInterface, JointTable, Servo  # noqa: E402
from robot_msgs.robot import RobotConfig  # noqa: E402

from sim2real.generic import analytical_config, arm_with_conveyor, pendulum  # noqa: E402
from sim2real.gym import HardwareEnv, joint_bounds  # noqa: E402
from sim2real.hardware import MockConfig  # noqa: E402


def _pendulum_env(**options):
    rd = pendulum(generic("integrated_servo", peak_torque=20.0, max_output_speed=3.0), load_mass=1.0, arm_length=0.2)
    return HardwareEnv(lambda: HardwareInterface.from_robot_description(rd, analytical_config(rd)), low=[-2.0], high=[2.0], **options)


def test_gymnasiums_env_checker_passes_on_a_sim_interface():
    env = _pendulum_env(max_steps=50)
    check_env(env, skip_render_check=True)
    env.close()


def test_a_random_rollout_steps_reads_and_truncates():
    env = _pendulum_env(max_steps=40)
    observation, info = env.reset(seed=3)
    assert observation.shape == (2,) and observation.dtype == np.float32
    assert info["joints"] == ("hinge",) and info["backend"]
    env.action_space.seed(3)
    steps, truncated = 0, False
    while not truncated:
        observation, reward, terminated, truncated, info = env.step(env.action_space.sample())
        assert env.observation_space.contains(observation) and reward == 0.0 and not terminated
        steps += 1
    assert steps == 40 and info["stamp"] == pytest.approx(0.4)
    env.close()


def test_the_action_is_the_position_target_it_holds():
    env = _pendulum_env(max_steps=400)
    env.reset(seed=0)
    for _ in range(300):
        observation, *_ = env.step(np.array([0.5], dtype=np.float32))
    assert observation[0] == pytest.approx(0.5, abs=0.05)
    env.close()


def test_reset_reconnects_so_episodes_start_alike():
    env = _pendulum_env(max_steps=20)
    first, _ = env.reset(seed=1)
    for _ in range(10):
        env.step(np.array([1.0], dtype=np.float32))
    again, _ = env.reset(seed=1)
    np.testing.assert_array_equal(first, again)
    env.close()


def test_a_reward_is_the_callers_and_a_many_joint_robot_works_alike():
    rd = arm_with_conveyor()
    names = rd.joints
    config = RobotConfig(name="arm", components={"joints": JointTable(bus="sim", joints={j: Servo(can_id=i + 1) for i, j in enumerate(names)})})
    env = HardwareEnv(lambda: HardwareInterface.from_robot_description(rd, MockConfig(), config=config), low=[-1.0] * len(names),
                      high=[1.0] * len(names), reward=lambda observation, action: -float(np.sum(np.square(action))), max_steps=5)
    observation, _ = env.reset(seed=0)
    assert observation.shape == (2 * len(names),)
    _, reward, *_ = env.step(np.full(len(names), 0.5, dtype=np.float32))
    assert reward == pytest.approx(-0.25 * len(names))
    env.close()


def test_bounds_come_from_the_descriptions_joint_limits():
    class Joint:
        def __init__(self, name, lower, upper):
            self.name, self.lower, self.upper = name, lower, upper

    class Design:
        elements = (Joint("j1", -1.5, 0.5), Joint("j2", -3.0, 3.0))

    assert joint_bounds(Design(), ("j2", "j1")) == ((-3.0, -1.5), (3.0, 0.5))
    with pytest.raises(ValueError, match="no limits for"):
        joint_bounds(Design(), ("j3",))


def test_mismatched_bounds_are_refused():
    with pytest.raises(ValueError, match="one low and one high per joint"):
        _pendulum_env(max_steps=5, ).__class__(lambda: None, low=[0.0], high=[1.0, 2.0])
