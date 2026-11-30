"""End to end on generic parts only (robot_models PEP 0006): a description, a HardwareInterface on a sim backend, steps.

No hardware, no catalogue part, no unit: a one-joint pendulum on the closed-form backend, and a six-joint arm with a
conveyor on the mock backend; then one what-if sweep of the servo's torque limit.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

pytest.importorskip("robot_models.generic")

from robot_models.generic import OutsideRange, generic  # noqa: E402
from robot_msgs.control import HardwareInterface, ServoCommand  # noqa: E402

from sim2real.generic import (  # noqa: E402
    GRAVITY,
    analytical_config,
    arm_with_conveyor,
    held_angle,
    pendulum,
)
from sim2real.hardware import MockConfig  # noqa: E402


def test_a_pendulum_from_one_generic_servo_steps_on_the_analytical_backend():
    servo = generic("integrated_servo", peak_torque=20.0, max_output_speed=3.0)
    rd = pendulum(servo, load_mass=1.0, arm_length=0.2)
    assert rd.realness == "generic" and rd.generic_components == ("hinge",)
    hw = HardwareInterface.from_robot_description(rd, analytical_config(rd))
    assert hw.simulated and hw.joint_names == ("hinge",)
    command = ServoCommand(name=("hinge",), position=np.array([0.5]))
    for _ in range(300):
        hw.write(command)
    state = hw.read()
    assert state.position[0] == pytest.approx(0.5, abs=0.05)
    assert state.header.stamp == pytest.approx(3.0)


def test_every_value_of_a_generic_description_says_it_is_generic():
    rd = arm_with_conveyor()
    for component in rd.components:
        if component.type == "deployment":
            continue
        assert component.part == f"generic/{component.type}"
        for name, value in component.parameters.items():
            assert value.basis.value == "chosen", (component.id, name)
            assert value.source.startswith("generic "), (component.id, name, value.source)


def test_a_six_joint_arm_and_a_conveyor_from_generic_parts_step_on_the_mock_backend():
    limits = ((-math.pi, math.pi),) * 6
    chain = generic("rigid_body_chain", joint_position_limits=limits)
    servos = [generic("integrated_servo", peak_torque=torque, max_output_speed=3.14)
              for torque in (150.0, 150.0, 150.0, 28.0, 28.0, 28.0)]
    belt = generic("conveyor", belt_length=3.0, belt_width=0.6, max_belt_speed=0.4)
    rd = arm_with_conveyor(chain, servos, belt)
    assert rd.joints == tuple(f"joint_{index}" for index in range(1, 7))
    assert rd.component("joint_4").parameters["peak_torque"] == 28.0
    assert rd.component("belt").parameters["belt_length"] == 3.0
    assert rd.component("arm").parameters["joint_position_limits"] == limits
    hw = HardwareInterface.from_robot_description(rd, MockConfig())
    target = np.array([0.1, -0.5, 0.8, 0.0, 1.2, -0.3])
    for _ in range(5):
        hw.write(ServoCommand(name=rd.joints, position=target))
    state = hw.read()
    assert state.name == rd.joints
    np.testing.assert_allclose(state.position, target)


def test_a_hardware_interface_on_a_generic_description_carries_the_generic_label():
    rd = pendulum()
    hw = HardwareInterface.from_robot_description(rd, analytical_config(rd))
    assert hw.description.realness == "generic"
    assert hw.description.component("hinge").part == "generic/integrated_servo"


def test_a_generic_servo_outside_its_range_is_refused_before_any_sim_runs():
    with pytest.raises(OutsideRange):
        pendulum(generic("integrated_servo", peak_torque=-1.0))


def test_what_if_the_torque_limit_moves_the_held_angle_smoothly():
    """The sweep: below the load's gravity torque the joint sags to asin(peak / gravity torque); above, it holds."""
    gravity_torque = 2.0 * GRAVITY * 0.3  # the default load of held_angle: 2 kg at 0.3 m
    torques = np.linspace(1.0, 10.0, 10)
    angles = np.array([held_angle(torque) for torque in torques])
    assert np.all(np.diff(angles) >= -1e-5), angles            # more torque never holds it lower
    assert angles[-1] - angles[0] > 1.0, angles                 # and it matters: over a radian across the sweep
    for torque, angle in zip(torques, angles):
        if torque < 0.9 * gravity_torque:
            assert angle == pytest.approx(math.asin(torque / gravity_torque), abs=0.03), (torque, angle)
