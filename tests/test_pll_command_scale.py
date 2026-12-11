"""A PLL twin's correction gets each command's gain scales (2026-12-11; PEP 0003's left item, PEP 0004).

The backend builds the twin's encoder-PLL correction with the board's configured gains (CAN 11: 31.8 N.m/rad), while a command
may send far more (the commissioning ruler's sweep: 1500). The board's PID runs at kp * kp_scale on the PLL's estimate, so the
correction must scale with the command: the backend writes each latched command's scales into the twin's PLL cell, which
bam_rack_twin's JointEffects reads (`kp_scale`, `kd_scale`; bam_dev_pkgs 6e9901d73). Device-free.

    env -u VIRTUAL_ENV MUJOCO_GL=egl PYTHONPATH=/home/bam/sim2real/src:/home/bam/dataclass_values/src \
        /home/bam/bam_ws/src/dev/bam_rack_twin/.venv/bin/python -m pytest -q /home/bam/sim2real/tests/test_pll_command_scale.py
"""

from __future__ import annotations

import dataclasses

import numpy as np
import pytest


def test_each_command_writes_its_gain_scales_into_the_pll_cell():
    pytest.importorskip("bam_rack_twin")
    from bam_rack_twin import schedule
    from robot_msgs.control import HardwareInterface, ServoCommand

    from sim2real.hardware import MujocoConfig, pendulum

    twin = dataclasses.replace(schedule.record_twin(11)[1], encoder_pll_hz=200.0)
    config = MujocoConfig(integral_scale=0.0)
    hw = HardwareInterface.from_robot_description(None, config, config=pendulum.ROBOT_CONFIG, parameters=twin)
    with hw:
        backend = hw.backend
        kp, kd = backend.board_gains_out
        for stiffness, damping in ((kp, kd), (2.0 * kp, 0.5 * kd), (48.0 * kp, 3.0 * kd)):
            q = float(hw.read().position[0])
            hw.write(ServoCommand(name=(pendulum.JOINT,), position=np.array([q]), velocity=np.array([0.0]),
                                  feedforward_effort=np.array([0.0]), stiffness=np.array([stiffness]), damping=np.array([damping]),
                                  max_effort=np.array([4.0])))
            assert backend.pll_scales == pytest.approx((stiffness / kp, damping / kd))


def test_a_twin_without_the_pll_has_no_cell():
    pytest.importorskip("bam_rack_twin")
    from bam_rack_twin import schedule
    from robot_msgs.control import HardwareInterface

    from sim2real.hardware import MujocoConfig, pendulum

    hw = HardwareInterface.from_robot_description(None, MujocoConfig(), config=pendulum.ROBOT_CONFIG, parameters=schedule.record_twin(11)[1])
    with hw:
        assert hw.backend.pll_scales is None
