"""A DESIGN RobotDescription (bam_robot_descriptions: links, joints and an Actuator interface holding its robot_models model)
connects to sim2real's one-joint backends directly, with no `components` join.

    env -u VIRTUAL_ENV PYTHONPATH=/home/bam/sim2real/src:/home/bam/robot_models/src:/home/bam/robot_msgs/src /home/bam/bam_ws/src/dev/bam_rack_twin/.venv/bin/python -m pytest -q -p no:cacheprovider /home/bam/sim2real/tests/test_design_description.py

The oracle is independent of the code under test: bam_robot_descriptions' PendulumCan11 was written from the twin of record's
scene, and bam_rack_twin's station_description(11) states that twin's priors (gravity 4.6612 N.m, bottom -0.3737 rad, whole-axis
inertia 0.12193 kg.m2, Coulomb 0.8331, viscous 0.15). Reading the design through its own MJCF must give those numbers back.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

pytest.importorskip("mujoco", reason="the design is read through its own MJCF (the sim extra)")
urdf = pytest.importorskip("bam_robot_descriptions.urdf", reason="a design description is bam_robot_descriptions'")
pytest.importorskip("robot_models")

from robot_msgs.control import BackendUnavailable, HardwareInterface, JointTable, Servo, ServoCommand  # noqa: E402
from robot_msgs.robot import RobotConfig  # noqa: E402

from sim2real.generic.gains import Gains  # noqa: E402
from sim2real.hardware import AnalyticalConfig, MjcfConfig, design, pendulum  # noqa: E402

STATION_11 = {"gravity_nm": 4.6611971558188605, "gravity_bottom_rad": -0.373684718743872, "armature_kg_m2": 0.12192564375276548,
              "frictionloss_nm": 0.8331252513929015, "damping_nm_s_rad": 0.149963}


def _pendulum_can11():
    # WHY: since bam_ws m2/description-from-parts the nominal PendulumCan11 is derived from its catalog parts
    # (no friction, datasheet inertia); the twin of record's fitted values are a calibration overlay on top.
    # This test checks the overlay. A bam_robot_descriptions tree from before that change has no overlay
    # module and its build() still returns the fitted values, so fall back to it.
    try:
        from bam_robot_descriptions.pendulum_twin_of_record import twin_of_record
    except ImportError:
        from bam_robot_descriptions.pendulum import PendulumCan11

        return PendulumCan11().build()
    return twin_of_record()


def _bare_design(mass=2.0, com=(0.0, 0.0, -0.2), rotor=3.2e-5, ratio=10.0, actuator=True):
    """One hinge about +x, the link hanging along -z at q = 0: no friction anywhere."""
    from robot_models import IntegratedServo

    elements = (urdf.frame_link("base"),
                urdf.RevoluteJoint("j1", parent="base", child="link", xyz=(0.0, 0.0, 0.4), axis=(1.0, 0.0, 0.0), lower=-3.0, upper=3.0,
                                   effort=12.0, velocity=30.0, damping=0.0, friction=0.0),
                urdf.Link("link", inertial=urdf.Inertial(mass, com, ixx=0.002, iyy=0.002, izz=0.0005)))
    interfaces = ()
    if actuator:
        model = IntegratedServo["M1.datasheet"](output_inertia=rotor * ratio**2, gear_ratio=ratio, rotor_inertia=rotor)
        interfaces = (urdf.Actuator("can11", "j1", gear_ratio=ratio, rotor_inertia=rotor, model=model),)
    return urdf.RobotDescription("bare_pendulum", elements=elements, interfaces=interfaces)


SIM = RobotConfig(name="bare_pendulum", components={"joints": JointTable(bus="sim", joints={"j1": Servo(can_id=11)})})


def test_a_design_gives_back_the_station_priors_it_was_written_from():
    values = pendulum.servo_values(_pendulum_can11())
    for name, expected in STATION_11.items():
        assert values[name] == pytest.approx(expected, rel=2e-3, abs=1e-4), name


def test_mounted_values_of_a_bare_hinge_are_its_physics():
    rd = _bare_design()
    values = design.mounted_values(rd)
    assert values["gravity_nm"] == pytest.approx(2.0 * 9.81 * 0.2, rel=1e-3)  # MuJoCo's default gravity, 9.81
    assert values["gravity_bottom_rad"] == pytest.approx(0.0, abs=1e-9)
    # whole-axis inertia: the link about the hinge (ixx + m r^2) plus the reflected rotor (ratio^2 rotor)
    assert values["armature_kg_m2"] == pytest.approx(0.002 + 2.0 * 0.04 + 100 * 3.2e-5, rel=1e-6)
    assert values["frictionloss_nm"] == 0.0 and values["damping_nm_s_rad"] == 0.0
    assert values["joint"] == "j1"


def test_a_design_without_an_actuator_is_refused_by_name():
    with pytest.raises(ValueError, match="no Actuator"):
        design.mounted_values(_bare_design(actuator=False))


def test_the_analytical_backend_holds_a_design_at_its_bottom():
    hw = HardwareInterface.from_robot_description(_bare_design(), AnalyticalConfig(pid=Gains(kp=800.0, kd=12.0)), config=SIM)
    command = ServoCommand(name=("j1",), position=np.array([0.0]))
    for _ in range(100):
        hw.write(command)
    state = hw.read()
    assert hw.simulated and state.position[0] == pytest.approx(0.0, abs=1e-6)


def test_mjcf_with_no_model_plays_the_descriptions_own_mjcf_and_agrees_with_the_closed_form():
    """A free swing released 0.3 rad off the bottom: the description's MJCF (MjcfConfig, model None) and the closed form on the values
    read from that MJCF (AnalyticalConfig) must swing alike. Small-angle period 2 pi sqrt(I / G) = 1.29 s here."""
    rd = _bare_design()
    sim = HardwareInterface.from_robot_description(rd, MjcfConfig(model=None, initial_rad=0.3, period_s=0.01), config=SIM)
    closed = HardwareInterface.from_robot_description(rd, AnalyticalConfig(pid=Gains(), initial_rad=0.3, period_s=0.01, substeps=40), config=SIM)
    stop = ServoCommand(name=("j1",), position=np.array([math.nan]), mode=("stop",))
    for _ in range(120):
        sim.write(stop)
        closed.write(stop)
    assert sim.read().position[0] == pytest.approx(closed.read().position[0], abs=2e-3)
    assert sim.read().truth is not None


def test_mjcf_uses_its_pid_when_a_command_names_no_gains():
    rd = _bare_design()
    hw = HardwareInterface.from_robot_description(rd, MjcfConfig(model=None, pid=Gains(kp=800.0, kd=12.0), cap_nm=12.0), config=SIM)
    command = ServoCommand(name=("j1",), position=np.array([0.2]))
    for _ in range(300):
        hw.write(command)
    # a PD with no integral sags by G sin(q) / kp_rad: 3.92 sin(0.2) / (800 / 2 pi) = 0.0061 rad
    assert hw.read().position[0] == pytest.approx(0.2 - 3.924 * math.sin(0.2) / (800 / (2 * math.pi)), abs=1.5e-3)


def test_mjcf_needs_a_model_or_a_description():
    with pytest.raises(BackendUnavailable, match="model"):
        HardwareInterface.from_robot_description(object(), MjcfConfig(model=None), config=SIM)


def test_the_rack_twin_builds_from_a_design():
    pytest.importorskip("bam_rack_twin", reason="the rack twin runs under bam_rack_twin's venv")
    from sim2real.hardware import MujocoConfig

    hw = HardwareInterface.from_robot_description(_pendulum_can11(), MujocoConfig(), config=pendulum.ROBOT_CONFIG)
    bottom = STATION_11["gravity_bottom_rad"]
    assert hw.read().position[0] == pytest.approx(bottom, abs=1e-3)
    for _ in range(20):
        hw.write(ServoCommand(name=(pendulum.JOINT,), position=np.array([bottom]), max_effort=np.array([4.0])))
    assert hw.read().position[0] == pytest.approx(bottom, abs=5e-3)
    hw.close()
