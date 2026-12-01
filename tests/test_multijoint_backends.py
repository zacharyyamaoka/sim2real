"""KinematicConfig and MjcfConfig on every joint of an arm: the UR5e and the BAM five-bar behind one robot_msgs HardwareInterface.

    env -u VIRTUAL_ENV PYTHONPATH=/home/bam/sim2real/src:/home/bam/robot_models/src:/home/bam/robot_msgs/src:/home/bam/dataclass_values/src /home/bam/bam_ws/src/dev/bam_rack_twin/.venv/bin/python -m pytest -q -p no:cacheprovider /home/bam/sim2real/tests/test_multijoint_backends.py

WHY (hardware_interface_agent ideas.md I-034; the SPPM single-arm restart, Daily Note 2026-12-01): the SPPM ladder runs each arm on
{kinematic, physics (MuJoCo), reality} through the same HardwareInterface. Both sim backends refused more than one joint, so ruler v3's
(e) cell was `missing` for the UR5e and BAM FB arms although the mock built for both.

Oracles, none of them the code under test:
- MockConfig (state = command on N joints, already held to KinematicConfig on one joint) for the kinematic rule on N joints;
- robot_models' part-type conformance suite (PEP 0005) on one joint of each arm, as the hardware_interface_agent probe runs it;
- MuJoCo's own physics for the hold tests, judged at the ruler's 0.2 deg joint target (hardware_interface_agent ruler v2 THRESHOLDS);
- the models' own stated drive limits (cad2robot's actuatorfrcrange; the UR5e datasheet efforts in bam_robot_descriptions).
"""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest
from robot_msgs.control import BackendUnavailable, HardwareInterface, JointTable, Servo, ServoCommand
from robot_msgs.robot import RobotConfig

from sim2real.generic.gains import Gains
from sim2real.hardware import KinematicConfig, MjcfConfig, MockConfig

UR5E = ("shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint", "wrist_3_joint")
# bam_fb_v2 as cad2robot exported it (sim2real.hardware.fivebar_twin.BAM_JOINT_ROLES): j1, j2, c1, w1, w2, w3 and the crab claw
BAM_FB = ("revolute_3", "revolute_6", "revolute_7", "revolute_11", "revolute_14", "revolute_17", "revolute_5")
CLAW = "revolute_5"
MODELS = Path.home() / "robot_controllers" / "src" / "robot_controllers" / "bench" / "models"
UR5E_XML, BAM_FB_XML = MODELS / "ur5e_bare.xml", MODELS / "bam_fb_v2_bare.xml"
# The UR5e datasheet efforts (bam_robot_descriptions pick_place_cells._UR5E: Menagerie forcerange / ur_description, N.m)
UR5E_CAPS = dict(zip(UR5E, (150.0, 150.0, 150.0, 28.0, 28.0, 28.0), strict=True))
HOLD_DEG = 0.2  # the ruler's joint target (hardware_interface_agent grid/parts.py THRESHOLDS joint_position_deg)


def _copy(name: str, joints, **servo) -> RobotConfig:
    table = JointTable(bus="sim", joints={j: Servo(can_id=31 + i, **servo.get(j, {})) for i, j in enumerate(joints)})
    return RobotConfig.for_hardware(name, table)


def _position(names, q, **fields) -> ServoCommand:
    return ServoCommand(name=tuple(names), position=np.asarray(q, dtype=float), **fields)


# ------------------------------------------------------------------------------------------------------------ kinematic, N joints


def test_kinematic_builds_for_the_ur5e_and_reads_back_every_joint_in_the_joint_frame():
    config = _copy("ur5e_sim", UR5E, shoulder_lift_joint={"sign": -1.0, "offset_rad": 0.3})
    hw = HardwareInterface.from_robot_description(None, KinematicConfig(caps=UR5E_CAPS), config=config)
    assert hw.joint_names == UR5E
    target = np.radians([10.0, -60.0, 45.0, -30.0, 90.0, 5.0])
    hw.write(_position(UR5E, target, velocity=np.full(6, 0.1), feedforward_effort=np.array([200.0, -10.0, 0.0, 30.0, 0.0, 0.0])))
    state = hw.read()
    assert state.name == UR5E
    np.testing.assert_allclose(state.position, target, atol=1e-12)          # joint frame through the copy's sign and offset
    np.testing.assert_allclose(state.truth.position, target, atol=1e-12)    # GroundTruth is joint-frame too
    np.testing.assert_allclose(state.velocity, np.full(6, 0.1), atol=1e-12)  # joint frame: sign applied twice
    # effort = the feed-forward capped by each joint's own cap (150 / 28 N.m), not the pendulum board's 4 N.m
    np.testing.assert_allclose(state.effort, [150.0, -10.0, 0.0, 28.0, 0.0, 0.0], atol=1e-12)
    assert state.header.stamp == pytest.approx(hw.period_s)


def test_kinematic_one_joint_command_holds_the_others():
    hw = HardwareInterface.from_robot_description(None, KinematicConfig(initial={"elbow_joint": 0.5}), config=_copy("ur5e_sim", UR5E))
    start = hw.read().position.copy()
    assert start[2] == pytest.approx(0.5) and not np.any(np.delete(start, 2))
    hw.write(_position(("wrist_2_joint",), [1.2]))
    after = hw.read().position
    assert after[4] == pytest.approx(1.2)
    np.testing.assert_allclose(np.delete(after, 4), np.delete(start, 4), atol=0.0)


def test_kinematic_on_the_five_bar_agrees_with_the_mock_tick_for_tick():
    config = _copy("bam_fb_sim", BAM_FB, revolute_6={"sign": -1.0, "offset_rad": -0.4})
    kin = HardwareInterface.from_robot_description(None, KinematicConfig(cap_nm=math.inf), config=config)
    mock = HardwareInterface.from_robot_description(None, MockConfig(jump=False), config=config)
    rng = np.random.default_rng(7)
    for tick in range(50):
        names = BAM_FB if tick % 3 else tuple(rng.choice(BAM_FB, size=3, replace=False))
        mode = None if tick % 7 else ("stop",) * len(names)
        command = _position(names, rng.uniform(-1.0, 1.0, len(names)), velocity=rng.uniform(-0.5, 0.5, len(names)),
                            feedforward_effort=rng.uniform(-2.0, 2.0, len(names)), mode=mode)
        kin.write(command)
        mock.write(command)
        a, b = kin.read(), mock.read()
        for field in ("position", "velocity", "effort"):
            np.testing.assert_allclose(getattr(a, field), getattr(b, field), atol=1e-12, err_msg=f"tick {tick} {field}")
            np.testing.assert_allclose(getattr(a.truth, field), getattr(b.truth, field), atol=1e-12, err_msg=f"tick {tick} truth {field}")
        assert a.header.stamp == pytest.approx(b.header.stamp)


def test_kinematic_refuses_a_joint_the_copy_does_not_have():
    with pytest.raises(ValueError, match="does not have"):
        HardwareInterface.from_robot_description(None, KinematicConfig(caps={"no_such_joint": 1.0}), config=_copy("ur5e_sim", UR5E))
    hw = HardwareInterface.from_robot_description(None, KinematicConfig(), config=_copy("ur5e_sim", UR5E))
    with pytest.raises(ValueError, match="no servo"):
        hw.backend.write(ServoCommand(name=("nope",), position=np.array([0.0])))


# ------------------------------------------------------------------------------------------------------------ conformance


@pytest.mark.parametrize("arm", ["ur5e", "bam_fb"])
def test_one_joint_of_each_arm_passes_the_servo_conformance_suite(arm):
    """robot_models' SERVO suite through its HardwareInterfaceServo adapter (one joint of an N-joint interface), as the
    hardware_interface_agent part_contracts probe runs every servo implementation."""
    rm = pytest.importorskip("robot_models.interfaces")
    from robot_models.interfaces.conformance import Case, run_case

    joints, joint = (UR5E, "shoulder_lift_joint") if arm == "ur5e" else (BAM_FB, "revolute_6")

    def make():
        hw = HardwareInterface.from_robot_description(None, KinematicConfig(), config=_copy(f"{arm}_sim", joints))
        return rm.HardwareInterfaceServo(hw, joint=joint)

    outcomes = list(run_case(Case(f"sim2real kinematic {arm}", rm.SERVO, make)))
    failed = [(o.check, o.detail) for o in outcomes if o.result == "fail"]
    assert not failed, failed
    assert any(o.result == "pass" for o in outcomes)


# ------------------------------------------------------------------------------------------------------------ MuJoCo, N joints


def _hold(hw, names, target, gains, seconds=1.5):
    kp, kd = gains
    command = _position(names, target, stiffness=np.asarray(kp, float), damping=np.asarray(kd, float))
    for _ in range(round(seconds / hw.period_s)):
        hw.write(command)
    return hw.read()


@pytest.fixture
def mujoco():
    return pytest.importorskip("mujoco", reason="the physics back end is the sim extra")


def test_mjcf_holds_a_ur5e_pose_under_gravity_with_the_datasheet_caps(mujoco):
    if not UR5E_XML.exists():
        pytest.skip(f"robot_controllers' UR5e model is not checked out ({UR5E_XML})")
    config = _copy("ur5e_sim", UR5E)
    pose = np.radians([20.0, -70.0, 60.0, -80.0, -90.0, 10.0])
    gains = ([4000.0] * 3 + [400.0] * 3, [200.0] * 3 + [20.0] * 3)
    hw = HardwareInterface.from_robot_description(
        None, MjcfConfig(model=str(UR5E_XML), caps=UR5E_CAPS, gravity_compensation=True, initial=dict(zip(UR5E, pose))), config=config)
    np.testing.assert_allclose(hw.backend.caps, list(UR5E_CAPS.values()))
    state = _hold(hw, UR5E, pose, gains)
    assert state.name == UR5E and state.truth.name == UR5E
    error_deg = np.degrees(np.abs(state.position - pose))
    assert error_deg.max() < HOLD_DEG, error_deg
    np.testing.assert_allclose(state.position, state.truth.position, atol=1e-12)
    assert np.all(np.abs(state.effort) <= np.array(list(UR5E_CAPS.values())) + 1e-9)
    # and the cap is honoured: at the pendulum board's 4 N.m the shoulder cannot hold the arm up
    weak = HardwareInterface.from_robot_description(
        None, MjcfConfig(model=str(UR5E_XML), gravity_compensation=True, initial=dict(zip(UR5E, pose))), config=config)
    sagged = _hold(weak, UR5E, pose, gains, seconds=0.5)
    assert np.degrees(abs(sagged.position[1] - pose[1])) > 5.0


def test_mjcf_moves_a_ur5e_joint_it_is_told_to_and_leaves_an_unnamed_one_to_the_physics(mujoco):
    if not UR5E_XML.exists():
        pytest.skip(f"robot_controllers' UR5e model is not checked out ({UR5E_XML})")
    hw = HardwareInterface.from_robot_description(None, MjcfConfig(model=str(UR5E_XML), caps=UR5E_CAPS), config=_copy("ur5e", UR5E))
    before = hw.read().position.copy()
    state = _hold(hw, ("shoulder_pan_joint",), [0.4], ([2000.0], [100.0]), seconds=1.0)
    assert np.degrees(abs(state.position[0] - 0.4)) < HOLD_DEG
    assert np.degrees(abs(state.position[1] - before[1])) > 1.0  # the shoulder lift, never commanded, fell under gravity


def test_mjcf_drives_the_five_bar_and_its_claw_with_the_models_own_drive_limits(mujoco):
    if not BAM_FB_XML.exists():
        pytest.skip(f"robot_controllers' bam_fb_v2 model is not checked out ({BAM_FB_XML})")
    hw = HardwareInterface.from_robot_description(None, MjcfConfig(model=str(BAM_FB_XML), gravity_compensation=True),
                                                  config=_copy("bam_fb_sim", BAM_FB))
    # cad2robot's actuatorfrcrange: 24.25 N.m on the JMC drives, 3.47 N.m on the wrist and claw servos
    np.testing.assert_allclose(hw.backend.caps, [24.25, 24.25, 24.25, 3.47, 3.47, 3.47, 3.47])
    start = hw.read().position.copy()
    target = start.copy()
    target[BAM_FB.index(CLAW)] = 0.6  # open the claw
    # WHY stiff drives: gravity_compensation is the open tree's bias; the passive links' weight reaches j2 and c1 through the loop
    # closure (an equality constraint), so the PD carries it (~7 N.m on j2): kp 3000 N.m/rad keeps that under the 0.2 deg gate.
    gains = ([3000.0] * 3 + [30.0] * 4, [30.0] * 3 + [0.5] * 4)
    state = _hold(hw, BAM_FB, target, gains, seconds=2.0)
    error_deg = np.degrees(np.abs(state.position - target))
    assert error_deg.max() < HOLD_DEG, dict(zip(BAM_FB, error_deg.round(4)))


def test_mjcf_builds_from_the_r3_description_own_mjcf(mujoco):
    """MjcfConfig(model=None) plays rd.to_mjcf_string(): bam_robot_descriptions' R3 five-bar arm (its motors carry no bias, so
    they stay), with the description's own effort limits as caps."""
    cells = pytest.importorskip("bam_robot_descriptions.pick_place_cells", reason="the R3 description is bam_robot_descriptions'")
    rd = cells.r3_fivebar_arm()
    joints = cells.R3_ARM_JOINTS
    efforts = rd.joint_limits(joints).max_effort
    hw = HardwareInterface.from_robot_description(
        rd, MjcfConfig(model=None, caps=dict(zip(joints, efforts)), gravity_compensation=True), config=_copy("r3_sim", joints))
    assert hw.joint_names == joints and hw.description is rd
    start = hw.read().position.copy()
    target = start + np.radians([10.0, -5.0, 0.0, 15.0, -15.0, 20.0])
    # the open tree's crank links (c1, c2) swing free about the shoulder axis: the shoulder needs the damping
    state = _hold(hw, joints, target, ([500.0, 500.0, 200.0] + [20.0] * 3, [20.0, 10.0, 5.0] + [0.2] * 3), seconds=2.0)
    error_deg = np.degrees(np.abs(state.position - target))
    assert error_deg.max() < HOLD_DEG, dict(zip(joints, error_deg.round(4)))


def test_mjcf_refuses_a_joint_the_model_does_not_have(mujoco, tmp_path):
    scene = tmp_path / "two.xml"
    scene.write_text(
        '<mujoco><worldbody><body><joint name="a" axis="0 0 1"/><geom size="0.1" mass="1"/>'
        '<body pos="0.3 0 0"><joint name="b" axis="0 0 1"/><geom size="0.1" mass="1"/></body></body></worldbody>'
        '<actuator><motor joint="a"/></actuator></mujoco>', encoding="utf-8")
    with pytest.raises(BackendUnavailable, match="no joint 'c'"):
        HardwareInterface.from_robot_description(None, MjcfConfig(model=str(scene)), config=_copy("two", ("a", "c")))
    with pytest.raises(ValueError, match="does not have"):
        HardwareInterface.from_robot_description(None, MjcfConfig(model=str(scene), caps={"c": 1.0}), config=_copy("two", ("a", "b")))
    hw = HardwareInterface.from_robot_description(None, MjcfConfig(model=str(scene)), config=_copy("two", ("a", "b")))  # the motor stays
    assert hw.joint_names == ("a", "b")


def test_mjcf_define_relabels_one_servo_of_many(mujoco):
    if not UR5E_XML.exists():
        pytest.skip(f"robot_controllers' UR5e model is not checked out ({UR5E_XML})")
    hw = HardwareInterface.from_robot_description(None, MjcfConfig(model=str(UR5E_XML), caps=UR5E_CAPS), config=_copy("ur5e", UR5E))
    before = hw.read()
    hw.write(ServoCommand(name=UR5E, position=np.full(6, np.nan), mode=("stop",) * 6), {"wrist_3_joint": 1.0})
    after = hw.read()
    # the reading is relabelled at the define (1.0 at the plant's position then); the plant moved on for one period after
    shift = 1.0 - float(before.truth.position[5])
    assert float(after.position[5] - after.truth.position[5]) == pytest.approx(shift, abs=1e-6)
    np.testing.assert_allclose(np.delete(after.position - after.truth.position, 5), 0.0, atol=1e-12)
    np.testing.assert_allclose(after.truth.position, before.truth.position, atol=1e-3)  # the plant did not jump
    with pytest.raises(ValueError, match="define"):
        hw.backend.write(ServoCommand(name=("shoulder_pan_joint",), position=np.array([0.0])), {"nope": 0.0})
