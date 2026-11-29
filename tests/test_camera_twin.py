"""Device-free camera geometry, clock, and synthetic exposure gates."""

from dataclasses import replace

import numpy as np
import pytest

from robot_msgs.control import (
    Capture, Command, Condition, Configure, HardwareInterface, HwCommandSequence, HwStep,
    JointCommand, JointCommandSequence, JointTable, Reached, Servo, Settled, run_hw_sequence,
)
from robot_msgs.fiducial import FiducialArray, FiducialMount
from robot_msgs.geometry import Pose
from robot_msgs.robot import RobotConfig
from robot_msgs.sensor import CameraInfo
from robot_msgs.std import Header

from sim2real.hardware.camera_twin import CameraTwinConfig, CameraWorld
from sim2real.hardware.ur5e_twin import Ur5eTwinConfig, Ur5eWorld


INTRINSICS = CameraInfo(width=640, height=480, k=[[300, 0, 320], [0, 200, 240], [0, 0, 1]],
                        header=Header(frame_id="optical"))
CAMERA = Pose.from_xyz_rpy(0.15, -0.1, 0.3, 0, 0, 0)
MARKER = FiducialMount(id=7, dictionary="DICT_4X4_50", marker_length=0.2,
                       pose=Pose.from_xyz_rpy(0.05, 0.0, 0.0, 0, 0, 0))


def test_hidden_pose_uses_live_tool_geometry_and_replays_seeded_noise():
    tool = [Pose.from_xyz_rpy(0.3, 0.1, 1.3, 0, 0, 0)]
    world = CameraWorld(CAMERA, INTRINSICS, (MARKER,), tool_pose=lambda: tool[0],
                        clock_s=lambda: 8.5)
    twin = CameraTwinConfig(world).build(None, None)
    frame = twin.capture()
    assert isinstance(frame, FiducialArray)
    assert frame.header.stamp == 8.5 and frame.header.frame_id == "optical"
    assert len(frame) == 1 and frame.detections[0].id == 7 and frame.poses == ()
    expected = [[350, 300], [410, 300], [410, 260], [350, 260]]
    np.testing.assert_allclose(frame.detections[0].corners, expected, atol=1e-10)
    tool[0] = Pose.from_xyz_rpy(0.4, 0.1, 1.3, 0, 0, 0)
    np.testing.assert_allclose(twin.capture().detections[0].corners,
                               np.asarray(expected) + [30, 0], atol=1e-10)

    noisy = replace(world, pixel_noise_px=0.2, seed=42)
    first = CameraTwinConfig(noisy).build(None, None).capture()
    second = CameraTwinConfig(noisy).build(None, None).capture()
    assert first == second and first != twin.capture()


def test_sensor_channel_returns_readback_and_exposure_evidence():
    world = CameraWorld(CAMERA, INTRINSICS, (MARKER,),
                        tool_pose=lambda: Pose.from_xyz_rpy(0.3, 0.1, 1.3, 0, 0, 0),
                        best_exposure_us=3400.0)
    copy = RobotConfig.for_hardware("camera", JointTable(joints={}))
    hw = HardwareInterface.from_robot_description(None, CameraTwinConfig(world), config=copy)
    steps = tuple(step for exposure in (900, 3400, 8700) for step in (
        HwStep("camera", Configure("exposure_us", exposure)),
        HwStep("camera", Capture(str(exposure))),
    ))
    recorded = run_hw_sequence({"camera": hw}, HwCommandSequence({"camera": "camera"}, steps))
    assert recorded.status == "done"
    assert recorded.captures["3400"].settings["exposure_us"] == pytest.approx(3400)
    scores = {tag: entry.frame.detections[0].decision_margin
              for tag, entry in recorded.captures.items()}
    assert max(scores, key=scores.get) == "3400"
    assert float(recorded.captures["8700"].frame.header.meta["exposure_us"]) == 8700
    with pytest.raises(ValueError, match="exposure_us"):
        hw.configure(exposure_us=-1)


def test_markers_behind_camera_produce_empty_frame():
    hidden = CameraWorld(CAMERA, INTRINSICS, (MARKER,))
    assert len(CameraTwinConfig(hidden).build(None, None).capture()) == 0


def test_ur5e_motion_then_capture_uses_current_tool_and_common_clock():
    from robot_controllers.bench.ur5e import UR5E_JOINTS, Ur5eFeedforward, ur5e_board_config

    joints = JointTable(joints={name: Servo(can_id=i + 1) for i, name in enumerate(UR5E_JOINTS)})
    arm_config = RobotConfig.for_hardware("arm", joints)
    camera_config = RobotConfig.for_hardware("camera", JointTable(joints={}))
    # WHY tune the fixture: the high-bandwidth stock boards oscillate between encoder ticks.
    stock = ur5e_board_config()
    board = replace(stock, kp_nm_rad=tuple(gain * 0.15 for gain in stock.kp_nm_rad),
                    kd_nm_s_rad=tuple(gain * 0.2 for gain in stock.kd_nm_s_rad))
    with HardwareInterface.from_robot_description(None, Ur5eTwinConfig(Ur5eWorld(board_config=board)), config=arm_config) as arm:
        before = arm.read()
        pose = arm.backend.tool_pose
        camera_pose = pose() @ Pose.from_xyz_rpy(0, 0, -0.8, 0, 0, 0)
        marker = MARKER.replace(pose=Pose(), marker_length=0.05)
        world = CameraWorld(camera_pose, INTRINSICS, (marker,), tool_pose=pose,
                            clock_s=lambda: arm.read().header.stamp)
        goal = before.position.copy()
        goal[0] += 0.12
        gravity = Ur5eFeedforward("gravity")(goal, np.zeros_like(goal), np.zeros_like(goal))
        motion = JointCommandSequence(steps=(
            Command(tuple(JointCommand.to(name, target, speed=0.35, max_effort=100.0,
                                          feedforward_effort=hold)
                          for name, target, hold in zip(UR5E_JOINTS, goal, gravity, strict=True))),
            Condition((Reached(joints=UR5E_JOINTS, tolerance=0.005, speed=0.025),
                       Settled(joints=UR5E_JOINTS, speed=0.025, dwell=0.2)), timeout=5.0),
        ))
        plan = HwCommandSequence({"arm": "joints", "camera": "camera"}, (
            HwStep("arm", motion), HwStep("camera", Capture("after")),
        ))
        with HardwareInterface.from_robot_description(None, CameraTwinConfig(world), config=camera_config) as cam:
            initial = cam.backend.capture().detections[0].corners
            recording = run_hw_sequence({"arm": arm, "camera": cam}, plan)
        end = recording.runs[0].states[-1]
        assert recording.status == "done", f"{recording.reason}, delta {end.position - goal}, velocity {end.velocity}"
        capture = recording.captures["after"]
        assert capture.joint_state.header.stamp == capture.stamp == capture.frame.header.stamp
        assert capture.stamp > before.header.stamp
        assert capture.settle_residual <= 0.025
        current = capture.frame.detections[0].corners
        assert np.max(np.abs(current - initial)) > 2.0
        hand_in_camera = camera_pose.inverse() @ pose()
        camera_points = marker.transformed(hand_in_camera, "optical").corners_in_parent()
        projected = np.column_stack((300 * camera_points[:, 0] / camera_points[:, 2] + 320,
                                     200 * camera_points[:, 1] / camera_points[:, 2] + 240))
        error_px = float(np.max(np.abs(current - projected)))
        assert error_px < 1e-10
        print(f"UR5e mixed capture projection error {error_px:.4g} px at {capture.stamp:.3g} s")
