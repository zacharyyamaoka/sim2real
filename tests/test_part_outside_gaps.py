"""The gaps robot_models' part-type conformance suite (PEP 0005, `robot_models.interfaces.conformance`) found here.

- A servo takes settings: KinematicConfig and ClawTwinConfig declare a torque cap (`cap_nm`) HardwareInterface.configure can set,
  read back, and refuse outside its declared range; the cap bounds the torque the plant reports or applies.
- A camera returns an Image: CameraTwinConfig(output="image") renders the fiducials into a mono8 frame the stock ArUco
  detector reads back to the corners the detector channel (the default, a FiducialArray) reports.

WHY (hardware_interface_agent run E004-part-contracts, ideas.md I-025): every part type takes settings, sensors too; all
cameras look the same from the outside (Zach, Daily Note 2026-11-29).
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from robot_msgs.control import HardwareInterface, JointTable, Servo, ServoCommand
from robot_msgs.fiducial import FiducialArray, FiducialMount
from robot_msgs.geometry import Pose
from robot_msgs.robot import RobotConfig
from robot_msgs.sensor import CameraInfo, Image
from robot_msgs.std import Header

from sim2real.hardware import ClawTwinConfig, ClawWorld, KinematicConfig, pendulum
from sim2real.hardware.camera_twin import CameraTwinConfig, CameraWorld


def _command(position: float, feedforward: float = 0.0) -> ServoCommand:
    return ServoCommand(name=("hinge",), position=np.array([position]), feedforward_effort=np.array([feedforward]))


def test_kinematic_declares_a_torque_cap_it_honours():
    hw = HardwareInterface.from_robot_description(None, KinematicConfig(), config=pendulum.ROBOT_CONFIG)
    key = hw.joint_names[0]
    assert "cap_nm" in hw.settings(), "a servo must take a setting: the torque cap"
    hw.write(ServoCommand(name=(key,), position=np.array([0.1]), feedforward_effort=np.array([9.0])))
    assert float(hw.read().effort[0]) == pytest.approx(KinematicConfig().cap_nm)  # the feed-forward is capped
    back = hw.configure(cap_nm=1.5)
    assert float(back["cap_nm"]) == pytest.approx(1.5)
    hw.write(ServoCommand(name=(key,), position=np.array([0.1]), feedforward_effort=np.array([-9.0])))
    assert float(hw.read().effort[0]) == pytest.approx(-1.5)
    with pytest.raises(ValueError):
        hw.configure(cap_nm=50.0)  # above the board's maximum_torque: refused, never clamped


def _claw_config() -> RobotConfig:
    return RobotConfig.for_hardware("claw", JointTable(bus="can", joints={"claw": Servo(can_id=17)}), {"can": "/dev/null"})


def test_claw_declares_a_torque_cap_it_honours():
    hw = HardwareInterface.from_robot_description(None, ClawTwinConfig(ClawWorld(start_rad=math.radians(45.0))),
                                                  config=_claw_config())
    key = hw.joint_names[0]
    declared = hw.settings()
    assert "cap_nm" in declared, "a servo must take a setting: the torque cap"
    assert float(declared["cap_nm"]) == pytest.approx(0.3)  # the stock claw's _MAX_NM
    hw.configure(cap_nm=0.05)
    # a hard close against the closed stop: the applied torque never exceeds the configured cap
    for _ in range(20):
        hw.write(ServoCommand(name=(key,), position=np.array([-1.0]), feedforward_effort=np.array([-1.0])))
        assert abs(float(hw.read().effort[0])) <= 0.05 + 1e-12
    with pytest.raises(ValueError):
        hw.configure(cap_nm=1.0)  # above the claw servo's 0.3 N.m: refused


INTRINSICS = CameraInfo(width=640, height=480, k=[[300, 0, 320], [0, 300, 240], [0, 0, 1]], header=Header(frame_id="optical"))
# its print faces the camera; 0.2 m at 0.6 m is ~100 px, where the stock sub-pixel corners land within ~0.3 px of the truth
MARKER = FiducialMount(id=8, dictionary="DICT_4X4_50", marker_length=0.2, pose=Pose.from_xyz_rpy(0.02, -0.01, 0.6, math.pi + 0.2, -0.1, 0.3))


def _world(**changes) -> CameraWorld:
    return CameraWorld(Pose(), INTRINSICS, (MARKER,), base_frame="base_link", **changes)


def test_camera_twin_default_is_still_the_detector_channel():
    frame = CameraTwinConfig(_world()).build(None, None).capture()
    assert isinstance(frame, FiducialArray)


def test_camera_twin_renders_an_image_the_stock_detector_reads():
    cv2 = pytest.importorskip("cv2")
    world = _world()
    truth = CameraTwinConfig(world).build(None, None).capture().detections[0].corners
    image = CameraTwinConfig(world, output="image").build(None, None).capture()
    assert isinstance(image, Image) and image.encoding == "mono8"
    assert (image.width, image.height) == (INTRINSICS.width, INTRINSICS.height)
    assert image.header.frame_id == "optical" and float(image.header.meta["exposure_us"]) == world.exposure_us
    parameters = cv2.aruco.DetectorParameters()
    parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX  # the stock sub-pixel corners, as bam_aruco reads them
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), parameters)
    corners, ids, _ = detector.detectMarkers(np.ascontiguousarray(image.data))
    assert ids is not None and ids.ravel().tolist() == [8]
    np.testing.assert_allclose(corners[0].reshape(4, 2), truth, atol=0.5)


def test_camera_twin_does_not_draw_a_marker_seen_from_behind():
    pytest.importorskip("cv2")
    behind = FiducialMount(id=8, dictionary="DICT_4X4_50", marker_length=0.08, pose=Pose.from_xyz_rpy(0.0, 0.0, 0.6, 0, 0, 0))
    world = CameraWorld(Pose(), INTRINSICS, (behind,))
    assert len(CameraTwinConfig(world).build(None, None).capture()) == 1  # the idealised detector still reports it
    image = CameraTwinConfig(world, output="image").build(None, None).capture()
    assert np.ptp(image.data) == 0  # only paper: the print is on the far side


def test_camera_twin_image_brightness_follows_exposure():
    pytest.importorskip("cv2")
    levels = []
    for exposure in (300.0, 3000.0, 30000.0):
        image = CameraTwinConfig(_world(exposure_us=exposure), output="image").build(None, None).capture()
        levels.append(float(np.median(image.data)))
    assert levels[0] < levels[1] < levels[2] == 255.0  # under-exposed, right, saturated


def test_camera_twin_refuses_an_unknown_output():
    with pytest.raises(ValueError):
        CameraTwinConfig(_world(), output="video")
