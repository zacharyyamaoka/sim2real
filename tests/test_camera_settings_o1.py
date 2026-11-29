"""O1 device-free acceptance for camera settings, capture and exposure selection.

    CAPMIG_DEPENDENCIES=/home/bam/worktrees/capmig/verification/wave3-c8 \
      bash /tmp/capmig-run-lane /home/bam/worktrees/capmig/O1 sim2real \
      tests/test_camera_settings_o1.py

The camera description's public settings channel declares native controls as Values.
The stock twin returns projected fiducials with synthetic exposure decision margins.
It exposes only the exposure knob in microseconds, while CameraSettings uses seconds.
Fitting sees only the recorded data. Gain and white balance are held independently in
a typed recording, since the stock twin has no photometric response for those knobs.
"""

from __future__ import annotations

import importlib.util
import json
from dataclasses import replace

import pytest
from dataclass_values import Value

from robot_msgs.control import (
    Capture, Configure, HardwareInterface, HwCommandSequence, JointTable, check, run_hw_sequence,
)
from robot_msgs.control.recording import CaptureRecord, ConfigurationRecord, Recording
from robot_msgs.fiducial import FiducialArray, FiducialDetection, FiducialMount
from robot_msgs.geometry import Pose
from robot_msgs.robot import RobotConfig
from robot_msgs.sensor import CameraInfo, CameraSettings
from robot_msgs.std import Header


CAMERA = "overhead"
CONTROL = "exposure_us"
CURRENT_US = 3900.0
BOUNDS_US = (750.0, 9200.0)
EXPOSURES_US = (4200.0, 1250.0, 6800.0, 2800.0, 9100.0)
OPTICAL_FRAME = "overhead_optical"
TWIN = pytest.mark.skipif(
    importlib.util.find_spec("sim2real.hardware.camera_twin") is None,
    reason="stock camera twin is unavailable",
)


class _NominalCamera:
    def settings(self):
        return {CONTROL: Value(CURRENT_US, "us", low=BOUNDS_US[0], high=BOUNDS_US[1])}


def acceptance_plan():
    """Public inputs for the dispatcher's separate-process byte comparison."""
    from sim2real.hardware.camera_settings import exposure_probe_sequence

    return exposure_probe_sequence(CAMERA, EXPOSURES_US), _NominalCamera()


def test_camera_settings_preserves_native_control_bounds():
    from sim2real.hardware.camera_settings import camera_settings

    settings = camera_settings(_NominalCamera())
    assert set(settings) == {CONTROL}
    exposure = settings[CONTROL]
    assert isinstance(exposure, Value)
    assert float(exposure) == CURRENT_US
    assert (exposure.unit, exposure.low, exposure.high) == ("us", *BOUNDS_US)


def test_probe_is_deterministic_and_camera_only_admission_needs_no_settle():
    plan, description = acceptance_plan()
    fresh_plan, _ = acceptance_plan()
    assert isinstance(plan, HwCommandSequence)
    assert json.dumps(plan.to_dict()) == json.dumps(fresh_plan.to_dict())
    assert plan.devices == {CAMERA: "camera"}
    assert len(plan.steps) == 2 * len(EXPOSURES_US)
    tags = []
    for index, exposure in enumerate(EXPOSURES_US):
        setting, capture = plan.steps[2 * index:2 * index + 2]
        assert setting.address == capture.address == CAMERA
        assert setting.message == Configure(CONTROL, exposure)
        assert isinstance(capture.message, Capture)
        tags.append(capture.message.tag)
    assert len(set(tags)) == len(tags)
    assert check(plan, description) == []
    # WHY add an arm declaration: the same unguarded capture route must fail for a mixed plan.
    with_arm = plan.replace(devices={CAMERA: "camera", "arm": "joints"})
    assert {kind for kind, _ in check(with_arm, description)} == {"capture_settle"}


def test_lock_keeps_gain_and_white_balance_from_the_winning_capture():
    from sim2real.hardware.camera_settings import locked_settings

    captures = {}
    configurations = []
    for stamp, (tag, exposure_us, gain, kelvin, score) in enumerate((
        ("first", 4000.0, 1.4, 4700.0, 0.2),
        ("sharp", 1600.0, 6.2, 5350.0, 0.93),
        ("last", 2300.0, 3.1, 5900.0, 0.5),
    ), start=1):
        settings = {CONTROL: exposure_us, "gain": gain, "white_balance": kelvin}
        frame = FiducialArray(
            header=Header(stamp=float(stamp), frame_id=OPTICAL_FRAME,
                          meta={key: str(value) for key, value in settings.items()}),
            detections=(FiducialDetection(id=3, dictionary="DICT_4X4_50",
                                          corners=[[260, 170], [300, 170], [300, 210], [260, 210]],
                                          decision_margin=score),),
        )
        captures[tag] = CaptureRecord(frame, None, float(stamp), None, settings)
        configurations.append(ConfigurationRecord(CAMERA, CONTROL, settings))

    result = locked_settings(Recording(captures=captures, configurations=tuple(configurations)))
    assert isinstance(result, CameraSettings)
    assert (result.exposure_time, result.gain, result.white_balance) == pytest.approx((0.0016, 6.2, 5350.0))


def _camera_twin(hidden_best_us):
    from sim2real.hardware.camera_twin import CameraTwinConfig, CameraWorld

    intrinsics = CameraInfo(width=640, height=480, k=[[420, 0, 320], [0, 400, 240], [0, 0, 1]],
                            header=Header(frame_id=OPTICAL_FRAME))
    marker = FiducialMount(id=3, dictionary="DICT_4X4_50", marker_length=0.12,
                           pose=Pose.from_xyz_rpy(0.03, 0.02, 0.65, 0, 0, 0))
    world = CameraWorld(Pose(), intrinsics, (marker,), exposure_us=CURRENT_US,
                        exposure_range_us=BOUNDS_US, best_exposure_us=hidden_best_us)
    config = RobotConfig.for_hardware(CAMERA, JointTable(joints={}))
    return HardwareInterface.from_robot_description(None, CameraTwinConfig(world), config=config)


@TWIN
@pytest.mark.parametrize("hidden_best_us", (2800.0, 6800.0))
def test_stock_twin_records_each_readback_and_fits_hidden_exposure(hidden_best_us):
    from sim2real.hardware.camera_settings import locked_settings

    plan, description = acceptance_plan()
    assert check(plan, description) == []
    with _camera_twin(hidden_best_us) as camera:
        recording = run_hw_sequence({CAMERA: camera}, plan)
    assert recording.status == "done", recording.reason
    assert recording.runs == ()
    assert [(item.address, item.key, item.readback[CONTROL]) for item in recording.configurations] == [
        (CAMERA, CONTROL, exposure) for exposure in EXPOSURES_US
    ]
    assert tuple(recording.captures) == tuple(step.message.tag for step in plan.steps[1::2])
    stamps, measured_confidence = [], {}
    for exposure, capture in zip(EXPOSURES_US, recording.captures.values(), strict=True):
        assert isinstance(capture.frame, FiducialArray) and len(capture.frame) == 1
        assert capture.settings[CONTROL] == float(capture.frame.header.meta[CONTROL]) == exposure
        assert capture.joint_state is None and capture.settle_residual is None
        assert capture.stamp == capture.frame.header.stamp
        stamps.append(capture.stamp)
        measured_confidence[exposure] = capture.frame.detections[0].decision_margin
    assert all(later > earlier for earlier, later in zip(stamps, stamps[1:]))
    assert max(measured_confidence, key=measured_confidence.get) == hidden_best_us

    result = locked_settings(recording)
    assert isinstance(result, CameraSettings)
    fit_us = result.exposure_time * 1_000_000
    print(f"hidden exposure {hidden_best_us:g} µs, fitted {fit_us:g} µs, error {fit_us - hidden_best_us:+.3g} µs")
    assert fit_us == pytest.approx(hidden_best_us, abs=1e-6)
    assert result.gain is None and result.white_balance is None


@TWIN
def test_mutating_frame_scores_breaks_the_hidden_exposure_gate():
    from sim2real.hardware.camera_settings import locked_settings

    hidden_best_us, rival_us = 2800.0, 6800.0
    plan, _ = acceptance_plan()
    with _camera_twin(hidden_best_us) as camera:
        recording = run_hw_sequence({CAMERA: camera}, plan)
    with _camera_twin(rival_us) as camera:
        wrong_scene = run_hw_sequence({CAMERA: camera}, plan)
    assert recording.status == wrong_scene.status == "done", (recording.reason, wrong_scene.reason)
    source = {capture.settings[CONTROL]: capture.frame.detections[0].decision_margin
              for capture in wrong_scene.captures.values()}
    mutated = {}
    # Keep a plausible response curve from the wrong scene while preserving all control receipts.
    for tag, capture in recording.captures.items():
        detection = capture.frame.detections[0].replace(decision_margin=source[capture.settings[CONTROL]])
        mutated[tag] = replace(capture, frame=capture.frame.replace(detections=(detection,)))
    fit_us = locked_settings(replace(recording, captures=mutated)).exposure_time * 1_000_000
    print(f"wrong-scene exposure {fit_us:g} µs, hidden-truth error {fit_us - hidden_best_us:+g} µs")
    assert fit_us == pytest.approx(rival_us, abs=1e-6)
    assert fit_us != pytest.approx(hidden_best_us, abs=1e-6)


@TWIN
def test_out_of_range_configure_aborts_before_its_capture_and_keeps_previous_readback():
    from sim2real.hardware.camera_settings import exposure_probe_sequence

    valid_us, outside_us, unreached_us = 2800.0, 9800.0, 4200.0
    plan = exposure_probe_sequence(CAMERA, (valid_us, outside_us, unreached_us))
    assert check(plan, _NominalCamera()) == []
    with _camera_twin(valid_us) as camera:
        recording = run_hw_sequence({CAMERA: camera}, plan)
        remaining_us = float(camera.settings()[CONTROL])
    assert recording.status == "aborted"
    assert f"step 3 ({CAMERA}, Configure)" in recording.reason
    assert CONTROL in recording.reason and str(int(outside_us)) in recording.reason
    assert tuple(recording.captures) == (plan.steps[1].message.tag,)
    assert len(recording.configurations) == 1
    assert recording.configurations[0].readback[CONTROL] == remaining_us == valid_us
