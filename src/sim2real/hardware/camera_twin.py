"""A device-free camera with projected fiducial corners and a synthetic exposure score."""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass

import numpy as np
from dataclass_values import Value

from robot_msgs.control import ServoState
from robot_msgs.fiducial import FiducialArray, FiducialDetection, FiducialMount
from robot_msgs.geometry import Pose
from robot_msgs.sensor import CameraInfo
from robot_msgs.std import Header


@dataclass(frozen=True)
class CameraWorld:
    """Hidden camera pose in the base and physical marker mounts.

    A mount in `base_frame` is fixed. Other mounts are relative to the tool returned by
    `tool_pose`, supplied by the simulation plant, where empty frame IDs also mean tool.
    `clock_s` can share the arm twin's clock. Otherwise time advances one frame per capture.
    Use rectified intrinsics for the pinhole projection. The exposure knob and score are
    synthetic controls for exposure-probe tests.
    """

    camera_pose: Pose
    intrinsics: CameraInfo
    markers: tuple[FiducialMount, ...]
    tool_pose: Callable[[], Pose] = Pose
    clock_s: Callable[[], float] | None = None
    pixel_noise_px: float = 0.0
    seed: int = 0
    base_frame: str = "base_link"
    frame_period_s: float = 1.0 / 30.0
    exposure_us: float = 3000.0
    exposure_range_us: tuple[float, float] = (1.0, 100_000.0)
    best_exposure_us: float = 3000.0

    def __post_init__(self) -> None:
        if not math.isfinite(self.pixel_noise_px) or self.pixel_noise_px < 0:
            raise ValueError("pixel_noise_px must be finite and non-negative")
        if not math.isfinite(self.frame_period_s) or self.frame_period_s <= 0:
            raise ValueError("frame_period_s must be finite and positive")
        low, high = self.exposure_range_us
        if not 0 < low < high < math.inf:
            raise ValueError("exposure_range_us must be finite increasing positive bounds")
        if not low <= self.exposure_us <= high or not low <= self.best_exposure_us <= high:
            raise ValueError("initial and best exposure_us must be inside exposure_range_us")
        object.__setattr__(self, "markers", tuple(self.markers))
        object.__setattr__(self, "exposure_range_us", (low, high))


class _CameraTwin:
    simulated = True

    def __init__(self, world: CameraWorld) -> None:
        self._world = world
        self._view = world.camera_pose.inverse()
        self.period_s = world.frame_period_s
        self._captures = 0
        self._exposure_us = float(world.exposure_us)
        self._noise = np.random.default_rng(world.seed)

    def _stamp(self) -> float:
        if self._world.clock_s is not None:
            return float(self._world.clock_s())
        return self._captures * self.period_s

    def capture(self) -> FiducialArray:
        world = self._world
        camera = world.intrinsics
        stamp = self._stamp()
        detections = []
        tool_in_camera = self._view @ world.tool_pose()
        # WHY expose only a confidence proxy: corner geometry remains useful for fitting while
        # the synthetic exposure experiment has an independent peak to recover.
        ratio = self._exposure_us / world.best_exposure_us
        score = math.exp(-math.log(ratio) ** 2)
        for marker in world.markers:
            parent = self._view if marker.frame_id == world.base_frame else tool_in_camera
            placed = marker.transformed(parent, camera.header.frame_id)
            corners = placed.corners_in_parent()
            if np.any(corners[:, 2] <= 0.0):
                continue
            pixels = camera.project(corners)
            if not np.all((0.0 <= pixels) & (pixels < [camera.width, camera.height])):
                continue
            if world.pixel_noise_px:
                pixels += self._noise.normal(0.0, world.pixel_noise_px, size=pixels.shape)
            detection = FiducialDetection(
                id=marker.id, dictionary=marker.dictionary, corners=pixels,
                marker_length=marker.marker_length, decision_margin=score,
            )
            if world.pixel_noise_px:
                detection = detection.with_corner_sigma(world.pixel_noise_px)
            detections.append(detection)
        self._captures += 1
        return FiducialArray(
            header=Header(stamp=stamp, frame_id=camera.header.frame_id,
                          meta={"exposure_us": str(self._exposure_us)}),
            detections=tuple(detections),
        )

    def settings(self) -> dict[str, float]:
        return {"exposure_us": self._exposure_us}

    def configure(self, *, exposure_us: float) -> None:
        low, high = self._world.exposure_range_us
        if not low <= exposure_us <= high:
            raise ValueError(f"exposure_us must be between {low:g} and {high:g}")
        self._exposure_us = float(exposure_us)

    def read(self) -> ServoState:
        """The camera has no joints. Acquisition uses the capture channel."""
        return ServoState(name=(), position=[], header=Header(stamp=self._stamp()))

    def write(self, command, defines=None) -> None:
        raise TypeError("the camera has no joint command lane")


@dataclass(frozen=True)
class CameraTwinConfig:
    world: CameraWorld

    def settings(self) -> dict[str, Value]:
        low, high = self.world.exposure_range_us
        return {"exposure_us": Value(self.world.exposure_us, "us", low=low, high=high,
                                     source="synthetic camera exposure response")}

    def build(self, rd, config, parameters=None) -> _CameraTwin:
        return _CameraTwin(self.world)
