"""A device-free camera with projected fiducial corners and a synthetic exposure score.

`CameraTwinConfig(world)` is the detector channel: `capture()` returns the FiducialArray a detector would report.
`CameraTwinConfig(world, output="image")` is the camera itself: `capture()` returns a mono8 Image of the same view, the real
ArUco markers drawn where the detector channel puts their corners (cv2, the `vision` extra), so a stock detector runs on it.

WHY both (robot_models PEP 0005, hardware_interface_agent E004 / I-025): a camera's outside returns an Image ("all cameras
should look the same from the outside", Zach, Daily Note 2026-11-29), while the calibration and exposure probes here
(camera_settings.py, robot_skills' twins) consume the detections; the default stays the detector, so they are unchanged.
"""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass

import numpy as np
from dataclass_values import Value

from robot_msgs.control import ServoState
from robot_msgs.fiducial import FiducialArray, FiducialDetection, FiducialMount
from robot_msgs.geometry import Pose
from robot_msgs.sensor import CameraInfo, Image
from robot_msgs.std import Header

OUTPUTS = ("fiducials", "image")
# The rendered frame's paper (the background and the markers' white cells) and its ink, as reflectances; at the world's best
# exposure the paper reads PAPER_AT_BEST_DN. Synthetic, like the exposure score: brightness is proportional to exposure.
PAPER_REFLECTANCE, INK_REFLECTANCE = 0.85, 0.05
PAPER_AT_BEST_DN = 200.0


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

    def __init__(self, world: CameraWorld, output: str = "fiducials") -> None:
        self._world, self._output = world, output
        self._view = world.camera_pose.inverse()
        self.period_s = world.frame_period_s
        self._captures = 0
        self._exposure_us = float(world.exposure_us)
        self._noise = np.random.default_rng(world.seed)

    def _stamp(self) -> float:
        if self._world.clock_s is not None:
            return float(self._world.clock_s())
        return self._captures * self.period_s

    def capture(self) -> FiducialArray | Image:
        if self._output == "image":
            return self._render()
        return self._detect()

    def _render(self) -> Image:
        """The view as a mono8 frame: paper, and each marker in front of and facing the camera drawn through the pinhole (a planar
        marker under a pinhole is a homography, so the warp is exact). The exposure scales the brightness and saturates."""
        import cv2  # noqa: PLC0415 (the vision extra, only for a rendered frame)

        world = self._world
        camera = world.intrinsics
        stamp = self._stamp()
        size = (int(camera.width), int(camera.height))
        # WHY float until the end: the exposure gain and the clip apply to light, not to already-rounded counts
        light = np.full((size[1], size[0]), PAPER_REFLECTANCE, dtype=np.float32)
        tool_in_camera = self._view @ world.tool_pose()
        for marker in world.markers:
            parent = self._view if marker.frame_id == world.base_frame else tool_in_camera
            placed = marker.transformed(parent, camera.header.frame_id)
            corners = placed.corners_in_parent()
            if np.any(corners[:, 2] <= 0.0):
                continue
            # WHY only a marker that faces the camera: from behind, the paper hides its print (the detector channel, an
            # idealised detector, still reports it; a stock detector on this frame would not)
            pose = placed.pose.to_matrix()
            if float(pose[:3, 2] @ pose[:3, 3]) >= 0.0:
                continue
            pixels = np.asarray(camera.project(corners), dtype=np.float32)
            dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, marker.dictionary))
            cells = dictionary.markerSize + 2  # the bits and the black border
            side = cells * 16
            bits = cv2.aruco.generateImageMarker(dictionary, int(marker.id), side).astype(np.float32) / 255.0
            pattern = INK_REFLECTANCE + (PAPER_REFLECTANCE - INK_REFLECTANCE) * bits
            # ArUco's corner order (TL, TR, BR, BL), at the pattern's outer edges: OpenCV puts pixel centres on integers
            edge = side - 0.5
            square = np.float32([[-0.5, -0.5], [edge, -0.5], [edge, edge], [-0.5, edge]])
            homography = cv2.getPerspectiveTransform(square, pixels)
            warped = cv2.warpPerspective(pattern, homography, size, flags=cv2.INTER_LINEAR)
            coverage = cv2.warpPerspective(np.ones_like(pattern), homography, size, flags=cv2.INTER_LINEAR)
            light = light * (1.0 - coverage) + warped
        gain = PAPER_AT_BEST_DN / PAPER_REFLECTANCE * self._exposure_us / world.best_exposure_us
        counts = np.clip(np.rint(light * gain), 0, 255).astype(np.uint8)
        self._captures += 1
        return Image(data=counts, encoding="mono8",
                     header=Header(stamp=stamp, frame_id=camera.header.frame_id, meta={"exposure_us": str(self._exposure_us)}))

    def _detect(self) -> FiducialArray:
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
    """`output`: "fiducials" (the detector channel, a FiducialArray) or "image" (the camera, a mono8 Image; needs cv2)."""

    world: CameraWorld
    output: str = "fiducials"

    def __post_init__(self) -> None:
        if self.output not in OUTPUTS:
            raise ValueError(f"output {self.output!r} is not one of {OUTPUTS}")

    def settings(self) -> dict[str, Value]:
        low, high = self.world.exposure_range_us
        return {"exposure_us": Value(self.world.exposure_us, "us", low=low, high=high,
                                     source="synthetic camera exposure response")}

    def build(self, rd, config, parameters=None) -> _CameraTwin:
        return _CameraTwin(self.world, self.output)
