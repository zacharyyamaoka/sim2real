"""Build camera-only exposure probes and select settings from their recorded frames."""

from __future__ import annotations

import math
from collections.abc import Iterable, Mapping
from typing import TYPE_CHECKING, Protocol

if TYPE_CHECKING:
    from dataclass_values import Value

    from robot_msgs.control import HwCommandSequence
    from robot_msgs.control.recording import Recording
    from robot_msgs.sensor import CameraSettings


_EXPOSURE_US = "exposure_us"


class _CameraDescription(Protocol):
    def settings(self) -> Mapping[str, Value]: ...


def camera_settings(camera_rd: _CameraDescription) -> Mapping[str, Value]:
    """Copy the declared controls with their native units, bounds and choices."""
    return dict(camera_rd.settings())


def exposure_probe_sequence(camera: str, exposures: Iterable[float]) -> HwCommandSequence:
    """Plan one exposure write with readback, then one capture, per native µs value."""
    from robot_msgs.control import Capture, Configure, HwCommandSequence, HwStep

    steps = []
    for index, exposure in enumerate(exposures):
        if isinstance(exposure, bool) or not math.isfinite(exposure):
            raise ValueError(f"exposure candidate {index} must be a finite number in µs")
        # WHY leave range admission to Configure: the bound device owns the active
        # profile's limits and the recording keeps any earlier successful probes.
        steps.extend((
            HwStep(camera, Configure(_EXPOSURE_US, float(exposure))),
            HwStep(camera, Capture(f"exposure_probe_{index}")),
        ))
    if not steps:
        raise ValueError("an exposure probe needs at least one candidate")
    return HwCommandSequence({camera: "camera"}, tuple(steps), name="Camera exposure probe")


def _finite_number(value: object) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float, str)):
        return None
    try:
        number = float(value)
    except (ValueError, OverflowError):
        return None
    return number if math.isfinite(number) else None


def locked_settings(recording: Recording) -> CameraSettings:
    """Select the strongest finite fiducial margin in one completed camera sweep.

    The exposure needs a configuration readback and any per-frame exposure echo
    must agree. Gain (dB) and white balance (K) describe the selected frame when
    available. The result is a proposed lock for the caller to apply.
    """
    from robot_msgs.fiducial import FiducialArray
    from robot_msgs.sensor import CameraSettings

    if recording.status != "done":
        raise ValueError(f"exposure probe did not complete: {recording.reason}")
    winner = None
    best = (-math.inf, -math.inf)
    for capture in recording.captures.values():
        frame = capture.frame
        exposure_us = _finite_number(capture.settings.get(_EXPOSURE_US))
        if not isinstance(frame, FiducialArray) or exposure_us is None or exposure_us <= 0:
            continue
        echo = frame.header.meta.get(_EXPOSURE_US)
        if echo is not None and _finite_number(echo) != exposure_us:
            continue
        margin = max((d.decision_margin for d in frame.detections
                      if d.decision_margin is not None and math.isfinite(d.decision_margin)),
                     default=-math.inf)
        # WHY prefer the shorter exposure on a tie: it integrates less motion.
        rank = (margin, -exposure_us)
        if math.isfinite(margin) and rank > best:
            winner, best = capture, rank

    if winner is None:
        raise ValueError("no captured exposure has a matching readback and finite fiducial margin")
    header = winner.frame.header
    gain = _finite_number(header.meta.get("gain", winner.settings.get("gain")))
    white_balance = _finite_number(header.meta.get("white_balance", winner.settings.get("white_balance")))
    return CameraSettings(
        exposure_time=-best[1] * 1e-6,
        gain=gain,
        white_balance=white_balance if white_balance is not None and white_balance > 0 else None,
        header=header,
    )


__all__ = ["camera_settings", "exposure_probe_sequence", "locked_settings"]
