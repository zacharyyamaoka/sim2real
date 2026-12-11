"""Identify the total inertia and moving friction seen by a rotor encoder from uniform servo tapes."""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class RotorImpulseFit:
    inertia_kg_m2: float
    coulomb_nm: float
    viscous_nm_s_rad: float
    windows: int
    impulse_rms_nm_s: float


def fit(runs: Sequence[Mapping[str, np.ndarray]], *, torque_gain: float = 1.0) -> RotorImpulseFit:
    """Fit torque impulse = J Δv + Fc ∫tanh(v/0.01) dt + b ∫v dt, in the output coordinate.

    The 1 kHz calibration tapes supply time (s), position (rad) and the torque held until the next sample (Nm).
    Each window is contained in one tape. The fit includes the inertia and bearing friction of the output body.
    Requires the existing sim extra.
    """
    from scipy.optimize import nnls
    from scipy.signal import savgol_filter

    if not np.isfinite(torque_gain) or torque_gain <= 0:
        raise ValueError("torque_gain must be positive and finite")
    matrices, impulses = [], []
    for run in runs:
        time, position, torque = (np.asarray(run[key], dtype=float) for key in ("t", "q", "tau"))
        if time.ndim != 1 or time.shape != position.shape or time.shape != torque.shape:
            raise ValueError("time, position and torque must be aligned one-dimensional samples")
        if len(time) < 101 or not all(np.isfinite(channel).all() for channel in (time, position, torque)):
            raise ValueError("a calibration tape needs at least 101 finite samples")
        periods = np.diff(time)
        period = float(np.median(periods))
        if period <= 0 or not np.allclose(periods, period, rtol=1e-5, atol=1e-12):
            raise ValueError("a calibration tape must have uniform increasing time")

        # WHY impulse: a second derivative amplifies encoder noise enough to underestimate inertia by 10x.
        velocity = savgol_filter(position, 15, 2, deriv=1, delta=period)
        # At reversals, the rotor can traverse the gear gap while the output stays still.
        # Only integrate windows entirely in sliding contact, beyond the friction smoothing region.
        sliding_speed = 10 * 0.01
        channels = np.column_stack((np.tanh(velocity / 0.01), velocity, torque_gain * torque))
        integrals = np.vstack((np.zeros(3), np.cumsum(channels, axis=0) * period))
        for length in (12, 32, 80):
            starts = np.arange(10, len(time) - length - 10, 8)
            speeds = np.lib.stride_tricks.sliding_window_view(velocity, length + 1)[starts]
            sliding = (speeds.min(axis=1) > sliding_speed) | (speeds.max(axis=1) < -sliding_speed)
            starts = starts[sliding]
            if not starts.size:
                continue
            ends = starts + length
            intervals = integrals[ends] - integrals[starts]
            matrices.append(np.column_stack((velocity[ends] - velocity[starts], intervals[:, :2])))
            impulses.append(intervals[:, 2])
    if not matrices:
        raise ValueError("at least one calibration tape must excite sliding motion")
    matrix, impulse = np.vstack(matrices), np.concatenate(impulses)
    if np.linalg.matrix_rank(matrix) < 3:
        raise ValueError("the tape does not independently excite inertia and both friction terms")
    coefficients, residual_norm = nnls(matrix, impulse)
    return RotorImpulseFit(*map(float, coefficients), len(impulse), float(residual_norm / np.sqrt(len(impulse))))
