"""Torque scale from a weighed mass: the routine ``servo.known_mass`` (gate T6, cards/calibration.py), as one pure fit any arm or rack can
hand its paired differences to (2026-12-02, robot_skills CalibrateKt). numpy only.

    from sim2real.fit import known_mass
    found = known_mass.fit(reported_nm, model_nm, masses_kg=masses)
    found.scale, found.scale_ci95, found.linear          # per drive: true / reported torque, 95 %, one line through every weight

The recipe is the rack's T6 (bam_ws bam_rack_twin/drive_gain.py, 07b131f86): move the joint with and without a known mass m and read how
much the board's torque rises; the rise must be exactly the mass's gravity torque, so the ratio is the drive gain error (torque constant,
current sense and gearbox efficiency together). The rack fitted a sine amplitude on one joint; an arm hands in, per pose, what each drive's
board reported extra (loaded minus bare, each the half-sum of a paired up / down move at the SAME pose and speed, so Coulomb friction cancels
and every link's own gravity cancels between the two) beside what the twin says that mass puts on that drive (m x the per-kg gravity column
at the tool, sim2real's description). Nothing else of the joint enters.

The model: ``reported = model / scale`` (the board reports its commanded torque; the joint gets ``scale`` times it). WHY regress reported
on model, not the reverse: the model column is exact (a weighed mass on a known geometry) and the noise is the board's, so the noisy side
is the dependent one. ``k`` = sum(r m) / sum(m m), ``scale`` = 1 / k; 95 % from the residual's spread (Student t on n - 1), mapped through
1 / k. A drive whose rows never carry ``min_model_nm`` is not identified and named, never guessed.

Linearity: with more than one distinct mass, each mass's own scale, and ``linear`` when they agree within ``linearity_tol`` (a drive that
saturates, or a gearbox whose efficiency changes with load, bends the line).

What is left after the pairing (Duclusaud et al. 2024, BAM's M3; Hamon, Gautier & Garrec 2011): on a geared drive whose Coulomb level
grows with the torque it carries, Fc = Fc0 + Kl |tau|, the up / down half-sum reads (G + Kl Fc0 sgn G) / (1 - Kl^2), so the loaded minus
bare difference reads dG / (1 - Kl^2): the Fc0 term cancels, the rise reads high by Kl^2 and so the scale (model / reported) reads low
by Kl^2 (0.6 % at Kl = 0.08; robot_skills' sealed five-bar twin, 2026-12-02: rows 0.4-1.2 % low).
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field

import numpy as np

__all__ = ["TorqueScaleFit", "fit", "student_t975"]

# Student t, two-sided 95 %, by degrees of freedom (1..30); 1.96 beyond
_T975 = (12.706, 4.303, 3.182, 2.776, 2.571, 2.447, 2.365, 2.306, 2.262, 2.228, 2.201, 2.179, 2.160, 2.145, 2.131, 2.120, 2.110, 2.101,
         2.093, 2.086, 2.080, 2.074, 2.069, 2.064, 2.060, 2.056, 2.052, 2.048, 2.045, 2.042)
LINEARITY_TOL = 0.03


def student_t975(dof: int) -> float:
    """The two-sided 95 % Student t quantile for ``dof`` degrees of freedom (1.96 past 30)."""
    if dof < 1:
        return math.nan
    return _T975[dof - 1] if dof <= len(_T975) else 1.96


@dataclass(frozen=True)
class DriveScale:
    """One drive. ``scale``: true / reported torque (NaN when not identified); ``scale_ci95``: (lo, hi); ``rows``: the rows it used;
    ``residual_nm``: RMS of reported - model / scale; ``by_mass``: {mass kg: that mass's own scale}; ``linear``: None with one mass;
    ``why``: empty when identified, else what is missing."""
    scale: float
    scale_ci95: tuple[float, float]
    rows: int
    residual_nm: float
    max_model_nm: float
    by_mass: Mapping[float, float] = field(default_factory=dict)
    linear: bool | None = None
    why: str = ""


@dataclass(frozen=True)
class TorqueScaleFit:
    """Per drive (in ``drives`` order): ``scale``, ``scale_ci95``, ``linear`` and ``by_drive`` (each DriveScale). ``identified``: the drives
    with a scale."""
    drives: tuple[str, ...]
    by_drive: Mapping[str, DriveScale]

    @property
    def scale(self) -> tuple[float, ...]:
        return tuple(self.by_drive[d].scale for d in self.drives)

    @property
    def scale_ci95(self) -> tuple[tuple[float, float], ...]:
        return tuple(self.by_drive[d].scale_ci95 for d in self.drives)

    @property
    def identified(self) -> tuple[str, ...]:
        return tuple(d for d in self.drives if math.isfinite(self.by_drive[d].scale))


def _one(reported: np.ndarray, model: np.ndarray, masses: np.ndarray | None, min_model_nm: float, linearity_tol: float) -> DriveScale:
    keep = np.isfinite(reported) & np.isfinite(model) & (np.abs(model) >= min_model_nm)
    biggest = float(np.max(np.abs(model[np.isfinite(model)]), initial=0.0))
    if not keep.any():
        return DriveScale(math.nan, (math.nan, math.nan), 0, math.nan, biggest,
                          why=f"no row carries {min_model_nm:.3g} N.m of known-mass torque (largest {biggest:.3g} N.m)")
    r, m = reported[keep], model[keep]
    k = float(r @ m / (m @ m))
    if not k > 0.0:
        return DriveScale(math.nan, (math.nan, math.nan), int(keep.sum()), math.nan, biggest,
                          why=f"the board's torque rose against the mass's (slope {k:+.3g}): a sign or wiring error, not a scale")
    residual = r - k * m
    n = int(keep.sum())
    if n >= 2:
        sigma2 = float(residual @ residual) / (n - 1)
        half = student_t975(n - 1) * math.sqrt(sigma2 / float(m @ m))
        low_k, high_k = k - half, k + half
        interval = (1.0 / high_k, 1.0 / low_k if low_k > 0 else math.inf)
    else:
        interval = (math.nan, math.nan)
    by_mass: dict[float, float] = {}
    linear = None
    if masses is not None:
        values = masses[keep]
        for mass in sorted({round(float(v), 9) for v in values}):
            pick = np.isclose(values, mass)
            km = float(r[pick] @ m[pick] / (m[pick] @ m[pick]))
            by_mass[mass] = 1.0 / km if km > 0 else math.nan
        if len(by_mass) > 1:
            linear = all(math.isfinite(v) and abs(v * k - 1.0) <= linearity_tol for v in by_mass.values())
    return DriveScale(1.0 / k, interval, n, float(np.sqrt(np.mean(residual ** 2))), biggest, by_mass, linear)


def fit(reported_nm, model_nm, *, drives: Sequence[str] | None = None, masses_kg=None, min_model_nm: float = 0.0,
        linearity_tol: float = LINEARITY_TOL) -> TorqueScaleFit:
    """Per drive scale (module docstring). ``reported_nm``, ``model_nm``: (N, J) loaded - bare torque differences, the board's and the
    twin's (NaN: not observed on that row); ``masses_kg``: (N,) the mass each row carried (for the linearity check); ``drives``: J names."""
    reported, model = np.atleast_2d(np.asarray(reported_nm, float)), np.atleast_2d(np.asarray(model_nm, float))
    if reported.shape != model.shape:
        raise ValueError(f"reported {reported.shape} and model {model.shape} must be the same (rows, drives)")
    names = tuple(drives) if drives is not None else tuple(f"drive{j}" for j in range(reported.shape[1]))
    if len(names) != reported.shape[1]:
        raise ValueError(f"{len(names)} drive names for {reported.shape[1]} columns")
    masses = None if masses_kg is None else np.asarray(masses_kg, float).reshape(-1)
    if masses is not None and masses.shape != (reported.shape[0],):
        raise ValueError(f"masses_kg needs one mass per row ({reported.shape[0]}), got {masses.shape}")
    return TorqueScaleFit(names, {name: _one(reported[:, j], model[:, j], masses, min_model_nm, linearity_tol)
                                  for j, name in enumerate(names)})
