"""Load-dependent Coulomb friction (BAM's M3) beside the bench feedforward fit: gravity linear in a twin's regressor, per drive
Fc = Fc0 + Kl |tau| and a net viscous term, from the same paired out-and-back runs (2026-12-02, robot_skills CalibrateFriction). numpy only.

    from sim2real.fit import load_friction
    found = load_friction.fit(measured, regressor, groups=cell_of_run)
    found.coulomb, found.load, found.damping      # per drive Fc0 (N.m), Kl (N.m per N.m carried), b (N.m.s/rad)
    found.plain                                   # sim2real.fit.feedforward.fit on the same runs (Kl = 0), for the comparison
    found.gravity_shift_nm                        # per drive: how far the plain fit's gravity sits from this one's, RMS over the rows

WHY (the coordinator's literature sweep, 2026-12-02: Hamon, Gautier & Garrec, ICRA 2011; Duclusaud et al., arXiv 2410.08650, BAM's M3 / M5):
in a geared joint the Coulomb level grows with the torque the gearbox transmits, so lifting and lowering carry different friction and the
up / down half-sum is not exactly gravity. With tau_up = G + Fc0 + Kl |tau_up| and tau_down = G - Fc0 - Kl |tau_down| (G > Fc0), the
half-sum is (G + Kl Fc0) / (1 - Kl^2) and the half-difference (Fc0 + Kl G) / (1 - Kl^2): the plain fit reads the pose's Coulomb, not Fc0,
and its gravity carries + Kl Fc0 sgn(G). This fit adds one column per drive, sign(v) |tau|, to ``feedforward.fit``'s design (its rows,
legs and moving-row rule are reused as they are; that module is untouched, its ladder pins its sha256).

Identifiability: Kl separates from Fc0 only when the drive's rows carry different loads (poses with different gravity, the two legs of a
heavy joint). A drive whose rows' |tau| spread (5th to 95th percentile) is under ``min_load_spread_nm`` keeps Kl = 0, flagged, so a light
wrist never gets a load term made of noise. |tau| is the board's measured torque (an errors-in-variables column: at the bench's noise
the bias is second order).
"""

from __future__ import annotations

import math
from collections.abc import Callable, Hashable, Mapping
from dataclasses import dataclass, field
from typing import Any

import numpy as np

from . import feedforward as _ff

__all__ = ["LoadFrictionFit", "fit", "friction_torque", "predict_torque"]

MIN_LOAD_SPREAD_NM = 1.0


def friction_torque(coulomb, load, damping, qd, tau) -> np.ndarray:
    """sign(v) (Fc0 + Kl |tau|) + b v per drive: (N, J) speeds and torques -> (N, J) N.m."""
    v, t = np.atleast_2d(np.asarray(qd, float)), np.atleast_2d(np.asarray(tau, float))
    return np.sign(v) * (np.asarray(coulomb, float) + np.asarray(load, float) * np.abs(t)) + v * np.asarray(damping, float)


def predict_torque(gravity, coulomb, load, damping, qd) -> np.ndarray:
    """The torque a drive needs at speed ``qd`` under ``gravity`` (+ any other load): tau = G + sign(v) (Fc0 + Kl |tau|) + b v, solved
    (for Kl < 1 tau keeps the sign of the rest, G + sign(v) Fc0 + b v). (N, J) -> (N, J) N.m: what a feedforward commands."""
    g, v = np.atleast_2d(np.asarray(gravity, float)), np.atleast_2d(np.asarray(qd, float))
    rest = g + np.sign(v) * np.asarray(coulomb, float) + v * np.asarray(damping, float)
    return rest / (1.0 - np.sign(v) * np.asarray(load, float) * np.sign(rest))


@dataclass(frozen=True)
class LoadFrictionFit:
    """``theta``: the regressor's terms; per drive ``coulomb`` (Fc0), ``load`` (Kl; 0 where not identified), ``damping`` (net viscous) and
    their 95 % intervals; ``load_identified``: per drive; ``load_spread_nm``: each drive's |tau| spread (5th to 95th percentile);
    ``residual_nm``: per drive, the held-out systematic residual (feedforward.fit's rule); ``plain``: feedforward.fit on the same runs;
    ``gravity_shift_nm``: per drive, RMS over its moving rows of Y(q) (theta_plain - theta)."""
    theta: tuple[float, ...]
    theta_ci95: tuple[tuple[float, float], ...]
    coulomb: tuple[float, ...]
    coulomb_ci95: tuple[tuple[float, float], ...]
    load: tuple[float, ...]
    load_ci95: tuple[tuple[float, float], ...]
    load_identified: tuple[bool, ...]
    load_spread_nm: tuple[float, ...]
    damping: tuple[float, ...]
    damping_ci95: tuple[tuple[float, float], ...]
    residual_nm: tuple[float, ...]
    residual_by_group: Mapping[Hashable, float]
    rows: int
    runs: tuple[str, ...]
    plain: Any = None
    gravity_shift_nm: tuple[float, ...] = field(default=())

    def friction_torque(self, qd, tau) -> np.ndarray:
        return friction_torque(self.coulomb, self.load, self.damping, qd, tau)

    def torque(self, gravity, qd) -> np.ndarray:
        """``predict_torque`` at this fit: the feedforward for ``gravity`` (N, J) at speeds ``qd``."""
        return predict_torque(gravity, self.coulomb, self.load, self.damping, qd)


def _parts(measured, regressor, inertial, moving_rad_s, pair_tol_rad, groups):
    names, terms, parts, loads = None, None, [], []
    for run_id, run in measured.items():
        joints = tuple(run.joint_names)
        if names is None:
            names = joints
        elif joints != names:
            raise ValueError(f"{run_id}: joints {joints}; the other runs have {names} (one regressor, one drive order)")
        part = _ff._run_rows(str(run_id), groups.get(run_id, run_id), run, regressor, inertial, moving_rad_s, pair_tol_rad, len(names),
                             terms)
        terms = part.design.shape[1] - 2 * len(names)
        c = _ff._derivatives(str(run_id), run)
        qd, effort = np.asarray(c.velocities, float), np.asarray(c.effort, float)
        column = np.zeros((len(part.target), len(names)))
        offset = 0
        for j in range(len(names)):   # _run_rows stacks each drive's moving rows in drive order, with this same rule
            index = np.flatnonzero(np.abs(qd[:, j]) >= moving_rad_s)
            column[offset:offset + len(index), j] = np.sign(qd[index, j]) * np.abs(effort[index, j])
            offset += len(index)
        if offset != len(part.target):
            raise AssertionError(f"{run_id}: {offset} load rows for {len(part.target)} design rows")
        parts.append(part)
        loads.append(column)
    return names, terms, parts, loads


def fit(measured: Mapping[str, Any], regressor: Callable[[np.ndarray], np.ndarray], *, inertial: Callable | None = None,
        moving_rad_s: float = _ff.MOVING_RAD_S, groups: Mapping[str, Hashable] | None = None, pair_tol_rad: float = _ff.PAIR_TOL_RAD,
        min_load_spread_nm: float = MIN_LOAD_SPREAD_NM) -> LoadFrictionFit:
    """Gravity, Fc0, Kl and net viscous friction per drive from paired out-and-back runs (module docstring); ``feedforward.fit``'s
    arguments mean what they mean there. Raises its ValueErrors (a run one way, a run that barely moves)."""
    if not measured:
        raise ValueError("fit needs at least one run")
    groups = dict(groups or {})
    names, p, parts, loads = _parts(measured, regressor, inertial, moving_rad_s, pair_tol_rad, groups)
    drives = len(names)
    load_all = np.concatenate(loads)
    drive_of_row = np.concatenate([part.drive for part in parts])
    spread, identified = [], []
    for j in range(drives):
        carried = np.abs(load_all[drive_of_row == j, j])
        width = float(np.percentile(carried, 95) - np.percentile(carried, 5)) if len(carried) else 0.0
        spread.append(width)
        identified.append(width >= min_load_spread_nm)
    keep = [j for j in range(drives) if identified[j]]
    design = np.concatenate([np.hstack([part.design, column[:, keep]]) for part, column in zip(parts, loads, strict=True)])
    target = np.concatenate([part.target for part in parts])
    k = design.shape[1]
    m = len(target)
    if m <= k:
        raise ValueError(f"{m} moving rows cannot fit {k} terms; the runs barely move")
    normal, rhs = design.T @ design, design.T @ target
    x = _ff._solve(normal, rhs)
    sigma2 = float(np.sum((target - design @ x) ** 2)) / (m - k)
    half = 1.96 * np.sqrt(np.clip(np.diag(np.linalg.pinv(normal)) * sigma2, 0.0, None))
    interval = [(float(x[i] - half[i]), float(x[i] + half[i])) for i in range(k)]
    # the held-out residual, as feedforward.fit: leave one group out, refit, score the group's systematic (block-mean) residual
    rows_of = [(part, np.hstack([part.design, column[:, keep]])) for part, column in zip(parts, loads, strict=True)]
    by_group: dict[Hashable, list] = {}
    for part, rows in rows_of:
        by_group.setdefault(part.group, []).append((part, rows))
    pooled: list[list[float]] = [[] for _ in range(drives)]
    residual_by_group: dict[Hashable, float] = {}
    for group, members in by_group.items():
        if len(by_group) < 2:
            residual_by_group[group] = math.nan
            continue
        own_normal = sum(rows.T @ rows for _, rows in members)
        own_rhs = sum(rows.T @ part.target for part, rows in members)
        held = _ff._solve(normal - own_normal, rhs - own_rhs)
        means = _ff._systematic([_ff._Rows(part.run_id, part.group, rows, part.target, part.drive, part.block) for part, rows in members],
                                held, drives)
        for j in range(drives):
            pooled[j] += means[j]
        residual_by_group[group] = max((_ff._rms(v) for v in means if v), default=math.nan)
    residual = tuple(_ff._rms(v) if len(by_group) >= 2 else math.nan for v in pooled)
    load, load_ci = [0.0] * drives, [(0.0, 0.0)] * drives
    for slot, j in enumerate(keep):
        load[j], load_ci[j] = float(x[p + 2 * drives + slot]), interval[p + 2 * drives + slot]
    plain = _ff.fit(measured, regressor, inertial=inertial, moving_rad_s=moving_rad_s, groups=groups, pair_tol_rad=pair_tol_rad)
    y = np.concatenate([part.design[:, :p] for part in parts])
    shift_rows = y @ (np.asarray(plain.theta, float) - x[:p])
    shift = tuple(float(np.sqrt(np.mean(shift_rows[drive_of_row == j] ** 2))) if np.any(drive_of_row == j) else math.nan
                  for j in range(drives))
    return LoadFrictionFit(
        theta=tuple(float(v) for v in x[:p]), theta_ci95=tuple(interval[:p]),
        coulomb=tuple(float(x[p + 2 * j]) for j in range(drives)), coulomb_ci95=tuple(interval[p + 2 * j] for j in range(drives)),
        load=tuple(load), load_ci95=tuple(load_ci), load_identified=tuple(identified), load_spread_nm=tuple(spread),
        damping=tuple(float(x[p + 2 * j + 1]) for j in range(drives)),
        damping_ci95=tuple(interval[p + 2 * j + 1] for j in range(drives)),
        residual_nm=residual, residual_by_group=residual_by_group, rows=m, runs=tuple(str(r) for r in measured), plain=plain,
        gravity_shift_nm=shift)
