"""Breakaway (static friction) from two-sided pushes at one pose: the routine ``servo.breakaway_two_sided`` (cards/calibration.py), its fit
lifted out of the UR wrist rig (sysid/examples/ur_wrist_test_rig/rig.py ``Breakaway.fit``) so a robot_skills plan on any arm reads it the
same way (2026-12-02, robot_skills CalibrateFriction). numpy only.

    from sim2real.fit import breakaway
    found = breakaway.two_sided(ups_nm, downs_nm, tick_nm=0.001)
    found.static_nm, found.static_ci95, found.load_nm      # S, its 95 % interval, the load the joint carried at the pose

Each cycle is one push each way, read as the torque MAGNITUDE at which the output left (a cap the board was clamped to, or the board's
torque at the first sample that moved): ``up = S - load`` and ``down = S + load``, the load being the torque the pose puts on the joint,
signed up. So S is the pair's mean and the load half their difference. The median over the cycles; 95 % by a bootstrap over them, widened
by one tick of the ramp (the output leaves within a tick of breaking away, so no pair resolves finer).

WHY the load and not only S: with a torque ramp about the nominal gravity (robot_skills' plan), "load" is the gravity the nominal model
missed at that pose, the residual a feedforward still has to carry (Zach's "hold the bar and see the slop", automated). On a joint whose
Coulomb level grows with the torque it carries (BAM M3, Duclusaud et al. 2024), S is the static level AT that load, not at zero load.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

__all__ = ["BreakawayFit", "two_sided"]

RESAMPLES = 200  # the wrist rig's bootstrap (rig.py Breakaway.fit)


@dataclass(frozen=True)
class BreakawayFit:
    """``static_nm``: S, the median of the cycles' pair means; ``static_ci95``: (lo, hi), bootstrap widened by ``tick_nm``; ``load_nm``: the
    median of the cycles' half differences (down - up) / 2, the load at the pose signed up; ``pairs`` / ``loads``: each cycle's."""
    static_nm: float
    static_ci95: tuple[float, float]
    load_nm: float
    pairs: tuple[float, ...]
    loads: tuple[float, ...]


def two_sided(ups_nm: Sequence[float], downs_nm: Sequence[float], *, tick_nm: float = 0.0, seed: int = 0,
              resamples: int = RESAMPLES) -> BreakawayFit:
    """S and the load from cycle-paired breakaway magnitudes (module docstring). ``ups_nm[i]`` and ``downs_nm[i]`` are cycle i's; both
    positive magnitudes. Raises ValueError when a push never left (NaN) or the cycles do not pair."""
    ups, downs = np.asarray(ups_nm, float), np.asarray(downs_nm, float)
    if ups.shape != downs.shape or ups.ndim != 1 or not len(ups):
        raise ValueError(f"breakaway needs one up and one down per cycle; got {ups.shape} and {downs.shape}")
    if not (np.all(np.isfinite(ups)) and np.all(np.isfinite(downs))):
        raise ValueError("the output never left under the ramp one way: no breakaway to read")
    pairs = 0.5 * (ups + downs)
    loads = 0.5 * (downs - ups)
    value = float(np.median(pairs))
    rng = np.random.default_rng(seed)
    boot = [float(np.median(rng.choice(pairs, pairs.size))) for _ in range(resamples)]
    lo, hi = np.percentile(boot, (2.5, 97.5))
    return BreakawayFit(static_nm=value, static_ci95=(float(lo) - tick_nm, float(hi) + tick_nm), load_nm=float(np.median(loads)),
                        pairs=tuple(float(v) for v in pairs), loads=tuple(float(v) for v in loads))
