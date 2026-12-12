"""Measure mesh stiffness from motor/output twist under several loads on both gear flanks."""

from __future__ import annotations

import dataclasses
import math

import numpy as np


def fit_windup(loads, twists, *, output_angles=None, twist_se=None) -> dict:
    """At settled holds, twist = zero + half-gap sign(load) + load / stiffness, with optional encoder-scale error.

    twist_se: each hold's standard error from the output camera. The CIs use the larger of the residual scatter and
    this known per-hold noise, so a few lucky holds cannot report a tighter gap than the camera resolved."""
    loads = np.asarray(loads, dtype=float)
    twists = np.asarray(twists, dtype=float)
    missing = {"stiffness_measured": False, "stiffness_nm_rad": None, "stiffness_ci95_nm_rad": None,
               "windup_gap_rad": None, "windup_gap_ci_half_rad": None, "motor_per_output": None}
    if loads.ndim != 1 or loads.shape != twists.shape or loads.size <= 3:
        return missing
    if not (np.isfinite(loads).all() and np.isfinite(twists).all() and loads.min() < 0 < loads.max() and np.ptp(twists) > 0):
        return missing
    nuisance = [np.ones_like(loads), np.sign(loads)]
    if output_angles is not None:
        angles = np.asarray(output_angles, dtype=float)
        if angles.shape != loads.shape or not np.isfinite(angles).all():
            return missing
        # A position-dependent encoder scale error can look like windup under a pendulum's sinusoidal load.
        nuisance.append(angles)
    design = np.column_stack([*nuisance, loads])
    coefficients, _, rank, _ = np.linalg.lstsq(design, twists, rcond=None)
    if rank != design.shape[1] or len(loads) <= rank or np.linalg.matrix_rank(np.column_stack([*nuisance, twists])) < rank:
        return missing
    half_gap, compliance = coefficients[1], coefficients[-1]
    residual = twists - design @ coefficients
    inverse = np.linalg.pinv(design)
    covariance = (inverse @ inverse.T) * (residual @ residual) / (len(loads) - rank)
    if twist_se is not None:
        se = np.asarray(twist_se, dtype=float)
        if se.shape != loads.shape or not (np.isfinite(se).all() and (se >= 0).all()):
            return missing
        covariance = np.maximum(covariance, (inverse * se**2) @ inverse.T)
    half = 1.96 * math.sqrt(max(float(covariance[-1, -1]), 0.0))
    if not (math.isfinite(half) and compliance + half > 0):
        return missing  # the twist falls with load: not a mesh
    # WHY the gap and ratio without a resolved stiffness (m2w12, 2026-12-11): under the real camera's noise the gap is resolved
    # within a minute of holds, but a pendulum separates compliance from an encoder scale error only through sin(x) - x, which
    # the same noise hides for minutes per hold. Each term reports what its own CI supports; stiffness stays unmeasured.
    out = {**missing, "motor_per_output": float(1.0 + coefficients[2]) if output_angles is not None else None,
           "windup_gap_rad": float(2.0 * half_gap),
           "windup_gap_ci_half_rad": 2.0 * 1.96 * math.sqrt(max(float(covariance[1, 1]), 0.0))}
    if compliance - half > 0:
        out.update({"stiffness_measured": True, "stiffness_nm_rad": float(1.0 / compliance),
                    "stiffness_ci95_nm_rad": [float(1.0 / (compliance + half)), float(1.0 / (compliance - half))]})
    return out


# WHY draft (2026-12-11): a camera hold is judged on at least this many distinct frames, enough for a line fit to
# estimate the frame scatter (n - 2 degrees of freedom) instead of trusting a lucky two-frame spread.
MIN_CAMERA_FRAMES = 8
# WHY draft (2026-12-11): at most this many passes of the eight-hold staircase, pooled, while camera noise leaves the gap
# CI wider than T5's resolution (about 3 min of holds per pass at the real camera's noise).
STAIRCASE_PASSES = 4
# WHY 1.96: the same two-sided 95 % the fit's CIs use.
_Z95 = 1.96


def _judge_window(rows, period_s, resolution_rad):
    """Mean torque/motor/output over a trailing window, or None while the window cannot resolve T5's gap.

    The motor encoder is precise: its raw spread must stay inside the resolution (a ringing link moves both sides).
    The output camera is not: the real rack camera scatters 1.3'-3.5' frame to frame in a hold (see
    tests/test_gear_windup.py, CAMERA_SIGMA_DEG), more than T5's 2'. So the output is judged on its frames' mean,
    its standard error and the drift slope over the window, each of which must resolve the gap."""
    window = np.asarray(rows, dtype=float)
    tick, torque, motor, output = window.T
    if np.ptp(motor) > resolution_rad:
        return None
    # A camera repeats its last frame between exposures: only a changed value is a new, independent frame.
    new = np.concatenate([[True], np.diff(output) != 0])
    times, frames = tick[new] * period_s, output[new]
    if len(frames) == 1:
        return (float(np.mean(torque)), float(np.mean(motor)), float(frames[0])), 0.0
    if len(frames) < MIN_CAMERA_FRAMES:
        return None
    centred = times - times.mean()
    slope = float(centred @ (frames - frames.mean()) / (centred @ centred))
    residual = frames - frames.mean() - slope * centred
    sigma = math.sqrt(float(residual @ residual) / (len(frames) - 2))
    span = float(len(window) * period_s)
    mean_se = sigma / math.sqrt(len(frames))
    drift_se = sigma / math.sqrt(float(centred @ centred)) * span
    if abs(slope * span) > resolution_rad or _Z95 * drift_se > resolution_rad or _Z95 * mean_se > resolution_rad:
        return None
    return (float(np.mean(torque)), float(np.mean(motor)), float(frames.mean())), mean_se


def _settled_hold(hw, command, resolution_rad):
    # Up to the stock pendulum settle timeout (HomePendulumBottom, 60 s). A moving link also transmits inertial
    # torque. Once a second, judge the trailing third of a second, then windows twice, four times ... as long, and
    # take the shortest that resolves T5's gap: a clean twin settles as fast as before, a noisy camera holds longer.
    ticks = max(3, round(1.0 / hw.period_s))
    shortest = ticks - ticks * 2 // 3
    rows = []
    for tick in range(60 * ticks):
        hw.write(command)
        state = hw.read()
        if (state.truth is None or "link_position" not in state.truth.meta or state.effort is None
                or len(state.effort) != 1 or state.position is None or len(state.position) != 1):
            return None, None, "missing torque, motor or output angle"
        sample = np.asarray([tick, state.effort[0], state.position[0], state.truth.meta["link_position"]], dtype=float)
        if not np.isfinite(sample).all():
            return None, None, "non-finite torque, motor or output angle"
        rows.append(sample)
        if (tick + 1) % ticks:
            continue
        length = shortest
        while length <= len(rows):
            judged = _judge_window(rows[-length:], hw.period_s, resolution_rad)
            if judged is not None:
                return judged[0], judged[1], None
            length *= 2
    return None, None, "angles did not settle within the T5 gap resolution"


def pendulum_windup(hw, *, bottom_rad: float, gravity_nm: float, cap_nm: float, damping_nm_s_rad: float | None = None) -> dict:
    """Collect motor effort, encoder and output-side camera angles from a simulated rack pendulum."""
    from robot_msgs.control import ServoCommand

    from ..cards.servo_gates import GAP_CI_HALF_ARCMIN

    holds = []
    state = hw.read()
    # WHY require the output hinge: the rigid twin's motor encoder cannot observe its own gear deflection.
    if state.truth is None or "link_position" not in state.truth.meta:
        return {**fit_windup([], []), "holds": holds, "reason": "the twin has no separate output-angle observation"}
    damping = None if damping_nm_s_rad is None else [damping_nm_s_rad]
    resolution = math.radians(GAP_CI_HALF_ARCMIN.high / 60.0)
    previous = bottom_rad
    fit = fit_windup([], [])
    for _ in range(STAIRCASE_PASSES):
        # Four paired loads within the deployment's existing 0.5 rad homing staircase.
        for angle in (0.15, -0.15, 0.25, -0.25, 0.4, -0.4, 0.5, -0.5):
            # The heavier shoulder oscillates under a position step. Approach each hold at the bench windup
            # routine's 0.5 rad/s using a raised cosine with zero speed at both ends.
            delta = bottom_rad + angle - previous
            duration = math.pi * abs(delta) / (2 * 0.5)
            moves = max(1, math.ceil(duration / hw.period_s))
            for tick in range(1, moves + 1):
                phase = math.pi * tick / moves
                target = previous + delta * (1 - math.cos(phase)) / 2
                velocity = delta * math.pi * math.sin(phase) / (2 * moves * hw.period_s)
                hw.write(ServoCommand(name=hw.joint_names, position=[target], velocity=[velocity], damping=damping, max_effort=[cap_nm],
                                      feedforward_effort=[gravity_nm * math.sin(target - bottom_rad)]))
            previous = bottom_rad + angle
            command = ServoCommand(name=hw.joint_names, position=[bottom_rad + angle], damping=damping, max_effort=[cap_nm],
                                   feedforward_effort=[gravity_nm * math.sin(angle)])
            observed, output_se, reason = _settled_hold(hw, command, resolution)
            if observed is None:
                return {**fit_windup([], []), "holds": holds, "reason": reason}
            torque, motor, output = observed
            load = gravity_nm * math.sin(output - bottom_rad)
            holds.append({"effort_nm": torque, "load_nm": load, "motor_rad": motor, "output_rad": output, "output_se_rad": output_se})
        efforts = [h["effort_nm"] for h in holds]
        loads = [h["load_nm"] for h in holds]
        # A known pendulum load acts on the output. Drive torque also includes bearing friction, so use the
        # camera and the known moment for the applied load, and require the drive to carry torque in both directions.
        if not (min(efforts) < 0 < max(efforts) and np.dot(efforts, loads) > 0):
            return {**fit_windup([], []), "holds": holds, "reason": "drive did not carry the opposing pendulum loads"}
        fit = fit_windup(loads, [h["motor_rad"] - h["output_rad"] for h in holds], output_angles=[h["output_rad"] for h in holds],
                         twist_se=[h["output_se_rad"] for h in holds])
        # Take more frames only while the camera's noise is what leaves the gap unresolved; a clean twin runs one pass.
        noisy = max(h["output_se_rad"] for h in holds) > 0
        if not noisy or (fit["windup_gap_ci_half_rad"] is not None and fit["windup_gap_ci_half_rad"] <= resolution):
            break
    return {**fit, "holds": holds}


def rack_windup(station, robot_config) -> dict:
    """Use the named station's twin of record, including its output hinge and board gains when present."""
    from robot_msgs.control import HardwareInterface

    from .pendulum_acceptance import station_mujoco

    backend, twin = station_mujoco(station)
    # Gravity feed-forward supports the static probe. A wound-up integrator can keep the shoulder
    # oscillating against the commanded position even after the move ends.
    config = dataclasses.replace(backend, integral_scale=0.0)
    with HardwareInterface.from_robot_description(None, config, config=robot_config, parameters=twin) as hw:
        damping = 2.0 * math.sqrt((backend.pid.kp / (2.0 * math.pi)) * station.inertia_kg_m2)
        return pendulum_windup(hw, bottom_rad=station.bottom_rad, gravity_nm=station.gravity_nm, cap_nm=station.cap_nm,
                              damping_nm_s_rad=damping)
