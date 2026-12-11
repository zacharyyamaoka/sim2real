"""Measure mesh stiffness from motor/output twist under several loads on both gear flanks."""

from __future__ import annotations

import math

import numpy as np


def fit_windup(loads, twists, *, output_angles=None) -> dict:
    """At settled holds, twist = zero + half-gap sign(load) + load / stiffness, with optional encoder-scale error."""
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
    half = 1.96 * math.sqrt(max(float(covariance[-1, -1]), 0.0))
    if not (math.isfinite(half) and compliance - half > 0):
        return missing
    return {"stiffness_measured": True, "stiffness_nm_rad": float(1.0 / compliance),
            "stiffness_ci95_nm_rad": [float(1.0 / (compliance + half)), float(1.0 / (compliance - half))],
            "motor_per_output": float(1.0 + coefficients[2]) if output_angles is not None else None,
            "windup_gap_rad": float(2.0 * half_gap),
            "windup_gap_ci_half_rad": 2.0 * 1.96 * math.sqrt(max(float(covariance[1, 1]), 0.0))}


def _settled_hold(hw, command, resolution_rad):
    # Up to the stock pendulum settle timeout (HomePendulumBottom, 60 s). A moving link also transmits
    # inertial torque; require the last third of a hold to stay inside T5's angular resolution.
    ticks = max(3, round(1.0 / hw.period_s))
    for _ in range(60):
        samples = []
        for tick in range(ticks):
            hw.write(command)
            state = hw.read()
            if tick < ticks * 2 // 3:
                continue
            if (state.truth is None or "link_position" not in state.truth.meta or state.effort is None
                    or len(state.effort) != 1 or state.position is None or len(state.position) != 1):
                return None, "missing torque, motor or output angle"
            sample = np.asarray([state.effort[0], state.position[0], state.truth.meta["link_position"]], dtype=float)
            if not np.isfinite(sample).all():
                return None, "non-finite torque, motor or output angle"
            samples.append(sample)
        if np.max(np.ptp(np.asarray(samples)[:, 1:], axis=0)) <= resolution_rad:
            break
    else:
        return None, "angles did not settle within the T5 gap resolution"
    return tuple(map(float, np.mean(samples, axis=0))), None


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
    previous = bottom_rad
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
        observed, reason = _settled_hold(hw, command, math.radians(GAP_CI_HALF_ARCMIN.high / 60.0))
        if observed is None:
            return {**fit_windup([], []), "holds": holds, "reason": reason}
        torque, motor, output = observed
        load = gravity_nm * math.sin(output - bottom_rad)
        holds.append({"effort_nm": torque, "load_nm": load, "motor_rad": motor, "output_rad": output})
    efforts = [h["effort_nm"] for h in holds]
    loads = [h["load_nm"] for h in holds]
    # A known pendulum load acts on the output. Drive torque also includes bearing friction, so use the
    # camera and the known moment for the applied load, and require the drive to carry torque in both directions.
    if not (min(efforts) < 0 < max(efforts) and np.dot(efforts, loads) > 0):
        return {**fit_windup([], []), "holds": holds, "reason": "drive did not carry the opposing pendulum loads"}
    fit = fit_windup(loads, [h["motor_rad"] - h["output_rad"] for h in holds], output_angles=[h["output_rad"] for h in holds])
    return {**fit, "holds": holds}


def rack_windup(station, robot_config) -> dict:
    """Use the named station's twin of record, including its output hinge and board gains when present."""
    from bam_rack_twin import schedule
    from bam_rack_twin.stations import LIVE_RECORD_PATH, load_stations
    from robot_msgs.control import HardwareInterface

    from .mujoco import MujocoConfig

    _, twin = schedule.record_twin(station.can_id)
    board = next(s for s in load_stations(LIVE_RECORD_PATH) if s.can_id == station.can_id)
    # Gravity feed-forward supports the static probe. A wound-up integrator can keep the shoulder
    # oscillating against the commanded position even after the move ends.
    pid = board.output_pid()
    config = MujocoConfig(pid=pid, initial_rad=station.bottom_rad, cap_nm=station.cap_nm, integral_scale=0.0)
    with HardwareInterface.from_robot_description(None, config, config=robot_config, parameters=twin) as hw:
        damping = 2.0 * math.sqrt((pid.kp / (2.0 * math.pi)) * station.inertia_kg_m2)
        return pendulum_windup(hw, bottom_rad=station.bottom_rad, gravity_nm=station.gravity_nm, cap_nm=station.cap_nm,
                              damping_nm_s_rad=damping)
