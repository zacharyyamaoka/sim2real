"""Measure gear torsional stiffness by pressing the output link against a mechanical stop with a staircase of motor torques.

The output is held by the stop, so the motor encoder's travel (output frame, the board's rotor / ratio) against the motor torque is the
gear's compliance, plus whatever the stop gives. The camera on the link is not asked for an absolute angle, only for how far the output
moved between holds: its ~2 deg geometry error is a fixed offset at a fixed output angle and drops out of a slope (the error that made
the one-load pendulum fit unidentifiable, rack_2026-12-12/m2w14_two_load_staircase). The torque is the motor's (Kt), not gravity's.

    twist  = motor - output = a_flank + torque / k_gear        (gear: the slope; a_flank: backlash flank + friction offset)
    output =                  b_flank + torque / k_stop        (stop: what the camera must bound)

Judged per flank on the LOADING leg only (torque rising, rotor moving one way): there sliding friction in the gear is a constant offset
(absorbed by a_flank), while on the unloading leg the rotor sticks and its pre-sliding friction stiffens the slope (bam_rack_twin's CAN 11
/ 13 LuGre bristles are 2800-3700 N.m/rad, the same order as the gear). The unloading leg is reported as the gear's friction hysteresis.

The estimate: k = 1 / min(twist slope, motor slope). A stop cannot have negative compliance, so the motor's whole travel per N.m (the
encoder alone, ~100x quieter than the camera) bounds the gear's compliance from above; the camera-corrected twist bounds it from below.
On a stiff gear the camera's noise dominates (sim, CAN 13 twin, k = 6000 N.m/rad, 0.05 deg frames, 150 frames per hold: twist-only CI
+-23 %), so the reported CI is [motor side, camera side] and the point sits on the motor side whenever the camera reads the output moving
backwards. What the camera cannot rule out is a stop taking up to ``stop_share_ci95_high`` of the motor travel: the point is then low by up
to that share, and the CI's camera side still covers it.

Verdicts (never a confident wrong number):
  - output travel over the staircase beyond CONTACT_TRAVEL_MAX_RAD: refused, the output is not held at a stop;
  - judged per stop (each flank bears on its own stop; never pooled): a stop whose share of the motor's travel is resolved above
    STOP_SHARE_MAX (its CI's low side) is flagged ``soft_stop``, not measured; the camera-corrected gear stiffness is still reported (``stiffness_camera_corrected_nm_rad``), never folded into k;
  - the camera cannot bound ANY one stop's share under STOP_SHARE_MAX: not measured ("stop compliance not bounded by the camera");
  - two flanks whose stiffness CIs do not overlap: not measured.

Sim only here: ``press_staircase`` drives any robot_msgs HardwareInterface-like ``hw`` (read/write/joint_names/period_s) whose
``state.truth.meta["link_position"]`` is the output camera; ``rack_hardstop_k`` builds a rack twin with a stop on the OUTPUT (a fixed tendon
over motor + gear-gap hinges, solref from gear_backlash's own stiffness calibration). Nothing here opens a bus.
"""

from __future__ import annotations

import dataclasses
import math
from collections.abc import Sequence
from pathlib import Path

import numpy as np

# WHY: draft (2026-12-12, lane m2w15). 0.5 deg of output travel over the whole staircase: a pendulum or free link pushed by >= 1 N.m
# travels degrees; a gear twist at 4 N.m is ~3' (k ~ 5000 N.m/rad) and even a stop as soft as the gear adds the same again.
CONTACT_TRAVEL_MAX_RAD = math.radians(0.5)
# WHY: draft. The stop may take at most a quarter of the motor's travel per N.m (camera bound, 95 %). Above it the stop is "comparable to
# the gear": what the encoder sees is the series spring, and the gear is only known through the camera's (noisy) subtraction.
STOP_SHARE_MAX = 0.25
MIN_LOADING_HOLDS = 4
# The rack D405's (218622276036) tag 6 hold means, CAN 13 standing still, de-meaned per session: Codex's 19 s windows over four archived
# 2026-11-15 bring-up sessions (/archive/datasets/bam_rig/pendulum_m1_sim/can13-feature-gBrHTHbf/hold-noise.json, 6920 frames). WHY a
# floor (2026-12-12): frames are correlated, so a hold's std/sqrt(n) (~0.003 deg) understates the scatter BETWEEN hold means
# (0.025-0.028 deg in the sessions that ran long enough; pooled 0.024 deg). Every offline hold's SE is at least this.
CAN13_HOLD_MEAN_RESIDUALS_DEG = (-0.0314, -0.0019, -0.0005, 0.0179, 0.0159, -0.0018, 0.0018, 0.0, 0.0271, 0.0443, -0.0035, -0.0194,
                                 -0.0186, -0.0391, -0.0111, 0.0203, 0.0285, 0.0391, 0.0099, -0.0076, -0.0229, -0.0103, -0.0352, -0.0014)
HOLD_MEAN_SD_FLOOR_RAD = math.radians(0.024)
Z95 = 1.96


def _line(x: np.ndarray, y: np.ndarray, se: np.ndarray | None = None) -> tuple[float, float, float] | None:
    """Least squares y = a + c x: (a, c, c's 95 % half width). The half width is the larger of the residual one and the one the per-point
    standard errors `se` alone give (a few holds can fit too well by chance)."""
    if x.size < 3 or np.ptp(x) <= 0:
        return None
    design = np.column_stack([np.ones_like(x), x])
    (a, c), *_ = np.linalg.lstsq(design, y, rcond=None)
    residual = y - design @ np.array([a, c])
    sxx = float(np.sum((x - x.mean()) ** 2))
    var_resid = float(residual @ residual) / (x.size - 2) / sxx
    var_se = 0.0 if se is None else float(np.sum(((x - x.mean()) / sxx) ** 2 * np.asarray(se) ** 2))
    half = Z95 * math.sqrt(max(var_resid, var_se, 0.0))
    return float(a), float(c), half


def fit_hardstop_k(torques: Sequence[float], motor: Sequence[float], output: Sequence[float], *,
                   output_se: Sequence[float] | None = None, motor_se: Sequence[float] | None = None,
                   torque_scale_rel_ci95: float = 0.0, torque_scale_source: str | None = None) -> dict:
    """Loading-leg holds pressed against one or two stops: signed motor torque (N.m), motor encoder and camera output angles (rad, the
    joint's output frame). The flank is the torque's sign. Returns the gear stiffness with a 95 % CI, the stop's share, and why not.

    `torque_scale_rel_ci95`: the board torque's (Kt's) relative 95 % uncertainty of record. k scales one for one with the torque, and no
    staircase can see its own torque scale, so the CI is widened by it and the source is carried (`torque_scale_source`); 0 with no
    source is reported as ``torque_scale_verified: False``."""
    tau = np.asarray(torques, dtype=float)
    motor = np.asarray(motor, dtype=float)
    out = np.asarray(output, dtype=float)
    out_se = np.zeros_like(out) if output_se is None else np.asarray(output_se, dtype=float)
    mot_se = np.zeros_like(motor) if motor_se is None else np.asarray(motor_se, dtype=float)
    result = {"stiffness_measured": False, "stiffness_nm_rad": None, "stiffness_ci95_nm_rad": None, "soft_stop": None,
              "stop_share": None, "stop_share_ci95_high": None, "stop_stiffness_nm_rad": None, "contact_travel_rad": None,
              "stiffness_camera_corrected_nm_rad": None, "stiffness_camera_corrected_ci95_nm_rad": None,
              "series_stiffness_nm_rad": None, "stiffness_bound": None, "gap_rad": None, "stiffness_lower_bound_nm_rad": None,
              "torque_scale_rel_ci95": float(torque_scale_rel_ci95), "torque_scale_source": torque_scale_source,
              "torque_scale_verified": bool(torque_scale_source), "flanks": {}, "reason": None}
    if not (tau.ndim == 1 and tau.shape == motor.shape == out.shape == out_se.shape == mot_se.shape):
        return {**result, "reason": "torque, motor and output holds differ in shape"}
    if tau.size == 0 or not (np.isfinite(tau).all() and np.isfinite(motor).all() and np.isfinite(out).all()):
        return {**result, "reason": "missing or non-finite holds"}
    flanks = [s for s in (1, -1) if np.count_nonzero(np.sign(tau) == s)]
    for s in flanks:
        if np.count_nonzero(np.sign(tau) == s) < MIN_LOADING_HOLDS:
            return {**result, "reason": f"flank {s:+d}: fewer than {MIN_LOADING_HOLDS} loading holds"}
    travel = max(float(np.ptp(out[np.sign(tau) == s])) for s in flanks)
    result["contact_travel_rad"] = travel
    if travel > CONTACT_TRAVEL_MAX_RAD:
        return {**result, "reason": f"the output moved {math.degrees(travel):.3f} deg under the staircase: not held at a stop"}
    twist = motor - out
    twist_se = np.hypot(out_se, mot_se)
    per = {}
    for s in flanks:
        m = np.sign(tau) == s
        fits = {"twist": _line(tau[m], twist[m], twist_se[m]), "output": _line(tau[m], out[m], out_se[m]),
                "motor": _line(tau[m], motor[m], mot_se[m])}
        if any(f is None for f in fits.values()):
            return {**result, "reason": f"flank {s:+d}: the torques do not span a slope"}
        (_, c_tw, h_tw), (_, c_out, h_out), (_, c_mot, _) = fits["twist"], fits["output"], fits["motor"]
        per[s] = {"compliance_rad_nm": c_tw, "compliance_ci_half": h_tw, "output_per_nm": c_out, "output_per_nm_ci_half": h_out,
                  "motor_per_nm": c_mot, "holds": int(m.sum()),
                  "stiffness_nm_rad": None if c_tw <= 0 else 1.0 / c_tw,
                  "stiffness_ci95_nm_rad": None if c_tw - h_tw <= 0 else [1.0 / (c_tw + h_tw), 1.0 / (c_tw - h_tw)]}
    result["flanks"] = {f"{s:+d}": v for s, v in per.items()}
    # Shared gear slope, one intercept per flank (the flank offset holds backlash + sliding friction).
    coefficients, compliance, half = _shared_slope(tau, twist, twist_se, flanks)
    _, motor_compliance, motor_half = _shared_slope(tau, motor, mot_se, flanks)
    if len(flanks) == 2:
        # the motor - output intercept difference: the backlash gap, valid only where the camera's geometry error is the same at both
        # stops (it is not on the rack: the stops are 344 deg apart), so it is reported, never judged
        result["gap_rad"] = float(coefficients[0] - coefficients[1])
    # The stop's share: the camera's output slope over the motor's, signed so pressing INTO the stop is positive.
    c_motor = float(np.mean([per[s]["motor_per_nm"] for s in flanks]))
    c_out = float(np.mean([per[s]["output_per_nm"] for s in flanks]))
    h_out = float(math.sqrt(sum(per[s]["output_per_nm_ci_half"] ** 2 for s in flanks)) / len(flanks))
    u = float(torque_scale_rel_ci95)
    if not 0.0 <= u < 1.0:
        return {**result, "reason": "torque_scale_rel_ci95 must be in [0, 1)"}
    # WHY always: a stop is never negatively compliant, so the motor's whole travel is the most the gear can give; on a rigid joint this
    # lower bound is the only honest number (the encoder resolves a windup or it does not), never a finite k.
    if motor_compliance + motor_half > 0:
        result["stiffness_lower_bound_nm_rad"] = 1.0 / ((1.0 + u) * (motor_compliance + motor_half))
    if motor_compliance - motor_half <= 0 or c_motor <= 0:
        return {**result, "reason": "no windup resolved by the encoder: the gear is rigid to this staircase (k is only bounded below)"}
    share, share_high = c_out / c_motor, (c_out + h_out) / c_motor
    result.update(stop_share=share, stop_share_ci95_high=share_high, series_stiffness_nm_rad=1.0 / c_motor,
                  stop_stiffness_nm_rad=None if c_out <= 0 else 1.0 / c_out)
    if compliance - half > 0:
        result.update(stiffness_camera_corrected_nm_rad=1.0 / compliance,
                      stiffness_camera_corrected_ci95_nm_rad=[1.0 / (compliance + half), 1.0 / (compliance - half)])
    # WHY each stop on its own (2026-12-12, Codex's false green on e490431): the two flanks bear on two different stops. Pooled, a 35 %
    # stop beside a 1 % one averaged to ~18 % and read "measured" on 100/100 seeds. A paired result is measured only if EVERY stop passes.
    for direction, flank in per.items():
        if flank["motor_per_nm"] <= 0:
            return {**result, "reason": f"flank {direction:+d}: the motor did not wind up into the stop"}
        flank["stop_share"] = flank["output_per_nm"] / flank["motor_per_nm"]
        flank["stop_share_ci95_low"] = (flank["output_per_nm"] - flank["output_per_nm_ci_half"]) / flank["motor_per_nm"]
        flank["stop_share_ci95_high"] = (flank["output_per_nm"] + flank["output_per_nm_ci_half"]) / flank["motor_per_nm"]
    # the reported share is the WORST stop's, never a pool of two stops
    result.update(stop_share=max(f["stop_share"] for f in per.values()),
                  stop_share_ci95_high=max(f["stop_share_ci95_high"] for f in per.values()))
    # soft = RESOLVED above the limit (its CI's low side); a noisy point estimate over it is "not bounded", not a soft stop: two 1 %
    # stops at a 6000 N.m/rad gear crossed 25 % by noise alone on 14 of 100 seeds when the point decided
    worst = max(per, key=lambda d: per[d]["stop_share_ci95_low"])
    if per[worst]["stop_share_ci95_low"] > STOP_SHARE_MAX:
        return {**result, "soft_stop": True,
                "reason": f"soft stop at flank {worst:+d}: the output moved {per[worst]['stop_share']:.0%} as far as the motor per N.m "
                          f"(at least {per[worst]['stop_share_ci95_low']:.0%} > {STOP_SHARE_MAX:.0%}); the encoder saw the gear and that "
                          "stop in series"}
    loose = sorted((d for d in per if per[d]["stop_share_ci95_high"] > STOP_SHARE_MAX), key=lambda d: -per[d]["stop_share_ci95_high"])
    if loose:
        listed = ", ".join(f"flank {d:+d} up to {per[d]['stop_share_ci95_high']:.0%}" for d in loose)
        return {**result, "soft_stop": None,
                "reason": f"stop compliance not bounded by the camera: {listed} of the motor's travel (> {STOP_SHARE_MAX:.0%})"}
    result["soft_stop"] = False
    if not compliance - half > 0:
        return {**result, "reason": "the gear's compliance CI reaches zero: the windup is below the encoder and camera noise"}
    if len(flanks) == 2:
        lows, highs = zip(*(per[s]["stiffness_ci95_nm_rad"] or [0.0, math.inf] for s in flanks))
        if max(lows) > min(highs):
            return {**result, "reason": "the two flanks' stiffness CIs do not overlap"}
    # WHY the motor bounds it from the other side: a stop cannot give a negative compliance (pull back on a link pressed into it), so the
    # gear is never more compliant than the motor's whole travel says. The encoder is ~100x quieter than the camera, so on a stiff gear
    # this physical bound, not the camera, is what keeps the estimate from wandering low (the camera sets the upper side).
    bounded = min(compliance, motor_compliance)
    low_c, high_c = compliance - half, min(compliance + half, motor_compliance + motor_half)
    if not 0 < low_c <= bounded <= high_c:
        return {**result, "reason": "the camera-corrected gear and the motor's own bound disagree"}
    return {**result, "stiffness_measured": True, "stiffness_nm_rad": 1.0 / bounded,
            "stiffness_ci95_nm_rad": [1.0 / ((1.0 + u) * high_c), 1.0 / ((1.0 - u) * low_c)],
            "stiffness_bound": "motor" if bounded < compliance else "camera"}


def _shared_slope(tau: np.ndarray, y: np.ndarray, se: np.ndarray, flanks: Sequence[int]) -> tuple[np.ndarray, float, float]:
    """y = a_flank + c tau with one intercept per flank: (coefficients, c, c's 95 % half width, the larger of residual and propagated)."""
    design = np.column_stack([*[(np.sign(tau) == s).astype(float) for s in flanks], tau])
    coefficients, *_ = np.linalg.lstsq(design, y, rcond=None)
    residual = y - design @ coefficients
    dof = tau.size - design.shape[1]
    inverse = np.linalg.pinv(design)
    cov_resid = (inverse @ inverse.T) * float(residual @ residual) / max(dof, 1)
    cov_se = inverse @ np.diag(se ** 2) @ inverse.T
    return coefficients, float(coefficients[-1]), Z95 * math.sqrt(max(float(cov_resid[-1, -1]), float(cov_se[-1, -1]), 0.0))


# ------------------------------------------------------------------------------------------------------------------ the routine
@dataclasses.dataclass(frozen=True)
class Staircase:
    """One press. Slow before fast: the contact check presses at the SMALLEST step's torque before any staircase, and the steps rise."""

    direction: int  # +1 presses the output toward +q (its upper stop), -1 toward its lower stop
    steps_nm: tuple[float, ...] = (1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0)
    approach_speed_rad_s: float = 0.05  # ~3 deg/s output
    max_travel_rad: float = 0.1  # no stall within this much output travel: there is no stop where the station says
    # WHY 20 s: the camera bounds the stop through the mean of a hold's frames. At 0.05 deg per frame (m2w12: the rack D405's still
    # scatter, measured at 7.5 frames/s) and 30 frames/s, 19 s of frames is ~0.002 deg (37 urad) per hold if the scatter is white: on a
    # k ~ 5000-6000 N.m/rad gear that bounds the stop's share near STOP_SHARE_MAX over 7 steps and two flanks; shorter holds leave it open.
    hold_s: float = 20.0
    settle_s: float = 1.0  # the start of each hold, not averaged
    camera_frame_s: float = 1.0 / 30.0  # the rack recorder's --out-dir default (1280x720 at 30 fps); 0.05 deg/frame was measured at 7.5
    damping_nm_s_rad: float = 0.5
    unload: bool = True  # the unloading leg (friction hysteresis, reported, never fitted)

    def __post_init__(self) -> None:
        if self.direction not in (1, -1):
            raise ValueError("direction is +1 or -1")
        if not self.steps_nm or any(b <= a for a, b in zip(self.steps_nm, self.steps_nm[1:])) or self.steps_nm[0] <= 0:
            raise ValueError("steps_nm must be positive and rising (slow before fast)")


def _stamp(state, fallback: float) -> float:
    header = getattr(state, "header", None)
    return float(header.stamp) if header is not None and getattr(header, "stamp", None) is not None else fallback


def _hold(hw, command, hold_s: float, frame_s: float, settle_s: float, tape: list | None) -> dict | None:
    """Hold `command`; after `settle_s`, motor samples every tick and (online camera) output samples once per camera frame. With no
    online camera (a real board: the D405 is recorded beside the run and tracked offline) the hold keeps its time window for
    ``attach_camera``."""
    ticks = max(4, round(hold_s / hw.period_s))
    every = max(1, round(frame_s / hw.period_s))
    skip = min(ticks // 2, round(settle_s / hw.period_s))
    motor, output, effort, stamps = [], [], [], []
    online = True
    for tick in range(ticks):
        hw.write(command)
        state = hw.read()
        t = _stamp(state, (len(tape) if tape is not None else tick) * hw.period_s)
        if state.effort is None or state.position is None or len(state.effort) != 1 or len(state.position) != 1:
            return None
        if tape is not None:
            tape.append((t, float(state.position[0]), float(state.velocity[0]), float(state.effort[0])))
        if tick < skip:
            continue
        motor.append(float(state.position[0]))
        effort.append(float(state.effort[0]))
        stamps.append(t)
        has_camera = state.truth is not None and "link_position" in getattr(state.truth, "meta", {})
        if tick == skip:
            online = has_camera
        elif has_camera != online:
            return None  # the camera came or went mid-hold
        if online and (tick - skip) % every == 0:
            output.append(float(state.truth.meta["link_position"]))
    m, e = np.asarray(motor), np.asarray(effort)
    if not (np.isfinite(m).all() and np.isfinite(e).all()) or (online and (len(output) < 2 or not np.isfinite(output).all())):
        return None
    hold = {"effort_nm": float(e.mean()), "motor_rad": float(m.mean()), "motor_se_rad": float(m.std(ddof=1) / math.sqrt(m.size)),
            "motor_drift_rad": float(m[-max(1, m.size // 4):].mean() - m[:max(1, m.size // 4)].mean()),
            "t0": stamps[0], "t1": stamps[-1], "output_rad": None, "output_se_rad": None, "frames": 0}
    if online:
        o = np.asarray(output)
        hold.update(output_rad=float(o.mean()), output_se_rad=float(o.std(ddof=1) / math.sqrt(o.size)), frames=int(o.size))
    return hold


def press_staircase(hw, plan: Staircase, *, tape: list | None = None) -> dict:
    """Contact check (a slow position approach capped at the smallest step), then the torque staircase with kp = 0. Returns the holds
    and the reason it stopped early, if it did. `tape` (a list) gets every tick's (stamp, motor q, qd, effort) for an offline camera."""
    from robot_msgs.control import ServoCommand

    names = hw.joint_names
    state = hw.read()
    start = float(state.position[0])
    cap0 = plan.steps_nm[0]
    target, stalled, ticks = start, 0, 0
    step = plan.direction * plan.approach_speed_rad_s * hw.period_s
    # contact: the plan runs ahead of a blocked rotor; once it leads by more than a 10:1 rotor's 0.6 deg (10 mrad output) and the rotor
    # has stopped for 0.2 s, the stop is found. A seek that runs out of travel finds none.
    while True:
        target += step
        ticks += 1
        hw.write(ServoCommand(name=names, position=[target], velocity=[plan.direction * plan.approach_speed_rad_s], max_effort=[cap0]))
        state = hw.read()
        if tape is not None:
            tape.append((_stamp(state, len(tape) * hw.period_s), float(state.position[0]), float(state.velocity[0]),
                         float(state.effort[0])))
        lead = plan.direction * (target - float(state.position[0]))
        stalled = stalled + 1 if lead > 0.01 and abs(float(state.velocity[0])) < 0.2 * plan.approach_speed_rad_s else 0
        if stalled * hw.period_s >= 0.2:
            break
        if plan.direction * (float(state.position[0]) - start) > plan.max_travel_rad or abs(target - start) > plan.max_travel_rad + 0.05:
            hw.write(ServoCommand(name=names, position=[math.nan], max_effort=[0.0]))
            return {"holds": [], "unload": [], "reason": f"no stop within {math.degrees(plan.max_travel_rad):.1f} deg of travel"}
    contact = {"motor_rad": float(state.position[0])}

    def press(torque: float):
        position = float(hw.read().position[0])
        return ServoCommand(name=names, position=[position], velocity=[0.0], stiffness=[0.0], damping=[plan.damping_nm_s_rad],
                            feedforward_effort=[plan.direction * torque], max_effort=[max(plan.steps_nm) * 1.05])

    holds, unload = [], []
    for torque in plan.steps_nm:
        hold = _hold(hw, press(torque), plan.hold_s, plan.camera_frame_s, plan.settle_s, tape)
        if hold is None:
            hw.write(ServoCommand(name=names, position=[math.nan], max_effort=[0.0]))
            return {"holds": holds, "unload": unload, "contact": contact, "reason": "missing torque, motor or output angle"}
        holds.append({**hold, "command_nm": plan.direction * torque})
    if plan.unload:
        for torque in reversed(plan.steps_nm[:-1]):
            hold = _hold(hw, press(torque), plan.hold_s, plan.camera_frame_s, plan.settle_s, tape)
            if hold is None:
                break
            unload.append({**hold, "command_nm": plan.direction * torque})
    # release: limp
    hw.write(ServoCommand(name=names, position=[math.nan], max_effort=[0.0]))
    return {"holds": holds, "unload": unload, "contact": contact, "reason": None, "direction": plan.direction}


def attach_camera(presses: Sequence[dict], frame_wall: Sequence[float], frame_output_rad: Sequence[float], *,
                  min_frames: int = 8, hold_mean_floor_rad: float = HOLD_MEAN_SD_FLOOR_RAD, block_s: float = 2.0) -> list[dict]:
    """Fill each hold's output from an offline camera track (frame wall times, output angles in the joint frame): the frames inside the
    hold's window. Its SE is the larger of the spread of `block_s` block means (frames are correlated: std/sqrt(n) understates it) and
    the camera's hold-mean floor of record. A hold with fewer than `min_frames` frames is refused (m2w14: >= 8 frames per hold)."""
    t = np.asarray(frame_wall, dtype=float)
    q = np.asarray(frame_output_rad, dtype=float)
    out = []
    for press in presses:
        press = {**press, "holds": [dict(h) for h in press["holds"]], "unload": [dict(h) for h in press["unload"]]}
        for hold in press["holds"] + press["unload"]:
            inside = (t >= hold["t0"]) & (t <= hold["t1"]) & np.isfinite(q)
            if inside.sum() < min_frames:
                press["reason"] = press["reason"] or f"a hold at {hold['command_nm']:+.2f} N.m has {int(inside.sum())} camera frames (< {min_frames})"
                continue
            values, stamps = q[inside], t[inside]
            blocks = np.floor((stamps - stamps[0]) / block_s)
            means = np.array([values[blocks == b].mean() for b in np.unique(blocks)])
            white_se = float(values.std(ddof=1) / math.sqrt(values.size))
            block_se = float(means.std(ddof=1) / math.sqrt(means.size)) if means.size >= 2 else white_se
            hold.update(output_rad=float(values.mean()), output_se_rad=float(max(block_se, hold_mean_floor_rad)), frames=int(values.size),
                        output_se_white_rad=white_se)
        out.append(press)
    return out


def _wrap(angle_rad):
    return (np.asarray(angle_rad, dtype=float) + math.pi) % (2.0 * math.pi) - math.pi


def camera_output(rows: Sequence[dict]) -> dict | None:
    """tools/camera_track.py rows (``wall``, ``strip_deg``: the tag's in-image angle, wrapped; ``q_rad``, ``qd_rad_s``: the encoder at that
    frame) -> every frame's output angle in the joint frame. Circular-safe (2026-12-12: a 344 deg seek wraps the tag angle, and a plain
    polyfit then gave no gain for either sign): the sign is the one whose camera-minus-encoder difference stays together on the circle,
    each frame is unwrapped against the encoder, and only then is the gain fitted on the frames taken while the joint MOVED (the seek).
    None unless >= 20 moving frames span >= 5 deg and the gain is a plausible +-(0.8..1.2) (WHY: draft; S3's camera gains of record are
    0.968 and 0.990)."""
    if not rows:
        return None
    cam = np.radians([float(r["strip_deg"]) for r in rows])
    q = np.asarray([float(r["q_rad"]) for r in rows])
    qd = np.asarray([float(r.get("qd_rad_s", 0.0)) for r in rows])
    moving = np.abs(qd) > 0.05
    if moving.sum() < 20 or np.ptp(q[moving]) < math.radians(5.0):
        return None
    spread = {}
    for sign in (1, -1):
        diff = np.exp(1j * (cam[moving] - sign * q[moving]))
        spread[sign] = 1.0 - abs(diff.mean())  # 0 = the difference is one constant
    sign = min(spread, key=spread.get)
    offset = float(np.angle(np.mean(np.exp(1j * (cam[moving] - sign * q[moving])))))
    unwrapped = sign * q + offset + _wrap(cam - sign * q - offset)
    gain, intercept = np.polyfit(q[moving], unwrapped[moving], 1)
    if not 0.8 <= abs(gain) <= 1.2 or np.sign(gain) != sign:
        return None
    return {"wall": [float(r["wall"]) for r in rows], "output_rad": list((unwrapped - intercept) / gain),
            "deg_per_rad": float(np.degrees(gain)), "sign_spread": spread}


def judge_track(presses: Sequence[dict], rows: Sequence[dict], **judge_options) -> dict:
    """The offline judge the real run uses: camera rows -> joint-frame output -> attached to the holds -> the verdict."""
    camera = camera_output(rows)
    if camera is None:
        return {**fit_hardstop_k([], [], []), "reason": "no plausible camera gain from the seek's moving frames"}
    verdict = judge(attach_camera(presses, camera["wall"], camera["output_rad"]), **judge_options)
    verdict["camera_deg_per_rad"] = camera["deg_per_rad"]
    return verdict


def hysteresis(holds: Sequence[dict], unload: Sequence[dict]) -> dict:
    """Twist difference between the loading and unloading legs at the same torque: 2 x friction / k in the sliding band, larger while the
    rotor sticks. Reported in output rad (and its torque equivalent at the loading leg's slope), never fitted."""
    loading = {round(h["command_nm"], 6): h["motor_rad"] - h["output_rad"] for h in holds}
    pairs = [(h["command_nm"], loading[round(h["command_nm"], 6)] - (h["motor_rad"] - h["output_rad"])) for h in unload
             if round(h["command_nm"], 6) in loading]
    return {"pairs": [{"torque_nm": t, "twist_gap_rad": g} for t, g in pairs],
            "max_twist_gap_rad": None if not pairs else max(abs(g) for _, g in pairs)}


def judge(presses: Sequence[dict], *, torque_scale_rel_ci95: float = 0.0, torque_scale_source: str | None = None) -> dict:
    """The loading holds of every press, fitted together (one flank per press direction)."""
    holds = [h for p in presses for h in p["holds"]]
    reasons = [p["reason"] for p in presses if p["reason"]]
    if not reasons and any(h["output_rad"] is None for h in holds):
        reasons = ["no camera on the output: attach the offline track first (attach_camera)"]
    if reasons:
        return {**fit_hardstop_k([], [], []), "reason": reasons[0], "presses": list(presses)}
    fit = fit_hardstop_k([h["effort_nm"] for h in holds], [h["motor_rad"] for h in holds], [h["output_rad"] for h in holds],
                         output_se=[h["output_se_rad"] for h in holds], motor_se=[h["motor_se_rad"] for h in holds],
                         torque_scale_rel_ci95=torque_scale_rel_ci95, torque_scale_source=torque_scale_source)
    fit["hysteresis"] = [hysteresis(p["holds"], p["unload"]) for p in presses]
    return {**fit, "presses": list(presses)}


# ------------------------------------------------------------------------------------------------------------------ the rack twin
def with_output_stop(xml: str, joint: str, gap_joint: str, stops_rad: tuple[float | None, float | None], *, stiffness_nm_rad: float,
                     effective_inertia_kg_m2: float, physics_dt_s: float) -> str:
    """`xml` (a backlash rack twin scene) with a stop on the OUTPUT angle (motor + gap hinges, what the camera sees): a limited fixed
    tendon whose solreflimit is gear_backlash's own static-stiffness calibration for `stiffness_nm_rad`.

    WHY a tendon and not with_stops (mujoco.py): with_stops limits the motor hinge, so the gear would sit OUTSIDE the stop's load path
    and a press would read the stop alone; the real stop holds the link, and the gear winds up between it and the rotor."""
    from xml.etree import ElementTree

    from gear_backlash.mjcf import TUNED_IMPEDANCE, solref_for_stiffness

    lower, upper = stops_rad
    lower = -1.0e4 if lower is None else float(lower)
    upper = 1.0e4 if upper is None else float(upper)
    if not lower < upper:
        raise ValueError(f"stops must satisfy lower < upper, got {stops_rad}")
    root = ElementTree.fromstring(xml)
    names = {e.get("name") for e in root.iter("joint")}
    if joint not in names or gap_joint not in names:
        raise ValueError(f"the scene needs hinges {joint!r} and {gap_joint!r}")
    tendons = root.find("tendon")
    if tendons is None:
        tendons = ElementTree.SubElement(root, "tendon")
    timeconst, ratio = solref_for_stiffness(stiffness_nm_rad, effective_inertia_kg_m2, physics_dt_s)
    d = TUNED_IMPEDANCE
    fixed = ElementTree.SubElement(tendons, "fixed", name=f"{joint}__output_stop", limited="true", range=f"{lower!r} {upper!r}",
                                   solreflimit=f"{timeconst!r} {ratio!r}", solimplimit=f"{d!r} {d!r} 0.001 0.5 2")
    ElementTree.SubElement(fixed, "joint", joint=joint, coef="1")
    ElementTree.SubElement(fixed, "joint", joint=gap_joint, coef="1")
    return ElementTree.tostring(root, encoding="unicode")


def hardstop_twin(can_id: int, twin, *, stops_rad: tuple[float | None, float | None] | None, stop_stiffness_nm_rad: float | None,
                  initial_rad: float, scene_dir: Path, pid=None, cap_nm: float = 4.2):
    """(MujocoConfig, parameters) for station `can_id`'s twin `twin` (a backlash twin: backlash_rad set) with the output stop planted."""
    from bam_rack_twin import twin as rack
    from bam_rack_twin.stations import LIVE_RECORD_PATH, load_stations
    from gear_backlash.wrap import GAP_SUFFIX

    from .mujoco import MujocoConfig

    if twin.backlash_rad is None:
        raise ValueError("hardstop_twin needs a backlash twin (the gear is the spring under test)")
    if pid is None:
        pid = next(unit for unit in load_stations(LIVE_RECORD_PATH) if unit.can_id == can_id).output_pid()
    joint = f"can{can_id}_hinge"
    dt = float(rack.physics_dt_for(twin, pid))
    xml = rack.backlash_hinge_xml(joint, twin, dt)
    tag = "free"
    if stops_rad is not None:
        link = (1.0 - float(twin.rotor_inertia_fraction)) * float(twin.armature_kg_m2)
        xml = with_output_stop(xml, joint, joint + GAP_SUFFIX, stops_rad, stiffness_nm_rad=float(stop_stiffness_nm_rad),
                               effective_inertia_kg_m2=link, physics_dt_s=dt)
        tag = f"stop{abs(hash((stops_rad, stop_stiffness_nm_rad))) % 10**8}"
    scene_dir = Path(scene_dir)
    scene_dir.mkdir(parents=True, exist_ok=True)
    scene = scene_dir / f"{joint}__{twin.digest()}__{tag}__dt{round(dt * 1e7)}.xml"
    scene.write_text(xml, encoding="utf-8")
    # WHY integral off: with kp = 0 a press is pure torque; a wound-up integrator would add its own torque to the step
    return MujocoConfig(pid=pid, initial_rad=initial_rad, cap_nm=cap_nm, integral_scale=0.0, scene=str(scene), physics_dt_s=dt), twin


def run_press(config, twin, joint: str, plan: Staircase, *, wrap=None) -> dict:
    """One press on the twin; `wrap(hw)` may put a camera / encoder noise model between the routine and the plant."""
    from robot_msgs.control import HardwareInterface, JointTable, Servo
    from robot_msgs.robot import RobotConfig

    can = int(joint.removeprefix("can").removesuffix("_hinge"))
    robot = RobotConfig.for_hardware(joint, JointTable(bus="sim", joints={joint: Servo(can_id=can)}), {"sim": "none"})
    with HardwareInterface.from_robot_description(None, config, config=robot, parameters=twin) as hw:
        return press_staircase(hw if wrap is None else wrap(hw), plan)


# ------------------------------------------------------------------------------------------------------------------ command line
# The rack stations this routine knows: CAN 13 (shoulder_hardstop) is the JMC60 stop plate on a StepperOnline AD60-G10-D14 10:1 (the
# CAD export a7b1095's revolute_6 counterpart; the rack record says "StepperOnline 10:1 (camera-proven)"), the same gearbox MODEL as CAN
# 11's pendulum, with real stops at -344.016 deg and 0 deg (cad2robot hardstops.json). CAN 11 / CAN 15 have no stop inside their
# envelopes, so they are not listed (a clamp fixture would be a hardware change).
STATIONS = {13: {"joint": "shoulder_hardstop", "adapter": "272813EF", "camera": "218622276036", "tag": 6, "stops_rad": (-6.004219, 0.0),
                 "gearbox": "stepperonline-ad60-g10-d14"}}
# The board torque's scale of record (Kt: moteus reports current x 8.27 / Kv x ratio). WHY 7 % and this source (2026-12-12, lane m2w15):
# no T6 drive-gain pass and no S9/thermal Kt fit exists for these JMC60 drives; the evidence is CAN 11's gravity torque against its CAD
# moment (one_dof_arm 1.99 kg x 9.81 x 0.217 m = 4.24 N.m): the rack's staircase holds read 3.99 (+-1 rad) and 4.14-4.28 (five +-0.5 rad),
# the frozen twin can11-k800a 4.122 (sim2real pendulum_acceptance _can11 sources "gravity_nm"), i.e. -5.9 % .. +0.9 % of CAD, and the six
# real slow calibrations spread 7.1 % in gravity (sim2real m2w5 d174b42, PEP 0004 draft). The CAD mass is unweighed, so this bounds the
# torque scale only as well as the CAD does. CAN 13 is the same motor model (Kv 116.4 vs 112.98) with no unit evidence of its own.
KT_REL_CI95 = 0.07
KT_SOURCE = ("CAN 11 gravity torque vs CAD moment: holds 3.99 / 4.14-4.28 N.m, twin k800a 4.122, CAD 4.24 (-5.9 %..+0.9 %); six slow "
             "calibrations spread 7.1 % (m2w5 d174b42). Model-level for CAN 13, not unit; a T6 known-mass check would replace it.")
SEEK_SPEED_RAD_S = 0.1  # WHY: draft, a third of HomeHardstops' 0.3 rad/s for this station: slow before fast


class NoisyCamera:
    """Sim only: the rack D405's per-frame scatter (0.05 deg, m2w12) on the output and an encoder scatter on the motor."""

    def __init__(self, hw, seed: int, camera_sigma_rad: float = math.radians(0.05), encoder_sigma_rad: float = 2.0e-5):
        from types import SimpleNamespace

        self._ns, self.hw, self.rng = SimpleNamespace, hw, np.random.default_rng(seed)
        self.camera_sigma_rad, self.encoder_sigma_rad = camera_sigma_rad, encoder_sigma_rad
        self.joint_names, self.period_s = hw.joint_names, hw.period_s

    def write(self, command):
        self.hw.write(command)

    def read(self):
        state = self.hw.read()
        meta = dict(state.truth.meta)
        meta["link_position"] += self.rng.normal(0.0, self.camera_sigma_rad)
        position = np.asarray(state.position, dtype=float) + self.rng.normal(0.0, self.encoder_sigma_rad, size=len(state.position))
        return self._ns(position=position, velocity=state.velocity, effort=state.effort, header=state.header,
                        truth=self._ns(meta=meta, position=state.truth.position))


def _seek(hw, joint: str, direction: int, effort_nm: float, travel_rad: float, *, speed_rad_s: float = SEEK_SPEED_RAD_S,
          tape: list | None = None, clock=None) -> dict:
    """The stock seek (robot_msgs find_hardstop: what robot_skills' HomeHardstops plays) at the smallest step's torque. `tape` gets every
    tick's (stamp, q, qd, effort): the seek is where the camera's sign is fitted, so it must be inside a taped run (camera_track keeps
    only frames inside one). `clock(state)` stamps a tick (default: its header stamp; the real board: host wall time)."""
    from robot_msgs.control import JointCommandSequence, run_sequence
    from robot_msgs.control.helpers import find_hardstop, step

    sequence = JointCommandSequence(name=f"{joint}: seek {direction:+d}", steps=[
        step("seek", find_hardstop(joint, direction, speed_rad_s, effort_nm, travel_rad))])

    def on_tick(_tick, state):
        if tape is not None:
            stamp = clock(state) if clock is not None else _stamp(state, len(tape) * hw.period_s)
            tape.append((stamp, float(state.position[0]), float(state.velocity[0]), float(state.effort[0])))

    run = run_sequence(hw, sequence, on_tick=on_tick)
    return {"status": run.status, "reason": getattr(run.result, "reason", None), "end_motor_rad": float(hw.read().position[0])}


class _EncoderOnly:
    """Sim only: the twin as the real board looks to the routine: no online camera (truth stripped), an encoder scatter, a session clock
    offset; the hidden output angle is kept in `truth_tape` for the synthetic camera."""

    def __init__(self, hw, seed: int, t0: float, truth_tape: list, encoder_sigma_rad: float = 2.0e-5):
        from types import SimpleNamespace

        self._ns, self.hw, self.rng, self.t0, self.truth_tape = SimpleNamespace, hw, np.random.default_rng(seed), t0, truth_tape
        self.encoder_sigma_rad = encoder_sigma_rad
        self.joint_names, self.period_s = hw.joint_names, hw.period_s

    def write(self, command, defines=None):
        self.hw.write(command) if defines is None else self.hw.write(command, defines)

    def __getattr__(self, name):  # anything else run_sequence asks of a HardwareInterface (sim only)
        return getattr(self.hw, name)

    def read(self):
        state = self.hw.read()
        stamp = self.t0 + float(state.header.stamp)
        self.truth_tape.append((stamp, float(state.truth.meta["link_position"])))
        position = np.asarray(state.position, dtype=float) + self.rng.normal(0.0, self.encoder_sigma_rad, size=len(state.position))
        from robot_msgs.std import Header

        return dataclasses.replace(state, position=position, truth=None, header=Header(stamp=stamp))


def synthetic_frames(truth_tape: Sequence[tuple[float, float]], holds: Sequence[dict], *, sign: int, offset_deg: float, seed: int,
                     fps: float = 30.0, frame_sigma_deg: float = 0.05) -> tuple[np.ndarray, np.ndarray]:
    """Sim only: the D405's tag angle at `fps` from the twin's hidden output angle: `sign` and `offset_deg` (the camera's mounting), the
    ARCHIVED per-hold offsets (CAN13_HOLD_MEAN_RESIDUALS_DEG, drawn per hold: the correlated part white noise leaves out) plus a per-frame
    scatter, wrapped to (-180, 180] like any angle read from an image."""
    t, link = (np.asarray(v, dtype=float) for v in zip(*truth_tape))
    order = np.argsort(t)
    t, link = t[order], link[order]
    rng = np.random.default_rng(seed)
    wall = np.arange(t[0], t[-1], 1.0 / fps)
    deg = sign * np.degrees(np.interp(wall, t, link)) + offset_deg + rng.normal(0.0, frame_sigma_deg, wall.size)
    for hold in holds:
        deg[(wall >= hold["t0"]) & (wall <= hold["t1"])] += rng.choice(CAN13_HOLD_MEAN_RESIDUALS_DEG)
    return wall, (deg + 180.0) % 360.0 - 180.0


def _camera_track_module():
    """tools/camera_track.py of THIS tree (its git-archive pin in the bundle), imported by path: it is a script, not a package."""
    import importlib.util

    path = Path(__file__).resolve().parents[3] / "tools" / "camera_track.py"
    spec = importlib.util.spec_from_file_location("camera_track_for_hardstop", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def track_session(session: Path, serial: str, can_id: int, tag: int, frames: tuple[np.ndarray, np.ndarray] | None = None) -> dict:
    """tools/camera_track.py's own main over a recorded session -> its track JSON. `frames` (sim only): (wall, wrapped deg) the twin's
    camera saw, served in place of the image reader (tag_angles), wrapped about their circular mean as tag_angles wraps them."""
    import json
    import sys

    module = _camera_track_module()
    if frames is not None:
        wall_f, deg_f = frames

        def tag_angles(_video, wall, _step, _tag):
            keep = np.isin(np.round(wall, 6), np.round(wall_f, 6))
            rad = np.radians(deg_f[np.isin(np.round(wall_f, 6), np.round(wall[keep], 6))])
            mean = float(np.angle(np.mean(np.exp(1j * rad))))
            wrapped = np.degrees(mean + np.angle(np.exp(1j * (rad - mean))))
            return [(float(w), float(a), 1) for w, a in zip(wall[keep], wrapped)]

        module.tag_angles = tag_angles
    out = session / "track.json"
    argv = sys.argv
    try:
        sys.argv = ["camera_track.py", str(session), str(out), "--serial", serial, "--can-id", str(can_id), "--tag", str(tag)]
        module.main()
    finally:
        sys.argv = argv
    return json.loads(out.read_text())


def rehearse(out_dir: Path, *, seed: int, hold_s: float, settle_s: float, camera_sign: int = 1, camera_offset_deg: float = 37.0,
             seek_speed_rad_s: float = SEEK_SPEED_RAD_S, hidden: dict | None = None) -> dict:
    """A blind twin rehearsal of the real submission on CAN 13, end to end through the REAL path's files: a hidden gear and stop (drawn
    from `seed` unless given; written to hidden.json, never read by the judge), per flank the taped seek, the contact check and the
    staircase, saved as the run tapes camera_track reads (runs/sNN_can13_press<+|->.npz) with a synthetic D405 (cameras/), tracked by
    tools/camera_track.py, judged offline. The upper stop first, then the full 344 deg seek to the lower one (the tag angle wraps)."""
    import json

    from bam_rack_twin.schedule import record_twin
    from robot_msgs.control import HardwareInterface, JointTable, Servo
    from robot_msgs.robot import RobotConfig

    station = STATIONS[13]
    rng = np.random.default_rng(seed)
    if hidden is None:
        hidden = {"gear_stiffness_nm_rad": float(rng.uniform(1500.0, 8000.0)), "backlash_rad": float(rng.uniform(0.0005, 0.0015)),
                  "stop_stiffness_x_gear": float(rng.uniform(20.0, 40.0))}
    hidden = {**hidden, "seed": seed, "camera_sign": camera_sign, "camera_offset_deg": camera_offset_deg}
    hidden["stop_stiffness_nm_rad"] = hidden["gear_stiffness_nm_rad"] * hidden["stop_stiffness_x_gear"]
    _, record = record_twin(13)
    twin = dataclasses.replace(record, backlash_rad=hidden["backlash_rad"], gear_stiffness_nm_rad=hidden["gear_stiffness_nm_rad"],
                               rotor_inertia_fraction=0.5, output_friction_fraction=0.0)  # the record's LuGre, on the rotor
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "hidden.json").write_text(json.dumps(hidden, indent=1) + "\n")
    (out_dir / "runs").mkdir(exist_ok=True)
    (out_dir / "cameras").mkdir(exist_ok=True)
    joint = "can13_hinge"
    robot = RobotConfig.for_hardware(joint, JointTable(bus="sim", joints={joint: Servo(can_id=13)}), {"sim": "none"})
    lower, upper = station["stops_rad"]
    presses, seeks, truth_tape, position = [], [], [], -0.3  # the twin starts 17 deg below the upper stop
    for index, direction in enumerate((1, -1), start=1):
        plan = Staircase(direction=direction, hold_s=hold_s, settle_s=settle_s)
        config, parameters = hardstop_twin(13, twin, stops_rad=(lower, upper), stop_stiffness_nm_rad=hidden["stop_stiffness_nm_rad"],
                                           initial_rad=position, scene_dir=out_dir / "scenes")
        tape: list = []
        t0 = 1.0e4 * index  # each board session's clock starts at 0; the recording's wall clock runs on
        with HardwareInterface.from_robot_description(None, config, config=robot, parameters=parameters) as hw:
            board = _EncoderOnly(hw, seed + index, t0, truth_tape)
            seek = _seek(board, joint, direction, plan.steps_nm[0], 6.6, speed_rad_s=seek_speed_rad_s, tape=tape)
            seeks.append(seek)
            press = press_staircase(board, plan, tape=tape) if seek["status"] == "done" else {
                "holds": [], "unload": [], "reason": f"seek {direction:+d}: {seek['status']} {seek['reason']}"}
            presses.append(press)
            position = float(hw.read().truth.position[0])
        t = np.asarray(tape, dtype=float).reshape(-1, 4)
        np.savez(out_dir / "runs" / f"s{index:02d}_can13_press{'+' if direction > 0 else '-'}.npz", wall=t[:, 0], q=t[:, 1], qd=t[:, 2],
                 effort=t[:, 3])
    wall, deg = synthetic_frames(truth_tape, [h for p in presses for h in p["holds"] + p["unload"]], sign=camera_sign,
                                 offset_deg=camera_offset_deg, seed=seed + 7)
    np.savez(out_dir / "cameras" / f"cam_{station['camera']}.stamps.npz", wall=wall)
    (out_dir / "cameras" / f"cam_{station['camera']}.mp4").write_bytes(b"")  # the twin has no pixels; its frames are served directly
    track = track_session(out_dir, station["camera"], 13, station["tag"], frames=(wall, deg))
    verdict = judge_track(presses, track["rows"], torque_scale_rel_ci95=KT_REL_CI95, torque_scale_source=KT_SOURCE)
    verdict["seeks"] = seeks
    (out_dir / "verdict.json").write_text(json.dumps(verdict, indent=1, default=float) + "\n")
    return verdict


def main(argv: Sequence[str] | None = None) -> int:
    import argparse
    import json

    parser = argparse.ArgumentParser(description="gear stiffness from a torque staircase against a stop (sim2real hardstop_stiffness)")
    sub = parser.add_subparsers(dest="verb", required=True)
    r = sub.add_parser("rehearse", help="blind twin rehearsal on CAN 13 (no device)")
    r.add_argument("--out", type=Path, required=True)
    r.add_argument("--seed", type=int, default=20261212)
    # WHY 20 s / 1 s: the real plan's holds, and the synthetic camera runs at the real recorder's 30 frames/s
    r.add_argument("--hold-s", type=float, default=20.0)
    r.add_argument("--settle-s", type=float, default=1.0)
    r.add_argument("--camera-sign", type=int, choices=(1, -1), default=1)
    j = sub.add_parser("judge", help="real: press JSONs + the offline camera track (tools/camera_track.py --tag) -> verdict")
    j.add_argument("--press", type=Path, action="append", required=True)
    j.add_argument("--track", type=Path, required=True)
    j.add_argument("--out", type=Path, required=True)
    args = parser.parse_args(argv)
    if args.verb == "rehearse":
        verdict = rehearse(args.out, seed=args.seed, hold_s=args.hold_s, settle_s=args.settle_s, camera_sign=args.camera_sign)
        hidden = json.loads((args.out / "hidden.json").read_text())
        k = hidden["gear_stiffness_nm_rad"]
        summary = {"measured": verdict["stiffness_measured"], "k_nm_rad": verdict["stiffness_nm_rad"], "ci95": verdict["stiffness_ci95_nm_rad"],
                   "hidden_k_nm_rad": k, "reason": verdict["reason"], "soft_stop": verdict["soft_stop"],
                   "stop_share_ci95_high": verdict["stop_share_ci95_high"],
                   "hidden_in_ci": bool(verdict["stiffness_measured"] and verdict["stiffness_ci95_nm_rad"][0] <= k <= verdict["stiffness_ci95_nm_rad"][1])}
        (args.out / "summary.json").write_text(json.dumps(summary, indent=1) + "\n")
        # the rehearsal passes unless the verdict CLAIMS a k whose CI misses the hidden one: an honest refusal is a pass
        summary["false_claim"] = bool(verdict["stiffness_measured"] and not summary["hidden_in_ci"])
        (args.out / "summary.json").write_text(json.dumps(summary, indent=1) + "\n")
        print(json.dumps(summary))
        return 1 if summary["false_claim"] else 0
    presses = [json.loads(path.read_text()) for path in args.press]
    track = json.loads(args.track.read_text())
    rows = track["rows"]
    verdict = judge_track(presses, rows, torque_scale_rel_ci95=KT_REL_CI95, torque_scale_source=KT_SOURCE)
    args.out.write_text(json.dumps(verdict, indent=1, default=float) + "\n")
    print(json.dumps({key: verdict.get(key) for key in ("stiffness_measured", "stiffness_nm_rad", "stiffness_ci95_nm_rad", "soft_stop",
                                                        "stop_share_ci95_high", "reason")}))
    return 0 if verdict["stiffness_measured"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
