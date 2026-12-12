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
  - the camera's output slope is resolved as a soft stop (share of the motor's travel > STOP_SHARE_MAX): flagged ``soft_stop``, not
    measured; the camera-corrected gear stiffness is still reported (``stiffness_camera_corrected_nm_rad``), never folded into k;
  - the camera cannot bound the stop's share under STOP_SHARE_MAX: not measured ("stop compliance not bounded by the camera");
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
                   output_se: Sequence[float] | None = None, motor_se: Sequence[float] | None = None) -> dict:
    """Loading-leg holds pressed against one or two stops: signed motor torque (N.m), motor encoder and camera output angles (rad, the
    joint's output frame). The flank is the torque's sign. Returns the gear stiffness with a 95 % CI, the stop's share, and why not."""
    tau = np.asarray(torques, dtype=float)
    motor = np.asarray(motor, dtype=float)
    out = np.asarray(output, dtype=float)
    out_se = np.zeros_like(out) if output_se is None else np.asarray(output_se, dtype=float)
    mot_se = np.zeros_like(motor) if motor_se is None else np.asarray(motor_se, dtype=float)
    result = {"stiffness_measured": False, "stiffness_nm_rad": None, "stiffness_ci95_nm_rad": None, "soft_stop": None,
              "stop_share": None, "stop_share_ci95_high": None, "stop_stiffness_nm_rad": None, "contact_travel_rad": None,
              "stiffness_camera_corrected_nm_rad": None, "stiffness_camera_corrected_ci95_nm_rad": None,
              "series_stiffness_nm_rad": None, "stiffness_bound": None, "gap_rad": None, "flanks": {}, "reason": None}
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
    if c_motor <= 0:
        return {**result, "reason": "the motor did not wind up into the stop (motor travel per N.m <= 0)"}
    share, share_high = c_out / c_motor, (c_out + h_out) / c_motor
    result.update(stop_share=share, stop_share_ci95_high=share_high, series_stiffness_nm_rad=1.0 / c_motor,
                  stop_stiffness_nm_rad=None if c_out <= 0 else 1.0 / c_out)
    if compliance - half > 0:
        result.update(stiffness_camera_corrected_nm_rad=1.0 / compliance,
                      stiffness_camera_corrected_ci95_nm_rad=[1.0 / (compliance + half), 1.0 / (compliance - half)])
    if share > STOP_SHARE_MAX:
        return {**result, "soft_stop": True,
                "reason": f"soft stop: the output moved {share:.0%} as far as the motor per N.m (> {STOP_SHARE_MAX:.0%}); the encoder saw "
                          "the gear and the stop in series"}
    if share_high > STOP_SHARE_MAX:
        return {**result, "soft_stop": None,
                "reason": f"stop compliance not bounded by the camera: up to {share_high:.0%} of the motor's travel (> {STOP_SHARE_MAX:.0%})"}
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
            "stiffness_ci95_nm_rad": [1.0 / high_c, 1.0 / low_c], "stiffness_bound": "motor" if bounded < compliance else "camera"}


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
    # WHY 20 s: the camera bounds the stop through the mean of a hold's frames. At the rack D405's 7.5 frames/s and 0.05 deg per frame
    # (m2w12: acceptance_laned tracks' median spacing and still scatter), 19 s of frames is ~0.004 deg (73 urad) per hold, which bounds
    # the stop's share of a k ~ 5000-6000 N.m/rad gear near STOP_SHARE_MAX over 7 steps and two flanks; shorter holds leave it unbounded.
    hold_s: float = 20.0
    settle_s: float = 1.0  # the start of each hold, not averaged
    camera_frame_s: float = 0.133
    damping_nm_s_rad: float = 0.5
    unload: bool = True  # the unloading leg (friction hysteresis, reported, never fitted)

    def __post_init__(self) -> None:
        if self.direction not in (1, -1):
            raise ValueError("direction is +1 or -1")
        if not self.steps_nm or any(b <= a for a, b in zip(self.steps_nm, self.steps_nm[1:])) or self.steps_nm[0] <= 0:
            raise ValueError("steps_nm must be positive and rising (slow before fast)")


def _hold(hw, command, hold_s: float, frame_s: float, settle_s: float) -> dict | None:
    """Hold `command`; after `settle_s`, motor samples every tick and output samples once per camera frame."""
    ticks = max(4, round(hold_s / hw.period_s))
    every = max(1, round(frame_s / hw.period_s))
    skip = min(ticks // 2, round(settle_s / hw.period_s))
    motor, output, effort = [], [], []
    for tick in range(ticks):
        hw.write(command)
        state = hw.read()
        if tick < skip:
            continue
        if (state.truth is None or "link_position" not in state.truth.meta or state.effort is None or state.position is None
                or len(state.effort) != 1 or len(state.position) != 1):
            return None
        motor.append(float(state.position[0]))
        effort.append(float(state.effort[0]))
        if (tick - skip) % every == 0:
            output.append(float(state.truth.meta["link_position"]))
    sample = np.asarray(motor), np.asarray(output), np.asarray(effort)
    if not all(np.isfinite(s).all() for s in sample) or len(output) < 2:
        return None
    m, o, e = sample
    return {"effort_nm": float(e.mean()), "motor_rad": float(m.mean()), "output_rad": float(o.mean()),
            "motor_se_rad": float(m.std(ddof=1) / math.sqrt(m.size)), "output_se_rad": float(o.std(ddof=1) / math.sqrt(o.size)),
            "motor_drift_rad": float(m[-max(1, m.size // 4):].mean() - m[:max(1, m.size // 4)].mean()), "frames": int(o.size)}


def press_staircase(hw, plan: Staircase) -> dict:
    """Contact check (a slow position approach capped at the smallest step), then the torque staircase with kp = 0. Returns the holds
    and the reason it stopped early, if it did."""
    from robot_msgs.control import ServoCommand

    names = hw.joint_names
    state = hw.read()
    if state.truth is None or "link_position" not in state.truth.meta:
        return {"holds": [], "unload": [], "reason": "no output (camera) observation"}
    start = float(state.position[0])
    cap0 = plan.steps_nm[0]
    target, travelled, stalled = start, 0.0, 0
    step = plan.direction * plan.approach_speed_rad_s * hw.period_s
    # contact: the plan runs ahead of a blocked rotor; once it leads by more than a 10:1 rotor's 0.6 deg (10 mrad output) and the rotor
    # has stopped for 0.2 s, the stop is found. A seek that runs out of travel finds none.
    while True:
        target += step
        hw.write(ServoCommand(name=names, position=[target], velocity=[plan.direction * plan.approach_speed_rad_s], max_effort=[cap0]))
        state = hw.read()
        lead = plan.direction * (target - float(state.position[0]))
        stalled = stalled + 1 if lead > 0.01 and abs(float(state.velocity[0])) < 0.2 * plan.approach_speed_rad_s else 0
        if stalled * hw.period_s >= 0.2:
            break
        if plan.direction * (float(state.position[0]) - start) > plan.max_travel_rad or abs(target - start) > plan.max_travel_rad + 0.05:
            return {"holds": [], "unload": [], "reason": f"no stop within {math.degrees(plan.max_travel_rad):.1f} deg of travel"}
    contact = {"motor_rad": float(state.position[0]), "output_rad": float(state.truth.meta["link_position"])}

    def press(torque: float):
        position = float(hw.read().position[0])
        return ServoCommand(name=names, position=[position], velocity=[0.0], stiffness=[0.0], damping=[plan.damping_nm_s_rad],
                            feedforward_effort=[plan.direction * torque], max_effort=[max(plan.steps_nm) * 1.05])

    holds, unload = [], []
    for torque in plan.steps_nm:
        hold = _hold(hw, press(torque), plan.hold_s, plan.camera_frame_s, plan.settle_s)
        if hold is None:
            return {"holds": holds, "unload": unload, "contact": contact, "reason": "missing torque, motor or output angle"}
        holds.append({**hold, "command_nm": plan.direction * torque})
    if plan.unload:
        for torque in reversed(plan.steps_nm[:-1]):
            hold = _hold(hw, press(torque), plan.hold_s, plan.camera_frame_s, plan.settle_s)
            if hold is None:
                break
            unload.append({**hold, "command_nm": plan.direction * torque})
    # release: limp
    hw.write(ServoCommand(name=names, position=[math.nan], max_effort=[0.0]))
    return {"holds": holds, "unload": unload, "contact": contact, "reason": None}


def hysteresis(holds: Sequence[dict], unload: Sequence[dict]) -> dict:
    """Twist difference between the loading and unloading legs at the same torque: 2 x friction / k in the sliding band, larger while the
    rotor sticks. Reported in output rad (and its torque equivalent at the loading leg's slope), never fitted."""
    loading = {round(h["command_nm"], 6): h["motor_rad"] - h["output_rad"] for h in holds}
    pairs = [(h["command_nm"], loading[round(h["command_nm"], 6)] - (h["motor_rad"] - h["output_rad"])) for h in unload
             if round(h["command_nm"], 6) in loading]
    return {"pairs": [{"torque_nm": t, "twist_gap_rad": g} for t, g in pairs],
            "max_twist_gap_rad": None if not pairs else max(abs(g) for _, g in pairs)}


def judge(presses: Sequence[dict]) -> dict:
    """The loading holds of every press, fitted together (one flank per press direction)."""
    holds = [h for p in presses for h in p["holds"]]
    reasons = [p["reason"] for p in presses if p["reason"]]
    if reasons:
        return {**fit_hardstop_k([], [], []), "reason": reasons[0], "presses": list(presses)}
    fit = fit_hardstop_k([h["effort_nm"] for h in holds], [h["motor_rad"] for h in holds], [h["output_rad"] for h in holds],
                         output_se=[h["output_se_rad"] for h in holds], motor_se=[h["motor_se_rad"] for h in holds])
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
