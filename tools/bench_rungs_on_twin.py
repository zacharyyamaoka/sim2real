"""robot_controllers' bring-up rungs (B1.PendulumHold, B2.PendulumAToB), unchanged, on a rack-twin variant through the HardwareInterface.

    RC_SRC=<robot_controllers checkout>/src env -u VIRTUAL_ENV MUJOCO_GL=egl PYTHONPATH=/home/bam/sim2real/src:/home/bam/dataclass_values/src \
        /home/bam/bam_ws/src/dev/bam_rack_twin/.venv/bin/python /home/bam/sim2real/tools/bench_rungs_on_twin.py OUT.json [candidate ...]

WHY a harness here and not a plant in robot_controllers: the rungs run on robot_controllers' own PendulumPlant (MuJoCo + its board
model, no bam_rack_twin), which cannot reach a bam_rack_twin variant. The rungs' controllers, gains, feed-forward, poses, moves and
gates are taken from robot_controllers as they are (imported, not copied); only the plant changes: sim2real's MuJoCo HardwareInterface
on `pendulum_gain_ladder.candidate_twin(name)`, read and written every 10 ms (no host jitter, no 5.5 ms latch: the twin's own 2 ms).
The board holds the rungs' PD (700 / 17.2) as its own gains, so a PLL twin's correction uses the gains the commands send.
Differences from the bench, stated: 100 Hz samples (the bench reads its gates on 4 kHz samples), the twin's own truth (G 4.66 N.m, not
the bench's 4.42), the A-to-B rung's "calibrated" feed-forward is this twin's values. Device-free.
"""

from __future__ import annotations

import json
import math
import os
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, os.environ["RC_SRC"])
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

PERIOD_S = 0.01
GRAVITY = 9.80665


def run(controller_at, duration_s: float, start_q: float, twin, cap_nm: float, kp: float, kd: float) -> dict:
    from robot_msgs.control import HardwareInterface, ServoCommand
    from robot_msgs.sensor import JointState

    from sim2real.hardware import pendulum
    from sim2real.hardware.mujoco import MujocoConfig
    from sim2real.hardware.pendulum_gain_ladder import _pid

    from robot_controllers.bench.pendulum import PENDULUM_JOINTS

    # the board frame is robot_controllers' (bottom at BOTTOM_RAD): physical = board + (twin bottom - BOTTOM_RAD)
    from robot_controllers.bench.pendulum import BOTTOM_RAD

    config = MujocoConfig(period_s=PERIOD_S, initial_rad=start_q, frame_offset_rad=float(twin.gravity_bottom_rad) - BOTTOM_RAD,
                          integral_scale=0.0, watchdog_s=0.5, pid=_pid(kp, kd), cap_nm=cap_nm,
                          scene_dir=str(Path(os.environ.get("TMPDIR", "/tmp")) / f"bench-scenes-{os.getpid()}"))
    rows = []
    previous = None
    hw = HardwareInterface.from_robot_description(None, config, config=pendulum.ROBOT_CONFIG, parameters=twin)
    with hw:
        state = hw.read()
        for tick in range(int(round(duration_s / PERIOD_S))):
            t = tick * PERIOD_S
            controller = controller_at(t)
            joint = JointState(name=PENDULUM_JOINTS, position=np.array([float(state.position[0])]),
                               velocity=np.array([float(state.velocity[0])]))
            command, _ = controller.tick(joint, 0.0 if controller is not previous else PERIOD_S)
            previous = controller
            hw.write(ServoCommand(name=(pendulum.JOINT,), position=command.position, velocity=command.velocity,
                                  feedforward_effort=command.feedforward_effort, stiffness=command.stiffness, damping=command.damping,
                                  max_effort=command.max_effort))
            state = hw.read()
            q = float(state.position[0])
            torque = max(-cap_nm, min(cap_nm, float(state.effort[0])))
            rows.append((t + PERIOD_S, q, float(state.velocity[0]), torque))
            if abs(q - start_q) > math.radians(150.0):
                break
    return {"t": np.array([r[0] for r in rows]), "q": np.array([r[1] for r in rows]), "qd": np.array([r[2] for r in rows]),
            "tau": np.array([r[3] for r in rows])}


def quiet_flags(t, qd, tau) -> dict:
    """The gain-ladder runner's any-segment guard over a whole run: the worst 0.2 s torque std (a real run stops above 1.0 N.m)."""
    worst = max((float(np.std(tau[i - 20:i])) for i in range(20, len(tau) + 1)), default=0.0)
    return {"worst_0.2s_torque_std_nm": round(worst, 3), "real_runner_would_stop": worst > 1.0}


def hold_rung(twin) -> dict:
    from robot_controllers.bench import bringup as b
    from robot_controllers.bench.pendulum import BOTTOM_RAD, PENDULUM_JOINTS, pendulum_feedforward, pendulum_hold_feedback
    from robot_controllers.controllers.joint_hold import JointHoldConfig, JointHoldController
    from robot_controllers.controllers.layout import LayoutConfig, LayoutController
    from robot_controllers.models import Layout
    from robot_msgs.sensor import JointState

    hold_config = JointHoldConfig(feedforward=pendulum_feedforward("gravity"), stiffness_nm_rad=b.HOLD_STIFFNESS_NM_RAD,
                                  damping_nm_s_rad=b.HOLD_DAMPING_NM_S_RAD)
    move_config = LayoutConfig(feedforward=pendulum_feedforward("rigid_body_coulomb"), feedback=pendulum_hold_feedback(),
                               layout=Layout("plan", "board"), control_period_s=b.TIMING.period_s)
    poses = [BOTTOM_RAD + math.radians(a) for a in b.HOLD_ANGLES_DEG]
    phases, at = [], 0.0
    for index, pose in enumerate(poses):
        if index:
            phases.append((at, at + b.MOVE_S, LayoutController(b.min_jerk_move(poses[index - 1], pose), move_config), None))
            at += b.MOVE_S
        phases.append((at, at + b.HOLD_S, JointHoldController(JointState(name=PENDULUM_JOINTS, position=[pose]), hold_config), index))
        at += b.HOLD_S

    def controller_at(wake):
        return next((c for s, e, c, _ in phases if s - 1e-9 <= wake < e - 1e-9), phases[-1][2])

    from robot_controllers.bench.pendulum import pendulum_torque_cap_nm

    cap = pendulum_torque_cap_nm()
    out = run(controller_at, at, BOTTOM_RAD, twin, cap, b.HOLD_STIFFNESS_NM_RAD, b.HOLD_DAMPING_NM_S_RAD)
    t, q, qd, tau = out["t"], out["q"], out["qd"], out["tau"]
    holds = []
    for start, end, _, index in phases:
        if index is None:
            continue
        rows = (t >= end - b.STEADY_S - 1e-9) & (t < end - 1e-9)
        error = float(np.degrees(np.max(np.abs(q[rows] - poses[index])))) if rows.any() else float("nan")
        holds.append({"angle_deg": b.HOLD_ANGLES_DEG[index], "hold_error_deg": round(error, 4),
                      "gate_deg": b.NOMINAL_LIMIT_DEG, "passed": error <= b.NOMINAL_LIMIT_DEG})
    saturation = float(100.0 * np.mean(np.abs(tau) >= cap - 1e-9))
    passed = all(h["passed"] for h in holds) and saturation == 0.0 and len(t) >= int(round(at / PERIOD_S)) - 1
    return {"rung": b.HOLD_RUNG, "holds": holds, "saturation_share_pct": round(saturation, 3), "completed_s": round(float(t[-1]), 2),
            **quiet_flags(t, qd, tau), "passed": passed}


def a_to_b_rung(twin, fraction: float) -> dict:
    from robot_controllers.bench import a_to_b as ab
    from robot_controllers.bench.pendulum import (HOLD_DAMPING_NM_S_RAD, HOLD_STIFFNESS_NM_RAD, PENDULUM_JOINTS,
                                                  pendulum_hold_feedback)
    from robot_controllers.controllers.joint_hold import JointHoldConfig, JointHoldController
    from robot_controllers.controllers.layout import LayoutConfig, LayoutController
    from robot_controllers.models import Layout
    from robot_msgs.sensor import JointState

    nominal = ab.nominal_params()
    link = nominal[ab._key("link_inertia")]
    calibrated = {**nominal, ab._key("gravity_moment"): float(twin.gravity_nm) / GRAVITY,
                  ab._key("armature"): float(twin.armature_kg_m2) - link,
                  ab._key("coulomb_friction"): float(twin.friction_lugre.coulomb_nm),
                  ab._key("viscous_friction"): float(twin.damping_nm_s_rad)}
    model = ab.ParamsFeedforward.from_params(calibrated)
    limits = ab.move_limits(calibrated)
    move_config = LayoutConfig(feedforward=model, feedback=pendulum_hold_feedback(),
                               layout=Layout("plan", "board", lookahead_s=ab.LOOKAHEAD_S), control_period_s=PERIOD_S)
    hold_config = JointHoldConfig(feedforward=model, stiffness_nm_rad=HOLD_STIFFNESS_NM_RAD, damping_nm_s_rad=HOLD_DAMPING_NM_S_RAD)
    moves = ab.plan_tour(limits, fraction)
    phases = [(0.0, ab.LEAD_S, JointHoldController(JointState(name=PENDULUM_JOINTS, position=[ab._pose(ab.TOUR_DEG[0])]), hold_config), None)]
    for move in moves:
        end = move.start_s + move.duration_s
        phases.append((move.start_s, end, LayoutController(ab.a_to_b_move(ab._pose(move.start_deg), ab._pose(move.end_deg), move.duration_s),
                                                           move_config), None))
        phases.append((end, end + ab.DWELL_S, JointHoldController(JointState(name=PENDULUM_JOINTS, position=[ab._pose(move.end_deg)]),
                                                                  hold_config), move.end_deg))
    duration = phases[-1][1]

    def controller_at(wake):
        return next((c for s, e, c, _ in phases if s - 1e-9 <= wake < e - 1e-9), phases[-1][2])

    out = run(controller_at, duration, ab._pose(ab.TOUR_DEG[0]), twin, ab.A_TO_B_TORQUE_CAP_NM, HOLD_STIFFNESS_NM_RAD, HOLD_DAMPING_NM_S_RAD)
    t, q, qd, tau = out["t"], out["q"], out["qd"], out["tau"]
    settles = []
    for start, end, _, target in phases:
        if target is None:
            continue
        rows = (t >= end - ab.SETTLE_WINDOW_S - 1e-9) & (t < end - 1e-9)
        error = float(np.degrees(np.max(np.abs(q[rows] - ab._pose(target))))) if rows.any() else float("nan")
        settles.append(round(error, 4))
    saturation = float(100.0 * np.mean(np.abs(tau) >= ab.A_TO_B_TORQUE_CAP_NM - 1e-9))
    worst = max(settles) if settles else float("nan")
    return {"rung": ab.RUNG, "fraction": fraction, "peak_speed_deg_s": round(float(np.degrees(np.max(np.abs(qd)))), 1),
            "settle_errors_deg": settles, "settle_worst_deg": worst, "settle_gate_deg": ab.SETTLE_LIMIT_DEG,
            "saturation_share_pct": round(saturation, 3), "completed_s": round(float(t[-1]), 2), **quiet_flags(t, qd, tau),
            "passed": worst <= ab.SETTLE_LIMIT_DEG and len(t) >= int(round(duration / PERIOD_S)) - 1}


def main() -> int:
    from sim2real.hardware.pendulum_gain_ladder import CANDIDATES, candidate_twin

    out_path = Path(sys.argv[1])
    names = sys.argv[2:] or list(CANDIDATES)
    from concurrent.futures import ProcessPoolExecutor

    jobs = [(n, "hold", None) for n in names] + [(n, "a_to_b", f) for n in names for f in (0.25, 0.5, 1.0)]
    with ProcessPoolExecutor(min(len(jobs), 12)) as pool:
        futures = {pool.submit(_job, *job): job for job in jobs}
        results = []
        for future, job in futures.items():
            row = future.result()
            results.append(row)
            print(json.dumps(row), flush=True)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps({"rows": results, "candidates": {n: CANDIDATES[n] for n in names}}, indent=1) + "\n")
    return 0


def _job(name, rung, fraction):
    from sim2real.hardware.pendulum_gain_ladder import candidate_twin

    twin = candidate_twin(name)
    row = hold_rung(twin) if rung == "hold" else a_to_b_rung(twin, fraction)
    return {"candidate": name, **row}


if __name__ == "__main__":
    sys.exit(main())
