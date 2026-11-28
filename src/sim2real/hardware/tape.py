"""Play a logged command tape (a bam_rack_twin OutputRun) through a robot_msgs HardwareInterface, and every replay sim2real makes.

    replay = play(hw, run, pid=board_pid)                       # one run, row by row: read, write, read ...
    replays = replay_runs(runs, {"truth": twin}, joint="can11_hinge", pid=pid, workers=6)   # what the pipeline's replay() is now

WHY (2026-11-28, the HardwareInterface migration; Zach, Daily Note 2026-11-28: "sim2real should be using the same hardware
interface... actually all the code should be"): the sealed world sim2real calibrates against, the twins eval and the fit replay,
the preflight and the drift study all went through bam_rack_twin's Replayer, a batch next to the HardwareInterface every other
piece of code drives. Now each replay is a HardwareInterface built by HardwareInterface.from_robot_description from a BackendConfig
(MujocoConfig by default; `world=` swaps it: AnalyticalConfig, KinematicConfig, a core reached through RemoteConfig), driven row by
row by play(). The Replayer's two cost savers stay: one job per (twin digest, physics dt, run), in worker processes.

A row is a command: position = q_target, velocity = qd_target, feedforward_effort = the run's feed-forward (bam_rack_twin's own
coulomb + logged feed-forward), stiffness / damping = the run's kp / kd scale x the board's gains, max_effort = the run's cap,
header.stamp = the row's time. A simulator with a stamps clock (MujocoConfig(clock="stamps")) is moved to each row's stamp
(advance), so a logged tape replays on its own clock exactly as JointTwin.replay rounds it; any other backend runs one period per
write (a stepped core, a kinematic plant). What robot_msgs cannot say per command (the integral scale, the watchdog) is the backend
config's, so a tape that varies them within a run is refused, never silently flattened.
"""

from __future__ import annotations

import concurrent.futures
import dataclasses
import math
from collections.abc import Mapping, Sequence
from pathlib import Path
from typing import Any

import numpy as np
from robot_msgs.control import BackendUnavailable, HardwareInterface, JointTable, Servo, ServoCommand
from robot_msgs.robot import RobotConfig
from robot_msgs.std import Header


def gains(pid) -> tuple[float, float]:
    """The board's kp, kd in N.m/rad and N.m.s/rad (moteus' output-frame PID is per rev)."""
    return float(pid.kp) / (2.0 * math.pi), float(pid.kd) / (2.0 * math.pi)


def commands(run, pid, joint: str) -> list[ServoCommand]:
    """The run's rows as joint-named ServoCommands (module docstring), in order."""
    from bam_rack_twin import twin as rack  # noqa: PLC0415

    semantics = run.run.semantics
    if semantics is None:
        raise ValueError(f"{run.run.name}: kind {run.run.kind!r} has no command semantics; it cannot be replayed")
    if semantics.command_mode == "velocity":
        # WHY refused: a ServoCommand with a NaN position is a stop (commands.servo_mode, fail closed), never a velocity command
        raise BackendUnavailable(f"{run.run.name}: a velocity-mode tape has no position target to send through a HardwareInterface")
    rows = run.t.size
    feedforward = rack.coulomb_feedforward_output_nm(semantics, run.station, run.qd_target) + rack.logged_feedforward_output_nm(
        run.run.arrays, run.station, rows=rows)
    kp, kd = gains(pid)
    stiffness, damping, cap = semantics.kp_scale * kp, semantics.kd_scale * kd, float(run.maximum_torque_nm)
    return [ServoCommand(name=(joint,), position=np.array([float(run.q_target[k])]), velocity=np.array([float(run.qd_target[k])]),
                         feedforward_effort=np.array([float(feedforward[k])]), stiffness=np.array([stiffness]), damping=np.array([damping]),
                         max_effort=np.array([cap]), header=Header(stamp=float(run.t[k]))) for k in range(rows)]


def integral_scale(run) -> float:
    """The run's one integral scale (moteus ilimit_scale); a run that changes it mid-run is refused (module docstring)."""
    from bam_rack_twin import twin as rack  # noqa: PLC0415

    scales = np.unique(rack.logged_ilimit_scale(run.run.arrays, run.run.semantics, rows=run.t.size))
    if scales.size != 1:
        raise BackendUnavailable(f"{run.run.name}: the integral scale changes within the run ({scales.tolist()}); a HardwareInterface "
                                 "backend's integral scale is its config's, one per run")
    return float(scales[0])


def play(hw: HardwareInterface, run, *, pid, pace: bool = False) -> Any:
    """`run`'s command tape through `hw`, row by row, as a bam_rack_twin Replay (t, q, qd, tau, mode, meta, q_link).

    Row k's sample is read before row k's command is written (the board's reply comes first, its command latches after); the last row's
    command is never sent (nothing samples after it), as in JointTwin.replay. `mode` is the board's when the backend reports it
    (truth.meta "board_mode"), else stopped before the first command and position after; `q_link` is the truth's link angle on a
    backend with a gear gap (truth.meta "link_position"), else None. `pace` holds each row to its stamp on the wall clock (a real
    robot: the tape's timing is the robot's)."""
    from bam_rack_twin import twin as rack  # noqa: PLC0415

    joint = hw.joint_names[0]
    tape = commands(run, pid, joint)
    rows = len(tape)
    advance = getattr(hw.backend, "advance", None)
    stamped = callable(advance) and getattr(hw.backend_config, "clock", "steps") == "stamps"
    q, qd, tau, mode = (np.empty(rows) for _ in range(4))
    links: list[float] | None = []
    if stamped:
        advance(float(run.t[0]))
    import time  # noqa: PLC0415

    wall0 = time.monotonic() - float(run.t[0])
    state = hw.read()
    for k in range(rows):
        truth = state.truth
        meta = truth.meta if truth is not None else {}
        q[k], qd[k], tau[k] = float(state.position[0]), float(state.velocity[0]), float(state.effort[0])
        mode[k] = meta["board_mode"] if "board_mode" in meta else (rack.MODE_STOPPED if k == 0 else rack.MODE_POSITION)
        if links is not None:
            if "link_position" in meta:
                links.append(float(meta["link_position"]))
            else:
                links = None
        if k == rows - 1:
            break
        if pace:
            ahead = wall0 + float(run.t[k]) - time.monotonic()
            if ahead > 0:
                time.sleep(ahead)
        hw.write(tape[k])
        if stamped:
            advance(float(run.t[k + 1]))
        state = hw.read()
    describe = getattr(hw.backend, "meta", None)
    meta = describe() if callable(describe) else {"backend": hw.backend_name}
    return rack.Replay(t=run.t.copy(), q=q, qd=qd, tau=tau, mode=mode, meta=meta, q_link=None if links is None else np.asarray(links))


def robot_config_for(joint: str) -> RobotConfig:
    """The deployment a replay of `joint` connects to: CAN 11's own when it is CAN 11's hinge, else a sim-only one-joint config."""
    from . import pendulum  # noqa: PLC0415

    if joint == pendulum.JOINT:
        return pendulum.ROBOT_CONFIG
    return RobotConfig.for_hardware(f"replay:{joint}", JointTable(bus="sim", joints={joint: Servo(can_id=0)}))


def _play_job(world: Any, twin: Any, run, joint: str, pid) -> Any:
    with HardwareInterface.from_robot_description(None, world, config=robot_config_for(joint), parameters=twin) as hw:
        return play(hw, run, pid=pid)


def replay_runs(runs: Mapping[str, Any], twins: Mapping[str, Any], *, joint: str, pid, workers: int, scene_dir: str | Path | None = None,
                frame_offset_rad: float = 0.0, world: Any = None) -> dict[tuple[str, str], Any]:
    """Each twin over each run, through a HardwareInterface per (twin, run): {(label, run): Replay}. Bam_rack_twin's Replayer's
    contract (budget.Replayer.replays): one job per (twin digest, physics dt, run), each run under its own board gains (the run's
    station, else `pid`), scenes written once up front (workers would race), worker processes when `workers` > 1.

    `world` None replays on MuJoCo (MujocoConfig, stamps clock: the replay's own physics row for row); any other BackendConfig with a
    for_run(initial_rad=, period_s=) is put at each run's start and played one period per write."""
    from bam_rack_twin import twin as rack  # noqa: PLC0415
    from bam_rack_twin.evidence import replay_pid  # noqa: PLC0415

    from .mujoco import SCENES, MujocoConfig  # noqa: PLC0415

    scenes = Path(scene_dir) if scene_dir is not None else SCENES
    jobs: dict[tuple, tuple] = {}
    keys: dict[tuple[str, str], tuple] = {}
    for label, twin in twins.items():
        for name in sorted(runs):
            run = runs[name]
            run_pid = pid if getattr(run, "station", None) is None else replay_pid(run)
            period = float(np.median(np.diff(run.t))) if run.t.size > 1 else 0.01
            if world is None:
                dt = float(rack.physics_dt_for(twin, run_pid))
                key = (twin.digest(), dt, name)
                if key not in jobs:
                    scene = scenes / f"{joint}__{twin.digest()}__dt{round(dt * 1e7)}.xml"
                    if not scene.is_file():
                        scene.parent.mkdir(parents=True, exist_ok=True)
                        rack.write_twin_scene(None, joint, twin, scene, physics_dt_s=dt)
                    config = MujocoConfig(period_s=round(period / dt) * dt, physics_dt_s=dt, initial_rad=float(run.q[0]), pid=run_pid,
                                          scene=str(scene), frame_offset_rad=float(frame_offset_rad), clock="stamps",
                                          integral_scale=integral_scale(run))
                    jobs[key] = (config, twin, run, joint, run_pid)
            else:
                key = (twin.digest() if hasattr(twin, "digest") else repr(twin), type(world).__name__, name)
                if key not in jobs:
                    jobs[key] = (world.for_run(initial_rad=float(run.q[0]), period_s=period), twin, run, joint, run_pid)
            keys[(label, name)] = key
    if workers <= 1 or len(jobs) <= 1:
        done = {key: _play_job(*arguments) for key, arguments in jobs.items()}
    else:
        with concurrent.futures.ProcessPoolExecutor(max_workers=int(workers)) as pool:
            futures = {key: pool.submit(_play_job, *arguments) for key, arguments in jobs.items()}
            done = {key: future.result() for key, future in futures.items()}
    return {pair: done[key] for pair, key in keys.items()}


__all__ = ["commands", "gains", "integral_scale", "play", "replay_runs", "robot_config_for"]
