"""Play a logged command tape (a bam_rack_twin OutputRun) through a robot_msgs HardwareInterface, and every replay sim2real makes.

    replay = play(hw, run, pid=board_pid)                       # one run, row by row: read, write, read ...
    replays = replay_runs(runs, {"truth": twin}, joint="can11_hinge", pid=pid, workers=6)   # what the pipeline's replay() is now

WHY (2026-11-28, the HardwareInterface migration; Zach, Daily Note 2026-11-28: "sim2real should be using the same hardware
interface... actually all the code should be"): the sealed world sim2real calibrates against, the twins eval and the fit replay,
the preflight and the drift study all went through bam_rack_twin's Replayer, a batch next to the HardwareInterface every other
piece of code drives. Now each replay is a HardwareInterface built by HardwareInterface.from_robot_description from a BackendConfig
(MujocoConfig by default; `world=` swaps it: AnalyticalConfig, KinematicConfig, a core reached through RemoteConfig), driven row by
row by play(). The Replayer's two cost savers stay: one job per (twin digest, physics dt, run), in worker processes.

A row is a command: position = q_target (NaN on a velocity-mode tape: commands.servo_mode), velocity = qd_target, feedforward_effort = the run's feed-forward (bam_rack_twin's own
coulomb + logged feed-forward), stiffness / damping = the run's kp / kd scale x the board's gains, max_effort = the run's cap,
header.stamp = the row's time. A simulator with a stamps clock (MujocoConfig(clock="stamps")) is moved to each row's stamp
(advance), so a logged tape replays on its own clock exactly as JointTwin.replay rounds it; any other backend runs one period per
write (a stepped core, a kinematic plant). The default MuJoCo replay config uses the recorded cap and watchdog. Integral scale
also lives in that config, so a tape that varies it within a run is refused.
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
    # WHY a velocity-mode tape plays as sent (2026-11-30, the first real CAN 11 fit): the rack runner plays the friction plateaus with
    # position NaN (the board integrates qd from where it is); each row goes out as position NaN + its velocity + its cap, which
    # commands.servo_mode reads as "velocity" (a NaN position with no velocity or no cap stays a stop). Refusing it lost 12 real runs.
    velocity_mode = semantics.command_mode == "velocity"
    rows = run.t.size
    feedforward = rack.coulomb_feedforward_output_nm(semantics, run.station, run.qd_target) + rack.logged_feedforward_output_nm(
        run.run.arrays, run.station, rows=rows)
    kp, kd = gains(pid)
    stiffness, damping, cap = semantics.kp_scale * kp, semantics.kd_scale * kd, float(run.maximum_torque_nm)
    if not math.isfinite(cap) or cap <= 0.0:
        raise ValueError(f"{run.run.name}: a tape's cap must be finite and positive (it is {cap}); a zero cap is a stop on every row")
    position = np.full(rows, np.nan) if velocity_mode else np.asarray(run.q_target, float)
    return [ServoCommand(name=(joint,), position=np.array([float(position[k])]), velocity=np.array([float(run.qd_target[k])]),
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
    joint = hw.joint_names[0]
    tape = commands(run, pid, joint)
    rows = len(tape)
    advance = getattr(hw.backend, "advance", None)
    stamped = callable(advance) and getattr(hw.backend_config, "clock", "steps") == "stamps"
    states = []
    if stamped:
        advance(float(run.t[0]))
    import time  # noqa: PLC0415

    wall0 = time.monotonic() - float(run.t[0])
    state = hw.read()
    for k in range(rows):
        states.append(state)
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
    return replay_of(run.t, states, meta)


def robot_config_for(joint: str) -> RobotConfig:
    """The deployment a replay of `joint` connects to: CAN 11's own when it is CAN 11's hinge, else a sim-only one-joint config."""
    from . import pendulum  # noqa: PLC0415

    if joint == pendulum.JOINT:
        return pendulum.ROBOT_CONFIG
    return RobotConfig.for_hardware(f"replay:{joint}", JointTable(bus="sim", joints={joint: Servo(can_id=0)}))


def _play_job(world: Any, twin: Any, run, joint: str, pid) -> Any:
    with HardwareInterface.from_robot_description(None, world, config=robot_config_for(joint), parameters=twin) as hw:
        return play(hw, run, pid=pid)


def board_pid(run, pid):
    """The board gains a run plays under: its own station's when it carries one, else `pid`."""
    if getattr(run, "station", None) is None:
        return pid
    from bam_rack_twin.evidence import replay_pid  # noqa: PLC0415

    return replay_pid(run)


def replay_jobs(runs: Mapping[str, Any], twins: Mapping[str, Any], *, joint: str, pid, scene_dir: str | Path | None = None,
                frame_offset_rad: float = 0.0, world: Any = None) -> tuple[dict[tuple, tuple], dict[tuple[str, str], tuple]]:
    """The jobs replay_runs plays, before any is played: ({job key: (backend config, twin, run, joint, pid)}, {(label, run): job key}).
    One job per (twin digest, physics dt, run) on MuJoCo (scenes written here, once, up front: workers would race), per (twin, backend
    config type, run) on any other `world`. WHY split out (2026-11-28, the calibration sequence): RobotTwin.calibrate plays the same
    jobs' starts as JointCommandSequences through robot_msgs.control.run_sequence (run_on), so both paths build them here and nowhere else."""
    from bam_rack_twin import twin as rack  # noqa: PLC0415

    from .mujoco import SCENES, MujocoConfig  # noqa: PLC0415

    scenes = Path(scene_dir) if scene_dir is not None else SCENES
    jobs: dict[tuple, tuple] = {}
    keys: dict[tuple[str, str], tuple] = {}
    for label, twin in twins.items():
        for name in sorted(runs):
            run = runs[name]
            run_pid = board_pid(run, pid)
            period = float(np.median(np.diff(run.t))) if run.t.size > 1 else 0.01
            if world is None:
                dt = float(rack.physics_dt_for(twin, run_pid))
                key = (twin.digest(), dt, name)
                if key not in jobs:
                    scene = scenes / f"{joint}__{twin.digest()}__dt{round(dt * 1e7)}.xml"
                    if not scene.is_file():
                        scene.parent.mkdir(parents=True, exist_ok=True)
                        rack.write_twin_scene(None, joint, twin, scene, physics_dt_s=dt)
                    # WHY replay uses the logged settings: a live default can clip a recorded command or shift its timeout.
                    config = MujocoConfig(period_s=round(period / dt) * dt, physics_dt_s=dt, initial_rad=float(run.q[0]), pid=run_pid,
                                          scene=str(scene), frame_offset_rad=float(frame_offset_rad), clock="stamps",
                                          integral_scale=integral_scale(run), cap_nm=float(run.maximum_torque_nm),
                                          watchdog_s=float(run.run.semantics.watchdog_timeout_s))
                    jobs[key] = (config, twin, run, joint, run_pid)
            else:
                key = (twin.digest() if hasattr(twin, "digest") else repr(twin), type(world).__name__, name)
                if key not in jobs:
                    jobs[key] = (world.for_run(initial_rad=float(run.q[0]), period_s=period), twin, run, joint, run_pid)
            keys[(label, name)] = key
    return jobs, keys


def replay_runs(runs: Mapping[str, Any], twins: Mapping[str, Any], *, joint: str, pid, workers: int, scene_dir: str | Path | None = None,
                frame_offset_rad: float = 0.0, world: Any = None) -> dict[tuple[str, str], Any]:
    """Each twin over each run, through a HardwareInterface per (twin, run): {(label, run): Replay}. Bam_rack_twin's Replayer's
    contract (budget.Replayer.replays): one job per (twin digest, physics dt, run), each run under its own board gains (the run's
    station, else `pid`), scenes written once up front (workers would race), worker processes when `workers` > 1.

    `world` None replays on MuJoCo (MujocoConfig, stamps clock: the replay's own physics row for row); any other BackendConfig with a
    for_run(initial_rad=, period_s=) is put at each run's start and played one period per write."""
    jobs, keys = replay_jobs(runs, twins, joint=joint, pid=pid, scene_dir=scene_dir, frame_offset_rad=frame_offset_rad, world=world)
    if workers <= 1 or len(jobs) <= 1:
        done = {key: _play_job(*arguments) for key, arguments in jobs.items()}
    else:
        with concurrent.futures.ProcessPoolExecutor(max_workers=int(workers)) as pool:
            futures = {key: pool.submit(_play_job, *arguments) for key, arguments in jobs.items()}
            done = {key: future.result() for key, future in futures.items()}
    return {pair: done[key] for pair, key in keys.items()}


# --- the same tapes as JointCommandSequences, played by the one generic executor ------------------------------------------------------

# WHY a tolerance no joint can miss: an excitation run is done when its tape has played; where the joint is then is the measurement,
# never a gate (a FollowEnded at the default 1 degree would hold the run open and add ticks the tape never had)
ANY_POSITION_RAD = 1e9


def tape_sequence(run, pid, joint: str, name: str | None = None):
    """`run`'s command tape as a robot_msgs JointCommandSequence: one follow of a ServoCommandTrajectory (every row's position,
    velocity, feed-forward, stiffness, damping and cap, at its own stamp), done when it has played. The last row is left out, as
    play() never sends it (nothing samples after it). Pure data: the same run gives the same sequence, byte for byte.

    WHY (Zach, Daily Note 2026-11-28): "the calibration skill should... output a joint command sequence, which we pass the joint
    command controller... This is a classic tiered architecture." robot_msgs' JointCommandController plays it row for row
    (CommandFollower) through robot_msgs.control.run_sequence, the executor every sequence goes through."""
    from robot_msgs.control import Condition, FollowEnded, JointCommand, JointCommandSequence  # noqa: PLC0415
    from robot_msgs.control.primitives import Command  # noqa: PLC0415
    from robot_msgs.trajectory import ServoCommandTrajectory  # noqa: PLC0415

    rows = commands(run, pid, joint)[:-1]
    trajectory = ServoCommandTrajectory.from_servo_commands(rows)
    return JointCommandSequence(joint_names=(joint,), name=name if name is not None else run.run.name,
                                steps=(Command((JointCommand(joint=joint, mode="follow", trajectory=trajectory),), name="excite"),
                                       Condition((FollowEnded(ANY_POSITION_RAD),), name="excite")))


def replay_of(t: np.ndarray, states: Sequence[Any], meta: Mapping[str, Any] | None = None) -> Any:
    """What a HardwareInterface reported over one tape (`states`, one per row: the first before any write) as a bam_rack_twin Replay:
    q, qd, tau as read; `mode` the board's when the backend reports it (truth.meta "board_mode"), else stopped before the first
    command and position after; `q_link` the truth's link angle on a backend with a gear gap (truth.meta "link_position"), else None."""
    from bam_rack_twin import twin as rack  # noqa: PLC0415

    rows = len(states)
    if rows != t.size:
        raise ValueError(f"{rows} states for a tape of {t.size} rows")
    q, qd, tau, mode = (np.empty(rows) for _ in range(4))
    links: list[float] | None = []
    for k, state in enumerate(states):
        truth = state.truth
        found = truth.meta if truth is not None else {}
        q[k], qd[k], tau[k] = float(state.position[0]), float(state.velocity[0]), float(state.effort[0])
        mode[k] = found["board_mode"] if "board_mode" in found else (rack.MODE_STOPPED if k == 0 else rack.MODE_POSITION)
        if links is not None:
            if "link_position" in found:
                links.append(float(found["link_position"]))
            else:
                links = None
    return rack.Replay(t=t.copy(), q=q, qd=qd, tau=tau, mode=mode, meta=dict(meta or {}), q_link=None if links is None else np.asarray(links))


def sequence_start(start: Any) -> Any:
    """The backend config a sequence is played from: a MuJoCo tape job's on the steps clock (the controller ticks one period per write,
    and a tape on its physics grid steps exactly as the stamps clock replays it: tests/test_calibration_sequence.py), any other as is."""
    from .mujoco import MujocoConfig  # noqa: PLC0415

    return dataclasses.replace(start, clock="steps") if isinstance(start, MujocoConfig) else start


def run_on(start: Any, twin: Any, joint: str, sequence) -> list:
    """One sequence played on a fresh HardwareInterface (`start`, `twin` as parameters, `joint`'s deployment) by robot_msgs'
    run_sequence: every state read. Module-level so a process pool can fan the runs out."""
    from robot_msgs.control import run_sequence  # noqa: PLC0415

    with HardwareInterface.from_robot_description(None, sequence_start(start), config=robot_config_for(joint), parameters=twin) as hw:
        run = run_sequence(hw, sequence)
    if run.status != "done":
        raise RuntimeError(f"{sequence.name}: the sequence ended {run.status!r} ({getattr(run.result, 'reason', '')}), not done")
    return run.states


def run_all(jobs: Sequence[tuple], workers: int) -> list:
    """run_on over `jobs` [(start, twin, joint, sequence)], in order; worker processes when `workers` > 1 (replay_runs' rule)."""
    if workers <= 1 or len(jobs) <= 1:
        return [run_on(*job) for job in jobs]
    with concurrent.futures.ProcessPoolExecutor(max_workers=int(workers)) as pool:
        return [future.result() for future in [pool.submit(run_on, *job) for job in jobs]]


__all__ = ["ANY_POSITION_RAD", "board_pid", "commands", "gains", "integral_scale", "play", "replay_jobs", "replay_of", "replay_runs", "robot_config_for",
           "run_all", "run_on", "sequence_start", "tape_sequence"]
