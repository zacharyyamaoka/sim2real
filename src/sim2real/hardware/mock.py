"""A mock backend: state = command on every joint, and a plan played in one jump of the clock instead of one tick per period.

    hw = HardwareInterface.from_robot_description(rd, MockConfig(), config=pendulum.ROBOT_CONFIG)
    run = run_sequence(hw, skill(rd, config))                    # the same call as on MuJoCo or the rig; returns in microseconds
    hw = HardwareInterface.from_robot_description(rd, MockConfig(outcomes=(Outcome(plan="home", reason="no index pulse"),)),
                                                  config=...)  # the first "home" plan ends aborted, the rest run as written
    hw = HardwareInterface.from_robot_description(rd, MockConfig(faults=(Fault(at_s=3600.0, reason="bus off"),)), config=...)

WHY (Zach, Daily Note 2026-11-30, "# hardware interfaces."): "Please add a mock interface, similar in concept to like py_trees ... It
even perhaps like simpler than the anyltical models ... One thing I want though is to control like the run time ... Goal is to be able
to like simulate realtiy really fast to verify the behaviour level things ... if you are mocking it as well you can like inject in what
ever behaviour you want." Three things, each from stock prior art:

- **State = command** (ros2_control's mock_components/GenericSystem: the state interfaces mirror the command interfaces): the same
  perfect tracking as KinematicConfig, on any number of joints. Per tick (`read` / `write`) it IS KinematicConfig's rule, so a plan
  this module cannot jump still runs here, ticked, and gives the kinematic answer.
- **The clock is the mock's** (robot_bt's engine and py_trees' tick-tock: between ticks the clock jumps to the next thing that ends):
  robot_msgs 0.12 `run_sequence` asks `play_sequence` first, and this module walks the plan's primitives on the period grid in closed
  form (ramp landings, dwells, delays, timeouts), so a plan costs microseconds of wall time whatever its length. The walk reproduces
  the kinematic tick loop tick for tick (`tests/test_mock_backend.py` holds it to KinematicConfig); a primitive it does not model
  (records, reductions, defines, follows, velocity / effort / experiment modes, any fail predicate that could fire, Settled on a
  moving joint over the grid's reach) makes it decline, and the plan is ticked instead. `realtime_factor` paces it (1.0 = wall
  clock, None = as fast as the CPU).
- **Injected behaviour** (py_trees' StatusQueue / Count / SuccessEveryN behaviours: a scripted list of outcomes a mocked step
  returns in order): `outcomes` is a queue consumed by count, per plan name; `faults` end whatever plan is running at a time on the
  mock's clock. The skill code and the behaviour tree above see an ordinary `SequenceRun` with an aborted `JointCommandResult`.

Not here (queued, hardware_interface_agent ideas.md): outcomes sampled from a skill card's measured success rate, and a learned
surrogate of the plant.
"""

from __future__ import annotations

import math
import time
from collections.abc import Mapping
from dataclasses import dataclass, field
from typing import Any

import numpy as np
from robot_msgs._core import FrozenDict
from robot_msgs.control import GroundTruth, ServoCommand, ServoState
from robot_msgs.std import Header

from .commands import cap_setting, capped, optional, period_setting, servo_mode

ROUND = 1e-9  # the controller's own comparison slack (JointCommandController: `time - start + 1e-9 >= duration`)


@dataclass(frozen=True)
class Outcome:
    """One scripted outcome, consumed in order by the next plan whose name matches (`plan` "" = any plan).

    - `status` "aborted" ends that plan aborted with `reason`; "done" lets it run as written (a queue entry that only counts).
    - `after_s`: abort this far into the plan (None: at the plan's own end).
    - `duration_s`: the plan takes this long instead of its own duration (a slow pick, a stuck gripper), ending where it would."""

    status: str = "aborted"
    reason: str = "injected by MockConfig"
    plan: str = ""
    after_s: float | None = None
    duration_s: float | None = None

    def __post_init__(self) -> None:
        if self.status not in ("aborted", "done"):
            raise ValueError(f"Outcome.status is 'aborted' or 'done', got {self.status!r}")
        for name in ("after_s", "duration_s"):
            value = getattr(self, name)
            if value is not None and not (math.isfinite(value) and value >= 0.0):
                raise ValueError(f"Outcome.{name} must be finite and >= 0, got {value!r}")


@dataclass(frozen=True)
class Fault:
    """At `at_s` on the mock's clock (seconds since it was built), the plan running then ends aborted with `reason`; a fault between
    two plans ends the next one at its first tick. Each fault fires once."""

    at_s: float
    reason: str = "fault injected by MockConfig"

    def __post_init__(self) -> None:
        if not (math.isfinite(self.at_s) and self.at_s >= 0.0):
            raise ValueError(f"Fault.at_s must be finite and >= 0, got {self.at_s!r}")


@dataclass(frozen=True)
class MockConfig:
    """State = command on every joint of the copy (module docstring). `period_s`: the grid the plan is walked on (the kinematic tick).
    `initial`: joint -> start position (rad, joint frame; others start at 0). `outcomes`, `faults`: injected behaviour. `realtime_factor`:
    simulated seconds per wall second (None = as fast as the CPU). `jump` False ticks every plan (KinematicConfig on N joints)."""

    period_s: float = 0.01
    initial: Mapping[str, float] = field(default_factory=FrozenDict)
    outcomes: tuple[Outcome, ...] = ()
    faults: tuple[Fault, ...] = ()
    realtime_factor: float | None = None
    jump: bool = True
    # The board's torque cap, as KinematicConfig's (it bounds the reported effort, min(cap, max_effort)). None = no cap (the old
    # behaviour: the command's max_effort alone). WHY optional (hwc/1 conformance, sim2real.hwi): a hardware folder's settings of
    # record name cap_nm, and a backend that declares no cap_nm fails that record closed; `cap_high_nm` is its declared ceiling
    # (None = the board's maximum_torque), which sim2real.hwi takes from the datasheet in robotparts.
    cap_nm: float | None = None
    cap_high_nm: float | None = None
    cap_source: str = ""

    def __post_init__(self) -> None:
        object.__setattr__(self, "initial", FrozenDict({str(k): float(v) for k, v in dict(self.initial).items()}))
        object.__setattr__(self, "outcomes", tuple(self.outcomes))
        object.__setattr__(self, "faults", tuple(sorted(self.faults, key=lambda f: f.at_s)))
        if not (math.isfinite(self.period_s) and self.period_s > 0.0):
            raise ValueError(f"MockConfig.period_s must be finite and positive, got {self.period_s!r}")
        if self.realtime_factor is not None and not (math.isfinite(self.realtime_factor) and self.realtime_factor > 0.0):
            raise ValueError(f"MockConfig.realtime_factor must be positive or None, got {self.realtime_factor!r}")
        if self.cap_nm is not None and not (math.isfinite(self.cap_nm) and self.cap_nm >= 0.0):
            raise ValueError(f"MockConfig.cap_nm must be finite and >= 0 or None, got {self.cap_nm!r}")

    def settings(self) -> dict[str, Any]:
        """What HardwareInterface.configure may set, with its declared range (commands.py WHY); cap_nm only when the mock has one."""
        out = {"period_s": period_setting(self.period_s)}
        if self.cap_nm is not None:
            out["cap_nm"] = (cap_setting(self.cap_nm) if self.cap_high_nm is None
                             else cap_setting(self.cap_nm, high=self.cap_high_nm, source=self.cap_source))
        return out

    def build(self, rd: Any, config: Any, parameters: Any = None) -> MockBackend:
        unknown = sorted(set(self.initial) - set(config.joints.names))
        if unknown:
            raise ValueError(f"MockConfig.initial names joints {unknown} that {config.name!r} does not have")
        return MockBackend(self, config.joints)


class MockBackend:
    """Servo-keyed like every backend here; `play_sequence` is the plan-level jump robot_msgs 0.12's run_sequence asks for."""

    simulated = True

    def __init__(self, config: MockConfig, table: Any) -> None:
        self.config, self.table = config, table
        self.period_s = float(config.period_s)
        self.joints = tuple(table.names)
        self.keys = tuple(table.key(j) for j in self.joints)
        self._sign = np.array([table.joints[j].sign for j in self.joints], dtype=float)
        self._offset = np.array([table.joints[j].offset_rad for j in self.joints], dtype=float)
        q = np.array([config.initial.get(j, 0.0) for j in self.joints], dtype=float)
        self._q = self._sign * (q - self._offset)  # servo frame
        self._qd, self._tau = np.zeros(len(q)), np.zeros(len(q))
        self.t, self._seq = 0.0, 0
        self._outcomes = list(config.outcomes)
        self._faults = list(config.faults)
        self.stats = {"plans_jumped": 0, "plans_ticked": 0, "ticks": 0, "sim_s": 0.0, "wall_s": 0.0}
        self._pace_anchor: tuple[float, float] | None = None

    # ------------------------------------------------------------------ per tick: KinematicConfig's rule on every joint

    def read(self) -> ServoState:
        self._seq += 1
        stamp = Header(stamp=self.t)
        joint_q = self._sign * self._q + self._offset
        truth = GroundTruth(name=self.joints, position=joint_q, velocity=self._sign * self._qd, effort=self._sign * self._tau,
                            source="MockBackend", header=stamp)
        return ServoState(name=self.keys, position=self._q.copy(), velocity=self._qd.copy(), effort=self._tau.copy(), seq=self._seq,
                          header=stamp, truth=truth)

    def write(self, command: ServoCommand, defines: Mapping[str, float] | None = None) -> None:
        started = time.perf_counter()
        index = {key: i for i, key in enumerate(self.keys)}
        for k, key in enumerate(command.name):
            i = index[key]
            mode = servo_mode(command, k)
            if mode == "velocity":
                self._qd[i] = optional(command.velocity, k)
                self._q[i] += self._qd[i] * self.period_s
                self._tau[i] = 0.0
            elif mode == "position":
                cap = (optional(command.max_effort, k, default=math.inf) if self.config.cap_nm is None
                       else capped(command, float(self.config.cap_nm), k))
                self._q[i] = float(command.position[k])
                self._qd[i] = optional(command.velocity, k)
                self._tau[i] = max(-cap, min(cap, optional(command.feedforward_effort, k)))
            else:
                self._qd[i] = self._tau[i] = 0.0
        self.t += self.period_s
        self.stats["ticks"] += 1
        self.stats["sim_s"] += self.period_s
        self._pace(self.period_s)
        self.stats["wall_s"] += time.perf_counter() - started

    def settings(self) -> dict[str, float]:
        out = {"period_s": float(self.period_s)}
        if self.config.cap_nm is not None:
            out["cap_nm"] = float(self.config.cap_nm)
        return out

    def close(self) -> None:
        pass

    # ------------------------------------------------------------------ the run time

    def sim_seconds_per_wall_second(self) -> float:
        """Simulated seconds this backend advanced per wall second it spent doing so (writes and plan jumps)."""
        wall = self.stats["wall_s"]
        return self.stats["sim_s"] / wall if wall > 0.0 else math.inf

    def _pace(self, sim_s: float) -> None:
        factor = self.config.realtime_factor
        if factor is None:
            return
        now = time.perf_counter()
        if self._pace_anchor is None:
            self._pace_anchor = (now, self.t - sim_s)
        wall0, sim0 = self._pace_anchor
        due = wall0 + (self.t - sim0) / factor
        if due > now:
            time.sleep(due - now)
        elif now - due > 1.0:  # a stall: re-anchor, never burst to catch up (run_sequence's rule)
            self._pace_anchor = (now, self.t)

    # ------------------------------------------------------------------ the plan-level jump (robot_msgs 0.12 run_sequence asks this)

    def play_sequence(self, hw: Any, sequence: Any, *, max_seconds: float | None = None) -> Any:
        """Play `sequence` in one jump and return its `SequenceRun`, or None to have run_sequence tick it (module WHY)."""
        from robot_msgs.control.run import run_sequence  # noqa: PLC0415  WHY lazy: run imports the controller

        started = time.perf_counter()
        first = hw.read()
        began = float(first.header.stamp)
        outcome = self._next_outcome(sequence.name)
        walk = _walk(sequence, first, tuple(hw.joint_names), self.period_s) if self.config.jump else None
        fault = self._faults[0] if self._faults else None
        if walk is None:
            if outcome is None and fault is None:
                self.stats["plans_ticked"] += 1
                return None  # nothing to inject: run_sequence ticks it, exactly as KinematicConfig would
            if outcome is not None and outcome.duration_s is not None:
                raise ValueError(f"Outcome.duration_s needs a plan the mock can jump; {sequence.name!r} has a primitive it ticks")
            limit = _limit(max_seconds, outcome.after_s if outcome is not None and outcome.status == "aborted" else None,
                           None if fault is None else fault.at_s - began)
            run = run_sequence(hw, sequence, max_seconds=limit, on_tick=_ignore)  # WHY on_tick: forces the tick loop, no recursion
            self.stats["plans_ticked"] += 1
            return self._injected_ticked(run, began, outcome, fault, max_seconds)
        self.stats["plans_jumped"] += 1
        return self._finish_jump(hw, sequence, walk, first, began, outcome, max_seconds, started)

    def _next_outcome(self, name: str) -> Outcome | None:
        for i, outcome in enumerate(self._outcomes):
            if not outcome.plan or outcome.plan == name:
                del self._outcomes[i]
                return None if outcome.status == "done" and outcome.duration_s is None else outcome
        return None

    def _finish_jump(self, hw, sequence, walk, first, began, outcome, max_seconds, started):
        from robot_msgs.control.joint_command_controller import Event, JointCommandResult  # noqa: PLC0415
        from robot_msgs.control.run import SequenceRun  # noqa: PLC0415

        p = self.period_s
        end_tick, status, reason = walk.end_tick, walk.status, walk.reason
        events = list(walk.events)
        stop_tick = end_tick + 1  # the state after the last tick's write (kinematic: one write per tick)
        # where the joints are when it stops: the last tick's write when done; on an abort the controller holds where the joint
        # was measured on that tick (one tick behind the setpoint here)
        pose_tick = end_tick if status == "done" else end_tick - 1
        if outcome is not None and outcome.duration_s is not None:
            stop_tick = max(1, _ticks(outcome.duration_s, p))  # as long as the outcome says, ending where the plan ends
        if outcome is not None and outcome.status == "aborted":
            at = stop_tick if outcome.after_s is None else min(stop_tick, max(1, _ticks(outcome.after_s, p)))
            status, reason, stop_tick = "aborted", outcome.reason, at
            pose_tick = min(pose_tick, at - 2)
            events.append(Event(at * p, "injected", None, outcome.reason))
        fault = self._faults[0] if self._faults else None
        if fault is not None and fault.at_s - began < stop_tick * p - ROUND:
            self._faults.pop(0)
            at = max(1, _ticks(fault.at_s - began, p))
            status, reason, stop_tick = "aborted", fault.reason, min(stop_tick, at)
            pose_tick = min(pose_tick, stop_tick - 2)
            events.append(Event(stop_tick * p, "fault", None, fault.reason))
        run_status = {"done": "done", "aborted": "fault"}[status]
        result = JointCommandResult(status, reason, events=tuple(events))
        # run_sequence's own check (before each tick, on the state's clock): the first tick past max_seconds; the tick loop's clock
        # is a float sum of periods, so a limit on the grid itself already reads as passed
        past = None if max_seconds is None else math.floor(max_seconds / p - ROUND) + 1
        if past is not None and stop_tick - 1 >= past:
            stop_tick = past
            pose_tick = min(pose_tick, stop_tick - 1)
            run_status, result = "timeout", None
        q = np.array([walk.written(j, pose_tick) for j in hw.joint_names], dtype=float)
        tau = np.array([walk.effort(j, pose_tick) for j in hw.joint_names], dtype=float)
        self._set_joints(tuple(hw.joint_names), q, tau)
        self.t = began + stop_tick * p
        sim = stop_tick * p
        self.stats["sim_s"] += sim
        self._pace(sim)
        last = hw.read()
        self.stats["wall_s"] += time.perf_counter() - started
        steps = [(began + tick * p, name) for tick, name in walk.steps if tick < stop_tick]
        return SequenceRun(name=sequence.name, status=run_status, result=result, states=[first, last], steps=steps,
                           pace={"paced": False, "period_s": p, "late": 0, "max_late_s": 0.0, "played": True, "ticks": stop_tick})

    def _injected_ticked(self, run, began, outcome, fault, max_seconds):
        """A ticked plan with an injection: the tick loop ran up to the injection's time; its result becomes the injected abort."""
        from robot_msgs.control.joint_command_controller import Event, JointCommandResult  # noqa: PLC0415

        ended = float(run.states[-1].header.stamp) - began
        if fault is not None and run.status == "timeout" and fault.at_s - began <= ended + ROUND:
            self._faults.pop(0)
            status, reason = "aborted", fault.reason  # the tick loop reached the fault's time
        elif outcome is not None and outcome.status == "aborted":
            status, reason = "aborted", outcome.reason
        else:
            return run  # it ended on its own (or at the caller's max_seconds) before any injection was due
        events = (*(run.result.events if run.result is not None else ()), Event(ended, "injected", None, reason))
        run.status, run.result = "fault", JointCommandResult(status, reason, events=events)
        return run

    def _set_joints(self, joints: tuple[str, ...], q: np.ndarray, tau: np.ndarray) -> None:
        index = {j: i for i, j in enumerate(self.joints)}
        for joint, value, effort in zip(joints, q, tau):
            i = index[joint]
            self._q[i] = self._sign[i] * (value - self._offset[i])
            self._qd[i] = 0.0
            if self.config.cap_nm is not None:  # the per-tick rule's cap (write), so a jumped plan reports what a ticked one does
                effort = max(-float(self.config.cap_nm), min(float(self.config.cap_nm), float(effort)))
            self._tau[i] = self._sign[i] * effort


def _ignore(tick: Any, state: Any) -> None:
    pass


def _limit(*limits: float | None) -> float | None:
    found = [x for x in limits if x is not None]
    return max(0.0, min(found)) if found else None


def _ticks(seconds: float, period: float) -> int:
    """Ticks until `seconds` have passed on the controller's clock: the first k with k * period + 1e-9 >= seconds."""
    return max(0, math.ceil((seconds - ROUND) / period))


# ---------------------------------------------------------------------------------------------- the walk (closed form on the grid)

class _Segment:
    """What one joint was told from tick `start` on: a constant (hold / limp) or a ramp landing after `land` ticks."""

    __slots__ = ("start", "kind", "value", "target", "step", "land", "effort")

    def __init__(self, start: int, kind: str, value: float, target: float = math.nan, step: float = 0.0, land: int = 0,
                 effort: float = 0.0) -> None:
        self.start, self.kind, self.value, self.target, self.step, self.land, self.effort = start, kind, value, target, step, land, effort

    def at(self, tick: int) -> float:
        if self.kind != "ramp":
            return self.value
        k = tick - self.start
        if k >= self.land:
            return self.target
        return self.value + math.copysign(k * self.step, self.target - self.value)


class _Walk:
    """The plan walked tick-exactly: per joint the segments written, the end tick, the status and the condition events."""

    def __init__(self, q0: Mapping[str, float], period: float) -> None:
        self.q0, self.period = dict(q0), period
        self.segments: dict[str, list[_Segment]] = {j: [] for j in q0}
        self.end_tick, self.status, self.reason = 0, "done", ""
        self.events: list[Any] = []
        self.steps: list[tuple[int, str]] = []

    def segment(self, joint: str, tick: int) -> _Segment | None:
        for seg in reversed(self.segments[joint]):
            if seg.start <= tick:
                return seg
        return None

    def written(self, joint: str, tick: int) -> float:
        """The position the tick's write carried (kinematic: the next read); a joint no command reached keeps where it started."""
        seg = self.segment(joint, tick) if tick >= 0 else None
        return self.q0[joint] if seg is None else seg.at(tick)

    def measured(self, joint: str, tick: int) -> float:
        return self.written(joint, tick - 1)

    def effort(self, joint: str, tick: int) -> float:
        seg = self.segment(joint, tick)
        return 0.0 if seg is None else seg.effort


def _walk(sequence: Any, first: Any, joints: tuple[str, ...], period: float) -> _Walk | None:
    """Walk `sequence` from state `first` on the period grid as JointCommandController + KinematicConfig would tick it, or None when
    it holds a primitive this walk does not model (module docstring)."""
    from robot_msgs.control.joint_command import ALL_JOINTS, Elapsed, Reached, Settled  # noqa: PLC0415
    from robot_msgs.control.joint_command_controller import (  # noqa: PLC0415
        STALL,
        TIMEOUT_FACTOR,
        TIMEOUT_MARGIN_S,
        Event,
    )
    from robot_msgs.control.primitives import Command, Condition, Delay, InCollision, Stall  # noqa: PLC0415

    q0 = {name: float(value) for name, value in zip(first.name, first.position)}  # hw.read(): joint-named, joint frame
    if any(j not in q0 or not math.isfinite(q0[j]) for j in joints):
        return None
    walk = _Walk({j: q0[j] for j in joints}, period)
    tick = 0
    last_step = None
    fastest = 0.0  # the largest ramp step, for the fail predicates' lead check
    program = sequence.primitives
    for primitive in program:
        if isinstance(primitive, Command):
            if primitive.reduce is not None:
                return None
            for command in primitive.commands:
                targets = joints if command.joint == ALL_JOINTS else (command.joint,)
                if any(j not in walk.segments for j in targets):
                    return None
                for joint in targets:
                    seg = _apply(walk, joint, command, tick, STALL.lead)
                    if seg is None:
                        return None
                    fastest = max(fastest, seg.step)
                    walk.segments[joint].append(seg)
            continue
        name = getattr(primitive, "name", "")
        if name != last_step:
            walk.steps.append((tick, name))
            last_step = name
        if isinstance(primitive, Delay):
            tick += _ticks(primitive.seconds, period)
            continue
        if not isinstance(primitive, Condition) or primitive.record is not None or primitive.sample is not None:
            return None
        for fail in primitive.fail:
            rule = fail.predicate
            if isinstance(rule, InCollision) and rule.effort is None:
                lead = STALL.lead
            elif isinstance(rule, Stall):
                lead = rule.lead
            else:
                return None
            if fastest >= lead:  # kinematic lags one tick: a ramp stepping this far per tick reads as a stall
                return None
        done = []
        expected = 0.0
        for predicate in primitive.until:
            if isinstance(predicate, Elapsed):
                done.append(tick + _ticks(predicate.duration, period))
                expected = max(expected, predicate.duration)
            elif isinstance(predicate, Reached):
                done.append(max(_reached(walk, j, predicate, tick, period) for j in predicate.joints))
            elif isinstance(predicate, Settled):
                if predicate.measure == "position":
                    found = [_settled_by_position(walk, j, predicate, tick, period) for j in predicate.joints]
                    if any(f is None for f in found):
                        return None
                    done.append(max(found))
                else:  # every write here carries velocity 0 (ramps and holds wire none), so it holds from the first tick
                    done.append(tick + _ticks(predicate.dwell, period))
            else:
                return None
            for joint in predicate.watched():
                seg = walk.segment(joint, tick) if joint in walk.segments else None
                if seg is not None and seg.kind == "ramp" and seg.step > 0.0:
                    remaining = abs(seg.target - seg.at(tick))
                    expected = max(expected, remaining / (seg.step / period))
        finish = max(done) if primitive.mode == "all" else min(done)
        timeout = primitive.timeout if primitive.timeout is not None else TIMEOUT_FACTOR * expected + TIMEOUT_MARGIN_S
        gives_up = tick + _ticks(timeout, period)
        if finish > gives_up:
            walk.end_tick, walk.status = gives_up, "aborted"
            walk.reason = (f"timeout: step {name!r} was not done within {timeout:.2f} s "
                           f"(waiting on {', '.join(type(p).__name__ for p in primitive.until)})")
            walk.events.append(Event(gives_up * period, "timeout", None, name))
            return walk
        tick = finish
        walk.events.append(Event(tick * period, "condition", None, f"{name}: done"))
    walk.end_tick = tick
    walk.reason = f"finished all {len(program)} primitives"
    return walk


def _apply(walk: _Walk, joint: str, command: Any, tick: int, lead: float) -> _Segment | None:
    """The segment JointCommandController._apply_one starts for this command at this tick, or None when it is not modelled here."""
    mode = command.mode
    cap = math.inf if command.max_effort is None else float(command.max_effort)
    effort = max(-cap, min(cap, float(command.feedforward_effort)))
    measured = walk.measured(joint, tick)
    if mode in ("limp", "stop", "brake"):
        return _Segment(tick, "limp", measured)  # nothing written: the joint stays where the last write left it
    if mode not in ("hold", "position", "move_by"):
        return None
    # JointCommandController._start_of: the previous setpoint when that drive is settled and within the stall lead, else measured
    start = measured
    seg = walk.segment(joint, tick)
    if seg is not None and seg.kind != "limp" and (seg.kind == "hold" or tick - seg.start >= seg.land):
        setpoint = seg.at(tick)
        if abs(setpoint - measured) < lead:
            start = setpoint
    if mode == "hold":
        return _Segment(tick, "hold", start, start, effort=effort)
    if command.speed is None or not command.speed > 0.0:
        return None
    target = float(command.position) if mode == "position" else start + float(command.distance)
    step = float(command.speed) * walk.period
    distance = abs(target - start)
    land = math.ceil(distance / step - ROUND) if distance > 0.0 else 0
    return _Segment(tick, "ramp", start, target, step, max(0, land), effort)


def _reached(walk: _Walk, joint: str, predicate: Any, begin: int, period: float) -> float:
    """JointCommandController's Reached on one joint: the setpoint on its target and the measured position within tolerance (velocity
    is 0 on every write here), for `dwell`; the timer adds nothing on the tick the wait begins."""
    seg = walk.segment(joint, begin) if joint in walk.segments else None
    if seg is None or seg.kind == "limp":
        return math.inf  # no setpoint (NaN never equals its target): never reached
    target = seg.target if seg.kind == "ramp" else seg.value
    here = max(begin, seg.start + (seg.land if seg.kind == "ramp" else 0))
    if abs(walk.measured(joint, here) - target) > predicate.tolerance:
        here += 1  # one tick later the read is the target itself
    count = _ticks(predicate.dwell, period)
    return begin + count if here == begin else here + count - 1


def _settled_by_position(walk: _Walk, joint: str, predicate: Any, begin: int, period: float) -> int | None:
    """robot_msgs spread_settled on the measured positions sampled from the tick the wait begins: the first tick whose window covers
    `dwell` with a peak-to-peak spread within speed x dwell."""
    k = _ticks(predicate.dwell, period)
    limit = predicate.speed * predicate.dwell + 1e-12
    seg = walk.segment(joint, begin)
    tick = begin + k
    if seg is not None and seg.kind == "ramp" and seg.step > 0.0:
        # skip ahead to the first window that can hold at most limit / step ticks of the ramp's motion
        tick = max(tick, seg.start + seg.land + k + 1 - int(limit / seg.step) - 1)
    for _ in range(4 * k + 8):
        if _spread(walk, joint, tick - k - 1, tick - 1) <= limit:
            return tick
        tick += 1
    return None


def _spread(walk: _Walk, joint: str, low: int, high: int) -> float:
    """max - min of the written positions over ticks low..high: each segment is monotone, so its ends bound it."""
    points = [walk.written(joint, low), walk.written(joint, high)]
    for seg in walk.segments[joint]:
        if low < seg.start <= high:
            points += [walk.written(joint, seg.start - 1), walk.written(joint, seg.start)]
        if seg.kind == "ramp" and low < seg.start + seg.land <= high:
            points.append(walk.written(joint, seg.start + seg.land))
    return max(points) - min(points)


__all__ = ["Fault", "MockBackend", "MockConfig", "Outcome"]
