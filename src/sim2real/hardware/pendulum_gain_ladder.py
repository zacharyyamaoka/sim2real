"""The CAN 11 gain ladder of 2026-12-10 replayed on a rack twin: does the twin say what the real board said?

    from sim2real.hardware import pendulum_gain_ladder as ladder
    rungs = ladder.load_rungs()                       # the committed fixture (plans, real verdicts, real oscillation windows)
    result = ladder.replay(rungs["r4_700_5dps"], twin)  # a bam_rack_twin TwinParameters; -> RungReplay (verdict, holds, Hz)

The real trial (Pendulum Milestone 2, first real-board trial; evidence /archive/datasets/bam_rig/rack_2026-12-10/m2_can11_config/,
runner code/can11_gain_rung.py) ran PD + gravity feed-forward at four position gains (127.3, 254.6, 509.3, 700 N.m/rad, kd scaled
17.2 / 700) through slow min-jerk moves of +-3 deg (and +-5, +-10) at 5 or 10 deg/s, 100 Hz host, ki 0 on the wire. Its verdicts:
127.3 and 254.6 quiet; 509.3 quiet at 5 deg/s, oscillating in 10 deg/s moves; 700 limit-cycling in the first 5 deg/s move.
The twin of record (bam_rack_twin record_twin(11)) holds 700 quietly. This module is the ruler that says so.

What is replayed is exactly what the runner sent: its commands are a pure function of the plan (built before the loop, never from a
reading), so this file rebuilds them with the runner's own min-jerk plan, its gravity feed-forward at the PLANNED pose, the part's slew
limit from the resting start, the rung's kp / kd sent as the board's own gains (scale 1, as the real board held them), ilimit 0 and the
4 N.m per-move cap. The board's frame is kept: the twin's gravity bottom is put at the board's bottom of record (15.05 deg).

The verdict is the runner's own, word for word (`QUIET`, `rest_window_stats`, the live guards that stop a run): a rest window is a hold
past its first 1.0 s; NOISY if velocity sign flips (|v| > 1 deg/s) >= 4/s, torque std > 0.25 N.m, position peak-to-peak > 0.20 deg
or speed RMS > 2 deg/s; STOPPED by torque std > 1.0 N.m over the last 0.2 s of any segment, or by the hold guard (torque std > 0.6 N.m
or speed RMS > 5 deg/s over 0.5 s of a hold), or a tracking error over 3 deg. Not replayed: the runner's "limit code on 20 consecutive
cycles" stop (a twin has no limit code; no real run stopped on it), the bus voltage and temperature stops.

The oscillation frequency is measured the same way on the real rows and on the twin's (`oscillation_hz`): the torque over the first
0.2 s window whose std passes the 1.0 N.m stop guard and 1.0 s after it, detrended, from its alternating peaks and troughs (None
under four: too few cycles). Caveat: the rows are 100 Hz samples, so a 87.5 Hz motion would read as 12.5 Hz; the position
and speed amplitudes (0.3 deg peak to peak, about 20 deg/s) fit a 10-20 Hz motion of the whole link, not an aliased buzz.
Angles in degrees at the edges (fixture, results); SI inside.
"""

from __future__ import annotations

import dataclasses
import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

FIXTURE = Path(__file__).resolve().parents[3] / "tests" / "fixtures" / "can11_gain_ladder_2026-12-10.json"
PERIOD_S = 0.01
# the runner's criterion (can11_gain_rung.py QUIET, LIVE, LIVE_ANY, SETTLE_S, --abort-deg default), copied value for value
QUIET = {"flip_speed_deg_s": 1.0, "flips_per_s": 4.0, "torque_std_nm": 0.25, "position_pp_deg": 0.20, "speed_rms_deg_s": 2.0}
LIVE = {"window_cycles": 50, "torque_std_nm": 0.6, "speed_rms_deg_s": 5.0}
LIVE_ANY = {"window_cycles": 20, "torque_std_nm": 1.0}
SETTLE_S = 1.0
ABORT_DEG = 3.0
# the oscillation window: onset = the first 0.2 s window whose torque std passes the runner's any-segment stop guard (N.m); the
# frequency is read over that window and AFTER_ONSET_S past it (on the real 700 rung the move's 12-13 Hz became 9.5-10 Hz once the
# hold began 0.7 s after the onset, so the window takes both, as a median)
ONSET_STD_NM = LIVE_ANY["torque_std_nm"]
AFTER_ONSET_S = 1.0
# an extreme counts when it stands this many standard deviations of the window off zero. WHY half and not one: a twin that runs
# away pins at the cap within a cycle, and the pinned samples' std hides the growing cycles before them
EXTREME_FLOOR_STD = 0.5


# ── the plan and the commands (the runner's build_plan / plan_at / min_jerk) ───────────────────────────────────────────────


def min_jerk(u: float) -> tuple[float, float]:
    u = min(1.0, max(0.0, u))
    return u**3 * (10.0 - 15.0 * u + 6.0 * u**2), 30.0 * u**2 * (1.0 - u) ** 2


def plan_at(plan: list[dict], t: float) -> tuple[int, float, float]:
    """(segment index, offset rad, offset speed rad/s) at plan time t; past the end: the last hold. `plan` in rad."""
    elapsed = 0.0
    for index, segment in enumerate(plan):
        if t < elapsed + segment["seconds"]:
            if segment["kind"] == "hold":
                return index, segment["at"], 0.0
            s, ds = min_jerk((t - elapsed) / segment["seconds"])
            span = segment["to"] - segment["from"]
            return index, segment["from"] + span * s, span * ds / segment["seconds"]
        elapsed += segment["seconds"]
    return len(plan) - 1, plan[-1]["at"], 0.0


@dataclass(frozen=True)
class Rung:
    """One real run of the ladder, as the fixture keeps it (degrees as the timeline wrote them)."""

    key: str
    source: str
    sha256: str
    kp_nm_rad: float
    kd_nm_s_rad: float
    feedforward: bool
    gravity_nm: float
    cap_nm: float
    max_speed_deg_s: float
    start_deg: float
    bottom_deg: float
    plan: tuple[dict, ...]  # the timeline's plan: at/from/to in deg offsets from the bottom
    real: dict  # the real run's verdict, stop reason, rest windows, worst hold error, oscillation window rows
    expect_quiet: bool
    # WHY per rung: the runner's any-segment buzz guard (torque std > 1.0 N.m over 0.2 s) was "added after rung 4" (its WHY):
    # the 700 rung and the runs before it had only the hold guard, which let the real 700 limit cycle run 2.2 s (its 12.5 Hz)
    any_segment_guard: bool = True

    @property
    def plan_rad(self) -> list[dict]:
        return [{**s, **{k: math.radians(s[k]) for k in ("at", "from", "to") if k in s}} for s in self.plan]

    @property
    def ticks(self) -> int:
        return int(round(sum(s["seconds"] for s in self.plan) / PERIOD_S))

    def commands(self) -> list[dict]:
        """Per tick: segment, target (rad, board frame), sent position (after the part's slew limit), velocity, feed-forward."""
        bottom, start = math.radians(self.bottom_deg), math.radians(self.start_deg)
        step = math.radians(self.max_speed_deg_s) * PERIOD_S
        plan = self.plan_rad
        out, sent = [], start
        for tick in range(self.ticks):
            index, offset, speed = plan_at(plan, tick * PERIOD_S)
            target = bottom + offset
            sent = sent + max(-step, min(step, target - sent))
            ff = self.gravity_nm * math.sin(target - bottom) if self.feedforward else 0.0
            out.append({"segment": index, "target": target, "sent": sent, "velocity": speed, "feedforward": ff})
        return out


def load_rungs(path: Path | str = FIXTURE) -> dict[str, Rung]:
    data = json.loads(Path(path).read_text())
    return {r["key"]: Rung(**{**r, "plan": tuple(r["plan"])}) for r in data["rungs"]}


# ── the verdict (the runner's summarize, reduced to what a twin has) ────────────────────────────────────────────────────────


def _std(values) -> float:
    return float(np.std(np.asarray(values, dtype=float))) if len(values) >= 2 else 0.0


def _rms(values) -> float:
    return float(math.sqrt(np.mean(np.square(np.asarray(values, dtype=float))))) if len(values) else 0.0


def rest_window_stats(rows: list[dict]) -> dict:
    """can11_gain_rung.rest_window_stats, rows of one hold past its settle time (read_deg, target_deg, speed_deg_s, torque_nm)."""
    if len(rows) < 20:
        return {"samples": len(rows), "quiet": None, "why": "too few samples"}
    speed = [r["speed_deg_s"] for r in rows]
    torque = [r["torque_nm"] for r in rows]
    position = [r["read_deg"] for r in rows]
    error = [r["read_deg"] - r["target_deg"] for r in rows]
    signs = [math.copysign(1.0, v) for v in speed if abs(v) > QUIET["flip_speed_deg_s"]]
    flips = sum(1 for a, b in zip(signs, signs[1:]) if a != b)
    seconds = len(rows) * PERIOD_S
    out = {"samples": len(rows), "flips_per_s": round(flips / seconds, 2), "torque_std_nm": round(_std(torque), 4),
           "torque_mean_nm": round(float(np.mean(torque)), 4), "position_pp_deg": round(max(position) - min(position), 4),
           "speed_rms_deg_s": round(_rms(speed), 3), "error_mean_deg": round(float(np.mean(error)), 4),
           "error_worst_deg": round(max(error, key=abs), 4)}
    reasons = []
    if out["flips_per_s"] >= QUIET["flips_per_s"]:
        reasons.append("flips")
    if out["torque_std_nm"] > QUIET["torque_std_nm"]:
        reasons.append("torque std")
    if out["position_pp_deg"] > QUIET["position_pp_deg"]:
        reasons.append("position pp")
    if out["speed_rms_deg_s"] > QUIET["speed_rms_deg_s"]:
        reasons.append("speed rms")
    out["quiet"], out["why"] = not reasons, "; ".join(reasons)
    return out


def oscillation_hz(t_s, torque_nm) -> float | None:
    """The frequency of the first oscillation in a torque trace (module WHY): the 0.2 s window whose torque std passes the runner's 1.0 N.m stop guard and AFTER_ONSET_S past it: 1 / twice the median time
    between alternating extremes (a peak above +0.5 std, a trough below -0.5 std). None when no window passes the guard or fewer than four
    extremes stand out (under two cycles: too few to name a frequency).

    WHY peaks and not a sine fit: the real 700 rung's first cycles ride on a min-jerk move's torque, and a single sine explained 30 % of
    them; the peaks (0.06-0.10 s apart) are unambiguous."""
    t = np.asarray(t_s, dtype=float)
    x = np.asarray(torque_nm, dtype=float)
    keep = np.isfinite(x)
    t, x = t[keep], x[keep]
    width = LIVE_ANY["window_cycles"]
    onset = next((i for i in range(width, len(x) + 1) if np.std(x[i - width:i]) > ONSET_STD_NM), None)
    if onset is None:
        return None
    begin, end = onset - width, min(len(x), onset + int(round(AFTER_ONSET_S / PERIOD_S)))
    t, x = t[begin:end], x[begin:end]
    x = x - np.polyval(np.polyfit(t, x, 1), t)
    floor = EXTREME_FLOOR_STD * float(np.std(x))
    extremes: list[tuple[float, float]] = []  # (t, value), alternating sign: a peak above +floor, a trough below -floor
    for i in range(1, len(x) - 1):
        top = x[i] > floor and x[i] > x[i - 1] and x[i] >= x[i + 1]
        bottom = x[i] < -floor and x[i] < x[i - 1] and x[i] <= x[i + 1]
        if not (top or bottom):
            continue
        if extremes and (extremes[-1][1] > 0) == (x[i] > 0):
            if abs(x[i]) > abs(extremes[-1][1]):
                extremes[-1] = (t[i], x[i])
            continue
        extremes.append((t[i], x[i]))
    if len(extremes) < 4:
        return None
    half = float(np.median(np.diff([e[0] for e in extremes])))
    return round(1.0 / (2.0 * half), 2)


def judge(rung: Rung, rows: list[dict], stop_reason: str | None) -> dict:
    """The run's verdict as the runner writes it, plus the worst hold error and the oscillation frequency."""
    settle = int(round(SETTLE_S / PERIOD_S))
    windows = []
    for index, segment in enumerate(rung.plan):
        mine = [r for r in rows if r["segment"] == index]
        if segment["kind"] != "hold" or not mine:
            continue
        stats = rest_window_stats(mine[settle:])
        stats.update(segment=index, label=segment["label"])
        windows.append(stats)
    judged = [w for w in windows if w.get("quiet") is not None]
    completed = stop_reason is None and len(rows) == rung.ticks
    quiet = bool(judged) and all(w["quiet"] for w in judged) and completed
    verdict = "QUIET" if quiet else "STOPPED" if stop_reason else "NOISY" if judged else "NO DATA"
    worst = max((abs(w["error_worst_deg"]) for w in judged), default=None)
    return {"verdict": verdict, "stop_reason": stop_reason, "rest_windows": windows, "hold_error_worst_deg": worst,
            "oscillation_hz": oscillation_hz([r["t_s"] for r in rows], [r["torque_nm"] for r in rows]),
            "peak_abs_torque_nm": round(max((abs(r["torque_nm"]) for r in rows), default=0.0), 4), "cycles": len(rows)}


# ── the replay ──────────────────────────────────────────────────────────────────────────────────────────────────────────────


@dataclass
class RungReplay:
    key: str
    verdict: str
    stop_reason: str | None
    hold_error_worst_deg: float | None
    oscillation_hz: float | None
    peak_abs_torque_nm: float
    cycles: int
    rest_windows: list = field(default_factory=list)
    rows: list = field(default_factory=list, repr=False)

    def summary(self) -> dict:
        d = dataclasses.asdict(self)
        d.pop("rows")
        return d


def _pid(kp_nm_rad: float, kd_nm_s_rad: float):
    """The board's gains as the real board held them for the rung (flashed or in RAM), integrator off."""
    from . import pendulum  # noqa: PLC0415

    return dataclasses.replace(pendulum.board_pid(), kp=kp_nm_rad * 2.0 * math.pi, kd=kd_nm_s_rad * 2.0 * math.pi, ki=0.0, ilimit=0.0)


def replay(rung: Rung, twin: Any, *, keep_rows: bool = False, guards: bool = True, physics_dt_s: float | None = None,
           scene_dir: str | None = None) -> RungReplay:
    """Play `rung`'s commands on `twin` (a bam_rack_twin TwinParameters) through sim2real's MuJoCo HardwareInterface, read every
    cycle, stop as the runner would (`guards`), and judge it with the runner's criterion. Needs bam_rack_twin (its venv).

    WHY the read torque is clipped to the cap: with `encoder_pll_hz` set the backend reports the PID's request plus the PLL's
    correction, before the firmware's clamp, while a real board reports the torque of its measured current, which the clamp bounds.
    The judge must read the torque a board would report (a request of 40 N.m under a 4 N.m cap is 4 N.m of motion, not 40).
    `scene_dir`: where the backend writes the twin's scene (default its shared cache; give each process its own when several
    processes build the same new twin at once, or one reads the file another is still writing)."""
    from robot_msgs.control import HardwareInterface, ServoCommand  # noqa: PLC0415

    from . import pendulum  # noqa: PLC0415
    from .mujoco import MujocoConfig  # noqa: PLC0415

    bottom = math.radians(rung.bottom_deg)
    offset = float(twin.gravity_bottom_rad) - bottom  # the twin's physical frame = board + offset
    config = MujocoConfig(period_s=PERIOD_S, initial_rad=math.radians(rung.start_deg), frame_offset_rad=offset, integral_scale=0.0,
                          watchdog_s=0.5, pid=_pid(rung.kp_nm_rad, rung.kd_nm_s_rad), cap_nm=rung.cap_nm, physics_dt_s=physics_dt_s,
                          **({} if scene_dir is None else {"scene_dir": str(scene_dir)}))
    names = (pendulum.JOINT,)
    rows: list[dict] = []
    stop: str | None = None
    any_torque: list[float] = []
    hold_torque: list[float] = []
    hold_speed: list[float] = []
    starts: dict[int, int] = {}
    plan = rung.plan
    settle = int(round(SETTLE_S / PERIOD_S))
    hw = HardwareInterface.from_robot_description(None, config, config=pendulum.ROBOT_CONFIG, parameters=twin)
    with hw:
        for tick, c in enumerate(rung.commands()):
            starts.setdefault(c["segment"], tick)
            hw.write(ServoCommand(name=names, position=np.array([c["sent"]]), velocity=np.array([c["velocity"]]),
                                  feedforward_effort=np.array([c["feedforward"]]), stiffness=np.array([rung.kp_nm_rad]),
                                  damping=np.array([rung.kd_nm_s_rad]), max_effort=np.array([rung.cap_nm])))
            s = hw.read()
            q, v = float(s.position[0]), float(s.velocity[0])
            torque = max(-rung.cap_nm, min(rung.cap_nm, float(s.effort[0])))
            rows.append({"tick": tick, "t_s": tick * PERIOD_S, "segment": c["segment"], "target_deg": math.degrees(c["target"]),
                         "sent_deg": math.degrees(c["sent"]), "read_deg": math.degrees(q), "speed_deg_s": math.degrees(v),
                         "torque_nm": torque})
            if not guards:
                continue
            any_torque = (any_torque + [torque])[-LIVE_ANY["window_cycles"]:]
            in_hold = plan[c["segment"]]["kind"] == "hold"
            if in_hold and tick - starts[c["segment"]] >= settle:
                hold_torque = (hold_torque + [torque])[-LIVE["window_cycles"]:]
                hold_speed = (hold_speed + [v])[-LIVE["window_cycles"]:]
            else:
                hold_torque, hold_speed = [], []
            if rung.any_segment_guard and len(any_torque) == LIVE_ANY["window_cycles"] and _std(any_torque) > LIVE_ANY["torque_std_nm"]:
                stop = f"live buzz guard (any segment) at t={tick * PERIOD_S:.2f} s"
            elif abs(q - c["sent"]) > math.radians(ABORT_DEG):
                stop = f"tracking error at t={tick * PERIOD_S:.2f} s"
            elif len(hold_torque) == LIVE["window_cycles"] and (
                    _std(hold_torque) > LIVE["torque_std_nm"] or math.degrees(_rms(hold_speed)) > LIVE["speed_rms_deg_s"]):
                stop = f"live buzz guard at t={tick * PERIOD_S:.2f} s"
            if stop:
                break
    found = judge(rung, rows, stop)
    return RungReplay(key=rung.key, verdict=found["verdict"], stop_reason=stop, hold_error_worst_deg=found["hold_error_worst_deg"],
                      oscillation_hz=found["oscillation_hz"], peak_abs_torque_nm=found["peak_abs_torque_nm"], cycles=found["cycles"],
                      rest_windows=found["rest_windows"], rows=rows if keep_rows else [])


# ── the candidate twins (opt-in overlays on bam_rack_twin's twin of record; nothing else in sim2real reads these) ─────────────
#
# WHY none is "the realistic twin" yet (docs/peps/0003): no overlay found so far passes tests/test_pendulum_gain_ladder.py. Each is
# kept, named and scored so a consumer that wants a harsher plant than the record can opt into one knowing what it gets wrong.
GAP_3_ARCMIN_RAD = math.radians(3.0 / 60.0)  # robotparts stepperonline-ad60-g10-d14: "BACKLASH@NO-LOAD(arcmin) 3"
# WHY: the twin of record's current_limit (0.732 N.m/A x 4.0 A = 2.93 N.m) is the old 4 A schedule's; the board holds
# servo.max_current_A 20 (config_writes/*-before-whole.cfg, 2026-12-10), so the record cannot hold the link past ~39 deg
BOARD_CURRENT_LIMIT = (0.731975004868032, 20.0)
CANDIDATES: dict[str, dict] = {
    # the twin of record as it is (bam_rack_twin record_twin(11)): quiet at every gain; the red baseline
    "record": {},
    # the record with the board's own 20 A current limit (no dynamics change on the ladder: every rung within 0.0001 deg)
    "record_i20": {"current_limit": BOARD_CURRENT_LIMIT},
    # a feedback-estimate lag: the board's PLL at 28 Hz instead of its configured 200 (motor_position.sources.0.pll_filter_hz).
    # Reproduces the noisy rungs' onset (3.42 / 2.88 / 0.19 s vs real 3.19 / 3.02 / 0.19 s) and their 12.5 Hz; wrong on the 509
    # slow return from 2.9 deg (twin noisy, real quiet) and 31 % low on the 127 hold error. On 700 the twin stops on a runaway
    # ("tracking error at t=3.42 s", torque at the cap) where the real joint swung -0.134..+0.044 deg: the onset compares a runaway
    # abort with a first swing, and the ruler checks neither amplitude nor stop kind. The lag is 7x the configured one: a
    # stand-in for a lag the twin does not model, not a measured setting
    "lag28": {"encoder_pll_hz": 28.0, "current_limit": BOARD_CURRENT_LIMIT},
    # the gear gap with the encoder on the motor (two-mass, link-side friction) and the configured 200 Hz PLL: every verdict right,
    # but only at 4x the datasheet rotor inertia (0.12 of the axis, vs 0.025-0.037 from JMC + AD60), stops 40.7 / 43.6 / 7.6 s late
    # (43.69 / 43.76 / 10.81 s vs real 3.02 / 0.19 / 3.19 s) and the 700 oscillation 2.94 Hz (6.25 Hz with the other current limit), not 12.5
    "gap3_rotor12": {"encoder_pll_hz": 200.0, "backlash_rad": GAP_3_ARCMIN_RAD, "rotor_inertia_fraction": 0.12,
                     "output_friction_fraction": 1.0, "current_limit": BOARD_CURRENT_LIMIT},
}


def candidate_twin(name: str, base: Any = None):
    """The twin of record (or `base`) with candidate `name`'s overlay: a bam_rack_twin TwinParameters. Needs bam_rack_twin."""
    if base is None:
        from bam_rack_twin import schedule  # noqa: PLC0415

        base = schedule.record_twin(11)[1]
    overlay = dict(CANDIDATES[name])
    lugre = overlay.pop("friction_lugre", None)
    if lugre:
        overlay["friction_lugre"] = dataclasses.replace(base.friction_lugre, **lugre)
    return dataclasses.replace(base, **overlay)


__all__ = ["CANDIDATES", "candidate_twin", "FIXTURE", "Rung", "RungReplay", "judge", "load_rungs", "oscillation_hz", "replay", "rest_window_stats"]
