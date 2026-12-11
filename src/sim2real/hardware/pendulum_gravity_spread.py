"""Does a CAN 11 twin give the slow calibration's gravity the spread the real joint gives it? (docs/peps/0004)

The real joint (Milestone 2 waves 3 + 4, six runs of robot_skills' SlowCalibratePendulum at 254.6 N.m/rad, +-8 deg cruise at 3, 5,
8 deg/s, fitted with robot_skills' fit_slow_sweep over +-6 deg): gravity 4.06, 4.31, 4.04, 4.58, 4.52, 3.82 N.m, a relative spread
of 7.1 % (one standard deviation), and a fit residual of 0.10-0.17 N.m RMS. The twin of record gives back its hidden gravity within
0.01 %: a calibration proven on it says nothing about the real joint's 2 % gate. This module replays the real run's commands on a
candidate twin and fits the result the same way, so the two can be compared copy for copy.

    rows = replay(candidate("ripple_measured", copy=3))        # the real commands on that twin, read every cycle
    found = fit(rows)                                          # robot_skills' fit_slow_sweep on the replay's legs

A candidate is a twin (bam_rack_twin TwinParameters) plus what the replay adds on reading (`reading_noise_nm`). Each copy of a
candidate takes its measured terms from one real run (`copy` 0-5), so a candidate's six copies are the six real runs' conditions.
"""

from __future__ import annotations

import dataclasses
import json
import math
from dataclasses import dataclass
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import numpy as np

FIXTURE = Path(__file__).resolve().parents[3] / "tests" / "fixtures" / "can11_gravity_spread_2026-12-11.json"
JOINT = "can11_hinge"
ABORT_DEG = 3.0  # the runner's tracking stop (pendulum_gain_ladder.ABORT_DEG)


def load(path: Path | str = FIXTURE) -> dict:
    return json.loads(Path(path).read_text())


@dataclass(frozen=True)
class Candidate:
    """A twin to replay on, and what the reading adds. `name` says which overlay; `copy` which real run's measured terms it took."""

    name: str
    copy: int
    twin: Any
    reading_noise_nm: float = 0.0
    seed: int = 0
    zero_error_rad: float = 0.0  # the board's bottom of record off the twin's physical bottom (a per-boot zero error)


def ripple_of(measured: dict, run: dict):
    """The real run's rotor-locked ripple at k = 5 per rotor turn, as a bam_rack_twin TorqueRipple (output frame, board zero).

    WHY the sign is the fitted one: TorqueRipple.torque_nm is the torque the MOTOR adds to slide past q, and the board's torque is
    the motor's, so the board-torque residual the fixture fitted IS torque_nm(q)."""
    from bam_rack_twin.twin import TorqueRipple  # noqa: PLC0415

    r = run["ripple_k5"]
    return TorqueRipple(rotor_per_output=float(measured["rotor_per_output"]), harmonics=(int(measured["ripple_harmonic"]),),
                        cos_nm=(float(r["cos_nm"]),), sin_nm=(float(r["sin_nm"]),))


# WHY each candidate (docs/peps/0004 has the evidence):
#   record           the twin of record as it is (schedule.record_twin(11))
#   ripple_measured  + the copy's real run's k = 5 rotor ripple (amplitude and phase as fitted on that run)
#   ripple_noise     + that ripple and the measured torque-reading noise (still windows' torque std, white, per cycle)
#   noise_only       + the reading noise alone: does noise without the ripple explain the spread?
#   ripple_fixed     + the six runs' MEAN ripple on every copy, and the noise: does a ripple whose phase does not move explain it?
#   zero_error       + the noise and the bottom of record off the twin's bottom by the two boots' measured difference (0.118 deg,
#                    alternating sign per copy): does a per-boot zero error explain it?
#   ripple_noise_friction  ripple_noise + the real joint's measured friction curve (MEASURED_FRICTION): the realistic twin a slow
#                    bring-up's Coulomb is graded on (robot_skills' realistic-twin bring-up test)
CANDIDATE_NAMES = ("record", "ripple_measured", "ripple_noise", "noise_only", "ripple_fixed", "zero_error", "ripple_noise_friction")

# WHY these numbers (2026-12-11; Zach, 2026-12-10: "make sure you are achiving everything perflect in sim first"): the LuGre steady
# curve g(v) = Fc + (Fs - Fc) exp(-(v / vs)^2), plus the twin of record's own joint damping (0.15 N.m.s/rad, kept), solved exactly
# through the real joint's pooled slow-sweep friction at 3 / 5 / 8 deg/s (0.7565 / 0.7417 / 0.7195 N.m,
# /archive/datasets/bam_rig/rack_2026-12-10/m2_can11_config/friction_ff/analysis/sweep_fit.json, three real runs). The real joint
# weakens with speed in this range; the twin of record (Fs 0.60, Fc 0.75, vs 0.3 rad/s) strengthens. Above 8 deg/s (unmeasured)
# the curve is an extrapolation. The bristle stiffness and damping (sigma0, sigma1) stay the record's.
MEASURED_FRICTION = {"static_nm": 0.76278, "coulomb_nm": 0.66969, "stribeck_speed_rad_s": 0.12904}


def with_measured_friction(twin: Any) -> Any:
    """`twin` with the real joint's measured friction curve (MEASURED_FRICTION) in place of its LuGre steady curve."""
    return dataclasses.replace(twin, friction_lugre=dataclasses.replace(twin.friction_lugre, **MEASURED_FRICTION))


def steady_friction_nm(twin: Any, speed_rad_s: float) -> float:
    """The friction torque steady sliding at `speed_rad_s` meets on `twin`: its LuGre g(v) plus its joint damping times v."""
    return float(twin.friction_lugre.steady_nm(abs(speed_rad_s))) + float(twin.damping_nm_s_rad) * abs(speed_rad_s)


def coulomb_at_sweep_speeds(twin: Any, speeds_deg_s: tuple[float, ...]) -> float:
    """The Coulomb a perfect slow fit finds on `twin`: the intercept of the line through its steady friction at `speeds_deg_s`.

    WHY this and not the LuGre coulomb_nm (2026-12-11): fit_slow_sweep models friction as Fc + Fv |v| over the speeds it swept, and
    the record and the feed-forward use exactly that line. A twin's coulomb_nm is an asymptote above its Stribeck speed that a
    sweep inside the real 10 deg/s envelope never reaches (the twin of record: 0.75 there, 0.59 met)."""
    speeds = np.radians(np.asarray(speeds_deg_s, float))
    friction = np.array([steady_friction_nm(twin, v) for v in speeds])
    intercept, _slope = np.linalg.lstsq(np.c_[np.ones(len(speeds)), speeds], friction, rcond=None)[0]
    return float(intercept)
# the one candidate that passes tests/test_pendulum_gravity_spread.py (docs/peps/0004): opt-in, the twin of record is unchanged
REALISTIC = "ripple_noise"


def candidate(name: str, copy: int, data: dict | None = None, base: Any = None) -> Candidate:
    if name not in CANDIDATE_NAMES:
        raise ValueError(f"unknown candidate {name!r}; known: {CANDIDATE_NAMES}")
    data = load() if data is None else data
    if base is None:
        from bam_rack_twin import schedule  # noqa: PLC0415

        base = schedule.record_twin(11)[1]
    run = data["real_runs"][copy]
    twin = base
    if name in ("ripple_measured", "ripple_noise", "ripple_noise_friction"):
        twin = dataclasses.replace(base, torque_ripple=ripple_of(data["measured"], run))
    if name == "ripple_noise_friction":
        twin = with_measured_friction(twin)
    if name == "ripple_fixed":
        from bam_rack_twin.twin import TorqueRipple  # noqa: PLC0415

        runs = data["real_runs"]
        twin = dataclasses.replace(base, torque_ripple=TorqueRipple(
            rotor_per_output=float(data["measured"]["rotor_per_output"]), harmonics=(int(data["measured"]["ripple_harmonic"]),),
            cos_nm=(float(np.mean([r["ripple_k5"]["cos_nm"] for r in runs])),), sin_nm=(float(np.mean([r["ripple_k5"]["sin_nm"] for r in runs])),)))
    zero_error = 0.0
    if name == "zero_error":
        bottoms = [r["bottom_deg"] for r in data["real_runs"]]
        zero_error = math.radians(max(bottoms) - min(bottoms)) * (1.0 if copy % 2 else -1.0)
    noisy = name in ("ripple_noise", "noise_only", "ripple_fixed", "zero_error", "ripple_noise_friction")
    noise = float(data["measured"]["reading_noise_nm"]) if noisy else 0.0
    return Candidate(name=name, copy=copy, twin=twin, reading_noise_nm=noise, seed=1000 + copy, zero_error_rad=zero_error)


def replay(cand: Candidate, data: dict | None = None, *, physics_dt_s: float | None = None, scene_dir: str | None = None) -> dict:
    """Play the fixture's real commands on `cand.twin` through sim2real's MuJoCo HardwareInterface; every cycle's reading.

    Returns {"rows": [...], "stop": str | None, "bottom_deg": ...}; rows carry t_s, segment, read_deg, speed_deg_s, torque_nm
    (the torque a board reports: clipped to the cap, plus the candidate's reading noise)."""
    from robot_msgs.control import HardwareInterface, ServoCommand  # noqa: PLC0415

    from . import pendulum  # noqa: PLC0415
    from .mujoco import MujocoConfig  # noqa: PLC0415
    from .pendulum_gain_ladder import _pid  # noqa: PLC0415

    data = load() if data is None else data
    c = data["commands"]
    bottom = math.radians(c["bottom_deg"])
    offset = float(cand.twin.gravity_bottom_rad) - bottom + cand.zero_error_rad  # the twin's physical frame = board + offset
    cap, kp, kd = float(c["cap_nm"]), float(c["kp_nm_rad"]), float(c["kd_nm_s_rad"])
    config = MujocoConfig(period_s=float(c["period_s"]), initial_rad=math.radians(c["start_deg"]), frame_offset_rad=offset,
                          integral_scale=0.0, watchdog_s=0.5, pid=_pid(kp, kd), cap_nm=cap, physics_dt_s=physics_dt_s,
                          **({} if scene_dir is None else {"scene_dir": str(scene_dir)}))
    rng = np.random.default_rng(cand.seed)
    rows, stop = [], None
    hw = HardwareInterface.from_robot_description(None, config, config=pendulum.ROBOT_CONFIG, parameters=cand.twin)
    with hw:
        for tick, (segment, sent_deg, speed_deg_s) in enumerate(c["ticks"]):
            sent = math.radians(sent_deg)
            hw.write(ServoCommand(name=(JOINT,), position=np.array([sent]), velocity=np.array([math.radians(speed_deg_s)]),
                                  feedforward_effort=np.array([0.0]), stiffness=np.array([kp]), damping=np.array([kd]),
                                  max_effort=np.array([cap])))
            s = hw.read()
            q, v = float(s.position[0]), float(s.velocity[0])
            torque = max(-cap, min(cap, float(s.effort[0])))
            if cand.reading_noise_nm:
                torque += float(rng.normal(0.0, cand.reading_noise_nm))
            rows.append({"t_s": tick * float(c["period_s"]), "segment": int(segment), "read_deg": math.degrees(q),
                         "speed_deg_s": math.degrees(v), "torque_nm": torque})
            if abs(q - sent) > math.radians(ABORT_DEG):
                stop = f"tracking error at t={tick * float(c['period_s']):.2f} s"
                break
    return {"rows": rows, "stop": stop, "bottom_deg": c["bottom_deg"]}


def fit(replayed: dict, data: dict | None = None, *, fitter: Any = None) -> Any:
    """robot_skills' landed slow-sweep fit on a replay (the same legs and band the real runs were fitted with). Needs robot_skills.

    `fitter`: legs -> a fit (default robot_skills.tasks.pendulum_slow_fit.fit_slow_sweep), so a changed fit can be judged on the
    same replays."""
    from robot_skills.skills.calibrate.pendulum import sweep_legs  # noqa: PLC0415
    from robot_skills.skills.calibrate.pendulum_slow import SlowCalibratePendulum  # noqa: PLC0415

    if fitter is None:
        from robot_skills.tasks.pendulum_slow_fit import fit_slow_sweep as fitter  # noqa: PLC0415
    data = load() if data is None else data
    c = data["commands"]
    p = c["plan_settings"]
    plan = SlowCalibratePendulum(span_deg=p["span_deg"], run_up_deg=p["run_up_deg"], speeds_deg_s=tuple(p["speeds_deg_s"]),
                                 cruise_skip=p["cruise_skip"], band_share=p["band_share"], dwell_s=p["dwell_s"],
                                 transfer_deg_s=p["transfer_deg_s"], max_effort_nm=c["cap_nm"])
    states, steps, seen = [], [], set()
    for row in replayed["rows"]:
        if row["segment"] not in seen:
            seen.add(row["segment"])
            steps.append((row["t_s"], c["plan"][row["segment"]]["label"]))
        states.append(SimpleNamespace(header=SimpleNamespace(stamp=row["t_s"]), name=(JOINT,), position=[math.radians(row["read_deg"])],
                                      velocity=[math.radians(row["speed_deg_s"])], effort=[row["torque_nm"]]))
    run = SimpleNamespace(states=states, steps=steps, status="done" if replayed["stop"] is None else "stopped")
    legs = sweep_legs(plan, run, JOINT, zero_offset_rad=-math.radians(replayed["bottom_deg"]), band_share=plan.band_share)
    return fitter(legs)


def spread(values) -> float:
    """One standard deviation over the mean (ddof 1): the real runs' and a candidate's copies' are compared on this."""
    v = np.asarray(values, float)
    return float(v.std(ddof=1) / v.mean())


def copy_result(name: str, copy: int) -> dict:
    """Replay one copy of a candidate and fit it: what the fit found against the copy's hidden gravity (a process-pool job)."""
    cand = candidate(name, copy)
    replayed = replay(cand)
    found = fit(replayed)
    return {"candidate": name, "copy": copy, "stop": replayed["stop"], "gravity_nm": float(found.gravity_nm),
            "hidden_gravity_nm": float(cand.twin.gravity_nm), "residual_rms_nm": float(found.residual_rms_nm),
            "coulomb_nm": float(found.coulomb_nm),
            "hidden_coulomb_at_sweep_nm": coulomb_at_sweep_speeds(cand.twin, tuple(load()["commands"]["plan_settings"]["speeds_deg_s"]))}


__all__ = ["CANDIDATE_NAMES", "MEASURED_FRICTION", "REALISTIC", "Candidate", "FIXTURE", "candidate", "coulomb_at_sweep_speeds", "copy_result", "fit", "load",
           "replay", "ripple_of", "spread", "steady_friction_nm", "with_measured_friction"]
