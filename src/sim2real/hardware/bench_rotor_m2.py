"""CAN 16 bench rotor (one moteus servo through a 10:1 planetary, nothing on the output): Servo M2 "Calibrated" in SIMULATION.

    cd ~/bam_ws/src/dev/bam_rack_twin
    env -u VIRTUAL_ENV .venv/bin/python -m sim2real.hardware.bench_rotor_m2 run --seeds 0,1,2,3,4
    env -u VIRTUAL_ENV .venv/bin/python -m sim2real.hardware.bench_rotor_m2 run --seeds 0 --fault S4      # mutation: must go red

Runs in bam_rack_twin's venv (it holds sim2real editable, bam_rack_twin and traj_integration_tests); sim2real's own venv lacks the rack.

What it does, per independently perturbed plant (``--seeds``):

- **Boot / homing (S4)**: the free-rotor boot procedure. A warm boot whose absolute reference is still valid (same board boot as the
  READY record) runs an EMPTY plan. A cold boot keeps the rotor's single-turn absolute encoder but loses which of the 10 rotor turns
  the output is on: the plan reads the output tag on camera once and picks the turn. A lost record (no READY record, or one whose
  encoder origin no longer agrees with the camera) re-references from camera dwells approached from both sides. Every home is then
  scored twice: S4's own ruler (the camera at joint 0, the spread of the homes) and the hidden truth (the rotor's true angle at joint 0).
- **S6 = T1 T2 T5 T6** through ``sim2real.metrics.servo_gates.evaluate`` with the cards' targets: T1 the plant against itself (40
  identical repeats, with the original five also reported), T2 the identified twin on a held-out tape over that floor, T5 ratio on camera + the rack's backlash fit
  (``bam_rack_twin.backlash.fit`` / ``paired``) + stiffness from a known-mass windup, T6 the rack's drive-gain recipe
  (``bam_rack_twin.drive_gain.measure``) and ``sim2real.fit.known_mass.fit`` on a weighed mass, before and after the board's torque
  scale is written. The twin's inertia / friction are identified by ``sim2real.fit.rotor_impulse`` on sliding intervals of three training tapes.

WHY a hidden two-inertia plant and not the stock MuJoCo bench (traj_integration_tests' MjcfEngine): the stock bench is one rigid
inertia with Coulomb friction, so it has no gear gap, no compliance and no drive-gain error, which are exactly what T5 / T6 measure. The
truth (``Truth``) is drawn per seed around the deployment's description and is used by the plant and by the independent scorer; every calibration step
uses the simulated board encoder, reported torque and virtual output camera. The as-built bench has no output camera of record.

WHY provisional (the Servo M2 lane's brief, 2026-12-10): a simulation can show that the procedure and the fits recover a planted truth;
it cannot score physical fidelity (whether the real CAN 16 gearbox looks like this plant). The receipts say so, the archive check scores
the real CAN 16 tapes where they support a gate, and nothing here writes ~/.local/share/robot_acceptance{,_twin}/*/latest.json.
CAN 16 has no stop allocation of record (cards/servo_gates.STOP_ALLOCATION_MRAD). Its nominal S4 result stays partial.
"""

from __future__ import annotations

import dataclasses
import json
import math
import os
import time
from collections.abc import Callable, Iterable, Mapping, Sequence
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

DEPLOYMENT = "can16-bench-rotor"
CAN_ID = 16
RATIO = 10.0
TAU = 2.0 * math.pi
SECTOR_RAD = TAU / RATIO  # one rotor turn at the output: what a reboot forgets
G = 9.81
ARCMIN_PER_RAD = 60.0 * 180.0 / math.pi
# WHY None (the M2 dispatcher, 2026-12-10): CAN 16 has no stop allocation of record (cards/servo_gates.STOP_ALLOCATION_MRAD), so S4 cannot
# pass; it reports the measured spread as partial. WHAT_IF_MRAD (the 10:1 wrist servos' 10.0) is a separate, optional comparison only.
ALLOCATION_MRAD: float | None = None
WHAT_IF_MRAD = 10.0
TWIN_RESULTS = Path(os.environ.get("ROBOT_ACCEPTANCE_TWIN", "~/.local/share/robot_acceptance_twin")).expanduser() / DEPLOYMENT
RECEIPTS = Path(os.environ.get("SERVO_M2_SIM_RECEIPTS", "/archive/datasets/bam_rig/servo_m2_sim")) / DEPLOYMENT
ARCHIVE_TAPES = Path(os.environ.get("CAN16_TAPES", "/home/bam/bam_ws/src/core/mdp/agent/actor/trajectory_generation/"
                                                   "traj_integration_tests/out"))
STOCK_SIM_BUNDLE = "servo-roadmap-sim-769YYg"
REAL_BUNDLES = ("baseline_2026-07-28", "baseline_2026-07-28_cam2")

# The description: what the calibration side is allowed to know before it measures (deployment.json + plant_params.json, Jul 28)
PRIOR = {"inertia_kg_m2": 1.69e-3, "coulomb_nm": 0.0533, "viscous_nm_s_rad": 0.0, "drive_gain": 1.0, "backlash_rad": 0.0,
         "stiffness_nm_rad": math.inf}
CAP_NM = 0.25  # plant_params' maximum_torque_nm
KP, KD = 2.0, 0.05  # N.m/rad, N.m.s/rad at the output: the sim board's position loop (stated, not the Jul 28 tapes' 2 N.m/rev)
DT = 2e-4  # plant step
CONTROL_DT = 1e-3  # board loop
CAMERA_DT = 1.0 / 30.0
# WHY "virtual": the bench has no output camera of record; this tag-on-the-output camera is a SIMULATED fixture the procedure needs
CAMERA_SIGMA_RAD = 0.6e-3  # one frame of the output tag's angle (a ~0.6 mrad PnP scatter, the rack's tag floor order)
ENCODER_SIGMA_RAD = 2e-5
MASS_KG, MASS_RADIUS_M = 0.2, 0.05  # T6's weighed mass on the output arm: 0.098 N.m peak, under the 0.25 cap with friction


# =========================================================================== the hidden plant
@dataclass(frozen=True)
class Truth:
    """The plant's hidden parameters (output frame). Only ``truth_check`` reads them."""

    inertia_kg_m2: float  # rotor + gears, reflected to the output
    output_inertia_kg_m2: float  # the output shaft and flange (plus the arm when the mass is on)
    coulomb_nm: float  # rotor-side Coulomb, at the output
    viscous_nm_s_rad: float
    output_coulomb_nm: float  # the output bearing
    drive_gain: float  # true torque / the torque the board commands and reports
    backlash_rad: float  # the full gear gap at the output
    stiffness_nm_rad: float
    encoder_origin_rad: float  # the rotor's absolute-encoder origin (rotor rad)


def draw_truth(seed: int) -> Truth:
    """An independently perturbed plant around the description (the ranges a 10:1 hobby planetary and a moteus board plausibly span)."""
    rng = np.random.default_rng(10_000 + seed)
    return Truth(inertia_kg_m2=PRIOR["inertia_kg_m2"] * rng.uniform(0.8, 1.25), output_inertia_kg_m2=rng.uniform(1.0e-4, 3.0e-4),
                 coulomb_nm=PRIOR["coulomb_nm"] * rng.uniform(0.7, 1.4), viscous_nm_s_rad=rng.uniform(0.0, 2.0e-3),
                 output_coulomb_nm=rng.uniform(0.002, 0.006), drive_gain=rng.uniform(0.90, 1.10),
                 backlash_rad=rng.uniform(6.0, 30.0) / ARCMIN_PER_RAD, stiffness_nm_rad=rng.uniform(30.0, 120.0),
                 encoder_origin_rad=rng.uniform(0.0, TAU))


def _dead_zone(x: float, half: float) -> float:
    return x - half if x > half else x + half if x < -half else 0.0


class Plant:
    """Two inertias through a gap and a spring, a moteus-like board around it (encoder, PD, cap, reported torque) and a camera on the
    output tag. Frames: the true rotor angle at the output ``_qm`` and the true output angle ``_qo`` (the camera's 0 is the output's 0).
    The board's raw position = (rotor absolute angle + its own turn count since boot) / ratio; a reboot resets the turn count."""

    def __init__(self, truth: Truth, seed: int = 0, *, start_rad: float | None = None) -> None:
        self._truth = truth
        self.rng = np.random.default_rng(seed)
        start = self.rng.uniform(-math.pi, math.pi) if start_rad is None else start_rad
        self._qm = self._qo = start
        self._wm = self._wo = 0.0
        self.coulomb_scale = 1.0  # run-to-run scatter (temperature, lubricant), set by the repeat harness
        self.mass_on = False
        self.torque_scale = 1.0  # the board's written torque-constant correction (T6's calibration output)
        self.ratio_config = RATIO
        self.boot = 0
        self._boot_turns = 0.0
        self.t = 0.0
        self.power_cycle()

    # ---- the board's view
    def power_cycle(self) -> None:
        """A new boot: the single-turn absolute rotor encoder still reads, the turn count starts again from 0."""
        self.boot += 1
        rotor = RATIO * self._qm + self._truth.encoder_origin_rad
        self._boot_turns = rotor - (rotor % TAU)

    def boot_stamp(self) -> int:
        return self.boot

    def raw(self) -> float:
        """The board's position at the output (rad), in its own boot frame, through the CONFIGURED ratio."""
        rotor = RATIO * self._qm + self._truth.encoder_origin_rad - self._boot_turns
        return rotor / self.ratio_config + float(self.rng.normal(0.0, ENCODER_SIGMA_RAD))

    def rotor_abs(self) -> float:
        """The single-turn absolute rotor reading (rad in [0, 2 pi)): survives a reboot."""
        return (RATIO * self._qm + self._truth.encoder_origin_rad) % TAU

    def camera(self) -> float:
        return self._qo + float(self.rng.normal(0.0, CAMERA_SIGMA_RAD))

    # ---- the physics
    def _step(self, tau_cmd: float) -> None:
        tr = self._truth
        j_out = tr.output_inertia_kg_m2 + (MASS_KG * MASS_RADIUS_M ** 2 if self.mass_on else 0.0)
        c_gear = 2.0 * 0.3 * math.sqrt(tr.stiffness_nm_rad * j_out)
        twist = _dead_zone(self._qm - self._qo, 0.5 * tr.backlash_rad)
        gear = tr.stiffness_nm_rad * twist + (c_gear * (self._wm - self._wo) if twist else 0.0)
        motor = tr.drive_gain * tau_cmd
        friction = self.coulomb_scale * tr.coulomb_nm * math.tanh(self._wm / 0.01) + tr.viscous_nm_s_rad * self._wm
        load = MASS_KG * G * MASS_RADIUS_M * math.sin(self._qo) if self.mass_on else 0.0
        self._wm += DT * (motor - friction - gear) / tr.inertia_kg_m2
        self._wo += DT * (gear - tr.output_coulomb_nm * math.tanh(self._wo / 0.01) - load) / j_out
        self._qm += DT * self._wm
        self._qo += DT * self._wo
        self.t += DT

    def run(self, targets: np.ndarray, *, zero: float = 0.0, ff: np.ndarray | None = None, kp: float = KP, kd: float = KD,
            limp: bool = False) -> dict[str, np.ndarray]:
        """Track ``targets`` (joint rad, one per CONTROL_DT tick; joint = raw - zero) with the board's PD (+ ``ff`` N.m). Returns the
        board's log (t, q, qd, q_target, tau = reported torque, mode 10) and the camera's frames (cam_t, cam)."""
        sub = int(round(CONTROL_DT / DT))
        n = len(targets)
        qd_target = np.gradient(targets, CONTROL_DT) if n > 1 else np.zeros(n)
        log = {k: np.empty(n) for k in ("t", "q", "qd", "q_target", "tau")}
        cam_t, cam = [], []
        next_frame = self.t
        previous = self.raw() - zero
        for i in range(n):
            q = self.raw() - zero
            qd = (q - previous) / CONTROL_DT if i else 0.0
            previous = q
            command = 0.0 if limp else kp * (targets[i] - q) + kd * (qd_target[i] - qd) + (0.0 if ff is None else ff[i])
            command = max(-CAP_NM, min(CAP_NM, command)) / self.torque_scale
            log["t"][i], log["q"][i], log["qd"][i], log["q_target"][i], log["tau"][i] = self.t, q, qd, targets[i], command * self.torque_scale
            for _ in range(sub):
                self._step(command)
                if self.t >= next_frame:
                    cam_t.append(self.t)
                    cam.append(self.camera())
                    next_frame += CAMERA_DT
        # WHY tau as the board reports it: the board reports the torque it commands (in its own corrected scale), never the true one
        log["mode"] = np.full(n, 10.0)
        log["cam_t"], log["cam"] = np.asarray(cam_t), np.asarray(cam)
        return log

    def hold(self, q_joint: float, seconds: float, *, zero: float) -> dict[str, np.ndarray]:
        return self.run(np.full(int(seconds / CONTROL_DT), q_joint), zero=zero)

    def move(self, q_from: float, q_to: float, speed: float, *, zero: float) -> dict[str, np.ndarray]:
        seconds = max(abs(q_to - q_from) / speed, CONTROL_DT * 10)
        s = np.linspace(0.0, 1.0, int(seconds / CONTROL_DT))
        return self.run(q_from + (q_to - q_from) * (0.5 - 0.5 * np.cos(math.pi * s)), zero=zero)


# =========================================================================== boot / homing: the free-rotor procedure
@dataclass
class ReadyRecord:
    """The READY evidence a boot is checked against: the boot it was taken on, the board's zero in that boot, and the rotor encoder's
    origin at the output (which makes a cold boot a one-of-10 choice instead of a full re-reference)."""

    boot: int
    zero: float
    origin_rad: float  # rotor_abs - ratio * joint, mod 2 pi: where the rotor encoder's 0 sits relative to the joint frame


def boot_plan(record: ReadyRecord | None, boot_stamp: int, *, trust_stale: bool = False) -> list[str]:
    """The homing plan for this boot: [] when the absolute reference is valid (same boot as the READY record), ["pick_turn"] after a
    reboot with an origin of record, ["re_reference"] when there is no record. ``trust_stale`` is the S4 mutation (a boot check that
    never reads the boot stamp)."""
    if record is None or not all(value is not None and math.isfinite(value) for value in (record.zero, record.origin_rad)):
        return ["re_reference"]
    if record.boot == boot_stamp or trust_stale:
        return []
    return ["pick_turn"]


def camera_frames_from_hold(log: Mapping[str, np.ndarray], start: float, end: float) -> bool:
    # WHY: a frame replayed from one rotor sector away can agree exactly with the single-turn encoder.
    times = log["cam_t"]
    return (times.size > 0 and times.shape == log["cam"].shape and
            start <= times[0] and times[-1] <= end and bool(np.all(np.diff(times) > 0)))


def camera_dwell(plant: Plant, q_joint: float, zero: float, *, approach: float, seconds: float = 1.0) -> tuple[float, float]:
    """(encoder joint, camera) means at a hold reached from ``approach`` side (+1 from below), the first 0.4 s dropped."""
    plant.move(plant.raw() - zero, q_joint - approach * 0.15, 1.0, zero=zero)
    plant.move(q_joint - approach * 0.15, q_joint, 0.3, zero=zero)
    start = plant.t
    log = plant.hold(q_joint, seconds, zero=zero)
    if not camera_frames_from_hold(log, start, plant.t):
        return math.nan, math.nan
    keep = log["cam_t"] >= log["t"][0] + 0.4
    if not np.any(keep):
        return math.nan, math.nan
    return float(np.mean(log["q"][int(0.4 / CONTROL_DT):])), float(np.mean(log["cam"][keep]))


def reference_observation(plant: Plant, record: ReadyRecord | None, *, same_boot: bool = False) -> str:
    """Compare stationary independent output angle, single-turn phase and the unwrapped cached frame."""
    if record is None:
        return "missing"
    boot = plant.boot_stamp()
    if same_boot and record.boot != boot:
        return "boot changed"
    raw, camera, rotor = plant.raw(), plant.camera(), plant.rotor_abs()
    # WHY: a stationary power cut can leave all three angles plausible while invalidating the saved frame.
    if plant.boot_stamp() != boot:
        return "boot changed"
    samples = (raw, camera, rotor, record.zero, record.origin_rad)
    if not all(value is not None and math.isfinite(value) for value in samples):
        return "missing"
    # The turn selector already requires a candidate within a quarter rotor sector. Apply the same
    # geometric ambiguity test before reusing a home, without inventing a deployment accuracy target.
    phase = (rotor - record.origin_rad) / RATIO
    if abs(math.remainder(camera - phase, SECTOR_RAD)) > SECTOR_RAD / 4:
        return "ambiguous"
    difference = raw - record.zero - camera
    if abs(math.remainder(difference, SECTOR_RAD)) > SECTOR_RAD / 4:
        return "ambiguous"
    return "valid" if round(difference / SECTOR_RAD) == 0 else "wrong turn"


def _confirm_ready(plant: Plant, candidate: ReadyRecord, detail: dict[str, Any]) -> tuple[ReadyRecord | None, dict[str, Any]]:
    # WHY: a validly timed camera clip shifted by one output sector agrees exactly with the single-turn encoder.
    # Check the recovered frame against a fresh stationary observation before returning READY to the caller.
    observation = reference_observation(plant, candidate, same_boot=True)
    if observation != "valid":
        return None, {**detail, "refused": f"recovered home: {observation}"}
    return candidate, detail


def run_plan(plant: Plant, plan: Sequence[str], record: ReadyRecord | None) -> tuple[ReadyRecord | None, dict[str, Any]]:
    """Execute a boot plan on the plant's sensors only; returns the new READY record (None: refused) and what it did."""
    plan = list(plan)
    # WHY: only an explicit re-reference requests the moving dwell sequence.
    if plan not in ([], ["pick_turn"], ["re_reference"]):
        return None, {"plan": plan, "moved": False, "refused": "unknown boot plan"}
    if record is not None and not all(value is not None and math.isfinite(value) for value in (record.zero, record.origin_rad)) and plan != ["re_reference"]:
        return None, {"plan": plan, "refused": "cached reference is not finite"}
    if not plan:
        observation = reference_observation(plant, record, same_boot=True)
        if observation != "valid":
            return None, {"plan": [], "moved": False, "refused": f"cached home: {observation}"}
        return record, {"plan": [], "moved": False}
    # A power cycle resets the encoder frame. All samples behind a READY record must share its boot.
    boot = plant.boot_stamp()
    if plan == ["pick_turn"]:
        if record is None:
            return None, {"plan": plan, "moved": False, "refused": "missing turn reference"}
        start = plant.raw()
        if not math.isfinite(start):
            return None, {"plan": plan, "refused": "missing encoder reading before hold"}
        hold_start = plant.t
        log = plant.hold(start, 0.6, zero=0.0)
        if not camera_frames_from_hold(log, hold_start, plant.t):
            return None, {"plan": plan, "refused": "invalid camera timestamps during hold"}
        samples = log["cam"][-6:]
        if not np.all(np.isfinite(samples)):
            return None, {"plan": plan, "refused": "missing camera reading during hold"}
        cam = float(np.mean(samples))
        rotor = plant.rotor_abs()
        raw = plant.raw()
        if not all(map(math.isfinite, (rotor, raw))):
            return None, {"plan": plan, "refused": "missing encoder reading after hold"}
        candidates = [((rotor - record.origin_rad) % TAU + TAU * k) / RATIO for k in range(int(RATIO))]
        errors = [abs(math.remainder(c - cam, TAU)) for c in candidates]
        best = int(np.argmin(errors))
        # WHY refuse past a quarter turn: the camera must pick ONE rotor turn with margin; a disagreement that big is a slipped magnet or
        # a moved tag, and READY on a guessed turn is a crash later
        if errors[best] > SECTOR_RAD / 4:
            return None, {"plan": plan, "refused": f"camera and encoder disagree by {errors[best]:.3f} rad"}
        joint = cam + math.remainder(candidates[best] - cam, TAU)
        zero = raw - joint
        if plant.boot_stamp() != boot:
            return None, {"plan": plan, "refused": "boot changed during turn selection"}
        return _confirm_ready(plant, ReadyRecord(boot, zero, record.origin_rad),
                              {"plan": plan, "turn": best, "residual_rad": errors[best], "moved": False})
    # re_reference: the joint frame from camera dwells approached from both sides (the gear gap cancels in their mean)
    raw, camera = plant.raw(), plant.camera()
    if any(value is None or not math.isfinite(value) for value in (raw, camera)):
        return None, {"plan": plan, "refused": "missing camera or encoder reference before motion"}
    zero = raw - camera  # provisional, one frame: good to a few mrad, enough to move
    rows = []
    for q in (0.0, 0.5):
        for approach in (+1.0, -1.0):
            if plant.boot_stamp() != boot:
                return None, {"plan": plan, "refused": "boot changed during reference dwells"}
            dwell = camera_dwell(plant, q, zero, approach=approach)
            if not all(map(math.isfinite, dwell)):
                return None, {"plan": plan, "refused": "missing dwell or encoder reference"}
            rows.append(dwell)
    offset = float(np.mean([enc - cam for enc, cam in rows]))
    zero += offset
    joint = plant.raw() - zero
    origin = (plant.rotor_abs() - RATIO * joint) % TAU
    if not all(map(math.isfinite, (zero, origin))):
        return None, {"plan": plan, "refused": "missing dwell or encoder reference"}
    if plant.boot_stamp() != boot:
        return None, {"plan": plan, "refused": "boot changed during reference dwells"}
    return _confirm_ready(plant, ReadyRecord(boot, zero, origin),
                          {"plan": plan, "dwells": len(rows), "moved": True, "offset_rad": offset})


def boots(truth: Truth, seed: int, *, sequence: str = "WCCWLCCWCCLC", trust_stale: bool = False) -> dict[str, Any]:
    """Repeat boots on one plant: W warm (no power cycle), C cold (power cycle), L lost record (power cycle and the record deleted).
    Each home is scored by S4's ruler (camera at joint 0, approached from +) and against the hidden truth (rotor at joint 0)."""
    plant = Plant(truth, seed)
    record: ReadyRecord | None = None
    rows = []
    for i, kind in enumerate("L" + sequence):  # the first boot never has a record
        if i:  # the rotor is left somewhere else between boots (any turn), at rest; raw frame, so no zero is assumed
            here = plant.raw()
            plant.move(here, here + plant.rng.uniform(-2.0, 2.0), 1.0, zero=0.0)
            plant.hold(plant.raw(), 0.5, zero=0.0)
        if kind in "CL":
            plant.power_cycle()
        if kind == "L":
            record = None
        plan = boot_plan(record, plant.boot_stamp(), trust_stale=trust_stale)
        started = plant.t
        record, did = run_plan(plant, plan, record)
        row = {"boot": i, "kind": kind, "plan": plan, "took_s": round(plant.t - started, 3), **{k: v for k, v in did.items() if k != "plan"}}
        if record is None:
            rows.append({**row, "ready": False})
            continue
        enc, cam = camera_dwell(plant, 0.0, record.zero, approach=+1.0)
        # WHY camera minus encoder: at a hold the PD stops short by up to Coulomb / kp (~30 mrad); that is tracking, not the frame
        rows.append({**row, "ready": True, "camera_at_zero_rad": cam, "frame_error_rad": cam - enc,
                     "truth_rotor_at_zero_mrad": 1000.0 * (plant._qm - (plant.raw() - record.zero)),  # noqa: SLF001  truth: the joint frame vs the rotor
                     "truth_output_at_zero_mrad": 1000.0 * plant._qo})  # noqa: SLF001
    homes = [r for r in rows if r.get("ready")]
    cams = [r["frame_error_rad"] for r in homes]
    sigma = 1000.0 * float(np.std(cams, ddof=1)) if len(cams) >= 5 and all(map(math.isfinite, cams)) else None
    # WHY half a rotor turn (geometry, not a tolerance): past SECTOR_RAD / 2 the home picked the wrong one of the 10 rotor turns
    # The camera and encoder here are unwrapped. A full output revolution is ten lost rotor turns.
    wrong_turn = [r["boot"] for r in homes if abs(r["frame_error_rad"]) > SECTOR_RAD / 2]
    if sigma is None or len(homes) != len(rows) or wrong_turn:
        s4 = "fail"  # fail closed: fewer than 5 finite homes, a boot that never reached READY, or a home on the wrong rotor turn
    elif ALLOCATION_MRAD is None:
        s4 = "partial"  # measured, but no allocation of record to judge it against
    else:
        s4 = "pass" if sigma <= ALLOCATION_MRAD else "fail"
    truth_err = [abs(r["truth_rotor_at_zero_mrad"]) for r in homes]
    return {"gate": "S4", "status": s4, "wrong_turn_boots": wrong_turn, "homes": len(homes), "boots": len(rows), "sigma_mrad": sigma, "allocation_mrad": ALLOCATION_MRAD,
            "what_if": {"allocation_mrad": WHAT_IF_MRAD, "within": sigma is not None and sigma <= WHAT_IF_MRAD,
                        "note": "optional comparison against the 10:1 wrist servos' allocation; not CAN 16's"},
            "empty_plans": sum(1 for r in rows if r["plan"] == []), "warm_boots": sum(1 for r in rows if r["kind"] == "W"),
            "truth_max_rotor_error_mrad": max(truth_err) if truth_err else None, "rows": rows,
            "ruler": "S4: sigma over homes of (camera - encoder joint) at a hold at joint 0 approached from below, <= the allocation; every boot READY"}


# =========================================================================== tapes, the twin, identification
def tape(kind: str, seconds: float = 6.0, seed: int = 0) -> np.ndarray:
    """Board targets (joint rad per CONTROL_DT): 'train' a multisine + steps, 'held_out' the out-and-back + zigzag of the Jul 28 suite."""
    t = np.arange(0.0, seconds, CONTROL_DT)
    if kind == "train":
        rng = np.random.default_rng(seed)
        q = sum(a * np.sin(TAU * f * t + p) for a, f, p in zip(rng.uniform(0.2, 0.6, 4), (0.15, 0.4, 0.9, 1.7), rng.uniform(0, TAU, 4)))
        return q - q[0]
    leg = 1.2
    phase = (t % (2 * leg)) / leg
    out_back = 1.5 * np.where(phase < 1, 0.5 - 0.5 * np.cos(math.pi * phase), 0.5 + 0.5 * np.cos(math.pi * (phase - 1)))
    zig = 0.4 * np.sign(np.sin(TAU * 0.5 * t)) * np.minimum(1.0, (t % 1.0) / 0.25)
    return np.where(t < seconds / 2, out_back, zig)


@dataclass(frozen=True)
class TwinParams:
    """The twin of record: rigid at the output (inertia, Coulomb, viscous) plus the gap and stiffness T5 measured and the board's torque
    scale T6 wrote. ``source``: where each number came from."""

    inertia_kg_m2: float
    coulomb_nm: float
    viscous_nm_s_rad: float
    drive_gain: float = 1.0
    backlash_rad: float = 0.0
    stiffness_nm_rad: float = 1.0e3
    source: Mapping[str, str] = field(default_factory=dict)


REPLAY_OUTPUT_INERTIA = 1.5e-4  # output flange, kg.m²
REPLAY_OUTPUT_FRICTION = 0.004  # output bearing, N.m


def twin_replay(params: TwinParams, targets: np.ndarray, *, start: float = 0.0, torque_scale: float = 1.0) -> np.ndarray:
    """The twin's encoder trace on the board's PD for ``targets``: the plant's own integrator with the twin's numbers and no noise."""
    truth = Truth(params.inertia_kg_m2, REPLAY_OUTPUT_INERTIA, params.coulomb_nm, params.viscous_nm_s_rad, REPLAY_OUTPUT_FRICTION, params.drive_gain,
                  params.backlash_rad, params.stiffness_nm_rad, 0.0)
    plant = Plant(truth, 0, start_rad=start)
    plant.rng = _Quiet()
    plant.torque_scale = torque_scale
    return plant.run(targets, zero=0.0)["q"]


class _Quiet:
    """A random source that returns the mean: the twin is noise-free."""

    def normal(self, loc=0.0, scale=1.0):  # noqa: ARG002
        return loc

    def uniform(self, low=0.0, high=1.0):
        return 0.5 * (low + high)


def identify(runs: Sequence[Mapping[str, np.ndarray]], gain: float) -> tuple[TwinParams, dict[str, Any]]:
    """Identify total moving inertia and friction on the training tapes, then split off the replay's output body."""
    from ..fit.rotor_impulse import fit

    fitted = fit(runs, torque_gain=gain)
    # WHY subtract the output body: encoder and torque observe both inertias and both bearings in sliding contact.
    # The replay already models this body's inertia and friction separately.
    inertia = fitted.inertia_kg_m2 - REPLAY_OUTPUT_INERTIA
    friction = fitted.coulomb_nm - REPLAY_OUTPUT_FRICTION
    if inertia <= 0 or friction < 0:
        raise ValueError("measured totals cannot explain the replay's output body")
    params = TwinParams(inertia, friction, fitted.viscous_nm_s_rad, gain,
                        source={"inertia/coulomb/viscous": "sliding-window torque impulse on training tapes"})
    return params, dataclasses.asdict(fitted)


def _pairwise_rms(errors: Sequence[np.ndarray]) -> list[float]:
    n = min(len(e) for e in errors)
    return [float(np.sqrt(np.mean((errors[i][:n] - errors[k][:n]) ** 2))) for i in range(len(errors)) for k in range(i + 1, len(errors))]


# =========================================================================== S6: T1 T2 T5 T6
def measure_t6(truth: Truth, seed: int, *, correct: bool = True) -> dict[str, Any]:
    """T6: slow full-turn sweeps bare and with the weighed mass, scored by the rack's drive_gain.measure (npz in, sine amplitude out) and by
    sim2real.fit.known_mass on paired up/down half-sums; the board's torque scale is then written and the loaded/bare pair re-measured."""
    import tempfile  # noqa: PLC0415

    from bam_rack_twin import drive_gain  # noqa: PLC0415

    from ..fit import known_mass  # noqa: PLC0415

    def sweeps(plant: Plant, folder: Path, name: str) -> tuple[list[Path], dict[str, np.ndarray]]:
        plant.hold(0.0, 0.5, zero=zero)
        plant.move(plant.raw() - zero, -math.pi, 1.0, zero=zero)
        n = int(2 * math.pi / 0.5 / CONTROL_DT)
        ramp = np.linspace(-math.pi, math.pi, n)
        logs = [plant.run(ramp, zero=zero), plant.run(ramp[::-1], zero=zero)]
        paths = []
        for k, log in enumerate(logs):
            path = folder / f"{name}_{k}.npz"
            np.savez(path, **{key: log[key] for key in ("t", "q", "qd", "tau", "mode", "q_target")})
            paths.append(path)
        return paths, {"up": logs[0], "down": logs[1]}

    def half_sum(pair: Mapping[str, Mapping[str, np.ndarray]], grid: np.ndarray) -> np.ndarray:
        up = np.interp(grid, pair["up"]["q"], pair["up"]["tau"])
        down = np.interp(grid, pair["down"]["q"][::-1], pair["down"]["tau"][::-1])
        return 0.5 * (up + down)

    plant = Plant(truth, seed + 500, start_rad=0.0)
    zero = plant.raw() - plant.camera()
    out: dict[str, Any] = {}
    with tempfile.TemporaryDirectory() as tmp:
        folder = Path(tmp)
        for phase in ("raw", "corrected") if correct else ("raw",):
            bare, bare_logs = sweeps(plant, folder, f"{phase}_bare")
            plant.mass_on = True
            loaded, loaded_logs = sweeps(plant, folder, f"{phase}_loaded")
            plant.mass_on = False
            rack = drive_gain.measure(bare, loaded, mass_kg=MASS_KG, radius_m=MASS_RADIUS_M)
            grid = np.linspace(-2.6, 2.6, 41)
            reported = half_sum(loaded_logs, grid) - half_sum(bare_logs, grid)
            model = MASS_KG * G * MASS_RADIUS_M * np.sin(grid)
            fit = known_mass.fit(reported[:, None], model[:, None], drives=["j1"], min_model_nm=0.03)
            scale = fit.by_drive["j1"].scale
            out[phase] = {"rack_error_pct": rack["error_pct"], "rack_measured_nm": rack["measured_nm"], "expected_nm": rack["expected_nm"],
                          "known_mass_scale": scale, "known_mass_ci95": list(fit.by_drive["j1"].scale_ci95), "rows": fit.by_drive["j1"].rows}
            if phase == "raw":
                plant.torque_scale = scale  # the board's torque constant corrected by the fitted scale (the calibration's write)
    out["written_torque_scale"] = plant.torque_scale
    out["drive_gain_error_pct"] = out["corrected" if correct else "raw"]["rack_error_pct"]
    return out


def measure_t5(truth: Truth, seed: int, torque_scale: float) -> dict[str, Any]:
    """T5: the ratio on camera (slope camera / encoder over a slow move), the gear gap from a staircase's holds by the rack's backlash fit
    and paired estimates (hold-bootstrap 95 % CI), and the stiffness from the weighed mass's windup at holds around the turn."""
    from bam_rack_twin import backlash  # noqa: PLC0415

    plant = Plant(truth, seed + 700, start_rad=0.0)
    plant.torque_scale = torque_scale
    zero = plant.raw() - plant.camera()
    plant.hold(0.0, 0.3, zero=zero)
    plant.move(plant.raw() - zero, -1.0, 1.0, zero=zero)
    log = plant.move(-1.0, 1.0, 0.4, zero=zero)
    enc_at_cam = np.interp(log["cam_t"], log["t"], log["q"])
    slope = float(np.polyfit(enc_at_cam, log["cam"], 1)[0])
    ratio_verified = abs(slope - 1.0) < 0.01  # WHY 1 %: pendulum_acceptance.TwinSource.twin_facts' own ratio check on the twin, reused

    # staircase: climb to +A, down to -A, back up; each inner level held from both sides
    amplitude, step = 0.6, 0.15
    levels = list(np.arange(-amplitude, amplitude + 1e-9, step))
    path = levels + levels[-2::-1] + levels[1:]
    q_rows, dir_rows, cam_rows, level_rows = [], [], [], []
    previous = levels[0] - step
    plant.move(plant.raw() - zero, previous, 1.0, zero=zero)
    for level in path:
        direction = 1.0 if level > previous else -1.0
        plant.move(previous, level, 0.3, zero=zero)
        hold = plant.hold(level, 1.2, zero=zero)
        keep = hold["cam_t"] >= hold["t"][0] + backlash.SETTLE_S
        q_rows.append(float(np.mean(hold["q"][int(backlash.SETTLE_S / CONTROL_DT):])))
        cam_rows.append(float(np.mean(hold["cam"][keep])))
        dir_rows.append(direction)
        level_rows.append(level)
        previous = level
    q, d, cam, lv = (np.asarray(x) for x in (q_rows, dir_rows, cam_rows, level_rows))
    central = backlash.fit(q, d, cam)
    pairs = backlash.paired(lv, q, d, cam, central["scale"], step)
    rng = np.random.default_rng(seed)
    draws = [float(rng.choice(pairs, pairs.size).mean()) for _ in range(backlash.BOOTSTRAP)] if pairs.size >= 2 else []
    ci = [float(v) for v in np.percentile(draws, [2.5, 97.5])] if draws else [math.nan, math.nan]
    half_arcmin = 0.5 * (ci[1] - ci[0]) * ARCMIN_PER_RAD if draws else math.inf

    # stiffness: the weighed mass loads the output; at each hold, (encoder - camera) = c + gap/2 sign(load) + load / k
    # WHY only clearly loaded poses, paired and repeated (2026-12-10, driver-moteus-e4's truth check: stiffness 44-64 % low): a hold near
    # zero load leaves the output floating inside the gap, which breaks the sign(load) term and inflates the compliance. Every pose here
    # carries >= m g r sin(0.5) = 0.047 N.m, over 5x the output bearing's prior upper bound (0.006 N.m), each sign 3 times.
    plant.mass_on = True
    loads, twists = [], []
    for _ in range(3):
        for angle in (0.5, -0.5, 0.8, -0.8, 1.1, -1.1, 1.4, -1.4):
            plant.move(plant.raw() - zero, angle, 0.5, zero=zero)
            hold = plant.hold(angle, 1.2, zero=zero)
            keep = hold["cam_t"] >= hold["t"][0] + 0.6
            cam_mean = float(np.mean(hold["cam"][keep]))
            loads.append(MASS_KG * G * MASS_RADIUS_M * math.sin(cam_mean))
            twists.append(float(np.mean(hold["q"][600:])) - cam_mean)
    plant.mass_on = False
    from .gear_windup import fit_windup

    windup = fit_windup(loads, twists)
    return {"ratio_slope": slope, "ratio_verified": bool(ratio_verified), "backlash_rad": float(np.mean(pairs)) if pairs.size else math.nan,
            "backlash_fit_rad": central["backlash_rad"], "pairs": pairs.size, "gap_ci95_rad": ci, "gap_ci_half_arcmin": half_arcmin,
            **windup, "stiffness_holds": len(loads)}


def repeat_held_out_tape(truth: Truth, seed: int, torque_scale: float, repeats: int) -> tuple[np.ndarray, np.ndarray]:
    """All trajectories share the target tape. Each starts from a fresh board, camera and friction draw."""
    targets = tape("held_out", 6.0)
    observed = []
    for i in range(repeats):
        trial_seed = seed * 100 + i
        plant = Plant(truth, trial_seed, start_rad=0.0)
        plant.torque_scale = torque_scale
        plant.coulomb_scale = 1.0 + 0.05 * float(np.random.default_rng(trial_seed).normal())
        zero = plant.raw() - plant.camera()
        plant.hold(0.0, 0.3, zero=zero)
        observed.append(plant.run(targets, zero=zero)["q"])
    return targets, np.asarray(observed)


def replay_score(predicted: np.ndarray, observed: np.ndarray) -> dict[str, Any]:
    """Differences of tracking errors equal differences of positions on an identical target tape."""
    if len(observed) < 2:
        raise ValueError("repeatability needs two independent trials to form a pair")
    pairs = 1000.0 * np.asarray(_pairwise_rms(observed))
    errors = 1000.0 * np.sqrt(np.mean((observed - predicted) ** 2, axis=1))
    return {"floor": {"kind": "repeats", "repeats": len(observed), "mrad": float(np.median(pairs))},
            "twin_mrad": float(np.median(errors)), "pairs_mrad": pairs.tolist(), "twin_each_mrad": errors.tolist()}


def measure_t1_t2(truth: Truth, seed: int, params: TwinParams, torque_scale: float, *, repeats: int = 5) -> dict[str, Any]:
    """Score an explicit repeat count, including the historical five-repeat protocol."""
    targets, observed = repeat_held_out_tape(truth, seed, torque_scale, repeats)
    predicted = twin_replay(params, targets, torque_scale=params.drive_gain)
    return replay_score(predicted, observed)


def unit_twin(truth: Truth, seed: int, *, faults: Iterable[str] = ()) -> dict[str, Any]:
    """The whole S6 on one plant: T6 (and the torque scale it writes) -> T5 -> identification on training tapes -> T1 / T2 on the
    held-out tape -> servo_gates.evaluate. Faults: S6 = the twin of record is the description (no identification), T6 = no torque scale
    written."""
    from ..cards.servo_gates import SERVO, UNIT_GATES  # noqa: PLC0415
    from ..metrics.servo_gates import evaluate  # noqa: PLC0415

    faults = set(faults)
    started = time.time()
    t6 = measure_t6(truth, seed, correct="T6" not in faults)
    scale = t6["written_torque_scale"]
    t5 = measure_t5(truth, seed, scale)
    train = []
    for k in range(3):
        plant = Plant(truth, seed * 10 + k + 300, start_rad=0.0)
        plant.torque_scale = scale
        zero = plant.raw() - plant.camera()
        plant.hold(0.0, 0.3, zero=zero)
        train.append(plant.run(tape("train", 6.0, seed=seed * 10 + k), zero=zero))
    if "S6" in faults:
        params, ident = TwinParams(PRIOR["inertia_kg_m2"], PRIOR["coulomb_nm"], PRIOR["viscous_nm_s_rad"], 1.0,
                                   source={"all": "the description (S6 mutation: no identification)"}), {"skipped": "S6 fault"}
    else:
        params, ident = identify(train, gain=1.0)
    params = dataclasses.replace(params, backlash_rad=max(t5["backlash_rad"], 0.0) if math.isfinite(t5["backlash_rad"]) else 0.0,
                                 stiffness_nm_rad=t5["stiffness_nm_rad"] if t5["stiffness_measured"] else 1.0e3)
    # WHY 40 plus the first five: the minimum-size sample can fail even for the exact hidden plant.
    # Keep that historical result visible and use the same full repeat set for the fit and both controls.
    targets, observed = repeat_held_out_tape(truth, seed, scale, repeats=40)
    predicted = twin_replay(params, targets, torque_scale=params.drive_gain)
    t12 = replay_score(predicted, observed)
    first_five = replay_score(predicted, observed[:5])
    t12["first_five_x_floor"] = first_five["twin_mrad"] / first_five["floor"]["mrad"]
    t12["first_five_floor_mrad"] = first_five["floor"]["mrad"]
    facts = {"floor": t12["floor"], "twin_mrad": t12["twin_mrad"],
             "encoder_blind": {"ratio_verified": t5["ratio_verified"], "gap_ci_half_arcmin": t5["gap_ci_half_arcmin"],
                               "stiffness_measured": t5["stiffness_measured"]},
             "drive_gain_error_pct": t6["drive_gain_error_pct"]}
    gates = {g.id: g for g in evaluate(facts, SERVO, allocation_mrad=ALLOCATION_MRAD)}
    unit = {gid: {"status": gates[gid].status, "value": gates[gid].value, "target": str(gates[gid].target), "detail": gates[gid].detail}
            for gid in UNIT_GATES}
    status = "pass" if all(u["status"] == "pass" for u in unit.values()) else "fail"
    # control (scorer side, reads Truth): the same T2 with the planted numbers in the twin's structure, so a T2 fail can be told apart
    # into "the fit missed" and "the twin's structure cannot follow this plant even with perfect numbers"
    planted = TwinParams(truth.inertia_kg_m2, truth.coulomb_nm, truth.viscous_nm_s_rad, 1.0, truth.backlash_rad, truth.stiffness_nm_rad)
    lumped = TwinParams(truth.inertia_kg_m2 + truth.output_inertia_kg_m2, truth.coulomb_nm + truth.output_coulomb_nm,
                        truth.viscous_nm_s_rad, 1.0, params.backlash_rad, params.stiffness_nm_rad)
    controls = {name: replay_score(twin_replay(candidate, targets, torque_scale=candidate.drive_gain),
                                   observed)["twin_mrad"] / t12["floor"]["mrad"]
                for name, candidate in (("planted_rotor_with_nominal_output", planted), ("planted_lumped_rigid", lumped))}
    exact = Plant(truth, 0, start_rad=0.0)
    exact.rng = _Quiet()
    exact.torque_scale = scale
    zero = exact.raw() - exact.camera()
    exact.hold(0.0, 0.3, zero=zero)
    exact_trace = exact.run(targets, zero=zero)["q"]
    controls["exact_plant"] = replay_score(exact_trace, observed)["twin_mrad"] / t12["floor"]["mrad"]
    controls["exact_plant_first_five"] = replay_score(exact_trace, observed[:5])["twin_mrad"] / first_five["floor"]["mrad"]
    if any(not math.isfinite(float(v)) for v in (t12["floor"]["mrad"], t12["twin_mrad"], t6["drive_gain_error_pct"])):
        status = "fail"  # fail closed on a non-finite fact
    return {"gate": "S6", "status": status, "unit_gates": unit, "t2_controls_x_floor": controls, "facts": facts, "t6": t6, "t5": t5, "identification": ident,
            "twin": dataclasses.asdict(params), "t1_t2": t12, "took_s": round(time.time() - started, 1),
            "truth_check": truth_check(truth, params, t5, t6)}


def truth_check(truth: Truth, params: TwinParams, t5: Mapping[str, Any], t6: Mapping[str, Any]) -> dict[str, Any]:
    """The scorer's view: every recovered number beside the planted one (the only place Truth is read)."""

    def pct(found: float | None, planted: float) -> float:
        return 100.0 * (found - planted) / planted if found is not None and planted else math.nan

    raw_scale = t6["raw"]["known_mass_scale"]
    return {
        "drive_gain": {"planted": truth.drive_gain, "found": raw_scale, "error_pct": pct(raw_scale, truth.drive_gain)},
        "backlash_arcmin": {"planted": truth.backlash_rad * ARCMIN_PER_RAD, "found": t5["backlash_rad"] * ARCMIN_PER_RAD,
                            "ci95_arcmin": [v * ARCMIN_PER_RAD for v in t5["gap_ci95_rad"]],
                            "planted_inside_ci": bool(t5["gap_ci95_rad"][0] <= truth.backlash_rad <= t5["gap_ci95_rad"][1])},
        "stiffness_nm_rad": {"planted": truth.stiffness_nm_rad, "found": t5["stiffness_nm_rad"],
                             "error_pct": pct(t5["stiffness_nm_rad"], truth.stiffness_nm_rad),
                             "ci95": t5.get("stiffness_ci95_nm_rad"),
                             "planted_inside_ci": bool(t5.get("stiffness_ci95_nm_rad") and
                                                       t5["stiffness_ci95_nm_rad"][0] <= truth.stiffness_nm_rad <= t5["stiffness_ci95_nm_rad"][1])},
        # The estimator observes both bodies in sliding contact. The replay stores each body's parameters separately.
        "inertia_kg_m2": {"planted_rotor": truth.inertia_kg_m2, "planted_rotor_plus_output": truth.inertia_kg_m2 + truth.output_inertia_kg_m2,
                          "found": params.inertia_kg_m2,
                          "found_total": params.inertia_kg_m2 + REPLAY_OUTPUT_INERTIA,
                          "error_pct": pct(params.inertia_kg_m2, truth.inertia_kg_m2)},
        "coulomb_nm": {"planted_rotor_plus_output": truth.coulomb_nm + truth.output_coulomb_nm, "planted_rotor": truth.coulomb_nm,
                       "found": params.coulomb_nm, "found_total": params.coulomb_nm + REPLAY_OUTPUT_FRICTION,
                       "error_pct": pct(params.coulomb_nm, truth.coulomb_nm)},
        "viscous_nm_s_rad": {"planted": truth.viscous_nm_s_rad, "found": params.viscous_nm_s_rad},
    }


# =========================================================================== the archive: the real CAN 16 tapes
def _same_bench_commands(reference, trace, *, regenerated: bool) -> bool:
    if not np.array_equal(reference.t, trace.t):
        return False
    for key in ("q_target", "qd_target", "qdd_target", "tau_ff"):
        sent, replayed = getattr(reference, key), getattr(trace, key)
        if not np.all(np.isfinite(sent)) or not np.all(np.isfinite(replayed)):
            return False
        # WHY: the July physical replays used the identical tape. Regenerating the sim tape on a later
        # math runtime changes cancellation near zero by a few rounding units of the channel's scale.
        tolerance = 32 * np.finfo(float).eps * np.max(np.abs(sent)) if regenerated else 0.0
        if not np.allclose(sent, replayed, atol=tolerance, rtol=0):
            return False
    return True


def archive_check(root: Path = ARCHIVE_TAPES) -> dict[str, Any]:
    """What the real Jul 28 tapes can grade: T1 (two identical plays of each tape: below the 5-repeat minimum) and T2 of the stock MuJoCo
    twin (the 2026-12-10 servo-roadmap sim bundle) over the real pair floor, which is a proxy floor (2 repeats), so partial at best."""
    from traj_integration_tests.metrics import sim_real_rms_rad  # noqa: PLC0415
    from traj_integration_tests.trace import RunTrace  # noqa: PLC0415

    from ..cards.servo_gates import SERVO  # noqa: PLC0415
    from ..metrics.servo_gates import evaluate  # noqa: PLC0415

    rows = []
    for tape_name in ("chirp", "fast_step", "gentle_step", "out_and_back", "zigzag"):
        name = f"{tape_name}__real__ff_fb"
        try:
            a, b = (RunTrace.load(root / bundle, name) for bundle in REAL_BUNDLES)
            sim = RunTrace.load(root / STOCK_SIM_BUNDLE, f"{tape_name}__sim__ff_fb")
        except (OSError, FileNotFoundError, KeyError) as error:
            rows.append({"tape": tape_name, "refused": str(error)})
            continue
        def same_play(trace, environment):
            return (trace.trajectory_name == tape_name and trace.environment == environment and not trace.aborted
                    and trace.control_mode == "ff_fb" and a.meta.get("pid") and trace.meta.get("pid") == a.meta["pid"]
                    and (environment == "sim" or trace.meta.get("can_id") == CAN_ID)
                    and np.all(np.isfinite(trace.q_meas))
                    and _same_bench_commands(a, trace, regenerated=environment == "sim"))

        if not (same_play(a, "real") and same_play(b, "real") and same_play(sim, "sim")):
            rows.append({"tape": tape_name, "refused": "station, commands, controller, or completed observations differ"})
            continue
        if not a.started_at or not b.started_at or a.started_at == b.started_at:
            rows.append({"tape": tape_name, "refused": "two distinct physical execution times required"})
            continue
        floor = 1000.0 * float(sim_real_rms_rad(a, b))
        twin = 1000.0 * float(np.median([sim_real_rms_rad(sim, a), sim_real_rms_rad(sim, b)]))
        if floor <= 0 or not math.isfinite(floor):
            rows.append({"tape": tape_name, "real_pair_floor_mrad": floor, "stock_twin_mrad": twin,
                         "refused": "the pair provides no positive finite floor for a fidelity ratio"})
            continue
        gates = {g.id: g for g in evaluate({"floor": {"kind": "pair", "repeats": 2, "mrad": floor}, "twin_mrad": twin}, SERVO,
                                           allocation_mrad=ALLOCATION_MRAD)}
        row = {"tape": tape_name, "real_pair_floor_mrad": floor, "stock_twin_mrad": twin, "ratio": twin / floor,
               "T1": gates["T1"].status, "T2": gates["T2"].status}
        # The shakeout includes a third gentle step. Keep the historical two-run metric comparable.
        if (root / "hw_shakeout" / f"{name}.npz").is_file():
            extra = RunTrace.load(root / "hw_shakeout", name)
            trials = [a, b, extra]
            if same_play(extra, "real") and extra.started_at and extra.started_at not in (a.started_at, b.started_at):
                score = replay_score(sim.q_meas, np.stack([r.q_meas for r in trials]))
                row["matched_archive_replays"] = {
                    "bundles": [*REAL_BUNDLES, "hw_shakeout"], "started_at": [r.started_at for r in trials],
                    "start_position_rad": [r.meta.get("start_position_rad") for r in trials],
                    "floor": score["floor"], "twin_mrad": score["twin_mrad"],
                    "T1": next(g.status for g in evaluate(score, SERVO, allocation_mrad=ALLOCATION_MRAD) if g.id == "T1")}
        rows.append(row)
    return {"source": f"{root} ({', '.join(REAL_BUNDLES)} real; {STOCK_SIM_BUNDLE} stock MuJoCo twin), ff_fb tapes",
            "rows": rows, "T5": "not_run: no output-side camera dwells or staircase on the real tapes",
            "T6": "not_run: no known-mass sweeps of CAN 16 on record"}


# =========================================================================== receipts
def receipt(seeds: Sequence[int], faults: Sequence[str] = (), *, with_archive: bool = True) -> dict[str, Any]:
    """A robot_acceptance/1 run (mode twin, provisional) of S4 and S6 over ``seeds`` independent plants; every seed must pass for a pass."""
    seeds = list(seeds)
    if not seeds:
        raise ValueError("no seeds: a receipt over zero plants would pass vacuously")
    per_seed = []
    for seed in seeds:
        truth = draw_truth(seed)
        per_seed.append({"seed": seed, "truth": dataclasses.asdict(truth), "S4": boots(truth, seed, trust_stale="S4" in faults),
                         "S6": unit_twin(truth, seed, faults=faults)})

    def worst(gate: str) -> str:
        found = [row[gate]["status"] for row in per_seed]
        return next((s for s in ("fail", "not_run", "partial") if s in found), "pass")

    stamp = time.strftime("%Y-%m-%dT%H-%M-%S", time.gmtime()) + f".{int(time.time() * 1e6) % 1_000_000:06d}Z"
    gates = []
    for gid, title, stage in (("S4", "Homes repeatably: spread of 5 homes within its stop allocation", "bringup"),
                              ("S6", "Unit twin gates T1 T2 T5 T6 pass", "performance")):
        evidence = {"provisional": True, "simulated": True, "seeds": seeds, "faults": list(faults),
                    "per_seed": [{"seed": r["seed"], "status": r[gid]["status"],
                                  **({"sigma_mrad": r[gid]["sigma_mrad"], "truth_max_rotor_error_mrad": r[gid]["truth_max_rotor_error_mrad"],
                                      "empty_plans": r[gid]["empty_plans"]} if gid == "S4" else
                                     {g: u["status"] for g, u in r[gid]["unit_gates"].items()})} for r in per_seed]}
        gates.append({"id": gid, "subject": DEPLOYMENT, "title": title, "stage": stage, "status": worst(gid), "evidence": evidence})
    counts = {k: sum(1 for g in gates if g["status"] == k) for k in ("pass", "fail", "partial", "not_run")}
    return {
        "schema": "robot_acceptance/1", "deployment": DEPLOYMENT, "rung": "servo", "model": "servo", "stamp": stamp, "mode": "twin",
        "verdict": "green" if counts["pass"] == len(gates) else "red", "counts": counts, "gates": gates,
        "provisional": True, "faults": list(faults), "seeds": seeds, "producer": "sim2real.hardware.bench_rotor_m2",
        "disclosure": ("Simulation only, provisional. Each seed is an independently perturbed hidden plant; the procedure and the fits are "
                       "graded against that planted truth. This cannot score physical fidelity: whether the real CAN 16 gearbox and drive "
                       "behave like this plant is untested until real tapes run. The output camera is a VIRTUAL fixture (the bench has none "
                       "of record). CAN 16 has no stop allocation of record, so S4 is partial at best. Versioned file only: never "
                       "robot_acceptance{,_twin}/*/latest.json."),
        "per_seed": per_seed,
        "archive": archive_check() if with_archive else None,
    }


def encoder_replay_receipt(rows: Sequence[Mapping[str, Any]]) -> dict[str, Any]:
    """Score the bench encoder experiment separately from the virtual fixture study."""
    from ..cards.servo_gates import SERVO, UNIT_GATES
    from ..metrics.servo_gates import evaluate

    seeds = [row["seed"] for row in rows]
    if not seeds or len(set(seeds)) != len(seeds):
        raise ValueError("expected distinct nonempty replay seeds")
    trials = []
    for row in rows:
        floor, error = row["floor"], row["twin_mrad"]
        if not (math.isfinite(floor["mrad"]) and floor["mrad"] > 0 and math.isfinite(error) and error >= 0):
            raise ValueError("invalid measured replay error or repeat floor")
        facts = {"floor": floor, "twin_mrad": error}
        gates = {g.id: g.status for g in evaluate(facts, SERVO, allocation_mrad=None) if g.id in UNIT_GATES}
        trials.append({"seed": row["seed"], **facts, **gates})
    status = "fail" if any("fail" in (r["T1"], r["T2"]) for r in trials) else "partial"
    stamp = time.strftime("%Y-%m-%dT%H-%M-%S", time.gmtime()) + f".{int(time.time() * 1e6) % 1_000_000:06d}Z"
    evidence = {"provisional": True, "simulated": True, "per_seed": trials, "observer": "board encoder"}
    return {"schema": "robot_acceptance/1", "deployment": DEPLOYMENT, "rung": "servo", "model": "servo",
            "mode": "twin", "stamp": stamp, "verdict": "red", "provisional": True, "faults": [], "seeds": seeds,
            "producer": "sim2real.hardware.bench_rotor_m2", "protocol": "encoder_replay",
            "counts": {s: int(status == s) for s in ("pass", "fail", "partial", "not_run")},
            "gates": [{"id": "S6", "subject": DEPLOYMENT, "stage": "performance", "title": "Unit twin gates T1 T2 T5 T6 pass",
                       "status": status, "evidence": evidence}],
            "disclosure": "Board-relative zero and nominal torque scale. T5 requires output-side evidence and T6 an independent torque reference."}


def save(result: Mapping[str, Any], root: Path = RECEIPTS) -> Path:
    """One versioned file per run (``<stamp>[-fault-X].json``), never latest.json: other lanes own the deployment's latest records."""
    root.mkdir(parents=True, exist_ok=True)
    path = root / (result["stamp"] + ("-fault-" + "-".join(result["faults"]) if result["faults"] else "") + ".json")
    path.write_text(json.dumps(result, indent=1, default=_plain) + "\n", encoding="utf-8")
    return path


def publish(result: Mapping[str, Any], root: Path = TWIN_RESULTS) -> Path:
    """The nominal receipt where the roadmap's sim side reads twin runs: ``<root>/<stamp>.json`` only. WHY never latest.json and never a
    fault run (Servo M2 lane brief, 2026-12-10): other lanes own the deployment's latest records, and a mutation run is not the robot's."""
    if result["faults"]:
        raise ValueError("fault runs are controls: they stay in the archive receipts, never in robot_acceptance_twin")
    if result.get("protocol") != "encoder_replay":
        raise ValueError("virtual fixture study belongs in archive receipts only")
    root.mkdir(parents=True, exist_ok=True)
    path = root / f"{result['stamp']}.json"
    if path.exists():
        raise FileExistsError(path)
    path.write_text(json.dumps(result, indent=1, default=_plain) + "\n", encoding="utf-8")
    return path


def _plain(value: Any) -> Any:
    if isinstance(value, (np.floating, np.integer)):
        return value.item()
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, float) and not math.isfinite(value):
        return str(value)
    raise TypeError(type(value))


def _main(argv: list[str] | None = None) -> int:
    import argparse  # noqa: PLC0415

    parser = argparse.ArgumentParser(prog="python -m sim2real.hardware.bench_rotor_m2", description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="verb", required=True)
    run = sub.add_parser("run", help="S4 + S6 on independently perturbed plants; a versioned receipt under RECEIPTS")
    run.add_argument("--seeds", default="0,1,2,3,4")
    run.add_argument("--fault", action="append", default=[], help="S4 (stale boot record trusted), S6 (no identification), T6 (no scale)")
    run.add_argument("--no-archive", action="store_true")
    run.add_argument("--no-save", action="store_true")
    run.add_argument("--publish", action="store_true", help="use encoder-replay MEASUREMENTS --publish for a bench receipt")
    replay = sub.add_parser("encoder-replay", help="score fixture-free bench replay measurements")
    replay.add_argument("measurements", type=Path)
    replay.add_argument("--publish", action="store_true")
    args = parser.parse_args(argv)
    if args.verb == "encoder-replay":
        import hashlib

        raw = args.measurements.read_bytes()
        experiment = json.loads(raw)
        if (experiment["deployment"] != DEPLOYMENT or experiment["protocol"] != "encoder_replay"
                or experiment["camera"] != "disconnected" or experiment["mass_attached"] is not False):
            parser.error("expected CAN16 bench replay with the output camera disconnected and no attached mass")
        result = encoder_replay_receipt(experiment["per_seed"])
        result["measurements_sha256"] = hashlib.sha256(raw).hexdigest()
        result["source"] = experiment["source"]
        print(save(result))
        if args.publish:
            print(publish(result))
        return 0
    if args.publish:
        parser.error("publish fixture-free results with encoder-replay; run saves the virtual fixture study")
    result = receipt([int(s) for s in args.seeds.split(",") if s], args.fault, with_archive=not args.no_archive)
    for row in result["per_seed"]:
        s4, s6 = row["S4"], row["S6"]
        units = " ".join(f"{g}={u['status']}({u['value'] if not isinstance(u['value'], float) else round(u['value'], 3)})"
                         for g, u in s6["unit_gates"].items())
        print(f"seed {row['seed']}: S4 {s4['status']} sigma {s4['sigma_mrad'] and round(s4['sigma_mrad'], 3)} mrad, "
              f"{s4['empty_plans']} empty plans, truth max {s4['truth_max_rotor_error_mrad'] and round(s4['truth_max_rotor_error_mrad'], 2)} "
              f"mrad | S6 {s6['status']} {units} ({s6['took_s']} s)")
    for row in result["per_seed"]:
        print(f"seed {row['seed']} T2 controls (x floor): " + ", ".join(f"{k} {v:.2f}" for k, v in row["S6"]["t2_controls_x_floor"].items()))
    for gate in result["gates"]:
        print(f"{gate['id']} {gate['status']} (provisional, sim only)")
    if result["archive"]:
        for row in result["archive"]["rows"]:
            print("archive", row)
    if not args.no_save:
        print(save(result))
    if args.publish:
        print(publish(result))
    return 0


if __name__ == "__main__":
    raise SystemExit(_main())
