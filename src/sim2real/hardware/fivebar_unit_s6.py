"""Unit-twin S6 (T1 T2 T5 T6) for the five-bar pilot's boards, each on its own record, in SIMULATION.

    env -u VIRTUAL_ENV ~/bam_ws/src/dev/bam_rack_twin/.venv/bin/python -m sim2real.hardware.fivebar_unit_s6 run      # every board -> a receipt
    env -u VIRTUAL_ENV ~/bam_ws/src/dev/bam_rack_twin/.venv/bin/python -m sim2real.hardware.fivebar_unit_s6 answer <receipt> bam-fb-arm
    env -u VIRTUAL_ENV ~/bam_ws/src/dev/bam_rack_twin/.venv/bin/python -m sim2real.hardware.fivebar_unit_s6 board j2 --seeds 0,1

The slot units of bam_fb_pilot_nov_28_2026 (Deployment DB installs): ``bam-fb-arm`` = w1-w3 (CAN 14-16, moteus c1 + SteadyWin
GIM4305-10, integrated 10:1) and ``fivebar-bench`` = j1 / j2 / c1 (CAN 11-13, moteus r4.11 + JMC 60ASM400 + AD60-G10 10:1), all on
fdcanusb 0607623A. The claw (CAN 17, a c1 + GIM4305-10) is a board of fivebar-bench's record but of no pilot slot; it is measured
for North Shore's seven-drive arm only (``board claw``).

The recipe is NOT forked: it is ``sim2real.hardware.bench_rotor_m2``'s S6 (the CAN 16 bench rotor: a hidden two-inertia plant drawn
per seed, T6 from a weighed mass by ``bam_rack_twin.drive_gain`` + ``sim2real.fit.known_mass``, T5 ratio on camera + the rack's
backlash fit + the gear stiffness from that mass's windup by ``gear_windup.fit_windup``, T1 / T2 from 40 repeats of a held-out
tape), loaded as a private module copy per board whose description is rebound to that board's record. Nothing in
bench_rotor_m2 is edited; its sha256 goes into every answer.

WHY T5 reads not_run and S6 partial at best (the roadmap coordinator's ruling, 2026-12-12, the pendulum's option b): T5 is
judged only against what the REAL cell can measure, and neither the pilot cell nor North Shore's design has an output-observing
camera per joint or a weighed load fixture (REAL_CELL_FIXTURES). The recipe still measures the windup stiffness on the twin
(twist encoder - camera against a weighed mass's load); that is kept as a STUDY in every row (``stiffness_study``) and in
docs/fivebar-unit-s6-stiffness-study.md, never as gate evidence. T6 (known-mass drive gain) uses the same virtual weighed mass,
so it reads not_run too (NO_REAL_T6) and its numbers live in each row's ``t6_study``. T1 / T2 use NO fixture input: the peer's
verified encoder-only estimator (ENCODER_ONLY_BOARDS j1 / j2 / c1, ESTIMATOR_SOURCE) scored on the board-only held-out
reference (j1 / j2 / c1); the wrists and the claw use the peer's position-tapes method (POSITION_TAPES_SOURCE, replacing
gim_encoder_fit.py). The
recipe's own camera-aligned, virtual-fixture T1 / T2 are kept as ``virtual_calibration_study``.

The must-fail control, per board, every seed, on that board's own drive (robot_skills slot_credit: a slot is credited only with
a caught control on one of its drives):

- ``T2-friction-x4``: the identified twin of record's Coulomb friction x4 (pendulum_acceptance's S6 fault), replayed on the same
  held-out repeats: T2 must fail. (bench_rotor_m2's own S6 fault, the description as the twin, is run and reported but cannot
  be a required control: on a draw near the description it stays green.) The study's ``T5-no-load`` (mass absent, load still
  assumed) is the stiffness test's power, not a control.

WHY provisional (as bench_rotor_m2): a simulation shows the procedure and the fits recover a planted truth on this board's own
gains, current limit, ratio and torque constant; it cannot score whether the real gearbox behaves like this plant. The output
camera and the weighed mass are VIRTUAL fixtures (no five-bar board has an output camera or a known-mass bench of record).
"""

from __future__ import annotations

import argparse
import dataclasses
import hashlib
import importlib.util
import json
import math
import re
import subprocess
import sys
import time
from collections.abc import Iterable, Mapping, Sequence
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
from pathlib import Path
from types import ModuleType
from typing import Any

import numpy as np

SCHEMA = "sim2real/fivebar-unit-s6/1"
DEV_PKGS = Path("/home/bam/bam_ws/src/dev/bam_dev_pkgs")
DEV_REF = "origin/main"
RECORDS = {"bam-fb-arm": "src/dev/bam_rack_twin/records/bam-fb-arm/deployment.json",
           "fivebar-bench": "src/dev/bam_rack_twin/records/fivebar-bench/deployment.json"}
HARDWARE = "src/core/bam_robot_descriptions/hardware/bam_fb_v2/{joint}/hardware.py"
# board -> (unit record, component id): the slot units' boards (Deployment DB Slot.drives) and the claw (North Shore only)
BOARDS = {"w1": ("bam-fb-arm", "can14"), "w2": ("bam-fb-arm", "can15"), "w3": ("bam-fb-arm", "can16"),
          "j1": ("fivebar-bench", "can11"), "j2": ("fivebar-bench", "can12"), "c1": ("fivebar-bench", "can13"),
          "claw": ("fivebar-bench", "can17")}
UNITS = {"bam-fb-arm": ("w1", "w2", "w3"), "fivebar-bench": ("j1", "j2", "c1")}
SEEDS = tuple(range(14))  # WHY 14 (the coordinator, 2026-12-12): every peer-verified encoder-split seed
CONTROLS = ("T2-friction-x4", "T5-no-load")
# WHY only T2-friction-x4 is REQUIRED on every draw (2026-12-12, 24 first draws): T5's "stiffness measured" is a 95 % CI that
# excludes zero compliance, so with NO load the fit still calls a (meaningless) stiffness measured on about one draw in twenty
# (2 of 24: w2 seed 3, j1 seed 1), its nominal false-positive rate. T5-no-load is therefore reported as the stiffness test's
# power (draws caught / draws), never silently counted as caught; the verdict's must-fail control is the deterministic one.
REQUIRED_CONTROLS = ("T2-friction-x4",)
# WHY not bench_rotor_m2's own S6 fault (the description as the twin) as a required control (2026-12-12, first w1 draw): the
# description sits inside the hidden draws, so on a draw near it T2 stays green and the "control" is blind; it is still run and
# reported (``description_twin``). The pendulum's S6 fault (pendulum_acceptance TwinSource: "the twin of record's friction x4")
# separates on every draw.
FRICTION_FAULT = 4.0

# WHY T5 is not_run (the roadmap coordinator's ruling, 2026-12-12, the pendulum's option b): T5 is judged only against what
# the REAL cell can measure; a twin may not claim stiffness through a fixture the real cell lacks. The windup measures twist
# against an output-observing camera per joint and loads it with a weighed mass; neither real cell has either. A cell gets
# T5 back only when BOTH are named here, from its own records.
NO_REAL_T5 = "no output observation / load fixture on the real cell"
# WHY T6 too (the coordinator, 2026-12-12): its known-mass drive gain goes through the same virtual weighed mass; T1 / T2 with
# the friction control carry what is real. bench_rotor_m2 (CAN 16) still credits T6 through its virtual mass: its owners decide.
NO_REAL_T6 = "no load fixture on the real cell"
REAL_CELL_FIXTURES = {
    "bam_fb_pilot_nov_28_2026": {
        "output_observation": None, "load_fixture": None,
        "checked": ("robotparts boms/pilot-cell.toml + five-bar-arm.toml: cameras are the overhead D435 042222070792 (pick / "
                    "hand-eye, the tool, not each joint's output), a side D435 and the OBSBOT side view (observability); "
                    "bam_dev_pkgs origin/main src/deployments/bam_fb_pilot_nov_28_2026 (description/devices_of_record.py, "
                    "calibration/: one hand-eye pose + joint offsets, no per-joint output tag track); no weighed-mass or load "
                    "fixture in any of them (2026-12-12)")},
    "north_shore_transfer_station": {
        "output_observation": None, "load_fixture": None,
        "checked": ("North Shore's arm is the same bam_fb_v2 five-bar (driver_moteus north_shore_m2_acceptance ARM_DRIVES); its "
                    "design names no per-joint output camera or load fixture (2026-12-12)")},
}


def real_t5(cell: str = "bam_fb_pilot_nov_28_2026") -> bool:
    fixtures = REAL_CELL_FIXTURES.get(cell) or {}
    return bool(fixtures.get("output_observation") and fixtures.get("load_fixture"))


def real_t6(cell: str = "bam_fb_pilot_nov_28_2026") -> bool:
    return bool((REAL_CELL_FIXTURES.get(cell) or {}).get("load_fixture"))


def gate_unit_gates(facts: Mapping[str, Any], *, cell: str = "bam_fb_pilot_nov_28_2026") -> dict[str, dict[str, Any]]:
    """S6's unit gates on ``facts`` as the real cell can judge them: T5 not_run with NO_REAL_T5 unless the cell has both fixtures."""
    from ..cards.servo_gates import SERVO, UNIT_GATES  # noqa: PLC0415
    from ..metrics.servo_gates import evaluate  # noqa: PLC0415

    dropped = ({"encoder_blind"} if not real_t5(cell) else set()) | ({"drive_gain_error_pct"} if not real_t6(cell) else set())
    judged_facts = {k: v for k, v in facts.items() if k not in dropped}
    gates = {g.id: g for g in evaluate(judged_facts, SERVO, allocation_mrad=None)}
    out = {gid: {"status": gates[gid].status, "value": gates[gid].value, "target": str(gates[gid].target), "detail": gates[gid].detail}
           for gid in UNIT_GATES}
    if not real_t5(cell):
        out["T5"]["detail"] = NO_REAL_T5
    if not real_t6(cell):
        out["T6"]["detail"] = NO_REAL_T6
    return out


def s6_status(gates: Mapping[str, Mapping[str, Any]]) -> str:
    """pass when T1 T2 T5 T6 pass; partial when only T5 / T6 are not_run (no fixture on the real cell) and the rest pass (the
    pendulum's rule); else fail."""
    statuses = {gid: gate["status"] for gid, gate in gates.items()}
    if all(s == "pass" for s in statuses.values()):
        return "pass"
    if any(s == "fail" for s in statuses.values()):
        return "fail"
    if all(s == "not_run" for s in statuses.values()):
        return "not_run"  # nothing measured
    excused = {g for g in ("T5", "T6") if statuses.get(g) == "not_run"}
    if excused and all(s == "pass" for g, s in statuses.items() if g not in excused):
        return "partial"
    return "fail"
ARCMIN = math.pi / (180.0 * 60.0)
MOTEUS_KT = 8.27  # moteus: torque constant N.m/A = 8.27 / Kv (rpm/V), rotor side


@dataclass(frozen=True)
class ServoType:
    """What a board's part type contributes that its board record does not: the description's priors (output side), the hidden
    plant's draw ranges, the virtual fixture's weighed mass and the replay's output body. Every number says where it is from."""

    name: str
    prior: Mapping[str, float]
    draws: Mapping[str, tuple[float, float]]  # absolute ranges, or "_scale" ranges on the prior
    mass_kg: float
    mass_radius_m: float
    replay_output_inertia: float
    replay_output_friction: float
    sources: Mapping[str, str]
    datasheet_backlash_arcmin: float = math.nan  # the part's published gap: T1 / T2's twin gap (no fixture needed)


GIM4305 = ServoType(
    "steadywin-gim4305-10",
    prior={"inertia_kg_m2": 1.4e-3, "coulomb_nm": 0.05, "viscous_nm_s_rad": 0.005, "drive_gain": 1.0, "backlash_rad": 0.0,
           "stiffness_nm_rad": math.inf},
    draws={"inertia_scale": (0.8, 1.25), "coulomb_scale": (0.7, 1.4), "viscous_nm_s_rad": (0.0, 0.01),
           "output_inertia_kg_m2": (1.0e-4, 3.0e-4), "output_coulomb_nm": (0.002, 0.006), "drive_gain": (0.90, 1.10),
           "backlash_arcmin": (6.0, 30.0), "stiffness_nm_rad": (30.0, 120.0)},
    mass_kg=0.5, mass_radius_m=0.10, replay_output_inertia=1.5e-4, replay_output_friction=0.004, datasheet_backlash_arcmin=15.0,
    sources={
        "datasheet_backlash": "15 arcmin: robotparts steadywin-gim4305-10 sources/steadywin_page.py backlash "
                              "('减速器齿轮背隙(Reducer Gear Backlash)')",
        "prior": "robotparts steadywin-gim4305-10 sources/estimates.py (2026-11-16): rotor_inertia 0.14 kg.cm2 reflected = 0.0014 "
                 "kg.m2 at the output, coulomb_friction 0.05 N.m, viscous_friction 0.005 N.m.s/rad (estimates from the rack's units)",
        "draws": "bench_rotor_m2.draw_truth's ranges (the CAN 16 bench is a 10:1 hobby planetary of this class); viscous up to the "
                 "estimate's 0.01; backlash 6-30' spans the datasheet's 15' (robotparts sources/steadywin_page.py); stiffness "
                 "30-120 N.m/rad: NOT published and never measured (robotparts torsional_stiffness note), a hidden draw only",
        "fixture": "VIRTUAL weighed mass 0.5 kg at 0.10 m (0.49 N.m peak): under the 2 A x Kt current cap (~1.05 N.m) less "
                   "friction and under the rated 1.0 N.m continuous (bam_fb_v2 w1/hardware.py cap_nm WHY)",
    })

JMC60_AD60 = ServoType(
    "jmc-60asm400-5-1024c + stepperonline-ad60-g10-d14",
    prior={"inertia_kg_m2": 7.1e-3, "coulomb_nm": 0.4, "viscous_nm_s_rad": 0.01, "drive_gain": 1.0, "backlash_rad": 0.0,
           "stiffness_nm_rad": math.inf},
    draws={"inertia_scale": (0.8, 1.25), "coulomb_scale": (0.7, 1.4), "viscous_nm_s_rad": (0.0, 0.05),
           "output_inertia_kg_m2": (5.0e-3, 1.5e-2), "output_coulomb_nm": (0.02, 0.06), "drive_gain": (0.90, 1.10),
           "backlash_arcmin": (1.5, 6.0), "stiffness_nm_rad": (3.0e3, 1.5e4)},
    mass_kg=20.0, mass_radius_m=0.04, replay_output_inertia=1.0e-2, replay_output_friction=0.04, datasheet_backlash_arcmin=3.0,
    sources={
        "datasheet_backlash": "3 arcmin: robotparts stepperonline-ad60-g10-d14 parameters.json backlash ('BACKLASH@NO-LOAD(arcmin)', "
                              "sources/stepperonline_datasheet.py)",
        "prior": "robotparts: jmc-60asm400-5-1024c rotor_inertia 0.58 kg.cm2 (sources/jmc_drawing.py) + ad60-g10-d14 "
                 "gearbox_input_inertia 0.13 kg.cm2 (parameters.json, class prior), x 10^2 = 0.0071 kg.m2 at the output; "
                 "coulomb 0.04 N.m at the motor shaft (sources/estimates.py) x 10 = 0.4 N.m; viscous 0.01 N.m.s/rad (agent: no "
                 "figure of record)",
        "draws": "inertia / Coulomb as bench_rotor_m2's scale ranges on the prior; backlash 1.5-6' spans the AD60's datasheet 3' "
                 "(robotparts stepperonline-ad60-g10-d14 backlash); stiffness 3e3-1.5e4 N.m/rad: NOT published for the AD60, a "
                 "hidden draw spanning 60 mm 3' helical planetaries (agent: ~1-4 N.m/arcmin class); output body 5e-3-1.5e-2 "
                 "kg.m2 (flange + fixture arm; keeps the spring mode inside the plant's 0.2 ms step)",
        "fixture": "VIRTUAL weighed mass 8.0 kg at 0.06 m (4.71 N.m peak): under the AD60's 18 N.m (bam_fb_v2 j1/hardware.py "
                   "cap_nm) and the composed rated 12.32 N.m continuous. WHY short and heavy (2026-12-12, first draw): 4 kg at "
                   "0.20 m (0.16 kg.m2) left the board's own kp 200 / kd 4 loop at damping ratio ~0.14, its holds still ringing "
                   "at the windup fit and its sweeps non-monotonic (T6 36 % off); 0.029 kg.m2 keeps it near 0.3",
    })

TYPES = {"steadywin-gim4305-10": GIM4305, "jmc-60asm400-5-1024c": JMC60_AD60}


@dataclass(frozen=True)
class Board:
    """One board on its own record: the config of record (gains, current, ratio, Kv) and its joint's torque cap of record."""

    name: str
    unit: str
    can_id: int
    kp_nm_rad: float
    kd_nm_s_rad: float
    ki: float
    max_current_a: float
    ratio: float  # rotor turns per output turn
    kv: float
    cap_nm: float  # the joint's cap of record (hardware folder settings.cap_nm)
    servo_type: ServoType
    sources: Mapping[str, str]

    @property
    def kt_out_nm_a(self) -> float:
        return MOTEUS_KT / self.kv * self.ratio

    @property
    def drive_cap_nm(self) -> float:
        """The torque the board can command: the cap of record, bounded by its configured current x the torque constant."""
        return min(self.cap_nm, self.max_current_a * self.kt_out_nm_a)


def _git_show(path: str, ref: str = DEV_REF, repo: Path = DEV_PKGS) -> str:
    return subprocess.run(["git", "-C", str(repo), "show", f"{ref}:{path}"], check=True, capture_output=True, text=True).stdout


def dev_commit(ref: str = DEV_REF, repo: Path = DEV_PKGS) -> str:
    return subprocess.run(["git", "-C", str(repo), "rev-parse", ref], check=True, capture_output=True, text=True).stdout.strip()


def board(name: str, *, show=_git_show) -> Board:
    """``name``'s board from its own record (bam_dev_pkgs origin/main): the moteus config of record and the joint's cap."""
    unit, component = BOARDS[name]
    record = json.loads(show(RECORDS[unit]))
    entry = next(c for c in record["components"] if c["id"] == component)
    config = entry["moteus_config"]
    hardware = show(HARDWARE.format(joint=name))
    cap = re.search(r'settings=\{[^}]*"cap_nm":\s*([0-9.]+)', hardware)
    can = re.search(r"can_id=(\d+)", hardware)
    part = next((key for key in TYPES if key in hardware), None)
    if cap is None or can is None or part is None:
        raise ValueError(f"{name}: its hardware folder names no cap_nm / can_id / known part type")
    if int(can.group(1)) != entry["can_id"]:
        raise ValueError(f"{name}: hardware folder CAN {can.group(1)} != record {entry['can_id']}")
    ratio = 1.0 / float(config["rotor_to_output_ratio"])
    two_pi = 2.0 * math.pi
    return Board(name=name, unit=unit, can_id=int(entry["can_id"]), kp_nm_rad=float(config["kp"]) / two_pi,
                 kd_nm_s_rad=float(config["kd"]) / two_pi, ki=float(config.get("ki") or 0.0),
                 max_current_a=float(config["max_current_A"]), ratio=ratio, kv=float(config["Kv"]), cap_nm=float(cap.group(1)),
                 servo_type=TYPES[part],
                 sources={"config": f"bam_dev_pkgs {DEV_REF}:{RECORDS[unit]} {component} moteus_config ({config.get('source', '')[:120]})",
                          "cap_nm": f"bam_dev_pkgs {DEV_REF}:{HARDWARE.format(joint=name)} settings.cap_nm",
                          "kt": "moteus 8.27 / Kv (the board's own calibration) x the ratio",
                          "gains": "the board's servo.pid_position kp / kd (N.m/rev, output frame) / 2 pi; ki 0 on every board of record"})


# =========================================================================== the recipe, rebound per board
RECIPE_MODULE = "sim2real.hardware.bench_rotor_m2"


def recipe_path() -> Path:
    spec = importlib.util.find_spec(RECIPE_MODULE)
    if spec is None or spec.origin is None:
        raise ImportError(RECIPE_MODULE)
    return Path(spec.origin)


def recipe_sha256() -> str:
    return hashlib.sha256(recipe_path().read_bytes()).hexdigest()


def recipe_for(b: Board) -> ModuleType:
    """A private copy of bench_rotor_m2 whose description is ``b``'s: its PD gains, drive cap, ratio, the type's priors, draws and
    the weighed mass. WHY a copy and not a parameter: bench_rotor_m2 reads its description from module constants and is the M2
    owner's file; a copy per board rebinds them without editing (or racing) the shared code."""
    if b.ki:
        raise ValueError(f"{b.name}: ki {b.ki} on record; the recipe's board loop is PD")
    spec = importlib.util.spec_from_file_location(f"sim2real.hardware._fivebar_unit_s6_{b.name}", recipe_path())
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module  # dataclasses resolve their module by name while the copy executes
    spec.loader.exec_module(module)
    st = b.servo_type
    module.DEPLOYMENT = b.unit
    module.RATIO = b.ratio
    module.SECTOR_RAD = module.TAU / b.ratio
    module.KP, module.KD = b.kp_nm_rad, b.kd_nm_s_rad
    # WHY (2026-12-12, the first five-bar draws): Plant.run binds kp / kd as keyword DEFAULTS when the copy executes, so rebinding
    # the constants alone left every board on the CAN 16 bench's kp 2 / kd 0.05 (j1's sweeps lagged 2.5 rad). Its defaults are
    # rebound too, and tests/test_fivebar_unit_s6.py checks the loop a board's plant runs is that board's.
    run_defaults = dict(module.Plant.run.__kwdefaults__)
    run_defaults.update(kp=b.kp_nm_rad, kd=b.kd_nm_s_rad)
    module.Plant.run.__kwdefaults__ = run_defaults
    module.CAP_NM = b.drive_cap_nm
    module.PRIOR = dict(st.prior)
    module.MASS_KG, module.MASS_RADIUS_M = st.mass_kg, st.mass_radius_m
    module.REPLAY_OUTPUT_INERTIA, module.REPLAY_OUTPUT_FRICTION = st.replay_output_inertia, st.replay_output_friction
    module.ALLOCATION_MRAD = None  # S6 reads no stop allocation (T4 is not a unit gate)
    draws = st.draws

    def draw_truth(seed: int):
        rng = np.random.default_rng(20_000 + 97 * b.can_id + seed)
        return module.Truth(
            inertia_kg_m2=st.prior["inertia_kg_m2"] * rng.uniform(*draws["inertia_scale"]),
            output_inertia_kg_m2=rng.uniform(*draws["output_inertia_kg_m2"]),
            coulomb_nm=st.prior["coulomb_nm"] * rng.uniform(*draws["coulomb_scale"]),
            viscous_nm_s_rad=rng.uniform(*draws["viscous_nm_s_rad"]),
            output_coulomb_nm=rng.uniform(*draws["output_coulomb_nm"]), drive_gain=rng.uniform(*draws["drive_gain"]),
            backlash_rad=rng.uniform(*draws["backlash_arcmin"]) * ARCMIN, stiffness_nm_rad=rng.uniform(*draws["stiffness_nm_rad"]),
            encoder_origin_rad=rng.uniform(0.0, module.TAU))

    module.draw_truth = draw_truth
    return module


def _no_load_plant(module: ModuleType):
    """The weighed mass absent: the plant ignores mass_on, while the procedure still computes the load it assumes."""

    class NoLoad(module.Plant):
        @property
        def mass_on(self) -> bool:
            return False

        @mass_on.setter
        def mass_on(self, value: bool) -> None:
            pass

    return NoLoad


# =========================================================================== T1 / T2 without any fixture: the encoder-only estimator
# WHY (the roadmap coordinator, 2026-12-12): T1 / T2 may consume no fixture-derived input. The recipe's own T1 / T2 take T5's
# windup gap and stiffness and T6's torque scale (virtual camera + weighed mass; a peer's J1 seed-5 check: 1.51x baseline, 1.57x
# without the windup gap, 2.01x without its stiffness) and align every held-out run on the camera. This is the peer's verified
# encoder-only estimator, integrated verbatim in method: /archive/datasets/bam_rig/servo_m1_sim/j1-replay-b2clU4/crosscheck.py
# (sha256 d52a1b3d5a3e...) and encoder_zero_all.py (sha256 9349ec71aa6d...): identify() inertia + friction on the three training
# tapes zeroed on the board's raw start reading, then the effective gap / stiffness / output-inertia share chosen ONLY by training
# encoder RMS; T1 / T2 scored against the BOARD-ONLY held-out reference (each repeat zeroed on its board's raw start, no camera).
# Its gap / stiffness / share are PREDICTIVE parameters (14 of the peer's 30 fits sit at the grid's top 12000): never a measured
# stiffness, so T5 stays not_run. Verified on j1 / j2 / c1 only: the wrists and the claw are not extrapolated to.
ENCODER_ONLY_BOARDS = ("j1", "j2", "c1")
GIM_BOARDS = ("w1", "w2", "w3", "claw")
ESTIMATOR_OF = {**{b: "encoder-split" for b in ENCODER_ONLY_BOARDS}, **{b: "position-tapes" for b in GIM_BOARDS}}
# WHY 18 for the position tapes (the coordinator, 2026-12-12): the peer's 18 verified seeds per drive, 16 and 17 fresh
SEEDS_OF = {"encoder-split": tuple(range(14)), "position-tapes": tuple(range(18))}
POSITION_TAPES_SOURCE = ("/archive/datasets/bam_rig/servo_m1_sim/output-inertia-XtWfkp/motion_fit.py sha256 "
                         "345ee1282d955f0f30bff144c5d3160d18c228f1638cc727142ba4d9c8a936bd, called as run_motion.py (sha256 "
                         "eeb661a40123997bf4b5b51ac319be164d898aca0a41c24208e4e9d0a3ed539b); replaces gim_encoder_fit.py 85113304")
INTEGRATOR_SOURCE = Path(__file__).with_name("closed_integrator.c")
INTEGRATOR_SHA256 = "ecf87529a1f388486cf8f49a3de05a685ec493f3d00578662bfbfbd7c8ce26cb"
INTEGRATOR_CACHE = Path.home() / ".cache" / "sim2real"


def seeds_for(name: str) -> tuple[int, ...]:
    return SEEDS_OF.get(ESTIMATOR_OF.get(name, ""), SEEDS)


def build_integrator(cache: Path = INTEGRATOR_CACHE, *, source: Path = INTEGRATOR_SOURCE) -> Path:
    """closed_integrator.so built from the HASHED C source (never a copied binary); refuses a source whose sha256 differs."""
    text = Path(source).read_bytes()
    digest = hashlib.sha256(text).hexdigest()
    if digest != INTEGRATOR_SHA256:
        raise ValueError(f"{source}: sha256 {digest} is not the verified closed_integrator.c {INTEGRATOR_SHA256}")
    cache = Path(cache)
    cache.mkdir(parents=True, exist_ok=True)
    built = cache / f"closed_integrator-{digest[:12]}.so"
    if not built.is_file():
        partial = cache / f".{built.name}.{time.time_ns()}"
        subprocess.run(["cc", "-O2", "-shared", "-fPIC", "-o", str(partial), str(source), "-lm"], check=True, capture_output=True)
        partial.replace(built)
    return built


# The position-tapes method, copied from the peer's motion_fit.py (sha256 345ee128..., checked 2026-12-12): one smooth and one
# stepped position tape, a 7-parameter fit (inertia, output inertia, Coulomb, output friction, viscous, gap, stiffness) on the
# C integrator (training ONLY: it must match the stock twin_replay to 1e-8 for two parameter sets on both tapes, else refused);
# final scores and faults stay on the stock recipe.twin_replay. Prediction only, never a measured stiffness.
def motion_targets(recipe, seed):
    rng = np.random.default_rng(153000 + seed)
    dt = recipe.CONTROL_DT
    tapes = []
    for smooth in (True, False):
        parts = [np.zeros(round(.2 / dt))]
        previous = 0.
        for _ in range(8):
            new = rng.uniform(-.8, .8)
            n = round(rng.uniform(.12, .46) / dt)
            cmd = (previous + (new - previous) * .5 * (1 - np.cos(np.linspace(0, np.pi, n)))) if smooth else np.full(n, new)
            parts.append(cmd)
            parts.append(np.full(round(rng.uniform(.05, .18) / dt), new))
            previous = new
        tapes.append(np.concatenate(parts))
    return tapes


def fit_motion(recipe, prior, output_guess, bearing_guess, runs, *, library: Path):
    import ctypes  # noqa: PLC0415

    from scipy.optimize import least_squares  # noqa: PLC0415

    lib = ctypes.CDLL(str(library))
    arr = np.ctypeslib.ndpointer(dtype=np.float64, ndim=1, flags="C_CONTIGUOUS")
    lib.closed_trace.argtypes = [arr, arr, ctypes.c_size_t, ctypes.c_double, ctypes.c_int, arr, ctypes.c_double, ctypes.c_double,
                                 ctypes.c_double, arr]
    lib.closed_trace.restype = None
    data = [(r["q_target"], np.gradient(r["q_target"], recipe.CONTROL_DT), r["q"]) for r in runs]

    def predict(values, target, velocity):
        q = np.empty_like(target)
        lib.closed_trace(values, target, len(q), recipe.DT, round(recipe.CONTROL_DT / recipe.DT), velocity, recipe.KP, recipe.KD,
                         recipe.CAP_NM, q)
        return q

    total = prior.inertia_kg_m2 + output_guess
    friction = prior.coulomb_nm + bearing_guess
    initial = np.array([total, output_guess, friction, bearing_guess, max(prior.viscous_nm_s_rad, .0001), math.radians(15 / 60), 64.])

    def unpack(point):
        mass, out, fc, bearing, visc, gap, stiff = initial * np.exp(point)
        return np.array([mass - out, out, fc - bearing, bearing, visc, gap, stiff])

    # The training predictor must BE the stock replay: two parameter sets, both training tapes (else refused, never used)
    for scale in (.8, 1.2):
        values = unpack(np.full(7, np.log(scale)))
        inertia, out, fc, bearing, visc, gap, stiff = values
        params = dataclasses.replace(prior, inertia_kg_m2=inertia, coulomb_nm=fc, viscous_nm_s_rad=visc, backlash_rad=gap,
                                     stiffness_nm_rad=stiff)
        recipe.REPLAY_OUTPUT_INERTIA = out
        recipe.REPLAY_OUTPUT_FRICTION = bearing
        for target, velocity, _ in data:
            delta = recipe.twin_replay(params, target) - predict(values, target, velocity)
            if not np.max(np.abs(delta)) < 1e-8:
                raise ValueError(f"closed_integrator disagrees with the stock twin_replay by {np.max(np.abs(delta)):.3g} rad")

    def residual(point):
        values = unpack(point)
        if np.min(values) <= 0:
            return np.full(sum(len(q[::4]) for _, _, q in data), 1e3)
        return np.concatenate([(predict(values, t, v) - q)[::4] for t, v, q in data])

    def loss(point):
        r = residual(point)
        return r @ r if np.all(np.isfinite(r)) else 1e8

    starts = []
    for share in (.6, 1., 1.6, 2.):
        for gap in (.25, 1., 2.):
            for stiff in (.25, 1., 4., 16.):
                point = np.log([1., share, 1., 1., 1., gap, stiff])
                starts.append((loss(point), point))

    def jac(point):
        delta = .002
        return np.column_stack([(residual(point + axis * delta) - residual(point - axis * delta)) / (2 * delta) for axis in np.eye(7)])

    limits = (np.log([.75, .25, .6, .2, .02, .05, .1]),
              np.log([1.25, min(4., .7 * total / output_guess), 1.5, min(5., .55 * friction / bearing_guess), 10., 4., 20.]))
    candidates = []
    for _, start in sorted(starts, key=lambda r: r[0])[:3]:
        res = least_squares(residual, start, jac=jac, bounds=limits, max_nfev=28)
        candidates.append((loss(res.x), res.x))
    rms, point = min(candidates, key=lambda x: x[0])
    inertia, out, fc, bearing, visc, gap, stiff = unpack(point)
    return (dataclasses.replace(prior, inertia_kg_m2=inertia, coulomb_nm=fc, viscous_nm_s_rad=visc, backlash_rad=gap, stiffness_nm_rad=stiff),
            out, bearing, math.sqrt(rms / len(residual(point))))


def position_tapes_estimate(module, b: Board, truth, seed: int) -> dict[str, Any]:
    """run_motion.py's call: board-zeroed training tapes -> identify (output inertia AND friction reset to the board's own first)
    -> two board-zeroed position tapes -> fit_motion; REPLAY_OUTPUT_INERTIA / _FRICTION left at the fitted values for both the
    replay and the negative control."""
    library = build_integrator()
    runs = board_zero_training(module, truth, seed)
    module.REPLAY_OUTPUT_FRICTION = b.servo_type.replay_output_friction
    module.REPLAY_OUTPUT_INERTIA = b.servo_type.replay_output_inertia
    base, _ = module.identify(runs, gain=1.0)
    training = []
    for i, target in enumerate(motion_targets(module, seed)):
        plant = module.Plant(truth, 120000 + seed * 2 + i, start_rad=0.0)
        zero = plant.raw()
        plant.hold(0.0, 0.3, zero=zero)
        training.append(plant.run(target, zero=zero))
    params, output, bearing, rms = fit_motion(module, base, b.servo_type.replay_output_inertia, b.servo_type.replay_output_friction,
                                              training, library=library)
    module.REPLAY_OUTPUT_INERTIA = output
    module.REPLAY_OUTPUT_FRICTION = bearing
    return {"params": params, "gap_arcmin": math.degrees(params.backlash_rad) * 60.0, "stiffness_nm_rad": params.stiffness_nm_rad,
            "output_inertia_kg_m2": output, "output_friction_nm": bearing, "training_rms_rad": rms,
            "motion_span_deg": [math.degrees(float(np.ptp(r["q"]))) for r in training], "stock_replay_matched": True,
            "predictive_only": True, "estimator": "position-tapes", "source": POSITION_TAPES_SOURCE,
            "integrator": f"{library.name} built from closed_integrator.c sha256 {INTEGRATOR_SHA256}"}


ESTIMATOR_SOURCE = ("/archive/datasets/bam_rig/servo_m1_sim/j1-replay-b2clU4/crosscheck.py sha256 "
                    "d52a1b3d5a3ed1d8a8dd32234db30c28877a24c020858d2f1554598966c7102e; board-only reference encoder_zero_all.py "
                    "sha256 9349ec71aa6d6b7a45dfa046e8feb78bcfc70122b632d70c4e21223b0b05d696")
GAP_GRID_ARCMIN = (0, 3, 6)
STIFFNESS_GRID_NM_RAD = (1000, 3000, 6000, 12000)
HELD_OUT_REPEATS = 40
NO_ESTIMATOR = "no fixture-free T1 / T2 estimator verified on this board yet"


def not_run_unit_gates(name: str) -> dict[str, dict[str, Any]]:
    gates = {gid: {"status": "not_run", "value": None, "target": None, "detail": NO_ESTIMATOR} for gid in ("T1", "T2")}
    gates["T5"] = {"status": "not_run", "value": None, "target": None, "detail": NO_REAL_T5}
    gates["T6"] = {"status": "not_run", "value": None, "target": None, "detail": NO_REAL_T6}
    return gates


def encoder_only_estimate(module, b: Board, runs, *, replace=dataclasses.replace) -> dict[str, Any]:
    """The peer's estimate(): identify on the training tapes, then pick (output share, gap, stiffness) by training encoder RMS.
    Leaves module.REPLAY_OUTPUT_INERTIA at the selected output, for the replay and the negative control."""
    module.REPLAY_OUTPUT_INERTIA = b.servo_type.replay_output_inertia  # reset per draw, before identify()
    base, _ = module.identify(runs, gain=1.0)
    total = base.inertia_kg_m2 + module.REPLAY_OUTPUT_INERTIA
    choices = []
    for output in sorted({total / 3, total / 2, 2 * total / 3, module.REPLAY_OUTPUT_INERTIA}):
        if output >= total:
            continue
        module.REPLAY_OUTPUT_INERTIA = output
        for arcmin in GAP_GRID_ARCMIN:
            for stiffness in STIFFNESS_GRID_NM_RAD:
                candidate = replace(base, inertia_kg_m2=total - output, backlash_rad=math.radians(arcmin / 60.0), stiffness_nm_rad=stiffness)
                errors = [np.mean((module.twin_replay(candidate, run["q_target"]) - run["q"]) ** 2) for run in runs]
                choices.append((float(np.mean(errors)), arcmin, stiffness, output, candidate))
    loss, arcmin, stiffness, output, params = min(choices, key=lambda row: row[0])
    module.REPLAY_OUTPUT_INERTIA = output
    return {"params": params, "gap_arcmin": arcmin, "stiffness_nm_rad": stiffness, "output_inertia_kg_m2": output,
            "output_share": output / total, "training_rms_rad": math.sqrt(loss), "at_grid_top": stiffness == max(STIFFNESS_GRID_NM_RAD),
            "predictive_only": True}


def board_zero_training(module, truth, seed: int) -> list:
    runs = []
    for k in range(3):
        plant = module.Plant(truth, seed * 10 + k + 300, start_rad=0.0)
        zero = plant.raw()  # the board's raw start reading: no camera zero
        plant.hold(0.0, 0.3, zero=zero)
        runs.append(plant.run(module.tape("train", 6.0, seed=seed * 10 + k), zero=zero))
    return runs


def board_zero_held_out(module, truth, seed: int, repeats: int = HELD_OUT_REPEATS):
    """The held-out repeats as the real cell records them: each zeroed on its board's raw start (no camera alignment)."""
    targets = module.tape("held_out", 6.0)
    observed = []
    for i in range(repeats):
        trial = seed * 100 + i
        plant = module.Plant(truth, trial, start_rad=0.0)
        plant.coulomb_scale = 1.0 + 0.05 * float(np.random.default_rng(trial).normal())
        zero = plant.raw()
        plant.hold(0.0, 0.3, zero=zero)
        observed.append(plant.run(targets, zero=zero)["q"])
    return targets, np.asarray(observed)


def encoder_only_t1_t2(module, b: Board, truth, seed: int) -> dict[str, Any]:
    from ..cards.servo_gates import SERVO  # noqa: PLC0415
    from ..metrics.servo_gates import evaluate  # noqa: PLC0415

    if ESTIMATOR_OF.get(b.name) == "position-tapes":
        estimate = position_tapes_estimate(module, b, truth, seed)
    else:
        estimate = {**encoder_only_estimate(module, b, board_zero_training(module, truth, seed)), "estimator": "encoder-split",
                    "source": ESTIMATOR_SOURCE}
    targets, observed = board_zero_held_out(module, truth, seed)
    params = estimate.pop("params")
    nominal = module.replay_score(module.twin_replay(params, targets), observed)
    faulted = module.replay_score(module.twin_replay(dataclasses.replace(params, coulomb_nm=params.coulomb_nm * FRICTION_FAULT), targets),
                                  observed)
    t2_fault = next(g for g in evaluate({"floor": faulted["floor"], "twin_mrad": faulted["twin_mrad"]}, SERVO, allocation_mrad=None)
                    if g.id == "T2")
    return {"facts": {"floor": nominal["floor"], "twin_mrad": nominal["twin_mrad"]},
            "predictive_parameters": {**estimate, "twin": dataclasses.asdict(params)},
            "control": {"drives": [b.name], "caught": t2_fault.status == "fail", "expect": "T2 fails", "T2": t2_fault.status,
                        "x_floor": t2_fault.value, "reference": "board-only",
                        "injected": f"the encoder-only twin's Coulomb friction x{FRICTION_FAULT:g}, replayed on the same "
                                    f"{HELD_OUT_REPEATS} board-zeroed held-out repeats"}}


def _unit_gates(result: Mapping[str, Any]) -> dict[str, str]:
    return {gid: gate["status"] for gid, gate in result["unit_gates"].items()}


def run_seed(name: str, seed: int, *, controls: Iterable[str] = CONTROLS, show=_git_show) -> dict[str, Any]:
    """One hidden draw of ``name``: T1 / T2 by the encoder-only estimator on the board-only reference (j1 / j2 / c1; else not_run),
    T5 / T6 not_run; the recipe's virtual-fixture run kept as studies."""
    b = board(name, show=show)
    module = recipe_for(b)
    truth = module.draw_truth(seed)
    started = time.time()
    out: dict[str, Any] = {"board": name, "seed": seed, "truth": dataclasses.asdict(truth), "controls": {}}
    if name in ESTIMATOR_OF:
        measured = encoder_only_t1_t2(module, b, truth, seed)
        gates = gate_unit_gates(measured["facts"])
        out.update(unit_gates=gates, facts=measured["facts"], predictive_parameters=measured["predictive_parameters"])
        if "T2-friction-x4" in controls:
            out["controls"]["T2-friction-x4"] = measured["control"]
    else:
        gates = not_run_unit_gates(name)
        out.update(unit_gates=gates, facts={})
    out["status"] = s6_status(gates)
    # studies (virtual fixtures, camera-aligned: never gate evidence)
    module.REPLAY_OUTPUT_INERTIA = b.servo_type.replay_output_inertia
    module.REPLAY_OUTPUT_FRICTION = b.servo_type.replay_output_friction
    virtual = module.unit_twin(truth, seed)
    out["virtual_calibration_study"] = {"unit_gates": {g: {"status": v["status"], "value": v["value"]} for g, v in virtual["unit_gates"].items()},
                                        "torque_scale": virtual["t6"]["written_torque_scale"]}
    out["stiffness_study"] = {"unit_gates_with_virtual_fixtures": virtual["unit_gates"],
                              "truth_check": virtual["truth_check"]["stiffness_nm_rad"],
                              "backlash_truth": virtual["truth_check"]["backlash_arcmin"],
                              "t5": {k: virtual["t5"][k] for k in ("ratio_verified", "gap_ci_half_arcmin", "stiffness_measured",
                                                                    "stiffness_nm_rad", "stiffness_ci95_nm_rad", "stiffness_holds", "backlash_rad")}}
    out["t6_study"] = {"drive_gain_error_pct": virtual["t6"]["drive_gain_error_pct"], "raw_error_pct": virtual["t6"]["raw"]["rack_error_pct"],
                       "written_torque_scale": virtual["t6"]["written_torque_scale"]}
    out["truth_check"] = {k: v for k, v in virtual["truth_check"].items() if k not in ("stiffness_nm_rad", "backlash_arcmin")}
    if "T5-no-load" in controls:
        from ..cards.servo_gates import SERVO  # noqa: PLC0415
        from ..metrics.servo_gates import evaluate  # noqa: PLC0415

        real_plant = module.Plant
        module.Plant = _no_load_plant(module)
        try:
            t5 = module.measure_t5(truth, seed, virtual["t6"]["written_torque_scale"])
        finally:
            module.Plant = real_plant
        facts = {**virtual["facts"], "encoder_blind": {"ratio_verified": t5["ratio_verified"], "gap_ci_half_arcmin": t5["gap_ci_half_arcmin"],
                                                       "stiffness_measured": t5["stiffness_measured"]}}
        t5_gate = next(g for g in evaluate(facts, SERVO, allocation_mrad=None) if g.id == "T5")
        out["stiffness_study"]["T5-no-load"] = {
            "caught": t5_gate.status != "pass", "expect": "T5 does not pass", "T5": t5_gate.status, "detail": t5_gate.detail,
            "stiffness_measured": t5["stiffness_measured"], "stiffness_nm_rad": t5["stiffness_nm_rad"],
            "stiffness_ci95_nm_rad": t5["stiffness_ci95_nm_rad"],
            "injected": "the weighed mass absent from the plant during the windup holds; the procedure still computes the load it assumes"}
    out["took_s"] = round(time.time() - started, 1)
    return out


def _run(args: tuple[str, int]) -> dict[str, Any]:
    return run_seed(*args)


def board_answer(name: str, rows: Sequence[Mapping[str, Any]], b: Board) -> dict[str, Any]:
    """A board's S6 over its draws: the worst draw's status (fail < partial < pass), and fail when a REQUIRED control stayed
    green on any draw. The stiffness study (virtual fixtures) is summarised apart, never in the verdict."""
    if not rows:
        raise ValueError(f"{name}: no draws (a verdict over zero plants would pass vacuously)")
    statuses = [r["status"] for r in rows]
    blind = sorted({c for r in rows for c, v in r["controls"].items() if not v["caught"] and c in REQUIRED_CONTROLS})
    missing = [c for c in REQUIRED_CONTROLS if any(c not in r["controls"] for r in rows if r["status"] != "not_run")]
    status = next((s for s in ("fail", "not_run", "partial") if s in statuses), "pass")
    if status != "fail" and (blind or missing):
        status = "fail"  # a control that stayed green: the gate could not have gone red
    study = [r.get("stiffness_study") or {} for r in rows]
    truth = [s_["truth_check"] for s_ in study if "truth_check" in s_]
    no_load = [(r["seed"], s_["T5-no-load"]) for r, s_ in zip(rows, study) if "T5-no-load" in s_]
    return {"board": name, "unit": b.unit, "can_id": b.can_id, "status": status, "seeds": [r["seed"] for r in rows],
            "per_seed": {str(r["seed"]): {"status": r["status"], **_unit_gates(r), "controls": {c: v["caught"] for c, v in r["controls"].items()}}
                         for r in rows},
            "controls_not_caught": blind,
            "control_power": {c: {"caught_draws": sum(bool(r["controls"][c]["caught"]) for r in rows if c in r["controls"]),
                                  "draws": sum(c in r["controls"] for r in rows)} for c in REQUIRED_CONTROLS},
            "stiffness_study": {
                "planted_inside_ci": sum(bool(t["planted_inside_ci"]) for t in truth), "draws": len(truth),
                "max_abs_error_pct": max((abs(t["error_pct"]) for t in truth if t["error_pct"] is not None and math.isfinite(t["error_pct"])),
                                         default=None),
                "t6_drive_gain_error_pct": [r.get("t6_study", {}).get("drive_gain_error_pct") for r in rows],
                "no_load_caught": {"caught_draws": sum(bool(c["caught"]) for _, c in no_load), "draws": len(no_load),
                                   "missed": [{"seed": seed, **{k: c.get(k) for k in ("T5", "stiffness_nm_rad", "stiffness_ci95_nm_rad")}}
                                              for seed, c in no_load if not c["caught"]]}},
            "board_of_record": {"kp_nm_rad": b.kp_nm_rad, "kd_nm_s_rad": b.kd_nm_s_rad, "max_current_A": b.max_current_a,
                                "ratio": b.ratio, "kv": b.kv, "kt_out_nm_a": b.kt_out_nm_a, "cap_nm": b.cap_nm,
                                "drive_cap_nm": b.drive_cap_nm, "type": b.servo_type.name},
            "sources": {**b.sources, **b.servo_type.sources}, "rows": list(rows)}


def measure(names: Sequence[str], seeds: Sequence[int] | None = None, *, workers: int = 6) -> dict[str, dict[str, Any]]:
    """Every board over ``seeds`` (default: its estimator's verified seeds, seeds_for)."""
    jobs = [(name, seed) for name in names for seed in (seeds if seeds is not None else seeds_for(name))]
    with ProcessPoolExecutor(max_workers=max(1, min(workers, len(jobs)))) as pool:
        rows = list(pool.map(_run, jobs))
    return {name: board_answer(name, [r for r in rows if r["board"] == name], board(name)) for name in names}


def s6_answer(boards: Mapping[str, Mapping[str, Any]], drives: Sequence[str], *, receipt: Mapping[str, Any] | None = None) -> dict[str, Any]:
    """robot_skills' RunGate answer for S6 over ``drives``: pass only when every drive's board passes with its controls caught;
    ``measured_drives`` and ``controls`` per drive are what robot_skills' slot_credit reads."""
    missing = [d for d in drives if d not in boards]
    measured = [d for d in drives if d in boards and boards[d]["status"] != "not_run"]
    unmeasured = [d for d in drives if d not in measured]
    statuses = [boards[d]["status"] for d in measured]
    # WHY partial for a mix (2026-12-12): real evidence on some drives cannot settle a gate over all of them; the unmeasured
    # drives are named, and robot_skills' slot_credit credits a slot only on its own measured drives
    status = ("not_run" if not measured else "fail" if "fail" in statuses
              else "partial" if unmeasured or "partial" in statuses else "pass")
    # WHY only the required controls under "controls" (2026-12-12): readers apply M1's rule "a control that stays green turns the
    # gate red" to every entry there; the stiffness study's no-load check is never one
    controls = {f"{d}:{c}": {"drives": [d], "caught": boards[d]["control_power"][c]["caught_draws"] == boards[d]["control_power"][c]["draws"],
                             "caught_draws": boards[d]["control_power"][c]["caught_draws"], "draws": boards[d]["control_power"][c]["draws"]}
                for d in measured for c in REQUIRED_CONTROLS}
    measurements = [{"name": f"{d} S6 (T1 T2 encoder-only on the board-only reference over {len(boards[d]['seeds'])} hidden draws, "
                             "T5 T6 not_run, friction control)",
                     "value": boards[d]["status"], "outcome": "pass" if boards[d]["status"] in ("pass", "partial") else "fail"}
                    for d in measured]
    evidence = {
        "receipt_schema": SCHEMA,
        "recipe": f"{RECIPE_MODULE} (sha256 {((receipt or {}).get('recipe_sha256') or recipe_sha256())[:12]}), rebound per board",
        **({"receipt": receipt["path"], "receipt_stamp": receipt["stamp"], "dev_pkgs_commit": receipt["dev_pkgs_commit"],
            "sim2real_commit": receipt.get("sim2real_commit")} if receipt else {}),
        "provisional": True, "simulated": True, "measured_drives": measured, "unmeasured_drives": unmeasured, "controls": controls,
        "t1_t2": {"reference": "board-only held-out (each repeat zeroed on its board's raw start, no camera)",
                  "estimators": {d: ESTIMATOR_OF.get(d) for d in drives},
                  "sources": {"encoder-split": ESTIMATOR_SOURCE, "position-tapes": POSITION_TAPES_SOURCE}},
        "T5": NO_REAL_T5, "T6": NO_REAL_T6, "real_cell_fixtures": REAL_CELL_FIXTURES,
        "boards": {d: {k: v for k, v in boards[d].items() if k not in ("rows", "stiffness_study")} for d in drives if d in boards},
        "stiffness_study": "docs/fivebar-unit-s6-stiffness-study.md (virtual fixtures; not gate evidence)",
        "disclosure": ("Simulation only, provisional: hidden two-inertia plants drawn per seed around each board's own record; the "
                       "T1 T2 use no fixture input (encoder-only fit, board-zeroed reference); its gap / stiffness / output share are "
                       "predictive parameters, never measured. T5 and T6 are not_run because the real cells have no output observation "
                       "or load fixture (their numbers: the study doc). It cannot show the "
                       "real gearbox behaves like this plant."),
    }
    if missing or unmeasured:
        evidence["reason"] = (f"no unit-twin S6 measured for {missing}" if missing else
                              f"T1 / T2 not_run on {unmeasured}: {NO_ESTIMATOR}")
    return {"status": status, "evidence": evidence, "measurements": measurements}


def _plain(value: Any) -> Any:
    if isinstance(value, (np.floating, np.integer)):
        return value.item()
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.bool_):
        return bool(value)
    if isinstance(value, float) and not math.isfinite(value):
        return str(value)
    raise TypeError(type(value))


RECEIPTS = Path("/archive/datasets/bam_rig/servo_m2_sim/fivebar-unit-s6")


def _sim2real_commit() -> str | None:
    try:
        return subprocess.run(["git", "-C", str(Path(__file__).resolve().parent), "rev-parse", "HEAD"], check=True,
                              capture_output=True, text=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return None


def save_receipt(boards: Mapping[str, Mapping[str, Any]], seeds: Sequence[int] | Mapping[str, Sequence[int]], root: Path = RECEIPTS) -> Path:
    """Every board's draws, controls and truth check in one versioned file (never overwritten); the gate answers are read from it."""
    stamp = time.strftime("%Y-%m-%dT%H-%M-%S", time.gmtime()) + f".{int(time.time() * 1e6) % 1_000_000:06d}Z"
    root.mkdir(parents=True, exist_ok=True)
    path = root / f"{stamp}.json"
    payload = {"schema": SCHEMA, "stamp": stamp, "path": str(path), "mode": "twin", "provisional": True, "seeds": dict(seeds) if isinstance(seeds, Mapping) else list(seeds),
               "dev_pkgs_commit": dev_commit(), "recipe_sha256": recipe_sha256(), "sim2real_commit": _sim2real_commit(),
               "boards": dict(boards)}
    path.write_text(json.dumps(payload, indent=1, default=_plain) + "\n")
    return path


def answer_from(receipt_path: Path, drives: Sequence[str]) -> dict[str, Any]:
    receipt = json.loads(Path(receipt_path).read_text())
    if receipt.get("schema") != SCHEMA:
        raise ValueError(f"{receipt_path}: not a {SCHEMA} receipt")
    return s6_answer(receipt["boards"], drives, receipt=receipt)


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="command", required=True)
    one = sub.add_parser("board", help="one board's S6 over hidden draws, with its controls (prints, saves nothing)")
    one.add_argument("name", choices=sorted(BOARDS))
    run = sub.add_parser("run", help="measure boards and save one versioned receipt under RECEIPTS; prints its path")
    run.add_argument("names", nargs="*", choices=sorted(BOARDS), default=sorted(BOARDS))
    for p in (one, run):
        p.add_argument("--seeds", type=lambda text: [int(x) for x in text.split(",")], default=None,
                       help="default: each board's verified seeds (seeds_for)")
        p.add_argument("--workers", type=int, default=6)
    run.add_argument("--receipts", type=Path, default=RECEIPTS)
    ans = sub.add_parser("answer", help="the RunGate answer for S6 over a unit's or named drives, read from a saved receipt")
    ans.add_argument("receipt", type=Path)
    ans.add_argument("drives", nargs="+", help="a unit (bam-fb-arm, fivebar-bench) or board names")
    args = parser.parse_args(argv)
    if args.command == "answer":
        drives = [d for item in args.drives for d in (UNITS.get(item) or (item,))]
        print(json.dumps(answer_from(args.receipt, drives), default=_plain))
        return 0
    names = [args.name] if args.command == "board" else list(args.names)
    boards = measure(names, args.seeds, workers=args.workers)
    if args.command == "board":
        print(json.dumps({k: v for k, v in boards[args.name].items() if k != "rows"}, default=_plain))
        return 0
    print(save_receipt(boards, args.seeds or {n: list(seeds_for(n)) for n in names}, args.receipts))
    return 0


if __name__ == "__main__":
    sys.exit(main())
