"""CAN 16 bench rotor, Servo M4 gate S8 "Power cycle: reboot detected, re-homed to READY", in SIMULATION only (no hardware).

    cd ~/bam_ws/src/core/sim2real
    PYTHONPATH=/home/bam/robot_skills/src:/home/bam/bam_ws/src/core/robot_behaviour_tree/src:/home/bam/driver_moteus/src:/home/bam/robot_models/src \
      env -u VIRTUAL_ENV /home/bam/bam_ws/src/dev/bam_rack_twin/.venv/bin/python -m sim2real.hardware.bench_rotor_s8 run

One simulated bench, one power cut, two consequences that cannot drift apart:

- the BOARD: a driver_moteus ``FirmwareTwin`` behind ``FirmwareTwinWire(..., board_uuid=...)`` (driver_moteus >= 17cc5b2) on a
  ``VirtualClock`` that is the host's CLOCK_BOOTTIME. The cut replaces the firmware instance (its millisecond counter restarts from
  0 at power-on); the wire's uuid is the same physical board. The boot stamp is read by the STOCK ``moteus_servo.boot_stamp
  .read_boot_stamp`` (pinned from bam_dev_pkgs origin/main by ``git show SHA:path``: one query frame, uuid + MILLISECOND_COUNTER) and
  judged by ``robot_diagnostics.stock.boot.classify_boot``.
- the PLANT: the Servo M2 hidden two-inertia plant (``sim2real.hardware.bench_rotor_m2.Plant``). The same cut calls its
  ``power_cycle()``: the single-turn absolute rotor encoder survives, the board's turn count since boot does not, so the joint frame
  of record reads off by whole rotor turns (36 deg each at 10:1). That is the very reference S8 must re-establish.

Bring-up after the cut is robot_skills' stock ``PreflightCheck`` tree ticked by robot_bt with this driver (BoardsKeptPowerSinceHoming
-> HandlePowerCycle -> EnsureHomed -> Home -> the electrical warm-up after a power cycle). ``home()`` runs Servo M2's boot plans
(``run_plan``: [] / pick_turn / re_reference) chosen by the boot verdict, never by the M2 plant's private boot integer. READY is then
remeasured against an independent physical coordinate, the output-tag camera (M2's simulated fixture), and against the hidden truth.
The gate is judged by sim2real's ``pendulum_acceptance.judge_ready`` (the existing thresholds: REBOOTED detected, PreflightCheck
SUCCESS, |joint - camera| <= 1.0 deg). The warm-up is driver_moteus M1's out-and-back (+5 deg) with the bus read from the board (M1's BOARD_MAX_BUS_V).

Negative controls (each must go red): the gate's own mutation (board_boot_verdict lies SAME_BOOT after a real cut), a sim whose cut
leaves the firmware counter running (classify_boot honestly says SAME_BOOT: the reboot did not reach the board), a home that keeps the
stale zero (lost reference reported READY), a slipped encoder origin (pick_turn must refuse, never guess a turn), and a swapped board
(DIFFERENT_BOARD is not REBOOTED).

WHY provisional (requirements stay draft): a simulation proves the procedure, the verdict wiring and the evaluator; it cannot prove the
real board's counter or the real gearbox. The bench has no output camera of record; the camera here is M2's simulated fixture.
Evidence is written as a stamped ``robot_acceptance/1`` file under ``$ROBOT_ACCEPTANCE`` (mode twin, only S8), never ``latest.json``
(Servo M1 owns that file's current content); negative controls go to the committed evidence folder, not the acceptance root.
"""

from __future__ import annotations

import argparse
import asyncio
import hashlib
import importlib.util
import json
import math
import os
import subprocess
import sys
import time
from collections.abc import Iterable, Mapping, Sequence
from pathlib import Path
from typing import Any
from uuid import UUID, uuid5, NAMESPACE_URL

import numpy as np

from . import bench_rotor_m2 as m2
from .pendulum_acceptance import answer, judge_ready, measurement

DEPLOYMENT = m2.DEPLOYMENT
CAN_ID = m2.CAN_ID
DEG = math.pi / 180.0
GATE = "S8"
# WHY a derived uuid: can16-bench-rotor has no controller_uuid of record (deployment-db), and classify_boot needs an identity
BOARD_UUID = uuid5(NAMESPACE_URL, "twin:bam/can16-bench-rotor/board")
OTHER_UUID = uuid5(NAMESPACE_URL, "twin:bam/can16-bench-rotor/replacement-board")
HOST_BOOTTIME0_S = 86_400.0  # the host had been up a day when the bench powered on (any value; only differences matter)
HOST_WALL0_S = 1_797_000_000.0
WARMUP_DEG = 5.0  # driver_moteus acceptance's warm-up: 0 -> +5 deg -> 0 on a raised cosine
READY_BLACKBOARD = {"calibrated": True, "homed": True, "warmed_up": True, "electrical_checked": True}
FIRST_BOOT_BLACKBOARD = {"calibrated": True, "warmed_up": True, "electrical_checked": True}
FAULTS = ("false_same_boot", "counter_survives", "stale_zero", "slipped_origin", "different_board")
OFF_S = (0.2, 2.0, 30.0, 600.0, 4000.0)  # cut lengths: a d-reset blip up to over an hour (HandlePowerCycle's cold threshold 3600 s)
BAM_DEV_PKGS = Path(os.environ.get("BAM_DEV_PKGS", "/home/bam/bam_ws/src/dev/bam_dev_pkgs"))
BOOT_STAMP_PATH = "src/core/mdp/agent/actuators/moteus_servo/src/moteus_servo/boot_stamp.py"
PIN_CACHE = Path(os.environ.get("XDG_CACHE_HOME", str(Path.home() / ".cache"))) / "sim2real" / "pinned"
EVIDENCE = Path(__file__).resolve().parents[3] / "docs" / "evidence" / "servo-m4-s8-can16-twin"


# =========================================================================== the stock boot-stamp read, pinned by sha
def pinned_boot_stamp(ref: str = "origin/main") -> tuple[Any, dict[str, str]]:
    """moteus_servo.boot_stamp at ``ref`` of bam_dev_pkgs (``git show SHA:path``, never a worktree path), imported from a cache file."""
    sha = subprocess.run(["git", "-C", str(BAM_DEV_PKGS), "rev-parse", f"{ref}:{BOOT_STAMP_PATH}"], check=True, capture_output=True,
                         text=True).stdout.strip()
    commit = subprocess.run(["git", "-C", str(BAM_DEV_PKGS), "log", "-1", "--format=%H", ref, "--", BOOT_STAMP_PATH], check=True,
                            capture_output=True, text=True).stdout.strip()
    target = PIN_CACHE / f"moteus_servo_boot_stamp_{sha[:12]}.py"
    if not target.exists():
        text = subprocess.run(["git", "-C", str(BAM_DEV_PKGS), "show", f"{sha}"], check=True, capture_output=True, text=True).stdout
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(text)
    spec = importlib.util.spec_from_file_location(f"moteus_servo_boot_stamp_{sha[:12]}", target)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module, {"repo": "bam_dev_pkgs", "ref": ref, "commit": commit, "blob": sha, "path": BOOT_STAMP_PATH}


# =========================================================================== one bench: a board and a plant behind one power switch
class Bench:
    """The M2 plant and a firmware-twin board on one timeline: host boottime = HOST_BOOTTIME0_S + plant time + time spent off."""

    def __init__(self, seed: int, *, boot_stamp_module: Any, board_uuid: UUID = BOARD_UUID) -> None:
        import moteus  # noqa: PLC0415
        from driver_moteus import MoteusConfig, VirtualClock  # noqa: PLC0415
        from driver_moteus.twin_wire import FirmwareTwinWire  # noqa: PLC0415

        self._moteus, self._config, self._wire_type = moteus, MoteusConfig, FirmwareTwinWire
        self.seed = seed
        self.truth = m2.draw_truth(seed)
        self.plant = m2.Plant(self.truth, seed)
        self.clock = VirtualClock(start_s=HOST_BOOTTIME0_S)
        self.off_s = 0.0
        self.boot_stamp = boot_stamp_module
        self.board_uuid = board_uuid
        self.board_boots = 1  # how many times the BOARD powered on (the firmware instance count), for evidence only
        self.wire = FirmwareTwinWire(self._new_firmware(), board_uuid=board_uuid)
        self.controller = moteus.Controller(id=CAN_ID, transport=self.wire)

    def _sync(self) -> None:
        ahead = HOST_BOOTTIME0_S + self.plant.t + self.off_s - self.clock.monotonic()
        if ahead > 0:
            self.clock.advance(ahead)

    def _new_firmware(self):
        from driver_moteus.firmware_twin import FirmwareTwin  # noqa: PLC0415

        self._sync()
        return FirmwareTwin(self._config(), CAN_ID, clock=self.clock)

    def host_boottime(self) -> float:
        return self.clock.monotonic()

    def host_wall(self) -> float:
        return HOST_WALL0_S + (self.clock.monotonic() - HOST_BOOTTIME0_S)

    def read_stamp(self) -> dict[str, Any]:
        """The stock read (one query frame) on the bench's controller, host clocks at the read's midpoint."""
        self._sync()
        return asyncio.run(self.boot_stamp.read_boot_stamp(self.controller, subject=f"twin/can{CAN_ID}", clock=self.host_boottime,
                                                           wall=self.host_wall))

    def read_bus_voltage(self) -> float | None:
        """The board's own VOLTAGE register through a stock moteus query (the firmware twin: 24 V, no regen modelled)."""
        self._sync()
        reply = asyncio.run(self.controller.query())
        value = None if reply is None else reply.values.get(self._moteus.Register.VOLTAGE)
        return None if value is None or not math.isfinite(float(value)) else float(value)

    def power_cut(self, off_s: float, *, reach_board: bool = True, swap_board: bool = False) -> None:
        """Cut power with the rotor at rest for ``off_s``: the plant forgets its turn count; the board restarts its counter.
        ``reach_board=False`` is the broken sim (the cut never reaches the firmware); ``swap_board`` powers up a different board."""
        self._sync()
        self.plant.power_cycle()
        self.off_s += float(off_s)
        self._sync()
        if swap_board:
            self.board_uuid = OTHER_UUID
            self.wire = self._wire_type(self._new_firmware(), board_uuid=OTHER_UUID)
            self.controller = self._moteus.Controller(id=CAN_ID, transport=self.wire)
            self.board_boots += 1
        elif reach_board:
            self.wire.twin = self._new_firmware()
            self.board_boots += 1

    def replug(self) -> None:
        """A USB adapter unplugged and replugged: a new transport and controller, the same powered board (counter keeps running)."""
        self.wire = self._wire_type(self.wire.twin, board_uuid=self.board_uuid)
        self.controller = self._moteus.Controller(id=CAN_ID, transport=self.wire)

    def now_s(self) -> float:
        return self.plant.t + self.off_s


# =========================================================================== the driver robot_bt's PreflightCheck ticks
class S8Driver:
    """robot_bt's driver protocol over a ``Bench``: the boot verdict from the stock read, home = Servo M2's boot plans."""

    acceptance_mode = "twin"
    motion_refused = ""

    def __init__(self, bench: Bench, fault: str | None = None) -> None:
        from robot_diagnostics.stock.boot import BootStamp, classify_boot  # noqa: PLC0415

        if fault is not None and fault not in FAULTS:
            raise ValueError(f"unknown fault {fault!r}; known: {FAULTS}")
        self._stamp_type, self._classify = BootStamp, classify_boot
        self.bench, self.fault = bench, fault
        self.record: m2.ReadyRecord | None = None
        self.ready_stamp: dict | None = None  # the boot stamp read when READY was last established
        self.acknowledged_stamp: dict | None = None
        self.events: list[dict] = []

    # ---- the boot check
    def decide_boot(self) -> dict:
        now = self.bench.read_stamp()
        last = None if self.ready_stamp is None else self._stamp_type.from_dict(self.ready_stamp)
        decision = self._classify(last, self._stamp_type.from_dict(now))
        verdict = decision.verdict.value
        if self.fault == "false_same_boot":
            verdict = "SAME_BOOT"  # the gate's mutation: the boot check lies after a real power cut
        row = {"t_s": round(self.bench.now_s(), 4), "verdict": verdict, "classify_boot": decision.to_dict(), "stamp": now,
               "ready_stamp": self.ready_stamp}
        self.events.append({"event": "boot check", **row})
        return row

    def board_boot_verdict(self) -> str:
        return self.decide_boot()["verdict"]

    def detect_power_cycle(self) -> bool:
        if self.acknowledged_stamp is None:
            return self.board_boot_verdict() == "REBOOTED"
        before = self._stamp_type.from_dict(self.acknowledged_stamp)
        now = self._stamp_type.from_dict(self.bench.read_stamp())
        return self._classify(before, now).verdict.value == "REBOOTED"

    def acknowledge_power_cycle(self) -> None:
        # Acknowledging a power event does not establish a home in the new encoder frame.
        self.acknowledged_stamp = self.bench.read_stamp()
        self.events.append({"event": "power cycle acknowledged", "t_s": round(self.bench.now_s(), 4)})

    def clock_s(self) -> float:
        return self.bench.now_s()

    # ---- the bring-up verbs
    def homing_reference_valid(self) -> bool:
        """Stationary sensor and board reads only, including on repeated warm preflight ticks."""
        return self.record is not None and self.board_boot_verdict() == "SAME_BOOT" and m2.reference_observation(self.bench.plant, self.record) == "valid"

    def home(self) -> bool:
        """The plan follows the boot verdict: SAME_BOOT keeps the frame, REBOOTED picks the rotor turn from the origin of record,
        anything else (no record, DIFFERENT_BOARD, UNKNOWN) re-references from camera dwells."""
        boot = self.decide_boot()
        verdict = boot["verdict"]
        if not boot["stamp"].get("board_id") or boot["stamp"].get("uptime_ms") is None:
            self.events.append({"event": "home", "verdict": verdict, "refused": "missing board identity or uptime", "ready": False})
            return False
        if self.record is not None and verdict in ("SAME_BOOT", "REBOOTED"):
            observation = m2.reference_observation(self.bench.plant, self.record)
            if observation in ("missing", "ambiguous"):
                self.events.append({"event": "home", "verdict": verdict, "refused": observation, "ready": False})
                return False
            plan = [] if verdict == "SAME_BOOT" and observation == "valid" else ["pick_turn"]
        else:
            plan = ["re_reference"]
        record = self.record
        if self.fault == "stale_zero" and record is not None:
            plan = []  # lost-reference mutation: Home answers READY on the frame the power cut invalidated
        if self.fault == "slipped_origin" and record is not None and plan == ["pick_turn"]:
            record = m2.ReadyRecord(record.boot, record.zero, (record.origin_rad + math.pi) % m2.TAU)  # half a rotor turn
        started = self.bench.plant.t
        new, did = m2.run_plan(self.bench.plant, plan, record)
        stamp = self.bench.read_stamp()
        if new is not None:
            decision = self._classify(self._stamp_type.from_dict(boot["stamp"]), self._stamp_type.from_dict(stamp))
            if decision.verdict.value != "SAME_BOOT":
                new, did = None, {"refused": "board changed during homing"}
        self.events.append({"event": "home", "verdict": verdict, "plan": plan, "took_s": round(self.bench.plant.t - started, 4),
                            **{k: v for k, v in did.items() if k != "plan"}, "ready": new is not None})
        if new is None:
            self.record = None
            return False
        self.record = new
        self.ready_stamp = stamp
        self.acknowledged_stamp = stamp
        return True

    def calibrate(self) -> bool:
        return True  # Servo M2's calibration (torque scale, twin) is not something a power cut loses

    def execute_joint_trajectory(self, name: str, time_factor: float) -> dict:
        """driver_moteus M1's warm-up on this plant: 0 -> +5 deg -> 0 (raised cosine, a 1 s leg at time factor 1); ok when it
        ran with every sample finite (its return is evidence only, see WHY below)."""
        if not self.homing_reference_valid():
            return {"ok": False, "reason": "homing reference is missing, changed or ambiguous"}
        if not (isinstance(time_factor, (int, float)) and 0.0 < float(time_factor) <= 1.0):
            return {"ok": False, "reason": f"time_factor {time_factor!r} not in (0, 1]"}
        from driver_moteus.acceptance import BOARD_MAX_BUS_V  # noqa: PLC0415

        plant, zero = self.bench.plant, self.record.zero
        q0 = plant.raw() - zero
        speed = WARMUP_DEG * DEG / (1.0 / float(time_factor))
        volts = [self.bench.read_bus_voltage()]
        logs = [plant.move(q0, q0 + WARMUP_DEG * DEG, speed, zero=zero)]
        volts.append(self.bench.read_bus_voltage())
        logs += [plant.move(q0 + WARMUP_DEG * DEG, q0, speed, zero=zero), plant.hold(q0, 1.0, zero=zero)]
        volts.append(self.bench.read_bus_voltage())
        peak_v = None if any(v is None for v in volts) else max(volts)  # WHY: one unmeasured read -> unmeasured (M1's rule)
        peak = max(float(np.max(np.abs(log["q_target"] - log["q"]))) for log in logs) / DEG
        returned = float(abs(float(np.mean(logs[-1]["q"][-200:])) - q0) / DEG)
        # WHY no return threshold (2026-12-10): M1's MOVED_DEG (1.0 deg) is for its frictionless nominal twin; on M2's plant the PD
        # rests short by up to Coulomb / kp (~1.7 deg), so it would fail on the plant's own deadband, not on the reboot. ok follows
        # pendulum_acceptance's twin warm-up (homed and the move ran, every sample finite); bus health is the ramp's own check.
        ok = bool(all(np.all(np.isfinite(log["q"])) for log in logs))
        self.events.append({"event": "warm-up", "name": name, "time_factor": float(time_factor), "peak_tracking_error_deg": round(peak, 4),
                            "returned_deg": round(returned, 4), "peak_bus_voltage_v": peak_v, "ok": ok})
        return {"ok": ok, "peak_tracking_error_deg": round(peak, 4), "returned_deg": round(returned, 4),
                "peak_bus_voltage_v": peak_v, "max_bus_voltage_v": BOARD_MAX_BUS_V,
                "reason": "" if ok else "a non-finite sample in the warm-up"}

    def preflight(self, blackboard: Mapping[str, Any]) -> str:
        """robot_skills' stock PreflightCheck, ticked once by robot_bt on this driver (sim2real pendulum_acceptance's way)."""
        from robot_behaviour_tree.run import BehaviorTree  # noqa: PLC0415
        from robot_msgs.behavior import BTState  # noqa: PLC0415
        from robot_skills.tasks.acceptance.run import _robot_bt_repo  # noqa: PLC0415

        bt = BehaviorTree(_robot_bt_repo(), "PreflightCheck", robot=self)
        bt.set_state(BTState(tree_id="PreflightCheck", blackboard=dict(blackboard)))
        try:
            after = bt.run_until_done()
        except Exception as error:  # noqa: BLE001 - a driver error inside the tree is a failed bring-up
            return f"FAILURE ({type(error).__name__}: {error})"
        status = after.status_of(bt.root_path)
        self.events.append({"event": "PreflightCheck", "status": status,
                            "blackboard": {k: after.blackboard.get(k) for k in ("homed", "board_boot", "power_cycle_flag",
                                                                                 "electrical_checked", "warmed_up")}})
        return status

    # ---- the independent remeasure
    def remeasure(self) -> dict:
        """READY against the output-tag camera (a hold at joint 0 approached from below: M2's S4 ruler) and the hidden truth."""
        if self.record is None:
            return {"frame_error_deg": None}
        plant = self.bench.plant
        enc, cam = m2.camera_dwell(plant, 0.0, self.record.zero, approach=+1.0)
        joint = plant.raw() - self.record.zero
        return {"frame_error_deg": abs(cam - enc) / DEG, "camera_rad": cam, "encoder_joint_rad": enc,
                "truth_output_minus_joint_deg": (plant._qo - joint) / DEG,  # noqa: SLF001  truth, scorer only
                "truth_rotor_minus_joint_deg": (plant._qm - joint) / DEG}  # noqa: SLF001


# =========================================================================== one S8 run
def s8_run(seed: int, *, off_s: float = 2.0, fault: str | None = None, boot_stamp_module: Any = None) -> dict:
    """First bring-up from a cold board, operate (move the output over a rotor turn), cut power with the rotor at rest, bring up
    again through PreflightCheck, remeasure. Returns judge_ready's answer plus the run's evidence."""
    module = boot_stamp_module or pinned_boot_stamp()[0]
    bench = Bench(seed, boot_stamp_module=module)
    driver = S8Driver(bench, fault)
    first = driver.preflight(FIRST_BOOT_BLACKBOARD)
    if driver.record is None:
        return {**answer([measurement("first bring-up READY", False)]), "seed": seed, "fault": fault, "events": driver.events}
    before_cut = driver.remeasure()
    # operate: the output travels 1-2.5 rad (10-25 rad at the rotor, so >= 1 rotor turn) and stops; the cut comes at rest
    rng = np.random.default_rng(20_000 + seed)
    travel = float(rng.choice([-1.0, 1.0]) * rng.uniform(1.0, 2.5))
    zero = driver.record.zero
    here = bench.plant.raw() - zero
    bench.plant.move(here, here + travel, 1.0, zero=zero)
    bench.plant.hold(here + travel, 0.5, zero=zero)
    q_before = bench.plant.raw() - zero
    camera_before = bench.plant.camera()
    stamp_before = bench.read_stamp()
    bench.power_cut(off_s, reach_board=fault != "counter_survives", swap_board=fault == "different_board")
    q_after_stale = bench.plant.raw() - zero  # the same untouched rotor read in the frame of record
    lost_deg = (q_after_stale - q_before) / DEG
    boot = driver.decide_boot()
    started = bench.now_s()
    result = driver.preflight(READY_BLACKBOARD)
    elapsed = bench.now_s() - started
    after = driver.remeasure()
    facts = {"boot": boot["verdict"], "preflight": result, "frame_error_deg": after["frame_error_deg"], "elapsed_s": round(elapsed, 3)}
    judged = judge_ready(facts)
    sim_validity = {"stale_frame_jump_deg": round(lost_deg, 3),
                    "lost_rotor_turns": round(lost_deg / (m2.SECTOR_RAD / DEG), 3),
                    "board_counter_restarted": boot["stamp"]["uptime_ms"] < stamp_before["uptime_ms"],
                    "board_boots": bench.board_boots, "plant_boots": bench.plant.boot,
                    "camera_still_rad": round(camera_before, 6)}
    return {**judged, "seed": seed, "off_s": off_s, "fault": fault, "elapsed_s": round(elapsed, 3), "travel_rad": round(travel, 4), "first_bringup": first,
            "boot_decision": boot["classify_boot"], "stamp_before": stamp_before, "stamp_after": boot["stamp"],
            "before_cut": before_cut, "after": after, "sim_validity": sim_validity, "events": driver.events}


def replug_control(seed: int = 0, *, boot_stamp_module: Any = None) -> dict:
    """No power cut: a new transport to the same powered board. classify_boot must say SAME_BOOT and PreflightCheck must not re-home."""
    module = boot_stamp_module or pinned_boot_stamp()[0]
    bench = Bench(seed, boot_stamp_module=module)
    driver = S8Driver(bench)
    driver.preflight(FIRST_BOOT_BLACKBOARD)
    zero = driver.record.zero
    bench.plant.hold(bench.plant.raw() - zero, 2.0, zero=zero)
    bench.replug()
    homes_before = sum(1 for e in driver.events if e["event"] == "home")
    result = driver.preflight(READY_BLACKBOARD)
    homes = sum(1 for e in driver.events if e["event"] == "home") - homes_before
    after = driver.remeasure()
    verdict = [e for e in driver.events if e["event"] == "boot check"][-1]["verdict"]
    return {"seed": seed, "verdict": verdict, "preflight": result, "re_homes": homes, "frame_error_deg": after["frame_error_deg"],
            "ok": verdict == "SAME_BOOT" and result == "SUCCESS" and homes == 0 and after["frame_error_deg"] <= 1.0}


# =========================================================================== the gate over the matrix, and the controls
def gate_s8(seeds: Sequence[int] = (0, 1, 2, 3, 4), *, fault: str | None = None, boot_stamp_module: Any = None) -> dict:
    """S8 over independently perturbed plants, one cut length each (OFF_S): pass only when every run passes (fail closed)."""
    module = boot_stamp_module or pinned_boot_stamp()[0]
    runs = [s8_run(seed, off_s=OFF_S[i % len(OFF_S)], fault=fault, boot_stamp_module=module) for i, seed in enumerate(seeds)]
    measurements = [{**m, "name": f"seed {r['seed']}, off {r['off_s']:g} s: {m['name']}"} for r in runs for m in r["measurements"]]
    worst = max((r["after"]["frame_error_deg"] for r in runs if r.get("after") and r["after"]["frame_error_deg"] is not None),
                default=None)
    evidence = {"backend": "sim2real bench_rotor_s8: driver_moteus FirmwareTwinWire board + Servo M2 hidden plant, one power switch",
                "tree": "robot_skills PreflightCheck (stock), ticked by robot_bt", "judge": "sim2real.hardware.pendulum_acceptance.judge_ready",
                "faults": [fault] if fault else [], "worst_frame_error_deg": worst,
                "frame_reference": "output-tag camera (M2's simulated fixture) at a hold at joint 0 approached from below",
                "runs": [{k: r.get(k) for k in ("seed", "off_s", "status", "travel_rad", "first_bringup", "sim_validity", "boot_decision",
                                                 "after")} for r in runs],
                "twin_only": "simulation: proves the procedure, the stock boot read + classify_boot wiring and the evaluator, not the "
                             "real board's counter or the real gearbox; requirements draft"}
    out = answer(measurements, evidence)
    out["_runs"] = runs
    return out


def negative_controls(seed: int = 0, *, boot_stamp_module: Any = None) -> dict[str, dict]:
    module = boot_stamp_module or pinned_boot_stamp()[0]
    out = {}
    for fault in FAULTS:
        run = s8_run(seed, off_s=2.0, fault=fault, boot_stamp_module=module)
        out[fault] = {"status": run["status"], "measurements": run["measurements"], "boot_decision": run.get("boot_decision"),
                      "sim_validity": run.get("sim_validity"), "after": run.get("after"),
                      "homes": [e for e in run.get("events", []) if e["event"] == "home"]}
    return out


# =========================================================================== provenance + robot_acceptance/1 (stamped, never latest)
def _git(repo: Path, *args: str) -> str:
    try:
        return subprocess.run(["git", "-C", str(repo), *args], check=True, capture_output=True, text=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return ""


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def provenance(boot_pin: Mapping[str, str]) -> dict:
    import driver_moteus  # noqa: PLC0415
    import robot_behaviour_tree as robot_bt  # noqa: PLC0415
    import robot_diagnostics  # noqa: PLC0415
    import robot_skills  # noqa: PLC0415

    here = Path(__file__).resolve()
    out = {"bench_rotor_s8.py": {"sha256": _sha256(here), "repo_head": _git(here.parent, "rev-parse", "HEAD"),
                                 "tracked": bool(_git(here.parent, "ls-files", here.name))},
           "bench_rotor_m2.py": {"sha256": _sha256(Path(m2.__file__)), "tracked": bool(_git(here.parent, "ls-files", "bench_rotor_m2.py")),
                                 "note": "Servo M2's in-flight file (sim2real-cf), imported read-only"},
           "moteus_servo.boot_stamp": dict(boot_pin)}
    for name, module in (("driver_moteus", driver_moteus), ("robot_skills", robot_skills), ("robot_bt", robot_bt),
                         ("robot_diagnostics", robot_diagnostics)):
        folder = Path(module.__file__).resolve().parent
        out[name] = {"path": str(folder), "head": _git(folder, "rev-parse", "HEAD"),
                     "dirty_files": len([l for l in _git(folder, "status", "--porcelain", "--", ".").splitlines() if l.strip()])}
    out["python"] = sys.version.split()[0]
    return out


def acceptance_file(gate: Mapping[str, Any], prov: Mapping[str, Any], duration_s: float) -> dict:
    """A robot_acceptance/1 result for can16-bench-rotor, mode twin, only S8: every other Servo gate not_run (never green)."""
    from robot_skills.tasks.acceptance.gates import SERVO  # noqa: PLC0415
    from robot_skills.tasks.acceptance.result import AcceptanceResult, GateResult, now_stamp  # noqa: PLC0415

    rows = []
    for g in SERVO:
        if g.id == GATE:
            rows.append(GateResult(g.id, DEPLOYMENT, g.title, g.stage, gate["status"], {**gate["evidence"], "provenance": dict(prov)},
                                   round(duration_s, 3), g.budget_s, tuple(gate["measurements"])))
        else:
            rows.append(GateResult(g.id, DEPLOYMENT, g.title, g.stage, "not_run",
                                   {"reason": f"not selected in this partial run (only: {GATE})"}, 0.0, g.budget_s))
    result = AcceptanceResult(deployment=DEPLOYMENT, rung="servo", mode="twin", gates=tuple(rows), duration_s=round(duration_s, 3),
                              budget_s=next(g.budget_s for g in SERVO if g.id == GATE), stamp=now_stamp(), model="servo",
                              unit={"firmware": None, "config_hash": None, "station": f"bench:{DEPLOYMENT} (twin)", "serial": None},
                              only=(GATE,))
    return result.to_json()


def save_stamped(data: Mapping[str, Any]) -> Path:
    """``<root>/<deployment>/<stamp>.json`` only; refuses to overwrite; never touches latest.json."""
    # WHY its own root (robot_skills result.py: "mode twin ... is saved under its own root"): never the real robot's folder
    root = Path(os.environ.get("ROBOT_ACCEPTANCE") or "~/.local/share/robot_acceptance_twin").expanduser()
    if root.resolve() == Path("~/.local/share/robot_acceptance").expanduser().resolve():
        raise ValueError("a twin run is never saved under the real acceptance root")
    folder = root / DEPLOYMENT
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / f"{data['stamp']}.json"
    with path.open("x") as handle:  # WHY "x": a stamped history file is never overwritten
        handle.write(json.dumps(data, indent=2, default=str) + "\n")
    return path


def _plain(value: Any) -> Any:
    if isinstance(value, dict):
        return {str(k): _plain(v) for k, v in value.items() if not str(k).startswith("_")}
    if isinstance(value, (list, tuple)):
        return [_plain(v) for v in value]
    if isinstance(value, (np.floating, np.integer)):
        return value.item()
    if isinstance(value, np.bool_):
        return bool(value)
    return value


def _main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Servo M4 S8 (power cycle) on the CAN 16 twin bench")
    parser.add_argument("command", choices=("run",))
    parser.add_argument("--seeds", default="0,1,2,3,4")
    parser.add_argument("--no-save", action="store_true", help="print only; write neither the acceptance file nor the evidence folder")
    parser.add_argument("--evidence", type=Path, default=None, help="evidence folder (default docs/evidence/servo-m4-s8-can16-twin-<date>)")
    a = parser.parse_args(argv)
    seeds = [int(s) for s in a.seeds.split(",") if s.strip()]
    module, pin = pinned_boot_stamp()
    t0 = time.time()
    gate = gate_s8(seeds, boot_stamp_module=module)
    duration = time.time() - t0
    controls = negative_controls(seeds[0], boot_stamp_module=module)
    replug = replug_control(seeds[0], boot_stamp_module=module)
    prov = provenance(pin)
    data = _plain(acceptance_file(gate, prov, duration))
    summary = {"gate": GATE, "status": gate["status"], "worst_frame_error_deg": gate["evidence"]["worst_frame_error_deg"],
               "runs": [{"seed": r["seed"], "off_s": r["off_s"], "status": r["status"], "boot": r["boot_decision"]["verdict"],
                         "boot_code": r["boot_decision"]["code"], "lost_turns": r["sim_validity"]["lost_rotor_turns"],
                         "frame_error_deg": r["after"]["frame_error_deg"], "truth_output_minus_joint_deg": r["after"].get("truth_output_minus_joint_deg"),
                         "homes": [e["plan"] for e in r["events"] if e["event"] == "home"], "elapsed_s": r["elapsed_s"]} for r in gate["_runs"]],
               "controls": {k: v["status"] for k, v in controls.items()}, "replug_control": replug}
    print(json.dumps(_plain(summary), indent=2, default=str))
    if a.no_save:
        return 0 if gate["status"] == "pass" and all(v["status"] == "fail" for v in controls.values()) and replug["ok"] else 1
    path = save_stamped(data)
    folder = a.evidence or EVIDENCE.with_name(f"{EVIDENCE.name}-{data['stamp'][:10]}")
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "acceptance-run.json").write_text(json.dumps(data, indent=2, default=str) + "\n")
    (folder / "negative-controls.json").write_text(json.dumps(_plain(controls), indent=2, default=str) + "\n")
    (folder / "replug-control.json").write_text(json.dumps(_plain(replug), indent=2, default=str) + "\n")
    (folder / "runs.json").write_text(json.dumps(_plain(gate["_runs"]), indent=2, default=str) + "\n")
    (folder / "summary.json").write_text(json.dumps(_plain({**summary, "acceptance_file": str(path), "provenance": prov}), indent=2,
                                                    default=str) + "\n")
    print(f"acceptance file: {path}\nevidence: {folder}")
    ok = gate["status"] == "pass" and all(v["status"] == "fail" for v in controls.values()) and replug["ok"]
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(_main())
