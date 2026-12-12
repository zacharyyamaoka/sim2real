"""The One Dof Test Rack's pendulum stations as a Deployment Acceptance Test driver: `run_gate(gate_id)` on the rack or on its twin.

    from sim2real.hardware.pendulum_acceptance import driver
    from robot_skills.tasks.acceptance import run_acceptance_test, run_ladder
    twin = driver("pendulum_can11", "twin")                                  # every gate measured on a simulated plant
    run_ladder(("pendulum_can11", "pendulum"), robot=twin)                   # the whole DAT, servo sub-assembly first
    rack = driver("pendulum_can11", "rack")                                  # the real rack: read-only, never a motion command
    run_acceptance_test(("pendulum_can11", "pendulum"), robot=rack, only=("S1", "S2", "S5", "P11"))

    python -m sim2real.hardware.pendulum_acceptance run pendulum_can11 --backend twin [--fault P4]
    python -m sim2real.hardware.pendulum_acceptance run pendulum_can11 --backend rack --only S1,S2,S5,P11 --record <rack record>
    python -m sim2real.hardware.pendulum_acceptance run pendulum_can11 --backend rack --session P4=<rack_launch --out dir>

WHY one driver over two sources (2026-12-02, the rack's 3-lane push to a passing DAT; Zach's rule "prove in sim before hardware"):
every gate is judged by ONE evaluator here, fed by a source: `TwinSource` measures it on a simulated plant (a robot_msgs
HardwareInterface on sim2real's analytical or MuJoCo backend, plus the board around it: sign, encoder zero, identity, bus, heat),
`RackSource` on the real rack. Each gate's `injected_fault` (robot_skills tasks/acceptance/gates.py) is a fault IN THE TWIN (a halved
kp, a flipped motor, a heavier link), so the mutation test proves the evaluator catches the physical fault, not a status flip.

WHY fail closed (Zach: "a gate's first test is every input missing must not pass"): an evaluator given a missing or non-finite
number fails; a source that cannot measure a gate (the rack and a gate that moves) answers not_run with the reason and the command
that would measure it. Never a pass.

WHY the rack source never moves a motor: motion on the rack is scheduled by its owners (the dispatcher, Lane C), through the rack's
guarded runner (bam_rack_twin.hardware.rack_launch). A motion gate reads that run back: `--session P4=<out dir>` scores the run's own
samples (q_target vs q, the reply's bus voltage); without one it reports not_run and the command (`ready_to_run`). Its bus reads go
through the stock, gated, read-only tools: moteus_servo.diagnostics (ids, uuid, firmware, mode/fault/reply loss; refuses a held
port and takes the rack's bus lock) and bam_rack_twin's config-check.

Layering: sim2real may not import robot_diagnostics (the checks layer, above it) at module level; the stock checks it reuses
(stock.health.fault_codes, stock.boot.classify_boot) and robot_skills / robot_bt (the PreflightCheck tree, the leaves'
CheckTrackingError / CheckBusHealth, recover_to_ready) are imported lazily inside the gate that uses them, as sim2real.twin does.
"""

from __future__ import annotations

import dataclasses
import hashlib
import json
import math
import os
import subprocess
import time
from collections.abc import Callable, Iterable, Mapping
from dataclasses import dataclass, field
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import numpy as np

DEG = math.pi / 180.0
RACK = "one-dof-test-rack"
RACK_ADAPTER = "272813EF"
RACK_BUS_LOCK = Path(os.environ.get("RACK_BUS_LOCK", "/home/bam/.cache/rack-commissioning/bus.272813EF.lock"))
BUS_BUSY_CODES = ("PortBusy", "BusLocked", "LockHeld", "ActionBlocked")  # moteus_servo.diagnostics' refusals: another process holds it
MOTEUS_SERVO = Path(os.environ.get("MOTEUS_SERVO_DIR", "/home/bam/bam_ws/src/core/mdp/agent/actuators/moteus_servo"))
RACK_TWIN = Path(os.environ.get("BAM_RACK_TWIN_DIR", "/home/bam/bam_ws/src/dev/bam_rack_twin"))
# moteus_servo.boot_stamp (bam_ws origin/main; the main checkout here predates it): pinned beside the rack's acceptance evidence, read
# through rack_board_io.py under the rack runner tree's python (moteus 1.1, bam_rack_twin's usb_wake)
BOOT_STAMP_PIN = Path(os.environ.get("RACK_BOOT_STAMP_PIN", "/archive/datasets/bam_rig/rack_2026-12-02/acceptance_laned/"
                                     "pinned_moteus_servo_*/src/core/mdp/agent/actuators/moteus_servo"))
# the rack runner tree (a git archive of bam_ws claude/rack-own-24v-1202 98de9ed7d: the rack's own 24 V supply, the -if01 adapter path and
# the usb wake; built by lane_e_rt/build_tree.sh): its python runs every rack exchange here
RACK_TREE = Path(os.environ.get("RACK_RUNNER_TREE", "/archive/datasets/bam_rig/rack_2026-12-09/tree_can11_98de9ed7d"))
BOOT_STAMP_PYTHON = Path(os.environ.get("RACK_BOOT_STAMP_PYTHON", str(RACK_TREE / "src/dev/bam_rack_twin/.venv/bin/python")))
BOARD_IO = Path(__file__).with_name("rack_board_io.py")
EVIDENCE = Path(os.environ.get("RACK_ACCEPTANCE_EVIDENCE", "/archive/datasets/bam_rig/rack_acceptance"))
# WHY separate roots for the twin: a twin run is not the robot, so it never becomes the deployment's latest.json (which Deployment DB
# reads as the robot's) nor touches the robot's stamped robot_bt state
# Robot Activity (the fleet's activity monitor; P11's own computer and fleet presence): its sampler's per-robot heartbeat and the deployed
# router's robot registry (bam_robot_activity robots.py: rack_shoulder_pendulum / rack_wrist_pendulum, brain "bam-GPU workstation")
ACTIVITY = Path(os.environ.get("ROBOT_ACTIVITY_DIR", "/archive/datasets/bam_rig/activity"))
ACTIVITY_REGISTRY = Path(os.environ.get("ROBOT_ACTIVITY_REGISTRY", "/home/bam/.local/opt/robot-activity-router/current/src/dev/"
                                                                   "bam_robot_activity/bam_robot_activity/robots.py"))
TWIN_RESULTS = Path(os.environ.get("ROBOT_ACCEPTANCE_TWIN", "~/.local/share/robot_acceptance_twin")).expanduser()
TWIN_STATE = Path(os.environ.get("ROBOT_BT_STATE_TWIN", "~/.local/share/robot_bt/twin")).expanduser()
BY_ID_DIR = Path("/dev/serial/by-id")


def adapter_path(serial: str, by_id: Path | None = None) -> str:
    """The rack adapter's tty: ``usb-mjbots_fdcanusb_<serial>-if<NN>``, whichever interface exists, else the legacy ``-if00``.

    WHY (2026-12-09, the pendulum short suite): the rack's fdcanusb 272813EF re-enumerated on 2026-12-04 with gs_usb on interface 0 and
    its CDC tty on interface 1 (firmware 0.1-20260108+; moteus_servo.fdcanusb_path's rule), so every hard-coded ``-if00`` here pointed
    at a path that no longer exists (the boot stamp read, so PreflightCheck's READY evidence, could never be read)."""
    folder = BY_ID_DIR if by_id is None else by_id
    found = sorted(folder.glob(f"usb-mjbots_fdcanusb_{serial}-if[0-9]*")) if folder.is_dir() else []
    return str(found[0]) if found else str(folder / f"usb-mjbots_fdcanusb_{serial}-if00")


def _pinned_servo() -> Path | None:
    """The pinned moteus_servo (BOOT_STAMP_PIN, a glob anywhere in its path), the newest pin last; None when absent.

    WHY the whole path (2026-12-09): the old read globbed only the last component, but the wildcard sits in the middle
    (pinned_moteus_servo_*/src/...), so it always returned the literal pattern, never a folder: every live boot stamp read None and
    PreflightCheck on the rack refused with "the boards' boot since the READY evidence: unread (bus busy or silent)" (2026-12-03)."""
    if "*" not in str(BOOT_STAMP_PIN):
        return BOOT_STAMP_PIN if BOOT_STAMP_PIN.is_dir() else None
    found = [p for p in sorted(Path(BOOT_STAMP_PIN.anchor).glob(str(BOOT_STAMP_PIN.relative_to(BOOT_STAMP_PIN.anchor)))) if p.is_dir()]
    return found[-1] if found else None


def board_io(verb: str, st: "Station", *, count: int = 1, tries: int = 5, timeout_s: float = 60.0) -> Any:
    """rack_board_io.py's answer for one board ("stamp": boot stamps; "q": five position reads; "reboot": d reset of a stopped board), or
    None when the bus stays busy or the board is silent. Reads retry `tries` times; a reboot is sent once."""
    servo = _pinned_servo()
    if servo is None or not BOOT_STAMP_PYTHON.exists():
        return None
    env = {**{k: v for k, v in os.environ.items() if k != "VIRTUAL_ENV"},
           "PYTHONPATH": f"{servo}/src:{servo}/utils:{RACK_TREE}/src/dev/bam_rack_twin"}
    command = [str(BOOT_STAMP_PYTHON), str(BOARD_IO), verb, "--port", adapter_path(st.adapter), "--lock", str(RACK_BUS_LOCK),
               "--can-id", str(st.can_id), "--count", str(count)]
    for _ in range(1 if verb == "reboot" else tries):
        try:
            done = subprocess.run(command, env=env, capture_output=True, text=True, timeout=timeout_s)
        except (OSError, subprocess.TimeoutExpired):
            return None
        lines = [line for line in done.stdout.splitlines() if line.startswith(("[", "{"))]
        answer_ = json.loads(lines[-1]) if lines else None
        if done.returncode == 0 or verb == "reboot":
            return answer_
        time.sleep(3)
    return None


# =========================================================================== stations (what is unique to each copy)
@dataclass(frozen=True)
class Station:
    """One pendulum station of the rack, as the acceptance gates need it. Every number says where it comes from (`sources`)."""

    deployment: str
    slot: str  # its slot on the rack (Deployment DB links.py)
    can_id: int
    adapter: str
    joint: str
    board_uuid: str  # the board of record (8 hex)
    firmware: str  # the firmware of record
    unit: str  # the unit's serial (Deployment DB installs.jsonl)
    gravity_nm: float | None  # m g r of the description (P1's reference); None: none identified (a balanced link)
    bottom_rad: float | None  # the gravity bottom, joint frame; None for a balanced link (no bottom)
    inertia_kg_m2: float
    coulomb_nm: float
    damping_nm_s_rad: float
    kp: float  # the board's servo.pid_position.kp, N.m/rev (output frame)
    kd: float  # N.m.s/rev
    cap_nm: float | None  # the runner's torque cap; None: no runner of record for this station
    config: Mapping[str, float]  # the config of record (the twin's board starts at it; S2 diffs against it)
    tape_rad: float | None  # the 1.0 rung: 0 -> tape_rad -> 0 from the bottom, raised cosine legs; None: no tape of record
    tape_leg_s: float | None
    kt_nm_a: float  # output torque per q-axis amp (the winding's I^2 R heat)
    winding_ohm: float
    torque_noise_nm: float | None
    # WHY shared by every station: bam_dev_pkgs 8259aa9da, records/one-dof-test-rack/deployment.json (CAN15 bus_voltage_window_note)
    # records the common 24 V / 600 W PSU installed December 2. The standalone CAN15 ladder replays the earlier 36 V release.
    bus_supply_v: float = 24.0
    max_bus_voltage_v: float = 44.0  # the board's rating (P5's regen ceiling)
    # the bus at rest (S5): the deployment record's bus_voltage_window_v. WHY (2026-12-09): S5 read low=30 V, the presence check of the
    # arm's 36 V supply the rack shared 11-28 .. 12-02; since Zach's own 24 V / 600 W supply for the rack (12-02) a healthy board reads
    # 23.5 V and failed it. The record (bam_ws main records/one-dof-test-rack/deployment.json) is [20, 28]; the high side got tighter.
    bus_window_v: tuple[float, float] = (20.0, 28.0)
    max_tracking_error_deg: float = 2.0
    winding_cap_c: float = 120.0
    stop_allocation_mrad: float = 3.6
    # The rack D405's references of record (S3 / P3). The description is a bare hinge (axis 0 0 1, no rack geometry), so "which way +q
    # turns in this camera's image" cannot be derived from it: it is recorded once from real sessions and then guards against a flip.
    camera_sign_of_record: int | None = None  # +1: +q turns the link clockwise on screen (image y down); None = not recorded (S3 partial)
    camera_plumb_offset_deg: float = 0.0  # the plate's vertical (tags 25 -> 26's perpendicular) less true plumb, in q degrees (P3)
    # the physical serial of the D405 that sees this station (the rack record's camera whose `sees` holds this CAN id); a camera track
    # proves S3 / P3 for this station only when it recorded this serial and this CAN id (camera_track_identity). None = no camera of record
    camera_serial: str | None = None
    # The rack's servo slots (part 3, 2026-12-12; names are the coordinator's contract that Codex builds S3/S4 against). Defaults keep
    # CAN 11 / CAN 15 as they were.
    # Frames: the JOINT frame is the description's (+q as the description turns); the raw board frame is what the encoder reports.
    # q_joint = description_sign x (board - origin), the sign applied once; judge_sign takes the encoder delta in the board frame and the
    # camera delta in the joint frame and applies the sign itself.
    twin_json: str | None = None  # the adopted twin these values were frozen from (path; its version is the file name). No frame
    rest_rad: float | None = None  # JOINT frame, rad: where the joint rests (the sim's start)
    stops_rad: tuple[float | None, float | None] = (None, None)  # JOINT frame, rad: (lower, upper); None: no stop on that side
    stops_measured: tuple[bool, bool] = (False, False)  # aligned with stops_rad (JOINT frame's lower, upper): False = CAD or none
    stop_stiffness_nm_rad: tuple[float | None, float | None] = (None, None)  # aligned with stops_rad (JOINT frame); None: unmeasured
    gear_stiffness_nm_rad: float | None = None  # output mesh stiffness, N.m/rad (frame-free); None: unmeasured
    backlash_rad: float | None = None  # rad (frame-free); None: unmeasured
    board_uuid_full: str | None = None  # the full board uuid where deployment-db records it (board_uuid stays the 8 hex). No frame
    description_sign: int = 1  # (raw BOARD encoder delta) / (JOINT-frame delta): the camera-directions board_sign (S3's expected sign)
    # the drive: plant torque / board torque (pendulum_twin's torque_scale, Kt_true / Kt_board); the servo slots' twins carry one
    torque_scale: float = 1.0
    sources: Mapping[str, str] = field(default_factory=dict)

    @property
    def kp_nm_rad(self) -> float:
        return self.kp / (2.0 * math.pi)

    @property
    def kd_nm_s_rad(self) -> float:
        return self.kd / (2.0 * math.pi)


def _module_of(deployment: str):
    """The station's deployment module (sim2real.hardware.pendulum for CAN 11; pendulum_can15, Lane C's, once it exists), else None."""
    import importlib  # noqa: PLC0415

    name = {"pendulum_can11": "pendulum", "pendulum_can15": "pendulum_can15"}.get(deployment)
    if name is None:
        return None
    try:
        return importlib.import_module(f"{__package__}.{name}")
    except ImportError:
        return None


def _allocation(can_id: int) -> float:
    from ..cards.servo_gates import STOP_ALLOCATION_MRAD  # noqa: PLC0415

    return float(STOP_ALLOCATION_MRAD[can_id])


def _camera_of_record(can_id: int) -> str | None:
    """The serial of the rack camera whose record says it sees this CAN id (sim2real.cards.deployments.one_dof_test_rack cameras), else None.
    WHY from the record and not a constant here (2026-12-11, the roadmap coordinator's S3 finding): a station's camera is a fact of the
    rack's record; the judge must refuse a track from any other camera, so it may not keep a second copy of that fact."""
    from ..cards.deployments.one_dof_test_rack import record  # noqa: PLC0415

    seen = [camera.serial for camera in record.cameras if can_id in camera.sees]
    return seen[0] if len(seen) == 1 else None


def _can11() -> Station:
    module = _module_of("pendulum_can11")
    return Station(
        deployment="pendulum_can11", slot="shoulder_pendulum", can_id=module.CAN_ID, adapter=module.ADAPTER, joint=module.JOINT,
        board_uuid="e68d08fb", firmware="1.1.2", unit="moteus:e68d08fb",
        gravity_nm=4.12238, bottom_rad=0.26, inertia_kg_m2=0.10334, coulomb_nm=0.8, damping_nm_s_rad=0.05,
        kp=800.0, kd=12.0, cap_nm=12.6,
        config={"servo.pid_position.kp": 800.0, "servo.pid_position.ki": 16000.0, "servo.pid_position.kd": 12.0,
                "servo.pid_position.ilimit": 1.0,
                "servo.max_current_A": 20.0, "motor_position.rotor_to_output_ratio": 0.1, "servo.max_voltage": 46.0},
        tape_rad=-math.pi, tape_leg_s=0.5, kt_nm_a=0.73, winding_ohm=0.2, torque_noise_nm=0.02,
        max_bus_voltage_v=44.0, max_tracking_error_deg=1.5, winding_cap_c=120.0,
        stop_allocation_mrad=_allocation(module.CAN_ID),
        camera_sign_of_record=1, camera_plumb_offset_deg=-3.2586, camera_serial=_camera_of_record(module.CAN_ID),
        sources={
            "camera_serial": "the rack record's camera that sees CAN 11 (sim2real.cards.deployments.one_dof_test_rack: D405 218622276036)",
            # WHY recorded from two sessions and scored on a third (2026-12-03, the rack dispatcher): the 12-02 P3 FAIL was a constant
            # 3.2 deg in all three sessions (spread 0.07 deg) - the plate's unsurveyed tilt, not a slipped zero. Recording it from the two
            # sessions that are not P3's scored track (holdsA) keeps P3 an independent check; the 2 deg slipped-zero fault stays red.
            "camera_sign_of_record": "+1 from D405 218622276036 (it faces the output side of plate D): acceptance_laned/tracks "
                                     "can11_heldout_b5.json gain +0.968, can11_b123_rt_2155.json gain +0.990 (2026-12-02/03)",
            "camera_plumb_offset_deg": "-3.2586 deg = mean of the plumb offsets of can11_heldout_b5 (-3.2946) and can11_b123_rt_2155 "
                                       "(-3.2226); holdsA (-3.2239) is the scored check",
            "board_uuid": "Deployment DB installs.jsonl (moteus:e68d08fb) and the read-only uuid read of 2026-12-02",
            "firmware": "1.1.2: every rack board's firmware of record since the 2026-10-18 flash (moteus_servo diagnostics: latest)",
            # WHY the unit's calibrated value of record, not the CAD (2026-12-02, the dispatcher): P1 catches a CHANGED link (its +10 % mass
            # fault), not CAD error. Reconciled 2026-12-02: 4.42 (11-15 record) came from +-0.15 rad slow triangles that refit to 6.9 and
            # 5.0 N.m (ill-conditioned, ~0.3 N.m cogging); k800a 4.122 is a joint dynamic fit on the unit's kp-800 plays; the rack's
            # staircase holds read 3.99 (+-1 rad) and 4.14-4.28 (five +-0.5 rad), friction cancelled (paired up / down holds differ
            # only 0.03-0.28 N.m against ~0.93 N.m Coulomb: the integrator settles a hold onto gravity). CAD v1 4.24 is 3 % above.
            "gravity_nm": "4.122 N.m: the twin of record can11-k800a's gravity term (sim2real_agent experiments/can11_1130/twins/can11/"
                          "can11-k800a.json, sha256 11812f20, frozen 2026-12-02T20:14:42Z at 4f96e41), fitted on this unit's own kp-800 "
                          "plays; CAD v1 one_dof_arm 1.99 kg x 9.81 x 0.217 m = 4.24 N.m",
            "bottom_rad": "the rack record's can11 measured_2026_11_15.gravity_bottom_rad",
            "inertia_kg_m2": "0.10334 kg.m²: can11-k800a.json, overrides.armature_kg_m2, the same frozen unit fit as gravity",
            "coulomb_nm": "the rack record's can11 measured_2026_11_15.coulomb_nm",
            "damping_nm_s_rad": "agent: 0.05 (small: the real 674 deg/s rung peaked near 8 N.m, about inertia x accel alone)",
            "kp/kd/config": "board of record: kp 800 / kd 12 / ki 16000 / max_current_A 20 (bam_ws origin/main f6d9394ab; read back 2026-12-02)",
            "cap_nm/tape": "can11_speed_sweep_v2 REAL_COMMAND.txt: 12.6 N.m cap; fastest rung 0 -> -180 deg -> 0 at 0.5 s per leg",
            "kt_nm_a": "the 11-30 twin: 8.07 N.m at 11.0 A (REAL_COMMAND.txt)",
            "winding_ohm/winding_cap_c": "agent defaults: no JMC60 winding resistance or cap of record (class B 130 C less 10 C)",
            "torque_noise_nm": "sysid examples/pendulum_can11 world.json noise.torque_nm",
            "max_bus_voltage_v": "44 V: the board's rating (moteus r4.11 'Voltage Input: 10-44V'), P5's regen ceiling",
            "bus_supply_v/bus_window_v": "the rack's own 24 V / 600 W supply (Zach, 2026-12-02); bus at rest [20, 28] V = the record's "
                                         "bus_voltage_window_v (bam_ws main records/one-dof-test-rack/deployment.json); read 23.5 V 2026-12-09",
            "max_tracking_error_deg": "1.5 deg peak: the rack's frozen pendulum contract (bam_ws src/deployments/pendulum_can11/success.py: 0.5 deg RMS / 1.5 deg peak, ruler v1 2026-11-30). WHY not looser: a DAT gate never sits above the deployment's own ruler",
            "stop_allocation_mrad": "sim2real.cards.servo_gates.STOP_ALLOCATION_MRAD[11]",
        })


def _can15() -> Station:
    """CAN 15 from Lane C's deployment module (sim2real.hardware.pendulum_can15): the twin of record's terms (TWIN_VALUES), the board of
    record (BOARD) and the controller every ladder play runs (CONTROLLER: the runner's kp/kd scales on the board's gains)."""
    module = _module_of("pendulum_can15")
    if module is None:
        raise ImportError("sim2real.hardware.pendulum_can15 (Lane C's CAN 15 module) is missing: CAN 15's station has no values of record")
    twin, board, controller, tape = module.TWIN_VALUES, module.BOARD, module.CONTROLLER, module.TAPE_1X
    # WHY the effective gains (board x the runner's kp_scale_cmd / kd_scale_cmd): every CAN 15 ladder command carries those scales, so
    # the loop the plant sees is board kp 150 x 2 and kd 2 x 1.5; the board's own config (S2's reference) stays the board of record
    kp, kd = board["kp"] * controller["kp_scale"], board["kd"] * controller["kd_scale"]
    # WHY this leg (the tape here is a raised cosine from the bottom): the same amplitude and the same peak speed as the ladder's 1.0x
    # rung (a minimum-jerk A -> B of TAPE_1X's amplitude at omega_max); raised-cosine peak speed = |amplitude| pi / (2 leg)
    leg_s = abs(tape["amplitude_rad"]) * math.pi / (2.0 * tape["peak_rad_s"])
    return Station(
        deployment="pendulum_can15", slot="wrist_pendulum", can_id=module.CAN_ID, adapter=module.ADAPTER,
        joint=module.JOINT, board_uuid=module.CONTROLLER_UUID, firmware="1.1.2", unit=f"moteus:{module.CONTROLLER_UUID}",
        gravity_nm=twin["gravity_nm"], bottom_rad=twin["gravity_bottom_rad"], inertia_kg_m2=twin["armature_kg_m2"],
        coulomb_nm=twin["coulomb_nm"], damping_nm_s_rad=twin["damping_nm_s_rad"],
        kp=kp, kd=kd, cap_nm=module.CAP_NM,
        config={"servo.pid_position.kp": board["kp"], "servo.pid_position.ki": board["ki"], "servo.pid_position.kd": board["kd"],
                "servo.max_current_A": board["max_current_A"], "motor_position.rotor_to_output_ratio": board["rotor_to_output_ratio"],
                "servo.max_voltage": board["max_voltage"]},
        tape_rad=tape["amplitude_rad"], tape_leg_s=leg_s, kt_nm_a=module.KT_NM_A, winding_ohm=0.983, torque_noise_nm=0.002,
        max_bus_voltage_v=44.0, max_tracking_error_deg=1.5, winding_cap_c=120.0,
        stop_allocation_mrad=_allocation(module.CAN_ID),
        # WHY measured, not the config's nominal +1 (2026-12-11, Pendulum M1 S3 prerequisite (b)): the sign S3 judges against must come
        # from camera evidence, or S3 checks the config against itself
        camera_sign_of_record=1, camera_serial=_camera_of_record(module.CAN_ID),
        sources={
            "camera_serial": "the rack record's camera that sees CAN 15 (sim2real.cards.deployments.one_dof_test_rack: D405 218622274411, "
                             "tag 2; bam_dev_pkgs a1ccac052)",
            "camera_sign_of_record": "+1 from D405 218622274411, tag 2 (+board q turns it clockwise in the image): bam_dev_pkgs a1ccac052 "
                                     "src/deployments/one_dof_test_rack/calibration/2026-12-11-can15-camera-sign.json; 6b41bc35a's method on "
                                     "the 2026-11-15 video (4 clean bring-up runs all +; 25/25 held-out round 0 plays favour +1, median "
                                     "14.1 vs 59.6 deg; reversed-motor control flips 25/25); evidence /archive/datasets/bam_rig/"
                                     "pendulum_m1_sim/can15-camera-sign-2026-12-11. Valid while that camera stays where it was in November",
            "board_uuid": "read-only uuid read 2026-12-02 (CAN 15 answers 3d5b7053-3d4b-4ec5-82a6-5e78b8e27973) = the rack record's can15",
            "firmware": "1.1.2 (moteus_servo diagnostics 2026-12-02: latest)",
            "gravity/bottom/inertia/coulomb/damping": f"pendulum_can15.TWIN_VALUES: the campaign twin {module.TWIN} (bam_rack_twin.pendulum_twin, "
                                                      "fitted on the rack's own runs; inertia = the bare hinge's whole-axis armature)",
            "kp/kd": f"effective: board kp {board['kp']:g} / kd {board['kd']:g} x the runner's kp_scale_cmd {controller['kp_scale']:g} / "
                     f"kd_scale_cmd {controller['kd_scale']:g} (pendulum_can15.CONTROLLER {controller['version']})",
            "config": "pendulum_can15.BOARD: the board of record (conf get 2026-12-02T18:59Z = the record's 2026-11-17 config-record; origin/main record f2651ae82)",
            "cap_nm/kt_nm_a": "pendulum_can15.CAP_NM (every ladder step's cap) / KT_NM_A (N x 8.27 / Kv, bam_rack_twin's kt_out)",
            "tape": f"the ladder's 1.0x rung: amplitude {tape['amplitude_rad']:g} rad at its peak {tape['peak_rad_s']:g} rad/s (raised-cosine leg {leg_s:.4f} s)",
            "winding_ohm": "0.983 ohm: the record's resistance_ohm (pendulum_can15's motor)",
            "max_bus_voltage_v": "44 V board voltage ceiling",
            "bus_supply_v/bus_window_v": "shared rack supply since 2026-12-02: 24 V / 600 W, at-rest window [20, 28] V",
            "max_tracking_error_deg": "1.5 deg peak: the same frozen pendulum contract as CAN 11 (round 9 scorecard limits RMS 0.5 / peak 1.5 deg)",
            "stop_allocation_mrad": "sim2real.cards.servo_gates.STOP_ALLOCATION_MRAD[15]",
        })


def _rack_slot(slot: str) -> Station:
    """One of the rack's four servo slots (CAN 12 / 13 / 14 / 1) from its frozen adopted twin (sim2real.hardware.rack_slot_twins, written
    by tools/freeze_rack_slot_twins.py). Every value is the twin's or the record's; what nobody measured is None and its source says so."""
    from .rack_slot_twins import INPUTS, SLOT_TWINS  # noqa: PLC0415

    t, b = SLOT_TWINS[slot], SLOT_TWINS[slot]["board"]
    missing = "missing: "
    gear = "missing: no gear stiffness or backlash measured for this station" if t["gear_stiffness_nm_rad"] is None else (
        f"{t['version']} (resolved base {t['resolved_version']}): the October limiting round's mesh {t['gear_stiffness_nm_rad']} N.m/rad, "
        f"gap {t['backlash_rad']} rad")
    return Station(
        deployment=f"{RACK}/{slot}", slot=slot, can_id=t["can_id"], adapter="272813EF", joint=f"can{t['can_id']}_hinge",
        board_uuid=t["board_uuid"], firmware="1.1.2", unit=f"moteus:{t['board_uuid']}",
        gravity_nm=t["gravity_nm"], bottom_rad=t["gravity_bottom_rad"], inertia_kg_m2=t["armature_kg_m2"],
        coulomb_nm=t["friction_lugre"]["coulomb_nm"], damping_nm_s_rad=t["damping_nm_s_rad"],
        kp=b["kp"], kd=b["kd"], cap_nm=None,
        config={"servo.pid_position.kp": b["kp"], "servo.pid_position.ki": b["ki"], "servo.pid_position.kd": b["kd"],
                "servo.max_current_A": b["max_current_A"], "motor_position.rotor_to_output_ratio": b["rotor_to_output_ratio"],
                "servo.max_voltage": b["max_voltage"]},
        tape_rad=None, tape_leg_s=None, kt_nm_a=t["kt_nm_a"], winding_ohm=b["resistance_ohm"], torque_noise_nm=None,
        stop_allocation_mrad=_allocation(t["can_id"]),
        twin_json=t["twin_json"], rest_rad=t["rest_rad"], stops_rad=tuple(t["stops_rad"]), stops_measured=tuple(t["stops_measured"]),
        stop_stiffness_nm_rad=tuple(t["stop_stiffness_nm_rad"]), gear_stiffness_nm_rad=t["gear_stiffness_nm_rad"],
        backlash_rad=t["backlash_rad"], board_uuid_full=t["board_uuid_full"], description_sign=t["board_sign"],
        torque_scale=t["torque_scale"],
        sources={
            "twin_json": f"{t['twin_json']} (sha256 {t['twin_json_sha256'][:12]}), adopted {t['adopted_utc']}, base {t['base_version']}; "
                         f"resolved: {t['resolved_label']}" + (f"; {t['drive_note']}" if t["drive_note"] else ""),
            "inertia/coulomb/damping": f"{t['version']}: armature {t['armature_kg_m2']} kg.m^2, LuGre Coulomb {t['friction_lugre']['coulomb_nm']} "
                                       f"N.m (plant; static {t['friction_lugre']['static_nm']}, torque_scale {t['torque_scale']}), viscous "
                                       f"{t['damping_nm_s_rad']} N.m.s/rad",
            "gravity_nm/bottom_rad": missing + f"a balanced link; the twin carries no gravity term ({t['gravity_source']}), so it has no "
                                     "bottom. The 2026-11-15 bring-up notes a balance residual (camera-directions note) that no twin fitted",
            "kp/kd/config": f"the board of record: {b['source']} (the rack record the board twin reads, {INPUTS['record']})",
            "kt_nm_a": f"{t['version']}'s drive: {t['drive_source']}",
            "torque_scale": f"{t['version']}'s torque_scale {t['torque_scale']} (plant torque per board torque: the twin's drive)",
            "winding_ohm": f"the board's resistance_ohm, {b['source']}",
            "rest_rad": f"JOINT frame: {t['rest_source']}",
            "stops_rad": f"JOINT frame, from bam_dev_pkgs 6b41bc35a calibration/2026-12-11-camera-directions.json: {t['stops_note']}",
            "stop_stiffness_nm_rad": t["stop_stiffness_source"],
            "gear_stiffness_nm_rad/backlash_rad": gear,
            "description_sign": f"board_sign {t['board_sign']:+d}: bam_dev_pkgs 6b41bc35a calibration/2026-12-11-camera-directions.json "
                                f"stations.{slot}.cad (camera/encoder evidence)",
            "board_uuid_full": f"deployment-db installs.jsonl, the {slot} install's measured identity readback (2026-12-11)",
            "cap_nm/tape/torque_noise_nm": missing + "no runner torque cap, tape or torque noise of record for this servo station",
            "stop_allocation_mrad": f"sim2real.cards.servo_gates.STOP_ALLOCATION_MRAD[{t['can_id']}]",
            "max_bus_voltage_v/bus/tracking/winding_cap": "the Station defaults, not set for this station",
        })


STATION_BUILDERS: dict[str, Callable[[], Station]] = {
    "pendulum_can11": _can11, "pendulum_can15": _can15,
    # WHY keyed by slot name (the coordinator's part-3 contract): not in SLOTS, so the rack driver still answers their mechanical gates
    # NO_MECHANICAL_TWIN until a gate uses these stations
    **{slot: (lambda slot=slot: _rack_slot(slot)) for slot in ("shoulder_free", "shoulder_hardstop", "wrist_free", "wrist_hardstop")},
}
SLOTS = {"shoulder_pendulum": "pendulum_can11", "wrist_pendulum": "pendulum_can15"}


def station(deployment: str) -> Station:
    if deployment not in STATION_BUILDERS:
        raise KeyError(f"no pendulum station {deployment!r}; known: {', '.join(STATION_BUILDERS)}")
    return STATION_BUILDERS[deployment]()


# =========================================================================== answers and the evaluators (shared: twin and rack)
def measurement(name: str, value: Any, unit: str = "", low: float | None = None, high: float | None = None,
                outcome: str | None = None) -> dict:
    """OpenHTF's measurement (robot_skills result.py): the number, its limits and its outcome. A missing or non-finite number fails."""
    if outcome is None:
        if isinstance(value, bool):
            outcome = "pass" if value else "fail"
        elif value is None or not isinstance(value, (int, float)) or not math.isfinite(float(value)):
            outcome = "fail"
        else:
            ok = (low is None or float(value) >= low) and (high is None or float(value) <= high)
            outcome = "pass" if ok else "fail"
    if isinstance(value, float) and math.isfinite(value):
        value = round(value, 6)
    return {"name": name, "value": value, "unit": unit, "low": low, "high": high, "outcome": outcome}


def answer(measurements: Iterable[dict], evidence: Mapping[str, Any] | None = None, *, status: str | None = None) -> dict:
    """A gate's answer: pass only when there is at least one measurement and every one passed (fail closed)."""
    measurements = list(measurements)
    if status is None:
        outcomes = [m["outcome"] for m in measurements]
        if not outcomes or "fail" in outcomes:
            status = "fail"
        elif all(o == "pass" for o in outcomes):
            status = "pass"
        else:
            status = "partial"
    out = {"status": status, "evidence": dict(evidence or {}), "measurements": measurements}
    if not measurements and status == "fail":
        out["evidence"].setdefault("reason", "no measurement: nothing to judge (fail closed)")
    return out


def not_run(reason: str, **evidence: Any) -> dict:
    return {"status": "not_run", "evidence": {"reason": reason, **evidence}, "measurements": []}


def _leaf_judges(leaf: str, peak: float | None, limit: float | None, *, on_robot: bool = True) -> bool:
    """The robot_skills leaf itself (CheckTrackingError / CheckBusHealth) on these numbers, as a robot would tick it."""
    import importlib  # noqa: PLC0415

    module = importlib.import_module(f"robot_skills.skills.leaves.{leaf}")
    names = {"check_tracking_error": ("peak_tracking_error_deg", "max_tracking_error_deg"),
             "check_bus_health": ("peak_bus_voltage_v", "max_bus_voltage_v")}[leaf]
    params = {names[0]: peak, names[1]: limit, **({"robot": object()} if on_robot else {})}
    return module.tick({}, params) == "SUCCESS"


def judge_identity(st: Station, seen: Mapping[str, Any] | None) -> dict:
    """S1: answers on its CAN id with the board and firmware of record."""
    seen = dict(seen or {})
    uuid = str(seen.get("uuid") or "")
    return answer([
        measurement("answers on CAN id", seen.get("can_id") == st.can_id),
        measurement("board uuid == record", bool(uuid) and uuid.lower().startswith(st.board_uuid.lower())),
        measurement("firmware == record", seen.get("firmware") == st.firmware),
    ], {"can_id": seen.get("can_id"), "uuid": uuid or None, "firmware": seen.get("firmware"), "record_uuid": st.board_uuid,
        "record_firmware": st.firmware, **({"source": seen["source"]} if seen.get("source") else {})})


def judge_config(record: Mapping[str, float], live: Mapping[str, Any] | None, *, source: str = "") -> dict:
    """S2: every key of the config of record read back equal (relative 1e-6). A key not read is a difference (fail closed)."""
    live = dict(live or {})
    diff = {}
    for key, want in record.items():
        got = live.get(key)
        try:
            same = got is not None and math.isclose(float(got), float(want), rel_tol=1e-6, abs_tol=1e-9)
        except (TypeError, ValueError):
            same = False
        if not same:
            diff[key] = {"record": want, "live": got}
    return answer([measurement("config keys differing from the record", len(diff) if record else None, "1", high=0)],
                  {"diff": diff, "keys": sorted(record), **({"source": source} if source else {})})


def judge_gravity(st: Station, measured_nm: float | None, how: str = "") -> dict:
    """P1: m g r within 5 % of the description."""
    error = None if measured_nm is None else 100.0 * abs(measured_nm - st.gravity_nm) / st.gravity_nm
    return answer([measurement("m*g*r", measured_nm, "N.m"), measurement("|m*g*r - description|", error, "%", high=5.0)],
                  {"description_nm": st.gravity_nm, "how": how})


# WHY 1e-3 rad (WHY: draft, rack-s3-r2 2026-12-11): the bar this judge already held the camera step to, kept, not moved. It sits ~26 counts
# above a moteus output count on a 10:1 joint (2 pi / 2^14 / 10 = 3.8e-5 rad) and ~50x the twin's encoder noise (2e-5 rad); the D405
# tag-angle floor is not yet measured, so a smaller resolvable step is not claimed here.
S3_RESOLVABLE_RAD = 1e-3


def judge_sign(encoder_delta: float | None, camera_delta: float | None, description_sign: int = 1) -> dict:
    """S3: the encoder moves the way an independent sensor sees the link move, and as the description's sign says.

    The evidence carries what was observed (each step and the observed sign). A link the camera saw move less than S3_RESOLVABLE_RAD
    cannot show a sign: not_run ("insufficient motion"), never a pass. A link that moved while the encoder did not is a fail."""
    steps = {"encoder_step_rad": None if encoder_delta is None else round(float(encoder_delta), 6),
             "camera_step_rad": None if camera_delta is None else round(float(camera_delta), 6),
             "resolvable_rad": S3_RESOLVABLE_RAD, "description_sign": description_sign}
    if encoder_delta is not None and camera_delta is not None and abs(camera_delta) <= S3_RESOLVABLE_RAD:
        return not_run(f"insufficient motion: the camera saw {camera_delta:.6f} rad, at or under the {S3_RESOLVABLE_RAD:g} rad a sign "
                       "can be read from", observed_sign=None, **steps)
    encoder_moved = encoder_delta is not None and abs(encoder_delta) > S3_RESOLVABLE_RAD
    observed = (int(math.copysign(1, encoder_delta) * math.copysign(1, camera_delta))
                if encoder_moved and camera_delta is not None else None)
    return answer([measurement("encoder step", encoder_delta, "rad"), measurement("camera step", camera_delta, "rad"),
                   measurement("encoder follows the moving link", encoder_moved),
                   measurement("sign == description", observed is not None and observed == description_sign)],
                  {**steps, "observed_sign": observed})


def judge_homing(st: Station, zeros_rad: Iterable[float] | None) -> dict:
    """S4: the spread (sigma) of 5 homes within the joint's stop allocation."""
    zeros = [float(z) for z in (zeros_rad or ())]
    sigma = 1000.0 * float(np.std(zeros, ddof=1)) if len(zeros) >= 5 else None
    return answer([measurement("homes", len(zeros), "1", low=5), measurement("sigma of the homing zero", sigma, "mrad",
                                                                           high=st.stop_allocation_mrad)],
                  {"zeros_rad": [round(z, 6) for z in zeros], "allocation": "sim2real.cards.servo_gates.STOP_ALLOCATION_MRAD"})


def judge_hanging_zero(offset_deg: float | None) -> dict:
    """P3: the stored hanging zero against the camera, within 1 deg."""
    return answer([measurement("|encoder - camera| at the hanging zero", None if offset_deg is None else abs(offset_deg), "deg",
                               high=1.0)])


def judge_held_gravity(st: Station, runs: Iterable[Mapping[str, Any]] | None, *, source: str = "") -> dict:
    """P1 from staircase runs: the widest one's paired holds fitted to G sin(q - b) (fit_held_gravity), against the description."""
    runs = [r for r in (runs or ()) if r.get("kind", "staircase") == "staircase"]
    widest = max(runs, key=lambda r: float((r.get("args") or {}).get("amplitude_rad") or 0.0), default=None)
    fit = None if widest is None else fit_held_gravity(staircase_holds(widest))
    out = judge_gravity(st, None if fit is None else fit["gravity_nm"],
                        "the runner's staircase holds, both sides paired (robot_skills mass_id's principle), G sin(q - b) fitted")
    out["evidence"].update(fit=fit, run=None if widest is None else widest.get("name"), source=source,
                           description_source=st.sources.get("gravity_nm"))
    if fit is not None:
        out["evidence"]["drive_gain_error_pct"] = round(100.0 * (fit["gravity_nm"] - st.gravity_nm) / st.gravity_nm, 3)
    return out


def judge_sweep_homes(st: Station, runs: Iterable[Mapping[str, Any]] | None, *, source: str = "") -> dict:
    """S4 from sweep homes (the runner's `gravity` runs): each run's sweep_zero bottom is one home; a refused sweep is no home."""
    cap = SWEEP_HOME.get(st.can_id, SWEEP_HOME[11])["cap_nm"]
    reports = [sweep_home(r, cap) for r in (runs or ()) if r.get("kind", "gravity") == "gravity"]
    zeros = [float(r["bottom_rad"]) for r in reports if "bottom_rad" in r and "refused" not in r]
    out = judge_homing(st, zeros)
    out["evidence"].update(how="each home: robot_msgs.control.zero_crossing.sweep_zero over one slow position-hold sweep up and down "
                               "(homing_agent's Pareto winner HomePendulumBottom's zero), board frame", source=source,
                           refused=[r.get("refused") for r in reports if "refused" in r],
                           gravity_nm=[round(float(r["gravity_nm"]), 4) for r in reports if "gravity_nm" in r],
                           friction_nm=[round(float(r["friction_nm"]), 4) for r in reports if "friction_nm" in r])
    return out


def judge_staircase_homes(st: Station, runs: Iterable[Mapping[str, Any]] | None, *, source: str = "") -> dict:
    """S4 from staircase homes: each run's fitted gravity bottom (board frame) is one home; their spread against the allocation."""
    fits = [fit_held_gravity(staircase_holds(r)) for r in (runs or ()) if r.get("kind", "staircase") == "staircase"]
    zeros = [f["bottom_rad"] for f in fits if f is not None]
    out = judge_homing(st, zeros)
    out["evidence"].update(how="each home: the bottom of G sin(q - b) fitted to one staircase's paired holds (HomePendulumBottom's "
                               "held-effort principle), board frame", source=source, unfitted=sum(f is None for f in fits))
    return out


def session_bottoms(runs: Iterable[Mapping[str, Any]]) -> list[float]:
    """The fitted gravity bottom of every home-sized staircase in a session, in order (board frame)."""
    out = []
    for run in runs:
        if run.get("kind", "staircase") != "staircase":
            continue
        if not math.isclose(float((run.get("args") or {}).get("amplitude_rad") or 0.0), STAIRCASE_HOME["amplitude_rad"]):
            continue
        fit = fit_held_gravity(staircase_holds(run))
        if fit is not None:
            out.append(fit["bottom_rad"])
    return out


def ready_after_reboot(receipt: Mapping[str, Any] | None, before: list[dict] | None, after: list[dict] | None,
                       after_complete: bool | None, after_started_s: float | None) -> dict:
    """The facts S8 / P2 / R2 judge after a real reboot: the boot verdict (robot_diagnostics classify_boot, in the receipt), the bring-up
    session after it (the runner's preflight, then the home staircases) and READY measured: the bottom found after the reboot against
    the bottom found before it (the joint frame agrees with gravity; |difference| in deg)."""
    receipt = dict(receipt or {})
    b0, b1 = session_bottoms(before or []), session_bottoms(after or [])
    sent = _utc(receipt.get("reboot_sent_utc"))
    fresh = sent is not None and after_started_s is not None and after_started_s > sent
    frame = None if not b0 or not b1 else abs(math.degrees(math.remainder(b1[0] - float(np.median(b0)), 2 * math.pi)))
    reference = "gravity: the first home after the reboot against the median home before it"
    q0, q1 = ([float(r["q_rev"]) for r in receipt.get(k) or [] if r.get("q_rev") is not None] for k in ("q_before", "q_after"))
    if q0 and q1:
        # WHY the board's own reading of an untouched link first (2026-12-02, CAN 15's real homes spread 30 mrad: a light link's gravity
        # home cannot resolve 1 deg): the reboot happens with the board stopped and the link at rest, so the frame of record survives
        # exactly when the position reads the same after it (a lost rotor turn reads 36 deg off at 10:1)
        frame = abs(float(np.mean(q1)) - float(np.mean(q0))) * 360.0
        reference = "the board's position at rest just before and just after the reboot (query only, link untouched)"
    return {"boot": receipt.get("verdict"), "preflight": "SUCCESS" if (after_complete and fresh and b1) else
            f"FAILURE (after-session complete={after_complete}, started after the reboot={fresh}, homes fitted={len(b1)})",
            "frame_error_deg": frame, "elapsed_s": None if not fresh else round(after_started_s - sent, 1),
            "bottom_before_rad": None if not b0 else round(float(np.median(b0)), 6), "bottom_after_rad": None if not b1 else round(b1[0], 6),
            "reboot_sent_utc": receipt.get("reboot_sent_utc"), "decision": receipt.get("decision"),
            "frame_reference": reference, "mode_after": [r.get("mode") for r in receipt.get("q_after") or []][-1:] or None}


CAMERA_WINDOW_DEG = 45.0  # the strip's angle is fitted only within this of the hanging zero (past ~90 deg its principal axis wraps)
CAMERA_STILL_RAD_S = 0.05  # frames taken while the joint stood still (the camera lags the encoder ~32 ms: no hysteresis at rest)


def camera_fit(st: Station, track: Mapping[str, Any] | None) -> dict | None:
    """strip_deg = gain * q_deg + offset over a camera track's still frames near the hanging zero (camera_track.py's rows); None when
    fewer than 10 frames qualify. `plumb_q_deg`: the encoder angle at which the strip hangs along the plate's vertical."""
    rows = list((track or {}).get("rows") or [])
    q = np.degrees([r["q_rad"] for r in rows]) if rows else np.array([])
    strip = np.array([r["strip_deg"] for r in rows]) if rows else np.array([])
    still = (np.array([abs(r.get("qd_rad_s", 0.0)) for r in rows]) < CAMERA_STILL_RAD_S) if rows else np.array([], bool)
    keep = still & (np.abs(q - math.degrees(st.bottom_rad)) < CAMERA_WINDOW_DEG) if rows else still
    if keep.sum() < 10 or np.ptp(q[keep]) < 5.0:
        return None
    gain, offset = np.polyfit(q[keep], strip[keep], 1)
    residual = strip[keep] - (gain * q[keep] + offset)
    return {"gain": float(gain), "offset_deg": float(offset), "plumb_q_deg": float(-offset / gain) if gain else None,
            "residual_deg": float(np.std(residual)), "frames": int(keep.sum()), "q_span_deg": float(np.ptp(q[keep]))}


def _is_serial(value: str) -> bool:
    """A physical camera serial (a RealSense serial is all digits, 12 of them) as opposed to a name or label."""
    return value.isdigit() and len(value) >= 8


def capture_serials(track: Mapping[str, Any] | None, *, rehearsal: bool = False) -> tuple[list[str] | None, str]:
    """The physical serials the recorder stored for the session a track was read from: each ``<session>/cameras/*.stamps.npz``'s
    `serial` field (bam_rack_twin.hardware.record writes the RealSense's own serial there), and where they came from. None when no
    capture with a serial is readable. A twin track (session ``twin (...)``) carries its simulated camera in `capture` instead."""
    track = track or {}
    session = str(track.get("session") or "")
    if session.startswith("twin"):  # twin_s3_track: no recording; its camera stand-in is the station's D405 by construction
        if not rehearsal:  # WHY: on the rack a twin's stand-in is a label like any other, never a recorded serial
            return None, "a twin-declared session (no recording): its stand-in counts only in a twin rehearsal"
        serials = list((track.get("capture") or {}).get("serials") or [])
        return (sorted({str(x) for x in serials}) or None), "twin stand-in (no recording)"
    folder = Path(session) / "cameras" if session else None
    if folder is None or not folder.is_dir():
        return None, f"no capture folder at {folder}"
    found = set()
    for stamps in sorted(folder.glob("*.stamps.npz")):
        try:
            with np.load(stamps, allow_pickle=False) as data:
                if "serial" in data.files and str(data["serial"]).strip():
                    found.add(str(data["serial"]).strip())
        except (OSError, ValueError):
            continue
    return (sorted(found) or None), f"{folder}/*.stamps.npz serial"


def trace_rows(st: Station, track: Mapping[str, Any] | None) -> dict | None:
    """The capture-backed row oracle: whether every track row is derivable from its own session. q_rad must equal, bit for bit,
    np.interp(row wall, run wall, run q) of one of the session's encoder run NPZs for THIS station's CAN id (session.json
    steps[].files), and the row's wall must be a frame stamp of the capture of the track's named camera (cameras/*.stamps.npz).
    qd is not checked (camera_track.py's qd is not an exact interpolation). None for a twin track (no recording).
    WHY (2026-12-11, Zach, verified on the archive): all 2,116 rows of the three real 12-02 CAN 11 tracks reproduce exactly this way,
    so a row set that does not is not that session's: an oracle independent of every label on the track."""
    track = track or {}
    session = str(track.get("session") or "")
    if session.startswith("twin"):
        return None
    rows = list(track.get("rows") or [])
    out = {"rows": len(rows), "q_traced": 0, "wall_traced": 0, "runs": 0, "frames": 0}
    folder = Path(session) if session else None
    doc_path = None if folder is None else folder / "session.json"
    try:
        doc = json.loads(doc_path.read_text()) if doc_path is not None else None
    except (OSError, ValueError):
        doc = None
    if doc is None:
        return {**out, "reason": f"no readable session.json at {doc_path}"}
    runs = []
    for step in doc.get("steps") or []:
        if step.get("can_id") is not None and int(step["can_id"]) != st.can_id:
            continue
        for name in step.get("files") or []:
            if str(name).endswith(".npz"):
                try:
                    with np.load(folder / name, allow_pickle=False) as data:
                        if {"wall", "q"} <= set(data.files) and len(data["wall"]) > 0:
                            runs.append((np.asarray(data["wall"], float), np.asarray(data["q"], float)))
                except (OSError, ValueError):
                    continue
    frames = np.array([], float)
    serial = str(track.get("serial") or "")
    for stamps in sorted((folder / "cameras").glob("*.stamps.npz")) if (folder / "cameras").is_dir() else []:
        try:
            with np.load(stamps, allow_pickle=False) as data:
                if "serial" in data.files and str(data["serial"]).strip() == serial and "wall" in data.files:
                    frames = np.concatenate([frames, np.asarray(data["wall"], float)])
        except (OSError, ValueError):
            continue
    frame_set = set(frames.tolist())
    q_traced = wall_traced = 0
    for row in rows:
        wall, q = row.get("wall"), row.get("q_rad")
        if wall is None or q is None:
            continue
        wall = float(wall)
        wall_traced += wall in frame_set
        q_traced += any(w[0] <= wall <= w[-1] and float(np.interp(wall, w, qq)) == float(q) for w, qq in runs)
    return {**out, "q_traced": q_traced, "wall_traced": wall_traced, "runs": len(runs), "frames": len(frame_set),
            "source": f"{doc_path} steps[].files (CAN {st.can_id}); cameras/*.stamps.npz serial {serial or None}"}


def camera_track_identity(st: Station, track: Mapping[str, Any] | None, *, rehearsal: bool = False) -> tuple[list[dict], dict]:
    """Whether a camera track is THIS station's: its CAN id, its camera serial, and the physical serial its session's capture
    recorded (capture_serials), against the station's of record. Cases (evidence `case`):
    - `wrong_station`: another CAN id, or the track names another camera's serial -> FAIL;
    - `capture_contradicts_label`: the capture the track was read from recorded a different serial than the track names -> FAIL;
    - `missing`: no CAN id or no camera serial on the track -> not_run, never a pass;
    - `no_capture`: no readable capture serial backs the track's serial -> not_run, never a pass;
    - `untraceable_rows`: the rows are not derivable from their own session (trace_rows: q exact at wall from the session's encoder
      runs, wall a frame of the named camera's capture) -> FAIL;
    - `twin_evidence`: a twin-declared session (``twin (...)``, no recording) outside a deliberate rehearsal -> FAIL;
    - `label`: the track names its camera by a label, not a serial -> partial (cannot prove which camera saw the link);
    - `station_serial`: this CAN id, and this station's own D405 serial both named and recorded by the capture -> may pass.
    WHY (2026-12-11): the roadmap coordinator found 58968c6's S3 passing CAN 15's track under the shoulder D405's serial, can_id 11,
    or neither; Zach then forged the three real 12-02 shoulder tracks (can_id -> 15, and can_id + serial -> the wrist's) and both passed.
    A row label alone proves nothing: the recorder's own stamps.npz serial is the physical evidence."""
    track = track or {}
    can_id, serial = track.get("can_id"), track.get("serial")
    serial = None if serial is None or str(serial).strip() == "" else str(serial).strip()
    try:
        can_id = None if can_id is None or str(can_id).strip() == "" else int(can_id)
    except (TypeError, ValueError):
        can_id = str(can_id)
    twin = str(track.get("session") or "").startswith("twin")
    captured, capture_source = capture_serials(track, rehearsal=rehearsal)
    found = {"rehearsal": bool(rehearsal and twin),"can_id": can_id, "serial": serial, "capture_serials": captured, "capture_source": capture_source,
             "station_can_id": st.can_id, "station_serial": st.camera_serial, "source": st.sources.get("camera_serial")}
    name_id, name_cam = "track CAN id == this station's", "track camera serial == this station's D405"
    name_cap = "capture's recorded serial (stamps.npz) == the track's camera serial"
    id_m = (measurement(name_id, None, outcome="not_run") if can_id is None else measurement(name_id, can_id == st.can_id))
    labelled = serial is not None and _is_serial(serial)
    if serial is None or st.camera_serial is None or not labelled:
        cam_m = measurement(name_cam, serial, outcome="not_run")  # missing, or a label: unprovable, never a pass
    else:
        cam_m = measurement(name_cam, serial == st.camera_serial)
    if not labelled or captured is None:
        cap_m = measurement(name_cap, captured, outcome="not_run")
    else:
        cap_m = measurement(name_cap, serial in captured)
    trace = trace_rows(st, track)
    trace_ms = []
    if trace is not None:  # a twin track has no recording to trace to (its camera stand-in is the station's by construction)
        # nothing to trace to (no session.json, no encoder run of this CAN id, no frames of the named camera) is missing evidence:
        # not_run, never a pass; a fail needs a recording the rows contradict
        whole = trace["rows"] > 0 and "reason" not in trace and trace["runs"] > 0 and trace["frames"] > 0
        trace_ms = [measurement("rows' q_rad == the session's encoder run at their wall (bit for bit)",
                                trace["q_traced"] == trace["rows"] if whole else None, outcome=None if whole else "not_run"),
                    measurement("rows' wall == frame stamps of the named camera's capture",
                                trace["wall_traced"] == trace["rows"] if whole else None, outcome=None if whole else "not_run")]
    untraced = any(m["outcome"] == "fail" for m in trace_ms)
    # WHY (2026-12-11, the coordinator after Zach's check of 930ca0f): a "twin (...)" session carries its own camera stand-in, so on the
    # rack it would let twin evidence stand in for a recording. Real proof refuses it; a rehearsal says so explicitly (rehearsal=True)
    real_m = [measurement("track is a real recording (not a twin session)", not twin)] if twin and not rehearsal else []
    if real_m:
        case, reason = "twin_evidence", ("the track declares a twin session (no recording); twin evidence never passes a real S3/P3 "
                                         "(a deliberate rehearsal passes rehearsal=True and stays labelled twin)")
    elif id_m["outcome"] == "fail":
        case, reason = "wrong_station", f"the track was recorded for CAN {can_id}, not this station's CAN {st.can_id}"
    elif cam_m["outcome"] == "fail":
        case, reason = "wrong_station", f"the track's camera {serial} is not this station's D405 {st.camera_serial}: another station's view"
    elif cap_m["outcome"] == "fail":
        case, reason = "capture_contradicts_label", (f"the track names camera {serial} but its capture recorded {', '.join(captured)} "
                                                     f"({capture_source}): the label is not what was recorded")
    elif untraced:
        case, reason = "untraceable_rows", (f"{trace['rows'] - trace['q_traced']} of {trace['rows']} rows' q and "
                                            f"{trace['rows'] - trace['wall_traced']} rows' walls are not derivable from their own session "
                                            "(its encoder runs and the named camera's frame stamps): not this session's rows")
    elif st.camera_serial is None:
        case, reason = "missing", f"CAN {st.can_id} has no camera of record: no serial to hold the track to"
    elif can_id is None or serial is None:
        case, reason = "missing", "the track records no " + " and no ".join(
            n for n, v in (("CAN id", can_id), ("camera serial", serial)) if v is None) + ": missing evidence never passes"
    elif not labelled:
        case, reason = "label", f"the track names its camera {serial!r}, a label and not a physical serial: it cannot prove which camera saw the link"
    elif captured is None:
        case, reason = "no_capture", f"no recorded capture serial backs the track's camera {serial} ({capture_source}): a label alone never passes"
    else:
        case, reason = "station_serial", f"CAN {st.can_id}'s own D405 {st.camera_serial}, named by the track and recorded by its capture"
    return [*real_m, id_m, cam_m, cap_m, *trace_ms], {**found, "trace": trace, "case": case, "reason": reason}


def _with_identity(st: Station, track: Mapping[str, Any] | None, out: dict, *, rehearsal: bool = False) -> dict:
    """A camera judge's answer re-judged with the track's station identity measurements (additions only: the same keys, plus
    evidence `identity`). A track that is not this station's fails; missing identity keeps an otherwise passing answer short of pass."""
    checks, identity = camera_track_identity(st, track, rehearsal=rehearsal)
    if identity["rehearsal"]:
        out["evidence"]["mode"] = "twin rehearsal"  # never a real proof: the answer says so wherever it is shown
    if out["status"] == "not_run":
        out["evidence"]["identity"] = identity
        if identity["case"] in ("wrong_station", "capture_contradicts_label", "untraceable_rows", "twin_evidence"):  # another station's track fails whatever else it lacks
            return answer(checks, {**out["evidence"], "identity": identity})
        return out
    judged = answer([*out["measurements"], *checks], {**out["evidence"], "identity": identity})
    if identity["case"] in ("missing", "no_capture") and judged["status"] != "fail":
        # WHY not_run and not partial: with no CAN id or serial nothing says this track was taken on this station at all, so the gate
        # was not run here; a label (case `label`) at least names a camera, so it stays partial
        judged["status"] = "not_run"
    return judged


def judge_camera_sign(st: Station, track: Mapping[str, Any] | None, description_sign: int | None = None, *,
                      rehearsal: bool = False) -> dict:
    """S3 on the rack: the encoder reads and moves the way the camera sees the link move (the strip's angle tracks q: |gain| ~ 1 within
    projection, residual small). Against the description's sign only when a camera-to-description sign of record exists
    (`description_sign`); without one that measurement is not_run, so S3 is partial, never a pass. The track must be this station's
    (camera_track_identity); `rehearsal=True` admits a twin track (twin_s3_track) and labels the answer a twin rehearsal."""
    if description_sign is None:
        description_sign = st.camera_sign_of_record
    fit = camera_fit(st, track)
    sign = None if fit is None else (1 if fit["gain"] > 0 else -1)
    return _with_identity(st, track, answer([measurement("camera frames fitted", None if fit is None else fit["frames"], "1", low=10),
                   measurement("encoder tracks the camera: |gain|", None if fit is None else abs(fit["gain"]), "", low=0.8, high=1.05),
                   measurement("fit residual", None if fit is None else fit["residual_deg"], "deg", high=0.5),
                   measurement("sign == description", None if description_sign is None or sign is None else sign == description_sign,
                               outcome=None if description_sign is not None and sign is not None else "not_run")],
                  {"fit": fit, "camera_sign": sign, "track": (track or {}).get("session"),
                   **({"not_measured": "no camera-to-description sign of record (which way +q turns in this D405's image)"}
                      if description_sign is None else {})}), rehearsal=rehearsal)


def judge_camera_zero(st: Station, track: Mapping[str, Any] | None, *, rehearsal: bool = False) -> dict:
    """P3 on the rack: where the strip hangs plumb (the plate's vertical) in the encoder's frame, against the stored hanging zero."""
    if str((track or {}).get("reference", "")).startswith("none"):
        return _with_identity(st, track, not_run(
            "the camera track has no vertical reference (a single tag on the link): it proves tracking, not the hanging zero",
            track=(track or {}).get("session")), rehearsal=rehearsal)
    fit = camera_fit(st, track)
    offset = (None if fit is None or fit["plumb_q_deg"] is None
              else fit["plumb_q_deg"] - st.camera_plumb_offset_deg - math.degrees(st.bottom_rad))
    out = judge_hanging_zero(offset)
    out["evidence"].update(fit=fit, stored_hanging_zero_deg=round(math.degrees(st.bottom_rad), 4), track=(track or {}).get("session"),
                           plate_tilt_of_record_deg=st.camera_plumb_offset_deg,
                           reference="the plate tags 25 -> 26's perpendicular in the image (its plumbness is not surveyed)")
    return _with_identity(st, track, out, rehearsal=rehearsal)


def judge_crash_recovery(receipt: Mapping[str, Any] | None, crash_complete: bool | None, recover_complete: bool | None,
                         recover_started_s: float | None) -> dict:
    """P9 on the rack (p9_crash.py's receipt): the script crashed mid-motion (its session did not complete), the stock recovery ran
    (clear_faults), the board read stopped and fault-free after it, and the next session (the next preflight, which refuses a board that
    is not) completed. The guard-trip half is not injected on the rack: not_run, so P9 is partial at best."""
    receipt = dict(receipt or {})
    last = (receipt.get("after_recovery_q") or [{}])[-1]
    crashed = _utc(receipt.get("crash_utc"))
    recovered = _utc(receipt.get("recovered_utc"))
    after = recover_started_s is not None and recovered is not None and recover_started_s > recovered
    return answer([measurement("script crash: SIGKILL mid-motion, the session did not complete", crashed is not None and crash_complete is False),
                   measurement("recovery (clear_faults) completed", (receipt.get("recovery_act") or {}).get("returncode") == 0),
                   measurement("board stopped and fault-free after the recovery", bool(last) and last.get("mode") == 0 and last.get("fault") == 0),
                   measurement("next preflight: the next session completed, started after the recovery", bool(recover_complete) and after),
                   measurement("guard trip injected and recovered", None, outcome="not_run")],
                  {"crash_unit": receipt.get("crash_unit"), "crash_utc": receipt.get("crash_utc"), "after_crash": receipt.get("after_crash_q"),
                   "recovered_utc": receipt.get("recovered_utc"), "recover_session": receipt.get("recover_session"),
                   "not_measured": "guard trip: not injected on the rack (a deliberate guard trip is a reviewed plan of its own)"})


# WHY a reassembly stamp per station: S7 (and every isolated gate) is invalidated by a reassembly (gates.py rerun_after); the rack was
# rebuilt and power-cycled 2026-11-15 (bam_rack_twin bringup/frame_receipts: "every older frame and proven window of this board is void")
REASSEMBLED_UTC = {11: "2026-11-15T16:04:47Z", 15: "2026-11-15T16:05:04Z"}


def judge_thermal_run(st: Station, run: Mapping[str, Any] | None, model: Mapping[str, Any] | None, *, measured_utc: float | None) -> dict:
    """S7 on the rack from bam_rack_twin's `thermal` run (d-axis heating at standstill, the winding temperature from its copper resistance;
    no board on the rack has a motor thermistor): the winding's peak under the cap, the winding thermometer within 5 degC of the lumped
    thermal model fitted to it (its residual), and the run newer than the station's last reassembly."""
    run, model = dict(run or {}), dict(model or {})
    estimates = run.get("estimates") or []
    peak = max((float(e["winding_c"]) for e in estimates if e.get("winding_c") is not None), default=None)
    kept = (model.get("fits") or {}).get(str(model.get("kept_order"))) or {}
    rebuilt = _utc(REASSEMBLED_UTC.get(st.can_id))
    return answer([measurement("thermal run complete", run.get("reason") == "complete" and run.get("can_id") == st.can_id),
                   measurement("peak winding temperature (from R)", peak, "degC", high=st.winding_cap_c),
                   measurement("|winding thermometer - lumped model| (fit residual)", kept.get("residual_rms_c"), "degC", high=5.0),
                   measurement("measured after the last reassembly", None if measured_utc is None or rebuilt is None else measured_utc > rebuilt)],
                  {"peak_board_c": max((float(e["board_c"]) for e in estimates if e.get("board_c") is not None), default=None),
                   "currents_a": (run.get("args") or {}).get("currents"), "model_order": model.get("kept_order"),
                   "measured_utc": _iso(measured_utc), "reassembled_utc": REASSEMBLED_UTC.get(st.can_id), "cap_c": st.winding_cap_c,
                   "cap_source": st.sources.get("winding_ohm/winding_cap_c") or "agent default: class B 130 C less 10 C"})


def judge_faults(runs: Iterable[Mapping[str, Any]]) -> dict:
    """S5 / S9 / P10: robot_diagnostics stock.health.fault_codes over the runs' fault channels (hard faults 32-50, watchdog)."""
    from robot_diagnostics.data import Trajectory  # noqa: PLC0415  WHY lazy: the checks layer sits above sim2real
    from robot_diagnostics.stock.health import FaultCodesConfig, fault_codes  # noqa: PLC0415

    runs = [r for r in runs if r.get("fault") is not None and len(r["fault"])]
    trajectories = [Trajectory(t=np.asarray(r["t"], float), q_rad=np.asarray(r["q"], float), fault=np.asarray(r["fault"], float),
                               mode=np.asarray(r["mode"], float) if r.get("mode") is not None else None, run=str(r.get("name", "")))
                    for r in runs]
    if not trajectories:
        return answer([measurement("faults", None, "1", high=0)], {"reason": "no fault channel recorded"})
    result = fault_codes(FaultCodesConfig(), trajectories)
    value = result.value
    return answer([measurement("hard faults and watchdog timeouts", value, "1", high=0)],
                  {"check": "robot_diagnostics.stock.health.fault_codes", "verdict": result.verdict, "message": result.message,
                   "rows": int(sum(len(r["fault"]) for r in runs)), "runs": [str(r.get("name", "")) for r in runs][:12]})


def peak_tracking_error_deg(run: Mapping[str, Any]) -> float | None:
    error = np.abs(np.asarray(run["q_target"], float) - np.asarray(run["q"], float))
    error = error[np.isfinite(error)]
    return float(np.degrees(error.max())) if error.size else None


def peak_bus_voltage_v(runs: Iterable[Mapping[str, Any]]) -> float | None:
    values = [np.asarray(r["voltage"], float).ravel() for r in runs if r.get("voltage") is not None]
    values = np.concatenate(values) if values else np.array([])
    values = values[np.isfinite(values)]
    return float(values.max()) if values.size else None


def judge_tracking(st: Station, run: Mapping[str, Any] | None, max_deg: float | None = None) -> dict:
    """P4: peak tracking error <= max_tracking_error_deg, judged by robot_skills' CheckTrackingError leaf (on a robot: unknown fails)."""
    limit = st.max_tracking_error_deg if max_deg is None else max_deg
    peak = None if run is None else peak_tracking_error_deg(run)
    leaf = _leaf_judges("check_tracking_error", peak, limit)
    return answer([measurement("peak_tracking_error_deg", peak, "deg", high=limit),
                   measurement("CheckTrackingError", leaf)],
                  {"run": None if run is None else run.get("name"), "time_factor": None if run is None else run.get("time_factor")})


def judge_bus(st: Station, runs: Iterable[Mapping[str, Any]] | None, max_v: float | None = None, *, rungs_complete: bool | None = True,
              what: str = "speed ladder") -> dict:
    """P5 / R3: every rung completes and the peak bus voltage <= max_bus_voltage_v (robot_skills' CheckBusHealth leaf)."""
    runs = list(runs or ())
    limit = st.max_bus_voltage_v if max_v is None else max_v
    peak = peak_bus_voltage_v(runs) if runs else None
    leaf = _leaf_judges("check_bus_health", peak, limit)
    return answer([measurement("every rung completes", bool(runs) and bool(rungs_complete)),
                   measurement("peak_bus_voltage_v", peak, "V", high=limit), measurement("CheckBusHealth", leaf)],
                  {what: [{"name": r.get("name"), "time_factor": r.get("time_factor"), "reason": r.get("reason"),
                           "peak_v": peak_bus_voltage_v([r])} for r in runs]})


def installed_rack_units() -> dict[str, str]:
    """The same active installs the acceptance tree expands, including non-pendulum stations."""
    from robot_skills.tasks.acceptance.models import slotted_node

    children = slotted_node(RACK, "pendulum_rack").children
    return {child.slot: child.unit for child in children if child.slot and child.unit}


def _unit_matches(expected: str, actual: Any, full: str | None = None) -> bool:
    """An install's unit (moteus:<8 hex>) against what a board reported, by the credit rule (_credit_uuid): `full` is the station's full
    uuid of record, if any. A full answer is compared with it exactly; 8 hex decide only when one side has no more."""
    return _credit_uuid(expected, full, actual)


def _full_uuid_of_record(slot: str) -> str | None:
    """The full board uuid the slot's station records (the rack's four servo slots), else None (the roster's 8 hex are all we have)."""
    name = SLOTS.get(slot, slot)
    return station(name).board_uuid_full if name in STATION_BUILDERS and name not in SLOTS.values() else None


@dataclasses.dataclass(frozen=True)
class BoardTwinPin:
    """driver_moteus' board twin of the rack's installed boards (driver_moteus.installed_rack.InstalledRackElectronics), pinned:
    the driver_moteus commit it must be, its inputs (the rack record and installs.jsonl), the gates it is trusted with, and,
    when the pin is not yet on a public branch, why its rows are provisional (said in each row's evidence)."""
    driver_moteus_sha: str
    record: str
    installs: str
    # WHY S1 only (the coordinator, 2026-12-11): Codex cleared S1 on pin 4fd9b784; S2 stays "awaiting board twin" until he says
    gates: frozenset = frozenset({"S1"})
    provisional: str | None = None

    @classmethod
    def from_env(cls, name: str = "SIM2REAL_BOARD_TWIN") -> "BoardTwinPin | None":
        """A pin passed in for one run: $SIM2REAL_BOARD_TWIN = {"driver_moteus_sha", "record", "installs"[, "gates", "provisional"]}."""
        text = os.environ.get(name)
        if not text:
            return None
        doc = json.loads(text)
        return cls(str(doc["driver_moteus_sha"]), str(doc["record"]), str(doc["installs"]),
                   frozenset(doc.get("gates") or ("S1",)), doc.get("provisional"))


# WHY None, and never a pin here (the coordinator, 2026-12-11): a pin is passed in per run (BoardTwinPin.from_env) until Codex's
# driver is on a public branch; without one the four servo slots' board gates read BOARD_TWIN_PENDING.
BOARD_TWIN_PIN: BoardTwinPin | None = None
UUID_MISMATCH = "uuid_mismatch"  # this driver's own S1 fault on a slot's board twin ("<slot>.S1.uuid_mismatch"): another board's uuid


def installed_driver_moteus_sha() -> str | None:
    """The commit of the driver_moteus this interpreter imports (its checkout's HEAD), or None when not a clean git checkout."""
    import driver_moteus  # noqa: PLC0415

    folder = Path(driver_moteus.__file__).resolve().parent
    try:
        head = subprocess.run(["git", "-C", str(folder), "rev-parse", "HEAD"], capture_output=True, text=True, check=True).stdout.strip()
        dirty = subprocess.run(["git", "-C", str(folder), "status", "--porcelain", "--", "."], capture_output=True, text=True,
                               check=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return None
    return None if dirty else head


def board_twin_from_pin(pin: BoardTwinPin, faults: Iterable[str] = ()) -> Any:
    from driver_moteus.installed_rack import InstalledRackElectronics  # noqa: PLC0415

    return InstalledRackElectronics(Path(pin.record), Path(pin.installs), faults=tuple(faults))


@dataclasses.dataclass(frozen=True)
class FittedTwinPin:
    """Codex's fitted mechanical diagnostics (sim2real.hardware.rack_servo_diagnostics.run_fitted_gate) for the rack's servo slots,
    pinned per run through $SIM2REAL_FITTED_TWIN = {"sim2real_sha", "gates"[, "provisional"]}: the sim2real commit the running tree
    must contain, and the gates it is trusted with. Never a default in code (the module is not on a public branch yet)."""
    sim2real_sha: str
    gates: frozenset = frozenset({"S3", "S4"})
    provisional: str | None = None
    # S5's inputs (run_fitted_diagnostics): the rack record and installs.jsonl its six fitted stations are checked against
    record: str | None = None
    installs: str | None = None

    @classmethod
    def from_env(cls, name: str = "SIM2REAL_FITTED_TWIN") -> "FittedTwinPin | None":
        text = os.environ.get(name)
        if not text:
            return None
        doc = json.loads(text)
        return cls(str(doc["sim2real_sha"]), frozenset(doc.get("gates") or ("S3", "S4")), doc.get("provisional"),
                   doc.get("record"), doc.get("installs"))


# What a fitted answer can and cannot claim, put in its evidence (the coordinator, 2026-12-12)
FITTED_CAVEATS = {
    "S3": "the fitted twin agreeing with the recorded sign (calibration/2026-12-11-camera-directions.json), not a new physical measurement",
    "S4": "stops as frozen in station(): CAN 13's lower stop is CAD-only (the 344 deg arc), its upper (the bolt) measured",
    "S5": "driver_moteus' rack S5 excursion over all six installed stations' fitted twins on one simulated bus (the four servo slots' "
          "adopted November twins, the pendulums' twins of record); the board firmware is the board twin's, not a hardware measurement",
}
FITTED_CAVEATS["R2"] = ("homing is Codex's fitted S4 on the stops as frozen in station() (CAN 13's lower stop CAD-only, the sought upper "
                        "measured), then one cold bring-up of this lane's: powered up at the frozen rest with a hidden encoder offset, "
                        "homed by the deployment's plan, moved to the rest pose and held; the joint frame is checked against the "
                        "simulation's truth, not a camera")
FITTED_SOURCE = {"S5": "sim2real.hardware.rack_servo_diagnostics.run_fitted_diagnostics (Codex)",
                 "R2": "sim2real.hardware.rack_servo_diagnostics.run_fitted_gate S4 (Codex), then fitted_r2_runner's cold bring-up to READY"}
FITTED_CAVEATS["R3"] = ("each servo slot's plant is its adopted November twin (Codex's fitted build: station.twin_json, the board of "
                        "record and its power config at adoption), moved from its rest without homing on its family pendulum's tape "
                        "(amplitude clipped to 10 deg inside its unchanged 2026-11-15 board window and 10 deg short of its frozen stops); its bus rise is the pendulums' "
                        "bus model (+0.05 V/W braking, -0.016 V/W driving, fitted to the 11-30 CAN 11 sweep) on its own shaft power, "
                        "summed on one 24 V supply; the regen caps of record (servo.max_power_W) are carried, not re-applied")
FITTED_SOURCE["R3"] = "pendulum_acceptance.fitted_r3_motion on the fitted plant Codex's run_fitted_gate builds (sim2real 7b4d380's module)"
# R2 on the rack's servo slots (rack-r2-fitted, 2026-12-12): only the hardstop slots have a datum to home to. WHY the free slots stay
# not_run: their deployment home is empty (Zach 2026-11-29: "anything can be the home"), so "READY from cold" has no criterion until he
# sets one; scoring them pass would invent it.
R2_FITTED_SLOTS = ("shoulder_hardstop", "wrist_hardstop")
FREE_JOINT_R2 = "free joint: R2's READY needs Zach's criteria call on a datum-less home (open in his packet)"
READY_HOLD_S = 2.0  # the rest pose held this long before READY is read
READY_TOLERANCE_DEG = 1.0  # judge_ready's |joint - camera| bound, the pendulums' R2 criterion, for the frame and for the held pose
R2_COLD_OFFSET_RAD = 1.0  # the hidden encoder offset at power-up: the board's frame is unknown until it homes
JAM = "jam"  # "<slot>.S5.jam": that station clamped by simulated stops at its start, for every slot's S5 run (the jam is physical)
# R3 on all six installed stations (rack-r3-fitted, 2026-12-12): the four servo slots move on their fitted plants beside the pendulums.
# WHY no homing for any servo slot: R3 is the shared bus under motion, not READY (R2 is READY). Each slot plays its tape in the board's
# own frame from where it rests, as the rack runner's staircase / gravity steps do; the free slots have no datum to home to anyway.
FREE_JOINT_R3 = ("the free slots (and the hardstop slots) move from their rest in the board's own frame, without homing: R3 is the "
                 "shared bus under motion, not READY")
R3_STOP_MARGIN_RAD = math.radians(10.0)  # a hardstop slot's tape ends this far short of its frozen stop (never touches it)
R3_MOVED_FRACTION = 0.5  # a rung moved when the link's range is at least this fraction of its commanded range (a jam is ~0)
R3_SPIKE_OVER_V = 2.0  # "<slot>.R3": that slot's board puts a spike this far over max_bus_voltage_v on the shared bus (injected)
R3_SPIKE_SAMPLES = 3

# The pendulums' fitted models for S5's bus (their Station has no twin_json): the twins of record their Station.sources cite, and the
# time each was frozen (its board power config is the one it held then, as the servo slots' is at adoption)
PENDULUM_FITS = {
    "shoulder_pendulum": ("/home/bam/sim2real_agent/experiments/can11_1130/twins/can11/can11-k800a.json", "2026-12-02T20:14:42Z"),
    "wrist_pendulum": ("/archive/datasets/bam_rig/rack_2026-12-02/can15/twins/can15/can15-r10a.json", "2026-12-02T20:50:10Z"),
}


def sim2real_contains(sha: str) -> tuple[bool, str]:
    """(whether the sim2real tree this interpreter imports contains commit `sha` and is clean, what it is)."""
    folder = Path(__file__).resolve().parent
    try:
        head = subprocess.run(["git", "-C", str(folder), "rev-parse", "HEAD"], capture_output=True, text=True, check=True).stdout.strip()
        ancestor = subprocess.run(["git", "-C", str(folder), "merge-base", "--is-ancestor", sha, "HEAD"], capture_output=True).returncode == 0
        dirty = subprocess.run(["git", "-C", str(folder), "status", "--porcelain", "--untracked-files=no"], capture_output=True, text=True,
                               check=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return False, "not a git checkout"
    return ancestor and not dirty, f"HEAD {head}" + (" (dirty)" if dirty else "")


def fitted_gate_runner(pin: FittedTwinPin) -> Callable[..., Mapping[str, Any]]:
    from .rack_servo_diagnostics import run_fitted_gate  # noqa: PLC0415  (Codex's module, on the pinned tree only)

    return run_fitted_gate


def open_fitted_stations(stack: Any, record: Path, installs: Path, *, jammed_slot: str | None = None) -> dict:
    """Fresh fitted simulations ({slot: FittedStation}) of every installed slot on the rack (all six), each built from its station():
    the four servo slots as Codex's run_fitted_gate builds them (station.twin_json at its adopted rest and stops, the board of record,
    its power config at adoption), the two pendulums from their twins of record (PENDULUM_FITS) at their gravity bottom. `jammed_slot`:
    that station's stops clamp it at its start (+-0.1 mrad), as Codex's jam matrix does. `stack` (an ExitStack) owns them."""
    from datetime import datetime  # noqa: PLC0415

    from bam_rack_twin import pendulum_twin  # noqa: PLC0415  (the rack interpreter's, on the pinned tree only)
    from bam_rack_twin.stations import load_stations  # noqa: PLC0415
    from config.hardware import BY_JOINT  # noqa: PLC0415  (the deployment's own config)
    from config.homing import station_config  # noqa: PLC0415
    from driver_moteus.installed_rack import InstalledRackElectronics  # noqa: PLC0415
    from robot_msgs.control import HardwareInterface  # noqa: PLC0415

    from .mujoco import MujocoConfig  # noqa: PLC0415
    from .rack_servo_diagnostics import FittedStation  # noqa: PLC0415
    from .rack_slot_twins import SLOT_TWINS  # noqa: PLC0415

    boards = {board.can_id: board for board in load_stations(record)}
    roster = InstalledRackElectronics(record, installs).boards
    stations = {}
    for slot, unit in roster.items():
        st = station(SLOTS.get(slot, slot))
        if st.can_id != unit.can_id or unit.uuid is None or st.unit != f"moteus:{unit.uuid.split('-')[0]}":
            raise ValueError(f"{slot}: the installed board ({unit.can_id}, {unit.uuid}) is not station {st.deployment}'s ({st.unit})")
        board, installed = boards[st.can_id], BY_JOINT[slot]
        if slot in SLOT_TWINS:
            frozen = SLOT_TWINS[slot]
            fit_path, adopted, rest = Path(st.twin_json), frozen["adopted_utc"], frozen["rest_board_rad"]
            if hashlib.sha256(fit_path.read_bytes()).hexdigest() != frozen["twin_json_sha256"]:
                raise ValueError(f"{slot}: fitted model differs from its recorded digest")
            stops = tuple(frozen["stops_board_rad"]) if any(v is not None for v in st.stops_rad) else None
        else:
            fit, adopted = PENDULUM_FITS[slot]
            fit_path, rest, stops = Path(fit), st.bottom_rad, None
        power = pendulum_twin.board_power_config(st.can_id, at_s=datetime.fromisoformat(adopted).timestamp())
        _, parameters = pendulum_twin.twin_parameters(st.can_id, json.loads(fit_path.read_bytes()), board=board, bus_v=st.bus_supply_v,
                                                      power_config=power, rest_rad=rest, trajectory_limits="none")
        if slot == jammed_slot:
            stops = (rest - 1e-4, rest + 1e-4)
        config = MujocoConfig(initial_rad=rest, pid=board.output_pid(), cap_nm=installed.cap_nm, stops_rad=stops)
        hw = stack.enter_context(HardwareInterface.from_robot_description(None, config, config=station_config(slot), parameters=parameters))
        stations[slot] = FittedStation(hw.backend, st.can_id, st.unit, str(fit_path))
    return stations


def fitted_s5_runner(pin: FittedTwinPin) -> Callable[..., Mapping[str, Any]]:
    """S5 for one slot (run(slot, *, overvoltage, jammed_slot)) by Codex's run_fitted_diagnostics on fresh fitted simulations of all six
    installed stations (open_fitted_stations), checked against the pin's rack record and installs.jsonl."""
    import contextlib  # noqa: PLC0415

    from .rack_servo_diagnostics import run_fitted_diagnostics  # noqa: PLC0415  (Codex's module, on the pinned tree only)

    if not (pin.record and pin.installs):
        raise ValueError("S5 needs the rack record and installs.jsonl in the pin ($SIM2REAL_FITTED_TWIN record / installs)")
    record, installs = Path(pin.record), Path(pin.installs)

    def run(slot: str, *, overvoltage: bool = False, jammed_slot: str | None = None) -> Mapping[str, Any]:
        with contextlib.ExitStack() as stack:  # WHY fresh per run: the caller owns the simulations (run_fitted_diagnostics' contract)
            stations = open_fitted_stations(stack, record, installs, jammed_slot=jammed_slot)
            return run_fitted_diagnostics(slot, record, installs, stations, overvoltage=overvoltage, jammed_slot=jammed_slot)
    return run


def fitted_r2_runner(pin: FittedTwinPin) -> Callable[..., Mapping[str, Any]]:
    """run(slot, st, *, moved) -> one hardstop slot's R2 answer: Codex's fitted S4 homing (run_fitted_gate: five cold starts on the
    measured stop), then READY from cold on the same fitted plant (fitted_ready). `moved`: the sought stop moved 4 allocations (S4's
    fault, in both). Its status: every measurement's (answer); its record_uuid is the homing's, for the caller's credit."""
    from .rack_servo_diagnostics import run_fitted_gate  # noqa: PLC0415  (Codex's module, on the pinned tree only)

    def run(slot: str, st: "Station", *, moved: bool = False) -> Mapping[str, Any]:
        homing = dict(run_fitted_gate("S4", slot, st, fault="S4" if moved else None))
        if homing.get("status") == "not_run":
            return homing
        ready = fitted_ready(slot, st, moved=moved)
        rows = [dict(m, name=f"S4 homing: {m['name']}") for m in homing.get("measurements") or []] + ready["measurements"]
        home_ev = dict(homing.get("evidence") or {})
        return answer(rows, {"record_uuid": home_ev.get("record_uuid"), "homing": home_ev, "ready": ready["evidence"]})
    return run


def fitted_ready(slot: str, st: "Station", *, moved: bool = False) -> dict:
    """READY from cold on a hardstop slot's fitted plant, built as Codex's run_fitted_gate builds it (station.twin_json at its adopted
    rest, digest-checked; the board of record and its power config at adoption): powered up at the station's rest with a hidden encoder
    offset (R2_COLD_OFFSET_RAD), homed by the deployment's own plan (config.homing.home), moved to the rest pose and held READY_HOLD_S.
    READY = homed AND the joint frame agrees with the truth AND the link holds the rest pose, both within READY_TOLERANCE_DEG."""
    from datetime import datetime  # noqa: PLC0415

    from bam_rack_twin import pendulum_twin  # noqa: PLC0415  (the rack interpreter's, on the pinned tree only)
    from bam_rack_twin.stations import LIVE_RECORD_PATH, load_stations  # noqa: PLC0415
    from config.hardware import BY_JOINT  # noqa: PLC0415  (the deployment's own config)
    from config.homing import HOMING, home, station_config  # noqa: PLC0415
    from robot_msgs.control import HardwareInterface, JointCommandSequence, run_sequence  # noqa: PLC0415
    from robot_msgs.control.helpers import hold, move_to, step, wait  # noqa: PLC0415
    from robot_skills import homing_result  # noqa: PLC0415

    from .mujoco import MujocoConfig  # noqa: PLC0415
    from .rack_slot_twins import SLOT_TWINS  # noqa: PLC0415

    installed, frozen, plan = BY_JOINT[slot], SLOT_TWINS[slot], HOMING[slot]
    if plan is None or slot not in R2_FITTED_SLOTS:
        raise ValueError(f"{slot}: no hardstop homing plan")
    fit = Path(st.twin_json).read_bytes()
    if hashlib.sha256(fit).hexdigest() != frozen["twin_json_sha256"]:
        raise ValueError(f"{slot}: fitted model differs from its recorded digest")
    board = next(b for b in load_stations(LIVE_RECORD_PATH) if b.can_id == st.can_id)
    power = pendulum_twin.board_power_config(board.can_id, at_s=datetime.fromisoformat(frozen["adopted_utc"]).timestamp())
    label, parameters = pendulum_twin.twin_parameters(board.can_id, json.loads(fit), board=board, bus_v=st.bus_supply_v,
                                                      power_config=power, rest_rad=frozen["rest_board_rad"], trajectory_limits="none")
    sign, offset = installed.board_sign, R2_COLD_OFFSET_RAD
    # The truth's board frame as run_fitted_gate's homing has it: board = sign x joint + the hidden offset; the sought stop moved as
    # its S4 fault moves it
    board_side = int(plan.parameters["seek"][slot] * sign)
    stops = sorted(sign * value + offset for value in st.stops_rad)
    if moved:
        stops[int(board_side > 0)] += board_side * 4 * st.stop_allocation_mrad / 1000.0
    start = sign * st.rest_rad + offset
    ready_plan = JointCommandSequence(name=f"{slot}: READY (the rest pose, held)", steps=[step(
        "go to READY and hold it", move_to(slot, st.rest_rad, plan.parameters["seek_speed_rad_s"], installed.cap_nm),
        hold(slot, installed.cap_nm), wait(READY_HOLD_S))])
    backend = MujocoConfig(initial_rad=start, stops_rad=tuple(stops), pid=board.output_pid(), cap_nm=installed.cap_nm)
    with HardwareInterface.from_robot_description(None, backend, config=station_config(slot), parameters=parameters) as hw:
        homing = run_sequence(hw, home(slot))
        homed = bool(homing_result(homing.result).homed) and homing.status == "done"
        ready = run_sequence(hw, ready_plan) if homed else None
        final = hw.read()
    joint, truth = float(final.position[0]), sign * (float(final.truth.position[0]) - offset)
    frame = abs(math.degrees(joint - truth)) if homed else None
    held = abs(math.degrees(truth - st.rest_rad)) if ready is not None and ready.status == "done" else None
    rows = [measurement("bring-up from cold: homed by the deployment's plan", homed),
            measurement("READY: moved to the rest pose and held", None if ready is None else ready.status == "done"),
            measurement("|joint - truth| after bring-up", frame, "deg", high=READY_TOLERANCE_DEG),
            measurement(f"|link - rest pose| after a {READY_HOLD_S:g} s hold", held, "deg", high=READY_TOLERANCE_DEG)]
    return answer(rows, {"start_board_rad": start, "hidden_offset_rad": offset, "stops_board_rad": stops, "moved_stop": moved,
                         "rest_rad": st.rest_rad, "joint_rad": joint, "truth_joint_rad": truth, "homing_status": homing.status,
                         "ready_status": None if ready is None else ready.status, "loaded_model": label, "model_source": st.twin_json,
                         "fit_sha256": frozen["twin_json_sha256"], "cap_nm": installed.cap_nm, "hold_s": READY_HOLD_S})


def regen_rise_v(power_w: Any) -> Any:
    """One station's contribution to the bus over its supply at shaft power `power_w` (W; < 0 is braking, the regen).
    WHY this model: TwinStation.run's, which R3 already uses for the pendulums (the agent's fit to the 11-30 real sweep: +2.5 V at ~51 W
    braking, -2 V at ~122 W drive); the servo slots get the same, on their own fitted shaft power."""
    power = np.asarray(power_w, dtype=float)
    return 0.05 * np.maximum(0.0, -power) - 0.016 * np.maximum(0.0, power)


def shared_bus(runs: Mapping[str, Mapping[str, Any]], supply_v: float) -> dict:
    """One rung's shared bus: {"t", "voltage", "station_peak_v", "peak_from"}. The supply plus every station's own rise (its voltage
    trace less the supply), each on the union of every station's sample times (linear between its samples, 0 outside its run: at rest).
    `peak_from`: the station with the largest rise at the shared peak."""
    traces = {slot: (np.asarray(run["t"], dtype=float), np.asarray(run["voltage"], dtype=float)) for slot, run in runs.items()}
    times = np.unique(np.concatenate([t for t, _ in traces.values()]))
    rises = {slot: np.interp(times, t, v - supply_v, left=0.0, right=0.0) for slot, (t, v) in traces.items()}
    voltage = supply_v + sum(rises.values())
    at = int(np.argmax(voltage))
    return {"t": times, "voltage": voltage, "station_peak_v": {slot: float(np.max(v)) for slot, (_, v) in traces.items()},
            "peak_from": max(rises, key=lambda slot: rises[slot][at])}


def r3_tape(slot: str, st: "Station") -> dict:
    """A servo slot's R3 tape in its BOARD frame: its family pendulum's 1.0x tape (CAN 11 for the shoulder, CAN 15 for the wrist: the
    same leg, so the rungs run side by side), from its rest toward the side with more room, the amplitude clipped to its board window
    (config.hardware board_window_rad, the 2026-11-15 commanded envelope) and R3_STOP_MARGIN_RAD short of its frozen stops."""
    from config.hardware import BY_JOINT  # noqa: PLC0415  (the deployment's own config)

    from .rack_slot_twins import SLOT_TWINS  # noqa: PLC0415

    frozen, installed = SLOT_TWINS[slot], BY_JOINT[slot]
    family = station(SLOTS[f"{installed.family}_pendulum"])
    rest = float(frozen["rest_board_rad"])
    window = tuple(float(v) for v in installed.board_window_rad)
    # WHY a margin inside the window (the coordinator, 2026-12-12): the 2026-11-15 window is the travel these boards were commanded over
    # on this install and never widens; the first run's free slots crossed it at 1.0x (wrist_free -3.358 against -3.33 rad), so every
    # tape stops R3_STOP_MARGIN_RAD inside it, as the hardstop slots stop short of their stops
    low, high = window[0] + R3_STOP_MARGIN_RAD, window[1] - R3_STOP_MARGIN_RAD
    stops = list(frozen["stops_board_rad"])
    if stops[0] is not None:
        low = max(low, stops[0] + R3_STOP_MARGIN_RAD)
    if stops[1] is not None:
        high = min(high, stops[1] - R3_STOP_MARGIN_RAD)
    up, down = high - rest, rest - low
    direction = 1.0 if up > down else -1.0  # WHY toward the room: a tie goes negative, as both pendulum tapes do
    amplitude = min(abs(family.tape_rad), max(up, down))
    if not amplitude > 0.0:
        raise ValueError(f"{slot}: no room to move inside its travel ({low:.3f}, {high:.3f}) board rad from rest {rest:.3f}")
    return {"amplitude_board_rad": direction * amplitude, "leg_s": family.tape_leg_s, "rest_board_rad": rest,
            "travel_board_rad": [low, high], "stops_board_rad": stops, "family_pendulum": family.deployment,
            "board_window_rad": list(window)}


def fitted_r3_motion(slot: str, st: "Station", record: Path, installs: Path, *, jammed: bool = False) -> dict:
    """R3's motion of one servo slot on its fitted plant, built as Codex's run_fitted_gate builds it (station.twin_json at its adopted
    rest and stops, digest-checked; the rack record's board and its power config at adoption; the installed cap), never homed: every
    rung of SPEEDS plays r3_tape at leg / speed after a 0.5 s hold, in the board's frame from its rest, the board's own gains.
    Returns an answer plus "runs" (one per rung: t from the tape's start, q / q_target in the joint reading, the link's board angle,
    and "voltage": the supply plus this station's regen_rise_v). `jammed`: the plant clamped at its rest (+-0.1 mrad), the S5 jam."""
    from datetime import datetime  # noqa: PLC0415

    from bam_rack_twin import pendulum_twin  # noqa: PLC0415  (the rack interpreter's, on the pinned tree only)
    from bam_rack_twin.stations import load_stations  # noqa: PLC0415
    from config.hardware import BY_JOINT  # noqa: PLC0415  (the deployment's own config)
    from config.homing import station_config  # noqa: PLC0415
    from driver_moteus.installed_rack import InstalledRackElectronics  # noqa: PLC0415
    from robot_msgs.control import HardwareInterface, ServoCommand  # noqa: PLC0415
    from robot_msgs.std import Header  # noqa: PLC0415

    from .mujoco import MujocoConfig  # noqa: PLC0415
    from .rack_slot_twins import SLOT_TWINS  # noqa: PLC0415

    unit = InstalledRackElectronics(record, installs).boards[slot]
    if unit.can_id != st.can_id or unit.uuid is None:
        raise ValueError(f"{slot}: the installed board ({unit.can_id}, {unit.uuid}) is not station {st.deployment}'s (CAN {st.can_id})")
    frozen, installed = SLOT_TWINS[slot], BY_JOINT[slot]
    fit = Path(st.twin_json).read_bytes()
    if hashlib.sha256(fit).hexdigest() != frozen["twin_json_sha256"]:
        raise ValueError(f"{slot}: fitted model differs from its recorded digest")
    board = {b.can_id: b for b in load_stations(record)}[st.can_id]
    power = pendulum_twin.board_power_config(st.can_id, at_s=datetime.fromisoformat(frozen["adopted_utc"]).timestamp())
    label, parameters = pendulum_twin.twin_parameters(st.can_id, json.loads(fit), board=board, bus_v=st.bus_supply_v, power_config=power,
                                                      rest_rad=frozen["rest_board_rad"], trajectory_limits="none")
    plan = r3_tape(slot, st)
    rest, stops = plan["rest_board_rad"], plan["stops_board_rad"]
    plant_stops = (rest - 1e-4, rest + 1e-4) if jammed else (tuple(stops) if any(v is not None for v in stops) else None)
    config = MujocoConfig(initial_rad=rest, pid=board.output_pid(), cap_nm=installed.cap_nm, stops_rad=plant_stops)
    runs, tracking = [], []
    with HardwareInterface.from_robot_description(None, config, config=station_config(slot), parameters=parameters) as hw:
        names, period = hw.joint_names, float(hw.period_s)
        first = hw.read()
        q0, board0 = float(first.position[0]), float(first.truth.position[0])
        # the command's frame: the joint reading turns as board_sign x board (station_config's JointTable); checked, never assumed
        frame = installed.board_sign
        clock = 0.0

        def send(q: float, qd: float) -> None:
            nonlocal clock
            hw.write(ServoCommand(name=names, position=[q], velocity=[qd], feedforward_effort=[0.0], header=Header(stamp=clock)))
            clock += period

        for speed in SPEEDS:
            for _ in range(int(round(0.5 / period))):  # the prelude: hold where it rests (the runner's tape prelude)
                send(q0, 0.0)
            target = raised_cosine(frame * plan["amplitude_board_rad"], plan["leg_s"] / speed)
            n = int(round((target.duration_s + 0.3) / period))  # type: ignore[attr-defined]
            rows = {k: np.empty(n) for k in ("t", "q_target", "q", "q_board", "tau", "qd", "voltage")}
            for i in range(n):
                local = i * period
                q_c, qd_c, _ = target(local)
                send(q0 + q_c, qd_c)
                state = hw.read()
                rows["t"][i], rows["q_target"][i] = local, q0 + target(local + period)[0]
                rows["q"][i], rows["q_board"][i] = float(state.position[0]), float(state.truth.position[0])
                rows["tau"][i], rows["qd"][i] = float(state.effort[0]), float(state.velocity[0])
            rows["voltage"] = st.bus_supply_v + regen_rise_v(rows["tau"] * rows["qd"])
            finite = all(np.all(np.isfinite(v)) for v in rows.values())
            runs.append({"name": f"{slot} R3 {speed:g}x", "time_factor": speed, "reason": "complete" if finite else "nonfinite", **rows})
            tracking.append(float(np.max(np.abs(rows["q"] - rows["q_target"]))))
    span = [float(min(np.min(r["q_board"]) for r in runs)), float(max(np.max(r["q_board"]) for r in runs))]
    clearance = None if not any(v is not None for v in stops) else math.degrees(min(
        span[0] - stops[0] if stops[0] is not None else math.inf, stops[1] - span[1] if stops[1] is not None else math.inf))
    rows = [measurement("every rung played on the fitted plant", all(r["reason"] == "complete" for r in runs)),
            measurement("the link moved toward its planned side", bool(np.sign(np.mean(runs[-1]["q_board"]) - board0)
                                                                         == np.sign(plan["amplitude_board_rad"])) or jammed)]
    if clearance is not None:
        rows.append(measurement("never reached its frozen stops", clearance > 0.0))
    # measured on the plant, per rung, against the unchanged 2026-11-15 window: an overshoot is reported, never hidden
    window = plan["board_window_rad"]
    outside = [max(0.0, window[0] - float(np.min(r["q_board"])), float(np.max(r["q_board"])) - window[1]) for r in runs]
    rows += [measurement(f"{r['time_factor']:g}x: inside its 2026-11-15 commanded window (overshoot)", math.degrees(o), "deg", high=0.0)
             for r, o in zip(runs, outside)]
    cap_w = float(power.get("servo.max_power_W", math.nan))
    return answer(rows, {
        "record_uuid": unit.uuid, "loaded_model": label, "model_source": st.twin_json, "fit_sha256": frozen["twin_json_sha256"],
        "homing": FREE_JOINT_R3, "plan": plan, "jammed": jammed, "plant_stops_board_rad": list(plant_stops) if plant_stops else None,
        "start_board_rad": board0, "start_joint_reading_rad": q0, "board_sign": frame, "board_span_rad": span,
        "stop_clearance_deg": clearance, "window_overshoot_deg": [math.degrees(o) for o in outside], "cap_nm": installed.cap_nm, "board_pid_rev": [board.output_pid().kp, board.output_pid().kd],
        "peak_tracking_error_deg": [math.degrees(e) for e in tracking],
        "regen_cap_of_record": {"servo.max_power_W": cap_w if math.isfinite(cap_w) else "nan",
                                "source": power.get("source"),
                                "note": ("carried, not re-applied: the fitted drive limits its own power" if math.isfinite(cap_w) else
                                         "nan on record: the board's own ceiling (unknown here); nothing clips this board's regen")}},
    ) | {"runs": runs}


def fitted_r3_runner(pin: FittedTwinPin) -> Callable[..., Mapping[str, Any]]:
    """run(slot, st, *, jammed) -> fitted_r3_motion on the pin's rack record and installs.jsonl (the roster the board is read back from)."""
    if not (pin.record and pin.installs):
        raise ValueError("R3 needs the rack record and installs.jsonl in the pin ($SIM2REAL_FITTED_TWIN record / installs)")
    record, installs = Path(pin.record), Path(pin.installs)

    def run(slot: str, st: "Station", *, jammed: bool = False) -> Mapping[str, Any]:
        return fitted_r3_motion(slot, st, record, installs, jammed=jammed)
    return run


@dataclasses.dataclass(frozen=True)
class ReplayTwinPin:
    """S6 on the rack's servo slots by the fixture-free encoder replay (sim2real.hardware.rack_servo_replay: the CAN 16 bench rotor's
    procedure, sha256-verified at use, on the current install's recorded plays), per run through
    $SIM2REAL_REPLAY_TWIN = {"seeds": [...][, "gates": ["S6"], "provisional": "..."]}. Never a default in code: the procedure lives in
    the archive, not on a public branch, so every answer is provisional."""
    seeds: tuple[int, ...]
    gates: frozenset = frozenset({"S6"})
    provisional: str | None = None

    @classmethod
    def from_env(cls, name: str = "SIM2REAL_REPLAY_TWIN") -> "ReplayTwinPin | None":
        text = os.environ.get(name)
        if not text:
            return None
        doc = json.loads(text)
        seeds = tuple(int(s) for s in doc.get("seeds") or ())
        if not seeds:
            raise ValueError(f"${name}: no seeds (a replay over zero seeds would pass vacuously)")
        return cls(seeds, frozenset(doc.get("gates") or ("S6",)), doc.get("provisional"))


REPLAY_SOURCE = "sim2real.hardware.rack_servo_replay.unit_s6 (the CAN 16 bench rotor's encoder-replay procedure on recorded plays)"


def replay_s6_runner(pin: ReplayTwinPin) -> Callable[..., Mapping[str, Any]]:
    """run(slot, st, *, friction_scale) -> rack_servo_replay.unit_s6's facts for every pinned seed: the slot's own station `st`, the
    repeat groups recorded after its twin's adoption (rack_slot_twins' adopted_utc, the time station() was frozen from)."""
    from . import rack_servo_replay  # noqa: PLC0415
    from .rack_slot_twins import SLOT_TWINS  # noqa: PLC0415

    def run(slot: str, st: "Station", *, friction_scale: float = 1.0) -> Mapping[str, Any]:
        # WHY the frozen board-frame stops: the encoder is the board frame, and CAN 13's joint frame has an origin
        return rack_servo_replay.unit_s6(st, pin.seeds, friction_scale=friction_scale, adopted_utc=_utc(SLOT_TWINS[slot]["adopted_utc"]),
                                         stops_board_rad=SLOT_TWINS[slot]["stops_board_rad"])
    return run


def judge_replay_s6(slot: str, st: "Station", roster_unit: str, raw: Mapping[str, Any], pin: ReplayTwinPin) -> dict:
    """S6 for one servo slot from the replay's per-seed facts: T1 / T2 per seed through servo_gates.evaluate (every seed counts: one
    seed's fail fails S6, never the best seed's pass), T5 / T6 not_run with their reasons (no fixture credit), credited only when the
    station's unit is the roster's. Without a seed scored (no data, no repeat group after the adoption) it reads not_run with why."""
    from .rack_servo_replay import T5_NOT_RUN, T6_NOT_RUN  # noqa: PLC0415

    provisional = {"provisional": pin.provisional} if pin.provisional else {}
    keep = ("procedure", "plays", "excluded", "repeat_groups", "repeat_groups_before_adoption", "adopted_utc", "rounds", "limits",
            "drive", "twin_json", "took_s")
    evidence: dict[str, Any] = {"source": REPLAY_SOURCE, "roster_unit": roster_unit, "unit": st.unit, "seeds": list(pin.seeds),
                                "friction_scale": raw.get("friction_scale", 1.0), "T5": T5_NOT_RUN, "T6": T6_NOT_RUN,
                                "fixture_credit": False, **{k: raw[k] for k in keep if k in raw}, **provisional}
    seeds = list(raw.get("per_seed") or [])
    if not seeds:
        return {"status": "not_run", "evidence": {**evidence, "reason": raw.get("reason") or "the replay scored no seed"}, "measurements": []}
    measurements = [measurement(f"{slot}: station unit == deployment-db roster", _credit_uuid(roster_unit, st.board_uuid_full, st.unit))]
    rows = []
    for row in seeds:
        facts = row["facts"]
        gates = judge_servo_gates(facts, ("T1", "T2", "T5", "T6"), st.stop_allocation_mrad, not_run={"T5": T5_NOT_RUN, "T6": T6_NOT_RUN})
        named = {m["name"].split()[0]: m for m in gates["measurements"]}
        for gid in ("T1", "T2"):
            m = named[gid]
            measurements.append({**m, "name": f"seed {row['seed']}: {m['name']}"})
        floor = facts.get("floor") or {}
        rows.append({"seed": row["seed"], **{gid: named[gid]["outcome"] for gid in ("T1", "T2", "T5", "T6")},
                     "floor_mrad": floor.get("mrad"), "repeats": floor.get("repeats"), "groups": floor.get("groups"),
                     "twin_mrad": facts.get("twin_mrad"), "ratio": row.get("ratio"), "class_ratio": facts.get("class_ratio"),
                     "friction_x4_ratio": row.get("friction_x4_ratio"), "training": row.get("training"),
                     "training_rms_mrad": row.get("training_rms_mrad"), "twin": row.get("twin"), "T2_detail": gates["evidence"]["T2"]["detail"]})
        last = gates
    for gid in ("T5", "T6"):  # the same for every seed: once
        m = next(x for x in last["measurements"] if x["name"].startswith(gid))
        measurements.append(m)
    out = answer(measurements, {**evidence, "per_seed": rows})
    return out


def _credit_uuid(roster_unit: str, full: str | None, uuid: Any) -> bool:
    """Whether a reported uuid (a delegate's evidence["record_uuid"], or the real rack's observed unit) is the slot's board.

    WHY never a prefix rescue (the coordinator's bug report, 2026-12-12: 3beb3655-...-013b3 was credited against ...-013b2): a full uuid
    is compared with the station's full uuid of record, exactly; the roster's 8 hex decide only when one side carries no more than 8 hex,
    and then exactly. A roster whose 8 hex differ from the station's full uuid is a conflict: never credit. One rule for the board twin,
    the fitted delegates and the real rack's coverage (_unit_matches)."""
    roster = str(roster_unit or "").removeprefix("moteus:").lower()
    text = str(uuid or "").strip().removeprefix("moteus:").lower()
    if not text or not roster:
        return False
    if full is not None and full.lower()[:8] != roster:
        return False
    if text == roster:
        return True
    hexes = text.replace("-", "")
    if len(hexes) <= 8:
        return False
    if full is not None:
        return text == full.lower()
    return (str(roster_unit).startswith("moteus:") and len(roster) == 8 and len(hexes) == 32
            and all(char in "0123456789abcdef" for char in hexes) and hexes[:8] == roster)


def judge_board_twin(slot: str, roster_unit: str, board: Mapping[str, Any], pin: BoardTwinPin | None = None,
                     full: str | None = None) -> dict:
    """A board twin's answer for one of the rack's slots, credited only to the board the roster installs there.

    Its status is carried unchanged (S2's unmeasured fields keep it partial) when its evidence["record_uuid"] is the roster's unit
    (deployment-db's installs for `slot`); a different uuid, or none, fails. Its not_run passes through as not_run."""
    source = {"source": "driver_moteus board twin (InstalledRackElectronics)", "roster_unit": roster_unit,
              **({"driver_moteus": pin.driver_moteus_sha} if pin else {}),
              **({"provisional": pin.provisional} if pin and pin.provisional else {})}
    evidence = {**dict(board.get("evidence") or {}), **source}
    measurements = list(board.get("measurements") or [])
    if board.get("status") == "not_run":
        return {"status": "not_run", "evidence": evidence, "measurements": measurements}
    uuid = evidence.get("record_uuid")
    matches = _credit_uuid(roster_unit, full, uuid)  # `full`: the station's full uuid of record (a full answer is compared in full)
    measurements.append(measurement(f"{slot}: board uuid == deployment-db roster", matches if uuid else None))
    status = board.get("status") if matches and board.get("status") in ("pass", "partial", "fail") else "fail"
    return {"status": status, "evidence": evidence, "measurements": measurements}


def judge_fitted(slot: str, gate: str, st: "Station", roster_unit: str, answer_: Mapping[str, Any], pin: FittedTwinPin) -> dict:
    """A fitted diagnostics answer for one servo slot, credited only to the roster's board (full uuid or its 8 hex); its status is carried
    unchanged (not_run and partial included), another uuid or none fails. Provisional, with the pin and the caveats in the evidence."""
    evidence = {**dict(answer_.get("evidence") or {}),
                "source": FITTED_SOURCE.get(gate, "sim2real.hardware.rack_servo_diagnostics.run_fitted_gate (Codex)"),
                "sim2real": pin.sim2real_sha, "roster_unit": roster_unit, "caveats": FITTED_CAVEATS.get(gate, ""),
                **({"record": pin.record, "installs": pin.installs} if gate == "S5" else {}),
                **({"provisional": pin.provisional} if pin.provisional else {})}
    measurements = list(answer_.get("measurements") or [])
    if answer_.get("status") == "not_run":
        return {"status": "not_run", "evidence": evidence, "measurements": measurements}
    uuid = evidence.get("record_uuid")
    measurements.append(measurement(f"{slot}: board uuid == deployment-db roster", _credit_uuid(roster_unit, st.board_uuid_full, uuid)
                                    if uuid else None))
    ok = measurements[-1]["outcome"] == "pass" and answer_.get("status") in ("pass", "partial", "fail")
    return {"status": answer_.get("status") if ok else "fail", "evidence": evidence, "measurements": measurements}


def _rack_coverage(expected_units, observed_units, slots, without_twin=None):
    """`without_twin` {slot: reason}: slots the twin has no station for (twin only); their checks read not_run with that reason.
    Each observed unit is matched by the credit rule against the slot's station full uuid of record (_full_uuid_of_record)."""
    without_twin = dict(without_twin or {})
    measurements = [measurement("installed rack roster known", bool(expected_units))]
    evidence = {}
    for slot, expected in expected_units.items():
        matches = _unit_matches(expected, observed_units.get(slot), _full_uuid_of_record(slot))
        if slot in without_twin:
            measurements.append(measurement(f"{slot}: measured installed unit", None, outcome="not_run"))
            evidence[slot] = {"expected_unit": expected, "observed_unit": None, "has_evidence": False, "reason": without_twin[slot]}
            continue
        actual = observed_units.get(slot)
        measurements.append(measurement(f"{slot}: measured installed unit", matches and slot in slots))
        evidence[slot] = {"expected_unit": expected, "observed_unit": actual, "has_evidence": slot in slots}
    return measurements, evidence


def judge_rack_ready(answers_by_slot, *, expected_units, observed_units, without_twin=None):
    """R2. `without_twin` {slot: reason} is the twin's list of installed stations it has no station for: each reads not_run with
    its reason (so R2 is at best partial), never pass and never dropped. The real rack passes none: a missing station fails closed."""
    without_twin = dict(without_twin or {})
    checks, slots = _rack_coverage(expected_units, observed_units, answers_by_slot, without_twin)
    for slot in expected_units:
        if slot in without_twin:
            slots[slot].update(status="not_run", evidence={})
            checks.append(measurement(f"{slot}: cold READY measured", None, outcome="not_run"))
            continue
        result = answers_by_slot.get(slot) or {}
        slots[slot].update(status=result.get("status", "not_run"), evidence=result.get("evidence", {}))
        checks.extend(dict(m, name=f"{slot}: {m['name']}") for m in result.get("measurements", []))
        checks.append(measurement(f"{slot}: cold READY measured", result.get("status") == "pass" and bool(result.get("measurements"))))
    return answer(checks, {"slots": slots, "missing_slots": sorted(set(expected_units) - answers_by_slot.keys())})


def _voltage_interval(run):
    times = np.asarray(run.get("wall", run.get("t", [])), dtype=float)
    voltage = np.asarray(run.get("voltage", []), dtype=float)
    if (times.ndim != 1 or len(times) < 2 or times.shape != voltage.shape or not np.all(np.isfinite(times))
            or not np.all(np.isfinite(voltage)) or not np.all(np.diff(times) > 0)):
        return None
    return times, np.ones(len(times) - 1, dtype=bool)


def _moving_intervals(run):
    """Sample intervals in the common clock where the encoder moved during the command."""
    times = np.asarray(run.get("wall", run.get("t", [])), dtype=float)
    position = np.asarray(run.get("q", []), dtype=float)
    if (times.ndim != 1 or len(times) < 2 or position.shape != times.shape
            or not all(np.all(np.isfinite(a)) for a in (times, position)) or not np.all(np.diff(times) > 0)):
        return None
    moving = np.diff(position) != 0
    if run.get("q_target") is not None:
        target = np.asarray(run["q_target"], dtype=float)
        if target.shape != times.shape or not np.all(np.isfinite(target)):
            return None
        moving &= np.diff(target) != 0
    return times, moving


def _overlapping_motion(intervals, voltage_windows=()):
    if not intervals or any(item is None for item in [*intervals, *voltage_windows]):
        return False
    knots = np.unique(np.concatenate([times for times, _ in intervals]))
    midpoints = knots[:-1] + np.diff(knots) / 2
    shared = np.ones(len(midpoints), dtype=bool)
    for times, moving in intervals:
        index = np.searchsorted(times, midpoints, side="right") - 1
        shared &= (index >= 0) & (index < len(moving)) & moving[np.clip(index, 0, len(moving) - 1)]
    if not np.any(shared):
        return False
    # The voltage trace must cover the shared motion, including its ends, where braking can peak.
    return all(times[0] <= knots[:-1][shared].min() and times[-1] >= knots[1:][shared].max() for times, _ in voltage_windows)


def judge_shared_bus(st, runs_by_slot, *, expected_units, observed_units, max_v=None, shared_runs=None, without_twin=None):
    """R3 needs completed, concurrently moving traces of every installed unit for each recorded rung.

    `without_twin` {slot: reason} (the twin only): installed stations the twin has no station for. Their checks read not_run with
    the reason; each rung's shared-motion checks judge the twinned stations and read not_run when those pass (the whole installed
    cohort is unmeasured, so never a pass) and fail when they fail. The real rack passes none: a missing station fails closed."""
    without_twin = dict(without_twin or {})
    checks, slots = _rack_coverage(expected_units, observed_units, {s for s, runs in runs_by_slot.items() if runs}, without_twin)
    traces = {slot: list(runs_by_slot.get(slot) or []) for slot in expected_units if slot not in without_twin}
    for slot in expected_units:
        if slot in without_twin:
            checks.append(measurement(f"{slot}: every rung complete", None, outcome="not_run"))
    for slot, runs in traces.items():
        complete = tuple(r.get("time_factor") for r in runs) == SPEEDS and all(r.get("reason") == "complete" for r in runs)
        checks.append(measurement(f"{slot}: every rung complete", complete))
        slots[slot]["rungs"] = [{"name": r.get("name"), "reason": r.get("reason"), "time_factor": r.get("time_factor")} for r in runs]
    if shared_runs is not None:
        shared_runs = list(shared_runs)
    for idx, speed in enumerate(SPEEDS):
        rung = [group[idx] for group in traces.values() if idx < len(group)]
        matched = bool(traces) and len(rung) == len(traces) and all(r.get("time_factor") == speed for r in rung)
        motion = [_moving_intervals(r) for r in rung]

        def shared_check(name, ok):
            # WHY not_run and not pass (rack-s3-r2, 2026-12-11): the twinned stations moving together says nothing of the stations
            # without a twin; a failure among the twinned ones is still a fail
            return measurement(name, bool(ok), outcome="not_run" if without_twin and ok else None)
        checks.append(shared_check(f"{speed:g}x: all installed stations moving together", matched and _overlapping_motion(motion)))
        if shared_runs is None:
            voltage_windows = [_voltage_interval(r) for r in rung]
        else:
            bus = shared_runs[idx] if idx < len(shared_runs) else {}
            voltage_windows = [_voltage_interval(bus) if bus.get("time_factor") == speed else None]
        checks.append(shared_check(f"{speed:g}x: bus voltage measured during shared motion",
                                   matched and _overlapping_motion(motion, voltage_windows)))
    runs = [r for group in traces.values() for r in group]
    if shared_runs is not None:
        # Retain each station's own peak as well as the shared-supply trace.
        checks.append(measurement("shared voltage recorded for each rung", len(shared_runs) == len(SPEEDS)
                                  and all(peak_bus_voltage_v([r]) is not None for r in shared_runs)))
        runs.extend(shared_runs)
    voltage = judge_bus(st, runs, max_v, rungs_complete=bool(runs) and all(r.get("reason") == "complete" for r in runs), what="shared bus")
    return answer(checks + voltage["measurements"], {**voltage["evidence"], "slots": slots,
                  "missing_slots": sorted({*(slot for slot, group in traces.items() if not group), *without_twin})})


def judge_servo_gates(facts: Mapping[str, Any], wanted: Iterable[str], allocation_mrad: float | None, *,
                      not_run: Mapping[str, str] | None = None) -> dict:
    """S6 (T1 T2 T5 T6) / P6 (T2): sim2real.metrics.servo_gates.evaluate on the facts; every wanted gate must pass.

    `not_run`: {gate id: why} for gates the caller knows nothing here can measure (the rack servo slots' T5 / T6): such a gate reads
    not_run with that reason, but only when the evaluator did not score it; a gate the evaluator scored keeps its pass or fail."""
    from ..cards.servo_gates import SERVO  # noqa: PLC0415
    from ..metrics.servo_gates import evaluate  # noqa: PLC0415

    gates = {g.id: g for g in evaluate(facts, SERVO, allocation_mrad=allocation_mrad)}
    rigid = bool((facts.get("encoder_blind") or {}).get("rigid_twin"))
    unmeasurable = dict(not_run or {})

    def outcome(gid: str) -> str:
        # WHY: a rigid twin's T5 is not_run (RIGID_TWIN_T5): S6 reads partial at best, never pass and not a fault.
        if gid == "T5" and rigid and gates[gid].status == "not_run":
            return "not_run"
        if gid in unmeasurable and gates[gid].status == "not_run":
            return "not_run"
        return "pass" if gates[gid].status == "pass" else "fail"

    return answer([measurement(f"{gid} {gates[gid].name}", gates[gid].value if isinstance(gates[gid].value, (int, float)) else None,
                               "", outcome=outcome(gid)) for gid in wanted],
                  {gid: {"status": gates[gid].status, "detail": gates[gid].detail, "target": str(gates[gid].target),
                         **({"not_run": unmeasurable[gid]} if outcome(gid) == "not_run" and gid in unmeasurable else {})}
                   for gid in wanted})


def judge_thermal(st: Station, peak_winding_c: float | None, thermistor_c: float | None, model_thermistor_c: float | None,
                  cap_c: float | None = None) -> dict:
    """S7: the burst's peak winding temperature under the cap; the thermistor within 5 degC of the model."""
    cap = st.winding_cap_c if cap_c is None else cap_c
    gap = None if thermistor_c is None or model_thermistor_c is None else abs(thermistor_c - model_thermistor_c)
    return answer([measurement("peak winding temperature", peak_winding_c, "degC", high=cap),
                   measurement("|thermistor - model|", gap, "degC", high=5.0)], {"cap_c": cap})


def judge_ready(ready: Mapping[str, Any] | None, *, within_s: float | None = None) -> dict:
    """P2 / S8 / P7 / P9 / R2: PreflightCheck succeeded AND the robot is measured READY (its joint frame agrees with the camera)."""
    ready = dict(ready or {})
    out = [measurement("PreflightCheck", ready.get("preflight") == "SUCCESS"),
           measurement("|joint - camera| after bring-up", ready.get("frame_error_deg"), "deg", high=1.0)]
    if "boot" in ready:
        out.insert(0, measurement("reboot detected", ready.get("boot") == "REBOOTED"))
    if within_s is not None:
        out.append(measurement("time to READY", ready.get("elapsed_s"), "s", high=within_s))
    return answer(out, {k: v for k, v in ready.items() if k not in ("frame_error_deg",)})


FLEET_HEARTBEAT_MAX_S = 60.0  # Robot Activity's sampler writes every 10 s (robot-activity-sampler.service)


def judge_stamped_state(state: Mapping[str, Any] | None, *, max_age_s: float = 600.0, fleet: Mapping[str, Any] | None = None) -> dict:
    """P11: the stamped state, and (when `fleet` is given: the rack) own computer and fleet presence from Robot Activity; remote control
    has no mechanism for the pendulum stations (Robot Activity's runner serves the arm only), so it stays not_run: P11 is partial."""
    state, fleet = dict(state or {}), dict(fleet or {})
    age = state.get("age_s")
    own = measurement("own computer", None, "", outcome="not_run")
    seen = measurement("in the fleet viewer", None, "", outcome="not_run")
    if fleet:
        own = measurement("own computer: the fleet registry's brain is this host", bool(fleet.get("brain")) and bool(fleet.get("host"))
                          and str(fleet["brain"]).split()[0] == fleet["host"])
        seen = measurement("in the fleet view: Robot Activity heartbeat age", fleet.get("heartbeat_age_s"), "s", high=FLEET_HEARTBEAT_MAX_S)
    return answer([measurement("stamped state saved and loads", bool(state.get("loads"))),
                   measurement("state age", age, "s", high=max_age_s), own, seen,
                   measurement("remote control", None, "", outcome="not_run")],
                  {**state, **({"fleet": fleet} if fleet else {}),
                   "not_measured": "remote control: nothing commands a pendulum station remotely (Robot Activity's runner and rackq serve "
                                   "the arm; a station runs as a hand-launched rack-session unit)" + ("" if fleet else
                                   "; own computer and fleet view are read on the rack only (Robot Activity)")})


# =========================================================================== held-effort gravity (P1, S4, T6): one procedure, twin and rack
# WHY the runner's backlash staircase (bam_rack_twin experiments.py `staircase`: ramps at a slow speed, each followed by a hold, every
# level but the ends visited once from each side) read as robot_skills mass_id's paired holds (2026-12-02, Lane D): a slow triangle's
# fit G sin(q - b) + F sgn(qd) read CAN 11's 11-15 runs as 6.9 and 5.0 N.m against the record's 4.42 (cogging at 10:1 is ~0.3 N.m of
# residual over a +-0.15 rad sweep), while a hold approached from both sides cancels the friction (mass_id's and the twin home's principle)
# and a +-1 rad staircase puts most of the weight in the signal. The same staircase, smaller, is the home: its fitted bottom, five times,
# is S4's spread (HomePendulumBottom fits the same bottom from held efforts).
STAIRCASE_P1 = {"amplitude_rad": 1.0, "steps": 4, "speed_rad_s": 0.2, "hold_s": 1.5}
STAIRCASE_HOME = {"amplitude_rad": 0.5, "steps": 2, "speed_rad_s": 0.2, "hold_s": 1.5}
HOMES = 5


# WHY the sweep for S4 (2026-12-02, the dispatcher: CAN 11's staircase homes spread 15.4 mrad against its 3.6 allocation; "use homing_agent's
# measured best pendulum method"): homing_agent's Pareto winner is robot_skills' HomePendulumBottom, whose zero is a slow position-hold sweep
# through the bottom and back, read by robot_msgs.control.zero_crossing.sweep_zero (the MEAN of the up and down torque crosses zero at the
# bottom: Coulomb friction, odd in velocity, cancels; a line through the crossing, not the sine, so presliding cannot bend it). On the rack
# it is the runner's `gravity` kind (a triangle q0 -> +A -> -A -> q0 at a constant slow speed), read by the same function. Its release
# cross-check needs the runner's swing kind and is not flown here (S4 measures repeatability, the cross-check guards a silent wrong zero).
# CAN 11: HomePendulumBottom's own settings (+-20 deg at 2 deg/s, 3 N.m cap). CAN 15: its friction band is asin(0.07 / 0.117) ~ 37 deg,
# so +-50 deg at 5 deg/s under its 0.5 N.m staircase cap (homing_agent has no CAN 15 setting).
SWEEP_HOME = {11: {"amplitude_rad": math.radians(20.0), "speed_rad_s": math.radians(2.0), "cap_nm": 3.0},
              15: {"amplitude_rad": math.radians(50.0), "speed_rad_s": math.radians(5.0), "cap_nm": 0.5}}
SWEEP_TRIM_RAD, SWEEP_BIN_RAD, SWEEP_WINDOW_RAD = math.radians(3.0), math.radians(0.5), math.radians(8.0)  # HomePendulumBottom's


def triangle_targets(q0: float, amplitude: float, speed: float) -> Callable[[float], tuple[float, float]]:
    """The runner's `gravity` schedule (bam_rack_twin experiments.schedule_for, copied): 0 -> +A -> -A -> 0 at constant speed."""
    leg = amplitude / speed

    def at(t: float) -> tuple[float, float]:
        if t < leg:
            return q0 + speed * t, speed
        if t < 3 * leg:
            return q0 + amplitude - speed * (t - leg), -speed
        if t < 4 * leg:
            return q0 - amplitude + speed * (t - 3 * leg), speed
        return q0, 0.0

    at.duration_s = 4 * leg  # type: ignore[attr-defined]
    return at


def sweep_home(run: Mapping[str, Any], cap_nm: float) -> dict:
    """One sweep home from a `gravity` run: the up rows (the target rising) and the down rows, through robot_msgs' sweep_zero."""
    from robot_msgs.control.zero_crossing import sweep_zero  # noqa: PLC0415

    target, q, tau = (np.asarray(run[k], float) for k in ("q_target", "q", "tau"))
    rate = np.r_[np.diff(target), 0.0]
    ok = np.isfinite(q) & np.isfinite(tau)
    up = [(float(a), float(b)) for a, b, r, k in zip(q, tau, rate, ok) if k and r > 1e-9]
    down = [(float(a), float(b)) for a, b, r, k in zip(q, tau, rate, ok) if k and r < -1e-9]
    return dict(sweep_zero(up, down, trim_rad=SWEEP_TRIM_RAD, bin_rad=SWEEP_BIN_RAD, saturated_nm=0.97 * cap_nm,
                           window_rad=SWEEP_WINDOW_RAD))


def sweep_home_groups(runs: Iterable[Mapping[str, Any]], cap_nm: float) -> list[list[float]]:
    """The session's sweep homes grouped by adjacency (consecutive `gravity` runs: a pause between them makes no run): each group's
    valid sweep_zero bottoms, in order. A refused sweep is no home; an empty group is dropped."""
    groups: list[list[float]] = []
    current: list[float] | None = None
    for run in runs:
        if run.get("kind") != "gravity":
            current = None
            continue
        if current is None:
            current = []
            groups.append(current)
        report = sweep_home(run, cap_nm)
        if "bottom_rad" in report and "refused" not in report:
            current.append(float(report["bottom_rad"]))
    return [group for group in groups if group]


def staircase_targets(q0: float, amplitude: float, steps: int, speed: float, hold_s: float) -> Callable[[float], tuple[float, float]]:
    """The runner's staircase schedule (bam_rack_twin experiments.staircase, copied: sim2real does not import the rig): (q, qd) at t."""
    step = amplitude / steps
    levels = list(range(1, steps + 1)) + list(range(steps - 1, -steps - 1, -1)) + list(range(-steps + 1, 1))
    segments, t, level = [], 0.0, 0
    for target in levels:
        ramp = abs(target - level) * step / speed
        segments.append((t, ramp, q0 + level * step, q0 + target * step))
        t += ramp + hold_s
        level = target

    def at(time_s: float) -> tuple[float, float]:
        for start, ramp, low, high in reversed(segments):
            if time_s >= start:
                if time_s < start + ramp:
                    direction = 1.0 if high > low else -1.0
                    return low + direction * speed * (time_s - start), direction * speed
                return high, 0.0
        return q0, 0.0

    at.duration_s = t  # type: ignore[attr-defined]
    return at


def staircase_holds(run: Mapping[str, Any], settle_fraction: float = 0.5) -> list[dict]:
    """Each hold of a staircase run: where the target stood still, the settled part's mean angle and effort, and the side it came from."""
    target, q, tau = (np.asarray(run[k], float) for k in ("q_target", "q", "tau"))
    if not (len(target) == len(q) == len(tau)) or len(target) < 4:
        return []
    still = np.r_[False, np.abs(np.diff(target)) < 1e-9]
    holds, start = [], None
    for i in range(len(still) + 1):
        if i < len(still) and still[i]:
            start = i if start is None else start
            continue
        if start is not None and i - start >= 8:
            before = target[max(start - 2, 0)] - target[max(start - 3, 0)] if start >= 3 else 0.0
            side = 1.0 if before > 0 else -1.0 if before < 0 else 0.0
            keep = slice(start + int((i - start) * settle_fraction), i)
            qs, ts = q[keep], tau[keep]
            ok = np.isfinite(qs) & np.isfinite(ts)
            if side and ok.sum() >= 4:
                holds.append({"q_rad": float(np.mean(qs[ok])), "tau_nm": float(np.mean(ts[ok])), "side": side,
                              "target_rad": float(target[i - 1])})
        start = None
    return holds


def fit_held_gravity(holds: Iterable[Mapping[str, float]]) -> dict | None:
    """tau = G sin(q - b) + s * side over the holds (s: the static friction a hold keeps from its approach, cancelled by pairing the
    sides): least squares in (G cos b, -G sin b, s). None without holds from both sides."""
    holds = list(holds)
    if len(holds) < 4 or len({h["side"] for h in holds}) < 2:
        return None
    q = np.array([h["q_rad"] for h in holds])
    tau = np.array([h["tau_nm"] for h in holds])
    side = np.array([h["side"] for h in holds])
    a = np.column_stack([np.sin(q), np.cos(q), side])
    x, *_ = np.linalg.lstsq(a, tau, rcond=None)
    residual = tau - a @ x
    return {"gravity_nm": float(np.hypot(x[0], x[1])), "bottom_rad": float(np.arctan2(-x[1], x[0])), "static_nm": float(x[2]),
            "residual_nm": float(np.sqrt(np.mean(residual ** 2))), "holds": len(holds),
            "span_rad": float(np.ptp(q))}


# =========================================================================== twin fidelity of record (S6, P6 on the rack)
# WHY a verdict file and not a replay here (2026-12-02, the dispatcher: "score from the station's T2 verdict file: twin by sha, plays after
# its freeze, fail closed on a missing or stale verdict"): the replay needs each station's campaign twin (bam_rack_twin / sim2real_agent),
# which sim2real does not import; the verdict names the twin, its sha256 and every held-out play, so each claim is re-checked here: the
# twin file on disk hashes to the verdict's sha, the twin is the station's twin of record, every play was recorded after the freeze
# (whose time is read from its own record: Lane C's twin_frozen.json, or the sim2real_agent commit that froze it), and the verdict is
# younger than the gate's valid_for. `--session P6=<json>` / `S6=<json>` overrides the path.
FIDELITY_RECORDS: dict[str, dict[str, Any]] = {
    "pendulum_can11": {
        "verdict": "/home/bam/sim2real_agent/experiments/can11_1130/replay_can11-k800a_fresh1202.json",
        "t2": "/home/bam/sim2real_agent/experiments/can11_1130/t2_can11-k800a_fresh1202.json",
        "twin_file": "/home/bam/sim2real_agent/experiments/can11_1130/twins/can11/can11-k800a.json",
        "twin_of_record": "can11-k800a",
        "frozen_commit": ("/home/bam/sim2real_agent", "4f96e41"),
        "encoder_blind": None,  # no camera gear-ratio / gap / stiffness finding of record for CAN 11's JMC60 10:1
        "known_mass": True,  # the CAD v1 link mass (Station.gravity_nm's source): T6's known-mass torque
        "under_floor_note": ("the replay sends each command at the time it was sent, host loop stalls included (one 60 ms), while the "
                             "floor pays for them: the cells read better than the rack against itself; Lane E's real-time runner "
                             "removes the stalls, then fresh plays re-score it (2026-12-02, the dispatcher)"),
    },
    "pendulum_can15": {
        "verdict": "/archive/datasets/bam_rig/rack_2026-12-02/can15/round10/score_heldout_r10a.json",
        "twin_of_record": "module:TWIN",  # sim2real.hardware.pendulum_can15.TWIN (Lane C's twin of record)
        # Lane C's camera staircase (round10/twin_frozen.json "gear gap"): -1.3' [-8.9', 6.6'], half width 7.75'; ratio and stiffness
        # not recorded as verified
        "encoder_blind": {"gap_ci_half_arcmin": 7.75, "ratio_verified": False, "stiffness_measured": False,
                          "source": "/archive/datasets/bam_rig/rack_2026-12-02/can15/round10/twin_frozen.json (gear gap)"},
        "known_mass": False,  # the oval link carrying a second motor was never weighed: no known-mass torque for T6
    },
}
VERDICT_VALID_S = 90 * 86400.0  # robot_skills gates.py STAGE_DEFAULTS["performance"] valid_for_s


def _utc(text: Any) -> float | None:
    from datetime import datetime, timezone  # noqa: PLC0415

    if text is None:
        return None
    raw = str(text).strip()
    for fmt in ("%Y%m%dT%H%M%SZ", "%Y-%m-%dT%H:%M:%SZ", "%Y-%m-%dT%H:%M:%S%z", "%Y-%m-%dT%H:%M:%S.%f%z"):
        try:
            stamp = datetime.strptime(raw.replace("+00:00", "+0000") if "%z" in fmt else raw, fmt)
            return (stamp if stamp.tzinfo else stamp.replace(tzinfo=timezone.utc)).timestamp()
        except ValueError:
            continue
    try:
        return datetime.fromisoformat(raw.replace("Z", "+00:00")).timestamp()
    except ValueError:
        return None


def _iso(seconds: float | None) -> str | None:
    return None if seconds is None else time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(seconds))


def _sha256(path: str | Path | None) -> str | None:
    try:
        return hashlib.sha256(Path(path).read_bytes()).hexdigest() if path else None
    except OSError:
        return None


def _session_start(folder: str | Path) -> float | None:
    try:
        return float(json.loads((Path(folder) / "session.json").read_text())["start_wall"])
    except (OSError, ValueError, KeyError, TypeError):
        return None


def held_out_record(path: str | Path, entry: Mapping[str, Any] | None = None) -> dict:
    """A station's held-out fidelity verdict, either format, as {twin, sha256, twin_file, frozen_utc, cells {label: ratio}, plays_utc,
    floor_repeats, pooled}: Lane C's score_heldout (CAN 15: rungs, twin_frozen, runs) or sim2real_agent's replay (CAN 11: cells, plays)."""
    entry = dict(entry or {})
    doc = json.loads(Path(path).read_text())
    out: dict[str, Any] = {"path": str(path), "twin_file": entry.get("twin_file"), "frozen_utc": None, "pooled": None}
    if "rungs" in doc:
        frozen = doc.get("twin_frozen") or {}
        out.update(twin=doc.get("twin"), sha256=frozen.get("sha256"), twin_file=frozen.get("path") or out["twin_file"],
                   frozen_utc=_utc(frozen.get("frozen_utc")), frozen_source=f"{path} twin_frozen.frozen_utc",
                   cells={f"{r['fraction']:g}x": r["twin"]["ratio"] for r in doc["rungs"] if (r.get("twin") or {}).get("ratio") is not None},
                   floor_repeats=min((int((r.get("floor") or {}).get("repeats") or 0) for r in doc["rungs"]), default=0),
                   # each held-out play stamped by its session's start (a play cannot precede its session: conservative)
                   plays_utc=[_session_start(r["session"]) if r.get("session") else None
                              for r in doc.get("runs", []) if r.get("kind") == "held_out"])
    elif "cells" in doc and "plays" in doc:
        twin = doc.get("twin") or {}
        out.update(twin=twin.get("name"), sha256=twin.get("sha256"),
                   cells={c["input"]: c["ratio"] for c in doc["cells"] if c.get("ratio") is not None},
                   floor_repeats=None, plays_utc=[_utc(p.get("recorded_utc")) for p in doc["plays"]])
    else:
        raise ValueError(f"{path}: neither a score_heldout (rungs) nor a replay (cells, plays) verdict")
    if entry.get("frozen_commit"):
        repo, commit = entry["frozen_commit"]
        try:
            done = subprocess.run(["git", "-C", str(repo), "show", "-s", "--format=%cI", commit], capture_output=True, text=True, timeout=30)
            out.update(frozen_utc=_utc(done.stdout.strip()) if done.returncode == 0 else None, frozen_source=f"{repo} commit {commit}")
        except (OSError, subprocess.TimeoutExpired):
            out.update(frozen_utc=None, frozen_source=f"{repo} commit {commit} (unreadable)")
    if entry.get("t2") and Path(entry["t2"]).is_file():
        out["pooled"] = json.loads(Path(entry["t2"]).read_text()).get("pooled")
    out["verdict_utc"] = Path(path).stat().st_mtime
    return out


def judge_held_out(record: Mapping[str, Any] | None, twin_of_record: str | None, *, now_s: float | None = None,
                   under_floor_note: str = "") -> dict:
    """P6 on the rack: the held-out record's provenance (twin by sha, the twin of record, every play after the freeze, not stale) and its
    cells (median held-out cell ratio <= 1.5, no cell under 1/sqrt(2): a floor that is not a floor; Lane C's a24dfc1 rule)."""
    if not record:
        return answer([measurement("held-out fidelity record", None)], {"reason": "no held-out verdict of record (fail closed)"})
    now_s = time.time() if now_s is None else now_s
    ratios = sorted(float(r) for r in record.get("cells", {}).values())
    plays = [p for p in record.get("plays_utc") or []]
    frozen = record.get("frozen_utc")
    on_disk = _sha256(record.get("twin_file"))
    before = None if frozen is None or not plays or any(p is None for p in plays) else sum(1 for p in plays if p <= frozen)
    under = [label for label, r in record.get("cells", {}).items() if float(r) < 1 / math.sqrt(2)]
    age = now_s - float(record.get("verdict_utc") or 0.0)
    return answer([
        measurement("twin file hashes to the verdict's sha256", bool(on_disk) and on_disk == record.get("sha256")),
        measurement("verdict twin is the station's twin of record", bool(twin_of_record) and record.get("twin") == twin_of_record),
        measurement("held-out plays", len(plays), "1", low=1),
        measurement("plays recorded at or before the freeze", before, "1", high=0),
        measurement("verdict age", round(age / 86400.0, 3), "d", high=VERDICT_VALID_S / 86400.0),
        measurement("joint score: median held-out cell ratio", float(np.median(ratios)) if ratios else None, "x floor", high=1.5),
        measurement("cells under 1/sqrt(2) (floor check)", len(under) if ratios else None, "", high=0.0),
        measurement("worst held-out cell ratio", max(ratios) if ratios else None, "x floor", outcome="pass" if ratios else "fail"),
    ], {"record": record.get("path"), "twin": record.get("twin"), "twin_of_record": twin_of_record, "sha256": record.get("sha256"),
        "twin_file": record.get("twin_file"), "frozen_utc": _iso(frozen), "frozen_source": record.get("frozen_source"),
        "first_play_utc": _iso(min(plays)) if plays and None not in plays else None, "cells": record.get("cells"),
        "cells_under_floor": under,
        **({"note": f"{len(under)} of {len(ratios)} cells under 1/sqrt(2)" + (f": {under_floor_note}" if under_floor_note else "")}
           if under else {})})


# =========================================================================== the twin: a simulated plant and the board around it
# Each gate's injected fault (robot_skills gates.py `injected_fault`) as a change to the twin; keyed by the gate's own id.
FAULTS = {
    "S1": "flash a different firmware (the twin board reports 1.1.1)",
    "S2": "servo.pid_position.kp x1.5 on the twin board",
    "S3": "motor direction flipped (the board's output sign -1)",
    "S4": "a loose encoder magnet: the encoder zero creeps twice the stop allocation per home",
    "S5": "a hard fault code (33) in the fault channel",
    "S6": "the twin of record's friction x4",
    "S7": "the winding cap below the burst's peak",
    "S8": "board_boot_verdict reports SAME_BOOT after the power cut",
    "S9": "one fault code mid-sweep",
    "P1": "a 10 % heavier link",
    "P2": "the encoder unplugged (Home fails)",
    "P3": "the stored hanging zero offset by 2 deg",
    "P4": "a snagged cable that holds the link: Coulomb drag equal to the station's torque cap (the joint cannot follow)",
    "P5": "max_bus_voltage_v below the regen spike",
    "P6": "the twin replayed with a 30 % heavier link",
    "P7": "power cut with the power-cycle flag cleared (no re-home)",
    "P8": "an update whose homing import is broken",
    "P9": "recover_to_ready returns False",
    "P10": "a fault code at 1 h",
    "P11": "the heartbeat stopped (the stamped state is never saved)",
    "R1": "a board with another uuid in the slot",
    "R2": "one station left unhomed",
    "R3": "max_bus_voltage_v below the shared bus's regen spike",
}
# The rack slots with no station here (rack-s3-r2, 2026-12-11): the board gates wait for driver_moteus' RackTwinAcceptance, the
# mechanical gates for a fitted twin. Wording fixed by the coordinator's contract with Codex and bam_roadmap 15f9be8.
BOARD_GATES = frozenset({"S1", "S2", "S5"})
BOARD_TWIN_PENDING = "awaiting board twin (driver_moteus RackTwinAcceptance)"
NO_MECHANICAL_TWIN = "no fitted mechanical twin of this station"
ROTOR_TURN_RAD = 2.0 * math.pi / 10.0  # one rotor turn at the output (10:1): what an absolute rotor encoder cannot tell apart


def raised_cosine(amplitude: float, leg_s: float, dwell_s: float = 0.25) -> Callable[[float], tuple[float, float, float]]:
    """0 -> amplitude -> 0 (raised-cosine legs, a dwell at the far end): (q, qd, qdd) at t from the start."""
    total = 2 * leg_s + dwell_s

    def at(t: float) -> tuple[float, float, float]:
        if t <= 0.0 or t >= total:  # at rest before and after (a raised cosine's end acceleration is not zero: never hold it)
            return 0.0, 0.0, 0.0
        if t <= leg_s:
            s, sign = t, 1.0
        elif t <= leg_s + dwell_s:
            return amplitude, 0.0, 0.0
        else:
            s, sign = total - t, -1.0
        w = math.pi / leg_s
        return (amplitude * (1 - math.cos(w * s)) / 2, sign * amplitude * w * math.sin(w * s) / 2,
                amplitude * w * w * math.cos(w * s) / 2)

    at.duration_s = total  # type: ignore[attr-defined]
    return at


class TwinStation:
    """One station's twin: a robot_msgs HardwareInterface on a simulated backend (the physics) plus the board around it.

    Frames: the physical angle q_phys (what a camera sees: the backend's GroundTruth); the board's raw angle
    q_raw = sign * q_phys + encoder_offset; the joint frame q = q_raw - zero, `zero` set by homing (None: not homed)."""

    def __init__(self, st: Station, faults: Iterable[str] = (), *, backend: str = "analytical", seed: int = 0,
                 gravity_scale: float = 1.0) -> None:
        self.st, self.faults, self.backend_name = st, frozenset(faults), backend
        self.rng = np.random.default_rng(seed)
        self.sign = -1 if "S3" in self.faults else 1
        self.gravity_scale = gravity_scale * (1.10 if "P1" in self.faults else 1.0)
        self.kp = st.kp
        # P4: a snagged cable that holds the link (robot_skills gates.py P4 injected_fault: "a joint that is caught ... lags its
        # command"). WHY the station's torque cap, not the link's weight: on CAN 15 (0.12 N.m link, 48 N.m/rad loop) a link-weight
        # drag lagged 0.15 deg and P4 stayed green; a drag the motor cannot overcome is a caught joint on every station.
        self.drag_nm = st.cap_nm if "P4" in self.faults else 0.0
        self.config = dict(st.config)
        if "S2" in self.faults:
            self.config["servo.pid_position.kp"] = self.config["servo.pid_position.kp"] * 1.5
        self.firmware = "1.1.1" if "S1" in self.faults else st.firmware
        self.uuid = ("deadbeef" if "R1" in self.faults else st.board_uuid) + "-twin"
        self.encoder_ok = "P2" not in self.faults
        self.software = "pinned"  # the runner tree the twin runs (P8: "update" is a new pinned tree, "pinned" the rollback)
        self.encoder_offset = 0.731  # an arbitrary absolute-encoder origin: the joint frame exists only after homing
        self.zero: float | None = None
        self.boot = 1
        self.boot_wall_s = 0.0
        self.t = 0.0
        self.winding_c = self.thermistor_c = 22.0
        self.ambient_c = 22.0
        self.fault_next: int | None = None
        self.hw = self._build()
        self.runs: list[dict] = []

    # ---- the physics: a sim2real backend behind a HardwareInterface
    def _build(self):
        from robot_msgs.control import HardwareInterface  # noqa: PLC0415

        # WHY never the module's ROBOT_CONFIG (rack-s3-r2, 2026-12-11): that resolves the adapter's /dev path; the twin names it only
        config = _robot_config(self.st, resolve=False)
        if self.backend_name == "mujoco":
            backend, parameters = station_mujoco(self.st, gravity_scale=self.gravity_scale, drag_nm=self.drag_nm)
            return HardwareInterface.from_robot_description(None, backend, config=config, parameters=parameters)
        from .simple import AnalyticalConfig  # noqa: PLC0415

        values = {"gravity_nm": self.st.gravity_nm * self.gravity_scale, "gravity_bottom_rad": self.st.bottom_rad,
                  "armature_kg_m2": self.st.inertia_kg_m2, "damping_nm_s_rad": self.st.damping_nm_s_rad,
                  "frictionloss_nm": self.st.coulomb_nm + self.drag_nm}
        pid = SimpleNamespace(kp=self.kp, kd=self.st.kd)
        # advance_setpoint: the board advances its control position at the commanded velocity between commands (simple.py's WHY)
        return HardwareInterface.from_robot_description(None, AnalyticalConfig(pid=pid, cap_nm=self.st.cap_nm, period_s=0.005, substeps=5,
                                                                               initial_rad=self.st.bottom_rad, advance_setpoint=True),
                                                        config=config, parameters=values)

    @property
    def period_s(self) -> float:
        return float(self.hw.period_s)

    def _phys(self) -> tuple[float, float, float, float]:
        state = self.hw.read()
        q = float(state.truth.position[0]) if state.truth is not None else float(state.position[0])
        return q, float(state.velocity[0]), float(state.effort[0]), float(state.position[0])

    def raw(self) -> float:
        q, *_ = self._phys()
        return self.sign * q + self.encoder_offset + float(self.rng.normal(0.0, 2e-5))

    def joint(self) -> float | None:
        return None if self.zero is None else self.raw() - self.zero

    def camera(self) -> float:
        """The camera stand-in: the physical angle (the backend's ground truth), in the joint frame of the description."""
        q, *_ = self._phys()
        return q

    def model_effort(self, q_joint: float, qdd: float = 0.0, qd: float = 0.0) -> float:
        """The description's feed-forward in the joint frame (gravity + inertia + viscous), as the runner's ff_model_nm; Coulomb
        friction is left to the feedback (what makes a lag, and so P4, depend on the plant)."""
        return (self.st.gravity_nm * math.sin(q_joint - self.st.bottom_rad) + self.st.inertia_kg_m2 * qdd
                + self.st.damping_nm_s_rad * qd)

    def _write(self, q_joint_target: float | None, qd: float = 0.0, ff: float = 0.0, mode: str = "position") -> None:
        from robot_msgs.control import ServoCommand  # noqa: PLC0415
        from robot_msgs.std import Header  # noqa: PLC0415

        names = self.hw.joint_names
        if mode != "position" or q_joint_target is None or self.zero is None:
            self.hw.write(ServoCommand(name=names, position=[math.nan], mode=("stop",), header=Header(stamp=self.t)))
        else:
            q_phys = (q_joint_target + self.zero - self.encoder_offset) * self.sign
            kp = self.kp / (2 * math.pi)
            self.hw.write(ServoCommand(name=names, position=[q_phys], velocity=[self.sign * qd], feedforward_effort=[self.sign * ff],
                                       stiffness=[kp], damping=[self.st.kd_nm_s_rad], header=Header(stamp=self.t)))
        self.t += self.period_s

    def tape(self, name: str, amplitude: float, leg_s: float, *, time_factor: float = 1.0, fault_at_s: float | None = None,
             dwell_s: float = 0.25) -> dict:
        """The runner's tape: a prelude holding the bottom, then 0 -> amplitude -> 0 from the bottom (raised-cosine legs)."""
        self.run(f"{name} prelude", None, 0.5, hold=self.st.bottom_rad)
        target = raised_cosine(amplitude, leg_s, dwell_s)
        return self.run(name, target, target.duration_s + 0.3, time_factor=time_factor, fault_at_s=fault_at_s)

    def run(self, name: str, target: Callable[[float], tuple[float, float, float]] | None, duration_s: float, *,
            hold: float | None = None, time_factor: float = 1.0, heat_a: float = 0.0, fault_at_s: float | None = None) -> dict:
        """Play a joint-frame target from the bottom (or hold `hold`, or limp when both are None) and record what the runner records."""
        steps = max(1, int(round(duration_s / self.period_s)))
        rows = {k: np.empty(steps) for k in ("t", "q_target", "q", "q_camera", "tau", "voltage", "fault", "mode", "temp_c", "winding_c")}
        for i in range(steps):
            local = i * self.period_s
            if target is not None and self.zero is not None:
                # WHY the command at the START of the step and the score against the target at its END (2026-12-02, Lane C): the
                # board advances its setpoint at the commanded velocity between commands (moteus position mode; the analytical
                # backend's advance_setpoint), and the state is read at the step's end. A held end-of-step target led the plant by up
                # to a period (CAN 15's 20.9 rad/s rung at 5 ms: a ~3 deg P4 error the real board does not have)
                q_c, qd_c, qdd_c = target(local)
                q_c += self.st.bottom_rad  # WHY from the bottom: the rack's tapes run 0 -> A -> 0 from the gravity bottom
                self._write(q_c, qd_c, self.model_effort(q_c, qdd_c, qd_c))
                q_t = target(local + self.period_s)[0] + self.st.bottom_rad
            elif hold is not None and self.zero is not None:
                q_t = hold
                self._write(hold, 0.0, self.model_effort(hold))
            else:
                q_t = math.nan
                self._write(None, mode="stop")
            q_phys, qd_phys, tau_phys, _ = self._phys()
            power = tau_phys * qd_phys
            # WHY this bus model (agent's, fitted to the 11-30 real sweep): +2.5 V at ~51 W braking (38.5 V peak), -2 V at ~122 W drive
            volts = self.st.bus_supply_v + 0.05 * max(0.0, -power) - 0.016 * max(0.0, power)
            current = abs(tau_phys) / self.st.kt_nm_a + heat_a
            self._heat(current, self.period_s)
            fault = 0.0
            if "S5" in self.faults and i == steps // 2:
                fault = 33.0
            if fault_at_s is not None and abs(local - fault_at_s) < self.period_s / 2:
                fault = 33.0
            q_joint = self.joint()
            rows["t"][i], rows["q_target"][i] = self.t, q_t
            rows["q"][i] = math.nan if q_joint is None else q_joint
            rows["q_camera"][i], rows["tau"][i] = q_phys, self.sign * tau_phys + float(self.rng.normal(0.0, self.st.torque_noise_nm))
            rows["voltage"][i], rows["fault"][i], rows["mode"][i] = volts, fault, 10.0 if q_t == q_t else 0.0
            rows["temp_c"][i], rows["winding_c"][i] = self.thermistor_c, self.winding_c
        out = {"name": name, "time_factor": time_factor, "reason": "complete", **rows}
        self.runs.append(out)
        return out

    def _heat(self, current_a: float, dt: float) -> None:
        """A two-node heat model (winding -> board thermistor -> air): the twin's own; agent's constants, not a fit."""
        power = current_a ** 2 * self.st.winding_ohm
        self.winding_c += dt * (power - (self.winding_c - self.thermistor_c) / 1.5) / 60.0
        self.thermistor_c += dt * ((self.winding_c - self.thermistor_c) / 1.5 - (self.thermistor_c - self.ambient_c) / 2.0) / 400.0

    def heat_model(self, history: Iterable[tuple[float, float]]) -> float:
        """The thermistor the heat model predicts for a (current, dt) history from ambient: S7's model side."""
        winding = thermistor = self.ambient_c
        for current, dt in history:
            power = current ** 2 * self.st.winding_ohm
            winding += dt * (power - (winding - thermistor) / 1.5) / 60.0
            thermistor += dt * ((winding - thermistor) / 1.5 - (thermistor - self.ambient_c) / 2.0) / 400.0
        return thermistor

    def coast(self, seconds: float) -> None:
        """Let time pass with the motor stopped (heat decays): the sampled duty cycles' gaps."""
        steps = int(seconds / 1.0)
        for _ in range(steps):
            self._heat(0.0, 1.0)
        self.t += seconds

    # ---- the board's lifecycle
    def power_cycle(self) -> None:
        """Cut and restore the board's power: a new boot, and the absolute rotor encoder no longer knows which rotor turn it is on."""
        self.boot += 1
        self.boot_wall_s = self.t
        self.encoder_offset += ROTOR_TURN_RAD
        self.hw.close()
        self.hw = self._build()

    def home(self) -> float | None:
        """Find the gravity bottom from held efforts at +-0.25 rad and set the joint zero there; returns the bottom in raw frame."""
        if self.software == "update" and "P8" in self.faults:
            raise ImportError("cannot import name 'Home' from 'robot_skills.skills.home' (the injected broken update)")
        if not self.encoder_ok:
            return None
        if "S4" in self.faults:  # a loose magnet creeping: the encoder zero slips twice the allocation per home
            self.encoder_offset += 2.0 * self.st.stop_allocation_mrad / 1000.0
        self.zero = None
        self.run("home: hang limp", None, 1.5)  # the link comes to rest near its bottom (within the friction band)
        self.zero = self.raw() - self.st.bottom_rad  # provisional: where it hangs
        delta = 0.25
        (q1, t1), (q2, t2) = self.held(self.st.bottom_rad + delta), self.held(self.st.bottom_rad - delta)
        # tau_i = G sin(q_i - b) at the MEASURED holds: tan b = (t1 sin q2 - t2 sin q1) / (t1 cos q2 - t2 cos q1)
        numerator, denominator = t1 * math.sin(q2) - t2 * math.sin(q1), t1 * math.cos(q2) - t2 * math.cos(q1)
        if abs(t1 - t2) < 1e-9 or not math.isfinite(numerator / denominator if denominator else math.nan):
            return None
        bottom_joint = math.atan(numerator / denominator)
        if abs(math.remainder(bottom_joint - self.st.bottom_rad, 2 * math.pi)) > math.pi / 2:
            bottom_joint += math.pi  # the other root of tan is the top: the link hung near the bottom, so the bottom is the near one
        bottom_raw = bottom_joint + self.zero
        self.zero = bottom_raw - self.st.bottom_rad + (2.0 * DEG if "P3" in self.faults else 0.0)
        self.run("home settle", None, 0.5, hold=self.st.bottom_rad)
        return bottom_raw

    def held(self, q_joint: float) -> tuple[float, float]:
        """(joint angle, effort) held at `q_joint`, the mean of an approach from above and one from below.

        WHY both approaches: friction holds part of the load at rest, with the sign of the approach; the mean cancels it (why
        the real homing dithers, and robot_skills mass_id sweeps both directions)."""
        reads = []
        for approach in (+0.08, -0.08):
            self.run("approach", None, 0.6, hold=q_joint + approach)
            run = self.run("hold", None, 1.2, hold=q_joint)
            reads.append((float(np.mean(run["q"][-40:])), float(np.mean(run["tau"][-40:]))))
        q, tau = np.mean(reads, axis=0)
        return float(q), float(tau)

    def staircase(self, name: str, amplitude_rad: float, steps: int, speed_rad_s: float, hold_s: float) -> dict:
        """The rack runner's `staircase` step on the twin, in the BOARD's frame (no homing: the runner commands the board's own absolute
        angle), board gains, no feed-forward; q0 is where the link rests. Records what the runner records (q_target, q, tau, ...)."""
        saved, self.zero = self.zero, 0.0  # joint frame == the board's raw frame while it runs
        try:
            q0 = self.raw()
            target = staircase_targets(q0, amplitude_rad, steps, speed_rad_s, hold_s)
            n = int(round((target.duration_s + 0.3) / self.period_s))  # type: ignore[attr-defined]
            rows = {k: np.empty(n) for k in ("t", "q_target", "q", "tau", "voltage", "fault", "mode", "q_camera", "temp_c")}
            for i in range(n):
                local = i * self.period_s
                q_c, qd_c = target(local)
                self._write(q_c, qd_c, 0.0)
                q_phys, qd_phys, tau_phys, _ = self._phys()
                power = tau_phys * qd_phys
                rows["t"][i], rows["q_target"][i] = local, target(local + self.period_s)[0]
                rows["q"][i], rows["q_camera"][i] = self.raw(), q_phys
                rows["tau"][i] = self.sign * tau_phys + float(self.rng.normal(0.0, self.st.torque_noise_nm))
                rows["voltage"][i] = self.st.bus_supply_v + 0.05 * max(0.0, -power) - 0.016 * max(0.0, power)
                rows["fault"][i], rows["mode"][i] = 0.0, 10.0
                self._heat(abs(tau_phys) / self.st.kt_nm_a, self.period_s)
                rows["temp_c"][i] = self.thermistor_c
        finally:
            self.zero = saved
        out = {"name": name, "kind": "staircase", "reason": "complete", "time_factor": None, **rows,
               "args": {"amplitude_rad": amplitude_rad, "steps": steps, "speed_rad_s": speed_rad_s, "hold_s": hold_s, "q0_rad": q0}}
        self.runs.append(out)
        return out

    def triangle(self, name: str, amplitude_rad: float, speed_rad_s: float, cap_nm: float | None = None) -> dict:
        """The runner's `gravity` step on the twin (board frame, board gains, no feed-forward), as staircase() does for its kind.
        WHY a limp settle first: the runner STOPs a board between steps, so a sweep starts where the link came to rest inside its friction
        band (HomePendulumBottom hangs first too); a twin left holding the last step's pose would put the bottom at the sweep's edge."""
        self.run("limp before the sweep (the runner stops between steps)", None, 2.0)
        saved, self.zero = self.zero, 0.0
        try:
            q0 = self.raw()
            target = triangle_targets(q0, amplitude_rad, speed_rad_s)
            n = int(round((target.duration_s + 0.3) / self.period_s))  # type: ignore[attr-defined]
            rows = {k: np.empty(n) for k in ("t", "q_target", "q", "tau", "voltage", "fault", "mode", "q_camera", "temp_c")}
            for i in range(n):
                local = i * self.period_s
                q_c, qd_c = target(local)
                self._write(q_c, qd_c, 0.0)
                q_phys, qd_phys, tau_phys, _ = self._phys()
                rows["t"][i], rows["q_target"][i] = local, target(local + self.period_s)[0]
                rows["q"][i], rows["q_camera"][i] = self.raw(), q_phys
                rows["tau"][i] = self.sign * tau_phys + float(self.rng.normal(0.0, self.st.torque_noise_nm))
                rows["voltage"][i], rows["fault"][i], rows["mode"][i] = self.st.bus_supply_v, 0.0, 10.0
                self._heat(abs(tau_phys) / self.st.kt_nm_a, self.period_s)
                rows["temp_c"][i] = self.thermistor_c
        finally:
            self.zero = saved
        out = {"name": name, "kind": "gravity", "reason": "complete", "time_factor": None, **rows,
               "args": {"amplitude_rad": amplitude_rad, "speed_rad_s": speed_rad_s, "cap_nm": cap_nm, "q0_rad": q0}}
        self.runs.append(out)
        return out

    def frame_error_deg(self) -> float | None:
        """How far the joint frame is from the camera (the physical angle): READY's measured half."""
        joint = self.joint()
        return None if joint is None else abs(joint - self.camera()) / DEG


def station_mujoco(st: Station, *, gravity_scale: float = 1.0, drag_nm: float = 0.0):
    """The selected unit's transmission, with the mounted load and board configuration of this deployment."""
    from bam_rack_twin.schedule import record_twin
    from bam_rack_twin.stations import LIVE_RECORD_PATH, load_stations
    from .mujoco import MujocoConfig

    _, transmission = record_twin(st.can_id)
    board = next(unit for unit in load_stations(LIVE_RECORD_PATH) if unit.can_id == st.can_id)
    gains = {key: st.config[f"servo.pid_position.{key}"] for key in ("kp", "ki", "kd")}
    if "servo.pid_position.ilimit" in st.config:
        gains["ilimit"] = st.config["servo.pid_position.ilimit"]
    pid = dataclasses.replace(board.output_pid(), **gains)
    # WHY the deployment values: CAN11's older transmission record had a 4 A limit and its loaded
    # staircase stalled. CAN15 also has its own gains. The isolated windup and tape must use the same unit.
    parameters = dataclasses.replace(transmission, gravity_nm=st.gravity_nm * gravity_scale, gravity_bottom_rad=st.bottom_rad,
                                     armature_kg_m2=st.inertia_kg_m2, damping_nm_s_rad=st.damping_nm_s_rad,
                                     friction_lugre=None, frictionloss_nm=st.coulomb_nm + drag_nm,
                                     current_limit=(st.kt_nm_a, st.config["servo.max_current_A"]))
    return MujocoConfig(pid=pid, initial_rad=st.bottom_rad, cap_nm=st.cap_nm), parameters


def _robot_config(st: Station, *, resolve: bool = True):
    """The station's RobotConfig. `resolve=False` (the twin) names the adapter by its legacy by-id spelling without looking under /dev."""
    from robot_msgs.control import JointTable, Servo  # noqa: PLC0415
    from robot_msgs.robot import RobotConfig  # noqa: PLC0415

    bus = f"fdcanusb:{st.adapter}"
    device = adapter_path(st.adapter) if resolve else str(BY_ID_DIR / f"usb-mjbots_fdcanusb_{st.adapter}-if00")
    return RobotConfig.for_hardware(st.deployment, JointTable(bus=bus, joints={st.joint: Servo(can_id=st.can_id)}), {bus: device})


SPEEDS = (0.1, 0.25, 0.5, 0.75, 1.0)  # robot_skills WarmUpSpeedRamp's rungs


# WHY (2026-12-11, dispatcher's call pending Zach's criteria review): the default twins are rigid and no gear stiffness is on record,
# so T5 on them is not_run, never a planted or invented stiffness; T5 goes green in sim only once the twin carries a measured
# stiffness (loaded camera staircase).
RIGID_TWIN_T5 = "rigid twin: no gear to measure; T5 is judged on the real servo or against a planted gear"


def twin_gear(st: Station, backend: str) -> dict | None:
    """The twin of record's gear, or None when its transmission is rigid (no gap and no stiffness on record)."""
    if backend != "mujoco":
        return None  # the analytical plant models no gear
    _, transmission = station_mujoco(st)
    if transmission.gear_stiffness_nm_rad is None and not transmission.backlash_rad:
        return None
    return {"backlash_rad": transmission.backlash_rad, "gear_stiffness_nm_rad": transmission.gear_stiffness_nm_rad}


def encoder_blind_facts(st: Station, backend: str, hw=None) -> dict:
    """T5's facts on the twin: not_run on a rigid twin; otherwise the loaded windup staircase and the twin's own stiffness."""
    from .gear_windup import pendulum_windup, rack_windup  # noqa: PLC0415

    gear = twin_gear(st, backend)
    if gear is None:
        return {"rigid_twin": True, "reason": RIGID_TWIN_T5}
    if backend == "mujoco":
        blind = rack_windup(st, _robot_config(st))
    else:
        blind = pendulum_windup(hw, bottom_rad=st.bottom_rad, gravity_nm=st.gravity_nm, cap_nm=st.cap_nm)
    motor_per_output = blind["motor_per_output"]
    blind["ratio_verified"] = motor_per_output is not None and abs(motor_per_output - 1.0) < 0.01
    gap_half = blind["windup_gap_ci_half_rad"]
    blind["gap_ci_half_arcmin"] = None if gap_half is None else math.degrees(gap_half) * 60.0
    blind["twin_stiffness_nm_rad"] = gear["gear_stiffness_nm_rad"]
    return blind


class TwinSource:
    """Every gate measured on the twin. `faults`: gate ids whose injected fault is applied to the twin (a prefix limits it to a slot)."""

    mode = "twin"

    def __init__(self, stations: Iterable[Station], faults: Iterable[str] = (), *, backend: str = "analytical", seed: int = 0) -> None:
        self.backend = backend
        self.faults = tuple(faults)
        self.plants = {s.deployment: TwinStation(s, self._faults_for(s), backend=backend, seed=seed + i) for i, s in enumerate(stations)}
        self.state_saves = 0

    def _faults_for(self, st: Station) -> set[str]:
        out = set()
        for fault in self.faults:
            head, _, gate = fault.rpartition(".")
            slot = head.split(".")[0] if head else ""
            if not slot or slot in (st.slot, "servo") or head == "servo":
                out.add(gate)
        return out

    def plant(self, st: Station) -> TwinStation:
        return self.plants[st.deployment]

    def clock_s(self) -> float:
        return max(p.t for p in self.plants.values())

    # ---- what the robot_bt driver protocol asks (PreflightCheck)
    def ensure_homed(self, st: Station) -> bool:
        plant = self.plant(st)
        return plant.zero is not None or plant.home() is not None

    def warm_up(self, st: Station, time_factor: float) -> dict:
        plant = self.plant(st)
        if plant.zero is None:
            return {"ok": False, "reason": "not homed"}
        run = plant.tape(f"warm-up {time_factor:g}x", st.tape_rad, st.tape_leg_s / time_factor, time_factor=time_factor)
        limit = st.max_bus_voltage_v - (st.max_bus_voltage_v - st.bus_supply_v) * 0.99 if "P5" in plant.faults else st.max_bus_voltage_v
        return {"ok": True, "peak_tracking_error_deg": peak_tracking_error_deg(run), "max_tracking_error_deg": st.max_tracking_error_deg,
                "peak_bus_voltage_v": peak_bus_voltage_v([run]), "max_bus_voltage_v": limit}

    # ---- the gates
    def identity(self, st: Station) -> dict:
        plant = self.plant(st)
        return judge_identity(st, {"can_id": st.can_id, "uuid": plant.uuid, "firmware": plant.firmware, "source": f"twin ({self.backend})"})

    def config(self, st: Station) -> dict:
        return judge_config(st.config, self.plant(st).config, source="the twin board's config")

    def gravity(self, st: Station) -> dict:
        """P1: the rack's own procedure on the twin (STAIRCASE_P1, board frame), scored by the rack's scorer (judge_held_gravity)."""
        if not self.plant(st).encoder_ok:
            return judge_gravity(st, None, "the encoder does not read")
        return judge_held_gravity(st, [self.plant(st).staircase("P1 staircase", **STAIRCASE_P1)], source=f"twin ({self.backend})")

    def sign(self, st: Station) -> dict:
        plant = self.plant(st)
        if not self.ensure_homed(st):
            return judge_sign(None, None)
        enc0, cam0 = plant.joint(), plant.camera()
        plant.run("sign step", None, 1.0, hold=st.bottom_rad + 0.3)
        return judge_sign(plant.joint() - enc0, plant.camera() - cam0)

    def homing(self, st: Station) -> dict:
        """S4: the rack's own procedure on the twin (HOMES x STAIRCASE_HOME, board frame), scored by the rack's scorer."""
        plant = self.plant(st)
        if not plant.encoder_ok:
            return judge_homing(st, None)
        runs = []
        sweep = SWEEP_HOME.get(st.can_id, SWEEP_HOME[11])
        for i in range(HOMES):
            if "S4" in plant.faults:  # a loose magnet creeping: the encoder zero slips twice the allocation per home
                plant.encoder_offset += 2.0 * st.stop_allocation_mrad / 1000.0
            runs.append(plant.triangle(f"S4 sweep home {i + 1}", sweep["amplitude_rad"], sweep["speed_rad_s"], sweep["cap_nm"]))
        return judge_sweep_homes(st, runs, source=f"twin ({self.backend})")

    def hanging_zero(self, st: Station) -> dict:
        plant = self.plant(st)
        if not self.ensure_homed(st):
            return judge_hanging_zero(None)
        run = plant.run("hang limp", None, 3.0)
        return judge_hanging_zero(float(np.mean(run["q"][-20:] - run["q_camera"][-20:])) / DEG)

    def diagnostics(self, st: Station) -> dict:
        plant = self.plant(st)
        plant.run("diagnostics watch", None, 2.0, hold=None if plant.zero is None else st.bottom_rad)
        return judge_faults(plant.runs)

    def tracking(self, st: Station) -> dict:
        plant = self.plant(st)
        if not self.ensure_homed(st):
            return judge_tracking(st, None)
        if st.can_id == 11:
            from .pendulum_can11_p4 import play

            run = play(st, plant)
            result = judge_tracking(st, run)
            result["evidence"].update(plan_sha256=run["plan_sha256"], runner_commit=run["runner_commit"], samples=len(run["q"]))
            return result
        return judge_tracking(st, plant.tape("tape 1.0x", st.tape_rad, st.tape_leg_s))

    @staticmethod
    def _without_twin(twinned: Mapping[str, Any], gate: str = "") -> dict[str, str]:
        """The rack's installed slots this twin has no station for, each with why, worded for `gate`: a board gate (S1 S2 S5)
        awaits driver_moteus' board twin; every other gate (and R2 / R3) has no fitted mechanical twin.
        WHY never "no twin of this station" (the coordinator's contract with Codex, 2026-12-11): bam_roadmap 15f9be8 voids every older
        twin result of a station whose newer receipt says that, and a board twin is on its way."""
        why = (BOARD_TWIN_PENDING + " for this board in sim2real.hardware.pendulum_acceptance" if gate in BOARD_GATES else
               NO_MECHANICAL_TWIN + " (sim2real.hardware.pendulum_acceptance has none of record), so nothing here measures it")
        return {slot: f"{slot} ({unit}): {why}; this driver's twinned stations: {', '.join(sorted(twinned))}"
                for slot, unit in installed_rack_units().items() if slot not in twinned}

    def speed_ladder(self, st: Station, *, shared: bool = False) -> dict:
        plants = list(self.plants.values()) if shared else [self.plant(st)]
        units = {p.st.slot: p.st.unit for p in plants}
        traces = {p.st.slot: [] for p in plants}
        if not all(self.ensure_homed(p.st) for p in plants):
            return (judge_shared_bus(st, traces, expected_units=installed_rack_units(), observed_units=units,
                                     without_twin=self._without_twin(units)) if shared else judge_bus(st, None))
        runs = []
        for speed in SPEEDS:
            if shared:  # every station moving at once: the shared bus sees the sum of their regen
                rung = [p.tape(f"{p.st.deployment} {speed:g}x", p.st.tape_rad, p.st.tape_leg_s / speed, time_factor=speed) for p in plants]
                for plant, run in zip(plants, rung):
                    # The shared simulation starts each station's tape on the same rung boundary.
                    traces[plant.st.slot].append({**run, "t": run["t"] - run["t"][0]})
                n = min(len(r["voltage"]) for r in rung)
                rise = sum(np.asarray(r["voltage"][:n]) - p.st.bus_supply_v for r, p in zip(rung, plants))
                runs.append({"name": f"shared {speed:g}x", "time_factor": speed, "reason": "complete",
                             "voltage": st.bus_supply_v + rise, "t": rung[0]["t"][:n] - rung[0]["t"][0]})
            else:
                runs.append(plants[0].tape(f"ladder {speed:g}x", st.tape_rad, st.tape_leg_s / speed, time_factor=speed))
        gate = "R3" if shared else "P5"
        spike = max(peak_bus_voltage_v(runs) or st.bus_supply_v, st.bus_supply_v)
        limit = st.bus_supply_v + 0.5 * (spike - st.bus_supply_v) if gate in self._faults_for(st) else None
        if shared:
            return judge_shared_bus(st, traces, expected_units=installed_rack_units(), observed_units=units, max_v=limit, shared_runs=runs,
                                    without_twin=self._without_twin(units))
        return judge_bus(st, runs, limit, rungs_complete=all(r.get("reason") == "complete" for r in runs),
                         what="shared bus" if shared else "speed ladder")

    def _repeats(self, st: Station, gravity_scale: float, coulomb_scale: float, n: int, seed: int) -> list[np.ndarray]:
        """n plays of one tape on a fresh plant: run-to-run friction scatter (+-10 %) is the rack-against-itself floor's source."""
        out = []
        for i in range(n):
            varied = dataclasses.replace(st, coulomb_nm=st.coulomb_nm * coulomb_scale * (1.0 + 0.1 * np.random.default_rng(seed + i).normal()))
            twin = TwinStation(varied, (), backend=self.backend, seed=seed + i, gravity_scale=gravity_scale)
            twin.home()
            twin.zero = twin.raw() - twin.camera()  # WHY: the floor compares the motion, not each home's sub-mrad zero
            run = twin.tape("fidelity tape", -1.0, 0.8, dwell_s=0.5)
            out.append(np.asarray(run["q"]))
        return out

    def twin_facts(self, st: Station, gate: str) -> dict:
        """sim2real servo_gates facts on the twin: the 'real' is the twin plant with run-to-run scatter, the twin of record replays it."""
        faults = self._faults_for(st)
        real = self._repeats(st, 1.0, 1.0, 5, 100)
        mean = np.mean(real, axis=0)
        floor_mrad = 1000.0 * float(np.mean([np.sqrt(np.mean((r - mean) ** 2)) for r in real]))
        twin_gravity = 1.3 if ("P6" in faults and gate == "P6") else 1.0
        twin_coulomb = 4.0 if ("S6" in faults and gate == "S6") else 1.0
        record = self._repeats(st, twin_gravity, twin_coulomb, 1, 999)[0]
        twin_mrad = 1000.0 * float(np.sqrt(np.mean((record - mean) ** 2)))
        gain_error = None
        blind = {}
        if gate == "S6":
            gravity = self.gravity(st)
            measured = next((m["value"] for m in gravity["measurements"] if m["name"] == "m*g*r"), None)
            gain_error = None if measured is None else 100.0 * (measured - st.gravity_nm) / st.gravity_nm
            blind = encoder_blind_facts(st, self.backend, self.plant(st).hw)
        return {"floor": {"kind": "repeats", "repeats": len(real), "mrad": floor_mrad}, "twin_mrad": twin_mrad,
                "encoder_blind": blind, "drive_gain_error_pct": gain_error}

    def unit_twin(self, st: Station) -> dict:
        facts = self.twin_facts(st, "S6")
        result = judge_servo_gates(facts, ("T1", "T2", "T5", "T6"), st.stop_allocation_mrad)
        result["evidence"]["windup"] = facts["encoder_blind"]
        return result

    def station_fidelity(self, st: Station) -> dict:
        return judge_servo_gates(self.twin_facts(st, "P6"), ("T2",), st.stop_allocation_mrad)

    def thermal(self, st: Station) -> dict:
        plant = self.plant(st)
        history = []
        start = len(plant.runs)
        run = plant.run("thermal burst (d-axis, at standstill)", None, 60.0, heat_a=0.6 * st.config.get("servo.max_current_A", 10.0))
        current = 0.6 * st.config.get("servo.max_current_A", 10.0)
        history = [(current, plant.period_s)] * len(run["t"])
        predicted = plant.heat_model(history) + (plant.runs[start]["temp_c"][0] - plant.ambient_c)
        peak = float(np.max(run["winding_c"]))
        cap = peak - 5.0 if "S7" in plant.faults else None
        return judge_thermal(st, peak, float(run["temp_c"][-1]), predicted, cap)

    def ready(self, st: Station, *, cold: bool = False, power_cut: bool = False, crash: bool = False, guard_trip: bool = False,
              driver: Any = None) -> dict:
        """Tick robot_skills' PreflightCheck (the stock tree) on this twin and measure READY: the joint frame against the camera."""
        plant = self.plant(st)
        blackboard = {} if cold else {"calibrated": True, "homed": plant.zero is not None, "warmed_up": True, "electrical_checked": True}
        boot = None
        if cold:
            plant.power_cycle()
            plant.zero = None
        if power_cut:
            if plant.zero is None and plant.home() is None:
                return {"preflight": "FAILURE (could not home before the power cut)", "frame_error_deg": None}
            blackboard["homed"] = True
            driver.remember_boot(st)
            plant.power_cycle()
            boot = driver.board_boot_verdict()
        if crash:
            blackboard["faulted"] = True
        if guard_trip:
            plant.run("guard trip", None, 0.1)
            blackboard["faulted"] = True
        start = plant.t
        result = driver.preflight(blackboard)
        out = {"preflight": result, "frame_error_deg": plant.frame_error_deg(), "elapsed_s": round(plant.t - start, 3),
               "homed": plant.zero is not None}
        if boot is not None:
            out["boot"] = boot
        return out

    def duty(self, st: Station, minutes: float, every_min: float, fault_gate: str) -> dict:
        """S9 / P10: the duty cycle sampled: one tape every `every_min` of twin time, the heat carried across the gaps."""
        plant = self.plant(st)
        if not self.ensure_homed(st):
            return answer([measurement("homed", False)])
        samples = int(minutes / every_min) + 1
        fault_at = samples // 2 if fault_gate in plant.faults else None
        runs, errors, peaks = [], [], []
        zero_start = plant.zero
        for k in range(samples):
            run = plant.tape(f"duty {k * every_min:g} min", st.tape_rad, st.tape_leg_s, fault_at_s=0.2 if fault_at == k else None)
            runs.append(run)
            errors.append(peak_tracking_error_deg(run))
            peaks.append(float(np.max(run["winding_c"])))
            if k < samples - 1:
                plant.coast(every_min * 60.0)
        bottom_end = plant.home()
        faults = judge_faults(runs)
        drift_pct = 100.0 * abs(errors[-1] - errors[0]) / errors[0] if errors and errors[0] else None
        homing_drift = None if bottom_end is None or zero_start is None else 1000.0 * abs((bottom_end - st.bottom_rad) - zero_start)
        out = faults["measurements"] + [measurement("peak winding temperature", max(peaks), "degC", high=st.winding_cap_c)]
        if fault_gate == "S9":
            out.append(measurement("homing drift", homing_drift, "mrad", high=st.stop_allocation_mrad))
        else:
            out.append(measurement("tracking drift", drift_pct, "%", high=20.0))
        return answer(out, {"sampled": f"one tape every {every_min:g} min over {minutes:g} min of twin time", **faults["evidence"]})

    def stamped_state(self, st: Station, driver: Any) -> dict:
        from robot_behaviour_tree import session  # noqa: PLC0415

        name = driver.state_name(st)
        if "P11" not in self.plant(st).faults:
            driver.save_state(st)
        try:
            state = session.load_state(name)
            stamp = getattr(state, "stamp", None) or (getattr(state, "meta", None) or {}).get("saved_at")
        except Exception as error:  # noqa: BLE001 - not loading is the measurement
            return judge_stamped_state({"loads": False, "error": f"{type(error).__name__}: {error}"})
        saved = driver.saved_at.get(name)
        return judge_stamped_state({"loads": saved is not None, "stamp": stamp, "age_s": None if saved is None else
                                    round(time.time() - saved, 3), "name": name})


# =========================================================================== the rack: read-only, through the stock gated tools
class RackSource:
    """Every gate the real rack can answer without moving: identity, config, health, the stamped state; motion gates read a session.

    `record`: the rack record the config-check diffs against (bam_rack_twin records/one-dof-test-rack/deployment.json of record);
    `sessions`: {gate id: a rack_launch --out dir} already run by the rack's owners (the motion this driver never sends)."""

    mode = "real"

    def __init__(self, stations: Iterable[Station], *, record: str | Path | None = None, sessions: Mapping[str, str | Path] | None = None,
                 evidence_dir: str | Path | None = None, queries: int = 20) -> None:
        self.stations = list(stations)
        self.record = None if record is None else Path(record)
        self.sessions = {k: Path(v) for k, v in (sessions or {}).items()}
        self.queries = queries
        self.evidence = Path(evidence_dir) if evidence_dir else EVIDENCE / time.strftime("%Y-%m-%d", time.gmtime())
        self._diag: dict[str, dict] = {}
        self._ready: dict[str, dict] = {}

    def clock_s(self) -> float:
        return time.time()

    def _save(self, name: str, text: str) -> str:
        self.evidence.mkdir(parents=True, exist_ok=True)
        path = self.evidence / f"{time.strftime('%Y%m%dT%H%M%SZ', time.gmtime())}-{name}"
        path.write_text(text)
        return str(path)

    def diagnose(self, purpose: str, queries: int | None = None) -> dict:
        """moteus_servo.diagnostics diagnose on the rack adapter (gated: a held port or the rack's bus lock is a refusal), cached."""
        if purpose in self._diag:
            return self._diag[purpose]
        ids = sorted({1, 11, 12, 13, 14, 15} | {s.can_id for s in self.stations})
        command = [str(MOTEUS_SERVO / ".venv/bin/python"), "-m", "moteus_servo.diagnostics", "--bus-lock", str(RACK_BUS_LOCK),
                   "--expect-ids", ",".join(map(str, ids)), "--timeout", "60", "diagnose", "--device", RACK_ADAPTER,
                   "--range", "1", "16", "--queries", str(queries or self.queries)]
        env = {k: v for k, v in os.environ.items() if k != "VIRTUAL_ENV"}
        try:
            done = subprocess.run(command, cwd=MOTEUS_SERVO, env=env, capture_output=True, text=True, timeout=120)
        except (OSError, subprocess.TimeoutExpired) as error:
            out = {"error": f"{type(error).__name__}: {error}", "boards": {}, "command": " ".join(command)}
            self._diag[purpose] = out
            return out
        path = self._save(f"diagnose-{purpose}.jsonl", done.stdout)
        boards: dict[int, dict] = {}
        bus = {}
        for line in done.stdout.splitlines():
            try:
                record = json.loads(line)
            except ValueError:
                continue
            where = str(record.get("path", ""))
            if "/can/" not in where:
                if where.endswith("/can") and record.get("record") == "status":
                    bus = record
                continue
            can_id = int(where.rsplit("/", 1)[1])
            board = boards.setdefault(can_id, {"can_id": can_id, "status": {}})
            if record.get("record") == "entity":
                identity = record.get("identity") or {}
                found = str(record.get("hardware_id", "")).removeprefix("moteus:") or None
                # WHY keep a uuid over a serial form (2026-12-03, CAN 15 after a reboot: the diagnose listed the board as moteus:<uuid> AND as
                # moteus:sn:<serial>, and S1 read the serial against the uuid of record): the uuid, when reported, is the board's identity
                if found and (not str(board.get("uuid") or "") or str(board.get("uuid")).startswith("sn:") or not found.startswith("sn:")):
                    board["uuid"] = found
                board.update(firmware=identity.get("sw_version") or board.get("firmware"), model=identity.get("model") or board.get("model"))
                board.setdefault("uuid", None)
            elif record.get("record") == "status":
                part = str(record.get("name", "")).rsplit(": ", 1)[-1]
                if record.get("code") in BUS_BUSY_CODES:
                    board["busy"] = str(record.get("message") or record.get("code"))
                board["status"][part] = {"level": record.get("level"), "message": record.get("message"),
                                         "values": {v["key"]: v["value"] for v in record.get("values") or []},
                                         "measurements": {m["key"]: m.get("value") for m in record.get("measurements") or []}}
        out = {"boards": boards, "bus": bus, "evidence": path, "returncode": done.returncode, "command": " ".join(command),
               "stderr": done.stderr[-2000:]}
        self._diag[purpose] = out
        return out

    def identity(self, st: Station) -> dict:
        diag = self.diagnose("identity")
        board = diag["boards"].get(st.can_id)
        if board is not None and board.get("busy"):  # another process holds the bus: not checked (never a fail, never a pass)
            return not_run(f"the bus is busy, not checked: {board['busy']}", diagnose=diag.get("evidence"))
        if board is None:
            return judge_identity(st, None) | {"evidence": {"reason": f"CAN {st.can_id} did not answer", "diagnose": diag.get("evidence"),
                                                            "error": diag.get("error"), "bus": (diag.get("bus") or {}).get("message")}}
        one = (board["status"].get("id") or {}).get("level") == "ok"
        seen = {"can_id": st.can_id if one else None, "uuid": board.get("uuid"), "firmware": board.get("firmware"),
                "source": diag.get("evidence")}
        return judge_identity(st, seen)

    def config(self, st: Station) -> dict:
        """bam_rack_twin config-check (read-only, its own tolerance rules) against the rack record."""
        if self.record is None or not self.record.is_file():
            return not_run("no rack record given (--record): the config of record is bam_rack_twin's records/one-dof-test-rack")
        command = [str(RACK_TWIN / ".venv/bin/python"), "-m", "bam_rack_twin.hardware", "config-check", "--can-id", str(st.can_id),
                   "--record", str(self.record)]
        env = {k: v for k, v in os.environ.items() if k != "VIRTUAL_ENV"}
        env["BAM_RACK_BUS_LOCK"] = str(RACK_BUS_LOCK)
        try:
            done = subprocess.run(command, cwd=RACK_TWIN, env=env, capture_output=True, text=True, timeout=120)
        except (OSError, subprocess.TimeoutExpired) as error:
            return answer([measurement("config-check verdict OK", False)], {"error": f"{type(error).__name__}: {error}"})
        text = done.stdout + ("\n" + done.stderr if done.stderr else "")
        path = self._save(f"config-check-can{st.can_id}.txt", text)
        verdict = next((line.split("config:", 1)[1].strip() for line in done.stdout.splitlines()
                        if line.startswith(f"CAN {st.can_id} config:")), None)
        if verdict is None and ("holds the bus lock" in text or "busy" in text.lower()):
            # WHY not_run, not fail: another process holding the bus is "not checked" (pendulum_rack_check exit 3), never a pass
            return not_run("config-check refused: another process holds the bus (not checked)", output=path,
                           refused=text.strip().splitlines()[-1][:400])
        differing = [line.strip() for line in done.stdout.splitlines() if "MISMATCH" in line or "differs" in line or "UNREAD" in line]
        return answer([measurement("config-check verdict OK", verdict == "OK")],
                      {"verdict": verdict, "differing": differing[:20], "record": str(self.record), "output": path,
                       "returncode": done.returncode, **({"refused": text.strip().splitlines()[-1][:400]} if verdict is None and text.strip()
                                                         else {})})

    def diagnostics(self, st: Station) -> dict:
        """S5: mode stopped, no fault, every reply over `queries` queries, the bus error-active (the stock moteus diagnostics); and, when
        motion sessions were given, every run's fault channel clean over them (stock fault_codes: the gate's "over the run")."""
        diag = self.diagnose("health", self.queries)
        board = diag["boards"].get(st.can_id)
        if board is not None and board.get("busy"):
            return not_run(f"the bus is busy, not checked: {board['busy']}", diagnose=diag.get("evidence"))
        servo = (board or {}).get("status", {}).get("servo") or {}
        values, measured = servo.get("values") or {}, servo.get("measurements") or {}
        fault = str(values.get("fault", ""))
        low, high = st.bus_window_v
        out = [measurement("board status level", servo.get("level") == "ok"),
               measurement("fault code", 0 if fault.startswith("0 ") or fault == "0" else (None if not fault else 1), "1", high=0),
               measurement("reply loss", measured.get("reply_loss"), "%", high=0.0),
               measurement("bus voltage at rest", measured.get("voltage"), "V", low=low, high=high)]
        evidence = {"message": servo.get("message"), "mode": values.get("mode"), "queries": measured.get("queries"),
                    "temperature_c": measured.get("temperature"), "bus": (diag.get("bus") or {}).get("message"),
                    "diagnose": diag.get("evidence"), "check": "moteus_servo.diagnostics diagnose (robot_diagnostics io plugin)"}
        # WHY the sessions too (2026-12-09, the short suite): the twin's S5 judges the fault channel of every run it made; the rack's read
        # only a snapshot at rest, so a fault mid-ladder that cleared by the read passed. Every distinct session given is read once.
        folders = {str(path): gate for gate, path in self.sessions.items() if Path(path).is_dir() and not gate.startswith("_")}
        runs = [run for gate in folders.values() for run in (self.session(gate, st) or [])]
        if folders:
            faults = judge_faults(runs)
            out += [dict(m, name=f"over the run: {m['name']}") for m in faults["measurements"]]
            evidence.update(over_the_run={"sessions": sorted(folders), "runs": len(runs), **faults["evidence"]})
        return answer(out, evidence)

    def session(self, gate: str, st: Station) -> list[dict] | None:
        """A rack_launch --out dir's runs for this station: each runs/s*_can<id>_<kind>.npz with its .json (the runner's own log).
        WHY any kind (2026-12-02, Lane C): CAN 15's ladder plays the runner's ``waypoints`` kind, CAN 11's sweep ``samples``."""
        folder = self.sessions.get(gate) or self.sessions.get(f"{st.slot}.{gate}")
        if folder is None:
            return None
        runs = []
        for npz in sorted((folder / "runs").glob(f"s*_can{st.can_id}_*.npz")):
            data = np.load(npz)
            meta = {}
            if npz.with_suffix(".json").is_file():
                meta = json.loads(npz.with_suffix(".json").read_text())
            started = float(np.nanmin(data["wall"])) if "wall" in data.files and np.isfinite(data["wall"]).any() else None
            runs.append({"name": str(npz), "reason": meta.get("reason"), "observed_unit": meta.get("board_id"), "time_factor": meta.get("time_factor"), "kind": meta.get("kind"),
                         "args": meta.get("args") or {},
                         "started_utc": None if started is None else time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(started)),
                         **{k: data[k] for k in ("t", "wall", "q_target", "q", "tau", "voltage", "fault", "mode", "temp_c") if k in data.files}})
        return runs

    def gravity(self, st: Station) -> dict | None:
        """P1 from a session of the rack's own staircase (``--session P1=<out dir>``); None without one (a motion gate: not_run)."""
        runs = self.session("P1", st)
        if runs is None:
            return None
        out = judge_held_gravity(st, [r for r in runs if r.get("kind") == "staircase"], source=str(self.sessions.get("P1")))
        out["evidence"]["session_started_utc"] = min((r["started_utc"] for r in runs if r.get("started_utc")), default=None)
        return out

    def homing(self, st: Station) -> dict | None:
        """S4 from a session of HOMES staircase homes (``--session S4=<out dir>``): the home-sized staircases only."""
        runs = self.session("S4", st)
        if runs is None:
            return None
        sweeps = [r for r in runs if r.get("kind") == "gravity"]
        if sweeps:  # the sweep homes (homing_agent's winner), when the session flew them
            out = judge_sweep_homes(st, sweeps, source=str(self.sessions.get("S4")))
            out["evidence"]["session_started_utc"] = min((r["started_utc"] for r in runs if r.get("started_utc")), default=None)
            return out
        homes = [r for r in runs if r.get("kind") == "staircase"
                 and math.isclose(float(r["args"].get("amplitude_rad") or 0.0), STAIRCASE_HOME["amplitude_rad"])]
        out = judge_staircase_homes(st, homes, source=str(self.sessions.get("S4")))
        out["evidence"]["session_started_utc"] = min((r["started_utc"] for r in runs if r.get("started_utc")), default=None)
        return out

    def tracking(self, st: Station) -> dict:
        runs = self.session("P4", st)
        if not runs:
            return not_run("motion: this driver never moves the rack; run the 1.0x tape, then pass --session P4=<its out dir>",
                           command=ready_to_run(st).get("P4"))
        worst = max(runs, key=lambda r: peak_tracking_error_deg(r) or math.inf)
        complete = all(r.get("reason") == "complete" for r in runs)
        out = judge_tracking(st, worst)
        out["measurements"].append(measurement("every run complete", complete))
        out["evidence"].update(session=str(self.sessions.get("P4")), runs=len(runs),
                               session_started_utc=min((r["started_utc"] for r in runs if r.get("started_utc")), default=None))
        return answer(out["measurements"], out["evidence"])

    def _session_status(self, folder: Path | None, first_steps: int | None = None) -> tuple[bool | None, float | None]:
        """(every planned step complete, the session's start wall time) from its session.json; (None, None) without one. `first_steps`:
        only the plan's first N steps count (a bring-up followed by a deliberately crashed step, P9's, in the same session)."""
        if folder is None:
            return None, None
        try:
            doc = json.loads((Path(folder) / "session.json").read_text())
        except (OSError, ValueError):
            # WHY (2026-12-02, P9's SIGKILL): a killed session never writes its session.json, but each finished run wrote its own
            # runs/*.json; such a session did not complete, and its runs (in order) say which steps did
            runs = sorted(Path(folder).glob("runs/s*_can*_*.json")) if Path(folder).is_dir() else []
            runs = [r for r in runs if ".cam_" not in r.name]
            if not runs:
                return None, None
            reasons = [json.loads(r.read_text()).get("reason") for r in runs]
            walls = [float(np.nanmin(np.load(r.with_suffix(".npz"))["wall"])) for r in runs[:1] if r.with_suffix(".npz").is_file()
                     and "wall" in np.load(r.with_suffix(".npz")).files]
            done = first_steps is not None and len(reasons) >= (first_steps + 1) // 2 and all(
                x == "complete" for x in reasons[:(first_steps + 1) // 2])
            return (True if done else False), (walls[0] if walls else None)
        steps = [step for step in doc.get("steps", [])[:first_steps] if step.get("kind") != "pause"]
        complete = (doc.get("status") == "complete" or first_steps is not None) and bool(steps) and all(
            step.get("status") == "complete" for step in steps)
        return complete, (float(doc["start_wall"]) if doc.get("start_wall") is not None else None)

    def camera_track(self, gate: str, st: Station) -> dict | None:
        """A camera_track.py track (``--session S3=<track.json>`` / ``P3=``) for this station, or None."""
        path = self.sessions.get(gate) or self.sessions.get(f"{st.slot}.{gate}")
        if path is None:
            return None
        try:
            track = json.loads(Path(path).read_text())
        except (OSError, ValueError):
            return {"rows": [], "session": f"unreadable: {path}"}
        # WHY hand it over as recorded (2026-12-11): blanking another CAN id's rows here hid the case from the judge, and a missing can_id
        # read as "another CAN id"; camera_track_identity tells wrong (fail), missing (never a pass) and label (partial) apart
        return {**track, "session": track.get("session") or str(path)}

    def reboot(self, st: Station) -> dict | None:
        """The facts after a real reboot (``--session S8=<reboot receipt>``, reboot_check.py: boot stamps before / after, classify_boot,
        and the sessions before and after it), or None without a receipt."""
        path = self.sessions.get("S8") or self.sessions.get(f"{st.slot}.S8") or self.sessions.get(f"{st.slot}.P2")
        if path is None:
            return None
        try:
            receipt = json.loads(Path(path).read_text())
        except (OSError, ValueError) as error:
            return {"boot": None, "preflight": f"FAILURE (unreadable receipt: {error})", "frame_error_deg": None}
        if int(receipt.get("can_id") or -1) != st.can_id:
            return {"boot": None, "preflight": f"FAILURE (the receipt is CAN {receipt.get('can_id')}'s, not {st.can_id}'s)",
                    "frame_error_deg": None}
        before = after = None
        if receipt.get("before_session"):
            self.sessions[f"_before{st.can_id}"] = Path(receipt["before_session"])
            before = self.session(f"_before{st.can_id}", st)
        if receipt.get("after_session"):
            self.sessions[f"_after{st.can_id}"] = Path(receipt["after_session"])
            after = self.session(f"_after{st.can_id}", st)
        complete, started = self._session_status(Path(receipt["after_session"]) if receipt.get("after_session") else None,
                                                 receipt.get("after_bringup_steps"))
        out = ready_after_reboot(receipt, before, after, complete, started)
        board_ids = {stamp.get("board_id") for key in ("before", "after") for stamp in receipt.get(key, [])}
        out.update(receipt=str(path), before_session=receipt.get("before_session"), after_session=receipt.get("after_session"),
                   observed_unit=next(iter(board_ids)) if len(board_ids) == 1 else None)
        return out

    def thermal(self, st: Station) -> dict | None:
        """S7 from a bam_rack_twin thermal run (``--session S7=<canN_thermal.json>``, its _model.json beside it); None without one."""
        path = self.sessions.get("S7") or self.sessions.get(f"{st.slot}.S7")
        if path is None:
            return None
        path = Path(path)
        try:
            run = json.loads(path.read_text())
            model_path = path.with_name(path.stem + "_model.json")
            model = json.loads(model_path.read_text()) if model_path.is_file() else None
        except (OSError, ValueError):
            return judge_thermal_run(st, None, None, measured_utc=None)
        out = judge_thermal_run(st, run, model, measured_utc=path.stat().st_mtime)
        out["evidence"]["run"] = str(path)
        return out

    def duty(self, st: Station, gate: str, minutes: float) -> dict | None:
        """S9 / P10 from a duty-cycle session (``--session S9=<out dir>``): every run's fault channel (stock fault_codes), the board
        temperature under the winding cap (no motor thermistor on the rack: the board's is the bound), the span of the session against
        `minutes`, and S9's homing drift (first vs last home staircase) or P10's tracking drift (first vs last tape's peak error)."""
        runs = self.session(gate, st)
        if runs is None:
            return None
        faults = judge_faults(runs)
        walls = [float(np.nanmin(r["t"])) for r in runs if r.get("t") is not None and len(r["t"])]
        complete, started = self._session_status(self.sessions.get(gate) or self.sessions.get(f"{st.slot}.{gate}"))
        doc = {}
        try:
            doc = json.loads((Path(self.sessions.get(gate) or self.sessions.get(f"{st.slot}.{gate}")) / "session.json").read_text())
        except (OSError, ValueError, TypeError):
            pass
        span_min = None if doc.get("start_wall") is None or doc.get("end_wall") is None else (float(doc["end_wall"]) - float(doc["start_wall"])) / 60.0
        temps = [float(np.nanmax(r["temp_c"])) for r in runs if r.get("temp_c") is not None and np.isfinite(r["temp_c"]).any()]
        out = faults["measurements"] + [measurement("every planned step complete", bool(complete)),
                                        measurement("duty span", span_min, "min", low=minutes),
                                        measurement("peak board temperature", max(temps) if temps else None, "degC", high=st.winding_cap_c)]
        if gate == "S9":
            # WHY sweeps first (2026-12-03, CAN 15 on 24 V): the staircase bottom spreads 2-5 deg within one CAN 15 session (its static
            # friction ~ its 0.117 N.m gravity), so a clean 30 min run read 47 mrad of "drift"; S4 moved to sweep homes for the same reason.
            cap = SWEEP_HOME.get(st.can_id, SWEEP_HOME[11])["cap_nm"]
            groups = sweep_home_groups(runs, cap)
            sweep_zeros = [zero for group in groups for zero in group]
            if len(groups) >= 2:
                # WHY group means (2026-12-03): two single CAN 15 homes differ by ~7.8 mrad on noise alone (S4 sigma 5.5 mrad); three
                # per end cut that to ~4.5 mrad while a real slip between the groups still moves the difference whole.
                name = "homing drift (mean of the last vs the first sweep-home group)"
                bottoms = [float(np.mean(groups[0])), float(np.mean(groups[-1]))]
            elif len(sweep_zeros) >= 2:
                name, bottoms = "homing drift (first vs last sweep home)", sweep_zeros
            else:
                name, bottoms = "homing drift (first vs last home)", session_bottoms(runs)
            drift = None if len(bottoms) < 2 else 1000.0 * abs(bottoms[-1] - bottoms[0])
            out.append(measurement(name, drift, "mrad", high=st.stop_allocation_mrad))
        else:
            tapes = [r for r in runs if r.get("kind") in ("waypoints", "samples") and r.get("q_target") is not None]
            peaks = [peak_tracking_error_deg(r) for r in tapes]
            drift = None if len(peaks) < 2 or not peaks[0] else 100.0 * abs(peaks[-1] - peaks[0]) / peaks[0]
            out.append(measurement("tracking drift (first vs last tape)", drift, "%", high=20.0))
        return answer(out, {**faults["evidence"], "session": str(self.sessions.get(gate) or self.sessions.get(f"{st.slot}.{gate}")),
                            "runs": len(runs)})

    def update_rollback(self, st: Station) -> dict | None:
        """P8 from a receipt (``--session P8=<json>``): {"previous_tree", "update_tree", "update_session", "rollback_session"}: the runner
        updated to a new pinned tree and brought the station up (its session complete), then rolled back to the previous tree and brought
        it up again. A rollback not run is not_run (partial), never a pass."""
        path = self.sessions.get("P8") or self.sessions.get(f"{st.slot}.P8")
        if path is None:
            return None
        try:
            receipt = json.loads(Path(path).read_text())
        except (OSError, ValueError):
            receipt = {}
        upd, upd_start = self._session_status(Path(receipt["update_session"]) if receipt.get("update_session") else None)
        rb, rb_start = self._session_status(Path(receipt["rollback_session"]) if receipt.get("rollback_session") else None)
        trees = receipt.get("previous_tree"), receipt.get("update_tree")
        return answer([measurement("a new pinned runner tree (update != previous)", all(trees) and trees[0] != trees[1]),
                       measurement("bring-up after the update: its session complete", bool(upd)),
                       measurement("bring-up after the rollback: its session complete, after the update's",
                                   None if not receipt.get("rollback_session") else bool(rb) and (rb_start or 0) > (upd_start or 0),
                                   outcome=None if receipt.get("rollback_session") else "not_run")],
                      {**receipt, "receipt": str(path)})

    def boot_stamp_now(self, st: Station) -> dict | None:
        """One live boot stamp (query only, the rack lock shared and non-blocking); None when the bus stays busy or the board is silent."""
        rows = board_io("stamp", st)
        return rows[-1] if isinstance(rows, list) and rows else None

    def ready_evidence(self, st: Station) -> dict:
        """Is the station READY now without moving it? Only from a real bring-up after its last reboot (the S8 receipt and the session
        after it: frame kept, bring-up complete) AND a live boot stamp that classifies SAME_BOOT against the receipt's stamp after the reboot
        (robot_diagnostics classify_boot: the boards kept power since). Anything else is not READY (PreflightCheck would have to move)."""
        if st.deployment in self._ready:
            return self._ready[st.deployment]
        facts = self.reboot(st)
        out: dict[str, Any] = {"ready": False}
        if facts is None:
            out["why"] = "no READY evidence: no reboot receipt and bring-up session after it (--session S8=<receipt>)"
        elif facts.get("preflight") != "SUCCESS" or facts.get("frame_error_deg") is None or facts["frame_error_deg"] > 1.0:
            out["why"] = f"the bring-up after the last reboot is not READY: {facts.get('preflight')}, frame {facts.get('frame_error_deg')} deg"
        else:
            receipt = json.loads(Path(self.sessions.get("S8") or self.sessions.get(f"{st.slot}.S8")).read_text())
            after = (receipt.get("after") or [None])[-1]
            now = self.boot_stamp_now(st)
            verdict = None
            if after and now:
                from robot_diagnostics.stock.boot import BootStamp, classify_boot  # noqa: PLC0415  WHY lazy: the checks layer
                verdict = classify_boot(BootStamp.from_dict(after), BootStamp.from_dict(now)).verdict.value
            out.update(boot_now=now, boot_since_ready=verdict, after_session=facts.get("after_session"),
                       ready=verdict == "SAME_BOOT", why=None if verdict == "SAME_BOOT" else
                       f"the boards' boot since the READY evidence: {verdict or 'unread (bus busy or silent)'}")
        self._ready[st.deployment] = out
        return out

    def warm_up_evidence(self, st: Station, time_factor: float) -> dict:
        """The electrical ramp from a real ladder session (``--session P5=<out dir>``) run after the station's last reboot; refused
        otherwise (a power cycle undoes the electrical check: PreflightCheck's own rule)."""
        ready = self.ready_evidence(st)
        runs = (self.session("P5", st) or []) + (self.session("P4", st) or [])  # any ladder play of either session, after the reboot
        reboot = _utc((json.loads(Path(self.sessions.get("S8") or self.sessions.get(f"{st.slot}.S8")).read_text()) or {})
                      .get("reboot_sent_utc")) if (self.sessions.get("S8") or self.sessions.get(f"{st.slot}.S8")) else None
        after = [r for r in runs if r.get("started_utc") and reboot is not None and (_utc(r["started_utc"]) or 0) > reboot]
        if not ready.get("ready") or not after:
            return {"ok": False, "reason": ready.get("why") or "no ladder session (P5) after the last reboot: the electrical ramp is not proved"}
        worst = max(after, key=lambda r: peak_tracking_error_deg(r) or 0.0)
        return {"ok": True, "peak_tracking_error_deg": peak_tracking_error_deg(worst), "max_tracking_error_deg": st.max_tracking_error_deg,
                "peak_bus_voltage_v": peak_bus_voltage_v(after), "max_bus_voltage_v": st.max_bus_voltage_v,
                "evidence": f"P5 session runs after the reboot ({len(after)}), time factor {time_factor:g} asked"}

    def power_cut(self, st: Station) -> dict | None:
        """P7's facts from p7_power_cut.py's receipt (``--session P7=<receipt>``: a person unplugs and replugs the rack's power; query
        only): REBOOTED, stopped and fault-free after, the position unchanged through the cut (the frame kept), and the time from the
        power coming back to that read. None without a receipt."""
        path = self.sessions.get("P7") or self.sessions.get(f"{st.slot}.P7")
        if path is None:
            return None
        try:
            board = (json.loads(Path(path).read_text()).get("boards") or {}).get(str(st.can_id)) or {}
            receipt = json.loads(Path(path).read_text())
        except (OSError, ValueError):
            board, receipt = {}, {}
        q0 = [float(r["q_rev"]) for r in board.get("q_before") or []]
        q1 = [float(r["q_rev"]) for r in board.get("q_after") or []]
        last = (board.get("q_after") or [{}])[-1]
        ok = bool(last) and last.get("mode") == 0 and last.get("fault") == 0
        return {"boot": board.get("verdict"), "preflight": "SUCCESS" if ok else f"FAILURE (after the cut: {last or 'no answer'})",
                "frame_error_deg": None if not q0 or not q1 else abs(float(np.mean(q1)) - float(np.mean(q0))) * 360.0,
                "elapsed_s": receipt.get("ready_read_s"), "receipt": str(path), "back_utc": receipt.get("back_utc")}

    def crash(self, st: Station) -> dict | None:
        """P9 from p9_crash.py's receipt (``--session P9=<receipt.json>``) and the two sessions it names; None without one."""
        path = self.sessions.get("P9") or self.sessions.get(f"{st.slot}.P9")
        if path is None:
            return None
        try:
            receipt = json.loads(Path(path).read_text())
        except (OSError, ValueError):
            return judge_crash_recovery(None, None, None, None)
        if int(receipt.get("can_id") or -1) != st.can_id:
            return judge_crash_recovery(None, None, None, None)
        crashed, _ = self._session_status(Path(receipt["crash_session"]) if receipt.get("crash_session") else None)
        recovered, started = self._session_status(Path(receipt["recover_session"]) if receipt.get("recover_session") else None)
        out = judge_crash_recovery(receipt, crashed, recovered, started)
        out["evidence"]["receipt"] = str(path)
        return out

    def held_out(self, st: Station, gate: str = "P6") -> tuple[dict | None, dict, str | None]:
        """(the station's held-out record or None, its FIDELITY_RECORDS entry, a reason when it cannot be read)."""
        entry = dict(FIDELITY_RECORDS.get(st.deployment) or {})
        path = self.sessions.get(gate) or self.sessions.get(f"{st.slot}.{gate}") or self.sessions.get("P6") or entry.get("verdict")
        if path is None:
            return None, entry, None
        if entry.get("twin_of_record") == "module:TWIN":
            entry["twin_of_record"] = getattr(_module_of(st.deployment), "TWIN", None)
        try:
            return held_out_record(path, entry), entry, None
        except (OSError, ValueError, KeyError, TypeError) as error:
            return None, entry, f"{path}: {type(error).__name__}: {error}"

    def fidelity(self, st: Station) -> dict | None:
        """P6 on the rack from the station's held-out verdict of record (FIDELITY_RECORDS; ``--session P6=<json>`` overrides): judge_held_out.
        None when the station has none (a motion gate: not_run); a named verdict that cannot be read fails closed."""
        record, entry, error = self.held_out(st, "P6")
        if record is None and error is None:
            return None
        if error:
            return answer([measurement("held-out fidelity record", None)], {"reason": f"unreadable verdict (fail closed): {error}"})
        return judge_held_out(record, entry.get("twin_of_record"), under_floor_note=entry.get("under_floor_note", ""))

    def unit_twin(self, st: Station, drive_gain_error_pct: float | None = None) -> dict | None:
        """S6 on the rack: sim2real.metrics.servo_gates.evaluate (T1 T2 T5 T6) on facts from the record: T1 the floor's repeats, T2 the
        pooled split (or the pooled ratio), T5 the camera finding of record, T6 the P1 session's gain against a KNOWN mass only; the
        verdict's provenance (sha, twin of record, plays after the freeze, age) must hold too."""
        record, entry, error = self.held_out(st, "S6")
        if record is None and error is None:
            return None
        if error:
            return answer([measurement("held-out fidelity record", None)], {"reason": f"unreadable verdict (fail closed): {error}"})
        provenance = judge_held_out(record, entry.get("twin_of_record"))["measurements"][:5]
        pooled = record.get("pooled") or {}
        doc = json.loads(Path(record["path"]).read_text())
        if "rungs" in doc:
            floors = [r["floor"]["deg"] for r in doc["rungs"] if (r.get("floor") or {}).get("deg")]
            twins = [r["twin"]["cell_rms_deg"] for r in doc["rungs"] if (r.get("twin") or {}).get("cell_rms_deg")]
            floor_deg = float(np.sqrt(np.mean(np.square(floors)))) if floors else None
            twin_deg = float(np.sqrt(np.mean(np.square(twins)))) if twins else None
            split, repeats = None, record.get("floor_repeats")
        else:
            whole = doc.get("pooled") or {}
            floor_deg, twin_deg, split = whole.get("floor_deg"), whole.get("rms_deg"), (whole.get("t2") or {})
            split = {k: split[k] for k in ("moves_over_floor", "hold_offset_over_floor") if k in split} or None
            repeats = ((pooled.get("T1") or {}).get("judged") or [{}])[0].get("value")
        facts: dict[str, Any] = {"floor": None if floor_deg is None else {"kind": "repeats", "repeats": int(repeats or 0),
                                                                        "mrad": math.radians(floor_deg) * 1e3},
                                 "twin_mrad": None if twin_deg is None else math.radians(twin_deg) * 1e3}
        if split:
            facts["t2_split"] = split
        if entry.get("encoder_blind"):
            facts["encoder_blind"] = {k: v for k, v in entry["encoder_blind"].items() if k != "source"}
        if entry.get("known_mass") and drive_gain_error_pct is not None:
            facts["drive_gain_error_pct"] = drive_gain_error_pct
        gates = judge_servo_gates(facts, ("T1", "T2", "T5", "T6"), st.stop_allocation_mrad)
        return answer(provenance + gates["measurements"],
                      {**gates["evidence"], "record": record["path"], "twin": record.get("twin"), "facts": facts,
                       "encoder_blind_source": (entry.get("encoder_blind") or {}).get("source"),
                       "T6_input": ("the P1 session's gain against the CAD mass" if entry.get("known_mass") else
                                    "no known mass of record for this link (never weighed): T6 cannot be measured")})

    def speed_ladder(self, st: Station, *, shared: bool = False) -> dict:
        gate = "R3" if shared else "P5"
        stations = self.stations if shared else [st]
        traces = {s.slot: self.session(gate, s) or [] for s in stations}
        runs = [r for group in traces.values() for r in group]
        if not runs and shared:
            return not_run("no shared motion runs", missing_slots=sorted(installed_rack_units()))
        if not runs:
            return not_run(f"motion: this driver never moves the rack; run the ladder, then pass --session {gate}=<its out dir>",
                           command=ready_to_run(st).get(gate))
        if shared:
            # Session t is local to each run; only the recorded wall clocks establish concurrent motion.
            traces = {slot: [{**r, "wall": r.get("wall", [])} for r in group] for slot, group in traces.items()}
            observed = {}
            for slot, group in traces.items():
                units = {r.get("observed_unit") for r in group}
                observed[slot] = next(iter(units)) if len(units) == 1 else None
            out = judge_shared_bus(st, traces, expected_units=installed_rack_units(), observed_units=observed)
        else:
            out = judge_bus(st, runs, rungs_complete=all(r.get("reason") == "complete" for r in runs))
        out["evidence"].update(session=str(self.sessions.get(gate)),
                               session_started_utc=min((r["started_utc"] for r in runs if r.get("started_utc")), default=None))
        return out

    def fleet(self, st: Station) -> dict:
        """Robot Activity's view of the station (no new viewer: its sampler heartbeat and its fleet registry, which the router and the
        W&B robot-activity-fleet push read): the heartbeat's age, and the registry's brain against this host."""
        robot = f"rack_{st.slot}"
        out: dict[str, Any] = {"robot": robot, "host": os.uname().nodename, "heartbeat": str(ACTIVITY / robot / "latest.json")}
        try:
            beat = json.loads((ACTIVITY / robot / "latest.json").read_text())
            out.update(heartbeat_age_s=round(time.time() - float(beat["t"]), 1), heartbeat_robot=beat.get("robot"),
                       heartbeat_state=beat.get("state"))
            if beat.get("robot") != robot:
                out["heartbeat_age_s"] = None
        except (OSError, ValueError, KeyError, TypeError) as error:
            out.update(heartbeat_age_s=None, heartbeat_error=f"{type(error).__name__}: {error}")
        try:  # the deployed router's registry (robots.py FLEET), read as text: sim2real never imports the rig's packages
            text = ACTIVITY_REGISTRY.read_text()
            if f'"{robot}"' not in text:
                raise ValueError(f"{robot} is not in the registry")
            # the rack stations are built by one factory (_pendulum(name, can, ...)); its brain is theirs, else the robot's own block
            factory = f'_pendulum("{robot}"' in text and "def _pendulum" in text
            block = text[text.index("def _pendulum") if factory else text.index(f'"{robot}"'):]
            out["brain"] = block.split('brain="', 1)[1].split('"', 1)[0]
            out["registry"] = str(ACTIVITY_REGISTRY)
        except (OSError, ValueError, IndexError) as error:
            out.update(brain=None, registry_error=f"{type(error).__name__}: {error}")
        return out

    def stamped_state(self, st: Station, driver: Any) -> dict:
        from robot_behaviour_tree import session  # noqa: PLC0415

        name = driver.state_name(st)
        driver.save_state(st)
        fleet = self.fleet(st)
        try:
            session.load_state(name)
        except Exception as error:  # noqa: BLE001
            return judge_stamped_state({"loads": False, "error": f"{type(error).__name__}: {error}", "name": name}, fleet=fleet)
        saved = driver.saved_at.get(name)
        return judge_stamped_state({"loads": saved is not None, "age_s": None if saved is None else round(time.time() - saved, 3),
                                    "name": name, "path": str(session.state_dir(name) / "latest.json")}, fleet=fleet)


MOTION = {"S3", "S4", "S6", "S7", "S8", "S9", "P1", "P2", "P3", "P6", "P7", "P8", "P9", "P10", "R2"}


LANE_D = "/archive/datasets/bam_rig/rack_2026-12-02/acceptance_laned"
# WHY CAN 15's tree is the 12-09 rack-own-24v one (2026-12-11): tree_can15_b92731d29 was SUPERSEDED on 12-02 (its SUPERSEDED file: a
# same-station want bug), and every tree before 12-09 checks the bus against the arm's 36 V window (VOLT_RANGE 30-44 V), so on the
# rack's own 24 V supply its preflight refuses every session. tree_can11_98de9ed7d (bam_ws claude/rack-own-24v-1202) is the runner
# Milestone 2 uses on this rack: VOLT_RANGE (20, 28), OWN_SUPPLY, -if01; its rack_session takes --station can15 the same way.
LAUNCHER_TREES = {11: "/archive/datasets/bam_rig/rack_2026-12-02/lane_e_rt/tree_can11_963291413",
                  15: "/archive/datasets/bam_rig/rack_2026-12-09/tree_can11_98de9ed7d"}


# WHY its own plan (2026-12-11, Pendulum M1 S3 prerequisite (a)): CAN 15's holds plans (dat_holds_can15*.json) record no camera, and S3
# on the rack is the encoder against the D405's view of tag 2. Same shape as dat_holds_can11.json (the staircases whose holds give the
# still frames camera_fit reads), at CAN 15's own cap (0.5 N.m: its holds plans' cap, completed on the rack 2026-12-02 in
# can15_holds_2127; under the 1.5 N.m cap of record) and the camera that sees tag 2 (218622274411, rack-image-orientation centers.json).
S3_PLAN_CAN15: dict[str, Any] = {
    "cameras": ["218622274411"], "camera_mode": "mp4", "width": 1280, "height": 720, "fps": 15, "countdown_s": 5.0, "escalate": True,
    "realtime_loop": 1,
    "steps": [
        {"kind": "staircase", "can_id": 15, "cap_nm": 0.5, **STAIRCASE_P1, "label": "DAT S3 staircase can15 (+-1 rad, 0.2 rad/s, 1.5 s holds; D405 218622274411)"},
        {"kind": "pause", "seconds": 2.0},
        {"kind": "staircase", "can_id": 15, "cap_nm": 0.5, **STAIRCASE_HOME, "label": "DAT S3 staircase can15 (+-0.5 rad, 0.2 rad/s, 1.5 s holds; D405 218622274411)"},
    ],
}
S3_PLAN_CAN15_PATH = f"{LANE_D}/plans/dat_s3_can15.json"
CAMERA_TRACK = f"{LANE_D}/camera_track.py"
# WHY a frozen tools/camera_track.py for CAN 15's S3 (2026-12-11): Lane D's copy reads tag 2 from one edge of default corners (fit
# residual 1.22 deg on the archived 2026-11-15 capture against the judge's 0.5) and unwraps across play gaps (301.75 deg); sim2real
# d5833d0 reads four edges of contour-refined corners, wrapped about the circular mean (0.466 deg). Frozen like the judge (JUDGE_ENV):
# a read-only copy of that commit's file, so the track step cannot change under a run; the test holds it byte-equal to tools/.
CAMERA_TRACK_CAN15 = "/archive/datasets/bam_rig/rack_2026-12-11/camera_track_d5833d0/camera_track.py"

# WHY this P5 plan (2026-12-11, Pendulum M1: S3's PreflightCheck reads "a ladder session after the reboot" as its warm-up evidence):
# CAN 15's P5 of record is round 10's 36 V dev ladder (views/can15_ladder_2016: 0.1-1.0x, five repeats a rung, all complete, judged
# P5 on 12-02). One repeat a rung proves the same thing (every rung completes, peak bus under the board's ceiling) in a fifth of
# the time: each step here is that ladder's first repeat, field for field (its origin, minimum-jerk A -> B -> A legs, 1.5 N.m cap,
# the r8-can14-b2 controller), then its rest-return. The origin is in the board frame of 12-02 (bottom ~0.15-0.18 rad), so it is
# flown only after a homing that finds the bottom there (the CAN 15 session's frame gate, can15_bringup_p5/go.sh).
P5_RUNGS_CAN15 = ((0.1, 3.050), (0.2, 1.525), (0.4, 0.763), (0.6, 0.509), (0.8, 0.382), (0.9, 0.339), (1.0, 0.305))  # (fraction, leg s)


# pendulum_can15's TAPE_1X / CONTROLLER / CAP_NM, as plain numbers (WHY not imported: pendulum_can15 imports this module, so a
# module-level import here is circular; tests/test_pendulum_acceptance.py holds them equal)
P5_TAPE_CAN15 = {"origin_rad": 1.8497, "amplitude_rad": -3.3997, "dwell_s": 1.0, "cap_nm": 1.5}
P5_CONTROLLER_CAN15 = {"version": "r8-can14-b2", "kp_scale": 2.0, "kd_scale": 1.5,
                       "ff": {"ff_gravity_nm": 0.114, "ff_gravity_bottom_rad": 0.15, "ff_drive_torque_nm": 5.0169,
                              "ff_inertia_kg_m2": 0.004419, "ff_coulomb_nm": 0.0819, "ff_viscous_nm_per_rad_s": 0.00929,
                              "send_time_setpoint": 1.0, "stop_at_rest": 1.0, "trajectory_limits": "none"}}


def _p5_plan_can15() -> dict[str, Any]:
    tape, controller = P5_TAPE_CAN15, P5_CONTROLLER_CAN15
    common = {"kp_scale_cmd": controller["kp_scale"], "kd_scale_cmd": controller["kd_scale"], **controller["ff"]}
    steps: list[dict[str, Any]] = []
    for fraction, leg in P5_RUNGS_CAN15:
        steps.append({"kind": "waypoints", "can_id": 15, "cap_nm": tape["cap_nm"], "origin_rad": tape["origin_rad"],
                      "waypoints": f"{tape['amplitude_rad']:.4f}:{leg:.3f}:{tape['dwell_s']:.2f};0.0000:{leg:.3f}:{tape['dwell_s']:.2f}",
                      "label": f"DAT P5 can15 f{fraction:g} ladder (round 10 dev, repeat 1) {controller['version']}", **common,
                      # the ladder's own schedule record (rack_session's dry run requires all six; the 12-02 dev ladder's repeat 1)
                      "schedule": {"digest": "67ea07e9c88c0ae2", "version": "onedof-pendulum-ladder/1",
                                   "trajectory": f"can15_f{fraction:g}_repeat", "run": "1", "split": "repeat", "mode": controller["version"]}})
        steps.append({"kind": "pause", "seconds": 2.0})
    steps.append({"kind": "waypoints", "can_id": 15, "cap_nm": tape["cap_nm"], "origin_rad": 0.15, "waypoints": "0.0000:0.500:0.00",
                  "label": "rest-return can15", **common})
    return {"cameras": [], "camera_mode": "mp4", "width": 1280, "height": 720, "fps": 15, "countdown_s": 5.0, "escalate": True,
            "realtime_loop": 1, "steps": steps}


P5_PLAN_CAN15: dict[str, Any] = _p5_plan_can15()
P5_PLAN_CAN15_PATH = "/archive/datasets/bam_rig/rack_2026-12-11/can15_bringup_p5/plans/dat_p5_can15.json"
SIM2REAL_PYTHON = "/home/bam/bam_ws/src/core/sim2real/.venv/bin/python"
# the DAT runner beside sim2real (this module's docstring: robot_skills, robot_bt, robot_diagnostics, robot_metrics are not in its .venv).
# WHY a pinned sim2real (a git archive of a commit, read-only on /archive) and not the main checkout's src: that checkout's local main
# had diverged from origin/main on 2026-12-11 (9 local / 70 remote commits), and the rack's judge must not change under a run.
# WHY f1a4198 and not 58968c6 (2026-12-11, the roadmap coordinator / Zach): 58968c6's S3 passed other stations' tracks (the shoulder
# D405's serial, can_id 11, no identity, relabelled 12-02 shoulder tracks). f1a4198 is the first origin/main commit whose judge holds a
# track to this station (camera_track_identity: CAN id, the capture's stamps.npz serial, rows traced to the session's encoder runs, no
# twin evidence). A commit cannot name its own sha, so the pin is the judge commit; the test holds the frozen judge's source to this one
JUDGE_ENV = ("env -u VIRTUAL_ENV PYTHONPATH=/archive/datasets/bam_rig/rack_2026-12-11/sim2real_f1a4198/src:/home/bam/bam_ws/src/core/robot_skills/src:"
             "/home/bam/bam_ws/src/core/robot_behaviour_tree/src:/home/bam/bam_ws/src/core/robot_diagnostics/src:/home/bam/robot_metrics/src")


def twin_s3_track(st: Station, faults: Iterable[str] = ()) -> dict:
    """S3_PLAN_CAN15 played on the twin, as camera_track.py would write it: each staircase's encoder reading (q, board frame) against the
    camera stand-in (the physical angle, turned by the station's camera sign of record), one row per 15 fps frame. Proves the plan, the
    track and the rack's S3 judge together before the rack moves; the twin's S3 fault (the board's output sign flipped) must read red."""
    plant = TwinStation(st, faults=set(faults))
    sign = st.camera_sign_of_record or 1
    rows, wall = [], 0.0
    for step in (s for s in S3_PLAN_CAN15["steps"] if s["kind"] == "staircase"):
        run = plant.staircase(step["label"], step["amplitude_rad"], step["steps"], step["speed_rad_s"], step["hold_s"])
        t, q = np.asarray(run["t"]), np.asarray(run["q"])
        qd = np.gradient(q, t)
        every = max(1, int(round((1.0 / S3_PLAN_CAN15["fps"]) / plant.period_s)))  # type: ignore[attr-defined]
        for i in range(0, len(t), every):
            rows.append({"wall": wall + float(t[i]), "strip_deg": sign * math.degrees(float(run["q_camera"][i])), "tags": 1,
                         "q_rad": float(q[i]), "qd_rad_s": float(qd[i])})
        wall += float(t[-1]) + 2.0
    return {"schema": "rack-camera-track/1", "session": f"twin ({', '.join(sorted(faults)) or 'nominal'})", "serial": st.camera_serial,
            "can_id": st.can_id, "method": "twin: the physical angle as the camera stand-in",
            "capture": {"serials": [st.camera_serial] if st.camera_serial else [], "source": "the twin's camera stand-in is the station's D405"}, "reference": "none (a single tag: no plumb)",
            "frames_with_tags": len(rows), "rows": rows}


def ready_to_run(st: Station) -> dict[str, str]:
    """The exact command that measures each motion gate on the rack today (THESE MOVE THE RACK, except S8 and P7's reads): Lane E's
    launcher (the arm-sharing protocol, real-time loop; in its own unit) on Lane D's plans, or Lane D's no-motion scripts. A gate missing
    here has no real command yet."""
    tree = LAUNCHER_TREES.get(st.can_id)
    if tree is None:
        return {}
    unit = "systemd-run --user --slice=rig.slice --collect"
    launch = (f"{unit} env -u VIRTUAL_ENV {tree}/src/dev/bam_rack_twin/.venv/bin/python -m bam_rack_twin.hardware.rack_session "
              f"--station can{st.can_id} --owner 'Rack Lane D (CAN {st.can_id})' --speed-fraction 0.1")
    holds = f"{LANE_D}/plans/dat_holds_can{st.can_id}.json" if st.can_id == 11 else f"{LANE_D}/plans/dat_holds_can15_b.json"
    out = {"P1": f"{launch} --plan {holds} --out {LANE_D}/real/<new out dir>",
           "S4": f"{launch} --plan {holds} --out {LANE_D}/real/<new out dir>",
           "S8": f"python3 {LANE_D}/reboot_check.py {st.can_id} {LANE_D}/receipts/<receipt>.json --before <a holds session> --after <the "
                 "next holds session's out dir> (no motion), then the holds session above with that out dir",
           "P7": f"python3 {LANE_D}/p7_power_cut.py {LANE_D}/receipts/<receipt>.json (query only; a person unplugs and replugs the rack)"}
    if st.can_id == 11:
        out["S3"] = out["P3"] = (f"{launch} --plan {LANE_D}/plans/dat_holds_can11.json --out <dir> (records the D405), then "
                                 f"/home/bam/bam_ws/src/core/sim2real/.venv/bin/python {LANE_D}/camera_track.py <dir>/real-or-dir <track.json>")
        sweep = "/archive/datasets/bam_rig/rack_2026-11-30/can11_speed_sweep_v2"
        out["P4"] = out["P5"] = f"{launch.replace('--speed-fraction 0.1', '')} --plan {sweep}/plans/can11_speed_sweep_v2_real.json --out <dir>"
    else:
        # WHY no P3 here: tag 2 is a single tag with no plate reference, so the track proves tracking and sign, never a plumb
        out["S3"] = (f"{launch} --plan {S3_PLAN_CAN15_PATH} --out <dir> (records the D405 218622274411), then "
                     f"{SIM2REAL_PYTHON} {CAMERA_TRACK_CAN15} <dir> <track.json> --serial 218622274411 --can-id 15 --tag 2, then "
                     f"{JUDGE_ENV} {SIM2REAL_PYTHON} -m sim2real.hardware.pendulum_acceptance run pendulum_can15 --backend rack --only S3 "
                     "--session S3=<track.json> --session S8=<the reboot receipt> --session P5=<a ladder session after that reboot> (PreflightCheck's "
                     "READY and warm-up evidence; this driver never moves the rack)")
        out["P9"] = (f"{unit} python3 {LANE_D}/p9_crash.py 15 <B dir> {LANE_D}/receipts/<receipt>.json --recover-session <C dir>; "
                     f"{launch} --plan {LANE_D}/plans/dat_b_can15.json --out <B dir>; later {launch} --plan {LANE_D}/plans/dat_c_can15.json --out <C dir>")
        out["S9"] = f"{launch} --max-session-s 2400 --plan {LANE_D}/plans/dat_s9_can15_f0.1.json --out <dir>"
        # WHY the whole ladder, not 0.1x: P5 is the regen check up to the 1.0x rung (rack_session refuses it 21:00-06:00 MST)
        out["P5"] = (f"{launch.replace(' --speed-fraction 0.1', '')} --max-session-s 900 --plan {P5_PLAN_CAN15_PATH} --out <dir> (daytime; "
                     "after a READY bring-up on this boot: /archive/datasets/bam_rig/rack_2026-12-11/can15_bringup_p5/go.sh runs it)")
        out["P10"] = f"{launch.replace('--speed-fraction 0.1', '')} --max-session-s 7800 --plan {LANE_D}/plans/dat_p10_can15_f1.0.json --out <dir> (daytime)"
    return out


def p5_fraction(step: Mapping[str, Any]) -> float:
    """A ladder step's speed fraction, from its schedule's trajectory name (can15_f0.4_repeat -> 0.4)."""
    return float(step["schedule"]["trajectory"].split("_f", 1)[1].split("_", 1)[0])


def twin_p5_session(st: "Station", out_dir: str | Path, faults: Iterable[str] = (), *, start_wall: float = 1.0e9) -> Path:
    """P5_PLAN_CAN15 played on the CAN 15 twin and written in the rack runner's session layout (write_session), each run with its wall
    clock, so the rack's P5 judge (RackSource.speed_ladder) reads it like a real session. Each rung is the twin's tape (a raised-cosine
    0 -> A -> 0 from the bottom) at the plan's amplitude and leg: the same peak speed and travel as the runner's minimum-jerk A -> B -> A.
    The twin's P5 fault: the 1.0x rung does not complete (the runner's travel or fault stop)."""
    plant = TwinStation(st)
    plant.home()
    runs, wall = [], float(start_wall)
    rungs = [s for s in P5_PLAN_CAN15["steps"] if s["kind"] == "waypoints" and "schedule" in s]
    for step in rungs:
        amplitude, leg = (float(v) for v in step["waypoints"].split(";")[0].split(":")[:2])
        run = plant.tape(step["label"], amplitude, leg, time_factor=p5_fraction(step))
        t = np.asarray(run["t"], float)
        run = {**run, "kind": "waypoints", "args": {"can_id": st.can_id, "cap_nm": step["cap_nm"]}, "wall": wall + t - t[0]}
        if "P5" in set(faults) and step is rungs[-1]:
            run["reason"] = "travel guard"
        runs.append(run)
        wall += float(t[-1] - t[0]) + 2.0
    folder = write_session(out_dir, st.can_id, runs, start_wall=float(start_wall))
    for npz, run in zip(sorted((folder / "runs").glob("s*_can*_*.npz")), runs):  # write_session keeps no reason past "complete"
        meta = json.loads(npz.with_suffix(".json").read_text())
        meta["reason"] = run["reason"]
        npz.with_suffix(".json").write_text(json.dumps(meta, indent=1))
    return folder


def write_session(out_dir: str | Path, can_id: int, runs: Iterable[Mapping[str, Any]], *, start_wall: float | None = None) -> Path:
    """Runs in the rack runner's session layout (runs/sNN_can<id>_<kind>.npz + .json): a twin session the rack's scorers read like a
    real one (sim first: the procedure and its scorer are proved on the twin before the rack moves)."""
    folder = Path(out_dir)
    (folder / "runs").mkdir(parents=True, exist_ok=True)
    for i, run in enumerate(runs, start=1):
        stem = folder / "runs" / f"s{2 * i - 1:02d}_can{can_id}_{run.get('kind') or 'samples'}"
        arrays = {k: np.asarray(v) for k, v in run.items() if isinstance(v, np.ndarray)}
        np.savez(stem.with_suffix(".npz"), **arrays)
        stem.with_suffix(".json").write_text(json.dumps({"kind": run.get("kind"), "can_id": can_id, "reason": run.get("reason"),
                                                         "args": run.get("args") or {}, "twin": True}, indent=1))
    if start_wall is not None:  # the session's own record (session.json): its start and every step's status
        (folder / "session.json").write_text(json.dumps({"status": "complete", "start_wall": start_wall, "twin": True,
                                                         "steps": [{"kind": "staircase", "status": "complete"} for _ in (folder / "runs").glob("*.npz")]}))
    return folder


# =========================================================================== the driver robot_skills' DAT calls
class PendulumAcceptance:
    """`run_gate(gate_id) -> {status, evidence, measurements}` for a pendulum deployment, the rack, or the servo sub-assembly.

    Gate ids come as the acceptance tree names them: "S1" (the servo alone), "servo.S1" (in the pendulum), "P4", and on the rack
    "shoulder_pendulum.servo.S1", "wrist_pendulum.P4", "R1"."""

    def __init__(self, deployment: str, source: TwinSource | RackSource, stations: Iterable[Station]) -> None:
        self.deployment = deployment
        self.source = source
        self.stations = {s.deployment: s for s in stations}
        self.by_slot = {s.slot: s for s in self.stations.values()}
        self.saved_at: dict[str, float] = {}
        self._boot_seen: dict[str, int] = {}
        self.acceptance_mode = source.mode
        # WHY (2026-12-02, a rack `--ladder` run recorded S3 FAIL with nothing measured): when this driver refuses a motion the tree
        # asked for (PreflightCheck's Home on the rack), it says why here, and robot_skills' RunGate records not_run, not fail
        self.motion_refused = ""
        self.board_twin: Any = None  # driver_moteus' board twin for the rack slots without a station (twin only; driver() sets it)
        self.board_twin_pin: BoardTwinPin | None = None
        self.board_twin_gates: frozenset = frozenset({"S1"})
        self.board_twin_faults: frozenset = frozenset()
        self.board_twin_error = ""
        self.fitted_pin: FittedTwinPin | None = None  # Codex's fitted S3 / S4 for the servo slots (twin only; driver() sets it)
        self.fitted_faults: frozenset = frozenset()  # why the pinned board twin cannot answer (its commit is not the pin's): those gates read not_run
        self.replay_pin: ReplayTwinPin | None = None  # the servo slots' S6 by encoder replay (twin only; driver() sets it)

    def _refuse(self, why: str) -> bool:
        self.motion_refused = why
        return False

    # ---- robot_skills' DAT
    def run_gate(self, gate_id: str) -> dict:
        own = self.own_slot()
        if own and "." not in gate_id:
            # WHY (rack-s6, 2026-12-12): the slot's own servo deployment (one-dof-test-rack/<slot>) asks its tree's bare "S6"; unrouted it
            # fell through to the first station (CAN 11), the bug rack-s3-r2 fixed for slotted ids
            gate_id = f"{own}.{gate_id}"
        st, gate = self._route(gate_id)
        slot = gate_id.split(".")[0] if "." in gate_id else ""
        if st is None and slot in self.unmodelled_slots():
            if self.replay_pin is not None and gate in self.replay_pin.gates:
                return self._replay_gate(slot)
            if self.fitted_pin is not None and gate in self.fitted_pin.gates:
                return self._fitted_gate(slot, gate)
            if self.board_twin_error and gate in self.board_twin_gates:
                return not_run(self.board_twin_error, slot=slot)
            if self.board_twin is not None and gate in self.board_twin_gates:
                try:
                    board = dict(self.board_twin.run_gate(f"{slot}.{gate}"))
                except Exception as error:  # noqa: BLE001
                    # WHY not_run (06:06Z pinned run: MoteusDependencyError read as S1 fail on all four boards): a board twin
                    # that cannot run says nothing about the board
                    return not_run(f"harness: {type(error).__name__}: {error}", slot=slot,
                                   **({"provisional": self.board_twin_pin.provisional}
                                      if self.board_twin_pin and self.board_twin_pin.provisional else {}))
                if f"{slot}.{gate}.{UUID_MISMATCH}" in self.board_twin_faults and board.get("status") != "not_run":
                    # the injected fault: another board answers in this slot (its uuid, like R1's)
                    board["evidence"] = {**dict(board.get("evidence") or {}), "record_uuid": "deadbeef-0000-4000-8000-000000000000",
                                         "injected": f"{slot}.{gate}: another board's uuid in the slot"}
                full = station(slot).board_uuid_full if slot in STATION_BUILDERS else None
                return judge_board_twin(slot, installed_rack_units()[slot], board, self.board_twin_pin, full)
            return not_run(self.unmodelled_slots(gate)[slot])
        if st is None:
            return not_run(f"{gate_id}: no station of this driver answers it ({', '.join(self.stations)})")
        method = getattr(self, f"_gate_{gate}", None)
        if method is None:
            return not_run(f"{gate}: no check in this driver")
        return method(st)

    def _replay_gate(self, slot: str) -> dict:
        pin = self.replay_pin
        st = station(slot)
        scale = 4.0 if f"{slot}.S6" in self.fitted_faults else 1.0  # S6's injected fault: the twin's friction x4, this slot only
        try:
            raw = dict(replay_s6_runner(pin)(slot, st, friction_scale=scale))
        except Exception as error:  # noqa: BLE001  (a harness that cannot run says nothing about the station)
            return not_run(f"harness: {type(error).__name__}: {error}", slot=slot, source=REPLAY_SOURCE,
                           **({"provisional": pin.provisional} if pin.provisional else {}))
        raw.setdefault("friction_scale", scale)
        out = judge_replay_s6(slot, st, installed_rack_units()[slot], raw, pin)
        out["evidence"]["sim2real"] = sim2real_contains("HEAD")[1]  # the tree that ran the replay (its HEAD, and whether dirty)
        return out

    def own_slot(self) -> str:
        """The rack servo slot this driver's deployment IS (one-dof-test-rack/<slot>, a slot without a station here), else ""."""
        base, _, rest = self.deployment.partition("/")
        return rest if base == RACK and rest in self.unmodelled_slots() and rest in STATION_BUILDERS else ""

    def _fitted_gate(self, slot: str, gate: str) -> dict:
        pin = self.fitted_pin
        provisional = {"provisional": pin.provisional} if pin.provisional else {}
        contains, what = sim2real_contains(pin.sim2real_sha)
        if not contains:
            return not_run(f"the sim2real tree under test ({what}) does not contain the pinned {pin.sim2real_sha} cleanly: the fitted "
                           "diagnostics are not the pinned ones, so they answer nothing", slot=slot, **provisional)
        try:
            if gate == "S5":
                jammed = next((f.split(".")[0] for f in sorted(self.fitted_faults) if f.endswith(f".S5.{JAM}")), None)
                answer_ = dict(fitted_s5_runner(pin)(slot, overvoltage=f"{slot}.S5" in self.fitted_faults, jammed_slot=jammed))
            else:
                run = fitted_gate_runner(pin)
                answer_ = dict(run(gate, slot, station(slot), fault=gate if f"{slot}.{gate}" in self.fitted_faults else None))
        except Exception as error:  # noqa: BLE001  (a harness that cannot run says nothing about the station)
            return not_run(f"harness: {type(error).__name__}: {error}", slot=slot, **provisional)
        return judge_fitted(slot, gate, station(slot), installed_rack_units()[slot], answer_, pin)

    def fitted_r2(self) -> tuple[dict[str, dict], dict[str, str]]:
        """R2's servo slots on the twin: ({slot: credited answer} of the hardstop slots the pinned fitted twin brought up, {slot: why
        not_run} of the rest). Without R2 in $SIM2REAL_FITTED_TWIN every servo slot keeps unmodelled_slots' reason (today's not_run)."""
        unmodelled = self.unmodelled_slots()
        pin = self.fitted_pin
        if pin is None or "R2" not in pin.gates or isinstance(self.source, RackSource):
            return {}, unmodelled
        answers, why = {}, {}
        provisional = {"provisional": pin.provisional} if pin.provisional else {}
        contains, what = sim2real_contains(pin.sim2real_sha)
        for slot, reason in unmodelled.items():
            if slot not in R2_FITTED_SLOTS:
                why[slot] = f"{slot} ({installed_rack_units()[slot]}): {FREE_JOINT_R2}" if slot in STATION_BUILDERS else reason
                continue
            if not contains:
                why[slot] = (f"{slot}: the sim2real tree under test ({what}) does not contain the pinned {pin.sim2real_sha} cleanly: the "
                             "fitted R2 is not the pinned one, so it answers nothing")
                continue
            try:
                raw = dict(fitted_r2_runner(pin)(slot, station(slot), moved=f"{slot}.R2" in self.fitted_faults))
            except Exception as error:  # noqa: BLE001  (a harness that cannot run says nothing about the station)
                why[slot] = f"{slot}: harness: {type(error).__name__}: {error}"
                continue
            out = judge_fitted(slot, "R2", station(slot), installed_rack_units()[slot], raw, pin)
            if out["status"] == "not_run":
                why[slot] = f"{slot}: {out['evidence'].get('reason') or 'the fitted R2 did not run'}"
                continue
            out["evidence"] = {**out["evidence"], **provisional}
            answers[slot] = out
        return answers, why

    def fitted_r3(self, st: Station) -> dict | None:
        """R3 with every installed station moving (rack-r3-fitted): the pendulums' tapes as speed_ladder plays them, and each servo slot
        on its fitted plant (fitted_r3_runner), rung by rung on one shared bus (shared_bus). None without R3 in $SIM2REAL_FITTED_TWIN
        (speed_ladder answers, today's not_run for the servo slots). Faults: "<slot>.R3" a spike from that slot's board on the shared bus,
        "<slot>.R3.jam" that slot clamped by simulated stops; each fails only its slot's rows (and the rack's shared rows)."""
        pin = self.fitted_pin
        if pin is None or "R3" not in pin.gates or isinstance(self.source, RackSource):
            return None
        source, limit_v = self.source, st.max_bus_voltage_v
        plants = list(source.plants.values())
        units = {p.st.slot: p.st.unit for p in plants}
        traces: dict[str, list[dict]] = {p.st.slot: [] for p in plants}
        if all(source.ensure_homed(p.st) for p in plants):
            for speed in SPEEDS:
                for p in plants:  # as speed_ladder: each pendulum's tape starts on the same rung boundary
                    run = p.tape(f"{p.st.deployment} {speed:g}x", p.st.tape_rad, p.st.tape_leg_s / speed, time_factor=speed)
                    traces[p.st.slot].append({**run, "t": run["t"] - run["t"][0]})
        provisional = {"provisional": pin.provisional} if pin.provisional else {}
        contains, what = sim2real_contains(pin.sim2real_sha)
        roster = installed_rack_units()
        answers, why, extra = {}, {}, {}
        for slot, reason in self.unmodelled_slots().items():
            if slot not in STATION_BUILDERS:
                why[slot] = reason
                continue
            if not contains:
                why[slot] = (f"{slot}: the sim2real tree under test ({what}) does not contain the pinned {pin.sim2real_sha} cleanly: the "
                             "fitted R3 is not the pinned one, so it answers nothing")
                continue
            try:
                raw = dict(fitted_r3_runner(pin)(slot, station(slot), jammed=f"{slot}.R3.{JAM}" in self.fitted_faults))
            except Exception as error:  # noqa: BLE001  (a harness that cannot run says nothing about the station)
                why[slot] = f"{slot}: harness: {type(error).__name__}: {error}"
                continue
            if raw.get("status") == "not_run":
                why[slot] = f"{slot}: {(raw.get('evidence') or {}).get('reason') or 'the fitted R3 did not run'}"
                continue
            traces[slot] = [dict(r) for r in raw.pop("runs", None) or []]
            answers[slot], units[slot] = raw, (raw.get("evidence") or {}).get("record_uuid")
        # "<slot>.R3": that board's spike on the shared bus at its own 1.0x peak, over max_bus_voltage_v on the bus and on its own trace
        for slot in sorted(answers):
            if f"{slot}.R3" in self.fitted_faults and traces[slot]:
                last = len(traces[slot]) - 1
                runs = {s: group[last] for s, group in traces.items() if len(group) > last}
                bus = shared_bus(runs, st.bus_supply_v)
                own = traces[slot][last]
                v = np.array(own["voltage"], dtype=float)
                at = int(np.argmax(v))
                on_bus = float(np.interp(own["t"][at], bus["t"], bus["voltage"]))
                add = max(limit_v + R3_SPIKE_OVER_V - on_bus, limit_v + R3_SPIKE_OVER_V - v[at])
                v[at:at + R3_SPIKE_SAMPLES] += add
                traces[slot][last] = {**own, "voltage": v}
                extra.setdefault(slot, {})["injected"] = f"{slot}.R3: a {add:.1f} V spike from this board on the shared bus at {own['t'][at]:.3f} s of the 1.0x rung"
        shared_runs, rungs = [], []
        for idx, speed in enumerate(SPEEDS):
            runs = {s: group[idx] for s, group in traces.items() if len(group) > idx}
            if not runs:
                continue
            bus = shared_bus(runs, st.bus_supply_v)
            shared_runs.append({"name": f"shared {speed:g}x", "time_factor": speed, "reason": "complete", "t": bus["t"],
                                "voltage": bus["voltage"]})
            rungs.append({"time_factor": speed, "shared_peak_v": round(float(np.max(bus["voltage"])), 4), "peak_from": bus["peak_from"],
                          "station_peak_v": {s: round(v, 4) for s, v in bus["station_peak_v"].items()}})
        spike = max([r["shared_peak_v"] for r in rungs] or [st.bus_supply_v])
        # the pendulums' own "R3" fault (the limit under the spike), as speed_ladder injects it
        limit = st.bus_supply_v + 0.5 * (spike - st.bus_supply_v) if "R3" in source._faults_for(st) else None
        out = judge_shared_bus(st, traces, expected_units=roster, observed_units=units, max_v=limit,
                               shared_runs=shared_runs if shared_runs else None, without_twin=why)
        rows, slots = list(out["measurements"]), out["evidence"]["slots"]
        judged_v = limit_v if limit is None else limit
        not_moving = []
        for slot, group in traces.items():
            moved = bool(group) and all(np.ptp(np.asarray(r["q_target"], dtype=float)) > 0 and np.ptp(np.asarray(r["q"], dtype=float))
                                        >= R3_MOVED_FRACTION * np.ptp(np.asarray(r["q_target"], dtype=float)) for r in group)
            if not moved:
                not_moving.append(slot)
            own_peak = peak_bus_voltage_v(group) if group else None
            rows += [measurement(f"{slot}: moved on every rung", moved),
                     measurement(f"{slot}: own bus voltage", own_peak, "V", high=judged_v)]
        for slot, raw in answers.items():
            judged = judge_fitted(slot, "R3", station(slot), roster[slot], raw, pin)
            judged["evidence"] = {**judged["evidence"], **extra.get(slot, {}), **provisional}
            rows += [dict(m, name=f"{slot}: {m['name']}") for m in judged["measurements"]]
            slots[slot]["evidence"] = judged["evidence"]
            slots[slot]["fitted_status"] = judged["status"]
        for slot in slots:
            if slot in why:
                slots[slot]["status"] = "not_run"
                continue
            mine = [m for m in rows if m["name"].startswith(f"{slot}: ")]
            status = answer(mine)["status"]
            carried = slots[slot].get("fitted_status")
            # WHY the worse of the two: the delegate's status is carried unchanged unless this rack's own rows for the slot fail
            slots[slot]["status"] = carried if carried in ("fail", "partial") and status != "fail" else status
        evidence = {**out["evidence"], "fitted": {
            "sim2real": pin.sim2real_sha, "slots": sorted(answers), "source": FITTED_SOURCE["R3"], "caveats": FITTED_CAVEATS["R3"],
            "free_slots": FREE_JOINT_R3, "rungs": rungs, "not_moving": not_moving, "max_bus_voltage_v": judged_v,
            "shared_peak_from": max(rungs, key=lambda r: r["shared_peak_v"])["peak_from"] if rungs else None, **provisional}}
        return answer(rows, evidence)

    def unmodelled_slots(self, gate: str = "") -> dict[str, str]:
        """The rack's installed slots this driver has no station (no twin) for, each with why for `gate`. Empty off the rack."""
        if self.deployment.split("/")[0] != RACK:
            return {}
        return TwinSource._without_twin(self.by_slot, gate)

    def _route(self, gate_id: str) -> tuple[Station | None, str]:
        parts = gate_id.split(".")
        gate = parts[-1]
        # WHY (rack-s3-r2, 2026-12-11): a slotted id whose slot has no station here must never fall through to the first station. It
        # did: the 05:04Z rack twin receipt scored shoulder_free/.../wrist_hardstop S1-S4 on CAN 11's twin (wrist_free.S1 "passed"
        # with CAN 11's uuid; three S3s "failed" re-stepping CAN 11 to where it already stood)
        if len(parts) > 1 and parts[0] in self.unmodelled_slots():
            return None, gate
        slot = parts[0] if len(parts) > 1 and parts[0] in self.by_slot else None
        if slot:
            return self.by_slot[slot], gate
        if gate.startswith("R"):
            return next(iter(self.stations.values())), gate
        return self.stations.get(self.deployment.split("/")[0]) or next(iter(self.stations.values())), gate

    def unit(self) -> dict:
        own = self.own_slot()
        # WHY the slot's station for its own deployment (rack-s6): its result is read back by the rack through the slot's unit
        # (robot_skills links.latest_for_unit), so it must carry that unit's serial
        st = station(own) if own else self.stations.get(self.deployment.split("/")[0])
        if st is None:
            return {}
        config = json.dumps(dict(sorted(st.config.items())), sort_keys=True)
        return {"firmware": st.firmware, "config_hash": "sha256:" + hashlib.sha256(config.encode()).hexdigest()[:16],
                "station": f"{RACK}:{st.slot}" + (" (twin)" if self.acceptance_mode == "twin" else ""), "serial": st.unit}

    def clock_s(self) -> float:
        return self.source.clock_s()

    # ---- robot_bt's driver protocol (PreflightCheck)
    def home(self) -> bool:
        if isinstance(self.source, RackSource):
            # WHY: this driver never moves the rack; it answers Home only from a real bring-up after the last reboot with the boards kept
            # powered since (RackSource.ready_evidence), else refuses (not_run, never a fail of the robot)
            missing = [e for e in (self.source.ready_evidence(st) for st in self.stations.values()) if not e.get("ready")]
            if not missing:
                return True
            return self._refuse(f"this driver never moves the rack; not READY from evidence: {missing[0].get('why')}")
        # WHY always home here: the tree (EnsureHomed, HandlePowerCycle) decides WHEN; a stale zero after a power cut is the fault
        return all(self.source.plant(st).home() is not None for st in self.stations.values())

    def calibrate(self) -> bool:
        if isinstance(self.source, RackSource):  # the rack's calibration is its frame of record, kept through the last reboot
            missing = [e for e in (self.source.ready_evidence(st) for st in self.stations.values()) if not e.get("ready")]
            return True if not missing else self._refuse(f"this driver never moves the rack (calibrate): {missing[0].get('why')}")
        return True

    def execute_joint_trajectory(self, name: str, time_factor: float) -> dict:
        if isinstance(self.source, RackSource):
            answers = [self.source.warm_up_evidence(st, float(time_factor)) for st in self.stations.values()]
            if not all(a.get("ok") for a in answers):
                self._refuse(f"this driver never moves the rack (warm-up): {next(a['reason'] for a in answers if not a.get('ok'))}")
                return {"ok": False, "reason": "this driver never moves the rack"}
            return {"ok": True, "peak_tracking_error_deg": max(a["peak_tracking_error_deg"] for a in answers),
                    "max_tracking_error_deg": min(a["max_tracking_error_deg"] for a in answers),
                    "peak_bus_voltage_v": max(a["peak_bus_voltage_v"] for a in answers),
                    "max_bus_voltage_v": min(a["max_bus_voltage_v"] for a in answers)}
        answers = [self.source.warm_up(st, float(time_factor)) for st in self.stations.values()]
        if not all(a.get("ok") for a in answers):
            return {"ok": False}
        return {"ok": True, "peak_tracking_error_deg": max(a["peak_tracking_error_deg"] for a in answers),
                "max_tracking_error_deg": min(a["max_tracking_error_deg"] for a in answers),
                "peak_bus_voltage_v": max(a["peak_bus_voltage_v"] for a in answers),
                "max_bus_voltage_v": min(a["max_bus_voltage_v"] for a in answers)}

    def recover_to_ready(self) -> bool:
        from robot_skills.skills.recover.recovery import recover_to_ready  # noqa: PLC0415

        def execute() -> dict:
            if isinstance(self.source, RackSource):
                return {"result": "REFUSED: this driver never moves the rack"}
            for st in self.stations.values():
                plant = self.source.plant(st)
                if "P9" in plant.faults:
                    return {"result": "FAILED (injected: recover_to_ready returns False)"}
                plant.run("recover: stop, then hold", None, 0.3)
                if not self.source.ensure_homed(st):
                    return {"result": "NOT HOMED"}
                plant.run("recover: to ready", None, 1.0, hold=st.bottom_rad)
            return {"result": "READY"}

        return recover_to_ready(execute).ready is True

    def remember_boot(self, st: Station) -> None:
        if isinstance(self.source, TwinSource):
            self._boot_seen[st.deployment] = self.source.plant(st).boot

    def board_boot_verdict(self) -> str:
        """robot_diagnostics stock.boot.classify_boot on the boards' (uuid, uptime) reads: the leaf BoardsKeptPowerSinceHoming asks it."""
        if isinstance(self.source, RackSource):
            # a live boot stamp against the READY evidence's (classify_boot); UNKNOWN when there is none: fails safe (re-home)
            verdicts = [self.source.ready_evidence(st).get("boot_since_ready") for st in self.stations.values()]
            return "REBOOTED" if "REBOOTED" in verdicts else "SAME_BOOT" if verdicts and all(v == "SAME_BOOT" for v in verdicts) else "UNKNOWN"
        from robot_diagnostics.stock.boot import BootStamp, classify_boot  # noqa: PLC0415

        verdicts = []
        for st in self.stations.values():
            plant = self.source.plant(st)
            if "S8" in plant.faults or "P7" in plant.faults:
                verdicts.append("SAME_BOOT")  # the injected fault: the boot check lies
                continue
            seen = self._boot_seen.get(st.deployment, plant.boot)
            # the twin's uptime counter: ms since its boot, on the twin's clock
            last = BootStamp(board_id=plant.uuid, uptime_ms=int(1000 * (plant.t - (plant.boot_wall_s if seen == plant.boot else 0.0))) + 10_000,
                             host_wall_s=plant.t - 1.0, host_boottime_s=plant.t - 1.0, host_boot_id="twin")
            now = BootStamp(board_id=plant.uuid, uptime_ms=int(1000 * (plant.t - plant.boot_wall_s)) + (10_000 + 1000 if seen == plant.boot else 5),
                            host_wall_s=plant.t, host_boottime_s=plant.t, host_boot_id="twin")
            verdicts.append(classify_boot(last, now).verdict.value)
        return next((v for v in verdicts if v != "SAME_BOOT"), "SAME_BOOT")

    def detect_power_cycle(self) -> bool:
        if isinstance(self.source, RackSource):
            return self.board_boot_verdict() == "REBOOTED"
        return any(self._boot_seen.get(st.deployment, self.source.plant(st).boot) != self.source.plant(st).boot
                   and not ({"S8", "P7"} & self.source.plant(st).faults) for st in self.stations.values())

    def acknowledge_power_cycle(self) -> None:
        if isinstance(self.source, TwinSource):
            for st in self.stations.values():
                self._boot_seen[st.deployment] = self.source.plant(st).boot

    def preflight(self, blackboard: Mapping[str, Any]) -> str:
        """Tick robot_skills' PreflightCheck (the stock tree) once on this driver from `blackboard`; SUCCESS or FAILURE."""
        from robot_behaviour_tree.run import BehaviorTree  # noqa: PLC0415
        from robot_msgs.behavior import BTState  # noqa: PLC0415
        from robot_skills.tasks.acceptance.run import _robot_bt_repo  # noqa: PLC0415

        bt = BehaviorTree(_robot_bt_repo(), "PreflightCheck", robot=self)
        bt.set_state(BTState(tree_id="PreflightCheck", blackboard=dict(blackboard)))
        try:
            after = bt.run_until_done()
        except Exception as error:  # noqa: BLE001 - a driver error inside the tree is a failed bring-up
            return f"FAILURE ({type(error).__name__}: {error})"
        return getattr(after, "status", None) or ("SUCCESS" if after.blackboard.get("last_active_s") is not None else "FAILURE")

    def state_name(self, st: Station) -> str:
        return st.deployment if self.acceptance_mode == "real" else f"{st.deployment}@twin"

    def save_state(self, st: Station) -> None:
        from robot_behaviour_tree import session  # noqa: PLC0415

        name = self.state_name(st)
        session.save_state(session.load_state(name), name, note="acceptance P11: the stamped state (heartbeat)")
        self.saved_at[name] = time.time()

    # ---- the gates (one evaluator each; the source measures)
    def _gate_S1(self, st):
        return self.source.identity(st)

    def _gate_S2(self, st):
        return self.source.config(st)

    def _gate_S5(self, st):
        return self.source.diagnostics(st)

    def _gate_R1(self, st):
        """Every installed slot's board answers on the shared bus with its uuid of record."""
        rows = [(slot, self.by_slot[slot]) for slot in self.by_slot]
        answers = {slot: self.source.identity(s) for slot, s in rows}
        busy = [a for a in answers.values() if a["status"] == "not_run"]
        if busy:
            return not_run(busy[0]["evidence"].get("reason", "not checked"), **{slot: a["evidence"] for slot, a in answers.items()})
        return answer([measurement(f"{slot}: CAN {s.can_id} uuid {s.board_uuid}", answers[slot]["status"] == "pass") for slot, s in rows],
                      {slot: answers[slot]["evidence"] for slot, _ in rows})

    def _gate_P11(self, st):
        return self.source.stamped_state(st, self)

    def _motion(self, gate: str, st: Station, measure: Callable[[], dict], rack: Callable[[], dict | None] | None = None) -> dict:
        if isinstance(self.source, RackSource):
            read = rack() if rack is not None else None  # a session the rack's owners ran, scored here (never a motion sent)
            if read is not None:
                return read
            command = ready_to_run(st).get(gate)
            return not_run("motion: this driver never moves the rack; the rack's owners schedule it" +
                           ("" if command else " (no real command for this gate yet)"), **({"command": command} if command else {}))
        return measure()

    def _gate_P1(self, st):
        return self._motion("P1", st, lambda: self.source.gravity(st), lambda: self.source.gravity(st))

    def _gate_S3(self, st):
        def rack():
            track = self.source.camera_track("S3", st)
            return None if track is None else judge_camera_sign(st, track)
        return self._motion("S3", st, lambda: self.source.sign(st), rack)

    def _gate_S4(self, st):
        return self._motion("S4", st, lambda: self.source.homing(st), lambda: self.source.homing(st))

    def _gate_P2(self, st):
        def rack():  # "from cold" on the rack: a board reboot (d reset); P7 tests the separate supply cut
            facts = self.source.reboot(st)
            if facts is None:
                return None
            out = judge_ready({k: v for k, v in facts.items() if k != "boot"})
            out["measurements"].insert(0, measurement("from cold: the board rebooted before the bring-up", facts.get("boot") == "REBOOTED"))
            return answer(out["measurements"], {**out["evidence"], "cold": "a board reboot (d reset); the supply stays on (P7 is the cut)"})
        return self._motion("P2", st, lambda: judge_ready(self.source.ready(st, cold=True, driver=self)), rack)

    def _gate_P3(self, st):
        def rack():
            track = self.source.camera_track("P3", st)
            return None if track is None else judge_camera_zero(st, track)
        return self._motion("P3", st, lambda: self.source.hanging_zero(st), rack)

    def _gate_P4(self, st):
        return self.source.tracking(st)

    def _gate_P5(self, st):
        return self.source.speed_ladder(st)

    def _gate_R3(self, st):
        fitted = self.fitted_r3(st)
        return self.source.speed_ladder(st, shared=True) if fitted is None else fitted

    def _gate_S6(self, st):
        def rack():
            p1 = self.source.gravity(st)  # T6's input: the P1 staircase session's gain against a known mass, when one was given
            gain = None if p1 is None else p1["evidence"].get("drive_gain_error_pct")
            return self.source.unit_twin(st, gain)
        return self._motion("S6", st, lambda: self.source.unit_twin(st), rack)

    def _gate_P6(self, st):
        return self._motion("P6", st, lambda: self.source.station_fidelity(st), lambda: self.source.fidelity(st))

    def _gate_S7(self, st):
        return self._motion("S7", st, lambda: self.source.thermal(st), lambda: self.source.thermal(st))

    def _gate_S8(self, st):
        def rack():
            facts = self.source.reboot(st)
            return None if facts is None else judge_ready(facts)
        return self._motion("S8", st, lambda: judge_ready(self.source.ready(st, power_cut=True, driver=self)), rack)

    def _gate_P7(self, st):
        def rack():
            facts = self.source.power_cut(st)
            return None if facts is None else judge_ready(facts, within_s=120.0)
        return self._motion("P7", st, lambda: judge_ready(self.source.ready(st, power_cut=True, driver=self), within_s=120.0), rack)

    def _gate_P8(self, st):
        def measure():
            rows = []
            for version in ("update", "pinned"):  # update to a new pinned runner tree, then roll back to the one before
                for each in self.stations.values():
                    self.source.plant(each).software = version
                rows.append((version, judge_ready(self.source.ready(st, cold=True, driver=self))))
            return answer([dict(m, name=f"after the {'update' if v == 'update' else 'rollback'}: {m['name']}") for v, a in rows
                           for m in a["measurements"]], {f"after the {'update' if v == 'update' else 'rollback'}": a["evidence"]
                                                         for v, a in rows})
        if isinstance(self.source, RackSource):
            read = self.source.update_rollback(st)
            return read if read is not None else not_run(
                "an update and a rollback of the rack's pinned runner tree, each followed by P2 (motion): not scheduled")
        return measure()

    def _gate_P9(self, st):
        def measure():
            crash = self.source.ready(st, crash=True, driver=self)
            trip = self.source.ready(st, guard_trip=True, driver=self)
            a, b = judge_ready(crash), judge_ready(trip)
            return answer([dict(m, name=f"script crash: {m['name']}") for m in a["measurements"]] +
                          [dict(m, name=f"guard trip: {m['name']}") for m in b["measurements"]],
                          {"script crash": a["evidence"], "guard trip": b["evidence"],
                           "check": "robot_skills.skills.recover.recovery.recover_to_ready via PreflightCheck's RecoverToReady"})
        return self._motion("P9", st, measure, lambda: self.source.crash(st))

    def _gate_S9(self, st):
        return self._motion("S9", st, lambda: self.source.duty(st, 30.0, 5.0, "S9"), lambda: self.source.duty(st, "S9", 30.0))

    def _gate_P10(self, st):
        return self._motion("P10", st, lambda: self.source.duty(st, 120.0, 15.0, "P10"), lambda: self.source.duty(st, "P10", 120.0))

    def _gate_R2(self, st):
        def measure():
            rows = []
            for each in self.stations.values():
                plant = self.source.plant(each)
                if "R2" in plant.faults and each is next(iter(self.stations.values())):
                    plant.encoder_ok = False  # left unhomed: its homing cannot run
                rows.append((each, judge_ready(self.source.ready(each, cold=True, driver=self))))
            return grade(rows)
        def grade(rows):
            fitted, without = ({}, None) if isinstance(self.source, RackSource) else self.fitted_r2()
            out = judge_rack_ready({**{station.slot: result for station, result in rows if result["status"] != "not_run"}, **fitted},
                                   expected_units=installed_rack_units(), without_twin=without,
                                   observed_units={**{s.slot: a["evidence"].get("observed_unit") if isinstance(self.source, RackSource)
                                                      else s.unit for s, a in rows},
                                                   # WHY the delegate's record_uuid: coverage credits it by the same full-uuid rule
                                                   **{slot: a["evidence"].get("record_uuid") for slot, a in fitted.items()}})
            pin = self.fitted_pin
            if pin is not None and "R2" in pin.gates and not isinstance(self.source, RackSource):
                out["evidence"]["fitted"] = {"sim2real": pin.sim2real_sha, "slots": sorted(fitted), "source": FITTED_SOURCE["R2"],
                                             **({"provisional": pin.provisional} if pin.provisional else {})}
            return out
        def rack():
            rows = [(each, self._gate_P2(each)) for each in self.stations.values()]
            if all(a["status"] == "not_run" for _, a in rows):
                return not_run("no cold READY evidence", missing_slots=sorted(installed_rack_units()))
            return grade(rows)
        return self._motion("R2", st, measure, rack)


def driver(deployment: str, backend: str = "twin", *, faults: Iterable[str] = (), sim: str = "analytical", seed: int = 0,
           record: str | Path | None = None, sessions: Mapping[str, str | Path] | None = None,
           evidence_dir: str | Path | None = None, board_twin: Any = None) -> PendulumAcceptance:
    """The driver for a pendulum deployment ("pendulum_can11", "pendulum_can11/servo", "pendulum_can15") or the rack ("one-dof-test-rack").

    backend "twin": every gate measured on the twin (`sim`: "analytical" or "mujoco"; `faults`: gate ids whose fault is injected).
    backend "rack": the real rack, read-only (`record`: the rack record for config-check; `sessions`: motion runs to score)."""
    base = deployment.split("/")[0]
    stations = [station(d) for d in SLOTS.values()] if base == RACK else [station(base)]
    if backend == "twin":
        source: TwinSource | RackSource = TwinSource(stations, faults, backend=sim, seed=seed)
    elif backend == "rack":
        if faults:
            raise ValueError("faults are injected into the twin only; on the rack a fault is a real change")
        source = RackSource(stations, record=record, sessions=sessions, evidence_dir=evidence_dir)
    else:
        raise ValueError(f"backend {backend!r}: twin or rack")
    if board_twin is not None and backend != "twin":
        raise ValueError("a board twin answers the twin run only; on the rack the boards answer themselves")
    robot = PendulumAcceptance(deployment, source, stations)
    if backend == "twin" and base == RACK:
        _attach_board_twin(robot, board_twin, tuple(faults))
        robot.fitted_pin = FittedTwinPin.from_env()
        robot.replay_pin = ReplayTwinPin.from_env()
        robot.fitted_faults = frozenset(f for f in faults if f.split(".")[0] in robot.unmodelled_slots())
    return robot


def _attach_board_twin(robot: PendulumAcceptance, board_twin: Any, faults: tuple[str, ...]) -> None:
    """The rack twin's board twin for its slots without a station: given (tests), or from the pin (BOARD_TWIN_PIN, else
    $SIM2REAL_BOARD_TWIN for one run). Faults on those slots split: "<slot>.S1.uuid_mismatch" is this driver's, the rest
    ("<slot>.S1": Codex's address fault) go to the board twin. A board twin whose commit is not the pin's answers nothing."""
    unmodelled = robot.unmodelled_slots()
    mine = frozenset(f for f in faults if f.split(".")[0] in unmodelled and f.endswith("." + UUID_MISMATCH))
    # WHY not "<slot>.R2" (rack-r2-fitted, 2026-12-12): R2's slot fault moves a fitted twin's stop; the board twin refuses it
    # WHY not "<slot>.R3" / "<slot>.R3.jam" either (rack-r3-fitted): R3's slot faults are the fitted R3's (a spike, a jam)
    theirs = tuple(f for f in faults if f.split(".")[0] in unmodelled and f not in mine
                   and not f.endswith((".R2", ".R3", f".R3.{JAM}")))
    robot.board_twin_faults = mine
    if board_twin is not None:
        robot.board_twin = board_twin
        return
    pin = BOARD_TWIN_PIN or BoardTwinPin.from_env()
    if pin is None:
        return
    robot.board_twin_pin, robot.board_twin_gates = pin, pin.gates
    have = installed_driver_moteus_sha()
    if have != pin.driver_moteus_sha:
        robot.board_twin_error = (f"the imported driver_moteus is at {have or 'an unknown or dirty commit'}, the pin is "
                                  f"{pin.driver_moteus_sha}: the board twin is not the pinned one, so it answers nothing")
        return
    robot.board_twin = board_twin_from_pin(pin, theirs)


# =========================================================================== command line
def default_model(deployment: str) -> str:
    """The acceptance model a deployment id runs by default: the rack, a servo sub-assembly (<id>/servo, or one of the rack's servo
    slots one-dof-test-rack/<slot>), else a pendulum."""
    base, _, rest = deployment.partition("/")
    if deployment == RACK:
        return "pendulum_rack"
    if deployment.endswith("/servo") or (base == RACK and rest in STATION_BUILDERS):
        return "servo"
    return "pendulum"


def _main(argv: list[str] | None = None) -> int:
    import argparse  # noqa: PLC0415

    parser = argparse.ArgumentParser(prog="python -m sim2real.hardware.pendulum_acceptance", description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="verb", required=True)
    run = sub.add_parser("run", help="run a deployment's acceptance test on the twin or the rack and save it")
    run.add_argument("deployment", help="pendulum_can11, pendulum_can15, pendulum_can11/servo or one-dof-test-rack")
    run.add_argument("--backend", choices=("twin", "rack"), default="twin")
    run.add_argument("--sim", choices=("analytical", "mujoco"), default="analytical")
    run.add_argument("--model", help="the acceptance model (default: pendulum, servo for <id>/servo, pendulum_rack for the rack)")
    run.add_argument("--only", default="", help="comma list of gates: a partial run (the rest not_run)")
    run.add_argument("--fault", action="append", default=[], help="twin only: inject this gate's fault into the twin; repeatable")
    run.add_argument("--record", help="rack only: the rack record config-check diffs against")
    run.add_argument("--session", action="append", default=[], help="rack only: GATE=<rack_launch --out dir> to score; repeatable")
    run.add_argument("--ladder", action="store_true", help="run every sub-assembly first (the servo, then the pendulum)")
    run.add_argument("--no-save", action="store_true")
    sub.add_parser("ready", help="the motion gates and the exact command that runs each on the rack today")
    args = parser.parse_args(argv)

    if args.verb == "ready":
        for name in STATION_BUILDERS:
            st = station(name)
            commands = ready_to_run(st)
            for gate in sorted(MOTION | {"P4", "P5", "R3"}):
                print(f"{name} {gate}: {commands.get(gate, '(no real command yet)')}")
        return 0
    from robot_skills.tasks.acceptance import run_acceptance_test, run_ladder  # noqa: PLC0415

    if args.backend == "twin":
        os.environ.setdefault("ROBOT_ACCEPTANCE", str(TWIN_RESULTS))
        from robot_behaviour_tree import session  # noqa: PLC0415

        session.STATE_ROOT = TWIN_STATE
    sessions = dict(item.split("=", 1) for item in args.session)
    robot = driver(args.deployment, args.backend, faults=args.fault, sim=args.sim, record=args.record, sessions=sessions)
    model = args.model or default_model(args.deployment)
    only = tuple(x for x in args.only.split(",") if x)
    if args.ladder:
        results = run_ladder((args.deployment, model), robot=robot, save=not args.no_save)
    else:
        results = [run_acceptance_test((args.deployment, model), robot=robot, save=not args.no_save, only=only)]
    for result in results:
        print(f"{result.deployment:28s} {result.model:14s} {result.verdict:5s} mode={result.mode} {result.counts} "
              f"{result.duration_s:g} s" + (f"  ({result.verdict_reason})" if result.verdict_reason else ""))
        for gate in result.gates:
            if gate.status != "pass" or args.only:
                why = gate.evidence.get("reason") or "; ".join(f"{m['name']}={m['value']}" for m in gate.measurements
                                                               if m.get("outcome") != "pass")[:160]
                print(f"    {gate.id:28s} {gate.status:8s} {why}")
    return 0


if __name__ == "__main__":
    raise SystemExit(_main())


__all__ = ["ReplayTwinPin", "default_model", "judge_replay_s6", "replay_s6_runner", "S3_PLAN_CAN15", "S3_PLAN_CAN15_PATH", "twin_s3_track", "P5_PLAN_CAN15", "P5_PLAN_CAN15_PATH", "twin_p5_session", "p5_fraction", "SWEEP_HOME", "judge_sweep_homes", "sweep_home", "triangle_targets", "REASSEMBLED_UTC", "judge_thermal_run", "judge_crash_recovery", "camera_fit", "capture_serials", "trace_rows", "camera_track_identity", "judge_camera_sign", "judge_camera_zero", "ready_after_reboot", "session_bottoms", "FIDELITY_RECORDS", "FAULTS", "HOMES", "held_out_record", "judge_held_out", "MOTION", "STAIRCASE_HOME", "STAIRCASE_P1", "fit_held_gravity", "judge_held_gravity",
           "judge_staircase_homes", "staircase_holds", "staircase_targets", "write_session", "PendulumAcceptance", "RackSource", "SLOTS", "Station", "TwinSource", "TwinStation", "answer",
           "driver", "judge_bus", "judge_config", "judge_faults", "judge_gravity", "judge_hanging_zero", "judge_homing", "judge_identity",
           "judge_ready", "judge_servo_gates", "judge_sign", "judge_stamped_state", "judge_thermal", "judge_tracking", "measurement",
           "not_run", "peak_bus_voltage_v", "peak_tracking_error_deg", "ready_to_run", "station"]
