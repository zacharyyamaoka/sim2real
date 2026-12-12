"""The CAN 15 small pendulum as one concrete deployment: its RobotConfig (joint -> board, bus -> device) and its twin of record.

    from sim2real.hardware import pendulum_can15
    hw = HardwareInterface.from_robot_description(rd, RealConfig(), config=pendulum_can15.ROBOT_CONFIG)

The same shape as ``sim2real.hardware.pendulum`` (CAN 11): NAME / JOINT / CAN_ID / ADAPTER / BUS / DEVICE / ROBOT_CONFIG / SERVO, so a
driver written against one station runs on the other by swapping the module.

What CAN 15 is (the one-dof rack record, bam_rack_twin records/one-dof-test-rack, entry ``can15``): a moteus-c1 (board uuid 3d5b7053)
behind a GIM-family motor (Kv 98.9, R 0.983 ohm, 28 poles: NOT the GIM4305 of CAN 1 / 14) and a 10:1 gear on the SteadyWin GIM43 plate,
driving the small pendulum arm (ArUco tag 2, 0.1 m tip) on fdcanusb 272813EF, the same adapter as CAN 11. The board reports output
radians (rotor_to_output_ratio 0.1). Its gravity is 0.117 N.m, so the arm is light against its drive.

WHY a separate module and not a station argument on ``pendulum`` (2026-12-02, the rack's 3-lane push): CAN 11's module is pinned to its
sealed sysid example (sysid/examples/pendulum_can11: a frozen schedule and a hidden truth), which CAN 15 does not have; its twin is the
pendulum campaign's (bam_rack_twin.pendulum_twin, TWINS_DIR/can15/<version>.json). Sharing a name table keeps Lane A's acceptance driver
station-agnostic without dragging CAN 11's pin onto CAN 15.
"""

from __future__ import annotations

from collections.abc import Mapping
from typing import Any

from robot_msgs.control import JointTable, Servo
from robot_msgs.robot import RobotConfig

from .pendulum_acceptance import adapter_path

NAME = "pendulum_can15"
JOINT = "can15_hinge"  # the twin's hinge name (bam_rack_twin.pendulum_twin.joint_twin: f"{station.id}_hinge")
CAN_ID = 15
ADAPTER = "272813EF"
BUS = f"fdcanusb:{ADAPTER}"
SERVO = "can15"  # the servo instance in the twin (its parameters are can15.<name>)
CONTROLLER_UUID = "3d5b7053"  # the board's uuid prefix in the record: check it read-only before any motion (a CAN id is reused)

TIP_LENGTH_M = 0.1  # the pendulum score's tool radius (pendulum_score stop_tool_mm)
OMEGA_MAX_RAD_S = 20.9  # the ladder's 1.0x rung: the measured top speed of round 9 (2026-11-18, 24 V brick)
BUS_V = 36.0  # the rack's supply since 2026-11-28 (the arm's 36 V supply); round 9 and the twin of record ran 24 V
CAP_NM = 1.5  # the runner's torque cap for this station (the pendulum facts' cap_nm, every ladder step's cap_nm)
KT_NM_A = 10.0 * 8.27 / 98.9053  # output N.m per q-axis amp: N x 8.27 / Kv (bam_rack_twin.pendulum_twin's kt_out, MOTEUS_KT_TIMES_KV)
# the twin of record (bam_rack_twin.pendulum_twin TWINS_DIR/can15/<version>.json). WHY a name, not the parameters: the campaign owns
# its versions and their adoption; this module only says which one the deployment uses.
TWIN = "can15-r10a"  # frozen 2026-12-02T20:50:10Z, sha256 2134e20ad7b3e5f2... (round10/twin_frozen.json), before any held-out play
TWINS_DIR = "/archive/datasets/bam_rig/rack_2026-12-02/can15/twins"  # BAM_PENDULUM_TWINS for TWIN (r4c copied there from onedof_2026-11-15)
# TWIN's terms as plain numbers (output frame, SI), for a consumer without bam_rack_twin (the acceptance driver's analytical twin).
# armature is the WHOLE axis inertia (the campaign twin is a bare hinge: no link body; gravity is the G sin(q - bottom) term);
# coulomb is LuGre's Coulomb level (static 0.0971 above it).
# can15-r10a = can15-r4c refit at 36 V (bam_rack_twin.pendulum_twin.reid, unchanged) on the 2026-12-02 dev ladder only (one repeat per
# rung 0.2-1.0, weights 1 / run-clock floor): armature 0.00203 -> 0.00138, damping 0.0078 -> 0.0168, LuGre static 0.097 -> 0.117 /
# Coulomb 0.063 -> 0.064, torque per amp x1.002 -> x1.096, current loop 92 -> 107 Hz; training error 0.054 -> 0.033 deg. No gear gap:
# 0.5-2 mrad moved the training error < 0.3 % (not identifiable from the motor encoder; the camera staircase reads zero within error).
TWIN_VALUES = {"gravity_nm": 0.117058, "gravity_bottom_rad": 0.15, "armature_kg_m2": 0.0013849637, "coulomb_nm": 0.0644383,
               "static_nm": 0.1168083, "damping_nm_s_rad": 0.0167521, "torque_scale": 1.0963772, "current_loop_hz": 107.0913,
               "backlash_rad": 0.0}
# The board of record (read-only conf get 2026-12-02T18:59Z = the record's 2026-11-17 config-record) and the controller every CAN 15
# ladder play runs (round 8's r8-can14-b2, the runner's per-command fields: no config write). Effective position gains = board x scale.
BOARD = {"kp": 150.0, "ki": 0.0, "kd": 2.0, "ilimit": 0.0, "max_current_A": 6.0, "rotor_to_output_ratio": 0.1, "max_voltage": 54.0,
         "default_timeout_s": 0.5}
CONTROLLER = {"version": "r8-can14-b2", "kp_scale": 2.0, "kd_scale": 1.5,
              "ff": {"ff_gravity_nm": 0.114, "ff_gravity_bottom_rad": 0.15, "ff_drive_torque_nm": 5.0169, "ff_inertia_kg_m2": 0.004419,
                     "ff_coulomb_nm": 0.0819, "ff_viscous_nm_per_rad_s": 0.00929, "send_time_setpoint": 1.0, "stop_at_rest": 1.0,
                     "trajectory_limits": "none"}}
# The ladder's 1.0x rung (pendulum_ladder round 10 = round 9's geometry): A = origin, B = A + amplitude, minimum-jerk legs, 1 s dwells
TAPE_1X = {"origin_rad": 1.8497, "amplitude_rad": -3.3997, "leg_s": 0.305, "dwell_s": 1.0, "peak_rad_s": OMEGA_MAX_RAD_S}


def _record_station(record_path: Any = None):
    """CAN 15's station on 272813EF in the one-dof rack record (bam_rack_twin.stations; the record bam_rack_twin is pointed at)."""
    from bam_rack_twin.stations import DEFAULT_RECORD_PATH, load_stations  # noqa: PLC0415  WHY lazy: bam_rack_twin's venv

    stations = [s for s in load_stations(record_path or DEFAULT_RECORD_PATH) if s.can_id == CAN_ID and s.adapter_serial == ADAPTER]
    if len(stations) != 1:
        raise LookupError(f"the rack record names {len(stations)} CAN {CAN_ID} stations on {ADAPTER}, want 1 ({record_path or DEFAULT_RECORD_PATH})")
    return stations[0]


def board_pid(record_path: Any = None):
    """CAN 15's board gains of record in output units (moteus PID config: kp, ki, kd, ilimit), from the rack record's live entry."""
    return _record_station(record_path).output_pid()


def servo_values(source: Any) -> dict[str, float]:
    """The servo's values as plain numbers from a mapping ({name or can15.name: Value | float}), a RobotTwin (its parameters) or a
    RobotTwin's .parameters. None values are left out."""
    if hasattr(source, "parameters") and isinstance(getattr(source, "parameters"), Mapping) and SERVO in source.parameters:
        source = source.parameters[SERVO]
    elif isinstance(source, Mapping) and isinstance(source.get(SERVO), Mapping):
        source = source[SERVO]
    if not isinstance(source, Mapping):
        raise TypeError(f"servo values from a mapping or a RobotTwin, not {type(source).__name__}")
    out = {}
    for key, value in source.items():
        name = str(key).split(".", 1)[1] if str(key).startswith(f"{SERVO}.") else str(key)
        if value is not None:
            out[name] = float(value)
    return out


def twin_parameters(version: str = TWIN, *, bus_v: float = BUS_V, record_path: Any = None):
    """The campaign twin (bam_rack_twin TwinParameters) of `version` at `bus_v`: (label, parameters), as
    bam_rack_twin.pendulum_twin.twin_parameters builds it (the record's drive at this bus, the version's fitted overrides).
    Needs a bam_rack_twin that carries pendulum_twin (the pendulum campaign tree, e.g. the CAN 15 runner tree's venv)."""
    try:
        from bam_rack_twin import pendulum_twin  # noqa: PLC0415
    except ImportError as error:
        raise ImportError("CAN 15's twin is the pendulum campaign's (bam_rack_twin.pendulum_twin): run in a bam_rack_twin tree that "
                          "carries it (the pinned rack runner tree), not bam_ws main's") from error
    return pendulum_twin.twin_parameters(SERVO, version, bus_v=float(bus_v), record_path=record_path)



def __getattr__(name: str):
    """DEVICE (-if00 or -if01, the adapter's firmware since 2026-12-04: pendulum_acceptance.adapter_path's WHY) and ROBOT_CONFIG,
    resolved when asked for. WHY lazy (rack-s3-r2, 2026-12-11): resolved at import, they made every twin run stat
    /dev/serial/by-id (the 06:11Z pinned rack run's device guard), and a twin never looks at a device."""
    if name == "DEVICE":
        return adapter_path(ADAPTER)
    if name == "ROBOT_CONFIG":
        return RobotConfig.for_hardware(NAME, JointTable(bus=BUS, joints={JOINT: Servo(can_id=CAN_ID)}), {BUS: adapter_path(ADAPTER)})
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


__all__ = ["ADAPTER", "BOARD", "BUS", "BUS_V", "CAN_ID", "CAP_NM", "CONTROLLER", "CONTROLLER_UUID", "DEVICE", "JOINT", "KT_NM_A", "NAME",
           "OMEGA_MAX_RAD_S", "ROBOT_CONFIG", "SERVO", "TAPE_1X", "TIP_LENGTH_M", "TWIN", "TWINS_DIR", "TWIN_VALUES", "board_pid",
           "servo_values", "twin_parameters"]
