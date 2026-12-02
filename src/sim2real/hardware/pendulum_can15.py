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

NAME = "pendulum_can15"
JOINT = "can15_hinge"  # the twin's hinge name (bam_rack_twin.pendulum_twin.joint_twin: f"{station.id}_hinge")
CAN_ID = 15
ADAPTER = "272813EF"
BUS = f"fdcanusb:{ADAPTER}"
DEVICE = f"/dev/serial/by-id/usb-mjbots_fdcanusb_{ADAPTER}-if00"
ROBOT_CONFIG = RobotConfig.for_hardware(NAME, JointTable(bus=BUS, joints={JOINT: Servo(can_id=CAN_ID)}), {BUS: DEVICE})
SERVO = "can15"  # the servo instance in the twin (its parameters are can15.<name>)
CONTROLLER_UUID = "3d5b7053"  # the board's uuid prefix in the record: check it read-only before any motion (a CAN id is reused)

TIP_LENGTH_M = 0.1  # the pendulum score's tool radius (pendulum_score stop_tool_mm)
OMEGA_MAX_RAD_S = 20.9  # the ladder's 1.0x rung: the measured top speed of round 9 (2026-11-18, 24 V brick)
BUS_V = 36.0  # the rack's supply since 2026-11-28 (the arm's 36 V supply); round 9 and the twin of record ran 24 V
# the twin of record (bam_rack_twin.pendulum_twin TWINS_DIR/can15/<version>.json). WHY a name, not the parameters: the campaign owns
# its versions and their adoption; this module only says which one the deployment uses.
TWIN = "can15-r4c"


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


__all__ = ["ADAPTER", "BUS", "BUS_V", "CAN_ID", "CONTROLLER_UUID", "DEVICE", "JOINT", "NAME", "OMEGA_MAX_RAD_S", "ROBOT_CONFIG", "SERVO",
           "TIP_LENGTH_M", "TWIN", "board_pid", "servo_values", "twin_parameters"]
