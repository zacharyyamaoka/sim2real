"""The CAN 11 pendulum as one concrete deployment: its RobotConfig (joint -> board, bus -> device) and its twin values -> the rack twin.

    from sim2real.hardware import pendulum
    hw = HardwareInterface.from_robot_description(rd, MujocoConfig(), config=pendulum.ROBOT_CONFIG)

WHY a RobotConfig here and not in the description (Zach, Daily Note 2026-11-28: the RobotDescription is nominal and the same on every
copy; the RobotConfig is what is unique to one copy, "I think the joints table is just like part of the RobotConfig maybe? idk"):
CAN 11 on fdcanusb 272813EF is this copy's wiring. The joint is named as the twin's hinge (``can11_hinge``, bam_rack_twin.description
JOINT[11]), so the description, the twin and the table agree on one name.
"""

from __future__ import annotations

import functools
from collections.abc import Mapping
from typing import Any

from robot_msgs.control import JointTable, Servo
from robot_msgs.robot import RobotConfig

from .pendulum_acceptance import adapter_path

NAME = "pendulum_can11"
JOINT = "can11_hinge"
CAN_ID = 11
ADAPTER = "272813EF"
BUS = f"fdcanusb:{ADAPTER}"
SERVO = "can11"  # the servo instance in the description / twin (its parameters are can11.<name>)


@functools.lru_cache(maxsize=1)
def _pipeline():
    from ..twin import _sysid  # noqa: PLC0415  WHY lazy: sysid is an app folder on bam_rack_twin's venv (twin.py's WHY)

    _, oracle, _, _ = _sysid()
    return oracle.example_module(NAME)


def board_pid():
    """CAN 11's board gains of record (the station's output-frame PID, bam_rack_twin's stations record)."""
    return _pipeline()._rack()[2].output_pid()


def _is_design(source: Any) -> bool:
    from .design import is_design  # noqa: PLC0415

    return is_design(source)


def servo_values(source: Any) -> dict[str, float]:
    """The servo's values as plain numbers from a mapping ({name or can11.name: Value | float}), a RobotTwin (its parameters), a robot
    description (rd.components: the integrated_servo's priors) or a DESIGN description (rd.interfaces: its Actuator, as mounted;
    design.mounted_values). None values (a description that states none) are left out."""
    if _is_design(source):
        # a design description (links, joints, an Actuator with its model): its mounted values from its own MJCF (design.py WHY).
        # WHY first: a design also has `.parameters` (its models' calibratable values, keyed by actuator), which are not as-mounted
        from .design import mounted_values  # noqa: PLC0415  WHY lazy: it needs mujoco (the sim extra)

        source = {k: v for k, v in mounted_values(source).items() if k != "joint"}
    elif hasattr(source, "parameters") and isinstance(getattr(source, "parameters"), Mapping) and SERVO in source.parameters:
        source = source.parameters[SERVO]  # a RobotTwin: {instance: {name: Value}}
    elif isinstance(source, Mapping) and isinstance(source.get(SERVO), Mapping):
        source = source[SERVO]  # a RobotTwin's .parameters itself
    elif hasattr(source, "components"):
        servo = [c for c in source.components if getattr(c, "type", None) == "integrated_servo"]
        if len(servo) != 1:
            raise ValueError(f"{getattr(source, 'name', source)!r}: one integrated_servo, got {len(servo)}")
        source = dict(servo[0].parameters or {})
    if not isinstance(source, Mapping):
        raise TypeError(f"servo values from a mapping, a RobotTwin or a description, not {type(source).__name__}")
    out = {}
    for key, value in source.items():
        name = str(key).split(".", 1)[1] if str(key).startswith(f"{SERVO}.") else str(key)
        if value is not None:
            out[name] = float(value)
    return out


def twin_parameters(source: Any, version: str = "hardware-interface"):
    """The rack twin (bam_rack_twin TwinParameters) at these servo values, on the twin of record's board knobs: the pipeline's own
    mapping (sysid/examples/pendulum_can11/pipeline.py twin()), so the world, the fit and the HardwareInterface build one twin."""
    if source is None:
        raise TypeError("the MuJoCo rack twin needs values: a robot description (its priors), a RobotTwin or a mapping")
    return _pipeline().twin(servo_values(source), version)



def __getattr__(name: str):
    """DEVICE (-if00 or -if01, the adapter's firmware since 2026-12-04: pendulum_acceptance.adapter_path's WHY) and ROBOT_CONFIG,
    resolved when asked for. WHY lazy (rack-s3-r2, 2026-12-11): resolved at import, they made every twin run stat
    /dev/serial/by-id (the 06:11Z pinned rack run's device guard), and a twin never looks at a device."""
    if name == "DEVICE":
        return adapter_path(ADAPTER)
    if name == "ROBOT_CONFIG":
        return RobotConfig.for_hardware(NAME, JointTable(bus=BUS, joints={JOINT: Servo(can_id=CAN_ID)}), {BUS: adapter_path(ADAPTER)})
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


__all__ = ["ADAPTER", "BUS", "CAN_ID", "DEVICE", "JOINT", "NAME", "ROBOT_CONFIG", "board_pid", "servo_values", "twin_parameters"]
