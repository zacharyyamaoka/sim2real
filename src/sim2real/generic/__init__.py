"""Robot descriptions built from generic parts (robot_models PEP 0006): ask what-if questions before any real part exists.

    from robot_models.generic import generic
    from robot_msgs.control import HardwareInterface
    from sim2real.generic import analytical_config, pendulum
    rd = pendulum(generic("integrated_servo", peak_torque=8.0), load_mass=2.0, arm_length=0.3)
    hw = HardwareInterface.from_robot_description(rd, analytical_config(rd))   # config: rd.robot_config()

WHY (Zach, Daily Note 2026-11-30): "This allows us to really easily ask What if questions, and simulate the what if
questions". The description is the ideal machine of his three: every component's `part` is ``generic/<type>``, every
value a robot_msgs Value with basis CHOSEN and a source saying it is generic, so a twin or a HardwareInterface built on
it can always be told apart from one built on catalogue parts (`rd.realness`).

Each servo component carries the type's canonical names (robot_models' vocabulary) plus the four as-mounted names the
simulators read (armature_kg_m2 = the servo's output_inertia + the load's, frictionloss_nm, damping_nm_s_rad and
gravity_nm, the load's peak gravity torque).

Needs robot_models >= the release with `robot_models.generic` (PEP 0006), which the `test` extra's editable
robot-models-lib provides; like sim2real.sim.homing, this subpackage imports it at module level.
"""

from __future__ import annotations

import math
from collections.abc import Sequence

from robot_models.generic import GenericPart, generic
from robot_msgs.space import Basis, Value

from .component import GenericComponent
from .description import GenericDescription
from .gains import Gains

GRAVITY = 9.80665  # m/s², standard gravity
ROOT = "world"


def _numbers(part: GenericPart) -> dict[str, Value]:
    """The part's scalar Values (a simulator reads numbers; tables stay on the part)."""
    return {name: value for name, value in part.as_values().items() if isinstance(value, (int, float))}


def _values(part: GenericPart) -> dict[str, Value]:
    return dict(part.as_values())


def _check(part: GenericPart | None, type_name: str) -> GenericPart:
    part = generic(type_name) if part is None else part
    if not isinstance(part, GenericPart) or part.type != type_name:
        raise TypeError(f"expected a generic {type_name} (robot_models.generic.generic({type_name!r}, ...)), got {part!r}")
    return part


def servo_parameters(servo: GenericPart, *, load_inertia: float = 0.0, gravity_torque: float = 0.0) -> dict[str, Value]:
    """A servo component's Values: the generic servo's own, and the as-mounted ones a simulator reads."""
    servo = _check(servo, "integrated_servo")
    mounted = f"generic integrated_servo as mounted: {{}} (load {load_inertia:g} kg·m², gravity {gravity_torque:g} N·m)"
    values = _numbers(servo)
    values["armature_kg_m2"] = Value(float(servo.output_inertia) + load_inertia, "kg·m²", basis=Basis.CHOSEN,
                                     source=mounted.format("output_inertia + the load's inertia"))
    values["frictionloss_nm"] = Value(float(servo.coulomb_friction), "N·m", basis=Basis.CHOSEN,
                                      source=mounted.format("coulomb_friction"))
    values["damping_nm_s_rad"] = Value(float(servo.viscous_friction), "N·m·s/rad", basis=Basis.CHOSEN,
                                       source=mounted.format("viscous_friction"))
    values["gravity_nm"] = Value(float(gravity_torque), "N·m", basis=Basis.CHOSEN,
                                 source=mounted.format("the load's peak gravity torque"))
    return values


def pendulum(servo: GenericPart | None = None, *, load_mass: float = 1.0, arm_length: float = 0.2,
             name: str = "generic_pendulum") -> GenericDescription:
    """One generic servo swinging a point mass `load_mass` (kg) at `arm_length` (m): the one-joint what-if robot."""
    servo = _check(servo, "integrated_servo")
    params = servo_parameters(servo, load_inertia=load_mass * arm_length**2,
                              gravity_torque=load_mass * GRAVITY * arm_length)
    components = (
        GenericComponent(ROOT, "The world", "deployment", None),
        GenericComponent("hinge", "The hinge servo", "integrated_servo", ROOT, params, part=servo.part_id),
    )
    return GenericDescription(name, "A pendulum on one generic servo", components, ("hinge",))


def arm_with_conveyor(chain: GenericPart | None = None, servos: Sequence[GenericPart] | None = None,
                      conveyor: GenericPart | None = None, *, name: str = "generic_arm_cell") -> GenericDescription:
    """A six-joint arm (a generic chain on six generic servos) beside a generic conveyor."""
    chain = _check(chain, "rigid_body_chain")
    joints = len(chain.link_geometry)
    servos = tuple(_check(servo, "integrated_servo") for servo in (servos or (generic("integrated_servo"),) * joints))
    if len(servos) != joints:
        raise ValueError(f"the chain has {joints} joints and {len(servos)} servos were given")
    conveyor = _check(conveyor, "conveyor")
    components = [
        GenericComponent(ROOT, "The world", "deployment", None),
        GenericComponent("arm", "The arm's links", "rigid_body_chain", ROOT, _values(chain), part=chain.part_id),
    ]
    names = tuple(f"joint_{index + 1}" for index in range(joints))
    for joint, servo in zip(names, servos):
        components.append(GenericComponent(joint, f"The {joint} servo", "integrated_servo", "arm",
                                           servo_parameters(servo), part=servo.part_id))
    components.append(GenericComponent("belt", "The conveyor", "conveyor", ROOT, _numbers(conveyor),
                                       part=conveyor.part_id))
    return GenericDescription(name, "A six-joint arm and a conveyor, all generic parts", tuple(components), names)


def analytical_config(rd: GenericDescription, gains: Gains | None = None, **settings):
    """sim2real's closed-form pendulum backend for a one-servo description, its torque cap = the servo's peak_torque.

    WHY the cap from the part (PEP 0006's what-if): sweeping the generic servo's peak_torque must move the simulation.
    """
    from ..hardware import AnalyticalConfig  # noqa: PLC0415

    servos = [component for component in rd.components if component.type == "integrated_servo"]
    if len(servos) != 1:
        raise ValueError(f"{rd.name}: the analytical pendulum drives one servo, the description has {len(servos)}")
    settings.setdefault("cap_nm", float(servos[0].parameters["peak_torque"]))
    return AnalyticalConfig(pid=gains or Gains(), **settings)


def held_angle(peak_torque: float, *, target_rad: float = math.pi / 2, ramp_s: float = 4.0, hold_s: float = 2.0,
               load_mass: float = 2.0, arm_length: float = 0.3) -> float:
    """What-if metric: the angle (rad from hanging) a generic servo of this peak_torque holds a load at, its target
    ramped slowly to `target_rad` and held; the mean over the last second. Below the load's gravity torque it sags
    to asin(peak_torque / gravity torque); above, it reaches the target less the PD's own droop.

    WHY a slow ramp (found on the first run): a step saturates the servo, and a saturated joint has no damping left,
    so it rings about its sag angle for seconds and the metric read the ringing, not the torque limit.
    """
    import numpy as np  # noqa: PLC0415
    from robot_msgs.control import HardwareInterface, ServoCommand  # noqa: PLC0415

    servo = generic("integrated_servo", peak_torque=peak_torque)
    rd = pendulum(servo, load_mass=load_mass, arm_length=arm_length)
    hw = HardwareInterface.from_robot_description(rd, analytical_config(rd))
    ramp_steps, hold_steps = int(round(ramp_s / hw.period_s)), int(round(hold_s / hw.period_s))
    last_second = []
    for step in range(ramp_steps + hold_steps):
        target = target_rad * min(1.0, (step + 1) / ramp_steps)
        hw.write(ServoCommand(name=rd.joints, position=np.array([target])))
        if step >= ramp_steps + hold_steps - int(round(1.0 / hw.period_s)):
            last_second.append(float(hw.read().position[0]))
    return float(np.mean(last_second))


__all__ = ["GRAVITY", "Gains", "GenericComponent", "GenericDescription", "analytical_config", "arm_with_conveyor",
           "held_angle", "pendulum", "servo_parameters"]
