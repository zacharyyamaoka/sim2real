"""A DESIGN robot description (links, joints and an Actuator interface holding its robot_models model) as the one-joint servo
values sim2real's backends read: armature, gravity and its bottom, friction, measured from the description's OWN MJCF.

    values = design.mounted_values(rd)     # {"joint", "gravity_nm", "gravity_bottom_rad", "armature_kg_m2", "frictionloss_nm", ...}
    hw = HardwareInterface.from_robot_description(rd, AnalyticalConfig(pid=gains), config=robot_config)   # pendulum.servo_values reads it

WHY (Zach, Daily Note 2026-11-30: "with one click we turn into hardware interface for sim, anyltical, real"): until now a description
reached these backends only as a `components` join (bam_rack_twin's StationDescription, sim2real.generic's GenericDescription), so a
robot built from CAD with its actuator declared the stock bam_robot_descriptions way (an `Actuator(model=IntegratedServo[...])` in
`rd.interfaces`, Zach 2026-11-29: "Robot Description holds robot parts, and thoose robot parts have robot models") could not connect.
This reads that design as it is. Read by attribute (`rd.interfaces`, `rd.to_mjcf_string()`): sim2real imports no description package.

WHY through MuJoCo and not by summing inertials here: the description's own MJCF lowering already places every body of the joint's
subtree, folds the actuator's reflected rotor in as `armature` and writes the joint's friction; asking MuJoCo for the joint-space
inertia and the gravity torque is one rule for any subtree, the same physics the description's MJCF simulates.

Frame: the description's joint frame (q = 0 is the CAD pose). A backend runs in its servo frame; with a sim RobotConfig whose servo
offset is 0 (a simulated copy) the two are one. The load must be one sinusoid in q (a single hinge under gravity); anything else is
refused rather than flattened.
"""

from __future__ import annotations

import math
from typing import Any

# The names a model may state for friction and backlash (robot_models IntegratedServo's vocabulary)
COULOMB, VISCOUS, BACKLASH = "coulomb_friction", "viscous_friction", "backlash"


def is_design(source: Any) -> bool:
    """A design description: interfaces and an MJCF lowering, and no `components` join."""
    return hasattr(source, "interfaces") and callable(getattr(source, "to_mjcf_string", None)) and not hasattr(source, "components")


def actuator_of(rd: Any, joint: str | None = None) -> Any:
    """The one Actuator interface (an interface with `.joint` and `.gear_ratio`) on `joint`, or the only one when `joint` is None."""
    actuators = [i for i in getattr(rd, "interfaces", ()) if hasattr(i, "joint") and hasattr(i, "gear_ratio")]
    if joint is not None:
        actuators = [a for a in actuators if a.joint == joint]
    name = getattr(rd, "name", type(rd).__name__)
    if not actuators:
        raise ValueError(f"{name!r} declares no Actuator" + (f" on joint {joint!r}" if joint else "") + ": a design reaches a servo "
                         "backend through the Actuator that drives its joint (bam_robot_descriptions Actuator(model=...))")
    if len(actuators) > 1:
        raise ValueError(f"{name!r} has {len(actuators)} actuators {[a.name for a in actuators]}: name the joint")
    return actuators[0]


def _stated(model: Any, name: str) -> float | None:
    if model is None or name not in getattr(type(model), "parameters", {}):
        return None
    value = getattr(model, name, None)
    return None if value is None else float(value)


def mounted_values(rd: Any, joint: str | None = None) -> dict[str, Any]:
    """The servo as mounted in `rd`: the twin's names (bam_rack_twin TwinParameters, sim2real.hardware.pendulum.servo_values),
    plain floats, plus ``"joint"`` (which joint they are for).

    - ``armature_kg_m2``: the whole axis, MuJoCo's joint-space inertia at the joint (the subtree about the axis + the reflected rotor);
    - ``gravity_nm`` / ``gravity_bottom_rad``: the holding torque is ``gravity_nm * sin(q - gravity_bottom_rad)`` (MuJoCo's qfrc_bias);
    - ``frictionloss_nm`` / ``damping_nm_s_rad`` / ``backlash_rad``: the actuator model's coulomb / viscous friction and backlash when
      it states them (the model is the source: a calibration writes it), else the MJCF joint's frictionloss / damping, else 0."""
    import mujoco  # noqa: PLC0415  (the sim extra)
    import numpy as np  # noqa: PLC0415

    actuator = actuator_of(rd, joint)
    model = mujoco.MjModel.from_xml_string(rd.to_mjcf_string())
    data = mujoco.MjData(model)
    try:
        found = model.joint(actuator.joint)
    except KeyError:
        raise ValueError(f"{getattr(rd, 'name', rd)!r}: the MJCF has no joint {actuator.joint!r}") from None
    if int(found.type[0]) != int(mujoco.mjtJoint.mjJNT_HINGE):
        raise ValueError(f"{actuator.joint!r} is not a hinge: a one-joint servo backend drives a revolute joint")
    qadr, dof = int(found.qposadr[0]), int(found.dofadr[0])

    def at(q: float) -> tuple[float, float]:
        data.qpos[:] = model.qpos0
        data.qvel[:] = 0.0
        data.qpos[qadr] = q
        mujoco.mj_forward(model, data)
        dense = np.zeros((model.nv, model.nv))
        mujoco.mj_fullM(model, data, dense)  # mujoco 3.11: (m, d, dst)
        return float(data.qfrc_bias[dof]), float(dense[dof, dof])

    bias_0, inertia = at(0.0)
    bias_90, _ = at(math.pi / 2)
    gravity = math.hypot(bias_0, bias_90)
    bottom = math.atan2(-bias_0, bias_90) if gravity > 0.0 else 0.0
    for q in (0.7, -2.1, 2.9):  # WHY checked: a second harmonic (another moving body, a spring) is not one sinusoid
        bias, other = at(q)
        if abs(bias - gravity * math.sin(q - bottom)) > 1e-6 * max(1.0, gravity) or abs(other - inertia) > 1e-9 * max(1.0, inertia):
            raise ValueError(f"{getattr(rd, 'name', rd)!r}: the load on {actuator.joint!r} is not one sinusoid with a constant inertia "
                             "(several moving bodies?): a one-joint backend cannot carry it")
    servo = getattr(actuator, "model", None)
    coulomb, viscous, backlash = _stated(servo, COULOMB), _stated(servo, VISCOUS), _stated(servo, BACKLASH)
    return {
        "joint": actuator.joint,
        "armature_kg_m2": inertia,
        "gravity_nm": gravity,
        "gravity_bottom_rad": bottom,
        "frictionloss_nm": coulomb if coulomb is not None else float(model.dof_frictionloss[dof]),
        "damping_nm_s_rad": viscous if viscous is not None else float(model.dof_damping[dof]),
        "friction_stribeck_drop_nm": 0.0,
        "friction_stribeck_speed_rad_s": None,
        "backlash_rad": backlash if backlash is not None else 0.0,
    }


def mjcf_of(rd: Any) -> str:
    """The description's own MJCF (MjcfConfig with no model file plays it)."""
    lower = getattr(rd, "to_mjcf_string", None)
    if not callable(lower):
        from robot_msgs.control import BackendUnavailable  # noqa: PLC0415

        raise BackendUnavailable(f"MjcfConfig(model=None) plays the description's own MJCF; {type(rd).__name__} has no to_mjcf_string()")
    return lower()


__all__ = ["actuator_of", "is_design", "mjcf_of", "mounted_values"]
