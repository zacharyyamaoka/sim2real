"""The fitted values a calibration record can hold, by name, each with the SI unit it is stored in.

A record key is ``"<joint>.<name>"`` (``"can11_hinge.gravity_moment"``). The names below are the shared vocabulary: a key ending in
one of them must carry its unit. Other names are allowed (the list grows by addition), they are simply not unit-checked here.

WHY SI only (Zach, 2026-11-11, angles in degrees): code and data stay in radians; degrees appear only where a person reads the value
(``describe``).
"""

from __future__ import annotations

ENCODER_ZERO_OFFSET = "encoder_zero_offset"  # rad: joint angle = sign * (board angle) + this offset
JOINT_SIGN = "joint_sign"  # +1 or -1: which way the board's positive direction turns the joint
KT_SCALE = "kt_scale"  # 1: measured torque constant / datasheet torque constant
COULOMB_FRICTION = "coulomb_friction"  # N.m: the constant part of friction torque
VISCOUS_FRICTION = "viscous_friction"  # N.m.s/rad: friction torque per unit joint speed
ARMATURE = "armature"  # kg.m^2: rotor inertia reflected to the joint
GRAVITY_MOMENT = "gravity_moment"  # kg.m: mass x distance from the axis to the centre of mass (x g = torque at horizontal)
BACKLASH = "backlash"  # rad: free play at the joint

UNITS = {
    ENCODER_ZERO_OFFSET: "rad",
    JOINT_SIGN: "1",
    KT_SCALE: "1",
    COULOMB_FRICTION: "N.m",
    VISCOUS_FRICTION: "N.m.s/rad",
    ARMATURE: "kg.m^2",
    GRAVITY_MOMENT: "kg.m",
    BACKLASH: "rad",
}


def key(joint: str, name: str) -> str:
    """The record key of ``name`` on ``joint``."""
    return f"{joint}.{name}"


def name_of(record_key: str) -> str:
    """The parameter name a record key ends in (the part after the last dot)."""
    return record_key.rsplit(".", 1)[-1]


def unit_of(record_key: str) -> str:
    """The SI unit a shared-vocabulary key is stored in; KeyError for a name outside the vocabulary."""
    return UNITS[name_of(record_key)]
