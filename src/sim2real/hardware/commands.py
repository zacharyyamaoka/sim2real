"""What one servo is told to do, read off a robot_msgs ServoCommand the same way on every backend here.

WHY one rule for every backend (the Joint Command Controller's compat test, 2026-11-28; the rule copied from like_keras 36ab53c,
examples/hw_backends/backends.py servo_mode, never moved): a JCC stop tick is mode "stop", position NaN, max_effort 0. Read as a
position target, the bench's real backend clamped the NaN to its window edge and sent a powered move, not limp. So:

- `mode` "stop" is limp (moteus make_stop), "brake" is make_brake;
- a "position" command whose position is not finite, or whose max_effort is 0, is a stop too (fail closed);
- the torque cap is min(the backend's cap, max_effort) when max_effort is finite.
"""

from __future__ import annotations

import math

from robot_msgs.control import ServoCommand

# The declared ranges of the settings HardwareInterface.configure may change (robot_msgs: describe -> validate -> set -> read back).
# WHY these two numbers, both the stock's own: a cap above the board's maximum_torque is not one the board runs (MujocoConfig.cap_nm's
# default, CAN 11's stations schedule: 4 N.m); a write period longer than the board watchdog times the board out between two writes
# (MujocoConfig.watchdog_s's default, 0.25 s).
BOARD_MAX_TORQUE_NM = 4.0
BOARD_WATCHDOG_S = 0.25


def cap_setting(cap_nm: float):
    from dataclass_values import Value  # noqa: PLC0415

    return Value(float(cap_nm), "N.m", low=0.0, high=BOARD_MAX_TORQUE_NM, source="the board's maximum_torque (CAN 11 schedule)")


def period_setting(period_s: float, watchdog_s: float = BOARD_WATCHDOG_S):
    from dataclass_values import Value  # noqa: PLC0415

    return Value(float(period_s), "s", low=0.0, high=float(watchdog_s), source="the board watchdog: one write per timeout at least")


def servo_mode(command: ServoCommand, index: int = 0) -> str:
    """``"position"``, ``"stop"`` or ``"brake"`` for servo `index` (robot_msgs SERVO_MODES), failing closed (module WHY)."""
    mode = "position" if command.mode is None else str(command.mode[index])
    if mode != "position":
        return mode
    if not math.isfinite(float(command.position[index])):
        return "stop"
    if command.max_effort is not None and float(command.max_effort[index]) == 0.0:
        return "stop"
    return "position"


def capped(command: ServoCommand, cap: float, index: int = 0) -> float:
    """min(`cap`, max_effort) when the command's max_effort is finite, else `cap` (NaN = the board's default)."""
    if command.max_effort is not None and math.isfinite(float(command.max_effort[index])):
        return min(float(cap), float(command.max_effort[index]))
    return float(cap)


def optional(values, index: int = 0, default: float = 0.0) -> float:
    """values[index], or `default` when the array is absent or the entry is NaN (robot_msgs: NaN = board default)."""
    if values is None:
        return default
    value = float(values[index])
    return default if math.isnan(value) else value


__all__ = ["capped", "optional", "servo_mode"]
