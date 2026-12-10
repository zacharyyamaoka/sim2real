"""What one servo is told to do, read off a robot_msgs ServoCommand the same way on every backend here.

WHY one rule for every backend (the Joint Command Controller's compat test, 2026-11-28; the rule copied from like_keras 36ab53c,
examples/hw_backends/backends.py servo_mode, never moved): a JCC stop tick is mode "stop", position NaN, max_effort 0. Read as a
position target, the bench's real backend clamped the NaN to its window edge and sent a powered move, not limp. So:

- `mode` "stop" is limp (moteus make_stop), "brake" is make_brake;
- a "position" command whose position is not finite, or whose max_effort is 0, is a stop too (fail closed);
- the torque cap is min(the backend's cap, max_effort) when max_effort is finite.

A velocity command is the one exception, and only when it says so on every field: position NaN, a finite velocity and a finite,
positive max_effort (mode None or "position") is "velocity" (robot_msgs ServoCommand: NaN position = "no position target (velocity
or effort only, as moteus)"; the board integrates its control position from the velocity, starting where it is). WHY (2026-11-30, the
first real CAN 11 calibrate(on="real")): the rack runner plays the friction plateaus that way (bam_rack_twin.hardware.board sends
position NaN), and replaying those tapes as stops made 12 real runs unusable. A JCC stop tick (mode "stop", cap 0), a limp joint (cap
0) and a bare NaN position (no velocity or no cap) all stay stops. A backend that cannot play velocity mode refuses it.
"""

from __future__ import annotations

import math

from robot_msgs.control import ServoCommand

# The declared ranges of the settings HardwareInterface.configure may change (robot_msgs: describe -> validate -> set -> read back).
# A write period longer than the board watchdog times the board out between two writes (MujocoConfig.watchdog_s's default, 0.25 s).
# WHY 12.416 N.m and not a chosen number (Zach, 2026-11-13: a torque cap is the motor datasheet's PEAK torque x gear ratio x gearbox
# efficiency, bounded by the board's current x Kt and by the gearbox rating, never a hand-set conservative value): it is the CAN 11
# pendulum servo's datasheet cap, robot_models compose_servo(jmc-60asm200-5-1024c, stepperonline-ad60-g10-d14,
# mjbots-moteus-r4-11).peak_torque = 1.28 N.m x 10 x 0.97 (robotparts 2c836c0), the smallest of the rule's three bounds: the gearbox's
# max permissible torque is 18 N.m, and the board's own ceiling servo.max_current_A x Kt / rotor_to_output_ratio read back 14.64 N.m at
# 20 A (2026-12-10, /archive/datasets/bam_rig/rack_2026-12-10/m2_can11_config/step0). The same value as the hardware folder's cap_nm
# (bam_ws src/core/bam_robot_descriptions/hardware/pendulum_can11/hardware.py), where tests/test_pendulum_from_parts.py recomputes it
# from the parts; sim2real's runtime is robot_msgs only, so it is cited here, not derived (sim2real.hwi derives a folder's own ceiling
# from robotparts when it can: hwi/datasheet.effort_high). It was 4.0 until 2026-12-10: a host-side cap from CAN 11's old station
# schedule, never a board config key (the board holds no torque-cap key; its only ceiling is servo.max_current_A), and below the
# 4.66 N.m that holds the link level. This is the CEILING configure() accepts; each config's cap_nm default (the cap a run gets when
# it names none) is unchanged, and a continuous hold should stay under the servo's rated 6.208 N.m.
BOARD_MAX_TORQUE_NM = 12.416
BOARD_WATCHDOG_S = 0.25


def cap_setting(cap_nm: float, high: float = BOARD_MAX_TORQUE_NM, source: str = ""):
    """The torque cap as a declared setting, 0 .. `high` N.m. The default `high` is BOARD_MAX_TORQUE_NM (CAN 11's datasheet cap);
    sim2real.hwi passes the joint's datasheet limit from robotparts (motor peak torque x gear ratio) with its `source`.
    WHY a parameter and not a second constant: the datasheet number lives in robotparts and is never retyped here."""
    from dataclass_values import Value  # noqa: PLC0415

    return Value(float(cap_nm), "N.m", low=0.0, high=float(high), source=source or "the CAN 11 servo's datasheet cap (commands.BOARD_MAX_TORQUE_NM)")


def period_setting(period_s: float, watchdog_s: float = BOARD_WATCHDOG_S):
    from dataclass_values import Value  # noqa: PLC0415

    return Value(float(period_s), "s", low=0.0, high=float(watchdog_s), source="the board watchdog: one write per timeout at least")


def servo_mode(command: ServoCommand, index: int = 0) -> str:
    """``"position"``, ``"stop"`` or ``"brake"`` for servo `index` (robot_msgs SERVO_MODES), or ``"velocity"`` for a command that names
    a velocity and a cap and no position, failing closed (module WHY)."""
    mode = "position" if command.mode is None else str(command.mode[index])
    if mode != "position":
        return mode
    if command.max_effort is not None and float(command.max_effort[index]) == 0.0:
        return "stop"
    if not math.isfinite(float(command.position[index])):
        return "velocity" if _velocity_command(command, index) else "stop"
    return "position"


def _velocity_command(command: ServoCommand, index: int) -> bool:
    velocity, cap = command.velocity, command.max_effort
    return (velocity is not None and math.isfinite(float(velocity[index])) and cap is not None and math.isfinite(float(cap[index]))
            and float(cap[index]) > 0.0)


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


__all__ = ["BOARD_MAX_TORQUE_NM", "BOARD_WATCHDOG_S", "cap_setting", "capped", "optional", "period_setting", "servo_mode"]
