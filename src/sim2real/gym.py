"""A gymnasium Env over any robot_msgs HardwareInterface: joint position targets in, joint positions and velocities out.

    from sim2real.gym import HardwareEnv, joint_bounds
    low, high = joint_bounds(rd, ("j1",))
    env = HardwareEnv(lambda: HardwareInterface.from_robot_description(rd, MjcfConfig(model=None), config=sim_config), low=low, high=high)
    observation, info = env.reset(seed=0)
    observation, reward, terminated, truncated, info = env.step(env.action_space.sample())

WHY (Zach, Daily Note 2026-11-30: "with 1 click we are basically like generating the gym api, and now we can just focus on the mind"):
the HardwareInterface already is the one door to a robot on every backend, so the gym API is a thin skin over it, never a new plant.
It is generic: nothing here knows what robot it drives, which backend is behind it, or what the task is.

- action: one position target per joint (rad, or m), a Box between `low` and `high` (`joint_bounds` reads them from a description's
  joint limits); a step writes it as a position ServoCommand (the backend's own gains: the board PD on sim and real alike), then
  reads. One step = one `period_s` of the backend's clock.
- observation: [positions..., velocities...] as the interface reads them (joint frame, float32), unbounded: a reading is reported as
  read, never clipped into a box (a pendulum can overshoot a target, and velocity has no stated bound here).
- reward: the caller's `reward(observation, action) -> float` (default 0: the task, "the mind", is the caller's); `terminated` is
  the caller's `terminate(observation) -> bool` (default never); `truncated` after `max_steps` steps.
- reset: `connect()` again (the old interface closed first), so every episode starts from the backend's initial state and two resets
  with the same seed observe the same thing. `info` carries the backend's name and, on a simulated backend, the ground truth.

gymnasium is the `gym` extra; this module imports it at load (import sim2real.gym only where it is installed).
"""

from __future__ import annotations

from collections.abc import Callable, Sequence
from typing import Any

import gymnasium
import numpy as np
from gymnasium import spaces
from robot_msgs.control import ServoCommand


def joint_bounds(rd: Any, joints: Sequence[str]) -> tuple[tuple[float, ...], tuple[float, ...]]:
    """(low, high) of `joints`, in that order, from a description's joint limits (any element with `.name`, `.lower`, `.upper`:
    bam_robot_descriptions' joints, URDF's). A joint without both limits is refused: an unbounded target is no action space."""
    found = {getattr(e, "name", None): e for e in getattr(rd, "elements", ()) if hasattr(e, "lower") and hasattr(e, "upper")}
    missing = [j for j in joints if j not in found or found[j].lower is None or found[j].upper is None]
    if missing:
        raise ValueError(f"{getattr(rd, 'name', rd)!r} states no limits for {missing}: pass low= / high= yourself")
    return tuple(float(found[j].lower) for j in joints), tuple(float(found[j].upper) for j in joints)


class HardwareEnv(gymnasium.Env):
    """gymnasium.Env over the HardwareInterface `connect()` returns (module docstring)."""

    metadata = {"render_modes": []}

    def __init__(self, connect: Callable[[], Any], *, low: Sequence[float], high: Sequence[float],
                 reward: Callable[[np.ndarray, np.ndarray], float] | None = None,
                 terminate: Callable[[np.ndarray], bool] | None = None, max_steps: int = 1000) -> None:
        low, high = np.asarray(low, dtype=np.float32), np.asarray(high, dtype=np.float32)
        if low.ndim != 1 or low.shape != high.shape:
            raise ValueError(f"one low and one high per joint, got {low.shape} and {high.shape}")
        if not np.all(low < high):
            raise ValueError(f"every low must be below its high: {low} / {high}")
        if int(max_steps) < 1:
            raise ValueError(f"max_steps must be >= 1, got {max_steps}")
        self._connect, self._reward, self._terminate, self.max_steps = connect, reward, terminate, int(max_steps)
        self.hw = connect()
        self.joints = tuple(self.hw.joint_names)
        if len(self.joints) != low.size:
            self.hw.close()
            raise ValueError(f"{len(self.joints)} joints {list(self.joints)} and {low.size} bounds")
        self.action_space = spaces.Box(low, high, dtype=np.float32)
        self.observation_space = spaces.Box(-np.inf, np.inf, shape=(2 * low.size,), dtype=np.float32)
        self._steps = 0

    def _observe(self) -> tuple[np.ndarray, dict[str, Any]]:
        state = self.hw.read()
        velocity = state.velocity if state.velocity is not None else np.full(len(self.joints), np.nan)
        observation = np.concatenate([np.asarray(state.position, float), np.asarray(velocity, float)]).astype(np.float32)
        info = {"joints": self.joints, "backend": self.hw.backend_name, "simulated": self.hw.simulated, "stamp": float(state.header.stamp),
                "truth": state.truth, "steps": self._steps}
        return observation, info

    def reset(self, *, seed: int | None = None, options: dict[str, Any] | None = None) -> tuple[np.ndarray, dict[str, Any]]:
        super().reset(seed=seed)
        self.hw.close()
        self.hw = self._connect()
        if tuple(self.hw.joint_names) != self.joints:
            raise RuntimeError(f"connect() returned joints {list(self.hw.joint_names)}, not {list(self.joints)}")
        self._steps = 0
        return self._observe()

    def step(self, action: Any) -> tuple[np.ndarray, float, bool, bool, dict[str, Any]]:
        target = np.asarray(action, dtype=float).reshape(-1)
        if target.size != len(self.joints) or not np.all(np.isfinite(target)):
            raise ValueError(f"an action is {len(self.joints)} finite position targets, got {action!r}")
        self.hw.write(ServoCommand(name=self.joints, position=target))
        self._steps += 1
        observation, info = self._observe()
        reward = 0.0 if self._reward is None else float(self._reward(observation, target))
        terminated = False if self._terminate is None else bool(self._terminate(observation))
        return observation, reward, terminated, self._steps >= self.max_steps, info

    def close(self) -> None:
        hw = getattr(self, "hw", None)
        if hw is not None:
            hw.close()


__all__ = ["HardwareEnv", "joint_bounds"]
