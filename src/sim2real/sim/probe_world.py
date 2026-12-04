"""MOVED to robot_probe.sim.probe_world (2026-12-04): the kinematic probe world: sphere_cast, simulate_probe_plan, geometric_executor.

This module is that one under its old name, so every existing import keeps working
(`from sim2real.sim.probe_world import ...` gets the very same objects, private names included).
WHY moved: surface probing became its own robot-sdk package, robot_probe (Zach, 2026-12-04: "make this a stable sub
assembly ... add this as a package to robot-sdk"). robot_probe is a leaf and sim2real is outer, so sim2real may import
it and the forward is allowed by the layer rule. New code imports robot_probe directly.
"""

import sys

import robot_probe.sim.probe_world as _moved

sys.modules[__name__] = _moved
