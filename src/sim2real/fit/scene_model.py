"""MOVED to robot_probe.fit.scene_model (2026-12-04): fit_scene_model: a CAD model's elements as one rigid body.

This module is that one under its old name, so every existing import keeps working
(`from sim2real.fit.scene_model import ...` gets the very same objects, private names included).
WHY moved: surface probing became its own robot-sdk package, robot_probe (Zach, 2026-12-04: "make this a stable sub
assembly ... add this as a package to robot-sdk"). robot_probe is a leaf and sim2real is outer, so sim2real may import
it and the forward is allowed by the layer rule. New code imports robot_probe directly.
"""

import sys

import robot_probe.fit.scene_model as _moved

sys.modules[__name__] = _moved
