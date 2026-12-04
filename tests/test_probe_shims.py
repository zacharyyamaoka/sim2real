"""The probe API moved to robot_probe (2026-12-04): every old sim2real import path is the moved module itself, the
numbers repeated across the move are still equal, and what stayed here (the UR5e copy) gained what robot_probe asks.

    tools/probe-surfaces python -m pytest -q tests/test_probe_shims.py
"""

from __future__ import annotations

import importlib
from pathlib import Path

import numpy as np
import pytest

MOVED = {
    "sim2real.fit.surface_planes": "robot_probe.fit.surface_planes",
    "sim2real.fit.scene_model": "robot_probe.fit.scene_model",
    "sim2real.fit.scene_objects": "robot_probe.fit.scene_objects",
    "sim2real.fit.probed_surfaces": "robot_probe.fit.probed_surfaces",
    "sim2real.fit.contact_records": "robot_probe.fit.contact_records",
    "sim2real.sim.probe_world": "robot_probe.sim.probe_world",
    "sim2real.probe.result": "robot_probe.result",
    "sim2real.probe.robot_view": "robot_probe.robot_view",
    "sim2real.probe.run": "robot_probe.run",
    "sim2real.probe.viewer": "robot_probe.viewer",
    "sim2real.probe.cell": "robot_probe.examples.conveyor_cell",
}


@pytest.mark.parametrize("old", sorted(MOVED))
def test_every_old_path_is_the_moved_module(old):
    """`import <old>` and `from <old> import x` give robot_probe's own module and objects (private names too)."""
    moved = importlib.import_module(MOVED[old])
    assert importlib.import_module(old) is moved
    package, _, leaf = old.rpartition(".")
    assert getattr(importlib.import_module(package), leaf) is moved


def test_the_front_door_names_are_robot_probes():
    import robot_probe
    from sim2real.probe import ProbeSurfacesResult, RobotView, probe_surfaces

    assert (probe_surfaces, ProbeSurfacesResult, RobotView) == (robot_probe.probe_surfaces,
                                                                 robot_probe.ProbeSurfacesResult, robot_probe.RobotView)


def test_the_cells_link_margin_is_the_arms():
    """robot_probe's conveyor cell repeats the UR5e copy's LINK_MARGIN_M (it may not import the arm): equal."""
    from robot_probe.examples import conveyor_cell
    from sim2real.probe import arm

    assert conveyor_cell.LINK_MARGIN_M == arm.LINK_MARGIN_M


def test_the_viewers_own_colour_maps_are_robot_reachs():
    """robot_probe.viewer_parts copies robot_reach's maps (a leaf may not import a leaf): held equal here."""
    codes = pytest.importorskip("robot_reach.codes")
    from robot_probe import viewer_parts

    assert dict(viewer_parts.COLORMAPS) == dict(codes.COLORMAPS)
    values = np.linspace(-0.2, 1.3, 31)
    for name in codes.COLORMAPS:
        for reverse in (False, True):
            assert np.array_equal(viewer_parts.colormap_rgb(values, 0.0, 1.0, name, reverse),
                                  codes.colormap_rgb(values, 0.0, 1.0, name, reverse))


def test_the_ur5e_names_each_of_its_eight_branches_once_and_batches_its_fk():
    pytest.importorskip("robot_reach")
    from sim2real.probe.arm import UR5E_URDF, Ur5eProbeArm

    if not Path(UR5E_URDF).is_file():
        pytest.skip(f"the UR5e URDF is not on this machine ({UR5E_URDF})")
    arm = Ur5eProbeArm()
    for xyz, approach in (((0.45, 0.10, 0.0), (0, 0, -1)), ((0.30, -0.20, 0.20), (1, 0, 0))):
        solutions, _ = arm.solutions(xyz, approach)
        assert len(solutions) == 8
        assert len({arm.branch(q) for q in solutions}) == 8, [arm.branch(q) for q in solutions]
        assert np.allclose(arm.tool_positions(solutions), np.asarray(xyz), atol=1e-7)
        assert np.allclose(arm.tool_positions(solutions[:1])[0], arm.tool_position(solutions[0]), atol=1e-12)
    # the ruler can fail: a posture moved a whole turn on the elbow is the same branch, the opposite elbow is not
    q = solutions[0].copy()
    turned = q.copy()
    turned[2] -= 2 * np.pi
    assert arm.branch(turned) == arm.branch(q)
    flipped = q.copy()
    flipped[2] = -flipped[2]
    assert arm.branch(flipped) != arm.branch(q)
