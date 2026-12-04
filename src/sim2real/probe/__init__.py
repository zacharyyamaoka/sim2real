"""sim2real.probe: probe the surfaces of a scene in one call: plan, execute, fit, and look at the result.

MOVED (2026-12-04): the API now lives in robot_probe, its own robot-sdk package (a leaf); result, robot_view, run,
viewer and cell here are that package's modules under their old names, and sim2real.fit / sim2real.sim forward the same
way. What stays here is what needs an arm: the UR5e copy (arm.py, on robot_reach) and the demo (__main__: `demo` also
writes the run's trace.npz and trace.rrd). New code: `from robot_probe import probe_surfaces, ...`.

    from sim2real.probe import probe_surfaces
    from sim2real.probe.cell import CELL_MODEL, CELL_SURFACES, conveyor_cell, conveyor_cell_truth
    from sim2real.probe.arm import Ur5eProbeArm
    from sim2real.sim.probe_world import geometric_executor

    nominal, truth = conveyor_cell(), conveyor_cell_truth()
    arm = Ur5eProbeArm(nominal)
    result = probe_surfaces(nominal, CELL_SURFACES, execute=geometric_executor(truth, robot=arm), robot=arm,
                            model=CELL_MODEL, robot_view=arm.view(), truth=truth)
    result.summary(); result.save(folder); result.view()

Zach, 2026-12-02 ("General solution for probing surfaces"): a robot, a scene, any surfaces of it, a probe type
(touching 3x / 9x / 16x / 32x, or continuous following), in three stages: plan, execute, fit. Where each stage lives:

    1 PLAN      robot_probe.plan (re-exported by robot_skills.skills.calibrate.probe_surfaces, which adds tap_spec)
    2 EXECUTE   robot_probe.sim (the kinematic sim), robot_skills' MuJoCo twin harness, or a real arm
    3 FIT       robot_probe.fit: surface_planes, scene_model, scene_objects, probed_surfaces

WHY this folder sits right of every layer (tests/test_layers.py, FRONT): it is the one place that imports
robot_skills, sim2real.fit and sim2real.sim together, so it may import any layer and no layer may import it, as
sim2real.twin. fit/ never imports robot_skills (it reads plain records); sim/ reaches robot_skills only inside a
function.

Modules: run (probe_surfaces), result (ProbeSurfacesResult), robot_view (RobotView), cell (the demo conveyor cell),
arm (Ur5eProbeArm), viewer (the viser viewer), __main__ (`python -m sim2real.probe demo | view`).
"""

from .result import ProbeSurfacesResult
from .robot_view import RobotView
from .run import probe_surfaces

__all__ = ["ProbeSurfacesResult", "RobotView", "probe_surfaces"]
