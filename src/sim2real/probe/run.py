"""probe_surfaces: plan -> execute -> fit, in one call.

    result = probe_surfaces(scene, surfaces, execute=geometric_executor(true_scene, robot=arm), robot=arm,
                            model=("belt", "rail_near", "rail_far"), robot_view=arm.view(), truth=true_scene)
    result.summary(); result.save(folder); result.view()

Zach, 2026-12-02: "we want it to be quite pure and functional … Stages: 1. Plan — what are all the poses you are
gonna go to. 2. Execute — actually doing it. 3. Fitting — once you had the data what are you going to do now."
The three stages are three functions that each work alone (robot_skills plan_probe_surfaces, an executor,
sim2real.fit fit_probed_surfaces); this is only their composition. The one impure part is `execute`, and it is the
caller's: the kinematic sim (sim2real.sim.probe_world.geometric_executor), the MuJoCo twin, or a real arm.
"""

from __future__ import annotations

from collections.abc import Callable, Mapping, Sequence
from datetime import datetime, timezone
from types import MappingProxyType
from typing import Any

from robot_msgs.manipulation.collision_scene import CollisionScene
from robot_skills.skills.calibrate.probe_surfaces import (ProbeContacts, ProbeSurfacesPlan, Surface,
                                                          plan_probe_surfaces)

from sim2real.fit.probed_surfaces import fit_probed_surfaces

from .result import ProbeSurfacesResult
from .robot_view import RobotView

__all__ = ["probe_surfaces"]

_NO_OPTIONS: Mapping[str, Any] = MappingProxyType({})


def probe_surfaces(scene: CollisionScene, surfaces: Sequence[Surface], *,
                   execute: Callable[[ProbeSurfacesPlan], ProbeContacts], probe_radius_m: float = 0.010,
                   robot: Any = None, model: Sequence[str] | None = None,
                   plan_options: Mapping[str, Any] = _NO_OPTIONS, fit_options: Mapping[str, Any] = _NO_OPTIONS,
                   robot_view: RobotView | None = None, truth: CollisionScene | None = None,
                   name: str = "") -> ProbeSurfacesResult:
    """plan_probe_surfaces -> execute(plan) -> fit_probed_surfaces. The only impure part is `execute`, and it is the
    caller's.

    - `scene`: the NOMINAL scene; it becomes result.nominal and is what the plan and the fit start from.
    - `surfaces`: what to probe and how (Surface with Taps or Follow), in the order they run.
    - `execute`: any Callable[[ProbeSurfacesPlan], ProbeContacts]. It is called once, with the plan.
    - `robot`: the planner's optional copy of the arm (inverse_kinematics / probe_joints); passed to the planner
      only. Give the executor its own.
    - `model`: element ids fitted as one rigid body before the parts (fit_probed_surfaces' `model`).
    - `plan_options` / `fit_options`: further keywords for plan_probe_surfaces / fit_probed_surfaces. Naming one
      this function already passes (probe_radius_m, robot, model) raises TypeError.
    - `robot_view`, `truth`, `name`: stored on the result as given (truth: the hidden scene of a simulation).
      stamp_utc is the time the run finished, ISO 8601 UTC to the second.

    The fit runs on `contacts.for_fit()`. An execute that returns no contacts still returns a result: its verdict is
    red (no_contacts), never an exception that hides the plan. Nothing given is mutated."""
    surfaces = tuple(surfaces)
    plan_options, fit_options = dict(plan_options), dict(fit_options)
    for options, taken, what in ((plan_options, ("probe_radius_m", "robot"), "plan_options"),
                                 (fit_options, ("model",), "fit_options")):
        twice = sorted(set(options) & set(taken))
        if twice:
            raise TypeError(f"probe_surfaces: {what} names {twice}, which probe_surfaces passes itself")
    plan = plan_probe_surfaces(scene, surfaces, probe_radius_m=probe_radius_m, robot=robot, **plan_options)
    contacts = execute(plan)
    fit = fit_probed_surfaces(scene, contacts.for_fit(), model=model, **fit_options)
    stamp_utc = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    return ProbeSurfacesResult(nominal=scene, plan=plan, contacts=contacts, fit=fit, robot=robot_view, truth=truth,
                               name=name, stamp_utc=stamp_utc)
