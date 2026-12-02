"""The whole fit stage of probe_surfaces: planes per surface, the CAD model as one body, each part on its own, and a
verdict per surface.

    fit = fit_probed_surfaces(scene, contacts, model=("belt", "rail_near", "rail_far"))
    fit.scene                               # the refit scene ("after"); fit.nominal is "before"
    fit.planes["belt:p0:+z"]                # SurfacePlaneFit: this face's own plane
    fit.model, fit.parts                    # ModelFit of the group; SceneObjectFit of each probed element after it
    fit.before_m, fit.after_m               # per contact: distance to its face before and after
    fit.verdicts["belt:p0:+z"], fit.verdict # green / yellow / red with the gate that decided it

Zach, 2026-12-02: "In the fitting step we have the option to fit planes … Also we can fit a nominal CAD model to the
points, and possibly fit individual links within that CAD, so just the local part is done." The three options are
three pure functions (fit_surface_planes, fit_scene_model, fit_scene_objects); this runs the ones asked for on the
SAME contacts and puts their answers in one value.

Stages, in order:
1. `planes=True`: fit_surface_planes(scene, contacts) on the NOMINAL scene.
2. `model=[ids]`: fit_scene_model moves that group as one rigid body.
3. `parts=True`: fit_scene_objects refits each probed element on its own, starting from the scene stage 2 left, so a
   part's delta is "relative to the assembly". With `model=None` this is fit_scene_objects on the nominal scene,
   unchanged.
An element with no contacts that is in no model group never moves. (One inside the group moves with the group: that
is what fitting the assembly means.)

Verdict words (calm UI rule: green / yellow / red plus the named gate, never PASS / FAIL). Per surface, the first
line that applies:

    red     no_contacts        every contact on the surface was dropped by the fits (past the face's edge)
    red     moved_past_limit   a fit of this surface (its plane, its element, its model group) refused: it had to
                               move or turn farther than its limit (wrong surface? wrong object?)
    red     rms                the plane's rms, or this surface's contacts against the final scene, is over max_rms_m
    yellow  few_contacts       fewer than 3 contacts
    yellow  unobserved         the contacts leave part of the plane unobserved (`why` names it: tilt_u, tilt_v)
    yellow  leave_one_out      the worst leave-one-out error is over max_rms_m
    green   fitted             none of the above

The overall `verdict` is the worst surface's (red over yellow over green; the first such surface), with its gate and
its `surface`. Fail closed: with no contacts at all nothing is green and the verdict is red / no_contacts.
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import Any

from robot_msgs.geometry import Pose
from robot_msgs.manipulation.collision_scene import CollisionScene

from .scene_model import ModelFit
from .scene_objects import ObjectFit, SceneObjectFit
from .surface_planes import SurfacePlaneFit, _float, _json_float

SCHEMA = "bam-probed-surfaces-fit/1"
STATUSES = ("green", "yellow", "red")          # best first
GATE_STATUS = {"fitted": "green", "leave_one_out": "yellow", "unobserved": "yellow", "few_contacts": "yellow",
               "rms": "red", "moved_past_limit": "red", "no_contacts": "red"}
GATES = tuple(GATE_STATUS)

__all__ = ["GATES", "GATE_STATUS", "SCHEMA", "STATUSES", "ProbedSurfacesFit", "fit_probed_surfaces", "worst_verdict"]


def worst_verdict(verdicts: Mapping[str, Mapping[str, str]]) -> dict[str, str]:
    """The overall verdict of per-surface verdicts: the worst surface's status, gate and why, plus its `surface` key
    (red over yellow over green; among equals the first). No surfaces at all is red / no_contacts: nothing was
    measured, so nothing may read as fine."""
    if not verdicts:
        return {"status": "red", "gate": "no_contacts", "why": "no contacts", "surface": ""}
    surface = max(verdicts, key=lambda key: STATUSES.index(verdicts[key]["status"]))   # max keeps the first of equals
    worst = verdicts[surface]
    return {"status": worst["status"], "gate": worst["gate"], "why": worst.get("why", ""), "surface": surface}


def _rms(values: Mapping[str, float]) -> float:
    return math.sqrt(sum(v * v for v in values.values()) / len(values)) if values else math.nan


@dataclass(frozen=True)
class ProbedSurfacesFit:
    """Everything the fit stage found, on one set of contacts.

    - `nominal`: the scene as given ("before"). `scene`: the final refit scene ("after"), a new value.
    - `planes`: per surface key, its own plane fit (empty when planes were not asked for).
    - `model`: the whole-model rigid fit, when a model group was named. `parts`: the per-element fits, run on the
      scene after the model fit (None when parts were not asked for).
    - `before_m` / `after_m`: per contact name, the signed distance from the probe centre to its face grown by the
      probe radius, in the nominal scene and in the final one. Every contact has an entry in both.
    - `verdicts`: per surface that has contacts, in the contacts' first-seen order:
      {"status": green | yellow | red, "gate": one of GATES, "why": plain words}.
      `verdict`: the overall, as worst_verdict gives it ({"status", "gate", "why", "surface"}).
    A value that reads better than its surfaces cannot be built: the constructor refuses it."""

    nominal: CollisionScene
    planes: Mapping[str, SurfacePlaneFit]
    model: ModelFit | None
    parts: SceneObjectFit | None
    scene: CollisionScene
    before_m: Mapping[str, float]
    after_m: Mapping[str, float]
    verdicts: Mapping[str, Mapping[str, str]]
    verdict: Mapping[str, str]

    def __post_init__(self) -> None:
        object.__setattr__(self, "planes", dict(self.planes))
        object.__setattr__(self, "before_m", {str(k): float(v) for k, v in self.before_m.items()})
        object.__setattr__(self, "after_m", {str(k): float(v) for k, v in self.after_m.items()})
        object.__setattr__(self, "verdicts", {str(k): {str(a): str(b) for a, b in v.items()}
                                              for k, v in self.verdicts.items()})
        object.__setattr__(self, "verdict", {str(a): str(b) for a, b in self.verdict.items()})
        if set(self.before_m) != set(self.after_m):
            raise ValueError("ProbedSurfacesFit: before_m and after_m must name the same contacts")
        for surface, verdict in self.verdicts.items():
            _check_verdict(f"verdicts[{surface!r}]", verdict)
        _check_verdict("verdict", self.verdict)
        worst = worst_verdict(self.verdicts)
        # WHY refused here and not only in fit_probed_surfaces: fail closed is a property of the VALUE, so a result
        # loaded from a file or built by hand cannot say green over a red surface, or over no contacts
        if self.verdict["status"] != worst["status"]:
            raise ValueError(f"ProbedSurfacesFit.verdict is {self.verdict['status']} but its surfaces make it "
                             f"{worst['status']} ({worst['gate']}: {worst['surface'] or 'no surfaces'})")
        if not self.before_m and any(v["status"] == "green" for v in self.verdicts.values()):
            raise ValueError("ProbedSurfacesFit: no contacts, so no surface can be green")

    @property
    def status(self) -> str:
        """green | yellow | red: the overall verdict's status."""
        return self.verdict["status"]

    @property
    def before_rms_m(self) -> float:
        """rms of every contact against the nominal scene (nan with no contacts)."""
        return _rms(self.before_m)

    @property
    def after_rms_m(self) -> float:
        """rms of every contact against the final scene (nan with no contacts)."""
        return _rms(self.after_m)

    def to_dict(self) -> dict[str, Any]:
        return {"schema": SCHEMA, "nominal": self.nominal.to_dict(),
                "planes": {key: fit.to_dict() for key, fit in self.planes.items()},
                "model": None if self.model is None else self.model.to_dict(),
                "parts": None if self.parts is None else _parts_to_dict(self.parts),
                "scene": self.scene.to_dict(), "before_m": dict(self.before_m), "after_m": dict(self.after_m),
                "verdicts": {key: dict(v) for key, v in self.verdicts.items()}, "verdict": dict(self.verdict)}

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> ProbedSurfacesFit:
        if data.get("schema") != SCHEMA:
            raise ValueError(f"not a {SCHEMA} record: schema is {data.get('schema')!r}")
        return cls(nominal=CollisionScene.from_dict(data["nominal"]),
                   planes={key: SurfacePlaneFit.from_dict(v) for key, v in data["planes"].items()},
                   model=None if data["model"] is None else ModelFit.from_dict(data["model"]),
                   parts=None if data["parts"] is None else _parts_from_dict(data["parts"]),
                   scene=CollisionScene.from_dict(data["scene"]), before_m=dict(data["before_m"]),
                   after_m=dict(data["after_m"]), verdicts=dict(data["verdicts"]), verdict=dict(data["verdict"]))


def _check_verdict(where: str, verdict: Mapping[str, str]) -> None:
    status, gate = verdict.get("status"), verdict.get("gate")
    if status not in STATUSES:
        raise ValueError(f"ProbedSurfacesFit.{where}: status {status!r} is not one of {STATUSES}")
    if gate not in GATE_STATUS:
        raise ValueError(f"ProbedSurfacesFit.{where}: gate {gate!r} is not one of {GATES}")
    if GATE_STATUS[gate] != status:
        raise ValueError(f"ProbedSurfacesFit.{where}: gate {gate!r} is {GATE_STATUS[gate]}, not {status}")


def _parts_to_dict(parts: SceneObjectFit) -> dict[str, Any]:
    """A SceneObjectFit WITH its scene (its own to_dict keeps only the digest), nan as None."""
    objects = {}
    for key, fit in parts.objects.items():
        record = fit.to_dict()
        record["rms_m"] = _json_float(record["rms_m"])
        record["interval"] = {k: _json_float(v) for k, v in record["interval"].items()}
        objects[key] = record
    return {"scene": parts.scene.to_dict(), "objects": objects}


def _parts_from_dict(data: Mapping[str, Any]) -> SceneObjectFit:
    objects = {}
    for key, record in data["objects"].items():
        objects[key] = ObjectFit(
            element=str(record["element"]), seed_pose=Pose.from_array(record["seed_pose"]),
            fitted_pose=Pose.from_array(record["fitted_pose"]), delta=dict(record["delta"]),
            interval=dict(record["interval"]), observed=tuple(record["observed"]),
            unobserved=tuple(record["unobserved"]), points=int(record["points"]), dropped=dict(record["dropped"]),
            residuals_m=dict(record["residuals_m"]), rms_m=_float(record["rms_m"]),
            converged=bool(record["converged"]), ok=bool(record["ok"]), why=str(record.get("why", "")))
    return SceneObjectFit(CollisionScene.from_dict(data["scene"]), objects)


def fit_probed_surfaces(scene: CollisionScene, contacts: Any, *, model: Sequence[str] | None = None,
                        parts: bool = True, planes: bool = True, max_rms_m: float = 0.0005,
                        **gates: Any) -> ProbedSurfacesFit:
    """The whole fit stage on one set of contacts: planes per surface, the model group as one body, each probed
    element on its own, and a verdict per surface (the stages and the verdict rule are in the module docstring).

    `scene`: the nominal scene; it is returned as `.nominal`, unchanged. `contacts`: a ProbeContacts or its for_fit()
    records (sim2real.fit.contact_records). `model`: element ids that move as ONE rigid body first (fit_scene_model),
    or None. `parts`: then refit each probed element on its own (fit_scene_objects on the model-fitted scene).
    `planes`: fit a plane per probed planar surface (fit_surface_planes on the nominal scene).

    `max_rms_m` gates the planes, the parts and the verdicts. The model group keeps fit_scene_model's own, wider rms
    gate: parts with their own offsets are expected to leave a residual on the shared fit, and stage 3 takes it up.
    `**gates` are the stage functions' other keyword gates, passed to every stage that has a parameter of that name:
    max_offset_m, max_tilt_deg (planes); max_shift_m, max_rotation_deg, edge_tolerance_m, point_sigma_m (model and
    parts); origin_xyz_m (model). Any other name raises TypeError.

    Fits on ALL contacts (no hold-out); the honest per-contact error is the planes' leave-one-out. With `model=None`
    and `parts=True` the fitted poses are exactly fit_scene_objects' on the same records. Elements that were not
    probed and are in no model group never move. No contacts: no planes, no surface verdicts, nothing moved, and the
    verdict is red / no_contacts. Nothing is mutated."""
    raise NotImplementedError("fit: fit_probed_surfaces (planes, model, parts and a verdict per surface)")
