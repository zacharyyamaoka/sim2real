"""Fit a nominal CAD model to probed points: a GROUP of scene elements moves as one rigid body until its probed faces
pass through the contacts.

    fit = fit_scene_model(scene, contacts, element_ids=("belt", "rail_near", "rail_far", "post_a"))
    fit.delta, fit.interval, fit.unobserved, fit.rms_m, fit.ok
    fit.scene                               # a NEW scene: the group moved, everything else untouched

WHY a group fit beside the per-element one (Zach, 2026-12-02: "we can fit a nominal CAD model to the points, and
possibly fit individual links within that CAD, so just the local part is done"): a conveyor is built as one assembly,
so most of what is wrong with its nominal pose is ONE placement error shared by the belt, the rails and the posts.
Fitting that first uses every contact on every part for six numbers (a face too small to give its own tilt still
helps), and leaves each part's own correction (fit_scene_objects, run after) small and "relative to the assembly".

The correction is in the scene frame, about `origin_xyz_m`: every element of the group gets

    position' = origin + R (position - origin) + (dx, dy, dz)        orientation' = R orientation

with R the rotation of the rotation VECTOR (roll, pitch, yaw about the scene's x, y, z), as fit_scene_objects' pose
delta (sim2real.fit.scene_objects: `DOF`, `rotvec_matrix`). `delta` and `interval` report x y z in metres and roll
pitch yaw in DEGREES.

The residual, the observability rule and the edge-drop are fit_scene_objects' own, on one shared delta: each contact's
residual is the signed distance from the probe centre to its named face grown by the probe radius; a DOF the contacts
cannot see (only top faces touched: x, y, yaw) is found from the Jacobian's null space, named in `unobserved` and held
at zero; a contact that lands past its face's edge in the fit is dropped (named in `dropped`) and the fit re-run.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
from typing import Any

from robot_msgs.manipulation.collision_scene import CollisionScene

from .surface_planes import _float, _json_float

__all__ = ["MODEL_DOF", "ModelFit", "fit_scene_model"]

MODEL_DOF = ("x", "y", "z", "roll", "pitch", "yaw")   # sim2real.fit.scene_objects.DOF: the same six, the same order


@dataclass(frozen=True)
class ModelFit:
    """One rigid correction for a group of elements.

    - `elements`: the group that moved as ONE rigid body. `origin_xyz_m`: the point the rotation is about.
    - `delta` per MODEL_DOF name: x y z in metres, roll pitch yaw in DEGREES (a rotation vector's components).
      `interval`: the 95 % half widths in the same units, None for an unobserved DOF.
    - `observed` / `unobserved`: a split of MODEL_DOF, each in MODEL_DOF's order; an unobserved DOF's delta is 0
      (held, never invented).
    - `points`: contacts the fit kept. `dropped`: contact name -> why it was left out.
    - `residuals_m`: per kept contact, signed, centre to its face grown by the radius, after the fit.
      `before_rms_m`: the kept contacts against the NOMINAL scene. `rms_m`: against the fitted one.
    - `ok`: something is observed, the fit converged inside its limits (shift, rotation) and its rms is under the
      gate; `why` names each that did not hold.
    - `scene`: a NEW scene with the group moved; elements outside the group are the nominal's, untouched."""

    elements: tuple[str, ...]
    origin_xyz_m: tuple[float, float, float]
    delta: Mapping[str, float]
    interval: Mapping[str, float | None]
    observed: tuple[str, ...]
    unobserved: tuple[str, ...]
    points: int
    dropped: Mapping[str, str]
    residuals_m: Mapping[str, float]
    before_rms_m: float
    rms_m: float
    converged: bool
    ok: bool
    why: str = ""
    # WHY keyword-only: the contract lists `scene` last, after `why`'s default; a field with no default can follow
    # one with a default only as a keyword
    scene: CollisionScene = field(kw_only=True)

    def __post_init__(self) -> None:
        object.__setattr__(self, "elements", tuple(str(e) for e in self.elements))
        object.__setattr__(self, "origin_xyz_m", tuple(float(v) for v in self.origin_xyz_m))
        object.__setattr__(self, "observed", tuple(self.observed))
        object.__setattr__(self, "unobserved", tuple(self.unobserved))
        object.__setattr__(self, "delta", {str(k): float(v) for k, v in self.delta.items()})
        object.__setattr__(self, "interval", {str(k): None if v is None else float(v)
                                              for k, v in self.interval.items()})
        object.__setattr__(self, "dropped", {str(k): str(v) for k, v in self.dropped.items()})
        object.__setattr__(self, "residuals_m", {str(k): float(v) for k, v in self.residuals_m.items()})
        if len(self.origin_xyz_m) != 3:
            raise ValueError(f"ModelFit.origin_xyz_m needs 3 numbers, got {len(self.origin_xyz_m)}")
        if sorted((*self.observed, *self.unobserved)) != sorted(MODEL_DOF):
            raise ValueError(f"ModelFit: observed {self.observed} and unobserved {self.unobserved} must split "
                             f"{MODEL_DOF} between them")
        if tuple(self.delta) != MODEL_DOF or tuple(self.interval) != MODEL_DOF:
            raise ValueError(f"ModelFit.delta and .interval are keyed by {MODEL_DOF}, in that order")
        missing = [e for e in self.elements if e not in self.scene.ids]
        if missing:
            raise ValueError(f"ModelFit.scene has no element {missing}")
        if self.ok and not self.observed:
            raise ValueError("ModelFit: a fit that observed nothing cannot be ok")

    def to_dict(self) -> dict[str, Any]:
        return {"elements": list(self.elements), "origin_xyz_m": list(self.origin_xyz_m), "delta": dict(self.delta),
                "interval": {k: _json_float(v) for k, v in self.interval.items()},
                "observed": list(self.observed), "unobserved": list(self.unobserved), "points": self.points,
                "dropped": dict(self.dropped), "residuals_m": dict(self.residuals_m),
                "before_rms_m": _json_float(self.before_rms_m), "rms_m": _json_float(self.rms_m),
                "converged": self.converged, "ok": self.ok, "why": self.why, "scene": self.scene.to_dict()}

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> ModelFit:
        return cls(elements=tuple(data["elements"]), origin_xyz_m=tuple(data["origin_xyz_m"]),
                   delta={k: data["delta"][k] for k in MODEL_DOF},
                   interval={k: data["interval"][k] for k in MODEL_DOF},
                   observed=tuple(data["observed"]), unobserved=tuple(data["unobserved"]),
                   points=int(data["points"]), dropped=dict(data["dropped"]), residuals_m=dict(data["residuals_m"]),
                   before_rms_m=_float(data["before_rms_m"]), rms_m=_float(data["rms_m"]),
                   converged=bool(data["converged"]), ok=bool(data["ok"]), why=str(data.get("why", "")),
                   scene=CollisionScene.from_dict(data["scene"]))


def fit_scene_model(scene: CollisionScene, contacts: Any, *, element_ids: Sequence[str],
                    origin_xyz_m: Sequence[float] | None = None, max_shift_m: float = 0.050,
                    max_rotation_deg: float = 5.0, max_rms_m: float = 0.002, edge_tolerance_m: float = 0.001,
                    point_sigma_m: float = 5e-5) -> ModelFit:
    """ONE rigid correction for all of `element_ids`, fitted to every contact on any of their faces (the same
    point-to-grown-face residual, observability rule and edge-drop as fit_scene_objects, on one shared pose delta).

    `contacts`: a ProbeContacts or its for_fit() records (sim2real.fit.contact_records); contacts on elements outside
    the group are ignored. `origin_xyz_m`: the point the rotation is about (default: the mean of the group's element
    origins in `scene`). An id the scene does not have raises KeyError; an empty group raises ValueError.

    Returns a ModelFit whose `scene` is new (`scene` itself is not changed): every element of the group moved by the
    fitted correction, in the DOF the contacts observe; elements outside the group untouched. With no contact on the
    group nothing moves, every DOF is unobserved and `ok` is False. `ok` is also False, with the gate in `why`, when
    the group moved more than `max_shift_m` or turned more than `max_rotation_deg` (not the seeded model?), or the
    rms is over `max_rms_m`. `point_sigma_m` floors the per-contact noise the intervals use.

    Share fit_scene_objects' core (the face model, the observable basis, the drop loop); do not fork it, and keep
    fit_scene_objects' behaviour and signature exactly (tests/test_fit_scene_objects.py)."""
    raise NotImplementedError("fit: fit_scene_model (one rigid correction for a group of elements)")
