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

import numpy as np

from robot_msgs.geometry import Pose
from robot_msgs.manipulation.collision_scene import CollisionScene
from robot_msgs.shape import SolidPrimitive

from .contact_records import contact_records
from .scene_objects import _contact_rows, _delta_report, _fit_rigid, _refusals, _rms, rotvec_matrix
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
    ids = tuple(str(element_id) for element_id in element_ids)
    if not ids:
        raise ValueError("fit_scene_model needs at least one element in the group")
    if len(set(ids)) != len(ids):
        raise ValueError(f"fit_scene_model: an element is named twice in {ids}")
    seeds = {element_id: scene.element(element_id).pose.to_matrix() for element_id in ids}   # KeyError if absent
    origin = (np.mean([seed[:3, 3] for seed in seeds.values()], axis=0) if origin_xyz_m is None
              else np.asarray(origin_xyz_m, float))
    if origin.shape != (3,) or not np.all(np.isfinite(origin)):
        raise ValueError(f"fit_scene_model: origin_xyz_m needs 3 finite numbers, got {origin_xyz_m!r}")
    rows = _contact_rows(scene, [record for record in contact_records(contacts) if record["element"] in ids])

    def place(delta: np.ndarray) -> dict[str, np.ndarray]:
        return {element_id: _group_moved(seed, delta, origin) for element_id, seed in seeds.items()}

    length = max(_reach(scene, ids, origin), 0.05)
    scale = np.array([1, 1, 1, 1 / length, 1 / length, 1 / length])   # rotations in metres at the group's size
    fit = _fit_rigid(rows, place, scale, edge_tolerance_m=edge_tolerance_m, point_sigma_m=point_sigma_m,
                     tolerance=_TOLERANCE)
    observed = tuple(name for name in MODEL_DOF if name not in fit.unobserved)
    delta, interval = _delta_report(fit.delta, fit.covariance, fit.unobserved)
    rms = _rms(fit.residuals)
    before = np.array([row.face.residual(seeds[row.element], row.center, row.radius) for row in fit.used])
    why = _refusals(observed, fit.delta, rms, max_shift_m=max_shift_m, max_rotation_deg=max_rotation_deg,
                    max_rms_m=max_rms_m, what="model")
    fitted = scene
    if observed:
        # WHY moved even when a gate refused it (as fit_scene_objects moves a refused object): the scene shows what
        # the contacts say, and `ok` / `why` say not to trust it
        fitted = scene.with_elements([_annotated(scene.element(element_id), pose, len(fit.used), rms, fit.unobserved)
                                      for element_id, pose in place(fit.delta).items()])
    return ModelFit(elements=ids, origin_xyz_m=tuple(float(v) for v in origin), delta=delta, interval=interval,
                    observed=observed, unobserved=tuple(name for name in MODEL_DOF if name in fit.unobserved),
                    points=len(fit.used), dropped=dict(fit.dropped),
                    residuals_m={row.name: float(v) for row, v in zip(fit.used, fit.residuals, strict=True)},
                    before_rms_m=_rms(before), rms_m=rms, converged=bool(fit.converged), ok=not why,
                    why="; ".join(why), scene=fitted)


# the observability rule's relative singular-value tolerance: fit_scene_objects' default
_TOLERANCE = 1e-3


def _group_moved(seed: np.ndarray, delta: np.ndarray, origin: np.ndarray) -> np.ndarray:
    """`seed` (4x4) moved by the group's correction: turned by the rotation vector delta[3:] about `origin`, then
    shifted by delta[:3]."""
    rotation = rotvec_matrix(delta[3:])
    out = np.eye(4)
    out[:3, :3] = rotation @ seed[:3, :3]
    out[:3, 3] = origin + rotation @ (seed[:3, 3] - origin) + delta[:3]
    return out


def _reach(scene: CollisionScene, ids: Sequence[str], origin: np.ndarray) -> float:
    """How far the group reaches from `origin` (m): the farthest primitive centre plus that primitive's half size. A
    turn of 1 rad moves the group's farthest face by about this much, so it sets the rotations' scale."""
    reach = 0.0
    for element_id in ids:
        for shape, frame in scene.element(element_id).shapes():
            if isinstance(shape, SolidPrimitive):
                half = float(np.max(np.asarray(shape.dimensions, float))) / 2
                reach = max(reach, float(np.linalg.norm(frame[:3, 3] - origin)) + half)
    return reach


def _annotated(element, pose_matrix: np.ndarray, points: int, rms: float, unobserved: Sequence[str]):
    """The element moved to `pose_matrix`, its `why` saying so (as fit_scene_objects annotates a refit element)."""
    return element.moved(Pose.from_matrix(pose_matrix)).replace(
        why=(element.why + " | " if element.why else "") + f"moved with its model group, refit to {points} contacts "
            f"(rms {rms * 1e3:.3f} mm, unobserved {','.join(unobserved) or 'none'})")
