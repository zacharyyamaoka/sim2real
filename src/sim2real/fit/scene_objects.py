"""Refit a CollisionScene's object poses to touched points: each object moves rigidly (the DOF the touches observe)
until its touched faces pass through the touch points.

    fit = fit_scene_objects(scene, points)          # points: robot_skills touch_scene_result(...).for_fit() records
    fit.scene                                       # a NEW CollisionScene, the fitted elements moved (nothing mutated)
    fit.objects["post_a"].delta, .interval, .unobserved, .rms_m, .ok

A point is the probe sphere's centre at contact on a named face of an element (`p<i>:<face>`: +x -x +y -y +z -z of a
box primitive, or +z / -z / `side@<deg>` of a cylinder, in the primitive's frame; robot_skills.skills.calibrate.
touch_scene names them). Its residual is the signed distance from the centre to that face grown by the probe radius:
the plane for a box face or cap, the cylinder's radius for a side. WHY the grown face, not centre + radius along the
approach: a face a few degrees off the seed meets the sphere along its own normal, so the grown face is exact where the
"surface point" would carry a tilt bias.

The pose correction is world-frame about the element's origin: (dx, dy, dz) then a rotation vector (roll, pitch, yaw
about the scene's x, y, z). DOF the touched faces cannot see (a post touched only on its sides: z) are found from the
Jacobian's null space at the seed, reported in `unobserved`, and held at the seed: never fitted, never invented.

Least squares: sim2real.fit.least_squares.levenberg_marquardt (the belt fitter's). Points that land past their face's
edge in the fit (the probe met the edge or the next face, not the face it was planned for) are dropped and the fit
re-run; a fit is `ok` only when it moved the object no more than `max_shift_m`, its rms is under `max_rms_m`, and at
least one DOF is observed.
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
from typing import Any

import numpy as np

from robot_msgs.geometry import Pose
from robot_msgs.manipulation.collision_scene import CollisionScene
from robot_msgs.shape import SolidPrimitive

from .least_squares import levenberg_marquardt

SCHEMA = "bam-scene-object-fit/1"
DOF = ("x", "y", "z", "roll", "pitch", "yaw")

__all__ = ["DOF", "SCHEMA", "ObjectFit", "SceneObjectFit", "fit_scene_objects", "rotvec_matrix"]


def rotvec_matrix(w) -> np.ndarray:
    """Rodrigues: the rotation matrix of rotation vector `w` (rad)."""
    w = np.asarray(w, float)
    theta = float(np.linalg.norm(w))
    if theta < 1e-15:
        return np.eye(3)
    k = w / theta
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(theta) * K + (1 - math.cos(theta)) * K @ K


def _moved(pose_matrix: np.ndarray, delta: np.ndarray) -> np.ndarray:
    out = np.eye(4)
    out[:3, :3] = rotvec_matrix(delta[3:]) @ pose_matrix[:3, :3]
    out[:3, 3] = pose_matrix[:3, 3] + delta[:3]
    return out


@dataclass(frozen=True)
class _FaceModel:
    """A face as a function of the element's pose: shape frame relative to the element, the shape, which face."""

    rel: np.ndarray
    shape: SolidPrimitive
    face: str

    def residual(self, element_matrix: np.ndarray, center: np.ndarray, radius: float) -> float:
        frame = element_matrix @ self.rel
        R, t = frame[:3, :3], frame[:3, 3]
        local = R.T @ (center - t)
        dims = np.asarray(self.shape.dimensions, float)
        if self.face.startswith("side@"):
            height, r = dims
            return float(math.hypot(local[0], local[1]) - (r + radius))
        sign = 1.0 if self.face[0] == "+" else -1.0
        axis = "xyz".index(self.face[1])
        if self.shape.type == SolidPrimitive.BOX:
            half = dims[axis] / 2
        elif self.shape.type == SolidPrimitive.CYLINDER and axis == 2:
            half = dims[0] / 2
        else:
            raise ValueError(f"face {self.face!r} is not modelled on primitive type {self.shape.type}")
        return float(sign * local[axis] - half - radius)

    def outside_by(self, element_matrix: np.ndarray, center: np.ndarray, radius: float) -> float:
        """How far (m) the contact lies past the face's edges in its plane (0 when on the face). The sphere touches the
        face itself only while its centre projects inside it; past the edge it touches the edge or the next face."""
        frame = element_matrix @ self.rel
        local = frame[:3, :3].T @ (center - frame[:3, 3])
        dims = np.asarray(self.shape.dimensions, float)
        if self.face.startswith("side@"):
            return float(max(0.0, abs(local[2]) - dims[0] / 2))
        axis = "xyz".index(self.face[1])
        if self.shape.type == SolidPrimitive.BOX:
            half = dims / 2
            return float(max(max(0.0, abs(local[a]) - half[a]) for a in range(3) if a != axis))
        return float(max(0.0, math.hypot(local[0], local[1]) - dims[1]))


def _faces(scene: CollisionScene, element_id: str) -> dict[str, _FaceModel]:
    element = scene.element(element_id)
    inv = np.linalg.inv(element.pose.to_matrix())
    out: dict[str, _FaceModel] = {}
    for index, (shape, frame) in enumerate(element.shapes()):
        if not isinstance(shape, SolidPrimitive):
            continue
        rel = inv @ frame
        if shape.type == SolidPrimitive.BOX:
            names = [f"{s}{a}" for a in "xyz" for s in "+-"]
        elif shape.type == SolidPrimitive.CYLINDER:
            names = ["+z", "-z"]
        else:
            continue
        for name in names:
            out[f"p{index}:{name}"] = _FaceModel(rel, shape, name)
        if shape.type == SolidPrimitive.CYLINDER:
            out[f"p{index}:side"] = _FaceModel(rel, shape, "side@0")
    return out


def _face(models: Mapping[str, _FaceModel], name: str) -> _FaceModel:
    if name in models:
        return models[name]
    head, _, tail = name.partition(":")
    if tail.startswith("side@") and f"{head}:side" in models:
        return models[f"{head}:side"]
    raise KeyError(f"no face {name!r}; the element has {sorted(models)}")


@dataclass(frozen=True)
class ObjectFit:
    """One element's fit. `delta` / `interval` per DOF name: metres for x y z, DEGREES for roll pitch yaw (95 % half
    widths; None for an unobserved DOF). `residuals_m` per kept point (signed, centre to the grown face)."""

    element: str
    seed_pose: Pose
    fitted_pose: Pose
    delta: Mapping[str, float]
    interval: Mapping[str, float | None]
    observed: tuple[str, ...]
    unobserved: tuple[str, ...]
    points: int
    dropped: Mapping[str, str]
    residuals_m: Mapping[str, float]
    rms_m: float
    converged: bool
    ok: bool
    why: str = ""

    def to_dict(self) -> dict[str, Any]:
        return {"element": self.element, "seed_pose": self.seed_pose.as_array().tolist(),
                "fitted_pose": self.fitted_pose.as_array().tolist(), "delta": dict(self.delta),
                "interval": dict(self.interval), "observed": list(self.observed), "unobserved": list(self.unobserved),
                "points": self.points, "dropped": dict(self.dropped), "residuals_m": dict(self.residuals_m),
                "rms_m": self.rms_m, "converged": self.converged, "ok": self.ok, "why": self.why}


@dataclass(frozen=True)
class SceneObjectFit:
    scene: CollisionScene
    objects: Mapping[str, ObjectFit] = field(default_factory=dict)

    @property
    def ok(self) -> bool:
        return bool(self.objects) and all(o.ok for o in self.objects.values())

    def to_dict(self) -> dict[str, Any]:
        return {"schema": SCHEMA, "scene_digest": self.scene.digest(), "ok": self.ok,
                "objects": {k: v.to_dict() for k, v in self.objects.items()}}


def _observable_basis(J: np.ndarray, scale: np.ndarray, tolerance: float) -> tuple[np.ndarray, tuple[str, ...]]:
    """Columns spanning the observed part of the (scaled) pose space, and the DOF the null space holds most of."""
    if J.size == 0:
        return np.zeros((6, 0)), DOF
    Js = J * scale
    _, s, vt = np.linalg.svd(Js, full_matrices=True)
    rank = int(np.sum(s > tolerance * max(s[0], 1e-300)))
    weight = np.sum(vt[rank:] ** 2, axis=0)
    unobserved = tuple(n for n, w in zip(DOF, weight, strict=True) if w > 0.5)
    return vt[:rank].T, unobserved


def fit_scene_objects(scene: CollisionScene, points: Sequence[Mapping[str, Any]], *,
                      element_ids: Sequence[str] | None = None, max_shift_m: float = 0.030,
                      max_rotation_deg: float = 5.0, max_rms_m: float = 0.0005, edge_tolerance_m: float = 0.001,
                      point_sigma_m: float = 5e-5, tolerance: float = 1e-3) -> SceneObjectFit:
    """Fit each touched element's pose (or `element_ids`) to its points; returns the corrected scene and per-element
    fits. `point_sigma_m` floors the per-point noise used for the intervals (a perfect fit is not zero doubt)."""
    by_element: dict[str, list[Mapping[str, Any]]] = {}
    for p in points:
        by_element.setdefault(str(p["element"]), []).append(p)
    ids = tuple(element_ids) if element_ids is not None else tuple(i for i in scene.ids if i in by_element)
    fits: dict[str, ObjectFit] = {}
    moved = []
    for element_id in ids:
        element = scene.element(element_id)
        fit = _fit_one(scene, element_id, by_element.get(element_id, []), max_shift_m, max_rotation_deg, max_rms_m,
                       edge_tolerance_m, point_sigma_m, tolerance)
        fits[element_id] = fit
        if fit.observed:
            moved.append(element.moved(fit.fitted_pose).replace(
                why=(element.why + " | " if element.why else "") + f"pose refit to {fit.points} touches "
                    f"(rms {fit.rms_m * 1e3:.3f} mm, unobserved {','.join(fit.unobserved) or 'none'})"))
    return SceneObjectFit(scene.with_elements(moved), fits)


def _fit_one(scene, element_id, records, max_shift_m, max_rotation_deg, max_rms_m, edge_tolerance_m, point_sigma_m,
             tolerance) -> ObjectFit:
    element = scene.element(element_id)
    seed = element.pose.to_matrix()
    models = _faces(scene, element_id)
    rows = [(str(r.get("touch", i)), _face(models, str(r["face"])), np.asarray(r["center_xyz_m"], float),
             float(r["probe_radius_m"])) for i, r in enumerate(records)]
    size = max((float(np.max(np.asarray(s.dimensions, float))) for s, _ in element.shapes()
                if isinstance(s, SolidPrimitive)), default=0.1)
    length = max(size / 2, 0.05)
    scale = np.array([1, 1, 1, 1 / length, 1 / length, 1 / length])   # rotations in metres at the object's size
    dropped: dict[str, str] = {}
    for _ in range(4):
        kept = [r for r in rows if r[0] not in dropped]

        def residual(delta, kept=kept):
            m = _moved(seed, delta)
            return np.array([face.residual(m, c, rad) for _, face, c, rad in kept])

        J = np.empty((len(kept), 6))
        r0 = residual(np.zeros(6))
        for i in range(6):
            step = np.zeros(6)
            step[i] = 1e-7
            J[:, i] = (residual(step) - r0) / 1e-7
        basis, unobserved = _observable_basis(J, scale, tolerance)
        if basis.shape[1] == 0 or not kept:
            delta, converged, cov = np.zeros(6), True, np.zeros((6, 6))
            res = r0
            break
        B = np.diag(scale) @ basis           # parameter a -> pose delta (scaled coordinates back to SI)

        def reduced(a, residual=residual, B=B):
            return residual(B @ a)

        sol = levenberg_marquardt(reduced, np.zeros(B.shape[1]), scale=np.full(B.shape[1], 1e-3))
        delta, res, converged = B @ sol.x, sol.residual, sol.converged
        dof = max(1, res.size - B.shape[1])
        variance = max(float(res @ res) / dof, point_sigma_m ** 2)
        cov_a = np.linalg.pinv(sol.jacobian.T @ sol.jacobian) * variance
        cov = B @ cov_a @ B.T
        fitted = _moved(seed, delta)
        edge = {name: face.outside_by(fitted, c, rad) for name, face, c, rad in kept}
        newly = {name: f"past the face's edge by {d * 1e3:.2f} mm" for name, d in edge.items() if d > edge_tolerance_m}
        if not newly:
            break
        dropped.update(newly)
    observed = tuple(n for n in DOF if n not in unobserved)
    fitted = _moved(seed, delta)
    half = 1.96 * np.sqrt(np.clip(np.diag(cov), 0, None))
    delta_out = {n: float(delta[i]) if i < 3 else math.degrees(float(delta[i])) for i, n in enumerate(DOF)}
    interval = {n: (None if n in unobserved else (float(half[i]) if i < 3 else math.degrees(float(half[i]))))
                for i, n in enumerate(DOF)}
    kept = [r for r in rows if r[0] not in dropped]
    rms = float(np.sqrt(np.mean(res ** 2))) if len(res) else math.nan
    shift = float(np.linalg.norm(delta[:3]))
    turn = math.degrees(float(np.linalg.norm(delta[3:])))
    why = []
    if not observed:
        why.append("no DOF observed (no usable touches)")
    if shift > max_shift_m:
        why.append(f"moved {shift * 1e3:.1f} mm > {max_shift_m * 1e3:.0f} mm: not the seeded object?")
    if turn > max_rotation_deg:
        why.append(f"turned {turn:.2f} deg > {max_rotation_deg:g} deg")
    if not (rms <= max_rms_m):
        why.append(f"rms {rms * 1e3:.3f} mm > {max_rms_m * 1e3:.3f} mm")
    return ObjectFit(element_id, element.pose, Pose.from_matrix(fitted), delta_out, interval, observed, unobserved,
                     len(kept), dropped, {name: float(v) for (name, *_), v in zip(kept, res, strict=False)}, rms,
                     bool(converged), not why, "; ".join(why))
