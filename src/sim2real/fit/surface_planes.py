"""Fit planes to probed surfaces: one plane per probed planar face, from the contacts on that face alone.

    planes = fit_surface_planes(scene, contacts)     # contacts: a ProbeContacts, or its for_fit() records
    fit = planes["belt:p0:+z"]
    fit.offset_m, fit.tilt_deg                       # the fitted face against the nominal one
    fit.unobserved                                   # what these contacts cannot see (held at nominal)
    fit.leave_one_out_m                              # per contact: its error against the plane fitted WITHOUT it
    fit.ok, fit.why

WHY a plane per surface beside the pose fits (Zach, 2026-12-02: "In the fitting step we have the option to fit planes
(these are separate pure functions that a lot of things can use)"): a plane needs no model of the object the face
belongs to, so it is the first thing to trust and the simplest thing to look at. The plane itself is robot_msgs
`fit_plane` (one function for every caller); this module adds what a probed FACE needs on top: the probe radius, the
nominal face to compare against, and an honest account of what a few touches do and do not determine.

Geometry. A contact is the probe sphere's CENTRE; it sits one probe radius off the surface along the surface's TRUE
normal. So the centres of one face lie on that face's plane moved out by the radius, and the fitted SURFACE plane is
the plane through the centres moved back by the radius along its own normal.

The face's in-plane axes u, v are the primitive's own axes, in cyclic order after the face's axis (FACE_AXES):
a +x / -x face has u = the primitive's y and v = its z; +y / -y has u = z, v = x; +z / -z (and a cylinder's caps) has
u = x, v = y. `tilt_u` is the face turning ABOUT u, `tilt_v` about v.

What the contacts determine:
- three or more contacts that are not in one line: the whole plane (offset, tilt_u, tilt_v).
- contacts in one line (two contacts always are): the offset and the tilt that turns the line; the tilt ABOUT the
  line is unobserved. The fitted plane contains the line and is otherwise as near the nominal as it can be: its
  normal is the nominal normal with its component along the line removed. `unobserved` names the tilt about the
  in-plane axis the line runs nearest (`tilt_u` for a line along u).
- one contact (or several at one point): the offset only; the fitted plane keeps the nominal normal.
Unobserved means held at nominal, never invented (as fit_scene_objects holds an unobserved pose DOF at its seed).

"In one line" is judged in the nominal face's own plane (the contacts' positions along u and v): they are in one line
when their rms spread across their best line is under one part in a thousand of their spread along it, or under 1 mm
(a tilt about the line read off less than a millimetre of lever arm is the noise, not the face). WHY in the face's
plane and not in space: contact noise is along the normal, so noisy touches along one line are never collinear as 3-D
points, and a plane fitted through them as if they were a 2-D patch would stand the face on its edge.

Leave-one-out (Zach, 2026-12-02, hand-eye: "I prefer to overfit to reality … no need for hold out"): the fit uses
every contact; each contact's honest error is its distance to the plane fitted to the OTHERS by the same rules (with
nothing left, the nominal face). It costs computer time and no robot time.
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import Any

import numpy as np

from robot_msgs.manipulation.collision_scene import CollisionScene
from robot_msgs.shape import Plane
from robot_msgs.shape.plane_fit import fit_plane

from .contact_records import contact_records
from .scene_objects import _face, _faces

__all__ = ["FACE_AXES", "PLANE_DOF", "SurfacePlaneFit", "fit_surface_planes"]

PLANE_DOF = ("offset", "tilt_u", "tilt_v")
# a face's in-plane axes (u, v) by the axis its normal runs along: the primitive's own axes, cyclic
FACE_AXES = {"x": ("y", "z"), "y": ("z", "x"), "z": ("x", "y")}
# contacts whose in-face rms spread is under this are at one place (offset only); robot_msgs fit_plane's own
# collinear_tolerance, so the two agree on what a point is
_POINT_SPREAD_M = 1e-6
# contacts are in one line when their rms spread across their best in-face line is under _LINE_RATIO of their spread
# along it, or under _LINE_WIDTH_M. WHY the absolute floor: the tilt about the line is the contact noise over that
# spread, so touches a fraction of a millimetre off one line (a real arm's tracking) would stand the face on a
# lever arm of noise; 1 mm is the acceptance's own line between "in one line" and "a patch"
# (tests/test_probe_surfaces_cell.py IN_ONE_LINE_M, gate (c)), so the fit and its ruler agree on what is fully seen
_LINE_RATIO = 1e-3
_LINE_WIDTH_M = 1e-3


def _json_float(value: float | None) -> float | None:
    """A float for JSON: None for nan / inf (json.dumps would write NaN, which is not JSON and never equals itself)."""
    if value is None:
        return None
    value = float(value)
    return value if math.isfinite(value) else None


def _float(value: Any) -> float:
    """The inverse of _json_float for a field that is always a float: None reads as nan."""
    return math.nan if value is None else float(value)


@dataclass(frozen=True)
class SurfacePlaneFit:
    """One probed face's plane. Planes are robot_msgs `Plane`s with OUTWARD unit normals in the scene frame.

    - `nominal`: the face as the nominal scene has it. `plane`: the fitted surface (probe radius removed).
    - `offset_m`: how far the fitted plane sits from the nominal face's centre, along the nominal normal (positive:
      the real face is farther out). `tilt_deg`: the angle between the two normals (never negative).
    - `observed` / `unobserved`: a split of PLANE_DOF; see the module docstring for which contacts see what.
    - `before_rms_m`: rms distance of the contact centres to the NOMINAL face grown by the probe radius.
      `rms_m`: the same to the fitted plane. `residuals_m`: per contact name, signed (positive: the centre is
      farther out than the fitted surface plus the radius). `leave_one_out_m`: per contact name, signed, its distance
      to the plane fitted without it by the same rules; a lone contact (nothing left to refit) is scored against the
      nominal face, so every entry is a finite number.
    - `ok`: at least one contact, and every gate held (rms, offset, tilt). A fit with something unobserved can be ok;
      `why` names each gate that did not hold."""

    surface: str
    element: str
    face: str
    points: int
    nominal: Plane
    plane: Plane
    offset_m: float
    tilt_deg: float
    observed: tuple[str, ...]
    unobserved: tuple[str, ...]
    before_rms_m: float
    rms_m: float
    residuals_m: Mapping[str, float]
    leave_one_out_m: Mapping[str, float]
    ok: bool
    why: str = ""

    def __post_init__(self) -> None:
        object.__setattr__(self, "observed", tuple(self.observed))
        object.__setattr__(self, "unobserved", tuple(self.unobserved))
        object.__setattr__(self, "residuals_m", {str(k): float(v) for k, v in self.residuals_m.items()})
        object.__setattr__(self, "leave_one_out_m", {str(k): float(v) for k, v in self.leave_one_out_m.items()})
        unknown = [name for name in (*self.observed, *self.unobserved) if name not in PLANE_DOF]
        if unknown:
            raise ValueError(f"SurfacePlaneFit: {unknown} are not plane DOF {PLANE_DOF}")
        if sorted((*self.observed, *self.unobserved)) != sorted(PLANE_DOF):
            raise ValueError(f"SurfacePlaneFit: observed {self.observed} and unobserved {self.unobserved} must "
                             f"split {PLANE_DOF} between them")
        if self.points < 0:
            raise ValueError(f"SurfacePlaneFit.points cannot be negative, got {self.points}")
        if self.ok and self.points == 0:
            raise ValueError("SurfacePlaneFit: a fit with no contacts cannot be ok")

    @property
    def fully_observed(self) -> bool:
        """True when the contacts determine the whole plane (nothing held at nominal)."""
        return not self.unobserved

    @property
    def worst_leave_one_out_m(self) -> float:
        """The largest leave-one-out error, as a size (nan with no contacts)."""
        return max((abs(v) for v in self.leave_one_out_m.values()), default=math.nan)

    def to_dict(self) -> dict[str, Any]:
        return {"surface": self.surface, "element": self.element, "face": self.face, "points": self.points,
                "nominal": [float(v) for v in self.nominal.coef], "plane": [float(v) for v in self.plane.coef],
                "offset_m": _json_float(self.offset_m), "tilt_deg": _json_float(self.tilt_deg),
                "observed": list(self.observed), "unobserved": list(self.unobserved),
                "before_rms_m": _json_float(self.before_rms_m), "rms_m": _json_float(self.rms_m),
                "residuals_m": dict(self.residuals_m), "leave_one_out_m": dict(self.leave_one_out_m),
                "ok": self.ok, "why": self.why}

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> SurfacePlaneFit:
        return cls(surface=str(data["surface"]), element=str(data["element"]), face=str(data["face"]),
                   points=int(data["points"]), nominal=Plane(data["nominal"]), plane=Plane(data["plane"]),
                   offset_m=_float(data["offset_m"]), tilt_deg=_float(data["tilt_deg"]),
                   observed=tuple(data["observed"]), unobserved=tuple(data["unobserved"]),
                   before_rms_m=_float(data["before_rms_m"]), rms_m=_float(data["rms_m"]),
                   residuals_m=dict(data["residuals_m"]), leave_one_out_m=dict(data["leave_one_out_m"]),
                   ok=bool(data["ok"]), why=str(data.get("why", "")))


def fit_surface_planes(scene: CollisionScene, contacts: Any, *, max_rms_m: float = 0.0005,
                       max_offset_m: float = 0.030, max_tilt_deg: float = 5.0) -> dict[str, SurfacePlaneFit]:
    """One plane per probed PLANAR surface (box faces, cylinder caps), keyed by surface in first-seen order.

    `scene` is the nominal scene the faces are read from; `contacts` is a ProbeContacts or its for_fit() records
    (sim2real.fit.contact_records). Uses robot_msgs `fit_plane` (toward the nominal normal) when the contacts
    determine a plane; collinear / single contacts fit only what they see (offset, one tilt) and name the rest in
    `unobserved`, by the rules in the module docstring (collinear is judged in the face's plane there, not by
    fit_plane's 3-D rank, which noise along the normal defeats). A cylinder side is skipped (not a plane). No
    contacts: an empty mapping. A record naming an element or a face the scene does not have raises KeyError.

    `ok` is False, with the gate named in `why`, when the rms of the contacts to the fitted plane is over
    `max_rms_m`, the plane sits more than `max_offset_m` from the nominal face, or is tilted more than
    `max_tilt_deg` from it: contacts labelled with the wrong surface must not come out ok. Nothing is mutated."""
    records = contact_records(contacts)
    by_surface: dict[str, list[dict[str, Any]]] = {}
    for record in records:
        by_surface.setdefault(record["surface"], []).append(record)
    fits: dict[str, SurfacePlaneFit] = {}
    for surface, rows in by_surface.items():
        face = _nominal_face(scene, rows)
        if face is None:
            continue                                  # a cylinder's side: not a plane
        fits[surface] = _fit_face(surface, rows, face, max_rms_m=max_rms_m, max_offset_m=max_offset_m,
                                  max_tilt_deg=max_tilt_deg)
    return fits


@dataclass(frozen=True)
class _NominalFace:
    """A planar face of the nominal scene: its centre, outward unit normal and in-plane axes u, v (scene frame)."""

    centre: np.ndarray
    normal: np.ndarray
    u: np.ndarray
    v: np.ndarray


@dataclass(frozen=True)
class _FacePlane:
    """A fitted SURFACE plane: a point on it, its outward unit normal, and the PLANE_DOF the contacts left unseen."""

    point: np.ndarray
    normal: np.ndarray
    unobserved: tuple[str, ...]


def _nominal_face(scene: CollisionScene, rows: Sequence[Mapping[str, Any]]) -> _NominalFace | None:
    """The nominal face the rows are on, or None for a cylinder's side. Every row of one surface key must name the
    same element and face (ValueError otherwise); KeyError for an element or face the scene does not have."""
    element, face = rows[0]["element"], rows[0]["face"]
    if any((row["element"], row["face"]) != (element, face) for row in rows):
        raise ValueError(f"surface {rows[0]['surface']!r} names more than one element / face")
    model = _face(_faces(scene, element), face)
    if not model.planar:
        return None
    return _NominalFace(*model.plane_frame(scene.element(element).pose.to_matrix()))


def _in_face_spread(centres: np.ndarray, face: _NominalFace) -> tuple[np.ndarray, np.ndarray]:
    """The contacts' rms spread along their two principal in-face directions (largest first), and those directions as
    (u, v) components. Judged in the nominal face's own plane: noise along the normal never makes a line a patch."""
    flat = np.stack([(centres - centres.mean(axis=0)) @ face.u, (centres - centres.mean(axis=0)) @ face.v], axis=1)
    _, singular, directions = np.linalg.svd(flat, full_matrices=True)
    spread = np.zeros(2)
    spread[:len(singular)] = singular / math.sqrt(len(centres))
    return spread, directions


def _plane_through(centres: np.ndarray, radius: float, face: _NominalFace) -> _FacePlane:
    """The surface plane `centres` determine, by the module docstring's rules; never invents what they do not see."""
    centroid = centres.mean(axis=0)
    spread, directions = _in_face_spread(centres, face)
    if len(centres) == 1 or spread[0] <= _POINT_SPREAD_M:
        # one place touched: the offset only, the nominal normal kept
        return _FacePlane(centroid - radius * face.normal, face.normal, ("tilt_u", "tilt_v"))
    if len(centres) >= 3 and spread[1] > max(_LINE_RATIO * spread[0], _LINE_WIDTH_M):
        fit = fit_plane(centres, toward=face.normal)
        if fit.ok:
            return _FacePlane(fit.centroid.as_array() - radius * fit.normal, fit.normal, ())
    # one line: the 3-D best line through the centres (its slope along the face is seen), the normal nearest the
    # nominal's among those perpendicular to it (the tilt about the line is held)
    _, _, axes = np.linalg.svd(centres - centroid)
    line = axes[0]
    normal = face.normal - (face.normal @ line) * line
    normal /= np.linalg.norm(normal)
    along_u = abs(directions[0][0]) >= abs(directions[0][1])
    return _FacePlane(centroid - radius * normal, normal, ("tilt_u",) if along_u else ("tilt_v",))


def _height(centres: np.ndarray, point: np.ndarray, normal: np.ndarray, radius: float) -> np.ndarray:
    """Signed distance of each centre to the plane (point, normal) grown by `radius` (positive: farther out)."""
    return (centres - point) @ normal - radius


def _fit_face(surface: str, rows: Sequence[Mapping[str, Any]], face: _NominalFace, *, max_rms_m: float,
              max_offset_m: float, max_tilt_deg: float) -> SurfacePlaneFit:
    names = [row["touch"] for row in rows]
    centres = np.array([row["center_xyz_m"] for row in rows], float)
    radii = np.array([row["probe_radius_m"] for row in rows], float)
    # WHY one radius per surface: the plane of centres is moved back by ONE radius; mixed probes on one face would
    # need a weighted plane, and no executor records that today
    if not np.allclose(radii, radii[0], rtol=0.0, atol=1e-9):
        raise ValueError(f"surface {surface!r}: contacts with different probe radii {sorted(set(radii.tolist()))}")
    radius = float(radii[0])
    fitted = _plane_through(centres, radius, face)
    residuals = _height(centres, fitted.point, fitted.normal, radius)
    before = _height(centres, face.centre, face.normal, radius)
    leave_one_out = {}
    for index, name in enumerate(names):
        others = np.delete(centres, index, axis=0)
        # with nothing left to fit, the nominal face is the plane "fitted without it" (held at nominal, as ever)
        plane = (_FacePlane(face.centre, face.normal, PLANE_DOF) if len(others) == 0
                 else _plane_through(others, radius, face))
        leave_one_out[name] = float(_height(centres[index], plane.point, plane.normal, radius))
    offset = float((fitted.point - face.centre) @ fitted.normal / (face.normal @ fitted.normal))
    tilt = math.degrees(math.acos(float(np.clip(fitted.normal @ face.normal, -1.0, 1.0))))
    rms = float(np.sqrt(np.mean(residuals ** 2)))
    why = []
    if not rms <= max_rms_m:
        why.append(f"rms {rms * 1e3:.3f} mm > {max_rms_m * 1e3:.3f} mm")
    if not abs(offset) <= max_offset_m:
        why.append(f"offset {offset * 1e3:.1f} mm > {max_offset_m * 1e3:.1f} mm: not this surface?")
    if not tilt <= max_tilt_deg:
        why.append(f"tilt {tilt:.2f} deg > {max_tilt_deg:g} deg: not this surface?")
    return SurfacePlaneFit(
        surface=surface, element=rows[0]["element"], face=rows[0]["face"], points=len(rows),
        nominal=Plane.from_point_normal(face.centre, face.normal),
        plane=Plane.from_point_normal(fitted.point, fitted.normal), offset_m=offset, tilt_deg=tilt,
        observed=tuple(dof for dof in PLANE_DOF if dof not in fitted.unobserved), unobserved=fitted.unobserved,
        before_rms_m=float(np.sqrt(np.mean(before ** 2))), rms_m=rms,
        residuals_m=dict(zip(names, residuals.tolist(), strict=True)), leave_one_out_m=leave_one_out,
        ok=not why, why="; ".join(why))
