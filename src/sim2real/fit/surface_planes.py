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
when their spread across their best line is under one part in a thousand of their spread along it. WHY in the face's
plane and not in space: contact noise is along the normal, so noisy touches along one line are never collinear as 3-D
points, and a plane fitted through them as if they were a 2-D patch would stand the face on its edge.

Leave-one-out (Zach, 2026-12-02, hand-eye: "I prefer to overfit to reality … no need for hold out"): the fit uses
every contact; each contact's honest error is its distance to the plane fitted to the OTHERS by the same rules (with
nothing left, the nominal face). It costs computer time and no robot time.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass
from typing import Any

from robot_msgs.manipulation.collision_scene import CollisionScene
from robot_msgs.shape import Plane

__all__ = ["FACE_AXES", "PLANE_DOF", "SurfacePlaneFit", "fit_surface_planes"]

PLANE_DOF = ("offset", "tilt_u", "tilt_v")
# a face's in-plane axes (u, v) by the axis its normal runs along: the primitive's own axes, cyclic
FACE_AXES = {"x": ("y", "z"), "y": ("z", "x"), "z": ("x", "y")}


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
      to the plane fitted without it.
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
    raise NotImplementedError("fit: fit_surface_planes (one plane per probed planar surface, with leave-one-out)")
