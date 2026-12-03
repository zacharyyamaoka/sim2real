"""The belt as a keep-out in the arm's JOINT space: fitted from the joints measured at each touch, read as a clearance of any
joint vector.

    keep = fit_belt_keepout({"b00": q_b00, ...}, claw_points, joint_order=JOINTS, chart="...")   # plane through the contacts
    keep = fit_belt_keepout(contacts, claw_points, surface=touch_fit.model)                  # or the fitted belt's shape
    keep.clearance(q, claw_points)          # m above the belt (+) of the claw's lowest point at joints q
    keep.contact_q("b00")                   # the joints MEASURED when the claw met the belt at b00 (rad, by name)
    load(".../belt_joint_space.json")       # the same from a bam-belt-joint-space/1 file

WHY joint space (Zach 2026-12-02: the belt "in joint space as well, to avoid any cartesian issues... as a fall back while
the cartesian accuracy isn't great"): the surface is fitted through the nominal FK of joints MEASURED at contact, so a
caller that maps its joints through the SAME nominal FK gets clearance 0 at the touched joints whatever the arm's real
kinematic error is; the error only enters between touches, through its curvature (bed level ruler v2: a 16-touch joint
keep-out missed a 2 mm hover by 0.05 mm where a Cartesian plane missed by 0.53 mm on a 1-5 mm DH-error arm).

Moved here from bed_level_calibration_agent's tools/belt_joint_keepout.py and tools/real_belt_joint_space.py
(2026-12-02, the conveyor calibration subtree): a black box's tool is not a dependency, so the reusable part (the keep-out,
its fit and its file) lives in a stable package; the box's tools keep producing their records through it.

Two surfaces, one clearance: the plane (n, d) of today's real file (3 touches: an exact plane), or a fitted conveyor model
(sim2real fit/conveyor_model, the same commanded chart) whose belt has a crown and a sag: clearance = min over the claw's
points of w - belt(u, v) in the model's belt frame. With many touches the model is the keep-out; the plane is kept beside it
(the file's `keepout.normal_base` / `d_m`, which every reader of the format draws).

numpy only (+ this package's conveyor model when a surface is given); the forward kinematics is the caller's
(`claw_points(q) -> (n, 3)`), so this runs anywhere.
"""

from __future__ import annotations

import json
import math
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

SCHEMA = "bam-belt-joint-space/1"
CHART = "the arm's commanded chart of the MEASURED joints (nominal FK of q measured at contact)"


def plane_through(points) -> tuple[np.ndarray, float]:
    """(n, d), n unit and up, n . p = d: least squares (exact for 3 points)."""
    P = np.asarray(points, float).reshape(-1, 3)
    c = P.mean(axis=0)
    _, _, vt = np.linalg.svd(P - c)
    n = vt[-1] if vt[-1][2] > 0 else -vt[-1]
    return n, float(n @ c)


def plane_z(n, d: float, x: float, y: float) -> float:
    return float((d - n[0] * x - n[1] * y) / n[2])


def contact_instant(s, t, contact_s: float) -> tuple[float, int]:
    """The time the measured travel first reaches contact_s (on its running maximum: the 20-300 um jitter of a press never
    re-crosses), and the sample index just after it."""
    run = np.maximum.accumulate(np.asarray(s, float))
    t = np.asarray(t, float)
    i = int(np.argmax(run >= contact_s))
    if run[i] < contact_s:
        raise ValueError(f"the trace never reaches {1e3 * contact_s:.3f} mm (max {1e3 * run[-1]:.3f})")
    if i == 0:
        return float(t[0]), 0
    f = (contact_s - run[i - 1]) / max(1e-12, run[i] - run[i - 1])
    return float(t[i - 1] + f * (t[i] - t[i - 1])), i


@dataclass(frozen=True)
class BeltJointKeepout:
    normal: np.ndarray                         # unit, up (the plane, always there)
    d_m: float                                 # n . p = d on the belt
    joint_order: tuple
    contacts: Mapping[str, Mapping[str, float]]   # touch -> joints measured at contact (rad)
    chart: str = CHART
    surface: Any = None                        # a fitted ConveyorModel in the same chart, or None: the plane is the keep-out
    hull: Mapping[str, Any] = field(default_factory=dict)   # touch -> {"touching": xyz, "low": [[x, y, z], ...]} (the fit's own)

    def heights(self, points_m) -> np.ndarray:
        """Each point's height (m, + above) over the belt: along the plane's normal, or w - belt(u, v) on the model."""
        P = np.asarray(points_m, float).reshape(-1, 3)
        if self.surface is None:
            return P @ self.normal - self.d_m
        uvw = self.surface.to_uvw(P)
        return uvw[:, 2] - self.surface.belt_w(uvw[:, 0], uvw[:, 1])

    def clearance_of_points(self, points_m) -> float:
        """Signed distance (m, + above) of the lowest of these points from the belt."""
        return float(np.min(self.heights(points_m)))

    def clearance(self, q: Mapping[str, float], claw_points: Callable[[Mapping[str, float]], np.ndarray]) -> float:
        """clearance(q) = min over the claw's points v of height(FK_nom(q, v)). `claw_points` must be the same nominal FK the
        keep-out was fitted with (the file's `fk` block names it)."""
        return self.clearance_of_points(claw_points(q))

    def contact_q(self, touch: str) -> dict[str, float]:
        return dict(self.contacts[touch])

    def keepout_dict(self, *, under_xy: Sequence[float] | None = None) -> dict[str, Any]:
        """The file's `keepout` block: the plane always (its readers draw it), the model when there is one."""
        n, d = self.normal, self.d_m
        pts = np.array([h["touching"] for h in self.hull.values()]) if self.hull else None
        centre = pts.mean(axis=0) if pts is not None and len(pts) else None
        out = {"model": ("clearance(q) = min over the claw hull points v of n . FK_nom(q, v) - d  (m, + above the belt)"
                         if self.surface is None else
                         "clearance(q) = min over the claw hull points v of w(FK_nom(q, v)) - belt_w(u, v) on the touch fit's "
                         "conveyor model (crown + sag) in the same chart (m, + above the belt); the plane (normal_base, d_m) "
                         "beside it is its least-squares plane through the same contacts"),
               "chart": self.chart, "normal_base": [float(v) for v in n], "d_m": float(d),
               "point_base_m": None if centre is None else [float(v) for v in centre],
               "tilt_from_base_z_deg": math.degrees(math.acos(min(1.0, float(n[2])))),
               "points": len(self.contacts), "dof_left": len(self.contacts) - 3}
        if under_xy is not None:
            out["z_at_under_c1_m"] = plane_z(n, d, *under_xy[:2])
            out["under_c1_xy_m"] = [float(v) for v in under_xy[:2]]
        if self.surface is not None:
            out["surface_model"] = self.surface.to_dict()
        return out


def fit_belt_keepout(contacts: Mapping[str, Mapping[str, float]], claw_points: Callable[[Mapping[str, float]], np.ndarray], *,
                     joint_order: Sequence[str] | None = None, chart: str = CHART, surface: Any = None,
                     iterations: int = 20) -> BeltJointKeepout:
    """The plane through each contact's TOUCHING hull point: the claw's lowest point against the plane (on a tilted belt the
    first vertex to meet it is not the planned one), iterated from the lowest in base z until it settles (real_belt_joint_space's
    rule, 2026-12-02). `surface` (a fitted ConveyorModel in the same chart) makes the model the keep-out; the plane stays beside it."""
    names = list(contacts)
    if len(names) < 3:
        raise ValueError("a belt keep-out needs at least 3 contacts")
    hulls = {k: np.asarray(claw_points(contacts[k]), float).reshape(-1, 3) for k in names}
    P = np.array([h[int(np.argmin(h[:, 2]))] for h in hulls.values()])
    n, d = plane_through(P)
    for _ in range(iterations):
        P_new = np.array([h[int(np.argmin(h @ n))] for h in hulls.values()])
        n_new, d_new = plane_through(P_new)
        done = np.allclose(n_new, n, atol=1e-12) and abs(d_new - d) < 1e-12
        n, d, P = n_new, d_new, P_new
        if done:
            break
    order = tuple(joint_order) if joint_order is not None else tuple(contacts[names[0]])
    hull = {k: {"touching": P[i].tolist(), "low": hulls[k][np.argsort(hulls[k] @ n)[:32]].round(7).tolist()}
            for i, k in enumerate(names)}
    return BeltJointKeepout(normal=n, d_m=d, joint_order=order,
                            contacts={k: {j: float(v) for j, v in contacts[k].items()} for k in names},
                            chart=chart, surface=surface, hull=hull)


def from_document(doc: Mapping[str, Any]) -> BeltJointKeepout:
    if doc.get("schema") != SCHEMA:
        raise ValueError(f"not a {SCHEMA} file: {doc.get('schema')!r}")
    k = doc["keepout"]
    surface = None
    if k.get("surface_model"):
        from sim2real.fit.conveyor_model import ConveyorModel  # noqa: PLC0415

        surface = ConveyorModel.from_dict(k["surface_model"])
    return BeltJointKeepout(normal=np.asarray(k["normal_base"], float), d_m=float(k["d_m"]), joint_order=tuple(doc["joint_order"]),
                            contacts={t["touch"]: dict(t["q_contact_rad"]) for t in doc["touches"] if t.get("q_contact_rad")},
                            chart=k.get("chart", CHART), surface=surface)


def load(path) -> BeltJointKeepout:
    """A bam-belt-joint-space/1 file (tools/real_belt_joint_space.py's, or the conveyor calibration subtree's)."""
    return from_document(json.loads(Path(path).read_text()))


__all__ = ["CHART", "SCHEMA", "BeltJointKeepout", "contact_instant", "fit_belt_keepout", "from_document", "load", "plane_through",
           "plane_z"]
