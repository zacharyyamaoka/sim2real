"""ProbeSurfacesResult: one probing run as a value: the scene before, the plan, the contacts, the fit, and (in a
simulation) the hidden truth. THE thing you pass to the viewer.

    result = probe_surfaces(scene, surfaces, execute=...)       # sim2real.probe.run
    print(result.summary())
    result.save("runs/cell-1202")                               # runs/cell-1202/result.json
    ProbeSurfacesResult.load("runs/cell-1202").view()           # the viser viewer: before, after, every probe point

Zach, 2026-12-02: "Please make a viser viewer where you can just pass in the result and see a clear before and after
and all the probe points." So everything a picture of the run needs is in this one value and survives a save: the
nominal scene (`nominal`, before), the refit scene (`fit.scene`, after), the planned taps and swipes with their legs
(`plan`), every contact with the joint angles it was read at (`contacts`), and the arm as a URDF (`robot`).
"""

from __future__ import annotations

import json
import math
import os
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

from robot_msgs.manipulation.collision_scene import CollisionScene
from robot_skills.skills.calibrate.probe_surfaces import ProbeContacts, ProbeSurfacesPlan

from sim2real.fit.probed_surfaces import ProbedSurfacesFit

from .robot_view import RobotView

SCHEMA = "bam-probe-surfaces/1"
FILE_NAME = "result.json"
ERROR_DOF = ("x", "y", "z", "roll", "pitch", "yaw")

__all__ = ["ERROR_DOF", "FILE_NAME", "SCHEMA", "ProbeSurfacesResult"]


def _rotation_vector(rotation: np.ndarray) -> np.ndarray:
    """The rotation vector (axis × angle, rad) of a rotation matrix: the inverse of Rodrigues, exact for small
    angles (the errors this reports are fractions of a degree)."""
    cos_angle = float(np.clip((np.trace(rotation) - 1.0) / 2.0, -1.0, 1.0))
    angle = math.acos(cos_angle)
    skew = 0.5 * np.array([rotation[2, 1] - rotation[1, 2], rotation[0, 2] - rotation[2, 0],
                           rotation[1, 0] - rotation[0, 1]])
    sine = math.sin(angle)
    return skew if sine < 1e-9 else skew * (angle / sine)


def _columns(rows: list[tuple[str, ...]]) -> str:
    """Rows of strings as left-aligned columns, two spaces apart."""
    widths = [max(len(row[column]) for row in rows) for column in range(len(rows[0]))]
    return "\n".join("  ".join(cell.ljust(width) for cell, width in zip(row, widths, strict=True)).rstrip()
                     for row in rows)


@dataclass(frozen=True)
class ProbeSurfacesResult:
    """One probing run. `nominal` is before; `fit.scene` is after; `truth` is the hidden scene the executor touched
    (a simulation only; None on a real cell)."""

    nominal: CollisionScene
    plan: ProbeSurfacesPlan
    contacts: ProbeContacts
    fit: ProbedSurfacesFit
    robot: RobotView | None = None
    truth: CollisionScene | None = None
    name: str = ""
    stamp_utc: str = ""

    @property
    def fitted(self) -> CollisionScene:
        """The refit scene ("after"): fit.scene."""
        return self.fit.scene

    def surface_rms_m(self) -> dict[str, tuple[float, float]]:
        """Per probed surface, in first-seen order: (rms before, rms after) of its contacts' distances to their face
        grown by the probe radius, in metres. Before is against the nominal scene, after against the refit one."""
        before: dict[str, list[float]] = {}
        after: dict[str, list[float]] = {}
        for contact in self.contacts.contacts:
            if contact.name in self.fit.before_m:
                before.setdefault(contact.surface, []).append(self.fit.before_m[contact.name])
                after.setdefault(contact.surface, []).append(self.fit.after_m[contact.name])
        return {surface: (float(np.sqrt(np.mean(np.square(before[surface])))),
                          float(np.sqrt(np.mean(np.square(after[surface]))))) for surface in before}

    def summary(self) -> str:
        """One line: surfaces, contacts, the worst surface (largest rms after the fit) before -> after in mm, and
        the verdict with its gate."""
        verdict = self.fit.verdict
        line = f"{self.name}: " if self.name else ""
        line += f"{len(self.contacts.surfaces)} surfaces, {len(self.contacts.contacts)} contacts"
        rms = self.surface_rms_m()
        if rms:
            worst = max(rms, key=lambda surface: rms[surface][1])
            line += f"; worst surface {worst} {rms[worst][0] * 1e3:.3f} mm -> {rms[worst][1] * 1e3:.3f} mm"
        return line + f"; verdict {verdict['status']} ({verdict['gate']})"

    def table(self) -> str:
        """Per probed surface, one row a person reads (mm and degrees; the data stays SI): contacts, rms before ->
        after the fit, the surface's own plane (offset from nominal, tilt, what it could not see) and its verdict.
        With a truth (a simulation), a second table: each element's fitted pose minus its true pose."""
        rms = self.surface_rms_m()
        rows = [("surface", "contacts", "before mm", "after mm", "plane offset mm", "tilt deg", "verdict")]
        for surface, (before, after) in rms.items():
            plane = self.fit.planes.get(surface)
            offset = "-" if plane is None else f"{plane.offset_m * 1e3:+.3f}"
            tilt = "-" if plane is None else f"{plane.tilt_deg:.3f}"
            if plane is not None and plane.unobserved:
                tilt += f" (unobserved: {', '.join(plane.unobserved)})"
            verdict = self.fit.verdicts.get(surface, {})
            words = f"{verdict.get('status', '-')} ({verdict.get('gate', '-')})"
            rows.append((surface, str(len(self.contacts.for_surface(surface))), f"{before * 1e3:.3f}",
                         f"{after * 1e3:.3f}", offset, tilt, words))
        text = _columns(rows)
        if self.truth is not None:
            errors = self.truth_errors()
            probed = {contact.element for contact in self.contacts.contacts}
            truth_rows = [("element", "probed", "x mm", "y mm", "z mm", "roll deg", "pitch deg", "yaw deg")]
            for element, error in errors.items():
                if self.truth.element(element).planes:
                    continue                      # a plane's pose is not a place (the floor): nothing to compare
                source = {dof: self._dof_source(element, dof) for dof in ERROR_DOF}
                truth_rows.append((element, "yes" if element in probed else "no",
                                   *(f"{error[dof] * 1e3:+.3f}{source[dof]}" for dof in ERROR_DOF[:3]),
                                   *(f"{error[dof]:+.3f}{source[dof]}" for dof in ERROR_DOF[3:])))
            text += ("\n\nfitted minus true pose (simulation only). * = the part's own touches do not see this DOF: "
                     "the assembly fit placed it; ~ = no touch sees it: it keeps its nominal error\n")
            text += _columns(truth_rows)
        return text

    def _dof_source(self, element: str, dof: str) -> str:
        """Who placed this DOF of this element in the fitted scene, as a table marker: "" its own touches (the
        part's fit), "*" the assembly's (the model fit saw it, the part's own touches do not), "~" nobody (nominal)."""
        own = self.fit.parts.objects.get(element) if self.fit.parts is not None else None
        if own is not None and dof in own.observed:
            return ""
        model = self.fit.model
        if model is not None and element in model.elements and dof in model.observed:
            return "*"
        return "~"

    def truth_errors(self) -> dict[str, dict[str, float]]:
        """Sim only: per element in both the refit scene and the truth, the fitted pose minus the true pose in the
        scene frame: x y z in metres, roll pitch yaw in DEGREES (the rotation vector of fitted · true⁻¹, the
        convention of ObjectFit.delta). A DOF the contacts did not observe keeps its nominal error: read these
        beside the fits' `unobserved`. Raises ValueError when the result has no truth."""
        if self.truth is None:
            raise ValueError("truth_errors needs the hidden truth (a simulation's); this result has none")
        errors: dict[str, dict[str, float]] = {}
        for element_id in self.fit.scene.ids:
            if element_id not in self.truth.ids:
                continue
            fitted = self.fit.scene.element(element_id).pose.to_matrix()
            true = self.truth.element(element_id).pose.to_matrix()
            shift = fitted[:3, 3] - true[:3, 3]
            turn = np.degrees(_rotation_vector(fitted[:3, :3] @ true[:3, :3].T))
            errors[element_id] = dict(zip(ERROR_DOF, (*map(float, shift), *map(float, turn)), strict=True))
        return errors

    def to_dict(self) -> dict[str, Any]:
        return {"schema": SCHEMA, "name": self.name, "stamp_utc": self.stamp_utc, "nominal": self.nominal.to_dict(),
                "plan": self.plan.to_dict(), "contacts": self.contacts.to_dict(), "fit": self.fit.to_dict(),
                "robot": None if self.robot is None else self.robot.to_dict(),
                "truth": None if self.truth is None else self.truth.to_dict()}

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> ProbeSurfacesResult:
        if data.get("schema") != SCHEMA:
            raise ValueError(f"not a {SCHEMA} record: schema is {data.get('schema')!r}")
        return cls(nominal=CollisionScene.from_dict(data["nominal"]), plan=ProbeSurfacesPlan.from_dict(data["plan"]),
                   contacts=ProbeContacts.from_dict(data["contacts"]), fit=ProbedSurfacesFit.from_dict(data["fit"]),
                   robot=None if data.get("robot") is None else RobotView.from_dict(data["robot"]),
                   truth=None if data.get("truth") is None else CollisionScene.from_dict(data["truth"]),
                   name=str(data.get("name", "")), stamp_utc=str(data.get("stamp_utc", "")))

    def save(self, folder: str | os.PathLike[str]) -> Path:
        """Write `folder`/result.json (the folder is made; an existing result there is replaced whole, never half
        written). Returns the file's path."""
        folder = Path(folder)
        folder.mkdir(parents=True, exist_ok=True)
        path = folder / FILE_NAME
        scratch = path.with_name(path.name + ".tmp")
        scratch.write_text(json.dumps(self.to_dict(), indent=1, allow_nan=False) + "\n")
        os.replace(scratch, path)
        return path

    @classmethod
    def load(cls, folder_or_file: str | os.PathLike[str]) -> ProbeSurfacesResult:
        """Read a saved result: the folder `save` wrote, or its result.json."""
        path = Path(folder_or_file)
        if path.is_dir():
            path = path / FILE_NAME
        return cls.from_dict(json.loads(path.read_text()))

    def view(self, **options: Any):
        """Open the viser viewer on this result (sim2real.probe.viewer.view: before, after, every probe point);
        returns its handle at once. The viewer and viser are imported only here."""
        from . import viewer  # noqa: PLC0415

        return viewer.view(self, **options)
