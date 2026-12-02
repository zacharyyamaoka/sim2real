"""The probe-surfaces viewer: pass in a result, see a clear before and after and every probe point (viser).

    handle = view(result)                   # returns at once; handle.url, handle.state(), handle.set_view("before")
    handle.stop()

    python -m sim2real.probe view <folder> --port 0          # prints: READY http://127.0.0.1:<port>/
    tools/probe-surfaces view <folder> --port 0              # the same, from any shell (brings viser 1.1.1 along)
    save_html(result, "probe.html")                           # one offline page that flips Before -> After

Zach, 2026-12-02: "Please make a viser viewer where you can just pass in the result and see a clear before and after
and all the probe points."

What is on screen, calm first and detail on demand:

- A summary: the verdict and the gate that set it, surfaces probed, touches, the worst surface before -> after in mm.
- **View**: Before | After (opens on After). Before is the nominal scene, each touch coloured by its distance to
  the NOMINAL face. After is the fitted scene with the nominal as a thin outline, each touch coloured by its distance
  to the FITTED face. One colour scale for both, shown in mm, so the change reads at a glance. What the fit moved
  is blue; what it left where the model had it stays grey.
- **Exaggerate** x1 / x5 / x20: the moves are millimetres in a metre-scale cell, so the DRAWN displacement of the
  fitted (and true) geometry from the nominal, and of every distance stick, can be multiplied. A badge in the panel
  and a caption in the scene say so whenever it is not x1; every number shown stays the true one.
- **Surface**: pick one to frame it, highlight its touches and read its numbers.
- Collapsed folders: Show (layers), Probe sequence (the arm at each touch, in plan order), All surfaces (a table,
  worst first, then what was planned and not touched and what the plan skipped), Legend.

Built from stock parts: the house viewer `viser_3d_viewer` (Viewer: the port, the READY line, light / dark per tab,
the camera; Layers; Playback; UrdfRobot), robot_msgs' rotations and scene types, robot_skills' `faces_of` for where
a face is, robot_reach's colour maps and URDF mesh resolver, yourdfpy and trimesh under them. viser,
viser_3d_viewer, yourdfpy, trimesh and robot_reach are imported INSIDE the functions, so this module imports where
they are absent (the tests skip there). The result is read, never changed.

WHY not robot_msgs.viz.viser's scene drawer: it bakes each element's vertices into the scene frame in one fixed
colour and keeps no handle, so its picture cannot be ghosted, recoloured or moved to exaggerate (and its package
needs matplotlib to import). The elements are drawn here from the same `element.shapes()` it reads.

Two halves, as the house viewers: pure functions first (what to draw and what to say: numpy and strings, no viser),
then `ProbeViewer`, the shell that draws them.

What the handle promises (tests/test_probe_viewer.py):
- `view` opens on VIEWS[-1] ("after"). `set_view("before")` shows the nominal scene, `set_view("after")` the refit
  one; the touches are shown in both.
- `state()` is plain data, for tests and agents: what a person would see, without a browser. Everything a person
  can do in the panel is also a method (set_view, set_exaggeration, pick_surface, set_step, set_layer, set_colours).
"""

from __future__ import annotations

import json
import math
import os
import sys
import threading
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass
from html import escape
from pathlib import Path
from typing import Any

import numpy as np

from robot_msgs.geometry.rotations import (quat_from_matrix, quat_from_rotvec, quat_to_matrix, quat_to_rotvec,
                                           xyzw_to_wxyz)
from robot_msgs.manipulation.collision_scene import CollisionElement, CollisionScene
from robot_msgs.shape import Plane, SolidPrimitive
from robot_skills.skills.calibrate.touch_scene import faces_of

from sim2real.fit.surface_planes import FACE_AXES

from .result import ProbeSurfacesResult

__all__ = ["EXAGGERATIONS", "LAYERS", "VIEWS", "ProbeViewer", "main", "save_html", "view"]

VIEWS = ("before", "after")
# what can be shown or hidden; state()["layers"] has one bool per name
LAYERS = ("robot", "nominal", "fitted", "truth", "contacts", "approach", "path", "planes", "skipped")
EXAGGERATIONS = (1, 5, 20)
COLOUR_SCALES = ("shared", "own")

# The scene each view measures against, and the words a person reads for every internal name (plain words first,
# the id stays beside them wherever a surface is named).
SCENE_OF_VIEW = {"before": "nominal", "after": "fitted"}
VIEW_WORDS = {"before": "Before", "after": "After"}
SCENE_WORDS = {"nominal": "nominal scene", "fitted": "fitted scene", "truth": "true scene"}
LAYER_WORDS = {"robot": "Robot", "nominal": "Nominal scene (before)", "fitted": "Fitted scene (after)",
               "truth": "True scene (simulation only)", "contacts": "Touch points", "approach": "Approach lines",
               "path": "Path between probes", "planes": "Fitted planes", "skipped": "Skipped faces (numbered)"}
LAYER_SHOWN = {"robot": True, "nominal": True, "fitted": True, "truth": False, "contacts": True, "approach": False,
               "path": False, "planes": False, "skipped": False}        # what a fresh viewer shows (calm first)
GATE_WORDS = {"fitted": "fitted", "leave_one_out": "a touch disagrees when the plane is fitted without it",
              "unobserved": "part of the plane is not observed", "few_contacts": "fewer than 3 touches",
              "rms": "the touches are farther from the face than the gate allows",
              "moved_past_limit": "moved farther than the fit allows", "no_contacts": "no touches"}
HOW_WORDS = {"tap": "tap", "follow": "slide", "missed": "probe", "failed": "probe"}

# Colours. WHY grey for what is as modelled and blue for what the fit MOVED (an element the fit left where it was
# stays grey in After too): flipping the view changes the colour with the geometry, and blue at a glance is "this is
# not where the model had it". Fills are light tints so every colour of a touch reads on them; edges are the
# full colour so an outline reads on a light page and a dark one. Green is the true scene (a simulation's).
NOMINAL_RGB = (100, 116, 139)           # robot_msgs.viz.viser's fixed / rigid element colour: a scene as elsewhere
NOMINAL_FILL = (203, 213, 225)
FITTED_RGB = (59, 130, 246)
FITTED_FILL = (120, 176, 250)
TRUTH_RGB = (16, 185, 129)
PICKED_RGB = (217, 70, 239)             # the picked surface and the current probe step: in no colour map below
QUIET_RGB = (148, 163, 184)             # robot_msgs.viz.viser MUTED: lines that are context, touches not picked
PROBE_RGB = (226, 232, 240)
# WHY these three and only for verdicts and problems (calm UI rule): green / yellow / red is a verdict, never a
# measurement; a missed tap and a blocked move are problems and borrow yellow and red. robot_reach's traffic light.
STATUS_RGB = {"green": (46, 160, 67), "yellow": (240, 170, 0), "red": (214, 40, 40)}

SOLID_OPACITY = 0.65
"""WHY not opaque: a touch whose face really sits BEHIND the nominal one is inside the nominal solid in the Before
view (more so exaggerated); through an opaque solid it would be hidden exactly where the model is most wrong."""
FOOT_SIZE = 0.3                         # the dot where a touch's stick starts, as a fraction of the touch's own disc
PLANE_OPACITY = 0.10
FLOOR_HALF_SPAN = 0.6                   # a plane element is drawn this many scene spans wide, centred under the scene
OUTLINE_ANGLE_DEG = 30.0                # mesh edges sharper than this are an element's outline
PLANE_WIRES = 4                         # a fitted plane is drawn as this many cells each way
MARK_MIN_SPAN = 0.012                   # a touch is drawn at the ball's size, but never smaller than this x the scene
HOME_DIRECTION = (1.0, -0.9, 1.1)       # the camera's side of the scene: front-right-top, as robot_reach's cell views
HOME_ASPECT = 1.0                       # the canvas shape (width / height) the home view is framed for
HOME_MARGIN = 1.25                      # the home view's distance, as a multiple of the tightest fit
FRAME_QUIET_S = 0.3                     # a tab's camera reports must be quiet this long before it is framed again
STEPS_PER_SECOND = 2.0
FOLDERS = ("Show", "Probe sequence", "All surfaces", "Legend")
OPEN_FOLDERS_ENV = "SIM2REAL_PROBE_VIEW_OPEN"

PANEL_WIDTH_PX = 400
PANEL_WIDTH_RANGE_PX = (260, 900)
PANEL_WIDTH_KEY = "sim2real.probe.viewer.panel_width_px"
# WHY this script (Zach's panel rule: every side-panel boundary draggable, its width remembered, the inspector
# foldable): viser 1.1.1's docked panel already drags at its edge and folds at its handle, but it keeps nothing
# across a reload, and a panel's placement is write-only from Python, so a dragged width cannot be read back there.
# The page can read it: after a pointer gesture that changed the panel's width, the new width goes into the
# browser's storage; `_on_client_connect` reads it back (viser's client.local_storage) and sets it for that tab.
# WHY only after a gesture: Python's own set_width also resizes the panel, and must not be mistaken for a choice.
# WHY "viser-user:" + the key: that is the name viser 1.1.1's client.local_storage reads and writes (measured
# 2026-12-02); a bare key is invisible to get_item.
REMEMBER_PANEL_WIDTH_JS = """
(() => {
  const key = 'viser-user:' + %s;
  const width = () => {
    const panel = document.querySelector('[data-dock-region] [data-dock-leaf]');
    return panel ? Math.round(panel.getBoundingClientRect().width) : 0;
  };
  let before = 0;
  document.addEventListener('pointerdown', () => { before = width(); }, true);
  document.addEventListener('pointerup', () => setTimeout(() => {
    const after = width();
    if (after >= %d && Math.abs(after - before) >= 2) {
      try { localStorage.setItem(key, String(after)); } catch (error) { /* storage blocked: nothing to remember */ }
    }
  }, 80), true);
})();
"""

MM = 1e3
CORNERS = ((-1, -1), (1, -1), (1, 1), (-1, 1))      # a rectangle's corners in its own (u, v), as a loop


# ══ pure: geometry ══════════════════════════════════════════════════════════════════════════════════════════════════


def exaggerated_pose(nominal: np.ndarray, moved: np.ndarray, factor: float) -> np.ndarray:
    """The 4x4 pose `factor` times as far from `nominal` as `moved` is: the origin's shift times `factor`, and the
    turn about that origin by `factor` times its angle (same axis). factor 1 is `moved`; factor 0 is `nominal`."""
    turn = quat_to_rotvec(quat_from_matrix(moved[:3, :3] @ nominal[:3, :3].T))
    pose = np.eye(4)
    pose[:3, :3] = quat_to_matrix(quat_from_rotvec(float(factor) * turn)) @ nominal[:3, :3]
    pose[:3, 3] = nominal[:3, 3] + float(factor) * (moved[:3, 3] - nominal[:3, 3])
    return pose


def drawn_from_true(nominal: np.ndarray | None, moved: np.ndarray, factor: float) -> np.ndarray:
    """The rigid map (4x4) that carries geometry at `moved` to where it is DRAWN when its displacement from
    `nominal` is exaggerated `factor` times. Exactly the identity at factor 1, and for an element the nominal scene
    does not have (nothing to exaggerate against), so what is drawn at x1 is the stored geometry, not a round trip."""
    if factor == 1 or nominal is None:
        return np.eye(4)
    return exaggerated_pose(nominal, moved, factor) @ np.linalg.inv(moved)


def carried(point: np.ndarray, carry: np.ndarray) -> np.ndarray:
    """`point` moved by the rigid map `carry` (4x4)."""
    return carry[:3, :3] @ np.asarray(point, float) + carry[:3, 3]


@dataclass(frozen=True)
class SurfacePatch:
    """One probed face in one scene: where it is and which way it faces (scene frame, metres)."""

    centre: np.ndarray
    normal: np.ndarray                          # outward unit normal (a cylinder's side: at the face's station)
    axes: tuple[np.ndarray, np.ndarray]         # in-plane unit axes
    half_m: tuple[float, float]                 # half extents along them (a cylinder's side: along its axis, then 0)
    axis: tuple[np.ndarray, np.ndarray] | None = None       # a cylinder's side: a point on its axis, its direction

    def normal_at(self, point: np.ndarray) -> np.ndarray:
        """The outward normal at `point` of the face: the face's own for a plane, radial for a cylinder's side."""
        if self.axis is None:
            return self.normal
        origin, direction = self.axis
        radial = (point - origin) - float((point - origin) @ direction) * direction
        length = float(np.linalg.norm(radial))
        return radial / length if length > 1e-9 else self.normal

    def outline(self, grow: float = 1.0) -> np.ndarray:
        """The face's edge as a closed loop of corners (4, 3), each `grow` times as far from the centre."""
        (u, v), (half_u, half_v) = self.axes, self.half_m
        return np.array([self.centre + grow * (a * half_u * u + b * half_v * v) for a, b in CORNERS])


def surface_patch(scene: CollisionScene, element_id: str, face: str) -> SurfacePatch | None:
    """Where face `face` ("p<i>:+z", "p<i>:side@90" ...) of an element is in `scene`, from robot_skills' faces_of;
    None when the scene has no such element or faces_of does not model that face (a mesh, a plane)."""
    try:
        faces = {found.face: found for found in faces_of(scene, element_id)}
    except KeyError:
        return None
    primitive, _, label = face.partition(":")
    if not label.startswith("side@"):
        found = faces.get(face)
        return None if found is None else SurfacePatch(found.center, found.normal, found.axes,
                                                       (float(found.half[0]), float(found.half[1])))
    # WHY rebuilt from the caps and station 0 and not looked up: faces_of lists the stations of ITS side_faces
    # count, and the plan may have used another, so "side@51.4" must work without knowing which.
    top, bottom, zero = (faces.get(f"{primitive}:{name}") for name in ("+z", "-z", "side@0"))
    if top is None or bottom is None or zero is None:
        return None
    try:
        azimuth = math.radians(float(label.removeprefix("side@")))
    except ValueError:
        return None
    origin, direction = (top.center + bottom.center) / 2.0, top.normal
    normal = math.cos(azimuth) * zero.normal + math.sin(azimuth) * np.cross(direction, zero.normal)
    radius = float((zero.center - origin) @ zero.normal)
    return SurfacePatch(origin + radius * normal, normal, (direction, np.cross(direction, normal)),
                        (float(zero.half[0]), 0.0), (origin, direction))


def facing_words(normal: np.ndarray) -> str:
    """Which way a face looks, in scene words: "top", "underside", or "side facing −x"."""
    x, y, z = (float(c) for c in normal)
    if abs(z) >= max(abs(x), abs(y)):
        return "top" if z > 0 else "underside"
    axis, value = ("x", x) if abs(x) >= abs(y) else ("y", y)
    return f"side facing {'+' if value > 0 else '−'}{axis}"


def surface_words(scene: CollisionScene, surface: str) -> str:
    """A surface key in plain words: "belt:p0:+z" -> "belt · top". The key itself is always shown beside these
    words; they name the element (its label, else its id with spaces), the part when the element has several
    shapes, and which way the face looks in `scene` (the nominal one: a face keeps its name after the fit)."""
    element_id, _, face = surface.partition(":")
    primitive, _, label = face.partition(":")
    words = element_id.replace("_", " ")
    shapes = 1
    if element_id in scene.ids:
        element = scene.element(element_id)
        words = element.label or words
        shapes = element.shape_count
    if shapes > 1 and primitive[1:].isdigit():
        words += f" · part {int(primitive[1:]) + 1}"
    patch = surface_patch(scene, element_id, face)
    if label.startswith("side@"):
        return f"{words} · round side at {label.removeprefix('side@')}°"
    return f"{words} · {facing_words(patch.normal) if patch is not None else 'face ' + (label or face)}"


def element_meshes(element: CollisionElement, floor_centre: np.ndarray, floor_half_m: float,
                   ) -> list[tuple[np.ndarray, np.ndarray, bool]]:
    """Every shape of an element as (vertices in the scene frame, triangles, is it a plane). A plane half-space is
    drawn as a square `2 * floor_half_m` wide, centred under `floor_centre`: it is endless, the scene is not."""
    meshes = []
    for shape, frame in element.shapes():
        rotation, origin = frame[:3, :3], frame[:3, 3]
        if isinstance(shape, Plane):
            normal = rotation @ (shape.coef[:3] / np.linalg.norm(shape.coef[:3]))
            on_plane = origin - normal * float(shape.coef[3]) / float(np.linalg.norm(shape.coef[:3]))
            centre = floor_centre - float((floor_centre - on_plane) @ normal) * normal
            u = np.cross(normal, [1.0, 0.0, 0.0] if abs(normal[0]) < 0.9 else [0.0, 1.0, 0.0])
            u /= np.linalg.norm(u)
            v = np.cross(normal, u)
            corners = np.array([centre + floor_half_m * (a * u + b * v) for a, b in CORNERS])
            meshes.append((corners, np.array([[0, 1, 2], [0, 2, 3]]), True))
            continue
        mesh = shape.to_mesh() if isinstance(shape, SolidPrimitive) else shape
        vertices = np.asarray(mesh.vertices, float) @ rotation.T + origin
        meshes.append((vertices, np.asarray(mesh.triangles, int), False))
    return meshes


def outline_segments(vertices: np.ndarray, triangles: np.ndarray, is_plane: bool) -> np.ndarray:
    """The edges that read as a solid's outline, (E, 2, 3): where two faces meet at more than OUTLINE_ANGLE_DEG (a
    box's twelve edges, a cylinder's two rims), or a plane square's four sides."""
    if is_plane:
        return np.stack([vertices, np.roll(vertices, -1, axis=0)], axis=1)
    import trimesh  # noqa: PLC0415  (a viser dependency: present wherever the viewer runs)

    mesh = trimesh.Trimesh(vertices=vertices, faces=triangles, process=True)
    sharp = mesh.face_adjacency_angles > math.radians(OUTLINE_ANGLE_DEG)
    return np.asarray(mesh.vertices)[mesh.face_adjacency_edges[sharp]].reshape(-1, 2, 3)


def scene_bounds(points: Sequence[np.ndarray]) -> tuple[np.ndarray, np.ndarray]:
    """The box around every point given ((N, 3) arrays); a unit box at the origin when there are none."""
    kept = [np.asarray(p, float).reshape(-1, 3) for p in points if len(p)]
    if not kept:
        return np.full(3, -0.5), np.full(3, 0.5)
    stacked = np.concatenate(kept)
    return stacked.min(axis=0), stacked.max(axis=0)


def scene_extent(result: ProbeSurfacesResult) -> tuple[np.ndarray, np.ndarray]:
    """The box around what was probed: the nominal scene's solids, every touch and every tap's start. Planes are
    left out (a floor is endless)."""
    points: list[np.ndarray] = [np.asarray(contact.center_xyz_m, float)[None] for contact in result.contacts.contacts]
    points += [np.asarray(tap.start_xyz_m, float)[None] for tap in result.plan.taps]
    for element in result.nominal.elements:
        points += [vertices for vertices, _, is_plane in element_meshes(element, np.zeros(3), 1.0) if not is_plane]
    return scene_bounds(points)


def home_extent(result: ProbeSurfacesResult) -> tuple[np.ndarray, np.ndarray]:
    """The box the home view frames: the scene's extent, and the arm's base and shoulder when the result has an
    arm (it stands beside the scene, and a view that cuts it off reads as a scene with no robot)."""
    low, high = scene_extent(result)
    if result.robot is not None:
        base = result.robot.base_pose.to_matrix()[:3, 3]
        shoulder = base + np.array([0.0, 0.0, 0.25 * float(np.max(high - low))])
        low, high = np.minimum(low, base), np.maximum(high, shoulder)
    return low, high


# ══ pure: what a result says ════════════════════════════════════════════════════════════════════════════════════════


@dataclass(frozen=True)
class TouchMark:
    """One touch as the viewer draws it: the probe ball's centre as recorded, and per view ("before" / "after") its
    signed distance to that view's face grown by the ball (nan when the fit has none for it) with the face's
    outward normal at the touch (None when the face is not one faces_of models)."""

    name: str
    surface: str
    element: str
    how: str
    centre: np.ndarray
    radius_m: float
    gap_m: Mapping[str, float]
    normal: Mapping[str, np.ndarray | None]


def touch_marks(result: ProbeSurfacesResult) -> tuple[TouchMark, ...]:
    """Every contact of the result as a TouchMark, in the order recorded: its distances are the fit's own
    (`fit.before_m`, `fit.after_m`), so the picture and the fit's numbers cannot disagree."""
    scenes = {"before": result.nominal, "after": result.fit.scene}
    gaps = {"before": result.fit.before_m, "after": result.fit.after_m}
    marks = []
    for contact in result.contacts.contacts:
        centre = np.asarray(contact.center_xyz_m, float)
        normal = {}
        for view_name, scene in scenes.items():
            patch = surface_patch(scene, contact.element, contact.face)
            normal[view_name] = None if patch is None else patch.normal_at(centre)
        marks.append(TouchMark(contact.name, contact.surface, contact.element, contact.how, centre,
                               float(contact.probe_radius_m),
                               {name: float(gaps[name].get(contact.name, math.nan)) for name in VIEWS}, normal))
    return tuple(marks)


def drawn_touch(mark: TouchMark, view_name: str, factor: float, carry: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """(rest, drawn): where the ball's centre would rest ON the view's face, and where the touch is drawn, the gap
    between them `factor` times its true size along the face's normal. `carry` is the view's element's
    drawn-from-true map, so a touch stays on the exaggerated face it was made on. With no normal or no distance the
    touch is drawn where it was recorded (carried), with no gap."""
    centre, normal, gap = carried(mark.centre, carry), mark.normal[view_name], mark.gap_m[view_name]
    if normal is None or not math.isfinite(gap):
        return centre, centre
    normal = carry[:3, :3] @ normal
    rest = centre - gap * normal
    return rest, rest + factor * gap * normal


@dataclass(frozen=True)
class SequenceStep:
    """One step of the probe sequence: a touch (index into the marks), or a planned probe that made none."""

    name: str
    surface: str
    kind: str                                   # "tap" | "follow" | "missed" | "failed"
    mark: int | None                            # the touch's index; None when the probe made no touch
    joints: tuple[float, ...] | None            # the arm's joint angles there (rad), when recorded
    note: str = ""


def sequence_steps(result: ProbeSurfacesResult) -> tuple[SequenceStep, ...]:
    """Every touch in the order the plan ran them (a slide's touches in the order recorded), with the planned
    probes that made no touch in their place. A touch the plan's order does not name is kept, at the end: nothing
    recorded is left out."""
    contacts, plan = result.contacts, result.plan
    index = {contact.name: at for at, contact in enumerate(contacts.contacts)}
    taps = {tap.name: tap for tap in plan.taps}
    swipes = {swipe.name: swipe for swipe in plan.swipes}
    steps: list[SequenceStep] = []
    used: set[int] = set()

    def touch(at: int) -> None:
        contact = contacts.contacts[at]
        used.add(at)
        steps.append(SequenceStep(contact.name, contact.surface, contact.how, at, contact.joints))

    for name in plan.order:
        if name in index:
            touch(index[name])
            continue
        slid = [at for at, contact in enumerate(contacts.contacts) if contact.name.startswith(f"{name}/")]
        if name in swipes and slid:
            for at in slid:
                touch(at)
            continue
        planned = taps.get(name) or swipes.get(name)
        if name in contacts.failed:
            kind, note = "failed", f"stopped: {contacts.failed[name]}"
        elif name in contacts.missed:
            kind, note = "missed", f"met nothing within {plan.max_travel_m * MM:.0f} mm"
        else:
            kind, note = "missed", "no touch recorded"
        steps.append(SequenceStep(name, planned.surface, kind, None, getattr(planned, "joints", None), note))
    for at in range(len(contacts.contacts)):
        if at not in used:
            touch(at)
    return tuple(steps)


@dataclass(frozen=True)
class SurfaceRow:
    """One probed surface's numbers, as the picker and the table show them (SI; the display converts)."""

    surface: str
    words: str
    touches: int
    slides: int                                 # how many of the touches came from a slide
    before_rms_m: float                         # its touches' distance to the nominal face
    after_rms_m: float                          # ... to the fitted scene's face
    status: str                                 # green | yellow | red, or "" when the fit gave no verdict
    gate: str
    why: str
    offset_m: float | None = None               # its own plane fit, when there is one
    tilt_deg: float | None = None
    plane_rms_m: float | None = None
    worst_leave_one_out_m: float | None = None
    unobserved: tuple[str, ...] = ()


def surface_rows(result: ProbeSurfacesResult) -> tuple[SurfaceRow, ...]:
    """A row per surface that has touches, in the result's first-seen order."""
    rms = result.surface_rms_m()
    rows = []
    for surface in result.contacts.surfaces:
        touches = result.contacts.for_surface(surface)
        verdict = result.fit.verdicts.get(surface, {})
        plane = result.fit.planes.get(surface)
        before, after = rms.get(surface, (math.nan, math.nan))
        rows.append(SurfaceRow(
            surface, surface_words(result.nominal, surface), len(touches),
            sum(1 for contact in touches if contact.how == "follow"), before, after,
            verdict.get("status", ""), verdict.get("gate", ""), verdict.get("why", ""),
            **({} if plane is None else {"offset_m": plane.offset_m, "tilt_deg": plane.tilt_deg,
                                         "plane_rms_m": plane.rms_m,
                                         "worst_leave_one_out_m": plane.worst_leave_one_out_m,
                                         "unobserved": plane.unobserved})))
    return tuple(rows)


def untouched_surfaces(result: ProbeSurfacesResult) -> dict[str, int]:
    """Surfaces the plan probed that have no touch at all: surface key -> how many probes were planned on it."""
    touched = set(result.contacts.surfaces)
    planned: dict[str, int] = {}
    for probe in (*result.plan.taps, *result.plan.swipes):
        if probe.surface not in touched:
            planned[probe.surface] = planned.get(probe.surface, 0) + 1
    return planned


def worst_first(rows: Sequence[SurfaceRow]) -> list[SurfaceRow]:
    """Red before yellow before green (no verdict last), and within a status the largest distance after the fit."""
    order = {"red": 0, "yellow": 1, "green": 2}
    return sorted(rows, key=lambda row: (order.get(row.status, 3),
                                         -row.after_rms_m if math.isfinite(row.after_rms_m) else 0.0))


SCALE_STEPS = (1.0, 1.5, 2.0, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0)


def scale_top_m(distances_m: Sequence[float]) -> float:
    """The colour scale's upper end: the smallest of SCALE_STEPS x 10^n mm at or above the largest distance given
    (as a size), so the largest touch uses most of the scale; 1 mm when there is none, so it always has a width."""
    sizes = [abs(d) for d in distances_m if math.isfinite(d)]
    largest = max(sizes, default=0.0) * MM
    if largest <= 0.0:
        return 1.0 / MM
    decade = 10.0 ** math.floor(math.log10(largest))
    return next(step for step in SCALE_STEPS if step * decade >= largest * (1.0 - 1e-9)) * decade / MM


# ══ pure: the words and the HTML ════════════════════════════════════════════════════════════════════════════════════


def millimetres(value_m: float | None, signed: bool = False) -> str:
    """Metres as a millimetre figure: two decimals from 1 mm up, three below (a fit's residual is tens of
    micrometres and must not read 0.00); an em dash for a value that does not exist."""
    if value_m is None or not math.isfinite(value_m):
        return "—"
    mm = value_m * MM
    return f"{mm:{'+' if signed else ''}.{2 if abs(mm) >= 1.0 else 3}f}"


def _rgb(colour: Sequence[int]) -> str:
    return "rgb({},{},{})".format(*(int(c) for c in colour))


def _dot(status: str) -> str:
    colour = _rgb(STATUS_RGB[status]) if status in STATUS_RGB else "rgba(127,127,127,.55)"
    return (f'<span style="display:inline-block;width:9px;height:9px;border-radius:50%;background:{colour};'
            'margin-right:6px;vertical-align:baseline"></span>')


def _code(text: str) -> str:
    return f'<code style="font-size:11px;opacity:.7">{escape(text)}</code>'


def verdict_words(status: str, gate: str) -> str:
    """ "yellow: part of the plane is not observed (unobserved)": the status, the gate in words, its id beside."""
    if not status:
        return "no verdict from the fit"
    if gate == "fitted":
        return f"{status}: fitted"
    return f"{status}: {GATE_WORDS.get(gate, gate)} ({gate})"


def unobserved_words(surface: str, dof: str) -> str:
    """A plane DOF the touches cannot see, in words: "tilt_u" on a -x face is the tilt about the element's own y
    axis (the fit's FACE_AXES: u, v are the primitive's axes in cyclic order after the face's)."""
    label = surface.rpartition(":")[2]
    axes = FACE_AXES.get(label[1:2]) if label[:1] in "+-" else None
    if dof == "offset":
        return "how far out the face is"
    if axes is None or dof not in ("tilt_u", "tilt_v"):
        return dof
    return f"its tilt about the element's own {axes[0 if dof == 'tilt_u' else 1]} axis"


BLOCK = "font-size:12.5px;line-height:1.45;padding:0 10px"


def summary_html(result: ProbeSurfacesResult, rows: Sequence[SurfaceRow], notes: Sequence[str] = ()) -> str:
    """The summary at the top: the verdict and its gate, how much was probed, the worst surface before -> after.
    The worst surface is the one `result.summary()` names (largest distance after the fit), so the two never
    disagree. Problems (a probe that made no touch, an aborted run) and `notes` (what could not be drawn) follow,
    each on its own line: never silent."""
    contacts, verdict = result.contacts, result.fit.verdict
    where = verdict.get("surface", "")
    named = (f" on {escape(surface_words(result.nominal, where))} {_code(where)}"
             if where and verdict["gate"] != "fitted" else "")
    lines = [f"{_dot(verdict['status'])}<b>{escape(verdict_words(verdict['status'], verdict['gate']))}</b>{named}",
             f"{len(rows)} surface{'s' if len(rows) != 1 else ''} probed, {len(contacts.contacts)} "
             f"touch{'es' if len(contacts.contacts) != 1 else ''}"]
    scored = [row for row in rows if math.isfinite(row.after_rms_m)]
    if scored:
        worst = max(scored, key=lambda row: row.after_rms_m)
        lines[-1] += (f"; worst surface {escape(worst.words)}: {millimetres(worst.before_rms_m)}&nbsp;→&nbsp;"
                      f"<b>{millimetres(worst.after_rms_m)}&nbsp;mm</b> rms, before → after")
    problems = len(contacts.missed) + len(contacts.failed)
    if problems:
        lines.append(f"{_dot('yellow')}{problems} probe{'s' if problems != 1 else ''} made no touch")
    if contacts.aborted:
        lines.append(f"{_dot('red')}the run was aborted before it finished")
    lines += [f"{_dot('yellow')}{escape(note)}" for note in notes]
    return f'<div style="{BLOCK};padding-top:6px">' + "".join(f"<div>{line}</div>" for line in lines) + "</div>"


def view_html(view_name: str, ramp: str, top_m: float, own_scale: bool) -> str:
    """What the view shows, and its colour scale in mm."""
    scene = SCENE_WORDS[SCENE_OF_VIEW[view_name]]
    shows = ("the nominal scene (as modelled), solid" if view_name == "before"
             else "the fitted scene, solid; the thin grey outline is the nominal scene")
    scale = "this view's own scale" if own_scale else "the same scale before and after"
    return (f'<div style="{BLOCK}"><div><b>{VIEW_WORDS[view_name]}</b>: {shows}.</div>'
            f'<div style="margin-top:5px;opacity:.8">Touch colour: distance to the {scene}\'s face ({scale})</div>'
            f'<div style="height:10px;border-radius:3px;margin-top:3px;background:linear-gradient(90deg,{ramp})"></div>'
            '<div style="display:flex;justify-content:space-between;font-size:11.5px">'
            f'<span>0 mm</span><span>{millimetres(top_m / 2)}</span><span>{millimetres(top_m)} mm</span></div></div>')


ARM_HIDDEN = "The arm is hidden (Show › Robot brings it back)"


def badge_html(factor: int, arm: bool) -> str:
    """The exaggeration badge; empty at x1. WHY blue and not amber: it is a fact about the drawing, not a problem.
    `arm`: the result has an arm to draw, so say where it went."""
    if factor == 1:
        return ""
    hidden = f" {ARM_HIDDEN}: it is drawn true, so it would not meet the exaggerated faces." if arm else ""
    return (f'<div style="margin:2px 10px;padding:5px 8px;border:1px solid rgba(59,130,246,.8);border-radius:5px;'
            f'background:rgba(59,130,246,.14);font-size:12px;line-height:1.4"><b>Drawn ×{factor} exaggerated.</b> '
            f'Every move away from the nominal scene and every distance stick is drawn {factor} times its size. '
            f'All numbers are the true ones.{hidden}</div>')


def surface_html(row: SurfaceRow | None, arm: bool = False) -> str:
    """The picked surface's numbers; a one-line prompt when none is picked. While one is picked every other
    element is an outline and the arm (`arm`: the result has one) is hidden, so nothing stands between the camera
    and the face; the block says so."""
    if row is None:
        return (f'<div style="{BLOCK};opacity:.7">Pick a surface to frame it, highlight its touches and read its '
                'numbers.</div>')
    slid = f" ({row.touches - row.slides} taps, {row.slides} from a slide)" if row.slides else ""
    def aside(words: str) -> str:
        return f'<span style="opacity:.65">{words}</span>'

    lines = [("touches", f"{row.touches}{slid}"),
             ("distance to the face, rms", f"{millimetres(row.before_rms_m)} → <b>{millimetres(row.after_rms_m)} mm"
                                           f"</b> {aside('before → after')}")]
    if row.offset_m is not None:
        lines += [("offset of its own plane", f"{millimetres(row.offset_m, signed=True)} mm "
                                              f"{aside('fitted minus nominal, along the normal')}"),
                  ("tilt of its own plane", f"{row.tilt_deg:.3f}°"),
                  ("worst leave-one-out", f"{millimetres(row.worst_leave_one_out_m)} mm "
                                          f"{aside('a touch against the plane fitted without it')}")]
    else:
        lines.append(("its own plane", "not fitted (not a flat face, or planes were not asked for)"))
    unobserved = ", ".join(f"{unobserved_words(row.surface, name)} ({name})" for name in row.unobserved)
    lines.append(("not observed", unobserved or "nothing: the touches see the whole plane"))
    body = "".join(f'<tr><td style="opacity:.7;padding-right:8px;vertical-align:top">{label}</td><td>{value}</td></tr>'
                   for label, value in lines)
    why = f'<div style="opacity:.75">{escape(row.why)}</div>' if row.why else ""
    hidden = ('<div style="opacity:.65;margin-top:3px">Everything but this element is drawn as an outline'
              f'{". " + ARM_HIDDEN if arm else ""}.</div>')
    return (f'<div style="{BLOCK}"><div><b>{escape(row.words)}</b> {_code(row.surface)}</div>'
            f'<div>{_dot(row.status)}{escape(verdict_words(row.status, row.gate))}</div>{why}'
            f'<table style="width:100%;font-size:12px;border-collapse:collapse;margin-top:4px">{body}</table>'
            f'{hidden}</div>')


def table_html(result: ProbeSurfacesResult, rows: Sequence[SurfaceRow]) -> str:
    """Every surface, worst first, then what was planned and not touched, then what the plan skipped and why."""
    cells = []
    for row in worst_first(rows):
        cells.append(
            f'<tr><td style="vertical-align:top;white-space:nowrap">{_dot(row.status)}</td>'
            f'<td>{escape(row.words)}<br>{_code(row.surface)}</td>'
            f'<td style="text-align:right;vertical-align:top">{row.touches}</td>'
            f'<td style="text-align:right;vertical-align:top;white-space:nowrap">{millimetres(row.before_rms_m)} → '
            f'<b>{millimetres(row.after_rms_m)}</b></td></tr>')
    table = ('<table style="width:100%;font-size:12px;border-collapse:collapse"><tr style="opacity:.7"><td></td>'
             '<td>surface</td><td style="text-align:right">touches</td>'
             '<td style="text-align:right">rms mm, before → after</td></tr>' + "".join(cells) + "</table>"
             if cells else '<div style="opacity:.7">No surface has a touch.</div>')
    extra = []
    untouched = untouched_surfaces(result)
    if untouched:
        items = "".join(f"<li>{_dot('yellow')}{escape(surface_words(result.nominal, surface))} {_code(surface)}: "
                        f"{count} planned, none touched</li>" for surface, count in untouched.items())
        extra.append('<div style="margin-top:8px"><b>Planned, not touched</b></div>'
                     f'<ul style="margin:2px 0 0;padding-left:0;list-style:none">{items}</ul>')
    if result.plan.skipped:
        items = "".join(f"<li>{escape(surface_words(result.nominal, f'{skip.element}:{skip.face}'))} "
                        f"{_code(f'{skip.element}:{skip.face}')}: {escape(skip.reason)}"
                        f"{f' ({skip.points} points)' if skip.points else ''}</li>" for skip in result.plan.skipped)
        extra.append('<div style="margin-top:8px"><b>Skipped by the plan</b> <span style="opacity:.65">numbered as '
                     'in the scene (Show › Skipped faces)</span></div>'
                     f'<ol style="margin:2px 0 0;padding-left:20px">{items}</ol>')
    return f'<div style="{BLOCK}">{table}{"".join(extra)}</div>'


def step_html(step: SequenceStep | None, at: int, count: int, mark: TouchMark | None, words: str,
              joint_names: Sequence[str], note: str = "") -> str:
    """The probe sequence's current step in words: which touch, its distance before -> after, the joints in degrees."""
    if step is None:
        return f'<div style="{BLOCK};opacity:.7">No probe ran.</div>'
    lines = [f"<b>Step {at + 1} of {count}</b>: {escape(words)}, {HOW_WORDS.get(step.kind, step.kind)} "
             f"{_code(step.name)}"]
    if mark is not None:
        lines.append(f"distance to the face {millimetres(mark.gap_m['before'], signed=True)} → "
                     f"<b>{millimetres(mark.gap_m['after'], signed=True)} mm</b> "
                     '<span style="opacity:.65">before → after</span>')
    if step.note:
        lines.append(f"{_dot('yellow')}{escape(step.note)}")
    if step.joints is not None and len(step.joints) == len(joint_names):
        joints = " · ".join(f"{escape(name.removesuffix('_joint').replace('_', ' '))} {math.degrees(value):.1f}°"
                            for name, value in zip(joint_names, step.joints, strict=True))
        lines.append(f'<span style="opacity:.8">joints: {joints}</span>')
    elif step.joints is None:
        lines.append('<span style="opacity:.65">no joint angles were recorded for this probe</span>')
    if note:
        lines.append(f"{_dot('yellow')}{escape(note)}")
    return f'<div style="{BLOCK}">' + "<br>".join(lines) + "</div>"


def legend_html(result: ProbeSurfacesResult, radius_m: float, drawn_radius_m: float) -> str:
    """What every mark and colour means, and where the scene came from."""
    def swatch(colour: Sequence[int], outline: bool = False) -> str:
        style = (f"border:2px solid {_rgb(colour)}" if outline else f"background:{_rgb(colour)}")
        return (f'<span style="display:inline-block;width:11px;height:11px;border-radius:2px;{style};'
                'box-sizing:border-box;margin-right:6px;vertical-align:-1px"></span>')

    ball = f"{radius_m * MM:.0f} mm"
    if drawn_radius_m > radius_m * 1.001:
        ball += f", drawn {drawn_radius_m * MM:.0f} mm so it can be seen"
    marks = [
        (swatch(NOMINAL_FILL), "as modelled (the nominal scene): solid in Before, a thin outline in After"),
        (swatch(FITTED_FILL), "moved by the fit: solid in After; what the fit left in place stays grey"),
        *([(swatch(TRUTH_RGB, outline=True), "true scene (simulation only; the fit never saw it)")]
          if result.truth is not None else []),
        ("●&nbsp;", f"a touch: the probe ball's centre (radius {ball}), coloured by its distance to the face"),
        ("│&nbsp;", "its stick: from where the ball would rest on the face to where it is; the stick's length is "
                    "the distance"),
        (swatch(PICKED_RGB, outline=True), "the picked surface, and the probe sequence's current touch"),
        (swatch(STATUS_RGB["yellow"]), "a planned tap that met nothing: where it started, and how far it went"),
        (swatch(QUIET_RGB), "thin grey lines (Show): each tap's approach, and the path between probes; a move "
                            "nothing clears is red"),
        (swatch(STATUS_RGB["green"], outline=True), "a face's own fitted plane (Show), in its verdict's colour"),
    ]
    verdicts = "".join(f"<div>{_dot(status)}<b>{status}</b>: {words}</div>" for status, words in (
        ("green", "fitted; rms and worst leave-one-out are under the gate"),
        ("yellow", "usable, with something unobserved, fewer than 3 touches, or one touch disagreeing"),
        ("red", "the fit refused: moved past its limit, rms over the gate, or no touches")))
    run = [("scene", result.nominal.name), ("how it was built", result.nominal.why),
           ("touched by", result.contacts.executor), ("kinematics", result.contacts.kinematics),
           ("run", " ".join(part for part in (result.name, result.stamp_utc) if part))]
    about = "".join(f'<div><span style="opacity:.7">{label}:</span> {escape(value)}</div>'
                    for label, value in run if value)
    return (f'<div style="{BLOCK}">' + "".join(f"<div>{glyph}{words}</div>" for glyph, words in marks)
            + f'<div style="margin-top:8px">{verdicts}</div>'
            + '<div style="margin-top:8px;opacity:.8">Lengths are in mm and angles in degrees everywhere here.</div>'
            + (f'<div style="margin-top:8px">{about}</div>' if about else "") + "</div>")


# ══ the shell: draw it ══════════════════════════════════════════════════════════════════════════════════════════════


def _wxyz(rotation: np.ndarray) -> tuple[float, float, float, float]:
    return tuple(float(v) for v in xyzw_to_wxyz(quat_from_matrix(np.asarray(rotation, float))))


def _xyz(point: np.ndarray) -> tuple[float, float, float]:
    return tuple(float(v) for v in point)


def _node(name: str) -> str:
    """A scene-node name part: an element id or probe name with every character viser's paths cannot carry
    replaced (robot_msgs.viz.viser's rule)."""
    return "".join(c if c.isalnum() or c in "-_." else "_" for c in str(name)) or "_"


def _canvas(client: Any) -> tuple[float, float] | None:
    """(vertical field of view in rad, width / height) of one tab's canvas, or None while the tab has not reported
    its camera (viser asserts until then) or its canvas has no size yet."""
    try:
        fov, aspect = float(client.camera.fov), float(client.camera.aspect)
    except (AssertionError, ZeroDivisionError):
        return None
    return (fov, aspect) if math.isfinite(aspect) and aspect > 0.0 and 0.0 < fov < math.pi else None


def _guarded(callback: Callable[[Any], None]) -> Callable[[Any], None]:
    """WHY: viser swallows an exception raised in a GUI callback unless it runs verbose; a control that silently
    does nothing is worse than a traceback on stderr."""

    def run(event: Any) -> None:
        try:
            callback(event)
        except Exception as error:
            print(f"[sim2real.probe.viewer] {getattr(callback, '__name__', callback)}: {error!r}", file=sys.stderr,
                  flush=True)
            raise

    return run


@dataclass
class _Framing:
    """What this viewer last framed in one tab: the canvas shape it was framed for and the camera poses it sent
    (position, look-at; the newest last), so a report from the tab can be told apart: still this viewer's framing,
    or the person's hand on the camera.

    - `settled`: the tab has been seen at one of these poses. WHY: a tab's first report is viser's own start-up
      camera, from before it applied the home view; that is not a person moving it.
    - `resent`: how many times in a row the newest pose was sent again because the tab stayed on an older one."""

    aspect: float
    poses: list[tuple[np.ndarray, np.ndarray]]
    settled: bool = False
    resent: int = 0
    timer: threading.Timer | None = None

    KEPT = 8            # poses remembered
    RESENDS = 5         # times the newest pose is sent again before giving up on a tab that does not take it

    def sent(self, aspect: float, position: Any, look_at: Any) -> None:
        self.aspect = aspect
        self.poses = [*self.poses, (np.asarray(position, float), np.asarray(look_at, float))][-self.KEPT:]

    def ours(self, position: np.ndarray, look_at: np.ndarray, newest: bool = False) -> bool:
        """Is the tab at a pose this viewer sent (`newest`: at the last one sent)?"""
        return any(np.allclose(position, sent_from, atol=1e-3) and np.allclose(look_at, sent_at, atol=1e-3)
                   for sent_from, sent_at in (self.poses[-1:] if newest else self.poses))


@dataclass(frozen=True)
class _DrawnElement:
    """One element of one scene in the viewer: its frame (moved to exaggerate it) and its solid fills (hidden while
    the scene is drawn as an outline)."""

    element: str
    frame: Any
    fills: tuple[Any, ...]
    nominal: np.ndarray | None                  # the element's pose in the nominal scene (None: it has none)
    moved: np.ndarray                           # its pose in this scene


class ProbeViewer:
    """A running viewer on one ProbeSurfacesResult; `view()` returns it.

    - `.viewer`: the house `viser_3d_viewer.Viewer` underneath. `.url`: its address, "http://127.0.0.1:<port>/".
    - `.result`: the result being shown.
    - `.state()`: {"view": "before" | "after", "contacts": int (touches drawn), "surfaces": [surface keys, in the
      result's first-seen order], "layers": {name: bool for every name in LAYERS}, "exaggerate": 1 | 5 | 20,
      "surface": the picked surface key or None, "step": the probe sequence's step, "steps": how many it has,
      "notes": [what could not be drawn, in words]}. In "before" the "nominal" layer is on; in "after" the "fitted"
      layer is on (and the nominal one, as an outline); "contacts" is on in both. A layer the result has nothing for
      (no truth, no robot) is False.
    - `.set_view(name)`: switch between VIEWS; any other name raises ValueError and changes nothing.
    - `.set_exaggeration(factor)`, `.pick_surface(key | None)`, `.set_step(index)`, `.set_layer(name, on)`,
      `.set_colours(scale=, colour_map=, reverse=)`: what the panel's other controls do.
    - `.stop()`: stop the server and free its port. Safe to call twice."""

    def __init__(self, viewer: Any, result: ProbeSurfacesResult, *, open_folders: Sequence[str] = (),
                 caption: bool = False) -> None:
        """`open_folders`: which of FOLDERS start open. `caption`: always name the view in the scene itself (an
        offline page has no panel to say it); without it the scene's caption shows only while exaggerated."""
        unknown = sorted(set(open_folders) - set(FOLDERS))
        if unknown:
            raise ValueError(f"open_folders names {unknown}; the viewer's folders are {FOLDERS}")
        self.viewer, self.result = viewer, result
        self._open = tuple(open_folders)
        self._caption_always = bool(caption)
        self.server = viewer.server
        self._lock = threading.RLock()
        self._view = VIEWS[-1]
        self._factor = 1
        self._picked: str | None = None
        self._step = 0
        self._colour_scale, self._colour_map, self._reverse = "shared", "viridis", False
        self._notes: list[str] = []
        self._robot: Any = None
        self._playback: Any = None
        self._probe_ball: Any = None
        self._ring: Any = None
        self._step_label: Any = None
        self._drawn_centres = np.zeros((0, 3))
        self._arm_allowed, self._arm_shown = True, True
        self._framed: dict[int, _Framing] = {}      # per tab (viser client id)

        self._marks = touch_marks(result)
        self._rows = surface_rows(result)
        self._steps = sequence_steps(result)
        self._surfaces = list(result.contacts.surfaces)
        self._scenes = {"nominal": result.nominal, "fitted": result.fit.scene}
        if result.truth is not None:
            self._scenes["truth"] = result.truth
        self._poses = {name: {element.id: element.pose.to_matrix() for element in scene.elements}
                       for name, scene in self._scenes.items()}
        self._bounds, self._home_bounds = scene_extent(result), home_extent(result)
        self._span = float(np.max(self._bounds[1] - self._bounds[0]))
        radius = max((mark.radius_m for mark in self._marks), default=result.plan.probe_radius_m)
        self._ball_radius = radius
        self._mark_radius = max(radius, MARK_MIN_SPAN * self._span / 2.0)

        self._colormaps, self._colormap_rgb = _colour_maps()
        self._drawn: dict[str, list[_DrawnElement]] = {}
        urdf = self._load_urdf()
        self._build_gui(robot=urdf is not None)
        # WHY no cast shadows: this is a measurement picture; the arm's shadow on a probed face darkens the touches
        # under it and reads as something on the surface
        self.server.scene.configure_default_lights(enabled=True, cast_shadow=False)
        with self.server.atomic():
            self._build_scenes()
            self._build_robot(urdf)
            self._build_plan_layers()
            self._apply_view()
            self._draw_planes()
        self._build_sequence()
        self._frame_home()
        from viser_3d_viewer.shim import send_javascript  # noqa: PLC0415

        send_javascript(self.server, REMEMBER_PANEL_WIDTH_JS % (json.dumps(PANEL_WIDTH_KEY), PANEL_WIDTH_RANGE_PX[0]))
        self.server.on_client_connect(self._on_client_connect)
        self.server.on_client_disconnect(self._forget_tab)
        viewer.on_stop(self._stop_following)

    # ── reading ───────────────────────────────────────────────────────────────────────────────────────────────────

    @property
    def url(self) -> str:
        return self.viewer.url

    def state(self) -> dict[str, Any]:
        with self._lock:
            return {"view": self._view, "contacts": len(self._marks), "surfaces": list(self._surfaces),
                    "layers": {name: name in self._roots and self._layers.is_visible(name) for name in LAYERS},
                    "exaggerate": self._factor, "surface": self._picked, "step": self._step,
                    "steps": len(self._steps), "notes": list(self._notes)}

    # ── what a person (or an agent) can do ────────────────────────────────────────────────────────────────────────

    def set_view(self, name: str) -> None:
        if name not in VIEWS:
            raise ValueError(f"view must be one of {VIEWS}, got {name!r}")
        with self.viewer.writing() as open_, self._lock:
            if not open_ or name == self._view:
                return
            self._view = name
            with self.server.atomic():
                self._apply_view()

    def set_exaggeration(self, factor: int) -> None:
        if factor not in EXAGGERATIONS:
            raise ValueError(f"exaggeration must be one of {EXAGGERATIONS}, got {factor!r}")
        with self.viewer.writing() as open_, self._lock:
            if not open_ or factor == self._factor:
                return
            self._factor = int(factor)
            if self._exaggerate.value != f"×{factor}":
                self._exaggerate.value = f"×{factor}"
            with self.server.atomic():
                self._place_scenes()
                self._draw_touches()
                self._draw_planes()
                self._draw_picked()
                self._draw_step()
                self._write_badge()
                self._hide_arm_where_it_misleads()

    def pick_surface(self, surface: str | None, client: Any = None) -> None:
        """Highlight one surface's touches, show its numbers and frame the camera on it (every connected camera,
        or only `client`'s); None goes back to all surfaces and the whole scene."""
        if surface is not None and surface not in self._surfaces:
            raise ValueError(f"no touched surface {surface!r}; the result has {self._surfaces}")
        with self.viewer.writing() as open_, self._lock:
            if not open_:
                return
            changed = surface != self._picked
            self._picked = surface
            option = self._surface_options[surface]
            if self._surface.value != option:
                self._surface.value = option
            if changed:
                with self.server.atomic():
                    self._fill_solids()
                    self._draw_touches()
                    self._draw_picked()
                    self._write_surface()
                    self._write_badge()
                    self._hide_arm_where_it_misleads()
            self._frame(surface, client)

    def set_step(self, index: int) -> None:
        """Put the probe sequence on step `index` (clamped): the arm at that touch's joints, the touch highlighted."""
        if self._playback is not None:      # WHY outside the lock: Playback holds its own while it calls _show_step
            self._playback.seek(int(index))

    def set_layer(self, name: str, visible: bool) -> None:
        if name not in LAYERS:
            raise ValueError(f"layer must be one of {LAYERS}, got {name!r}")
        with self.viewer.writing() as open_, self._lock:
            if open_ and name in self._roots:
                self._layers.set_visible(name, bool(visible))

    def set_colours(self, *, scale: str | None = None, colour_map: str | None = None,
                    reverse: bool | None = None) -> None:
        """How touches are coloured: `scale` "shared" (one scale for before and after, the default) or "own" (the
        current view's own range), the `colour_map` (robot_reach's: viridis, magma ...) and whether it is reversed."""
        if scale is not None and scale not in COLOUR_SCALES:
            raise ValueError(f"scale must be one of {COLOUR_SCALES}, got {scale!r}")
        if colour_map is not None and colour_map not in self._colormaps:
            raise ValueError(f"colour_map must be one of {tuple(self._colormaps)}, got {colour_map!r}")
        with self.viewer.writing() as open_, self._lock:
            if not open_:
                return
            self._colour_scale = scale or self._colour_scale
            self._colour_map = colour_map or self._colour_map
            self._reverse = self._reverse if reverse is None else bool(reverse)
            with self.server.atomic():
                self._draw_touches()
                self._write_view()

    def stop(self) -> None:
        self.viewer.stop()

    # ── the panel ─────────────────────────────────────────────────────────────────────────────────────────────────

    def _build_gui(self, robot: bool) -> None:
        gui, result = self.server.gui, self.result
        gui.add_html(summary_html(result, self._rows, self._notes))
        self._view_dropdown = gui.add_dropdown(
            "View", tuple(VIEW_WORDS.values()), initial_value=VIEW_WORDS[self._view],
            hint="Before: the nominal scene, touches against the nominal faces. After: the fitted scene, touches "
                 "against the fitted faces.")
        self._flip = gui.add_button("Flip before / after", color="gray",
                                    hint="One click to the other view and back: the quickest way to see the move")
        self._view_html = gui.add_html("")
        self._exaggerate = gui.add_dropdown(
            "Exaggerate", tuple(f"×{factor}" for factor in EXAGGERATIONS), initial_value="×1",
            hint="Draw every move away from the nominal scene, and every distance stick, this many times its size. "
                 "The numbers stay the true ones.")
        self._badge = gui.add_html("")
        self._surface_options = {None: "All surfaces",
                                 **{row.surface: f"{row.words} ({row.surface})" for row in self._rows}}
        self._surface = gui.add_dropdown(
            "Surface", tuple(self._surface_options.values()), initial_value=self._surface_options[None],
            hint="Pick one to frame it, highlight its touches and read its numbers")
        self._surface_html = gui.add_html(surface_html(None))

        # the layers, in the order a person reads the Show folder; one the result has nothing for gets no box
        self._layers = self.viewer.add_layers(folder="Show", expanded="Show" in self._open)
        have = {"robot": robot, "truth": result.truth is not None}
        self._roots = {name: self._layers.add(name, LAYER_WORDS[name], visible=LAYER_SHOWN[name])
                       for name in LAYERS if have.get(name, True)}
        self._sequence_folder = gui.add_folder("Probe sequence", expand_by_default="Probe sequence" in self._open)
        with self._sequence_folder:
            self._step_html = gui.add_html(step_html(None, 0, 0, None, "", ()), order=10.0)
        with gui.add_folder("All surfaces", expand_by_default="All surfaces" in self._open):
            gui.add_html(table_html(result, self._rows))
        with gui.add_folder("Legend", expand_by_default="Legend" in self._open):
            gui.add_html(legend_html(result, self._ball_radius, self._mark_radius))
            self._scale_dropdown = gui.add_dropdown(
                "Colour scale", ("Same before and after", "This view only"), initial_value="Same before and after",
                hint="One scale for both views shows the change; a view's own scale shows which touch fits worst")
            self._map_dropdown = gui.add_dropdown("Colour map", tuple(self._colormaps), initial_value=self._colour_map)
            self._reverse_checkbox = gui.add_checkbox("Reverse colours", False)
        self.viewer.camera.add_gui(bounds=lambda: (_xyz(self._home_bounds[0]), _xyz(self._home_bounds[1])))

        self._view_dropdown.on_update(_guarded(lambda event: self.set_view(self._view_dropdown.value.lower())))
        self._flip.on_click(_guarded(lambda event: self.set_view(VIEWS[1 - VIEWS.index(self._view)])))
        self._exaggerate.on_update(_guarded(
            lambda event: self.set_exaggeration(int(self._exaggerate.value.removeprefix("×")))))
        self._surface.on_update(_guarded(self._on_surface))
        self._scale_dropdown.on_update(_guarded(lambda event: self.set_colours(
            scale="shared" if self._scale_dropdown.value == "Same before and after" else "own")))
        self._map_dropdown.on_update(_guarded(lambda event: self.set_colours(colour_map=self._map_dropdown.value)))
        self._reverse_checkbox.on_update(_guarded(lambda event: self.set_colours(reverse=self._reverse_checkbox.value)))

    def _on_surface(self, event: Any) -> None:
        surface = next(key for key, option in self._surface_options.items() if option == self._surface.value)
        if surface != self._picked:
            self.pick_surface(surface, getattr(event, "client", None))

    def _on_client_connect(self, client: Any) -> None:
        """A tab connected (viser runs this in its thread pool): give it the panel width this browser last dragged
        to, and from now on keep its camera framed for ITS canvas (`_on_camera`). WHY per tab: the home view is
        framed for a square canvas, and a narrow window (the panel docked beside a 500 px canvas) would open with
        the scene cut off at its sides."""
        try:
            stored = client.local_storage.get_item(PANEL_WIDTH_KEY, timeout=30.0)
            width = float(stored) if stored else math.nan
        except Exception:  # noqa: BLE001  (storage blocked, a value that is no number, a tab that already left)
            width = math.nan
        low, high = PANEL_WIDTH_RANGE_PX
        with self.viewer.writing() as open_:
            if open_ and low <= width <= high:
                client.gui.main_panel.set_width(width)
        # the tab opens on the home view, which is framed for a square canvas: say so, and the tab's first camera
        # report (its real canvas) re-frames it. A tab that opens elsewhere (a pop-out carries its camera in its
        # address) does not match the home view and is left alone.
        home = self.viewer.camera.home_pose
        framing = _Framing(HOME_ASPECT, [])
        framing.sent(HOME_ASPECT, home.position, home.look_at)
        self._framed[client.client_id] = framing
        client.camera.on_update(lambda _camera: self._on_camera(client))
        self._on_camera(client)     # in case the tab reported its camera before the line above

    def _write_view(self) -> None:
        top = self._scale_top()
        stops = self._colormap_rgb(np.linspace(0.0, 1.0, 9), 0.0, 1.0, self._colour_map, self._reverse)
        ramp = ",".join(f"{_rgb(colour)} {100 * at / 8:.0f}%" for at, colour in enumerate(stops))
        self._view_html.content = view_html(self._view, ramp, top, self._colour_scale == "own")
        if self._view_dropdown.value != VIEW_WORDS[self._view]:
            self._view_dropdown.value = VIEW_WORDS[self._view]

    def _write_badge(self) -> None:
        self._badge.content = badge_html(self._factor, "robot" in self._roots)
        words = f"{VIEW_WORDS[self._view]}: {SCENE_WORDS[SCENE_OF_VIEW[self._view]]}"
        if self._factor != 1:
            words += f" · drawn ×{self._factor} exaggerated"
        self._caption.text = words
        self._caption.visible = (self._factor != 1 or self._caption_always) and self._picked is None

    def _write_surface(self) -> None:
        row = next((row for row in self._rows if row.surface == self._picked), None)
        self._surface_html.content = surface_html(row, "robot" in self._roots)

    def _hide_arm_where_it_misleads(self) -> None:
        """The arm is shown only at x1 with no surface picked. WHY: it is drawn at its true joints, so against
        exaggerated faces its tool floats off (or sinks into) the surface it touched, and with a surface framed it
        usually stands between the camera and the face. Its box in Show still turns it on; the choice a person
        made there comes back when the rule lets the arm show again."""
        allowed = self._factor == 1 and self._picked is None
        if "robot" not in self._roots or allowed == self._arm_allowed:
            return
        if not allowed:
            self._arm_shown = self._layers.is_visible("robot")
        self._layers.set_visible("robot", self._arm_shown if allowed else False)
        self._arm_allowed = allowed

    # ── the scenes ────────────────────────────────────────────────────────────────────────────────────────────────

    def _build_scenes(self) -> None:
        scene_api = self.server.scene
        centre = (self._bounds[0] + self._bounds[1]) / 2.0
        for name, scene in self._scenes.items():
            self._drawn[name] = []
            for at, element in enumerate(scene.elements):
                base = f"{self._roots[name]}/{at:02d}_{_node(element.id)}"
                frame = scene_api.add_frame(base, show_axes=False)
                nominal = self._poses["nominal"].get(element.id)
                moved = nominal is None or not np.allclose(nominal, self._poses[name][element.id], rtol=0.0, atol=1e-12)
                edge, fill = {"nominal": (NOMINAL_RGB, NOMINAL_FILL), "truth": (TRUTH_RGB, TRUTH_RGB),
                              "fitted": (FITTED_RGB, FITTED_FILL) if moved else (NOMINAL_RGB, NOMINAL_FILL)}[name]
                fills, edges = [], []
                for shape, (vertices, triangles, is_plane) in enumerate(
                        element_meshes(element, centre, FLOOR_HALF_SPAN * self._span)):
                    fills.append(scene_api.add_mesh_simple(
                        f"{base}/fill_{shape}", vertices.astype(np.float32), triangles.astype(np.uint32),
                        color=fill, opacity=PLANE_OPACITY if is_plane else SOLID_OPACITY,
                        side="double" if is_plane else "front", flat_shading=True))
                    edges.append(outline_segments(vertices, triangles, is_plane))
                self._lines(f"{base}/outline", np.concatenate(edges), edge)
                self._drawn[name].append(_DrawnElement(element.id, frame, tuple(fills), nominal,
                                                       self._poses[name][element.id]))
        # WHY at the corner nearest the home camera, below the scene: a caption over the middle of the scene covers
        # the touches it is about
        low, high = self._bounds
        towards = np.sign(HOME_DIRECTION[:2])
        corner = np.array([(high if towards[0] > 0 else low)[0], (high if towards[1] > 0 else low)[1], low[2]])
        corner[:2] += 0.08 * self._span * towards
        self._caption = scene_api.add_label("/caption", "", position=_xyz(corner), anchor="top-center", visible=False)

    def _place_scenes(self) -> None:
        """Move every drawn element to where the current exaggeration draws it (the nominal scene never moves)."""
        for name in ("fitted", "truth"):
            for drawn in self._drawn.get(name, ()):
                carry = drawn_from_true(drawn.nominal, drawn.moved, self._factor)
                drawn.frame.position, drawn.frame.wxyz = _xyz(carry[:3, 3]), _wxyz(carry[:3, :3])

    def _carry(self, scene_name: str, element_id: str) -> np.ndarray:
        """The drawn-from-true map of one element of one scene at the current exaggeration."""
        moved = self._poses[scene_name].get(element_id)
        if scene_name == "nominal" or moved is None:
            return np.eye(4)
        return drawn_from_true(self._poses["nominal"].get(element_id), moved, self._factor)

    def _apply_view(self) -> None:
        """Before: the nominal scene solid. After: the fitted scene solid and the nominal one as its outline. The
        two layer boxes are set to the view's own (a person may then change them); whichever scene is not the
        view's is drawn as an outline only, so two nearly equal solids never fight for the same pixels."""
        self._layers.set_visible("nominal", True)
        self._layers.set_visible("fitted", self._view == "after")
        self._fill_solids()
        self._place_scenes()
        self._draw_touches()
        self._draw_picked()
        self._draw_step()
        self._write_view()
        self._write_badge()

    def _fill_solids(self) -> None:
        """Solid fills for the view's own scene only, and, while a surface is picked, for its element only: every
        other element is then an outline. WHY: in a cell, faces look at each other (a rail's inside face looks at
        the wall), so the camera on a face's outward side is usually behind another solid."""
        shown = SCENE_OF_VIEW[self._view]
        only = None if self._picked is None else self._picked.partition(":")[0]
        for name, elements in self._drawn.items():
            for drawn in elements:
                for fill in drawn.fills:
                    fill.visible = name == shown and only in (None, drawn.element)

    # ── the touches ───────────────────────────────────────────────────────────────────────────────────────────────

    def _scale_top(self) -> float:
        views = (self._view,) if self._colour_scale == "own" else VIEWS
        return scale_top_m([mark.gap_m[name] for mark in self._marks for name in views])

    def _drawn_marks(self) -> tuple[np.ndarray, np.ndarray]:
        """(rest (N, 3), drawn (N, 3)) of every touch in the current view at the current exaggeration."""
        scene_name = SCENE_OF_VIEW[self._view]
        pairs = [drawn_touch(mark, self._view, self._factor, self._carry(scene_name, mark.element))
                 for mark in self._marks]
        if not pairs:
            return np.zeros((0, 3)), np.zeros((0, 3))
        return np.array([rest for rest, _ in pairs]), np.array([drawn for _, drawn in pairs])

    def _cloud(self, name: str, points: np.ndarray, colours: Any, radius_m: float, shape: str = "circle") -> None:
        """Points drawn as discs of `radius_m`. WHY point_size = the radius: viser 1.1.1 draws a point 2 x point_size
        wide (measured 2026-12-02: point_size 0.2 covered 104 px where 0.2 m spans 52). WHY float32: viser's
        default float16 has ~0.5 mm steps a metre from the origin, and the distances this viewer shows are that size."""
        self.server.scene.add_point_cloud(
            name, np.asarray(points, np.float32).reshape(-1, 3), colours, point_size=radius_m, point_shape=shape,
            point_shading="flat", precision="float32", visible=len(points) > 0)

    def _lines(self, name: str, segments: np.ndarray, colours: Any, thickness: float = 1.5) -> None:
        segments = np.asarray(segments, np.float32).reshape(-1, 2, 3)
        if len(segments) == 0:      # viser refuses an empty line set: keep the node, hidden, so toggles stay valid
            segments, colours, visible = np.zeros((1, 2, 3), np.float32), QUIET_RGB, False
        else:
            visible = True
        self.server.scene.add_line_segments(name, segments, colours, thickness=thickness, thickness_units="screen",
                                            visible=visible)

    def _draw_touches(self) -> None:
        """The touches, their sticks and the approach lines: everything that depends on the view, the exaggeration,
        the picked surface or the colours."""
        root, approach_root = self._roots["contacts"], self._roots["approach"]
        rest, drawn = self._drawn_marks()
        self._drawn_centres = drawn
        gaps = np.array([mark.gap_m[self._view] for mark in self._marks], float)
        colours = self._colormap_rgb(np.abs(gaps), 0.0, self._scale_top(), self._colour_map, self._reverse)
        colours[~np.isfinite(gaps)] = QUIET_RGB       # a touch the fit has no distance for: shown, never coloured
        picked = np.array([self._picked is None or mark.surface == self._picked for mark in self._marks], bool)
        self._cloud(f"{root}/touches", drawn[picked], colours[picked], self._mark_radius)
        self._cloud(f"{root}/feet", rest[picked], colours[picked], FOOT_SIZE * self._mark_radius)
        self._cloud(f"{root}/others", drawn[~picked], QUIET_RGB, 0.55 * self._mark_radius)
        sticks = np.stack([rest[picked], drawn[picked]], axis=1) if picked.any() else np.zeros((0, 2, 3))
        stick_colours = np.repeat(colours[picked][:, None, :], 2, axis=1) if picked.any() else QUIET_RGB
        self._lines(f"{root}/sticks", sticks, stick_colours, thickness=2.5)

        by_name = {mark.name: at for at, mark in enumerate(self._marks)}
        approaches = [(np.asarray(tap.start_xyz_m, float), drawn[by_name[tap.name]])
                      for tap in self.result.plan.taps if tap.name in by_name]
        self._lines(f"{approach_root}/taps", np.array(approaches).reshape(-1, 2, 3), QUIET_RGB)

    def _build_plan_layers(self) -> None:
        """What the plan and the run say that no view or exaggeration changes: probes that made no touch, the path
        between probes, the faces the plan skipped."""
        result, plan = self.result, self.result.plan
        contacts_root, approach_root = self._roots["contacts"], self._roots["approach"]
        path_root, skipped_root = self._roots["path"], self._roots["skipped"]
        taps = {tap.name: tap for tap in plan.taps}

        # probes that made no touch: a mark where the probe started (outside the solid it was aimed at, so it is
        # never buried in it) and the travel that met nothing; both with the touches, because they are problems
        swept = {segment.touch: segment for segment in result.contacts.free if segment.kind == "miss"}
        starts, travels = [], []
        for name in (*result.contacts.missed, *result.contacts.failed):
            tap = taps.get(name)
            if tap is None:
                continue
            start = np.asarray(tap.start_xyz_m, float)
            end = (np.asarray(swept[name].b, float) if name in swept
                   else start + np.asarray(tap.approach, float) * plan.max_travel_m)
            starts.append(start)
            travels.append((start, end))
        self._cloud(f"{contacts_root}/no_touch", np.array(starts).reshape(-1, 3), STATUS_RGB["yellow"],
                    self._mark_radius, shape="diamond")
        self._lines(f"{contacts_root}/no_touch_travel", np.array(travels).reshape(-1, 2, 3), STATUS_RGB["yellow"],
                    thickness=2.5)
        slides = [(np.asarray(swipe.start_xyz_m, float) + plan.probe_radius_m * np.asarray(swipe.normal, float),
                   np.asarray(swipe.end_xyz_m, float) + plan.probe_radius_m * np.asarray(swipe.normal, float))
                  for swipe in plan.swipes]
        self._lines(f"{approach_root}/slides", np.array(slides).reshape(-1, 2, 3), QUIET_RGB)

        # the path: from each probe's lifted top, by the leg's waypoints, to the next probe's lifted top
        lift = plan.standoff_m + plan.probe_radius_m + plan.travel_m

        def tops(name: str) -> tuple[np.ndarray, np.ndarray] | None:
            """(where the leg INTO this probe ends, where the leg out of it begins)."""
            if name in taps:
                tap = taps[name]
                top = np.asarray(tap.start_xyz_m, float) - np.asarray(tap.approach, float) * plan.travel_m
                return top, top
            for swipe in plan.swipes:
                if swipe.name == name:
                    normal = np.asarray(swipe.normal, float)
                    return (np.asarray(swipe.start_xyz_m, float) + normal * lift,
                            np.asarray(swipe.end_xyz_m, float) + normal * lift)
            return None

        clear, blocked = [], []
        for leg in plan.legs:
            start, end = tops(leg.frm), tops(leg.to)
            if end is None:
                continue
            points = [*([start[1]] if start is not None else []), *(np.asarray(via, float) for via in leg.via), end[0]]
            (clear if leg.clear else blocked).extend(zip(points, points[1:], strict=False))
        self._lines(f"{path_root}/clear", np.array(clear).reshape(-1, 2, 3), QUIET_RGB)
        self._lines(f"{path_root}/blocked", np.array(blocked).reshape(-1, 2, 3), STATUS_RGB["red"], thickness=3.0)

        # the faces the plan skipped: their edge on the nominal scene and a number; the reason is beside the same
        # number in the panel (All surfaces). WHY a bare number: three reasons, or even three "skipped n", on one
        # 80 mm post print over each other
        edges = []
        for at, skip in enumerate(plan.skipped):
            patch = surface_patch(result.nominal, skip.element, skip.face)
            if patch is None:
                continue
            loop = patch.outline()
            edges.extend(zip(loop, np.roll(loop, -1, axis=0), strict=True))
            self.server.scene.add_label(f"{skipped_root}/number_{at}", str(at + 1),
                                        position=_xyz(patch.centre + plan.probe_radius_m * patch.normal),
                                        anchor="center-center", font_screen_scale=0.8)
        self._lines(f"{skipped_root}/faces", np.array(edges).reshape(-1, 2, 3), QUIET_RGB, thickness=2.5)

    def _draw_planes(self) -> None:
        """Each probed face's own fitted plane, as a wire patch over the face: every corner of the (slightly grown)
        nominal face moved along the nominal normal onto the fitted plane, that move exaggerated like the rest.
        WHY wires and not a filled patch: at x1 the plane lies within micrometres of the fitted solid's face, and
        two fills that close share pixels at random; lines over a face do not."""
        root = self._roots["planes"]
        for at, row in enumerate(self._rows):
            plane = self.result.fit.planes.get(row.surface)
            element, _, face = row.surface.partition(":")
            patch = surface_patch(self.result.nominal, element, face)
            if plane is None or patch is None or patch.axis is not None:
                continue
            fitted = plane.plane.coef[:3] / np.linalg.norm(plane.plane.coef[:3])
            offset = float(plane.plane.coef[3]) / float(np.linalg.norm(plane.plane.coef[:3]))
            along = float(fitted @ patch.normal)
            if abs(along) < 1e-6:
                continue        # a "fit" at right angles to its face (the fit refused it): no patch over this face
            corners = patch.outline(grow=1.08)
            heights = -(corners @ fitted + offset) / along
            a, b, c, d = corners + (self._factor * heights)[:, None] * patch.normal
            wires = []
            for at_line in np.linspace(0.0, 1.0, PLANE_WIRES + 1):
                wires.append((a + at_line * (d - a), b + at_line * (c - b)))      # across u
                wires.append((a + at_line * (b - a), d + at_line * (c - d)))      # across v
            self._lines(f"{root}/plane_{at}", np.array(wires), STATUS_RGB.get(row.status, QUIET_RGB), thickness=2.0)

    def _draw_picked(self) -> None:
        """The picked surface's edge and name on the view's scene (hidden when none is picked)."""
        root = self._roots["contacts"]
        patch = None
        if self._picked is not None:
            element, _, face = self._picked.partition(":")
            scene_name = SCENE_OF_VIEW[self._view]
            patch = surface_patch(self._scenes[scene_name], element, face)
        if patch is None:
            self._lines(f"{root}/picked", np.zeros((0, 2, 3)), PICKED_RGB)
            self.server.scene.add_label(f"{root}/picked_name", "", visible=False)
            return
        carry = self._carry(scene_name, element)
        loop = np.array([carried(corner, carry) for corner in patch.outline()])
        self._lines(f"{root}/picked", np.stack([loop, np.roll(loop, -1, axis=0)], axis=1), PICKED_RGB, thickness=3.0)
        words = next(row.words for row in self._rows if row.surface == self._picked)
        if self._factor != 1:       # the corner caption may be out of a framed surface's picture: say it here too
            words += f" · drawn ×{self._factor} exaggerated"
        # WHY just past an edge (the highest; for a level face the one farthest from the home camera): at the face's
        # centre the name covers the touches it names
        home = np.asarray(HOME_DIRECTION) / np.linalg.norm(HOME_DIRECTION)
        middles = (loop + np.roll(loop, -1, axis=0)) / 2.0
        edge = max(middles, key=lambda middle: (round(float(middle[2]), 4), -float(home @ middle)))
        outward = edge - loop.mean(axis=0)
        beyond = edge + 3.0 * self._mark_radius * outward / max(float(np.linalg.norm(outward)), 1e-9)
        self.server.scene.add_label(f"{root}/picked_name", words, position=_xyz(beyond), anchor="bottom-center",
                                    font_screen_scale=0.9)

    # ── the camera ────────────────────────────────────────────────────────────────────────────────────────────────

    def _frame_home(self) -> None:
        """Make sure the house viewer's home view is this result's (`view()` builds the viewer with it already).
        WHY only when it differs: viser sends a tab the home view once, as it connects; a home set a second time
        after the viewer was built can lose that race, and the tab opens on the first one (seen 2026-12-02: the
        scene a speck, 4 m away). A viewer handed in with another home gets the right one for later tabs."""
        from viser_3d_viewer.camera import DEFAULT_FOV_Y, fit_pose  # noqa: PLC0415

        low, high = self._home_bounds
        wanted = fit_pose(_xyz(low), _xyz(high), HOME_DIRECTION, DEFAULT_FOV_Y, HOME_ASPECT, HOME_MARGIN)
        home = self.viewer.camera.home_pose
        if not (np.allclose(home.position, wanted.position, atol=1e-6)
                and np.allclose(home.look_at, wanted.look_at, atol=1e-6)):
            self.viewer.camera.fit_home(_xyz(low), _xyz(high), direction=HOME_DIRECTION, margin=HOME_MARGIN,
                                        aspect=HOME_ASPECT)

    def _framing(self, surface: str | None) -> tuple[np.ndarray, np.ndarray, np.ndarray, float]:
        """(low, high, the camera's side, margin) that frames one surface: its face and its touches as drawn, seen
        from its outward side and a little from the home side so it is never edge on; the whole scene for None."""
        home = np.asarray(HOME_DIRECTION) / np.linalg.norm(HOME_DIRECTION)
        if surface is None:
            return (*self._home_bounds, home, HOME_MARGIN)
        element, _, face = surface.partition(":")
        patch = surface_patch(self.result.nominal, element, face)
        own = np.array([centre for centre, mark in zip(self._drawn_centres, self._marks, strict=True)
                        if mark.surface == surface]).reshape(-1, 3)
        low, high = scene_bounds([own] + ([patch.outline()] if patch is not None else []))
        pad = 2.0 * self._mark_radius
        return low - pad, high + pad, home if patch is None else patch.normal + 0.5 * home, 1.6

    def _frame(self, surface: str | None, client: Any = None) -> None:
        """Point the camera of one tab (or of every connected tab) at a surface, or at the whole scene, fitted to
        that tab's own canvas; and remember what was framed, so `_keep_framed` can hold it through a resize.
        A tab that has not reported its camera yet is skipped: its first reports frame it."""
        from viser_3d_viewer.camera import apply_pose, fit_pose  # noqa: PLC0415

        low, high, direction, margin = self._framing(surface)
        for each in [client] if client is not None else list(self.server.get_clients().values()):
            shape = _canvas(each)
            if shape is None:
                continue
            # WHY fit_pose with the shape read HERE, not CameraRig.fit (which reads the tab's shape itself): the
            # shape remembered must be the one the pose was fitted to.
            fov, aspect = shape
            pose = fit_pose(_xyz(low), _xyz(high), _xyz(direction), fov, aspect, margin)
            apply_pose(each, pose)
            framing = self._framed.setdefault(each.client_id, _Framing(aspect, []))
            framing.sent(aspect, pose.position, pose.look_at)
            framing.settled = True      # an explicit framing (a pick, the first fit) is where the tab now belongs

    def _on_camera(self, client: Any) -> None:
        """A tab's camera changed (viser calls this for every report, many a second during a drag or a resize):
        look again once the reports go quiet. WHY wait: while a page lays out or a panel is dragged the canvas
        passes through shapes that mean nothing; only the shape it comes to rest at is worth a camera move."""
        framing = self._framed.get(client.client_id)
        if framing is None or self.viewer.stopped:
            return
        if framing.timer is not None:
            framing.timer.cancel()
        framing.timer = threading.Timer(FRAME_QUIET_S, self._keep_framed, args=(client,))
        framing.timer.daemon = True
        framing.timer.start()

    def _keep_framed(self, client: Any) -> None:
        """Keep one tab framed for its canvas. If the camera is where this viewer put it and the canvas has a new
        shape (the window or the panel was resized), or the tab is still on an older pose than the last one sent,
        frame again. Once the person has moved the camera it is theirs, and a resize leaves it alone."""
        with self.viewer.writing() as open_, self._lock:
            framing, shape = self._framed.get(client.client_id), _canvas(client)
            if not open_ or framing is None or shape is None:
                return
            position, look_at = np.asarray(client.camera.position, float), np.asarray(client.camera.look_at, float)
            if not framing.ours(position, look_at):
                if framing.settled:
                    self._framed.pop(client.client_id, None)
                return
            framing.settled = True
            reshaped = abs(shape[1] - framing.aspect) > 0.02 * framing.aspect
            stale = not framing.ours(position, look_at, newest=True)
            if reshaped:
                framing.resent = 0
            elif stale and framing.resent < framing.RESENDS:
                framing.resent += 1
            else:
                return
            self._frame(self._picked, client)

    def _forget_tab(self, client: Any) -> None:
        framing = self._framed.pop(client.client_id, None)
        if framing is not None and framing.timer is not None:
            framing.timer.cancel()

    def _stop_following(self) -> None:
        """The viewer is stopping: no tab's camera is followed any more (pending looks are cancelled)."""
        framed, self._framed = self._framed, {}
        for framing in framed.values():
            if framing.timer is not None:
                framing.timer.cancel()

    # ── the arm and the probe sequence ────────────────────────────────────────────────────────────────────────────

    def _load_urdf(self) -> Any:
        """result.robot's URDF, loaded with its meshes (yourdfpy) and checked against the RobotView, or None with
        the reason in notes. WHY a note and not an error: the touches, the scenes and the fit are the
        result; the arm is context, and a result saved on another machine must still open here."""
        view_of = self.result.robot
        if view_of is None:
            return None
        try:
            if not Path(view_of.urdf).is_file():
                raise FileNotFoundError(f"its URDF is not on this machine ({view_of.urdf})")
            try:
                import yourdfpy  # noqa: PLC0415
                from robot_reach.urdf import resolve_mesh  # noqa: PLC0415
            except ImportError as error:
                raise ImportError(f"the URDF loader is not installed here ({error}); tools/probe-surfaces has "
                                  "it") from error
            folder = Path(view_of.urdf).parent

            # WHY robot_reach's resolver and not viser_3d_viewer.joints.load_urdf: that one looks for meshes beside
            # the URDF only; the gallery URDFs name theirs package://<pkg>/... and keep them under assets/, the
            # layout resolve_mesh knows (and the one the planner's copy of this arm was built from)
            def mesh_file(fname: str) -> str:
                return str(resolve_mesh(fname, folder) or fname)

            urdf = yourdfpy.URDF.load(view_of.urdf, build_scene_graph=True, load_meshes=True,
                                      filename_handler=mesh_file)
            unknown = sorted(set(view_of.joint_names) - set(urdf.actuated_joint_names))
            if unknown:
                raise ValueError(f"its URDF has no joint named {', '.join(unknown)}")
            if view_of.tool_link not in urdf.link_map:
                raise ValueError(f"its URDF has no link named {view_of.tool_link!r}")
        except Exception as error:  # noqa: BLE001  (whatever a URDF parser raises: say it, then view without the arm)
            self._notes.append(f"The arm is not drawn: {error}")
            return None
        return urdf

    def _build_robot(self, urdf: Any) -> None:
        """The arm as the URDF's own meshes (viser_3d_viewer.UrdfRobot), standing at its base pose."""
        if urdf is None:
            return
        from viser_3d_viewer import UrdfRobot  # noqa: PLC0415

        robot = UrdfRobot(self.viewer, urdf, root=f"{self._roots['robot']}/arm", show_joint_axes=False)
        base = self.result.robot.base_pose.to_matrix()
        robot.root_frame.position, robot.root_frame.wxyz = _xyz(base[:3, 3]), _wxyz(base[:3, :3])
        self._robot = robot

    def _build_sequence(self) -> None:
        """The probe ball, the ring round the current touch, and the step slider with play (viser_3d_viewer's
        Playback: frame = step)."""
        scene_api = self.server.scene
        # WHY the ball hangs under the Robot layer when there is an arm (it is the arm's tool), else under the
        # touches: hiding the arm must not leave its ball behind, and a result without an arm still shows the ball
        probe_root = self._roots["robot" if self._robot is not None else "contacts"]
        self._probe_ball = scene_api.add_icosphere(f"{probe_root}/probe_ball", radius=self._ball_radius,
                                                   color=PROBE_RGB, visible=False)
        self._ring = scene_api.add_icosphere(f"{self._roots['contacts']}/current", radius=1.7 * self._mark_radius,
                                             color=PICKED_RGB, wireframe=True, subdivisions=1, visible=False)
        # WHY a label as well as the ring: a label is drawn over everything, so the current touch is findable even
        # when the arm's wrist is in front of it
        self._step_label = scene_api.add_label(f"{self._roots['contacts']}/current_name", "", anchor="bottom-left",
                                               font_screen_scale=0.8, visible=False)
        if not self._steps:
            return
        from viser_3d_viewer import Playback  # noqa: PLC0415

        with self._sequence_folder:
            self._playback = Playback(self.viewer, len(self._steps), fps=STEPS_PER_SECOND, on_frame=self._show_step,
                                      label="Probe step", loop=True, speeds=(0.5, 1.0, 2.0, 4.0), order=0.0)

    def _show_step(self, index: int) -> None:
        with self._lock:
            self._step = int(index)
            self._draw_step()

    def _draw_step(self) -> None:
        """The arm at the current step's joints, the probe ball at its tool, the ring on the touch as drawn."""
        if not self._steps or self._ring is None:
            return
        step = self._steps[self._step]
        mark = None if step.mark is None else self._marks[step.mark]
        note = ""
        ball = None if mark is None else mark.centre
        if self._robot is not None:
            view_of = self.result.robot
            posed = step.joints is not None and len(step.joints) == len(view_of.joint_names)
            self._robot.root_frame.visible = posed
            if posed:
                asked = dict(zip(view_of.joint_names, step.joints, strict=True))
                applied = self._robot.set_cfg(asked)
                clamped = [name for name, value in zip(self._robot.joint_names, applied, strict=True)
                           if name in asked and abs(value - asked[name]) > 1e-9]
                if clamped:     # UrdfRobot clamps to the URDF's limits: never let that pass as the recorded pose
                    note = f"drawn at the URDF's joint limit, not the recorded angle: {', '.join(clamped)}"
                # the ball hangs under the layer's root, not the arm's moving frame: place it in the scene frame
                tool = view_of.base_pose.to_matrix() @ self._robot.link_transform(view_of.tool_link)
                ball = carried(np.asarray(view_of.probe_offset_xyz_m, float), tool)
        self._probe_ball.visible = ball is not None
        if ball is not None:
            self._probe_ball.position = _xyz(ball)
        self._ring.visible = self._step_label.visible = mark is not None
        if mark is not None:
            self._ring.position = self._step_label.position = _xyz(self._drawn_centres[step.mark])
            self._step_label.text = f"step {self._step + 1} of {len(self._steps)}"
        words = surface_words(self.result.nominal, step.surface)
        joint_names = self.result.contacts.joint_names or self.result.plan.joint_names
        self._step_html.content = step_html(step, self._step, len(self._steps), mark, words, joint_names, note)


def _colour_maps() -> tuple[Mapping[str, Any], Callable[..., np.ndarray]]:
    """robot_reach's colour maps (matplotlib's perceptually uniform sequential maps as plain tables) and its
    values -> RGB function. WHY robot_reach's and not a copy: Zach picked them there (2026-11-23: "I like you can
    choose between viridis or magma ... start it with defaults but give people the option to just change"), and a
    second table would drift."""
    try:
        from robot_reach.codes import COLORMAPS, colormap_rgb  # noqa: PLC0415
    except ImportError as error:
        raise ImportError("the probe viewer colours touches with robot_reach's colour maps (robot_reach.codes): put "
                          "robot_reach on the path (tools/probe-surfaces does)") from error
    return COLORMAPS, colormap_rgb


# ══ the front doors ═════════════════════════════════════════════════════════════════════════════════════════════════


def _house_viewer(result: ProbeSurfacesResult, port: int, host: str) -> Any:
    """The house viewer this result is drawn in: a loopback port, light / dark per tab, the panel docked right, and
    the home view already on the result's scene (WHY at construction: see ProbeViewer._frame_home)."""
    from viser_3d_viewer import Viewer, ViewerConfig  # noqa: PLC0415
    from viser_3d_viewer.camera import DEFAULT_FOV_Y, fit_pose  # noqa: PLC0415

    low, high = home_extent(result)
    home = fit_pose(_xyz(low), _xyz(high), HOME_DIRECTION, DEFAULT_FOV_Y, HOME_ASPECT, HOME_MARGIN)
    title = "Probe surfaces" + (f" · {result.name}" if result.name else "")
    # WHY dark_mode="auto": each tab follows its reader's light / dark scheme (Zach, 2026-11-30). WHY no grid: the
    # house grid is the z = 0 plane, which in a cell is the arm's base height and cuts through the picture.
    viewer = Viewer(ViewerConfig(host=host, port=port, title=title, dark_mode="auto", grid=False,
                                 control_width="large", home_direction=HOME_DIRECTION,
                                 home_target=_xyz(home.look_at), home_distance=float(home.distance)))
    viewer.server.gui.main_panel.set_width(PANEL_WIDTH_PX)
    return viewer


def view(result: ProbeSurfacesResult, *, port: int = 0, host: str = "127.0.0.1",
         open_folders: Sequence[str] = ()) -> ProbeViewer:
    """Open the viewer on `result`; returns at once with the running ProbeViewer (`.url`, `.state()`,
    `.set_view(name)`, `.stop()`, `.viewer.url`). `port` 0 picks a free port. `open_folders`: which of FOLDERS start
    open (all start closed: calm first). Never opens a browser or fronts a window: the caller is handed the URL."""
    viewer = _house_viewer(result, port, host)
    try:
        return ProbeViewer(viewer, result, open_folders=open_folders)
    except BaseException:
        viewer.stop()
        raise


def save_html(result: ProbeSurfacesResult, path: str | os.PathLike[str], *, exaggerate: int = 1,
              seconds_per_view: float = 2.5) -> Path:
    """Write ONE self-contained page (viser's scene serializer: the client and the scene inside the file, no server)
    that shows Before for `seconds_per_view`, then After, on the page's own timeline, so a report can embed it. The
    scene carries a caption naming the view (and the exaggeration, when `exaggerate` is not 1), because an offline
    page has no panel to say it. Returns the path written. A private server is started on a free loopback port
    for the time it takes to draw the scene, and stopped before this returns."""
    if exaggerate not in EXAGGERATIONS:
        raise ValueError(f"exaggerate must be one of {EXAGGERATIONS}, got {exaggerate!r}")
    from viser_3d_viewer import follow_scheme_html  # noqa: PLC0415

    viewer = _house_viewer(result, 0, "127.0.0.1")
    try:
        handle = ProbeViewer(viewer, result, caption=True)
        handle.set_exaggeration(exaggerate)
        handle.set_view("before")
        # the timeline trick (grasp_bench export_html): the serializer records what is drawn now, then every change
        serializer = viewer.server.get_scene_serializer()
        serializer.insert_sleep(float(seconds_per_view))
        handle.set_view("after")
        serializer.insert_sleep(float(seconds_per_view))
        # WHY follow_scheme_html: the offline page follows each reader's light / dark scheme like the live one;
        # dark_mode= only decides the first paint
        page = follow_scheme_html(serializer.as_html(dark_mode=True))
    finally:
        viewer.stop()
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    scratch = path.with_name(f".{path.name}.tmp")
    scratch.write_text(page, encoding="utf-8")
    os.replace(scratch, path)
    return path


def main(argv: list[str] | None = None) -> int:
    """`python -m sim2real.probe view <folder> [--port 0] [--host 127.0.0.1]`: load the saved result in <folder>,
    open the viewer, print exactly one line `READY http://127.0.0.1:<port>/` (flushed), and serve until SIGINT or
    SIGTERM. `argv` is the command line after `python -m sim2real.probe` (so it starts with "view"); parsed with
    sim2real.probe.__main__.parser(). $SIM2REAL_PROBE_VIEW_OPEN names folders that start open, comma separated
    ("Probe sequence,Legend"). Returns the exit code (0 after a clean stop, 2 when there is nothing to show)."""
    from .__main__ import parser  # noqa: PLC0415

    args = parser().parse_args(sys.argv[1:] if argv is None else list(argv))
    if args.command != "view":
        raise SystemExit(f"sim2real.probe.viewer.main runs the `view` command, got {args.command!r}")
    # WHY an environment variable and not a flag: the command line is sim2real.probe.__main__'s, and it is fixed.
    # A scripted review (which cannot click a folder open) and a person who lives in one folder both use it.
    open_folders = tuple(name.strip() for name in os.environ.get(OPEN_FOLDERS_ENV, "").split(",") if name.strip())
    unknown = sorted(set(open_folders) - set(FOLDERS))
    if unknown:
        print(f"probe view: ${OPEN_FOLDERS_ENV} names {unknown}; the folders are {', '.join(FOLDERS)}",
              file=sys.stderr, flush=True)
        return 2
    try:
        result = ProbeSurfacesResult.load(args.folder)
    except (OSError, ValueError, KeyError) as error:
        print(f"probe view: cannot read a saved result at {args.folder}: {error}", file=sys.stderr, flush=True)
        return 2
    handle = view(result, port=args.port, host=args.host, open_folders=open_folders)
    handle.viewer.print_ready()
    handle.viewer.serve_forever()
    return 0
