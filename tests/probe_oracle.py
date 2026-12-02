"""The probe_surfaces acceptance tests' own geometry: where a named box face is, and where a ball touching it sits.

ACCEPTANCE ORACLE (frozen 2026-12-02 with the tests that use it; implementers never edit this file). It is
independent of the code under test on purpose: it reads only an element's pose and its primitive's dimensions out of
a robot_msgs CollisionScene and does its own arithmetic. It imports nothing from sim2real or robot_skills, so no gate
can pass by agreeing with itself.

    face = box_face(scene, "belt", "p0:+z")      # centre, outward normal, in-plane axes u / v, half extents
    face.point(0.05, -0.02)                      # a point of the face, 50 mm along u and -20 mm along v
    contact_record(face, 0.05, -0.02, radius_m=0.010, name="belt/p0:+z/0")     # the ball's centre there, as a record
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

import numpy as np

from robot_msgs.geometry import Pose
from robot_msgs.manipulation.collision_scene import CollisionElement, CollisionScene
from robot_msgs.shape import SolidPrimitive

# a face's in-plane axes (u, v) by the axis its normal runs along: the primitive's own axes, in cyclic order.
# Written out here, not imported: this is the definition the code under test is held to.
IN_PLANE = {"x": ("y", "z"), "y": ("z", "x"), "z": ("x", "y")}
BOX_FACES = ("+x", "-x", "+y", "-y", "+z", "-z")


@dataclass(frozen=True)
class Face:
    """One planar face in the scene frame: its centre, OUTWARD unit normal, in-plane unit axes and half extents."""

    element: str
    face: str                 # "p<i>:<face>"
    centre: np.ndarray
    normal: np.ndarray
    u: np.ndarray
    v: np.ndarray
    half_u: float
    half_v: float

    @property
    def surface(self) -> str:
        return f"{self.element}:{self.face}"

    def point(self, along_u: float, along_v: float) -> np.ndarray:
        """The face's point `along_u`, `along_v` metres from its centre."""
        return self.centre + along_u * self.u + along_v * self.v

    def height(self, xyz) -> float:
        """Signed distance of a point from the face's plane, positive outside the solid."""
        return float((np.asarray(xyz, float) - self.centre) @ self.normal)

    def along_normal_to(self, other: Face, xyz) -> float:
        """From `xyz` projected onto THIS face's plane, how far along this face's normal to `other`'s plane."""
        on_plane = np.asarray(xyz, float) - self.height(xyz) * self.normal
        return float(((other.centre - on_plane) @ other.normal) / (self.normal @ other.normal))


def box_face(scene: CollisionScene, element_id: str, face: str) -> Face:
    """Face `p<i>:<sign><axis>` of box (or cylinder cap `p<i>:+z` / `-z`) primitive i of an element, from the
    element's pose, the primitive's pose inside it and its dimensions."""
    element = scene.element(element_id)
    index_text, _, name = face.partition(":")
    index = int(index_text[1:])
    shape = element.primitives[index]
    frame = element.pose.to_matrix() @ element.primitive_poses[index].to_matrix()
    dims = np.asarray(shape.dimensions, float)
    sign = 1.0 if name[0] == "+" else -1.0
    axis = "xyz".index(name[1])
    u_axis, v_axis = ("xyz".index(letter) for letter in IN_PLANE[name[1]])
    if shape.type == SolidPrimitive.BOX:
        half = dims / 2
    elif shape.type == SolidPrimitive.CYLINDER and axis == 2:
        half = np.array([dims[1], dims[1], dims[0] / 2])       # (height, radius): a cap's reach is the radius
    else:
        raise ValueError(f"{element_id}:{face} is not a planar face this oracle knows")
    normal = sign * frame[:3, axis]
    return Face(element_id, face, frame[:3, 3] + normal * half[axis], normal, frame[:3, u_axis], frame[:3, v_axis],
                float(half[u_axis]), float(half[v_axis]))


def rodrigues(rotation_vector) -> np.ndarray:
    """The rotation matrix of a rotation vector (axis × angle, rad)."""
    w = np.asarray(rotation_vector, float)
    angle = float(np.linalg.norm(w))
    if angle < 1e-15:
        return np.eye(3)
    k = w / angle
    K = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
    return np.eye(3) + math.sin(angle) * K + (1.0 - math.cos(angle)) * (K @ K)


def rigidly_moved(pose: Pose, shift_m, rotation_vector, origin_xyz_m) -> Pose:
    """`pose` after a rigid motion in the scene frame: turned by `rotation_vector` (rad) about `origin_xyz_m`, then
    shifted by `shift_m`."""
    matrix = pose.to_matrix()
    turn = rodrigues(rotation_vector)
    origin = np.asarray(origin_xyz_m, float)
    out = np.eye(4)
    out[:3, :3] = turn @ matrix[:3, :3]
    out[:3, 3] = origin + turn @ (matrix[:3, 3] - origin) + np.asarray(shift_m, float)
    return Pose.from_matrix(out)


def moved_scene(scene: CollisionScene, element_ids, shift_m, rotation_vector, origin_xyz_m) -> CollisionScene:
    """A new scene with `element_ids` moved together as one rigid body; the rest untouched."""
    moved = [scene.element(element_id).moved(rigidly_moved(scene.element(element_id).pose, shift_m, rotation_vector,
                                                           origin_xyz_m)) for element_id in element_ids]
    return scene.with_elements(moved)


def tilted_face(face: Face, offset_m: float, tilt_about_u_rad: float, tilt_about_v_rad: float) -> Face:
    """The TRUE face of a plane test: `face` turned about its own centre (about u, about v) and then moved
    `offset_m` along the NOMINAL normal. So against `face` its offset at the centre is exactly `offset_m` and its
    tilt is the size of the two angles together."""
    turn = rodrigues(tilt_about_u_rad * face.u + tilt_about_v_rad * face.v)
    return Face(face.element, face.face, face.centre + offset_m * face.normal, turn @ face.normal, turn @ face.u,
                turn @ face.v, face.half_u, face.half_v)


def contact_record(face: Face, along_u: float, along_v: float, *, radius_m: float, name: str, noise_m: float = 0.0,
                   how: str = "tap") -> dict[str, Any]:
    """The contact a ball of `radius_m` makes at a point of `face`: its CENTRE is one radius off the face along the
    face's own normal (plus `noise_m` along that normal), as a for_fit() record on that face."""
    centre = face.point(along_u, along_v) + (radius_m + noise_m) * face.normal
    return {"touch": name, "surface": face.surface, "element": face.element, "face": face.face, "how": how,
            "center_xyz_m": [float(v) for v in centre], "approach": [0.0 - float(v) for v in face.normal],
            "probe_radius_m": radius_m, "sigma_m": None}


def contacts_on(face: Face, spots, *, radius_m: float, rng: np.random.Generator | None = None,
                noise_m: float = 0.0, prefix: str | None = None) -> list[dict[str, Any]]:
    """One contact per (along_u, along_v) spot of `face`, named "<element>/<face>/<i>"; seeded noise when asked."""
    prefix = f"{face.element}/{face.face}" if prefix is None else prefix
    return [contact_record(face, a, b, radius_m=radius_m, name=f"{prefix}/{i}",
                           noise_m=float(rng.standard_normal()) * noise_m if rng is not None and noise_m else 0.0)
            for i, (a, b) in enumerate(spots)]


def grid(half_u: float, half_v: float, rows: int, cols: int) -> list[tuple[float, float]]:
    """rows x cols spots spread evenly over [-half_u, half_u] x [-half_v, half_v] (a single row / column sits at 0)."""
    us = np.linspace(-half_u, half_u, cols) if cols > 1 else np.zeros(1)
    vs = np.linspace(-half_v, half_v, rows) if rows > 1 else np.zeros(1)
    return [(float(a), float(b)) for b in vs for a in us]


def angle_deg(first, second) -> float:
    """The angle between two directions, degrees."""
    first, second = np.asarray(first, float), np.asarray(second, float)
    cosine = float(first @ second) / (float(np.linalg.norm(first)) * float(np.linalg.norm(second)))
    return math.degrees(math.acos(max(-1.0, min(1.0, cosine))))


def pose_error(fitted: Pose, true: Pose) -> tuple[float, float]:
    """(distance between the two origins in m, angle between the two orientations in degrees)."""
    a, b = fitted.to_matrix(), true.to_matrix()
    turn = a[:3, :3] @ b[:3, :3].T
    cosine = max(-1.0, min(1.0, (float(np.trace(turn)) - 1.0) / 2.0))
    return float(np.linalg.norm(a[:3, 3] - b[:3, 3])), math.degrees(math.acos(cosine))


def box_element(element_id: str, size_xyz_m, pose: Pose) -> CollisionElement:
    return CollisionElement(id=element_id, source="scene", pose=pose, primitives=(SolidPrimitive.box(*size_xyz_m),),
                            primitive_poses=(Pose(),))
