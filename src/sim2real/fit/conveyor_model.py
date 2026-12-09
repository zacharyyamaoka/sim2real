"""Raw points -> a fitted conveyor belt model: the belt surface and both side rails, one model for every calibration source.

    nominal = ConveyorNominal(ref_xyz_m=(0.40, 0.0, -0.150))            # the CAD belt: top centre, travel yaw, rails as drawn
    fit = fit_conveyor(points, nominal, labels=None, sigma_m=0.5e-3)  # depth: unlabelled cloud, segmented by the model itself
    fit = fit_conveyor(contacts, nominal, labels=surfaces, sigma_m=3e-5)   # touch: belt / rail tops / rail sides, labelled
    board = fit_board_corners(frames, thickness_m=0.003)              # ChArUco: every corner of every jogged frame -> plane
    fit.model.plane()            # robot_msgs.shape.Plane (the belt's tangent plane at the CAD reference)
    fit.model.rails_at(0.40)     # each rail's inner face y and top z at x = 0.40 m
    fit.model.to_urdf()          # the fitted belt + rails as a URDF (boxes; crown and sag stay in the params)
    fit.record("depth", frame="arm_via_hand_eye")   # bam-conveyor-fit/1: the points, their labels and the fitted model

WHY one model for every source (Zach 2026-12-01): "raw measurements you see as points, and then we fit something to it". A depth
cloud fitted with the whole belt + rails model (not a plane on a cropped band) uses the rails too, so it gives the travel
direction and the cross-belt centring; touches on the belt, on the rail tops and on the rail sides fit the same parameters; a
ChArUco board only sees a plane and a jog direction, so it fits the plane and reports the rest as unobserved.

The model (belt coordinates u along travel, v across, positive to the LEFT of travel, w up; the belt frame's origin is the CAD
reference raised by `height_m`, rotated by R = Rz(travel_yaw + yaw) Ry(pitch) Rx(roll)):

    belt top    w = crown (1 - (2 v / belt_width)^2) + sag_cos cos(2 pi u / idler_pitch) + sag_sin sin(2 pi u / idler_pitch)
    left rail   inner face at v = left_face_v (vertical in the belt frame), flat top at w = left_top_w, rail_top_width wide
    right rail  inner face at v = right_face_v (< 0), top at w = right_top_w

Residuals (Huber-weighted, iteratively reweighted, solved with this package's Levenberg-Marquardt):
- a labelled belt point: w - belt(u, v); a rail top: w - top; a rail side: v - face (the probe moved across the belt);
- an unlabelled point (a depth cloud): w - h(u, v), where h is the model's top-most surface with each rail's step softened by a
  logistic of width s. WHY soft: a hard step has no gradient for the face position; s is shrunk 6 -> 3 -> 1.5 -> 0.8 mm
  (continuation), so the face settles to where the cloud's top points end, from any start within a few mm. This is the model
  segmenting the cloud into belt and rails, with no separate segmentation step.

Frames (the part that is easy to get wrong; see docs/conveyor-model-fit.md):
- the fitter works in whatever frame the points are in, and the result carries that frame's name. It never transforms.
- touches are points in the arm's COMMANDED chart: nominal forward kinematics of the joints measured at contact. A model fitted
  there is the belt where the controller must command the fingertip to meet it, which is what a picker needs, and it already
  contains the arm's kinematic error over the patch it was touched in. A Cartesian model from touches is exact only where it
  was touched; the arm's curved error bends a straight rail by ~1.6 mm in that chart (bed level ruler v2).
- depth and ChArUco points are in the camera's frame, or in the arm's frame through a hand-eye estimate. Through the hand-eye
  they are the PHYSICAL belt plus the hand-eye's error, not the commanded chart; the two differ by the arm's error away from
  where the hand-eye was made. A comparison between sources must name both frames (ConveyorFit.frame) and never mix them.

SI inside (m, rad); callers convert to mm and degrees for people. numpy + robot_msgs only (fit/ layer).
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field, replace

import numpy as np
from robot_msgs.shape import Plane

from sim2real.fit.least_squares import levenberg_marquardt

__all__ = ["ConveyorNominal", "ConveyorModel", "ConveyorFit", "BoardFit", "PARAMS", "LABELS", "fit_conveyor",
           "fit_board_corners", "points_from_touch_record", "SCHEMA"]

SCHEMA = "bam-conveyor-fit/1"
PARAMS = ("height_m", "roll_rad", "pitch_rad", "yaw_rad", "crown_m", "sag_cos_m", "sag_sin_m",
          "left_face_v_m", "right_face_v_m", "left_top_w_m", "right_top_w_m")
LABELS = ("belt", "rail_left_top", "rail_right_top", "rail_left_side", "rail_right_side")
_SOFT_EDGES_M = (6e-3, 3e-3, 1.5e-3, 0.8e-3)


def _rot(yaw: float, pitch: float, roll: float) -> np.ndarray:
    cz, sz, cy, sy, cx, sx = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch), math.cos(roll), math.sin(roll)
    return (np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1.0]]) @ np.array([[cy, 0, sy], [0, 1.0, 0], [-sy, 0, cy]])
            @ np.array([[1.0, 0, 0], [0, cx, -sx], [0, sx, cx]]))


@dataclass(frozen=True)
class ConveyorNominal:
    """The belt as drawn (CAD), in the frame the points will be in. Every fitted parameter starts here."""

    ref_xyz_m: tuple                       # the belt top's centre (the reference point every height is read at)
    travel_yaw_rad: float = 0.0            # the travel direction's angle about +z
    belt_width_m: float = 0.40             # the crown's normalising width
    rail_inner_m: float = 0.205            # each rail's inner face, this far either side of the centre line
    rail_top_above_belt_m: float = 0.025
    rail_top_width_m: float = 0.030
    idler_pitch_m: float | None = 0.50     # rollers under the belt (sag period); None: no sag term
    belt_length_m: float = 1.0             # for drawing only (the model is infinite along travel)
    rail_edge_height_m: float = 0.003      # where a side touch meets the face (above the belt)


@dataclass(frozen=True)
class ConveyorModel:
    """The fitted belt + rails. height / roll / pitch / yaw are deltas from the nominal; the rest are absolute, in the belt frame."""

    nominal: ConveyorNominal
    height_m: float = 0.0
    roll_rad: float = 0.0
    pitch_rad: float = 0.0
    yaw_rad: float = 0.0
    crown_m: float = 0.0
    sag_cos_m: float = 0.0
    sag_sin_m: float = 0.0
    left_face_v_m: float | None = None     # None: the nominal (+rail_inner_m)
    right_face_v_m: float | None = None    # None: the nominal (-rail_inner_m)
    left_top_w_m: float | None = None      # None: the nominal (rail_top_above_belt_m)
    right_top_w_m: float | None = None

    def __post_init__(self):
        n = self.nominal
        for name, value in (("left_face_v_m", n.rail_inner_m), ("right_face_v_m", -n.rail_inner_m),
                            ("left_top_w_m", n.rail_top_above_belt_m), ("right_top_w_m", n.rail_top_above_belt_m)):
            if getattr(self, name) is None:
                object.__setattr__(self, name, float(value))

    # ---- parameters as a vector ----
    def vector(self) -> np.ndarray:
        return np.array([float(getattr(self, k)) for k in PARAMS])

    def with_vector(self, x) -> "ConveyorModel":
        return replace(self, **{k: float(v) for k, v in zip(PARAMS, x)})

    # ---- frames ----
    def rotation(self) -> np.ndarray:
        return _rot(self.nominal.travel_yaw_rad + self.yaw_rad, self.pitch_rad, self.roll_rad)

    def origin(self) -> np.ndarray:
        return np.asarray(self.nominal.ref_xyz_m, float) + np.array([0.0, 0.0, self.height_m])

    def pose(self) -> np.ndarray:
        """T_frame_belt (4 x 4): the belt frame (u, v, w) in the points' frame."""
        t = np.eye(4)
        t[:3, :3], t[:3, 3] = self.rotation(), self.origin()
        return t

    def to_uvw(self, points) -> np.ndarray:
        return (np.asarray(points, float) - self.origin()) @ self.rotation()

    def from_uvw(self, uvw) -> np.ndarray:
        return np.asarray(uvw, float) @ self.rotation().T + self.origin()

    def direction(self) -> np.ndarray:
        """The travel direction (unit, in the points' frame)."""
        return self.rotation()[:, 0].copy()

    # ---- surfaces ----
    def belt_w(self, u, v) -> np.ndarray:
        u, v = np.asarray(u, float), np.asarray(v, float)
        w = self.crown_m * (1.0 - (2.0 * v / self.nominal.belt_width_m) ** 2)
        p = self.nominal.idler_pitch_m
        if p:
            a = 2.0 * math.pi * u / p
            w = w + self.sag_cos_m * np.cos(a) + self.sag_sin_m * np.sin(a)
        return w

    def top_w(self, u, v, soft_m: float) -> np.ndarray:
        """The model's top-most surface (belt or a rail's top) at belt (u, v), each step softened over soft_m."""
        b = self.belt_w(u, v)
        s = max(soft_m, 1e-6)
        left = 0.5 * (1.0 + np.tanh((np.asarray(v) - self.left_face_v_m) / (2 * s)))      # logistic, overflow-safe
        right = 0.5 * (1.0 + np.tanh((self.right_face_v_m - np.asarray(v)) / (2 * s)))
        return b + left * (self.left_top_w_m - b) + right * (self.right_top_w_m - b)

    def surface_z(self, x, y) -> np.ndarray:
        """The belt top's height at (x, y) of the points' frame (no rails): fixed point on the shape."""
        x, y = np.asarray(x, float), np.asarray(y, float)
        R, o = self.rotation(), self.origin()
        z = np.full(np.broadcast(x, y).shape, o[2])
        for _ in range(4):
            uvw = self.to_uvw(np.stack(np.broadcast_arrays(x, y, z), -1))
            w = self.belt_w(uvw[..., 0], uvw[..., 1])
            # move along the belt normal to the shape's w, then read z back at the same (x, y) by the plane's slope
            z = z + (w - uvw[..., 2]) / R[2, 2]
        return z

    def plane(self) -> Plane:
        """The belt's tangent plane at the reference point (a robot_msgs Plane in the points' frame, unit normal up)."""
        o = self.origin()
        p = np.array([o[0], o[1], float(self.surface_z(o[0], o[1]))])
        return Plane.from_point_normal(p, self.rotation()[:, 2])

    def rails_at(self, x_m: float) -> dict:
        """Each rail's inner face (y at its edge height) and top centre line (z) where they cross x = x_m, plus the
        travel direction and the width between the faces: the bed level box's rails dict."""
        R, o, n = self.rotation(), self.origin(), self.nominal
        out = {}
        for side, v_face, w_top, sgn in (("left", self.left_face_v_m, self.left_top_w_m, 1.0),
                                         ("right", self.right_face_v_m, self.right_top_w_m, -1.0)):
            def cross(v, w):
                u = (x_m - o[0] - R[0, 1] * v - R[0, 2] * w) / R[0, 0]
                return self.from_uvw([u, v, w])
            face = cross(v_face, self.belt_w(0.0, v_face) + n.rail_edge_height_m)
            top = cross(v_face + sgn * n.rail_top_width_m / 2, w_top)
            out[side] = {"inner_y_m": float(face[1]), "top_z_m": float(top[2])}
        d = self.direction()
        out["direction"] = d.tolist()
        out["width_m"] = float(self.left_face_v_m - self.right_face_v_m)
        return out

    def surface_grid(self, n_u: int = 21, n_v: int = 11, u_range=None) -> np.ndarray:
        """(n_u, n_v, 3) points of the fitted belt top in the points' frame: u along travel over u_range (default the
        nominal length, centred on the reference), v across from the right face to the left face."""
        half = self.nominal.belt_length_m / 2
        u0, u1 = u_range or (-half, half)
        u, v = np.meshgrid(np.linspace(u0, u1, n_u), np.linspace(self.right_face_v_m, self.left_face_v_m, n_v), indexing="ij")
        return self.from_uvw(np.stack([u, v, self.belt_w(u, v)], -1))

    # ---- what other tools read ----
    def params(self) -> dict:
        return {k: float(getattr(self, k)) for k in PARAMS}

    def derived(self) -> dict:
        """The observables people compare: the surface height at the reference (delta from CAD), the tangent tilts, the
        sag amplitude and phase, the rails' centring and width."""
        n = self.nominal
        ref = np.asarray(n.ref_xyz_m, float)
        R = self.rotation()
        normal = R[:, 2]
        c, s = math.cos(n.travel_yaw_rad), math.sin(n.travel_yaw_rad)
        t_dir, left_dir = np.array([c, s, 0.0]), np.array([-s, c, 0.0])
        out = {"height_at_ref_m": float(self.surface_z(ref[0], ref[1]) - ref[2]),
               "tilt_left_rad": float(math.atan2(-(normal @ left_dir), normal[2])),     # + : the left side is higher
               "tilt_along_rad": float(math.atan2(-(normal @ t_dir), normal[2])),       # + : rising downstream
               "yaw_rad": float(self.yaw_rad),
               "crown_m": float(self.crown_m),
               "sag_amplitude_m": float(math.hypot(self.sag_cos_m, self.sag_sin_m)),
               "rail_centre_v_m": float((self.left_face_v_m + self.right_face_v_m) / 2),
               "rail_width_m": float(self.left_face_v_m - self.right_face_v_m),
               "left_top_above_belt_m": float(self.left_top_w_m - self.belt_w(0.0, self.left_face_v_m)),
               "right_top_above_belt_m": float(self.right_top_w_m - self.belt_w(0.0, self.right_face_v_m))}
        return out

    def evidence_quantities(self) -> dict:
        """The six quantities of bam-calibration-evidence/1 (robot_dashboards docs/calibration-evidence.md): deltas from CAD,
        `a` across positive to the RIGHT of travel (this model's v is positive to the left)."""
        d = self.derived()
        n = self.nominal
        return {"height_m": d["height_at_ref_m"], "tilt_across_rad": -d["tilt_left_rad"], "tilt_along_rad": d["tilt_along_rad"],
                "yaw_rad": d["yaw_rad"], "rail_left_m": -(self.left_face_v_m - n.rail_inner_m),
                "rail_right_m": -(self.right_face_v_m + n.rail_inner_m)}

    def to_dict(self) -> dict:
        return {"nominal": asdict(self.nominal), "params": self.params()}

    @classmethod
    def from_dict(cls, d: dict) -> "ConveyorModel":
        nom = dict(d["nominal"])
        nom["ref_xyz_m"] = tuple(nom["ref_xyz_m"])
        return cls(ConveyorNominal(**nom), **d["params"])

    def to_urdf(self, name: str = "conveyor", frame: str = "world", length_m: float | None = None) -> str:
        """The fitted belt and rails as a URDF: a fixed joint from `frame` to the belt frame, a box per part. The crown and the
        sag are not boxes: they stay in the fit's params (a comment names them)."""
        n = self.nominal
        L = length_m or n.belt_length_m
        o, R = self.origin(), self.rotation()
        roll = math.atan2(R[2, 1], R[2, 2])
        pitch = math.asin(-max(-1.0, min(1.0, R[2, 0])))
        yaw = math.atan2(R[1, 0], R[0, 0])
        rail_h = 0.06

        def box(link, xyz, size):
            return (f'  <link name="{name}_{link}"><visual><origin xyz="{xyz[0]:.6f} {xyz[1]:.6f} {xyz[2]:.6f}"/><geometry>'
                    f'<box size="{size[0]:.6f} {size[1]:.6f} {size[2]:.6f}"/></geometry></visual><collision>'
                    f'<origin xyz="{xyz[0]:.6f} {xyz[1]:.6f} {xyz[2]:.6f}"/><geometry><box size="{size[0]:.6f} {size[1]:.6f} '
                    f'{size[2]:.6f}"/></geometry></collision></link>\n'
                    f'  <joint name="{name}_{link}_joint" type="fixed"><parent link="{name}_belt_frame"/>'
                    f'<child link="{name}_{link}"/></joint>\n')

        width = self.left_face_v_m - self.right_face_v_m
        centre = (self.left_face_v_m + self.right_face_v_m) / 2
        tw = n.rail_top_width_m
        out = [f'<?xml version="1.0"?>\n<!-- {SCHEMA}: fitted conveyor; crown {self.crown_m * 1e3:.3f} mm, sag cos/sin '
               f'{self.sag_cos_m * 1e3:.3f}/{self.sag_sin_m * 1e3:.3f} mm over idler pitch {n.idler_pitch_m} m are not drawn -->\n'
               f'<robot name="{name}">\n  <link name="{frame}"/>\n  <link name="{name}_belt_frame"/>\n'
               f'  <joint name="{name}_mount" type="fixed"><parent link="{frame}"/><child link="{name}_belt_frame"/>'
               f'<origin xyz="{o[0]:.6f} {o[1]:.6f} {o[2]:.6f}" rpy="{roll:.8f} {pitch:.8f} {yaw:.8f}"/></joint>\n',
               box("belt", (0.0, centre, -0.005), (L, width, 0.010)),
               box("rail_left", (0.0, self.left_face_v_m + tw / 2, self.left_top_w_m - rail_h / 2), (L, tw, rail_h)),
               box("rail_right", (0.0, self.right_face_v_m - tw / 2, self.right_top_w_m - rail_h / 2), (L, tw, rail_h)),
               "</robot>\n"]
        return "".join(out)


# =====================================================================================================================
# the fit


@dataclass(frozen=True)
class ConveyorFit:
    model: ConveyorModel
    frame: str
    free: tuple                     # the parameters this fit moved (the rest stayed at their start: unobserved)
    sigma: dict                     # 1-sigma of each free parameter from the fit's covariance (residual-scaled)
    points: np.ndarray
    labels: np.ndarray              # per point: a LABELS entry, or for an unlabelled cloud the region the model put it in
    weights: np.ndarray             # the final robust weight per point (0: outside the model's footprint or rejected)
    residual_m: np.ndarray          # per point, m (nan where not used)
    iterations: int
    extra: dict = field(default_factory=dict)

    def per_label(self) -> dict:
        out = {}
        for lab in np.unique(self.labels):
            m = (self.labels == lab) & (self.weights > 0)
            r = self.residual_m[m]
            if len(r):
                out[str(lab)] = {"n": int(m.sum()), "rms_m": float(np.sqrt(np.mean(r ** 2))),
                                 "p95_abs_m": float(np.percentile(np.abs(r), 95))}
        return out

    def observed_quantities(self) -> dict:
        """The evidence quantities this fit actually moved (a rail nobody touched stays out, not reported as a zero delta)."""
        need = {"height_m": "height_m", "tilt_across_rad": "roll_rad", "tilt_along_rad": "pitch_rad", "yaw_rad": "yaw_rad",
                "rail_left_m": "left_face_v_m", "rail_right_m": "right_face_v_m"}
        return {k: v for k, v in self.model.evidence_quantities().items() if need[k] in self.free}

    def record(self, source: str, *, frame: str | None = None, frame_note: str = "", points_file: str | None = None,
               max_inline_points: int = 400, seed: int = 0) -> dict:
        """One bam-conveyor-fit/1 record: the source's points (a file, or a subsample inline), their labels, the fitted model."""
        used = self.weights > 0
        rec = {"schema": SCHEMA, "source": source, "frame": frame or self.frame, "frame_note": frame_note,
               "model": "conveyor", "nominal": asdict(self.model.nominal), "params": self.model.params(),
               "free": list(self.free), "sigma": {k: float(v) for k, v in self.sigma.items()},
               "derived": self.model.derived(), "evidence_quantities": self.observed_quantities(),
               "rails_at_ref": self.model.rails_at(float(self.model.nominal.ref_xyz_m[0])),
               "plane_coef": self.model.plane().coef.tolist(), "per_label": self.per_label(),
               "surface": {"xyz_m": np.round(self.model.surface_grid(), 6).tolist(),
                           "axes": ["u along travel (nominal belt length)", "v across, right face to left face"]},
               "n_points": int(len(self.points)), "n_used": int(used.sum())}
        if points_file:
            rec["points_file"] = points_file
        idx = np.arange(len(self.points))
        if len(idx) > max_inline_points:
            idx = np.sort(np.random.default_rng(seed).choice(idx, max_inline_points, replace=False))
        res = self.residual_m[idx]
        rec["points_sample"] = {"xyz_m": np.round(self.points[idx], 6).tolist(), "label": self.labels[idx].tolist(),
                                "residual_m": [None if not np.isfinite(v) else round(float(v), 7) for v in res],
                                "weight": np.round(self.weights[idx], 4).tolist()}
        rec.update({k: v for k, v in self.extra.items() if k not in rec and k not in DETERMINATION})
        if "condition" in self.extra:
            # WHY not the per-point leverage: a depth cloud's is 100k numbers; the record keeps the judgement, not the evidence
            rec["determination"] = {"condition": float(self.extra["condition"]), "weakest": dict(self.extra["weakest"]),
                                    "sigma_stated": {k: (float(v) if math.isfinite(v) else None)
                                                     for k, v in self.extra["sigma_stated"].items()},
                                    "max_leverage": float(np.nanmax(self.extra["leverage"])) if np.isfinite(self.extra["leverage"]).any() else None}
        return rec


def _default_free(model, uvw, labels, auto) -> list:
    n = model.nominal
    free = ["height_m", "roll_rad", "pitch_rad"]
    belt = (labels == "belt") | auto
    if belt.sum() >= 3:
        span_v = float(np.ptp(uvw[belt, 1]))
        span_u = float(np.ptp(uvw[belt, 0]))
        if span_v > 0.15 and belt.sum() >= 6:
            free.append("crown_m")
        if n.idler_pitch_m and span_u > 0.6 * n.idler_pitch_m and belt.sum() >= 9:
            free += ["sag_cos_m", "sag_sin_m"]
    sides_u = []
    for side in ("left", "right"):
        sel = labels == f"rail_{side}_side"
        if sel.any() or auto.any():
            free.append(f"{side}_face_v_m")
        if sel.any():
            sides_u.append(uvw[sel, 0])
        if (labels == f"rail_{side}_top").any() or auto.any():
            free.append(f"{side}_top_w_m")
    # WHY yaw only with a rail line: the belt's shape alone barely sees it; two side touches on one rail at different u do
    if auto.any() or any(len(u) >= 2 and np.ptp(u) > 0.05 for u in sides_u) or (
            len(sides_u) == 2 and np.ptp(np.concatenate(sides_u)) > 0.05):
        free.append("yaw_rad")
    return [k for k in PARAMS if k in free]


def fit_conveyor(points, nominal: ConveyorNominal, labels=None, *, sigma_m=5e-4, frame: str = "", free=None,
                 initial: ConveyorModel | None = None, huber_k: float = 2.0, soft_edges_m=_SOFT_EDGES_M,
                 crop_margin_m: float = 0.004, max_iterations: int = 60) -> ConveyorFit:
    """Fit the belt + rails model to points (n, 3) in one frame.

    labels: None (an unlabelled cloud: depth), or per point one of LABELS ("auto" / "" for unlabelled points mixed in).
    sigma_m: each point's 1-sigma (scalar or (n,)): weights between points and sources, and the Huber threshold (huber_k sigma).
    free: the parameters to fit (default: the ones these points can see; the rest stay at `initial`, else the nominal).
    Unlabelled points outside the model's footprint (beyond a rail top, or far above / below the belt) are not used."""
    P = np.asarray(points, float).reshape(-1, 3)
    good = np.all(np.isfinite(P), axis=1)
    sig = np.broadcast_to(np.asarray(sigma_m, float), (len(P),)).astype(float)
    lab = np.array(["auto"] * len(P), dtype=object) if labels is None else np.array(
        [("auto" if (l is None or l == "") else str(l)) for l in labels], dtype=object)
    bad = sorted({str(l) for l in lab if l not in LABELS and l != "auto"})
    if bad:
        raise ValueError(f"unknown point labels {bad}; use {LABELS} or None")
    model = initial or ConveyorModel(nominal)
    auto = lab == "auto"
    uvw0 = model.to_uvw(P)
    n = nominal
    # the footprint: unlabelled points between the rails' outer edges, from 30 mm under the belt to 15 mm over the rail tops
    reach = n.rail_inner_m + n.rail_top_width_m - crop_margin_m
    in_fp = (np.abs(uvw0[:, 1]) < reach) & (uvw0[:, 2] > -0.03) & (uvw0[:, 2] < n.rail_top_above_belt_m + 0.015)
    use = good & (~auto | in_fp)
    if use.sum() < 3:
        raise ValueError("fewer than 3 usable points")
    free = list(free) if free is not None else _default_free(model, uvw0[use], lab[use], auto[use])
    idx = np.array([PARAMS.index(k) for k in free])
    P_use, s_use, l_use, a_use = P[use], sig[use], lab[use], auto[use]
    masks = {k: l_use == k for k in LABELS}

    def residual(m: ConveyorModel, soft) -> np.ndarray:
        uvw = m.to_uvw(P_use)
        u, v, w = uvw[:, 0], uvw[:, 1], uvw[:, 2]
        r = np.empty(len(P_use))
        if a_use.any():
            r[a_use] = w[a_use] - m.top_w(u[a_use], v[a_use], soft)
        k = masks["belt"]
        r[k] = w[k] - m.belt_w(u[k], v[k])
        for side in ("left", "right"):
            k = masks[f"rail_{side}_top"]
            r[k] = w[k] - getattr(m, f"{side}_top_w_m")
            k = masks[f"rail_{side}_side"]
            r[k] = v[k] - getattr(m, f"{side}_face_v_m")
        return r

    x = model.vector()
    weights = np.ones(len(P_use))
    softs = list(soft_edges_m) if a_use.any() else [soft_edges_m[-1]]
    iterations, sol = 0, None
    for soft in softs:
        for _ in range(3):                 # IRLS: Huber weights from the last solution
            def res(xf, soft=soft, wt=weights):
                xx = x.copy()
                xx[idx] = xf
                return np.sqrt(wt) * residual(model.with_vector(xx), soft) / s_use
            sol = levenberg_marquardt(res, x[idx], scale=np.full(len(idx), 1e-3), max_iterations=max_iterations)
            iterations += sol.iterations
            x[idx] = sol.x
            r = residual(model.with_vector(x), soft) / s_use
            a = np.abs(r)
            # WHY a robust scale (MAD) and not sigma alone: the model's own error can exceed a point's noise (touches are
            # 30 um apart from a rigid belt by ~0.2 mm of the arm's curved error), and a threshold in noise units would then
            # reject good touches; the scale never goes below the stated sigma
            scale = max(1.0, 1.4826 * float(np.median(a[weights > 0])) if (weights > 0).any() else 1.0)
            k = huber_k * scale
            new = np.where(a <= k, 1.0, k / np.maximum(a, 1e-12))
            new[a > 25 * k] = 0.0           # gross outliers (a floor pixel, a flying pixel at an edge) carry nothing
            if np.max(np.abs(new - weights)) < 1e-3:
                weights = new
                break
            weights = new
    fitted = model.with_vector(x)
    r_final = residual(fitted, softs[-1])
    # 1-sigma from the last LM Jacobian, scaled by the weighted residual's own variance
    J = sol.jacobian
    rr = sol.residual
    dof = max(1, len(rr) - len(idx))
    cov = np.linalg.pinv(J.T @ J) * float(rr @ rr) / dof
    sigma = {k: float(math.sqrt(max(cov[i, i], 0.0))) for i, k in enumerate(free)}
    full_w = np.zeros(len(P))
    full_w[use] = weights
    full_r = np.full(len(P), np.nan)
    full_r[use] = r_final
    out_lab = lab.copy()
    if auto.any():
        uvw = fitted.to_uvw(P)
        region = np.where(uvw[:, 1] > fitted.left_face_v_m, "rail_left_top",
                          np.where(uvw[:, 1] < fitted.right_face_v_m, "rail_right_top", "belt"))
        out_lab[auto] = region[auto]
        out_lab[auto & ~use] = "outside"
    determination = _determination(J, free, use)
    return ConveyorFit(fitted, frame, tuple(free), sigma, P, out_lab.astype(str), full_w, full_r, iterations,
                       {"soft_edge_m": softs[-1], "huber_k": huber_k, **determination})


DETERMINATION = ("condition", "weakest", "leverage", "sigma_stated")


def _determination(J, free, use) -> dict:
    """How well the points determine the free parameters, from the last weighted Jacobian (rows: the used points):

    condition  the smallest over the largest singular value of J with each column scaled to unit length (1: independent
               directions; ~0: some combination of the free parameters moves no residual - the points cannot see it);
    weakest    that least-seen combination, {parameter: weight} for the weights over 0.1 (unit vector);
    leverage   per input point (nan where unused), the hat matrix's diagonal: 1 means the fit passes through that point
               whatever it reads, so an error in it is invisible to the residuals.

    WHY (setup-routines-fixes, robot_skills' power-on sim seed 23, 2026-12-06): belt contacts at 3 stations along travel with
    the sag freed returned tilt along 2.2 deg off at a stated sigma of 0.014 deg; `sigma` comes from a pseudo-inverse, which
    drops the unseen direction instead of reporting it. A caller judges these and refuses."""
    Jn = J / np.maximum(np.linalg.norm(J, axis=0), 1e-300)
    U, s, Vt = np.linalg.svd(Jn, full_matrices=False)
    condition = float(s[-1] / s[0]) if len(s) and s[0] > 0 else 0.0
    weakest = {k: round(float(v), 3) for k, v in zip(free, Vt[-1]) if abs(v) > 0.1} if len(s) else {}
    rank = int(np.sum(s > 1e-9 * (s[0] if len(s) else 1.0)))
    lev = np.sum(U[:, :rank] ** 2, axis=1)
    full = np.full(len(use), np.nan)
    full[use] = lev
    # each parameter's 1-sigma from the points' STATED sigma alone (J is already residual / sigma), through the full inverse:
    # infinite along a direction the points cannot see, where `sigma` (pseudo-inverse, residual-scaled) reports it small
    norms = np.maximum(np.linalg.norm(J, axis=0), 1e-300)
    with np.errstate(divide="ignore"):
        inv_s2 = np.where(s > 1e-12 * (s[0] if len(s) else 1.0), 1.0 / np.maximum(s, 1e-300) ** 2, np.inf)
    weights = Vt.T ** 2
    with np.errstate(invalid="ignore"):
        var = np.sum(np.where(weights > 0.0, weights * inv_s2, 0.0), axis=1) / norms ** 2   # 0 x inf: a direction this one is not in
    stated = {k: float(math.sqrt(v)) if np.isfinite(v) else math.inf for k, v in zip(free, var)}
    return {"condition": condition, "weakest": weakest, "leverage": full, "sigma_stated": stated}


# =====================================================================================================================
# ChArUco: every corner of every frame of a jogged board


@dataclass(frozen=True)
class BoardFit:
    plane: Plane                 # the BELT under the board (the board's top plane lowered by its thickness), unit normal up
    direction: np.ndarray | None  # the jog direction in the plane (unit), None from one placement
    jog_m: float
    footprint_m: np.ndarray      # (4, 3) the rectangle the board covered over the whole jog, on the belt plane
    rms_m: float                 # the corners' perpendicular residual about the board's top plane
    n_corners: int
    n_frames: int
    frame: str = ""
    points: np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))

    def model(self, nominal: ConveyorNominal) -> ConveyorModel:
        """The belt model this board observes: height, both tilts and (with a jog) yaw; rails, crown and sag stay nominal."""
        n = np.asarray(self.plane.coef[:3], float) / np.linalg.norm(self.plane.coef[:3])
        yaw = 0.0
        if self.direction is not None:
            d = self.direction
            yaw = math.atan2(d[1], d[0]) - nominal.travel_yaw_rad
            yaw = (yaw + math.pi) % (2 * math.pi) - math.pi
        psi = nominal.travel_yaw_rad + yaw
        c, s = math.cos(-psi), math.sin(-psi)
        nl = np.array([c * n[0] - s * n[1], s * n[0] + c * n[1], n[2]])
        roll = -math.asin(max(-1.0, min(1.0, nl[1])))
        pitch = math.atan2(nl[0], nl[2])
        ref = np.asarray(nominal.ref_xyz_m, float)
        a, b, cc, d0 = self.plane.coef
        z = -(a * ref[0] + b * ref[1] + d0) / cc
        return ConveyorModel(nominal, height_m=float(z - ref[2]), roll_rad=roll, pitch_rad=pitch, yaw_rad=yaw)

    def surface_grid(self, n_u: int = 11, n_v: int = 6) -> np.ndarray:
        """(n_u, n_v, 3) points of the footprint rectangle on the belt plane: the board's area over the whole jog."""
        a, b, d = self.footprint_m[0], self.footprint_m[1], self.footprint_m[3]
        s, t = np.meshgrid(np.linspace(0, 1, n_u), np.linspace(0, 1, n_v), indexing="ij")
        return a + s[..., None] * (b - a) + t[..., None] * (d - a)

    def record(self, source: str, nominal: ConveyorNominal, *, frame: str | None = None, frame_note: str = "") -> dict:
        m = self.model(nominal)
        free = ["height_m", "roll_rad", "pitch_rad"] + (["yaw_rad"] if self.direction is not None else [])
        return {"schema": SCHEMA, "source": source, "frame": frame or self.frame, "frame_note": frame_note,
                "model": "plane", "nominal": asdict(nominal), "params": m.params(), "free": free,
                "derived": {k: v for k, v in m.derived().items() if k in ("height_at_ref_m", "tilt_left_rad", "tilt_along_rad",
                                                                           "yaw_rad")},
                "evidence_quantities": {k: v for k, v in m.evidence_quantities().items()
                                        if k in ("height_m", "tilt_across_rad", "tilt_along_rad") or
                                        (k == "yaw_rad" and self.direction is not None)},
                "plane_coef": self.plane.coef.tolist(),
                "direction": None if self.direction is None else self.direction.tolist(), "jog_m": self.jog_m,
                "footprint_m": np.round(self.footprint_m, 6).tolist(), "rms_m": self.rms_m,
                "surface": {"xyz_m": np.round(self.surface_grid(), 6).tolist(),
                            "axes": ["along the jog (footprint)", "across (footprint)"]},
                "n_corners": self.n_corners, "n_frames": self.n_frames,
                "points_sample": {"xyz_m": np.round(self.points, 6).tolist(), "label": ["board_corner"] * len(self.points)}}


def fit_board_corners(frames, thickness_m: float, *, frame: str = "", edge_margin_m: float = 0.0,
                      trim_sigma: float = 3.0) -> BoardFit:
    """frames: one entry per detection, {"ids": (n,) corner ids, "xyz": (n, 3) corners on the board's TOP face}, in one frame
    (a jog between frames moves the board along the belt). Every corner of every frame goes into one plane (total least
    squares, one trimmed re-fit); the jog direction is the mean displacement of the corners seen in both the first frame and
    each later one; the footprint is the corners' extent along / across that direction over all frames, grown by
    edge_margin_m (a ChArUco board's outline is one square beyond its inner corners)."""
    pts, ids, which = [], [], []
    for k, f in enumerate(frames):
        xyz = np.asarray(f["xyz"], float).reshape(-1, 3)
        pts.append(xyz)
        ids.append(np.asarray(f.get("ids", np.arange(len(xyz)))).ravel())
        which.append(np.full(len(xyz), k))
    P = np.concatenate(pts)
    if len(P) < 3:
        raise ValueError("fewer than 3 board corners")

    def tls(p):
        c = p.mean(0)
        _, _, vt = np.linalg.svd(p - c, full_matrices=False)
        n = vt[-1] if vt[-1][2] >= 0 else -vt[-1]
        return n, float(n @ c)

    nrm, off = tls(P)
    r = P @ nrm - off
    keep = np.abs(r) <= trim_sigma * max(r.std(), 1e-12)
    if 3 <= keep.sum() < len(P):
        nrm, off = tls(P[keep])
        r = P[keep] @ nrm - off
    rms = float(np.sqrt(np.mean(r ** 2)))
    plane = Plane([*nrm, -(off - thickness_m)])
    direction, jog = None, 0.0
    disp = []
    for k in range(1, len(pts)):
        common, i0, ik = np.intersect1d(ids[0], ids[k], return_indices=True)
        if len(common):
            disp.append((pts[k][ik] - pts[0][i0]).mean(0))
    if disp:
        D = np.array(disp)
        far = D[np.argmax(np.linalg.norm(D, axis=1))]
        d = far - nrm * (far @ nrm)
        if np.linalg.norm(d) > 1e-4:
            # every displacement points the same way along the belt: sum them signed by the farthest
            tot = sum(dd * np.sign(dd @ d) for dd in D)
            tot = tot - nrm * (tot @ nrm)
            direction = tot / np.linalg.norm(tot)
            jog = float(np.max(np.abs(D @ direction)))
    e1 = direction if direction is not None else np.linalg.svd(P - P.mean(0), full_matrices=False)[2][0]
    e1 = e1 - nrm * (e1 @ nrm)
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(nrm, e1)
    c = P.mean(0)
    a, b = (P - c) @ e1, (P - c) @ e2
    lo1, hi1 = a.min() - edge_margin_m, a.max() + edge_margin_m
    lo2, hi2 = b.min() - edge_margin_m, b.max() + edge_margin_m
    belt_c = c - nrm * thickness_m
    fp = np.array([belt_c + e1 * s1 + e2 * s2 for s1, s2 in ((lo1, lo2), (hi1, lo2), (hi1, hi2), (lo1, hi2))])
    return BoardFit(plane, direction, jog, fp, rms, int(len(P)), len(pts), frame, P)


# =====================================================================================================================
# touches


def points_from_touch_record(record: dict, tip_radius_m: float | None = None):
    """(points (n, 3), labels (n,), sigma (n,)) from a bam-touch-record/1: each contact is the nominal fingertip centre
    (forward kinematics of the joints at contact: the arm's COMMANDED chart) moved one tip radius along the approach, i.e.
    the surface point the tip's leading side met. A downward touch is a belt point or a rail's top; a sideways one a rail's
    side."""
    r = float(tip_radius_m if tip_radius_m is not None else record.get("routine", {}).get("probe_tip_radius_m", 0.0))
    pts, labels, sig = [], [], []
    for t in record["touches"]:
        tip = t["tip_nominal_m"]
        tip = np.array([tip["x"], tip["y"], tip["z"]] if isinstance(tip, dict) else tip, float)
        d = np.asarray(t["approach_dir"], float)
        d = d / np.linalg.norm(d)
        pts.append(tip + r * d)
        surface = t["surface"]
        if surface == "belt":
            labels.append("belt")
        else:
            labels.append(f"{surface}_{'top' if abs(d[2]) > 0.5 else 'side'}")
        sig.append(t.get("contact_sigma_m") or 3e-5)
    return np.array(pts), np.array(labels, dtype=object), np.maximum(np.array(sig, float), 1e-5)
