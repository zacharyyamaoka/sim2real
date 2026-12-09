"""sim2real.fit.conveyor_model recovers a HIDDEN belt + rails from each source's raw points (sim ground truth first).

    env -u VIRTUAL_ENV uv run --project /home/bam/sim2real --extra test pytest -q /home/bam/sim2real/tests/test_conveyor_model_fit.py
    env -u VIRTUAL_ENV uv run --project /home/bam/sim2real python /home/bam/sim2real/tests/test_conveyor_model_fit.py   # the table

The generator here is test-local and independent of the fitter's residuals: the depth cloud is RAY-CAST against the truth's hard
geometry (vertical rail faces, flat rail tops, a crowned and sagging belt) from a D435-class camera 0.65 m over the belt, with
D400 stereo noise sigma = subpixel z^2 / (f b) per frame, 1 mm quantisation, 2 % holes and 30 frames averaged; touches are
points ON the truth's surfaces with 30 um noise; the ChArUco board's 24 inner corners sit on the truth's plane, 3 mm up, each
frame's pose disturbed like a PnP solve (0.05 deg, 0.2 mm). The bed level box (bed_level_calibration_agent
tools/belt_model_fit_study.py) repeats this on its ruler's stage worlds (arm DH error, hand-eye residual, force-sensor touches).
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from sim2real.fit.conveyor_model import (ConveyorModel, ConveyorNominal, fit_board_corners, fit_conveyor,
                                         points_from_touch_record)

MM, DEG = 1e-3, math.pi / 180
NOM = ConveyorNominal(ref_xyz_m=(0.40, 0.0, -0.150), travel_yaw_rad=0.0, belt_width_m=0.40, rail_inner_m=0.205,
                      rail_top_above_belt_m=0.025, rail_top_width_m=0.030, idler_pitch_m=0.50)
TRUTH = ConveyorModel(NOM, height_m=3.2 * MM, roll_rad=0.40 * DEG, pitch_rad=-0.30 * DEG, yaw_rad=0.80 * DEG, crown_m=0.8 * MM,
                      sag_cos_m=-0.45 * MM, sag_sin_m=0.30 * MM, left_face_v_m=0.205 + 2.1 * MM, right_face_v_m=-0.205 + 1.4 * MM,
                      left_top_w_m=0.0240, right_top_w_m=0.0265)
FLAT_TRUTH = ConveyorModel(NOM, height_m=-2.4 * MM, roll_rad=-0.35 * DEG, pitch_rad=0.25 * DEG, yaw_rad=-0.6 * DEG)


# ---------------------------------------------------------------------------------------------------------------------
# the generators (test-local)


def look_at(eye, target):
    z = np.asarray(target, float) - np.asarray(eye, float)
    z /= np.linalg.norm(z)
    x = np.array([1.0, 0, 0]) - z * z[0]
    x /= np.linalg.norm(x)
    t = np.eye(4)
    t[:3, 0], t[:3, 1], t[:3, 2], t[:3, 3] = x, np.cross(z, x), z, eye
    return t


def raycast(truth: ConveyorModel, o, dirs):
    """Range t along each ray to the truth's first surface: the crowned, sagging belt between the faces, each rail's vertical
    inner face (belt to top) and flat top, else the floor. Exact per surface, in belt coordinates (no heightfield shortcut: a
    heightfield ray-march puts face pixels at the belt or the top level on the wrong side of the face)."""
    n = truth.nominal
    R = truth.rotation()
    ob = (np.asarray(o, float) - truth.origin()) @ R
    db = dirs @ R
    best = np.full(dirs.shape[:-1], np.inf)
    # the belt: fixed point on w = belt(u, v) along the ray
    t = -ob[2] / db[..., 2]
    for _ in range(6):
        p = ob + db * t[..., None]
        t = (truth.belt_w(p[..., 0], p[..., 1]) - ob[2]) / db[..., 2]
    p = ob + db * t[..., None]
    on = (p[..., 1] < truth.left_face_v_m) & (p[..., 1] > truth.right_face_v_m) & (t > 0)
    best = np.where(on, t, best)
    for face, top, sgn in ((truth.left_face_v_m, truth.left_top_w_m, 1), (truth.right_face_v_m, truth.right_top_w_m, -1)):
        t = (top - ob[2]) / db[..., 2]
        p = ob + db * t[..., None]
        on = (sgn * (p[..., 1] - face) >= 0) & (sgn * (p[..., 1] - face) <= n.rail_top_width_m) & (t > 0)
        best = np.where(on & (t < best), t, best)
        with np.errstate(divide="ignore", invalid="ignore"):
            t = (face - ob[1]) / db[..., 1]
        p = ob + db * t[..., None]
        on = (p[..., 2] <= top) & (p[..., 2] >= truth.belt_w(p[..., 0], face)) & (t > 0) & np.isfinite(t)
        best = np.where(on & (t < best), t, best)
    floor = (-0.95 - o[2]) / dirs[..., 2]
    return np.where(np.isfinite(best), best, floor)


def depth_cloud(truth, frames=30, seed=0, size=(424, 240), hfov_deg=87.0):
    rng = np.random.default_rng(seed)
    w, h = size
    f = (w / 2) / math.tan(hfov_deg * DEG / 2)
    K = np.array([[f, 0, (w - 1) / 2], [0, f, (h - 1) / 2], [0, 0, 1.0]])
    T = look_at((0.40, -0.09, 0.50), (0.40, 0.0, -0.150))
    u, v = np.meshgrid(np.arange(w), np.arange(h))
    dirs = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones_like(u, float)], -1) @ T[:3, :3].T
    zc = raycast(truth, T[:3, 3], dirs)      # dirs have unit optical z, so t is the optical z
    sigma = 0.08 * zc ** 2 / (f * 0.050)
    acc, cnt = np.zeros_like(zc), np.zeros_like(zc)
    for _ in range(frames):
        z = np.round((zc + rng.standard_normal(zc.shape) * sigma) / MM) * MM
        ok = rng.random(zc.shape) >= 0.02
        acc += np.where(ok, z, 0)
        cnt += ok
    zm = acc / np.maximum(cnt, 1)
    pc = np.stack([(u - K[0, 2]) / K[0, 0] * zm, (v - K[1, 2]) / K[1, 1] * zm, zm], -1)[cnt > frames // 3]
    pts = pc @ T[:3, :3].T + T[:3, 3]
    return pts, float(np.median(sigma)) / math.sqrt(frames)


def touch_points(truth, seed=0, noise_m=30e-6):
    rng = np.random.default_rng(seed)
    n = truth.nominal
    pts, labels = [], []
    for x in np.linspace(0.17, 0.63, 4):
        for y in np.linspace(-0.15, 0.15, 4):
            pts.append([x, y, float(truth.surface_z(x, y))])
            labels.append("belt")
    for side, sgn in (("left", 1), ("right", -1)):
        face = getattr(truth, f"{side}_face_v_m")
        top = getattr(truth, f"{side}_top_w_m")
        for x in (0.40, 0.65, 0.15):
            # the face at the side-touch height, where it crosses x (solve u on the face line)
            R, o = truth.rotation(), truth.origin()
            w = float(truth.belt_w(0.0, face)) + n.rail_edge_height_m
            u = (x - o[0] - R[0, 1] * face - R[0, 2] * w) / R[0, 0]
            pts.append(truth.from_uvw([u, face, w]).tolist())
            labels.append(f"rail_{side}_side")
        u = (0.40 - truth.origin()[0]) / truth.rotation()[0, 0]
        pts.append(truth.from_uvw([u, face + sgn * n.rail_top_width_m / 2, top]).tolist())
        labels.append(f"rail_{side}_top")
    pts = np.array(pts) + rng.standard_normal((len(pts), 3)) * noise_m
    return pts, np.array(labels, dtype=object)


def board_frames(truth, seed=0, jog_m=0.20, shots=3, thickness_m=0.003, square_m=0.040):
    """The 6 x 4 inner corners of a 7 x 5 board lying on the (flat) truth, before and after a jog along travel."""
    rng = np.random.default_rng(seed)
    R = truth.rotation()
    ii, jj = np.meshgrid(np.arange(1, 7), np.arange(1, 5))
    local = np.stack([ii.ravel() * square_m - 0.14, jj.ravel() * square_m - 0.10, np.zeros(ii.size)], -1)
    ids = np.arange(len(local))
    frames = []
    for along in (0.0, jog_m):
        centre_xy = np.array([0.30, 0.0]) + R[:2, 0] / np.linalg.norm(R[:2, 0]) * along
        c = np.array([*centre_xy, float(truth.surface_z(*centre_xy))]) + R[:, 2] * thickness_m
        for _ in range(shots):
            dr = rng.standard_normal(3) * 0.05 * DEG
            Rn = R @ np.array([[1, -dr[2], dr[1]], [dr[2], 1, -dr[0]], [-dr[1], dr[0], 1]])
            pts = local @ Rn.T + c + rng.standard_normal(3) * 0.2 * MM
            frames.append({"ids": ids, "xyz": pts})
    return frames


# ---------------------------------------------------------------------------------------------------------------------
# errors per parameter


def errors(fit_model: ConveyorModel, truth: ConveyorModel, which=None) -> dict:
    a, b = fit_model.derived(), truth.derived()
    ra, rb = fit_model.rails_at(0.40), truth.rails_at(0.40)
    yaw = math.degrees(math.atan2(fit_model.direction()[1], fit_model.direction()[0])
                       - math.atan2(truth.direction()[1], truth.direction()[0]))
    out = {"height_at_ref_mm": (a["height_at_ref_m"] - b["height_at_ref_m"]) / MM,
           "tilt_left_deg": math.degrees(a["tilt_left_rad"] - b["tilt_left_rad"]),
           "tilt_along_deg": math.degrees(a["tilt_along_rad"] - b["tilt_along_rad"]),
           "yaw_deg": yaw, "crown_mm": (a["crown_m"] - b["crown_m"]) / MM,
           "sag_amplitude_mm": (a["sag_amplitude_m"] - b["sag_amplitude_m"]) / MM}
    for side in ("left", "right"):
        out[f"{side}_face_y_mm"] = (ra[side]["inner_y_m"] - rb[side]["inner_y_m"]) / MM
        out[f"{side}_top_z_mm"] = (ra[side]["top_z_m"] - rb[side]["top_z_m"]) / MM
    out["width_mm"] = (ra["width_m"] - rb["width_m"]) / MM
    return {k: v for k, v in out.items() if which is None or k in which}


PLANE_KEYS = ("height_at_ref_mm", "tilt_left_deg", "tilt_along_deg", "yaw_deg")


def run_all(seed=0):
    pts, sig = depth_cloud(TRUTH, seed=seed)
    depth = fit_conveyor(pts, NOM, sigma_m=max(sig, 0.3 * MM), frame="camera_true_pose")
    tp, tl = touch_points(TRUTH, seed=seed)
    touch = fit_conveyor(tp, NOM, labels=tl, sigma_m=30e-6, frame="arm_commanded")
    board = fit_board_corners(board_frames(FLAT_TRUTH, seed=seed), thickness_m=0.003, edge_margin_m=0.040)
    return depth, touch, board


@pytest.fixture(scope="module")
def fits():
    return run_all(0)


# ---------------------------------------------------------------------------------------------------------------------
# the gates


def test_depth_cloud_recovers_belt_rails_and_direction(fits):
    depth, _, _ = fits
    e = errors(depth.model, TRUTH)
    assert abs(e["height_at_ref_mm"]) < 0.3, e
    assert abs(e["tilt_left_deg"]) < 0.05 and abs(e["tilt_along_deg"]) < 0.05, e
    assert abs(e["yaw_deg"]) < 0.05, e
    assert abs(e["crown_mm"]) < 0.3 and abs(e["sag_amplitude_mm"]) < 0.3, e
    for side in ("left", "right"):
        assert abs(e[f"{side}_face_y_mm"]) < 0.6, e
        assert abs(e[f"{side}_top_z_mm"]) < 0.3, e
    assert set(depth.free) >= {"yaw_rad", "left_face_v_m", "right_face_v_m", "crown_m"}


def test_depth_beats_a_plane_on_the_belt_band(fits):
    """WHY the model and not a plane: a plane on the central band has no rails (no direction, no centring) and folds the crown
    into its height."""
    depth, _, _ = fits
    pts, _ = depth_cloud(TRUTH, seed=0)
    band = pts[(np.abs(pts[:, 1]) < 0.15) & (np.abs(pts[:, 2] + 0.15) < 0.02) & (pts[:, 0] > 0.15) & (pts[:, 0] < 0.65)]
    plane = fit_conveyor(band, NOM, labels=["belt"] * len(band), sigma_m=0.5 * MM, free=("height_m", "roll_rad", "pitch_rad"))
    e_plane = errors(plane.model, TRUTH)
    e_model = errors(depth.model, TRUTH)
    assert abs(e_model["height_at_ref_mm"]) < abs(e_plane["height_at_ref_mm"])


def test_touch_points_recover_belt_and_rails(fits):
    _, touch, _ = fits
    e = errors(touch.model, TRUTH)
    assert abs(e["height_at_ref_mm"]) < 0.05, e
    assert abs(e["tilt_left_deg"]) < 0.02 and abs(e["tilt_along_deg"]) < 0.02, e
    assert abs(e["yaw_deg"]) < 0.03, e
    for side in ("left", "right"):
        assert abs(e[f"{side}_face_y_mm"]) < 0.06, e
        assert abs(e[f"{side}_top_z_mm"]) < 0.06, e


def test_board_corners_recover_plane_and_direction_not_rails(fits):
    _, _, board = fits
    m = board.model(NOM)
    e = errors(m, FLAT_TRUTH, PLANE_KEYS)
    assert abs(e["height_at_ref_mm"]) < 0.3, e
    assert abs(e["tilt_left_deg"]) < 0.05 and abs(e["tilt_along_deg"]) < 0.05, e
    assert abs(e["yaw_deg"]) < 0.25, e   # 5-seed max 0.16 deg (0.2 mm / 0.05 deg per-frame pose noise over a 0.20 m jog)
    assert board.n_corners == 6 * 24 and board.n_frames == 6
    assert abs(board.jog_m - 0.20) < 1e-3
    # the footprint: the board's outline (7 x 5 squares, 0.28 x 0.20 m) swept over the 0.20 m jog
    side = np.linalg.norm(np.diff(board.footprint_m[[0, 1, 2]], axis=0), axis=1)
    assert np.allclose(sorted(side), [0.20, 0.48], atol=2e-3), side
    rec = board.record("charuco", NOM, frame="arm_via_hand_eye")
    assert "rail_left_m" not in rec["evidence_quantities"] and rec["model"] == "plane"


def test_labels_without_rails_leave_rails_unobserved():
    tp, tl = touch_points(TRUTH)
    belt = tl == "belt"
    fit = fit_conveyor(tp[belt], NOM, labels=tl[belt], sigma_m=30e-6)
    assert not {"yaw_rad", "left_face_v_m", "right_face_v_m"} & set(fit.free)
    assert fit.model.left_face_v_m == NOM.rail_inner_m
    assert set(fit.record("touch")["evidence_quantities"]) == {"height_m", "tilt_across_rad", "tilt_along_rad"}


def test_touch_record_points_are_the_tips_leading_side():
    rec = {"routine": {"probe_tip_radius_m": 0.002},
           "touches": [{"surface": "belt", "approach_dir": [0, 0, -1], "tip_nominal_m": {"x": 0.4, "y": 0.0, "z": -0.148}},
                       {"surface": "rail_left", "approach_dir": [0, 1, 0], "tip_nominal_m": {"x": 0.4, "y": 0.203, "z": -0.147}},
                       {"surface": "rail_right", "approach_dir": [0, 0, -1], "tip_nominal_m": {"x": 0.4, "y": -0.22, "z": -0.123}}]}
    p, lab, _ = points_from_touch_record(rec)
    assert np.allclose(p, [[0.4, 0, -0.150], [0.4, 0.205, -0.147], [0.4, -0.22, -0.125]])
    assert list(lab) == ["belt", "rail_left_side", "rail_right_top"]


def test_record_and_urdf_round_trip(fits):
    depth, _, _ = fits
    rec = depth.record("depth", frame="camera_true_pose")
    assert rec["schema"] == "bam-conveyor-fit/1" and rec["frame"] == "camera_true_pose"
    assert set(rec["per_label"]) >= {"belt", "rail_left_top", "rail_right_top"}
    surf = np.asarray(rec["surface"]["xyz_m"])
    assert surf.shape == (21, 11, 3)
    assert np.allclose(surf[..., 2], depth.model.surface_z(surf[..., 0], surf[..., 1]), atol=1e-6)
    back = ConveyorModel.from_dict({"nominal": rec["nominal"], "params": rec["params"]})
    assert np.allclose(back.vector(), depth.model.vector())
    urdf = depth.model.to_urdf()
    import xml.etree.ElementTree as ET
    root = ET.fromstring(urdf)
    assert {l.get("name") for l in root.iter("link")} >= {"conveyor_belt", "conveyor_rail_left", "conveyor_rail_right"}


def test_fitter_holds_up_to_a_cad_error_at_tolerance():
    """Start 9 mm / 1.4 deg / 2.8 deg / 4.5 mm rails from the truth (near the bed level box's CAD tolerance)."""
    far = ConveyorModel(NOM, height_m=9 * MM, roll_rad=1.4 * DEG, pitch_rad=-1.2 * DEG, yaw_rad=2.8 * DEG,
                        left_face_v_m=0.205 + 4.5 * MM, right_face_v_m=-0.205 - 4.0 * MM, left_top_w_m=0.029, right_top_w_m=0.021)
    pts, sig = depth_cloud(far, seed=3)
    fit = fit_conveyor(pts, NOM, sigma_m=max(sig, 0.3 * MM))
    e = errors(fit.model, far)
    assert abs(e["height_at_ref_mm"]) < 0.3 and abs(e["yaw_deg"]) < 0.05, e
    assert abs(e["left_face_y_mm"]) < 0.6 and abs(e["right_face_y_mm"]) < 0.6, e


if __name__ == "__main__":
    rows = {}
    for seed in range(5):
        d, t, b = run_all(seed)
        for name, e in (("depth", errors(d.model, TRUTH)), ("touch", errors(t.model, TRUTH)),
                        ("charuco", errors(b.model(NOM), FLAT_TRUTH, PLANE_KEYS))):
            for k, v in e.items():
                rows.setdefault(k, {}).setdefault(name, []).append(abs(v))
    print(f"{'parameter':22s} {'depth':>10s} {'touch':>10s} {'charuco':>10s}   (max |error| over 5 seeds)")
    for k, by in rows.items():
        print(f"{k:22s} " + " ".join(f"{max(by[s]):10.4f}" if s in by else f"{'-':>10s}" for s in ("depth", "touch", "charuco")))


# ---- setup-routines-fixes (2026-12-06): a touch set the fit cannot resolve must say so ----
# robot_skills' power-on sim, seed 23: the belt contacts sat at 3 stations along travel (a row of press timeouts), the default
# rule freed the idler sag anyway (span 0.24 m > 0.6 x the pitch, 11 >= 9 contacts), and the fit returned tilt along 2.2 deg off
# with a stated 1-sigma of 0.014 deg: the pseudo-inverse covariance drops the direction the points cannot see. The fit now hands
# back how well its points determine it (extra["condition"], the weakest direction, each point's leverage) so a caller can
# refuse instead of trusting it.

def _belt_rows(truth, stations_u):
    """Belt contacts at the given stations along travel (u), four across each."""
    return np.array([truth.from_uvw([u, v, float(truth.belt_w(u, v))]) for u in stations_u for v in (-0.15, -0.05, 0.05, 0.15)])


def test_three_stations_along_travel_cannot_separate_tilt_along_from_sag():
    span = 0.8 * NOM.idler_pitch_m                    # past the default rule's 0.6 x pitch: sag is freed
    pts = _belt_rows(TRUTH, np.linspace(-span / 2, span / 2, 3))
    fit = fit_conveyor(pts, NOM, labels=["belt"] * len(pts), sigma_m=30e-6)
    assert {"pitch_rad", "sag_cos_m", "sag_sin_m"} <= set(fit.free)
    assert "pitch_rad" in fit.extra["weakest"], fit.extra["weakest"]
    five = _belt_rows(TRUTH, np.linspace(-span / 2, span / 2, 5))
    good = fit_conveyor(five, NOM, labels=["belt"] * len(five), sigma_m=30e-6)
    stated, stated_good = fit.extra["sigma_stated"]["pitch_rad"], good.extra["sigma_stated"]["pitch_rad"]
    print(f"tilt along 1-sigma from the stated 30 um: 3 stations {math.degrees(stated):.4f} deg, 5 stations "
          f"{math.degrees(stated_good):.4f} deg (the pseudo-inverse sigma said {math.degrees(fit.sigma['pitch_rad']):.4f})")
    assert stated > 10 * stated_good
    assert np.nanmax(good.extra["leverage"]) < 0.9


def test_a_lone_contact_that_alone_fixes_the_fit_has_leverage_one():
    span = 0.8 * NOM.idler_pitch_m
    pts = _belt_rows(TRUTH, np.linspace(-span / 2, span / 2, 3))
    lone = TRUTH.from_uvw([0.30, 0.0, float(TRUTH.belt_w(0.30, 0.0))])
    pts = np.vstack([pts, lone])
    fit = fit_conveyor(pts, NOM, labels=["belt"] * len(pts), sigma_m=30e-6)
    lev = fit.extra["leverage"]
    assert len(lev) == len(pts) and lev[-1] > 0.9, lev[-1]


def test_a_parameter_no_point_sees_is_infinitely_uncertain_and_the_rest_stay_finite():
    pts = _belt_rows(TRUTH, np.linspace(-0.2, 0.2, 5))
    fit = fit_conveyor(pts, NOM, labels=["belt"] * len(pts), sigma_m=30e-6,
                       free=("height_m", "roll_rad", "pitch_rad", "left_face_v_m"))
    stated = fit.extra["sigma_stated"]
    assert math.isinf(stated["left_face_v_m"]), stated
    assert all(math.isfinite(stated[k]) for k in ("height_m", "roll_rad", "pitch_rad")), stated


def test_the_record_stays_plain_json_with_the_determination_in_it():
    """The determination rides in fit.extra, and record() copies extra: the per-point leverage must not land in the record (a depth
    cloud's is 100k numbers; json.dumps(default=float) raised on it in robot_skills' FitConveyor, seed 23, 2026-12-06)."""
    import json

    pts = _belt_rows(TRUTH, np.linspace(-0.2, 0.2, 5))
    fit = fit_conveyor(pts, NOM, labels=["belt"] * len(pts), sigma_m=30e-6, free=("height_m", "roll_rad", "pitch_rad", "left_face_v_m"))
    rec = json.loads(json.dumps(fit.record("touch"), default=float, allow_nan=False))
    assert "leverage" not in rec and rec["determination"]["sigma_stated"]["left_face_v_m"] is None
    assert rec["determination"]["condition"] < 1e-6
