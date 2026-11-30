"""tools/link_camera.py on a SYNTHETIC mp4-mode session: a link carrying ArUco tags 8 and 9 turned by a hidden angle, filmed late.

The session is built in the rack recorder's mp4 layout (``cameras/cam_<serial>.mp4`` + ``cam_<serial>.stamps.npz``, no grey-frame npz,
so bam_rack_twin's tag_track.track cannot run on it), with a deployment record of its own (CAN 11, tags 8 and 9, no size, like the rack's):

- the hidden link angle theta(t): two raised-cosine swings, 0 -> -1.2 rad -> 0 (train) and 0 -> +0.8 rad -> 0, faster (held out);
- the encoder q = theta + a motor-minus-link gap the camera must NOT inherit, in two sessions sharing one video:
  "compliance", gap = C * theta_ddot (the load's inertia through a compliant gear, GAP_RAD peak), and
  "backlash", gap = GAP_RAD * tanh(theta_dot / 0.05 rad/s) (flips with the direction of motion);
- both tags on one tilted plate that turns about its own normal (each tag orbits the pivot), rendered 4x supersampled
  (tag_track's synthetic suite's renderer) into an H.264 mp4 (bam_rack_twin.render.write_mp4) at 15 fps, stamped LATENCY_S after
  exposure with +-2 ms of jitter.

Held: on "compliance" the identified latency within 5 ms; on both, the written link angle against theta at the file's own times within
LINK_RMS_TOL_RAD RMS and LINK_MAX_TOL_RAD max on both runs, and far nearer theta than the encoder is ("backlash" with the latency given,
--latency-s, because the stock cross-correlation against the encoder reads a direction-flipping gap as a time shift: pinned here as a
known bias, > 15 ms late); the files read through sim2real.real.link_angle (ingest's rule) on the door's trajectory; --frame-shift-rad moves
every sample by exactly D; a frame-count mismatch is refused with nothing written.

Tolerance (WHY 4 mrad RMS / 12 mrad max): ArUco's refined corners on a rendered tag sit 0.1-0.2 px inside the true ones in a
pose-dependent way, which reads a turn ~0.7 % large (bam_rack_twin tests/test_tag_track.py, measured 2026-10-21), and the mapping is
sign + offset at unit scale by design, so the 0.8 rad held-out swing can carry ~6 mrad at its peak; a 2 ms latency error at the 1.4 rad/s
peak speed adds ~3 mrad; H.264 (crf 18) and the 60 px tags add per-frame noise; the offset absorbs the gap's mean over the train frames
(~0: both gaps are antisymmetric over a rest-to-rest swing). Measured 2026-11-29: 3.0-3.2 mrad RMS, 8.5-9.8 mrad max on every run of both
sessions. The "not the encoder" check (link error < half the encoder's own error against theta: 13-24 mrad RMS) fails a tool that copies
the encoder (mutation-tested 2026-11-29: q_camera replaced by the encoder fails both parametrisations and the ingest check).

Hardware: none. Run (from a fresh terminal; the pinned bam_rack_twin tree's venv, cv2 = opencv 4.11 on PYTHONPATH when the venv lacks it):

    env -u VIRTUAL_ENV OPENBLAS_NUM_THREADS=1 PYTHONPATH=/home/bam/sim2real/src:/home/bam/dataclass_values/src:/home/bam/robot_msgs/src:<cv2 dir> \
        <tree>/src/dev/bam_rack_twin/.venv/bin/python -m pytest -q -p no:cacheprovider /home/bam/sim2real/tools/tests/test_link_camera.py
"""

from __future__ import annotations

import json
import math
import os
import shutil
import sys
from pathlib import Path

import numpy as np
import pytest

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
cv2 = pytest.importorskip("cv2")
pytest.importorskip("bam_rack_twin")

from bam_rack_twin import render  # noqa: E402
from bam_rack_twin.evidence import DEPLOYMENT_ID  # noqa: E402
from robot_msgs import load_npz  # noqa: E402

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools"))
import link_camera  # noqa: E402
import run_files  # noqa: E402

SERIAL = "SYN0011"
CAN_ID = 11
TAGS = {8: np.array([0.055, 0.0, 0.0]), 9: np.array([-0.045, 0.03, 0.0])}  # tag centre on the plate, plate frame (m)
WIDTH, HEIGHT = 640, 480
K = np.array([[600.0, 0.0, 318.0], [0.0, 601.0, 242.0], [0.0, 0.0, 1.0]])
FPS = 15.0
EPOCH = 1.9e9
SESSION_END_S = 14.0
LATENCY_S = 0.06
JITTER_S = 0.002
ROW_HZ = 100.0
GAP_RAD = 0.04
GAP_SPEED = 0.05
GAP_MODELS = ("compliance", "backlash")
SIZE_M = 0.04
PIVOT = np.array([0.0, 0.0, 0.42])
TILT = np.array([math.radians(20.0), math.radians(-10.0), 0.0])
CAMERA_SIGN = -1  # the plate turns opposite the joint's positive sense, as CAN 11's tags do on the rack (sign -1 on 11-29)
PHASE_RAD = 0.3
MARKER_PX, MARGIN, SUPERSAMPLE = 200, 0.25, 4
# (index, step start, step end, leg start, leg duration, amplitude rad)
STEPS = [(1, 1.0, 7.0, 1.5, 2.5, -1.2), (3, 7.5, 13.5, 8.0, 1.8, 0.8)]
LINK_RMS_TOL_RAD = 4e-3
LINK_MAX_TOL_RAD = 12e-3


def raised_cosine(t, start, duration, amplitude):
    phase = np.clip((np.asarray(t, float) - start) / duration, 0.0, 1.0)
    return amplitude * 0.5 * (1.0 - np.cos(2.0 * math.pi * phase))


def raised_cosine_rate(t, start, duration, amplitude, order=1):
    """d/dt (order 1) or d2/dt2 (order 2) of raised_cosine."""
    phase = (np.asarray(t, float) - start) / duration
    inside = (phase > 0) & (phase < 1)
    w = 2.0 * math.pi / duration
    value = amplitude / 2 * w * np.sin(w * (t - start)) if order == 1 else amplitude / 2 * w * w * np.cos(w * (t - start))
    return np.where(inside, value, 0.0)


def link_truth(t) -> np.ndarray:
    """The hidden link angle (joint output frame, board zero) at s-from-EPOCH ``t``."""
    return sum((raised_cosine(t, s, d, a) for _, _, _, s, d, a in STEPS), np.zeros(np.shape(t)))


def encoder(t, model: str) -> np.ndarray:
    t = np.asarray(t, float)
    if model == "backlash":
        rate = sum((raised_cosine_rate(t, s, d, a) for _, _, _, s, d, a in STEPS), np.zeros(t.shape))
        return link_truth(t) + GAP_RAD * np.tanh(rate / GAP_SPEED)
    peak = max(abs(a) / 2 * (2 * math.pi / d) ** 2 for _, _, _, _, d, a in STEPS)
    acceleration = sum((raised_cosine_rate(t, s, d, a, order=2) for _, _, _, s, d, a in STEPS), np.zeros(t.shape))
    return link_truth(t) + GAP_RAD / peak * acceleration


def rotation(vector) -> np.ndarray:
    return cv2.Rodrigues(np.asarray(vector, float).reshape(3))[0]


def plate_pose(exposure_s: float) -> np.ndarray:
    turn = CAMERA_SIGN * float(link_truth(exposure_s)) + PHASE_RAD
    return rotation(TILT) @ rotation([math.pi, 0.0, 0.0]) @ rotation([0.0, 0.0, turn])


def draw_tag(frame: np.ndarray, tag: int, exposure_s: float) -> None:
    """tag_track's synthetic renderer (bam_rack_twin tests/test_tag_track.py draw_tag): source pixel edges onto the projected corners,
    SUPERSAMPLE x finer and box-filtered down (a plain warp's aliased edges bias the corners by pose)."""
    pose = plate_pose(exposure_s)
    centre = PIVOT + pose @ TAGS[tag]
    marker = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), tag, MARKER_PX)
    pad = int(MARGIN * MARKER_PX)
    source = cv2.copyMakeBorder(marker, pad, pad, pad, pad, cv2.BORDER_CONSTANT, value=255)
    half = SIZE_M * (1 + 2 * MARGIN) / 2
    square = np.array([[-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0]], float)
    projected, _ = cv2.projectPoints(square, cv2.Rodrigues(pose)[0], centre, K, np.zeros(5))
    size = float(source.shape[0])
    homography = cv2.getPerspectiveTransform(
        np.array([[-0.5, -0.5], [size - 0.5, -0.5], [size - 0.5, size - 0.5], [-0.5, size - 0.5]], np.float32),
        projected.reshape(4, 2).astype(np.float32))
    fine = np.array([[SUPERSAMPLE, 0.0, (SUPERSAMPLE - 1) / 2], [0.0, SUPERSAMPLE, (SUPERSAMPLE - 1) / 2], [0.0, 0.0, 1.0]]) @ homography
    shape = (WIDTH * SUPERSAMPLE, HEIGHT * SUPERSAMPLE)
    warped = cv2.warpPerspective(source.astype(np.float32), fine, shape, flags=cv2.INTER_LINEAR, borderValue=0)
    mask = cv2.warpPerspective(np.ones_like(source, np.float32), fine, shape, flags=cv2.INTER_LINEAR, borderValue=0)
    alpha = cv2.resize(mask, (WIDTH, HEIGHT), interpolation=cv2.INTER_AREA)[:, :, None]
    ink = cv2.resize(warped * mask, (WIDTH, HEIGHT), interpolation=cv2.INTER_AREA)[:, :, None]
    frame[:] = np.clip(np.round(frame * (1.0 - alpha) + ink), 0, 255).astype(np.uint8)


def exposures() -> tuple[np.ndarray, np.ndarray]:
    exposure = np.arange(0.2, SESSION_END_S, 1.0 / FPS)
    jitter = np.random.default_rng(7).uniform(-JITTER_S, JITTER_S, exposure.size)
    return exposure + LATENCY_S + jitter, exposure


def write_stamps(path: Path, wall: np.ndarray, mp4_frames: int) -> None:
    np.savez(path, wall=wall, hw_ms=wall * 1e3, mp4_frames=np.int64(mp4_frames), ts_domain="timestamp_domain.global_time", fx=K[0, 0], fy=K[1, 1],
             ppx=K[0, 2], ppy=K[1, 2], coeffs=np.zeros(5), model="distortion.inverse_brown_conrady", width=np.int64(WIDTH),
             height=np.int64(HEIGHT), fps=np.int64(FPS), serial=SERIAL, recorder="synthetic")


def write_camera(cameras: Path) -> None:
    cameras.mkdir(parents=True)
    stamps, exposure = exposures()

    def frames():
        for moment in exposure:
            frame = np.full((HEIGHT, WIDTH, 3), 150, np.uint8)
            for tag in TAGS:
                draw_tag(frame, tag, float(moment))
            yield frame

    render.write_mp4(frames(), FPS, cameras / f"cam_{SERIAL}.mp4")
    write_stamps(cameras / f"cam_{SERIAL}.stamps.npz", EPOCH + stamps, stamps.size)


def write_session(root: Path, model: str, cameras: Path) -> Path:
    runs = root / "runs"
    runs.mkdir(parents=True)
    steps = []
    for index, start, end, *_ in STEPS:
        wall = np.arange(start + 0.05, end - 0.05, 1.0 / ROW_HZ)
        q = encoder(wall, model)
        qd = np.gradient(q, wall)
        name = f"s{index:02d}_can{CAN_ID}_samples"
        np.savez(runs / f"{name}.npz", t=wall - wall[0], wall=EPOCH + wall, q_target=q, qd_target=qd, q=q, qd=qd, tau=0.05 * qd,
                 mode=np.full(wall.size, 10.0), fault=np.zeros(wall.size), voltage=np.full(wall.size, 36.0))
        (runs / f"{name}.json").write_text(json.dumps({"kind": "samples", "can_id": CAN_ID, "reason": "complete"}))
        steps.append({"index": index, "kind": "samples", "can_id": CAN_ID, "start_wall": EPOCH + start, "end_wall": EPOCH + end,
                      "status": "complete", "reason": "complete", "files": [f"runs/{name}.npz", f"runs/{name}.json"]})
    (root / "session.json").write_text(json.dumps({"plan": {"steps": []}, "steps": steps, "start_wall": EPOCH, "status": "complete"}))
    shutil.copytree(cameras, root / "cameras")
    return root


def write_record(path: Path) -> Path:
    component = {
        "id": "can11", "type": "moteus_servo", "can_id": CAN_ID, "station": "synthetic link", "cad_joint": None, "mapping_status": "synthetic",
        "frame": {"board_frame": "output", "output_per_board": 1.0, "status": "configured"},
        "moteus_config": {"kp": 20.0, "ki": 0.0, "kd": 0.5, "rotor_to_output_ratio": 0.1},
        "camera_tags": [{"id": tag, "dictionary": "DICT_4X4_50", "size_m": None} for tag in TAGS],
    }
    path.write_text(json.dumps({"schema": "bam-deployment/1", "id": DEPLOYMENT_ID, "components": [component]}))
    return path


@pytest.fixture(scope="module")
def synthetic(tmp_path_factory):
    root = tmp_path_factory.mktemp("link_camera")
    write_camera(root / "video")
    record = write_record(root / "deployment.json")
    sessions = {model: write_session(root / f"syn_{model}", model, root / "video") for model in GAP_MODELS}
    receipts = {
        "compliance": link_camera.build(sessions["compliance"], "s01", out=root / "out_compliance", record=record),
        "backlash_identified": link_camera.build(sessions["backlash"], "s01", out=root / "out_backlash_identified", record=record),
        "backlash": link_camera.build(sessions["backlash"], "s01", out=root / "out_backlash", record=record, latency_s=LATENCY_S),
    }
    return {"root": root, "sessions": sessions, "record": record, "receipts": receipts, "session": sessions["compliance"],
            "receipt": receipts["compliance"]}


def link_errors(path: Path, model: str) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """(wall s-from-EPOCH, written - truth, encoder - truth) at the file's own samples."""
    link = load_npz(path)
    wall = link.header.stamp + np.asarray(link.t, float) - EPOCH
    q = np.asarray(link.positions[:, 0], float)
    return wall, q - link_truth(wall), encoder(wall, model) - link_truth(wall)


def test_latency_and_mapping(synthetic):
    receipts = synthetic["receipts"]
    lag = receipts["compliance"]["camera_latency"]["latency_s"]
    biased = receipts["backlash_identified"]["camera_latency"]["latency_s"]
    print(f"\nlatency identified {lag * 1e3:.2f} ms on compliance, {biased * 1e3:.2f} ms on backlash (truth {LATENCY_S * 1e3:.0f} ms)")
    assert abs(lag - LATENCY_S) < 0.005
    # the known bias of the stock latency rule: a direction-flipping gap reads as the camera being later (why --latency-s exists)
    assert biased - LATENCY_S > 0.015
    assert receipts["backlash"]["camera_latency"]["latency_s"] == LATENCY_S
    assert receipts["backlash"]["camera_latency"]["source"].startswith("given")
    for receipt in receipts.values():
        fits = {fit["tag"]: fit for fit in receipt["fits"]}
        assert set(fits) == set(TAGS)
        for fit in fits.values():
            assert fit["status"] == "fitted", fit["reason"]
            assert fit["sign"] == CAMERA_SIGN
            assert fit["scale"] == pytest.approx(1.0, abs=0.02)


@pytest.mark.parametrize("model", GAP_MODELS)
def test_link_angle_recovers_the_hidden_truth_not_the_encoder(synthetic, model):
    receipt = synthetic["receipts"][model]
    rows = {row["run"]: row for row in receipt["runs"]}
    assert set(rows) == {"s01_can11_samples", "s03_can11_samples"}
    assert rows["s01_can11_samples"]["role"] == "train" and rows["s03_can11_samples"]["role"] == "held_out"
    for name, row in rows.items():
        assert row["status"] == "written", row.get("reason")
        _, error, gap = link_errors(Path(row["path"]), model)
        rms, peak, gap_rms = float(np.sqrt(np.mean(error**2))), float(np.max(np.abs(error))), float(np.sqrt(np.mean(gap**2)))
        print(f"{model} {name}: link - truth RMS {rms * 1e3:.2f} mrad, max {peak * 1e3:.2f} mrad over {error.size} frames; "
              f"encoder - truth RMS {gap_rms * 1e3:.1f} mrad; receipt camera - encoder RMS {row['residual_rms_deg']:.3f} deg")
        assert rms < LINK_RMS_TOL_RAD, name
        assert peak < LINK_MAX_TOL_RAD, name
        assert rms < 0.5 * gap_rms, name  # the camera, not the encoder: it does not inherit the gear gap
        assert row["frames"] >= 0.9 * row["recorded_frames_in_run"]


def test_files_read_through_ingests_rule(synthetic):
    from sim2real.real import LINK_CAMERA_DIR, link_angle  # noqa: PLC0415

    assert link_camera.LINK_CAMERA_DIR == LINK_CAMERA_DIR
    for row in synthetic["receipt"]["runs"]:
        run_npz = synthetic["session"] / "runs" / f"{row['run']}.npz"
        _meta, trajectory = run_files.load_run(run_npz)
        link = load_npz(Path(row["path"]))
        assert link.header.frame_id == "joint_output" and link.header.meta["can_id"] == str(CAN_ID)
        on_rows = link_angle(trajectory, link)  # raises when the camera does not cover the run's ends
        assert on_rows.shape == (trajectory.t.size,)
        wall = trajectory.header.stamp + np.asarray(trajectory.t, float) - EPOCH
        assert float(np.sqrt(np.mean((on_rows - link_truth(wall)) ** 2))) < LINK_RMS_TOL_RAD


def test_frame_shift_moves_every_sample_by_d(synthetic):
    shift = 0.3
    receipt = link_camera.build(synthetic["session"], "s01", out=synthetic["root"] / "shifted", record=synthetic["record"], frame_shift_rad=shift)
    for row, base in zip(receipt["runs"], synthetic["receipt"]["runs"], strict=True):
        moved, plain = load_npz(Path(row["path"])), load_npz(Path(base["path"]))
        np.testing.assert_array_equal(moved.t, plain.t)
        np.testing.assert_allclose(moved.positions, plain.positions - shift, atol=1e-12)


def _copy_with_stamps(synthetic, name: str, wall: np.ndarray, mp4_frames: int) -> Path:
    copy = synthetic["root"] / name
    shutil.copytree(synthetic["session"], copy)
    write_stamps(copy / "cameras" / f"cam_{SERIAL}.stamps.npz", wall, mp4_frames)
    return copy


def test_frame_count_mismatch_is_refused(synthetic):
    stamps, _ = exposures()
    wall = EPOCH + stamps
    one_more = np.append(wall, wall[-1] + 1.0 / FPS)
    copy = _copy_with_stamps(synthetic, "one_frame_more", one_more, one_more.size)  # stamps for a frame the mp4 does not hold
    out = synthetic["root"] / "refused_out"
    with pytest.raises(link_camera.LinkCameraRefused, match="decoded .* frames but stamps.npz says mp4_frames"):
        link_camera.build(copy, "s01", out=out, record=synthetic["record"])
    assert not (out / link_camera.LINK_CAMERA_DIR).exists() or not any((out / link_camera.LINK_CAMERA_DIR).iterdir())
    copy = _copy_with_stamps(synthetic, "stamps_disagree", wall, wall.size - 1)  # mp4_frames and wall disagree
    with pytest.raises(link_camera.LinkCameraRefused, match="mp4_frames"):
        link_camera.build(copy, "s01", out=out, record=synthetic["record"])
    assert link_camera.main([str(copy), "--train", "s01", "--out", str(out), "--record", str(synthetic["record"])]) == 2
