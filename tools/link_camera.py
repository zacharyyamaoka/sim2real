"""A One Dof Test Rack session's D405 mp4 as per-run link-angle files for sim2real's real-backend ingest (``runs/link_camera/<run>.npz``).

    env -u VIRTUAL_ENV PYTHONPATH=/home/bam/sim2real/src:/home/bam/dataclass_values/src:/home/bam/robot_msgs/src:<a dir holding cv2> \
        <bam_rack_twin tree>/.venv/bin/python /home/bam/sim2real/tools/link_camera.py SESSION_DIR --train s01 --out RUNS_DIR

For a session recorded with ``"camera_mode": "mp4"`` (``cameras/cam_<serial>.mp4`` + ``cameras/cam_<serial>.stamps.npz``):

1. the mp4 is decoded sequentially (cv2), frame k <-> ``stamps.npz`` ``wall[k]``; refused unless the decoded count, ``mp4_frames`` and
   ``wall.size`` all agree (one dropped or extra frame would shift every stamp after it);
2. every frame's tags by bam_rack_twin's stock detector (``camera.detect_frames``, in chunks so RAM stays a few frames; a chunk below
   ``camera.DARK_P99`` is brightened first, the stock dark-room rule applied per chunk);
3. the station's tags (the deployment record's ``camera_tags``, ``tag_track.station_tags``) get their poses (``tag_track.solve_poses``), the
   plane they turn in (``camera.tag_plane``) and the camera latency (``camera.latency``, frames-weighted over the tags) from the TRAIN run
   only, then sign + offset against the encoder at that latency (``tag_track._fit_mapping``), reused unchanged on every other run;
4. per run: q_link = the mean over the tags seen in a frame of ``TagFit.joint_angle`` (joint output frame, board zero) minus
   ``--frame-shift-rad``, at each frame's exposure (stamp - latency), on the run's own clock (header.stamp = the door's wall[0] - t[0],
   so stamp + t is the wall clock, ``sim2real.real.link_angle``'s rule), kept COVER_MARGIN_S past both run ends so ingest never
   extrapolates; a run the camera does not cover end to end is refused with the reason and gets no file;
5. ``<out>/link_camera.json``: input sha256s, the fit, the latency, per-run frames and coverage, camera - encoder residual RMS / max in
   degrees, refusals with reasons.

WHY the mp4 and not tag_track.track() (2026-11-29): an mp4-mode session has no grey-frame ``cameras/cam_<serial>.npz``, and
tag_track.load_recording_tags -> camera.detect opens ``archive["frames"]`` (its dark check and its detection both read the grey frames),
so the stock tracker cannot start. The colour mp4 holds the same frames (the recorder writes one mp4 frame per stamp, ``mp4_frames``),
so only the frame source changes here; detection, poses, plane, latency and the sign/offset fit are the stock functions, called as
tag_track.track calls them.

Offline: reads the session's files, never opens a camera, serial port or CAN device. bam_rack_twin is imported from the interpreter
running this (its venv; ``sim2real.paths`` convention), cv2 = opencv 4.11 (bam_rack_twin's ``camera`` extra).
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
from collections.abc import Sequence
from pathlib import Path
from typing import Any

import numpy as np

SCHEMA = "sim2real.link_camera/1"
LINK_CAMERA_DIR = "link_camera"  # sim2real.real.LINK_CAMERA_DIR: ingest reads runs/link_camera/<run>.npz
RECEIPT = "link_camera.json"
# WHY a margin past each run end: sim2real.real.link_angle refuses a run row outside the camera's span (it never extrapolates); one
# 15 fps period is 67 ms, so 0.5 s keeps several frames beyond each end without carrying the neighbouring step's motion in.
COVER_MARGIN_S = 0.5
CHUNK_FRAMES = 32  # decoded frames held at once (1280x720 grey = 0.9 MB each)
MIN_RUN_FRAMES = 20  # tag_track.MIN_STEP_FRAMES: below this a run's link angle is not written


class LinkCameraRefused(ValueError):
    """The inputs cannot make a link-camera file at all (frame count mismatch, no train run, no camera)."""


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 22), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _deg(value: float | None) -> float | None:
    return None if value is None else math.degrees(value)


def camera_files(session_dir: Path, serial: str | None) -> tuple[str, Path, Path]:
    """(serial, mp4, stamps.npz) of the session's mp4-mode camera; refused unless exactly one matches."""

    cameras = Path(session_dir) / "cameras"
    found = sorted(cameras.glob("cam_*.stamps.npz"))
    serials = [path.name.removeprefix("cam_").removesuffix(".stamps.npz") for path in found]
    if serial is not None:
        serials = [name for name in serials if name == serial]
    if len(serials) != 1:
        raise LinkCameraRefused(f"{cameras}: {len(serials)} mp4-mode cameras match --serial {serial} (have {[p.name for p in found]}); name one")
    name = serials[0]
    mp4, stamps = cameras / f"cam_{name}.mp4", cameras / f"cam_{name}.stamps.npz"
    if not mp4.is_file():
        raise LinkCameraRefused(f"{stamps} has no mp4 beside it ({mp4.name})")
    return name, mp4, stamps


def detect_mp4(mp4: Path, wall: np.ndarray, expected_frames: int, size: tuple[int, int] | None, refinement: str,
               gain: float = 1.0) -> tuple[dict, dict[str, Any]]:
    """Every tag in every decoded frame (camera.detect_frames per chunk, frame k stamped wall[k]) -> ({tag: TagTrack}, decode info).

    Refused (LinkCameraRefused) when the decoded frame count is not ``expected_frames``: frame k <-> wall[k] holds only then.

    ``gain`` (default 1: the frames as decoded) multiplies every grey frame, clipped to 255, before the stock detector sees it. WHY
    (2026-11-30, the discriminating session): the workcell lights were off, the frames' mean grey was 4.5 of 255, and the stock detector
    found none of tags 8-12; at x6 it finds all five. A gained frame is a long exposure's frame: its latency and blur are the dark's."""

    import cv2  # noqa: PLC0415
    from bam_rack_twin import camera as camera_truth  # noqa: PLC0415

    if wall.size != expected_frames:
        raise LinkCameraRefused(f"stamps.npz: wall has {wall.size} stamps but mp4_frames = {expected_frames}")
    capture = cv2.VideoCapture(str(mp4))
    if not capture.isOpened():
        raise LinkCameraRefused(f"OpenCV cannot open {mp4}")
    rows: dict[int, tuple[list[np.ndarray], list[np.ndarray]]] = {}
    decoded, dark_chunks, chunks, shape = 0, 0, 0, None
    chunk: list[np.ndarray] = []

    def flush() -> None:
        nonlocal dark_chunks, chunks
        if not chunk:
            return
        frames = np.stack(chunk)
        start = decoded - len(chunk)
        dark = camera_truth.is_dark(frames)
        dark_chunks += int(dark)
        chunks += 1
        for tag, track in camera_truth.detect_frames(frames, wall[start:decoded], dark=dark, refinement=refinement).items():
            entry = rows.setdefault(tag, ([], []))
            entry[0].append(track.stamps)
            entry[1].append(track.corners)
        chunk.clear()

    try:
        while True:
            ok, frame = capture.read()
            if not ok:
                break
            decoded += 1
            if shape is None:
                shape = frame.shape[:2]
            if decoded > expected_frames:
                continue  # counted, never detected: the count is refused below
            grey = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            chunk.append(grey if gain == 1.0 else np.clip(grey.astype(np.float32) * gain, 0, 255).astype(np.uint8))
            if len(chunk) == CHUNK_FRAMES:
                flush()
        if decoded <= expected_frames:
            flush()
    finally:
        capture.release()
    if decoded != expected_frames:
        raise LinkCameraRefused(f"{mp4.name}: decoded {decoded} frames but stamps.npz says mp4_frames = {expected_frames}: frame k <-> wall[k] "
                                f"cannot be trusted, nothing written")
    if size is not None and shape is not None and (shape[1], shape[0]) != tuple(size):
        raise LinkCameraRefused(f"{mp4.name}: frames are {shape[1]}x{shape[0]}, stamps.npz says {size[0]}x{size[1]} (the intrinsics' size)")
    tracks = {tag: camera_truth.TagTrack(tag, np.concatenate(stamps), np.concatenate(corners)) for tag, (stamps, corners) in sorted(rows.items())}
    info = {"decoded_frames": decoded, "chunks": chunks, "dark_chunks": dark_chunks, "frame_shape": None if shape is None else [int(shape[1]), int(shape[0])],
            "tags_seen": {str(tag): int(track.stamps.size) for tag, track in tracks.items()}, "refinement": refinement, "gain": float(gain)}
    return tracks, info


def _resolve(name: str, names: Sequence[str]) -> str:
    """A run name, or a unique prefix of one (``s01`` -> ``s01_can11_samples``)."""

    if name in names:
        return name
    hits = [candidate for candidate in names if candidate.startswith(name)]
    if len(hits) != 1:
        raise LinkCameraRefused(f"run {name!r} matches {len(hits)} of the session's runs {list(names)}")
    return hits[0]


def build(session_dir: str | Path, train: str, runs: Sequence[str] | None = None, out: str | Path | None = None, *, serial: str | None = None,
          frame_shift_rad: float = 0.0, record: str | Path | None = None, refinement: str | None = None, joint: str | None = None,
          latency_s: float | None = None, overwrite: bool = False, gain: float = 1.0) -> dict[str, Any]:
    """Fit the camera's link angle on ``train`` and write ``<out>/link_camera/<run>.npz`` for it and every run in ``runs`` (default: every
    run of the train run's board in the session), plus ``<out>/link_camera.json``. Returns the receipt.

    ``latency_s``: the camera latency (exposure -> host stamp) when it is known independently; default None = tag_track's rule, the
    frames-weighted cross-correlation against the encoder on the train run. WHY the override (2026-11-29, tests/test_link_camera.py): a gap
    between motor and link that flips with the direction of motion (backlash) looks like a time shift to that cross-correlation, so the
    latency absorbs part of the gap (synthetic: 60 ms true, 94 ms identified, 40 mrad gap) and the link angle then inherits it. The
    receipt quotes the recorder's transport latency (wall - hw_ms, librealsense global time) beside it as a cross-check."""

    from bam_rack_twin import camera as camera_truth  # noqa: PLC0415
    from bam_rack_twin import sensors, tag_track  # noqa: PLC0415
    from bam_rack_twin.stations import load_stations  # noqa: PLC0415
    from robot_msgs import save_npz  # noqa: PLC0415
    from robot_msgs.std import Header  # noqa: PLC0415
    from robot_msgs.trajectory import JointTrajectory  # noqa: PLC0415

    session_dir = Path(session_dir).resolve()
    out = Path(out) if out is not None else session_dir / "runs"
    refinement = refinement or camera_truth.DEFAULT_REFINEMENT
    stations = load_stations(record) if record is not None else load_stations()
    record_path = Path(record) if record is not None else Path(load_stations.__defaults__[0])
    session = sensors.load_session(session_dir, stations)

    # the runs, by file stem, with the step that holds them
    by_name: dict[str, tuple[Any, Any]] = {}
    for step in session.steps:
        for run in step.runs:
            by_name[run.real.npz_path.stem] = (step, run)
    if not by_name:
        raise LinkCameraRefused(f"{session_dir}: no run in session.json's steps ({'; '.join(session.notes) or 'none'})")
    train_name = _resolve(train, list(by_name))
    train_step, _ = by_name[train_name]
    can_id = train_step.can_id
    wanted = [_resolve(name, list(by_name)) for name in runs] if runs else [name for name, (step, _) in by_name.items() if step.can_id == can_id]
    wanted = list(dict.fromkeys([train_name, *wanted]))
    other = [name for name in wanted if by_name[name][0].can_id != can_id]
    if other:
        raise LinkCameraRefused(f"runs {other} are not CAN {can_id}'s (the train run's board): one fit serves one station")
    tags = tag_track.station_tags(stations)
    if can_id not in tags:
        raise LinkCameraRefused(f"CAN {can_id} has no camera_tags in {record_path}")
    station_tags = tags[can_id]

    serial, mp4, stamps_path = camera_files(session_dir, serial)
    recording_meta = camera_truth.load_recording(stamps_path)  # wall, intrinsics, serial: the stamps file has the grey npz's keys but frames
    if not recording_meta.has_intrinsics:
        raise LinkCameraRefused(f"{stamps_path}: no intrinsics (fx fy ppx ppy)")
    with np.load(stamps_path) as archive:
        expected = int(archive["mp4_frames"])
        size = (int(archive["width"]), int(archive["height"])) if {"width", "height"} <= set(archive.files) else None
        transport = None
        if "hw_ms" in archive.files and "global" in str(archive["ts_domain"] if "ts_domain" in archive.files else ""):
            delay = np.asarray(archive["wall"], float) - np.asarray(archive["hw_ms"], float) * 1e-3
            transport = {"median_ms": float(np.median(delay) * 1e3), "p5_ms": float(np.percentile(delay, 5) * 1e3),
                         "p95_ms": float(np.percentile(delay, 95) * 1e3),
                         "rule": "wall - hw_ms/1000 (frame.get_timestamp() in librealsense global time): device timestamp -> host stamp; "
                                 "the exposure sits up to one exposure time before the device timestamp, so this is a floor on the latency"}
        model = str(archive["model"]) if "model" in archive.files else ""
        fps = float(archive["fps"]) if "fps" in archive.files else None
    wall = np.asarray(recording_meta.wall, float)
    K, dist = recording_meta.camera_matrix, recording_meta.distortion
    tracks, decode_info = detect_mp4(mp4, wall, expected, size, refinement, gain=gain)

    # the stock RecordingTags, its frames from the mp4 (tag_track.load_recording_tags with the frame source swapped)
    camera = sensors.SessionCamera(session.name, serial, stamps_path, mp4, wall)
    corners: dict[int, list[tuple[int, np.ndarray]]] = {}
    for tag, track in tracks.items():
        for stamp, points in zip(track.stamps, track.corners, strict=True):
            corners.setdefault(int(np.searchsorted(wall, stamp)), []).append((tag, np.asarray(points, float)))
    poses = {entry.tag: tag_track.solve_poses(tracks[entry.tag], wall, K, dist, entry.size_m) for entry in station_tags if entry.tag in tracks}
    recording = tag_track.RecordingTags(session.name, serial, wall, K, dist, sensors.video_grid(camera), corners, poses)
    for step in session.steps:
        step.role = "train" if step is train_step else "held_out"

    # tag_track.track steps 1-3 for this one station and camera: plane + own lag per tag on the train step, one pooled latency, the mapping
    wall_train, q_train = tag_track.step_encoder(train_step)
    fits: dict[int, Any] = {}
    series: dict[int, tuple[np.ndarray, np.ndarray]] = {}
    for entry in station_tags:
        fit = tag_track.TagFit(can_id, entry.tag, serial, entry.size_m, entry.size_source, train_step.key)
        fits[entry.tag] = fit
        tag_poses = poses.get(entry.tag)
        if tag_poses is None or tag_poses.stamps.size == 0:
            fit.reason = f"camera {serial} never sees tag {entry.tag}"
            continue
        window = tag_track._shown(recording, tag_poses) & tag_track._inside(tag_poses.stamps, wall_train)
        if window.sum() < camera_truth.MIN_FRAMES:
            fit.reason = f"{int(window.sum())} frames of tag {entry.tag} inside the train step (< {camera_truth.MIN_FRAMES})"
            continue
        if float(np.ptp(q_train)) < camera_truth.MIN_SWEEP_RAD:
            fit.reason = f"encoder sweep {float(np.ptp(q_train)):.3f} rad on the train step (< {camera_truth.MIN_SWEEP_RAD} rad)"
            continue
        fit.plane = camera_truth.tag_plane(tag_poses.corners[window], K, dist, entry.size_m)
        fit.normal, fit.normal_tilt_deg = fit.plane.normal, fit.plane.tilt_deg
        stamps = tag_poses.stamps[window]
        angle = camera_truth.plane_turn(tag_poses.corners[window], K, dist, fit.plane)
        lag = camera_truth.latency(stamps, angle, wall_train, q_train)
        fit.lag_s, fit.lag_status = float(lag["latency_s"]), lag["status"]
        if lag["status"] != "identified" and latency_s is None:
            fit.reason, fit.lag_s = f"latency {lag['reason']}", None
            continue
        series[entry.tag] = (stamps, angle)
    if not series:
        raise LinkCameraRefused(f"no tag of CAN {can_id} could be fitted on {train_name}: " + "; ".join(f"tag {t}: {f.reason}" for t, f in fits.items()))
    per_tag_lag = ", ".join(f"tag {tag} {fits[tag].lag_s * 1e3:.1f} ms" for tag in series)
    if latency_s is None:
        weights = np.array([series[tag][0].size for tag in series], float)
        lag_s = float(np.average([fits[tag].lag_s for tag in series], weights=weights))
        lag_source = "identified: tag_track's frames-weighted cross-correlation against the encoder on the train run over " + per_tag_lag
    else:
        lag_s = float(latency_s)
        lag_source = f"given (--latency-s); the cross-correlation against the encoder read {per_tag_lag}"
    for tag, (stamps, angle) in series.items():
        tag_track._fit_mapping(fits[tag], stamps, angle, wall_train, q_train, lag_s)
    fitted = [fits[tag] for tag in series]

    # per run: the combined link angle at each frame's exposure, on the run's own clock
    link_dir = out / LINK_CAMERA_DIR
    link_dir.mkdir(parents=True, exist_ok=True)
    per_tag = []  # (fit, frames, q_camera): every detection of each fitted tag, the stock joint angle
    for fit in fitted:
        tag_poses = poses[fit.tag]
        per_tag.append((fit, tag_poses.frame, fit.joint_angle(tag_poses)))
    run_rows, refusals, written = [], {}, []
    for name in wanted:
        step, run = by_name[name]
        row: dict[str, Any] = {"run": name, "step": step.key, "role": "train" if name == train_name else "held_out"}
        run_wall = np.asarray(run.wall, float)
        t_raw = np.asarray(run.real.arrays["t"], float)
        stamp = float(run_wall[0] - t_raw[0])  # run_files.trajectory's header.stamp: stamp + t is the wall clock
        run_frames = np.flatnonzero((wall - lag_s >= run_wall[0] - COVER_MARGIN_S) & (wall - lag_s <= run_wall[-1] + COVER_MARGIN_S))
        stacked = np.full((run_frames.size, len(per_tag)), np.nan)
        rebranched = {}
        for column, (fit, tag_frames, tag_q) in enumerate(per_tag):
            hit = np.isin(tag_frames, run_frames)
            rows_at = np.searchsorted(run_frames, tag_frames[hit])
            q = tag_q[hit]
            # WHY the encoder picks the TURN (only): plane_turn unwraps along a tag's detections over the whole recording, so across a
            # detection gap its angle is known only mod 2 pi. On the 11-29 sweep's two fastest runs (s11, s13) tags 11 and 12 were lost
            # through most of a swing and came back on the wrong turn (residual 360 / 720 deg, the other tags 1-2 deg). The link and the
            # encoder differ by the gear gap (degrees, never pi), so the turn nearest the encoder is the only physically possible one;
            # nothing below +-pi is taken from the encoder, and the count of re-turned frames is in the receipt.
            reference = np.interp(wall[tag_frames[hit]] - lag_s, run_wall, run.output.q)
            turns = np.round((q - reference) / (2.0 * math.pi))
            rebranched[str(fit.tag)] = int(np.count_nonzero(turns))
            stacked[rows_at, column] = q - 2.0 * math.pi * turns
        seen = np.isfinite(stacked).any(axis=1)
        exposure = wall[run_frames[seen]] - lag_s
        stacked = stacked[seen]
        q_camera = np.nanmean(stacked, axis=1)
        spread = np.nanmax(stacked, axis=1) - np.nanmin(stacked, axis=1)
        inside = (exposure >= run_wall[0]) & (exposure <= run_wall[-1])
        row["frames"] = int(inside.sum())
        row["frames_written"] = int(exposure.size)
        row["recorded_frames_in_run"] = int(np.count_nonzero((wall - lag_s >= run_wall[0]) & (wall - lag_s <= run_wall[-1])))
        row["coverage"] = row["frames"] / row["recorded_frames_in_run"] if row["recorded_frames_in_run"] else 0.0
        row["frames_returned_by_2pi"] = rebranched
        if exposure.size:
            gaps = np.diff(exposure[inside]) if inside.sum() > 1 else np.zeros(0)
            row["max_gap_s"] = float(gaps.max()) if gaps.size else None
            row["covers_s"] = [float(exposure[0] - run_wall[0]), float(exposure[-1] - run_wall[-1])]
        encoder_in = np.interp(exposure[inside], run_wall, run.output.q)
        row["per_tag"] = []
        for column, (fit, *_rest) in enumerate(per_tag):
            residual = stacked[inside, column] - encoder_in
            residual = residual[np.isfinite(residual)]
            row["per_tag"].append({"tag": fit.tag, "frames": int(residual.size),
                                   "rms_deg": math.degrees(float(np.sqrt(np.mean(residual**2)))) if residual.size else None,
                                   "max_abs_deg": math.degrees(float(np.max(np.abs(residual)))) if residual.size else None})
        # tag_track.score_step as is (the stock per-tag diagnostic: its own lag and scale per run), before the turn is picked
        row["per_tag_stock"] = [tag_track.score_step(step, fit, recording, lag_s).to_json() for fit, *_rest in per_tag]
        problem = ""
        if row["frames"] < MIN_RUN_FRAMES:
            problem = f"{row['frames']} camera frames inside the run (< {MIN_RUN_FRAMES})"
        elif exposure[0] > run_wall[0] or exposure[-1] < run_wall[-1]:
            problem = (f"the camera covers {exposure[0] - run_wall[0]:+.3f} .. {exposure[-1] - run_wall[-1]:+.3f} s of the run's ends (a tag was "
                       f"not seen there); ingest's link_angle never extrapolates")
        encoder = np.interp(exposure[inside], run_wall, run.output.q)
        residual = q_camera[inside] - encoder
        if residual.size:
            row["residual_rms_deg"] = math.degrees(float(np.sqrt(np.mean(residual**2))))
            row["residual_max_abs_deg"] = math.degrees(float(np.max(np.abs(residual))))
            row["residual_mean_deg"] = math.degrees(float(np.mean(residual)))
            row["encoder_sweep_deg"] = math.degrees(float(np.ptp(run.output.q)))
            row["tag_spread_max_deg"] = math.degrees(float(np.nanmax(spread[inside])))
        if problem:
            row["status"], row["reason"] = "refused", problem
            refusals[name] = problem
            run_rows.append(row)
            continue
        path = link_dir / f"{name}.npz"
        if path.exists() and not overwrite:
            raise LinkCameraRefused(f"{path} exists; pass --overwrite to replace it")
        link = JointTrajectory(
            t=exposure - stamp, joint_names=(f"{joint or f'can{can_id}'}_link",), positions=(q_camera - frame_shift_rad).reshape(-1, 1),
            header=Header(stamp=stamp, frame_id="joint_output", meta={
                "units": "rad (the link angle after the gear, output frame)", "can_id": str(can_id),
                "source": f"camera {serial} mp4 (sim2real tools/link_camera.py): mean of tags {[fit.tag for fit in fitted]} fitted on {train_name}",
                "camera_latency_s": f"{lag_s:.6f}", "frame_shift_rad": repr(float(frame_shift_rad)), "schema": SCHEMA}))
        save_npz(link, path)
        row["status"], row["path"] = "written", str(path)
        written.append(str(path))
        run_rows.append(row)

    inputs = {"mp4": {"path": str(mp4), "sha256": _sha256(mp4)}, "stamps": {"path": str(stamps_path), "sha256": recording_meta.sha256},
              "session_json": {"path": str(session_dir / "session.json"), "sha256": _sha256(session_dir / "session.json")},
              "record": {"path": str(record_path), "sha256": _sha256(record_path)},
              "runs": {name: {"path": str(by_name[name][1].real.npz_path), "sha256": by_name[name][1].real.npz_sha256} for name in wanted}}
    receipt = {
        "schema": SCHEMA, "session": str(session_dir), "can_id": can_id, "train": train_name, "serial": serial, "inputs": inputs,
        "camera": {"model": model, "fps": fps, "size": None if size is None else list(size), "K": K.tolist(), "dist": dist.tolist(),
                   "mp4_frames": expected, **decode_info},
        "camera_latency": {"latency_s": lag_s, "latency_ms": lag_s * 1e3, "source": lag_source, "recorder_transport": transport},
        "frame_shift_rad": float(frame_shift_rad), "frame_shift_deg": math.degrees(frame_shift_rad), "cover_margin_s": COVER_MARGIN_S,
        "method": ("tag_track's mapping on mp4 frames: plane (camera.tag_plane) + latency (camera.latency) + sign/offset "
                   "(tag_track._fit_mapping) from the train run, reused unchanged on every other run; q_link = mean over the tags seen of "
                   "TagFit.joint_angle at stamp - latency, minus frame_shift_rad; residual = camera - encoder(exposure), joint output frame"),
        "fits": [{**fits[tag].to_json(), "offset_deg": _deg(fits[tag].offset_rad), "residual_rms_deg": _deg(fits[tag].residual_rms_rad)}
                 for tag in fits],
        "runs": run_rows, "refusals": refusals, "written": written,
    }
    receipt_path = out / RECEIPT
    receipt_path.write_text(json.dumps(receipt, indent=1, default=float) + "\n", encoding="utf-8")
    receipt["receipt"] = str(receipt_path)
    return receipt


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("session_dir", type=Path)
    parser.add_argument("--train", required=True, help="the train run (name or unique prefix, e.g. s01)")
    parser.add_argument("--runs", nargs="*", default=None, help="the runs to write (default: every run of the train run's board)")
    parser.add_argument("--out", type=Path, default=None, help="the runs dir to write link_camera/ into (default: SESSION_DIR/runs)")
    parser.add_argument("--serial", default=None, help="the camera serial (default: the session's one mp4-mode camera)")
    parser.add_argument("--frame-shift-rad", type=float, default=0.0, help="subtracted from the link angle (encoder runs shifted into another frame)")
    parser.add_argument("--record", type=Path, default=None, help="the deployment record (default: bam_rack_twin.stations' own)")
    parser.add_argument("--refinement", default=None, help="the detector's corner refinement (default: camera.DEFAULT_REFINEMENT)")
    parser.add_argument("--joint", default=None, help="joint name for the trajectory (written as <joint>_link; default can<id>)")
    parser.add_argument("--latency-s", type=float, default=None, help="a known camera latency (default: cross-correlated against the encoder)")
    parser.add_argument("--overwrite", action="store_true")
    parser.add_argument("--gain", type=float, default=1.0, help="multiply each grey frame before detection (a dark recording; default 1)")
    args = parser.parse_args(argv)
    try:
        receipt = build(args.session_dir, args.train, args.runs, args.out, serial=args.serial, frame_shift_rad=args.frame_shift_rad,
                        record=args.record, refinement=args.refinement, joint=args.joint, latency_s=args.latency_s,
                        overwrite=args.overwrite, gain=args.gain)
    except LinkCameraRefused as error:
        print(f"refused: {error}", file=sys.stderr)
        return 2
    lag = receipt["camera_latency"]["latency_ms"]
    transport = receipt["camera_latency"]["recorder_transport"]
    print(f"CAN {receipt['can_id']} camera {receipt['serial']}: latency {lag:.1f} ms ({receipt['camera_latency']['source'].split(':')[0]}; recorder "
          f"transport wall - hw {'-' if transport is None else format(transport['median_ms'], '.1f')} ms), train {receipt['train']}")
    for fit in receipt["fits"]:
        print(f"  tag {fit['tag']}: {fit['status']} {fit['reason']} sign {fit['sign']} scale {fit['scale']} offset {fit['offset_deg']} deg")
    for row in receipt["runs"]:
        rms, peak = row.get("residual_rms_deg"), row.get("residual_max_abs_deg")
        shown = "-" if rms is None else f"{rms:.3f} / {peak:.3f} deg"
        print(f"  {row['run']} ({row['role']}): {row['status']} frames {row['frames']}/{row['recorded_frames_in_run']} camera-encoder RMS/max {shown}"
              + (f"  [{row['reason']}]" if row.get("reason") else ""))
    print(receipt["receipt"])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
