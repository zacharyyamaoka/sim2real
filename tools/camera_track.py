"""CAN 11's tag strip in the rack D405 against the encoder (Rack Lane D, 2026-12-02): one row per camera frame, for P3 (and S3).

    /home/bam/bam_ws/src/core/sim2real/.venv/bin/python camera_track.py SESSION_DIR OUT.json [--serial 218622276036] [--can-id 11]

The strip (DICT_4X4_50 ids 8-15 on CAN 11's link) and the fixed plate tags 25 -> 26, the method of homing_agent
runs/pendulum_real/aruco_check.py (Zach's rack, 2026-11-29): per frame, the strip's in-image principal axis, signed, from the plate's
vertical (perpendicular to 25 -> 26). Each frame is matched to the encoder angle at its wall time (the session's runs' `wall` and `q`).
The driver (sim2real pendulum_acceptance) fits strip = gain * q + offset over the frames taken while the joint stood still, and reads
P3 from where the strip hangs plumb. cv2 lives here, never in sim2real.
"""

from __future__ import annotations

import argparse
import glob
import json
import math
from pathlib import Path

import cv2
import numpy as np

STRIP = tuple(range(8, 16))
PLATE = (25, 26)


def tag_angles(video: Path, wall: np.ndarray, step: int, tag: int) -> list[tuple[float, float, int]]:
    """One tag's in-image orientation (its corner 0 -> corner 1 edge), unwrapped: for a link that carries a single tag (CAN 15: tag 2 in the
    D405 218622274411). No plate reference, so it proves tracking and sign, never a plumb (P3)."""
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), cv2.aruco.DetectorParameters())
    capture = cv2.VideoCapture(str(video))
    out, index, last = [], 0, None
    while True:
        ok, frame = capture.read()
        if not ok or index >= len(wall):
            break
        if index % step == 0:
            corners, ids, _ = detector.detectMarkers(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
            found = {} if ids is None else {int(i): c.reshape(4, 2) for c, i in zip(corners, ids.ravel())}
            if tag in found:
                edge = found[tag][1] - found[tag][0]
                angle = math.degrees(math.atan2(edge[1], edge[0]))
                if last is not None:
                    angle = last + ((angle - last + 180.0) % 360.0 - 180.0)
                last = angle
                out.append((float(wall[index]), angle, 1))
        index += 1
    capture.release()
    return out


def strip_angles(video: Path, wall: np.ndarray, step: int) -> list[tuple[float, float, int]]:
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), params)
    capture = cv2.VideoCapture(str(video))
    out, index = [], 0
    while True:
        ok, frame = capture.read()
        if not ok or index >= len(wall):
            break
        if index % step == 0:
            corners, ids, _ = detector.detectMarkers(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
            found = {} if ids is None else {int(i): c.reshape(4, 2).mean(axis=0) for c, i in zip(corners, ids.ravel())}
            strip = np.array([found[i] for i in STRIP if i in found])
            if len(strip) >= 4 and all(i in found for i in PLATE):
                centred = strip - strip.mean(axis=0)
                axis = np.linalg.svd(centred)[2][0]
                if axis[1] < 0:
                    axis = -axis
                horizontal = found[PLATE[1]] - found[PLATE[0]]
                vertical = np.array([-horizontal[1], horizontal[0]])
                if vertical[1] < 0:
                    vertical = -vertical
                signed = math.degrees(math.atan2(vertical[0] * axis[1] - vertical[1] * axis[0], float(vertical @ axis)))
                out.append((float(wall[index]), signed, len(strip)))
        index += 1
    capture.release()
    return out


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("session", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--serial", default="218622276036")
    parser.add_argument("--can-id", type=int, default=11)
    parser.add_argument("--step", type=int, default=1)
    parser.add_argument("--tag", type=int, default=None, help="a single tag on the link (CAN 15: 2), no plate reference")
    args = parser.parse_args()
    cams = args.session / "cameras"
    stamps = np.load(cams / f"cam_{args.serial}.stamps.npz", allow_pickle=True)
    wall = np.asarray(stamps["wall"], float)
    rows = (strip_angles(cams / f"cam_{args.serial}.mp4", wall, args.step) if args.tag is None
            else tag_angles(cams / f"cam_{args.serial}.mp4", wall, args.step, args.tag))
    walls, qs, qds = [], [], []
    for npz in sorted(glob.glob(str(args.session / "runs" / f"s*_can{args.can_id}_*.npz"))):
        data = np.load(npz)
        if "wall" in data.files and "q" in data.files:
            walls.append(np.asarray(data["wall"], float))
            qs.append(np.asarray(data["q"], float))
            qds.append(np.asarray(data["qd"], float) if "qd" in data.files else np.gradient(qs[-1], walls[-1]))
    out = []
    for wall, strip_deg, n in rows:
        for w, q, qd in zip(walls, qs, qds):
            if w[0] <= wall <= w[-1]:
                i = int(np.searchsorted(w, wall))
                out.append({"wall": wall, "strip_deg": strip_deg, "tags": n, "q_rad": float(np.interp(wall, w, q)),
                            "qd_rad_s": float(qd[min(i, len(qd) - 1)])})
                break
    doc = {"schema": "rack-camera-track/1", "session": str(args.session), "serial": args.serial, "can_id": args.can_id,
           "method": ("homing_agent aruco_check.py: strip ids 8-15 principal axis from the plate vertical (25 -> 26)" if args.tag is None
                      else f"tag {args.tag}'s in-image orientation (corner 0 -> 1), unwrapped"),
           "reference": "plate 25 -> 26" if args.tag is None else "none (a single tag: no plumb)",
           "frames_with_tags": len(rows), "rows": out}
    args.out.write_text(json.dumps(doc))
    print(f"{len(rows)} frames with the strip and the plate, {len(out)} matched to CAN {args.can_id}'s encoder -> {args.out}")
    return 0 if out else 3


if __name__ == "__main__":
    raise SystemExit(main())
