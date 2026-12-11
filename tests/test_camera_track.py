"""tools/camera_track.py (the rack's S3/P3 track step) on real archived captures, judged by the S3 judge as it stands (0.5 deg residual).

- CAN 15 (one tag, tag 2 in D405 218622274411): the 2026-11-15 round 0 capture, tracked the way tomorrow's S3 command tracks it, must fit
  within the judge's 0.5 deg residual with the station's camera sign of record (+1). Before the four-edge, contour-refined tag angle it
  read 301.75 deg (the unwrap slipped 360 deg across the gaps between plays) and, wrapped, 1.222 deg (one edge, default corners).
- CAN 11 (the 8-tag strip, D405 218622276036): the three 2026-12-02 sessions of record still track, with a residual no worse than this
  script read them on 2026-12-11 before the change (TODAY below; the archived tracks were written by an earlier revision) and the same
  sign and judge outcome.

Read-only fixtures: the archived sessions (referenced, never copied). Needs cv2 (sim2real's `vision` extra; the venv the rack runs it in):
    .venv/bin/python -m pytest tests/test_camera_track.py
"""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

import pytest

pytest.importorskip("cv2", reason="camera_track.py reads the D405 video with cv2 (sim2real's vision extra)")

from sim2real.hardware import pendulum_acceptance as PA  # noqa: E402

CAMERA_TRACK = Path(__file__).resolve().parents[1] / "tools" / "camera_track.py"
CAN15_SESSION = Path("/archive/datasets/bam_rig/onedof_2026-11-15/round0/real/can15")
CAN15_SERIAL = "218622274411"
DEC2_TRACKS = Path("/archive/datasets/bam_rig/rack_2026-12-02/acceptance_laned/tracks")
DEC2 = ["can11_holdsA.json", "can11_b123_rt_2155.json", "can11_heldout_b5.json"]
JUDGE_RESIDUAL_DEG = 0.5  # judge_camera_sign's "fit residual" high limit (the judge's own number; read here, never changed here)


def _track(session: Path, out: Path, *extra: str) -> dict:
    done = subprocess.run([sys.executable, str(CAMERA_TRACK), str(session), str(out), *extra], capture_output=True, text=True, timeout=1800)
    assert done.returncode == 0, done.stderr[-2000:]
    return json.loads(out.read_text())


def _residual_limit(result: dict) -> float:
    (limit,) = [m["high"] for m in result["measurements"] if m["name"] == "fit residual"]
    return limit


@pytest.mark.skipif(not (CAN15_SESSION / "cameras" / f"cam_{CAN15_SERIAL}.mp4").is_file(), reason="the 2026-11-15 CAN 15 capture")
def test_can15_archived_capture_tracks_within_the_judges_residual(tmp_path):
    st = PA.station("pendulum_can15")
    track = _track(CAN15_SESSION, tmp_path / "can15.json", "--serial", CAN15_SERIAL, "--can-id", "15", "--tag", "2")
    result = PA.judge_camera_sign(st, track)
    fit = result["evidence"]["fit"]
    print(f"CAN 15 tag 2: residual {fit['residual_deg']:.3f} deg, gain {fit['gain']:.4f}, frames {fit['frames']}")
    assert _residual_limit(result) == JUDGE_RESIDUAL_DEG  # the judge's threshold is untouched
    assert fit["residual_deg"] <= JUDGE_RESIDUAL_DEG
    # the sign of record (+1: +board q turns tag 2 clockwise in the image) and |gain| inside the judge's band are unchanged
    assert result["evidence"]["camera_sign"] == st.camera_sign_of_record == 1
    assert 0.8 <= abs(fit["gain"]) <= 1.05


# camera_fit on each session re-tracked by the 2026-12-02 script as it stood on 2026-12-11 (before this change): residual deg, gain
TODAY = {"can11_holdsA.json": (0.18823884060994212, 0.9657745990940845),
         "can11_b123_rt_2155.json": (0.39333614738458317, 0.9911571819154507),
         "can11_heldout_b5.json": (0.11741434023483194, 0.9684858745980106)}


@pytest.mark.parametrize("name", DEC2)
def test_can11_strip_tracks_no_worse_than_today(name, tmp_path):
    archived_path = DEC2_TRACKS / name
    if not archived_path.is_file():
        pytest.skip("the archived 2026-12-02 tracks")
    archived = json.loads(archived_path.read_text())
    session = Path(archived["session"])
    if not (session / "cameras").is_dir():
        pytest.skip("the archived 2026-12-02 capture")
    st = PA.station("pendulum_can11")
    track = _track(session, tmp_path / name, "--serial", archived["serial"], "--can-id", str(archived["can_id"]))
    after = PA.camera_fit(st, track)
    residual_today, gain_today = TODAY[name]
    print(f"CAN 11 {name}: residual {residual_today:.4f} -> {after['residual_deg']:.4f} deg, gain {gain_today:.4f} -> {after['gain']:.4f}")
    assert after["residual_deg"] <= residual_today + 1e-9
    assert (after["gain"] > 0) == (gain_today > 0) == (st.camera_sign_of_record > 0)
    assert PA.judge_camera_sign(st, track)["status"] == "pass"
