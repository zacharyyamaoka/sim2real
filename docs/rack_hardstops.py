"""The One Dof Test Rack's hard-stop stations moving to their stops: the twin runs, a plot, and the whole rack rendered moving.

Two steps, two venvs (the twins of record are bam_rack_twin's; the rack's description is the deployment's):

    env -u VIRTUAL_ENV PYTHONPATH=/home/bam/sim2real/src /home/bam/bam_ws/src/dev/bam_rack_twin/.venv/bin/python /home/bam/sim2real/docs/rack_hardstops.py runs
    env -u VIRTUAL_ENV MUJOCO_GL=egl /home/bam/bam_ws/src/deployments/one_dof_test_rack/.venv/bin/python /home/bam/sim2real/docs/rack_hardstops.py render

`runs` plays the stock seek (robot_msgs find_hardstop, the move robot_skills' HomeHardstops makes) down then up on CAN 13's and CAN 1's
twins of record (sim2real MujocoConfig, their board gains of record) WITH the stations' stops, and CAN 13 once WITHOUT them (what the
rack's sim did before 2026-11-30), and writes traces.json and the q(t) plot. `render` replays those true joint angles on the rack's own
description (bam_ws deployments/one_dof_test_rack: its pinned Fusion export with its stops, and the GIM43 joints it adds), every
other joint at its CAD zero, and writes the hero video (mp4 + gif) and stills. Nothing here opens a bus: sim only.
"""

from __future__ import annotations

import argparse
import json
import math
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]
OUT = HERE / "reports" / "media" / "rack-hardstops-2026-11-30"
DEPLOYMENT = Path("/home/bam/bam_ws/src/deployments/one_dof_test_rack")
DEPLOYMENT_LANE = Path("/home/bam/bam_ws/.claude/worktrees/one-dof-rack/src/deployments/one_dof_test_rack")  # origin/main's tip
DEG = 180.0 / math.pi

# the hard-stop stations; each one's moving body is read from the rack's description (its joint's child), never named here.
# WHY: the export's link names are positional slugs that moved between exports (a7b1095's `v6shs_..._x0_6` is `shorter_holder`
# from v42 on); the deployment's description/robot_description.py is the one place that names them.
JOINTS = ("shoulder_hardstop", "wrist_hardstop")
TITLES = {"shoulder_hardstop": "CAN 13 · JMC60 stop plate", "wrist_hardstop": "CAN 1 · GIM43 disc with pin"}


def runs(out: Path) -> None:
    sys.path.insert(0, str(HERE / "tests"))
    from test_rack_hardstops import STATIONS, seek_both_stops  # the test's own runner: the video shows what the test measures

    document: dict = {"stations": {}}
    for joint, (can, stops_of, speed, effort) in STATIONS.items():
        lower, upper = stops_of()
        run, rows = seek_both_stops(joint, stops=(lower, upper), start_rad=0.5 * (lower + upper), speed=speed, effort=effort)
        q = [row[1] for row in rows]
        document["stations"][joint] = {
            "can_id": can, "stops_rad": [lower, upper], "speed_rad_s": speed, "effort_nm": effort, "status": run.status,
            "reason": run.result.reason, "touches_rad": list(run.result.hardstops[joint].touches),
            "past_lower_deg": (lower - min(q)) * DEG, "past_upper_deg": (max(q) - upper) * DEG,
            "t": [row[0] for row in rows], "q": q}
        print(f"{joint}: {run.status}; touches {[round(t * DEG, 3) for t in run.result.hardstops[joint].touches]} deg; stops "
              f"[{lower * DEG:.3f}, {upper * DEG:.3f}] deg; past lower {(lower - min(q)) * DEG:.3f} deg, past upper {(max(q) - upper) * DEG:.3f} deg")
    lower, upper = STATIONS["shoulder_hardstop"][1]()
    run, rows = seek_both_stops("shoulder_hardstop", stops=None, start_rad=0.5 * (lower + upper), speed=0.3, effort=2.5)
    document["before"] = {"joint": "shoulder_hardstop", "status": run.status, "reason": run.result.reason,
                          "t": [row[0] for row in rows], "q": [row[1] for row in rows]}
    print(f"before (no stops): {run.status}: {run.result.reason}; lowest {min(r[1] for r in rows) * DEG:.1f} deg")
    out.mkdir(parents=True, exist_ok=True)
    (out / "traces.json").write_text(json.dumps(document))
    _plot(document, out / "q_vs_t.png")


def _plot(document: dict, path: Path) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    figure, axes = plt.subplots(1, 2, figsize=(12, 4.2), constrained_layout=True)
    for ax, (joint, run) in zip(axes, document["stations"].items()):
        lower, upper = run["stops_rad"]
        if joint == document["before"]["joint"]:
            before = document["before"]
            ax.plot(before["t"], [q * DEG for q in before["q"]], color="#9aa0a6", lw=1.5, label="before: twin of record, no stop")
        ax.plot(run["t"], [q * DEG for q in run["q"]], color="#d9480f", lw=2.0, label="with the station's stops")
        for q, name in ((lower, "lower stop"), (upper, "upper stop")):
            ax.axhline(q * DEG, color="#1c7ed6", ls="--", lw=1.0)
            ax.annotate(f"{name} {q * DEG:.1f}°", (0.0, q * DEG), xytext=(4, 4), textcoords="offset points", color="#1c7ed6", fontsize=8)
        ax.set_title(f"{TITLES[joint]}: seek down, then up ({run['speed_rad_s']} rad/s, {run['effort_nm']} N·m cap)", fontsize=10)
        ax.set_xlabel("time (s)")
        ax.set_ylabel("true joint angle (deg)")
        ax.legend(loc="best", fontsize=8)
        ax.grid(alpha=0.3)
    figure.savefig(path, dpi=130)
    print(f"wrote {path}")


def _rack_xml(deployment: Path) -> tuple[str, dict]:
    """The rack's description lowered to MJCF, visual geometry only (a replay needs no contacts; the collision copies double the
    mesh memory on a busy machine), and its joints' ranges as the description states them."""
    sys.path.insert(0, str(deployment))
    from description.robot_description import build, mesh_root

    xml = build().to_mjcf_string(meshdir=str(mesh_root()))
    xml = re.sub(r'\s*<geom name="[^"]*_col_\d+"[^>]*/>', "", xml)
    return xml, {}


def render(out: Path, deployment: Path, *, speed_up: float = 2.5, fps: int = 30, size: int = 480) -> None:
    import mujoco
    import numpy as np
    from PIL import Image, ImageDraw, ImageFont

    document = json.loads((out / "traces.json").read_text())
    xml, _ = _rack_xml(deployment)
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    highlight = {"shoulder_hardstop": (0.95, 0.45, 0.10, 1.0), "wrist_hardstop": (0.95, 0.45, 0.10, 1.0)}
    for joint in JOINTS:
        body_id = model.jnt_bodyid[model.joint(joint).id]
        for geom in range(model.ngeom):
            if model.geom_bodyid[geom] == body_id:
                model.geom_rgba[geom] = highlight[joint]
    for joint, run in document["stations"].items():  # the description's own stops are the ones the twin ran against
        found = model.joint(joint)
        assert bool(model.jnt_limited[found.id]), f"{joint} has no range in the rack's description"
        assert np.allclose(model.jnt_range[found.id], run["stops_rad"], atol=1e-6), (joint, model.jnt_range[found.id], run["stops_rad"])
    renderer = mujoco.Renderer(model, height=size, width=size)
    duration = max(run["t"][-1] for run in document["stations"].values())
    frames = int(duration / speed_up * fps) + fps  # one extra second held at the end
    cameras = {
        "rack": dict(lookat=(0.16, 0.37, 0.11), distance=1.12, azimuth=180.0, elevation=-10.0),
        "shoulder_hardstop": dict(lookat=(0.169, 0.71, 0.185), distance=0.20, azimuth=180.0, elevation=-8.0),
        "wrist_hardstop": dict(lookat=(0.151, 0.0225, 0.130), distance=0.16, azimuth=180.0, elevation=-8.0),
    }
    try:
        font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 15)
    except OSError:
        font = ImageFont.load_default()

    def angle(joint: str, t: float) -> float:
        run = document["stations"][joint]
        return float(np.interp(t, run["t"], run["q"]))

    video = []
    stills = {0.0: "start", 0.45: "lower", 1.0: "upper"}
    for index in range(frames):
        t = min(duration, index / fps * speed_up)
        data.qpos[:] = 0.0
        for joint in JOINTS:
            data.qpos[model.joint(joint).qposadr[0]] = angle(joint, t)
        mujoco.mj_kinematics(model, data)
        panels = []
        for name, view in cameras.items():
            camera = mujoco.MjvCamera()
            camera.lookat[:] = view["lookat"]
            camera.distance, camera.azimuth, camera.elevation = view["distance"], view["azimuth"], view["elevation"]
            renderer.update_scene(data, camera=camera)
            image = Image.fromarray(renderer.render())
            draw = ImageDraw.Draw(image)

            def label(xy, text, colour=(255, 255, 255)):
                draw.text(xy, text, fill=colour, font=font, stroke_width=2, stroke_fill=(0, 0, 0))
            if name == "rack":
                label((10, 8), f"One Dof Test Rack · sim twin · t = {t:5.1f} s ({speed_up:g}x)")
                label((10, size - 26), "orange = the two hard-stop bodies")
            else:
                run = document["stations"][name]
                q = angle(name, t)
                lower, upper = run["stops_rad"]
                at = "AT LOWER STOP" if abs(q - lower) < math.radians(0.5) else "AT UPPER STOP" if abs(q - upper) < math.radians(0.5) else "moving"
                label((10, 8), TITLES[name])
                label((10, 28), f"q = {q * DEG:8.2f}°   stops [{lower * DEG:.1f}°, {upper * DEG:.1f}°]")
                label((10, size - 26), at, (80, 230, 120) if at != "moving" else (200, 200, 200))
            panels.append(np.asarray(image))
        frame = np.concatenate(panels, axis=1)
        video.append(frame)
    renderer.close()
    out.mkdir(parents=True, exist_ok=True)
    _mp4(video, out / "rack_hardstops.mp4", fps)
    gif = [Image.fromarray(frame).resize((frame.shape[1] // 2, frame.shape[0] // 2)) for frame in video[:: max(1, fps // 10)]]
    gif[0].save(out / "rack_hardstops.gif", save_all=True, append_images=gif[1:], duration=100, loop=0)
    # stills at the moments worth comparing: the start, each station pressed on its lower stop, then on its upper stop
    for joint in JOINTS:
        run = document["stations"][joint]
        lower, upper = run["stops_rad"]
        q = np.asarray(run["q"])
        moments = {"lower": float(run["t"][int(np.argmin(q))]), "upper": float(run["t"][-1])}
        for label, t in moments.items():
            index = min(len(video) - 1, int(round(t / speed_up * fps)))
            Image.fromarray(video[index]).save(out / f"still_{joint}_{label}.png")
    Image.fromarray(video[0]).save(out / "still_start.png")
    print(f"wrote {out / 'rack_hardstops.mp4'} ({len(video)} frames), the gif and stills")


def _mp4(frames, path: Path, fps: int) -> None:
    """H.264 through the system ffmpeg, raw RGB on its stdin. WHY not imageio: the deployment's venv has no ffmpeg plugin."""
    import shutil
    import subprocess

    height, width = frames[0].shape[:2]
    command = [shutil.which("ffmpeg") or "ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{width}x{height}",
               "-r", str(fps), "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "26", "-movflags", "+faststart", str(path)]
    subprocess.run(command, input=b"".join(frame.tobytes() for frame in frames), check=True)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("step", choices=("runs", "render"))
    parser.add_argument("--out", type=Path, default=OUT)
    parser.add_argument("--deployment", type=Path, default=None, help="the one_dof_test_rack deployment folder (default: bam_ws main, else its lane)")
    args = parser.parse_args(argv)
    if args.step == "runs":
        runs(args.out)
    else:
        deployment = args.deployment or (DEPLOYMENT if (DEPLOYMENT / "description").is_dir() else DEPLOYMENT_LANE)
        render(args.out, deployment)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
