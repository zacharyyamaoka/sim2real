"""Homing replays: one full-arm homing episode on the bam_fb_v2 twin, re-run with its whole trace and written as a Rerun recording that
opens laid out on the failure (or the clean home) - the arm on its real visual mesh over the belt, each joint's commanded vs measured
angle, its speed against the ceiling and its torque against the cap it was commanded with, the routine's steps on the timeline, and the
moment it went wrong marked in plain words. Sim only.

WHY (Zach, /rate bad 2026-12-07, on a report that explained a wrist overspeed in words): "instead of using words to explain the issues,
its better to actually do a [replay] of the real data. and show me in a viewer like rerun". bam_ws .claude/feedback.md carries the rule.

Two halves, two Pythons (as routine_media / tools/homing_routine_rrd.py): the twin's Python has MuJoCo and no Rerun, data_recorder's venv
has the house Rerun (rerun-sdk 0.40, robot_msgs.viz.rerun) and no MuJoCo, so ``record`` writes the episode as JSON and ``render`` turns
it into the .rrd::

    <twin python> docs/homing_replay.py record --seed 20261206 --index 7 --out trace.json [--row ROW] [--every 2]
    env -u VIRTUAL_ENV /home/bam/data_recorder/.venv/bin/python -I docs/homing_replay.py render trace.json out.rrd \
        --caption "..." --joints J2,C1 [--event-step "W1 park"]

The arm is robot_msgs' stock ``robot=`` path (Rerun's own URDF loader on the bundle's bam_fb_v2.urdf, every tree joint from the twin's
qpos); the extra series go through its ``plots=`` / ``events=``. Only the layout is this file's: the 3D view and the steps on the left, the
offending joints' speed and torque on the right, the time cursor looping just before the event.
"""

from __future__ import annotations

import argparse
import json
import math
import random
import re
import sys
from pathlib import Path

ROLES = ("J1", "J2", "C1", "W1", "W2", "W3", "CLAW")
STOCK_ROW = "park_first+witness+J1 @ READY"
BENCH_SEED = 20261206
URDF_NAME = "urdf/bam_fb_v2.urdf"
BEFORE_S = 3.0  # how far before the event the loop starts (s on the twin's clock)
AFTER_S = 1.5
PLOT_BEFORE_S, PLOT_AFTER_S = 10.0, 5.0  # the plots' time window around the event
WAYPOINT = re.compile(r" \(waypoint \d+ of \d+\)")


# ------------------------------------------------------------------------------------------------------------------------ record (twin)

def bench_start(seed: int, index: int) -> dict:
    """Start ``index`` of the homing lanes' seeded bench (homing_claw_down_runs/bench_homing.py ``starts``, copied so a replay needs no
    lane folder): index 0 = routine_ruler grid cell 19 (READY, W1 +30, W2 -90, W3 0, claw 75, J1 0); 1.. = the five-bar at READY +- 3 deg,
    W1 / W2 uniform in +-150 deg, W3 in +-120, the claw in [5, 75], J1 in [0, 6]."""
    from sim2real.sim.homing import routine_ruler as ruler  # noqa: PLC0415

    if index == 0:
        return dict(ruler.grid_cells()[19], name="cell 19 (READY W1 +30 W2 -90 W3 0 claw 75 J1 0)")
    rng = random.Random(seed)
    j2, c1 = ruler.FIVEBAR_LEVELS["READY"]
    start = None
    for k in range(1, index + 1):
        w = (rng.uniform(-150, 150), rng.uniform(-150, 150), rng.uniform(-120, 120))
        start = {"j2_deg": j2 + rng.uniform(-3, 3), "c1_deg": c1 + rng.uniform(-3, 3), "wrist_deg": tuple(round(v, 2) for v in w),
                 "claw_deg": round(rng.uniform(5, 75), 2), "knee": -1, "j1_deg": round(rng.uniform(0, 6), 2), "family": "READY nbhd"}
        start["name"] = (f"nbhd {k}: J2 {start['j2_deg']:.2f} C1 {start['c1_deg']:.2f} W {start['wrist_deg']} claw {start['claw_deg']} "
                         f"J1 {start['j1_deg']}")
        start["cell"] = {"bench": k}
    return start


def record(seed: int, index: int, row: str = STOCK_ROW, every: int = 2) -> dict:
    """The episode with its trace (every ``every``-th 10 ms tick) and each URDF tree joint's angle from the twin's qpos (rad)."""
    import mujoco  # noqa: PLC0415

    from sim2real.sim.homing import fullarm_home as fh  # noqa: PLC0415
    from sim2real.sim.homing import fullarm_plant as fp  # noqa: PLC0415
    from sim2real.sim.homing import routine_check as rc  # noqa: PLC0415

    from sim2real.sim.homing import fullarm_routine as fr  # noqa: PLC0415

    if row not in fr.ROWS and row in fr.EXPERIMENTAL_ROWS:
        fr.ROWS[row] = fr.EXPERIMENTAL_ROWS[row]  # an experimental row runs as the bench ran it (--spec): registered in this process only
    start = bench_start(seed, index)
    job = {"cell_index": index, "cell": start, "environment": "nominal", "rows": [row]}
    report = rc.run_job(job, branch=False, trace_every=every, keep_trace=True, plant_overrides={"log_qpos": True})[0]
    trace = report.pop("trace", None)
    if trace is None:
        raise RuntimeError(f"no trace: {report.get('refused_start') or report.get('outcome')}")
    model = fp.FullArmHomingPlant(**rc.plant_kwargs("nominal")).rig.model  # the episode's own model (routine_media.traced)
    tree = [model.joint(j).name for j in range(model.njnt) if model.jnt_type[j] in (mujoco.mjtJoint.mjJNT_HINGE, mujoco.mjtJoint.mjJNT_SLIDE)]
    address = {name: int(model.joint(name).qposadr[0]) for name in tree}
    qpos = trace.pop("qpos")
    data = mujoco.MjData(model)
    mujoco.mj_kinematics(model, data)
    base = model.body("base_link").id
    finger = model.body("moving_finger").id
    rotation, origin = data.xmat[base].reshape(3, 3).copy(), data.xpos[base].copy()
    claw = []  # the claw (moving_finger's origin) in base_link's frame at every sample: where the replay's camera looks
    for q in qpos:
        data.qpos[:] = q
        mujoco.mj_kinematics(model, data)
        claw.append([round(float(v), 4) for v in rotation.T @ (data.xpos[finger] - origin)])
    roles = [fp.ROLE[j] for j in trace["joints"]]
    summary = {k: report.get(k) for k in ("outcome", "outcome_class", "covered", "time_s", "zero_error_deg", "peak_speed_deg_s",
                                          "speed_ceiling_deg_s", "witness_deg", "notes", "start", "stalls")}
    return {"seed": seed, "index": index, "row": row, "start": start["name"], "roles": roles, **trace,
            "claw_in_base_m": claw, "urdf_joints": {name: [round(float(q[a]), 5) for q in qpos] for name, a in address.items()},
            "base_in_world": {"position_m": [float(v) for v in data.xpos[base]], "quat_wxyz": [float(v) for v in data.xquat[base]]},
            "belt_box_world": {"centre_m": [fp.BELT_CENTRE_M[0], fp.BELT_CENTRE_M[1], -fp.BELT_HALF_M[2]], "half_m": list(fp.BELT_HALF_M)},
            "urdf": str(fh.v2_root() / URDF_NAME), "sim2real_src": str(Path(fp.__file__).resolve().parents[2]), "report": summary}


# ---------------------------------------------------------------------------------------------------------------- the event (pure)

def find_event(trace: dict, event_step: str | None = None) -> tuple[float, str, str | None]:
    """(t, what happened in plain words, the joint it happened to or None) - the moment a replay opens on.

    In order: ``event_step`` (the first sample of the step that starts with it), a runaway trip (its own time), a powered joint over
    its speed ceiling (its worst sample, as a multiple of the ceiling: the twin reports peaks, the replay shows where), and else the episode's end (a refusal or an
    abort happens on the last sample; a clean home ends there)."""
    t, roles = trace["t"], trace["roles"]
    outcome = (trace.get("report") or {}).get("outcome") or ""
    ceiling = (trace.get("report") or {}).get("speed_ceiling_deg_s") or {}
    if event_step:
        k = next((k for k, name in enumerate(trace["step"]) if name.startswith(event_step)), None)
        if k is not None:
            return t[k], f"step begins: {trace['step'][k]}", None
    trip = re.search(r"at t ([0-9.]+) s", outcome)
    if trip:
        joint = re.search(r"runaway: (\w+)", outcome)
        return float(trip.group(1)), outcome, joint.group(1) if joint else None
    speeds, caps = trace.get("velocity_deg_s") or [], trace.get("cap_nm") or []
    worst = None  # (how far over, k, i): the powered sample furthest over its joint's ceiling
    first = {}
    for k, row in enumerate(speeds):
        for i, value in enumerate(row):
            limit = ceiling.get(roles[i])
            if value is None or limit is None or not caps or caps[k][i] is None or abs(value) <= limit:
                continue
            first.setdefault(i, k)
            if worst is None or abs(value) / limit > worst[0]:
                worst = (abs(value) / limit, k, i)
    if worst is not None:
        _, k, i = worst
        role = roles[i]
        peak = ((trace.get("report") or {}).get("peak_speed_deg_s") or {}).get(role)
        # WHY the twin's own peak beside the sample's: the recording keeps every ``every``-th 10 ms tick, the twin checks every tick
        return t[k], (f"{role} at {abs(speeds[k][i]):.0f} deg/s, over its {ceiling[role]:.1f} deg/s speed ceiling while powered "
                      f"(the twin's peak {peak:.0f} deg/s; first over at t {t[first[i]]:.2f} s) in step '{trace['step'][k]}'"), role
    return t[-1], outcome or "end", None


# ---------------------------------------------------------------------------------------------------------------- render (Rerun)

def _base_frame(trace: dict, point_world: list[float]) -> list[float]:
    """A world point (m) in the URDF's base_link frame."""
    import numpy as np  # noqa: PLC0415

    w, x, y, z = trace["base_in_world"]["quat_wxyz"]
    rotation = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                         [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                         [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
    return (rotation.T @ (np.asarray(point_world) - np.asarray(trace["base_in_world"]["position_m"]))).tolist()


def _column(rows: list, i: int, scale: float = 1.0) -> list[float]:
    return [math.nan if row is None or row[i] is None else float(row[i]) * scale for row in rows]


def render(trace: dict, out: Path, *, caption: str, joints: list[str], event_step: str | None = None, title: str | None = None,
           label: str | None = None) -> dict:
    """``trace`` (from ``record``) as ``out`` (.rrd). Returns what it marked (event time, text, joint)."""
    import numpy as np  # noqa: PLC0415
    import rerun as rr  # noqa: PLC0415
    import rerun.blueprint as rrb  # noqa: PLC0415
    from robot_msgs.trajectory import JointTrajectory  # noqa: PLC0415
    from robot_msgs.viz import rerun as rmr  # noqa: PLC0415

    t = np.asarray(trace["t"], dtype=float)
    t0 = float(t[0])
    roles = trace["roles"]
    ceiling = (trace.get("report") or {}).get("speed_ceiling_deg_s") or {}
    event_t, event_text, event_joint = find_event(trace, event_step)
    focus = list(dict.fromkeys(([event_joint] if event_joint else []) + joints))

    # the arm: every URDF tree joint, from the twin's own pose
    names = list(trace["urdf_joints"])
    traj = JointTrajectory(t=t, joint_names=tuple(names), positions=np.asarray([trace["urdf_joints"][n] for n in names]).T)

    # per role: commanded vs measured (motor side, deg), speed vs ceiling (deg/s), torque vs cap (N.m)
    position, speed, torque = {}, {}, {}
    for i, role in enumerate(roles):
        position[f"{role} angle [deg]"] = {"commanded": _column(trace["setpoint_deg"], i), "measured": _column(trace["motor_deg"], i)}
        limit = ceiling.get(role)
        speed[f"{role} speed [deg/s] vs its {limit or 0:.1f} ceiling"] = {
            "speed": _column(trace["velocity_deg_s"], i), "ceiling +": [limit or math.nan] * len(t), "ceiling -": [-(limit or math.nan)] * len(t)}
        cap = _column(trace["cap_nm"], i)
        torque[f"{role} torque [N.m] vs its cap"] = {"torque": _column(trace["effort_nm"], i), "cap +": cap, "cap -": [-c for c in cap]}

    # the steps (each change) and the event, on the timeline
    events, previous = [], None
    for k, name in enumerate(trace["step"]):
        name = WAYPOINT.sub("", name)  # one line per step, not per waypoint of a walk
        if name and name != previous:
            events.append((float(t[k]), f"step: {name}"))
        previous = name or previous
    events.append((float(event_t), f"EVENT: {event_text}"))
    for stall in (trace.get("report") or {}).get("stalls") or []:
        if isinstance(stall, dict) and stall.get("t_s") is not None:
            events.append((float(stall["t_s"]), f"stall: {stall.get('joint')} at {stall.get('link_deg')} deg"))

    plots = {"Position": position, "Speed": speed, "Torque": torque}
    stream = rr.RecordingStream(rmr.APPLICATION_ID, recording_id=f"homing-replay-{trace['seed']}-{trace['index']}-{out.stem}")
    blueprint = _blueprint(trace, focus, roles, event_t - t0, title or out.stem.replace("_", " "), caption)
    label = label or re.split(r" \(|, over|: the|;", event_text)[0][:60]
    stream.save(str(out), default_blueprint=blueprint)
    rmr.log(traj, "twin", recording=stream, robot=trace["urdf"], ghosts=False, events=events, plots=plots)

    # the belt and the event, in the arm's base frame; the caption and the step running, as one note at the playhead
    frame = rr.CoordinateFrame("twin/base_link")
    belt = trace["belt_box_world"]
    stream.log("/world/twin/belt", rr.Boxes3D(centers=[_base_frame(trace, belt["centre_m"])], half_sizes=[belt["half_m"]],
                                              colors=[[60, 62, 66, 200]], fill_mode="solid"), frame, static=True)
    stream.set_time(rmr.TIMELINE, duration=0.0)
    stream.log("/world/twin/event", rr.Clear(recursive=False))
    stream.set_time(rmr.TIMELINE, duration=float(event_t - t0))
    stream.log("/world/twin/event", rr.Points3D([[0.0, 0.0, 0.0]], labels=[label], colors=[[220, 30, 30]], radii=[0.02]),
               rr.CoordinateFrame("twin/moving_finger"))
    stream.log("/events/event", rr.TextLog(event_text, level=rr.TextLogLevel.ERROR))
    previous = None
    for k, name in enumerate(trace["step"]):
        if name != previous:
            stream.set_time(rmr.TIMELINE, duration=float(t[k] - t0))
            stream.log("/notes/now", rr.TextDocument(_note(trace, caption, name, event_text, float(t[k]) >= event_t), media_type="text/markdown"))
            previous = name
    stream.set_time(rmr.TIMELINE, duration=float(event_t - t0))
    stream.log("/notes/now", rr.TextDocument(_note(trace, caption, previous_step(trace, event_t), event_text, True), media_type="text/markdown"))
    stream.flush()
    stream.disconnect()
    report = trace.get("report") or {}
    return {"event_t_s": event_t, "event": event_text, "joint": event_joint, "focus": focus, "caption": caption, "label": label,
            "seed": trace["seed"], "index": trace["index"], "row": trace["row"], "outcome_class": report.get("outcome_class"),
            "peak_speed_deg_s": report.get("peak_speed_deg_s")}


def write_index(folder: Path, rerun_binary: str) -> Path:
    """index.html beside the recordings: per episode its sentence, its screenshot at the event and the one line that opens it (each
    <name>.rrd with the <name>.json ``render`` printed and the <name>.png taken at its event)."""
    import html  # noqa: PLC0415

    cards = []
    for meta in sorted(folder.glob("*.json")):
        info = json.loads(meta.read_text())
        rrd, png = meta.with_suffix(".rrd"), meta.with_suffix(".png")
        command = f"{rerun_binary} {rrd}"
        cards.append(f"""<section><h2>{html.escape(meta.stem.replace("_", " "))}</h2>
<p>{html.escape(info["caption"])}</p>
<pre><code>{html.escape(command)}</code></pre>
<p class="meta">event at t {info["event_t_s"]:.2f} s: {html.escape(info["event"])} · seed {info["seed"]} index {info["index"]} · row
<code>{html.escape(info["row"])}</code></p>
<a href="{png.name}"><img src="{png.name}" alt="{html.escape(meta.stem)} in the Rerun viewer at its event"></a></section>""")
    page = f"""<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>Homing replays</title><style>
:root {{ --bg: #fff; --ink: #1d1d1f; --muted: #666; --code: #f2f2f4; }}
@media (prefers-color-scheme: dark) {{ :root {{ --bg: #141416; --ink: #ececec; --muted: #9a9a9a; --code: #232327; }} }}
body {{ background: var(--bg); color: var(--ink); font: 15px/1.5 system-ui, sans-serif; max-width: 1200px; margin: 0 auto; padding: 16px; }}
pre {{ background: var(--code); padding: 8px 10px; overflow-x: auto; border-radius: 6px; }} img {{ width: 100%; border-radius: 6px; }}
.meta {{ color: var(--muted); font-size: 13px; }} section {{ margin: 0 0 40px; }}
</style></head><body><h1>Homing replays: the twin's recorded runs in Rerun</h1>
<p>Each recording opens in the native Rerun viewer laid out on its moment: the bam_fb_v2 arm on its real mesh over the belt (left), the
offending joints' speed against the red ceiling and torque against the red cap (right), the steps and the event below, playing a loop
from 3 s before the event at half speed (click the loop button to see the whole run). The screenshots are the viewer itself, headless,
at the event. Built by sim2real <code>docs/homing_replay.py</code>.</p>
{"".join(cards)}</body></html>"""
    out = folder / "index.html"
    out.write_text(page)
    return out


def previous_step(trace: dict, at: float) -> str:
    """The last named step running at ``at`` (a trip's last sample can fall between two phases)."""
    named = [trace["step"][k] for k, s in enumerate(trace["t"]) if s <= at and trace["step"][k]]
    return named[-1] if named else ""


def _note(trace: dict, caption: str, step: str, event_text: str, after: bool) -> str:
    report = trace.get("report") or {}
    lines = [f"**{caption}**", "", f"step running: **{step or '(between phases)'}**", "",
             f"outcome: {report.get('outcome_class')} - {(report.get('outcome') or '')[:220]}",
             f"start: seed {trace['seed']} index {trace['index']} ({trace['start']}) · row `{trace['row']}`"]
    if after:
        lines += ["", f"**EVENT:** {event_text}"]
    return "\n".join(lines)


def _blueprint(trace: dict, focus: list[str], roles: list[str], event_s: float, title: str, caption: str):
    import rerun as rr  # noqa: PLC0415
    import rerun.blueprint as rrb  # noqa: PLC0415
    from robot_msgs.viz import rerun as rmr  # noqa: PLC0415

    # WHY a window on the event (not the whole run): the plots open on what the 3D view is replaying
    window = rrb.TimeRange(start=rrb.TimeRangeBoundary.absolute(seconds=max(0.0, event_s - PLOT_BEFORE_S)),
                           end=rrb.TimeRangeBoundary.absolute(seconds=event_s + PLOT_AFTER_S))

    def strip(tab: str, role: str, name: str) -> rrb.TimeSeriesView:
        index = roles.index(role)
        root = f"/plots/{tab}/{index}"
        red = rr.SeriesLines.from_fields(colors=[[220, 40, 40]], widths=[1.5])
        grey = rr.SeriesLines.from_fields(colors=[[150, 150, 150]], widths=[1.0])
        overrides = {f"{root}/ceiling": red, f"{root}/ceiling_": red, f"{root}/cap": red, f"{root}/cap_": red}
        overrides = {**overrides, **{f"{root}/{k}": red for k in ("ceiling_+", "ceiling_-", "cap_+", "cap_-")}}
        overrides[f"{root}/commanded"] = grey
        return rrb.TimeSeriesView(origin="/", contents=[f"{root}/**"], name=f"{role} {name}", overrides=overrides,
                                  plot_legend=rrb.PlotLegend(visible=True, corner="RightBottom"), axis_x=rrb.TimeAxis(link="Independent", view_range=window))

    focus_views = []
    for role in focus:
        focus_views += [strip("speed", role, "speed [deg/s] (red: ceiling)"), strip("torque", role, "torque [N.m] (red: cap)")]
    every = {tab: rrb.Vertical(*(strip(tab, role, label) for role in roles), name=name)
             for tab, label, name in (("position", "angle [deg] (grey: commanded)", "All: angle"), ("speed", "speed [deg/s]", "All: speed"),
                                      ("torque", "torque [N.m]", "All: torque"))}
    # WHY on the claw at the event (the first cut framed the whole cell and the wrist was a few pixels): the camera looks at where the
    # claw is when it goes wrong, from the side (the five-bar's plane), far enough back that the five-bar stays in view
    look = [-0.15, 0.0, -0.35]
    if trace.get("claw_in_base_m"):
        k = min(range(len(trace["t"])), key=lambda k: abs(trace["t"][k] - trace["t"][0] - event_s))
        look = [0.65 * v for v in trace["claw_in_base_m"][k]]  # between the claw and the shoulder: the whole arm in view
    eye = [look[0] - 0.35, look[1] - 0.95, look[2] + 0.25]  # the five-bar moves in its x-z plane: from -y, a side view, wrist end
    world = rrb.Spatial3DView(origin="/", contents=["/world/twin/**"], name=title,
                              eye_controls=rrb.EyeControls3D(position=eye, look_target=look, eye_up=[0, 0, 1]))
    left = rrb.Vertical(world, rrb.TextDocumentView(origin="/notes/now", name="what is happening"),
                        rrb.TextLogView(origin="/events", name="steps and the event"), row_shares=[6, 2, 2])
    right = rrb.Tabs(rrb.Vertical(*focus_views, name="the event: " + ", ".join(focus)), *every.values(), active_tab=0)
    begin = max(0.0, event_s - BEFORE_S)
    return rrb.Blueprint(
        rrb.Horizontal(left, right, column_shares=[1, 1]),
        rrb.BlueprintPanel(state="collapsed"), rrb.SelectionPanel(state="collapsed"),
        # WHY a loop over the event (Zach: show the moment, not the whole run): the viewer opens playing BEFORE_S before the event to
        # AFTER_S after it, slowed down; the whole run is one click away (loop off)
        rrb.TimePanel(state="expanded", timeline=rmr.TIMELINE, play_state="playing", loop_mode="selection", playback_speed=0.5,
                      time_selection=rr.encodings.AbsoluteTimeRange(min=round(begin * 1e9), max=round((event_s + AFTER_S) * 1e9))),
        collapse_panels=False,
    )


# ------------------------------------------------------------------------------------------------------------------------------- CLI

def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = parser.add_subparsers(dest="command", required=True)
    rec = sub.add_parser("record", help="run the episode on the twin and write its trace (the twin's Python)")
    rec.add_argument("--seed", type=int, default=BENCH_SEED)
    rec.add_argument("--index", type=int, required=True)
    rec.add_argument("--row", default=STOCK_ROW)
    rec.add_argument("--every", type=int, default=2)
    rec.add_argument("--out", type=Path, required=True)
    idx = sub.add_parser("index", help="write index.html beside rendered recordings")
    idx.add_argument("folder", type=Path)
    idx.add_argument("--rerun", default="/home/bam/data_recorder/.venv/bin/rerun")
    ren = sub.add_parser("render", help="write the trace as a Rerun recording (data_recorder's Python)")
    ren.add_argument("trace", type=Path)
    ren.add_argument("out", type=Path)
    ren.add_argument("--caption", required=True)
    ren.add_argument("--joints", default="", help="the joints to put beside the arm, e.g. W1,CLAW")
    ren.add_argument("--event-step", default=None)
    ren.add_argument("--title", default=None)
    ren.add_argument("--label", default=None, help="the short words on the 3D marker (default: the event's first clause)")
    args = parser.parse_args(argv)
    if args.command == "record":
        trace = record(args.seed, args.index, args.row, args.every)
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(trace, default=float))
        print(json.dumps({k: trace["report"].get(k) for k in ("outcome_class", "outcome", "peak_speed_deg_s")}, default=str))
        return 0
    if args.command == "index":
        print(write_index(args.folder, args.rerun))
        return 0
    trace = json.loads(args.trace.read_text())
    marked = render(trace, args.out, caption=args.caption, joints=[j for j in args.joints.split(",") if j], event_step=args.event_step,
                    title=args.title, label=args.label)
    print(json.dumps({"rrd": str(args.out), **marked}))
    return 0


if __name__ == "__main__":
    sys.exit(main())
