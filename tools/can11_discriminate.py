"""CAN 11's discriminating session (2026-11-30): the one real experiment that tells the refit's three hypotheses apart.

    python tools/can11_discriminate.py build --out DIR             # the twin-frame plan, the board-frame plan, the shift receipt (stdlib only)
    python tools/can11_discriminate.py rehearse --out DIR          # every step on the sealed twin (sysid world.json's hidden truth), in order
    python tools/can11_discriminate.py check --out DIR             # the runner's own load_plan + build_steps on the board-frame plan
The last two run under the pinned rack tree's venv (bam_rack_twin is imported from the interpreter running this), e.g.
    env -u VIRTUAL_ENV PYTHONPATH=/home/bam/sim2real/src /archive/datasets/bam_rig/rack_2026-11-29/can11_speed_sweep/tree_ba21eede/src/dev/bam_rack_twin/.venv/bin/python /home/bam/sim2real/tools/can11_discriminate.py rehearse --out DIR

WHY (sim2real_agent NOTES 2026-11-30, the refit of the first real calibrate(on="real")): the twin fails `twinned` at 3.22x with three
candidates. (1) friction and the integrator's stick-slip at low gain: 87 % of the held-out error is on kp 0.5, mostly fast (> 2 Hz);
(2) M4's 15.6 mrad gap is camera noise, not backlash; (3) cogging and torque scale (smaller). Plus the floor protocol gap: two of five
floor repeats started from another rest angle and were refused as different inputs. The session, in order:

- floor bracket A: an unscored primer, then 5 repeats of 11-29's floor tape slowed x3.1 to fit the speed limit
  (floor-s900x3: its waypoints and holds, moves 3.1x longer, its origin to 1e-6 rad), so every
  scored repeat starts where the previous one ended (its origin). The gate rule is unchanged (Zach's ruler call); the input is fixed.
- the gain x integrator grid: dither-s900 and multisine-s900 (11-29's samples tapes, their model feed-forward kept) and the velocity-mode
  friction plateaus plateaus-s900 / -s902, each at kp x 0.25 / 0.5 / 1 with the integral on (ilimit_scale 1, as 11-29) and off (0). If
  the low-gain error collapses with the integral off, hypothesis 1 is the integrator's stick-slip.
- the backlash probe, motor encoder only: kp x 0.25, integral off, a +-1.5 N.m feed-forward triangle (a viscous feed-forward b qd_target
  on a target whose speed is a +-0.02 rad/s triangle: FF = 75 x qd_target, 20 s period, two cycles), one step swinging up the side and one
  down, from where the joint rests (no origin, so no prelude kick). Where the motor torque crosses zero while the joint creeps, a real gap
  shows as a jump of the motor encoder at constant torque; no camera is read.
- the camera-latency step: three 0.15 rad minimum-jerk steps up and back (0.85 s legs, peak 0.33 rad/s, 1.5 s holds) from the bottom,
  the onsets sharp enough to time the D405 against the encoder independently of any gap fit.
- floor bracket B: primer + 5 repeats again (the T1 floor brackets the session, as 11-29's did).

Limits: commanded speed <= 0.35 rad/s, cap 4 N.m on every step, |tau| <= 2 N.m as rehearsed. Every moving step is followed by a 1 s pause
(the runner stops the board between steps). Built in the twin of record's Oct frame and shifted by one rotor turn (+0.628319 rad) into
today's board frame, as shift_plan.py did on 11-29: only origin_rad and model_gravity_bottom_rad are absolute.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
from pathlib import Path

SOURCE_PLAN = Path("/archive/datasets/bam_rig/rack_2026-11-29/sim2real_real/pendulum_can11-1129/plans/can11_fb.json")  # 11-29's, Oct frame
DELTA_RAD = 2 * math.pi * 0.1  # one rotor turn at rotor_to_output 0.1 (description rotor_rev_rad 0.6283185307179586)
ABSOLUTE_KEYS = ("origin_rad", "model_gravity_bottom_rad", "ff_gravity_bottom_rad")
DIGEST = "discriminate-1130"
VERSION = "sim2real.can11_discriminate/1"
KP_LEVELS = (0.25, 0.5, 1.0)
INTEGRAL = (1.0, 0.0)
GRID_TAPES = ("dither-s900", "multisine-s900", "plateaus-s900", "plateaus-s902")
PAUSE_S = 1.0
FLOOR_SLOW = 3.1
SPEED_LIMIT_RAD_S = 0.35
TORQUE_LIMIT_NM = 2.0
CAP_NM = 4.0
RATE_HZ = 100.0
# the backlash probe: FF = B x qd_target with qd_target a triangle of +-V, period P (the target creeps A = V P / 4 and back each cycle)
PROBE_V, PROBE_P, PROBE_CYCLES, PROBE_FF_NM = 0.02, 20.0, 2, 1.5
# the latency step
LATENCY_RAD, LATENCY_MOVE_S, LATENCY_HOLD_S, LATENCY_REPEATS = 0.15, 0.85, 1.5, 3
PLAN_HEADER = {"cameras": ["218622276036"], "camera_mode": "mp4", "width": 1280, "height": 720, "fps": 15, "countdown_s": 5}


def stamp(trajectory: str, run: str, split: str) -> dict[str, str]:
    return {"digest": DIGEST, "version": VERSION, "trajectory": trajectory, "run": run, "split": split, "mode": "fb"}


def source_steps(plan: dict) -> dict[str, dict]:
    """11-29's kp-1 step of each trajectory this session reuses (its tape, model feed-forward and origin), and the floor tape."""
    out = {}
    for step in plan["steps"]:
        run = (step.get("schedule") or {}).get("run", "")
        trajectory = (step.get("schedule") or {}).get("trajectory", "")
        if run == "floor-s900/fb/r1" or (trajectory in GRID_TAPES and run.endswith("/fb/kp1")):
            out[trajectory] = {k: v for k, v in step.items() if k not in ("label", "schedule")}
    missing = sorted((set(GRID_TAPES) | {"floor-s900"}) - set(out))
    if missing:
        raise SystemExit(f"{SOURCE_PLAN} has no {missing}")
    return out


def probe_samples(direction: int) -> list[float]:
    """The backlash probe's target (rad from where the joint rests): the integral of a +-PROBE_V triangle-wave speed, PROBE_CYCLES cycles,
    starting and ending at 0 with zero speed."""
    n = int(round(PROBE_P * PROBE_CYCLES * RATE_HZ))
    q, out = 0.0, [0.0]
    for k in range(n):
        phase = ((k + 0.5) / RATE_HZ / PROBE_P) % 1.0
        tri = 4 * phase if phase < 0.25 else 2 - 4 * phase if phase < 0.75 else 4 * phase - 4  # 0 -> 1 -> -1 -> 0
        q += direction * PROBE_V * tri / RATE_HZ
        out.append(round(q, 7))
    out[-1] = 0.0
    return out


def build(out: Path) -> dict:
    src = json.loads(SOURCE_PLAN.read_text())
    base = source_steps(src)
    steps: list[dict] = []

    def add(step: dict, label: str) -> None:
        steps.append({**step, "label": label})
        steps.append({"kind": "pause", "seconds": PAUSE_S})

    # WHY the floor tape slowed (its moves x FLOOR_SLOW, its holds kept): 11-29's floor-s900 commands 1.0 rad/s, past this session's
    # 0.35 rad/s limit; the floor is this session's own T1, so it needs the same tape in every repeat, not 11-29's speed
    floor = {**base["floor-s900"], "waypoints": ";".join(
        f"{q}:{float(move) * FLOOR_SLOW:.3f}:{hold}" for q, move, hold in (leg.split(":") for leg in base["floor-s900"]["waypoints"].split(";")))}

    def floor_bracket(name: str) -> None:
        add({**floor, "schedule": stamp("floor-s900x3", f"floor-s900x3/{name}/primer", "primer")}, f"floor-s900x3 {name} primer [unscored]")
        for r in range(1, 6):
            add({**floor, "schedule": stamp("floor-s900x3", f"floor-s900x3/{name}/r{r}", "floor")}, f"floor-s900x3 {name} r{r} [floor]")

    recentered = [0]

    # WHY a re-centre after every step that has no origin (rehearsed 2026-11-30): a velocity-mode friction step and the backlash probe
    # start where the joint rests and integrate from there, and the rests crept 0.12 rad up the swing over the plateaus on the sealed
    # twin (a range to 0.37 rad, past the +-0.33 rad schedule range). A waypoints step whose only content is its origin prelude puts the
    # joint back on the bottom, so the next step starts there.
    def recenter(after: str) -> None:
        recentered[0] += 1
        add({"kind": "waypoints", "can_id": 11, "cap_nm": CAP_NM, "waypoints": "0.0000:0.5:0.5", "origin_rad": base["dither-s900"]["origin_rad"],
             "kp_scale_cmd": 1.0, "kd_scale_cmd": 1.0, "ilimit_scale_cmd": 1.0,
             "schedule": stamp("recenter", f"recenter/{recentered[0]:02d}", "recenter")}, f"re-centre on the bottom after {after} [unscored]")

    floor_bracket("A")
    for trajectory in GRID_TAPES:
        for kp in KP_LEVELS:
            for ki in INTEGRAL:
                run = f"{trajectory}/fb/kp{kp:g}/ki{ki:g}"
                add({**base[trajectory], "kp_scale_cmd": kp, "ilimit_scale_cmd": ki, "schedule": stamp(trajectory, run, "grid")}, f"{run} [grid]")
                if base[trajectory]["kind"] == "friction":
                    recenter(run)
    for direction, name in ((1, "up"), (-1, "down")):
        add({"kind": "samples", "can_id": 11, "cap_nm": CAP_NM, "samples_q": probe_samples(direction), "kp_scale_cmd": 0.25, "kd_scale_cmd": 1.0,
             "ilimit_scale_cmd": 0.0, "ff_viscous_nm_per_rad_s": PROBE_FF_NM / PROBE_V, "ff_drive_torque_nm": 1.8,
             # the joint's envelope, as 11-29's samples steps carry it (the runner refuses a samples step without it)
             # and its predicted-torque check's model (model_*: checked, never sent; only ff_* terms are sent). WHY no model gravity: the
             # runner then needs an absolute origin, whose prelude move would carry the viscous feed-forward (clamped, but a kick); the
             # probe starts where the joint rests, and its +-0.1 rad creep is inside the check's own travel guard
             **{key: base["dither-s900"][key] for key in ("accel_limit_rad_s2", "torque_limit_nm", "model_inertia_kg_m2", "model_coulomb_nm")},
             "schedule": stamp("backlash-ff-triangle", f"backlash-ff-triangle/{name}/kp0.25/ki0", "backlash")},
            f"backlash FF triangle +-{PROBE_FF_NM:g} N.m {name} [backlash]")
        recenter(f"backlash-ff-triangle/{name}")
    legs = ";".join(f"{LATENCY_RAD:.4f}:{LATENCY_MOVE_S}:{LATENCY_HOLD_S};0.0000:{LATENCY_MOVE_S}:{LATENCY_HOLD_S}" for _ in range(LATENCY_REPEATS))
    add({"kind": "waypoints", "can_id": 11, "cap_nm": CAP_NM, "waypoints": legs, "origin_rad": base["dither-s900"]["origin_rad"], "kp_scale_cmd": 1.0,
         "kd_scale_cmd": 1.0, "ilimit_scale_cmd": 1.0, "schedule": stamp("latency-steps", "latency-steps/fb/kp1", "latency")}, "camera latency steps [latency]")
    floor_bracket("B")
    steps.pop()  # no pause after the last step
    # WHY rounded here (as the shift rounds): an absolute angle at 1e-6 rad round-trips through +-DELTA exactly; 11-29's carried 17 digits
    for step in steps:
        for key in ABSOLUTE_KEYS:
            if step.get(key) is not None:
                step[key] = round(float(step[key]), 6)
    plan = {**PLAN_HEADER, "steps": steps}
    out.mkdir(parents=True, exist_ok=True)
    (out / "plans").mkdir(exist_ok=True)
    twin_path, real_path = out / "plans" / "can11_discriminate_oct.json", out / "plans" / "can11_discriminate.json"
    twin_path.write_text(json.dumps(plan, indent=1) + "\n")
    shifted, moved = shift(plan, DELTA_RAD)
    real_path.write_text(json.dumps(shifted, indent=1) + "\n")
    back, _ = shift(json.loads(real_path.read_text()), -DELTA_RAD)
    round_trip = back == json.loads(twin_path.read_text())
    receipt = {"delta_rad": DELTA_RAD, "moved": moved, "keys": list(ABSOLUTE_KEYS), "round_trip_equal": round_trip,
               "source_plan": str(SOURCE_PLAN), "source_sha256": sha256(SOURCE_PLAN), "twin_plan": str(twin_path), "twin_sha256": sha256(twin_path),
               "real_plan": str(real_path), "real_sha256": sha256(real_path)}
    (out / "plans" / "can11_discriminate.shift.json").write_text(json.dumps(receipt, indent=1) + "\n")
    if not round_trip:
        raise SystemExit("REFUSED: the shifted plan does not shift back to the twin-frame plan")
    moving = [s for s in steps if s["kind"] != "pause"]
    print(f"{len(moving)} moving steps + {len(steps) - len(moving)} pauses; shifted {moved} absolute angles by {DELTA_RAD:+.6f}; round trip equal")
    print(f"real plan {real_path} sha256 {receipt['real_sha256']}")
    return receipt


def shift(plan: dict, delta: float) -> tuple[dict, int]:
    """The plan with every absolute angle moved by `delta` (rounded to 1e-6 as 11-29's shift_plan.py did); nothing else changes."""
    out, moved = json.loads(json.dumps(plan)), 0
    for step in out["steps"]:
        for key in ABSOLUTE_KEYS:
            if step.get(key) is not None:
                step[key] = round(float(step[key]) + delta, 6)
                moved += 1
    return out, moved


def sha256(path: Path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


# ------------------------------------------------------------------------------------------------ the runner's checks (pinned tree)


def check(out: Path) -> dict:
    from bam_rack_twin.hardware import experiments, session  # noqa: PLC0415

    real_path = out / "plans" / "can11_discriminate.json"
    plan, digest = session.load_plan(real_path)
    unknown = set(plan) - session.PLAN_KEYS
    if unknown:
        raise SystemExit(f"REFUSED by PLAN_KEYS: {sorted(unknown)}")
    steps = session.build_steps(plan, out / "check_out")
    total = sum(float(s.seconds or 0.0) for s in steps)
    peaks = []
    for s in steps:
        if s.kind == "pause":
            continue
        args = argparse.Namespace(**{**vars(s.arguments), "origin_rad": None})
        lo, hi, peak = experiments.schedule_extent(args)
        peaks.append((s.index + 1, s.kind, round(peak, 4), round(lo, 4), round(hi, 4)))
    worst = max(p[2] for p in peaks)
    result = {"plan": str(real_path), "sha256": digest, "steps": len(steps), "estimate_s": round(total, 1), "peak_cmd_qd_rad_s": worst,
              "per_step": peaks, "session_module": session.__file__}
    (out / "check.json").write_text(json.dumps(result, indent=1) + "\n")
    print(f"build_steps: {len(steps)} steps accepted, est {total:.0f} s, peak commanded |qd| {worst:.3f} rad/s (tape, prelude excluded); {session.__file__}")
    if worst > SPEED_LIMIT_RAD_S + 1e-9:
        raise SystemExit(f"REFUSED: a step commands {worst:.3f} rad/s > {SPEED_LIMIT_RAD_S}")
    return result


# ------------------------------------------------------------------------------------------------ the rehearsal on the sealed twin


def rehearse(out: Path, workers: int = 1, against: str = "truth") -> dict:
    """Every moving step of the twin-frame plan, in order, through the runner's own command code (experiments.schedule_for and
    model_feedforward via pendulum_twin.commands_for; a velocity kind's speed schedule as the runner sends it, position NaN), replayed on
    sysid's sealed world (world.json's hidden truth: sim2real's RealWorld.twin()) through sim2real's HardwareInterface replay. Each step
    starts where the last one came to rest after the runner's stop (a limp joint stays put inside its stiction band, else falls to its edge)."""
    import dataclasses  # noqa: PLC0415

    import numpy as np  # noqa: PLC0415
    from bam_rack_twin import pendulum_twin as pt  # noqa: PLC0415
    from bam_rack_twin.evidence import MODE_POSITION, OutputRun, RealRun, command_semantics  # noqa: PLC0415
    from bam_rack_twin.hardware import experiments, session  # noqa: PLC0415

    from sim2real import real  # noqa: PLC0415

    sysid_describe, oracle, _, _ = real._sysid()
    module, d = oracle.example_module("pendulum_can11"), sysid_describe.load("pendulum_can11")
    station = module._station_live()  # the board the real session plays on (pipeline._station_live), never the sealed sim's pin
    world = module.RealWorld(d)
    truth = {k.split(".", 1)[1]: v for k, v in world.truth.items()}
    twin = world.twin()
    if against != "truth":
        # the refit's fitted twin (calibration.json's M4 values), the closest model of the REAL rack: its torques and powers are the prediction
        fitted = {p["name"]: p["value"] for p in json.loads(Path(against).read_text())["parameters"]}
        twin = module.twin(fitted, "refit-M4")
        truth = fitted
    plan = json.loads((out / "plans" / "can11_discriminate_oct.json").read_text())
    gravity, bottom, fs = truth["gravity_nm"], truth["gravity_bottom_rad"], truth["frictionloss_nm"]
    band = math.asin(min(1.0, fs / gravity))
    q_rest = bottom - 0.012  # a start inside the band, where 11-29's first floor run found the joint relative to its tape origin
    rows, traces = [], {}
    for index, step in enumerate(plan["steps"]):
        if step["kind"] == "pause":
            continue
        values = session._defaults(step["kind"])
        for key, value in step.items():
            if key not in ("kind", "label", "schedule"):
                values[key] = session._coerce(step["kind"], key, value, values[key])
        args = argparse.Namespace(**values, kind=step["kind"])
        name = f"s{index + 1:02d}_{step['schedule']['run']}"
        if step["kind"] in experiments.VELOCITY_KINDS:
            schedule, duration, _ = experiments.schedule_for(args, q_rest)
            t = np.arange(int(math.floor(duration * RATE_HZ + 1e-9)) + 1) / RATE_HZ
            qd_t = np.array([schedule(float(x))[1] for x in t])
            semantics = command_semantics(step["kind"], {"cap_nm": args.cap_nm, "kp_scale": args.kp_scale_cmd, "kd_scale": args.kd_scale_cmd,
                                                         "ilimit_scale_cmd": args.ilimit_scale_cmd})
            n = t.size
            arrays = {"t": t, "wall": t + pt.SYNTHETIC_WALL_S, "q": np.full(n, q_rest), "q_target": np.full(n, np.nan), "qd_target": qd_t,
                      "ilimit_scale_cmd": np.full(n, float(args.ilimit_scale_cmd))}
            run = OutputRun(run=RealRun(name=name, kind=step["kind"], can_id=11, npz_path=Path("/nonexistent"), npz_sha256="", meta={}, arrays=arrays,
                                        semantics=semantics, problems=()),
                            station=station, t=t, q=station.output_angle(np.full(n, q_rest)), qd=np.zeros(n), tau=np.zeros(n),
                            q_target=np.full(n, np.nan), qd_target=station.output_angle(qd_t), mode=np.full(n, float(MODE_POSITION)),
                            fault=np.zeros(n), voltage=np.full(n, 36.0), maximum_torque_nm=station.output_torque(args.cap_nm))
            ff_peak = 0.0
        else:
            commands = pt.commands_for(args, q_rest)
            run = pt.synthetic_run(station, commands, name=name, kind=step["kind"], bus_v=36.0)
            ff = np.nan_to_num(commands.ff_model_nm) + commands.ff_viscous_nm_per_rad_s * commands.qd_target
            ff_peak = float(np.max(np.abs(ff)))
            if commands.ilimit_scale is not None and np.unique(commands.ilimit_scale).size == 1:
                run = dataclasses.replace(run, run=dataclasses.replace(run.run, semantics=dataclasses.replace(run.run.semantics,
                                                                                                            ilimit_scale=float(commands.ilimit_scale[0]))))
        rp = module.replay({name: run}, {"truth": twin}, workers=workers)[("truth", name)]
        qd_cmd = np.asarray(run.qd_target, float)
        tau, qd = np.asarray(rp.tau, float), np.asarray(rp.qd, float)
        mech = np.abs(tau * qd)
        elec = 0.90 * tau * qd + 0.406 * (1.366 * tau) ** 2
        end_q = float(rp.q[-1])
        # the runner stops the board: a limp joint stays inside its stiction band about the bottom, else falls to the band's edge
        offset = end_q - bottom
        q_rest = end_q if abs(offset) <= band else bottom + math.copysign(band, offset)
        rows.append({"step": index + 1, "run": step["schedule"]["run"], "kind": step["kind"], "seconds": round(float(rp.t[-1]), 2),
                     "start_q": round(float(rp.q[0]), 4), "end_q": round(end_q, 4), "end_qd": round(float(qd[-1]), 4),
                     "range_rad": [round(float(rp.q.min() - bottom), 4), round(float(rp.q.max() - bottom), 4)],
                     "peak_cmd_qd": round(float(np.nanmax(np.abs(qd_cmd))), 4), "peak_qd": round(float(np.max(np.abs(qd))), 4),
                     "peak_tau": round(float(np.max(np.abs(tau))), 3), "peak_ff": round(ff_peak, 3), "peak_mech_w": round(float(mech.max()), 3),
                     "peak_elec_w": round(float(elec.max()), 3), "finite": bool(np.isfinite(rp.q).all())})
        traces[name] = {"t": rp.t, "q": rp.q, "qd": rp.qd, "tau": rp.tau}
        r = rows[-1]
        print(f"{r['step']:3d} {r['run']:<40} {r['seconds']:6.1f} s  |qd| {r['peak_qd']:.3f} (cmd {r['peak_cmd_qd']:.3f})  |tau| {r['peak_tau']:.2f}  "
              f"P {r['peak_elec_w']:.2f} W  range {r['range_rad']}  end {r['end_q'] - bottom:+.4f}", flush=True)
    summary = {"world": "sysid/examples/pendulum_can11/world.json (sealed hidden truth)" if against == "truth" else against, "twin": twin.version, "bottom_rad": bottom,
               "band_rad": band, "steps": rows, "moving_s": round(sum(r["seconds"] for r in rows), 1),
               "peak_cmd_qd": max(r["peak_cmd_qd"] for r in rows), "peak_qd": max(r["peak_qd"] for r in rows),
               "peak_tau": max(r["peak_tau"] for r in rows), "peak_mech_w": max(r["peak_mech_w"] for r in rows),
               "peak_elec_w": max(r["peak_elec_w"] for r in rows), "all_finite": all(r["finite"] for r in rows),
               "velocity_steps": sum(r["kind"] == "friction" for r in rows)}
    folder = out / ("rehearsal" if against == "truth" else "rehearsal_refit")
    folder.mkdir(exist_ok=True)
    (folder / "rehearsal.json").write_text(json.dumps(summary, indent=1) + "\n")
    np.savez_compressed(folder / "traces.npz", **{f"{n.replace('/', '~')}|{k}": v for n, tr in traces.items() for k, v in tr.items()})
    print(json.dumps({k: v for k, v in summary.items() if k != "steps"}, indent=1))
    return summary


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("what", choices=("build", "rehearse", "check"))
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=1)
    parser.add_argument("--against", default="truth", help="rehearse: 'truth' (the sealed world) or a calibration.json (its fitted M4 twin)")
    args = parser.parse_args(argv)
    {"build": lambda: build(args.out), "check": lambda: check(args.out), "rehearse": lambda: rehearse(args.out, args.workers, args.against)}[args.what]()
    return 0


if __name__ == "__main__":
    sys.exit(main())
