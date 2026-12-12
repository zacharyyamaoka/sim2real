"""The pendulum's SHORT acceptance suite: one command, re-runnable, on the twin or on the real One Dof Test Rack, with a dated result.

    python -m sim2real.hardware.pendulum_short twin                      # the twin: every short gate measured on a simulated plant
    python -m sim2real.hardware.pendulum_short real                      # THE RACK MOVES: its sessions, then the same gates scored
    python -m sim2real.hardware.pendulum_short real --plan-only          # build the session plans and dry-run them; nothing moves
    python -m sim2real.hardware.pendulum_short real --sessions <out dir> # score sessions already flown (no motion)

The short suite (Zach, 2026-12-09: "close the pendulum by Friday Dec 11"): S1 identity, S2 board config, P1 gravity torque, S3 encoder
sign, S4 homes repeatably, S5 diagnostics clean over the run, P4 tracks at time factor 1.0, P5 speed ladder 0.1 -> 1.0 under the bus
maximum, S9 a 30 min sweep. The full 20-gate DAT (pendulum_acceptance, robot_skills' tree) is unchanged: this runs that same tree
twice with `only=` (the servo sub-assembly, whose S9 is isolated, then the pendulum) through the same driver and evaluators, and
adds a suite verdict over exactly these gates: green when all nine pass, red when one fails, amber otherwise. It is saved under
``$ROBOT_ACCEPTANCE/<deployment>/short/<stamp>.json`` (+ ``latest.json``); the twin's under the twin's root, never the robot's.

WHY the real path is the rack's own launcher (2026-12-09): the driver never sends a motion command (pendulum_acceptance's WHY); the
rack moves only through bam_rack_twin.hardware.rack_session (the one launcher every rack lane uses since 2026-12-02: the adapter and
bus lock, the real-time loop, the watchdog, the runner's guards) on the plans Lane D proved on 12-02 (holds, reboot + bring-up, sweep
homes, the CAN 11 speed sweep's tape). This module only sequences those sessions, slow first, and hands their out dirs to the driver.
"""

from __future__ import annotations

import json
import math
import os
import re
import subprocess
import sys
import time
from collections.abc import Iterable, Mapping
from pathlib import Path
from typing import Any

import numpy as np

from . import pendulum_acceptance as PA

SHORT = ("S1", "S2", "P1", "S3", "S4", "S5", "P4", "P5", "S9")
SUITES = {"short": SHORT}
SERVO_ONLY = tuple(g for g in SHORT if g.startswith("S"))  # the servo sub-assembly's run (S9 is isolated: measured here)
PENDULUM_ONLY = tuple(g for g in SHORT if g != "S9")  # the pendulum's run (servo S1-S5 in place, then P1 P4 P5)
DEPLOYMENT = "pendulum_can11"

LANE_D = Path(PA.LANE_D)
PLANS = LANE_D / "plans"
RECORD = LANE_D / "record/deployment_origin_main_da4b6c24a.json"  # the boards of record (CAN 11 kp 800 / kd 12 / ki 16000): S2 diffs it
RACK_DAY = Path(os.environ.get("RACK_SHORT_SUITE_ROOT", "/archive/datasets/bam_rig"))
D405 = "218622276036"  # the rack D405 facing CAN 11's plate (S3's camera of record)
CAMERA_TRACK = LANE_D / "camera_track.py"
CAMERA_PYTHON = Path("/home/bam/bam_ws/src/core/sim2real/.venv/bin/python")
HOLD_RACK = Path(os.environ.get("HOLD_RACK", "/home/bam/arm_motion_bench/outputs/pendulum/HOLD_RACK"))
OWNER = "Rack pendulum short suite (CAN 11)"
LADDER = (0.1, 0.25, 0.5, 0.75, 1.0)  # PA.SPEEDS: robot_skills WarmUpSpeedRamp's rungs
S9_MIN_S = 30 * 60.0
# processes that drive the rack (another session, the old bench runner, a tracking agent's runner): any one live refuses the suite
FOREIGN = re.compile(r"bam_rack_twin\.hardware\.(rack_session|session)|arm_motion_bench.*pendulum|trajectory_tracking_agent.*(real|rack)"
                     r"|pendulum_acceptance run .*--backend rack")


# =========================================================================== the verdict over the suite's gates
def suite_rows(servo, pendulum) -> list[dict]:
    """One row per short gate: its tree status, measurements and evidence (S9 from the servo run, the rest from the pendulum's)."""
    rows = []
    for gate in SHORT:
        result, planned = (servo, gate) if gate == "S9" else (pendulum, gate if gate.startswith("P") else f"servo.{gate}")
        row = result.gate(planned)
        rows.append({"gate": gate, "id": planned, "title": row.title, "stage": row.stage, "status": row.status,
                     "measurements": [dict(m) for m in row.measurements], "evidence": dict(row.evidence)})
    return rows


def suite_verdict(statuses: Iterable[str]) -> str:
    """green: every gate passed; red: any failed; amber: otherwise (a not_run or partial is never a pass). No gate at all: red."""
    statuses = list(statuses)
    if not statuses or len(statuses) != len(SHORT):
        return "red"
    if "fail" in statuses:
        return "red"
    return "green" if all(s == "pass" for s in statuses) else "amber"


def results_root(mode: str) -> Path:
    if mode == "twin":
        return Path(os.environ.get("ROBOT_ACCEPTANCE") or PA.TWIN_RESULTS).expanduser()
    return Path(os.environ.get("ROBOT_ACCEPTANCE") or "~/.local/share/robot_acceptance").expanduser()


def score(robot, *, deployment: str = DEPLOYMENT, save: bool = True, direct: bool = False, extra: Mapping[str, Any] | None = None) -> dict:
    """Run the short suite's two partial trees on `robot` (a pendulum_acceptance driver) and return (and save) the suite result.

    `direct`: also ask every short gate of the driver directly (dat_rack.py's second pass), so a gate the tree never reached (an earlier
    stage not green) still shows its measured number beside its tree status. The verdict is the tree's."""
    from robot_skills.tasks.acceptance import run_acceptance_test  # noqa: PLC0415

    started = time.time()
    servo = run_acceptance_test((f"{deployment}/servo", "servo"), robot=robot, only=SERVO_ONLY, save=save)
    pendulum = run_acceptance_test((deployment, "pendulum"), robot=robot, only=PENDULUM_ONLY, save=save)
    rows = suite_rows(servo, pendulum)
    if direct:
        for row in rows:
            asked = robot.run_gate(row["id"])
            row["direct"] = {"status": asked["status"], "measurements": asked.get("measurements") or [],
                             "evidence": {k: v for k, v in (asked.get("evidence") or {}).items() if isinstance(v, (str, int, float, bool, type(None)))}}
    verdict = suite_verdict(r["status"] for r in rows)
    stamp = time.strftime("%Y-%m-%dT%H-%M-%SZ", time.gmtime())
    out = {"schema": "pendulum-short-suite/1", "suite": "short", "gates": list(SHORT), "deployment": deployment, "mode": servo.mode,
           "verdict": verdict, "counts": {s: sum(r["status"] == s for r in rows) for s in ("pass", "fail", "partial", "not_run")},
           "stamp": stamp, "duration_s": round(time.time() - started, 3), "unit": pendulum.unit,
           "runs": {"servo": {"stamp": servo.stamp, "verdict": servo.verdict}, "pendulum": {"stamp": pendulum.stamp, "verdict": pendulum.verdict}},
           "rows": rows, **dict(extra or {})}
    if save:
        folder = results_root(servo.mode) / deployment / "short"
        folder.mkdir(parents=True, exist_ok=True)
        text = json.dumps(out, indent=1, default=_json_default)
        (folder / f"{stamp}.json").write_text(text)
        (folder / "latest.json").write_text(text)
        out["saved"] = str(folder / f"{stamp}.json")
    return out


def _json_default(value: Any) -> Any:
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, np.ndarray):
        return value.tolist()
    return str(value)


def run_twin(*, faults: Iterable[str] = (), sim: str = "analytical", save: bool = True, deployment: str = DEPLOYMENT) -> dict:
    """The short suite on the twin (`faults`: gate ids whose physical fault is injected into the twin)."""
    robot = PA.driver(deployment, "twin", faults=list(faults), sim=sim)
    return score(robot, deployment=deployment, save=save, extra={"injected": list(faults), "sim": sim})


# =========================================================================== the real rack: plans
def _load(path: Path) -> dict:
    return json.loads(Path(path).read_text())


def camera_present(serial: str = D405) -> bool:
    """Is the rack D405 enumerated on USB (sysfs serial)? S3 on the rack needs its track; without it S3 is not_run, never a pass."""
    return any(p.read_text().strip() == serial for p in Path("/sys/bus/usb/devices").glob("*/serial") if p.is_file())


def _no_cameras(plan: dict, keep: bool) -> dict:
    out = dict(plan)
    if not keep:
        out["cameras"] = []
    return out


def ladder_step(base: Mapping[str, Any], fraction: float) -> dict:
    """The 1.0x tape (0 -> -180 -> 0 deg, 0.5 s per leg; the CAN 11 speed sweep v2 rung Lane D's P4 flew on 12-02) slowed to
    `fraction`: the same samples played 1/fraction times longer (100 Hz), every other field kept (the plan's accel and torque
    envelope stays the description's; the runner's preflight re-checks each sample against it)."""
    q = np.asarray(base["samples_q"], float)
    t = np.arange(len(q)) / 100.0
    slow = np.arange(0.0, t[-1] + 1e-9, 0.01 * fraction)
    samples = np.interp(slow, t, q)
    leg = 0.5 / fraction
    step = dict(base)
    step["samples_q"] = [round(float(v), 6) for v in samples]
    step["label"] = (f"pendulum_can11 short suite P5 ladder f{fraction:g}: 0 -> -180 -> 0 deg, {leg:g} s per leg "
                     f"({float(np.max(np.abs(np.diff(samples)))) * 100:.2f} rad/s peak)")
    return step


def build_plans(folder: Path, *, camera: bool) -> dict[str, Path]:
    """The suite's session plans, written to `folder` (the archive keeps them beside their sessions): holds (P1, S3's track, the
    frame before the reboot), bringup (the homes after it: READY), s4 (five sweep homes), ladder (P4 / P5: 0.1 -> 1.0) and s9."""
    folder.mkdir(parents=True, exist_ok=True)
    holds = _no_cameras(_load(PLANS / "dat_holds_can11.json"), camera)
    bringup = _no_cameras(_load(PLANS / "dat_b_can11.json"), False)
    s4 = _load(PLANS / "dat_s4_sweep_can11.json")
    p4 = _load(PLANS / "dat_p4_can11_sweep_rt.json")
    tape = [s for s in p4["steps"] if s["kind"] == "samples"][-1]
    assert "0.5 s per leg" in tape["label"], tape["label"]  # the 1.0x rung (Station tape_leg_s 0.5)
    ladder = {k: v for k, v in p4.items() if k != "steps"}
    ladder.update(cameras=[], escalate=True, steps=[])
    for fraction in LADDER:
        if ladder["steps"]:
            ladder["steps"].append({"kind": "pause", "seconds": 2.0})
        ladder["steps"].append(ladder_step(tape, fraction))
    # S9: three sweep homes, a 0.1x tape every ~40 s for 30 min, three sweep homes (dat_s9_can15_f0.1_v3's shape on CAN 11's own home
    # and tape): S9's drift is the mean of the end group against the start group, its span >= 30 min
    home = next(s for s in s4["steps"] if s["kind"] == "gravity")
    slow = ladder_step(tape, 0.1)
    home_s, tape_s, gap_s = 4 * home["amplitude_rad"] / home["speed_rad_s"], len(slow["samples_q"]) / 100.0, 30.0
    duty = max(1, math.ceil((S9_MIN_S + 90.0 - 6 * (home_s + 2.0)) / (tape_s + gap_s)))
    steps: list[dict] = []
    for end, count in (("start", 3), (None, duty), ("end", 3)):
        for k in range(count):
            if steps:
                steps.append({"kind": "pause", "seconds": 2.0 if end else gap_s})
            if end:
                steps.append(dict(home, label=f"pendulum_can11 short suite S9 sweep home {end} {k + 1}/3: HomePendulumBottom's sweep "
                                              f"(+-20 deg at 2 deg/s, cap 3 N.m)"))
            else:
                steps.append(dict(slow, label=f"pendulum_can11 short suite S9 duty f0.1 {k + 1}/{duty}"))
    s9 = {**{k: v for k, v in s4.items() if k != "steps"}, "cameras": [], "escalate": True, "realtime_loop": 1, "steps": steps}
    plans = {"holds": holds, "bringup": bringup, "s4": s4, "ladder": ladder, "s9": s9}
    out = {}
    for name, plan in plans.items():
        path = folder / f"short_{name}_can11.json"
        path.write_text(json.dumps(plan, indent=1))
        out[name] = path
    return out


# =========================================================================== the real rack: guards, sessions, the reboot
def runner_python() -> Path:
    return PA.RACK_TREE / "src/dev/bam_rack_twin/.venv/bin/python"


def dry_run(plan: Path) -> dict:
    """The rack launcher's own dry run of a plan (its estimate and refusals), in the runner tree; moves nothing."""
    code = ("import json,sys; from pathlib import Path; from bam_rack_twin.hardware import rack_session as R; "
            "print(json.dumps(R.Host().dry_run(Path(sys.argv[1])), default=str))")
    done = subprocess.run([str(runner_python()), "-c", code, str(plan)], capture_output=True, text=True, timeout=300,
                          env={k: v for k, v in os.environ.items() if k != "VIRTUAL_ENV"}, cwd=PA.RACK_TREE / "src/dev/bam_rack_twin")
    if done.returncode != 0:
        return {"refused": (done.stderr.strip().splitlines() or ["?"])[-1][:400]}
    return json.loads(done.stdout.strip().splitlines()[-1])


def foreign_holders() -> list[str]:
    """Live processes that drive the rack (another session or runner), never this one."""
    done = subprocess.run(["ps", "-eo", "pid=,args="], capture_output=True, text=True)
    mine = {os.getpid(), os.getppid()}
    return [line.strip()[:200] for line in done.stdout.splitlines()
            if FOREIGN.search(line) and int(line.split(None, 1)[0]) not in mine and "pendulum_short" not in line]


def guards(st: PA.Station) -> list[str]:
    """Why the rack must not move now ([] = clear): HOLD_RACK set, another rack process live, the board not stopped, faulted, silent
    or off its supply window (the rack's 24 V brick has tripped before on braking energy)."""
    why = []
    if HOLD_RACK.exists():
        why.append(f"{HOLD_RACK} is set: {HOLD_RACK.read_text().strip()[:200]!r}")
    why += [f"a rack process is live: {p}" for p in foreign_holders()]
    rows = PA.board_io("q", st)
    if not rows:
        why.append(f"CAN {st.can_id} does not answer on fdcanusb {st.adapter} (bus busy, or the rack is unpowered: its 24 V supply)")
    else:
        last = rows[-1]
        if last["mode"] != 0 or last["fault"] != 0:
            why.append(f"CAN {st.can_id} is not stopped and healthy at rest: {last}")
        low, high = st.bus_window_v
        if not low <= last["voltage"] <= high:
            why.append(f"CAN {st.can_id} bus {last['voltage']} V is outside the record's [{low}, {high}] V (the rack's own 24 V supply)")
    return why


def launch(plan: Path, out: Path, *, fraction: float, max_session_s: float | None = None) -> dict:
    """One rack session through the rack's launcher, in its own systemd unit (rig.slice), waited for: its receipt."""
    unit = f"short-suite-{out.name}-{time.strftime('%H%M%S', time.gmtime())}".replace("_", "-")
    log = out.with_name(out.name + ".launcher.out")
    command = ["systemd-run", "--user", "--slice=rig.slice", "--collect", "--wait", f"--unit={unit}", "-p", "MemorySwapMax=0",
               "--setenv=PYTHONUNBUFFERED=1", "-p", f"StandardOutput=append:{log}", "-p", f"StandardError=append:{log}",
               "env", "-u", "VIRTUAL_ENV", str(runner_python()), "-m", "bam_rack_twin.hardware.rack_session", "--station", "can11",
               "--plan", str(plan), "--out", str(out), "--owner", OWNER, "--speed-fraction", f"{fraction:g}", "--wait-max-s", "600"]
    if max_session_s:
        command += ["--max-session-s", f"{max_session_s:.0f}"]
    print(f"{_now()} launch {plan.name} -> {out}", flush=True)
    done = subprocess.run(command, capture_output=True, text=True, cwd=PA.RACK_TREE / "src/dev/bam_rack_twin")
    receipt_path = out.with_name(out.name + ".receipt.json")
    receipt = _load(receipt_path) if receipt_path.is_file() else {}
    tail = log.read_text().strip().splitlines()[-1:] if log.is_file() else []
    receipt.setdefault("launcher_rc", done.returncode)
    receipt["launcher_tail"] = tail[0][:400] if tail else done.stderr[-400:]
    print(f"{_now()} done {out.name}: {receipt.get('outcome', receipt['launcher_tail'])}", flush=True)
    return receipt


def session_complete(out: Path) -> bool:
    try:
        doc = _load(out / "session.json")
    except (OSError, ValueError):
        return False
    return doc.get("status") == "complete"


def reboot_receipt(st: PA.Station, path: Path, *, before: Path, after: Path) -> dict:
    """S8 / READY evidence: the board's position and boot stamp before, a `d reset` of the stopped board, the same after, classified by
    robot_diagnostics' classify_boot (Lane D's reboot_check.py, through rack_board_io's woken transport)."""
    from robot_diagnostics.stock.boot import BootStamp, classify_boot  # noqa: PLC0415  WHY lazy: the checks layer sits above

    receipt: dict[str, Any] = {"schema": "rack-reboot-check/1", "can_id": st.can_id, "before_session": str(before), "after_session": str(after),
                               "started_utc": _now(), "via": "sim2real.hardware.rack_board_io (usb wake) + d reset"}
    receipt["q_before"] = PA.board_io("q", st) or []
    receipt["before"] = PA.board_io("stamp", st, count=3) or []
    if not receipt["before"]:
        receipt["verdict"] = "NOT_RUN: no boot stamp before (bus busy or board silent)"
    else:
        receipt["reboot_sent_utc"] = _now()
        receipt["act"] = PA.board_io("reboot", st)
        time.sleep(3.0)
        receipt["after"] = PA.board_io("stamp", st, count=3) or []
        receipt["q_after"] = PA.board_io("q", st) or []
        if not receipt["after"]:
            receipt["verdict"] = "UNKNOWN: no boot stamp after the reboot"
        else:
            decision = classify_boot(BootStamp.from_dict(receipt["before"][-1]), BootStamp.from_dict(receipt["after"][0]))
            receipt["verdict"], receipt["decision"] = decision.verdict.value, decision.to_dict()
    receipt["finished_utc"] = _now()
    path.write_text(json.dumps(receipt, indent=1, default=str))
    print(f"{_now()} reboot CAN {st.can_id}: {receipt['verdict']}", flush=True)
    return receipt


def camera_track(session: Path, out: Path) -> Path | None:
    done = subprocess.run([str(CAMERA_PYTHON), str(CAMERA_TRACK), str(session), str(out), "--serial", D405, "--can-id", "11"],
                          capture_output=True, text=True, timeout=1800)
    return out if done.returncode == 0 and out.is_file() else None


def _now() -> str:
    return time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())


def run_real(*, plan_only: bool = False, sessions_dir: Path | None = None, save: bool = True) -> dict:
    """The short suite on the real rack: guards, then each session slow first (holds, reboot, bring-up, sweep homes, the 0.1 -> 1.0
    ladder, 30 min of S9), stopping at the first session that does not complete; then the driver scores what was flown."""
    st = PA.station(DEPLOYMENT)
    if sessions_dir is None:
        day = RACK_DAY / f"rack_{time.strftime('%Y-%m-%d', time.gmtime())}"
        folder = day / f"short_suite_{time.strftime('%H%M%S', time.gmtime())}"
    else:
        folder = Path(sessions_dir)
    camera = camera_present()
    names = {k: folder / f"can11_{k}" for k in ("holds", "bringup", "s4", "ladder", "s9")}
    receipt_path = folder / "s8_reboot_can11.json"
    log: dict[str, Any] = {"folder": str(folder), "camera": {"serial": D405, "present": camera}, "sessions": {}, "blocked": []}
    if sessions_dir is None:
        plans = build_plans(folder / "plans", camera=camera)
        log["plans"] = {k: str(v) for k, v in plans.items()}
        dry = {k: dry_run(v) for k, v in plans.items()}
        log["dry_run"] = {k: {"estimate_s": d.get("estimate_s"), "steps": d.get("steps"), "refused": d.get("refused")} for k, d in dry.items()}
        refused = {k: d["refused"] for k, d in dry.items() if d.get("refused")}
        if refused:
            log["blocked"].append(f"a plan's dry run refused: {refused}")
        if plan_only or refused:
            print(json.dumps(log, indent=1, default=str))
            return log
        blockers = guards(st)
        if blockers:
            log["blocked"] += blockers
            print(json.dumps(log, indent=1, default=str))
            return log
        # slow first: 0.1x holds and homes, the reboot, the homes after it, the sweep homes, then the ladder 0.1 -> 1.0, then S9 at 0.1x
        order = [("holds", 0.1, None), ("reboot", None, None), ("bringup", 0.1, None), ("s4", 0.1, None), ("ladder", 1.0, None),
                 ("s9", 0.1, float(dry["s9"]["estimate_s"]) + 600.0)]
        for name, fraction, cap in order:
            if name == "reboot":
                log["sessions"]["reboot"] = reboot_receipt(st, receipt_path, before=names["holds"], after=names["bringup"]).get("verdict")
                if log["sessions"]["reboot"] != "REBOOTED":
                    log["blocked"].append(f"the reboot did not classify REBOOTED: {log['sessions']['reboot']}")
                    break
                continue
            receipt = launch(plans[name], names[name], fraction=fraction, max_session_s=cap)
            log["sessions"][name] = {"outcome": receipt.get("outcome"), "launcher_tail": receipt.get("launcher_tail")}
            if not session_complete(names[name]):
                log["blocked"].append(f"session {name} did not complete: {receipt.get('outcome') or receipt.get('launcher_tail')}")
                break
    sessions: dict[str, Path] = {}
    if names["holds"].is_dir():
        sessions["P1"] = names["holds"]
    if receipt_path.is_file():
        sessions["S8"] = receipt_path
    for gate, name in (("S4", "s4"), ("P4", "ladder"), ("P5", "ladder"), ("S9", "s9")):
        if names[name].is_dir():
            sessions[gate] = names[name]
    track = folder / "can11_holds_track.json"
    if camera and names["holds"].is_dir() and (track.is_file() or camera_track(names["holds"], track)):
        sessions["S3"] = track
    elif not camera:
        log["blocked"].append(f"S3 needs the rack D405 {D405}: not connected (USB), so the holds session recorded no track")
    log["scored_sessions"] = {k: str(v) for k, v in sessions.items()}
    robot = PA.driver(DEPLOYMENT, "rack", record=RECORD, sessions=sessions, evidence_dir=folder / "evidence")
    result = score(robot, save=save, direct=True, extra={"rack": log})
    return result


# =========================================================================== command line
def _main(argv: list[str] | None = None) -> int:
    import argparse  # noqa: PLC0415

    parser = argparse.ArgumentParser(prog="python -m sim2real.hardware.pendulum_short", description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="verb", required=True)
    twin = sub.add_parser("twin", help="the short suite on the twin")
    twin.add_argument("--sim", choices=("analytical", "mujoco"), default="analytical")
    twin.add_argument("--fault", action="append", default=[], help="inject this gate's fault into the twin; repeatable")
    twin.add_argument("--no-save", action="store_true")
    real = sub.add_parser("real", help="the short suite on the rack (THE RACK MOVES unless --plan-only or --sessions)")
    real.add_argument("--plan-only", action="store_true", help="build and dry-run the plans; nothing moves")
    real.add_argument("--sessions", type=Path, help="a short_suite_<HHMMSS> folder already flown: score it (no motion)")
    real.add_argument("--no-save", action="store_true")
    args = parser.parse_args(argv)
    if args.verb == "twin":
        os.environ.setdefault("ROBOT_ACCEPTANCE", str(PA.TWIN_RESULTS))
        from robot_behaviour_tree import session  # noqa: PLC0415

        session.STATE_ROOT = PA.TWIN_STATE
        out = run_twin(faults=args.fault, sim=args.sim, save=not args.no_save)
    else:
        out = run_real(plan_only=args.plan_only, sessions_dir=args.sessions, save=not args.no_save)
        if "rows" not in out:
            return 2
    print(f"short suite {out['deployment']} mode={out['mode']} {out['verdict'].upper()} {out['counts']} {out['duration_s']:g} s"
          + (f"  saved {out['saved']}" if out.get("saved") else ""))
    for row in out["rows"]:
        failing = [m for m in row["measurements"] if m.get("outcome") != "pass"]
        why = row["evidence"].get("reason") or "; ".join(f"{m['name']}={m.get('value')}" for m in failing)
        direct = row.get("direct")
        extra = "" if not direct or direct["status"] == row["status"] else f"  [asked directly: {direct['status']}]"
        print(f"    {row['gate']:4s} {row['status']:8s} {why[:150]}{extra}")
    for why in (out.get("rack") or {}).get("blocked", []):
        print(f"    BLOCKED: {why}")
    return 0 if out["verdict"] == "green" else 1


if __name__ == "__main__":
    raise SystemExit(_main())


__all__ = ["LADDER", "PENDULUM_ONLY", "SERVO_ONLY", "SHORT", "SUITES", "build_plans", "camera_present", "guards", "ladder_step",
           "run_real", "run_twin", "score", "suite_rows", "suite_verdict"]
