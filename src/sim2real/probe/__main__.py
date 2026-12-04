"""The probe-surfaces command line: run the demo cell in the kinematic sim, or open a saved result in the viewer.

    python -m sim2real.probe demo --out <folder> [--taps 9] [--noise-mm 0.05] [--seed 0]
    python -m sim2real.probe view <folder> [--port 0] [--host 127.0.0.1]

`demo` plans the conveyor cell (robot_probe.examples.conveyor_cell) with the UR5e below (sim2real.probe.arm), touches
its hidden truth with robot_probe's geometric executor, fits, saves <folder>/result.json, the run's timestamped trace
(<folder>/trace.npz, robot_probe.trace) and its Rerun playback (<folder>/trace.rrd, robot_probe.rrd), and prints the
plan, the result and where they are. `view` serves that folder in robot_probe's viser viewer ("Open in Rerun" opens
the trace.rrd) and prints `READY http://127.0.0.1:<port>/`.

WHY the demo stays here while the API moved to robot_probe (2026-12-04): it needs a real arm, and the UR5e copy
(arm.py) is built on robot_reach, a leaf robot_probe may not import; sim2real is outer and may import both. Everything either does is also one Python call (probe_surfaces,
ProbeSurfacesResult.save / load / view), so a person and an agent have the same reach.
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

__all__ = ["main", "parser", "run_demo"]


def parser() -> argparse.ArgumentParser:
    """The command line's shape: `demo --out <folder> [--taps N] [--noise-mm X] [--seed S]` and
    `view <folder> [--port 0] [--host 127.0.0.1]`. parse_args gives `.command` ("demo" | "view") and its options."""
    top = argparse.ArgumentParser(prog="python -m sim2real.probe",
                                  description="Probe the surfaces of a scene: plan, touch, fit, look.")
    commands = top.add_subparsers(dest="command", required=True)
    demo = commands.add_parser("demo", help="the conveyor cell in the kinematic sim: plan, touch the hidden truth, "
                                            "fit, save")
    demo.add_argument("--out", type=Path, required=True, help="folder the result is saved in (result.json)")
    demo.add_argument("--taps", type=int, default=9, help="taps per tapped surface (3, 9, 16, 32 …; default 9)")
    demo.add_argument("--noise-mm", type=float, default=0.05, help="contact noise, mm (default 0.05)")
    demo.add_argument("--seed", type=int, default=0, help="the noise seed (default 0)")
    look = commands.add_parser("view", help="open a saved result in the viser viewer")
    look.add_argument("folder", type=Path, help="a folder a result was saved in (or its result.json)")
    look.add_argument("--port", type=int, default=0, help="0 picks a free port (default)")
    look.add_argument("--host", default="127.0.0.1")
    return top


def _robot_reach_parts():
    """robot_reach's colour maps and URDF mesh resolver for robot_probe's viewer (robot_probe.viewer_parts says why
    they are passed in), or robot_probe's own copies when robot_reach is not on the path."""
    from robot_probe.viewer_parts import DEFAULT_PARTS, ViewerParts  # noqa: PLC0415

    try:
        from robot_reach.codes import COLORMAPS, colormap_rgb  # noqa: PLC0415
        from robot_reach.urdf import resolve_mesh  # noqa: PLC0415
    except ImportError:
        return DEFAULT_PARTS
    return ViewerParts(COLORMAPS, colormap_rgb, resolve_mesh)


def write_playback(out: Path, result, arm) -> tuple[Path, Path | None]:
    """The run's timestamped trace (out/trace.npz) and its Rerun playback (out/trace.rrd; None with a note on stderr
    when rerun-sdk is not installed here). The trace's timing is SIMULATED (robot_probe.trace says how)."""
    from robot_probe.trace import probe_trace  # noqa: PLC0415

    trace = probe_trace(result.plan, result.contacts, robot=arm)
    trace_path = trace.save(out)
    try:
        from robot_probe.rrd import write_rrd  # noqa: PLC0415

        rrd_path = write_rrd(Path(out) / "trace.rrd", result, trace, branch=arm)
    except ImportError as error:
        print(f"demo: no Rerun playback written ({error}); pip install 'robot-probe[rerun]'", file=sys.stderr)
        rrd_path = None
    return trace_path, rrd_path


def run_demo(out: Path, *, taps: int = 9, noise_mm: float = 0.05, seed: int = 0, playback: bool = True):
    """The demo: probe_surfaces on conveyor_cell() with CELL_SURFACES (every tapped surface at `taps` taps), executed
    by geometric_executor(conveyor_cell_truth(), robot=Ur5eProbeArm(...), noise_m=noise_mm / 1000, seed=seed), the
    conveyor fitted as one model (CELL_MODEL) and then part by part; saved to `out`. Returns the
    ProbeSurfacesResult.

    The arm plans on the NOMINAL scene (its links are kept clear of what the CAD says) and the executor touches the
    hidden truth through the same arm copy, so every contact carries the joint angles it was read at. With `playback`,
    also out/trace.npz and out/trace.rrd (write_playback)."""
    result, _, arm = _timed_demo(taps=taps, noise_mm=noise_mm, seed=seed)
    result.save(out)
    if playback:
        write_playback(out, result, arm)
    return result


def _timed_demo(*, taps: int, noise_mm: float, seed: int):
    """The demo's run, and the wall-clock of its three stages (plan = until the executor is called, execute = that
    call, fit = after it returns), in seconds. The times are printed, never stored: they are not the run's data."""
    from robot_probe import geometric_executor, probe_surfaces  # noqa: PLC0415  (robot_probe and robot_reach
    from robot_probe.examples.conveyor_cell import (CELL_MODEL, cell_surfaces, conveyor_cell,  # noqa: PLC0415
                                                    conveyor_cell_truth)  # only when the demo is asked for)

    from .arm import Ur5eProbeArm  # noqa: PLC0415

    if taps < 1:
        raise ValueError(f"demo: --taps must be at least 1, got {taps}")
    if not (noise_mm >= 0.0 and math.isfinite(noise_mm)):
        raise ValueError(f"demo: --noise-mm must be a finite number >= 0, got {noise_mm}")
    nominal, truth = conveyor_cell(), conveyor_cell_truth()
    arm = Ur5eProbeArm(nominal)
    touch = geometric_executor(truth, robot=arm, noise_m=noise_mm * 1e-3, seed=seed)
    marks: list[float] = []

    def execute(plan):
        marks.append(time.perf_counter())
        contacts = touch(plan)
        marks.append(time.perf_counter())
        return contacts

    started = time.perf_counter()
    result = probe_surfaces(nominal, cell_surfaces(taps), execute=execute, robot=arm, model=CELL_MODEL,
                            robot_view=arm.view(), truth=truth,
                            name=f"conveyor cell, {taps} taps, {noise_mm:g} mm noise, seed {seed}")
    finished = time.perf_counter()
    return result, (marks[0] - started, marks[1] - marks[0], finished - marks[1]), arm


def main(argv: list[str] | None = None) -> int:
    argv = sys.argv[1:] if argv is None else list(argv)
    args = parser().parse_args(argv)
    if args.command == "view":
        from robot_probe import viewer  # noqa: PLC0415  (viser only when the viewer is asked for)

        return viewer.main(argv, parts=_robot_reach_parts(), prog="python -m sim2real.probe")
    result, (plan_s, execute_s, fit_s), arm = _timed_demo(taps=args.taps, noise_mm=args.noise_mm, seed=args.seed)
    path = result.save(args.out)
    started = time.perf_counter()
    trace_path, rrd_path = write_playback(args.out, result, arm)
    playback_s = time.perf_counter() - started
    plan = result.plan
    print(plan.describe(branch=arm))
    print()
    print(result.summary())
    print(f"plan: {len(plan.taps)} taps, {len(plan.swipes)} swipes, {len(plan.legs)} legs, ok {plan.ok}; "
          f"{sum(skip.points for skip in plan.skipped)} points skipped on "
          f"{len({(skip.element, skip.face) for skip in plan.skipped})} faces; "
          f"executed: {len(result.contacts.contacts)} contacts, {len(result.contacts.missed)} missed, "
          f"{len(result.contacts.failed)} failed")
    print(f"wall-clock: plan {plan_s:.2f} s, execute {execute_s:.2f} s, fit {fit_s:.2f} s (the cell's dimensions are "
          f"ASSUMED: robot_probe.examples.conveyor_cell)")
    print()
    print(result.table())
    if plan.skipped:
        print()
        print("skipped (what the arm cannot touch, and why)")
        for skip in plan.skipped:
            print(f"  {skip.element}:{skip.face}  {skip.points} points  {skip.reason}")
    print()
    print(path)
    print(f"{trace_path}  ({playback_s:.1f} s to trace and write; SIMULATED timing: robot_probe.trace)")
    if rrd_path is not None:
        print(rrd_path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
