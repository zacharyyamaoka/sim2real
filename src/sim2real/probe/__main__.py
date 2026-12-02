"""The probe-surfaces command line: run the demo cell in the kinematic sim, or open a saved result in the viewer.

    python -m sim2real.probe demo --out <folder> [--taps 9] [--noise-mm 0.05] [--seed 0]
    python -m sim2real.probe view <folder> [--port 0] [--host 127.0.0.1]

`demo` plans the conveyor cell (sim2real.probe.cell), touches its hidden truth with the geometric executor, fits, saves
<folder>/result.json and prints the result's one-line summary. `view` serves that folder in the viser viewer and
prints `READY http://127.0.0.1:<port>/`. Everything either does is also one Python call (probe_surfaces,
ProbeSurfacesResult.save / load / view), so a person and an agent have the same reach.
"""

from __future__ import annotations

import argparse
import sys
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


def run_demo(out: Path, *, taps: int = 9, noise_mm: float = 0.05, seed: int = 0):
    """The demo: probe_surfaces on conveyor_cell() with CELL_SURFACES (every tapped surface at `taps` taps), executed
    by geometric_executor(conveyor_cell_truth(), robot=Ur5eProbeArm(...), noise_m=noise_mm / 1000, seed=seed), the
    conveyor fitted as one model (CELL_MODEL) and then part by part; saved to `out`. Returns the
    ProbeSurfacesResult."""
    raise NotImplementedError("probe: run_demo (the conveyor cell in the kinematic sim, saved to a folder)")


def main(argv: list[str] | None = None) -> int:
    argv = sys.argv[1:] if argv is None else list(argv)
    args = parser().parse_args(argv)
    if args.command == "view":
        from . import viewer  # noqa: PLC0415  (viser only when the viewer is asked for)

        return viewer.main(argv)
    result = run_demo(args.out, taps=args.taps, noise_mm=args.noise_mm, seed=args.seed)
    print(result.summary())
    print(args.out / "result.json")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
