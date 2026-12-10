"""`hwi`: one command, from any cwd, for a hardware folder (robot_msgs hwc/1) on any backend it declares.

    hwi launch pendulum_can11 --backend mujoco                       # live table: component · channel · field · value · unit · age
    hwi launch pendulum_can11 --backend mujoco --seconds 3 --do "jog can11_hinge +2deg"
    hwi launch pendulum_can11 --backend remote --core-backend analytical --once
    hwi check  pendulum_can11 --backend kinematic                    # the conformance gates; exit 1 on any FAIL
    hwi verb   pendulum_can11 --backend kinematic jog can11_hinge +2deg
    hwi lock   pendulum_can11 [--check]                              # robot_msgs.control.hardware_folder lock / verify
    hwi show   pendulum_can11                                        # the folder, its datasheet ranges, its backends

A folder is a path, or a short name under $SIM2REAL_HARDWARE_FOLDERS (sim2real.paths). Every interface is built by
`HardwareInterface.from_hardware_folder` (sim2real.hwi.backends.connect); `--do` steps and `verb` call robot_msgs.control.verbs.
A simulated backend is ticked at real time: an enable() hold written every period, one `samples()` read per tick.

`--do` / `verb` steps: ``enable [joint...]``, ``disable [joint...]``, ``brake [joint...]``, ``zero <joint> [at]``,
``home [speed]``, ``jog <joint> <delta> [speed]``, ``set <key>=<value>...``. Quantities take a unit: ``+2deg``, ``0.1rad``,
``5mm``, ``0.2m``, ``30deg/s``; a bare number is SI. A jog / home without a speed runs at a tenth of the joint's datasheet top speed
(robotparts; sim2real.hardware.conformance.SPEED_FRACTION), never an agent-picked number.
"""

from __future__ import annotations

import argparse
import math
import re
import shlex
import sys
import time
from pathlib import Path
from typing import Any

import numpy as np

UNITS = {"deg": math.pi / 180.0, "°": math.pi / 180.0, "rad": 1.0, "mm": 1e-3, "m": 1.0, "deg/s": math.pi / 180.0, "rad/s": 1.0,
         "mm/s": 1e-3, "m/s": 1.0}
NUMBER = re.compile(r"^([+-]?(?:\d+\.?\d*|\.\d+)(?:[eE][+-]?\d+)?)\s*([a-zA-Z°/]*)$")
REDRAW_TTY_S = 0.1
REDRAW_PLAIN_S = 1.0


def resolve_folder(folder: str) -> Path:
    from .backends import resolve  # noqa: PLC0415

    return resolve(folder)


def quantity(text: str) -> float:
    """``"+2deg"`` -> 0.0349..., ``"5mm"`` -> 0.005, ``"0.3"`` -> 0.3 (SI)."""
    found = NUMBER.match(text.strip())
    if not found:
        raise ValueError(f"not a quantity: {text!r} (e.g. +2deg, 0.1rad, 5mm, 30deg/s)")
    value, unit = float(found.group(1)), found.group(2)
    if unit and unit not in UNITS:
        raise ValueError(f"unknown unit {unit!r} in {text!r}; known: {sorted(UNITS)}")
    return value * UNITS.get(unit, 1.0)


def _speed(hw: Any, joints: Any, given: str | None) -> float:
    if given is not None:
        return quantity(given)
    from ..hardware.conformance import jog_speed  # noqa: PLC0415

    found = [jog_speed(hw.hardware, joint) for joint in joints]
    missing = [source for speed, source in found if speed is None]
    if missing:
        raise ValueError(f"no datasheet speed to default to ({missing[0]}): name one, e.g. jog <joint> +2deg 10deg/s")
    return min(speed for speed, _ in found)


def run_step(hw: Any, step: str, hold: Any) -> tuple[Any, Any]:
    """One `--do` / `verb` step through robot_msgs.control.verbs; returns (the command to keep holding, what the verb returned)."""
    from robot_msgs.control import ServoCommand, verbs  # noqa: PLC0415

    words = shlex.split(step)
    if not words:
        raise ValueError("an empty step")
    verb, args = words[0], words[1:]
    if verb == "enable":
        out = verbs.enable(hw, args or None)
        return out, out
    if verb in ("disable", "brake"):
        out = getattr(verbs, verb)(hw, args or None)
        return out, out
    if verb == "zero":
        if not args:
            raise ValueError("zero <joint> [at]")
        out = verbs.zero(hw, args[0], quantity(args[1]) if len(args) > 1 else 0.0)
        return verbs.enable(hw), out
    if verb == "home":
        out = verbs.home(hw, speed=_speed(hw, hw.joint_names, args[0] if args else None))
        return verbs.enable(hw), out
    if verb == "jog":
        if len(args) < 2:
            raise ValueError("jog <joint> <delta> [speed]")
        joint, delta = args[0], quantity(args[1])
        names = tuple(hw.joint_names)
        start = dict(zip(hold.name, np.asarray(hold.position, dtype=float))) if hold is not None else {}
        measured = dict(zip(hw.read().name, hw.read().position))
        out = verbs.jog(hw, joint, delta, speed=_speed(hw, (joint,), args[2] if len(args) > 2 else None))
        target = {name: float(start.get(name, measured[name])) for name in names}
        target[joint] = float(measured[joint]) + delta
        command = ServoCommand(name=names, position=np.array([target[n] for n in names]), velocity=np.zeros(len(names)),
                               mode=("position",) * len(names))
        return command, out
    if verb == "set":
        values = {}
        for item in args:
            key, _, value = item.partition("=")
            if not value:
                raise ValueError(f"set <key>=<value>..., got {item!r}")
            values[key] = float(value) if re.fullmatch(r"[+-]?[\d.eE+-]+", value) else value
        out = verbs.set_config(hw, **values)
        return verbs.enable(hw), out
    raise ValueError(f"unknown step {verb!r}; steps: enable, disable, brake, zero, home, jog, set")


def _title(hw: Any, backend: str) -> str:
    folder = hw.hardware
    return (f"{folder.hardware.name} {folder.hardware.version} on {backend} ({hw.backend_name}) · {folder.content_hash[:19]} · "
            f"period {hw.period_s * 1e3:g} ms · {hw.status()}")


def launch(args: argparse.Namespace) -> int:
    from robot_msgs.control import samples, verbs  # noqa: PLC0415

    from .backends import connect  # noqa: PLC0415
    from .table import Live, render  # noqa: PLC0415

    options = {"core_backend": args.core_backend}
    with connect(args.folder, args.backend, **options) as hw:
        hold = verbs.enable(hw)
        for step in args.do or ():
            hold, out = run_step(hw, step, hold)
            print(f"# {step}: done", file=sys.stderr)
        live = Live(sys.stdout)
        if args.once:
            hw.write(hold)
            live.draw(render(samples(hw), time.time(), title=_title(hw, args.backend)))
            return 0
        period = hw.period_s
        started = time.monotonic()
        end = None if args.seconds is None else started + float(args.seconds)
        redraw = REDRAW_TTY_S if live.tty else REDRAW_PLAIN_S
        next_tick = next_draw = started
        rows = ()
        try:
            while end is None or time.monotonic() < end:
                hw.write(hold)
                rows = samples(hw)
                now = time.monotonic()
                if now >= next_draw:
                    live.draw(render(rows, time.time(), title=_title(hw, args.backend)))
                    next_draw = now + redraw
                next_tick += period
                pause = next_tick - time.monotonic()
                if pause > 0:
                    time.sleep(pause)
                elif pause < -1.0:  # a stall: re-anchor rather than burst to catch up
                    next_tick = time.monotonic()
        except KeyboardInterrupt:
            pass
        live.draw(render(rows or samples(hw), time.time(), title=_title(hw, args.backend)))
    return 0


def check(args: argparse.Namespace) -> int:
    from ..hardware import conformance  # noqa: PLC0415

    results = conformance.run(args.folder, args.backend, options={"core_backend": args.core_backend})
    failed = 0
    for result in results:
        verdict, expected = result["verdict"], result.get("expected_failure")
        label = f"{verdict} (expected: {expected})" if expected and verdict == "FAIL" else verdict
        if verdict == "FAIL" and not expected:
            failed += 1
        print(f"{result['gate']:<12} {label}")
        for item in result["measurements"]:
            mark = "ok " if item["outcome"] == "pass" else "BAD"
            value = item["value"]
            limits = "".join(f" {k} {item[k]}" for k in ("low", "high") if item.get(k) is not None)
            print(f"    {mark} {item['name']}: {value} {item.get('unit') or ''}{limits}".rstrip())
        evidence = result["evidence"]
        for key in ("reason", "error", "not_checked"):
            if evidence.get(key):
                value = evidence[key]
                if key == "not_checked":
                    value = "; ".join(f"{e['component']}.{e['field']} ({e['source']})" for e in value)
                    key = "NOT CHECKED"
                print(f"    {key}: {value}")
    ran = [r for r in results if r["verdict"] != "NA"]
    if not ran:
        print("nothing ran: every gate is NA on this backend", file=sys.stderr)
        return 3
    return 1 if failed else 0


def verb(args: argparse.Namespace) -> int:
    from robot_msgs.control import samples, verbs  # noqa: PLC0415

    from .backends import connect  # noqa: PLC0415
    from .table import render  # noqa: PLC0415

    with connect(args.folder, args.backend, core_backend=args.core_backend) as hw:
        hold = verbs.enable(hw)
        hold, out = run_step(hw, shlex.join(args.step), hold)
        print(f"# {shlex.join(args.step)} -> {out}")
        hw.write(hold)
        print(render(samples(hw), time.time(), title=_title(hw, args.backend)))
    return 0


def lock(args: argparse.Namespace) -> int:
    from robot_msgs.control import hardware_folder  # noqa: PLC0415

    return hardware_folder.main(["verify" if args.check else "lock", str(resolve_folder(args.folder))])


def show(args: argparse.Namespace) -> int:
    from robot_msgs.control import hardware_folder  # noqa: PLC0415

    from .backends import load  # noqa: PLC0415
    from .datasheet import ranges  # noqa: PLC0415
    from .table import display  # noqa: PLC0415

    path = resolve_folder(args.folder)
    code = hardware_folder.main(["show", str(path)])
    folder = load(path, verify=False)
    for spec in folder.flat().components:
        print(f"  {spec.name} datasheet ranges (robotparts):")
        for field, (low, high, unit, source) in ranges(spec).items():
            if low is None:
                print(f"    {field:<12} NOT CHECKED  {source}")
            else:
                lo, shown = display(low, unit)
                hi, _ = display(high, unit)
                print(f"    {field:<12} {lo} .. {hi} {shown}  ({source})")
    print("  backends: " + ", ".join(f"{name} -> {key}" for name, key in folder.hardware.backends.items()))
    return code


def parser() -> argparse.ArgumentParser:
    top = argparse.ArgumentParser(prog="hwi", description=__doc__.split("\n\n")[0],
                                  formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = top.add_subparsers(dest="command", required=True)

    def with_backend(p: argparse.ArgumentParser) -> None:
        p.add_argument("folder", help="a hardware folder path, or a short name under $SIM2REAL_HARDWARE_FOLDERS")
        p.add_argument("--backend", required=True, help="one of the folder's HARDWARE.backends (hwi show <folder>)")
        p.add_argument("--core-backend", default="kinematic", help="remote only: the backend the in-process core serves")

    p = sub.add_parser("launch", help="build the folder on a backend and stream the live table")
    with_backend(p)
    p.add_argument("--seconds", type=float, default=None, help="stream this long (default: until Ctrl-C)")
    p.add_argument("--once", action="store_true", help="one frame and exit")
    p.add_argument("--do", action="append", metavar="STEP", help='a verb step before streaming, e.g. "jog can11_hinge +2deg"')
    p.set_defaults(run=launch)
    p = sub.add_parser("check", help="run the conformance gates; exit 1 on any FAIL")
    with_backend(p)
    p.set_defaults(run=check)
    p = sub.add_parser("verb", help="one verb: enable | disable | brake | zero | home | jog | set")
    with_backend(p)
    p.add_argument("step", nargs=argparse.REMAINDER, help="e.g. jog can11_hinge +2deg")
    p.set_defaults(run=verb)
    p = sub.add_parser("lock", help="write the folder's hardware.lock.json (--check: verify it instead)")
    p.add_argument("folder")
    p.add_argument("--check", action="store_true")
    p.set_defaults(run=lock)
    p = sub.add_parser("show", help="the folder, its datasheet ranges and its backends")
    p.add_argument("folder")
    p.set_defaults(run=show)
    return top


def main(argv: list[str] | None = None) -> int:
    from robot_msgs.control import BackendUnavailable  # noqa: PLC0415

    args = parser().parse_args(argv)
    try:
        return int(args.run(args) or 0)
    except BackendUnavailable as error:
        print(f"BackendUnavailable: {error}", file=sys.stderr)
        return 2
    except (FileNotFoundError, KeyError, ValueError) as error:
        print(f"{type(error).__name__}: {error}", file=sys.stderr)
        return 2


__all__ = ["main", "parser", "quantity", "resolve_folder", "run_step"]
