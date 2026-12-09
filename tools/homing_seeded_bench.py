"""The homing lanes' seeded bench: a full-arm homing row from 100 seeded READY-neighbourhood starts on the MuJoCo twin, one JSON line per
start, and the table those lines make. Sim only.

Starts (seed ``--seed``, docs/homing_replay.py ``bench_start`` draws the same): index 0 = routine_ruler grid cell 19 (READY, W1 +30,
W2 -90, W3 0, claw 75, J1 0 - the power-on sim's seed-11 trip); 1..99 = the five-bar at READY +- 3 deg, W1 / W2 uniform in +-150 deg, W3
in +-120, the claw in [5, 75], J1 in [0, 6]. The twin then lets the unpowered arm fall where it falls (the plant's reset).

    python tools/homing_seeded_bench.py run out.jsonl --seed 20261206 [--row ROW] [--only 2,3,4] [--first 0 --last 99]
    python tools/homing_seeded_bench.py table before.jsonl after.jsonl [...] --labels "stock 7f0..,belt clear" > table.md
    python tools/homing_seeded_bench.py gate before.jsonl after.jsonl      # exit 1 on a regression (``regressions``)

``run`` appends and skips starts already in the file (an interrupted run resumes). Run it behind the device-free wrapper on a shared
machine (arm_motion_bench/scripts/no_device_run.py); one episode is ~10-80 s and ~1 GB.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

STOCK_ROW = "park_first+witness+J1 @ READY"
CEILING_KEY = "speed_ceiling_deg_s"


def starts(seed: int, n: int = 100) -> list[dict]:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "docs"))
    from homing_replay import bench_start  # noqa: PLC0415 - the one copy of the draw

    return [bench_start(seed, k) for k in range(n)]


def run(out: Path, seed: int, row: str, picks) -> None:
    from sim2real.sim.homing import fullarm_routine as fr  # noqa: PLC0415
    from sim2real.sim.homing import routine_check as rc  # noqa: PLC0415

    if row not in fr.ROWS and row in fr.EXPERIMENTAL_ROWS:
        fr.ROWS[row] = fr.EXPERIMENTAL_ROWS[row]
    cells = starts(seed)
    done = {json.loads(line)["index"] for line in out.read_text().splitlines() if line.strip()} if out.exists() else set()
    for i in picks:
        if i in done:
            continue
        began = time.time()
        try:
            report = rc.run_job({"cell_index": i, "cell": cells[i], "environment": "nominal", "rows": [row]}, branch=False)[0]
        except Exception as error:  # noqa: BLE001 - an episode that raises is a row of its own
            report = {"outcome_class": "error", "outcome": repr(error)}
        zero = report.get("zero_error_deg") or {}
        line = {"index": i, "seed": seed, "row": row, "start": cells[i]["name"], "outcome_class": report.get("outcome_class"),
                "outcome": report.get("outcome"), "worst_zero_deg": max((abs(v) for v in zero.values() if v is not None), default=None),
                "zero_error_deg": zero, "peak_speed_deg_s": report.get("peak_speed_deg_s"), CEILING_KEY: report.get(CEILING_KEY),
                "time_s": report.get("time_s"), "wall_s": round(time.time() - began, 1)}
        with out.open("a") as f:
            f.write(json.dumps(line, default=str) + "\n")
        print(i, line["outcome_class"], line["worst_zero_deg"], (line["outcome"] or "")[:140], flush=True)


def over_ceiling(line: dict) -> dict:
    """Each joint whose powered peak passed its ceiling in this episode (deg/s)."""
    peaks, ceilings = line.get("peak_speed_deg_s") or {}, line.get(CEILING_KEY) or {}
    return {j: v for j, v in peaks.items() if v and ceilings.get(j) and v > ceilings[j]}


def summary(lines: list[dict]) -> dict:
    """Counts the success criterion reads: placeable = every start the twin could place (not 'infeasible'); silently wrong = a home
    with a zero past the ruler's gate."""
    from sim2real.sim.homing import routine_ruler as ruler  # noqa: PLC0415

    count = {}
    for line in lines:
        count[line["outcome_class"]] = count.get(line["outcome_class"], 0) + 1
    homed = [x for x in lines if x["outcome_class"] == "homed"]
    worst = max((x["worst_zero_deg"] for x in homed if x["worst_zero_deg"] is not None), default=None)
    return {"starts": len(lines), "placeable": sum(1 for x in lines if x["outcome_class"] != "infeasible"), "homed": len(homed),
            "tripped": count.get("tripped", 0), "refused": count.get("refused", 0), "timeout": count.get("timeout", 0),
            "error": count.get("error", 0), "silently_wrong": sum(1 for x in homed if (x["worst_zero_deg"] or 0) > ruler.GATE_DEG),
            "over_ceiling": sum(1 for x in lines if over_ceiling(x)),
            "wrist_over_ceiling": sum(1 for x in lines if any(j in ("W1", "W2", "W3", "CLAW") for j in over_ceiling(x))),
            "worst_zero_deg": worst}


def table(paths: list[Path], labels: list[str]) -> str:
    runs = [[json.loads(t) for t in p.read_text().splitlines() if t.strip()] for p in paths]
    rows = ["| run | starts | placeable | homed | tripped | refused | timeout | silently wrong | episodes over a speed ceiling "
            "| ... a wrist / claw joint over it | worst zero error (deg) |", "|---|---|---|---|---|---|---|---|---|---|---|"]
    for label, lines in zip(labels, runs, strict=True):
        s = summary(lines)
        worst = "-" if s["worst_zero_deg"] is None else f"{s['worst_zero_deg']:.4f}"
        rows.append(f"| {label} | {s['starts']} | {s['placeable']} | {s['homed']} | {s['tripped']} | {s['refused']} | "
                    f"{s['timeout']} | {s['silently_wrong']} | {s['over_ceiling']} | {s['wrist_over_ceiling']} | {worst} |")
    rows.append("")
    for label, lines in zip(labels, runs, strict=True):
        misses = [x for x in lines if x["outcome_class"] not in ("homed", "infeasible") or over_ceiling(x)]
        rows.append(f"**{label}** - not homed or over a ceiling: " + ("none" if not misses else ""))
        for x in sorted(misses, key=lambda x: x["index"]):
            rows.append(f"- start {x['index']}: {x['outcome_class']} - {(x['outcome'] or '')[:150]} {over_ceiling(x) or ''}")
        rows.append("")
    return "\n".join(rows)


def regressions(before: list[dict], after: list[dict]) -> list[str]:
    """What a change may not do to a start the reference homed cleanly (homed, no joint - wrist included - over its ceiling):
    leave it with any joint over its ceiling, or end it in a timeout. WHY (the homing lane's review, 2026-12-09): belt_clear's first
    version raised the homed count and the trip count's headline but put 5 starts per seed that main homed cleanly over the wrist's
    86 deg/s ceiling (the twin reports a wrist overspeed without tripping) and timed out one main homed - the totals hid both."""
    reference = {x["index"]: x for x in before}
    out = []
    for line in sorted(after, key=lambda x: x["index"]):
        was = reference.get(line["index"])
        if was is None or was["outcome_class"] != "homed" or over_ceiling(was):
            continue
        if over_ceiling(line):
            out.append(f"start {line['index']}: over its ceiling {over_ceiling(line)} (the reference homed it cleanly)")
        if line["outcome_class"] == "timeout":
            out.append(f"start {line['index']}: timed out (the reference homed it): {(line['outcome'] or '')[:100]}")
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="verb", required=True)
    r = sub.add_parser("run")
    r.add_argument("out", type=Path)
    r.add_argument("--seed", type=int, default=20261206)
    r.add_argument("--row", default=STOCK_ROW)
    r.add_argument("--first", type=int, default=0)
    r.add_argument("--last", type=int, default=99)
    r.add_argument("--only", default=None, help="comma-separated start indices")
    g = sub.add_parser("gate")
    g.add_argument("before", type=Path)
    g.add_argument("after", type=Path)
    t = sub.add_parser("table")
    t.add_argument("paths", type=Path, nargs="+")
    t.add_argument("--labels", default=None)
    args = ap.parse_args(argv)
    if args.verb == "run":
        picks = [int(x) for x in args.only.split(",")] if args.only else range(args.first, args.last + 1)
        run(args.out, args.seed, args.row, picks)
        return 0
    if args.verb == "gate":
        read = lambda p: [json.loads(t) for t in p.read_text().splitlines() if t.strip()]  # noqa: E731
        bad = regressions(read(args.before), read(args.after))
        print("\n".join(bad) if bad else "no regression on a start the reference homed cleanly")
        return 1 if bad else 0
    labels = args.labels.split(",") if args.labels else [p.stem for p in args.paths]
    print(table(args.paths, labels))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
