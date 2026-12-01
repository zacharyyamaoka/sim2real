"""The backlash probe read at its torque zero-crossings (2026-11-30): where the motor torque passes through zero while the joint is held
(stuck in its stiction band), the motor encoder's step across the crossing is the gear gap plus the drive's compliance over that torque
change. The same crossings are read on twin replays of the same commands with a known gap (M2: none, M4: the refit's 15.6 mrad), so the
real step is read against the step the estimator returns where the gap is known.

    env -u VIRTUAL_ENV PYTHONPATH=/home/bam/sim2real/src <rack tree>/.venv/bin/python tools/can11_backlash_crossings.py --runs RUNS --residuals RES.json --out OUT
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

TAU_EDGE = 0.3   # N.m: a crossing runs from tau >= +edge to tau <= -edge (or back)
STUCK_QD = 0.03  # rad/s: the joint is held when |qd| stays under this from edge to edge


def crossings(t, q, qd, tau):
    out = []
    side = np.where(tau >= TAU_EDGE, 1, np.where(tau <= -TAU_EDGE, -1, 0))
    last_k, last_s = None, 0
    for k in range(t.size):
        if side[k] == 0:
            continue
        if last_s and side[k] != last_s and last_k is not None:
            window = slice(last_k, k + 1)
            held = float(np.max(np.abs(qd[window]))) < STUCK_QD
            out.append({"t0": float(t[last_k]), "t1": float(t[k]), "direction": int(side[k]), "dq_mrad": float((q[k] - q[last_k]) * 1e3),
                        "dtau_nm": float(tau[k] - tau[last_k]), "held": held, "max_qd": float(np.max(np.abs(qd[window])))})
        last_k, last_s = k, side[k]
    return out


def main(argv=None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--runs", type=Path, required=True)
    parser.add_argument("--residuals", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args(argv)
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from can11_discriminate_analysis import load  # noqa: PLC0415

    from sim2real import real  # noqa: PLC0415

    sysid_describe, oracle, _, _ = real._sysid()
    module, _ = oracle.example_module("pendulum_can11"), sysid_describe.load("pendulum_can11")
    station = module._station_live()  # the rig's live board (pipeline._station_live), never the sealed sim's pin: these are real runs
    runs = {n: r["data"] for n, r in load(args.runs, module, station).items() if n.startswith("backlash-ff-triangle")}
    values = json.loads(args.residuals.read_text())["values"]
    twins = {"M2_gap0": module.twin(values["M2"], "sysid-M2"), "M4_gap15.6": module.twin(values["M4"], "sysid-M4")}
    for gap_mrad in (2.0, 5.0):
        twins[f"M4_gap{gap_mrad:g}"] = module.twin({**values["M4"], "backlash_rad": gap_mrad / 1e3}, f"M4-gap{gap_mrad:g}")
    replays = module.replay({n: r.output for n, r in runs.items()}, twins, workers=4)
    report = {}
    for label in ("real", *twins):
        events = []
        for n, r in runs.items():
            src = r.output if label == "real" else replays[(label, n)]
            for e in crossings(np.asarray(src.t), np.asarray(src.q), np.asarray(src.qd), np.asarray(src.tau)):
                events.append({**e, "run": n})
        held = [e for e in events if e["held"]]
        steps = np.array([abs(e["dq_mrad"]) for e in held])
        report[label] = {"events": events, "held": len(held), "all": len(events),
                         "median_step_mrad": float(np.median(steps)) if steps.size else None,
                         "mean_step_mrad": float(steps.mean()) if steps.size else None,
                         "ci95_mrad": [float(v) for v in np.percentile(
                             [np.median(np.random.default_rng(k).choice(steps, steps.size)) for k in range(500)], (2.5, 97.5))] if steps.size > 1 else None}
        print(f"{label:<12} held crossings {len(held)}/{len(events)}  |dq| median {report[label]['median_step_mrad']}  ci95 {report[label]['ci95_mrad']}  "
              f"steps {np.round(steps, 2).tolist()}")
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / "backlash_crossings.json").write_text(json.dumps(report, indent=1) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
