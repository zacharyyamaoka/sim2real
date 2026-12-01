"""Refit CAN 11 from held rack runs with the gear gap KNOWN (2026-11-30): the discriminating session's motor-encoder probe bounds the gap far
below the camera's 15.6 mrad, so the gap is handed in (CalibrationConfig.known) and the camera's backlash routine is dropped; the train runs
are 11-29's, the held-out runs 11-29's, the floor the discriminating session's two primed brackets (T1 unchanged).

    env -u VIRTUAL_ENV SIM2REAL_TRACK=ledger PYTHONPATH=/home/bam/sim2real/src <rack tree>/.venv/bin/python tools/can11_refit_known_gap.py \
        --submission REFIT_DIR --session-runs DISC_OFFLINE_RUNS --gap-rad 0 --out OUT

Writes OUT/calibration.json and OUT/eval.json; the ledger follows SIM2REAL_TRACK (a refit's: ~/.local/share/sim2real/calibrations)."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path


def main(argv=None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--submission", type=Path, required=True)
    parser.add_argument("--session-runs", type=Path, required=True)
    parser.add_argument("--gap-rad", type=float, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=4)
    args = parser.parse_args(argv)
    if args.gap_rad != 0.0:
        # WHY refused (measured 2026-11-30): a data= refit's dynamics routine reads the gap from the description's priors (0), not from the
        # plan's known value; a 1.6 mrad run came out bit-identical to the 0 run. Only the prior's own gap, 0, is honest here.
        parser.error("--gap-rad: only 0 (the description's prior) reaches the fit through a data= refit today")
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from can11_discriminate_analysis import load  # noqa: PLC0415

    import sim2real  # noqa: PLC0415
    from sim2real import real  # noqa: PLC0415
    from sim2real.calibration.collect import CalibrationData  # noqa: PLC0415
    from sim2real.calibration.config import CalibrationConfig  # noqa: PLC0415
    from sim2real.calibration.plan import plan as schedule_of  # noqa: PLC0415

    twin = sim2real.examples.pendulum_can11(workers=args.workers)
    sysid_describe, oracle, _, _ = real._sysid()
    module = oracle.example_module("pendulum_can11")
    station = module._station_live()  # the rig's live board (pipeline._station_live), never the sealed sim's pin: these are real runs
    sub = real.Submission.load(args.submission)
    measured = real.ingest(real.RackTransport(args.submission)._recording(sub), sub, station=station, module=module, strict=False)
    floor = {n: r["data"] for n, r in load(args.session_runs, module, station).items()
             if n.startswith("floor-") and "/primer" not in n and not r["problems"]}
    config = CalibrationConfig(known={"can11.backlash_rad": args.gap_rad}, exclude=("pid.pidtuna",))
    planned = schedule_of(twin, config)
    print("plan:", list(planned.ids), flush=True)
    serves = {**{n: "train" for n in measured.train}, **{n: "held_out" for n in measured.held_out}, **{n: "floor" for n in floor}}
    data = CalibrationData(runs=dict(measured.train), plan=planned, noise={}, held_out={**dict(measured.held_out), **floor}, serves=serves,
                           meta={"twin": "pendulum_can11", "backend": "real", "session": str(args.submission.resolve()), "transport": "rack",
                                 "submission": str(args.submission), "schedule_digest": sub.digest, "files": dict(measured.files),
                                 "refused": dict(measured.refused), "missing": dict(measured.missing),
                                 "floor_session": str(args.session_runs), "known": {"can11.backlash_rad": args.gap_rad}})
    # WHY no config= here: a data= refit is steered by the plan it holds (built above with the known gap), not a config
    fitted = twin.calibrate(on="real", data=data)
    print(fitted.calibration_.summary(), flush=True)
    report = fitted.eval()
    print(report.summary(), flush=True)
    args.out.mkdir(parents=True, exist_ok=True)
    record = fitted.record_.with_evaluation(report.to_dict())
    (args.out / "calibration.json").write_text(json.dumps(record.to_dict(), indent=1, default=real._json_default) + "\n")
    (args.out / "eval.json").write_text(json.dumps(report.to_dict(), indent=1, default=real._json_default) + "\n")
    ledger = [getattr(c, "folder", None) for c in getattr(fitted, "callbacks_", ())]
    print("ledger:", [str(f) for f in ledger if f], flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
