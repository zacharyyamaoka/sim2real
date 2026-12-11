"""Replay the CAN 11 gain ladder on twin variants: one row per (variant, rung), the runner's verdict, worst hold error, oscillation Hz.

    env -u VIRTUAL_ENV MUJOCO_GL=egl PYTHONPATH=/home/bam/sim2real/src:/home/bam/dataclass_values/src \
        /home/bam/bam_ws/src/dev/bam_rack_twin/.venv/bin/python /home/bam/sim2real/tools/gain_ladder_sweep.py VARIANTS.json OUT.json

VARIANTS.json: {"name": {TwinParameters field: value, "friction_lugre": {LuGreFriction field: value}, ...}, ...}; the empty overlay is
the twin of record; "_physics_dt_s" sets the physics step (else bam_rack_twin's physics_dt_for). A variant named in `--rungs` runs only those rungs (default: every rung in the fixture). Device-free: wrap it in
arm_motion_bench's no_device_run.py. This is the elimination study's engine (docs/peps/0003); its outputs are results/twin_fidelity/.
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))


def variant_twin(overlay: dict):
    from bam_rack_twin import schedule  # noqa: PLC0415

    twin = schedule.record_twin(11)[1]
    overlay = dict(overlay)
    lugre = overlay.pop("friction_lugre", None)
    if lugre:
        overlay["friction_lugre"] = dataclasses.replace(twin.friction_lugre, **lugre)
    return dataclasses.replace(twin, **overlay)


def one(name: str, overlay: dict, key: str) -> dict:
    from sim2real.hardware import pendulum_gain_ladder as ladder  # noqa: PLC0415

    t0 = time.time()
    rung = ladder.load_rungs()[key]
    try:
        overlay = dict(overlay)
        dt = overlay.pop("_physics_dt_s", None)
        scenes = Path(os.environ.get("TMPDIR", "/tmp")) / f"ladder-scenes-{os.getpid()}"
        r = ladder.replay(rung, variant_twin(overlay), physics_dt_s=dt, scene_dir=str(scenes))
        out = r.summary()
    except Exception as error:  # noqa: BLE001  a variant bam_rack_twin refuses is a row, not a crash
        out = {"key": key, "verdict": "ERROR", "error": f"{type(error).__name__}: {error}"[:300]}
    out.update(variant=name, overlay=overlay, expect_quiet=rung.expect_quiet, real_verdict=rung.real["verdict"],
               real_hold_error_worst_deg=rung.real["hold_error_worst_deg"], real_oscillation_hz=rung.real["oscillation_hz"],
               wall_s=round(time.time() - t0, 1))
    out["matches"] = out["verdict"] != "ERROR" and ((out["verdict"] == "QUIET") == rung.expect_quiet)
    return out


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("variants", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--rungs", default="")
    parser.add_argument("--workers", type=int, default=int(os.environ.get("LADDER_WORKERS", "10")))
    args = parser.parse_args()
    from sim2real.hardware import pendulum_gain_ladder as ladder  # noqa: PLC0415

    keys = [k for k in args.rungs.split(",") if k] or list(ladder.load_rungs())
    variants = json.loads(args.variants.read_text())
    rows = []
    with ProcessPoolExecutor(args.workers) as pool:
        futures = [pool.submit(one, name, overlay, key) for name, overlay in variants.items() for key in keys]
        for future in as_completed(futures):
            row = future.result()
            rows.append(row)
            print(f"{row['variant']:<28} {row['key']:<28} {row['verdict']:<8} real {row['real_verdict']:<8} match {row['matches']!s:<5} "
                  f"hold {row.get('hold_error_worst_deg')} (real {row['real_hold_error_worst_deg']}) "
                  f"Hz {row.get('oscillation_hz')} (real {row['real_oscillation_hz']}) {row.get('error', '')}", flush=True)
    rows.sort(key=lambda r: (list(variants).index(r["variant"]), keys.index(r["key"])))
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps({"variants": variants, "rungs": keys, "rows": rows}, indent=1, default=str) + "\n")
    for name in variants:
        mine = [r for r in rows if r["variant"] == name]
        print(f"== {name}: {sum(r['matches'] for r in mine)}/{len(mine)} verdicts match")
    return 0


if __name__ == "__main__":
    sys.exit(main())
