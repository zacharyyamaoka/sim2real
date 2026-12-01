"""Analysis of CAN 11's discriminating session (2026-11-30): the floor, the kp x integral grid, the backlash probe, the camera latency.

    env -u VIRTUAL_ENV PYTHONPATH=/home/bam/sim2real/src <rack tree>/.venv/bin/python /home/bam/sim2real/tools/can11_discriminate_analysis.py \
        --runs OFFLINE/runs --refit REFIT_DIR --residuals RESIDUALS_JSON --out OUT_DIR

Reads the session's runs unshifted into the twin's Oct frame (unshift_session.py) and judged by the producer's own rules (sim2real.real.decode),
the refit's rung values (residuals.json, re-derived equal to its calibration.json) and its 11-29 held-out motor-encoder error per rung. Writes
analysis.json. Nothing here changes a gate: the floor is sim2real.real._floor (T1 as it stands), the ratios are the eval's (held-out RMS over it).

The backlash estimator, validated before it is believed: on the probe's quasi-static rows, tau = G sin(q - sgn(tau) g/2 - bottom) +
Fc tanh(qd / 0.01) + b qd + c, where g is the gear gap (the motor leads the link by g/2 on the side it pushes). It is fitted on the real
runs AND on twin replays of the same commands with a known gap (M2: 0, M4: 15.6 mrad), so a recovered gap is read against what the estimator
returns where the answer is known.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np


def load(runs_dir: Path, module, station):
    from sim2real import real

    door = real.run_files_module()
    out = {}
    for npz in sorted(runs_dir.glob("s*_can11_*.npz")):
        loaded = door.load_run(npz)
        if loaded is None:
            continue
        meta, trajectory = loaded
        name = meta["schedule"]["run"]
        problems = ""
        try:
            output = real.decode(meta, trajectory, station, npz_path=npz)
        except ValueError as error:
            problems = str(error)
            output = real.decode(meta, trajectory, station, npz_path=npz, judged=False)
        link_path = npz.parent / real.LINK_CAMERA_DIR / npz.name
        q_link = None
        if link_path.is_file():
            from robot_msgs import load_npz

            try:
                q_link = real.link_angle(trajectory, load_npz(link_path))
            except ValueError:
                q_link = None
        out[name] = {"data": module.RunData(name, name.split("/")[0], meta["kind"], output, q_link), "problems": problems, "file": npz.name}
    return out


def rms(x) -> float:
    x = np.asarray(x, float)
    return float(np.sqrt(np.mean(x ** 2))) if x.size else float("nan")


def gap_fit(q, qd, tau, *, bottom0, gravity0, rng_seed=7, blocks_s=2.0, t=None, boot=200):
    """The gear gap g (rad) from quasi-static rows by least squares (module docstring), with a moving-block bootstrap 95 % interval."""
    from scipy.optimize import least_squares

    keep = np.abs(qd) < 0.15
    q, qd, tau = q[keep], qd[keep], tau[keep]
    tt = t[keep] if t is not None else np.arange(q.size) * 0.01

    def resid(x, rows):
        g, gravity, bottom, fc, b, c = x
        s = np.tanh(tau[rows] / 0.05)
        return gravity * np.sin(q[rows] - s * g / 2 - bottom) + fc * np.tanh(qd[rows] / 0.01) + b * qd[rows] + c - tau[rows]

    x0 = np.array([0.005, gravity0, bottom0, 0.7, 0.1, 0.0])
    lo, hi = [-0.05, 0.5 * gravity0, bottom0 - 0.1, 0.0, -1.0, -1.0], [0.08, 1.5 * gravity0, bottom0 + 0.1, 2.0, 2.0, 1.0]
    rows = np.arange(q.size)
    fit = least_squares(resid, x0, args=(rows,), bounds=(lo, hi))
    rng = np.random.default_rng(rng_seed)
    block = np.floor((tt - tt[0]) / blocks_s).astype(int)
    ids = np.unique(block)
    gs = []
    for _ in range(boot):
        pick = rng.choice(ids, ids.size)
        r = np.concatenate([np.where(block == k)[0] for k in pick])
        gs.append(least_squares(resid, fit.x, args=(r,), bounds=(lo, hi)).x[0])
    ci = np.percentile(gs, (2.5, 97.5))
    return {"gap_mrad": float(fit.x[0] * 1e3), "ci95_mrad": [float(ci[0] * 1e3), float(ci[1] * 1e3)], "gravity_nm": float(fit.x[1]),
            "bottom_rad": float(fit.x[2]), "coulomb_nm": float(fit.x[3]), "viscous": float(fit.x[4]), "offset_nm": float(fit.x[5]),
            "rows": int(q.size), "resid_rms_nm": float(rms(fit.fun))}


def main(argv=None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--runs", type=Path, required=True)
    parser.add_argument("--residuals", type=Path, required=True, help="the refit's residuals.json (rung values + 11-29 per-run errors)")
    parser.add_argument("--eval", type=Path, required=True, help="the refit's eval.json (its held-out motor-encoder RMS per rung)")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=4)
    args = parser.parse_args(argv)
    from sim2real import real

    sysid_describe, oracle, _, _ = real._sysid()
    module, d = oracle.example_module("pendulum_can11"), sysid_describe.load("pendulum_can11")
    station = module._station_live()  # the rig's live board (pipeline._station_live), never the sealed sim's pin: these are real runs
    runs = load(args.runs, module, station)
    res = json.loads(args.residuals.read_text())
    values = res["values"]
    twins = {"nominal": module.twin(module.nominal_values(d), "nominal")}
    twins.update({k: module.twin(values[k], f"sysid-{k}") for k in ("M2", "M3", "M4")})
    report = {"runs": len(runs), "refused_by_producer": {n: r["problems"] for n, r in runs.items() if r["problems"]}}

    # 1. the floor (T1 as it stands) from both brackets, primers out
    floor_runs = {n: r["data"] for n, r in runs.items() if r["data"].name.startswith("floor-") and "/primer" not in n}
    floors = {}
    for label, pick in (("A+B", floor_runs), ("A", {n: v for n, v in floor_runs.items() if "/A/" in n}),
                        ("B", {n: v for n, v in floor_runs.items() if "/B/" in n})):
        f = real._floor(pick, "encoder")
        floors[label] = {"value_mrad": None if f.value is None else f.value * 1e3, "repeats": f.runs, "pairs": f.pairs, "rejected": f.rejected,
                         "rejected_by": dict(f.rejected_by), "known": f.known}
    starts = {n: float(v.output.q[0]) for n, v in sorted(floor_runs.items())}
    report["floor"] = {"brackets": floors, "start_q": starts}
    models = json.loads(args.eval.read_text())["metrics"]["models"]
    pooled = {label: models[label]["motor_mrad"] for label in ("nominal", "M2", "M3", "M4")}
    report["held_out_motor_mrad_1129"] = pooled
    value = floors["A+B"]["value_mrad"]
    report["twinned_vs_new_floor"] = {k: (v / value if (v and value) else None) for k, v in pooled.items()}

    # 2. the kp x integral grid: twin vs real on the motor encoder, and the real joint's own tracking
    grid = {n: r["data"] for n, r in runs.items() if n.split("/")[0] in ("dither-s900", "multisine-s900", "plateaus-s900", "plateaus-s902")}
    replays = module.replay({n: g.output for n, g in grid.items()}, twins, workers=args.workers)
    rows = []
    for n, g in sorted(grid.items()):
        o = g.output
        tape, _, kp, ki = n.split("/")
        row = {"run": n, "tape": tape, "kp": float(kp[2:]), "integral": float(ki[2:]), "problems": runs[n]["problems"]}
        for label in twins:
            rp = replays[(label, n)]
            row[f"{label}_mrad"] = rms(rp.q - o.q) * 1e3
        finite = np.isfinite(o.q_target)
        row["real_tracking_mrad"] = rms((o.q - o.q_target)[finite]) * 1e3 if finite.any() else None
        hp = o.q - np.convolve(o.q, np.ones(50) / 50, mode="same")
        row["real_fast_mrad"] = rms(hp[25:-25]) * 1e3
        row["real_stuck_frac"] = float(np.mean(np.abs(o.qd) < 0.03))
        rows.append(row)
    report["grid"] = rows

    # 3. the backlash probe: the gap on the real runs, and on twin replays of the same commands (known gaps) as the estimator's check
    probe = {n: r["data"] for n, r in runs.items() if n.startswith("backlash-ff-triangle")}
    gaps = {}
    probe_twins = {"M2 (gap 0)": twins["M2"], "M4 (gap %.1f mrad)" % (values["M4"]["backlash_rad"] * 1e3): twins["M4"]}
    preplays = module.replay({n: p.output for n, p in probe.items()}, probe_twins, workers=args.workers)
    bottom0, gravity0 = values["M4"]["gravity_bottom_rad"], values["M4"]["gravity_nm"]
    for n, p in sorted(probe.items()):
        o = p.output
        gaps[n] = {"real": gap_fit(np.asarray(o.q), np.asarray(o.qd), np.asarray(o.tau), bottom0=bottom0, gravity0=gravity0, t=np.asarray(o.t))}
        for label in probe_twins:
            rp = preplays[(label, n)]
            gaps[n][label] = gap_fit(np.asarray(rp.q), np.asarray(rp.qd), np.asarray(rp.tau), bottom0=bottom0, gravity0=gravity0, t=np.asarray(rp.t))
    q_all = np.concatenate([np.asarray(p.output.q) for p in probe.values()])
    gaps["pooled_real"] = gap_fit(q_all, np.concatenate([np.asarray(p.output.qd) for p in probe.values()]),
                                  np.concatenate([np.asarray(p.output.tau) for p in probe.values()]), bottom0=bottom0, gravity0=gravity0,
                                  t=np.concatenate([np.asarray(p.output.t) + 100.0 * k for k, p in enumerate(probe.values())]))
    report["backlash"] = gaps
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / "analysis.json").write_text(json.dumps(report, indent=1, default=float) + "\n")
    print(json.dumps({k: v for k, v in report.items() if k not in ("grid",)}, indent=1, default=float)[:6000])
    for row in rows:
        print(f"{row['run']:<36} nominal {row['nominal_mrad']:6.2f} M2 {row['M2_mrad']:6.2f} M3 {row['M3_mrad']:6.2f} M4 {row['M4_mrad']:6.2f}  "
              f"real track {row['real_tracking_mrad'] or float('nan'):6.2f} fast {row['real_fast_mrad']:5.2f} stuck {row['real_stuck_frac']:.2f} {row['problems'][:40]}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
