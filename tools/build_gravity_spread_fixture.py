"""Write tests/fixtures/can11_gravity_spread_2026-12-11.json from the six real CAN 11 slow-sweep calibrations (read-only, /archive).

    /usr/bin/python3 -I /home/bam/sim2real/tools/build_gravity_spread_fixture.py

What the fixture keeps (docs/peps/0004):
- `real_fits`: what the landed fit (robot_skills fit_slow_sweep) found on each real run, copied from the run's own analysis
  (wave 3: friction_ff/analysis/sweep_fit.json; wave 4: each bring-up timeline's `fit`), each source cited by path and sha256.
- `commands`: the per-tick commands of wave 3 run 1 (sent position, plan speed, feed-forward; 100 Hz), so a twin replays exactly
  what the real board was sent. Waves 3 and 4 ran the same SlowCalibratePendulum plan (span 8, run-up 1.6, 3 / 5 / 8 deg/s).
- `measured`: terms read from the real data, not chosen: each run's rotor-locked ripple at k = 5 per rotor turn (7.2 deg of output
  on the 10:1 joint), fitted jointly with gravity and friction on the cruise rows; and the torque-reading noise of the still windows.

WHY k = 5: a least-squares period scan of every run's cruise residual (free gravity, friction and one sinusoid per run) has its
minimum at 7.2 deg of output (7.0-7.4 within 1 %), i.e. 72 deg of rotor, 5 per rotor turn; the speed-normalised spectra peak at
the same 7.2-7.5 deg at 3, 5 and 8 deg/s, so it is periodic in POSITION, not in time.
"""

from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path

import numpy as np

W3 = Path("/archive/datasets/bam_rig/rack_2026-12-10/m2_can11_config/friction_ff")
W4 = Path("/archive/datasets/bam_rig/rack_2026-12-11/m2w4_bringup")
HERE = Path(__file__).resolve().parents[1]
OUT = HERE / "tests" / "fixtures" / "can11_gravity_spread_2026-12-11.json"
RUNS = [
    ("w3_run1", W3 / "sweeps" / "can11_friction_real_sweep_real_sweep_1_20261210T235214Z.json"),
    ("w3_run2", W3 / "sweeps" / "can11_friction_real_sweep_real_sweep_2_20261210T235311Z.json"),
    ("w3_run3", W3 / "sweeps" / "can11_friction_real_sweep_real_sweep_3_20261210T235408Z.json"),
    ("w4_cold", W4 / "can11_bringup_real_cold_20261211T022052Z.json"),
    ("w4_recal1", W4 / "can11_bringup_real_recal1_20261211T022322Z.json"),
    ("w4_recal2", W4 / "can11_bringup_real_recal2_20261211T022433Z.json"),
]
W3_FITS = W3 / "analysis" / "sweep_fit.json"
ROTOR_PER_OUTPUT = 10.0
RIPPLE_HARMONIC = 5
BAND_DEG = 7.0          # cruise rows within this of the bottom
MIN_PLAN_SPEED_DEG_S = 2.0
MAX_PLAN_ACCEL = 0.02   # rad/s^2: the cruise, not the ramps


def sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def calibrate_rows(document: dict) -> tuple[np.ndarray, ...]:
    """(t, q, torque, target) of the calibration sweeps, board frame, rad / N.m."""
    if "rows_columns" in document:  # wave 4: the bring-up door's columns
        rows = [r for r in document["rows"] if str(r[1]).startswith("calibrate")
                and all(isinstance(x, (int, float)) and x == x for x in (r[2], r[3], r[5]))]
        return tuple(np.array([r[i] for r in rows], float) for i in (0, 3, 5, 2))
    rows = [r for r in document["rows"] if r["read_deg"] is not None]
    return (np.array([r["t_s"] for r in rows]), np.radians([r["read_deg"] for r in rows]),
            np.array([r["torque_nm"] for r in rows]), np.radians([r["target_deg"] for r in rows]))


def bottom_rad(name: str, document: dict) -> float:
    if name.startswith("w3"):
        return math.radians(document["bottom_deg"])
    # wave 4: the homed record's zero (joint = board + encoder_zero_offset, sign +1): the bottom is -offset on the board
    return -float(document["records"]["params"]["can11_hinge.encoder_zero_offset"])


def measure_ripple(t, q, torque, target, bottom) -> dict:
    """Joint least squares on the cruise rows: G sin(q - bottom) + c + Fc sign(v) + Fv v + a sin(k r q) + b cos(k r q)."""
    plan_speed = np.gradient(target, t)
    accel = np.gradient(plan_speed, t)
    keep = (np.abs(q - bottom) < math.radians(BAND_DEG)) & (np.abs(plan_speed) > math.radians(MIN_PLAN_SPEED_DEG_S)) & (np.abs(accel) < MAX_PLAN_ACCEL)
    q, v, tau = q[keep], plan_speed[keep], torque[keep]
    w = ROTOR_PER_OUTPUT * RIPPLE_HARMONIC
    columns = np.stack([np.sin(q - bottom), np.ones_like(q), np.sign(v), v, np.sin(w * q), np.cos(w * q)], 1)
    theta, *_ = np.linalg.lstsq(columns, tau, rcond=None)
    residual = tau - columns @ theta
    return {"sin_nm": round(float(theta[4]), 5), "cos_nm": round(float(theta[5]), 5),
            "amplitude_nm": round(float(math.hypot(theta[4], theta[5])), 5), "gravity_with_ripple_nm": round(float(theta[0]), 5),
            "residual_after_ripple_rms_nm": round(float(np.std(residual)), 5), "rows": int(keep.sum())}


def main() -> int:
    w3_fits_doc = json.loads(W3_FITS.read_text())
    w3_fit = {Path(r["timeline"]).name: r["raw"] for r in w3_fits_doc["runs"]}
    runs, still_std = [], []
    first = None
    for name, path in RUNS:
        raw = path.read_bytes()
        document = json.loads(raw)
        fit = w3_fit[path.name] if name.startswith("w3") else document["fit"]
        bottom = bottom_rad(name, document)
        ripple = measure_ripple(*calibrate_rows(document), bottom)
        runs.append({"key": name, "source": str(path), "sha256": hashlib.sha256(raw).hexdigest(),
                     "fit_source": str(W3_FITS) if name.startswith("w3") else str(path),
                     "gravity_nm": round(float(fit["gravity_nm"]), 5), "residual_rms_nm": round(float(fit["residual_rms_nm"]), 5),
                     "coulomb_nm": round(float(fit["coulomb_nm"]), 5), "bottom_deg": round(math.degrees(bottom), 4), "ripple_k5": ripple})
        if name.startswith("w3"):
            still_std += [w["torque_std_nm"] for w in document["rest_windows"] if w.get("quiet")]
            if first is None:
                first = document
    rows = first["rows"]
    commands = {"source": RUNS[0][1].name, "period_s": 0.01, "bottom_deg": first["bottom_deg"], "start_deg": first["preflight"]["start_deg"],
                "kp_nm_rad": first["kp_nm_rad"], "kd_nm_s_rad": first["kd_nm_s_rad"], "cap_nm": first["cap_nm"],
                "plan": first["plan"], "plan_settings": first["plan_settings"]["plan"],
                # per tick: segment, sent (deg), plan speed (deg/s). The law was "off" (PD only): every feed-forward is 0 (checked)
                "ticks": [[r["segment"], round(r["sent_deg"], 4), round(r["plan_speed_deg_s"], 3)] for r in rows]}
    if any(r["feedforward_nm"] != 0.0 for r in rows):
        raise SystemExit("wave 3 run 1 sent feed-forward; the fixture assumes PD only")
    gravity = np.array([r["gravity_nm"] for r in runs])
    data = {"about": "CAN 11 real slow-sweep gravity, run to run (Milestone 2 waves 3 + 4); built by tools/build_gravity_spread_fixture.py",
            "w3_fits_sha256": sha(W3_FITS),
            "real_runs": runs,
            "real_summary": {"gravity_mean_nm": round(float(gravity.mean()), 5),
                             "gravity_relative_std": round(float(gravity.std(ddof=1) / gravity.mean()), 5),
                             "residual_rms_mean_nm": round(float(np.mean([r["residual_rms_nm"] for r in runs])), 5)},
            "measured": {"rotor_per_output": ROTOR_PER_OUTPUT, "ripple_harmonic": RIPPLE_HARMONIC,
                         "reading_noise_nm": round(float(np.median(still_std)), 5),
                         "reading_noise_from": "median torque std of the quiet still windows of the three wave 3 sweeps (position p-p <= 0.006 deg)"},
            "commands": commands}
    # WHY compact: one row per tick; 5013 ticks pretty-printed are 250 KB
    OUT.write_text(json.dumps(data, separators=(",", ":")) + "\n")
    print(json.dumps(data["real_summary"]), json.dumps([(r["key"], r["gravity_nm"], r["ripple_k5"]["amplitude_nm"], r["ripple_k5"]["gravity_with_ripple_nm"]) for r in runs]))
    print(OUT, OUT.stat().st_size)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
