"""Write tests/fixtures/can11_gain_ladder_2026-12-10.json from the real trial's per-cycle timelines (read-only, on /archive).

    /usr/bin/python3 -I /home/bam/sim2real/tools/build_gain_ladder_fixture.py

WHY a reduced fixture and not the timelines (5.9 MB on the HDD): the runner's commands are a pure function of the plan, so a rung is
its plan, its start and its gains; the real side keeps the verdict, the rest windows and only the rows the frequency is measured on
(the oscillating stretch, from 0.5 s before its onset to 1 s after it). Each source is cited by path and sha256, and the rebuilt commands
are checked against the recorded `sent_deg` / `feedforward_nm` here (`commands_check`), so the fixture cannot drift from the run.
"""

from __future__ import annotations

import hashlib
import importlib.util
import json
import math
import sys
from pathlib import Path

ROOT = Path("/archive/datasets/bam_rig/rack_2026-12-10/m2_can11_config/rungs")
HERE = Path(__file__).resolve().parents[1]
OUT = HERE / "tests" / "fixtures" / "can11_gain_ladder_2026-12-10.json"
spec = importlib.util.spec_from_file_location("ladder", HERE / "src" / "sim2real" / "hardware" / "pendulum_gain_ladder.py")
ladder = importlib.util.module_from_spec(spec)
sys.modules["ladder"] = ladder
spec.loader.exec_module(ladder)

# (key, file, expect quiet): the verdicts the real board gave (README.md of the evidence root, and each timeline's own verdict)
RUNGS = [
    ("r1_127_5dps", "can11_rung_real_kp127.324_r1_ff_3deg_20261210T230259Z.json", True),
    ("r2_255_5dps", "can11_rung_real_kp254.648_r2_ff_3deg_20261210T230701Z.json", True),
    ("r2_255_10dps", "can11_rung_real_kp254.648_r2_ff_3deg_10dps_20261210T231723Z.json", True),
    ("r2_255_10dps_10deg_ff_on", "can11_rung_real_kp254.648_r2_kept_ff_on_20261210T231800Z.json", True),
    ("r2_255_10dps_10deg_ff_off", "can11_rung_real_kp254.648_r2_kept_ff_off_20261210T231906Z.json", True),
    ("r3_509_5dps", "can11_rung_real_kp509.296_r3_ff_3deg_20261210T230928Z.json", True),
    ("r3_509_5dps_confirm", "can11_rung_real_kp509.296_r3_confirm_ff_3deg_20261210T231453Z.json", True),
    ("r3_509_10dps_ff_on", "can11_rung_real_kp509.296_r3_kept_ff_on_20261210T231525Z.json", False),
    ("r3_509_10dps_ff_off", "can11_rung_real_kp509.296_r3_kept_ff_off_20261210T231534Z.json", False),
    ("r4_700_5dps", "can11_rung_real_kp700_r4_ff_3deg_20261210T231242Z.json", False),
]
KEEP_BEFORE_ONSET_S = 0.5
# the runner's any-segment guard was "added after rung 4" (can11_gain_rung.py LIVE_ANY's WHY); rung 4 = 700 started 23:12:42Z
GUARD_ADDED_AFTER_UTC = "2026-12-10T23:12:42Z"
KEEP_AFTER_ONSET_S = 1.0


def main() -> int:
    rungs = []
    for key, name, quiet in RUNGS:
        path = ROOT / name
        raw = path.read_bytes()
        d = json.loads(raw)
        if d["verdict"] != ("QUIET" if quiet else "STOPPED"):
            raise SystemExit(f"{name}: verdict {d['verdict']}, expected {'QUIET' if quiet else 'STOPPED'}")
        rows = d["rows"]
        rung = ladder.Rung(key=key, source=str(path), sha256=hashlib.sha256(raw).hexdigest(), kp_nm_rad=d["kp_nm_rad"],
                           kd_nm_s_rad=d["kd_nm_s_rad"], feedforward=d["feedforward"], gravity_nm=d["gravity_nm"], cap_nm=d["cap_nm"],
                           max_speed_deg_s=d["max_speed_deg_s"], start_deg=d["preflight"]["start_deg"],
                           bottom_deg=d["preflight"]["bottom_deg"], plan=tuple(d["plan"]), real={}, expect_quiet=quiet,
                           any_segment_guard=d["started_utc"] > GUARD_ADDED_AFTER_UTC)
        built = rung.commands()
        # the rebuilt commands against the recorded ones (the tick-1 slew of the stopped ff-off run is the one known gap: its frame
        # came 106 ms late and the part's slew step follows the elapsed time; that run began 2.6 deg off the bottom)
        sent_gap = max(abs(math.degrees(b["sent"]) - r["sent_deg"]) for b, r in zip(built, rows))
        ff_gap = max(abs(b["feedforward"] - r["feedforward_nm"]) for b, r in zip(built, rows))
        answered = [r for r in rows if r["read_deg"] is not None]
        hz = ladder.oscillation_hz([r["t_s"] for r in answered], [r["torque_nm"] for r in answered])
        window = []
        if hz is not None:
            width = ladder.LIVE_ANY["window_cycles"]
            torque = [r["torque_nm"] for r in answered]
            import numpy as np  # noqa: PLC0415

            onset = next(i for i in range(width, len(torque) + 1) if np.std(torque[i - width:i]) > ladder.ONSET_STD_NM)
            first = max(0, onset - width - int(round(KEEP_BEFORE_ONSET_S / ladder.PERIOD_S)))
            last = onset + int(round(KEEP_AFTER_ONSET_S / ladder.PERIOD_S))
            window = [{k: r[k] for k in ("t_s", "read_deg", "speed_deg_s", "torque_nm", "limit_code")} for r in answered[first:last]]
        windows = [{k: w.get(k) for k in ("label", "quiet", "error_worst_deg", "torque_mean_nm", "torque_std_nm", "position_pp_deg",
                                          "speed_rms_deg_s", "flips_per_s", "why")} for w in d["rest_windows"]]
        judged = [w for w in windows if w["quiet"] is not None]
        real = {"verdict": d["verdict"], "stop_reason": d["stop_reason"], "completed": d["completed"], "cycles": d["cycles"],
                "lost_replies": d["lost_replies"], "peak_abs_torque_nm": d["peak_abs_torque_nm"],
                "hold_error_worst_deg": max((abs(w["error_worst_deg"]) for w in judged), default=None),
                "oscillation_hz": hz, "rest_windows": windows, "oscillation_rows": window,
                "commands_check": {"sent_worst_gap_deg": round(sent_gap, 5), "feedforward_worst_gap_nm": round(ff_gap, 6)},
                "board_gains": d["board_gains"], "started_utc": d["started_utc"]}
        rungs.append({**{f.name: getattr(rung, f.name) for f in rung.__dataclass_fields__.values()}, "plan": list(d["plan"]), "real": real})
        print(key, d["verdict"], "worst hold", real["hold_error_worst_deg"], "Hz", hz, "sent gap", round(sent_gap, 5), "ff gap", round(ff_gap, 6))
    doc = {"schema": "sim2real/can11-gain-ladder-1", "what": "the CAN 11 gain ladder trial of 2026-12-10, reduced (tools/build_gain_ladder_fixture.py)",
           "evidence_root": str(ROOT.parent), "runner": str(ROOT.parent / "code" / "can11_gain_rung.py"),
           "runner_sha256": hashlib.sha256((ROOT.parent / "code" / "can11_gain_rung.py").read_bytes()).hexdigest(),
           "quiet_criterion": ladder.QUIET, "live_guard": ladder.LIVE, "live_guard_any": ladder.LIVE_ANY, "settle_s": ladder.SETTLE_S,
           "rungs": rungs}
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(doc, separators=(",", ":")) + "\n")
    print(OUT, OUT.stat().st_size, "bytes")
    return 0


if __name__ == "__main__":
    sys.exit(main())
