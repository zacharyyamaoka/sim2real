"""Characterise CAN 11's unexplained board torque: control residual (measured torque - the PD + feed-forward it was commanded, integral off)
and plant residual (measured torque - J qdd - G sin - friction), against rotor/output harmonics, speed, torque level, temperature, time."""
import json, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, "/home/bam/sim2real/tools")

def r2(X, y):
    c, *_ = np.linalg.lstsq(X, y, rcond=None)
    return 1 - np.sum((y - X @ c) ** 2) / np.sum((y - y.mean()) ** 2), c

def main():
    from can11_discriminate_analysis import load
    from sim2real import real
    from bam_rack_twin.evidence import logged_feedforward_output_nm
    from bam_rack_twin import identify as rid
    sd, so, _, _ = real._sysid(); m = so.example_module("pendulum_can11"); _, _, st = m._rack()
    base = {p["name"]: p["value"] for p in json.loads(Path("/archive/datasets/bam_rig/rack_2026-11-29/sim2real_real/can11_discriminate-1130/refit_gap0/calibration.json").read_text())["parameters"]}
    pid = st.output_pid(); kpb, kdb = pid.kp / (2 * np.pi), pid.kd / (2 * np.pi)
    runs = {}
    D = Path("/archive/datasets/bam_rig/rack_2026-11-29/sim2real_real/can11_discriminate-1130/offline/r2/runs")
    for n, r in load(D, m, st).items():
        runs["disc:" + n] = (r["data"].output, D / r["file"])
    R = Path("/archive/datasets/bam_rig/rack_2026-11-29/sim2real_real/pendulum_can11-1129-refit")
    sub = real.Submission.load(R); meas = real.ingest(real.RackTransport(R)._recording(sub), sub, station=st, module=m, strict=False)
    for pool in (meas.train, meas.held_out, meas.floor):
        for n, r in pool.items():
            runs["1129:" + n] = (r.output, Path(meas.files[n]))
    rows = {k: [] for k in ("c", "p", "rot", "q", "qd", "tau", "temp", "wall", "ki0", "src")}
    names = sorted(runs)
    rp = m.replay({k: runs[k][0] for k in names}, {"gap0": m.twin(base, "gap0")}, workers=8)
    tw = {k: [] for k in ("c", "p")}
    for k in names:
        o, npz = runs[k]
        z = np.load(npz)
        if z["t"].size != o.t.size:
            print("skip size", k, z["t"].size, o.t.size); continue
        kp_s = float(o.run.semantics.kp_scale); ilim = np.asarray(o.run.arrays.get("ilimit_scale_cmd", np.zeros(o.t.size)))
        ff = logged_feedforward_output_nm(o.run.arrays, o.station, rows=o.t.size)
        if np.isfinite(o.q_target).all():
            pd = kp_s * kpb * (o.q_target - o.q) + kdb * (o.qd_target - o.qd) + ff
        else:
            pd = np.full(o.t.size, np.nan)
        c = o.tau - pd
        from scipy.signal import savgol_filter
        dt = float(np.median(np.diff(o.t)))
        qds = savgol_filter(o.qd, 11, 2) if o.t.size > 11 else o.qd
        qdd = savgol_filter(o.qd, 11, 2, deriv=1, delta=dt) if o.t.size > 11 else np.zeros(o.t.size)
        pred = base["armature_kg_m2"] * qdd + base["gravity_nm"] * np.sin(o.q - base["gravity_bottom_rad"]) + base["frictionloss_nm"] * np.tanh(qds / 0.01) + base["damping_nm_s_rad"] * qds
        p = o.tau - pred
        r = rp[("gap0", k)]
        pd_t = kp_s * kpb * (o.q_target - r.q) + kdb * (o.qd_target - r.qd) + ff if np.isfinite(o.q_target).all() else np.full(o.t.size, np.nan)
        rows["c"].append(c); tw["c"].append(r.tau - pd_t); rows["p"].append(p)
        rows["rot"].append(z["rotor_rev"]); rows["q"].append(o.q); rows["qd"].append(o.qd); rows["tau"].append(o.tau)
        rows["temp"].append(z["temp_c"]); rows["wall"].append(z["wall"]); rows["ki0"].append(np.full(o.t.size, float(np.all(ilim == 0) and "backlash" not in k)))
        rows["src"].append(np.full(o.t.size, k.startswith("disc")))
    A = {k: np.concatenate(v) for k, v in rows.items()}; twc = np.concatenate(tw["c"])
    print("rows", A["c"].size, "ki0 rows", int(A["ki0"].sum()), "finite c", int(np.isfinite(A["c"]).sum()), "finite rot", int(np.isfinite(A["rot"]).sum()), flush=True)
    out = {}
    def study(label, y, mask):
        mask = mask & np.isfinite(y) & np.isfinite(A["rot"])
        y = y[mask]; rot = 2 * np.pi * A["rot"][mask]; q = A["q"][mask]; qd = A["qd"][mask]; tau = A["tau"][mask]
        res = {"rows": int(mask.sum()), "rms_nm": float(np.std(y)), "p5_p95": [float(np.percentile(y, 5)), float(np.percentile(y, 95))]}
        one = np.ones_like(y)
        for name, cols in {
            "rotor k=5..12": [f(h * rot) for h in range(5, 13) for f in (np.sin, np.cos)],
            "rotor k=5": [np.sin(5 * rot), np.cos(5 * rot)],
            "rotor k=5,10": [f(h * rot) for h in (5, 10) for f in (np.sin, np.cos)],
            "output k=1..6": [f(h * q) for h in range(1, 7) for f in (np.sin, np.cos)],
            "speed (sgn, qd, |qd|qd)": [np.tanh(qd / 0.01), qd, np.abs(qd) * qd],
            "torque level (tau, tau^2, tau^3)": [tau, tau ** 2, tau ** 3],
            "temperature": [A["temp"][mask]],
            "time (wall)": [A["wall"][mask] - A["wall"][mask].min()],
        }.items():
            v, c = r2(np.column_stack(cols + [one]), y); res[name] = round(float(v), 3)
            if name == "rotor k=5..12":
                amps = {h: float(np.hypot(c[2 * i], c[2 * i + 1])) for i, h in enumerate(range(5, 13))}
                res["rotor amplitudes_nm"] = {h: round(a, 4) for h, a in sorted(amps.items(), key=lambda x: -x[1])[:5]}
            if name == "rotor k=5":
                res["k5_sin_cos_nm"] = [round(float(c[0]), 4), round(float(c[1]), 4)]
        out[label] = res; print(label, json.dumps(res), flush=True)
    moving = np.abs(A["qd"]) > 0.05
    study("control residual, real, ki off", A["c"], A["ki0"] > 0)
    study("control residual, TWIN, ki off", twc, A["ki0"] > 0)
    study("control residual, real, ki off, moving", A["c"], (A["ki0"] > 0) & moving)
    study("plant residual, real, all, moving", A["p"], moving)
    study("plant residual, real, all, slow (|qd|<0.05)", A["p"], ~moving)
    Path(sys.argv[1]).write_text(json.dumps(out, indent=1))

if __name__ == "__main__":
    main()
