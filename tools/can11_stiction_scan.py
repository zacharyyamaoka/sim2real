import json, sys, time, itertools
from pathlib import Path
import numpy as np
sys.path.insert(0, "/home/bam/sim2real/tools")
def main():
    from can11_discriminate_analysis import load
    from sim2real import real
    sd, so, _, _ = real._sysid(); m = so.example_module("pendulum_can11"); d = sd.load("pendulum_can11"); _, _, st = m._rack()
    R = Path("/archive/datasets/bam_rig/rack_2026-11-29/sim2real_real/pendulum_can11-1129-refit")
    sub = real.Submission.load(R)
    meas = real.ingest(real.RackTransport(R)._recording(sub), sub, station=st, module=m, strict=False)
    rows = {r["run"]: r for r in sub.runs}
    train = {n: r.output for n, r in meas.train.items() if rows[n]["kp_level"] == 0.25}
    sess = load(Path("/archive/datasets/bam_rig/rack_2026-11-29/sim2real_real/can11_discriminate-1130/offline/r2/runs"), m, st)
    train.update({n: r["data"].output for n, r in sess.items() if "/kp0.25/ki1" in n})
    print(len(train), sorted(train)[:30], flush=True)
    base = {p["name"]: p["value"] for p in json.loads(Path("/archive/datasets/bam_rig/rack_2026-11-29/sim2real_real/can11_discriminate-1130/refit_gap0/calibration.json").read_text())["parameters"]}
    names = sorted(train)
    def cost(vals, tag):
        t0 = time.time()
        rp = m.replay(train, {"p": m.twin(vals, tag)}, workers=8)
        per = {n: float(np.sqrt(np.mean((rp[("p", n)].q - train[n].q) ** 2))) * 1e3 for n in names}
        pooled = float(np.sqrt(np.mean(np.concatenate([(rp[("p", n)].q - train[n].q) ** 2 for n in names])))) * 1e3
        return pooled, per, time.time() - t0
    out = []
    p, per, dt = cost(base, "base"); print("base", base["frictionloss_nm"], base["friction_stribeck_drop_nm"], round(p, 3), f"{dt:.0f}s", flush=True)
    out.append({"fs": base["frictionloss_nm"], "drop": 0, "vs": None, "pooled": p, "per": per})
    for fs, drop, vs in itertools.product((0.75, 0.9, 1.05), (0.1, 0.25, 0.4), (0.03, 0.1)):
        if drop >= fs: continue
        v = {**base, "frictionloss_nm": fs, "friction_stribeck_drop_nm": drop, "friction_stribeck_speed_rad_s": vs}
        p, per, dt = cost(v, f"g{fs}-{drop}-{vs}"); print(fs, drop, vs, round(p, 3), f"{dt:.0f}s", flush=True)
        out.append({"fs": fs, "drop": drop, "vs": vs, "pooled": p, "per": per})
    Path(sys.argv[1]).write_text(json.dumps(out, indent=1))
if __name__ == "__main__":
    main()
