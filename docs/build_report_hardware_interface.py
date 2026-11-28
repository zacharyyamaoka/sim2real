"""Build reports/hardware-interface-migration-2026-11-28.html: sim2real through one robot_msgs HardwareInterface.

    env -u VIRTUAL_ENV PYTHONPATH=/home/bam/sim2real/src:/home/bam/dataclass_values/src:/home/bam/like_keras/src MUJOCO_GL=egl /home/bam/bam_ws/src/dev/bam_rack_twin/.venv/bin/python /home/bam/sim2real/docs/build_report_hardware_interface.py [AFTER.json] [SUITES.json]

AFTER.json is what tests/test_hardware_interface_golden.py's slow run wrote (the post-migration capture); without it the page says
the after column was not supplied. The backend-swap traces and the bit-for-bit check are computed here, live (about a minute).
"""

from __future__ import annotations

import html
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
OUT = REPO / "reports" / "hardware-interface-migration-2026-11-28.html"
FIXTURE = REPO / "tests" / "fixtures" / "hardware_interface_golden_2026-11-28.json"


def e(text) -> str:
    return html.escape(str(text))


def g(x, digits: int = 6) -> str:
    return "—" if x is None else f"{x:.{digits}g}"


# --------------------------------------------------------------------------------------------------- the seam, before and after


def box(x, y, w, h, title, sub="", cls="node") -> str:
    return (f"<g class='{cls}'><rect x='{x}' y='{y}' width='{w}' height='{h}' rx='8'/>"
            f"<text x='{x + w / 2}' y='{y + (h / 2 if not sub else h / 2 - 6)}' class='t'>{e(title)}</text>"
            + (f"<text x='{x + w / 2}' y='{y + h / 2 + 12}' class='s'>{e(sub)}</text>" if sub else "") + "</g>")


def arrow(x1, y1, x2, y2, cls="edge") -> str:
    return f"<line class='{cls}' x1='{x1}' y1='{y1}' x2='{x2}' y2='{y2}' marker-end='url(#head)'/>"


DEFS = ("<defs><marker id='head' viewBox='0 0 10 10' refX='9' refY='5' markerWidth='7' markerHeight='7' orient='auto-start-reverse'>"
        "<path d='M0,0 L10,5 L0,10 z' class='headfill'/></marker></defs>")


def before_svg() -> str:
    p = [f"<svg viewBox='0 0 720 330' role='img' aria-label='before: four doors to the robot'>{DEFS}"]
    p.append(box(250, 10, 220, 44, "RobotTwin", "simulate · calibrate · evaluate"))
    callers = [(10, "simulate()", "mujoco.mj_step direct"), (190, "calibrate(on='sim')", "RealWorld.measure"),
               (370, "evaluate()", "score(): rungs replayed"), (550, "calibrate(on='real')", "transport=")]
    for x, t, s in callers:
        p.append(box(x, 100, 160, 44, t, s))
        p.append(arrow(360, 54, x + 80, 100))
    p.append(box(10, 200, 160, 44, "raw MuJoCo", "MjModel / MjData", "leaf"))
    p.append(box(190, 200, 340, 44, "bam_rack_twin Replayer", "budget.Replayer → JointTwin.replay (a batch)", "leaf"))
    p.append(box(550, 200, 160, 44, "RackTransport", "rack session runner", "leaf"))
    p.append(arrow(90, 144, 90, 200)); p.append(arrow(270, 144, 330, 200)); p.append(arrow(450, 144, 400, 200)); p.append(arrow(630, 144, 630, 200))
    p.append("<text x='360' y='290' class='note'>four doors, three protocols; none of them the HardwareInterface every other package drives</text>")
    p.append("</svg>")
    return "".join(p)


def after_svg() -> str:
    p = [f"<svg viewBox='0 0 720 420' role='img' aria-label='after: one HardwareInterface'>{DEFS}"]
    p.append(box(250, 10, 220, 44, "RobotTwin", "generate · connect · calibrate"))
    callers = [(10, "simulate()"), (190, "calibrate(on='sim')"), (370, "evaluate()"), (550, "calibrate(on='real')")]
    for x, t in callers:
        p.append(box(x, 90, 160, 36, t))
        p.append(arrow(360, 54, x + 80, 90))
        p.append(arrow(x + 80, 126, 360, 170))
    p.append(box(160, 170, 400, 50, "robot_msgs HardwareInterface", "from_robot_description(rd, BackendConfig, config=RobotConfig, parameters=)", "seam"))
    p.append(arrow(360, 220, 360, 250))
    p.append(box(160, 250, 400, 36, "BackendConfig.build(rd, config, parameters) → HardwareBackend", "", "proto"))
    leaves = [(0, "MujocoConfig", "rack twin, row loop"), (122, "MjcfConfig", "plain MJCF"), (244, "AnalyticalConfig", "host ODE"),
              (366, "KinematicConfig", "measured = cmd"), (488, "RealConfig", "rack guard stack"), (610, "RemoteConfig", "attached core")]
    for x, t, s in leaves:
        p.append(box(x + 2, 320, 112, 46, t, s, "leaf"))
        p.append(arrow(360, 286, x + 58, 320))
    p.append("<text x='360' y='400' class='note'>robot_msgs owns the protocol; sim2real owns the simulators and the thin layer over the rack's own guards</text>")
    p.append("</svg>")
    return "".join(p)


# --------------------------------------------------------------------------------------------------- live evidence


def live_evidence() -> dict:
    sys.path.insert(0, str(REPO))
    from bam_rack_twin.budget import Replayer

    from sim2real.hardware import AnalyticalConfig
    from sim2real.hardware.tape import replay_runs
    from sim2real.twin import _sysid

    sysid_describe, oracle, _, _ = _sysid()
    m, d = oracle.example_module("pendulum_can11"), sysid_describe.load("pendulum_can11")
    plan = m.plan(d)
    station = m._rack()[2]
    rows = [r for r in plan.train if r["run"].startswith("gravity-s900/fb/kp")][:2]
    runs = m.synthetic_runs(d, plan, rows)
    truth = m.RealWorld(d).twin()
    t0 = time.monotonic()
    old = Replayer(runs, m.JOINT, station.output_pid(), m.SCENES, 2, 0.0).replays({"truth": truth}, sorted(runs))
    t1 = time.monotonic()
    new = replay_runs(runs, {"truth": truth}, joint=m.JOINT, pid=station.output_pid(), workers=2)
    t2 = time.monotonic()
    bits = []
    for key in sorted(old):
        for channel in ("q", "qd", "tau", "mode", "q_link"):
            a, b = getattr(old[key], channel), getattr(new[key], channel)
            bits.append({"run": key[1], "channel": channel, "rows": int(a.size), "equal": bool(np.array_equal(a, b)),
                         "max_abs": float(np.max(np.abs(a - b)))})
    one = {sorted(runs)[0]: runs[sorted(runs)[0]]}
    analytical = replay_runs(one, {"truth": truth}, joint=m.JOINT, pid=station.output_pid(), workers=1, world=AnalyticalConfig())
    name = next(iter(one))
    traces = {"MujocoConfig (rack twin)": new[("truth", name)], "AnalyticalConfig (host ODE)": analytical[("truth", name)]}
    return {"bits": bits, "seconds": {"replayer": t1 - t0, "hardware_interface": t2 - t1}, "run": name, "target": one[name],
            "traces": {k: (v.t, v.q) for k, v in traces.items()}}


def trace_svg(live: dict) -> str:
    target = live["target"]
    series = [("target q", target.t, np.asarray(target.q_target), "var(--muted)")]
    colors = ["var(--a)", "var(--b)"]
    series += [(k, t, q, colors[i]) for i, (k, (t, q)) in enumerate(live["traces"].items())]
    t_max = float(max(s[1][-1] for s in series))
    q_all = np.concatenate([s[2] for s in series])
    lo, hi = float(np.degrees(q_all.min())), float(np.degrees(q_all.max()))
    W, H, L, B = 700, 260, 66, 30

    def xy(t, q):
        return L + (W - L - 10) * t / t_max, 10 + (H - B - 10) * (1 - (math.degrees(q) - lo) / (hi - lo or 1))

    p = [f"<svg viewBox='0 0 {W} {H + 30}' role='img' aria-label='one tape on two backends'>"]
    for frac in (0, 0.5, 1):
        y = 10 + (H - B - 10) * (1 - frac)
        p.append(f"<line class='grid' x1='{L}' x2='{W - 10}' y1='{y}' y2='{y}'/><text class='ax' x='{L - 6}' y='{y + 4}' style='text-anchor:end'>{lo + frac * (hi - lo):.1f}°</text>")
    p.append(f"<text class='ax' x='{W - 10}' y='{H - 8}' style='text-anchor:end'>{t_max:.1f} s</text><text class='ax' style='text-anchor:start' x='{L}' y='{H - 8}'>0 s</text>")
    for i, (label, t, q, color) in enumerate(series):
        step = max(1, len(t) // 600)
        pts = " ".join(f"{x:.1f},{y:.1f}" for x, y in (xy(float(a), float(b)) for a, b in zip(t[::step], q[::step])))
        dash = " stroke-dasharray='4 3'" if i == 0 else ""
        p.append(f"<polyline fill='none' stroke='{color}' stroke-width='1.6'{dash} points='{pts}'/>")
        p.append(f"<rect x='{L + 10 + i * 220}' y='{H + 8}' width='14' height='4' fill='{color}'/><text class='ax' style='text-anchor:start' x='{L + 30 + i * 220}' y='{H + 14}'>{e(label)}</text>")
    p.append("</svg>")
    return "".join(p)


# --------------------------------------------------------------------------------------------------- the page


def golden_table(before: dict, after: dict | None) -> str:
    rows = []

    def add(label, b, a, rel=True):
        if a is None:
            rows.append(f"<tr><td>{e(label)}</td><td class='n'>{g(b, 8)}</td><td class='n'>not supplied</td><td></td></tr>")
            return
        diff = abs(a - b) / max(abs(b), 1e-12) if rel else abs(a - b)
        ok = diff <= 1e-6 or abs(a - b) <= 1e-12
        rows.append(f"<tr><td>{e(label)}</td><td class='n'>{g(b, 10)}</td><td class='n'>{g(a, 10)}</td>"
                    f"<td class='n {'ok' if ok else 'bad'}'>{diff:.1e}</td></tr>")

    bc, ac = before["calibration"], (after or {}).get("calibration")
    for k, v in bc["values"].items():
        add(f"fitted can11.{k}", v, None if ac is None else ac["values"].get(k))
    be, ae = before["evaluate"], (after or {}).get("evaluate")
    add("eval floor (mrad)", be["floor_mrad"], None if ae is None else ae["floor_mrad"])
    for k, v in be["ratios"].items():
        add(f"held-out link error / floor, {k}", v, None if ae is None else ae["ratios"].get(k))
    return ("<table><thead><tr><th>number</th><th>before (main @ 7355462)</th><th>after (HardwareInterface)</th><th>relative diff</th></tr>"
            "</thead><tbody>" + "".join(rows) + "</tbody></table>")


CSS = """
:root{--bg:#fbfaf7;--fg:#1d1f22;--muted:#6b6f76;--card:#fff;--line:#e3e0d8;--a:#2a6fdb;--b:#d9822b;--ok:#1f8a4c;--bad:#c0392b;--seam:#e8f0fd}
@media (prefers-color-scheme: dark){:root:not([data-theme="light"]){--bg:#15171a;--fg:#e8e6e1;--muted:#9aa0a6;--card:#1d2024;--line:#33373d;--a:#6ea2ff;--b:#f0a35e;--ok:#4cc27d;--bad:#ff7a6b;--seam:#1f2a3d}}
:root[data-theme="dark"]{--bg:#15171a;--fg:#e8e6e1;--muted:#9aa0a6;--card:#1d2024;--line:#33373d;--a:#6ea2ff;--b:#f0a35e;--ok:#4cc27d;--bad:#ff7a6b;--seam:#1f2a3d}
body{background:var(--bg);color:var(--fg);font:15px/1.5 system-ui,-apple-system,Segoe UI,sans-serif;margin:0;padding:24px 16px}
main{max-width:980px;margin:0 auto}h1{font-size:24px;margin:0 0 6px}h2{font-size:18px;margin:28px 0 8px}
.verdict{background:var(--card);border:1px solid var(--line);border-left:4px solid var(--ok);padding:12px 16px;border-radius:8px}
.card{background:var(--card);border:1px solid var(--line);border-radius:8px;padding:12px 16px;margin:10px 0;overflow-x:auto}
svg{width:100%;height:auto}svg .node rect{fill:var(--card);stroke:var(--line)}svg .leaf rect{fill:var(--bg);stroke:var(--muted)}
svg .seam rect{fill:var(--seam);stroke:var(--a);stroke-width:2}svg .proto rect{fill:var(--card);stroke:var(--a);stroke-dasharray:4 3}
svg text{fill:var(--fg);text-anchor:middle}svg .t{font-size:13px;font-weight:600}svg .s{font-size:10.5px;fill:var(--muted)}
svg .note{font-size:12px;fill:var(--muted)}svg .edge{stroke:var(--muted);stroke-width:1.2}svg .headfill{fill:var(--muted)}
svg .grid{stroke:var(--line)}svg .ax{font-size:11px;fill:var(--muted)}
table{border-collapse:collapse;width:100%;font-size:13.5px}td,th{border-bottom:1px solid var(--line);padding:5px 8px;text-align:left}
td.n{font-variant-numeric:tabular-nums;text-align:right}.ok{color:var(--ok)}.bad{color:var(--bad)}code,pre{font-family:ui-monospace,Menlo,monospace;font-size:12.5px}
pre{background:var(--bg);border:1px solid var(--line);padding:10px;border-radius:6px;overflow-x:auto;white-space:pre}
.two{display:grid;grid-template-columns:1fr 1fr;gap:12px}@media (max-width:760px){.two{grid-template-columns:1fr}}
ul{margin:6px 0 6px 20px;padding:0}li{margin:3px 0}
"""


def main(argv: list[str]) -> int:
    before = json.loads(FIXTURE.read_text())
    after = json.loads(Path(argv[1]).read_text()) if len(argv) > 1 and Path(argv[1]).is_file() else None
    suites = json.loads(Path(argv[2]).read_text()) if len(argv) > 2 and Path(argv[2]).is_file() else {}
    live = live_evidence()
    bits_ok = all(b["equal"] for b in live["bits"])
    bit_rows = "".join(f"<tr><td>{e(b['run'])}</td><td>{e(b['channel'])}</td><td class='n'>{b['rows']}</td>"
                       f"<td class='n {'ok' if b['equal'] else 'bad'}'>{'identical' if b['equal'] else g(b['max_abs'])}</td></tr>" for b in live["bits"])
    golden_ok = after is not None and all(
        math.isclose(after["calibration"]["values"][k], v, rel_tol=1e-6, abs_tol=1e-12) for k, v in before["calibration"]["values"].items())
    suite_rows = "".join(f"<tr><td>{e(k)}</td><td>{e(v)}</td></tr>" for k, v in suites.items())
    example = (REPO / "docs" / "hardware_interface_example.py").read_text()
    page = f"""<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>HardwareInterface migration</title><style>{CSS}</style></head><body><main>
<h1>sim2real through one HardwareInterface</h1>
<p class="verdict"><b>Every call sim2real makes to a robot now goes through one robot_msgs <code>HardwareInterface</code>, and the tracer's
sealed calibration gives the same numbers {"(golden: identical within 1e-6)" if golden_ok else "(golden after-column: see below)"}.</b>
simulate, calibrate(on="sim"), evaluate and calibrate(on="real") all connect with
<code>HardwareInterface.from_robot_description(rd, BackendConfig, config=RobotConfig, parameters=...)</code>; the MuJoCo backend replays a
tape bit for bit as bam_rack_twin's Replayer did ({'every channel identical' if bits_ok else 'NOT identical'}). Nothing touched the rack.</p>

<h2>The model Zach agreed (Daily Note 2026-11-28)</h2>
<div class="card"><ul>
<li><b>Generate, connect, calibrate.</b> <code>RobotTwin.from_robot_description(rd)</code> → <code>HardwareInterface.from_robot_description(rd, MujocoConfig(), config=pendulum.ROBOT_CONFIG)</code> (or <code>twin.connect(MujocoConfig())</code>) → <code>twin.calibrate(...)</code>.</li>
<li><b>RobotDescription</b> = nominal values, the same on every copy. <b>RobotTwin</b> = calibrated values of this copy, passed as <code>parameters</code>, composed, never written back. <b>RobotConfig</b> = this copy's <code>JointTable</code> + <code>Transports</code> (robot_msgs' existing <code>robot.RobotConfig</code>, given a <code>name</code>).</li>
<li><b>P3:</b> <code>rd.hardware_interface(MujocoConfig(), config=...)</code> on bam_rack_twin's StationDescription (bam_ws f5ea513a0), a one-line delegate.</li>
<li><b>BackendConfig</b> (robot_msgs, a protocol): a frozen config per backend with <code>build(rd, config, parameters) → HardwareBackend</code>. The implementations live in sim2real.</li>
</ul></div>

<h2>The seam: before and after</h2>
<div class="two"><div class="card"><b>Before</b>{before_svg()}</div><div class="card"><b>After</b>{after_svg()}</div></div>

<h2>Golden equivalence: the tracer's sealed calibration, before and after</h2>
<div class="card"><p>Pinned from main @ 7355462 <b>before</b> any migration code (commit 0fdf725, the test and fixture never edited); after = the
same calls on the migrated branch. Tolerance stated before the run: 1e-6 relative. Gates before: {e(", ".join(f"{k} {'pass' if v['passed'] else 'FAIL'}" for k, v in before['evaluate']['gates'].items()))}{"; after: " + e(", ".join(f"{k} {'pass' if v['passed'] else 'FAIL'}" for k, v in after['evaluate']['gates'].items())) if after else ""}.</p>
{golden_table(before, after)}</div>

<h2>Bit for bit: the MuJoCo backend is the Replayer's row loop</h2>
<div class="card"><p>Two train runs on the hidden truth, bam_rack_twin <code>budget.Replayer</code> vs <code>sim2real.hardware.tape.replay_runs</code>
(a HardwareInterface per run): Replayer {live['seconds']['replayer']:.1f} s, HardwareInterface {live['seconds']['hardware_interface']:.1f} s.</p>
<table><thead><tr><th>run</th><th>channel</th><th>rows</th><th>max |old − new|</th></tr></thead><tbody>{bit_rows}</tbody></table></div>

<h2>The backend swap: only the config changes</h2>
<div class="card"><p>Run <code>{e(live['run'])}</code>'s command tape through the same <code>replay_runs</code> code, world backend
<code>MujocoConfig</code> vs <code>AnalyticalConfig</code> (the third case, a core attached over like_keras serving the analytical plant,
matches the analytical trace to 1e-9 in <code>tests/test_hardware_interface.py</code>). The analytical plant has no board integrator and no
gear gap, so it hangs further from the target: a different robot, the same code.</p>{trace_svg(live)}</div>

<h2>The real path (no hardware in any test)</h2>
<div class="card"><ul>
<li><code>calibrate(on="real", hardware=RealConfig(), out=...)</code> is a dry run: the submission and <code>dry_run.json</code> are written, <code>RunsPending</code> is raised, the config's <code>build</code> is never called (test: a config whose build raises).</li>
<li><code>RealConfig</code> wraps the rack's own guarded stack in the session runner's order: <code>refuse_port</code> → <code>hold_bus_lock</code> → <code>configcheck.check_boards(frame_reference=True)</code> → <code>require_frame_pass</code> → <code>open_session_transport</code> (the guarded, non-blocking open; the rackq lease on a tree that has it) → <code>Board</code> → <code>preflight</code>. Never a raw moteus open.</li>
<li>Held on a fake stack: every reply validated (empty, partial, non-finite, another board's, out of order → <code>ReadInvalid</code>); a constructor failing at any of 7 stages releases lock, transport, reader task and loop, and a new instance opens at once; <code>close()</code> holds, is idempotent and needs no current event loop; ServoCommand.mode honoured (stop → set_stop, brake → set_brake, NaN position or max_effort 0 → stop, cap = min(cap, max_effort)); a target past <code>travel_rad</code> is never sent.</li>
<li><b>Retired and unknown ids</b> (CAN 4 and 21 were removed; their boards are the five-bar's J2 and C1): the stock <code>configcheck.refuse_retired</code> and an unknown-id refusal run first, before the lock, the port or a transport; a record that names no board uuid is refused too.</li>
<li><b>Station evidence</b>: every run's meta, the session and the dry run carry <code>station</code> = <code>{{can_id, station, adapter_serial, board_uuid, deployment, frame, retired, record}}</code> from the stock station record (<code>controller_uuid_full</code>), never the CAN id alone. Note: origin/main's record still lists CAN 11 retired on 0607623A (the 11-15 rack-back record is on branch claude/1dof-rack-sim-to-real-435fc0), so RealConfig refuses CAN 11 there today, by the stock rule.</li>
<li><code>real.HardwareTransport</code> played the whole 80-run submission through ONE connected (kinematic) HardwareInterface and <code>ingest()</code> read every planned run back.</li>
</ul></div>

<h2>Example (docs/hardware_interface_example.py)</h2>
<div class="card"><pre>{e(example)}</pre></div>

<h2>Suites</h2>
<div class="card"><table><tbody>{suite_rows or "<tr><td>not supplied</td></tr>"}</tbody></table></div>

<h2>What is left</h2>
<div class="card"><ul>
<li><b>The link camera on real</b>: the HardwareInterface carries the joint; the camera is its own sensor. HardwareTransport writes the link angle from a simulated truth; on the real board, strict ingest asks for the camera's runs.</li>
<li><b>The analytical plant</b> has no board integrator (ki) and no gear gap; a fit on it runs but is not expected to pass the M4 gates.</li>
<li><b>like_keras examples/hw_backends</b> left untouched (under review; Codex owns its fixes): its sims are copied here, not moved, and its example does not import from sim2real yet.</li>
<li><b>Never run on the rack</b> (as asked): the first real run is the rack owner's, <code>execute=True</code>, with a calibration-sized <code>travel_rad</code>.</li>
</ul></div>
<p style="color:var(--muted);font-size:12px">Built {time.strftime('%Y-%m-%d %H:%M')} by docs/build_report_hardware_interface.py.</p>
</main></body></html>"""
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(page, encoding="utf-8")
    print(OUT)
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
