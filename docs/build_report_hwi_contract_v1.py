"""Build reports/hwi-contract-v1-2026-12-09.html: hardware contract v1 (hwc/1), the pendulum folder, `hwi` and the parts ladder.

Every terminal block on the page is a real capture from reports/media/hwi-2026-12-09/ (made by `hwi launch|check|show`), embedded
verbatim; the hero is a replay of the six frames one real `hwi launch --backend mujoco` printed, not an animation of our own.

    python3 /home/bam/sim2real/docs/build_report_hwi_contract_v1.py
"""

from __future__ import annotations

import html
import json
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
MEDIA = ROOT / "reports" / "media" / "hwi-2026-12-09"
OUT = Path("/home/bam/sim2real/reports/hwi-contract-v1-2026-12-09.html")


def capture(name: str) -> str:
    text = (MEDIA / name).read_text()
    return "\n".join(line for line in text.splitlines() if not re.match(r"^(Uninstalled|Installed) \d+ package", line))


def launch_frames() -> list[str]:
    lines = capture("full-pendulum_can11-mujoco.log").splitlines()
    starts = [i for i, line in enumerate(lines) if line.startswith("pendulum_can11 v1 on")]
    return ["\n".join(lines[a:b]).rstrip() for a, b in zip(starts, starts[1:] + [len(lines)])]


def pre(text: str) -> str:
    return f"<pre>{html.escape(text)}</pre>"


def colour(text: str) -> str:
    escaped = html.escape(text)
    escaped = re.sub(r"\b(PASS|ok)\b", r'<span class="g">\1</span>', escaped)
    escaped = re.sub(r"\b(FAIL|BAD)\b", r'<span class="r">\1</span>', escaped)
    return escaped.replace("NOT CHECKED", '<span class="a">NOT CHECKED</span>')


FRAMES = launch_frames()
BACKENDS = ["kinematic", "mock", "analytical", "mujoco", "remote"]

PARTS = [
    ("mjbots-moteus-r4-11", "driver", "L3", "L4", "—", "Part-frame MJCF added (PCB slab 14.2 g + massless envelope from the STEP)"),
    ("jmc-60asm200-5-1024c", "motor", "L1", "L1", "peak torque conflict (1.28 vs 1.3 N·m), no no-load speed, no mass", "JMC full datasheet"),
    ("stepperonline-ad60-g10-d14", "gearbox", "L1", "L1", "no rated (continuous) torque in the PDF; photo", "photo download (site 403s our reader)"),
    ("mjbots-fdcanusb", "adapter", "L1", "L1", "mjbots states no max bitrate", "STEP download"),
    ("bam-robotics-1-dof-arm-plate", "structure", "L0", "L0", "no public BAM page/drawing to cite", "a BAM-published drawing + STEP export"),
    ("mjbots-xt30-junction", "connector", "L2", "L2", "no local STEP", "STEP download"),
    ("jst-ph3-can-junction", "connector", "L2", "L2", "no local STEP", "STEP download"),
]

CSS = """
:root{--bg:#fbfaf7;--fg:#1d1d1b;--mut:#6b6a66;--card:#fff;--line:#e4e1da;--g:#1f7a3a;--r:#b3261e;--a:#9a6700;--term:#16181d;--tfg:#d7dae0}
@media (prefers-color-scheme:dark){:root{--bg:#121316;--fg:#e8e6e1;--mut:#9a988f;--card:#1a1c20;--line:#2c2f35;--g:#5cc97a;--r:#ff7a6e;--a:#e0b040}}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--fg);font:15px/1.55 system-ui,-apple-system,Segoe UI,sans-serif}
main{max-width:1100px;margin:0 auto;padding:28px 16px 80px}h1{font-size:26px;margin:0 0 6px}h2{font-size:19px;margin:36px 0 10px;border-bottom:1px solid var(--line);padding-bottom:4px}
.verdict{background:var(--card);border:1px solid var(--line);border-left:5px solid var(--g);padding:14px 16px;border-radius:8px;margin:14px 0}
.mut{color:var(--mut)}pre{background:var(--term);color:var(--tfg);padding:12px 14px;border-radius:8px;overflow-x:auto;font:12.5px/1.45 ui-monospace,Menlo,monospace;margin:8px 0}
.g{color:#5cc97a}.r{color:#ff7a6e}.a{color:#e0b040}
table{border-collapse:collapse;width:100%;background:var(--card);font-size:14px}th,td{border:1px solid var(--line);padding:6px 8px;text-align:left;vertical-align:top}th{background:color-mix(in srgb,var(--line) 45%,transparent)}
.pass{color:var(--g);font-weight:600}.fail{color:var(--r);font-weight:600}.na{color:var(--a);font-weight:600}
.tabs button{font:inherit;border:1px solid var(--line);background:var(--card);color:var(--fg);padding:4px 10px;border-radius:6px;margin:0 4px 6px 0;cursor:pointer}.tabs button[aria-pressed=true]{border-color:var(--fg)}
.hero .bar{display:flex;gap:10px;align-items:center;font-size:13px;color:var(--mut)}code{font:13px ui-monospace,Menlo,monospace}
ul{padding-left:20px}li{margin:3px 0}.wrap{overflow-x:auto}
"""


def matrix() -> str:
    gates = ["G1_rate", "G2_range", "G3_config", "G4_sign", "G5_identity", "channels"]
    rows = []
    for backend in BACKENDS:
        text = capture(f"check-pendulum_can11-{backend}.txt")
        cells = []
        for gate in gates:
            match = re.search(rf"^{gate}\s+(\S+)", text, re.M)
            verdict = match.group(1) if match else "?"
            if backend == "remote" and gate == "G3_config":
                cells.append('<td class="na">expected FAIL<br><span class="mut">I-016 remote configure (lane L6, deferred)</span></td>')
            else:
                cells.append(f'<td class="{"pass" if verdict == "PASS" else "fail"}">{verdict}</td>')
        rows.append(f"<tr><th>{backend}</th>{''.join(cells)}</tr>")
    rows.append('<tr><th>real</th><td colspan="6" class="na">refused by design in this run (BAM_LANE_NO_DEVICES=1): exit 2, nothing opened</td></tr>')
    head = "".join(f"<th>{g}</th>" for g in gates)
    return f'<div class="wrap"><table><tr><th>backend</th>{head}</tr>{"".join(rows)}</table></div>'


def parts_table() -> str:
    rows = "".join(
        f"<tr><td><code>{pid}</code></td><td>{role}</td><td>{a}</td><td class=\"{'pass' if b == 'L4' else 'na'}\">{b}</td><td>{gap}</td><td>{need}</td></tr>"
        for pid, role, a, b, gap, need in PARTS)
    return ('<div class="wrap"><table><tr><th>part</th><th>role</th><th>before</th><th>now</th><th>what blocks L2+/L4</th><th>unblocks it</th></tr>'
            f"{rows}</table></div>")


def backend_tabs() -> str:
    buttons = "".join(f'<button data-b="{b}" aria-pressed="{str(b == "mujoco").lower()}">{b}</button>' for b in BACKENDS)
    panes = "".join(f'<div data-pane="{b}" {"" if b == "mujoco" else "hidden"}>{pre(capture(f"once-{b}.txt"))}</div>' for b in BACKENDS)
    return f'<div class="tabs" id="once">{buttons}{panes}</div>'


def checks_tabs() -> str:
    buttons = "".join(f'<button data-b="{b}" aria-pressed="{str(b == "remote").lower()}">{b}</button>' for b in BACKENDS + ["remote-before-fix"])
    panes = "".join(
        f'<div data-pane="{b}" {"" if b == "remote" else "hidden"}><pre>{colour(capture(f"check-pendulum_can11-{b}.txt"))}</pre></div>'
        for b in BACKENDS + ["remote-before-fix"])
    return f'<div class="tabs" id="checks">{buttons}{panes}</div>'


def page() -> str:
    frames_json = json.dumps(FRAMES)
    return f"""<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Hardware Contract v1</title><style>{CSS}</style></head><body><main>
<h1>Hardware contract v1 — the pendulum in sim</h1>
<div class="mut">2026-12-09 · sim2real <code>b7924d4</code> · robot_msgs <code>4af9895</code> (frozen) · bam_ws <code>7f4ed724d</code>, <code>11346982b</code> · robotparts <code>4d3e27b</code></div>

<div class="verdict"><b>The CAN 11 pendulum runs from one folder on five backends with one command, and one conformance suite passes on all five.</b>
The one exception is remote config read-back, which is an expected FAIL until lane L6. Contract v1 (<code>hwc/1</code>) is frozen at robot_msgs <code>4af9895</code>.
On the parts side, only the moteus r4.11 reached Sim ready (L4). The JMC motor, the AD60 gearbox, the fdcanusb and the arm plate are blocked on maker data or on downloads, and nothing was invented to fill them. The five-bar (L4) was deferred, as you redirected, so "0 contract changes for the five-bar" is not tested yet.</div>

<h2>Hero — a real <code>hwi launch</code> on MuJoCo</h2>
<div class="hero"><div class="bar"><button id="play">⏸ pause</button><span id="fi"></span><span>· jog +2° → zero → disable, 10 ms period, replayed from <code>full-pendulum_can11-mujoco.log</code></span></div>
<pre id="term"></pre></div>
<p class="mut">The status row still reads <code>operational</code> after <code>disable</code>. That is by contract: v1's <code>status</code> is one lifecycle value per interface, and per-joint driver mode is not a v1 channel. It is a v2 candidate if you want it.</p>

<h2>Definition of done (Dec 9, sim only)</h2>
<div class="wrap"><table><tr><th>item</th><th>state</th><th>evidence</th></tr>
<tr><td>A folder per robot</td><td class="pass">pendulum ✓</td><td><code>bam_robot_descriptions/hardware/pendulum_can11/</code> (<code>hardware.py</code>, <code>calibration/</code>, <code>hardware.lock.json</code>). Five-bar folder deferred (L4).</td></tr>
<tr><td>One command, any backend, live data</td><td class="pass">✓</td><td><code>hwi launch pendulum_can11 --backend B</code>: a live table over kinematic, mock, analytical, mujoco and remote. Real is refused in a no-devices run.</td></tr>
<tr><td>Values checked against datasheet ranges</td><td class="pass">✓ (velocity, effort)</td><td>The ranges come from robotparts specs (see <code>hwi show</code> below). Position is NOT CHECKED because the hinge is continuous.</td></tr>
<tr><td>Config set → read back</td><td class="pass">✓ local</td><td>G3: <code>configure(period_s, cap_nm)</code> reads back and restores the record. Remote is an expected FAIL (I-016, lane L6).</td></tr>
<tr><td>One conformance suite across backends</td><td class="pass">✓</td><td>100 passed, 12 skipped (importorskips), 1 xfailed (remote G3). Six mutants each fail on their own measurement.</td></tr>
<tr><td>Component standard frozen as contract v1</td><td class="pass">✓</td><td>PEP 0003, with the frozen surface golden. Mutation-tested: adding a kwarg to <code>verbs.jog</code> turns it red.</td></tr>
<tr><td>Five-bar needs 0 contract changes</td><td class="na">not tested</td><td>KPI = 0 commits under <code>control/</code> since the freeze, but that is vacuous until L4 runs.</td></tr>
<tr><td>Sub-assemblies pinned by hash</td><td class="pass">✓</td><td><code>hwc-lock/1</code> sha256 content hash; children pinned transitively; <code>hwi lock --check</code>.</td></tr>
</table></div>

<h2>Conformance matrix — <code>hwi check pendulum_can11</code></h2>
{matrix()}
<p class="mut">G4 on kinematic and remote has no independent truth, because the camera step equals the commanded step. The click-through below shows the full output of every gate. "remote-before-fix" is the flake that the final acceptance caught.</p>
{checks_tabs()}

<h2>Fixed after acceptance: remote rate flake</h2>
<ul><li><b>Was:</b> remote G1 failed 4 of 7 runs. The wall-clock rate was off by 2.7 % against a 1 % limit at load average 12–14, with 0 drops.</li>
<li><b>Cause:</b> the remote core over a <i>simulated</i> plant is a Python loop paced by this same loaded host. Its wall rate measured the scheduler, not the contract.</li>
<li><b>Fix</b> (sim2real <code>b7924d4</code>): a simulated plant, remote included, is now rated on its source stamps. Real hardware keeps the host wall clock. Drops are still counted on the source stamps, so the remote drop mutant still fails.</li>
<li><b>Proof:</b> 5 of 5 remote checks green at load average 13.3. The full suite is unchanged at 100 passed / 12 skipped / 1 xfailed.</li></ul>

<h2>One frame per backend — <code>hwi launch --once</code></h2>
{backend_tabs()}

<h2>The folder, as <code>hwi show</code> sees it</h2>
{pre(capture("show-pendulum_can11.txt"))}

<h2>Parts first — the pendulum's parts on the robotparts ladder</h2>
<p>Following your note ("start with parts"), each pendulum part was pushed toward Sim ready (L4) against the repo's own <code>readiness_of</code>. <code>tests/acceptance_pendulum_parts</code> pins it: the floor tests fail on any regression, and the strict xfails flip red the day a blocker clears.</p>
{parts_table()}
<p class="mut">L4 for the moteus is local and published on the next robotparts release. Also found: <code>pendulum.py</code> sets <code>PLATE_MASS_KG = 3.703</code>, but the robotparts arm plate is 0.735 kg (CAD, steel). The plant's actuator numbers (armature, coulomb, gear 10) are as-mounted twin values, not read from the part records.</p>

<h2>Decided for you</h2>
<ul>
<li>v1 types are plain frozen dataclasses, not <code>Msg</code> subclasses. Undo: <code>git -C /home/bam/robot_msgs revert 4af9895</code> (the whole freeze)</li>
<li>G1 rate is judged on the source clock for simulated plants. Undo: <code>git -C /home/bam/sim2real revert b7924d4</code></li>
<li>Drops are counted on source stamps, and late wall deliveries are reported but not failed.</li>
<li>Analytical and MuJoCo use stock <code>Gains()</code> (kp 400, kd 10), not the CAN 11 board PID, so that bam_rack_twin stays out of the import graph. A +2° jog droops to about +0.4° under gravity.</li>
<li>The moteus MJCF is built from primitives, not a mesh. Undo: <code>git -C /home/bam/robotparts revert 4d3e27b</code></li>
<li>No custom viewer. Live data is the <code>hwi</code> table; Foxglove/Rerun output is the next step, not built here.</li>
</ul>

<h2>Left</h2>
<ul>
<li><b>L4 five-bar folder</b> and <b>L6 remote configure</b>: their briefs are ready in the build plan, and they were deferred on your redirect.</li>
<li>The bam_ws commits (<code>7f4ed724d</code>, <code>11346982b</code>) are committed on local <code>main</code> but <b>not pushed</b>. That <code>main</code> is 3381 commits behind <code>origin/main</code>, and reconciling that is not this lane's call.</li>
<li>Two robotparts <code>tests/core</code> failures (finite_numbers, release_rule) touch no part folder. They look pre-existing but were not baseline-confirmed.</li>
</ul>

<h2>Needs you</h2>
<ul>
<li><b>Downloads</b> (each needs your OK): the AD60 photo (omc-stepperonline.com), the mjbots STEPs for fdcanusb, XT30 and PH3, and the JMC full datasheet (jmc-motion.com). The AD60 needs its continuous torque.</li>
<li><b>Arm plate:</b> a STEP export of "One Dof Test Rig – 60mm JMC Servo", plus somewhere public on a BAM domain to cite it from.</li>
<li><b>JMC peak torque:</b> 1.28 (drawing) or 1.3 (selection list)? Both are kept as a conflict until a source settles it.</li>
</ul>
</main>
<script>
const F={frames_json};let i=0,on=true;const T=document.getElementById('term'),I=document.getElementById('fi'),P=document.getElementById('play');
function show(){{T.textContent=F[i];I.textContent='frame '+(i+1)+' / '+F.length}}show();
setInterval(()=>{{if(on){{i=(i+1)%F.length;show()}}}},1100);P.onclick=()=>{{on=!on;P.textContent=on?'⏸ pause':'▶ play'}};
for(const id of ['once','checks']){{const box=document.getElementById(id);box.querySelectorAll('button').forEach(b=>b.onclick=()=>{{
box.querySelectorAll('button').forEach(x=>x.setAttribute('aria-pressed',x===b));box.querySelectorAll('[data-pane]').forEach(p=>p.hidden=p.dataset.pane!==b.dataset.b)}})}}
</script></body></html>"""


if __name__ == "__main__":
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(page())
    print(OUT, OUT.stat().st_size, "bytes", len(FRAMES), "frames")
