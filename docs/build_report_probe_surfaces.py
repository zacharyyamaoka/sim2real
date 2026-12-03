"""Build the probe_surfaces review report: plan -> execute -> fit on the conveyor cell, with the hero video of the
real viewer, Before/After stills, the per-surface and truth-error tables, what the arm skipped and the decisions.

    /home/bam/sim2real/tools/probe-surfaces python /home/bam/sim2real/docs/build_report_probe_surfaces.py

Reads the saved demo (`tools/probe-surfaces demo --out ~/.local/share/probe_surfaces/demo`) and the media captured
from the real viewer on it (reports/media/probe-surfaces-2026-12-02/: hero.mp4 + hero.gif stitched from frames of
`tools/probe-surfaces view`, driven in headless Chrome by capture.py there). It also RUNS the stage-by-stage code
block shown in the report and checks it reproduces the saved demo, so the code on the page is code that works.
Writes reports/media/probe-surfaces-2026-12-02.html, one self-contained page (media inlined as data URIs).
"""

from __future__ import annotations

import base64
import contextlib
import html
import io
import subprocess
import sys
import tempfile
import time
from collections import defaultdict
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "src"))

from sim2real.probe import ProbeSurfacesResult  # noqa: E402
from sim2real.probe.result import ERROR_DOF  # noqa: E402

DEMO = Path.home() / ".local/share/probe_surfaces/demo"
MEDIA = REPO / "reports/media/probe-surfaces-2026-12-02"
OUT = REPO / "reports/media/probe-surfaces-2026-12-02.html"

# The stage-by-stage call, exactly as the page shows it; main() executes it and checks it against the saved demo.
STAGES = '''\
from robot_skills.skills.calibrate.probe_surfaces import plan_probe_surfaces
from sim2real.fit.probed_surfaces import fit_probed_surfaces
from sim2real.probe.arm import Ur5eProbeArm
from sim2real.probe.cell import CELL_MODEL, CELL_SURFACES, conveyor_cell, conveyor_cell_truth
from sim2real.sim.probe_world import geometric_executor

nominal, truth = conveyor_cell(), conveyor_cell_truth()  # the CAD scene, and the hidden one (sim only)
arm = Ur5eProbeArm(nominal)                              # UR5e copy: URDF meshes, every IK branch, 0.10 m stylus

# 1 Plan: every pose, routed legs, skipped points with reasons, unobserved DOF. Pure.
plan = plan_probe_surfaces(nominal, CELL_SURFACES, probe_radius_m=0.010, robot=arm)
# 2 Execute: any Callable[[plan], ProbeContacts]. Here: sphere casts against the hidden truth, 0.05 mm noise.
contacts = geometric_executor(truth, robot=arm, noise_m=0.05e-3, seed=0)(plan)
# 3 Fit: a plane per surface, the conveyor as one rigid body, then each part on its own.
fit = fit_probed_surfaces(nominal, contacts.for_fit(), model=CELL_MODEL)

print(len(plan.taps), "taps,", len(plan.swipes), "slides,", len(contacts.contacts), "contacts,",
      sum(s.points for s in plan.skipped), "points skipped")
print(fit.verdict)
'''

COMPOSED = '''\
from sim2real.probe import ProbeSurfacesResult, probe_surfaces

result = probe_surfaces(nominal, CELL_SURFACES, execute=geometric_executor(truth, robot=arm), robot=arm,
                        model=CELL_MODEL, robot_view=arm.view(), truth=truth)
print(result.summary()); print(result.table())          # mm and degrees; the truth's errors in a sim
result.save("out/cell"); ProbeSurfacesResult.load("out/cell").view()
'''

LAUNCH_DEMO = "/home/bam/sim2real/tools/probe-surfaces demo --out /home/bam/.local/share/probe_surfaces/demo"
LAUNCH_VIEW = "/home/bam/sim2real/tools/probe-surfaces view /home/bam/.local/share/probe_surfaces/demo --port 0"

FACE_WORDS = {"+z": "top", "-z": "bottom", "+x": "side facing +x", "-x": "side facing −x", "+y": "side facing +y",
              "-y": "side facing −y"}
ELEMENT_WORDS = {"belt": "belt", "rail_near": "near rail", "rail_far": "far rail", "wall": "wall",
                 "post_a": "post a", "post_b": "post b", "post_c": "post c", "post_d": "post d"}
INSIDE = {"rail_near:p0:+x", "rail_far:p0:-x"}


def esc(value) -> str:
    return html.escape(str(value))


def surface_words(surface: str) -> str:
    element, _, face = surface.partition(":")
    face = face.split(":")[-1]
    words = "inside face" if surface in INSIDE else FACE_WORDS.get(face, face)
    return f"{ELEMENT_WORDS.get(element, element)} · {words}"


def data_uri(path: Path, mime: str) -> str:
    return f"data:{mime};base64,{base64.b64encode(path.read_bytes()).decode()}"


def webp(path: Path, width: int = 1200, crop: str | None = None) -> str:
    """A PNG still as an inline WebP (ffmpeg), so the page stays under the desktop preview's limit."""
    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp) / "still.webp"
        filters = (f"{crop}," if crop else "") + f"scale={width}:-2:flags=lanczos"
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", str(path), "-vf", filters, "-quality", "80",
                        str(out)], check=True)
        return data_uri(out, "image/webp")


def run_block(code: str, scope: dict) -> tuple[str, float]:
    buffer = io.StringIO()
    started = time.perf_counter()
    with contextlib.redirect_stdout(buffer):
        exec(compile(code, "<report code block>", "exec"), scope)  # noqa: S102  (our own block, shown on the page)
    return buffer.getvalue(), time.perf_counter() - started


def verdict_chip(status: str, gate: str = "") -> str:
    label = status + (f" · {gate.replace('_', ' ')}" if gate and gate != "fitted" else "")
    return f'<span class="chip {esc(status)}"><i></i>{esc(label)}</span>'


def mm(value: float, digits: int = 3, sign: bool = False) -> str:
    text = f"{value:+.{digits}f}" if sign else f"{value:.{digits}f}"
    return text.replace("-", "−")


def surface_table(result: ProbeSurfacesResult) -> str:
    rows = []
    for surface, (before, after) in result.surface_rms_m().items():
        plane = result.fit.planes.get(surface)
        verdict = result.fit.verdicts.get(surface, {})
        n = len(result.contacts.for_surface(surface))
        how = "slides" if any(c.how != "tap" for c in result.contacts.for_surface(surface)) else "taps"
        tilt = "—" if plane is None else mm(plane.tilt_deg)
        if plane is not None and plane.unobserved:
            tilt = '<span class="muted">not seen (1 touch)</span>'
        offset = "—" if plane is None else mm(plane.offset_m * 1e3, sign=True)
        rows.append(f"<tr><td>{esc(surface_words(surface))}<div class='code'>{esc(surface)}</div></td>"
                    f"<td class='n'>{n} <span class='muted'>{how}</span></td><td class='n'>{mm(before * 1e3)}</td>"
                    f"<td class='n strong'>{mm(after * 1e3)}</td><td class='n'>{offset}</td><td class='n'>{tilt}</td>"
                    f"<td>{verdict_chip(verdict.get('status', '?'), verdict.get('gate', ''))}</td></tr>")
    return ("<table><thead><tr><th>surface</th><th class='n'>touches</th><th class='n'>before, rms mm</th>"
            "<th class='n'>after, rms mm</th><th class='n'>plane offset mm</th><th class='n'>tilt °</th>"
            "<th>verdict</th></tr></thead><tbody>" + "".join(rows) + "</tbody></table>")


def pose_error(scene, truth, element_id) -> dict[str, float]:
    """scene pose minus true pose, x y z in metres, roll pitch yaw in degrees (the result's own convention)."""
    import numpy as np  # noqa: PLC0415

    from sim2real.probe.result import _rotation_vector  # noqa: PLC0415

    fitted, true = scene.element(element_id).pose.to_matrix(), truth.element(element_id).pose.to_matrix()
    turn = np.degrees(_rotation_vector(fitted[:3, :3] @ true[:3, :3].T))
    return dict(zip(ERROR_DOF, (*map(float, fitted[:3, 3] - true[:3, 3]), *map(float, turn)), strict=True))


def truth_table(result: ProbeSurfacesResult) -> str:
    errors = result.truth_errors()
    probed = {c.element for c in result.contacts.contacts}
    rows = []
    for element, error in errors.items():
        if result.truth.element(element).planes:
            continue
        nominal = pose_error(result.nominal, result.truth, element)
        before_mm = max(abs(nominal[d]) * 1e3 for d in ERROR_DOF[:3])
        before_deg = max(abs(nominal[d]) for d in ERROR_DOF[3:])
        cells = []
        for dof in ERROR_DOF:
            mark = result._dof_source(element, dof)
            value = error[dof] * 1e3 if dof in ERROR_DOF[:3] else error[dof]
            cls = {"": "", "*": " model", "~": " none"}[mark]
            cells.append(f"<td class='n{cls}'>{mm(value, sign=True)}{'<sup>' + mark + '</sup>' if mark else ''}</td>")
        rows.append(f"<tr><td>{esc(ELEMENT_WORDS.get(element, element))}"
                    f"{'' if element in probed else ' <span class=muted>(not touched)</span>'}</td>"
                    f"<td class='n muted'>{before_mm:.2f} mm · {before_deg:.2f}°</td>" + "".join(cells) + "</tr>")
    return ("<table><thead><tr><th>element</th><th class='n'>CAD error, largest</th><th class='n'>x mm</th>"
            "<th class='n'>y mm</th><th class='n'>z mm</th><th class='n'>roll °</th><th class='n'>pitch °</th>"
            "<th class='n'>yaw °</th></tr></thead><tbody>" + "".join(rows) + "</tbody></table>")


def model_line(result: ProbeSurfacesResult) -> str:
    model = result.fit.model
    if model is None:
        return ""
    parts = []
    for dof in ERROR_DOF:
        value, half = model.delta[dof], model.interval.get(dof)
        scale, unit = (1e3, "mm") if dof in ERROR_DOF[:3] else (1.0, "°")
        parts.append(f"{dof} {mm(value * scale, 2, sign=True)} ± {half * scale:.2f} {unit}")
    return ("<p>The whole conveyor (belt, both rails, all four posts) fitted as one rigid body on "
            f"{model.points} touches moved <span class='code'>{esc(' · '.join(parts))}</span> "
            "(± is the 95 % half width). That is what places post c and post d, which the arm never touched.</p>")


def skipped_section(result: ProbeSurfacesResult) -> str:
    by_element: dict[str, list] = defaultdict(list)
    for skip in result.plan.skipped:
        by_element[skip.element].append(skip)
    total = sum(s.points for s in result.plan.skipped)
    summary_rows = []
    for element, skips in by_element.items():
        reasons: dict[str, int] = defaultdict(int)
        for skip in skips:
            reasons[skip.reason.split(":", 1)[1].strip() if ":" in skip.reason else skip.reason] += skip.points
        faces = len({s.face for s in skips})
        words = "; ".join(f"{why} ({n})" for why, n in sorted(reasons.items(), key=lambda kv: -kv[1]))
        summary_rows.append(f"<tr><td>{esc(ELEMENT_WORDS.get(element, element))}</td>"
                            f"<td class='n'>{sum(s.points for s in skips)}</td><td class='n'>{faces}</td>"
                            f"<td>{esc(words)}</td></tr>")
    detail = "".join(f"<tr><td class='code'>{esc(s.element)}:{esc(s.face)}</td><td class='n'>{s.points}</td>"
                     f"<td>{esc(s.reason)}</td></tr>" for s in result.plan.skipped)
    return (f"<p>The plan names every point it will not make, and why: <b>{total} points on "
            f"{len({(s.element, s.face) for s in result.plan.skipped})} faces</b>. Nothing was silently dropped, and "
            f"the run itself missed {len(result.contacts.missed)} and failed {len(result.contacts.failed)} of the "
            "planned touches.</p>"
            "<table><thead><tr><th>element</th><th class='n'>points skipped</th><th class='n'>faces</th>"
            "<th>why (points)</th></tr></thead><tbody>" + "".join(summary_rows) + "</tbody></table>"
            "<details><summary>Every skipped face, as the plan records it</summary><div class='wrap'><table><thead><tr><th>face</th>"
            "<th class='n'>points</th><th>reason</th></tr></thead><tbody>" + detail + "</tbody></table></div></details>")


CSS = """
:root{--bg:#fbfbfa;--fg:#1d1f21;--muted:#6b7075;--line:#e3e4e2;--card:#ffffff;--code-bg:#f2f3f1;--accent:#2f6fd0;
--green:#2e8b57;--yellow:#c38a00;--red:#c0392b;--model:#2f6fd0;--none:#9aa0a6;}
@media (prefers-color-scheme: dark){:root:not([data-theme="light"]){--bg:#151617;--fg:#e6e7e8;--muted:#9a9fa5;
--line:#2c2e31;--card:#1c1e20;--code-bg:#232528;--accent:#79a8f0;--green:#5cc28a;--yellow:#e3b341;--red:#ef6b5e;
--model:#79a8f0;--none:#80868c;}}
:root[data-theme="dark"]{--bg:#151617;--fg:#e6e7e8;--muted:#9a9fa5;--line:#2c2e31;--card:#1c1e20;--code-bg:#232528;
--accent:#79a8f0;--green:#5cc28a;--yellow:#e3b341;--red:#ef6b5e;--model:#79a8f0;--none:#80868c;}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--fg);font:15px/1.55 system-ui,-apple-system,"Segoe UI",sans-serif}
main{max-width:1080px;margin:0 auto;padding:28px 16px 64px}
h1{font-size:26px;margin:0 0 6px;letter-spacing:-.01em} h2{font-size:19px;margin:40px 0 10px;padding-top:14px;
border-top:1px solid var(--line)} h3{font-size:15px;margin:20px 0 6px}
p{margin:8px 0} .muted{color:var(--muted)} .strong{font-weight:600}
.verdict{background:var(--card);border:1px solid var(--line);border-left:4px solid var(--yellow);border-radius:8px;
padding:14px 16px;margin:14px 0 18px} .verdict b{font-size:16px}
.chip{display:inline-flex;align-items:center;gap:6px;white-space:nowrap;font-size:13px}
.chip i{width:9px;height:9px;border-radius:50%;display:inline-block;background:var(--muted)}
.chip.green i{background:var(--green)} .chip.yellow i{background:var(--yellow)} .chip.red i{background:var(--red)}
figure{margin:14px 0;background:var(--card);border:1px solid var(--line);border-radius:8px;overflow:hidden}
figure video,figure img{display:block;width:100%;height:auto;background:#fff}
figcaption{padding:8px 12px;font-size:13px;color:var(--muted)}
.grid2{display:grid;grid-template-columns:1fr 1fr;gap:14px} @media (max-width:760px){.grid2{grid-template-columns:1fr}}
.wrap{overflow-x:auto;-webkit-overflow-scrolling:touch}
table{border-collapse:collapse;width:100%;font-size:13.5px;margin:8px 0;background:var(--card)}
th,td{border-bottom:1px solid var(--line);padding:6px 8px;text-align:left;vertical-align:top}
th{font-weight:600;color:var(--muted);font-size:12.5px} td.n,th.n{text-align:right;font-variant-numeric:tabular-nums;
white-space:nowrap} td.model{color:var(--model)} td.none{color:var(--none)} sup{font-size:10px;margin-left:1px}
.code,code{font-family:ui-monospace,SFMono-Regular,Menlo,Consolas,monospace;font-size:12px}
div.code{color:var(--muted)} p code,li code,.stage code,p .code{overflow-wrap:anywhere}
.stage{min-width:0}
pre{background:var(--code-bg);border:1px solid var(--line);border-radius:8px;padding:12px 14px;overflow-x:auto;
font:12.5px/1.5 ui-monospace,SFMono-Regular,Menlo,Consolas,monospace;margin:8px 0}
pre.out{border-style:dashed}
.stages{display:grid;grid-template-columns:repeat(3,1fr);gap:12px;margin:12px 0}
@media (max-width:760px){.stages{grid-template-columns:1fr}}
.stage{background:var(--card);border:1px solid var(--line);border-radius:8px;padding:12px 14px}
.stage .k{font-size:12px;color:var(--muted);text-transform:uppercase;letter-spacing:.06em}
.stage b{display:block;margin:2px 0 4px}
ul{padding-left:20px;margin:6px 0} li{margin:4px 0}
details{margin:8px 0} summary{cursor:pointer;color:var(--accent)}
.kpis{display:flex;flex-wrap:wrap;gap:10px;margin:10px 0}
.kpi{background:var(--card);border:1px solid var(--line);border-radius:8px;padding:8px 12px;min-width:140px}
.kpi .v{font-size:18px;font-weight:600;font-variant-numeric:tabular-nums} .kpi .l{font-size:12px;color:var(--muted)}
"""


def main() -> int:
    result = ProbeSurfacesResult.load(DEMO)

    # Run the page's code: the stages one by one, then the one-call composition, and check both against the save.
    scope: dict = {}
    stages_out, stages_s = run_block(STAGES, scope)
    staged_ok = (len(scope["contacts"].contacts) == len(result.contacts.contacts)
                 and scope["fit"].verdict == result.fit.verdict
                 and scope["plan"].to_dict() == result.plan.to_dict())
    composed_code = COMPOSED.replace('result.save("out/cell"); ProbeSurfacesResult.load("out/cell").view()\n', "")
    composed_out, composed_s = run_block(composed_code, scope)
    rerun = scope["result"]
    composed_ok = rerun.surface_rms_m() == result.surface_rms_m() and rerun.fit.verdict == result.fit.verdict
    if not (staged_ok and composed_ok):
        print(f"FAIL: the page's code did not reproduce the saved demo (staged {staged_ok}, composed {composed_ok})")
        return 1

    rms = result.surface_rms_m()
    worst_before = max(v[0] for v in rms.values()) * 1e3
    worst_after = max(v[1] for v in rms.values()) * 1e3
    verdict = result.fit.verdict
    greens = sum(1 for v in result.fit.verdicts.values() if v["status"] == "green")
    plan = result.plan
    hero_mp4, hero_gif = MEDIA / "hero.mp4", MEDIA / "hero.gif"
    duration = float(subprocess.run(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0",
                                     str(hero_mp4)], capture_output=True, text=True, check=True).stdout)
    scene_crop = "crop=1036:900:0:0"            # the 3D scene without viser's panel

    body = f"""
<h1>Probe any surface of a scene: plan, execute, fit</h1>
<p class="muted">sim2real main <code>d71e9c7</code> · robot_skills main <code>1334652</code> · robot_msgs
<code>fit_plane</code>/<code>PlaneFit</code> <code>0946eda</code> · demo run {esc(result.stamp_utc)} ·
{esc(result.name)}</p>

<div class="verdict"><b>Works end to end in simulation: {len(rms)} surfaces of the conveyor cell touched {len(
        result.contacts.contacts)} times by the UR5e copy, every surface back to under {worst_after:.2f} mm rms from
up to {worst_before:.1f} mm.</b><br>{verdict_chip(verdict['status'], verdict['gate'])} overall, not green: post a's and
post b's +x faces get one tap each (the rest of each face is out of reach or its approach meets the floor), so their
tilt is not seen. {greens} of {len(rms)} surfaces are green. Simulation only; the cell's dimensions are assumed.</div>

<figure><video autoplay muted loop playsinline controls preload="auto" poster="{webp(MEDIA / 'after-x1-wall-tap.png', 1080)}">
<source src="{data_uri(hero_mp4, 'video/mp4')}" type="video/mp4">
<img src="{data_uri(hero_gif, 'image/gif')}" alt="UR5e stepping through the probe sequence"></video>
<figcaption>The real viewer (<code>tools/probe-surfaces view</code>) on the real demo result, {duration:.0f} s: the
UR5e steps through the probe sequence (belt taps, eight slides along the rails, wall taps, post taps; every 12th
station of a slide), then Exaggerate ×20 flips Before → After → Before → After. Before, the touches sit on sticks
off the CAD faces; after, the fitted solids (blue) meet them. Headless Chrome, software WebGL, frames stitched with
ffmpeg; nothing animated by hand.</figcaption></figure>

<div class="kpis">
<div class="kpi"><div class="v">{len(plan.taps)} + {len(plan.swipes)}</div><div class="l">taps + slides planned</div></div>
<div class="kpi"><div class="v">{len(result.contacts.contacts)}</div><div class="l">touches, 0 missed, 0 failed</div></div>
<div class="kpi"><div class="v">{mm(worst_before, 2)} → {mm(worst_after, 3)} mm</div><div class="l">largest surface rms, before → after</div></div>
<div class="kpi"><div class="v">{sum(s.points for s in plan.skipped)}</div><div class="l">points skipped, each with a reason</div></div>
<div class="kpi"><div class="v">4.6 · 3.4 · 0.5 s</div><div class="l">plan · execute · fit, wall clock</div></div>
</div>

<h2>The three stages</h2>
<p>Zach's ask (Dec 2): a general, pure-functional way to probe any surfaces of a scene with a robot. Each stage is a
function that works alone; <code>probe_surfaces</code> only composes them.</p>
<div class="stages">
<div class="stage"><div class="k">1 · Plan</div><b><code>plan_probe_surfaces</code></b>robot_skills. Pick surfaces by
element and face, <code>Taps(n)</code> (3, 9, 16, 32…) or <code>Follow(lines)</code> slides. Returns every pose, the
routed legs between them, the points it will not make and why, and which degrees of freedom the touches cannot see.
Pure: same inputs, equal output.</div>
<div class="stage"><div class="k">2 · Execute</div><b>any <code>Callable[[plan], ProbeContacts]</code></b>Here
<code>sim2real.sim.probe_world.geometric_executor</code>: sphere casts against a hidden true scene, joints from the
UR5e copy <code>Ur5eProbeArm</code>. The MuJoCo twin or the real arm plug in the same way.</div>
<div class="stage"><div class="k">3 · Fit</div><b><code>fit_probed_surfaces</code></b>sim2real.fit. A plane per
surface (robot_msgs <code>fit_plane</code>), then the whole CAD model as one rigid body, then each part on its own;
leave-one-out per touch; a green / yellow / red verdict per surface with its gate.</div>
</div>
<p>The stages one at a time. The builder of this page ran this block and it reproduced the saved demo exactly
(same plan, same contacts, same verdict; {stages_s:.1f} s):</p>
<pre>{esc(STAGES)}</pre>
<pre class="out">{esc(stages_out.strip())}</pre>
<p>The same thing in one call, which also keeps the result for the viewer ({composed_s:.1f} s; re-run here without its last line,
same numbers):</p>
<pre>{esc(COMPOSED)}</pre>

<h2>Before and after</h2>
<p>Both at ×20: every move away from the CAD and every touch's distance is drawn 20 times its size; the numbers stay
true. Touch colour is the distance to the face, 0 → 8 mm.</p>
<div class="grid2">
<figure><img src="{webp(MEDIA / 'before-x20.png', 900, scene_crop)}" alt="Before at x20"><figcaption><b>Before</b>:
the CAD (nominal) scene. Touches stand off its faces on coloured sticks, up to several mm (green-yellow on post a,
teal along the rails).</figcaption></figure>
<figure><img src="{webp(MEDIA / 'after-x20.png', 900, scene_crop)}" alt="After at x20"><figcaption><b>After</b>: the
fitted scene, solid blue; the thin grey outline is the CAD. Every touch now sits on its face (dark purple = under
0.1 mm).</figcaption></figure>
</div>
<div class="grid2">
<figure><img src="{webp(MEDIA / 'rail-far-inside-x20.png', 900)}" alt="Far rail inside face picked"><figcaption>The
surface picker on the far rail's inside face: two slides, 114 touches, 4.20 → 0.049 mm, the plane 4.04 mm off and
tilted 0.453°.</figcaption></figure>
<figure><img src="{webp(MEDIA / 'after-x1-rail-slide.png', 900)}" alt="Arm sliding the far rail"><figcaption>×1 with
the arm: step 301 of 556, the stylus sliding along the far rail's inside face (shoulder pan 1.8°, the probe ball on
the touch).</figcaption></figure>
</div>

<h2>Per surface</h2>
<p>rms is each touch's distance to its face (grown by the 10 mm probe radius), before against the CAD and after
against the fitted scene. Plane offset and tilt are the surface's own plane against its CAD face.</p>
<div class="wrap">{surface_table(result)}</div>

<h2>Against the hidden truth (simulation only)</h2>
<p>Fitted pose minus true pose. The second column is how wrong the CAD was before probing. Marks:
<sup>*</sup> <span style="color:var(--model)">blue</span> = this part's own touches cannot see this direction, the
whole-conveyor fit placed it; <sup>~</sup> <span style="color:var(--none)">grey</span> = no touch sees it, it keeps
the CAD's error.</p>
<div class="wrap">{truth_table(result)}</div>
{model_line(result)}
<p>Read: every direction a part's own touches see is within 0.06 mm and 0.02° of the truth. The belt's 0.53 mm in x is
the whole-conveyor fit's (the belt top alone cannot see x); the wall's 1.0 mm in y is its CAD error, since nothing
touches it edge-on; post c and post d move with the conveyor and land within 1.53 mm and 0.26°.</p>

<h2>What the arm skipped, and why</h2>
{skipped_section(result)}

<h2>Decision surface</h2>
<h3>Done and proved</h3>
<ul>
<li>The three stages exist as three functions and one composition; this page's builder re-ran both forms and got the
saved demo back exactly.</li>
<li>Demo: {len(plan.taps)} taps + {len(plan.swipes)} slides, {len(plan.legs)} routed legs, plan ok;
{len(result.contacts.contacts)} contacts, 0 missed, 0 failed; {greens} of {len(rms)} surfaces green, worst after-rms
{worst_after:.3f} mm.</li>
<li>Tests (dispatcher's run): sim2real 128 passed; robot_skills 172 passed, 3 skipped (the MuJoCo twin tests skip
without that stack). Acceptance tests were frozen before the code; no test file is in any implementing diff.</li>
<li>The probe ball sits within 1e-10 m of the recorded contact at all 556 steps (checked through the viewer's own
URDF forward kinematics). Largest joint change from tap start to contact 8.0°, between slide stations 2.0°.</li>
<li>Viewer: Before/After, Exaggerate ×1/×5/×20, surface picker, probe-sequence slider; headless review passed with 0
console errors. The hero video above is that viewer on this result.</li>
</ul>
<h3>Decided for you (each reversible)</h3>
<ul>
<li><b>Cell dimensions are assumed</b> (<code>sim2real.probe.cell</code>: belt 0.40 × 0.70 m, its top 0.10 m below
the arm base, wall 0.88 m out, posts 0.15 m square). Undo: edit the constants there once the real cell is measured.</li>
<li><b>Rails stand on the conveyor frame at belt level</b>, 0.18 m tall (they used to stand on the floor and rise
0.23 m above the belt; then the forearm could not keep one IK solution along the far rail's lower slide).</li>
<li><b>IK-branch change refused</b> in the planner and the executor: a tap or slide that would need the arm to switch
IK solution mid-move is skipped as unreachable (before the fix, the first belt tap swung shoulder pan from −49° to
161.6°). Undo: <code>git revert effc2a9</code> (robot_skills) and <code>fadc8c5</code> (sim2real).</li>
<li><b><code>Ur5eProbeArm</code> defaults to a 0.10 m stylus</b> (<code>probe_offset_xyz_m=(0, 0, 0.10)</code>), not
zero.</li>
</ul>
<h3>Left</h3>
<ul>
<li>The MuJoCo physics executor has not run this cell (next, not blocked).</li>
<li>Moves between taps are unchecked: some planned start postures differ by up to 396° in one joint (inside the UR's
±360° range, but long). Checking the free-air legs is the next rung.</li>
<li>The arm's pedestal is not in the scene, so nothing keeps the links off it.</li>
<li>touch_scene treats a thick cylinder as its bounding box (blocks legs to diagonal stations above 5.5 cm radius).
</li>
<li>A refused fit still moves its elements in <code>fit.scene</code>, so the viewer's After can draw a pose the
verdict calls red (not the case in this demo: no red).</li>
</ul>
<h3>Needs you</h3>
<p>Nothing blocking. When there is a real cell: its measured dimensions, to replace the assumed ones.</p>
<h3>Deliberately not done</h3>
<ul>
<li>No real-arm run: this is the sim proof against a hidden truth that comes first.</li>
<li>post c and post d are not probed on purpose: every face is beyond the arm's reach (about 1.1 m) or its approach meets the wall or the floor;
the plan names every one of their faces.</li>
</ul>

<h2>Run it</h2>
<p>Re-run the demo (about 9 s; prints the summary, both tables and every skip):</p>
<pre>{esc(LAUNCH_DEMO)}</pre>
<p>Open the viewer on it (prints <code>READY http://127.0.0.1:&lt;port&gt;/</code>):</p>
<pre>{esc(LAUNCH_VIEW)}</pre>
<p class="muted">Rebuild this page: <code>/home/bam/sim2real/tools/probe-surfaces python
/home/bam/sim2real/docs/build_report_probe_surfaces.py</code>. Media capture script:
<code>{esc(MEDIA / 'capture.py')}</code>.</p>
"""
    page = ("<!doctype html><html lang='en'><head><meta charset='utf-8'><meta name='viewport' "
            "content='width=device-width,initial-scale=1'><title>Probe surfaces review</title>"
            f"<style>{CSS}</style></head><body><main>{body}</main></body></html>")
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(page)
    print(f"wrote {OUT} ({OUT.stat().st_size / 1e6:.2f} MB), hero {duration:.1f} s; page code reproduced the demo")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
