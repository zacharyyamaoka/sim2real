"""Build reports/pendulum-short-suite-<date>.html: the CAN 11 pendulum's short acceptance suite, twin vs real, with the commands.

    .venv/bin/python docs/build_report_pendulum_short_suite.py [--real <short/<stamp>.json>] [--twin <...>] [--out <html>]

Reads the suite results (sim2real.hardware.pendulum_short: ~/.local/share/robot_acceptance{,_twin}/pendulum_can11/short/latest.json)
and, for the real run, the ladder session's own samples (q_target vs q, the bus voltage) for the plots. Stdlib + numpy only: the plots
are inline SVG polylines of the recorded samples, nothing drawn that the runner did not record.
"""

from __future__ import annotations

import argparse
import html
import json
import math
import time
from pathlib import Path

import numpy as np

HOME = Path.home()
REAL = HOME / ".local/share/robot_acceptance/pendulum_can11/short/latest.json"
TWIN = HOME / ".local/share/robot_acceptance_twin/pendulum_can11/short/latest.json"
PY = "/home/bam/sim2real/.venv/bin/python"
ENV = ("env -u VIRTUAL_ENV PYTHONPATH=/home/bam/sim2real/src:/home/bam/bam_ws/src/core/robot_skills/src:/home/bam/bam_ws/src/core/robot_behaviour_tree/src:"
       "/home/bam/bam_ws/src/core/robot_diagnostics/src:/home/bam/robot_metrics/src")
COMMANDS = {"twin": f"{ENV} {PY} -m sim2real.hardware.pendulum_short twin",
            "real": f"{ENV} {PY} -m sim2real.hardware.pendulum_short real"}
COLORS = {"pass": "#1a7f37", "fail": "#cf222e", "partial": "#9a6700", "not_run": "#6e7781"}


def chip(status: str) -> str:
    return f'<span class="chip" style="background:{COLORS.get(status, "#6e7781")}">{html.escape(status)}</span>'


def numbers(row: dict | None) -> str:
    if not row:
        return ""
    ms = row.get("measurements") or (row.get("direct") or {}).get("measurements") or []
    parts = []
    for m in ms[:4]:
        value = m.get("value")
        if isinstance(value, float):
            value = f"{value:.3g}"
        bound = " ".join(x for x in (f"&ge;{m['low']:g}" if m.get("low") is not None else "", f"&le;{m['high']:g}" if m.get("high") is not None else "") if x)
        mark = "" if m.get("outcome") in (None, "pass") else " ✗"
        parts.append(f"{html.escape(str(m.get('name')))} = <b>{html.escape(str(value))}</b> {html.escape(m.get('unit') or '')} {bound}{mark}")
    reason = (row.get("evidence") or {}).get("reason")
    if reason and not parts:
        parts.append(f"<i>{html.escape(reason[:220])}</i>")
    return "<br>".join(parts)


def svg_plot(series: list[tuple[str, np.ndarray, np.ndarray, str]], *, title: str, unit: str, w: int = 860, h: int = 240) -> str:
    xs = np.concatenate([s[1] for s in series])
    ys = np.concatenate([s[2] for s in series])
    ok = np.isfinite(xs) & np.isfinite(ys)
    x0, x1 = float(xs[ok].min()), float(xs[ok].max())
    y0, y1 = float(ys[ok].min()), float(ys[ok].max())
    pad = 0.05 * (y1 - y0 or 1.0)
    y0, y1 = y0 - pad, y1 + pad
    L, R, T, B = 56, 12, 26, 30

    def px(x, y):
        return L + (x - x0) / (x1 - x0 or 1) * (w - L - R), T + (y1 - y) / (y1 - y0 or 1) * (h - T - B)

    out = [f'<svg viewBox="0 0 {w} {h}" class="plot" role="img" aria-label="{html.escape(title)}">',
           f'<text x="{L}" y="16" class="t">{html.escape(title)}</text>']
    for k in range(5):
        y = y0 + (y1 - y0) * k / 4
        _, py = px(x0, y)
        out.append(f'<line x1="{L}" x2="{w - R}" y1="{py:.1f}" y2="{py:.1f}" class="grid"/><text x="{L - 6}" y="{py + 4:.1f}" class="ax" text-anchor="end">{y:.3g}</text>')
    out.append(f'<text x="{w - R}" y="{h - 8}" class="ax" text-anchor="end">time (s)</text><text x="4" y="{T - 6}" class="ax">{html.escape(unit)}</text>')
    for k in range(6):
        x = x0 + (x1 - x0) * k / 5
        pxx, _ = px(x, y0)
        out.append(f'<text x="{pxx:.1f}" y="{h - 12}" class="ax" text-anchor="middle">{x:.0f}</text>')
    for i, (name, x, y, color) in enumerate(series):
        keep = np.isfinite(x) & np.isfinite(y)
        step = max(1, int(keep.sum() / 1500))
        pts = " ".join(f"{a:.1f},{b:.1f}" for a, b in (px(float(u), float(v)) for u, v in zip(x[keep][::step], y[keep][::step])))
        out.append(f'<polyline points="{pts}" fill="none" stroke="{color}" stroke-width="1.4"/>')
        out.append(f'<text x="{w - R - 4}" y="{T + 14 * (i + 1)}" class="ax" text-anchor="end" fill="{color}">{html.escape(name)}</text>')
    out.append("</svg>")
    return "".join(out)


def ladder_plots(real: dict | None) -> str:
    folder = None
    for row in (real or {}).get("rows", []):
        if row["gate"] == "P4":
            folder = (row.get("evidence") or {}).get("session") or ((row.get("direct") or {}).get("evidence") or {}).get("session")
    folder = folder or ((real or {}).get("rack") or {}).get("scored_sessions", {}).get("P4")
    if not folder or not Path(folder).is_dir():
        return "<p class='muted'>No real ladder session was flown, so there is no plot.</p>"
    runs = sorted(Path(folder, "runs").glob("s*_can11_*.npz"))
    if not runs:
        return "<p class='muted'>The ladder session recorded no runs.</p>"
    t_all, target, measured, err, volts = [], [], [], [], []
    offset = 0.0
    for npz in runs:
        d = np.load(npz)
        t = np.asarray(d["t"], float)
        t = t - t[0] + offset
        offset = t[-1] + 1.0
        t_all.append(t)
        target.append(np.degrees(np.asarray(d["q_target"], float)))
        measured.append(np.degrees(np.asarray(d["q"], float)))
        err.append(np.degrees(np.asarray(d["q"], float) - np.asarray(d["q_target"], float)))
        volts.append(np.asarray(d["voltage"], float) if "voltage" in d.files else np.full_like(t, np.nan))
    t, target, measured, err, volts = (np.concatenate(a) for a in (t_all, target, measured, err, volts))
    return (svg_plot([("target", t, target, "#8c959f"), ("measured", t, measured, "#0969da")],
                     title=f"Real P4 / P5 ladder 0.1 → 1.0 ({len(runs)} rungs back to back): joint angle", unit="deg")
            + svg_plot([("q − target", t, err, "#cf222e")], title="Tracking error (P4: peak ≤ 1.5°)", unit="deg")
            + svg_plot([("bus", t, volts, "#9a6700")], title="Bus voltage (P5: peak ≤ 44 V, the board's rating)", unit="V")
            + f"<p class='muted'>Source: <code>{html.escape(str(folder))}</code></p>")


def table(twin: dict | None, real: dict | None) -> str:
    rows = {r["gate"]: r for r in (twin or {}).get("rows", [])}
    rrows = {r["gate"]: r for r in (real or {}).get("rows", [])}
    gates = (twin or real or {}).get("gates") or []
    out = ["<table><thead><tr><th>Gate</th><th>What</th><th>Twin</th><th>Twin numbers</th><th>Real (tree)</th><th>Real numbers</th></tr></thead><tbody>"]
    for g in gates:
        tw, rl = rows.get(g), rrows.get(g)
        direct = (rl or {}).get("direct") or {}
        real_cell = chip(rl["status"]) if rl else "—"
        if rl and direct and direct.get("status") != rl["status"]:
            real_cell += f"<div class='muted'>asked directly: {chip(direct['status'])}</div>"
        real_nums = numbers(rl) if rl and rl.get("measurements") else numbers({"measurements": direct.get("measurements"), "evidence": direct.get("evidence") or (rl or {}).get("evidence")})
        out.append(f"<tr><td><b>{g}</b></td><td>{html.escape((tw or rl or {}).get('title', ''))}</td><td>{chip(tw['status']) if tw else '—'}</td>"
                   f"<td class='n'>{numbers(tw)}</td><td>{real_cell}</td><td class='n'>{real_nums}</td></tr>")
    out.append("</tbody></table>")
    return "".join(out)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--real", type=Path, default=REAL)
    parser.add_argument("--twin", type=Path, default=TWIN)
    parser.add_argument("--out", type=Path, default=Path(f"/home/bam/sim2real/reports/pendulum-short-suite-{time.strftime('%Y-%m-%d')}.html"))
    parser.add_argument("--notes", type=Path, help="an HTML fragment of findings to include")
    args = parser.parse_args()
    twin = json.loads(args.twin.read_text()) if args.twin.is_file() else None
    real = json.loads(args.real.read_text()) if args.real.is_file() else None
    rack = (real or {}).get("rack") or {}
    blocked = "".join(f"<li>{html.escape(b)}</li>" for b in rack.get("blocked", []))
    sessions = "".join(f"<li><b>{html.escape(k)}</b> <code>{html.escape(v)}</code></li>" for k, v in (rack.get("scored_sessions") or {}).items())
    verdict = lambda d: chip({"green": "pass", "red": "fail", "amber": "partial"}.get((d or {}).get("verdict"), "not_run")) + f" <b>{html.escape(((d or {}).get('verdict') or 'not run').upper())}</b>"  # noqa: E731
    notes = args.notes.read_text() if args.notes and args.notes.is_file() else ""
    page = f"""<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Pendulum short suite</title><style>
:root{{--bg:#fff;--fg:#1f2328;--muted:#656d76;--line:#d0d7de;--code:#f6f8fa}}
@media (prefers-color-scheme:dark){{:root{{--bg:#0d1117;--fg:#e6edf3;--muted:#8d96a0;--line:#30363d;--code:#161b22}}}}
body{{background:var(--bg);color:var(--fg);font:15px/1.5 system-ui,sans-serif;max-width:1000px;margin:0 auto;padding:16px}}
h1{{font-size:24px;margin:8px 0}} h2{{font-size:18px;margin-top:28px;border-bottom:1px solid var(--line)}}
table{{border-collapse:collapse;width:100%;font-size:13px}} td,th{{border-bottom:1px solid var(--line);padding:6px;text-align:left;vertical-align:top}}
td.n{{font-size:12px}} .chip{{color:#fff;border-radius:10px;padding:1px 8px;font-size:12px;white-space:nowrap}}
code,pre{{background:var(--code);border-radius:6px;font-size:12px}} pre{{padding:10px;overflow-x:auto;white-space:pre-wrap;word-break:break-all}}
.muted{{color:var(--muted);font-size:12px}} .plot{{width:100%;height:auto;margin:6px 0}} .plot .t{{font:600 13px system-ui;fill:var(--fg)}}
.plot .ax{{font:11px system-ui;fill:var(--muted)}} .plot .grid{{stroke:var(--line);stroke-width:1}} .wrap{{overflow-x:auto}}
</style></head><body>
<h1>CAN 11 pendulum: short acceptance suite</h1>
<p>Twin: {verdict(twin)} <span class="muted">{html.escape((twin or {}).get('stamp', ''))}</span> &nbsp;·&nbsp;
Real: {verdict(real)} <span class="muted">{html.escape((real or {}).get('stamp', ''))}</span></p>
<p>Nine gates: S1 identity, S2 board config, P1 gravity torque, S3 encoder sign, S4 homes repeatably, S5 diagnostics clean over the run,
P4 tracks at time factor 1.0, P5 speed ladder 0.1 → 1.0 under the bus maximum, S9 a 30 min sweep. Each runs through robot_skills' acceptance
tree in stage order, so an earlier stage that is not green stops the later ones (<i>not_run</i>). On the real rack every gate is also asked
directly, so its measured number shows even where the tree stopped.</p>
{notes}
<h2>Gates: twin vs real</h2><div class="wrap">{table(twin, real)}</div>
<h2>Blocked</h2><ul>{blocked or '<li>nothing</li>'}</ul>
<h2>Real sessions scored</h2><ul>{sessions or '<li>none</li>'}</ul>
<h2>The real ladder, as recorded</h2>{ladder_plots(real)}
<h2>Commands</h2><p>Twin (about 15 s):</p><pre>{html.escape(COMMANDS['twin'])}</pre>
<p>Real (THE RACK MOVES, about 45 min: holds, a board reboot, bring-up, sweep homes, the ladder, 30 min of S9; add <code>--plan-only</code> to dry-run):</p>
<pre>{html.escape(COMMANDS['real'])}</pre>
<p class="muted">Results: <code>{html.escape(str(args.real))}</code> · <code>{html.escape(str(args.twin))}</code>. Built {time.strftime('%Y-%m-%d %H:%M UTC', time.gmtime())}
by docs/build_report_pendulum_short_suite.py.</p>
</body></html>"""
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(page)
    print(args.out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
