"""sim2real on catalog-workbench, clicked through headless: the acceptance checks of the migration.

    env -u VIRTUAL_ENV uv run --isolated --no-project --with-editable /home/bam/robot_msgs python /home/bam/sim2real/site/build.py
    env -u VIRTUAL_ENV uv run --isolated --no-project --with-editable /home/bam/robot_msgs --with playwright python /home/bam/sim2real/site/tests/test_site_flow.py
    env -u VIRTUAL_ENV uv run --isolated --no-project --with-editable /home/bam/robot_msgs --with playwright python /home/bam/sim2real/site/tests/test_site_flow.py --record /abs/capture/dir

Since data-ui 006e9d5 (2026-10-29, PEP 0010 P3 / P5, CONTRACT §33 and §35) also the views it adopts, each measured as drawn: the
gate matrix (cells, columns' x, tones), its peek, the KPI trend against its target, the rack roll-up, threshold bands (Vega's own
guides and y scale), the evidence peek and its link, the path overlay (the scene's painted segments and tube), the verdict voxels
(every drawn cell's value), and a run picked from the runs table (the network log, the clock, Back and Forward).

Since 2026-11-05 also the system-ID oracle on the landing page (site/landing.py over sysid/results): six example cards, each with its
description in, typed tree, schedule coverage, parameters true / nominal / recovered and held-out error before -> after, every number
the committed result's; one page per example at /sysid/<id>/ with every parameter row and, for CAN 11 and the cell, the drift demos.

Since 2026-11-07 also the media (Zach: "a bit more media rich ... video data saved so I could quickly see it ... we can basically always
have a 3D view ... in these cards I was hoping to see an image of the actual deployment"), written before tools/build_media.py and its
pages: a MuJoCo render of each card's MJCF at the top of every oracle card and deployment tile (the file and its sha256 the description's),
every run's link poses for the 3D card (each a turn about the joint axis by the run's own samples' q, read here), the robots it draws
posed at the clock's t, every run whose session recorded its station's camera with that clip and the twin's render of the same instant
(the cut's camera frames recomputed here from the archive's stamps, the two videos following the clock in the browser), a "what you're
looking at" line on every card and run page, and each model's sentence and parameters. The media live outside git (a cache folder).

Since 2026-11-07 also the deployments (Domain model v3, type_cards/CONTRACT.md; Zach: "Ok I like organizing this around Deployments ...
The orcale examples are also deployments its just they are 'Virtual'"), written before site/deployments_pages.py: /deployments/ is a left
filter bar (kind, tags) over data-ui cards of the contract's deployments, each with its render; every node of every deployment's tree has
its page (its tree on the left, its sub-deployments, its runs, the models per entity type, its pinned metrics and coverage over all of its
runs, sel.compute's), measured in the browser and against the contract's own functions.

Since 2026-11-07 also the models by entity type (a page per generic type: its ladder by family, rung, model, parameters, adds, identified here,
used on), the calibration routines both ways (two tabs of data-ui tables) and the parameters view (data-ui: four presets, a column group per
model, the best of each row marked), written before site/models_pages.py; and the deployment pages' models linked to their ladder rows.

Since 2026-10-29 also a station's Schedule tab (bam_rack_twin.schedule's plan, before anything runs), its checks written before
the tab. A port of app/tests/test_app_flow.py's 25 checks onto the migrated site (every one keeps its meaning; where a step moved,
the check says where to), plus the checks that the shell IS the workbench's: the same bar (wordmark, one centred search,
Account), the same trail, record pages with tabs, and every side panel resizable (data-resizable, dragged and measured).
Spatial claims are measured with getBoundingClientRect in headless Chromium, at 1280 and 390 px.

Serves the built site (site/build.py's OUT) with `python3 -m http.server` on a free port in 4711-4799 (never 4700,
Zach's) and stops it by the PID it started. WHY written before the site (the migration brief, 2026-10-29): this file is
the ruler; site/ was built until it passed.
"""

from __future__ import annotations

import argparse
import base64
import colorsys
import contextlib
import hashlib
import json
import math
import os
import re
import socket
import subprocess
import sys
import time
from pathlib import Path
from urllib.parse import unquote

from playwright.sync_api import sync_playwright

SITE = Path(__file__).resolve().parents[1]
REPO = SITE.parent
sys.path.insert(0, str(SITE))
sys.path.insert(1, str(SITE / "vendor"))
# WHY the newest installed shell, not a pinned build: 1243 was cleaned out of the cache on 2026-10-29 and the run died at launch
EXE = str(max(Path.home().glob(".cache/ms-playwright/chromium_headless_shell-*/chrome-headless-shell-linux64/chrome-headless-shell"),
              key=lambda p: int(p.parts[-3].rsplit("-", 1)[1])))
REAL_HUES = (195.0, 230.0)  # data-ui series slot 1, blue
SIM_HUES = (8.0, 40.0)  # data-ui series slot 2, orange, and its lighter/darker members
DEP = "one-dof-test-rack"
FAILS: list[str] = []


def check(ok: bool, what: str) -> None:
    print(("PASS " if ok else "FAIL ") + what, flush=True)
    if not ok:
        FAILS.append(what)


def free_port(lo: int = 4711, hi: int = 4799) -> int:
    busy = subprocess.run(["ss", "-ltnH"], capture_output=True, text=True).stdout
    taken = {int(m) for m in re.findall(r":(\d+)\s", busy)}
    for port in range(lo, hi + 1):
        if port in taken:
            continue
        with socket.socket() as probe:
            try:
                probe.bind(("127.0.0.1", port))
            except OSError:
                continue
        return port
    raise SystemExit(f"no free port in {lo}-{hi}")


def hue(css: str) -> tuple[float, float]:
    m = re.fullmatch(r"#([0-9a-f]{2})([0-9a-f]{2})([0-9a-f]{2})(?:[0-9a-f]{2})?", css.strip().lower())
    rgb = [int(x, 16) for x in m.groups()] if m else [float(x) for x in re.findall(r"[\d.]+", css)[:3]]
    h, _l, s = colorsys.rgb_to_hls(*(v / 255 for v in rgb))
    return h * 360, s


def newest_acceptance() -> tuple[Path, dict]:
    """The newest bam_rack_twin acceptance file in the archive, by its own generated_at: read here independently of the producer."""
    best = None
    for path in Path("/archive/datasets/bam_rig").glob("rack_2026-*/analysis/acceptance*.json"):
        doc = json.loads(path.read_text())
        if isinstance(doc, dict) and str(doc.get("schema", "")).startswith("bam_rack_twin.acceptance/") and doc.get("generated_at"):
            if best is None or doc["generated_at"] > best[1]["generated_at"]:
                best = (path, doc)
    return best


BAM_RIG = Path("/archive/datasets/bam_rig")


def newest_triage() -> tuple[Path, dict] | None:
    """The newest bam_rack_twin gate triage in the archive, by its own written_at: read here independently of the producer."""
    best = None
    for path in BAM_RIG.glob("rack_2026-*/analysis/gates_triage*.json"):
        doc = json.loads(path.read_text())
        if isinstance(doc, dict) and doc.get("written_at") and (best is None or doc["written_at"] > best[1]["written_at"]):
            best = (path, doc)
    return best


def triage_checks(data: Path, path: Path, doc: dict) -> None:
    """Rack leftovers, 2026-11-05 (written before gates_triage_7.json reached the site): the Why it fails page served gates_triage_6.json's
    CAN 11 / CAN 21 lines, written against an older acceptance, each labelled "written for an earlier result". Oracle: the newest triage
    and the newest acceptance in the archive, read here. Every non-passing cell's served explanation carries the triage's words as the
    same result, and those words state the displayed acceptance's own number for the cell."""
    found = newest_triage()
    check(found is not None, "a gate triage is in the archive")
    if found is None:
        return
    tpath, triage = found
    check(Path(str(triage.get("acceptance"))).name == path.name,
          f"the triage the site serves ({tpath.name}) was written against the acceptance it shows ({path.name}; the triage names {Path(str(triage.get('acceptance'))).name})")
    cells = {(c["station"], c["gate"]): c for c in triage.get("cells", [])}
    gates = {(f"can{can}", g["id"]): g for can, st in doc["stations"].items() for g in st["gates"]}
    rows = {(r["station"], r["gate_id"]): r for r in json.loads((data / "why.json").read_text())["rows"]}
    stale, uncited, missing = [], [], []
    for key, gate in gates.items():
        if gate["status"] == "pass":
            continue
        row, cell = rows.get(key), cells.get(key)
        if row is None or cell is None:
            missing.append(f"{key[0]} {key[1]}")
            continue
        served = " ".join(str(row.get(f) or "") for f in ("why", "next", "evidence"))
        if f"[from {tpath.name}" not in served or "written for an earlier result" in served or "not triaged yet" in served:
            stale.append(f"{key[0]} {key[1]}")
        value = gate.get("value")
        number = f"{value:.2f}" if isinstance(value, float) else (str(value) if value is not None else gate["status"])
        if number not in str(cell.get("what_closes_it")) or number not in served:
            uncited.append(f"{key[0]} {key[1]} ({number})")
    check(not missing, f"every non-passing cell has a served row and a triage entry ({missing[:5]})")
    check(not stale, f"every non-passing cell's served explanation carries {tpath.name}'s words as the same result, never 'written for an earlier "
                     f"result' or 'not triaged yet' ({len(stale)}: {stale[:5]})")
    check(not uncited, f"every non-passing cell's explanation cites {path.name}'s own number for it, in the triage and as served ({uncited[:5]})")


def rack_roots(entry: dict) -> tuple[list[Path], list[Path]]:
    """(every folder whose runs are the rack's, the kept builds' folders) from the registry entry and the schedule index it names, read
    here: the archive days, and each LIVE station's runs/ (index.json stations' out); a kept build (index.json kept) holds copies of runs
    its live folder keeps (checked 2026-11-05: all of CAN 12's and CAN 4's), so it is never a root."""
    index = json.loads(Path(entry["schedule_index"]).read_text())
    live = [Path(row["out"]) / "runs" for row in sorted(index["stations"], key=lambda row: row["can_id"]) if (Path(row["out"]) / "runs").is_dir()]
    return [Path(a) for a in entry["archive"]] + live, [Path(k["out"]) for k in index.get("kept", [])]


def station_runs_checks(data: Path, entry: dict) -> None:
    """Rack leftovers, 2026-11-05 (written before the registry indexed them): the run registry listed CAN 11's schedule runs only, so CAN
    21's sessions C and D (t2_ident_heldout-59aa0a41, t2_record_ff_fb-9f67bfd7), CAN 12's and CAN 4's schedule sessions and the 11-05
    warm session were missing from the Runs tab. Oracle: the schedule index and the archive days on disk, read here."""
    rows = json.loads((data / "runs.json").read_text())["rows"]
    indexed = {Path(r["npz"]) for r in rows if r.get("npz")}
    roots, kept = rack_roots(entry)
    want = set()
    for root in roots:
        for npz in root.rglob("*.npz"):
            meta = npz.with_suffix(".json")
            if meta.is_file() and json.loads(meta.read_text()).get("can_id") is not None:
                want.add(npz)
    lost = sorted(str(p) for p in want - indexed)
    check(not lost, f"every recorded run under the archive days and every live station's runs/ is indexed ({len(want)} recorded, {len(indexed)} indexed; "
                    f"missing {len(lost)}: {lost[:3]})")
    per_station = {}
    for root in roots[len(entry["archive"]):]:
        sessions = {p.relative_to(root).parts[0] for p in want if p.is_relative_to(root)}
        per_station[root.parent.name] = (len(sessions), sum(1 for p in indexed if p.is_relative_to(root)))
    check(len(per_station) >= 4 and all(n for _, n in per_station.values()), f"every live station (CAN 4, 11, 12, 21 have runs/ today)'s schedule sessions are indexed ({per_station})")
    can21 = {p.relative_to(roots[0].parent).parts[4] for p in indexed if "schedules/one-dof-test-rack/can21/runs/" in str(p)}
    check({"t2_ident_heldout-59aa0a41", "t2_record_ff_fb-9f67bfd7"} <= can21, f"CAN 21's sessions C and D are indexed ({sorted(can21)})")
    copies = [str(p) for p in indexed if any(p.is_relative_to(k) for k in kept)]
    check(not copies, f"no kept build's copy of a run is indexed beside the live one ({len(copies)}: {copies[:2]})")
    days = sorted(p for p in BAM_RIG.glob("rack_2026-*") if p.is_dir() and p.name >= Path(entry["archive"][0]).name and any(p.rglob("*.npz")))
    listed = {Path(a) for a in entry["archive"]}
    check(all(d in listed for d in days), f"every rack day since the first listed one is an archive day ({[d.name for d in days if d not in listed]} not listed)")


def acceptance_history() -> list[tuple[Path, str, dict]]:
    """Every acceptance file of all eight stations, oldest first: (path, generated_at, {(device, gate): status})."""
    out = []
    for path in Path("/archive/datasets/bam_rig").glob("rack_2026-*/analysis/acceptance*.json"):
        try:
            doc = json.loads(path.read_text())
        except (OSError, ValueError):
            continue
        if isinstance(doc, dict) and str(doc.get("schema", "")).startswith("bam_rack_twin.acceptance/") and doc.get("generated_at") and len(doc.get("stations") or {}) >= 8:
            out.append((path, doc["generated_at"], {(f"CAN {can}", g["id"]): g["status"] for can, st in doc["stations"].items() for g in st["gates"]}))
    return sorted(out, key=lambda x: x[1])


def sha(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def panel(page, title: str):
    """A data-ui view panel by its header title (or its tab's name in a tabbed panel).

    WHY the view chip too (data-ui main, CONTRACT §47, re-vendored 2026-11-30): at 390 px a panel's tabs fold into one chip
    (.dv-viewchip-name holds the open view's name), so the tab locator alone loses the panel on a phone-width viewport."""
    return page.locator(".dd-panel").filter(has=page.locator(
        f".dd-panel-h:has-text('{title}'), [role=tab][data-name='{title}'], .dv-viewchip-name:text-is('{title}')")).first


def open_tab(page, key: str) -> None:
    page.click(f"nav.tabs [role=tab][href='#{key}']")
    page.wait_for_function(f"document.querySelector('[role=tabpanel][data-tab=\"{key}\"]') && !document.querySelector('[role=tabpanel][data-tab=\"{key}\"]').hidden")


def no_sideways_scroll(page) -> tuple[bool, str]:
    sw, vw = page.evaluate("[document.scrollingElement.scrollWidth, innerWidth]")
    return sw <= vw + 1, f"scrollWidth {sw} vs {vw}"


# ---- data-ui 006e9d5 (PEP 0010 P3 / P5, CONTRACT §33, §35): what the views drew, read from the page --------------------------
# A visible panel's <data-views> by its view's name (the open tab's: a hidden tab's dashboard is not measured).
VIEW_JS = """(name) => [...document.querySelectorAll('.dd-panel[data-panel]')].find((s) => { const e = s.querySelector(':scope > data-views');
    return e && e.view && e.view.name === name && s.getClientRects().length > 0; })"""
# the gate matrix as drawn: its column headers, and per row its header and every cell (state, tone, glyph, label, box, colours)
MATRIX_JS = """([scope, name]) => { const root = document.querySelector(scope) || document; const s = [...root.querySelectorAll('.dd-panel[data-panel]')]
    .find((x) => { const e = x.querySelector(':scope > data-views'); return e && e.view && e.view.name === name && x.getClientRects().length > 0; });
  const g = s && s.querySelector('[role=grid]'); if (!g) return null; const box = (e) => { const r = e.getBoundingClientRect(); return [r.left, r.right, r.top, r.bottom]; };
  return { heads: [...g.querySelectorAll('[role=columnheader][data-column]')].map((h) => ({ column: h.dataset.column, text: h.textContent.trim(), box: box(h) })),
    rows: [...g.querySelectorAll('[role=row]')].filter((r) => r.querySelector('[role=gridcell]')).map((r) => ({ label: (r.querySelector('[role=rowheader]') || {}).textContent?.trim() || '',
      cells: [...r.querySelectorAll('[role=gridcell]')].map((c) => { const gl = c.querySelector('.dv-tracker-glyph'); const cs = getComputedStyle(c);
        return { column: c.dataset.column, state: c.dataset.state ?? null, na: c.hasAttribute('data-na'), id: c.dataset.id ?? null, aria: c.getAttribute('aria-label'),
                 tone: (c.className.match(/dv-tone-(\\w+)/) || [])[1] || null, glyph: gl ? gl.textContent.trim() : '', box: box(c), bg: cs.backgroundColor, fg: gl ? getComputedStyle(gl).color : cs.color }; }) })) }; }"""
# a timeseries card's limit guides (CONTRACT §35: the Vega dataset `guides`) and its y scale at each limit
GUIDES_JS = """(name) => { const s = (%s)(name); const t = s && s.querySelector('.dv-view-timeseries'); const v = t && t.vegaView; if (!v) return null;
  let data; try { data = v.data('guides'); } catch (e) { return { missing: String(e) }; } const y = v.scale('y'); const h = v.height();
  return { limits: data.filter((d) => /^limit:/.test(d.guide)).map((d) => ({ guide: d.guide, series: d.series ?? null, value: d.value, py: y(d.value) })),
           zones: data.filter((d) => /^zone:/.test(d.guide)).length, height: h }; }""" % VIEW_JS
# a KPI card's sparkline points (its Vega line), its big number, label and target text
KPI_JS = r"""(name) => { const s = (%s)(name); if (!s) return null; return [...s.querySelectorAll('data-kpi')].map((card) => {
  const ch = card.querySelector('.dv-kpi-history .dv-view-chart'); const v = ch && ch.vegaView; const pts = []; const rules = [];
  const walk = (n) => { if (!n) return; if (n.marktype === 'line' && n.role === 'mark') for (const i of n.items || []) if (i.datum && i.datum.passing !== undefined) pts.push(i.datum.passing);
    if (n.marktype === 'rule' && n.role === 'mark') for (const i of n.items || []) rules.push(i.y); for (const i of n.items || []) if (i.items) walk(i); };
  if (v) walk(v.scenegraph().root);
  // a grouped card draws its history as an SVG sparkline: each reading's mark, read back through its range (aria-label "N readings, lo to hi")
  const svg = card.querySelector('.dv-kpi-spark svg.dv-spark'); let spark = [];
  if (svg) { const m = /([\d.]+) to ([\d.]+)/.exec(svg.getAttribute('aria-label') || ''); const ys = [...svg.querySelectorAll('circle')].map((c) => Number(c.getAttribute('cy')));
    if (m && ys.length) { const lo = Number(m[1]), hi = Number(m[2]), top = Math.min(...ys), bot = Math.max(...ys);
      spark = ys.map((y) => (bot === top ? lo : Math.round(lo + (bot - y) / (bot - top) * (hi - lo)))); } }
  if (!pts.length) pts.push(...spark); const r = (ch || svg || card).getBoundingClientRect();
  return { label: (card.querySelector('.dv-kpi-label') || {}).textContent || '', value: (card.querySelector('.dv-kpi-value') || {}).textContent || '',
           text: card.textContent, points: pts, rules: rules.length, width: r.width, height: r.height }; }); }""" % VIEW_JS
# a tree table's status cells: every row's id and the word and state its `worst` cell draws
TREE_JS = """(name) => { const s = (%s)(name); if (!s) return null; return [...s.querySelectorAll('tbody tr[data-id]')].map((tr) => {
  const b = tr.querySelector('td[data-col="worst"] .dv-state'); const label = tr.querySelector('td[data-col="label"]');
  return { label: label ? label.textContent.trim() : '', state: b ? b.dataset.state : null, word: b ? (b.querySelector('.dv-state-word') || {}).textContent : null,
           glyph: b ? (b.querySelector('.dv-state-glyph') || {}).textContent : null, shown: b ? b.getBoundingClientRect().width > 0 : false }; }); }""" % VIEW_JS
# a tree table's roll-up number columns: every row's label and its passing and cells cells as drawn
ROLLUP_COLS_JS = """(name) => { const s = (%s)(name); if (!s) return null; return [...s.querySelectorAll('tbody tr[data-id]')].map((tr) => {
  const t = (c) => ((tr.querySelector('td[data-col="' + c + '"]') || {}).textContent || '').replace(/[^\\d.]/g, '');
  return { label: ((tr.querySelector('td[data-col="label"]') || {}).textContent || '').trim(), passing: t('passing'), cells: t('cells') }; }); }""" % VIEW_JS
PEEK_JS = """() => { const p = [...document.querySelectorAll('.dv-peek')].find((x) => !x.hidden && x.getClientRects().length > 0); if (!p) return null;
  const a = p.querySelector('a.dv-peek-link'); const r = p.getBoundingClientRect();
  return { text: p.textContent, link: a ? a.href : null, linkText: a ? a.textContent : null, box: [r.left, r.right, r.top, r.bottom],
           sections: [...p.querySelectorAll('.dv-peek-view[data-section]')].map((x) => { const e = x.querySelector('data-views'); const m = e && e.model;
             return { name: x.dataset.section, rows: m ? m.rows.length : null, height: x.getBoundingClientRect().height }; }) }; }"""
SCENE_JS = """(name) => { const s = (%s)(name); const el = s && s.querySelector('.dv-scene3d'); const h = el && el.scene3d; if (!h || !h.renders()) return null;
  const out = { text: s.textContent }; for (const k of ['overlay', 'tube', 'ramp', 'cellColours']) { try { out[k] = typeof h[k] === 'function' ? h[k]() : null; } catch (e) { out[k] = String(e); } }
  const t = s.querySelector(':scope > data-views').tokens(); out.tone = t.tone || null; out.s1 = t.series ? t.series[0] : null; return out; }""" % VIEW_JS
RANK = {"pass": 0, "partial": 1, "warn": 1, "not_run": 2, "fail": 4}  # RobotDx's ranks (data-ui STATUS_ORDER), the test's own copy
RANK_WORD = {0: "pass", 1: "warn", 2: "not run", 4: "fail"}
TONE = {"pass": "good", "partial": "warn", "warn": "warn", "fail": "bad", "not_run": "muted"}


def as_hex(css) -> str | None:
    """'#B42318' or 'rgb(180, 35, 24)' -> '#b42318' (the scene reports hex, the tokens computed CSS)."""
    if not isinstance(css, str):
        return None
    if css.startswith("#"):
        return css.lower()[:7]
    nums = [round(float(x)) for x in re.findall(r"[\d.]+", css)[:3]]
    return "#" + "".join(f"{v:02x}" for v in nums) if len(nums) == 3 else None


def rgb_hue(css: str) -> tuple[float, float]:
    """(hue in degrees, saturation) of a computed CSS colour (rgb()/rgba()/color(srgb …))."""
    nums = [float(x) for x in re.findall(r"[\d.]+", css)[:3]]
    if "color(" in css:
        nums = [v * 255 for v in nums]
    h, _l, s = colorsys.rgb_to_hls(*(v / 255 for v in nums))
    return h * 360, s


@contextlib.contextmanager
def guard(what: str):
    """A block of checks that fails as one check if the page throws (a view missing), so the run goes on to the next block."""
    try:
        yield
    except Exception as error:  # noqa: BLE001
        check(False, f"{what}: stopped by {type(error).__name__}: {str(error).splitlines()[0][:200]}")


def soft_wait(page, js: str, arg=None, timeout: int = 30000) -> bool:
    """page.wait_for_function that reports instead of raising, so a missing view fails its own check and the run goes on."""
    try:
        page.wait_for_function(js, arg=arg, timeout=timeout)
        return True
    except Exception:  # noqa: BLE001
        return False


def wait_view(page, name: str, ready: str = "true", timeout: int = 30000) -> bool:
    """Wait until the visible panel of that view exists and `ready` (a JS expression over s, its section) holds."""
    try:
        page.wait_for_function(f"(name) => {{ const s = ({VIEW_JS})(name); return !!s && ({ready}); }}", arg=name, timeout=timeout)
        return True
    except Exception:  # noqa: BLE001  (a check reports it)
        return False


def matrix_check(m, served: dict, where: str) -> None:
    """The drawn matrix against the served gate rows: T1-T11 in order, one row per station, each cell its verdict (88 cells),
    each column one x in every row (getBoundingClientRect, 0.5 px), a glyph and an accessible name in every cell."""
    if not m:
        check(False, f"{where}: data-ui's gate matrix is drawn ([role=grid] not found)")
        return
    heads = [h["text"] for h in m["heads"]]
    cells = {(r["label"], c["column"]): c for r in m["rows"] for c in r["cells"] if not c["na"]}
    differ = sorted(k for k in served.keys() | cells.keys() if served.get(k) != (cells.get(k) or {}).get("state"))
    check(heads == [f"T{i}" for i in range(1, 12)] and len(m["rows"]) == 8 and not differ,
          f"{where}: data-ui's gate matrix is stations × T1-T11 with every cell its verdict ({len(cells)} of {len(served)} cells; columns {heads}; differ {differ[:4]})")
    lefts = {}
    for r in m["rows"]:
        for c in r["cells"]:
            lefts.setdefault(c["column"], []).append(c["box"][0])
    spread = max((max(v) - min(v)) for v in lefts.values()) if lefts else 99
    bare = [c["aria"] for r in m["rows"] for c in r["cells"] if not c["glyph"] or not c["aria"]]
    check(spread <= 0.5 and not bare, f"{where}: each gate column is one x in every row (spread {spread:.2f} px) and every cell has a glyph and a name ({len(bare)} bare)")
    tones = {(r["label"], c["column"]): c["tone"] for r in m["rows"] for c in r["cells"] if not c["na"]}
    wrong = sorted(k for k, v in served.items() if tones.get(k) != TONE.get(v))
    hues = {v: [] for v in ("pass", "partial", "fail")}
    for k, v in served.items():
        if v in hues and k in cells:
            hues[v].append(rgb_hue(cells[k]["bg"]))  # the cell is filled in its tone; its glyph is drawn on it in white
    green = all(80 <= h <= 170 and s > 0.2 for h, s in hues["pass"])
    amber = all(25 <= h <= 55 and s > 0.3 for h, s in hues["partial"])
    red = all((h <= 15 or h >= 340) and s > 0.3 for h, s in hues["fail"])
    check(not wrong and green and amber and red and hues["pass"] and hues["fail"] and hues["partial"],
          f"{where}: the cells wear RobotDx's status tones (pass good, partial warn, not run muted, fail bad; {len(wrong)} wrong), measured fills: "
          f"pass green {sorted({round(h) for h, _s in hues['pass']})}, partial amber {sorted({round(h) for h, _s in hues['partial']})}, "
          f"fail red {sorted({round(h) for h, _s in hues['fail']})}")


def shell_checks(page, where: str) -> None:
    """The workbench's bar and trail, measured: wordmark left, ONE search centred in the bar, Account right; a breadcrumb."""
    m = page.evaluate("""() => {
        const r = (s) => { const el = document.querySelector(s); if (!el) return null; const b = el.getBoundingClientRect(); return [b.left, b.right, b.top, b.bottom]; };
        return {bar: r('header.top .bar'), word: r('header.top .wordmark'), find: r('header.top form.find'), acct: r('header.top .quick .acct'),
                q: document.querySelectorAll('header.top input#site-q[type=search]').length, crumbs: [...document.querySelectorAll('.trail nav.crumbs a:not(.back)')].map(a => a.textContent.trim()),
                vw: innerWidth};
    }""")
    centred = m["find"] and abs((m["find"][0] + m["find"][1]) / 2 - (m["bar"][0] + m["bar"][1]) / 2) < 2
    order = m["word"] and m["acct"] and m["word"][1] <= m["find"][0] and m["find"][1] <= m["acct"][0]
    check(m["q"] == 1 and centred and order and len(m["crumbs"]) >= 1 and m["crumbs"][0] == "Home",
          f"{where}: the workbench bar (wordmark | one centred search | Account) and trail ({' › '.join(m['crumbs'])}; search centre off by "
          f"{round(abs((m['find'][0] + m['find'][1]) / 2 - (m['bar'][0] + m['bar'][1]) / 2), 1) if m['find'] else '?'} px)")


# ---- audit round 2 (2026-10-29, gaps 2 and 3): every number on a failure explanation is the displayed result's -----------------
NUM = re.compile(r"(?<![\w.])(\d+(?:\.\d+)?)")
RATIO = re.compile(r"(?<![\w.])(\d+(?:\.\d+)?)\s?[×x](?![\w])")
OLDER = re.compile(r"\s*(calibration C\b|the twin of record|not counted|v1\b|v2 replaces|stale\b)")
LABELLED = re.compile(r"\[from [^\]\[]*?\.json[^\]\[]*?\]")


def cell_numbers(can: str, gate: dict, facts: dict) -> list[float]:
    """Every number the acceptance file itself states for this cell: its value, limit, judged statistics and limits, its target and
    detail, and the station's facts' own *_source lines (where the study named its model and the other numbers it saw)."""
    out = []
    for v in [gate.get("value"), gate.get("limit")] + [x for j in gate.get("judged") or [] for x in (j.get("value"), j.get("limit"))]:
        if isinstance(v, (int, float)) and not isinstance(v, bool):
            out.append(float(v))
    # WHY the older-model clauses are dropped (mutation 2026-10-30: an unlabelled "3.93×" on CAN 21 T9 passed, because the source line
    # itself says "calibration C 3.93x"): a number the study reports for another model is exactly what must stay labelled
    texts = [str(gate.get("target") or ""), str(gate.get("detail") or "")] + [str(v) for k, v in facts.items() if k.endswith("_source")]
    kept = [c for t in texts for c in re.split(r"[;(]", t) if not OLDER.match(c) or not RATIO.search(c)]
    out += [float(x) for c in kept for x in NUM.findall(c)]
    return out


def matches(printed: str, allowed: list[float]) -> bool:
    """`printed` equals one allowed value at the precision it was printed with."""
    decimals = len(printed.split(".")[1]) if "." in printed else 0
    x = float(printed)
    return any(abs(x - v) <= 0.5 * 10 ** -decimals + 1e-9 for v in allowed)


def explanation_checks(data: Path, path: Path, doc: dict, out: Path) -> None:
    """Gaps 2 and 3 of the round-2 audit, read from the archive here (an oracle outside tools/build_app.py)."""
    rows = json.loads((data / "why.json").read_text())["rows"]
    bad_head, bad_stat, unlabelled, none_written, repeated, no_model = [], [], [], [], [], []
    for r in rows:
        can = r["device"].split()[1]
        station = doc["stations"][can]
        gate = next(g for g in station["gates"] if g["id"] == r["gate_id"])
        allowed = cell_numbers(can, gate, station["facts"])
        strict = [float(v) for v in [gate.get("value"), gate.get("limit")] + [x for j in gate.get("judged") or [] for x in (j.get("value"), j.get("limit"))]
                  if isinstance(v, (int, float)) and not isinstance(v, bool)]
        cell = f"{r['device']} {r['gate_id']}"
        head = re.sub(r"\bT\d+\b", "", r["explain"].split(" Why:")[0])
        for text in (r["measured"], head):
            wrong = [n for n in NUM.findall(text) if not matches(n, strict)]
            if wrong:
                bad_head.append(f"{cell}: {wrong} in {text!r}")
        want = [(j["name"], j["value"], j["limit"], j["passes"]) for j in gate.get("judged") or []]
        got = [(j["name"], j["value"], j["limit"], j["passes"]) for j in r.get("statistic") or []]
        if got != want or r.get("limit") != gate.get("limit"):
            bad_stat.append(f"{cell}: {got} / {r.get('limit')} vs {want} / {gate.get('limit')}")
        for field in ("why", "evidence", "floor_rules", "next"):
            rest = LABELLED.sub("", r.get(field) or "")
            stray = [n for n in RATIO.findall(rest) if not matches(n, allowed)]
            if stray:
                unlabelled.append(f"{cell} {field}: {stray}")
        if "none written" in r["measured"] + r["explain"]:
            none_written.append(cell)
        for block in LABELLED.findall(" ".join(str(r.get(f) or "") for f in ("why", "evidence", "floor_rules", "next", "earlier"))):
            if not re.search(r"\d{4}-\d{2}-\d{2}", block) or "model" not in block:
                unlabelled.append(f"{cell}: a labelled block without its date or model: {block[:80]}")
        sentences = {f: {x.strip().lower() for x in re.split(r"(?<=[.;:])\s+", str(r.get(f) or "")) if len(x.strip()) >= 25} for f in ("why", "evidence", "next")}
        dup = (sentences["why"] & sentences["evidence"]) | (sentences["why"] & sentences["next"]) | (sentences["evidence"] & sentences["next"])
        if dup:
            repeated.append(f"{cell}: {sorted(dup)[0][:70]}")
        if not r.get("model"):
            no_model.append(cell)
    check(not bad_head, f"every number in each explanation's headline and statistic is the displayed acceptance's ({path.name}) for that cell "
                        f"({len(rows)} rows; wrong: {bad_head[:3]})")
    check(not bad_stat, f"each row's judged statistics and limit are the acceptance's judged entries and limit, exactly ({bad_stat[:3]})")
    check(not unlabelled, f"no ratio from another file appears unlabelled: any number the acceptance does not state sits in a [from <file>.json, <date>, model ...] block ({unlabelled[:3]})")
    check(not none_written, f"no row says 'limit: none written' ({none_written[:5]})")
    check(not repeated, f"Why, Evidence and Next never repeat the same sentence ({repeated[:3]})")
    check(not no_model, f"every row names the model of the result it shows ({no_model[:5]})")
    pick = lambda d, g: next(r for r in rows if (r["device"], r["gate_id"]) == (d, g))  # noqa: E731
    for d, g in (("CAN 21", "T9"), ("CAN 14", "T10"), ("CAN 21", "T2")):
        r = pick(d, g)
        print(f"     {d} {g}: {r['measured']}")

    # gap 4: coverage paths at exactly 1/n, and the page says what is drawn
    n_runs = {}
    for r in json.loads((data / "runs.json").read_text())["rows"]:
        n_runs[r["device"]] = n_runs.get(r["device"], 0) + 1
    total = sum(n_runs.values())
    off = set()
    for r in json.loads((data / "coverage.json").read_text())["rows"]:
        if r.get("layer") == "workspace":
            continue
        n = n_runs[r["device"]]
        if abs(r["path_opacity"] - 1 / n) > 1e-3 / n or abs(r["path_opacity_all"] - 1 / total) > 1e-3 / total:
            off.add((r["device"], r["path_opacity"], round(1 / n, 6)))
    check(not off, f"every coverage path is drawn at exactly 1/n (n = its station's runs; 1/{total} on Angle over time), no floor ({sorted(off)[:3]})")
    texts = {name: (out / "views" / name).read_text() for name in ("station-coverage.base", "deployment-coverage.base")}
    honest = {name: "1/n" in t and "0.04" not in t and "Runs per cell" in t and "fade" in t for name, t in texts.items()}
    check(all(honest.values()), f"the coverage pages say what is drawn: exact 1/n, no floor, and that the Runs per cell voxels count runs where paths fade out ({honest})")


WORKTREE_MARKS = (".claude/worktrees/", "sim2real-worktrees/")
TEXT_SUFFIXES = {".json", ".html", ".base", ".js", ".css", ".md", ".txt", ".svg"}


def portability_checks(out: Path) -> None:
    """The built site depends on no worktree (Codex round 3, gap 1, 2026-11-04: the delivered build linked its data into a
    retired worktree, so coverage, a run's samples and the decomposition were 404s). Written before the fix."""
    broken, named, links = [], [], 0
    for root, dirs, files in os.walk(out, followlinks=False):
        for name in dirs + files:
            path = Path(root) / name
            if path.is_symlink():
                links += 1
                target = os.readlink(path)
                if not path.exists():
                    broken.append(f"{path.relative_to(out)} -> {target}")
                if any(m in str(path.resolve()) or m in target for m in WORKTREE_MARKS):
                    named.append(f"{path.relative_to(out)} -> {target}")
        for name in files:  # regular files and linked files (a linked folder's contents are its producer's: only its target is checked)
            path = Path(root) / name
            if path.suffix in TEXT_SUFFIXES or name.startswith(".sim2real"):
                try:
                    text = path.read_text(encoding="utf-8", errors="replace")
                except OSError:
                    continue
                hits = [m for m in WORKTREE_MARKS if m in text]
                if hits:
                    named.append(f"{path.relative_to(out)} names {hits[0]}")
    check(not broken, f"no symlink in the built site is broken ({links} links; broken: {broken[:5]})")
    check(not named, f"no built file, link or command names a .claude/worktrees/ or sim2real-worktrees/ path ({len(named)}: {named[:5]})")


SCHEDULE_CAN11 = Path("/archive/datasets/bam_rig/schedules/one-dof-test-rack/can11/schedule.json")


def home_type_count() -> int:
    """How many generic types type_cards' domain lists (never a fixed number: a new type must show up on the home by itself)."""
    sys.path.append(str(REPO))
    from type_cards import domain as dm  # noqa: PLC0415

    return len(dm.TYPE_ORDER)


def home_types_checks(out: Path) -> None:
    """The types are the home's front door (Zach, 2026-11-11: he looked at sim2real and did not find the types work; decision
    docs/decision-types-seam-2026-11-11.md), as served: the first group of tiles is Types, one per generic type in type_cards' order,
    each with its group, today's model and its parameter count, opening /models/<type>/; the Choose column lists Models, Routines and
    Parameters above the groups, Types first among them; the header's quick links start with the same three pages. Oracle: type_cards'
    domain, imported here (written 2026-11-11, held red on the build before the change)."""
    sys.path.append(str(REPO))
    from type_cards import domain as dm  # noqa: PLC0415

    home = (out / "index.html").read_text()
    sections = re.findall(r'<section class="group" id="c-([\w-]+)"', home)
    types_html = section_of(home, "c-types")
    tiles = start_tags(types_html, "a", "data-type")
    metas = {(m.get("data-meta"), i) for i, m in enumerate(start_tags(types_html, "span", "data-meta"))}
    groups = re.findall(r'data-meta="group">([^<]*)<', types_html)
    models = [x.replace("<wbr>", "") for x in re.findall(r'data-meta="model"><code>(.*?)</code>', types_html)]
    counts = [int(x["data-n"]) for x in start_tags(types_html, "span", "data-n")]
    want = list(dm.TYPE_ORDER)
    check(sections[:1] == ["types"] and [t["data-type"] for t in tiles] == want and [t.get("href") for t in tiles] == [f"/models/{t}/" for t in want]
          and groups == [dm.TYPES[t].group for t in want] and models == [" · ".join(m.id for m in dm.current_models(t)) for t in want]
          and counts == [len(dm.TYPES[t].parameters) for t in want] and len(metas) == 3 * len(want)
          and all((out / "models" / t / "index.html").is_file() for t in want),
          f"the home opens on Types ({len(tiles)} of {len(want)} tiles; groups in order {sections}): each type's icon, name, group, today's model, "
          "parameters and where it is used, opening /models/<type>/")
    choose = re.search(r'<nav class="choose"[^>]*>.*?<ul>(.*?)</ul>', home, re.S)
    rail = re.findall(r'<a href="([^"]*)"', choose.group(1)) if choose else []
    check(rail[:5] == ["/models/", "/routines/", "/parameters/", "#c-types", "#c-deployments"],
          f"the Choose column lists Models, Routines and Parameters, then Types, above Deployments ({rail[:6]})")
    quick = re.search(r'<nav class="quick"[^>]*>(.*?)<button', home, re.S)
    links = re.findall(r'<a href="([^"]*)"', quick.group(1)) if quick else []
    check(links[:3] == ["/models/", "/routines/", "/parameters/"], f"the header's quick links start with Models, Routines and Parameters ({links})")
    menu = re.search(r'<div class="am" id="am"(.*?)<!-- /am -->', home, re.S)
    check(bool(menu) and all(f'href="{h}"' in menu.group(1) for h in ("/analysis/why-it-fails/", "/analysis/")),
          "Why it fails and Analysis, no longer in the bar, stay in the Account menu")


def types_served_checks(out: Path) -> None:
    """Zach's Nov 5 workflow, as served (no browser; written before the pages, 2026-11-05): every card's page carries its whole
    ladder (each rung's key, kind and parameter count), its drift warning in Zach's words and its test types; /types/ carries every
    calibration package. Oracle: type_cards/registry.py, imported here, never the page's own numbers."""
    from html import unescape  # noqa: PLC0415
    sys.path.append(str(REPO))
    from type_cards import registry  # noqa: PLC0415

    missing = []
    for cid, card in registry.CARDS.items():
        text = unescape((out / "types" / cid / "index.html").read_text(encoding="utf-8"))
        for r in card.rungs:
            if f'data-rung="{r.key}" data-kind="{r.kind}" data-n-params="{r.n_parameters}"' not in text:
                missing.append(f"{cid} {r.key}")
        missing += [f"{cid} {t.id}" for t in card.tests if f'data-test="{t.id}"' not in text]
        if registry.DRIFT_MESSAGE not in text:
            missing.append(f"{cid} drift message")
    check(not missing, f"every type card's page serves its whole ladder (key, kind, parameter count), its test types and the drift warning "
                       f"'{registry.DRIFT_MESSAGE}' ({sum(len(c.rungs) for c in registry.CARDS.values())} rungs on {len(registry.CARDS)} cards; missing {missing[:5]})")
    listing = unescape((out / "types" / "index.html").read_text(encoding="utf-8"))
    absent = [p.id for p in registry.CALIBRATION_PACKAGES if f'data-package="{p.id}"' not in listing]
    check(not absent, f"/types/ serves every calibration package ({len(registry.CALIBRATION_PACKAGES)}; absent {absent})")


def types_checks(page, base: str, still) -> None:
    """The Types area, measured: every card listed, the station -> type link inside the station's header, the six tabs, every
    metric and parameter row of the Servo card, and CAN 11's planned coverage: the number is schedule.py's own (stored in the
    producer's schedule.json) and the drawn q × qd cells are its q_qd plane's visited cells, cell by cell.

    Since 2026-11-05 (Zach's Nov 5 workflow, written before the pages): /types/ shows each card's ladder and the calibration
    packages with their code homes; Models shows every rung (key, kind, count, names, references as links, today's marked) and the
    union of their parameters; Metrics splits the two families and lists every diagnostic and gate (the drift warning in Zach's
    words); Tests lists every test type by setting; Coverage gives each axis's bin size and the coverage gate CAN 11 passes."""
    sys.path.append(str(REPO))
    from type_cards import registry  # noqa: PLC0415

    page.goto(f"{base}/types/")
    page.wait_for_load_state("load")
    listed = page.evaluate("[...document.querySelectorAll('.s2r-types [data-type]')].map(r => [r.dataset.type, r.querySelector('a').getAttribute('href')])")
    check(sorted(t for t, _h in listed) == sorted(registry.CARDS) and all(h == f"/types/{t}/" for t, h in listed),
          f"/types/ lists every type card of the registry, each linking to its page ({len(listed)} of {len(registry.CARDS)})")
    go = page.evaluate("[...document.querySelectorAll('#sm a.go')].map(a => a.getAttribute('href'))")
    check("/types/" in go, f"the search menu's Go to lists the Types area ({go})")
    ladders = page.evaluate("[...document.querySelectorAll('.s2r-types [data-type]')].map(r => [r.dataset.type, +r.dataset.rungs, (r.querySelector('[data-col=rungs]') || {}).textContent || ''])")
    bad = [t for t, n, text in ladders if n != len(registry.CARDS[t].rungs)
           or not all(f"{r.key} {r.n_parameters:,}" in text for r in registry.CARDS[t].rungs)]
    check(len(ladders) == len(registry.CARDS) and not bad, f"/types/ shows every card's ladder: each rung's key with its parameter count ({len(ladders)} cards; wrong {bad})")
    packages = page.evaluate("""[...document.querySelectorAll('.s2r-packages tr[data-package]')].map(r => [r.dataset.package, r.dataset.status,
        [...r.querySelectorAll('a[href^="/types/"]')].map(a => a.getAttribute('href')), r.textContent])""")
    want = [[p.id, p.status, [f"/types/{c}/" for c in p.serves]] for p in registry.CALIBRATION_PACKAGES]
    named = all(Path(h.path).name in text for p, (_i, _s, _h, text) in zip(registry.CALIBRATION_PACKAGES, packages) for h in p.code)
    check([row[:3] for row in packages] == want and named,
          f"/types/ lists Zach's calibration packages, the types each serves (linked) and every file its code lives in ({len(packages)} of {len(want)})")
    still("13-types")

    page.goto(f"{base}/{DEP}/can11/")
    page.wait_for_load_state("load")
    link = page.locator(".phead a.s2r-type-link")
    box = link.bounding_box() if link.count() == 1 else None
    head = page.locator(".phead").bounding_box()
    check(link.count() == 1 and link.get_attribute("href") == "/types/servo/" and box and head and box["y"] >= head["y"] and box["y"] + box["height"] <= head["y"] + head["height"] + 0.5
          and box["width"] > 0, f"CAN 11's station header links to its type card, the Servo card ({box})")
    link.click()
    page.wait_for_load_state("load")
    check(page.url.endswith("/types/servo/"), f"the link opens the Servo card ({page.url})")
    tabs = page.evaluate("[...document.querySelectorAll('nav.tabs [role=tab]')].map(t => t.textContent.trim())")
    # Ruler change, named (2026-11-05): Model became Models (a ladder of rungs) and Tests is new (Zach's "3. Test Type")
    check(tabs == ["Metrics", "Models", "Tests", "Coverage", "View", "Procedure"], f"a type card's tabs are Metrics, Models, Tests, Coverage, View, Procedure ({tabs})")
    card = registry.CARDS["servo"]

    open_tab(page, "metrics")
    rows = page.evaluate("[...document.querySelectorAll('[data-tab=metrics] tr[data-metric]')].map(r => [r.dataset.metric, r.dataset.family, r.dataset.robotdx || '', r.dataset.status])")
    check(rows == [[m.id, m.family, m.robotdx or "", registry.metric_status(card, m.id)] for m in card.metrics],
          f"the Metrics tab shows every metric, its family, its RobotDx id and whether a gate reads it ({len(rows)} of {len(card.metrics)})")
    families = page.evaluate("[...document.querySelectorAll('[data-tab=metrics] table[data-family]')].map(t => [t.dataset.family, [...t.querySelectorAll('tr[data-metric]')].map(r => r.dataset.family)])")
    check([f for f, _ in families] == ["performance", "fidelity"] and all(all(x == f for x in xs) and xs for f, xs in families),
          f"the two families sit in their own tables, performance (real vs target) then fidelity (twin vs real) ({[(f, len(xs)) for f, xs in families]})")
    gate_of = {g.diagnostic: g for g in card.gates}
    dxs = page.evaluate("[...document.querySelectorAll('[data-tab=metrics] tr[data-diagnostic]')].map(r => [r.dataset.diagnostic, r.dataset.kind, r.dataset.gate || '', r.textContent])")
    check([row[:3] for row in dxs] == [[d.id, d.kind, gate_of[d.id].id if d.id in gate_of else ""] for d in card.diagnostics],
          f"every diagnostic (a metric + a threshold) and the gate on it (+ a target) is listed ({len(dxs)} diagnostics, {len(card.gates)} gates)")
    drift = next((text for _i, kind, _g, text in dxs if kind == "drift"), "")
    t2 = next((text for _i, _k, g, text in dxs if g and gate_of.get(_i) and gate_of[_i].acceptance == "T2"), "")
    check(registry.DRIFT_MESSAGE in drift and "1.25" in drift and "T2" in t2 and "1.5" in t2,
          f"the drift diagnostic warns '{registry.DRIFT_MESSAGE}' past 1.25× its calibrated value, and T2 gates fidelity at 1.5× the floor")

    open_tab(page, "model")
    # a rung's row is tr[data-rung][data-kind]: a parameter's row names the rung it enters (data-rung) and has no kind
    ladder = page.evaluate("[...document.querySelectorAll('[data-tab=model] tr[data-rung][data-kind]')].map(r => [r.dataset.rung, r.dataset.kind, +r.dataset.nParams, r.dataset.current === 'true', r.textContent])")
    names_shown = all(all(n in text for n in r.parameter_names) for r, (*_x, text) in zip(card.rungs, ladder))
    check([row[:4] for row in ladder] == [[r.key, r.kind, r.n_parameters, r.current] for r in card.rungs] and names_shown,
          f"the Models tab shows the servo's ladder: each rung's key, kind, parameter count and names, today's (M4) marked ({[r[0] for r in ladder]})")
    hrefs = set(page.evaluate("[...document.querySelectorAll('[data-tab=model] a[href^=\"http\"]')].map(a => a.getAttribute('href'))"))
    cited = {ref.url for r in card.rungs for ref in r.references if ref.url}
    check(cited <= hrefs and "https://doi.org/10.1126/scirobotics.aau5872" in hrefs,
          f"every reference the ladder cites is a link to learn the model (Hwangbo 2019 among them; {len(cited & hrefs)} of {len(cited)})")
    arch = page.locator("[data-tab=model] tr[data-arch='M7']")
    check(arch.count() == 1 and all(x in arch.inner_text() for x in ("32 × 32 × 32", "softsign", "2,369", "10 ms")),
          f"the actuator net's architecture is shown: 3 × 32 softsign over 3 samples 10 ms apart, 2,369 weights ({arch.inner_text() if arch.count() else None})")
    union = []
    for r in card.rungs:
        union += [p for p in r.parameters if p.name not in {q.name for q in union}]
    params = page.evaluate("[...document.querySelectorAll('[data-tab=model] tr[data-param]')].map(r => [r.dataset.param, r.dataset.observable, r.dataset.rung])")
    first = {}
    for r in card.rungs:
        for p in r.parameters:
            first.setdefault(p.name, r.key)
    # Ruler change, named (2026-11-05): the table lists every rung's parameters once, in ladder order (today's model's 16 among them)
    check(params == [[p.name, p.observable, first[p.name]] for p in union] and ["backlash_rad", "no", "M4"] in params
          and {p.name for p in card.model.parameters} <= {row[0] for row in params},
          f"the Models tab lists every parameter once with the rung it enters and whether the outputs see it, backlash encoder-blind ({len(params)} of {len(union)})")
    still("14-types-servo-model")

    open_tab(page, "tests")
    tests = page.evaluate("[...document.querySelectorAll('[data-tab=tests] tr[data-test]')].map(r => [r.dataset.test, r.dataset.setting, r.dataset.recalibration === 'true'])")
    check(tests == [[t.id, t.setting, t.recalibration] for t in card.tests] and {s for _t, s, _r in tests} == set(registry.SETTINGS),
          f"the Tests tab lists every test type with its setting (bench, deployed) and whether it recalibrates ({len(tests)} of {len(card.tests)})")
    served = page.evaluate("[...document.querySelectorAll('[data-tab=tests] [data-package]')].map(r => r.dataset.package)")
    check(served == [p.id for p in registry.packages_for(card)], f"and the calibration packages that serve the servo ({served})")
    still("14b-types-servo-tests")

    open_tab(page, "coverage")
    sched = json.loads(SCHEDULE_CAN11.read_text())
    row = page.locator("[data-tab=coverage] tr[data-station='can11']")
    pct = row.get_attribute("data-train-pct") if row.count() == 1 else None
    want = sched["coverage"]["train"]["pct_reachable"]
    check(pct is not None and float(pct) == want and f"{want} %" in row.inner_text() and row.locator(f"a[href='/{DEP}/can11/#schedule']").count() == 1,
          f"the Servo card's Coverage tab shows CAN 11's planned train coverage, schedule.py's own {want} % ({pct}), linked to its Schedule tab")
    from type_cards import coverage as tcov  # noqa: PLC0415
    q_edges = tcov.joint_edges(sched["description"])[0]
    q_bin = f"{q_edges[1] - q_edges[0]:.4g} rad"
    check(row.get_attribute("data-q-bin") == f"{q_edges[1] - q_edges[0]:.4g}" and q_bin in row.inner_text(),
          f"CAN 11's row states its own q cell, computed from its schedule's range ({q_bin}; shown {row.get_attribute('data-q-bin')})")
    axes = page.evaluate("[...document.querySelectorAll('[data-tab=coverage] tr[data-axis]')].map(r => [r.dataset.axis, r.dataset.binSize || '', r.dataset.marginal === 'true'])")
    check(axes == [[a.name, "" if a.bin_size is None else f"{a.bin_size:g}", a.marginal] for a in card.coverage.axes],
          f"each coverage axis shows its bin size and whether it is a marginal ({axes})")
    gate_el = page.locator("[data-tab=coverage] [data-coverage-gate]")
    gate_pct = card.coverage.gate_pct
    check(gate_el.count() == 1 and float(gate_el.get_attribute("data-coverage-gate")) == gate_pct and f"{gate_pct:g} %" in gate_el.inner_text()
          and row.get_attribute("data-gate") == registry.coverage_gate(card, type("R", (), {"pct": want})()) == "pass",
          f"the coverage gate (covers >= {gate_pct:g} % of reachable cells) is stated and CAN 11's plan passes it ({row.get_attribute('data-gate')})")
    # WHY per station (2026-11-04, one schedule for every servo): with eight schedules the card drew the first station's map under a
    # hard-coded "CAN 11" label; every planned station now has its own map, named for itself
    maps = page.evaluate("""[...document.querySelectorAll('[data-tab=coverage] figure.s2r-covfig')].map(f => [f.dataset.station, f.querySelector('figcaption').textContent])""")
    rows_planned = page.evaluate("""[...document.querySelectorAll('[data-tab=coverage] tr[data-station]')].map(r => r.dataset.station)""")
    check(sorted(m[0] for m in maps) == sorted(rows_planned) and len(maps) > 1 and all(cap.startswith(f"CAN {key[3:]} ") for key, cap in maps),
          f"the Coverage tab draws one q × qd map per planned station, each labelled with its own station ({[m[0] for m in maps]})")
    drawn = page.evaluate("""[...document.querySelectorAll('[data-tab=coverage] figure.s2r-covfig[data-station=can11] svg.s2r-cov rect[data-i]')].map(r => [+r.dataset.i, +r.dataset.j, +r.dataset.samples])""")
    plane = {(c["i"], c["j"]) for c in sched["coverage"]["planes"]["q_qd"] if c["split"] == "train" and c["samples"] > 0}
    check({(i, j) for i, j, n in drawn if n > 0} == plane and len(drawn) == 12 * 13,
          f"its q × qd map draws schedule.py's visited train cells, cell by cell ({sum(1 for d in drawn if d[2] > 0)} drawn, {len(plane)} in the plane, {len(drawn)} cells)")
    cov_box = page.locator("[data-tab=coverage] figure.s2r-covfig[data-station=can11] svg.s2r-cov").bounding_box()
    check(cov_box and cov_box["width"] > 200 and cov_box["height"] > 100, f"the map is drawn at a readable size ({cov_box})")
    still("15-types-servo-coverage")
    open_tab(page, "procedure")
    steps = page.evaluate("[...document.querySelectorAll('[data-tab=procedure] [data-step]')].map(r => [r.dataset.step, r.dataset.status])")
    check([s for s, _ in steps] == [s.key for s in registry.STEPS] and all(st in ("exists", "proposed") for _, st in steps),
          f"the Procedure tab shows the seven shared steps with this type's tool ({steps})")
    page.goto(f"{base}/types/motor/")
    page.wait_for_load_state("load")
    check(page.locator(".phead").get_by_text("needs").count() > 0 or "dyno" in page.locator(".phead").inner_text().lower(),
          "the Motor card says what it needs before it can be measured (a dyno)")
    page.goto(f"{base}/types/conveyor/#model")
    page.wait_for_load_state("load")
    conveyor = page.evaluate("[...document.querySelectorAll('[data-tab=model] tr[data-rung][data-kind]')].map(r => r.dataset.rung)")
    check(conveyor == [r.key for r in registry.CARDS["conveyor"].rungs], f"the Conveyor card (new, for the landing-page examples) shows its ladder ({conveyor})")


# a sentence that says the runner cannot do something it can (Codex round 5, gap 1: CAN 11 T4 said "the runner has no path" for gravity
# feed-forward after bam_ws 48dd5b4c gave it one)
NO_RUNNER_PATH = re.compile(r"(runner has no path|no runner path|has no path for|no path for (a|one) (gravity )?feed-forward)", re.I)


def served_explanation_checks(out: Path) -> None:
    """Codex round 5, gap 1 (2026-11-04): the explanations as served, not the producer's constants. Oracle: the delivered schedule of
    each station (its modes' runner status and its description's gravity amplitude, range and torque allowance). Written before the fix:
    red on the build that still served gates_triage_2.json's CAN 11 lines."""
    from html import unescape  # noqa: PLC0415

    page = out / "analysis" / "why-it-fails" / "index.html"
    html = page.read_text() if page.is_file() else ""
    articles = {m.group(1): re.sub(r"<[^>]+>", " ", unescape(m.group(2)))
                for m in re.finditer(r'<article class="s2r-whyrow[^"]*" id="([^"]+)"[^>]*>(.*?)</article>', html, re.S)}
    claims, served = [], {}
    for dep_dir in sorted(p for p in (out / "data").iterdir() if (p / "why.json").is_file()):
        modes = {}
        for summary in sorted((dep_dir / "schedule").glob("*/summary.json")):
            doc = json.loads(summary.read_text())
            modes[summary.parent.name] = doc
        for r in json.loads((dep_dir / "why.json").read_text())["rows"]:
            key = f"{r['station']}-{r['gate_id']}"
            texts = {"why.json": " ".join(str(r.get(f) or "") for f in ("explain", "why", "evidence", "next")), "page": articles.get(key, "")}
            served[key] = texts
            sched = modes.get(r["station"])
            runnable = [m for m, v in (sched or {}).get("modes", {}).items() if m.startswith("ff") and v["runner"]["status"] == "runnable"]
            for where, text in texts.items():
                if runnable and NO_RUNNER_PATH.search(text):
                    claims.append(f"{key} ({where}): {NO_RUNNER_PATH.search(text).group(0)!r} while {runnable} are runnable")
    check(not claims, f"no served explanation says the runner has no path for a mode its station's schedule marks runnable ({claims[:3]})")

    sched = json.loads((out / "data" / DEP / "schedule" / "can11" / "summary.json").read_text())
    d = sched["description"]
    amplitude, allowance = f"{d['gravity_nm']:.2f}", float(d["torque_limit_nm"])
    gravity_max = d["gravity_nm"] * max(abs(math.sin(x)) for x in d["range_rad"])
    ff = [m for m in ("ff_fb", "ff_weakfb") if sched["modes"][m]["runner"]["status"] == "runnable"]
    for gate in ("T4", "T7"):
        texts = served.get(f"can11-{gate}", {})
        check(set(texts) == {"why.json", "page"} and all(texts.values()), f"CAN 11 {gate}'s explanation is served in why.json and on the Why it fails page")
        for where, text in texts.items():
            bare = [m.group(0) for m in re.finditer(rf"{re.escape(amplitude)} N\.?m(?! in amplitude)[^.;]{{0,40}}", text)]
            check(not bare and "gravity load" not in text and not re.search(r"gravity[^.;]{0,40}exceeds", text),
                  f"CAN 11 {gate} ({where}) names {amplitude} N.m only as gravity's amplitude, never a load that exceeds the board ({bare[:2]})")
        if gate == "T4":
            # ruler changed 2026-11-05 (rack leftovers): CAN 11's T4 is graded under ff_fb now (3.13 of 3.6 mrad encoder-side, the
            # acceptance of record), so its explanation names that grade and what is left (the link's camera view), no longer the
            # 10-29 plan to run the feed-forward modes with their planned demand. Intent stands: it never says the runner lacks a
            # feed-forward path, and any demand or gravity figure it does state is the schedule's
            for where, text in texts.items():
                demand = re.search(r"planned demand[^.;]*?peaks at (\d+\.\d+) N\.m against the runner's (\d+\.\d+) N\.m allowance", text)
                gmax = re.search(rf"{re.escape(amplitude)} N\.m in amplitude[^.;]*?at most (\d+\.\d+) N\.m", text)
                check(bool(ff) and "ff_fb" in ff and "ff_fb" in text and "no feed-forward plan" not in text,
                      f"CAN 11 T4 ({where}) names the runner's ff_fb mode it was graded under, never that FF is missing")
                check(demand is None or (float(demand.group(1)) < float(demand.group(2)) and abs(float(demand.group(2)) - allowance) < 0.006),
                      f"CAN 11 T4 ({where}) states any planned demand against the {allowance:.2f} N.m allowance the schedule declares "
                      f"({demand.groups() if demand else 'none stated'})")
                check(gmax is None or abs(float(gmax.group(1)) - gravity_max) < 0.006,
                      f"CAN 11 T4 ({where}) gives any gravity maximum over the scheduled range as {gravity_max:.2f} N.m "
                      f"({gmax.group(1) if gmax else 'none stated'})")


def run_set_checks(data: Path, out: Path) -> None:
    """A schedule session is one run set (2026-11-05, CAN 11's frozen schedule): every run carrying a schedule stamp is in the set named
    for its station, digest, mode and session, the set holds exactly the session's completed steps, its replayed runs play the twin
    beside real, and the served runs list filters by it (the Run set facet, the rows' run_set)."""
    rows = json.loads((data / "runs.json").read_text())["rows"]
    stamped = [r for r in rows if r.get("split")]
    sets: dict[str, list[dict]] = {}
    for r in stamped:
        sets.setdefault(r["run_set"], []).append(r)
    check(bool(sets) and all("· schedule " in name for name in sets), f"every schedule-stamped run sits in a named run set ({sorted(sets)})")
    # WHY per session, not per set (2026-11-05, CAN 11's integral study): one session can hold several sets, one per (schedule digest, mode)
    # its runs carry (the study ran ff_fb and ff_weakfb steps of 2f32ddbc and sweeps stamped with its own 818bd730), so the sets of a session
    # together hold exactly its completed runs, and each run sits in the set its own stamp names
    by_session: dict[Path, list[dict]] = {}
    for r in stamped:
        by_session.setdefault(Path(r["npz"]).parent.parent, []).append(r)
    for session, members in by_session.items():
        steps = [st for st in json.loads((session / "session.json").read_text())["steps"] if st["kind"] != "pause" and st["status"] == "complete"]
        check(len(members) == len(steps) and {r["npz"] for r in members} == {str(session / f) for st in steps for f in st["files"] if f.endswith(".npz")},
              f"session {session.name}'s run sets hold exactly its {len(steps)} completed runs ({len(members)} in {len({r['run_set'] for r in members})} sets)")
        stamps = {r["npz"]: json.loads(Path(r["npz"]).with_suffix(".json").read_text())["schedule"] for r in members}
        check(all(r["run_set"].split(" · ")[1] == f"schedule {stamps[r['npz']]['digest'][:8]}" and r["run_set"].split(" · ")[2] == stamps[r["npz"]]["mode"]
                  for r in members), f"session {session.name}: every run sits in the set its own stamp names (digest and mode)")
    for name, members in sets.items():
        played = [r for r in members if r["models"]]
        check(len(played) == len(members) and all("twin of record" in r["situations"] for r in played),
              f"run set {name!r}: every run plays the twin of record beside real ({len(played)} of {len(members)})")
    modes = {r["mode"] for r in stamped}
    check(all(name.split(" · ")[2] == members[0]["mode"] and {r["mode"] for r in members} == {members[0]["mode"]} for name, members in sets.items()),
          f"a run set is one mode and says so ({sorted(modes)})")
    base = (out / "views" / "runs.base").read_text()
    served = json.loads((out / "data" / "search.json").read_text())["rows"]
    check("property: run_set, label: Run set" in base and "property: mode, label: Mode" in base and sum(1 for r in served if r.get("run_set") in sets) == len(stamped),
          f"the runs list filters by run set (the facet, and {len(stamped)} served rows carry it)")


def station_key_of(device: str) -> str:
    return device.lower().replace(" ", "")


def schedule_freshness_checks(out: Path, schedules_root: Path) -> None:
    """The delivered schedule is the producer's current one (Codex round 4, gaps 2 and 4, 2026-11-04: the site showed 9.7 runnable
    minutes and a plan file that no longer existed, after bam_ws e8fb212c rebuilt the producer). Written before the fix."""
    stale, missing, n_commands = [], [], 0
    delivered = sorted((out / "data").glob("*/schedule/*"))
    for folder in delivered:
        source = schedules_root / folder.parent.parent.name / folder.name / "site"
        for name in sorted({p.name for p in source.glob("*.json")} | {p.name for p in folder.glob("*.json")}):
            a, b = folder / name, source / name
            if not (a.is_file() and b.is_file() and a.read_bytes() == b.read_bytes()):
                stale.append(f"{folder.name}/{name}")
        for c in json.loads((folder / "commands.json").read_text()) if (folder / "commands.json").is_file() else []:
            n_commands += 1
            plan = re.search(r"--plan (\S+)", c["command"])
            for path in {c.get("plan"), plan.group(1) if plan else None} - {None}:
                if not Path(path).is_file():
                    missing.append(path)
    stations = {f.parent.parent.name: {station_key_of(r["device"]) for r in json.loads((f.parent.parent / "devices.json").read_text())["rows"]} for f in delivered}
    strays = [f"{f.parent.parent.name}/{f.name}" for f in delivered if f.name not in stations[f.parent.parent.name]]
    check(not strays, f"only a station's own schedule folder is delivered, never a producer's backup beside it (strays: {strays})")
    check(delivered and not stale, f"every delivered schedule file equals the producer's site/ file, summary.json included ({len(delivered)} stations; stale: {stale[:5]})")
    check(n_commands > 0 and not missing, f"every schedule command's --plan file exists ({n_commands} commands; missing: {missing[:3]})")


# ---- the deployment tree, the run tags and the configuration snapshot (Zach, PROJECT - Sim2Real, Nov 5 2026), written before them --
# "each deployment, should have a tree, I guess simlar to the RobotDx Entity tree ... we can see like how the matching is at that
# level"; "tag a run as bench vs real"; "record the current configuration values ... so ideally we can reproduce". Every expectation
# below is read here from the primary files (the registry, the bam_rack_twin record, the newest acceptance in the archive, each run's
# own session.json), never from the site's tree.json.
ENVIRONMENTS = ("sim", "bench", "real")
SETTINGS = ("bench", "deployed")  # type_cards SETTINGS (sim2real.type_cards/2 CONTRACT: a run is tagged with its setting)
# a tree facet's buttons as data-ui draws them in a visible rail: level, value, label, count, pressed (data-ui CONTRACT §7 `tree`)
TREE_NODES_JS = """(scope) => { const root = document.querySelector(scope) || document; const rail = [...root.querySelectorAll('.dd-rail, data-facets')]
  .find((r) => r.getClientRects().length > 0 && r.querySelector('.df-tree')); if (!rail) return null; const tree = rail.querySelector('.df-tree');
  const group = tree.closest('[role=group], section, fieldset, details, .df-facet') || tree.parentElement;
  const r = rail.getBoundingClientRect(), t = tree.getBoundingClientRect();
  return { first: [...rail.querySelectorAll('.df-tree, .df-values, .df-list, input, select, .df-range, .df-chips')].indexOf(tree) === 0 || rail.querySelector('.df-tree') === rail.querySelector('ul, .df-values, input'),
           heading: group ? (group.querySelector('h3, h4, legend, summary, .df-h, .df-title') || {}).textContent || '' : '',
           rail: [r.left, r.right], box: [t.left, t.right, t.top, t.bottom],
           nodes: [...tree.querySelectorAll('button.df-node')].map((b) => ({ level: Number(b.dataset.level), value: b.dataset.value,
             label: (b.querySelector('.df-label') || {}).textContent || '', count: Number(((b.querySelector('.df-count') || {}).textContent || '').replace(/[^\\d]/g, '')),
             pressed: b.getAttribute('aria-pressed') === 'true', shown: b.getBoundingClientRect().width > 0,
             clipped: (() => { const l = b.querySelector('.df-label'); return !!l && l.scrollWidth > l.clientWidth + 1; })() })) }; }"""
# the rows a dashboard panel's view holds after every filter (its data-views model), and the first rows' cells as drawn
PANEL_ROWS_JS = """([name, column]) => { const s = (%s)(name); const e = s && s.querySelector(':scope > data-views'); const m = e && e.model; if (!m) return null;
  const heads = [...s.querySelectorAll('thead th')].map((h) => h.textContent.trim()); const i = heads.findIndex((h) => h.startsWith(column));
  return { n: m.matched ?? (m.rows ? m.rows.length : null), cells: i < 0 ? [] : [...s.querySelectorAll('tbody tr')].slice(0, 40).map((tr) => (tr.querySelectorAll('td')[i] || {}).textContent || '').map((x) => x.trim()).filter(Boolean) }; }""" % VIEW_JS


def rack_layout(registry_path: Path) -> tuple[dict, dict[str, str]]:
    """(the rack's registry entry, {device: adapter serial}) from app/registry.json and the bam_rack_twin record it names."""
    entry = next(d for d in json.loads(registry_path.read_text())["deployments"] if d["id"] == DEP)
    record = json.loads(Path(entry["record"]).read_text())
    return entry, {f"CAN {c['can_id']}": c["adapter_serial"] for c in record["components"] if c.get("can_id") is not None}


def session_of(npz: Path) -> Path | None:
    """A run's bam_rack_twin.hardware session.json: <session>/runs/<run>.npz beside <session>/session.json (the test's own copy)."""
    folder = npz.parent.parent if npz.parent.name == "runs" else npz.parent
    return folder / "session.json" if (folder / "session.json").is_file() else None


def snapshot_of(npz: Path, can_id: int, cache: dict) -> bool:
    """Whether the run's session recorded its board's whole config: board_configs[can_id] names a file whose key lines hash to it."""
    session = session_of(npz)
    if session is None:
        return False
    if session not in cache:
        cache[session] = json.loads(session.read_text())
    entry = (cache[session].get("board_configs") or {}).get(str(can_id)) or {}
    path = session.parent / entry["file"] if entry.get("file") and not entry.get("error") else None
    if path is None or not path.is_file():
        return False
    keys = "".join(line + "\n" for line in path.read_text(encoding="latin1").splitlines() if line and not line.startswith("#"))
    return hashlib.sha256(keys.encode("latin1")).hexdigest() == entry.get("sha256")


def deploy_tree_checks(data: Path, out: Path, doc: dict) -> dict:
    """The rack's tree, every node's match and every run's tags and config, against the primary files. Returns what the browser
    checks click: {adapter: (node id, stations, runs)}, the station node ids and the runs per station."""
    entry, adapter_of = rack_layout(REPO / "app" / "registry.json")
    rows = json.loads((data / "runs.json").read_text())["rows"]
    want = {(f"CAN {can}", g["id"]): g["status"] for can, st in doc["stations"].items() for g in st["gates"]}
    runs_of = {}
    for r in rows:
        runs_of[r["device"]] = runs_of.get(r["device"], 0) + 1
    tree_path = data / "tree.json"
    check(tree_path.is_file(), f"the rack's tree is served ({tree_path.relative_to(out)})")
    if not tree_path.is_file():
        return {}
    nodes = json.loads(tree_path.read_text())["rows"]
    by_id = {n["id"]: n for n in nodes}
    roots = [n for n in nodes if not n.get("parent")]
    adapters = sorted(set(adapter_of.values()))
    shape = {}
    for n in nodes:
        if n.get("parent") in by_id and by_id[n["parent"]] in roots:
            shape[n["label"]] = sorted(c["device"] for c in nodes if c.get("parent") == n["id"])
    want_shape = {f"fdcanusb {serial}": sorted(d for d, s in adapter_of.items() if s == serial) for serial in adapters}
    check(len(roots) == 1 and roots[0]["label"] == entry["title"] and shape == want_shape and len(nodes) == 1 + len(adapters) + len(adapter_of),
          f"the rack's tree is its record's wiring, as RobotDx draws it: {entry['title']} → {len(adapters)} fdcanusb adapters → {len(adapter_of)} stations "
          f"({shape})")
    # every node's match: the gate cells of the stations under it, read from the newest acceptance
    wrong = []
    for n in nodes:
        under = [d for d in adapter_of if n.get("device") == d or (n in roots) or n.get("label") == f"fdcanusb {adapter_of[d]}"]
        cells = [v for (d, _g), v in want.items() if d in under]
        if (n.get("cells"), n.get("passing"), n.get("worst")) != (len(cells), sum(v == "pass" for v in cells), RANK_WORD[max(RANK[v] for v in cells)]):
            wrong.append((n["label"], n.get("passing"), n.get("cells"), n.get("worst"), sum(v == "pass" for v in cells), len(cells)))
        if n.get("runs") != sum(runs_of.get(d, 0) for d in under):
            wrong.append((n["label"], "runs", n.get("runs")))
    check(not wrong, f"every tree node carries the gate cells under it from the newest acceptance (passing, cells, worst) and its runs ({len(nodes)} nodes; wrong {wrong[:3]})")
    if str(REPO) not in sys.path:
        sys.path.append(str(REPO))  # appended, as types_checks does: the repo's site/ folder never shadows the stdlib's `site`
    from type_cards import registry as reg  # noqa: PLC0415  (CONTRACT.md: one import)
    servo = reg.card_for("servo")
    cards = {n["label"]: n.get("card") for n in nodes}
    check(servo is not None and all(cards[d] == servo.id for d in adapter_of) and not any(cards[f"fdcanusb {s}"] for s in adapters),
          f"each station node carries its type card (type_cards card_for(devices.json type) = {servo.id if servo else None}); an adapter has none")

    # every run sits under its station, its adapter and the rack (node_0 … node_2), each level labelled with its node's match
    fields = {f["name"]: f for f in json.loads((data / "runs.json").read_text())["schema"]["fields"]}
    station_node = {n["device"]: n for n in nodes if n.get("device")}
    misplaced = [r["run"] for r in rows if (r.get("node_0"), r.get("node_1"), r.get("node_2")) != (
        roots[0]["id"], station_node[r["device"]]["parent"], station_node[r["device"]]["id"])]
    labels_ok = all(f"{n['passing']}/{n['cells']}" in str((fields.get(f"node_{n['depth']}", {}).get("labels") or {}).get(n["id"], "")) for n in nodes)
    check(not misplaced and labels_ok and all(f"node_{k}" in fields for k in range(3)),
          f"every run sits under its station, its adapter and the rack (node_0..node_2), each level's label naming its node's passing/cells "
          f"({len(rows)} runs, {len(misplaced)} misplaced; labels {labels_ok})")

    # tags: a run is bench (and set at the bench) when it is a real recording in the rack's archive; anything else stays unknown
    # ruler changed 2026-11-05 (rack leftovers): the rack's own recordings lie under the archive days AND every live station's schedule
    # runs/ (rack_roots, read from the schedule index here), not the registry's listed folders alone; intent stands
    roots_ = rack_roots(entry)[0]
    real = [r for r in rows if r.get("basis") == "real" and r.get("npz") and any(Path(r["npz"]).is_relative_to(a) for a in roots_)]
    want_env = {r["run"]: (entry.get("environment") if r in real else "unknown") for r in rows}
    want_set = {r["run"]: (entry.get("setting") if r in real else "unknown") for r in rows}
    env = {r["run"]: r.get("environment") for r in rows}
    setting = {r["run"]: r.get("setting") for r in rows}
    counts = {v: sum(1 for x in env.values() if x == v) for v in (*ENVIRONMENTS, "unknown")}
    check(entry.get("environment") == "bench" and entry.get("setting") == "bench" and env == want_env and setting == want_set
          and set(env.values()) <= {*ENVIRONMENTS, "unknown"} and set(setting.values()) <= {*SETTINGS, "unknown"},
          f"every run is tagged truthfully: the rack's own recordings bench (environment) and bench (setting, type_cards SETTINGS), the rest "
          f"unknown ({counts})")
    check(all(r.get("test_type") == "not recorded" or r["test_type"] in {t.id for c in reg.CARDS.values() for t in c.tests} for r in rows),
          "a run's test type is a type_cards TestType id it recorded, else 'not recorded' (nothing is inferred)")

    # the configuration snapshot: full only where the run's own session recorded its board's whole config, hashed
    cache = {}
    want_full = {r["run"]: snapshot_of(Path(r["npz"]), int(r["device"].split()[1]), cache) for r in rows}
    got = {r["run"]: r.get("config") for r in rows}
    full = sum(want_full.values())
    check(got == {k: ("full" if v else "not recorded") for k, v in want_full.items()} and all(r.get("config_detail") for r in rows)
          and all(r.get("full_config_pct") == (100 if want_full[r["run"]] else 0) for r in rows),
          f"every run's configuration snapshot is read from its own session: full where board_configs names a file whose key lines hash to it, "
          f"else 'not recorded' with what is recorded ({full} of {len(rows)} full)")
    page = (out / DEP / "index.html").read_text()
    pct = f"{100 * full / len(rows):.0f} %"
    check(f"{full:,} of {len(rows):,} runs" in page and pct in page and "Config snapshots" in page,
          f"the deployment's header states its config-snapshot coverage ({full:,} of {len(rows):,} runs, {pct})")
    return {"adapters": {f"fdcanusb {s}": (next(n["id"] for n in nodes if n.get("label") == f"fdcanusb {s}"), want_shape[f"fdcanusb {s}"],
                                           sum(runs_of.get(d, 0) for d in want_shape[f"fdcanusb {s}"])) for s in adapters},
            "stations": {d: n["id"] for d, n in station_node.items()}, "runs_of": runs_of, "env": counts, "full": full, "total": len(rows)}


def config_snapshot_unit_checks(tmp: Path) -> None:
    """site/deploy_tree.config_of on a session written the way bam_rack_twin.hardware.session writes one: full, a tampered file,
    a board the session failed to read, and a run with no session at all."""
    import deploy_tree  # noqa: PLC0415
    keys = "servo.pid_position.kp 200\nservo.default_accel_limit 100\n"
    sha_ = hashlib.sha256(keys.encode("latin1")).hexdigest()
    session = tmp / "s1"
    (session / "runs").mkdir(parents=True, exist_ok=True)
    (session / "board_configs").mkdir(exist_ok=True)
    (session / "board_configs" / "can11.cfg").write_text("# CAN 11 whole config\n" + keys, encoding="latin1")
    (session / "session.json").write_text(json.dumps({"package_version": "0.1.0", "git_head": "f" * 40, "plan_sha256": "a" * 64, "board_configs": {
        "11": {"file": "board_configs/can11.cfg", "sha256": sha_, "keys": 2, "firmware": "657b5c5" + "0" * 33},
        "12": {"error": "conf enumerate: TimeoutError"}}}))
    full = deploy_tree.config_of(session / "runs" / "s01.npz", 11, {})
    failed = deploy_tree.config_of(session / "runs" / "s02.npz", 12, {})
    (session / "board_configs" / "can11.cfg").write_text("# CAN 11 whole config\n" + keys.replace("200", "150"), encoding="latin1")
    tampered = deploy_tree.config_of(session / "runs" / "s01.npz", 11, {})
    alone = deploy_tree.config_of(tmp / "loose" / "x.npz", 11, {})
    check(full["config"] == "full" and full["config_sha256"] == sha_ and full["full_config_pct"] == 100
          and all(x["config"] == "not recorded" and x["full_config_pct"] == 0 for x in (failed, tampered, alone))
          and "TimeoutError" in failed["config_detail"] and "sha256" in tampered["config_detail"] and "no session" in alone["config_detail"],
          "config_of: full only for a snapshot whose key lines hash to session.json's sha256; a failed read, a tampered file and a run "
          "with no session read 'not recorded' and say why")


def tree_rail_checks(page, base: str, data: Path, layout: dict, still) -> None:
    """The deployment's Runs tab: the tree is the rail's first facet, on the left; a node filters the runs to its level, and its
    children open under it (data-ui's `tree` facet, CONTRACT §7), each node labelled with its match."""
    page.goto(f"{base}/{DEP}/")
    page.wait_for_load_state("load")
    panel(page, "Runs · newest first").locator("tbody tr").first.wait_for(timeout=30000)
    page.wait_for_timeout(1500)
    scope = "[role=tabpanel][data-tab=runs]"
    t0 = page.evaluate(TREE_NODES_JS, scope) or {}
    level0 = [n for n in t0.get("nodes", []) if n["level"] == 0 and n["shown"]]
    want0 = {node_id: (name, runs) for name, (node_id, _st, runs) in layout["adapters"].items()}
    check(bool(t0) and {n["value"] for n in level0} == set(want0) and all(n["count"] == want0[n["value"]][1] and n["label"].startswith(want0[n["value"]][0])
                                                                          and re.search(r" · \d+/\d+$", n["label"]) for n in level0),
          f"the Runs tab's rail opens on the rack's tree: its adapters, each labelled with its match and counting its runs "
          f"({[(n['label'], n['count']) for n in level0]})")
    panels_left = page.evaluate(f"""() => {{ const d = [...document.querySelectorAll('{scope} data-dashboard .dd-body.dd-has-rail')].find(b => b.offsetParent);
        return d ? d.querySelector(':scope > .dd-main').getBoundingClientRect().left : null; }}""")
    check(t0.get("rail") and panels_left is not None and t0["rail"][1] <= panels_left + 1 and t0.get("first"),
          f"the tree is the first facet of the filter rail, left of the runs (rail ends {t0.get('rail', [0, 0])[1]:.0f} px, panels start {panels_left} px)")
    still("13-tree-rail")
    name, (adapter_id, stations, runs) = next((k, v) for k, v in layout["adapters"].items() if "0607623A" in k)
    page.locator(f"{scope} .dd-rail button.df-node[data-level='0'][data-value='{adapter_id}']").first.click()
    soft_wait(page, f"([name, n]) => {{ const s = ({VIEW_JS})(name); const e = s && s.querySelector(':scope > data-views'); return !!e && !!e.model && (e.model.matched ?? e.model.rows.length) === n; }}",
              ["Runs", runs], timeout=20000)
    page.wait_for_timeout(1200)
    got = page.evaluate(PANEL_ROWS_JS, ["Runs", "Station"]) or {}
    t1 = page.evaluate(TREE_NODES_JS, scope) or {}
    kids = [n for n in t1.get("nodes", []) if n["level"] == 1 and n["shown"]]
    want_kids = {layout["stations"][d]: layout["runs_of"].get(d, 0) for d in stations}
    check(got.get("n") == runs and got.get("cells") and set(got["cells"]) <= set(stations),
          f"a click on {name} filters the runs to its stations ({got.get('n')} of {runs} runs; stations drawn {sorted(set(got.get('cells') or []))})")
    check({n["value"]: n["count"] for n in kids} == want_kids and all(re.search(r" · \d+/\d+$", n["label"]) for n in kids)
          and any(n["pressed"] and n["value"] == adapter_id for n in t1.get("nodes", [])),
          f"{name} opens under it: its {len(want_kids)} stations, each with its match and its runs ({[(n['label'], n['count']) for n in kids]})")
    clipped = [n["label"] for n in t0.get("nodes", []) + t1.get("nodes", []) if n["shown"] and n["clipped"]]
    check(not clipped, f"no node's words are clipped in the rail at 1280 px (each label's scrollWidth within its box; clipped: {clipped})")
    still("13b-tree-adapter")
    can11 = layout["stations"]["CAN 11"]
    page.locator(f"{scope} .dd-rail button.df-node[data-level='1'][data-value='{can11}']").first.click()
    n11 = layout["runs_of"]["CAN 11"]
    soft_wait(page, f"([name, n]) => {{ const s = ({VIEW_JS})(name); const e = s && s.querySelector(':scope > data-views'); return !!e && !!e.model && (e.model.matched ?? e.model.rows.length) === n; }}",
              ["Runs", n11], timeout=20000)
    page.wait_for_timeout(1200)
    got = page.evaluate(PANEL_ROWS_JS, ["Runs", "Station"]) or {}
    check(got.get("n") == n11 and set(got.get("cells") or []) == {"CAN 11"} and "node_2" in unquote(page.url),
          f"a click on CAN 11 filters the runs to it ({got.get('n')} of {n11}), and the URL names the pick ({unquote(page.url).split('?', 1)[-1][:120]})")
    still("13c-tree-station")
    page.locator(f"{scope} .dd-rail button.df-node[data-level='0'][data-value='{adapter_id}']").first.click()
    soft_wait(page, f"([name, n]) => {{ const s = ({VIEW_JS})(name); const e = s && s.querySelector(':scope > data-views'); return !!e && !!e.model && (e.model.matched ?? e.model.rows.length) === n; }}",
              ["Runs", sum(layout["runs_of"].values())], timeout=20000)
    got = page.evaluate(PANEL_ROWS_JS, ["Runs", "Station"]) or {}
    check(got.get("n") == sum(layout["runs_of"].values()), f"a second click on {name} gives every run back ({got.get('n')})")
    kpi = page.evaluate(KPI_JS, "Config recorded") or [{}]
    # ruler changed 2026-11-05: the KPI shows the share at data-ui's own precision ('0.906%~ derived' once bam_rack_twin's session t2_ff_fb-43c126ce
    # brought the first 17 runs with a whole board config, of 1,877); the integer-rounded substring ('1') only ever matched a share of 0 %. The
    # shown number must equal the share rounded to the digits it shows; intent stands: the KPI says how many runs carry a full config snapshot
    want = 100 * layout["full"] / layout["total"]
    shown = re.search(r"(\d+(?:\.(\d+))?)\s*%", kpi[0].get("value") or "")
    digits = len(shown.group(2) or "") if shown else 0
    check(shown is not None and float(shown.group(1)) == round(want, digits) and "config" in (kpi[0].get("label") or "").lower(),
          f"the Runs tab's KPI says how many runs carry a full config snapshot ({kpi[0].get('label')!r}: {kpi[0].get('value')!r} vs {want:.3g} %)")


def flat_runs_checks(page, base: str, layout: dict, still) -> None:
    """/runs/: every run flat, faceted by type, deployment kind, the tree (deployment at its root), environment, setting, test type
    and config snapshot; a tag narrows the list."""
    page.goto(f"{base}/runs/")
    page.wait_for_load_state("load")
    page.locator("data-views tbody tr").first.wait_for(timeout=30000)
    page.wait_for_timeout(1500)
    headings = page.evaluate("[...document.querySelectorAll('aside data-facets h3, aside data-facets h4, aside data-facets legend, aside data-facets summary, aside data-facets .df-h')].map(h => h.textContent.trim())")
    want = ("Deployment tree", "Environment", "Setting", "Test type", "Type", "Deployment kind", "Config snapshot")
    check(all(any(h.startswith(w) for h in headings) for w in want), f"/runs/ facets every run flat by {', '.join(want)} ({headings})")
    t0 = page.evaluate(TREE_NODES_JS, "aside") or {}
    roots = [n for n in t0.get("nodes", []) if n["level"] == 0]
    check(len(roots) >= 1 and any(n["value"] == DEP and n["count"] == layout["total"] and re.search(r" · \d+/\d+$", n["label"]) for n in roots),
          f"/runs/'s tree starts at the deployments, each with its match and runs ({[(n['label'], n['count']) for n in roots]})")
    page.locator("aside data-facets label", has_text=re.compile(r"^\s*bench")).first.click()
    page.wait_for_timeout(1500)
    shown = page.evaluate("(() => { const v = document.getElementById('parts-views'); return v && v.model ? v.model.matched : null; })()")
    check(shown == layout["env"]["bench"], f"Environment · bench narrows /runs/ to the bench runs ({shown} of {layout['env']['bench']})")
    still("14-runs-flat")


def run_config_checks(page, base: str, data: Path) -> None:
    """A run says whether its configuration was recorded: 'config not recorded' where its session kept no board config."""
    rows = json.loads((data / "runs.json").read_text())["rows"]
    bare = next((r for r in rows if r.get("config") == "not recorded"), None)
    if bare is None:
        check(True, "every run has a full config snapshot (no 'config not recorded' to show)")
        return
    page.goto(f"{base}/{DEP}/runs/{bare['run']}/")
    page.wait_for_load_state("load")
    head = page.locator(".phead, header, h1").first.evaluate("el => (el.closest('.phead') || el.parentElement).textContent")
    open_tab(page, "evidence")
    ev = page.locator("[role=tabpanel][data-tab=evidence]").inner_text()
    check("config not recorded" in head and "Configuration" in ev and bare["config_detail"].split(".")[0] in ev,
          f"a run whose session kept no board config says 'config not recorded' in its header and what is recorded on Evidence ({bare['run'][:60]})")


ORACLE_EXAMPLES = ("pendulum_can11", "ur5e", "ur5e_2f85", "conveyor", "dual_arm_cell", "linescan_cell")


def oracle_results() -> dict:
    """The committed sysid results, read here from the repo (the ruler), not from the built site."""
    out = {}
    for path in sorted((REPO / "sysid" / "results").glob("*.json")):
        out[path.stem] = json.loads(path.read_text())
    return out


def oracle_data_checks(out: Path) -> None:
    """No browser: the site serves the committed results byte for byte, and the landing page and every example page print the
    result's own numbers (landing.num of the displayed value: the same formatter the page uses, never a re-derivation)."""
    import landing  # noqa: PLC0415

    results = oracle_results()
    served = {p.stem for p in (out / "data" / "sysid").glob("*.json")}
    same = [name for name in results if (out / "data" / "sysid" / f"{name}.json").read_bytes() == (REPO / "sysid" / "results" / f"{name}.json").read_bytes()]
    check(served == set(results) and len(same) == len(results), f"the site serves sysid/results byte for byte ({len(same)} of {len(results)} files)")
    home = (out / "index.html").read_text()
    section = home[home.find('id="oracle"'):]
    cards = re.findall(r'<article class="s2r-ex" data-example="([^"]+)" data-params="(\d+)" data-params-pass="(\d+)"', section)
    want = [(x, str(results[x]["verdict"]["parameters"]), str(results[x]["verdict"]["parameters_pass"])) for x in ORACLE_EXAMPLES if x in results]
    check(cards == want and len(cards) == 6, f"the landing page has one card per example in order, each with its verdict counts ({[c[0] for c in cards]})")
    for x in ORACLE_EXAMPLES:
        doc = results.get(x)
        if doc is None:
            continue
        start = section.find(f'data-example="{x}"')
        card_html = section[start: section.find("</article>", start)]
        model = doc["description"]["model"]
        files = [Path(model["path"]).name] if model.get("path") else [Path(pt["path"]).name for pt in model.get("parts", [])]
        metrics = [m for m in doc["metrics"] if m.get("gated")]
        nums = [landing.num(m["before"], 3) for m in metrics] + [landing.num(m["after"], 3) for m in metrics]
        coverage = landing.num(doc["schedule"]["coverage"]["train"]["pct"], 3)
        missing = [t for t in [doc["title"]] + files + nums + [coverage] if t not in card_html]
        types = re.findall(r'data-type="([^"]+)"', card_html)
        check(not missing and types and all(t == r["type"] for t, r in zip(types, [r for r in doc["tree"] if r["group"] != "structure" or r["depth"] > 0])),
              f"the {x} card shows its description in, its typed tree, its coverage and its held-out before -> after (missing {missing[:4]})")
        page_html = (out / "sysid" / x / "index.html").read_text()
        keys = re.findall(r'<tr data-key="([^"]+)"', page_html)
        # each row's own recovered cell (its bold value), not anywhere on the page: a recovered value that rounds like the true one
        # would otherwise be found in the true column (mutation-tested 2026-11-05: an altered conveyor radius slipped past)
        row_html = dict(re.findall(r'<tr data-key="([^"]+)">(.*?)</tr>', page_html, re.S))
        bold = {k: (re.search(r"<b>([^<]*)</b>", v) or [None, ""])[1] for k, v in row_html.items()}
        printed = [r for r in doc["parameters"] if landing.num(landing.display(r["recovered"], r["unit"])[0]) + " " not in bold.get(r["key"], "") + " "]
        check(keys == [r["key"] for r in doc["parameters"]] and not printed,
              f"/sysid/{x}/ lists every parameter ({len(keys)} of {len(doc['parameters'])}) with its recovered value printed (unprinted {[r['key'] for r in printed][:3]})")
    wear, knock = results.get("drift_backlash_wear"), results.get("drift_camera_knock")
    if wear:
        html = (out / "sysid" / "pendulum_can11" / "index.html").read_text()
        got = {k: re.search(rf'data-{k}="([^"]+)"', html) for k in ("predicted", "actual", "alarm", "rate")}
        want_w = {"predicted": wear["predicted_crossing_h"], "actual": wear["actual_crossing_h"], "alarm": wear["detector_alarm_h"], "rate": wear["rate_recovered"]}
        check(all(got[k] and float(got[k].group(1)) == float(v) for k, v in want_w.items()),
              f"CAN 11's page carries the wear demo's forecast, crossing, alarm and rate as committed ({ {k: g.group(1) if g else None for k, g in got.items()} })")
        # the wear chart (2026-11-07): the gap's growth against the station's allowance, the fidelity ratio beside it as the secondary series,
        # each dot carrying the servo's alarm status (the gap check or the ratio, whichever warns: sysid.drift.servo_verdict)
        figure = re.search(r'<svg[^>]*data-chart="wear"[^>]*>(.*?)</svg>', html, re.S)
        body = figure.group(1) if figure else ""
        attrs = lambda tag: dict(re.findall(r'([\w-]+)="([^"]*)"', tag))  # noqa: E731
        dots = [attrs(t) for t in re.findall(r"<circle[^>]*data-h=[^>]*>", body)]
        thr = next((attrs(t) for t in re.findall(r"<line[^>]*data-allowance-mrad=[^>]*>", body)), {})
        series = [attrs(t) for t in re.findall(r"<polyline[^>]*>", body)]
        want = wear["checks"]
        check(bool(figure) and len(dots) == len(want) and all(
                  abs(float(d["data-h"]) - c["h"]) < 1e-9 and abs(float(d["data-gap-mrad"]) - 1e3 * c["gap_growth_rad"]) < 5e-4
                  and d["class"] == ("s2r-svg-warn" if c["status"] == "warning" else "s2r-svg-real") and d["data-warned-by"] == "+".join(c["warned_by"])
                  for d, c in zip(dots, want)),
              f"the wear chart plots every check's gap growth in mrad, its dot warning when the servo's alarm does and naming the check "
              f"({len(dots)} dots of {len(want)}; {sum(d['class'] == 's2r-svg-warn' for d in dots)} warning)")
        gap_warned = [d for d, c in zip(dots, want) if c["gap_status"] == "warning"]
        check(bool(thr) and abs(float(thr["data-allowance-mrad"]) - 1e3 * wear["allowance_rad"]) < 5e-4 and gap_warned
              and all(float(d["cy"]) < float(thr["y1"]) for d in gap_warned)
              and all(float(d["cy"]) >= float(thr["y1"]) for d, c in zip(dots, want) if c["gap_growth_rad"] <= wear["allowance_rad"] and c["ratio_status"] == "ok"),
              f"the wear chart draws the allowance ({thr.get('data-allowance-mrad')} mrad) as the line the gap-warned dots sit above ({len(gap_warned)} of them)")
        check(sorted(x["class"] for x in series) == ["s2r-svg-line", "s2r-svg-ratio"] and all(len(x["points"].split()) == len(want) for x in series),
              f"the wear chart draws the gap growth and, as the secondary series, the fidelity ratio, one point per check ({[(x['class'], len(x['points'].split())) for x in series]})")
    if knock:
        html = (out / "sysid" / "dual_arm_cell" / "index.html").read_text()
        m = re.search(r'data-alarm="([^"]+)"', html)
        check(bool(m) and float(m.group(1)) == float(knock["alarm_h"]), f"the cell's page carries the camera knock's alarm hour ({m.group(1) if m else None} vs {knock['alarm_h']})")


def oracle_checks(page, base: str, still) -> None:
    """In the browser: the oracle section on the landing page lays its six cards out in a grid (measured), each card's parts are
    drawn, and a card opens its example's page."""
    results = oracle_results()
    page.goto(f"{base}/")
    page.wait_for_load_state("load")
    page.locator("#oracle").scroll_into_view_if_needed()
    page.wait_for_timeout(500)
    boxes = page.evaluate("""[...document.querySelectorAll('#oracle article.s2r-ex')].map(a => { const r = a.getBoundingClientRect();
        return {x: Math.round(r.left), y: Math.round(r.top), w: Math.round(r.width), h: Math.round(r.height),
                parts: [...a.querySelectorAll('h4')].map(h => h.textContent.trim()), rows: a.querySelectorAll('.s2r-ex-params tbody tr[data-key]').length}; })""")
    columns = len({b["x"] for b in boxes})
    parts = ["Description in", "Typed tree", "Schedule and coverage", "Parameters: true / nominal / recovered", "Held-out error, before → after"]
    check(len(boxes) == 6 and columns >= 2 and all(b["w"] >= 300 and b["h"] > 200 for b in boxes) and all(b["parts"] == parts for b in boxes)
          and all(b["rows"] >= 4 for b in boxes),
          f"the landing page draws six oracle cards in {columns} columns, each at least 300 px wide with its five parts and its parameter rows "
          f"({[(b['w'], b['rows']) for b in boxes]})")
    still("20-oracle-cards")
    page.locator("#oracle article[data-example=pendulum_can11] .s2r-ex-open a").click()
    page.wait_for_url(re.compile(r"/sysid/pendulum_can11/$"), timeout=20000)
    page.wait_for_load_state("load")
    rows = page.locator("table.s2r-ex-full tbody tr").count()
    drift_fig = page.locator("#drift ~ figure svg polyline").count()
    check(rows == len(results["pendulum_can11"]["parameters"]) and drift_fig >= 1,
          f"a card opens its example: /sysid/pendulum_can11/ lists {rows} parameters and draws the wear chart ({drift_fig} line)")
    still("21-oracle-can11")


# ---- media (2026-11-07; written before tools/build_media.py, site/media.py and the pages that show them) -----------------------------
# Zach: "I would like the runs to be a bit more media rich ... video data saved so I could quickly see it (for cameras you certainly do
# want to save it) ... remember in traj compare we had the video comparison and the 3D models ... I think we can basically always have a
# 3D view ... in these cards I was hoping to see an image of the actual deployment."
MEDIA_SCHEMA = "sim2real.media/1"
# the camera that sees each station: the deployment record's camera map as bam_rack_twin keeps it (docs/dataset_clips.py VIEW, read here)
CAMERA_MAP = Path("/home/bam/bam_ws/src/dev/bam_rack_twin/docs/dataset_clips.py")
CLIP_BYTES_PER_S = 150_000  # a "small video" (Zach): at most 1.2 Mbit/s for a clip, real or rendered
CLIP_MIN_NEW = 0.5  # a clip at least half of whose frames are new pictures; below, a slideshow (data-ui gallery's CAN 14 sine: 53 for 195)
MIN_RENDER = (640, 360)


def camera_map() -> dict[int, str]:
    """{CAN id: camera serial}, the literal VIEW dict of bam_rack_twin's docs/dataset_clips.py (parsed, never imported)."""
    import ast  # noqa: PLC0415

    tree = ast.parse(CAMERA_MAP.read_text())
    for node in tree.body:
        if isinstance(node, ast.Assign) and any(getattr(t, "id", None) == "VIEW" for t in node.targets):
            return {int(k): str(v[0]) for k, v in ast.literal_eval(node.value).items()}
    raise SystemExit(f"no VIEW in {CAMERA_MAP}")


def npz_array(path: Path, key: str) -> list[float]:
    """One 1-D numeric array of an .npz, read with the standard library (numpy's .npy format: magic, header dict, raw data)."""
    import ast  # noqa: PLC0415
    import struct  # noqa: PLC0415
    import zipfile  # noqa: PLC0415

    with zipfile.ZipFile(path) as z:
        blob = z.read(f"{key}.npy")
    if blob[:6] != b"\x93NUMPY":
        raise ValueError(f"{path}:{key} is not a .npy")
    major = blob[6]
    hlen, start = (struct.unpack("<H", blob[8:10])[0], 10) if major == 1 else (struct.unpack("<I", blob[8:12])[0], 12)
    header = ast.literal_eval(blob[start:start + hlen].decode("latin1"))
    codes = {"<f8": "d", "<f4": "f", "<i8": "q", "<i4": "i", "<u8": "Q", "<u4": "I"}
    code = codes[header["descr"]]
    count = 1
    for n in header["shape"]:
        count *= n
    data = blob[start + hlen:]
    return list(struct.unpack(f"<{count}{code}", data[:count * struct.calcsize(code)]))


def image_size(path: Path) -> tuple[int, int] | None:
    """(width, height) of a JPEG or PNG from its own header (stdlib)."""
    import struct  # noqa: PLC0415

    data = path.read_bytes()
    if data[:8] == b"\x89PNG\r\n\x1a\n":
        return struct.unpack(">II", data[16:24])
    if data[:2] == b"\xff\xd8":
        i = 2
        while i < len(data) - 9:
            if data[i] != 0xFF:
                i += 1
                continue
            marker, length = data[i + 1], struct.unpack(">H", data[i + 2:i + 4])[0]
            if marker in (0xC0, 0xC1, 0xC2):
                h, w = struct.unpack(">HH", data[i + 5:i + 9])
                return w, h
            i += 2 + length
    return None


def probe(path: Path) -> dict:
    out = subprocess.run(["ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries", "stream=codec_name,width,height,nb_frames:format=duration",
                          "-of", "json", str(path)], capture_output=True, text=True)
    if out.returncode:
        return {}
    doc = json.loads(out.stdout)
    stream = (doc.get("streams") or [{}])[0]
    return {**stream, "duration": float((doc.get("format") or {}).get("duration") or 0)}


def media_index(out: Path) -> dict:
    path = out / "media" / "index.json"
    return json.loads(path.read_text()) if path.is_file() else {}


def deployment_payload(registry_path: Path) -> Path | None:
    """The rack's MJCF scene: its deployment record's cad payload bundle (read here from the record the registry names)."""
    entry = json.loads(registry_path.read_text())["deployments"][0]
    record = json.loads(Path(entry["record"]).read_text())
    m = re.search(r"(/[^;()]+?)\)\s*$", (record.get("cad") or {}).get("payload") or "")
    return Path(m.group(1)) / "mjcf" / "scene.xml" if m else None


def camera_runs(data: Path) -> dict[str, tuple[dict, str, Path]]:
    """{run: (row, serial, session)} for every run whose session recorded the camera that sees its station (the archive, read here)."""
    view = camera_map()
    out = {}
    for row in json.loads((data / "runs.json").read_text())["rows"]:
        can = int(row["device"].split()[-1])
        serial = view.get(can)
        npz = Path(row["npz"])
        session = npz.parent.parent if npz.parent.name == "runs" else None
        if serial and session and (session / "cameras" / f"cam_{serial}.mp4").is_file() and (session / "cameras" / f"cam_{serial}.npz").is_file():
            out[row["run"]] = (row, serial, session)
    return out


def quat_angle(q) -> float:
    """The rotation angle of a quaternion (w, x, y, z), in [0, pi]. WHY atan2 and not 2 acos|w| (ruler refined before landing): acos is
    ill-conditioned at w ~ 1, so a quaternion written to 7 decimals (|q| = 1 +- 1e-7) read as 3e-4 rad off a pose it matched to 1e-7."""
    return 2 * math.atan2(math.sqrt(q[1] ** 2 + q[2] ** 2 + q[3] ** 2), abs(q[0]))


def qmul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw)


def qinv(q):
    return (q[0], -q[1], -q[2], -q[3])


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def clip_frames(row: dict, npz: Path, stamps: list[float], samples: list[dict]) -> dict:
    """The camera frames a clip of `row` (a media.json row) must show, recomputed from the archive: the run's own wall stamps and t, and
    the session camera's frame stamps. The page's clock is the samples' t; its offset from the run's npz t is found by matching the
    first real sample's angle to the npz (so a run whose replay dropped a prelude still lands right). Frame k is at clock t0 + k / fps;
    its picture is the camera frame whose stamp is nearest that instant's wall time."""
    import bisect  # noqa: PLC0415

    t_npz, wall, q_npz = npz_array(npz, "t"), npz_array(npz, "wall"), npz_array(npz, "q")
    real = [r for r in samples if r["situation"] == "real"]
    first = real[0]
    rel = [t - t_npz[0] for t in t_npz]
    best = min(range(len(q_npz)), key=lambda i: abs(math.degrees(q_npz[i]) - first["q_deg"]) * 1e3 + abs(rel[i] - first["t"]))
    shift = rel[best] - first["t"]  # npz time since its first row, at clock 0
    out = {"first": None, "last": None, "max_gap": 0.0, "repeats": 0}
    prev = None
    for k in range(int(row["frames"])):
        when = wall[0] + (row["t0"] + shift) + k / row["fps"]
        j = bisect.bisect_left(stamps, when)
        cand = [i for i in (j - 1, j) if 0 <= i < len(stamps)]
        i = min(cand, key=lambda c: abs(stamps[c] - when))
        out["first"] = i if out["first"] is None else out["first"]
        out["last"] = i
        out["max_gap"] = max(out["max_gap"], abs(stamps[i] - when))
        out["repeats"] += 1 if i == prev else 0
        prev = i
    return out


def media_checks(out: Path, data: Path) -> dict:
    """No browser: the media index, the renders, the station models, every run's link poses and every camera run's clips."""
    index = media_index(out)
    check(index.get("schema") == MEDIA_SCHEMA and str((index.get("renderer") or {}).get("mujoco", "")).startswith("3."),
          f"the site serves the media index ({MEDIA_SCHEMA}, MuJoCo {(index.get('renderer') or {}).get('mujoco')}) at /media/index.json")
    root = (out / "media").resolve()
    tracked = subprocess.run(["git", "-C", str(REPO), "ls-files", "*.mp4", "*.glb", "media/*"], capture_output=True, text=True).stdout.split()
    check(index != {} and not str(root).startswith(str(REPO.resolve()) + "/") and not tracked,
          f"the media are build outputs outside the repo ({root}), never committed (tracked media files: {tracked[:3]})")
    if not index:
        return {}
    scenes = {s["id"]: s for s in index.get("scenes", [])}
    # 1. a render per card: the six oracle examples and every deployment, each a real image of the description's own MJCF
    results = oracle_results()
    want = []
    for x in ORACLE_EXAMPLES:
        model = results[x]["description"]["model"]
        files = [model["path"]] if model.get("path") else [p["path"] for p in model.get("parts", [])]
        files += [a["path"] for a in model.get("attach", []) or []] + [a["path"] for p in model.get("parts", []) for a in p.get("attach", []) or []]
        want.append((x, files))
    payload = deployment_payload(REPO / "app" / "registry.json")
    for dep in json.loads((data.parent / "deployments.json").read_text())["rows"]:
        want.append((dep["id"], [str(payload)] if payload else []))
    bad = []
    for sid, files in want:
        s = scenes.get(sid)
        if not s:
            bad.append(f"{sid}: no render")
            continue
        path = out / "media" / s["src"]
        size = image_size(path) if path.is_file() else None
        # WHY by file name and sha256, not path: a description names its files relative to the checkout it runs in (a worktree's or main's)
        resolved = lambda p: (REPO / p).resolve() if not str(p).startswith("/") else Path(p).resolve()  # noqa: E731
        named = {Path(m["path"]).name: m["sha256"] for m in s.get("models", [])}
        missing = [f for f in files if Path(f).name not in named]
        stale = [f for f in files if Path(f).name in named and named[Path(f).name] != sha(resolved(f).read_bytes())]
        if not size or size[0] < MIN_RENDER[0] or size[1] < MIN_RENDER[1] or path.stat().st_size < 20_000:
            bad.append(f"{sid}: {s['src']} is {size} px, {path.stat().st_size if path.is_file() else 0} bytes")
        if missing or stale or not files:
            bad.append(f"{sid}: models missing {missing[:2]}, stale {stale[:2]}")
        if "MuJoCo" not in (s.get("caption") or "") or not s.get("what"):
            bad.append(f"{sid}: caption/what")
    check(not bad, f"a MuJoCo render of each card's own MJCF, at least {MIN_RENDER[0]} × {MIN_RENDER[1]} px, the files and their sha256 the "
                   f"description's (6 examples + {len(want) - 6} deployment): problems {bad[:4]}")
    # 2. a model of every station's link for the 3D card (a GLB, one node per link)
    import struct  # noqa: PLC0415

    stations = {(s["deployment"], s["station"]): s for s in index.get("stations", [])}
    devices = json.loads((data / "devices.json").read_text())["rows"]
    glb_bad = []
    for d in devices:
        s = stations.get((DEP, station_key_of(d["device"])))
        path = out / "media" / s["glb"] if s else None
        if not path or not path.is_file():
            glb_bad.append(f"{d['device']}: none")
            continue
        blob = path.read_bytes()
        magic, version, _total = struct.unpack("<III", blob[:12])
        jlen = struct.unpack("<I", blob[12:16])[0]
        doc = json.loads(blob[20:20 + jlen])
        nodes = {n.get("name"): n for n in doc.get("nodes", [])}
        tris = sum(doc["accessors"][p["indices"]]["count"] // 3 for m in doc.get("meshes", []) for p in m["primitives"])
        if magic != 0x46546C67 or version != 2 or "link" not in nodes or "mesh" not in nodes["link"] or tris < 50 or s.get("links") != ["link"]:
            glb_bad.append(f"{d['device']}: magic {magic:#x} v{version}, nodes {list(nodes)[:4]}, {tris} triangles")
    check(not glb_bad and len(devices) == 8, f"every station has its link as a GLB (glTF 2 binary, a 'link' node with a mesh) for the 3D card ({len(devices)} stations; {glb_bad[:3]})")
    # 3. every run's link poses: a turn about the joint axis by the run's own samples' q (the oracle: samples.json, read here)
    runs = json.loads((data / "runs.json").read_text())["rows"]
    entries = index.get("runs", {})
    have = [r["run"] for r in runs if (entries.get(r["run"]) or {}).get("links") and (out / "media" / entries[r["run"]]["links"]).is_file()]
    check(len(have) == len(runs), f"every run has its link poses for the 3D card ({len(have)} of {len(runs)})")
    picks = [r for r in runs if "t2~heldout_can12~runs~s18" in r["run"]][:1] + runs[:1] + runs[:: max(1, len(runs) // 12)]
    pose_bad, compared = [], 0
    for r in picks:
        e = entries.get(r["run"]) or {}
        if not e.get("links"):
            pose_bad.append(f"{r['run']}: none")
            continue
        links_doc = json.loads((out / "media" / e["links"]).read_text())
        links = links_doc["rows"]
        stack = links_doc.get("stack_mm") or {}
        samples = json.loads((data / "runs" / r["run"] / "samples.json").read_text())["rows"]
        q_at = {(s["situation"], round(s["t"], 6)): s["q_deg"] for s in samples if s.get("q_deg") is not None}
        if {x["situation"] for x in links} != set(r["situations"]):
            pose_bad.append(f"{r['run']}: situations {sorted({x['situation'] for x in links})} vs {r['situations']}")
        for x in links:
            q = q_at.get((x["situation"], round(x["t"], 6)))
            if q is None:
                pose_bad.append(f"{r['run']}: t {x['t']} {x['situation']} is no sample")
                break
            quat = (x["link_qw"], x["link_qx"], x["link_qy"], x["link_qz"])
            want_q = (math.cos(math.radians(q) / 2), 0.0, 0.0, math.sin(math.radians(q) / 2))
            err = quat_angle(qmul(qinv(want_q), quat))
            # ruler refined before landing (intent stands: the link sits on the joint axis, turned by its own q): each series sits at its declared
            # offset along the axis, real at 0 and every other within 12 mm behind it (coplanar links z-fought on the 3D card)
            on_axis = max(abs(x["link_x"]), abs(x["link_y"])) <= 1e-9 and abs(x["link_z"] - stack.get(x["situation"], 99)) <= 1e-9
            stacked = stack.get("real") == 0.0 and all(-12.0 <= v <= 0.0 for v in stack.values())
            if err > 2e-5 or not on_axis or not stacked:
                pose_bad.append(f"{r['run']}: {x['situation']} at t {x['t']}: {err:.2e} rad off, at ({x['link_x']}, {x['link_y']}, {x['link_z']}) mm, stack {stack}")
                break
            compared += 1
    check(not pose_bad and compared > 1000, f"the link poses turn about the joint axis by each situation's own q at the same t ({compared} rows of {len(picks)} runs; {pose_bad[:3]})")
    # 4. the clips: every run whose session recorded its station's camera has that clip and the twin's render of the same instants
    expected = camera_runs(data)
    clip_bad, probed, stamp_cache, refused = [], 0, {}, []
    for i, (run, (row, serial, session)) in enumerate(sorted(expected.items())):
        e = entries.get(run) or {}
        media_path = out / "media" / e["media"] if e.get("media") else None
        if not media_path or not media_path.is_file():
            # ruler refined (2026-11-07, before landing; intent stands): a filmed run may show no clip only for a reason the archive shows,
            # recomputed here: its camera's stamps cannot be read, or fewer than half of its clip's frames would be new pictures
            try:
                stamps = npz_array(session / "cameras" / f"cam_{serial}.npz", "wall")
            except Exception:  # noqa: BLE001
                stamps = None
            why = e.get("why_none") or ""
            if stamps is None:
                ok = "stamps" in why
            elif e.get("grid"):
                samples = json.loads((data / "runs" / run / "samples.json").read_text())["rows"]
                got = clip_frames(e["grid"], Path(row["npz"]), stamps, samples)
                ok = 1 - got["repeats"] / e["grid"]["frames"] < CLIP_MIN_NEW and "too sparse" in why
            else:
                ok = False
            refused.append(run) if ok else clip_bad.append(f"{run}: no media.json ({why})")
            continue
        clips = json.loads(media_path.read_text())["rows"]
        real = [c for c in clips if c.get("basis") == "real-camera" and c.get("camera") == serial]
        sim = [c for c in clips if c.get("basis") == "sim-render"]
        if len(real) != 1 or len(sim) != 1:
            clip_bad.append(f"{run}: {len(real)} real, {len(sim)} sim clips")
            continue
        real, sim = real[0], sim[0]
        files = [media_path.parent / c[k] for c in (real, sim) for k in ("src", "poster")]
        if not all(f.is_file() for f in files) or (real["t0"], real["fps"], real["frames"]) != (sim["t0"], sim["fps"], sim["frames"]):
            clip_bad.append(f"{run}: files {[f.name for f in files if not f.is_file()]} or the two clips are on different clocks")
            continue
        if any((media_path.parent / c["src"]).stat().st_size > CLIP_BYTES_PER_S * max(1.0, c["frames"] / c["fps"]) for c in (real, sim)):
            clip_bad.append(f"{run}: over {CLIP_BYTES_PER_S:,} bytes/s")
        if 1 - real.get("repeats", 0) / real["frames"] < CLIP_MIN_NEW:
            clip_bad.append(f"{run}: a slideshow ({real.get('repeats')} of {real['frames']} frames repeat)")
        if i % 12 == 0:  # the cut, recomputed from the archive's stamps, and the files as ffprobe reads them, on a spread of runs
            if serial + str(session) not in stamp_cache:
                stamp_cache[serial + str(session)] = npz_array(session / "cameras" / f"cam_{serial}.npz", "wall")
            samples = json.loads((data / "runs" / run / "samples.json").read_text())["rows"]
            got = clip_frames(real, Path(row["npz"]), stamp_cache[serial + str(session)], samples)
            if (got["first"], got["last"], got["repeats"]) != (real.get("first_frame"), real.get("last_frame"), real.get("repeats")) or abs(got["max_gap"] - real.get("max_stamp_gap_s", -1)) > 1e-3:
                clip_bad.append(f"{run}: frames {got} vs the clip's {real.get('first_frame')}..{real.get('last_frame')} repeats {real.get('repeats')} gap {real.get('max_stamp_gap_s')}")
            for c in (real, sim):
                p = probe(media_path.parent / c["src"])
                if p.get("codec_name") != "h264" or abs(p.get("duration", 0) - c["frames"] / c["fps"]) > 1.5 / c["fps"] or int(p.get("width", 0)) > 960:
                    clip_bad.append(f"{run}: {c['src']} probes {p}")
            probed += 1
    check(len(expected) > 100 and not clip_bad and probed >= 10 and len(refused) <= 0.05 * len(expected),
          f"every run whose session recorded its station's camera has the camera's clip and the twin's render on one clock, small "
          f"(≤ {CLIP_BYTES_PER_S // 1000} kB/s), the cut's camera frames recomputed from the archive's stamps; a refusal only for unreadable stamps "
          f"or a slideshow, recomputed ({len(expected)} runs, {len(refused)} refused: {refused[:3]}; {probed} probed; {clip_bad[:3]})")
    no_clip = [r["run"] for r in runs if r["run"] not in expected and (entries.get(r["run"]) or {}).get("media")]
    check(not no_clip, f"a run whose session recorded no camera for it shows no clip ({len(no_clip)}: {no_clip[:2]})")
    return {"index": index, "camera_runs": expected, "refused": refused}


def media_page_checks(out: Path, data: Path, media: dict) -> None:
    """No browser: the pages show the media. The render on top of every oracle card and deployment tile, a "what you're looking at" line
    on every card and run page, the 3D card's robots and the clips in the views, each model's sentence and parameters."""
    index = media.get("index") or {}
    scenes = {s["id"]: s for s in index.get("scenes", [])}
    home = (out / "index.html").read_text()
    section = home[home.find('id="oracle"'):]
    bad = []
    for x in ORACLE_EXAMPLES:
        start = section.find(f'data-example="{x}"')
        card = section[start: section.find("</article>", start)]
        body = card[card.find(">") + 1:].lstrip()
        src = f"/media/{scenes[x]['src']}" if x in scenes else "?"
        if not body.startswith('<figure class="s2r-shot"') or f'src="{src}"' not in body[:600]:
            bad.append(f"{x}: the card does not open with its render ({body[:60]!r})")
        if not re.search(r'<p class="s2r-what">[^<]{40,}', card) or not re.search(r'<p class="s2r-model-what">[^<]{30,}', card):
            bad.append(f"{x}: no what-you're-looking-at line or model sentence")
        page_html = (out / "sysid" / x / "index.html").read_text()
        if f'src="{src}"' not in page_html or 's2r-model-what' not in page_html:
            bad.append(f"/sysid/{x}/: no render or model sentence")
    for dep in json.loads((data.parent / "deployments.json").read_text())["rows"]:
        src = f"/media/{scenes[dep['id']]['src']}" if dep["id"] in scenes else "?"
        tile = re.search(rf'<a class="tile" href="/{dep["id"]}/">.*?</a>', home, re.S)
        if not tile or f'src="{src}"' not in tile.group(0):
            bad.append(f"{dep['id']}: the home's tile has no render")
        dep_html = (out / dep["id"] / "index.html").read_text()
        if f'src="{src}"' not in dep_html or '<p class="s2r-what">' not in dep_html:
            bad.append(f"{dep['id']}: its page has no render or what line")
    check(not bad, f"every oracle card and its page open with the MuJoCo render, a what-you're-looking-at line and the model's sentence; every "
                   f"deployment's tile and page show its render ({bad[:4]})")
    # every run page: the line, the dashboard that plays its clips when it has them, the station's link model for the 3D card
    entries = index.get("runs", {})
    # the filmed runs, less the refusals media_checks held to the archive (unreadable stamps, a slideshow): those say why instead
    expected = {k: v for k, v in (media.get("camera_runs") or {}).items() if k not in set(media.get("refused") or [])}
    run_bad, n = [], 0
    for r in json.loads((data / "runs.json").read_text())["rows"]:
        html = (out / DEP / "runs" / r["run"] / "index.html").read_text()
        m = re.search(r'<p class="s2r-what">(.*?)</p>', html, re.S)
        text = re.sub(r"<[^>]+>", "", m.group(1)) if m else ""
        models = [s for s in r["situations"] if s not in ("real", "target")]
        record = json.loads(re.search(r'<script type="application/json" id="s2r-record">(.*?)</script>', html, re.S).group(1))
        dash = "/views/run-media.base" if r["run"] in expected else "/views/run.base"
        problems = []
        if not text or r["device"] not in text or any(name not in text for name in models) or (("camera clip" in text) != (r["run"] in expected)):
            problems.append(f"what line {text[:80]!r}")
        if f'data-src="{dash}"' not in html:
            problems.append(f"no {dash}")
        if record.get("glb") != f"/media/{DEP}/stations/{station_key_of(r['device'])}.glb":
            problems.append(f"glb {record.get('glb')}")
        if models:
            arts = re.findall(r'<article class="s2r-model" data-model="([^"]+)">(.*?)</article>', html, re.S)
            names = [a[0].replace("&amp;", "&").replace("&#x27;", "'") for a in arts]
            if names != models or not all(re.search(r'<p class="s2r-model-what">[^<]{20,}', a[1]) for a in arts):
                problems.append(f"models {names} vs {models}")
        if problems:
            run_bad.append(f"{r['run']}: {problems}")
        n += 1
    check(not run_bad and n > 1000, f"every run page says what you are looking at (its station, every model by name, its camera clip when it has one), "
                                    f"plays its clips when it has them, names its station's link model, and explains each model ({n} pages; {run_bad[:3]})")
    # the identified friction models of the 10-28 study show their parameters: start (nominal) and identified, as the study wrote them
    t2 = next(r for r in json.loads((data / "runs.json").read_text())["rows"] if "t2~heldout_can12~runs~s18" in r["run"])
    points = json.loads(Path("/archive/datasets/bam_rig/rack_2026-10-28/analysis/presliding_round3_can12.json").read_text())["points"]
    html = (out / DEP / "runs" / t2["run"] / "index.html").read_text()
    art = dict(re.findall(r'<article class="s2r-model" data-model="([^"]+)">(.*?)</article>', html, re.S)).get("twin D · LuGre", "")
    rows = dict(re.findall(r'<tr data-key="([^"]+)">(.*?)</tr>', art, re.S))
    want = {k: v for k, v in points["D round 1"].items() if not k.startswith("_")}
    shown = {k: re.findall(r"<td[^>]*>([^<]*)</td>", rows.get(k, "")) for k in want}
    check(want and all(k in rows for k in want) and all(any(abs(float(c.replace(",", "")) - v) <= 1e-9 + 1e-3 * abs(v) for c in cells if re.fullmatch(r"-?[\d,.]+(e-?\d+)?", c)) for k, v in want.items() for cells in [shown[k]]),
          f"twin D · LuGre on {t2['run']} lists its identified parameters as presliding_round3_can12.json wrote them ({ {k: shown[k] for k in list(want)[:3]} })")
    # the views: the 3D card's robots read every run's link poses and its station's model; the clips' dashboard adds the two videos
    sys.path.insert(0, str(REPO / "vendor" / "data-ui" / "dist" / "python"))
    import data_ui_base  # noqa: PLC0415

    run_view = data_ui_base.loads((out / "views" / "run.base").read_text())
    three = next((v for v in run_view["views"] if v["name"] == "Output link · 3D in its joint frame"), {})
    robots = (three.get("trajectory3d") or {}).get("robots") or {}
    check(run_view["datasets"].get("links", {}).get("data") == "/media/{deployment}/runs/{run}/links.json" and robots.get("data") == "links"
          and robots.get("model") == "{glb}" and robots.get("links") == ["link"],
          f"the run's 3D card poses a robot per situation from its link poses and its station's model ({robots})")
    media_path = out / "views" / "run-media.base"
    media_view = data_ui_base.loads(media_path.read_text()) if media_path.is_file() else {"views": [], "datasets": {}, "layout": {"panels": []}}
    videos = {v["name"]: v for v in media_view["views"] if v.get("type") == "video"}
    order = [p.get("view") for p in media_view["layout"]["panels"]]
    check(media_view["datasets"].get("media", {}).get("data") == "/media/{deployment}/runs/{run}/media.json"
          and any('"real-camera"' in (v.get("filters") or "") for v in videos.values()) and any('"sim-render"' in (v.get("filters") or "") for v in videos.values())
          and all(name in order and order.index(name) < order.index("Output link · 3D in its joint frame") for name in videos) and len(videos) == 2,
          f"a run with a clip plays the camera and the twin's render side by side above its 3D card ({list(videos)})")


SEEK_JS = """(t) => { const d = document.querySelector('[role=tabpanel][data-tab=playback] data-dashboard'); const c = d && d.clock; if (!c) return null;
  c.pause(); c.seek(t); return c.t; }"""
CLOCK_JS = """() => { const d = document.querySelector('[role=tabpanel][data-tab=playback] data-dashboard'); const c = d && d.clock;
  return c ? {t: c.t, start: c.start, end: c.end, playing: c.playing} : null; }"""
ROBOT_JS = """(name) => { const s = (%s)(name); const el = s && s.querySelector('.dv-scene3d'); const h = el && el.scene3d; if (!h) return null;
  return { robot: h.robot(), robots: h.robots(), renders: h.renders() }; }""" % VIEW_JS
# WHY the clock read in the same task as the videos (ruler refined before landing): read apart, the clock ran on for the ~0.2 s between
# two evaluate calls and a playing video that followed it within a frame read 0.25 s behind
VIDEOS_JS = """() => { const d = document.querySelector('[role=tabpanel][data-tab=playback] data-dashboard'); const clockT = d && d.clock ? d.clock.t : null;
  const times = [...document.querySelectorAll('[role=tabpanel][data-tab=playback] video[data-t0]')].map((v) => v.currentTime);
  return [...document.querySelectorAll('[role=tabpanel][data-tab=playback] video[data-t0]')].map((v, i) => {
  let lum = null; try { const c = document.createElement('canvas'); c.width = 64; c.height = 36; const g = c.getContext('2d'); g.drawImage(v, 0, 0, 64, 36);
    const d = g.getImageData(0, 0, 64, 36).data; let s = 0, s2 = 0, n = 0; for (let i = 0; i < d.length; i += 4) { const y = 0.3 * d[i] + 0.59 * d[i + 1] + 0.11 * d[i + 2]; s += y; s2 += y * y; n++; }
    lum = Math.sqrt(Math.max(0, s2 / n - (s / n) ** 2)); } catch (e) { lum = String(e); }
  const r = v.getBoundingClientRect(); return { t0: Number(v.dataset.t0), time: times[i], clock: clockT, ready: v.readyState, src: v.currentSrc || v.dataset.src || '', std: lum,
    box: [r.left, r.top, r.width, r.height] }; }); }"""


def media_browser_checks(page, base: str, data: Path, media: dict, still) -> None:
    """In the browser: the cards' renders load at the top of each card, the run's 3D card poses each situation's link at the clock's t,
    and a camera run's two videos follow the clock (seek and play)."""
    index = media.get("index") or {}
    scenes = {s["id"]: s for s in index.get("scenes", [])}
    page.goto(f"{base}/")
    page.wait_for_load_state("load")
    page.locator("#oracle").scroll_into_view_if_needed()
    page.wait_for_timeout(1200)
    shots = page.evaluate("""async () => Promise.all([...document.querySelectorAll('#oracle article.s2r-ex')].map(async (a) => {
        const img = a.querySelector('figure.s2r-shot img'); const h = a.querySelector('h3'); if (!img) return { ex: a.dataset.example, img: false };
        img.loading = 'eager'; try { await img.decode(); } catch (e) { /* measured below */ }
        const c = document.createElement('canvas'); c.width = 96; c.height = 60; let std = null;
        try { const g = c.getContext('2d'); g.drawImage(img, 0, 0, 96, 60); const d = g.getImageData(0, 0, 96, 60).data; let s = 0, s2 = 0, n = 0;
          for (let i = 0; i < d.length; i += 4) { const y = 0.3 * d[i] + 0.59 * d[i + 1] + 0.11 * d[i + 2]; s += y; s2 += y * y; n++; } std = Math.sqrt(s2 / n - (s / n) ** 2); } catch (e) { std = String(e); }
        const r = img.getBoundingClientRect(), ar = a.getBoundingClientRect(), hr = h.getBoundingClientRect();
        return { ex: a.dataset.example, img: true, natural: img.naturalWidth, width: r.width, top: r.top - ar.top, below: hr.top - r.bottom, std }; }))""")
    check(len(shots) == 6 and all(s["img"] and s["natural"] >= MIN_RENDER[0] and s["width"] >= 280 and s["top"] <= 24 and s["below"] >= 0 and isinstance(s["std"], (int, float)) and s["std"] > 8
                                  for s in shots),
          f"each oracle card opens with its render, loaded, at least 280 px wide, above the card's title and not blank "
          f"({[(s['ex'], s.get('natural'), round(s.get('width', 0)), round(s.get('top', 99)), round(s['std'], 1) if isinstance(s.get('std'), (int, float)) else s.get('std')) for s in shots]})")
    still("30-oracle-renders")
    tile = page.evaluate(f"""async () => {{ const img = document.querySelector('a.tile[href="/{DEP}/"] img'); if (!img) return null; try {{ await img.decode(); }} catch (e) {{}}
        return {{ src: img.getAttribute('src'), natural: img.naturalWidth, width: img.getBoundingClientRect().width }}; }}""")
    check(bool(tile) and tile["src"] == f"/media/{scenes.get(DEP, {}).get('src')}" and tile["natural"] >= MIN_RENDER[0] and tile["width"] > 40,
          f"the home's deployment tile shows the rack's render ({tile})")
    # the run with four models: the 3D card poses real, the command and each model at the clock's t, and a seek moves them
    runs = json.loads((data / "runs.json").read_text())["rows"]
    t2 = next(r for r in runs if "t2~heldout_can12~runs~s18" in r["run"])
    page.goto(f"{base}/{DEP}/runs/{t2['run']}/")
    page.wait_for_load_state("load")
    what = page.evaluate("""() => { const w = document.querySelector('p.s2r-what'); const d = document.querySelector('[role=tabpanel][data-tab=playback]');
        return w ? { text: w.textContent, top: w.getBoundingClientRect().top, dash: d ? d.getBoundingClientRect().top : null, shown: w.getClientRects().length > 0 } : null; }""")
    check(bool(what) and what["shown"] and what["dash"] is not None and what["top"] < what["dash"] and t2["device"] in what["text"],
          f"the run page says what you are looking at above its playback ({(what or {}).get('text', '')[:120]!r})")
    name = "Output link · 3D in its joint frame"
    p3 = panel(page, name)
    p3.scroll_into_view_if_needed()
    ok = wait_view(page, name, "!!s.querySelector('.dv-scene3d') && !!s.querySelector('.dv-scene3d').scene3d && s.querySelector('.dv-scene3d').scene3d.robot().state === 'ready'"
                               " && Object.keys(s.querySelector('.dv-scene3d').scene3d.robot().links || {}).length >= 3", timeout=45000)
    samples = json.loads((data / "runs" / t2["run"] / "samples.json").read_text())["rows"]
    by = {}
    for s in samples:
        if s.get("q_deg") is not None:
            by.setdefault(s["situation"], []).append((s["t"], math.radians(s["q_deg"])))

    def q_of(situation, t):
        """The situation's q at clock t, linear between its two samples (a 1-DOF turn interpolates as its angle does)."""
        rows = by[situation]
        i = max(0, min(len(rows) - 2, max(k for k in range(len(rows)) if rows[k][0] <= t) if rows[0][0] <= t else 0))
        (t0, q0), (t1, q1) = rows[i], rows[i + 1]
        return q0 + (q1 - q0) * min(1.0, max(0.0, (t - t0) / (t1 - t0))) if t1 > t0 else q0

    clock = page.evaluate(CLOCK_JS) or {}
    span = (clock.get("start") or 0, clock.get("end") or 1)
    times = [round(span[0] + f * (span[1] - span[0]), 3) for f in (0.3, 0.7)]
    poses = []
    for t in times:
        page.evaluate(SEEK_JS, t)
        page.wait_for_timeout(700)
        got = page.evaluate(ROBOT_JS, name) or {}
        poses.append(((got.get("robot") or {}).get("links") or {}, got.get("robots") or {}))
    still("31-run-3d-robots")
    names = set(t2["situations"])
    bad = []
    if not ok or not all(names <= set(p[0]) for p in poses):
        bad.append(f"robots drawn for {sorted(poses[0][0]) if poses else None} vs {sorted(names)}")
    else:
        for situation in names:
            # a seek turns each robot by its own situation's change of q (independent of the scene's up turn)
            a, b = poses[0][0][situation]["link"]["q"], poses[1][0][situation]["link"]["q"]
            want = abs(wrap(q_of(situation, times[1]) - q_of(situation, times[0])))
            got = quat_angle(qmul(b, qinv(a)))
            if abs(got - want) > math.radians(0.5):
                bad.append(f"{situation}: turned {math.degrees(got):.2f}° between the seeks, its q {math.degrees(want):.2f}°")
        for situation in names - {"real"}:
            # and at one instant each robot sits at its own angle from real's
            a, b = poses[1][0]["real"]["link"]["q"], poses[1][0][situation]["link"]["q"]
            want = abs(wrap(q_of(situation, times[1]) - q_of("real", times[1])))
            got = quat_angle(qmul(b, qinv(a)))
            if abs(got - want) > math.radians(0.5):
                bad.append(f"{situation} vs real at t {times[1]}: {math.degrees(got):.2f}° apart, their q {math.degrees(want):.2f}°")
    meshes = {k: v.get("state") for k, v in (poses[-1][1] if poses else {}).items()}
    check(not bad and meshes and all(v == "mesh" for v in meshes.values()),
          f"the 3D card poses the station's link model for real, the command and every model at the clock's t, and a seek turns each by its own q "
          f"(seeks {times}; {bad[:3]}; robots {meshes})")
    # a run with a camera clip: the camera and the twin's render follow the clock, paused and playing
    expected = {k: v for k, v in (media.get("camera_runs") or {}).items() if k not in set(media.get("refused") or [])}
    with_models = sorted((r for r, (row, _s, _p) in expected.items() if row["models"]), key=lambda r: -expected[r][0]["duration_s"])
    pick = (with_models or sorted(expected, key=lambda r: -expected[r][0]["duration_s"]) or [None])[0]
    if not pick:
        check(False, "a run with a camera clip to play")
        return
    page.goto(f"{base}/{DEP}/runs/{pick}/")
    page.wait_for_load_state("load")
    page.locator("[role=tabpanel][data-tab=playback] video[data-t0]").first.wait_for(timeout=30000)
    page.locator("[role=tabpanel][data-tab=playback] video[data-t0]").first.scroll_into_view_if_needed()
    soft_wait(page, "() => [...document.querySelectorAll('[role=tabpanel][data-tab=playback] video[data-t0]')].every((v) => v.readyState >= 2)", timeout=30000)
    clock = page.evaluate(CLOCK_JS) or {}
    t = round((clock.get("start") or 0) + 0.45 * ((clock.get("end") or 1) - (clock.get("start") or 0)), 3)
    page.evaluate(SEEK_JS, t)
    page.wait_for_timeout(1500)
    vids = page.evaluate(VIDEOS_JS) or []
    still("32-run-camera-and-render")
    paused_ok = len(vids) == 2 and all(abs(v["time"] - (t - v["t0"])) <= 1 / 30 + 0.02 and v["ready"] >= 2 and isinstance(v["std"], (int, float)) and v["std"] > 3 for v in vids)
    side = len(vids) == 2 and abs(vids[0]["box"][1] - vids[1]["box"][1]) < 4 and vids[0]["box"][2] > 200 and vids[1]["box"][2] > 200
    page.locator("button[aria-label*='Play' i]").first.click()
    page.wait_for_timeout(2000)
    playing = page.evaluate(VIDEOS_JS) or []
    now = (playing[0].get("clock") if playing else None) or 0
    page.locator("button[aria-label*='Pause' i]").first.click()
    moved_ok = len(playing) == 2 and all(p["time"] - v["time"] > 0.5 and abs(p["time"] - (now - p["t0"])) < 0.2 for p, v in zip(playing, vids))
    check(paused_ok and side and moved_ok,
          f"{pick}: the camera clip and the twin's render sit side by side and follow the clock: paused at t {t} each shows t − t0 within a frame, "
          f"playing both advance with it ({[(round(v['time'], 3), v['t0'], v['ready'], v['std'] if not isinstance(v['std'], float) else round(v['std'], 1)) for v in vids]} -> "
          f"{[round(p['time'], 3) for p in playing]} at clock {now:.3f})")


# ---- the media as entity-scoped components (the coordinator, 2026-11-07, for the run page's next redesign: "an entity tree on the left
# (deployment -> sub-parts, like RobotDx's device tree); the standard dashboard for the selected level on the right ... build your 3D view,
# the video and the 'what you're looking at' text as components scoped to an entity (a joint, a camera, an arm). A page should be able to
# drop them in per entity level."); written before site/components.py
COMPONENTS = {  # component -> the entity placeholder every one of its datasets is scoped by
    "joint-3d": ("{station}", "{device}"),
    "camera-clip": ("{camera}",),
    "joint-render": ("{device}",),
}


def component_checks(out: Path, data: Path, media: dict) -> None:
    """No browser: each component is its own .base (views/components/<name>.base) that plays alone (its own clock over its entity's
    samples) and scopes every dataset to its entity; the run page is composed of the same views; the link poses and clips name their
    entity; /components/ mounts each one for a real entity, its entity in the .base URL's query."""
    sys.path.insert(0, str(REPO / "vendor" / "data-ui" / "dist" / "python"))
    import data_ui_base  # noqa: PLC0415

    bad, docs = [], {}
    for name, keys in COMPONENTS.items():
        path = out / "views" / "components" / f"{name}.base"
        if not path.is_file():
            bad.append(f"{name}: no {path.name}")
            continue
        doc = docs[name] = data_ui_base.loads(path.read_text())
        for ds_name, ds in (doc.get("datasets") or {}).items():
            text = json.dumps(ds)
            if "{run}" not in text or "{deployment}" not in text:
                bad.append(f"{name}.{ds_name}: not a run's ({ds.get('data')})")
            if ds_name != "samples" and not any(k in (ds.get("filters") or "") for k in keys):
                bad.append(f"{name}.{ds_name}: not scoped to its entity ({ds.get('filters')!r})")
        samples = (doc.get("datasets") or {}).get("samples") or {}
        if (doc.get("clock") or {}).get("data") != "samples" or "{device}" not in (samples.get("filters") or ""):
            bad.append(f"{name}: no clock of its own over its entity's samples")
    check(not bad and len(docs) == len(COMPONENTS), f"each media component is a .base of its own, scoped to its entity, with its own clock ({sorted(docs)}; {bad[:4]})")
    run_view = data_ui_base.loads((out / "views" / "run.base").read_text())
    media_path = out / "views" / "run-media.base"
    media_view = data_ui_base.loads(media_path.read_text()) if media_path.is_file() else {"views": []}
    composed = []
    for name, page_doc in (("joint-3d", run_view), ("joint-3d", media_view), ("camera-clip", media_view), ("joint-render", media_view)):
        own = {v["name"]: v for v in (docs.get(name) or {}).get("views", []) if v.get("type") in ("trajectory3d", "video")}
        on_page = {v["name"]: v for v in page_doc.get("views", [])}
        composed.append(bool(own) and all(on_page.get(k) == v for k, v in own.items()))
    check(all(composed), f"the run page is composed of the components' own views, not copies of them ({composed})")
    index = media.get("index") or {}
    entries = index.get("runs", {})
    runs = {r["run"]: r for r in json.loads((data / "runs.json").read_text())["rows"]}
    t2 = next(k for k in runs if "t2~heldout_can12~runs~s18" in k)
    clip_run = next((k for k in sorted(entries) if entries[k].get("media")), None)
    links = json.loads((out / "media" / entries[t2]["links"]).read_text())["rows"]
    rows = json.loads((out / "media" / entries[clip_run]["media"]).read_text())["rows"] if clip_run else []
    check({x.get("device") for x in links} == {runs[t2]["device"]} and rows and all(r.get("device") == runs[clip_run]["device"] for r in rows),
          f"the link poses and the clips name their entity: a joint's device on every row ({ {x.get('device') for x in links} }; {[r.get('device') for r in rows]})")
    page = out / "components" / "index.html"
    html = page.read_text() if page.is_file() else ""
    mounts = re.findall(r'data-src="(/views/components/([a-z0-9-]+)\.base\?[^"]+)"', html)
    named = {m[1] for m in mounts}
    scoped = all(("device=" in m[0] or "camera=" in m[0]) and "run=" in m[0] and "deployment=" in m[0] for m in mounts)
    check(named == set(COMPONENTS) and scoped, f"/components/ mounts each component for a real entity, its entity in the .base URL's query ({sorted(named)}; scoped {scoped})")


def component_browser_checks(page, base: str, still) -> None:
    """In the browser: on /components/, each component mounted alone for its entity draws: the joint's links posed (robots ready) and the
    camera's clip loaded and on its own clock."""
    page.goto(f"{base}/components/")
    page.wait_for_load_state("load")
    page.wait_for_timeout(1500)
    got = {}
    for name in COMPONENTS:
        slot = page.locator(f"[data-component='{name}']").first
        if not slot.count():
            got[name] = "no slot"
            continue
        slot.scroll_into_view_if_needed()
        page.wait_for_timeout(2500)
        if name == "joint-3d":
            ok = soft_wait(page, """() => { const s = document.querySelector("[data-component='joint-3d'] .dv-scene3d"); const h = s && s.scene3d;
                return !!h && h.robot().state === 'ready' && Object.keys(h.robot().links || {}).length >= 2; }""", timeout=45000)
            got[name] = ok
        else:
            ok = soft_wait(page, f"""() => {{ const v = document.querySelector("[data-component='{name}'] video[data-t0]"); return !!v && v.readyState >= 2; }}""", timeout=30000)
            if ok:
                page.evaluate(f"""() => {{ const d = document.querySelector("[data-component='{name}'] data-dashboard"); d.clock.pause(); d.clock.seek(1.0); }}""")
                page.wait_for_timeout(1200)
                v = page.evaluate(f"""() => {{ const v = document.querySelector("[data-component='{name}'] video[data-t0]"); return [v.currentTime, Number(v.dataset.t0)]; }}""")
                ok = abs(v[0] - (1.0 - v[1])) <= 1 / 30 + 0.02
            got[name] = ok
    still("33-components")
    check(all(v is True for v in got.values()) and len(got) == len(COMPONENTS), f"/components/: each component mounted alone for its entity draws and plays ({got})")


# ---- the run page: an entity tree on the left, the selected level's standard dashboard on the right (Zach, PROJECT - Sim2Real, 2026-11-06:
# "if I click on any run I should be able to view the data for that run. On the left should be like an entity tree. so you can see basically
# the results at different levels. and then on the page what shows is the standard dashboard for that level with the data that was capture
# from the run"; "in these dashboards we are seeing like the metrics and diagonistics that are indepdent of the models"; type_cards/CONTRACT.md,
# "The run page: entity tree and the standard dashboard per level"); written before site/run_pages.py and site/ui_shared.py. The oracle is
# the contract's own: the served deployments.json for the tree, sel.compute([run]) for levels, the browser's coverage rule (coverage_cells)
# for coverage, run_gates.json ÷ gates.json's T1 row for each model's fidelity, domain.level for its level.
ENTITY_ASIDE = re.compile(r'<aside class="fcol s2r-aside" id="entities" aria-label="Entities" data-resizable="right"[^>]*>(.*?)</aside>', re.S)
TREEITEM = re.compile(r'<li role="treeitem"([^>]*)>')
PANE = re.compile(r'<section class="s2r-level"([^>]*)>')
LEVEL_VIEWS = ("bldc_motor", "foc_controller", "gearbox", "encoder")  # the parts whose captured data a level dashboard draws (views/levels/)


def attrs(text: str) -> dict:
    from html import unescape  # noqa: PLC0415
    return {k: unescape(v) for k, v in re.findall(r'([\w-]+)="([^"]*)"', text)}


def run_tree_of(nodes: list[dict], row: dict) -> list[dict]:
    """The contract's rule, from the served deployments.json: the run's deployment's nodes at the run's device (its station and its parts),
    every ancestor of them, and the cameras whose `sees` holds the run's station; depth first, siblings in deployments.json's order."""
    mine = [n for n in nodes if n["root"] == row["deployment"]]
    by_id = {n["id"]: n for n in mine}
    own = [n for n in mine if n.get("device") == row["device"]]
    station = next(n for n in own if n.get("structural") == "station")
    keep = set()
    for n in own:
        while n is not None and n["id"] not in keep:
            keep.add(n["id"])
            n = by_id.get(n.get("parent"))
    keep |= {n["id"] for n in mine if station["id"] in (n.get("sees") or [])}
    kids: dict = {}
    for n in mine:
        kids.setdefault(n.get("parent"), []).append(n)
    out: list[dict] = []

    def walk(parent):
        for n in kids.get(parent, []):
            if n["id"] in keep:
                out.append(n)
                walk(n["id"])
    walk(None)
    return out


def run_levels(tree: list[dict], result: dict) -> dict[str, str]:
    """Each node's level in this run: a typed node's worst model-independent diagnostic (domain.LEVEL_RANK; none is unknown), a structural
    node the worst under it, a camera unknown (no run is known to be its)."""
    from type_cards import domain as dm  # noqa: PLC0415

    rank = dm.LEVEL_RANK
    own = {}
    for n in result["nodes"]:
        rows = [d for d in n["diagnostics"] if not dm.metric(n["entity_type"], d["metric"]).model_dependent]
        own[n["node"]] = max((d["level"] for d in rows), key=rank.get, default="unknown")
    levels = {}
    for n in reversed(tree):  # children before their parents
        if n["id"] in own:
            levels[n["id"]] = own[n["id"]]
        elif n.get("entity_type") and not n.get("structural"):
            levels[n["id"]] = "unknown"
        else:
            under = [levels[c["id"]] for c in tree if c.get("parent") == n["id"]]
            levels[n["id"]] = max(under, key=rank.get, default="unknown")
    return levels


def run_page_checks(out: Path, data: Path) -> dict:
    """No browser, every run page: the entity tree in the left pane is the contract's tree for the run, each node with its icon, its level's
    dot, a one-line summary and a deep link; one level section per node, the run's station shown first; the run tags and the caveat in the
    header; the station's pinned numbers, coverage and models are the contract's."""
    from urllib.parse import quote  # noqa: PLC0415
    from type_cards import domain as dm  # noqa: PLC0415
    from type_cards import selection as sel  # noqa: PLC0415

    nodes = json.loads((out / "data" / "domain" / "deployments.json").read_text())["rows"]
    runs = json.loads((data / "runs.json").read_text())["rows"]
    tables = sel.load_tables(out / "data", DEP, nodes=[n for n in nodes if n["root"] == DEP])
    gates = json.loads((data / "gates.json").read_text())["rows"]
    t1 = {g["device"]: g["value"] for g in gates if g["gate"].split()[0] == "T1" and isinstance(g.get("value"), (int, float))}
    cells = json.loads((out / "data" / "domain" / "coverage_cells" / f"{DEP}.json").read_text())
    cells_of: dict = {}
    for c in cells["rows"]:
        cells_of.setdefault(c["run"], []).append(c)
    errors_of: dict = {}
    for g in tables.run_diagnostics:
        if g.get("diagnostic") == "stock.model_error" and isinstance(g.get("value"), (int, float)):
            errors_of.setdefault(g["run"], {})[sel.model_label(g.get("title", ""))] = g["value"]
    spec = dm.diagnostic("integrated_servo", "servo.twin_fidelity.dx")
    by_d, by_p = sel._index(tables.run_diagnostics), sel._index(tables.coverage_points)
    media_runs = (json.loads((out / "media" / "index.json").read_text()).get("runs") or {}) if (out / "media" / "index.json").is_file() else {}
    import dataclasses  # noqa: PLC0415
    bad = {k: [] for k in ("aside", "tree", "dots", "links", "panes", "tags", "caveat", "metrics", "coverage", "models")}
    for r in runs:
        html = (out / DEP / "runs" / r["run"] / "index.html").read_text()
        where = r["run"][:60]
        aside = ENTITY_ASIDE.search(html)
        main_at = html.find('<div class="mpane" id="pane">')
        if not aside or main_at < aside.end() or "<main class=\"panes\">" not in html:
            for bucket in bad.values():  # WHY every bucket: a page with no tree has none of the rest, never a vacuous pass
                bucket.append(where)
            continue
        tree = run_tree_of(nodes, r)
        station = next(n for n in tree if n.get("structural") == "station")
        items = [attrs(m.group(1)) for m in TREEITEM.finditer(aside.group(1))]
        if [i.get("data-entity") for i in items] != [n["id"] for n in tree] or [i.get("aria-level") for i in items] != [str(n["depth"] + 1) for n in tree]:
            bad["tree"].append(where)
        selected = [i.get("data-entity") for i in items if i.get("aria-selected") == "true"]
        if selected != [station["id"]]:
            bad["tree"].append(f"{where}: selected {selected}")
        result = sel.compute([r["run"]], dataclasses.replace(tables, runs=[r], run_diagnostics=by_d.get(r["run"], []), coverage_points=by_p.get(r["run"], [])))
        want = run_levels(tree, result)
        if {i.get("data-entity"): i.get("data-level") for i in items} != want:
            bad["dots"].append(where)
        body = aside.group(1)
        for n in tree:
            if f'href="?entity={quote(n["id"], safe="")}"' not in body:
                bad["links"].append(f"{where}: {n['id']}")
                break
        lis = re.split(r'<li role="treeitem"', body)[1:]
        if any(not re.search(r'class="s2r-dot s2r-dot-(ok|warning|error|unknown)"', li.split("<ul", 1)[0]) or "<svg" not in li.split("<ul", 1)[0]
               or not re.search(r'<span class="s2r-etree-line"[^>]*>[^<]{3,}', li.split("<ul", 1)[0]) for li in lis):
            bad["dots"].append(f"{where}: a node without its dot, icon or line")
        panes = [(attrs(m.group(1)), bool(re.search(r"\shidden(\s|$)", m.group(1)))) for m in PANE.finditer(html)]
        if sorted(p.get("data-entity") for p, _h in panes) != sorted(n["id"] for n in tree) or panes[0][0].get("data-entity") != station["id"] \
                or any(h != (p.get("data-entity") != station["id"]) for p, h in panes):
            bad["panes"].append(where)
        # each level drops in its own components and dashboards: a camera that filmed this run its clip (camera-clip, scoped to it), a
        # part its captured data (views/levels/<type>.base, scoped to the run's device); the station's are the Playback's (joint-3d,
        # joint-render)
        clip_camera = str(((media_runs.get(r["run"]) or {}).get("camera") or "")) if (media_runs.get(r["run"]) or {}).get("media") else ""
        for n in tree:
            at = html.find(f'<section class="s2r-level" data-entity="{n["id"]}"')
            part = html[at:html.find("</section>", at)] if at >= 0 else ""
            kind = n.get("entity_type") or ""
            # each level links its node's own page, over every run of it (the deployments lane's /deployments/<node id>/)
            if f'href="/deployments/{n["id"]}/"' not in part or not (out / "deployments" / n["id"] / "index.html").is_file():
                bad["panes"].append(f"{where}: {n['id']} does not link its page /deployments/{n['id']}/")
            if kind.endswith("camera"):
                mounted = re.search(r'data-component="camera-clip" data-src="([^"]+)"', part)
                serial = n["id"].rsplit("camera-", 1)[-1]
                if bool(mounted) != (serial == clip_camera) or (mounted and f"camera={serial}" not in unquote(mounted.group(1))):
                    bad["panes"].append(f"{where}: camera {serial} clip {bool(mounted)} vs {clip_camera}")
            elif kind in LEVEL_VIEWS:
                src_ = re.search(r'class="s2r-dash" data-src="(/views/levels/([a-z_]+)\.base\?[^"]+)"', part)
                if not src_ or src_.group(2) != kind or f"device={r['device']}" not in unquote(src_.group(1)).replace("+", " "):
                    bad["panes"].append(f"{where}: {n['id']} has no {kind} dashboard")
        tags = {k: v for k, v in re.findall(r'data-tag="(\w+)" data-value="([^"]*)"', html)}
        loop = {True: "true", False: "false", None: "unknown"}[r.get("closed_loop")]
        want_tags = {"excitation": r.get("excitation") or "unknown", "closed_loop": loop, "offline_scope": r.get("offline_scope") or "unknown",
                     "config": r.get("config_sha256") if r.get("config") == "full" else "not recorded"}
        if tags != want_tags:
            bad["tags"].append(f"{where}: {tags}")
        caveat = re.search(r'<p class="s2r-caveat"[^>]*>(.*?)</p>', html, re.S)
        if not caveat or "offline" not in caveat.group(1).lower() or (r.get("offline_scope") == "its own config" and "own config" not in caveat.group(1)):
            bad["caveat"].append(where)
        sec = html[html.find(f'<section class="s2r-level" data-entity="{station["id"]}"'):]
        sec = sec[:sec.find("</section>")]
        m = re.search(r'data-metric="servo.tracking_rms" data-value="([^"]*)"', sec)
        tracking = r.get("tracking_mrad")
        if not m or (isinstance(tracking, (int, float)) and math.isfinite(tracking) and abs(float(m.group(1) or "nan") - tracking) > 1e-9) \
                or (not isinstance(tracking, (int, float)) and m.group(1) != ""):
            bad["metrics"].append(where)
        c = re.search(r'data-coverage-pct="([^"]*)"', sec)
        reach = cells["reachable_cells"].get(r["device"])
        want_pct = sel.coverage_from_cells(cells_of.get(r["run"], []), [r["run"]], cells["reachable_cells"]).get(r["device"], 0.0) if reach else None
        if not c or (want_pct is None) != (c.group(1) == "") or (want_pct is not None and abs(float(c.group(1)) - want_pct) > 0.005):
            bad["coverage"].append(f"{where}: {c.group(1) if c else None} vs {want_pct}")
        models = [s for s in r.get("situations", []) if s not in ("real", "target")]
        rows_m = [attrs(x) for x in re.findall(r'<tr (data-model="[^>]*)>', sec)]
        got = {a_["data-model"]: a_ for a_ in rows_m}
        if set(got) != set(models):
            bad["models"].append(f"{where}: {sorted(got)} vs {models}")
        else:
            for name in models:
                err = (errors_of.get(r["run"]) or {}).get(name)
                fid = err / t1[r["device"]] if err is not None and t1.get(r["device"]) else None
                g = got[name]
                if (fid is None) != (g.get("data-fidelity") == "") or (fid is not None and abs(float(g["data-fidelity"]) - fid) > 1e-9) \
                        or g.get("data-level") != dm.level(spec, fid):
                    bad["models"].append(f"{where}: {name} {g.get('data-fidelity')} {g.get('data-level')} vs {fid} {dm.level(spec, fid)}")
                    break
    # the run page computes each run's selection over that run's own rows: the same result as over the deployment's whole tables
    sample = runs[::150]
    same = [sel.compute([r["run"]], tables) == sel.compute([r["run"]], dataclasses.replace(tables, runs=[r], run_diagnostics=by_d.get(r["run"], []),
                                                                                            coverage_points=by_p.get(r["run"], []))) for r in sample]
    check(all(same), f"a run's selection of one over its own rows is the one over the deployment's whole tables ({sum(same)} of {len(sample)} sampled runs)")
    n = len(runs)
    check(not bad["aside"], f"every run page is two panes, the entity tree on the left (aside 'Entities', resizable) and the run on the right "
                            f"({n - len(bad['aside'])} of {n}; {bad['aside'][:2]})")
    check(not bad["tree"], f"each run's tree is the contract's: its deployment, adapter, station and the station's parts, and the cameras that see the "
                           f"station, nested in order, the station selected ({n - len(bad['tree'])} of {n}; {bad['tree'][:2]})")
    check(not bad["dots"], f"each node shows its icon, its dot at its level in this run (sel.compute([run]): the worst model-independent diagnostic, "
                           f"rolled up the tree) and a one-line summary ({bad['dots'][:2]})")
    check(not bad["links"], f"each node deep-links its own dashboard (?entity=<node id>) ({bad['links'][:2]})")
    check(not bad["panes"], f"one level section per node, the station's first and shown, the rest hidden until picked; a camera's holds its clip of "
                            f"this run where it filmed it, a part's its captured data; each links its node's own page ({bad['panes'][:2]})")
    check(not bad["tags"], f"each run's tags are in its header: excitation, closed loop, offline scope and the config sha256 (or 'not recorded'), as "
                           f"runs.json holds them ({bad['tags'][:2]})")
    check(not bad["caveat"], f"each run says Zach's caveat in plain words: offline evaluation judges models, not tracking under changed feedback "
                             f"({bad['caveat'][:2]})")
    check(not bad["metrics"], f"each station's pinned tracking error is the run's own (runs.json tracking_mrad, empty where none) ({bad['metrics'][:2]})")
    check(not bad["coverage"], f"each station's coverage for this run is the browser rule's over coverage_cells (empty with a why where the station has "
                               f"no joint description) ({bad['coverage'][:2]})")
    check(not bad["models"], f"each run's models are their own section, one row per model: its error ÷ the station's T1 floor and that value's level "
                             f"(domain.level on servo.twin_fidelity.dx) ({bad['models'][:2]})")
    return {"nodes": nodes, "runs": runs}


LEVEL_JS = """() => { const sel = [...document.querySelectorAll('[role=tree] [role=treeitem][aria-selected=true]')].map((li) => li.dataset.entity);
  const shown = [...document.querySelectorAll('section.s2r-level')].filter((s) => s.getClientRects().length > 0).map((s) => s.dataset.entity);
  const tabs = document.querySelector('nav.tabs'); const a = document.querySelector('aside#entities').getBoundingClientRect();
  const pane = document.querySelector('.mpane').getBoundingClientRect();
  return { selected: sel, shown, tabs: !!tabs && tabs.getClientRects().length > 0, url: decodeURIComponent(location.search),
           aside: [a.left, a.right, a.width], pane: [pane.left, pane.right] }; }"""
ROWS_SHOWN_JS = """() => [...document.querySelectorAll('[role=tree] [role=treeitem]')].filter((li) => li.querySelector(':scope > .s2r-etree-row').getClientRects().length > 0)
  .map((li) => li.dataset.entity)"""


def run_page_browser_checks(page, base: str, data: Path, media: dict, served: dict, still) -> None:
    """In the browser: the tree sits left of the run, a click shows that level's dashboard (its captured data drawn by data-ui, its media
    component), the URL names it and Back restores the run's station, a deep link opens a level, the tree searches, collapses and expands, and
    its boundary drags and is remembered."""
    from urllib.parse import quote  # noqa: PLC0415

    nodes, runs = served["nodes"], served["runs"]
    t2 = next(r for r in runs if "t2~heldout_can12~runs~s18" in r["run"])
    tree = run_tree_of(nodes, t2)
    station = next(n for n in tree if n.get("structural") == "station")
    driver = next(n for n in tree if n.get("entity_type") == "foc_controller")
    url = f"{base}/{DEP}/runs/{t2['run']}/"
    page.goto(url)
    page.wait_for_load_state("load")
    page.wait_for_timeout(1200)
    s0 = page.evaluate(LEVEL_JS)
    check(s0["selected"] == [station["id"]] and s0["shown"] == [station["id"]] and s0["tabs"] and s0["aside"][1] <= s0["pane"][0] + 1 and s0["aside"][2] >= 180,
          f"a run opens on its station: the tree on the left (ends {s0['aside'][1]:.0f} px, the run starts {s0['pane'][0]:.0f} px), the station selected, its "
          f"dashboard and the Playback tabs shown ({s0['selected']}, {s0['shown']})")
    dots = page.evaluate("""() => [...document.querySelectorAll('[role=tree] .s2r-dot')].map((d) => { const r = d.getBoundingClientRect(); const cs = getComputedStyle(d);
        return [r.width, r.height, cs.borderTopWidth, cs.backgroundColor]; })""")
    check(len(dots) == len(tree) and all(w >= 6 and h >= 6 for w, h, _b, _bg in dots), f"every node's status dot is drawn ({len(dots)} of {len(tree)}: {dots[:2]})")
    still("50-run-tree-station")
    # a click on the driver: its dashboard, the URL names it, the Playback tabs (the station's) step aside
    page.locator(f"[role=tree] [role=treeitem][data-entity='{driver['id']}'] > .s2r-etree-row a").first.click()
    page.wait_for_timeout(600)
    s1 = page.evaluate(LEVEL_JS)
    name = "q-axis current i_q · the board"
    drawn = wait_view(page, name, "!!s.querySelector(':scope > data-views').model && s.querySelector(':scope > data-views').model.rows.length > 0", timeout=30000)
    rows = page.evaluate("""(name) => { const s = (%s)(name); const m = s && s.querySelector(':scope > data-views').model;
        return m ? m.rows.map((r) => [r.run, r.device, r.situation]) : null; }""" % VIEW_JS, name) or []
    check(s1["selected"] == [driver["id"]] and s1["shown"] == [driver["id"]] and not s1["tabs"] and f"entity={driver['id']}" in s1["url"],
          f"a click on the driver shows its level alone, and the URL names it ({s1['url'][:120]}; shown {s1['shown']}, tabs {s1['tabs']})")
    check(drawn and rows and all(r_[0] == t2["run"] and r_[1] == t2["device"] and r_[2] == "real" for r_ in rows),
          f"the driver's dashboard draws the board's own current from this run's samples, its device only ({len(rows)} rows)")
    still("51-run-tree-driver")
    page.go_back()
    page.wait_for_timeout(1200)
    s2 = page.evaluate(LEVEL_JS)
    check(s2["selected"] == [station["id"]] and s2["shown"] == [station["id"]] and s2["tabs"] and "entity=" not in s2["url"],
          f"Back gives the station and its Playback tabs back ({s2['selected']}, url {s2['url']!r})")
    # search, collapse, expand
    search = page.locator("[data-etree-search]").first
    search.fill("encoder")
    page.wait_for_timeout(400)
    found = page.evaluate(ROWS_SHOWN_JS)
    enc = next(n for n in tree if n.get("entity_type") == "encoder")
    chain = []
    n_ = enc
    while n_:
        chain.insert(0, n_["id"])
        n_ = next((x for x in tree if x["id"] == n_.get("parent")), None)
    check(found == chain, f"the tree's search shows the matches and their ancestors only ('encoder': {found})")
    search.fill("")
    page.wait_for_timeout(300)
    page.locator("[data-etree-collapse]").first.click()
    page.wait_for_timeout(300)
    collapsed = page.evaluate(ROWS_SHOWN_JS)
    page.locator("[data-etree-expand]").first.click()
    page.wait_for_timeout(300)
    expanded = page.evaluate(ROWS_SHOWN_JS)
    check(collapsed == [tree[0]["id"]] and expanded == [n["id"] for n in tree],
          f"Collapse all leaves the deployment, Expand all shows every node again ({collapsed}; {len(expanded)} of {len(tree)})")
    # the boundary drags and is remembered
    aside = page.locator("aside#entities")
    w0 = aside.evaluate("el => el.getBoundingClientRect().width")
    p0 = page.evaluate("document.querySelector('.mpane').getBoundingClientRect().left")
    box = aside.bounding_box()
    page.mouse.move(box["x"] + box["width"] - 1, box["y"] + 200)
    page.mouse.down()
    page.mouse.move(box["x"] + box["width"] + 119, box["y"] + 200, steps=8)
    page.mouse.up()
    w1 = aside.evaluate("el => el.getBoundingClientRect().width")
    p1 = page.evaluate("document.querySelector('.mpane').getBoundingClientRect().left")
    page.reload()
    page.wait_for_load_state("load")
    page.wait_for_timeout(1000)
    w2 = page.locator("aside#entities").evaluate("el => el.getBoundingClientRect().width")
    check(abs((w1 - w0) - 120) < 4 and abs((p1 - p0) - 120) < 4 and abs(w2 - w1) < 2,
          f"the tree's boundary drags 120 px wider, the run moving with it, and is remembered ({w0:.0f} -> {w1:.0f} px, run {p0:.0f} -> {p1:.0f}; after a reload {w2:.0f})")
    page.evaluate("localStorage.clear()")
    # deep links: the deployment (its render and every node of the run), a camera that filmed a run (its clip on its own clock)
    dep_node = tree[0]
    page.goto(f"{url}?entity={quote(dep_node['id'], safe='')}")
    page.wait_for_load_state("load")
    page.wait_for_timeout(1500)
    s3 = page.evaluate(LEVEL_JS)
    roll = page.evaluate(f"""async () => {{ const s = document.querySelector('section.s2r-level[data-entity="{dep_node['id']}"]'); const img = s && s.querySelector('img');
        if (img) {{ img.loading = 'eager'; try {{ await img.decode(); }} catch (e) {{}} }}
        return {{ ids: s ? [...s.querySelectorAll('tr[data-entity]')].map((t) => t.dataset.entity) : [], natural: img ? img.naturalWidth : 0 }}; }}""")
    check(s3["selected"] == [dep_node["id"]] and s3["shown"] == [dep_node["id"]] and roll["ids"] == [n["id"] for n in tree] and roll["natural"] >= MIN_RENDER[0],
          f"a deep link opens the deployment's level: its render and every entity of this run in one roll-up ({len(roll['ids'])} of {len(tree)}, render {roll['natural']} px)")
    still("53-run-tree-deployment")
    expected = {k: v for k, v in (media.get("camera_runs") or {}).items() if k not in set(media.get("refused") or [])}
    filmed = next((r for r in sorted(runs, key=lambda r: -r["duration_s"]) if r["run"] in expected and r.get("models")), None) or \
        next((r for r in runs if r["run"] in expected), None)
    if not filmed:
        check(False, "a filmed run to open a camera level on")
        return
    camera = next((n for n in run_tree_of(nodes, filmed) if (n.get("entity_type") or "").endswith("camera")
                   and n["id"].endswith(str((media.get("index") or {}).get("runs", {}).get(filmed["run"], {}).get("camera")))), None)
    page.goto(f"{base}/{DEP}/runs/{filmed['run']}/?entity={quote(camera['id'], safe='') if camera else ''}")
    page.wait_for_load_state("load")
    sel_v = f"section.s2r-level[data-entity='{camera['id'] if camera else ''}'] video[data-t0]"
    ok = soft_wait(page, f"() => {{ const v = document.querySelector(\"{sel_v}\"); return !!v && v.readyState >= 2; }}", timeout=30000)
    t = None
    if ok:
        t = page.evaluate(f"""() => {{ const d = document.querySelector("section.s2r-level[data-entity='{camera['id']}'] data-dashboard"); const c = d.clock;
            c.pause(); const t = Math.round((c.start + 0.4 * (c.end - c.start)) * 1000) / 1000; c.seek(t); return t; }}""")
        page.wait_for_timeout(1500)
        v = page.evaluate(f"""() => {{ const v = document.querySelector("{sel_v}"); return [v.currentTime, Number(v.dataset.t0)]; }}""")
        ok = abs(v[0] - (t - v[1])) <= 1 / 30 + 0.02
    s4 = page.evaluate(LEVEL_JS)
    check(bool(camera) and ok and s4["shown"] == [camera["id"]],
          f"a deep link opens a camera's level on a filmed run: its clip (the camera-clip component, scoped to it) loads and follows its own clock "
          f"({filmed['run'][:50]}, {camera['id'] if camera else None}, seek {t})")
    still("52-run-tree-camera")
    # the right pane scrolls on its own: a dashboard's rail splitter scrolls and clips with it, never drawn over the trail above the pane
    page.goto(f"{base}/{DEP}/runs/{filmed['run']}/")
    page.wait_for_load_state("load")
    soft_wait(page, "() => document.querySelectorAll('#pane .dv-splitter').length > 0", timeout=20000)
    page.evaluate("document.getElementById('pane').scrollTop = 1400")
    page.wait_for_timeout(1200)
    over = page.evaluate("""() => { const trail = document.querySelector('.trail').getBoundingClientRect(); const y = (trail.top + trail.bottom) / 2;
        return [...document.querySelectorAll('.dv-splitter')].filter((s) => !s.hidden && !s.closest('aside')).map((s) => {
          const r = s.getBoundingClientRect(); const hit = document.elementFromPoint(r.left + r.width / 2, y);
          return { left: Math.round(r.left), over: !!hit && (hit === s || s.contains(hit)) }; }); }""")
    check(bool(over) and not any(x["over"] for x in over),
          f"with the run's pane scrolled, no dashboard splitter shows over the trail ({over})")
    # a phone: the deep-linked levels have no sideways scroll
    page.set_viewport_size({"width": 390, "height": 844})
    for u in (f"{url}?entity={quote(driver['id'], safe='')}", f"{base}/{DEP}/runs/{filmed['run']}/?entity={quote(camera['id'], safe='') if camera else ''}"):
        page.goto(u)
        page.wait_for_load_state("load")
        page.wait_for_timeout(1500)
        ok390, detail = no_sideways_scroll(page)
        check(ok390, f"at 390 px a deep-linked level has no sideways scroll ({u.split('?', 1)[1][:80]}: {detail})")
    page.set_viewport_size({"width": 1280, "height": 900})


# ---- the deployments index and every deployment's page (2026-11-07, Domain model v3; written before site/deployments_pages.py) ---------
# Zach (PROJECT - Sim2Real, 2026-11-06): "Ok I like organizing this around Deployments. The orcale examples are also deployments its just
# they are 'Virtual' ... Each sub componet of the deployment could basically be its own deployment (in fact it almost is) ... the first
# level of filtering I think is for the type of dpeloyment... deployments tagged with orcale example. Or perhaps only deployments that use
# a camera". The contract: type_cards/CONTRACT.md, "Domain model v3" (deployments and their trees; metrics, diagnostics and coverage over
# selected runs, sel.compute). The ruler reads the contract's projection and the app's runs.json; every number a page prints is
# sel.compute's over the runs this file finds under the node by itself (and, for a station, the build's own preset of it).
CARDS_JS = """() => { const v = document.getElementById('deployments-views'); if (!v || !v.model) return null;
  const cards = [...v.querySelectorAll('article.dv-cards-card')].filter((c) => c.getClientRects().length > 0);
  return { matched: v.model.matched ?? (v.model.rows ? v.model.rows.length : null),
           cards: cards.map((c) => { const img = c.querySelector('img'); const r = c.getBoundingClientRect();
             return { id: c.dataset.id, title: ((c.querySelector('.dv-cards-title') || {}).textContent || '').trim(), src: img ? new URL(img.getAttribute('src'), location.href).pathname : null,
                      loaded: !!img && img.complete && img.naturalWidth > 0, box: [r.left, r.right, r.top, r.bottom] }; }) }; }"""
# the runs table a deployment page mounts (#runs): the rows its data-views holds after the page's own scope
NODE_RUNS_JS = """() => { const e = [...document.querySelectorAll('#runs data-dashboard data-views')].find((x) => x.getClientRects().length > 0);
  return e && e.model ? (e.model.matched ?? (e.model.rows ? e.model.rows.length : null)) : null; }"""


def start_tags(text: str, tag: str, must: str = "") -> list[dict]:
    """Every <tag …> start tag's attributes, unescaped, in document order (those carrying attribute `must`, when given)."""
    import html as html_lib  # noqa: PLC0415

    out = []
    for m in re.finditer(rf"<{tag}\b([^>]*)>", text):
        attrs = {k: html_lib.unescape(v) for k, v in re.findall(r'([\w:-]+)="([^"]*)"', m.group(1))}
        if not must or must in attrs:
            out.append(attrs)
    return out


def section_of(text: str, section_id: str) -> str:
    """One <section id=…>'s HTML (the page's sections do not nest)."""
    m = re.search(rf'<section\b[^>]*\bid="{re.escape(section_id)}"[^>]*>.*?</section>', text, re.S)
    return m.group(0) if m else ""


def node_url(node_id: str) -> str:
    return f"/deployments/{node_id}/"


def subtree_ids(nodes: list[dict], node_id: str) -> list[str]:
    """The node and every node under it: the test's own walk over `parent` (not type_cards.instances.subtree)."""
    kids: dict = {}
    for n in nodes:
        kids.setdefault(n["parent"], []).append(n["id"])
    out, todo = [], [node_id]
    while todo:
        out.append(todo.pop(0))
        todo[0:0] = kids.get(out[-1], [])
    return out


def runs_under(nodes: list[dict], node: dict, rows: list[dict]) -> list[str] | None:
    """The contract's runs of a node (the runs whose device is under it), as sorted ids: a virtual node keeps none (sysid persists no run);
    a physical node with no device under it (a camera) does not know its runs (None)."""
    if node["kind"] == "virtual":
        return []
    by_id = {n["id"]: n for n in nodes}
    devices = {by_id[i]["device"] for i in subtree_ids(nodes, node["id"]) if by_id[i].get("device")}
    return sorted(r["run"] for r in rows if r["device"] in devices) if devices else None


def fitted_models(doc: dict) -> dict[str, tuple[tuple[str, ...], str]]:
    """{v3 type: (its model ids, basis)} an oracle example used, from its committed result: on its first card ladder the selection rule's
    pick where sysid ran one (selected_rung, "selected"), else each ladder's highest rung with an identified parameter ("fitted")."""
    from type_cards import domain as dm  # noqa: PLC0415

    out = {}
    for i, lad in enumerate(doc.get("card_ladders", [])):
        keys = [r["key"] for r in lad["rungs"] if r.get("identified")]
        if i == 0 and doc.get("selected_rung"):
            key, basis = doc["selected_rung"], "selected"
        elif keys:
            key, basis = keys[-1], "fitted"
        else:
            continue
        out[dm.CARD_TYPE[lad["card"]]] = (tuple(dm.legacy_models(lad["card"], key)), basis)
    return out


def headline(metrics: list[dict]) -> dict | None:
    """Of one metric's entries (one per model for a fidelity metric), the one a page shows first: the model that replayed the most of the
    runs, then by its name; None when no entry has a value."""
    valued = [m for m in metrics if m["value"] is not None]
    return sorted(valued, key=lambda m: (-m["n"], m["model"] or ""))[0] if valued else None


def deployments_data_checks(out: Path, data: Path) -> dict:
    """No browser: the index (a left filter bar over data-ui cards of the contract's deployments, each with its render) and one page per
    node of every deployment's tree (its tree, its sub-deployments, its runs, the models per entity type, its pinned metrics and its
    coverage over all of its runs). Returns what the browser checks click."""
    if str(REPO) not in sys.path:
        sys.path.append(str(REPO))  # appended, as types_checks does: the repo's site/ folder never shadows the stdlib's `site`
    sys.path.insert(0, str(REPO / "vendor" / "data-ui" / "dist" / "python"))
    import data_ui_base  # noqa: PLC0415
    from type_cards import domain as dm  # noqa: PLC0415
    from type_cards import selection as sel  # noqa: PLC0415

    domain = out / "data" / "domain" / "deployments.json"
    nodes = json.loads(domain.read_text())["rows"]
    by_id = {n["id"]: n for n in nodes}
    roots = [n for n in nodes if n["parent"] is None]
    media_index = out / "media" / "index.json"
    scenes = {s["id"]: s for s in json.loads(media_index.read_text()).get("scenes", [])} if media_index.is_file() else {}

    # 1. the index: the two panes' left column is the filter bar (data-ui's rail), the results a data-ui cards view
    path = out / "deployments" / "all" / "index.html"  # moved 2026-11-17: /deployments/ is the workbench (test_deployments_workbench.py)
    html = path.read_text() if path.is_file() else ""
    aside = re.search(r'<aside class="fcol" id="filter"[^>]*>(.*?)</aside>', html, re.S)
    check(bool(aside) and '<data-facets for="deployments-views"' in aside.group(1) and '<data-views id="deployments-views" src="/views/deployments.base"' in html,
          "/deployments/ is two panes: the filter bar (data-ui's rail) in the left column, the deployments a data-ui view beside it")
    base_path = out / "views" / "deployments.base"
    base = data_ui_base.loads(base_path.read_text()) if base_path.is_file() else {}
    facets = [f if isinstance(f, str) else f.get("property") for f in base.get("facets") or []]
    first = (base.get("views") or [{}])[0]
    check({"kind", "tags"} <= set(facets) and first.get("type") == "cards" and first.get("image") == "image"
          and (first.get("open") or {}).get("mode") == "link" and (first.get("open") or {}).get("url") == "url",
          f"/views/deployments.base: its rail filters by kind and tags, its first view is cards with the render on top, a card opens its page "
          f"(facets {facets}; first view {first.get('type')}, image {first.get('image')}, open {first.get('open')})")
    cards_path = out / str(base.get("data") or "/data/deployment-cards.json").lstrip("/")
    rows = json.loads(cards_path.read_text())["rows"] if cards_path.is_file() else []
    want = [(n["id"], n["title"], n["kind"], list(n["tags"]), node_url(n["id"]), "/media/" + scenes[n["id"]]["src"] if n["id"] in scenes else None) for n in roots]
    got = [(r.get("id"), r.get("title"), r.get("kind"), list(r.get("tags") or []), r.get("url"), r.get("image")) for r in rows]
    # WHY 8 (2026-11-07, the v3 audit's finding 5): the six oracle examples, the noise ladder's scenario (ur5e_backlash) and the rack
    check(got == want and len(roots) == 8 and {n["kind"] for n in roots} == {"virtual", "physical"},
          f"the index's cards are the contract's deployments (parent null) in its order, each with its kind, tags, page and render "
          f"({len(rows)} of {len(roots)}; differ {[g for g, w in zip(got, want) if g != w][:2] or (got[len(want):] if len(got) > len(want) else want[len(got):])[:2]})")
    fallback = [a.get("data-deployment") for a in start_tags(html, "li", "data-deployment")]
    check(fallback == [n["id"] for n in roots], f"without JavaScript the index reads the same cards, server-drawn inside the view ({fallback})")

    # 2. one page per node of every deployment's tree
    runs = json.loads((data / "runs.json").read_text())["rows"]
    results = oracle_results()
    tables = sel.load_tables(out / "data", DEP, nodes=[n for n in nodes if n["root"] == DEP])
    presets = json.loads((out / "data" / "domain" / "selections" / f"{DEP}.json").read_text())["presets"]
    computed: dict = {}
    bad: dict[str, list] = {k: [] for k in ("page", "tree", "sub", "runs", "table", "metrics", "coverage", "preset", "models")}
    for n in nodes:
        page_path = out / "deployments" / n["id"] / "index.html"
        if not page_path.is_file():
            for key in bad:  # WHY every check: a page that is not there passes none of them (never vacuously)
                bad[key].append(f"{n['id']}: no page")
            continue
        text = page_path.read_text()
        article = start_tags(text, "article", "data-node")
        h1 = re.search(r"<h1[^>]*>(.*?)</h1>", text, re.S)
        if not article or article[0]["data-node"] != n["id"] or article[0].get("data-kind") != n["kind"] or not h1 or n["title"] not in html_text(h1.group(1)):
            bad["page"].append(f"{n['id']}: article {article[:1]}, h1 {h1.group(1)[:60] if h1 else None!r}")
        # its tree: every node of its deployment's tree once, each opening its own page, this one current
        tree = re.search(r'<nav class="s2r-etree"[^>]*>(.*?)</nav>', text, re.S)
        links = start_tags(tree.group(1), "a", "data-node") if tree else []
        same_tree = sorted(x["id"] for x in nodes if x["root"] == n["root"])
        if (sorted(a["data-node"] for a in links) != same_tree or any(a.get("href") != node_url(a["data-node"]) for a in links)
                or [a["data-node"] for a in links if a.get("aria-current") == "page"] != [n["id"]]):
            bad["tree"].append(n["id"])
        # its sub-deployments: its children in the contract's order, each opening its page
        kids = [(x["id"], node_url(x["id"])) for x in nodes if x["parent"] == n["id"]]
        shown = [(a["data-node"], a.get("href")) for a in start_tags(section_of(text, "sub-deployments"), "a", "data-node")]
        if shown != kids:
            bad["sub"].append(f"{n['id']}: {shown[:2]} vs {kids[:2]}")
        # its runs: the count under it (unknown for a camera, none kept for a virtual node), and a table scoped to exactly those runs
        ids = runs_under(nodes, n, runs)
        sec = start_tags(section_of(text, "runs"), "section", "data-runs")
        if not sec or sec[0]["data-runs"] != ("" if ids is None else str(len(ids))):
            bad["runs"].append(f"{n['id']}: {sec[0].get('data-runs') if sec else None} vs {None if ids is None else len(ids)}")
        if ids:
            from urllib.parse import parse_qs, urlparse  # noqa: PLC0415

            dash = start_tags(section_of(text, "runs"), "div", "data-src")
            q = parse_qs(urlparse(dash[0]["data-src"]).query) if dash else {}
            scope, value = (q.get("scope") or [""])[0], (q.get("node") or [""])[0]
            kept = sorted(r["run"] for r in runs if scope and str(r.get(scope)) == value)
            if not dash or not dash[0]["data-src"].startswith("/views/deployment-node-runs.base?") or q.get("deployment") != [n["root"]] or kept != ids:
                bad["table"].append(f"{n['id']}: {dash[0].get('data-src') if dash else None} keeps {len(kept)} of {len(ids)}")
            # its pinned metrics and coverage over all of its runs: sel.compute's, for every typed entity under it
            key = tuple(ids)
            if key not in computed:
                computed[key] = sel.compute(ids, tables)
            result = computed[key]
            mine = set(subtree_ids(nodes, n["id"]))
            entries = [e for e in result["nodes"] if e["node"] in mine]
            metrics_html = section_of(text, "metrics")
            cells = {(a.get("data-entity"), a.get("data-metric")): a for a in start_tags(metrics_html, "td", "data-metric")}
            quiet = " ".join(a.get("data-types", "") for a in start_tags(metrics_html, "p", "data-types")).split()
            for tid in sorted({e["entity_type"] for e in entries}):
                ents = [e for e in entries if e["entity_type"] == tid]
                pinned = [m.id for m in dm.pinned(tid)]
                if not any(m["value"] is not None for e in ents for m in e["metrics"] if m["metric"] in pinned):
                    if tid not in quiet:
                        bad["metrics"].append(f"{n['id']}: {tid} has no pinned value and is not named so")
                    continue
                for e in ents:
                    for mid in pinned:
                        head = headline([m for m in e["metrics"] if m["metric"] == mid])
                        cell = cells.get((e["node"], mid))
                        if cell is None:
                            bad["metrics"].append(f"{n['id']}: no cell {e['node']} {mid}")
                        elif head is None and cell.get("data-value") != "":
                            bad["metrics"].append(f"{n['id']}: {e['node']} {mid} shows {cell.get('data-value')} with no value")
                        elif head is not None and (not cell.get("data-value") or abs(float(cell["data-value"]) - head["value"]) > 1e-9 * max(1.0, abs(head["value"]))
                                                   or cell.get("data-model", "") != (head["model"] or "") or cell.get("data-n") != str(head["n"])):
                            bad["metrics"].append(f"{n['id']}: {e['node']} {mid} {cell.get('data-value')}/{cell.get('data-model')}/{cell.get('data-n')} vs "
                                                  f"{head['value']}/{head['model']}/{head['n']}")
            covs = {a.get("data-entity"): a for a in start_tags(section_of(text, "coverage"), "div", "data-coverage")}
            for e in entries:
                if not dm.TYPES[e["entity_type"]].coverage.from_runs:
                    continue
                c, a = e["coverage"], covs.get(e["node"])
                said = lambda v: "" if v is None else str(v)  # noqa: E731  (unknown stays unknown: an empty value, and the page says why)
                if (a is None or a.get("data-coverage") != said(c["pct"]) or a.get("data-visited") != said(c["visited"]) or a.get("data-reachable") != said(c["reachable"])
                        or (c["pct"] is None and (c.get("why") or "?") not in html_text(section_of(text, "coverage")))):
                    bad["coverage"].append(f"{n['id']}: {e['node']} {a and a.get('data-coverage')} vs {c['pct']}")
            if n.get("structural") == "station":  # two paths, one number: the build's own preset of the station
                pre = next((x for x in (presets.get(f"station: {n['device']}") or {}).get("nodes", []) if x["node"] == n["id"]), None)
                me = next(x for x in result["nodes"] if x["node"] == n["id"])
                if pre is None or pre["coverage"]["pct"] != me["coverage"]["pct"] or [m["value"] for m in pre["metrics"]] != [m["value"] for m in me["metrics"]]:
                    bad["preset"].append(n["id"])
        # the models, per entity type: the type's current model, and the ones used here (an oracle's fit, the models that replayed the runs)
        here = {by_id[i]["entity_type"] for i in subtree_ids(nodes, n["id"]) if by_id[i]["entity_type"]}
        fits = fitted_models(results.get(n["root"], {})) if n["kind"] == "virtual" else {}
        want_types = here | (set(fits) if n["parent"] is None else set())
        rows_m = {a["data-type"]: a for a in start_tags(section_of(text, "models"), "tr", "data-type")}
        replayed = {}
        if n["kind"] == "physical" and ids:
            for e in computed[tuple(ids)]["nodes"]:
                if e["node"] in set(subtree_ids(nodes, n["id"])):
                    replayed.setdefault(e["entity_type"], set()).update(m["model"] for m in e["metrics"] if m["family"] == "fidelity" and m["model"] and m["value"] is not None)
        for tid in want_types | set(rows_m):
            a = rows_m.get(tid)
            used, basis = fits.get(tid, ((), ""))
            if (a is None or tid not in want_types or a.get("data-current") != " ".join(m.id for m in dm.current_models(tid))
                    or a.get("data-used", "") != " ".join(used) or a.get("data-basis", "") != basis
                    or sorted(x for x in a.get("data-replayed", "").split("|") if x) != sorted(replayed.get(tid, ()))):
                bad["models"].append(f"{n['id']}: {tid} {a and {k: v for k, v in a.items() if k.startswith('data-')}}")
    words = {"page": "a page with its title and kind", "tree": "its deployment's whole tree, every node opening its page, itself current",
             "sub": "its sub-deployments, each opening its page", "runs": "its runs counted under it (unknown for a camera, none kept for a virtual node)",
             "table": "a runs table scoped to exactly those runs", "metrics": "its pinned metrics over all of its runs, sel.compute's",
             "coverage": "its coverage over all of its runs, sel.compute's", "preset": "a station's numbers equal to the build's own preset of it",
             "models": "per entity type its current model and the ones used here (the oracle's fit, the models that replayed its runs)"}
    for key, what in words.items():
        check(not bad[key], f"every deployment node ({len(nodes)}) has {what} ({len(bad[key])} wrong: {bad[key][:3]})")
    # a station's link in 3D: the media lane's joint-3d component (site/components.py), mounted for the newest run a model replayed
    # (else its newest run with link poses), its entity and its link model in the mount's query
    if media_index.is_file():
        from urllib.parse import parse_qs, urlparse  # noqa: PLC0415

        index = json.loads(media_index.read_text())
        models_of = {(s["deployment"], s["station"]): "/media/" + s["glb"] for s in index.get("stations", []) if s.get("glb")}
        wrong = []
        for n in nodes:
            if n["kind"] != "physical" or n.get("structural") != "station":
                continue
            page_path = out / "deployments" / n["id"] / "index.html"
            text = page_path.read_text() if page_path.is_file() else ""
            mine = sorted((r for r in runs if r["device"] == n["device"] and (index.get("runs", {}).get(r["run"]) or {}).get("links")),
                          key=lambda r: r["started"], reverse=True)
            want_run = next((r for r in mine if r.get("models")), mine[0] if mine else None)
            mounts = [a for a in start_tags(section_of(text, "link-3d"), "div", "data-component") if a["data-component"] == "joint-3d"]
            q = parse_qs(urlparse(mounts[0]["data-src"]).query) if mounts else {}
            key = station_key_of(n["device"])
            if not (want_run and mounts and mounts[0]["data-src"].startswith("/views/components/joint-3d.base?") and q.get("run") == [want_run["run"]]
                    and q.get("device") == [n["device"]] and q.get("station") == [key] and q.get("deployment") == [n["root"]]
                    and q.get("glb") == [models_of.get((n["root"], key))]):
                wrong.append(f"{n['id']}: {mounts[0].get('data-src', '')[:120] if mounts else 'no mount'} vs {want_run['run'] if want_run else None}")
        check(not wrong, f"every station's page shows its link in 3D, the media lane's joint-3d component on its newest replayed run ({wrong[:2]})")
    # the v3 audit (2026-11-07, finding 5): the noise ladder's scenario is a virtual deployment of its own: tagged so, with no oracle example
    # page (sysid keeps it off the landing page), every page of its tree linking its values on Parameters and its routine on Routines
    scen = [n for n in roots if "noise-ladder scenario" in n["tags"]]
    swrong = []
    for s in scen:
        for x in (y for y in nodes if y["root"] == s["id"]):
            page_path = out / "deployments" / x["id"] / "index.html"
            text = page_path.read_text() if page_path.is_file() else ""
            hrefs = set(re.findall(r'href="([^"]+)"', text))
            if not text or f"/parameters/?deployment={s['id']}" not in {h.replace("&amp;", "&") for h in hrefs} or "/routines/" not in hrefs \
                    or any(h.startswith(f"/sysid/{s['id']}") for h in hrefs) or "noise-ladder scenario" not in html_text(text):
                swrong.append(x["id"])
    check([s["id"] for s in scen] == ["ur5e_backlash"] and all(s["kind"] == "virtual" and "oracle example" not in s["tags"] for s in scen) and not swrong,
          f"the noise ladder's scenario is a virtual deployment: every page of its tree says so and links its values on Parameters and its routine on "
          f"Routines, never an oracle example page ({[s['id'] for s in scen]}; wrong {swrong[:3]})")
    # and no page of the site links a page the site did not build (an internal href, its query and fragment aside)
    from urllib.parse import unquote as _unquote  # noqa: PLC0415

    dead, n_links, n_pages = {}, 0, 0
    for page_path in out.rglob("index.html"):
        if "media" in page_path.relative_to(out).parts:
            continue
        n_pages += 1
        for h in re.findall(r'href="(/[^"#?]*)', page_path.read_text()):
            n_links += 1
            f = out / _unquote(h).lstrip("/")
            if not ((f / "index.html").is_file() if h.endswith("/") else (f.is_file() or (f / "index.html").is_file())):
                dead.setdefault(h, str(page_path.relative_to(out)))
    check(n_pages > 100 and not dead, f"no page links a page the site did not build ({n_links:,} internal links on {n_pages:,} pages; dead {list(dead.items())[:3]})")
    rack = (out / DEP / "index.html").read_text()
    oracle_pages = [x for x in ORACLE_EXAMPLES if f'href="{node_url(x)}"' not in (out / "sysid" / x / "index.html").read_text()]
    check(f'href="{node_url(DEP)}"' in rack and not oracle_pages,
          f"the rack's record page and every oracle example's page link their deployment page (examples without: {oracle_pages})")
    adapter = next(n for n in nodes if n["root"] == DEP and n.get("structural") == "adapter" and any(
        by_id[c].get("device") == "CAN 11" for c in subtree_ids(nodes, n["id"])))
    return {"roots": roots, "nodes": nodes, "scenes": scenes, "adapter": adapter["id"],
            "can11": next(n["id"] for n in nodes if n["root"] == DEP and n.get("structural") == "station" and n.get("device") == "CAN 11"),
            "runs_under": {n["id"]: runs_under(nodes, n, runs) for n in nodes if n["root"] == DEP}}


def html_text(fragment: str) -> str:
    import html as html_lib  # noqa: PLC0415

    return html_lib.unescape(re.sub(r"<[^>]+>", "", fragment)).strip()


def drag_right_edge(page, selector: str, dx: int) -> tuple[float, float]:
    """Drag a resizable panel's right edge by dx px (its data-ui handle sits on that edge); its width before and after, measured."""
    box = page.locator(selector).first.bounding_box()
    w0 = box["width"]
    page.mouse.move(box["x"] + box["width"] - 1, box["y"] + 60)
    page.mouse.down()
    page.mouse.move(box["x"] + box["width"] - 1 + dx, box["y"] + 60, steps=8)
    page.mouse.up()
    page.wait_for_timeout(300)
    return w0, page.locator(selector).first.evaluate("el => el.getBoundingClientRect().width")


def deployments_browser_checks(page, base: str, layout: dict, still) -> None:
    """In the browser, at 1280 then 390 px: the index's filter bar left of the cards, each card's render loaded, the rail narrowing by kind
    and tags (and a reload keeping it), the bar dragged wider and remembered, a card opening its page; a physical and a virtual deployment's
    page with its tree on the left, its sub-deployments opening theirs, its runs table holding exactly its runs, a coverage bar as long as
    its number."""
    roots = layout["roots"]
    scenes = layout["scenes"]
    page.set_viewport_size({"width": 1280, "height": 900})
    page.goto(f"{base}/deployments/all/")
    page.wait_for_load_state("load")
    soft_wait(page, "() => { const v = document.getElementById('deployments-views'); return !!v && !!v.model && v.querySelectorAll('article.dv-cards-card').length > 0; }")
    soft_wait(page, "() => [...document.querySelectorAll('#deployments-views article.dv-cards-card img')].every((i) => i.complete && i.naturalWidth > 0)", timeout=15000)
    # WHY a wait (w2c, 2026-11-07): on a cold first load the rail draws its facet headings after the cards (measured: none when the cards drew,
    # Kind and Tags 1.5 s later), and the check below measures them; it failed 2 of 5 full runs on that race. Its assertion is unchanged.
    soft_wait(page, "() => { const f = document.querySelector('aside#filter data-facets'); return !!f && [...f.querySelectorAll('h3, h4, legend, summary, .df-h')]"
                    ".some((h) => h.textContent.trim().startsWith('Tags')); }", timeout=15000)
    c0 = page.evaluate(CARDS_JS) or {}
    want_src = {n["id"]: "/media/" + scenes[n["id"]]["src"] for n in roots if n["id"] in scenes}
    cards = c0.get("cards") or []
    check(c0.get("matched") == len(roots) and sorted(c["id"] for c in cards) == sorted(n["id"] for n in roots) and len(want_src) == len(roots)
          and all(c["loaded"] and c["src"] == want_src.get(c["id"]) for c in cards),
          f"/deployments/ draws one card per deployment ({len(cards)} of {len(roots)}), each with its MuJoCo render loaded "
          f"({[(c['id'], c['loaded']) for c in cards if not c['loaded'] or c['src'] != want_src.get(c['id'])][:3]} not)")
    side = page.evaluate("""() => { const a = document.querySelector('aside#filter'); const f = a && a.querySelector('data-facets');
        const card = document.querySelector('#deployments-views article.dv-cards-card'); if (!f || !card) return null;
        const ar = a.getBoundingClientRect(), fr = f.getBoundingClientRect(), cr = card.getBoundingClientRect();
        return { aside: [ar.left, ar.right], facets: [fr.width, fr.height], card: [cr.left, cr.right],
                 heads: [...f.querySelectorAll('h3, h4, legend, summary, .df-h')].map((h) => h.textContent.trim()) }; }""") or {}
    check(bool(side) and side["aside"][1] <= side["card"][0] + 1 and side["facets"][0] > 100 and side["facets"][1] > 60
          and any(h.startswith("Kind") for h in side["heads"]) and any(h.startswith("Tags") for h in side["heads"]),
          f"the filter bar sits left of the cards, by kind and by tags (bar ends {side.get('aside', [0, 0])[1]:.0f} px, cards start "
          f"{side.get('card', [0, 0])[0]:.0f} px; {side.get('heads')})")
    still("40-deployments-index")

    def pick(word: str) -> None:
        page.locator("aside data-facets label", has_text=re.compile(rf"^\s*{re.escape(word)}")).first.click()

    def shown(n: int) -> list[str]:
        soft_wait(page, f"() => {{ const v = document.getElementById('deployments-views'); return !!v && !!v.model && (v.model.matched ?? v.model.rows.length) === {n}"
                        f" && v.querySelectorAll('article.dv-cards-card').length === {n}; }}", timeout=15000)
        page.wait_for_timeout(400)
        return sorted(c["id"] for c in (page.evaluate(CARDS_JS) or {}).get("cards", []))

    virtual = sorted(n["id"] for n in roots if n["kind"] == "virtual")
    pick("virtual")
    got = shown(len(virtual))
    check(got == virtual and len(virtual) == 7, f"Kind · virtual keeps the {len(virtual)} virtual deployments, the six oracle examples and the noise ladder's scenario ({got})")
    camera = sorted(n["id"] for n in roots if n["kind"] == "virtual" and "uses camera" in n["tags"])
    pick("uses camera")
    got = shown(len(camera))
    still("41-deployments-filtered")
    check(got == camera and camera, f"Tags · uses camera with Kind · virtual keeps the virtual deployments that use a camera ({got} vs {camera})")
    page.reload()
    page.wait_for_load_state("load")
    got = shown(len(camera))
    check(got == camera, f"a reload keeps the picks, read back from the URL ({unquote(page.url).split('?', 1)[-1][:80]}: {got})")
    page.goto(f"{base}/deployments/all/?kind=physical")
    page.wait_for_load_state("load")
    physical = sorted(n["id"] for n in roots if n["kind"] == "physical")
    got = shown(len(physical))
    check(got == physical == [DEP], f"a link to ?kind=physical opens on the physical deployments ({got})")
    page.evaluate("localStorage.clear()")
    page.goto(f"{base}/deployments/all/")
    page.wait_for_load_state("load")
    shown(len(roots))
    w0, w1 = drag_right_edge(page, "aside#filter", 120)
    page.reload()
    page.wait_for_load_state("load")
    page.wait_for_timeout(800)
    w2 = page.locator("aside#filter").evaluate("el => el.getBoundingClientRect().width")
    check(abs((w1 - w0) - 120) < 4 and abs(w2 - w1) < 2, f"the filter bar drags 120 px wider and keeps its width on reload ({w0:.0f} -> {w1:.0f} -> {w2:.0f} px)")
    page.evaluate("localStorage.clear()")
    page.goto(f"{base}/deployments/all/")
    page.wait_for_load_state("load")
    shown(len(roots))
    page.locator(f"#deployments-views article.dv-cards-card[data-id='{DEP}']").first.click()
    try:
        page.wait_for_url(re.compile(re.escape(node_url(DEP)) + "$"), timeout=15000)
    except Exception:  # noqa: BLE001  (the check says where it went)
        pass
    check(page.url.endswith(node_url(DEP)), f"a card opens its deployment's page ({page.url})")

    # a physical deployment: its tree on the left, its sub-deployments, its runs table holding all of its runs
    page.wait_for_load_state("load")
    tree_js = """() => { const nav = document.querySelector('nav.s2r-etree'); const art = document.querySelector('article.s2r-dep'); if (!nav || !art) return null;
        const n = nav.getBoundingClientRect(), a = art.getBoundingClientRect();
        return { nav: [n.left, n.right, n.width], art: [a.left, a.right], current: [...nav.querySelectorAll('a[aria-current=page]')].map((x) => x.dataset.node),
                 shown: [...nav.querySelectorAll('a[data-node]')].filter((x) => x.getClientRects().length > 0).map((x) => x.dataset.node),
                 subs: [...art.querySelectorAll('#sub-deployments a[data-node]')].filter((x) => x.getClientRects().length > 0).map((x) => x.dataset.node) }; }"""
    t = page.evaluate(tree_js) or {}
    kids = [n["id"] for n in layout["nodes"] if n["parent"] == DEP]
    check(bool(t) and t["nav"][1] <= t["art"][0] + 1 and t["nav"][2] > 150 and t["current"] == [DEP] and set(kids) <= set(t["shown"]) and t["subs"] == kids,
          f"the rack's page: its tree on the left (ends {t.get('nav', [0, 0])[1]:.0f} px, the page starts {t.get('art', [0])[0]:.0f} px), itself current, its "
          f"{len(kids)} sub-deployments listed and in the tree ({t.get('subs')})")
    n_all = len(layout["runs_under"][DEP])
    page.locator("#runs").scroll_into_view_if_needed()
    soft_wait(page, f"() => ({NODE_RUNS_JS})() === {n_all}", timeout=45000)
    got = page.evaluate(NODE_RUNS_JS)
    check(got == n_all, f"the rack's runs table holds every run under it ({got} of {n_all})")
    page.evaluate("(document.getElementById('pane') || document.scrollingElement).scrollTo(0, 0)")
    page.wait_for_timeout(300)
    still("42-deployment-physical")
    adapter = layout["adapter"]
    page.locator(f"#sub-deployments a[data-node='{adapter}']").first.click()
    page.wait_for_url(re.compile(re.escape(node_url(adapter)) + "$"), timeout=15000)
    page.wait_for_load_state("load")
    can11 = layout["can11"]
    page.locator(f"nav.s2r-etree a[data-node='{can11}']").first.click()
    page.wait_for_url(re.compile(re.escape(node_url(can11)) + "$"), timeout=15000)
    page.wait_for_load_state("load")
    bar = page.evaluate(f"""() => {{ const c = document.querySelector("#coverage [data-entity='{can11}'][data-coverage]"); if (!c) return null;
        const track = c.querySelector('.s2r-bar'), fill = track && track.querySelector('span'); if (!fill) return null;
        return [Number(c.dataset.coverage), fill.getBoundingClientRect().width, track.getBoundingClientRect().width]; }}""")
    check(bool(bar) and bar[2] > 60 and abs(bar[1] / bar[2] - min(bar[0], 100) / 100) < 0.015,
          f"CAN 11's coverage bar is as long as its number ({bar and f'{bar[0]} % drawn {bar[1]:.1f} of {bar[2]:.1f} px'})")
    page.locator("#link-3d").scroll_into_view_if_needed()
    drawn = soft_wait(page, """() => { const s = document.querySelector("#link-3d [data-component='joint-3d'] .dv-scene3d"); const h = s && s.scene3d;
        return !!h && h.robot().state === 'ready' && Object.keys(h.robot().links || {}).length >= 2; }""", timeout=45000)
    check(drawn, "CAN 11's page draws its link in 3D (the joint-3d component: its link model loaded, every series posed)")
    n11 = len(layout["runs_under"][can11])
    page.locator("#runs").scroll_into_view_if_needed()
    soft_wait(page, f"() => ({NODE_RUNS_JS})() === {n11}", timeout=45000)
    got = page.evaluate(NODE_RUNS_JS)
    check(got == n11, f"CAN 11's page, opened from its adapter's tree, holds exactly its runs ({got} of {n11})")
    page.evaluate("(document.getElementById('pane') || document.scrollingElement).scrollTo(0, 0)")
    page.wait_for_timeout(300)
    still("43-deployment-station")

    # a virtual deployment: its tree, a sub-deployment opening its page, the model the selection rule picked, no runs kept
    page.goto(f"{base}{node_url('pendulum_can11')}")
    page.wait_for_load_state("load")
    t = page.evaluate(tree_js) or {}
    want_tree = [n["id"] for n in layout["nodes"] if n["root"] == "pendulum_can11"]
    model = page.evaluate("""() => { const r = document.querySelector("#models tr[data-type='integrated_servo']"); return r ? [r.dataset.used, r.dataset.basis] : null; }""")
    runs_said = page.evaluate("() => { const s = document.querySelector('#runs'); return s ? [s.dataset.runs, s.textContent.trim().slice(0, 160)] : null; }")
    check(bool(t) and t["nav"][1] <= t["art"][0] + 1 and t["current"] == ["pendulum_can11"] and set(t["subs"]) == {n["id"] for n in layout["nodes"] if n["parent"] == "pendulum_can11"}
          and set(want_tree) == set(t["shown"]) and model == ["M4.dynamics.twin", "selected"] and runs_said and runs_said[0] == "0",
          f"the pendulum's page: its whole tree on the left, its sub-deployments, the servo's model the selection rule picked ({model}), no runs kept ({runs_said})")
    still("44-deployment-virtual")
    w0, w1 = drag_right_edge(page, "aside#filter", 100)
    sub = next(n["id"] for n in layout["nodes"] if n["parent"] == "pendulum_can11" and n["entity_type"] == "integrated_servo")
    page.locator(f"#sub-deployments a[data-node='{sub}']").first.click()
    page.wait_for_url(re.compile(re.escape(node_url(sub)) + "$"), timeout=15000)
    page.wait_for_load_state("load")
    page.wait_for_timeout(600)
    w2 = page.locator("aside#filter").evaluate("el => el.getBoundingClientRect().width")
    h1 = page.locator("h1").first.inner_text()
    check(abs((w1 - w0) - 100) < 4 and abs(w2 - w1) < 2 and next(n["title"] for n in layout["nodes"] if n["id"] == sub) in h1,
          f"the tree's column drags 100 px wider and keeps its width on the sub-deployment it opens ({w0:.0f} -> {w1:.0f} -> {w2:.0f} px; {h1!r})")
    page.evaluate("localStorage.clear()")

    # a phone: no sideways scroll on the index and on a physical, a station's and a virtual page
    page.set_viewport_size({"width": 390, "height": 844})
    for url in ("/deployments/all/", node_url(DEP), node_url(can11), node_url("pendulum_can11")):
        page.goto(base + url)
        page.wait_for_load_state("load")
        page.wait_for_timeout(1200)
        ok, detail = no_sideways_scroll(page)
        check(ok, f"at 390 px {url} has no sideways scroll ({detail})")
    page.set_viewport_size({"width": 1280, "height": 900})


# ---- the models by entity type, the calibration routines both ways, the parameters view (w2c, 2026-11-07) -------------------------------
# Zach (PROJECT - Sim2Real, 2026-11-06): "We organize all of the models related to a particular part type into a ladder. of icnreasing
# paramters" (his table: rung, model, parameters, adds, identified here) "... MO.kinematics.X MO.dynamics.X"; "a table of calibration
# routines in the first column and then the parameters that they identify. Another way to see it is with the parameters in the first column
# and all the ROUTINES that can idneity it"; "in the parameter view. lets use DATA-UI ... all of the paramteres ... the Winning model(s) ...
# at least some model run and rpocuded datata ... each model if you display mutliple at the same time should get its own Recovered error
# toerlance colum ... under a subheader of the model ... just so the error so its easy to compare. And you can color the models by row based
# on what has the lowest error ... filter what model results we are showing". Written before site/models_pages.py. The oracle is the
# contract's own data (type_cards, data/domain/*.json, sysid/results/calibration_routines.json, run_gates.json), read here on its own.

PARAM_PRESETS = ("All parameters", "Winning model", "With results", "Errors only")
# a display unit and its factor from the stored SI unit: the parameters view shows small angles in mrad, small lengths in mm (Zach's own
# table, 2026-11-06: "4.200 mrad"); the test converts back with this table, never with the page's code
DISPLAY_FACTOR = {("rad", "mrad"): 1e3, ("m", "mm"): 1e3, ("rad/h", "mrad/h"): 1e3}


def model_url(type_id: str, model_id: str | None = None) -> str:
    return f"/models/{type_id}/" + (f"#{model_id}" if model_id else "")


def replayed_by(data: Path) -> dict[tuple[str, str], int]:
    """{(device, the producer's label): runs it replayed}, from RobotDx's stock.model_error rows (title "<label> vs real")."""
    out: dict = {}
    for r in json.loads((data / "run_gates.json").read_text())["rows"]:
        if r.get("diagnostic") == "stock.model_error":
            title = r.get("title") or ""
            label = title[:-len(" vs real")] if title.endswith(" vs real") else title
            out[(r["device"], label)] = out.get((r["device"], label), 0) + 1
    return out


def used_on_oracle(out: Path, data: Path) -> dict[tuple[str, str], set]:
    """{(type, model id): {(node id, how, runs)}}: the oracle examples whose fit holds the model (its typed nodes, else the example; how is
    "selected" or "fitted"), and the rack's stations a producer's model replayed (how is its label, runs how many), by the label map."""
    nodes = json.loads((out / "data" / "domain" / "deployments.json").read_text())["rows"]
    labels = {(r["deployment"], r["label"]): r for r in json.loads((out / "data" / "domain" / "model_labels.json").read_text())["rows"]}
    want: dict = {}
    for ex, doc in oracle_results().items():
        if ex not in ORACLE_EXAMPLES:
            continue
        for tid, (ids, basis) in fitted_models(doc).items():
            typed = [n["id"] for n in nodes if n["root"] == ex and n["entity_type"] == tid] or [ex]
            for mid in ids:
                want.setdefault((tid, mid), set()).update((nid, basis, "") for nid in typed)
    stations = {n["device"]: n["id"] for n in nodes if n["root"] == DEP and n.get("structural") == "station"}
    for (device, label), n in replayed_by(data).items():
        m = labels.get((DEP, label))
        if m and device in stations:
            want.setdefault((m["type"], m["model"]), set()).add((stations[device], label, str(n)))
    return want


def models_data_checks(out: Path, data: Path) -> dict:
    """No browser: /models/ and one page per generic type (its ladder by family: rung, model, parameters, adds, identified here, used on),
    /routines/ (both directions, each routine's setting, time, cost, equipment, recovery at 1x and 3x, status), /parameters/ (data-ui:
    four presets, a column group per model, the best of each row), the nav, and the deployment pages' models linked to their ladder rows."""
    if str(REPO) not in sys.path:
        sys.path.append(str(REPO))
    sys.path.insert(0, str(REPO / "vendor" / "data-ui" / "dist" / "python"))
    import data_ui_base  # noqa: PLC0415
    from type_cards import domain as dm  # noqa: PLC0415
    from type_cards import registry as reg  # noqa: PLC0415

    domain = out / "data" / "domain"
    params = json.loads((domain / "parameters.json").read_text())
    rows = params["rows"]
    # 1. /models/: one row per generic type, in the contract's order, each opening its page
    index = (out / "models" / "index.html").read_text() if (out / "models" / "index.html").is_file() else ""
    listed = [(a.get("data-type"), a.get("href")) for a in start_tags(index, "a", "data-type")]
    check(listed == [(t, model_url(t)) for t in dm.TYPE_ORDER], f"/models/ lists the {len(dm.TYPE_ORDER)} generic types in order, each opening its page ({listed[:3]})")
    # 2. a page per type: its ladder by family, each model a row with its anchor
    used_want = used_on_oracle(out, data)
    bad: dict[str, list] = {k: [] for k in ("page", "ladder", "row", "identified", "used")}
    for tid in dm.TYPE_ORDER:
        path = out / "models" / tid / "index.html"
        text = path.read_text() if path.is_file() else ""
        art = start_tags(text, "article", "data-type")
        if not art or art[0]["data-type"] != tid or dm.TYPES[tid].title not in html_text((re.search(r"<h1[^>]*>(.*?)</h1>", text, re.S) or [None, ""])[1]):
            for key in bad:  # WHY every check: a page that is not there passes none of them (never vacuously)
                bad[key].append(f"{tid}: no page")
            continue
        for fam in dm.TYPES[tid].families:
            sec = re.search(rf'<section\b[^>]*\bdata-family="{fam}"[^>]*>.*?</section>', text, re.S)
            got = [a["data-model"] for a in start_tags(sec.group(0), "tr", "data-model")] if sec else []
            if got != [m.id for m in dm.models(tid) if m.family == fam]:
                bad["ladder"].append(f"{tid} {fam}: {got}")
        trs = {a["data-model"]: a for a in start_tags(text, "tr", "data-model")}
        for m in dm.models(tid):
            a = trs.get(m.id)
            if a is None or a.get("id") != m.id or a.get("data-n") != str(m.n_parameters) or a.get("data-current") != str(m.current).lower() \
                    or a.get("data-adds", "").split() != list(m.adds) or a.get("data-k") != str(m.k) or a.get("data-family") != m.family:
                bad["row"].append(f"{tid} {m.id}: {a}")
                continue
            row_html = re.search(rf'<tr\b[^>]*\bdata-model="{re.escape(m.id)}"[^>]*>.*?</tr>', text, re.S).group(0)
            ident = sorted(x["data-key"] for x in start_tags(row_html, "span", "data-key"))
            want = sorted(r["id"] for r in rows if r["entity_type"] == tid and r["introduced_in"] == m.id and r["has_results"])
            if ident != want:
                bad["identified"].append(f"{tid} {m.id}: {ident[:3]} vs {want[:3]} ({len(ident)} vs {len(want)})")
            used = {(x["data-node"], x.get("data-how", ""), x.get("data-runs", "")) for x in start_tags(row_html, "a", "data-node")}
            if used != used_want.get((tid, m.id), set()):
                bad["used"].append(f"{tid} {m.id}: {sorted(used)[:2]} vs {sorted(used_want.get((tid, m.id), set()))[:2]}")
    words = {"page": "a page with its title", "ladder": "its ladder by family, each family's models in ladder order",
             "row": "each model's row anchored by its id, with its rung, parameter count, adds and today's mark",
             "identified": "per model the parameters identified here (every graded value of a parameter it adds)",
             "used": "per model where it is used (the oracle's fits and selections; the rack's stations by the producer's labels)"}
    for key, what in words.items():
        check(not bad[key], f"every generic type ({len(dm.TYPE_ORDER)}) has {what} ({len(bad[key])} wrong: {bad[key][:3]})")
    servo_used = used_want.get(("integrated_servo", "M4.dynamics.twin"), set())
    check(any(how == "twin of record" for _n, how, _r in servo_used) and any(how == "selected" for _n, how, _r in servo_used),
          f"the servo's M4.dynamics.twin is used on the rack's stations (their twin of record) and on the pendulum (its selection) ({sorted(servo_used)[:3]})")

    # 3. /routines/: both directions, one data-ui table each, in two tabs
    rt = (out / "routines" / "index.html").read_text() if (out / "routines" / "index.html").is_file() else ""
    tabs = [a.get("href") for a in start_tags(rt, "a", "role") if a.get("role") == "tab"]
    check(tabs == ["#by-routine", "#by-parameter"] and '<data-views id="routines-by-routine" src="/views/routines.base"' in rt
          and '<data-views id="routines-by-parameter" src="/views/parameter-routines.base"' in rt,
          f"/routines/ is two tabs, routine -> parameters and parameter -> routines, each a data-ui view ({tabs})")
    table = json.loads((REPO / "sysid" / "results" / "calibration_routines.json").read_text())
    joined = {r["routine"]: r for r in table["rows"]}
    rdoc = json.loads((out / "data" / "routines.json").read_text()) if (out / "data" / "routines.json").is_file() else {"rows": []}
    got_ids = [r.get("id") for r in rdoc["rows"]]
    check(got_ids == [r.id for r in reg.ROUTINES], f"/data/routines.json has one row per routine, in the registry's order ({len(got_ids)} of {len(reg.ROUTINES)})")
    wrong = []
    for r, row in zip(reg.ROUTINES, rdoc["rows"]):
        cost = reg.equipment_cost(r)
        rec = joined.get(r.id, {}).get("recovery") or {}
        want = {"setting": r.setting, "status": r.status, "kind": r.kind, "wall_time_s": r.wall_time.value, "operator_time_s": r.operator_time.value,
                "cost_usd": cost.value, "equipment": [reg.EQUIPMENT[e].title for e in r.equipment],
                "identifies": [f"{t} · {p}" for t, _m, p in dm.routine_parameters(r.id)],
                "recovery_1x": (rec.get("1x") or {}).get("worst_error_over_tolerance"), "recovery_3x": (rec.get("3x") or {}).get("worst_error_over_tolerance"),
                "pass_1x": (rec.get("1x") or {}).get("pass"), "pass_3x": (rec.get("3x") or {}).get("pass")}
        cell = lambda v: v.get("value") if isinstance(v, dict) and "value" in v else v  # noqa: E731
        got = {k: cell(row.get(k)) for k in want}
        if got != want:
            wrong.append(f"{r.id}: {sorted(k for k in want if got[k] != want[k])}")
    check(len(rdoc["rows"]) == len(reg.ROUTINES) and not wrong, f"each routine row says where it runs, its time, its cost and equipment, what it identifies, "
                                                                f"its recovery at 1x and 3x and its status, as the registry and the noise ladder do ({len(wrong)} wrong: {wrong[:3]})")
    # the v3 audit (2026-11-07, finding 5): every level the ladder runs with its failed and missing states, never 1x and 3x alone (0x is a
    # routine's bias with no noise, 10x where it breaks; a level a check skips says why, a parameter not recovered is counted)
    from collections import Counter  # noqa: PLC0415

    levels = table["levels"]
    lv_wrong, states = [], Counter()
    for r, row in zip(reg.ROUTINES, rdoc["rows"]):
        rec = joined.get(r.id, {}).get("recovery") or {}
        for lv in levels:
            c = rec.get(lv) or {}
            state = None if not rec else ("not run" if not c.get("checks") else ("pass" if c.get("pass") else "fail"))
            rcell, scell = row.get(f"recovery_{lv}"), row.get(f"state_{lv}")
            said = " ".join(str(x.get(k) or "") for x in (rcell, scell) if isinstance(x, dict) for k in ("text", "note"))
            states[state] += 1
            if cell(rcell) != c.get("worst_error_over_tolerance") or cell(scell) != state or cell(row.get(f"pass_{lv}")) != c.get("pass"):
                lv_wrong.append(f"{r.id} {lv}: {cell(rcell)} / {cell(scell)} / {cell(row.get(f'pass_{lv}'))} vs {c.get('worst_error_over_tolerance')} / {state} / {c.get('pass')}")
            elif c.get("missing") and f"{c['missing']} of {c['parameters']} not recovered" not in said:
                lv_wrong.append(f"{r.id} {lv}: its missing parameters are not said ({said[:90]!r})")
            elif state == "not run" and not all(why in said for why in c["not_run"].values()):
                lv_wrong.append(f"{r.id} {lv}: why it did not run is not said ({said[:90]!r})")
    state_props = [(rdoc.get("properties") or {}).get(f"state_{lv}") or {} for lv in levels]
    check(levels == ["0x", "1x", "3x", "10x"] and not lv_wrong and states["fail"] and states["not run"] and all(p.get("display") == "status" for p in state_props),
          f"each routine row has its recovery and its verdict at every level the ladder runs ({', '.join(levels)}): a level that fails says fail, a parameter "
          f"not recovered is counted, a level not run says why, the verdict a status ({dict(states)}; {len(lv_wrong)} wrong: {lv_wrong[:3]})")
    rbase = data_ui_base.loads((out / "views" / "routines.base").read_text()) if (out / "views" / "routines.base").is_file() else {}
    rorder = ((rbase.get("views") or [{}])[0]).get("order") or []
    check(all(f"recovery_{lv}" in rorder and f"state_{lv}" in rorder for lv in levels),
          f"Routine -> parameters shows every level's recovery and verdict ({[c for c in rorder if c.startswith(('recovery_', 'state_'))]})")
    back = dm.parameter_routines()
    prdoc = json.loads((out / "data" / "parameter-routines.json").read_text()) if (out / "data" / "parameter-routines.json").is_file() else {"rows": []}
    want_rows = [(t, p, ids) for t, per in back.items() for p, ids in per.items()]
    got_rows = [(r.get("type"), r.get("parameter"), r.get("routine_ids")) for r in prdoc["rows"]]
    check(got_rows == want_rows, f"/data/parameter-routines.json has one row per parameter of every type, each with every routine that can identify it "
                                 f"({len(got_rows)} of {len(want_rows)}; first differing {[g for g, w in zip(got_rows, want_rows) if g != w][:1]})")
    inverse = all(f"{t} · {p}" in row.get("identifies", []) for t, p, ids in want_rows for rid in ids for row in rdoc["rows"] if row.get("id") == rid)
    check(inverse and sum(len(ids) for _t, _p, ids in want_rows) == sum(len(r.get("identifies", [])) for r in rdoc["rows"]),
          "the two directions are each other's inverse (every routine -> parameter pair is a parameter -> routine pair, and the counts match)")
    fall_r = len(start_tags(rt, "tr", "data-routine"))
    fall_p = len(start_tags(rt, "tr", "data-parameter"))
    check(fall_r == len(reg.ROUTINES) and fall_p == len(want_rows), f"without JavaScript both tables are drawn by the server ({fall_r} routines, {fall_p} parameters)")

    # 4. /parameters/: the data-ui table, its rail, its presets, a column group per model
    pt = (out / "parameters" / "index.html").read_text() if (out / "parameters" / "index.html").is_file() else ""
    aside = re.search(r'<aside class="fcol" id="filter"[^>]*>(.*?)</aside>', pt, re.S)
    check(bool(aside) and '<data-facets for="parameters-views"' in aside.group(1) and '<data-views id="parameters-views" src="/views/parameters.base"' in pt,
          "/parameters/ is two panes: data-ui's rail on the left, the parameters a data-ui table beside it")
    base = data_ui_base.loads((out / "views" / "parameters.base").read_text()) if (out / "views" / "parameters.base").is_file() else {}
    views = {v.get("name"): v for v in base.get("views") or []}
    check(list(views) == list(PARAM_PRESETS), f"its presets are {list(PARAM_PRESETS)} ({list(views)})")
    filt = {name: v.get("filters") for name, v in views.items()}
    check(filt.get("All parameters") in (None, "") and filt.get("Winning model") == "winning == true" and filt.get("With results") == "has_results == true"
          and filt.get("Errors only") == "has_results == true", f"each preset keeps the contract's rows: every row, the winning model's, those with a result ({filt})")
    pdoc = json.loads((out / "data" / "parameters-view.json").read_text()) if (out / "data" / "parameters-view.json").is_file() else {"rows": [], "properties": {}}
    check([r.get("id") for r in pdoc["rows"]] == [r["id"] for r in rows], f"the view's rows are the contract's parameters table, row for row ({len(pdoc['rows'])} of {len(rows)})")
    cols = params["result_columns"]
    groups = (views.get("With results") or {}).get("columnGroups") or {}
    group_of = {}
    for label, ids in groups.items():
        for i in ids:
            group_of[i] = label
    by_col = {}
    for c in cols:
        ids = [k for k, p in pdoc["properties"].items() if p.get("column") == c["id"]]
        parts = sorted(pdoc["properties"][k].get("part") for k in ids)
        by_col[c["id"]] = {pdoc["properties"][k].get("part"): k for k in ids}
        if parts != ["error", "ok", "recovered", "tolerance"] or len({group_of.get(k) for k in ids}) != 1 or None in {group_of.get(k) for k in ids}:
            by_col[c["id"]] = None
    lost = [c for c, v in by_col.items() if v is None]
    check(not lost and len(groups) == len(cols), f"With results: one column group per (routine, model), each its recovered [95 %], error, tolerance and ✓ "
                                                 f"({len(groups)} groups for {len(cols)} result columns; malformed {lost[:3]})")
    labels_ok = all(c["model"] in label and reg.routine(c["routine"]).title in label for c in cols for label in [group_of.get((by_col.get(c["id"]) or {}).get("error"), "")])
    check(labels_ok, "each group's sub-header names its model and the routine that fitted it")
    # every value is the contract's, in the unit it is shown in
    mism = []
    raw = {r["id"]: r for r in rows}
    for r in pdoc["rows"]:
        src = raw.get(r.get("id"))
        if src is None:
            continue
        for c in cols:
            ids = by_col.get(c["id"]) or {}
            cid = c["id"]
            for part, key, lo, hi in (("recovered", f"recovered@{cid}", f"ci95_lo@{cid}", f"ci95_hi@{cid}"), ("error", f"error@{cid}", None, None)):
                cell = r.get(ids.get(part)) if ids.get(part) else None
                v = src.get(key)
                if v is None:
                    if cell not in (None, {}) and (not isinstance(cell, dict) or cell.get("value") is not None):
                        mism.append(f"{r['id']} {part}@{cid}: {cell} for none")
                    continue
                f = 1.0 if cell and cell.get("unit") == src["unit"] else DISPLAY_FACTOR.get((src["unit"], (cell or {}).get("unit")))
                if not isinstance(cell, dict) or f is None or abs(cell["value"] - v * f) > 1e-9 * max(1.0, abs(v * f)) \
                        or (lo and src.get(lo) is not None and (abs(cell.get("low", float("nan")) - src[lo] * f) > 1e-9 * max(1.0, abs(src[lo] * f))
                                                                 or abs(cell.get("high", float("nan")) - src[hi] * f) > 1e-9 * max(1.0, abs(src[hi] * f)))):
                    mism.append(f"{r['id']} {part}@{cid}: {cell} vs {v} {src['unit']}")
            ok = r.get(ids.get("ok")) if ids.get("ok") else None
            within = src.get(f"within@{cid}")
            if (within is None and ok not in (None, "")) or (within is not None and ok != ("pass" if within else "fail")):
                mism.append(f"{r['id']} ok@{cid}: {ok} vs {within}")
    check(bool(pdoc["rows"]) and not lost and not mism, f"every recovered [95 %] and error is the contract's value in the unit shown, every ✓ its within-tolerance "
                                                       f"({len(mism)} wrong: {mism[:2]})")
    # errors only: the error of every model side by side, each row's best marked (data-ui best: the least magnitude among them)
    eo = views.get("Errors only") or {}
    errs = [ids["error"] for ids in (v for v in by_col.values() if v)]
    best = eo.get("best") or {}
    check(sorted(best.get("among") or []) == sorted(errs) and best.get("by") == "absmin" and all(e in (eo.get("order") or []) for e in errs),
          f"Errors only shows every model's error and marks each row's least ({best.get('by')} among {len(best.get('among') or [])} of {len(errs)})")
    agree = [] if pdoc["rows"] and not lost else ["no rows or no column groups to compare"]
    for r in (pdoc["rows"] if not lost else []):
        src = raw[r["id"]]
        if not src.get("best"):
            continue
        vals = {c["id"]: abs(r[by_col[c["id"]]["error"]]["value"]) for c in cols if by_col.get(c["id"]) and isinstance(r.get(by_col[c["id"]]["error"]), dict)
                and r[by_col[c["id"]]["error"]].get("value") is not None}
        least = min(vals.values()) if len(vals) >= 2 else None
        winners = {c for c, v in vals.items() if v == least} if least is not None else {src["best"]}
        if src["best"] not in winners:
            agree.append(f"{r['id']}: {src['best']} not in {sorted(winners)}")
    check(not agree, f"the cell data-ui marks best in each row is the contract's best column (its least error over tolerance) ({len(agree)} differ: {agree[:2]})")
    check(all((views.get(name) or {}).get("emptyGroups") == "hide" for name in ("With results", "Errors only")),
          "With results and Errors only leave out a model's group while the rows shown hold no value of it (data-ui emptyGroups)")
    # the v3 audit (2026-11-07, finding 8): each preset shows the column groups the contract's exported preset metadata says it does
    # (Zach: "each model ... its own Recovered error toerlance colum ... filter what model results we are showing"): every (routine, model)
    # group in all, winning model and with results, the example's own fit first in all and winning, the errors alone in errors only
    declared = params.get("presets") or {}
    preset_of = dict(zip(PARAM_PRESETS, ("all", "winning model", "with results", "errors only")))
    fit_label = next((label for label in (views.get("All parameters") or {}).get("columnGroups") or {} if label.startswith("Oracle fit")), None)
    pwrong = []
    for vname, key in preset_of.items():
        v, said = views.get(vname) or {}, (declared.get(key) or {}).get("columns", "")
        cg, order = v.get("columnGroups") or {}, v.get("order") or []
        if "every column group" in said:
            want = set(groups) | ({fit_label} if said.startswith("the example's own fit") else set())
            if None in want or set(cg) != want or any(not set(cg[g]) <= set(order) for g in want) or v.get("emptyGroups") != "hide":
                pwrong.append(f"{vname}: {sorted(set(cg) ^ want)[:3]} differ, emptyGroups {v.get('emptyGroups')}")
        elif said.startswith("error_over_tolerance@*"):
            if set(cg) != set(groups) or any(len(ids) != 1 or not ids[0].startswith("err__") for ids in cg.values()):
                pwrong.append(f"{vname}: {len(cg)} groups, not one error column per model")
        else:
            pwrong.append(f"{vname}: the contract says {said!r}")
    check(set(declared) == set(preset_of.values()) and not pwrong and (declared.get("all") or {}).get("columns", "").startswith("the example's own fit"),
          f"each preset shows the column groups the contract's preset metadata declares (all and winning model: the example's own fit then every "
          f"model's group; with results: every model's group; errors only: each model's error), a group no shown row holds a value of left out "
          f"({len(pwrong)} wrong: {pwrong[:2]})")
    # the v3 audit (2026-11-07, finding 5): every value the noise ladder grades is a row, the scenarios' too (ur5e_backlash's joint gaps)
    ladder_keys = {f"{p['example']}/{p['key']}" for p in table["parameters"]}
    lost_rows = sorted(ladder_keys - {r["id"] for r in rows})
    check(not lost_rows and any(k.startswith("ur5e_backlash/") for k in ladder_keys),
          f"every value the noise ladder grades is a row of the parameters table, the scenarios' too ({len(ladder_keys)} values; missing {lost_rows[:3]})")

    # 5. the nav: Models, Routines and Parameters in the search menu's Go to and the Account menu's Site column
    home = (out / "index.html").read_text()
    menu = re.search(r'<div class="sm-idle">(.*?)</div>\s*<p class="sm-foot">', home, re.S)
    site_col = re.search(r'<ul class="am-links">(.*?)</ul>', home, re.S)
    hrefs = ("/models/", "/routines/", "/parameters/")
    check(bool(menu and site_col) and all(f'href="{h}"' in menu.group(1) and f'href="{h}"' in site_col.group(1) for h in hrefs),
          "the nav links Models, Routines and Parameters (the search menu's Go to and Account's Site)")

    # 6. every deployment page's models link to their ladder rows; the rack's labels name their ladder model
    nodes = json.loads((domain / "deployments.json").read_text())["rows"]
    labels = {(r["deployment"], r["label"]): r for r in json.loads((domain / "model_labels.json").read_text())["rows"]}
    bad_links, bad_labels = [], []
    for n in nodes:
        page_path = out / "deployments" / n["id"] / "index.html"
        sec = section_of(page_path.read_text(), "models") if page_path.is_file() else ""
        for tr in start_tags(sec, "tr", "data-type"):
            tid = tr["data-type"]
            row_html = re.search(rf'<tr\b[^>]*\bdata-type="{re.escape(tid)}"[^>]*>.*?</tr>', sec, re.S).group(0)
            links = [a for a in start_tags(row_html, "a", "data-model-link")]
            named = set(tr.get("data-current", "").split()) | set(tr.get("data-used", "").split())
            if {a["data-model-link"] for a in links} < named or any(a.get("href") != model_url(tid, a["data-model-link"]) or a["data-model-link"] not in {m.id for m in dm.models(tid)} for a in links):
                bad_links.append(f"{n['id']} {tid}: {[a.get('href') for a in links][:3]}")
            for lab in [x for x in tr.get("data-replayed", "").split("|") if x]:
                said = [x for x in start_tags(row_html, "span", "data-label") if x["data-label"] == lab]
                want = labels.get((n["root"], lab))
                if not said or said[0].get("data-ladder", "") != (want["model"] if want else ""):
                    bad_labels.append(f"{n['id']} {lab}: {said[:1]} vs {want and want['model']}")
    check(not bad_links, f"on every deployment page each model it names links to its row on its type's ladder ({len(bad_links)} wrong: {bad_links[:2]})")
    check(not bad_labels, f"on every physical deployment page each producer's label names its ladder model ({len(bad_labels)} wrong: {bad_labels[:2]})")
    with_results = sum(1 for r in rows if r["has_results"])
    return {"rows": rows, "cols": cols, "by_col": by_col, "groups": groups, "view_rows": pdoc["rows"], "with_results": with_results,
            "winning": sum(1 for r in rows if r["winning"]), "routines": len(reg.ROUTINES), "parameters": len(want_rows),
            "servo_used": sorted(servo_used), "can11": next((n["id"] for n in nodes if n["root"] == DEP and n.get("structural") == "station" and n.get("device") == "CAN 11"), None)}


PARAMS_JS = """() => { const v = document.getElementById('parameters-views'); if (!v || !v.model) return null;
  return { view: v.view && v.view.name, matched: v.model.matched ?? (v.model.rows ? v.model.rows.length : null),
           cols: [...v.querySelectorAll('thead th[data-col]')].map((t) => t.dataset.col) }; }"""


def models_browser_checks(page, base: str, layout: dict, still) -> None:
    """In the browser at 1280 then 390 px: a type's ladder by family with a row in view at its anchor; the routines' two directions as two
    tabs of data-ui tables; the parameters view's four presets (their rows counted, a group per model measured over its columns, the best
    of each row marked and tinted, a model's group hidden and shown from Properties, a rail pick keeping only the models that graded those
    rows); a deployment page's model link landing on its ladder row."""
    page.set_viewport_size({"width": 1280, "height": 900})
    # a type's page: the servo's ladder, M4 the twin of record's, its row at its anchor
    page.goto(f"{base}{model_url('integrated_servo', 'M4.dynamics.twin')}")
    page.wait_for_load_state("load")
    page.wait_for_timeout(600)
    # WHY below the bar and not merely in the viewport: the site's bar is sticky, so a row scrolled to the very top sits under it, unread
    row = page.evaluate("""() => { const tr = document.getElementById('M4.dynamics.twin'); if (!tr) return null; const r = tr.getBoundingClientRect();
        const bar = document.querySelector('header.top'); const b = bar ? bar.getBoundingClientRect().bottom : 0;
        const used = [...tr.querySelectorAll('td[data-col=used] a[data-node]')].map((a) => [a.dataset.node, a.dataset.how]);
        return { top: r.top, bottom: r.bottom, bar: b, vh: innerHeight, used, head: [...tr.closest('table').querySelectorAll('thead th')].map((t) => t.textContent.trim().toLowerCase()) }; }""")
    check(bool(row) and row["bar"] - 1 <= row["top"] < row["vh"] and ["rung", "model", "parameters", "adds", "identified here", "used on"] == row["head"][:6]
          and any(h == "twin of record" for _n, h in row["used"]),
          f"/models/integrated_servo/#M4.dynamics.twin opens with that row in view below the bar, under rung · model · parameters · adds · identified here · "
          f"used on, used on the rack's twins of record ({row and (round(row['top']), round(row['bar']), row['head'][:6], sorted({h for _n, h in row['used']})[:4])})")
    still("60-models-servo")
    page.goto(f"{base}{model_url('rigid_body_chain')}")
    page.wait_for_load_state("load")
    fams = page.evaluate("""() => [...document.querySelectorAll('section[data-family]')].map((s) => [s.dataset.family, s.getBoundingClientRect().top, s.querySelectorAll('tr[data-model]').length])""")
    check([f for f, _t, _n in fams] == ["kinematics", "dynamics"] and fams[0][1] < fams[1][1] and all(n > 0 for _f, _t, n in fams),
          f"the rigid body chain's ladder is two families, kinematics above dynamics, each with its models ({fams})")
    still("61-models-chain")

    # the routines, both directions
    page.goto(f"{base}/routines/")
    page.wait_for_load_state("load")
    ok = soft_wait(page, "() => { const v = document.getElementById('routines-by-routine'); return !!v && !!v.model && v.querySelectorAll('tbody tr[data-i]').length > 0; }")
    r1 = page.evaluate("""() => { const v = document.getElementById('routines-by-routine'); if (!v || !v.model) return null;
        return { matched: v.model.matched ?? v.model.rows.length, first: (v.querySelector('thead th[data-col]') || {}).dataset?.col,
                 shown: v.getClientRects().length > 0, cols: [...v.querySelectorAll('thead th[data-col]')].map((t) => t.dataset.col) }; }""")
    need = {"title", "setting", "wall_time_s", "cost_usd", "equipment", "identifies", "recovery_1x", "recovery_3x", "status"}
    check(ok and bool(r1) and r1["matched"] == layout["routines"] and r1["first"] == "title" and r1["shown"] and need <= set(r1["cols"]),
          f"Routine -> parameters: every routine a row, the routine first, then where, time, cost, equipment, what it identifies, recovery at 1x and 3x, "
          f"status ({r1 and (r1['matched'], r1['first'], sorted(need - set(r1['cols'])))})")
    still("62-routines-by-routine")
    # the v3 audit (2026-11-07, finding 5): the table draws every level's recovery and verdict, a failed level and a level not run as such
    lv = page.evaluate("""() => { const v = document.getElementById('routines-by-routine'); if (!v) return null;
        const cols = [...v.querySelectorAll('thead th[data-col]')].map((t) => t.dataset.col);
        const states = {}; for (const td of v.querySelectorAll('tbody td[data-col^="state_"]')) { const s = td.querySelector('.dv-state');
          (states[td.dataset.col] = states[td.dataset.col] || []).push(s ? s.dataset.state : null); }
        return { cols, states }; }""")
    want_cols = {f"{p}_{x}" for x in ("0x", "1x", "3x", "10x") for p in ("recovery", "state")}
    drawn_states = {w for ws in ((lv or {}).get("states") or {}).values() for w in ws if w}
    check(bool(lv) and want_cols <= set(lv["cols"]) and {"pass", "fail", "not run"} <= drawn_states and "not run" in (lv["states"].get("state_0x") or [])
          and "fail" in (lv["states"].get("state_10x") or []),
          f"Routine -> parameters draws every level's recovery and verdict, 0x to 10x, a failed level and a level not run as status badges "
          f"({sorted(want_cols - set((lv or {}).get('cols') or []))} missing; verdicts drawn {sorted(drawn_states)})")
    page.locator("a[role=tab][href='#by-parameter']").first.click()
    ok = soft_wait(page, "() => { const v = document.getElementById('routines-by-parameter'); return !!v && !!v.model && v.getClientRects().length > 0 && v.querySelectorAll('tbody tr[data-i]').length > 0; }")
    r2 = page.evaluate("""() => { const v = document.getElementById('routines-by-parameter'); const a = document.getElementById('routines-by-routine');
        if (!v || !v.model) return null; return { matched: v.model.matched ?? v.model.rows.length, first: (v.querySelector('thead th[data-col]') || {}).dataset?.col,
        other: a ? a.getClientRects().length > 0 : null, hash: location.hash }; }""")
    check(ok and bool(r2) and r2["matched"] == layout["parameters"] and r2["first"] == "parameter" and r2["other"] is False and r2["hash"] == "#by-parameter",
          f"Parameter -> routines: its tab shows every parameter a row, the parameter first, the other direction hidden ({r2})")
    still("63-routines-by-parameter")

    # the parameters view: four presets
    page.goto(f"{base}/parameters/")
    page.wait_for_load_state("load")
    soft_wait(page, f"() => {{ const s = ({PARAMS_JS})(); return !!s && s.matched !== null && s.cols.length > 0; }}")
    want_n = {"All parameters": len(layout["rows"]), "Winning model": layout["winning"], "With results": layout["with_results"], "Errors only": layout["with_results"]}
    got_n = {}
    for i, name in enumerate(PARAM_PRESETS):
        page.evaluate("(n) => document.getElementById('parameters-views').selectView(n)", name)
        soft_wait(page, f"(n) => {{ const s = ({PARAMS_JS})(); return !!s && s.view === n && s.cols.length > 0; }}", arg=name)
        page.wait_for_timeout(500)
        got_n[name] = (page.evaluate(PARAMS_JS) or {}).get("matched")
        still(f"6{4 + i}-parameters-{name.lower().replace(' ', '-')}")
    check(got_n == want_n, f"each preset holds the contract's rows: all, the winning model's, those with a result ({got_n} vs {want_n})")
    # errors only: every drawn row's marked cells are its least |error|, and they are tinted
    page.evaluate("(n) => document.getElementById('parameters-views').selectView(n)", "Errors only")
    page.wait_for_timeout(600)
    marks = page.evaluate("""() => [...document.querySelectorAll('#parameters-views tbody tr[data-i]')].map((tr) => ({
        id: tr.dataset.id || null, name: ((tr.querySelector('td[data-col="name"]') || {}).textContent || '').trim(),
        best: [...tr.querySelectorAll('td[data-best]')].map((td) => td.dataset.col),
        tint: [...tr.querySelectorAll('td[data-best]')].map((td) => getComputedStyle(td).backgroundColor) }))""")
    view_rows = {r["id"]: r for r in layout["view_rows"]}
    by_name: dict = {}
    for r in layout["view_rows"]:
        by_name.setdefault(r.get("name"), []).append(r)
    errs = [v["error"] for v in layout["by_col"].values() if v]
    wrong = []
    for m in marks:
        named = by_name.get(m["name"]) or []
        r = view_rows.get(m["id"]) if m["id"] else (named[0] if len(named) == 1 else None)
        if r is None:
            wrong.append(f"no row id {m['id']}")
            continue
        vals = {e: abs(r[e]["value"]) for e in errs if isinstance(r.get(e), dict) and r[e].get("value") is not None}
        least = min(vals.values()) if len(vals) >= 2 else None
        want = sorted(e for e, v in vals.items() if v == least) if least is not None else []
        if sorted(m["best"]) != want or any(t in ("rgba(0, 0, 0, 0)", "transparent") for t in m["tint"]):
            wrong.append(f"{m['id']}: {m['best']} vs {want}")
    check(marks and not wrong and any(m["best"] for m in marks), f"Errors only: in every drawn row the least error is marked and tinted, ties both "
                                                                f"({len(marks)} rows drawn; {len(wrong)} wrong: {wrong[:2]})")
    still("67b-parameters-errors-best")
    # with results, the rail on one deployment: exactly the models that graded its rows, each group's header over its columns
    page.goto(f"{base}/parameters/?deployment=pendulum_can11")
    page.wait_for_load_state("load")
    soft_wait(page, f"() => {{ const s = ({PARAMS_JS})(); return !!s && s.matched !== null && s.cols.length > 0; }}")
    page.evaluate("(n) => document.getElementById('parameters-views').selectView(n)", "With results")
    soft_wait(page, f"() => {{ const s = ({PARAMS_JS})(); return !!s && s.view === 'With results' && s.matched > 0; }}")
    page.wait_for_timeout(600)
    shown = page.evaluate(PARAMS_JS) or {}
    mine = [r for r in layout["view_rows"] if r.get("deployment") == "pendulum_can11" and r.get("has_results")]
    want_groups = sorted(label for label, ids in layout["groups"].items() if any(isinstance(r.get(i), dict) and r[i].get("value") is not None or
                                                                                   (not isinstance(r.get(i), dict) and r.get(i) not in (None, "")) for r in mine for i in ids))
    drawn = sorted(label for label, ids in layout["groups"].items() if any(i in shown.get("cols", []) for i in ids))
    spans = page.evaluate("""(groups) => Object.entries(groups).map(([label, ids]) => { const th = [...document.querySelectorAll('#parameters-views thead th')].find((t) => t.textContent.trim() === label);
        const cs = ids.map((i) => document.querySelector(`#parameters-views thead th[data-col="${i}"]`)).filter(Boolean); if (!th || !cs.length) return null;
        const a = th.getBoundingClientRect(), f = cs[0].getBoundingClientRect(), l = cs[cs.length - 1].getBoundingClientRect();
        return Math.abs(a.left - f.left) <= 1 && Math.abs(a.right - l.right) <= 1; }).filter((x) => x !== null)""",
                          {k: v for k, v in layout["groups"].items() if k in drawn})
    check(shown.get("matched") == len(mine) and drawn == want_groups and spans and all(spans),
          f"With results on pendulum_can11 (rail): its {len(mine)} rows and exactly the {len(want_groups)} models that graded them, each model's header over its "
          f"own columns (measured) (drawn {len(drawn)}, matched {shown.get('matched')}, spans {spans})")
    still("66b-parameters-with-results-pendulum")
    # the v3 audit (2026-11-07, finding 8): All parameters and Winning model draw every model's group too, the rail narrowing them alike
    for name in ("All parameters", "Winning model"):
        page.evaluate("(n) => document.getElementById('parameters-views').selectView(n)", name)
        soft_wait(page, f"(n) => {{ const s = ({PARAMS_JS})(); return !!s && s.view === n && s.cols.length > 0; }}", arg=name)
        page.wait_for_timeout(600)
        shown = page.evaluate(PARAMS_JS) or {}
        kept = [r for r in layout["view_rows"] if r.get("deployment") == "pendulum_can11" and (name == "All parameters" or r.get("winning"))]
        want_g = sorted(label for label, ids in layout["groups"].items() if any(isinstance(r.get(i), dict) and r[i].get("value") is not None or
                                                                                (not isinstance(r.get(i), dict) and r.get(i) not in (None, "")) for r in kept for i in ids))
        got_g = sorted(label for label, ids in layout["groups"].items() if any(i in shown.get("cols", []) for i in ids))
        check(shown.get("matched") == len(kept) and got_g == want_g and want_g and all(c in shown.get("cols", []) for c in ("fit_rec", "fit_err")),
              f"{name} on pendulum_can11 (rail): its {len(kept)} rows, the example's own fit and exactly the {len(want_g)} models that graded them "
              f"(drawn {len(got_g)}, matched {shown.get('matched')})")
    still("66c-parameters-all-pendulum")
    # WHY back to With results: the Properties check below hides and shows a group that view drew
    page.evaluate("(n) => document.getElementById('parameters-views').selectView(n)", "With results")
    soft_wait(page, f"() => {{ const s = ({PARAMS_JS})(); return !!s && s.view === 'With results' && s.matched > 0; }}")
    page.wait_for_timeout(600)
    # Properties: a model's group hidden and shown again
    label = drawn[0] if drawn else ""
    page.locator("#parameters-views .dv-bar [data-bar=menu][data-name=properties]").first.click()
    soft_wait(page, "() => !!document.querySelector('.dv-prop-group')", timeout=8000)
    # WHY by index: a label holds "·", which json.dumps escapes as \u00b7, an escape CSS does not read
    at = page.evaluate("(g) => [...document.querySelectorAll('.dv-prop-group')].findIndex((li) => li.dataset.group === g)", label)
    page.locator(".dv-prop-group input").nth(max(at, 0)).uncheck()
    page.wait_for_timeout(400)
    gone = page.evaluate(PARAMS_JS) or {}
    page.locator(".dv-prop-group input").nth(max(at, 0)).check()
    page.wait_for_timeout(400)
    back = page.evaluate(PARAMS_JS) or {}
    page.keyboard.press("Escape")
    ids = layout["groups"].get(label, [])
    check(bool(label) and at >= 0 and not any(i in gone.get("cols", []) for i in ids) and all(i in back.get("cols", []) for i in ids),
          f"Properties hides a model's whole group and shows it again ({label!r}: {sum(i in gone.get('cols', []) for i in ids)} then {sum(i in back.get('cols', []) for i in ids)} of {len(ids)} columns)")

    # a deployment page's model link lands on its ladder row
    if layout.get("can11"):
        page.goto(f"{base}{node_url(layout['can11'])}")
        page.wait_for_load_state("load")
        page.wait_for_timeout(600)
        link = page.locator("#models a[data-model-link='M4.dynamics.twin']").first
        link.scroll_into_view_if_needed()
        link.click()
        try:
            page.wait_for_url(re.compile(re.escape(model_url("integrated_servo")) + "#M4\\.dynamics\\.twin$"), timeout=15000)
        except Exception:  # noqa: BLE001  (the check says where it went)
            pass
        page.wait_for_timeout(500)
        top = page.evaluate("() => { const tr = document.getElementById('M4.dynamics.twin'); const bar = document.querySelector('header.top'); "
                            "return tr ? [tr.getBoundingClientRect().top, bar ? bar.getBoundingClientRect().bottom : 0] : null; }")
        check(page.url.endswith(model_url("integrated_servo", "M4.dynamics.twin")) and top is not None and top[1] - 1 <= top[0] < 900,
              f"CAN 11's deployment page links its twin's model to that model's ladder row, in view below the bar ({page.url.split('/', 3)[-1]}, row at {top})")

    # a phone: no sideways scroll
    page.set_viewport_size({"width": 390, "height": 844})
    for url in ("/models/", model_url("integrated_servo"), "/routines/", "/parameters/"):
        page.goto(base + url)
        page.wait_for_load_state("load")
        page.wait_for_timeout(1200)
        ok, detail = no_sideways_scroll(page)
        check(ok, f"at 390 px {url} has no sideways scroll ({detail})")
    page.set_viewport_size({"width": 1280, "height": 900})


# ---- metrics, diagnostics and coverage over selected runs, and reports (2026-11-07, the metrics lane: w2d) ---------------------------
# Zach (PROJECT - Sim2Real, 2026-11-06): "Each entity type has Metrics ... the most improtant ones we kinda pin to the top ... DIAGONISTICS ...
# metrics + gate that reports warning or error ... we can calculate these metrics on a per run basis... but also accross all the runs ... its
# just the row model you can basically like include or not what runs will be included in the metrics/diagonistics etc"; coverage "As a model
# can be good BUT only in a certain area ... visualize quickly like the currently selected runs or run what is its coverage"; "Reports ... a
# set number of rows ... 'freeze it' and see the ful lbreak down ... even as you add more data". Written before site/metrics_pages.py and
# site/reports_pages.py: the page at /metrics/<dep>/ is a runs table (data-ui, selectable, its rail on the left) whose filtered rows, or its
# selection when it has one, drive the metrics, diagnostics and coverage beside it, computed in the browser by the contract's rule
# (type_cards/CONTRACT.md, "Domain model v3": the metric values table, data-ui's own summaries, each diagnostic's limits with the unit's own,
# the distinct reachable cells); every number is held to selection.compute in Python for three selections made in the page.

METRICS_URL = f"/metrics/{DEP}/"
SPEC_RE = re.compile(r'<script type="application/json" id="s2r-metrics-spec">(.*?)</script>', re.S)
RESULT_JS = "() => window.s2rMetrics && window.s2rMetrics.ready ? window.s2rMetrics.snapshot() : null"


def py_round2(x: float) -> float:
    return round(x, 2)


def heat_rows(cells: dict, device: str, ids: set) -> dict[tuple[int, int], tuple[int, int]]:
    """(q cell, qd cell) -> (visited, reachable): the reachable cells over qdd, and those the selected runs visited (the browser's heatmap)."""
    reach = cells["grid"][device]["reachable"]
    seen = {r["cell"] for r in cells["rows"] if r["device"] == device and r["reachable"] and r["run"] in ids}
    out: dict = {}
    for c in reach:
        i, j, _k = (int(x) for x in c.split(","))
        v, n = out.get((i, j), (0, 0))
        out[(i, j)] = (v + (c in seen), n + 1)
    return out


def compare_selection(got: dict, want: dict, label: str) -> None:
    """The browser's result (window.s2rMetrics.snapshot().result) against selection.compute over the same ids: every node, every metric's
    value / low / high / n per model, every diagnostic's level and value, every gate's verdict, and coverage's pct, visited and reachable."""
    g_nodes = {n["node"]: n for n in got.get("nodes", [])}
    w_nodes = {n["node"]: n for n in want["nodes"]}
    check(set(g_nodes) == set(w_nodes) and got.get("runs") == want["runs"],
          f"{label}: the browser computes the same nodes over the same {want['runs']} runs (differ {sorted(set(g_nodes) ^ set(w_nodes))[:3]})")
    bad: list = []
    for nid, w in w_nodes.items():
        g = g_nodes.get(nid) or {}
        gm = {(m["metric"], m.get("model")): m for m in g.get("metrics", [])}
        for m in w["metrics"]:
            x = gm.get((m["metric"], m.get("model")))
            if x is None or any(x.get(k) != m[k] for k in ("value", "low", "high", "n")):
                bad.append((nid, m["metric"], m.get("model"), m["value"], (x or {}).get("value")))
        gd = {(d["diagnostic"], d.get("model")): d for d in g.get("diagnostics", [])}
        for d in w["diagnostics"]:
            x = gd.get((d["diagnostic"], d.get("model")))
            if x is None or x.get("level") != d["level"] or x.get("value") != d["value"]:
                bad.append((nid, d["diagnostic"], d.get("model"), d["level"], (x or {}).get("level")))
        gg = {(x["gate"], x.get("model")): x for x in g.get("gates", [])}
        for x in w["gates"]:
            if (gg.get((x["gate"], x.get("model"))) or {}).get("verdict") != x["verdict"]:
                bad.append((nid, x["gate"], x.get("model"), x["verdict"]))
        wc, gc = w["coverage"], g.get("coverage") or {}
        if any(gc.get(k) != wc.get(k) for k in ("pct", "visited", "reachable", "verdict")):
            bad.append((nid, "coverage", wc.get("pct"), gc.get("pct"), wc.get("visited"), gc.get("visited")))
    check(not bad, f"{label}: every metric (value, low, high, n), diagnostic level, gate verdict and coverage number in the browser is "
                   f"selection.compute's ({len(bad)} differ: {bad[:3]})")


def metrics_data_checks(out: Path, data: Path) -> dict:
    """No browser: the producer's per-run table, the metric values table (the projection of the served tables), the presets the build
    precomputed with selection.compute, the page's spec and its no-script answer, the runs table's per-run values and levels, and the run
    pages' dots, real now for the station (its stop error against its allocation) and the driver (its loop rate and its saturation)."""
    from collections import Counter  # noqa: PLC0415
    from html import unescape  # noqa: PLC0415
    from type_cards import domain as dm  # noqa: PLC0415
    from type_cards import selection as sel  # noqa: PLC0415

    nodes = json.loads((out / "data" / "domain" / "deployments.json").read_text())["rows"]
    mine = [n for n in nodes if n["root"] == DEP]
    tables = sel.load_tables(out / "data", DEP, nodes=mine)
    runs = tables.runs
    produced = json.loads((data / "run_metrics.json").read_text())["rows"]
    pairs = {(r["run"], r["metric"]) for r in produced}
    stops = [r for r in produced if r["metric"] == "servo.stop_error" and r["value"] is not None]
    sats = [r for r in produced if r["metric"] == "driver.saturation" and r["value"] is not None]
    check(pairs == {(r["run"], m) for r in runs for m in ("servo.stop_error", "driver.saturation")} and len(stops) > len(runs) // 3
          and len(sats) == len(runs),
          f"tools/run_metrics.py wrote a stop error and a saturation row for every run ({len(pairs)} rows; a stop error on {len(stops)}, "
          f"a saturation on {len(sats)} of {len(runs)} runs)")
    served = json.loads((out / "data" / "domain" / "metric_values" / f"{DEP}.json").read_text())
    check(served["rows"] == sel.metric_values(tables)["rows"] and len(served["rows"]) > len(runs),
          f"data/domain/metric_values/{DEP}.json is selection.metric_values of the served tables ({len(served['rows']):,} rows)")
    presets = json.loads((out / "data" / "domain" / "selections" / f"{DEP}.json").read_text())["presets"]
    named = sel.presets(runs)
    for name in ("all", "station: CAN 11", "day: 2026-11-06"):
        fresh = sel.compute(named[name], tables, name=name)
        fresh.pop("run_ids")
        check(presets.get(name) == fresh, f"the build precomputed the preset {name!r} with selection.compute ({fresh['runs']} runs)")
    lv = {}
    for name, p in presets.items():
        if name.startswith("station: "):
            st = next((n for n in p["nodes"] if n["entity_type"] == "integrated_servo"), None)
            d = next((d for d in (st or {}).get("diagnostics", []) if d["diagnostic"] == "servo.stop_error.dx"), {})
            lv[name] = d.get("level")
    check(len(lv) == 8 and all(v in ("ok", "warning") for v in lv.values()),
          f"every station's preset judges its stop error against its own allocation ({lv})")
    page = out / "metrics" / DEP / "index.html"
    html = page.read_text() if page.is_file() else ""
    m = SPEC_RE.search(html)
    spec = json.loads(unescape(m.group(1))) if m else {}
    typed = {n["id"]: n for n in mine if n.get("entity_type") and n.get("device")}
    got_nodes = {n["id"]: n for n in spec.get("nodes", [])}
    check(bool(spec) and set(got_nodes) == set(typed) and all(got_nodes[k].get("limits") == typed[k]["limits"] for k in typed)
          and set(spec.get("types", {})) == {n["entity_type"] for n in typed.values()},
          f"{METRICS_URL} carries its spec: every typed node of {DEP} with its device and limits, and their types' metrics and diagnostics "
          f"({len(got_nodes)} nodes, {len(spec.get('types', {}))} types)")
    allp = presets.get("all") or {"nodes": []}
    want_vals = {(n["node"], m["metric"], m.get("model") or ""): m["value"] for n in allp["nodes"] for m in n["metrics"]
                 if m["value"] is not None and m["pinned"]}
    shown = {(a.get("data-node"), a.get("data-metric"), a.get("data-model", "")): float(a["data-value"]) for a in start_tags(html, "span", "data-metric")
             if a.get("data-value") and a.get("data-node")}
    check(bool(want_vals) and all(shown.get(k) == v for k, v in want_vals.items()),
          f"{METRICS_URL} without script shows the 'all' preset's pinned numbers, as the build computed them "
          f"({sum(1 for k, v in want_vals.items() if shown.get(k) == v)} of {len(want_vals)})")
    mr = json.loads((out / "data" / "domain" / "metric_runs" / f"{DEP}.json").read_text())["rows"]
    by_run = {r["run"]: r for r in mr}
    vals = {(r["run"], r["metric"], r["model"]): r["value"] for r in served["rows"]}
    station_of = {n["device"]: n for n in mine if n.get("structural") == "station"}
    driver_of = {n["device"]: n for n in mine if n.get("entity_type") == "foc_controller"}
    stop_dx = dm.diagnostic("integrated_servo", "servo.stop_error.dx")
    loop_dx = dm.diagnostic("foc_controller", "driver.loop_rate.dx")
    sat_dx = dm.diagnostic("foc_controller", "driver.saturation.dx")
    wrong = []
    for r in runs[:: max(1, len(runs) // 300)]:
        st, dr = station_of[r["device"]], driver_of[r["device"]]
        row = by_run.get(r["run"]) or {}
        stop = vals.get((r["run"], "servo.stop_error", None))
        loop = vals.get((r["run"], "driver.loop_rate", None))
        sat = vals.get((r["run"], "driver.saturation", None))
        want = {"stop_error_mrad": stop, "loop_rate_hz": loop, "saturation_pct": sat,
                "stop_level": dm.level(stop_dx, stop, sel.level_limits(sel.node_limits(st).get(stop_dx.id))),
                "loop_level": dm.level(loop_dx, loop, sel.level_limits(sel.node_limits(dr).get(loop_dx.id))),
                "saturation_level": dm.level(sat_dx, sat, sel.level_limits(sel.node_limits(dr).get(sat_dx.id)))}
        if any(row.get(k) != v for k, v in want.items()):
            wrong.append((r["run"][:40], {k: (row.get(k), v) for k, v in want.items() if row.get(k) != v}))
    check(len(mr) == len(runs) and not wrong, f"the page's runs table holds every run with its per-run values and levels, each the metric values "
                                             f"table's and domain.level's with the unit's limits ({len(mr)} rows; {wrong[:2]})")
    # the run pages' dots: real levels now where a run gives a value (the brief: "The run page's dots then show real levels")
    known = Counter()
    checked = 0
    for r in runs[:: max(1, len(runs) // 120)]:
        text = (out / adapter_run_path(r)).read_text()
        items = {a.get("data-entity"): a.get("data-level") for a in start_tags(text, "li", "data-entity") if a.get("role") == "treeitem"}
        st, dr = station_of[r["device"]]["id"], driver_of[r["device"]]["id"]
        stop = vals.get((r["run"], "servo.stop_error", None))
        known["station"] += items.get(st) in ("ok", "warning", "error")
        known["driver"] += items.get(dr) in ("ok", "warning", "error")
        known["station_should"] += stop is not None
        checked += 1
    check(checked > 0 and known["station"] == known["station_should"] and known["driver"] == checked,
          f"the run pages' dots show real levels: the station's wherever the run has a stop error ({known['station']} of {known['station_should']}), "
          f"the driver's on every run ({known['driver']} of {checked} sampled)")
    return {"tables": tables, "presets": presets, "named": named, "spec": spec, "cells": json.loads((out / "data" / "domain" / "coverage_cells" / f"{DEP}.json").read_text())}


def adapter_run_path(row: dict) -> str:
    import adapter  # noqa: PLC0415
    return adapter.run_url(row).strip("/") + "/index.html"


def metrics_browser_checks(page, base: str, ctx: dict, still) -> None:
    """At 1280 px: the runs table and its rail; three selections made in the page (a rail pick, rows ticked across two stations, a preset),
    each computed in the browser and held to selection.compute; the numbers the page draws are the ones it computed; the coverage heatmap
    is the selection's cells; the point about coverage in words; the selection's freeze command; then a phone."""
    from type_cards import selection as sel  # noqa: PLC0415

    tables, cells = ctx["tables"], ctx["cells"]
    page.set_viewport_size({"width": 1280, "height": 900})
    page.goto(f"{base}{METRICS_URL}")
    page.wait_for_load_state("load")
    ready = soft_wait(page, "() => window.s2rMetrics && window.s2rMetrics.ready && document.querySelectorAll('#metrics-runs tbody tr').length > 0", timeout=45000)
    check(ready, f"{METRICS_URL} loads: the runs table draws and the page computes its first selection")
    first = page.evaluate(RESULT_JS) or {}
    check(first.get("how") == "filtered" and len(first.get("ids") or []) == len(tables.runs),
          f"with nothing filtered or ticked, every run is in play ({first.get('how')}, {len(first.get('ids') or [])} of {len(tables.runs)})")
    compare_selection(first.get("result") or {}, sel.compute(first.get("ids") or [], tables), "every run")
    side = page.evaluate("""() => { const a = document.querySelector('aside'); const t = document.getElementById('metrics-runs');
        const r = document.getElementById('s2r-metrics-results'); if (!a || !t || !r) return null;
        const ar = a.getBoundingClientRect(), tr = t.getBoundingClientRect(), rr = r.getBoundingClientRect();
        return {aside: [ar.left, ar.right], runs: [tr.left, tr.right, tr.top, tr.bottom], results: [rr.left, rr.right, rr.top, rr.bottom],
                rail: !!a.querySelector('data-facets')}; }""") or {}
    check(bool(side) and side["rail"] and side["aside"][1] <= side["runs"][0] + 1
          and (side["results"][0] >= side["runs"][1] - 1 or side["results"][2] >= side["runs"][3] - 1),
          f"the runs' filter rail sits left of the runs table, and the results beside or under it, never over it ({side})")
    # 1. a rail pick: Station CAN 12
    page.locator('aside data-facets input[data-p="device"][data-value="CAN 12"]').first.click()
    soft_wait(page, "() => { const s = window.s2rMetrics && window.s2rMetrics.snapshot(); return s && s.ids.length > 0 && s.ids.length < %d; }" % len(tables.runs))
    page.wait_for_timeout(800)
    one = page.evaluate(RESULT_JS) or {}
    want_ids = sorted(r["run"] for r in tables.runs if r["device"] == "CAN 12")
    check(one.get("how") == "filtered" and sorted(one.get("ids") or []) == want_ids,
          f"a rail pick (Station CAN 12) puts its runs in play ({len(one.get('ids') or [])} of {len(want_ids)})")
    compare_selection(one.get("result") or {}, sel.compute(one.get("ids") or [], tables), "selection 1, the rail's CAN 12")
    still("60-metrics-rail-can12")
    drawn = page.evaluate("""() => [...document.querySelectorAll('#s2r-metrics-results [data-node][data-metric][data-value]')].map((e) => [e.dataset.node,
        e.dataset.metric, e.dataset.model || '', e.dataset.value === '' ? null : Number(e.dataset.value)])""") or []
    res = {(n["node"], m["metric"], m.get("model") or ""): m["value"] for n in (one.get("result") or {}).get("nodes", []) for m in n["metrics"]}
    check(bool(drawn) and all(res.get((a, b, c)) == v for a, b, c, v in drawn),
          f"the numbers the page draws are the ones it computed ({sum(1 for a, b, c, v in drawn if res.get((a, b, c)) == v)} of {len(drawn)})")
    heat = page.evaluate("() => { const v = document.getElementById('metrics-coverage'); return v && v.model ? v.model.rows.map((r) => ({device: r.device, q: r.q_i, qd: r.qd_i, visited: r.visited, reachable: r.reachable})) : null; }") or []
    want_heat = heat_rows(cells, "CAN 12", set(one.get("ids") or []))
    got_heat = {(h["q"], h["qd"]): (h["visited"], h["reachable"]) for h in heat if h["device"] == "CAN 12"}
    pix = page.evaluate("""() => { const c = document.querySelector('#metrics-coverage canvas'); if (!c) return null; const d = c.getContext('2d').getImageData(0, 0, c.width, c.height).data;
        let ink = 0; for (let i = 0; i < d.length; i += 4) if (d[i + 3] > 0 && (Math.abs(d[i] - d[i + 1]) > 18 || Math.abs(d[i + 1] - d[i + 2]) > 18)) ink++; return [c.width, c.height, ink]; }""")
    check(got_heat == want_heat and bool(pix) and pix[2] > 500,
          f"the coverage heatmap is the selection's cells: per (q, qd) cell the reachable qdd bands and those visited ({sum(1 for k in want_heat if got_heat.get(k) == want_heat[k])} "
          f"of {len(want_heat)} cells; canvas {pix})")
    page.evaluate("document.getElementById('s2r-metrics-coverage').scrollIntoView({block: 'center'})")
    page.wait_for_timeout(600)
    words = page.evaluate("() => (document.querySelector('.s2r-trust') || {}).textContent || ''")
    check("only" in words and "coverage" in words.lower() and "trust" in words.lower(),
          f"the page says the point in words: a model is good only where the runs went, so coverage is how far to trust the numbers ({words[:120]!r})")
    still("61-metrics-coverage-heatmap")
    # 2. rows ticked across two stations (the table's own checkboxes), the rail cleared first
    page.evaluate("document.getElementById('metrics-runs').filters = null")
    page.wait_for_timeout(1200)
    rows_js = "() => [...document.querySelectorAll('#metrics-runs tbody tr')].map((tr, i) => [i, tr.textContent])"
    listed = page.evaluate(rows_js) or []
    picks, seen_dev = [], set()
    for i, text in listed:
        dev = next((d for d in ("CAN 11", "CAN 21", "CAN 12") if d in text), None)
        if dev and (len(picks) < 3 or dev not in seen_dev) and len(picks) < 5:
            picks.append(i)
            seen_dev.add(dev)
        if len(picks) >= 5 and len(seen_dev) >= 2:
            break
    for i in picks:
        page.locator("#metrics-runs tbody tr").nth(i).locator(".dv-selbox").first.click()
        page.wait_for_timeout(250)
    page.wait_for_timeout(800)
    two = page.evaluate(RESULT_JS) or {}
    stations = {r["device"] for r in tables.runs if r["run"] in set(two.get("ids") or [])}
    check(two.get("how") == "selected" and len(two.get("ids") or []) == len(picks) and len(stations) >= 2,
          f"ticked rows are the runs in play ({two.get('how')}, {len(two.get('ids') or [])} of {len(picks)} ticked, stations {sorted(stations)})")
    compare_selection(two.get("result") or {}, sel.compute(two.get("ids") or [], tables), "selection 2, rows ticked")
    still("62-metrics-ticked-rows")
    freeze = page.evaluate("() => (document.querySelector('.s2r-freeze code') || {}).textContent || ''")
    check("type_cards.report freeze" in freeze and all(i in freeze for i in (two.get("ids") or ["?"])),
          f"the page writes the command that freezes this selection as a report ({freeze[:90]!r}…)")
    # 3. a preset: the day of the identification sessions; the browser's numbers are the build's precomputed preset's, and compute's
    page.evaluate("document.getElementById('metrics-runs').clearSelection()")
    page.locator(".s2r-preset", has_text="2026-11-06").first.click()
    page.wait_for_timeout(1500)
    three = page.evaluate(RESULT_JS) or {}
    named = ctx["named"]["day: 2026-11-06"]
    check(three.get("how") == "filtered" and sorted(three.get("ids") or []) == named,
          f"the preset 'day: 2026-11-06' puts that day's runs in play ({len(three.get('ids') or [])} of {len(named)})")
    want3 = sel.compute(three.get("ids") or [], tables)
    compare_selection(three.get("result") or {}, want3, "selection 3, the preset day: 2026-11-06")
    pre = dict(ctx["presets"]["day: 2026-11-06"])
    w3 = dict(want3)
    w3.pop("run_ids")
    w3["name"] = pre.get("name")
    check(pre == w3, "the preset's precomputed numbers (the build's selection.compute) are the browser's and compute's")
    still("63-metrics-preset-day")
    # a report's runs, from its page's link: ?report=<id> ticks them
    page.goto(f"{base}{METRICS_URL}?report=can11-frozen-schedule-2f32ddbc")
    soft_wait(page, "() => { const s = window.s2rMetrics && window.s2rMetrics.ready && window.s2rMetrics.snapshot(); return s && s.how === 'selected'; }", timeout=30000)
    rep = page.evaluate(RESULT_JS) or {}
    snap = json.loads((REPO / "type_cards" / "frozen_reports" / "can11-frozen-schedule-2f32ddbc.json").read_text())
    check(sorted(rep.get("ids") or []) == sorted(snap["report"]["runs"]), f"?report= ticks a report's runs ({len(rep.get('ids') or [])} of {len(snap['report']['runs'])})")
    # a phone: no sideways scroll
    page.set_viewport_size({"width": 390, "height": 844})
    page.goto(f"{base}{METRICS_URL}")
    page.wait_for_load_state("load")
    soft_wait(page, "() => window.s2rMetrics && window.s2rMetrics.ready", timeout=30000)
    ok, detail = no_sideways_scroll(page)
    check(ok, f"at 390 px {METRICS_URL} has no sideways scroll ({detail})")
    page.set_viewport_size({"width": 1280, "height": 900})


def reports_data_checks(out: Path) -> dict:
    """No browser: /reports/ lists every committed report; each report's page shows its snapshot, never a number of its own: its rows, every
    node's metrics, diagnostics with their levels and coverage, its models and its parameter rows; the digest verifies."""
    from type_cards import report as rep  # noqa: PLC0415

    definitions = rep.load_definitions()
    snaps = {rid: rep.read_snapshot(rep.REPORTS_DIR / f"{rid}.json") for rid in definitions}
    index = (out / "reports" / "index.html").read_text() if (out / "reports" / "index.html").is_file() else ""
    listed = {a.get("data-report"): a for a in start_tags(index, "li", "data-report")}
    check(set(listed) == set(snaps) and len(snaps) >= 3 and all(listed[k].get("data-verified") == "true" and int(listed[k].get("data-runs", -1)) == len(s["report"]["runs"])
                                                               for k, s in snaps.items()),
          f"/reports/ lists every committed report with its runs and its digest verified ({sorted(listed)} of {sorted(snaps)})")
    for rid, snap in snaps.items():
        path = out / "reports" / rid / "index.html"
        html = path.read_text() if path.is_file() else ""
        art = next(iter(start_tags(html, "article", "data-report")), {})
        rows = {a.get("data-run") for a in start_tags(html, "tr", "data-run")}
        cells = {(a.get("data-node"), a.get("data-metric"), a.get("data-model", "")): a.get("data-value") for a in start_tags(html, "span", "data-metric")}
        want = {(n["node"], m["metric"], m.get("model") or ""): repr(float(m["value"])) for n in snap["results"]["selection"]["nodes"] for m in n["metrics"]
                if m["value"] is not None}
        levels = {(a.get("data-node"), a.get("data-diagnostic"), a.get("data-model", "")): a.get("data-level") for a in start_tags(html, "tr", "data-diagnostic")}
        want_lv = {(n["node"], d["diagnostic"], d.get("model") or ""): d["level"] for n in snap["results"]["selection"]["nodes"] for d in n["diagnostics"]}
        cov = {a.get("data-coverage-node"): a.get("data-coverage-pct") for a in start_tags(html, "div", "data-coverage-node")}
        want_cov = {n["node"]: ("" if n["coverage"]["pct"] is None else repr(float(n["coverage"]["pct"]))) for n in snap["results"]["selection"]["nodes"]
                    if n["entity_type"] == "integrated_servo"}
        models = {a.get("data-model-key") for a in start_tags(html, "section", "data-model-key")}
        params = [a.get("data-parameter-row") for a in start_tags(html, "tr", "data-parameter-row")]
        check(art.get("data-verified") == "true" and art.get("data-digest") == snap["digest"] and rows == set(snap["report"]["runs"])
              and cells == want and levels == want_lv and cov == want_cov and models == set(snap["report"]["models"]) and params == list(snap["report"]["parameters"]),
              f"/reports/{rid}/ shows its snapshot: {len(rows)} rows, {len(cells)} metric values, {len(levels)} diagnostic levels, coverage {cov}, "
              f"{len(models)} models, {len(params)} parameter rows; digest {art.get('data-digest', '')[:12]} verified")
    # the v3 audit (2026-11-07, finding 7): what a report's page names beside its numbers (its parts' titles, the ladder model each label is)
    # is its snapshot's; a snapshot frozen before it kept them (the first three) says on its page what is read from today's records, and
    # its claim to stay as it is names only what it froze
    awrong = []
    for rid, snap in snaps.items():
        html = (out / "reports" / rid / "index.html").read_text() if (out / "reports" / rid / "index.html").is_file() else ""
        art = next(iter(start_tags(html, "article", "data-report")), {})
        has_ann, has_rows = "annotations" in snap, (snap.get("inputs") or {}).get("rows") is not None
        want_today = (set() if has_ann else {"titles", "model_labels"}) | (set() if has_rows else {"rows"})
        labels_as = {a.get("data-as") for a in start_tags(html, "span", "data-label")}
        claim = html_text((re.search(r'<p class="s2r-frozen"[^>]*>(.*?)</p>', html, re.S) or [None, ""])[1])
        if set((art.get("data-today") or "").split()) != want_today or labels_as - {"frozen" if has_ann else "today"} or "stays as it is" in claim \
                or "stay as they are" not in claim or (want_today and "today" not in claim):
            awrong.append(f"{rid}: today {art.get('data-today')!r} vs {sorted(want_today)}, labels {sorted(labels_as, key=str)}, claim {claim[-160:]!r}")
    check(not awrong, f"each report's page claims to stay as it is only for what its snapshot froze, and says what it reads from today's records "
                      f"({len(awrong)} wrong: {awrong[:2]})")
    # a snapshot that froze them is drawn with its own: a station renamed and a label remapped since change nothing on its page
    import copy  # noqa: PLC0415
    import deployments_pages as dpages  # noqa: PLC0415
    import reports_pages  # noqa: PLC0415

    nodes = json.loads((out / "data" / "domain" / "deployments.json").read_text())["rows"]
    runs = json.loads((out / "data" / DEP / "runs.json").read_text())["rows"]
    base_snap = sorted(snaps.values(), key=lambda s: s["frozen_at"])[-1]
    station = next(n["node"] for n in base_snap["results"]["selection"]["nodes"] if n["entity_type"] == "integrated_servo")
    label = next(x["model"] for n in base_snap["results"]["selection"]["nodes"] for x in n["metrics"] + n["diagnostics"] if x.get("model"))
    frozen = copy.deepcopy(base_snap)
    frozen["annotations"] = {"titles": {**{n["id"]: n["title"] for n in nodes if n["root"] == DEP}, station: "the station as it was titled at freeze"},
                             "model_labels": {label: {"type": "integrated_servo", "model": "M3.dynamics.stribeck", "model_title": "Stribeck"}}}
    frozen["digest"] = rep.digest(frozen)
    d = dpages.Domain(nodes=nodes, results={}, runs={DEP: runs}, tables={}, parameters=[])
    body = reports_pages.report_body(d, frozen)
    today_title = next(n["title"] for n in nodes if n["id"] == station)
    h3 = html_text((re.search(rf'<section class="s2r-rnode" data-rnode="{re.escape(station)}"><h3>(.*?)</h3>', body, re.S) or [None, ""])[1])
    said = [a for a in start_tags(body, "span", "data-label") if a.get("data-label") == label]
    art = next(iter(start_tags(body, "article", "data-report")), {})
    check(rep.verify(frozen) and "the station as it was titled at freeze" in h3 and today_title not in h3 and said
          and all(a.get("data-ladder") == "M3.dynamics.stribeck" and a.get("data-as") == "frozen" for a in said) and (art.get("data-today") or "") == "",
          f"a report whose snapshot froze its titles and label map is drawn with them, not today's (title {h3[:60]!r}; {label!r} -> "
          f"{sorted({a.get('data-ladder') for a in said})}; today {art.get('data-today')!r})")
    return {"snaps": snaps}


def reports_browser_checks(page, base: str, ctx: dict, still) -> None:
    page.set_viewport_size({"width": 1280, "height": 900})
    page.goto(f"{base}/reports/")
    page.wait_for_load_state("load")
    page.wait_for_timeout(800)
    n = page.evaluate("() => document.querySelectorAll('li[data-report] a').length")
    check(n == len(ctx["snaps"]), f"/reports/ draws a link per report ({n})")
    still("70-reports-index")
    newest = sorted(ctx["snaps"].values(), key=lambda s: s["frozen_at"])[-1]
    page.goto(f"{base}/reports/{newest['report']['id']}/")
    page.wait_for_load_state("load")
    page.wait_for_timeout(2500)
    still("71-report-page")
    table_rows = page.evaluate("() => document.querySelectorAll('[data-report-rows] tbody tr, [data-report-rows] [role=row]').length")
    check(table_rows > 0, f"a report's page lists its rows ({table_rows} drawn)")
    page.set_viewport_size({"width": 390, "height": 844})
    for u in ("/reports/", f"/reports/{newest['report']['id']}/"):
        page.goto(base + u)
        page.wait_for_load_state("load")
        page.wait_for_timeout(1200)
        ok, detail = no_sideways_scroll(page)
        check(ok, f"at 390 px {u} has no sideways scroll ({detail})")
    page.set_viewport_size({"width": 1280, "height": 900})


def deployments_splitter_checks(page, base: str) -> None:
    """The run page's fix (077f9b7), asked of the deployments pages: with the right pane scrolled, no data-ui splitter outside the left
    column shows over the trail (a rail's splitter placed in the page's coordinates would stay there once its rail scrolls away). WHY the
    hit test and not the box: a splitter scrolled up inside the pane overlaps the trail's box but is clipped by the pane, unseen; what shows
    is what the point hits (the run page's own check). It can fail: on a filmed run's page with the fix undone it does (2026-11-07)."""
    for u in ("/deployments/all/", f"/deployments/{DEP}/", f"/deployments/{DEP}/fdcanusb-0607623A/can11/", METRICS_URL):
        page.goto(base + u)
        page.wait_for_load_state("load")
        page.wait_for_timeout(2500)
        page.evaluate("(() => { const p = document.getElementById('pane'); if (p) p.scrollTop = 1400; })()")
        page.wait_for_timeout(900)
        over = page.evaluate("""() => { const trail = document.querySelector('.trail'); if (!trail) return null; const t = trail.getBoundingClientRect(); const y = (t.top + t.bottom) / 2;
            return [...document.querySelectorAll('.dv-splitter')].filter((s) => !s.hidden && !s.closest('aside') && s.getClientRects().length).map((s) => {
              const r = s.getBoundingClientRect(); const hit = document.elementFromPoint(r.left + r.width / 2, y);
              return { left: Math.round(r.left), top: Math.round(r.top), over: !!hit && (hit === s || s.contains(hit)) }; }); }""")
        check(over is not None and not any(x["over"] for x in over),
              f"with {u}'s pane scrolled, no splitter outside the left column shows over the trail ({over})")


def main() -> int:
    import build as site_build  # noqa: PLC0415
    import adapter  # noqa: PLC0415

    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--out", type=Path, default=site_build.DEFAULT_OUT, help="the built site (site/build.py --out)")
    parser.add_argument("--record", type=Path, help="write the click-through video and stills here")
    # WHY a range of one's own: parallel lanes each run this test, and a lane is given its ports (the w2b brief: 4740-4749)
    parser.add_argument("--ports", default="4711-4799", help="the port range the test server may take (default 4711-4799; never 4700)")
    args = parser.parse_args()
    out = args.out.resolve()
    data = out / "data" / DEP

    # ---- 0. no browser: the data the site serves, and the shell is the workbench's ---------------------------------------
    path, doc = newest_acceptance()
    want = {(f"CAN {can}", g["id"]): g["status"] for can, st in doc["stations"].items() for g in st["gates"]}
    shown = {(c["device"], c["gate"].split()[0]): c["verdict"] for c in json.loads((data / "gates.json").read_text())["rows"]}
    differ = sorted(k for k in want.keys() | shown.keys() if want.get(k) != shown.get(k))
    check(not differ, f"the gate matrix shown is the newest acceptance, cell by cell: {path.name} ({doc['generated_at']}): "
                      f"{sum(1 for v in want.values() if v == 'pass')}/{len(want)} pass; differing cells {differ[:5]}")
    explanation_checks(data, path, doc, out)
    triage_checks(data, path, doc)
    station_runs_checks(data, rack_layout(REPO / "app" / "registry.json")[0])
    portability_checks(out)
    schedule_freshness_checks(out, adapter.SCHEDULES)
    served_explanation_checks(out)
    types_served_checks(out)
    home_types_checks(out)
    whole = [r["started"] for r in json.loads((data / "runs.json").read_text())["rows"]]
    check(whole == sorted(whole, reverse=True), f"runs.json is newest first ({len(whole)} runs)")
    run_set_checks(data, out)
    oracle_data_checks(out)
    # the media (2026-11-07): the renders, the station models, every run's link poses, the camera runs' clips, and the pages that show them
    media = media_checks(out, data)
    media_page_checks(out, data, media)
    component_checks(out, data, media)
    # the run page: the entity tree on the left, the selected level's dashboard on the right (Zach, 2026-11-06)
    served_tree = run_page_checks(out, data)
    # the deployment tree, the run tags and the configuration snapshot (Zach, PROJECT - Sim2Real, Nov 5 2026)
    layout = deploy_tree_checks(data, out, doc)
    import tempfile  # noqa: PLC0415
    with tempfile.TemporaryDirectory() as scratch:
        config_snapshot_unit_checks(Path(scratch))
    # the deployments index and every deployment's page (Domain model v3, 2026-11-07)
    deployments: dict = {}
    with guard("the deployments pages' data"):
        deployments = deployments_data_checks(out, data)
    # the models by entity type, the calibration routines both ways, the parameters view (w2c, 2026-11-07)
    models: dict = {}
    with guard("the models, routines and parameters pages' data"):
        models = models_data_checks(out, data)
    # metrics, diagnostics and coverage over selected runs, and the reports (2026-11-07, the metrics lane)
    metrics: dict = {}
    with guard("the metrics page's data"):
        metrics = metrics_data_checks(out, data)
    reports: dict = {}
    with guard("the reports' pages"):
        reports = reports_data_checks(out)

    vendored = SITE / "vendor" / "catalog_workbench"
    manifest = json.loads((vendored / "MANIFEST.json").read_text())["files"]
    pin = json.loads((vendored / "VENDOR.json").read_text())
    edited = sorted(name for name, digest in manifest.items() if sha((vendored / name).read_bytes()) != digest)
    check(not edited and sha((vendored / "MANIFEST.json").read_bytes()) == pin["manifest_sha256"],
          f"the vendored workbench is catalog-workbench {pin['version']} @ {pin['commit'][:7]}, unedited ({len(manifest)} files, edited: {edited})")
    statics = {name: subprocess.run(["git", "-C", str(adapter.ROBOTPARTS_REPO), "show", f"{adapter.SHELL_COMMIT}:site/static/{name}"],
                                    capture_output=True, check=True).stdout for name in adapter.SHELL_STATIC}
    differ_static = [name for name, blob in statics.items() if (out / "static" / name).read_bytes() != blob]
    check(not differ_static, f"the shell's scripts and styles are robotparts' at {adapter.SHELL_COMMIT[:7]}, byte for byte ({', '.join(statics)}; differ: {differ_static})")
    import catalog  # noqa: PLC0415
    from catalog_workbench import shell  # noqa: PLC0415
    site = adapter.load(out / "data")
    home_html = (out / "index.html").read_text()
    header = shell.site_header(catalog.CATALOG, site, "/")
    run_row = next(r for r in site.runs if "t2~heldout" in r["run"])
    run_html = (out / adapter.run_url(run_row).strip("/") / "index.html").read_text()
    check(header in home_html and shell.site_header(catalog.CATALOG, site, adapter.run_url(run_row)) in run_html,
          "the home's and a run page's bar are exactly catalog_workbench.shell.site_header (the same bar, search and Account menu)")

    port = free_port(*(int(x) for x in args.ports.split("-")))
    server = subprocess.Popen([sys.executable, "-m", "http.server", str(port), "--bind", "127.0.0.1", "--directory", str(out)],
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    base = f"http://127.0.0.1:{port}"
    try:
        for _ in range(50):
            try:
                with socket.create_connection(("127.0.0.1", port), timeout=0.2):
                    break
            except OSError:
                time.sleep(0.1)
        with sync_playwright() as p:
            browser = p.chromium.launch(executable_path=EXE)
            options = {"viewport": {"width": 1280, "height": 900}}
            if args.record:
                args.record.mkdir(parents=True, exist_ok=True)
                options["record_video_dir"] = str(args.record)
                options["record_video_size"] = {"width": 1280, "height": 900}
            context = browser.new_context(**options)
            page = context.new_page()
            errors = []
            page.on("pageerror", lambda e: errors.append(str(e)))
            still = lambda name: args.record and page.screenshot(path=str(args.record / f"{name}.png"))  # noqa: E731

            # 1. the home: the workbench's bar, tiles of deployments and stations, the Choose column resizable
            page.goto(f"{base}/")
            page.wait_for_load_state("load")
            page.wait_for_timeout(600)
            still("1-home")
            # the data the dashboards read is served (Codex round 3, gap 1): the newest run's samples and the coverage set, fetched by the page
            newest_run = json.loads((data / "runs.json").read_text())["rows"][0]["run"]
            loads = page.evaluate("""async (urls) => Promise.all(urls.map(async u => { try { const r = await fetch(u); const j = r.ok ? await r.json() : null;
                return [u, r.status, j && Array.isArray(j.rows) ? j.rows.length : (Array.isArray(j) ? j.length : -1)]; } catch (e) { return [u, String(e), -1]; } }))""",
                                  [f"/data/{DEP}/runs/{newest_run}/samples.json", f"/data/{DEP}/coverage.json"])
            check(all(status == 200 and n > 0 for _u, status, n in loads), f"the newest run's samples and coverage.json load in the browser ({loads})")
            shell_checks(page, "home at 1280")
            # the types lead the home, measured as drawn (2026-11-11): their tiles sit above the deployments', each one visible
            placed = page.evaluate("""() => { const top = (s) => { const el = document.querySelector(s); return el ? el.getBoundingClientRect().top : null; };
                const seen = [...document.querySelectorAll('#c-types a.tile')].filter(a => { const b = a.getBoundingClientRect(); return b.width > 40 && b.height > 40; }).length;
                return {types: top('#c-types'), deployments: top('#c-deployments'), seen}; }""")
            n_types = home_type_count()
            check(placed["types"] is not None and placed["deployments"] is not None and placed["types"] < placed["deployments"] and placed["seen"] == n_types,
                  f"the home draws all {n_types} type tiles above the deployments ({placed})")
            clear = page.evaluate("""() => { const f = document.querySelector('header.top form.find').getBoundingClientRect();
                return [...document.querySelectorAll('header.top .quick > a')].map(a => { const b = a.getBoundingClientRect();
                    return [a.textContent.trim(), Math.round(b.left - f.right), b.width > 0]; }); }""")
            check(len(clear) == 3 and all(gap >= 0 and shown for _t, gap, shown in clear),
                  f"at 1280 px the bar shows Models, Routines and Parameters right of the search, none under it ({clear})")
            tiles = page.evaluate("[...document.querySelectorAll('.groups .tile .tn')].map(t => t.textContent.trim())")
            check("One Dof Test Rack" in tiles and sum(1 for t in tiles if t.startswith("CAN ")) == 8,
                  f"the home is tiles of deployments and stations ({len(tiles)} tiles: {tiles[:3]}…)")
            # WHY changed (data-ui 006e9d5): the home's matrix is data-ui's gate_matrix once the kit loads (the static one is its
            # fallback), so its cells are read as data-ui draws them ([role=gridcell] data-state under its row and column headers)
            served = {(c["device"], c["gate"].split()[0]): c["verdict"] for c in json.loads((data / "gates.json").read_text())["rows"]}
            soft_wait(page, "() => document.querySelectorAll('#where [role=grid] [role=gridcell]').length >= 88")
            page.wait_for_timeout(500)
            home_m = page.evaluate(MATRIX_JS, ["#where", "Stations × gates"])
            cells = [(r["label"], c["column"], c["state"]) for r in (home_m or {}).get("rows", []) for c in r["cells"] if not c["na"]]
            check(len(cells) == len(served) and all(served.get((d, g)) == v for d, g, v in cells),
                  f"the home's Where it fails matrix shows every gate cell with its verdict ({len(cells)} of {len(served)})")
            matrix_check(home_m, served, "the home")
            still("1b-home-gate-matrix")
            handle = page.locator("nav.choose[data-resizable]")
            w0 = handle.evaluate("el => el.getBoundingClientRect().width")
            box = handle.bounding_box()
            page.mouse.move(box["x"] + box["width"] - 1, box["y"] + 40)
            grip = page.evaluate("""(x) => { const el = document.elementFromPoint(x, %d); return el ? el.className || el.tagName : null; }""" % int(box["y"] + 40), box["x"] + box["width"] - 1)
            page.mouse.down()
            page.mouse.move(box["x"] + box["width"] + 119, box["y"] + 40, steps=8)
            page.mouse.up()
            w1 = handle.evaluate("el => el.getBoundingClientRect().width")
            check(abs((w1 - w0) - 120) < 4, f"the home's Choose column is data-resizable: dragged 120 px wider ({w0:.0f} -> {w1:.0f} px; grip {grip})")
            page.evaluate("localStorage.clear()")

            # 2. the search: a station suggestion, then the results page
            page.click("#site-q")
            page.keyboard.type("CAN 12")
            page.wait_for_selector("#sm .sm-typed a.sg", timeout=10000)
            hrefs = page.evaluate("[...document.querySelectorAll('#sm .sm-typed a.sg')].map(a => [a.getAttribute('href'), a.textContent])")
            check(any(h == f"/{DEP}/can12/" for h, _t in hrefs) and any("/runs/" in h for h, _t in hrefs),
                  f"typing 'CAN 12' suggests the station and its runs ({[h for h, _t in hrefs][:4]})")
            still("2-search")
            page.keyboard.press("Enter")
            page.wait_for_url(re.compile(r"/search/\?q=CAN"), timeout=20000)
            page.locator("data-views tbody tr, data-views .dv-row, data-views [role=row]").first.wait_for(timeout=30000)
            page.wait_for_timeout(1200)
            texts = page.evaluate("[...document.querySelectorAll('data-views tbody tr')].slice(0, 12).map(r => r.textContent)")
            check(len(texts) > 0 and all("CAN 12" in t for t in texts), f"Enter opens /search/ with the runs of CAN 12 ({len(texts)} rows checked)")

            # 3. home -> the deployment (a tile), its record page and tabs
            page.goto(f"{base}/")
            page.locator(".groups .tile", has_text="One Dof Test Rack").first.click()
            page.wait_for_url(re.compile(rf"/{DEP}/$"), timeout=20000)
            check(page.url.endswith(f"/{DEP}/"), "the home's deployment tile opens the One Dof Test Rack")
            dep_tabs = page.evaluate("[...document.querySelectorAll('nav.tabs [role=tab]')].map(t => t.textContent.trim())")
            check(dep_tabs[:5] == ["Runs", "Gates", "Why it fails", "Coverage", "Evidence"], f"the deployment is a record page with tabs ({dep_tabs})")
            shell_checks(page, "deployment")

            # 4. runs, newest first (the Runs tab)
            runs = panel(page, "Runs · newest first")
            runs.locator("tbody tr").first.wait_for(timeout=30000)
            page.wait_for_timeout(2500)
            still("3-deployment")
            headers = [h.strip() for h in runs.locator("thead th").all_inner_texts()]
            column = next(i for i, h in enumerate(headers) if h.startswith("Started"))
            started = [cells[column].strip() for cells in runs.locator("tbody tr").evaluate_all(
                "rows => rows.map(r => [...r.querySelectorAll('td')].map(td => td.textContent))") if len(cells) > column and cells[column].strip()]
            check(len(started) >= 5 and started == sorted(started, reverse=True), f"the visible runs are newest first ({len(started)} rows: {started[0]} ... {started[-1]})")

            # 5. the gates (was the gates layer switch): the Gates tab shows the matrix, the Runs tab hides it again
            open_tab(page, "gates")
            matrix = panel(page, "Stations × gates")
            matrix.wait_for(timeout=30000)
            page.wait_for_timeout(2500)
            check(page.url.endswith("#gates") and matrix.is_visible(), "the Gates tab shows the station gate matrix (#gates)")
            still("4-gates")

            # 5b. data-ui 006e9d5 on the Gates tab: gate_matrix, its peek, kpi_trend against every cell, rollup_tree
            with guard("the Gates tab's gate views"):
                wait_view(page, "Stations × gates", "s.querySelectorAll('[role=gridcell]').length >= 88")
                page.wait_for_timeout(500)
                matrix_check(page.evaluate(MATRIX_JS, ["[role=tabpanel][data-tab=gates]", "Stations × gates"]), served, "the deployment's Gates tab")
                page.locator("[role=tabpanel][data-tab=gates] [role=gridcell][aria-label^='CAN 12 · T3']").first.click()
                soft_wait(page, f"() => !!({PEEK_JS})()", timeout=10000)
                peek = page.evaluate(PEEK_JS) or {}
                still("4b-gate-peek")
                check("T3" in (peek.get("text") or "") and "fail" in (peek.get("text") or "") and (peek.get("link") or "").endswith("/analysis/why-it-fails/#can12-T3"),
                      f"a matrix cell opens its gate in the side peek, its why one link away (CAN 12 T3: link {peek.get('link')})")
                page.keyboard.press("Escape")
                history = acceptance_history()
                wait_view(page, "Gate cells passing", "!!s.querySelector('data-kpi .dv-kpi-history .dv-view-chart')")
                page.wait_for_timeout(800)
                rack_card = (page.evaluate(KPI_JS, "Gate cells passing") or [{}])[0]
                want_rack = [sum(1 for v in cells_.values() if v == "pass") for _p, _d, cells_ in history]
                check(rack_card.get("points") == want_rack and re.search(rf"\b{want_rack[-1]}\b", rack_card.get("value") or "") and "88" in (rack_card.get("text") or "")
                      and rack_card.get("rules", 0) >= 1 and rack_card.get("width", 0) > 100,
                      f"kpi_trend: the rack's cells passing is the newest acceptance's, its trend every acceptance file's ({rack_card.get('points')} vs {want_rack}), "
                      f"88 cells its target ({rack_card.get('value')!r}, {rack_card.get('rules')} target rule, {rack_card.get('width', 0):.0f} px wide)")
                station_cards = page.evaluate(KPI_JS, "Passing per station · history") or []
                order = ["CAN 1", "CAN 4", "CAN 11", "CAN 12", "CAN 13", "CAN 14", "CAN 15", "CAN 21"]
                want_station = {dev: [sum(1 for (d, _g), v in cells_.items() if d == dev and v == "pass") for _p, _d, cells_ in history] for dev in order}
                check({c.get("label"): c.get("points") for c in station_cards} == want_station and all("target 11" in c.get("text", "") for c in station_cards),
                      f"kpi_trend per station: 8 cards, each its station's cells passing per acceptance file against its 11 cells ({len(station_cards)} cards)")
                wait_view(page, "The rack", "s.querySelectorAll('td[data-col=worst] .dv-state').length > 0")
                page.wait_for_timeout(500)
                tree = page.evaluate(TREE_JS, "The rack") or []
                gate_rows = json.loads((data / "gates.json").read_text())["rows"]
                dev_rows = json.loads((data / "devices.json").read_text())["rows"]
                # WHY adapters, not plates (ruler change, named; Zach, PROJECT - Sim2Real, Nov 5 2026: each deployment's tree is like
                # RobotDx's entity tree, host -> adapter -> board): the rack's middle level is each fdcanusb the record wires its boards to
                _entry, adapter_of = rack_layout(REPO / "app" / "registry.json")
                plate = lambda device: f"fdcanusb {adapter_of[device]}"  # noqa: E731
                worst_dev = {d["device"]: max(RANK[g["verdict"]] for g in gate_rows if g["device"] == d["device"]) for d in dev_rows}
                want_tree = {"One Dof Test Rack": max(worst_dev.values())}
                for d in dev_rows:
                    want_tree[plate(d["device"])] = max(want_tree.get(plate(d["device"]), 0), worst_dev[d["device"]])
                got_tree = {}
                for r in tree:
                    label = re.sub(r"^[▾▸]\s*", "", r["label"])
                    key = label.split(" · ")[0] if label.startswith("CAN ") else re.sub(r"\d+$", "", label)  # a group's row ends in its count
                    got_tree[key] = r["word"]
                want_words = {**{k: RANK_WORD[v] for k, v in want_tree.items()}, **{k: RANK_WORD[v] for k, v in worst_dev.items()}}
                check(got_tree == want_words and all(r["glyph"] and r["shown"] for r in tree),
                      f"rollup_tree: the rack, its adapters and stations each show the worst gate under them, word and glyph ({len(tree)} rows; "
                      f"differ {sorted(k for k in want_words if got_tree.get(k) != want_words[k])[:4]})")
                # each node's match in numbers too: the cells passing of every cell under it (data-ui's roll-up: Sum and Count of passes)
                cols = page.evaluate(ROLLUP_COLS_JS, "The rack") or []
                acc = {(f"CAN {can}", g["id"]): g["status"] for can, st in doc["stations"].items() for g in st["gates"]}
                under = lambda key: [d for d in adapter_of if key in (d, plate(d), "One Dof Test Rack")]  # noqa: E731
                want_cols = {key: (sum(1 for (d, _g), v in acc.items() if d in under(key) and v == "pass"), sum(1 for (d, _g) in acc if d in under(key)))
                             for key in want_tree.keys() | set(adapter_of)}
                got_cols = {}
                for r in cols:
                    label = re.sub(r"^[▾▸]\s*", "", r["label"])
                    key = label.split(" · ")[0] if label.startswith("CAN ") else re.sub(r"\d+$", "", label)
                    got_cols[key] = (int(float(r["passing"] or -1)), int(float(r["cells"] or -1)))
                check(got_cols == want_cols, f"rollup_tree: every node counts the gate cells passing under it, of all of them, from the newest acceptance "
                                             f"(differ {sorted((k, got_cols.get(k), v) for k, v in want_cols.items() if got_cols.get(k) != v)[:3]})")
                still("4c-gates-trend-rollup")
            open_tab(page, "runs")
            page.wait_for_timeout(800)
            check(not matrix.is_visible() and panel(page, "Runs · newest first").is_visible(), "the Runs tab hides the gate matrix again")

            # WHY: Zach (2026-10-29): "The filter bar should always be on the left hand side" - measured, not class-asserted
            rail_side = page.evaluate("""() => { const d = [...document.querySelectorAll('data-dashboard .dd-body.dd-has-rail')]
                .find(b => b.offsetParent); const r = d.querySelector(':scope > .dd-rail').getBoundingClientRect();
                return {rail_right: r.right, panels_left: d.querySelector(':scope > .dd-main').getBoundingClientRect().left}; }""")
            check(rail_side["rail_right"] <= rail_side["panels_left"] + 1,
                  f"the filter rail sits left of the panels (rail ends {rail_side['rail_right']:.0f} px, panels start {rail_side['panels_left']:.0f} px)")

            count_js = """(p, rgb) => { let n = 0; for (const c of p.querySelectorAll('canvas')) { let d; try { d = c.getContext('2d').getImageData(0, 0, c.width, c.height).data; } catch { continue; }
                for (let i = 0; i < d.length; i += 4) if (Math.abs(d[i] - rgb[0]) + Math.abs(d[i + 1] - rgb[1]) + Math.abs(d[i + 2] - rgb[2]) < 40 && d[i + 3] > 200) n++; } return n; }"""
            # 5c. PEP 0010 P3 (CONTRACT §33): one run's samples load on a pick, a row click picks, Back and Forward restore the pick and t
            with guard('P3 navigation on the Runs tab'):
                sample_reqs: list[str] = []
                page.on("request", lambda r: sample_reqs.append(r.url) if re.search(r"/runs/[^/]+/samples\.json", r.url) else None)
                page.goto(f"{base}/{DEP}/")
                page.wait_for_load_state("load")
                runs_panel = panel(page, "Runs · newest first")
                runs_panel.locator("tbody tr").first.wait_for(timeout=30000)
                page.wait_for_timeout(1500)
                DASH = "document.querySelector('[role=tabpanel][data-tab=runs] data-dashboard')"
                waiting = page.evaluate(f"() => {{ const s = ({VIEW_JS})('Angle · the picked run'); return s ? s.getAttribute('data-wait') : 'no panel'; }}")
                check(waiting == "pick" and not sample_reqs, f"nothing picked: the picked-run panel asks for a pick (data-wait {waiting!r}) and no run's samples are read ({len(sample_reqs)})")
                run_rows = runs_panel.locator("tbody tr")
                ids = []
                for i in (0, 2):
                    before_n = len(sample_reqs)
                    run_rows.nth(i).locator("td").first.click()
                    soft_wait(page, f"() => {{ const c = {DASH}.clock; return !!c && c.end !== null && c.end !== undefined && c.end !== Infinity; }}")
                    page.wait_for_timeout(1200)
                    picked = page.evaluate(f"() => Object.values({DASH}.state.select).flatMap((s) => s.values || [])")
                    ids.append(picked[0] if len(picked) == 1 else None)
                    fetched = [u.rsplit("/runs/", 1)[1].split("/")[0] for u in sample_reqs[before_n:]]
                    if i == 0:
                        first_fetch = fetched
                        page.evaluate(f"() => {{ const c = {DASH}.clock; c.pause(); c.seek(Math.round((c.start + 0.4 * (c.end - c.start)) * 1000) / 1000); }}")
                        page.wait_for_timeout(800)
                        t_a = page.evaluate(f"() => {DASH}.clock.t")
                span = lambda run: (lambda ts: [min(ts), max(ts)])([r["t"] for r in json.loads((data / "runs" / run / "samples.json").read_text())["rows"]])  # noqa: E731
                clock = page.evaluate(f"() => {{ const c = {DASH}.clock; return [c.start, c.end, c.t]; }}")
                check(None not in ids and ids[0] != ids[1] and first_fetch == [ids[0]] and fetched == [ids[1]] and abs(clock[0] - span(ids[1])[0]) < 1e-6
                      and abs(clock[1] - span(ids[1])[1]) < 1e-6,
                      f"a runs-table row click picks the run and reads only its samples (fetched {first_fetch} then {fetched}); the clock spans its t ({clock[:2]} vs {span(ids[1]) if ids[1] else '?'})")
                angle_pick = panel(page, "Angle · the picked run")
                blue = angle_pick.evaluate(count_js, [0x2a, 0x78, 0xd6]) if angle_pick.count() else 0
                still("4d-picked-run")
                check(ids[1] is not None and ids[1] in unquote(page.url) and blue > 50, f"the URL names the pick and the picked run's angle is drawn, real in blue ({blue} blue px)")
                n_fetch = len(sample_reqs)
                page.go_back()
                page.wait_for_timeout(2500)
                back = page.evaluate(f"() => {{ const c = {DASH}.clock; return [Object.values({DASH}.state.select).flatMap((s) => s.values || []), c.start, c.end, c.t]; }}")
                check(back[0] == [ids[0]] and abs(back[1] - span(ids[0])[0]) < 1e-6 and abs(back[2] - span(ids[0])[1]) < 1e-6 and abs(back[3] - t_a) < 1e-3
                      and len(sample_reqs) == n_fetch,
                      f"Back restores the first pick and its t ({back[0]}, t {back[3]} vs {t_a}; its file not fetched again: {len(sample_reqs) - n_fetch} new)")
                page.go_forward()
                page.wait_for_timeout(2500)
                fwd = page.evaluate(f"() => {{ const c = {DASH}.clock; return [Object.values({DASH}.state.select).flatMap((s) => s.values || []), c.start, c.end]; }}")
                check(fwd[0] == [ids[1]] and abs(fwd[2] - span(ids[1])[1]) < 1e-6, f"Forward restores the second pick ({fwd[0]})")
            page.goto(f"{base}/{DEP}/")
            page.wait_for_load_state("load")
            panel(page, "Runs · newest first").locator("tbody tr").first.wait_for(timeout=30000)
            page.wait_for_timeout(1500)

            # 6. a run with models, from its Open link
            page.locator(".dd-rail label", has_text="real + 4 models").first.click()
            page.wait_for_timeout(1500)
            link = panel(page, "Runs · newest first").locator("a[href*='/runs/']").first
            link.scroll_into_view_if_needed()
            href = link.get_attribute("href")
            link.click()
            page.wait_for_url(re.compile(rf"/{DEP}/runs/"), timeout=20000)
            check("t2~heldout" in page.url, f"a run with models opens ({href})")
            run_tabs = page.evaluate("[...document.querySelectorAll('nav.tabs [role=tab]')].map(t => t.textContent.trim())")
            check(run_tabs == ["Playback", "Gates", "Why it fails", "Diagnostics", "Evidence"], f"the run page's tabs ({run_tabs})")
            crumbs = page.evaluate("[...document.querySelectorAll('.trail nav.crumbs a:not(.back)')].map(a => a.textContent.trim())")
            check(crumbs[:2] == ["Home", "One Dof Test Rack"] and re.fullmatch(r"CAN \d+", crumbs[2] or "") and len(crumbs) == 4,
                  f"the run's trail is Home › deployment › station › run ({' › '.join(crumbs)})")
            angle = panel(page, "Angle · real vs models")
            angle.locator(".dv-timeseries-key").first.wait_for(timeout=30000)
            page.wait_for_timeout(2000)
            still("5-run-playback")
            keys = angle.locator(".dv-timeseries-key").evaluate_all(
                "ks => ks.map(k => ({name: k.textContent.trim(), color: getComputedStyle(k.querySelector('i')).getPropertyValue('--dv-ts-c') || getComputedStyle(k.querySelector('i')).backgroundColor}))")
            real = [k for k in keys if k["name"] == "real"]
            sims = [k for k in keys if k["name"].startswith("twin")]
            check(len(real) == 1 and REAL_HUES[0] <= hue(real[0]["color"])[0] <= REAL_HUES[1], f"the real swatch is blue ({real[0]['color'] if real else None})")
            check(len(sims) >= 2 and all(SIM_HUES[0] <= hue(k["color"])[0] <= SIM_HUES[1] and hue(k["color"])[1] > 0.35 for k in sims),
                  "every model swatch is orange (" + ", ".join(f"{k['name']} {k['color']}" for k in sims) + ")")

            key = angle.locator(".dv-legend-key[data-legend-series='twin D · LuGre']").first
            twin_d = (0xeb, 0x68, 0x34)
            shown_px = angle.evaluate(count_js, list(twin_d))
            key.click()
            page.wait_for_timeout(600)
            hidden = angle.evaluate(count_js, list(twin_d))
            pressed = key.get_attribute("aria-pressed")
            key.click()
            page.wait_for_timeout(600)
            back = angle.evaluate(count_js, list(twin_d))
            check(pressed == "false" and back > 50 and hidden < 0.1 * back and key.get_attribute("aria-pressed") == "true",
                  f"a legend click hides the series and a second shows it (twin D pixels {shown_px} -> {hidden} -> {back})")

            measure_js = """async ([png, colours]) => {
                const img = new Image(); img.src = 'data:image/png;base64,' + png; await img.decode();
                const c = document.createElement('canvas'); c.width = img.width; c.height = img.height;
                const g = c.getContext('2d'); g.drawImage(img, 0, 0); const d = g.getImageData(0, 0, c.width, c.height).data;
                const bg = [d[0], d[1], d[2]]; const near = (i, rgb, tol) => Math.abs(d[i] - rgb[0]) + Math.abs(d[i + 1] - rgb[1]) + Math.abs(d[i + 2] - rgb[2]) < tol;
                const out = {ink: 0}; for (const k of Object.keys(colours)) out[k] = 0;
                for (let i = 0; i < d.length; i += 4) { const x = (i / 4) % c.width, y = Math.floor(i / 4 / c.width);
                  if (x > 0.75 * c.width && y < 0.3 * c.height) continue;
                  if (!near(i, bg, 24)) out.ink++; for (const [k, rgb] of Object.entries(colours)) if (near(i, rgb, 60)) out[k]++; }
                return out; }"""
            page.evaluate("history.replaceState(null, '', '#t=4'); dispatchEvent(new HashChangeEvent('hashchange'))")
            page.wait_for_timeout(1000)
            for title in ("Output link · 3D in its joint frame", "Output link · top (down the joint axis)"):
                p3 = panel(page, title)
                p3.scroll_into_view_if_needed()
                p3.locator("canvas").first.wait_for(timeout=30000)
                page.wait_for_timeout(1500)
                canvas = max(p3.locator("canvas").all(), key=lambda c: (c.bounding_box() or {"width": 0})["width"] * (c.bounding_box() or {"height": 0})["height"])
                png = base64.b64encode(canvas.screenshot()).decode()
                found = page.evaluate(measure_js, [png, {"real": [0x2a, 0x78, 0xd6], "model": [0xeb, 0x68, 0x34]}])
                bb = canvas.bounding_box()
                check(found["ink"] > 0.002 * bb["width"] * bb["height"] and found["real"] > 20 and found["model"] > 20,
                      f"{title}: a non-blank canvas with a real (blue) and a model (orange) series drawn ({found})")
            still("5b-trajectory3d")

            # 6b. threshold_band and path_overlay on the run (CONTRACT §35): T4's stop allocation and T2's 1.5x floor drawn as the
            # station's limits, per series; the output link coloured by its distance from the target, T4 at the marker as a tube
            with guard("the run's limits and path overlay"):
                slug = re.search(r"/runs/([^/]+)/", page.url).group(1)
                device = next(r["device"] for r in json.loads((data / "runs.json").read_text())["rows"] if r["run"] == slug)
                t4_text = next(g["target"] for g in json.loads((data / "gates.json").read_text())["rows"] if g["device"] == device and g["gate"].startswith("T4"))
                t4 = float(re.search(r"p90\s*<=\s*([\d.]+)\s*mrad", t4_text).group(1))
                t2 = next(g["error_hi"] for g in json.loads((data / "run_gates.json").read_text())["rows"]
                          if g["device"] == device and g["diagnostic"] == "stock.model_error" and g.get("error_hi"))
                for title, lim, what in (("Error against the target (target − each)", t4, "T4's stop allocation"),
                                         ("Model error against real (real − model)", t2, "T2's 1.5× floor")):
                    target_panel = panel(page, title)
                    target_panel.scroll_into_view_if_needed()
                    wait_view(page, title, "!!s.querySelector('.dv-view-timeseries') && !!s.querySelector('.dv-view-timeseries').vegaView")
                    page.wait_for_timeout(1200)
                    g = page.evaluate(GUIDES_JS, title) or {}
                    limits_drawn = g.get("limits") or []
                    series = {x["series"] for x in limits_drawn}
                    per_series_ok = bool(series) and all({round(x["value"], 6) for x in limits_drawn if x["series"] == s_} == {round(-lim, 6), round(lim, 6)} for s_ in series)
                    inside = all(0 <= x["py"] <= g.get("height", 0) for x in limits_drawn)
                    check(per_series_ok and inside and g.get("zones", 0) > 0,
                          f"threshold_band on {title!r}: {what} ±{lim:.4g} mrad drawn per series ({len(series)} series, {len(limits_drawn)} limit points, "
                          f"{g.get('zones')} zone points, every limit's y inside the plot: {inside})")
                still("5c-run-limits")
                p3d = panel(page, "Output link · distance from the target")
                p3d.scroll_into_view_if_needed()
                wait_view(page, "Output link · distance from the target", "!!s.querySelector('.dv-scene3d') && !!s.querySelector('.dv-scene3d').scene3d && s.querySelector('.dv-scene3d').scene3d.renders() > 0")
                page.wait_for_timeout(1500)
                sc = page.evaluate(SCENE_JS, "Output link · distance from the target") or {}
                ov, tube = sc.get("overlay") or {}, sc.get("tube") or {}
                poses = [r for r in json.loads((data / "runs" / slug / "poses.json").read_text())["rows"] if r["body"] == "marker_100mm" and r["source"] == "real"]
                errs = [r["err_mm"] for r in poses if r.get("err_mm") is not None]
                check(ov.get("color") == "err_mm" and len(ov.get("segments") or []) > 10 and errs and abs(ov.get("min", -1) - min(errs)) < 1e-9 and abs(ov.get("max", -1) - max(errs)) < 1e-9,
                      f"path_overlay colour: the paths are painted by err_mm over its drawn range ({len(ov.get('segments') or [])} segments, "
                      f"{ov.get('min')}..{ov.get('max')} vs the poses' {min(errs) if errs else None}..{max(errs) if errs else None} mm)")
                check(tube.get("radius") is not None and abs(tube["radius"] - round(t4 * 0.1, 4)) < 1e-9 and len(tube.get("rings") or []) >= 2
                      and f"± {round(t4 * 0.1, 4):g} mm" in sc.get("text", ""),
                      f"path_overlay tolerance: T4's {t4:g} mrad at the 100 mm marker is the target's tube (radius {tube.get('radius')} mm, {len(tube.get('rings') or [])} rings, legend '± … mm')")
                still("5d-path-overlay")
            angle.scroll_into_view_if_needed()

            readout = page.locator(".dv-pb-time").first
            before = readout.inner_text()
            playhead = angle.locator("[data-playhead]").first
            x0 = playhead.bounding_box()["x"] if playhead.count() else None
            page.locator("button[aria-label*='Play' i]").first.click()
            page.wait_for_timeout(1800)
            after = readout.inner_text()
            x1 = playhead.bounding_box()["x"] if playhead.count() else None
            t_before, t_after = (float(re.match(r"[\d.]+", text).group()) for text in (before, after))
            check(t_after > t_before + 0.5, f"Play moves the clock ({before} -> {after})")
            check(x0 is not None and x1 is not None and x1 > x0 + 20, f"the playhead moves on the angle chart (x {x0} -> {x1})")
            page.locator("button[aria-label*='Pause' i]").first.click()

            # 7. the run's Gates and Diagnostics tabs (was the run's gates layer)
            run_slug = re.search(r"/runs/([^/]+)/", page.url).group(1)
            run_dir = data / "runs" / run_slug
            open_tab(page, "gates")
            page.wait_for_timeout(400)
            gate_cells = page.evaluate("[...document.querySelectorAll('[data-tab=gates] [data-verdict]')].length")
            check(gate_cells >= 11, f"the run's Gates tab shows its station's gate cells ({gate_cells})")
            still("6-run-gates")
            open_tab(page, "diagnostics")
            dx_rows = page.evaluate("document.querySelectorAll('[data-tab=diagnostics] table.s2r-dx tbody tr').length")
            want_dx = len(json.loads((run_dir / "diagnostics.json").read_text())["rows"])
            check(dx_rows == want_dx and want_dx > 0, f"the run's Diagnostics tab lists every diagnostic of this run ({dx_rows} of {want_dx})")
            still("7-run-diagnostics")

            # 8. why it fails: one row per gate cell the newest acceptance does not pass, explained without scrolling sideways
            page.goto(f"{base}/{DEP}/#why")
            why = panel(page, "Why it fails")
            why.locator("tbody tr").first.wait_for(timeout=30000)
            page.wait_for_timeout(1500)
            why.scroll_into_view_if_needed()
            still("8-why-it-fails")
            open_cells = {(f"CAN {can}", g["id"]) for can, st in doc["stations"].items() for g in st["gates"] if g["status"] != "pass"}
            rows = json.loads((data / "why.json").read_text())["rows"]
            listed = {(r["device"], r["gate_id"]) for r in rows if r["status"] != "pass"}
            check(listed == open_cells and all(r.get("next") and r.get("why") and r.get("measured") for r in rows),
                  f"Why it fails has one row per cell {path.name} does not pass ({len(listed)} of {len(open_cells)}), each with a number, a why and a next step")
            check(("CAN 12", "T3") in listed and next(r for r in rows if (r["device"], r["gate_id"]) == ("CAN 12", "T3"))["status"] == "fail",
                  "CAN 12 T3 is listed as a fail (the stale acceptance had it passing)")
            check(sum(1 for r in rows if r["next"].startswith("blocked on Zach")) > 0 and any(r.get("floor_rules") and "the gates use the pooled floor" in r["floor_rules"] for r in rows),
                  "rows name what is blocked on Zach, and the floor rule in force where the verdict depends on it (pooled, the 2026-11-04 default)")
            for width in (1280, 390):
                page.set_viewport_size({"width": width, "height": 900})
                page.wait_for_timeout(1200)
                why.scroll_into_view_if_needed()
                page.wait_for_timeout(800)
                boxes = why.locator("tbody td").evaluate_all(
                    "tds => tds.filter(td => td.textContent.includes('Why:')).slice(0, 6).map(td => { const r = td.getBoundingClientRect(); return [r.left, r.right, innerWidth]; })")
                check(len(boxes) >= 3 and all(left >= 0 and right <= vw + 0.5 for left, right, vw in boxes),
                      f"at {width} px the explanation cells sit inside the viewport ({[(round(a), round(b)) for a, b, _ in boxes[:3]]}, width {boxes[0][2] if boxes else '?'})")
                if width == 390:
                    still("8c-why-390")
            page.set_viewport_size({"width": 1280, "height": 900})
            page.wait_for_timeout(1000)
            evidence_text = panel(page, "Evidence files").inner_text()
            check(path.name in evidence_text.replace("…", "") or doc["generated_at"] in evidence_text,
                  f"the page names its gates' source and date ({path.name}, {doc['generated_at']})")
            panel(page, "Caveats").scroll_into_view_if_needed()
            caveat_text = panel(page, "Caveats").inner_text()
            check(all(x in caveat_text for x in ("1.72×", "2.28×", "The gates use the safer pick")),
                  "the caveats name the pick rules on CAN 11 with both numbers (safer 1.72×, declared 2.28×) and the rule in force (safer, the 2026-11-04 default)")
            gains = {r["session"]: r["gains"] for r in json.loads((data / "runs.json").read_text())["rows"] if r["device"] == "CAN 11"}
            steps = ("can11_hold_kp100", "can11_hold_kp150", "can11_hold_kp200", "can11_hold_il0.25", "can11_hold_il0.5")
            check(all(s in gains for s in steps) and len({gains[s] for s in steps}) == 5,
                  "the 10-29 CAN 11 gain steps each show their own board gains (" + "; ".join(gains.get(s, "?") for s in steps) + ")")
            # a row with a worst window opens that run's playback there (the Playback tab, its clock at the window)
            expected = next(r for r in rows if r["gate_id"] == "T2" and r.get("page") and "tr=" in r["page"])
            t0, t1 = (float(x) for x in re.search(r"tr=([\d.]+),([\d.]+)", expected["page"]).groups())
            why.scroll_into_view_if_needed()
            cell = why.locator("tbody td", has_text=re.compile(rf"^\s*T2 fidelity — {expected['status']}")).filter(has_text=expected["measured"].split(" ·")[0]).first
            cell.click()
            worst = re.search(r"/runs/([^/]+)/", expected["page"]).group(1)
            page.wait_for_url(re.compile(re.escape(worst)), timeout=20000)
            readout = page.locator(".dv-pb-time").first
            readout.wait_for(timeout=30000)
            page.wait_for_timeout(2500)
            now = float(re.match(r"[\d.]+", readout.inner_text()).group())
            check(abs(now - t0) < 0.05 and page.locator("[role=tabpanel][data-tab=playback]").get_attribute("hidden") is None,
                  f"{expected['device']} T2 opens its worst held-out window on the Playback tab ({worst}, clock {now:.2f} s, window {t0:.2f}-{t1:.2f} s)")
            still("9-why-run")
            open_tab(page, "why")
            torque = panel(page, "Torque gap by term family")
            torque.wait_for(timeout=30000)
            page.wait_for_timeout(2500)
            check(torque.locator("canvas, svg").count() > 0 and panel(page, "Move error by phase").count() == 1,
                  "the run's Why it fails tab shows the station's residual-decomposition plots")
            still("10-run-why")

            # 8a. CAN 11's T4 and T7 rows on the Why it fails page, read as the browser draws them (Codex round 5, gaps 1 and 3)
            page.goto(f"{base}/analysis/why-it-fails/#can11-T4")
            page.wait_for_load_state("load")
            drawn_rows = {}
            for gid in ("T4", "T7"):
                art = page.locator(f"article#can11-{gid}")
                art.wait_for(timeout=30000)
                art.scroll_into_view_if_needed()
                drawn_rows[gid] = art.inner_text()
                if args.record:
                    art.screenshot(path=str(args.record / f"11-why-can11-{gid}.png"))
            t4, t7 = drawn_rows["T4"], drawn_rows["T7"]
            # ruler changed 2026-11-05 (rack leftovers): T4 is graded under ff_fb (its words name that grade, not the 10-29 plan's
            # demand against the 2.64 N.m allowance); intent stands: no "no runner path", gravity only as an amplitude, never "exceeds"
            check(not NO_RUNNER_PATH.search(t4 + t7) and "ff_fb" in t4 and "3.13" in t4
                  and "4.66 N.m in amplitude" in t7 and "exceeds" not in t4 + t7,
                  "the browser draws CAN 11 T4 with its ff_fb grade (3.13 mrad) and T7 "
                  "with 4.66 N.m as gravity's amplitude, never a cap it exceeds")

            # 8b. a station's Schedule tab (2026-10-29, bam_rack_twin.schedule): the plan before anything runs - targets grey dashed,
            # the twin's orange model curve, coverage heatmaps train vs held-out, and the run commands; every run "not run yet"
            sched_dir = data / "schedule" / "can11"
            summary = json.loads((sched_dir / "summary.json").read_text())
            check(summary["schema"] == "bam_rack_twin.schedule/1" and summary["station"] == "can11" and summary["status"] == "not run yet",
                  f"CAN 11's schedule is served beside the deployment's data ({summary['trajectories']} trajectories, {summary['runs']} runs, not run yet)")
            sys.path.insert(0, str(REPO / "vendor" / "data-ui" / "dist" / "python"))
            import data_ui_base  # noqa: PLC0415
            view = data_ui_base.loads((out / "views" / "station-schedule.base").read_text())
            planned = next(v for v in view["views"] if v["name"] == "Planned trajectories")
            dash = planned["chart"]["encoding"]["strokeDash"]
            colors = planned["chart"]["encoding"]["color"]["scale"]
            check(dash["field"] == "series" and colors["domain"][0] == "target" and colors["range"][0] == "#8b9099"
                  and all(r == "var(--data-series-2)" or "data-series-2" in r for r in colors["range"][1:]),
                  "the planned trajectories draw the target grey dashed and each model orange (the site's colour convention)")
            page.goto(f"{base}/{DEP}/can11/")
            page.wait_for_load_state("load")
            st_tabs = page.evaluate("[...document.querySelectorAll('nav.tabs [role=tab]')].map(t => t.textContent.trim())")
            check("Schedule" in st_tabs, f"CAN 11's station page has a Schedule tab ({st_tabs})")
            open_tab(page, "schedule")
            sched = page.locator("[role=tabpanel][data-tab=schedule]")
            commands = sched.locator(".s2r-commands pre")
            n_commands = commands.count()
            texts = commands.all_inner_texts()
            check(n_commands == len(summary["commands"]) and all("--plan /" in t and "\n" not in t.strip() for t in texts),
                  f"the Schedule tab lists one one-line run command per plan ({n_commands} of {len(summary['commands'])})")
            check(sched.get_by_text("not run yet").count() > 0 and sched.locator(".s2r-commands [data-runner=runnable]").count() >= 1
                  and sched.locator(".s2r-commands [data-runner=unsupported]").count() >= 1,
                  "the Schedule tab says the schedule has not run yet, and which plans the runner can play today")
            if args.record:
                sched.locator(".s2r-commands").first.scroll_into_view_if_needed()
                sched.locator(".s2r-commands").first.screenshot(path=str(args.record / "12-schedule-commands.png"))
                page.screenshot(path=str(args.record / "12b-schedule-tab.png"), full_page=False)
            heat = {name: panel(page, name) for name in ("Coverage · q × qd · train", "Coverage · q × qd · held-out",
                                                         "Coverage · qd × qdd · train", "Coverage · qd × qdd · held-out")}
            lines = panel(page, "Planned trajectories")
            lines.wait_for(timeout=30000)
            for item in heat.values():
                item.wait_for(timeout=30000)
            page.wait_for_timeout(3000)
            drawn = {name: item.locator("canvas, svg").count() > 0 and item.evaluate("el => el.getBoundingClientRect().height") > 120 for name, item in heat.items()}
            check(all(drawn.values()) and lines.locator("canvas, svg").count() > 0,
                  f"the planned trajectories and four coverage heatmaps are drawn ({drawn})")
            boxes = {name: item.evaluate("el => { const b = el.getBoundingClientRect(); return [b.left, b.right, b.top]; }") for name, item in heat.items()}
            side = boxes["Coverage · q × qd · train"][1] <= boxes["Coverage · q × qd · held-out"][0] + 1 and \
                abs(boxes["Coverage · q × qd · train"][2] - boxes["Coverage · q × qd · held-out"][2]) < 2
            check(side, f"train and held-out coverage sit side by side, train left ({boxes['Coverage · q × qd · train']} | {boxes['Coverage · q × qd · held-out']})")
            # data-ui charts draw on canvas, so the colours are measured in the pixels, not read from a legend's text
            lines.scroll_into_view_if_needed()
            page.wait_for_timeout(800)
            canvas = max(lines.locator("canvas").all(), key=lambda c: (c.bounding_box() or {"width": 0})["width"] * (c.bounding_box() or {"height": 0})["height"])
            found = page.evaluate(measure_js, [base64.b64encode(canvas.screenshot()).decode(), {"target": [0x8b, 0x90, 0x99], "model": [0xeb, 0x68, 0x34]}])
            check(found["target"] > 50 and found["model"] > 50, f"the planned trajectories draw grey target pixels and orange model pixels ({found})")
            rail = page.evaluate("""() => { const d = [...document.querySelectorAll('[data-tab=schedule] data-dashboard .dd-body.dd-has-rail')]
                .find(b => b.offsetParent); if (!d) return null; const r = d.querySelector(':scope > .dd-rail').getBoundingClientRect();
                return {rail_right: r.right, panels_left: d.querySelector(':scope > .dd-main').getBoundingClientRect().left}; }""")
            check(rail is not None and rail["rail_right"] <= rail["panels_left"] + 1,
                  f"the Schedule tab's filter rail sits left of its panels ({rail})")
            runs_panel = panel(page, "Planned runs")
            runs_panel.locator("tbody tr").first.wait_for(timeout=30000)
            row_text = runs_panel.locator("tbody tr").first.inner_text()
            check("not run yet" in row_text, f"every planned run's status reads not run yet ({row_text[:80]!r})")
            still("8b-schedule")
            # 8b'. every station with a delivered schedule (bam_rack_twin.schedule build-rack, 2026-11-04: one schedule for every servo)
            # has its own Schedule tab listing its own plans' commands, not only CAN 11
            served = sorted(p.name for p in (data / "schedule").iterdir() if (p / "summary.json").is_file())
            shown = {}
            for key in served:
                own = json.loads((data / "schedule" / key / "summary.json").read_text())
                page.goto(f"{base}/{DEP}/{key}/")
                page.wait_for_load_state("load")
                tabs_here = page.evaluate("[...document.querySelectorAll('nav.tabs [role=tab]')].map(t => t.textContent.trim())")
                if "Schedule" not in tabs_here:
                    shown[key] = "no Schedule tab"
                    continue
                open_tab(page, "schedule")
                pres = page.locator("[role=tabpanel][data-tab=schedule] .s2r-commands pre").all_inner_texts()
                shown[key] = len(pres) == len(own["commands"]) and all(f"--plan /" in t and f"/{key}/plans/" in t for t in pres)
            check(len(served) > 1 and all(v is True for v in shown.values()),
                  f"every station with a delivered schedule has a Schedule tab with its own plans' commands ({len(served)} stations: {shown})")

            # 8c. a station's Gates tab (CONTRACT §35): the run checks' evidence in the side peek, whose link lands on the run's
            # playback at its window
            with guard("CAN 12's Gates tab"):
                page.goto(f"{base}/{DEP}/can12/#gates")
                page.wait_for_load_state("load")
                rg = json.loads((data / "run_gates.json").read_text())["rows"]
                wait_view(page, "Run checks", "s.querySelectorAll('[role=gridcell][data-id]').length > 0")
                page.wait_for_timeout(800)
                cell = page.locator("[role=tabpanel][data-tab=gates] [role=gridcell][data-id][data-column='tracking error rms']").first
                cell.scroll_into_view_if_needed()
                aria = cell.get_attribute("aria-label")
                cell.click()
                soft_wait(page, f"() => {{ const p = ({PEEK_JS})(); return !!p && p.link && p.sections.length > 0 && p.sections.every((x) => x.rows !== null); }}", timeout=15000)
                page.wait_for_timeout(800)
                peek = page.evaluate(PEEK_JS) or {}
                still("8d-evidence-peek")
                link = peek.get("link") or ""
                run_of = re.search(r"/runs/([^/]+)/#t=([\d.]+)", link)
                section = next((x for x in peek.get("sections") or [] if x["name"] == "Evidence"), {})
                want_rows = sum(1 for r in rg if r["device"] == "CAN 12" and r["diagnostic"] in ("stock.model_error", "stock.tracking_error")
                                and run_of and r["run"] == unquote(run_of.group(1)))
                check(bool(run_of) and section.get("rows") == want_rows and section.get("height", 0) > 100 and peek.get("box", [0, 0])[1] > peek.get("box", [0, 0])[0],
                      f"evidence: a run-check cell ({aria}) opens the side peek with its evidence link (#t=) and the run's own checks ({section.get('rows')} of {want_rows} rows)")
                page.locator(".dv-peek a.dv-peek-link").first.click()
                page.wait_for_url(re.compile(r"/runs/"), timeout=20000)
                readout = page.locator(".dv-pb-time").first
                readout.wait_for(timeout=30000)
                page.wait_for_timeout(2500)
                now = float(re.match(r"[\d.]+", readout.inner_text()).group())
                check(run_of and abs(now - float(run_of.group(2))) < 0.05 and page.locator("[role=tabpanel][data-tab=playback]").get_attribute("hidden") is None,
                      f"the evidence link lands on the run's Playback at its window (clock {now:.3f} s vs #t={run_of.group(2) if run_of else '?'})")

            # 8d. verdict voxels on Coverage (CONTRACT §32, §35): runs per (q, qd) cell, every station on its own 24 x 24 grid over the range it ran
            with guard("the Coverage tab's voxels"):
                page.goto(f"{base}/{DEP}/#coverage")
                page.wait_for_load_state("load")
                name = "Runs per cell · every station"
                panel(page, name).scroll_into_view_if_needed()  # the scene draws once it is on screen
                wait_view(page, name, "!!s.querySelector('.dv-scene3d') && !!s.querySelector('.dv-scene3d').scene3d && !!s.querySelector('.dv-scene3d').scene3d.ramp() && s.querySelector('.dv-scene3d').scene3d.renders() > 0", timeout=60000)
                page.wait_for_timeout(1500)
                sc = page.evaluate(SCENE_JS, name) or {}
                cov = [r for r in json.loads((data / "coverage.json").read_text())["rows"] if r.get("layer") == "path" and r.get("q_deg") is not None and r.get("qd_deg_s") is not None]
                lo = {}
                for r in cov:
                    a_ = lo.setdefault(r["device"], [r["q_deg"], r["q_deg"], r["qd_deg_s"], r["qd_deg_s"]])
                    a_[0], a_[1], a_[2], a_[3] = min(a_[0], r["q_deg"]), max(a_[1], r["q_deg"]), min(a_[2], r["qd_deg_s"]), max(a_[3], r["qd_deg_s"])
                at = lambda v, a_, b_: min(23, int((v - a_) / (b_ - a_) * 24)) if b_ > a_ else 0  # noqa: E731
                per_cell = {}
                for r in cov:
                    s_ = lo[r["device"]]
                    per_cell.setdefault((at(r["q_deg"], s_[0], s_[1]), at(r["qd_deg_s"], s_[2], s_[3])), set()).add(r["run"])
                counts = {k: len(v) for k, v in per_cell.items()}
                ramp, drawn = sc.get("ramp") or {}, sc.get("cellColours") or []
                tone = sc.get("tone") or {}
                ends_ok = bool(ramp) and tone and as_hex(ramp.get("lo")) == as_hex(tone.get("bad")) and as_hex(ramp.get("hi")) == as_hex(tone.get("good"))
                check(ramp and ramp.get("domain") == [0, max(counts.values())] and len(drawn) == len(counts)
                      and sorted(c[3] for c in drawn) == sorted(counts.values()),
                      f"voxels value: runs counts the whole rack's runs per cell, every drawn cell's count equal to coverage.json's ({len(drawn)} cells drawn of "
                      f"{len(counts)}, ramp 0..{ramp.get('domain', [None, None])[1]} vs the busiest cell's {max(counts.values())} runs; {len(set(r['run'] for r in cov))} runs)")
                check(ends_ok, f"scale: verdict: few runs in the bad tone, many in the good ({ramp.get('lo')} .. {ramp.get('hi')} vs {tone.get('bad')} .. {tone.get('good')})")
                still("8e-coverage-voxels")

            # 9. the Analysis area: Why it fails as one readable report
            page.goto(f"{base}/analysis/why-it-fails/")
            report_cells = page.evaluate("[...document.querySelectorAll('.s2r-why [data-cell]')].map(r => r.dataset.cell)")
            check(set(report_cells) >= {f"{d} {g}" for d, g in open_cells} and page.locator("aside[data-resizable]").count() == 1,
                  f"Analysis › Why it fails lists every open cell ({len(set(report_cells))} rows), beside a resizable contents column")
            still("11-analysis-why")

            # 11. Types (2026-11-04, written before the area): one card per part type from type_cards/registry.py, a station links to
            # its type card, and the Servo card's Coverage tab shows CAN 11's planned coverage, the number schedule.py computes
            with guard("the Types area"):
                types_checks(page, base, still)

            # 14. the system-ID oracle on the landing page (sysid/, site/landing.py; Zach's Nov 5 examples)
            with guard("the oracle cards"):
                oracle_checks(page, base, still)

            # 15. the media (2026-11-07): the cards' renders, the run's 3D robots at the clock's t, a camera run's two videos on the clock
            with guard("the media"):
                media_browser_checks(page, base, data, media, still)
            with guard("the media components"):
                component_browser_checks(page, base, still)
            with guard("the run page's entity tree and levels"):
                run_page_browser_checks(page, base, data, media, served_tree, still)

            # 13. the deployment tree in the rail, every run flat, a run's configuration (Zach, PROJECT - Sim2Real, Nov 5 2026)
            with guard("the deployment tree in the rail"):
                tree_rail_checks(page, base, data, layout, still)
            with guard("every run flat on /runs/"):
                flat_runs_checks(page, base, layout, still)
            with guard("a run's configuration snapshot"):
                run_config_checks(page, base, data)
            # 16. the deployments index and every deployment's page (Domain model v3, 2026-11-07)
            with guard("the deployments index and pages"):
                deployments_browser_checks(page, base, deployments, still)
            # 17. the models by entity type, the routines both ways, the parameters view (w2c, 2026-11-07)
            with guard("the models, routines and parameters pages"):
                models_browser_checks(page, base, models, still)
            # 18. metrics over selected runs, and the reports (2026-11-07, the metrics lane)
            with guard("the metrics page in the browser"):
                metrics_browser_checks(page, base, metrics, still)
            with guard("the reports in the browser"):
                reports_browser_checks(page, base, reports, still)
            with guard("the deployments pages' splitters"):
                deployments_splitter_checks(page, base)

            # 10. a phone: no sideways scroll anywhere on the click path, the search still in the bar
            page.set_viewport_size({"width": 390, "height": 844})
            for url in ("/", f"/{DEP}/", f"/{DEP}/runs/{run_slug}/", f"/{DEP}/can12/", f"/{DEP}/can11/#schedule", "/analysis/why-it-fails/",
                        f"/{DEP}/#gates", f"/{DEP}/can12/#gates", "/types/", "/types/servo/#coverage", "/types/servo/#model", "/types/servo/#tests",
                        "/types/servo/#metrics", "/types/conveyor/#model", "/runs/", "/sysid/pendulum_can11/", "/sysid/linescan_cell/",
                        *[f"/{DEP}/runs/{r}/" for r in sorted(set(media.get("camera_runs") or {}) - set(media.get("refused") or []))[:1]]):
                page.goto(base + url)
                page.wait_for_load_state("load")
                page.wait_for_timeout(1500)
                ok, detail = no_sideways_scroll(page)
                q = page.evaluate("(() => { const b = document.querySelector('#site-q').getBoundingClientRect(); return [b.left, b.right, innerWidth]; })()")
                check(ok and q[0] >= 0 and q[1] <= q[2] + 0.5, f"at 390 px {url} has no sideways scroll ({detail}) and the search fits ({round(q[0])}-{round(q[1])})")
                if url == "/":
                    still("12-home-390")
            check(not errors, f"no page errors ({errors[:3]})")
            context.close()
            browser.close()
    finally:
        server.terminate()
        server.wait(timeout=10)
    print(f"{'ALL PASS' if not FAILS else str(len(FAILS)) + ' FAILED'}")
    return 1 if FAILS else 0


if __name__ == "__main__":
    raise SystemExit(main())
