"""Text tokens stay readable in both themes, and the calibration page follows data-ui's theme convention.

WHY (Zach, 2026-11-30: "update all of our viewers so they correctly support switching between light and dark mode"): the full
check is data-ui's tools/theme_check.py over the built pages; this is the cheap guard on the two colours it caught, grey
"not run" text (#8b9099 on #eef0f2, 2.8:1) and the model-orange chip text on its own tint (2.7:1).
"""

from __future__ import annotations

import re
from pathlib import Path

from sim2real import result

CSS = (Path(__file__).resolve().parents[1] / "site" / "static" / "sim2real.css").read_text()


def _blocks() -> dict[str, dict[str, str]]:
    """The token values of each theme block in sim2real.css: light (:root), dark (the prefers-color-scheme one)."""
    light = re.search(r"^:root \{(.*?)^\}", CSS, re.S | re.M).group(1)
    dark = re.search(r":root:not\(\[data-theme=\"light\"\]\) \{(.*?)\}", CSS, re.S).group(1)
    return {name: dict(re.findall(r"(--[\w-]+):\s*([^;]+);", body)) for name, body in (("light", light), ("dark", dark))}


def _rgb(hex_: str) -> tuple[float, float, float]:
    return tuple(int(hex_.strip()[i:i + 2], 16) for i in (1, 3, 5))


def _contrast(a, b) -> float:
    def lum(c):
        r, g, b_ = (v / 255 for v in c)
        lin = [v / 12.92 if v <= 0.03928 else ((v + 0.055) / 1.055) ** 2.4 for v in (r, g, b_)]
        return 0.2126 * lin[0] + 0.7152 * lin[1] + 0.0722 * lin[2]
    hi, lo = sorted((lum(a), lum(b)), reverse=True)
    return (hi + 0.05) / (lo + 0.05)


def test_not_run_text_reads_at_3_to_1_on_its_chip_in_both_themes():
    for theme, tokens in _blocks().items():
        ratio = _contrast(_rgb(tokens["--s2r-none-ink"]), _rgb(tokens["--s2r-none-bg"]))
        assert ratio >= 3.0, f"{theme}: --s2r-none-ink on --s2r-none-bg is {ratio:.2f}:1"


def test_light_model_chip_text_reads_on_its_13_percent_tint():
    light = _blocks()["light"]
    ink, hue = _rgb(light["--s2r-sim-ink"]), _rgb(light["--data-series-2"])
    tint = tuple(h * 0.13 + 255 * 0.87 for h in hue)
    assert _contrast(ink, tint) >= 3.0


def test_the_calibration_page_follows_the_os_and_honours_a_data_theme_pin():
    class Page:
        title, stages, notes, source = "t", ["before", "after"], [], ""
    html = result._page(Page)
    assert ":root:not([data-theme=light])" in html and ":root[data-theme=dark]" in html
