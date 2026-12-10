"""Sibling checkouts that are not installed in sim2real's venv, put on sys.path on demand (`ensure_checkouts`).

    from sim2real.hwi.checkouts import ensure_checkouts
    ensure_checkouts("robotparts", "bam_robot_descriptions")   # idempotent; a module that already imports is left alone

WHY this and not a dependency (sim2real's pyproject WHY, the lazy-checkout rule of sim2real.paths): the stable folders depend on
robot_msgs only, and adding like_keras, robotparts or a description package to the lock would change uv.lock for every user of
sim2real. Each checkout sits behind its sim2real.paths env var, so a cloud box points it at its own copy. A checkout's path is
APPENDED, never inserted first: an installed copy always wins over a checkout (`importlib.util.find_spec` is asked first).
"""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path

from .. import paths

# name -> (the module it provides, the directory that goes on sys.path)
CHECKOUTS: dict[str, tuple[str, Path]] = {
    "robot_controllers": ("robot_controllers", paths.ROBOT_CONTROLLERS / "src"),
    "bam_robot_descriptions": ("bam_robot_descriptions", paths.BAM_ROBOT_DESCRIPTIONS / "src"),
    "bam_cad_descriptions": ("bam_cad_descriptions", paths.BAM_CAD_DESCRIPTIONS),
    "like_keras": ("like_keras", paths.LIKE_KERAS / "src"),
    "robotparts": ("robotparts", paths.ROBOTPARTS / "python"),
    "robot_diagnostics": ("robot_diagnostics", paths.ROBOT_DIAGNOSTICS / "src"),
    "bam_rack_twin": ("bam_rack_twin", paths.RACK_TWIN),
}


def ensure_checkouts(*names: str) -> dict[str, str]:
    """Make each named checkout importable (all of `CHECKOUTS` when none is named); returns name -> how: ``"installed"`` (it
    already imported: nothing changed), ``"checkout"`` (its directory is on sys.path) or ``"missing: <why>"``.

    WHY only on demand and never all at import (2026-12-09): a test module that skips when e.g. bam_rack_twin is not importable must
    keep skipping; putting every checkout on sys.path at import would flip those skips in the same pytest process."""
    found = {}
    for name in names or tuple(CHECKOUTS):
        module, directory = CHECKOUTS[name]
        if module in sys.modules or importlib.util.find_spec(module) is not None:
            found[name] = "installed" if str(directory) not in sys.path else "checkout"
            continue
        if not (directory / module).is_dir():
            found[name] = f"missing: no {module}/ in {directory} (set its sim2real.paths env var)"
            continue
        sys.path.append(str(directory))
        importlib.invalidate_caches()
        found[name] = "checkout" if importlib.util.find_spec(module) is not None else f"missing: {module} not importable from {directory}"
    return found


__all__ = ["CHECKOUTS", "ensure_checkouts"]
