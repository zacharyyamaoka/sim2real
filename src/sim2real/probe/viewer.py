"""The probe-surfaces viewer: pass in a result, see a clear before and after and every probe point (viser).

    handle = view(result)                   # returns at once; handle.url, handle.state(), handle.set_view("before")
    handle.stop()

    python -m sim2real.probe view <folder> --port 0          # prints: READY http://127.0.0.1:<port>/

Zach, 2026-12-02: "Please make a viser viewer where you can just pass in the result and see a clear before and after
and all the probe points."

Built on the house viewer (`viser_3d_viewer.Viewer`: the port, the READY line, light / dark, the camera, Layers) and
robot_msgs' scene drawers; viser, viser_3d_viewer and the URDF loader are imported INSIDE the functions, so this
module imports where they are absent (the tests skip there). The result is read, never changed.

What the handle promises (tests/test_probe_viewer.py):
- `view` opens on VIEWS[-1] ("after"). `set_view("before")` shows the nominal scene, `set_view("after")` the refit
  one; the contacts are shown in both.
- `state()` is plain data, for tests and agents: what a person would see, without a browser.
"""

from __future__ import annotations

from typing import Any

from .result import ProbeSurfacesResult

__all__ = ["LAYERS", "VIEWS", "ProbeViewer", "main", "view"]

VIEWS = ("before", "after")
# what can be shown or hidden; state()["layers"] has one bool per name
LAYERS = ("nominal", "fitted", "truth", "contacts", "plan", "planes", "robot")


class ProbeViewer:
    """A running viewer on one ProbeSurfacesResult; `view()` returns it.

    - `.viewer`: the house `viser_3d_viewer.Viewer` underneath. `.url`: its address, "http://127.0.0.1:<port>/".
    - `.result`: the result being shown.
    - `.state()`: {"view": "before" | "after", "contacts": int (contacts drawn), "surfaces": [surface keys, in the
      result's first-seen order], "layers": {name: bool for every name in LAYERS}}. In "before" the "nominal" layer
      is on; in "after" the "fitted" layer is on; "contacts" is on in both. A layer the result has nothing for (no
      truth, no robot) is False.
    - `.set_view(name)`: switch between VIEWS; any other name raises ValueError.
    - `.stop()`: stop the server and free its port. Safe to call twice."""

    def __init__(self, viewer: Any, result: ProbeSurfacesResult) -> None:
        raise NotImplementedError("viewer: ProbeViewer (draw a ProbeSurfacesResult: before, after, the probe points)")

    @property
    def url(self) -> str:
        raise NotImplementedError("viewer: ProbeViewer.url")

    def state(self) -> dict[str, Any]:
        raise NotImplementedError("viewer: ProbeViewer.state")

    def set_view(self, name: str) -> None:
        raise NotImplementedError("viewer: ProbeViewer.set_view")

    def stop(self) -> None:
        raise NotImplementedError("viewer: ProbeViewer.stop")


def view(result: ProbeSurfacesResult, *, port: int = 0, host: str = "127.0.0.1") -> ProbeViewer:
    """Open the viewer on `result`; returns at once with the running ProbeViewer (`.url`, `.state()`,
    `.set_view(name)`, `.stop()`, `.viewer.url`). `port` 0 picks a free port. Never opens a browser or fronts a
    window: the caller is handed the URL."""
    raise NotImplementedError("viewer: view (open the viser viewer on a ProbeSurfacesResult)")


def main(argv: list[str] | None = None) -> int:
    """`python -m sim2real.probe view <folder> [--port 0] [--host 127.0.0.1]`: load the saved result in <folder>,
    open the viewer, print exactly one line `READY http://127.0.0.1:<port>/` (flushed), and serve until SIGINT or
    SIGTERM. `argv` is the command line after `python -m sim2real.probe` (so it starts with "view"); parse it with
    sim2real.probe.__main__.parser(). Returns the exit code (0 after a clean stop)."""
    raise NotImplementedError("viewer: main (the `view <folder>` command)")
