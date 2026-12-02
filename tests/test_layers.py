"""The sim2real package's folders, by stability: each may import only the folders to its left.

    env -u VIRTUAL_ENV uv run --project /home/bam/sim2real --extra test pytest -q /home/bam/sim2real/tests/test_layers.py

    metrics/ -> schedule/ -> fit/ -> sim/ -> models/ -> cards/
    most stable                                   churns most

Zach, 2026-11-10 ("Sim2Real as a Pure Library on robot_msgs", his picks): "nothing stable can import something that churns". A new
servo model lands in models/ without touching metrics/; a changed gate target is a cards/ data edit. Decision record:
docs/decision-package-layers-2026-11-10.md. Written before the package; the checker is held red on planted violations below, so a
rule that silently passes everything cannot pass here.
"""

from __future__ import annotations

import ast
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[1]
PACKAGE = REPO / "src" / "sim2real"
LAYERS = ("metrics", "schedule", "fit", "sim", "models", "cards")


def imported_layers(path: Path, root: Path) -> list[tuple[str, int]]:
    """The sim2real layers a file imports (absolute `sim2real.<layer>` or relative), each with its line."""
    rel = path.relative_to(root).with_suffix("").parts  # e.g. ("metrics", "coverage") or ("metrics", "__init__")
    package = list(rel[:-1])  # the file's own package, as relative imports resolve it
    found = []
    for node in ast.walk(ast.parse(path.read_text(), filename=str(path))):
        targets: list[list[str]] = []
        if isinstance(node, ast.Import):
            targets = [alias.name.split(".") for alias in node.names]
        elif isinstance(node, ast.ImportFrom):
            if node.level:
                if node.level - 1 > len(package):
                    continue  # above sim2real: not a layer
                base = package[: len(package) - (node.level - 1)]
                module = base + (node.module.split(".") if node.module else [])
                if node.module is None:  # `from . import x` / `from .. import fit`
                    targets = [module + [alias.name] for alias in node.names]
                else:
                    targets = [module]
                targets = [["sim2real", *t] for t in targets]
            elif node.module:
                parts = node.module.split(".")
                targets = [parts + [alias.name] for alias in node.names] if parts == ["sim2real"] else [parts]
        for parts in targets:
            if len(parts) >= 2 and parts[0] == "sim2real" and parts[1] in LAYERS:
                found.append((parts[1], node.lineno))
    return found


def violations(root: Path) -> list[str]:
    """Every import of a layer to the right of the importing file's own layer, as 'file:line imports layer'."""
    out = []
    for layer in LAYERS:
        for path in sorted((root / layer).rglob("*.py")):
            if "tests" in path.relative_to(root).parts:
                continue  # a layer's own tests may reach anything
            for target, line in imported_layers(path, root):
                if LAYERS.index(target) > LAYERS.index(layer):
                    out.append(f"{path.relative_to(root)}:{line} imports {target}")
    return out


def test_every_layer_is_a_package():
    assert (PACKAGE / "__init__.py").is_file()
    for layer in LAYERS:
        assert (PACKAGE / layer / "__init__.py").is_file(), layer


def test_no_layer_imports_one_to_its_right():
    assert violations(PACKAGE) == []


def test_the_package_root_imports_no_layer():
    # WHY: `import sim2real.metrics` runs sim2real/__init__.py first; if that imported cards, the stable end would load the churning one
    assert imported_layers(PACKAGE / "__init__.py", PACKAGE) == []


@pytest.mark.parametrize(
    ("layer", "source", "caught"),
    [
        ("metrics", "from sim2real.cards import registry\n", "cards"),
        ("metrics", "import sim2real.models.servo\n", "models"),
        ("schedule", "from sim2real import fit\n", "fit"),
        ("fit", "from ..sim import plant\n", "sim"),
        ("sim", "from sim2real.models import x as y\n", "models"),
        ("models", "def f():\n    from sim2real.cards.coverage import binned\n", "cards"),
        ("cards", "from sim2real.metrics import x\nfrom ..models import y\n", None),  # leftward: allowed
        ("fit", "from .least_squares import solve\nfrom ..metrics import z\n", None),  # own layer and leftward: allowed
    ],
)
def test_the_checker_catches_a_planted_violation(tmp_path, layer, source, caught):
    root = tmp_path / "sim2real"
    for name in LAYERS:
        (root / name).mkdir(parents=True)
        (root / name / "__init__.py").write_text("")
    (root / "__init__.py").write_text("")
    (root / layer / "planted.py").write_text(source)
    found = violations(root)
    if caught is None:
        assert found == []
    else:
        assert found and all(f.startswith(f"{layer}/planted.py:") and f.endswith(f"imports {caught}") for f in found), found


# --- the front door (2026-11-11, extended deliberately with the one-click API) ----------------------------------------------------------
# WHY a top-level module right of every folder (Zach, 2026-11-11: "you set the model, you calibrate it and then you eval it"):
# sim2real.twin composes every layer (cards' types, metrics' gates, the oracle's fit), so it may import any of them, and none may import
# it, or the stable end would load the whole package. sim2real/__init__.py reaches it only inside a function (a module __getattr__) (`import sim2real` loads no
# layer, held by tests/test_one_click.py).
# sim2real.probe (2026-12-02, probe_surfaces) is a front-door FOLDER by the same rule: it is the one place that puts robot_skills' plan,
# sim/'s kinematic probe world and fit/'s surface fits together (plan -> execute -> fit), so it may import any layer and none may import it.
FRONT = ("twin", "real", "probe")


def front_door_imports(root: Path) -> list[str]:
    """Every import of a front-door module (sim2real.twin) from inside a layer folder, as 'file:line imports twin'."""
    out = []
    for layer in LAYERS:
        for path in sorted((root / layer).rglob("*.py")):
            if "tests" in path.relative_to(root).parts:
                continue
            rel = path.relative_to(root).with_suffix("").parts
            package = list(rel[:-1])
            for node in ast.walk(ast.parse(path.read_text(), filename=str(path))):
                targets: list[list[str]] = []
                if isinstance(node, ast.Import):
                    targets = [alias.name.split(".") for alias in node.names]
                elif isinstance(node, ast.ImportFrom):
                    if node.level:
                        base = package[: max(0, len(package) - (node.level - 1))]
                        module = ["sim2real", *base, *(node.module.split(".") if node.module else [])]
                        targets = [module + [alias.name] for alias in node.names] if node.module is None else [module]
                    elif node.module:
                        parts = node.module.split(".")
                        targets = [parts + [alias.name] for alias in node.names] if parts == ["sim2real"] else [parts]
                for parts in targets:
                    if len(parts) >= 2 and parts[0] == "sim2real" and parts[1] in FRONT:
                        out.append(f"{path.relative_to(root)}:{node.lineno} imports {parts[1]}")
    return out


def test_no_layer_imports_the_front_door():
    assert (PACKAGE / "twin.py").is_file()
    assert (PACKAGE / "probe" / "__init__.py").is_file()
    assert front_door_imports(PACKAGE) == []


@pytest.mark.parametrize(
    ("layer", "source", "caught"),
    [
        ("cards", "from sim2real import twin\n", True),
        ("metrics", "def f():\n    from sim2real.twin import load\n", True),
        ("models", "from ..twin import Twin\n", True),
        ("fit", "from sim2real.probe.result import ProbeSurfacesResult\n", True),
        ("sim", "def f():\n    from ..probe import run\n", True),
        ("cards", "from sim2real.metrics.gate import gate\n", False),
    ],
)
def test_the_front_door_checker_catches_a_planted_import(tmp_path, layer, source, caught):
    root = tmp_path / "sim2real"
    for name in LAYERS:
        (root / name).mkdir(parents=True)
        (root / name / "__init__.py").write_text("")
    (root / "__init__.py").write_text("")
    (root / "twin.py").write_text("")
    (root / layer / "planted.py").write_text(source)
    found = front_door_imports(root)
    assert bool(found) == caught, found


# --- fit/ reads records, never robot_skills (2026-12-02, probe_surfaces) ------------------------------------------------------------------
# WHY: the fit stage (surface planes, the scene model, the parts) takes a ProbeContacts duck-typed through its for_fit() records
# (sim2real.fit.contact_records), so the plan and the fit can change without each other and fit/ stays importable with robot_msgs alone.
# sim/ may reach robot_skills only INSIDE a function (the kinematic probe world returns its ProbeContacts), as sim2real.twin does.


def robot_skills_imports(root: Path, layer: str, *, lazy_ok: bool) -> list[str]:
    """Every import of robot_skills under a layer folder, as 'file:line'. With lazy_ok, only the ones that run when the module is
    imported: an import inside a function, or under `if TYPE_CHECKING:` (never executed), is let through."""

    def imports(node: ast.AST, runs_at_import: bool):
        for child in ast.iter_child_nodes(node):
            if isinstance(child, (ast.Import, ast.ImportFrom)):
                yield child, runs_at_import
            deferred = isinstance(child, (ast.FunctionDef, ast.AsyncFunctionDef, ast.Lambda)) or (
                isinstance(child, ast.If) and "TYPE_CHECKING" in ast.unparse(child.test))
            yield from imports(child, runs_at_import and not deferred)

    out = []
    for path in sorted((root / layer).rglob("*.py")):
        if "tests" in path.relative_to(root).parts:
            continue
        for node, runs_at_import in imports(ast.parse(path.read_text(), filename=str(path)), True):
            names = []
            if isinstance(node, ast.Import):
                names = [alias.name for alias in node.names]
            elif not node.level and node.module:
                names = [node.module]
            if any(name.split(".")[0] == "robot_skills" for name in names) and (runs_at_import or not lazy_ok):
                out.append(f"{path.relative_to(root)}:{node.lineno}")
    return out


def test_fit_never_imports_robot_skills_and_sim_only_inside_a_function():
    assert robot_skills_imports(PACKAGE, "fit", lazy_ok=False) == []
    assert robot_skills_imports(PACKAGE, "sim", lazy_ok=True) == []


@pytest.mark.parametrize(
    ("layer", "lazy_ok", "source", "caught"),
    [
        ("fit", False, "from robot_skills.skills.calibrate.probe_surfaces import ProbeContacts\n", True),
        ("fit", False, "def f():\n    import robot_skills\n", True),  # fit: not even inside a function
        ("sim", True, "import robot_skills.skills\n", True),
        ("sim", True, "try:\n    import robot_skills\nexcept ImportError:\n    robot_skills = None\n", True),  # still runs at import
        ("sim", True, "def f():\n    from robot_skills.skills.calibrate.probe_surfaces import ProbeContacts\n", False),
        ("sim", True, "from typing import TYPE_CHECKING\nif TYPE_CHECKING:\n    from robot_skills.skills import calibrate\n", False),
        ("fit", False, "from typing import TYPE_CHECKING\nif TYPE_CHECKING:\n    import robot_skills\n", True),  # fit: not even for typing
        ("fit", False, "from robot_msgs.shape import Plane\n", False),
    ],
)
def test_the_robot_skills_checker_catches_a_planted_import(tmp_path, layer, lazy_ok, source, caught):
    root = tmp_path / "sim2real"
    (root / layer).mkdir(parents=True)
    (root / layer / "planted.py").write_text(source)
    assert bool(robot_skills_imports(root, layer, lazy_ok=lazy_ok)) == caught
