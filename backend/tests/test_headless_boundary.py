"""Static AST boundary audit ensuring backend/src/machine_sim/core/ is 100% headless.

Per ADR-001 and M1-CORE-ENGINE-PLAN.md:
No UI, windowing, plotting, 3D viewer, or web-server imports may ever exist inside
backend/src/machine_sim/core/.
"""

from __future__ import annotations

import ast
from pathlib import Path

FORBIDDEN_ROOT_MODULES = frozenset(
    {
        "tkinter",
        "_tkinter",
        "PyQt5",
        "PyQt6",
        "PySide2",
        "PySide6",
        "pyglet",
        "matplotlib",
        "open3d",
        "fastapi",
        "uvicorn",
        "starlette",
        "wx",
        "kivy",
        "pygame",
        "vtk",
        "pyvista",
    }
)

CORE_DIR = Path(__file__).resolve().parents[1] / "src" / "machine_sim" / "core"


def _extract_imported_roots(py_file: Path) -> list[tuple[int, str]]:
    tree = ast.parse(py_file.read_text(encoding="utf-8"), filename=str(py_file))
    found: list[tuple[int, str]] = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                root = alias.name.split(".")[0]
                found.append((node.lineno, root))
        elif isinstance(node, ast.ImportFrom):
            if node.module:
                root = node.module.split(".")[0]
                found.append((node.lineno, root))
    return found


def test_core_directory_contains_expected_m1_modules() -> None:
    expected = {
        "__init__.py",
        "manifest_schema.py",
        "geometry_builder.py",
        "kinematic_tree.py",
        "collision_engine.py",
        "virtual_sensors.py",
    }
    present = {p.name for p in CORE_DIR.glob("*.py")}
    missing = expected - present
    assert not missing, f"Missing expected core modules: {sorted(missing)}"


def test_core_has_zero_forbidden_ui_or_web_imports() -> None:
    py_files = sorted(CORE_DIR.rglob("*.py"))
    assert py_files, f"No Python files found under {CORE_DIR}"

    violations: list[str] = []
    for py_file in py_files:
        for lineno, root in _extract_imported_roots(py_file):
            if root in FORBIDDEN_ROOT_MODULES:
                rel = py_file.relative_to(CORE_DIR)
                violations.append(f"{rel}:{lineno} imports forbidden module '{root}'")

    assert not violations, "Headless boundary violated:\n" + "\n".join(violations)
