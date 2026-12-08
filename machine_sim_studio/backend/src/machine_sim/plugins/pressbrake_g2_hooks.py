"""Deterministic G2 source-patcher for `pressbrake-sim-engine` (`G2-U1`, `UP-01..UP-03`).

Applies idempotent G2 hooks onto pinned `M4-U4` Pressbrake sidecar files without storing
multi-thousand-line legacy Python modules inside `pressbrake-docs`.
"""

from __future__ import annotations

import pathlib
from typing import List


def apply_g2_source_patches(engine_root: pathlib.Path) -> List[str]:
    """Ensure G2-U1 HUD & UP-01..UP-03 router/telemetry hooks are wired in `engine_root`."""
    patched: List[str] = []

    bending_py = engine_root / "backend/src/machine_sim/plugins/pressbrake_bending.py"
    if bending_py.is_file():
        txt = bending_py.read_text(encoding="utf-8")
        orig = txt
        txt = txt.replace('"Completed": "None",', '"Completed": "WaitUnloadHold",')
        txt = txt.replace(
            'bend_idx=bend_idx, phase="Completed", sub_phase="None",',
            'bend_idx=bend_idx, phase="Completed", sub_phase="WaitUnloadHold",',
        )
        if txt != orig:
            bending_py.write_text(txt, encoding="utf-8")
            patched.append("backend/src/machine_sim/plugins/pressbrake_bending.py")

    telem_py = engine_root / "backend/src/machine_sim/drivers/pressbrake_telemetry.py"
    if telem_py.is_file():
        txt = telem_py.read_text(encoding="utf-8")
        orig = txt
        if "self.ghost_upper_tool" not in txt:
            txt = txt.replace(
                "self.motion_source_mode: str = ",
                "self.ghost_upper_tool: bool = False\n        self.crease_highlight: bool = False\n        self.motion_source_mode: str = ",
                1,
            )
        hook_fields = (
            '                    "motion_source_mode": self.motion_source_mode,\n'
            '                    "ghost_upper_tool": bool(self.ghost_upper_tool),\n'
            '                    "crease_highlight": bool(self.crease_highlight),\n'
            '                    "active_crease_hex": "#FF6D00",\n'
            '                    "completed_crease_hex": "#00BFA5",'
        )
        if '"ghost_upper_tool": bool(self.ghost_upper_tool)' not in txt:
            txt = txt.replace('                    "motion_source_mode": self.motion_source_mode,', hook_fields)
        if txt != orig:
            telem_py.write_text(txt, encoding="utf-8")
            patched.append("backend/src/machine_sim/drivers/pressbrake_telemetry.py")

    app_py = engine_root / "backend/src/machine_sim/pressbrake_sidecar_app.py"
    if app_py.is_file():
        txt = app_py.read_text(encoding="utf-8")
        orig = txt
        app_fields = (
            '                "motion_source_mode": drv.motion_source_mode,\n'
            '                "ghost_upper_tool": bool(drv.ghost_upper_tool),\n'
            '                "crease_highlight": bool(drv.crease_highlight),\n'
            '                "active_crease_hex": "#FF6D00",\n'
            '                "completed_crease_hex": "#00BFA5",'
        )
        if '"ghost_upper_tool": bool(drv.ghost_upper_tool)' not in txt:
            txt = txt.replace('                "motion_source_mode": drv.motion_source_mode,', app_fields, 1)
        if txt != orig:
            app_py.write_text(txt, encoding="utf-8")
            patched.append("backend/src/machine_sim/pressbrake_sidecar_app.py")

    router_py = engine_root / "backend/src/machine_sim/routers/pressbrake.py"
    if router_py.is_file():
        txt = router_py.read_text(encoding="utf-8")
        orig = txt
        imp = "from machine_sim.routers.pressbrake_v2 import register_pressbrake_v2_routes"
        if imp not in txt:
            txt = txt.replace(
                "from machine_sim.plugins.pressbrake_bending import SHEET_BODY_ID, SHEET_COLOR_HEX",
                f"from machine_sim.plugins.pressbrake_bending import SHEET_BODY_ID, SHEET_COLOR_HEX\n{imp}",
                1,
            )
        if "register_pressbrake_v2_routes(" not in txt:
            txt = txt.rstrip() + (
                "\n\n    register_pressbrake_v2_routes(\n"
                "        app,\n"
                "        pb_manager=pb_manager,\n"
                "        sim_subscribers=sim_subscribers,\n"
                "    )\n"
            )
        if txt != orig:
            router_py.write_text(txt, encoding="utf-8")
            patched.append("backend/src/machine_sim/routers/pressbrake.py")

    return patched
