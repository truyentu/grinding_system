"""Strict TDD & empirical verification suite for Milestone M10:
- Read-only synchronization of `resources/tool_library/*` & `resources/wheel_library/*`
  including 2/3/4-flute equal pitch and unequal flute pitch `C` angles + `C0` datum.
- Closed-loop CAM (.nc) -> Probe/Touch-Off G54 -> Swept 3D Boolean -> Multi-Flute 2D
  Slice Metrology -> Collision / Heel-Drag / Overtravel Certification Gate (`PASS` / `FAIL`).
- Empirical certification checks across all 3 real workspace `output/*.nc` programs,
  CLI (`python -m machine_sim.certification.cli`), and FastAPI REST + `/ws/sim` endpoints.
"""

from __future__ import annotations

import hashlib
from pathlib import Path
from typing import Dict

import pytest

from machine_sim.certification.workspace_catalog import (
    GrinderToolRecipe,
    GrinderWheelRecipe,
    load_workspace_tool_recipes,
    load_workspace_wheel_recipes,
    sync_workspace_wheels_to_store,
    wheel_recipe_to_tool_definition,
)
from machine_sim.tooling.tool_library import (
    DEFAULT_TOOLS,
    ToolLibraryStore,
    build_tool_link_solid,
)

STUDIO_ROOT = Path(__file__).resolve().parents[2]
WORKSPACE_ROOT = STUDIO_ROOT.parent
TOOL_LIB_DIR = WORKSPACE_ROOT / "resources" / "tool_library"
WHEEL_LIB_DIR = WORKSPACE_ROOT / "resources" / "wheel_library"
OUTPUT_DIR = WORKSPACE_ROOT / "output"


def _sha256_dir_files(directory: Path) -> Dict[str, str]:
    out: Dict[str, str] = {}
    if not directory.is_dir():
        return out
    for p in sorted(directory.iterdir(), key=lambda x: x.name):
        if p.is_file():
            out[p.name] = hashlib.sha256(p.read_bytes()).hexdigest()
    return out


def test_m10_readonly_workspace_tool_and_wheel_sync_equal_and_unequal_pitch() -> None:
    before_tool_hashes = _sha256_dir_files(TOOL_LIB_DIR)
    before_wheel_hashes = _sha256_dir_files(WHEEL_LIB_DIR)
    assert len(before_tool_hashes) >= 3
    assert len(before_wheel_hashes) >= 4

    # 1. Read-only load of all workspace tool recipes
    tools = load_workspace_tool_recipes(TOOL_LIB_DIR)
    by_id = {t.recipe_id: t for t in tools}
    assert {"10mm_4flute_standard", "12mm_4flute_long", "6mm_2flute"}.issubset(by_id.keys())

    t10 = by_id["10mm_4flute_standard"]
    assert t10.diameter_mm == pytest.approx(10.0)
    assert t10.num_flutes == 4
    assert t10.pitch_mode == "equal"
    assert t10.flute_c_angles_deg == pytest.approx([0.0, 90.0, 180.0, 270.0])
    assert t10.primary_clearance_deg == pytest.approx(8.0)
    assert t10.secondary_clearance_deg == pytest.approx(20.0)
    assert t10.primary_land_width_mm == pytest.approx(1.0)

    t6 = by_id["6mm_2flute"]
    assert t6.num_flutes == 2
    assert t6.pitch_mode == "equal"
    assert t6.flute_c_angles_deg == pytest.approx([0.0, 180.0])
    assert t6.primary_clearance_deg == pytest.approx(10.0)
    assert t6.secondary_clearance_deg == pytest.approx(22.0)
    assert t6.primary_land_width_mm == pytest.approx(0.8)

    # 2. Support 3-flute equal pitch AND 4-flute unequal pitch + C0 manual datum!
    t3_equal = GrinderToolRecipe(
        recipe_id="8mm_3flute_equal",
        name="8mm 3-Flute Equal",
        diameter_mm=8.0,
        num_flutes=3,
        flute_length_mm=20.0,
        overall_length_mm=65.0,
        shank_diameter_mm=8.0,
        primary_clearance_deg=9.0,
        secondary_clearance_deg=20.0,
        primary_land_width_mm=0.9,
    )
    assert t3_equal.pitch_mode == "equal"
    assert t3_equal.flute_c_angles_deg == pytest.approx([0.0, 120.0, 240.0])

    t4_unequal = GrinderToolRecipe.from_workspace_dict(
        "10mm_4flute_unequal_85_95",
        {
            "name": "10mm 4-Flute Variable Pitch (85/95 deg)",
            "diameter": 10.0,
            "num_flutes": 4,
            "flute_length": 25.0,
            "overall_length": 75.0,
            "shank_diameter": 10.0,
            "helix_angle": 35.0,
            "primary_clearance": 8.0,
            "secondary_clearance": 20.0,
            "primary_land_width": 1.0,
            "measured_diameter": 9.96,
            "flute_positions": [0.0, 85.0, 180.0, 265.0],
            "c0_datum_deg": 12.5,
        },
    )
    assert t4_unequal.pitch_mode == "unequal"
    assert t4_unequal.effective_diameter_mm == pytest.approx(9.96)
    assert t4_unequal.flute_c_angles_deg == pytest.approx([0.0, 85.0, 180.0, 265.0])
    assert t4_unequal.commanded_flute_c_angles_deg == pytest.approx([12.5, 97.5, 192.5, 277.5])

    # Reject mismatched flute count or duplicate C angles modulo 360
    with pytest.raises(ValueError, match="flute"):
        GrinderToolRecipe(
            recipe_id="bad_count",
            name="Bad Flute Count",
            diameter_mm=10.0,
            num_flutes=4,
            flute_c_angles_deg=[0.0, 90.0, 180.0],
        )
    with pytest.raises(ValueError, match="distinct"):
        GrinderToolRecipe(
            recipe_id="dup_angle",
            name="Duplicate Flute Angle",
            diameter_mm=10.0,
            num_flutes=2,
            flute_c_angles_deg=[15.0, 375.0],
        )

    # 3. Read-only load & watertight solid build of all workspace wheel profiles
    wheels = load_workspace_wheel_recipes(WHEEL_LIB_DIR)
    w_by_id = {w.recipe_id: w for w in wheels}
    assert {
        "11V9_Cup_Diamond_100x8_D220",
        "12V9_Dish_Diamond_125x10_D150",
        "1A1_CBN_150x20_B150",
        "1A1_Diamond_125x15_D150",
    }.issubset(w_by_id.keys())

    # Verify wear compensation on effective_diameter_mm
    worn_wheel = GrinderWheelRecipe.from_workspace_dict(
        "worn_1a1",
        {
            "name": "Worn 1A1",
            "wheel_type": "1A1",
            "diameter": 125.0,
            "width": 15.0,
            "bore_diameter": 32.0,
            "current_wear": 0.25,
        },
    )
    assert worn_wheel.effective_diameter_mm == pytest.approx(124.5)
    worn_td = wheel_recipe_to_tool_definition(worn_wheel)
    assert worn_td.diameter_mm == pytest.approx(124.5)

    # Sync all workspace wheels into ToolLibraryStore without altering DEFAULT_TOOLS
    default_snapshot = {t.tool_id: build_tool_link_solid(t).volume_mm3 for t in DEFAULT_TOOLS}
    store = ToolLibraryStore()
    synced_defs = sync_workspace_wheels_to_store(WHEEL_LIB_DIR, store)
    assert len(synced_defs) == len(wheels)

    for w_def in synced_defs:
        assert store.has_tool(w_def.tool_id)
        solid = build_tool_link_solid(w_def)
        assert solid.is_watertight is True
        assert solid.volume_mm3 > 100.0
        assert len(solid.abrasive_segments) >= 1

    # Verify 11V9 cup wheel height == 40.0 mm & hollow interior preserved
    cup_11v9_def = wheel_recipe_to_tool_definition(w_by_id["11V9_Cup_Diamond_100x8_D220"])
    cup_11v9_solid = build_tool_link_solid(cup_11v9_def)
    z_span_11v9 = float(cup_11v9_solid.local_bounds[1][2] - cup_11v9_solid.local_bounds[0][2])
    assert z_span_11v9 == pytest.approx(40.0, abs=0.2)
    solid_cyl_vol = 3.14159265 * (50.0**2) * 40.0
    assert cup_11v9_solid.volume_mm3 < 0.65 * solid_cyl_vol

    # Default 8 tools must be 100% bit-identical in volume!
    for orig_t in DEFAULT_TOOLS:
        after_vol = build_tool_link_solid(store.get_tool(orig_t.tool_id)).volume_mm3
        assert after_vol == pytest.approx(default_snapshot[orig_t.tool_id], rel=1e-9)

    # Workspace files outside studio MUST remain 100% untouched!
    assert _sha256_dir_files(TOOL_LIB_DIR) == before_tool_hashes
    assert _sha256_dir_files(WHEEL_LIB_DIR) == before_wheel_hashes


def test_m10_empirical_certification_audit_on_all_three_real_workspace_nc_files(
    tmp_path: Path,
) -> None:
    """Empirically run all 3 real `output/*.nc` files through the Closed-Loop Certification Gate.

    Verifies:
    - Raw WCS (`datum_mode='raw_wcs'`) catches overtravel / air-cut (`removed_volume == 0`)
      and blocks SMC604/606 release.
    - Closed-loop Probe + Touch-Off (`datum_mode='auto_probe_and_touch_off'`) latches IN20
      (`< 0.1 um`), executes full 3D Boolean cutting + 4-flute 2D slice metrology, exports
      `.cert.json` + `.cert.md` + watertight `_ground.stl` (when stock remains), and
      accurately rejects all 3 legacy/prototype `.nc` programs with exact physical diagnostics.
    - Zero files in `output/`, `resources/tool_library/`, or `resources/wheel_library/` change.
    """
    import json
    import trimesh

    from machine_sim.certification.grinder_cert_gate import (
        CertificationTargets,
        run_grinder_cam_certification,
    )
    from machine_sim.core.manifest_schema import MachineManifest

    before_out_hashes = _sha256_dir_files(OUTPUT_DIR)
    assert {
        "endface_grinding_10mm_4flute.nc",
        "planner_legacy_mode.nc",
        "planner_research_mode.nc",
    }.issubset(before_out_hashes.keys())

    mr_dir = STUDIO_ROOT / "machines" / "mr_ae20_4axis_grinder"
    manifest = MachineManifest.load_file(mr_dir / "machine.json")
    tools = {t.recipe_id: t for t in load_workspace_tool_recipes(TOOL_LIB_DIR)}
    recipe_10mm = tools["10mm_4flute_standard"]
    targets = CertificationTargets.from_tool_recipe(recipe_10mm)

    # 1. Raw uncalibrated WCS check on endface_grinding_10mm_4flute.nc -> catches X overtravel & air-cut
    raw_ef = (OUTPUT_DIR / "endface_grinding_10mm_4flute.nc").read_bytes()
    rep_raw, _stl_raw, md_raw, *_ = run_grinder_cam_certification(
        raw_ef,
        manifest,
        machine_dir=mr_dir,
        program_name="endface_grinding_10mm_4flute.nc",
        tool_recipe=recipe_10mm,
        targets=targets,
        datum_mode="raw_wcs",
        max_steps_per_block=2,
    )
    assert rep_raw.verdict == "FAIL"
    assert rep_raw.smc604_606_release_authorized is False
    assert rep_raw.allow_live_hardware is False
    assert rep_raw.gate_checks["travel_limits_ok"] is False
    assert rep_raw.trajectory_safety.soft_limit_warning_count > 0
    assert "REJECTED" in md_raw or "FAIL" in md_raw

    # 2. Full closed-loop `auto_probe_and_touch_off` across ALL 3 real `output/*.nc` files
    for nc_name in (
        "planner_legacy_mode.nc",
        "endface_grinding_10mm_4flute.nc",
        "planner_research_mode.nc",
    ):
        nc_bytes = (OUTPUT_DIR / nc_name).read_bytes()
        out_sub = tmp_path / nc_name.replace(".nc", "")
        rep, stl_bytes, md_text, _frames, _plug = run_grinder_cam_certification(
            nc_bytes,
            manifest,
            machine_dir=mr_dir,
            program_name=nc_name,
            tool_recipe=recipe_10mm,
            targets=targets,
            datum_mode="auto_probe_and_touch_off",
            max_steps_per_block=2,
            output_dir=out_sub,
        )
        assert rep.verdict == "FAIL", f"Legacy prototype {nc_name} must NOT falsely pass!"
        assert rep.smc604_606_release_authorized is False
        assert rep.allow_live_hardware is False
        assert rep.datum_summary.probe_latched is True
        assert rep.datum_summary.probe_overtravel_ok is True
        assert len(rep.flute_results) == 4
        assert rep.subtractive_summary.removed_volume_mm3 > 1.0
        assert len(rep.failure_reasons) >= 1

        # Verify exported artifacts on disk inside tmp_path
        stem = Path(nc_name).stem
        json_file = out_sub / f"{stem}.cert.json"
        md_file = out_sub / f"{stem}.cert.md"
        stl_file = out_sub / f"{stem}_ground.stl"
        assert json_file.is_file()
        assert md_file.is_file()
        parsed_json = json.loads(json_file.read_text(encoding="utf-8"))
        assert parsed_json["verdict"] == "FAIL"
        assert parsed_json["program_name"] == nc_name
        assert nc_name in md_text

        if rep.subtractive_summary.remaining_volume_mm3 > 1.0:
            assert len(stl_bytes) > 84
            assert stl_file.is_file()
            tm = trimesh.load(str(stl_file), force="mesh")
            assert tm.is_watertight

    assert _sha256_dir_files(OUTPUT_DIR) == before_out_hashes


def test_m10_certified_pass_for_2_3_4_equal_and_4_unequal_flutes_plus_cli(
    tmp_path: Path,
) -> None:
    """Prove closed-loop `PASS` certification on 2/3/4 equal-pitch & 4-flute unequal-pitch end mills,
    verify wrong-pitch rejection on unequal flutes, and test the `cli.py` runner.
    """
    import trimesh

    from machine_sim.certification.cli import main as cert_cli_main
    from machine_sim.certification.grinder_cert_gate import (
        CertificationTargets,
        generate_reference_endface_gcode,
        run_grinder_cam_certification,
    )
    from machine_sim.core.manifest_schema import MachineManifest

    five_ax_dir = STUDIO_ROOT / "machines" / "custom_5axis_xyzbc_grinder"
    manifest_5ax = MachineManifest.load_file(five_ax_dir / "machine.json")
    ws_tools = {t.recipe_id: t for t in load_workspace_tool_recipes(TOOL_LIB_DIR)}

    # Case A: 2-flute (`6mm_2flute.json`: 10 deg primary, 22 deg secondary, 0.8 mm land)
    t2 = ws_tools["6mm_2flute"]
    nc_2f = generate_reference_endface_gcode(manifest_5ax, t2, include_probe=True)
    rep_2f, stl_2f, _md_2f, *_ = run_grinder_cam_certification(
        nc_2f,
        manifest_5ax,
        machine_dir=five_ax_dir,
        program_name="cert_6mm_2flute.nc",
        tool_recipe=t2,
        targets=CertificationTargets.from_tool_recipe(
            t2, primary_tol_deg=0.35, secondary_tol_deg=0.5, land_tol_mm=0.08
        ),
        datum_mode="raw_wcs",
        max_steps_per_block=4,
    )
    assert rep_2f.verdict == "PASS", f"Expected PASS on 6mm_2flute, got: {rep_2f.failure_reasons}"
    assert rep_2f.smc604_606_release_authorized is True
    assert rep_2f.datum_summary.probe_latched is True
    assert len(rep_2f.flute_results) == 2
    for fl in rep_2f.flute_results:
        assert fl.flute_pass is True
        assert fl.measured_primary_deg == pytest.approx(10.0, abs=0.3)
        assert fl.measured_secondary_deg == pytest.approx(22.0, abs=0.4)
        assert fl.measured_land_width_mm == pytest.approx(0.8, abs=0.06)
    tm_2f = trimesh.load_mesh(trimesh.util.wrap_as_stream(stl_2f), file_type="stl")
    assert tm_2f.is_watertight

    # Case B: 3-flute equal pitch (`[0, 120, 240]`, 9 deg primary, 20 deg secondary, 0.9 mm land)
    t3 = GrinderToolRecipe(
        recipe_id="8mm_3flute_std",
        name="8mm 3-Flute Standard",
        diameter_mm=8.0,
        num_flutes=3,
        flute_length_mm=20.0,
        overall_length_mm=65.0,
        shank_diameter_mm=8.0,
        primary_clearance_deg=9.0,
        secondary_clearance_deg=20.0,
        primary_land_width_mm=0.9,
    )
    nc_3f = generate_reference_endface_gcode(manifest_5ax, t3, include_probe=True)
    rep_3f, *_ = run_grinder_cam_certification(
        nc_3f,
        manifest_5ax,
        machine_dir=five_ax_dir,
        program_name="cert_8mm_3flute.nc",
        tool_recipe=t3,
        targets=CertificationTargets.from_tool_recipe(
            t3, primary_tol_deg=0.35, secondary_tol_deg=0.5, land_tol_mm=0.08
        ),
        datum_mode="raw_wcs",
        max_steps_per_block=4,
    )
    assert rep_3f.verdict == "PASS", f"Expected PASS on 3-flute, got: {rep_3f.failure_reasons}"
    assert len(rep_3f.flute_results) == 3

    # Case C: 4-flute UNEQUAL pitch (`[0, 85, 180, 265]` + `c0_datum_deg=12.5`) -> PASS!
    t4_unequal = GrinderToolRecipe(
        recipe_id="10mm_4flute_unequal",
        name="10mm 4-Flute Unequal (0/85/180/265)",
        diameter_mm=10.0,
        num_flutes=4,
        flute_length_mm=25.0,
        overall_length_mm=75.0,
        shank_diameter_mm=10.0,
        primary_clearance_deg=8.0,
        secondary_clearance_deg=20.0,
        primary_land_width_mm=1.0,
        c0_datum_deg=12.5,
        flute_c_angles_deg=[0.0, 85.0, 180.0, 265.0],
    )
    nc_4f_unequal = generate_reference_endface_gcode(manifest_5ax, t4_unequal, include_probe=True)
    rep_4u, *_ = run_grinder_cam_certification(
        nc_4f_unequal,
        manifest_5ax,
        machine_dir=five_ax_dir,
        program_name="cert_10mm_4flute_unequal.nc",
        tool_recipe=t4_unequal,
        targets=CertificationTargets.from_tool_recipe(
            t4_unequal, primary_tol_deg=0.35, secondary_tol_deg=0.5, land_tol_mm=0.08
        ),
        datum_mode="raw_wcs",
        max_steps_per_block=4,
    )
    assert rep_4u.verdict == "PASS", f"Expected PASS on unequal 4-flute, got: {rep_4u.failure_reasons}"
    assert rep_4u.smc604_606_release_authorized is True
    assert [r.commanded_c_deg for r in rep_4u.flute_results] == pytest.approx(
        [12.5, 97.5, 192.5, 277.5]
    )

    # Negative check: Running equal-90-deg G-code on the unequal-pitch 4-flute tool MUST FAIL!
    t4_equal_wrong = ws_tools["10mm_4flute_standard"].model_copy(update={"c0_datum_deg": 12.5})
    nc_wrong_equal = generate_reference_endface_gcode(
        manifest_5ax, t4_equal_wrong, include_probe=True
    )
    rep_wrong, *_ = run_grinder_cam_certification(
        nc_wrong_equal,
        manifest_5ax,
        machine_dir=five_ax_dir,
        program_name="wrong_equal_pitch_on_unequal_tool.nc",
        tool_recipe=t4_unequal,
        targets=CertificationTargets.from_tool_recipe(
            t4_unequal, primary_tol_deg=0.35, secondary_tol_deg=0.5, land_tol_mm=0.08
        ),
        datum_mode="raw_wcs",
        max_steps_per_block=4,
    )
    assert rep_wrong.verdict == "FAIL"
    assert rep_wrong.smc604_606_release_authorized is False
    assert rep_wrong.flute_results[1].flute_pass is False
    assert rep_wrong.flute_results[3].flute_pass is False

    # Case D: 4-axis `mr_ae20_4axis_grinder` closed-loop PASS + CLI exit codes
    mr_dir = STUDIO_ROOT / "machines" / "mr_ae20_4axis_grinder"
    manifest_mr = MachineManifest.load_file(mr_dir / "machine.json")
    nc_mr_pass = generate_reference_endface_gcode(
        manifest_mr,
        ws_tools["10mm_4flute_standard"],
        include_probe=True,
    )
    nc_mr_path = tmp_path / "mr_ae20_valid_4flute.nc"
    nc_mr_path.write_text(nc_mr_pass, encoding="utf-8")
    cli_out = tmp_path / "cli_pass_out"

    exit_pass = cert_cli_main(
        [
            "--nc",
            str(nc_mr_path),
            "--machine",
            "mr_ae20_4axis_grinder",
            "--tool-recipe",
            "10mm_4flute_standard",
            "--datum-mode",
            "raw_wcs",
            "--no-secondary-target",
            "--out-dir",
            str(cli_out),
            "--require-pass",
        ]
    )
    assert exit_pass == 0
    assert (cli_out / "mr_ae20_valid_4flute.cert.json").is_file()
    assert (cli_out / "mr_ae20_valid_4flute.cert.md").is_file()
    assert (cli_out / "mr_ae20_valid_4flute_ground.stl").is_file()

    # CLI with --require-pass on legacy failing output/planner_legacy_mode.nc returns exit code 2
    cli_fail_out = tmp_path / "cli_fail_out"
    exit_fail = cert_cli_main(
        [
            "--nc",
            str(OUTPUT_DIR / "planner_legacy_mode.nc"),
            "--machine",
            "mr_ae20_4axis_grinder",
            "--tool-recipe",
            "10mm_4flute_standard",
            "--out-dir",
            str(cli_fail_out),
            "--require-pass",
        ]
    )
    assert exit_fail == 2
    assert (cli_fail_out / "planner_legacy_mode.cert.json").is_file()


def test_m10_fastapi_workspace_library_and_certification_rest_plus_ws_sync() -> None:
    """Verify M10.4 FastAPI endpoints, allow_live_hardware=False 403 guard, artifact downloads,
    and live `/ws/sim` SimStateFrame + binary `0x01` post-grind mesh synchronization.
    """
    import struct
    import trimesh
    from fastapi.testclient import TestClient

    from machine_sim.certification.grinder_cert_gate import generate_reference_endface_gcode
    from machine_sim.core.manifest_schema import MachineManifest
    from machine_sim.server.app import create_app

    before_tool_hashes = _sha256_dir_files(TOOL_LIB_DIR)
    before_wheel_hashes = _sha256_dir_files(WHEEL_LIB_DIR)
    before_out_hashes = _sha256_dir_files(OUTPUT_DIR)

    app = create_app()
    client = TestClient(app)

    # 1. Auto-synced workspace wheels in tool_library without mutating DEFAULT_TOOLS or T1..T4
    r_tools = client.get("/api/tools")
    assert r_tools.status_code == 200
    all_tool_ids = {t["tool_id"] for t in r_tools.json()}
    assert {t.tool_id for t in DEFAULT_TOOLS}.issubset(all_tool_ids)

    r_default_tl = client.get("/api/machines/mr_ae20_4axis_grinder/tooling")
    assert r_default_tl.status_code == 200
    assert r_default_tl.json()["pockets"] == {
        "T1": "wheel_12v9_d125_rim10",
        "T2": "wheel_1a1_d150_w16",
        "T3": "wheel_11v9_d100_rim8",
        "T4": "endmill_flat_d10_l75",
    }

    # 2. GET /api/grinder/workspace-library
    r_ws_lib = client.get("/api/grinder/workspace-library")
    assert r_ws_lib.status_code == 200
    ws_lib = r_ws_lib.json()
    ws_tool_ids = {t["recipe_id"] for t in ws_lib["tools"]}
    ws_wheel_ids = {w["recipe_id"] for w in ws_lib["wheels"]}
    assert {"10mm_4flute_standard", "12mm_4flute_long", "6mm_2flute"}.issubset(ws_tool_ids)
    assert {
        "11V9_Cup_Diamond_100x8_D220",
        "12V9_Dish_Diamond_125x10_D150",
        "1A1_CBN_150x20_B150",
        "1A1_Diamond_125x15_D150",
    }.issubset(ws_wheel_ids)
    assert len(ws_lib["synced_wheel_tool_ids"]) >= 4
    assert set(ws_lib["synced_wheel_tool_ids"]).issubset(all_tool_ids)

    # 3. Hardware interlock: allow_live_hardware=True MUST be rejected with HTTP 403
    r_forbidden = client.post(
        "/api/machines/mr_ae20_4axis_grinder/certification/run",
        json={
            "workspace_sample_filename": "planner_legacy_mode.nc",
            "allow_live_hardware": True,
        },
    )
    assert r_forbidden.status_code == 403

    # Latest artifact before any run -> 404
    assert (
        client.get("/api/machines/mr_ae20_4axis_grinder/certification/latest/json").status_code
        == 404
    )

    # 4. Live /ws/sim session sync on 5-axis unequal-pitch certification with 12V9 workspace wheel
    five_ax_dir = STUDIO_ROOT / "machines" / "custom_5axis_xyzbc_grinder"
    manifest_5ax = MachineManifest.load_file(five_ax_dir / "machine.json")
    wheels_map = {w.recipe_id: w for w in load_workspace_wheel_recipes(WHEEL_LIB_DIR)}
    w_12v9 = wheels_map["12V9_Dish_Diamond_125x10_D150"]
    w_12v9_solid = build_tool_link_solid(wheel_recipe_to_tool_definition(w_12v9))

    t4_unequal = GrinderToolRecipe(
        recipe_id="10mm_4f_unequal_rest",
        name="10mm 4-Flute Unequal REST",
        diameter_mm=10.0,
        num_flutes=4,
        flute_length_mm=25.0,
        overall_length_mm=75.0,
        shank_diameter_mm=10.0,
        primary_clearance_deg=8.0,
        secondary_clearance_deg=20.0,
        primary_land_width_mm=1.0,
        c0_datum_deg=12.5,
        flute_c_angles_deg=[0.0, 85.0, 180.0, 265.0],
    )
    nc_unequal = generate_reference_endface_gcode(
        manifest_5ax,
        t4_unequal,
        wheel_solid=w_12v9_solid,
        include_probe=True,
    )

    with client.websocket_connect("/ws/sim") as ws:
        _init_frame = ws.receive_json()
        ws.send_json({"cmd": "select_machine", "machine_id": "custom_5axis_xyzbc_grinder"})
        sel_frame = ws.receive_json()
        assert sel_frame["machine_id"] == "custom_5axis_xyzbc_grinder"

        r_cert = client.post(
            "/api/machines/custom_5axis_xyzbc_grinder/certification/run",
            json={
                "gcode_text": nc_unequal,
                "program_name": "ws_cert_unequal_4f.nc",
                "tool_recipe": t4_unequal.model_dump(),
                "wheel_recipe_id": "12V9_Dish_Diamond_125x10_D150",
                "targets": {
                    "target_primary_clearance_deg": 8.0,
                    "primary_tol_deg": 0.4,
                    "target_secondary_clearance_deg": 20.0,
                    "secondary_tol_deg": 0.6,
                    "target_land_width_mm": 1.0,
                    "land_tol_mm": 0.10,
                },
                "datum_mode": "raw_wcs",
                "max_steps_per_block": 4,
                "sync_to_session": True,
                "allow_live_hardware": False,
            },
        )
        assert r_cert.status_code == 200, r_cert.text
        cert_data = r_cert.json()
        assert cert_data["verdict"] == "PASS", cert_data["failure_reasons"]
        assert cert_data["smc604_606_release_authorized"] is True
        assert cert_data["allow_live_hardware"] is False
        assert cert_data["wheel_recipe_id"] == "12V9_Dish_Diamond_125x10_D150"
        assert len(cert_data["flute_results"]) == 4

        # Drain WS messages triggered by sync_to_session=True: expect SimStateFrame + 0x01 binary mesh
        got_sim_frame = None
        got_bin_mesh = None
        for _ in range(4):
            msg = ws.receive()
            if msg.get("text") is not None:
                import json as _json

                parsed = _json.loads(msg["text"])
                if parsed.get("type") == "sim_state":
                    got_sim_frame = parsed
            elif msg.get("bytes") is not None:
                got_bin_mesh = msg["bytes"]
            if got_sim_frame is not None and got_bin_mesh is not None:
                break

        assert got_sim_frame is not None
        assert got_sim_frame["machine_id"] == "custom_5axis_xyzbc_grinder"
        assert got_sim_frame["total_frames"] == cert_data["trajectory_safety"]["total_frames"]
        assert got_sim_frame["stock_removed_volume_mm3"] == pytest.approx(
            cert_data["subtractive_summary"]["removed_volume_mm3"], abs=1e-2
        )

        assert got_bin_mesh is not None
        assert got_bin_mesh[0] == 0x01
        v_cnt, i_cnt = struct.unpack_from("<II", got_bin_mesh, 1)
        assert v_cnt > 20 and i_cnt > 60

        # Live WS metrology slice on Flute #2 of the synced post-grind stock
        fl2_phi = cert_data["flute_results"][1]["slice_azimuth_deg"]
        ws.send_json(
            {
                "cmd": "inspect_metrology",
                "query": {"radius_mm": 3.75, "flute_angle_deg": fl2_phi},
            }
        )
        met_msg = ws.receive_json()
        assert met_msg["type"] == "metrology_report"
        assert met_msg["report"]["primary_clearance_deg"] == pytest.approx(8.0, abs=0.35)
        assert met_msg["report"]["secondary_clearance_deg"] == pytest.approx(20.0, abs=0.45)
        assert met_msg["report"]["land_width_mm"] == pytest.approx(1.0, abs=0.08)

    # 5. Latest artifact downloads: json, markdown, stl + invalid kind 400
    r_dl_json = client.get("/api/machines/custom_5axis_xyzbc_grinder/certification/latest/json")
    assert r_dl_json.status_code == 200
    assert r_dl_json.json()["verdict"] == "PASS"

    r_dl_md = client.get("/api/machines/custom_5axis_xyzbc_grinder/certification/latest/markdown")
    assert r_dl_md.status_code == 200
    assert "PASS" in r_dl_md.text and "ws_cert_unequal_4f.nc" in r_dl_md.text

    r_dl_stl = client.get("/api/machines/custom_5axis_xyzbc_grinder/certification/latest/stl")
    assert r_dl_stl.status_code == 200
    assert len(r_dl_stl.content) > 84
    tm_dl = trimesh.load_mesh(trimesh.util.wrap_as_stream(r_dl_stl.content), file_type="stl")
    assert tm_dl.is_watertight

    assert (
        client.get("/api/machines/custom_5axis_xyzbc_grinder/certification/latest/exe").status_code
        == 400
    )

    # 6. Workspace sample certification via workspace_sample_filename
    r_ws_sample = client.post(
        "/api/machines/mr_ae20_4axis_grinder/certification/run",
        json={
            "workspace_sample_filename": "endface_grinding_10mm_4flute.nc",
            "tool_recipe_id": "10mm_4flute_standard",
            "datum_mode": "auto_probe_and_touch_off",
            "max_steps_per_block": 2,
            "sync_to_session": False,
        },
    )
    assert r_ws_sample.status_code == 200
    sample_rep = r_ws_sample.json()
    assert sample_rep["verdict"] == "FAIL"
    assert sample_rep["smc604_606_release_authorized"] is False
    assert sample_rep["datum_summary"]["probe_latched"] is True

    # Workspace boundary strictly untouched
    assert _sha256_dir_files(TOOL_LIB_DIR) == before_tool_hashes
    assert _sha256_dir_files(WHEEL_LIB_DIR) == before_wheel_hashes
    assert _sha256_dir_files(OUTPUT_DIR) == before_out_hashes


