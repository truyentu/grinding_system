"""Regression & performance tests for M19 live-audit fixes:
- Fix 1: Rigid-motion-invariant local-frame virtual probing + watchlist-free crash check
  (`ConservativeCollisionEvaluator`) + prebuilt workpiece reuse in Bench SIL (`L02`).
- Fix 2: `CertificationTargets` `model_fields_set` preservation in `app.py` + adjacent-flute
  clearance on Studio `Ø10..12 mm` 6-flute unequal `β=30°..35°` complete single-setup regrind.
"""

from __future__ import annotations

import math
import time
from pathlib import Path

from fastapi.testclient import TestClient
import pytest

from machine_sim.cam.mr_ae20_dualwheel_synthesizer import (
    MrAe20DualWheelCamParams,
    synthesize_mr_ae20_dualwheel_cam,
)
from machine_sim.cam.mr_ae20_probing import (
    MrAe20MountingUncertainty,
    MrAe20ProbingConfig,
    run_mr_ae20_two_station_probing,
)
from machine_sim.cam.smc600_bench_sil import _qualify_probe_l02_sil
from machine_sim.certification.grinder_cert_gate import CertificationTargets
from machine_sim.certification.workspace_catalog import (
    GrinderToolRecipe,
    load_workspace_tool_recipes,
)
from machine_sim.core.manifest_schema import MachineManifest
from machine_sim.server.app import _resolve_certification_targets, create_app

STUDIO_ROOT = Path(__file__).resolve().parents[2]
DUALWHEEL_DIR = STUDIO_ROOT / "machines" / "mr_ae20_dualwheel_grinder"


def _build_d12_6f_unequal_recipe() -> GrinderToolRecipe:
    return GrinderToolRecipe(
        recipe_id="perf_d12_6f_unequal",
        name="Perf Ø12 6F Unequal",
        diameter_mm=12.0,
        num_flutes=6,
        flute_c_angles_deg=[0.0, 56.0, 120.0, 176.0, 240.0, 296.0],
        helix_angle_deg=35.0,
        stickout_mm=58.0,
        flute_length_mm=20.0,
        overall_length_mm=85.0,
        shank_diameter_mm=12.0,
        primary_clearance_deg=8.0,
        secondary_clearance_deg=20.0,
        primary_land_width_mm=0.95,
    )


def test_fix1_local_frame_probing_preserves_sub_micron_accuracy_and_runs_fast() -> None:
    """Fix 1: 6-flute unequal all-flute integrity probing must preserve exact metrology
    (`<= 2 µm` stickout, `<= 0.05°` C0, `0` crashes) while completing in `< 8.0 s`
    (down from `~42 s`).
    """
    manifest = MachineManifest.load_file(DUALWHEEL_DIR / "machine.json")
    recipe = _build_d12_6f_unequal_recipe()
    actual_stickout_offset = -0.35
    actual_c0 = 127.4

    t0 = time.perf_counter()
    res = run_mr_ae20_two_station_probing(
        manifest,
        recipe,
        mounting=MrAe20MountingUncertainty(
            stickout_offset_mm=actual_stickout_offset,
            actual_c0_deg=actual_c0,
        ),
        config=MrAe20ProbingConfig(
            probe_all_flutes=True,
            verify_all_flutes_integrity=True,
        ),
        machine_dir=DUALWHEEL_DIR,
    )
    elapsed_s = time.perf_counter() - t0

    expected_stickout = recipe.effective_stickout_mm + actual_stickout_offset
    stickout_err_um = abs(res.measured_stickout_mm - expected_stickout) * 1000.0
    sym_p = res.symmetry_period_deg
    c0_err_deg = abs((res.c0_datum_deg - actual_c0 + 0.5 * sym_p) % sym_p - 0.5 * sym_p)

    assert stickout_err_um <= 2.0, f"Stickout error {stickout_err_um:.3f} um > 2.0 um"
    assert c0_err_deg <= 0.05, f"C0 error {c0_err_deg:.4f} deg > 0.05 deg"
    assert res.detected_flute_count == 6
    assert res.all_flutes_integrity_verified is True
    assert res.critical_collision_count == 0
    assert res.z_lifted_before_x_retract is True
    assert res.max_overtravel_mm < 1.5
    assert res.max_peripheral_sweep_mm < 1.5
    assert elapsed_s < 8.0, f"6-flute probing took {elapsed_s:.2f}s (expected < 8.0s)"


def test_fix1_bench_sil_probe_l02_reuses_workpiece_solid_and_runs_fast() -> None:
    """Fix 1: `_qualify_probe_l02_sil` must pass 100% repeatability and run `< 4.0 s`."""
    manifest = MachineManifest.load_file(DUALWHEEL_DIR / "machine.json")
    recipe = _build_d12_6f_unequal_recipe()

    t0 = time.perf_counter()
    ok, obs, metrics = _qualify_probe_l02_sil(
        manifest=manifest,
        tool_recipe=recipe,
        wheel_recipe=None,
        machine_dir=DUALWHEEL_DIR,
    )
    elapsed_s = time.perf_counter() - t0

    assert ok is True, f"L02 failed: {obs} {metrics}"
    assert elapsed_s < 4.0, f"_qualify_probe_l02_sil took {elapsed_s:.2f}s (expected < 4.0s)"


def test_fix2_resolve_certification_targets_preserves_explicit_model_fields_set() -> None:
    """Fix 2: Merging `body.targets` must NOT mark unset `target_od_*` fields in `model_fields_set`."""
    ws = {t.recipe_id: t for t in load_workspace_tool_recipes()}
    tool = ws["10mm_4flute_standard"]

    merged_default = _resolve_certification_targets(
        tool,
        {
            "target_primary_clearance_deg": 8.0,
            "target_secondary_clearance_deg": 20.0,
            "target_land_width_mm": 0.82,
        },
    )
    assert merged_default.target_land_width_mm == pytest.approx(0.82)
    assert "target_primary_clearance_deg" in merged_default.model_fields_set
    assert "target_land_width_mm" in merged_default.model_fields_set
    assert "target_od_primary_clearance_deg" not in merged_default.model_fields_set
    assert "target_od_secondary_clearance_deg" not in merged_default.model_fields_set
    assert "target_od_land_width_mm" not in merged_default.model_fields_set

    # Explicit OD override MUST still be preserved in model_fields_set
    merged_explicit_od = _resolve_certification_targets(
        tool,
        {
            "target_od_secondary_clearance_deg": 18.0,
            "target_secondary_clearance_deg": None,
        },
    )
    assert merged_explicit_od.target_secondary_clearance_deg is None
    assert merged_explicit_od.target_od_secondary_clearance_deg == pytest.approx(18.0)
    assert "target_od_secondary_clearance_deg" in merged_explicit_od.model_fields_set
    assert "target_od_land_width_mm" not in merged_explicit_od.model_fields_set


@pytest.mark.parametrize(
    ("recipe_id", "flute_angles", "helix_deg"),
    [
        ("10mm_4flute_standard", [0.0, 56.0, 120.0, 180.0, 236.0, 300.0], 30.0),
        ("10mm_4flute_standard", [0.0, 56.0, 120.0, 176.0, 240.0, 296.0], 30.0),
        ("12mm_4flute_long", [0.0, 56.0, 120.0, 176.0, 240.0, 296.0], 35.0),
    ],
)
def test_fix2_studio_6flute_unequal_complete_regrind_zero_edge_overcut(
    recipe_id: str,
    flute_angles: list[float],
    helix_deg: float,
) -> None:
    """Fix 2: Studio `GcodeDebuggerPanel` override of 4-flute workspace recipes (`Ø10 β=30°`, `Ø12 β=35°`)
    to 6-flute unequal with `complete_single_setup_regrind` must PASS both radial slices with
    zero adjacent-flute cutting-edge overcut.
    """
    manifest = MachineManifest.load_file(DUALWHEEL_DIR / "machine.json")
    ws = {t.recipe_id: t for t in load_workspace_tool_recipes()}
    base_tool = ws[recipe_id]
    tool = GrinderToolRecipe.model_validate(
        {
            **base_tool.model_dump(),
            "num_flutes": len(flute_angles),
            "flute_c_angles_deg": flute_angles,
            "helix_angle_deg": helix_deg,
        }
    )
    targets = _resolve_certification_targets(
        tool,
        {
            "target_primary_clearance_deg": float(base_tool.primary_clearance_deg),
            "target_secondary_clearance_deg": 20.0,
            "target_land_width_mm": round(max(0.42, min(0.95, 0.082 * base_tool.diameter_mm)), 4),
        },
    )

    syn = synthesize_mr_ae20_dualwheel_cam(
        manifest,
        tool,
        params=MrAe20DualWheelCamParams(
            cycle_mode="complete_single_setup_regrind",
            verify_all_flutes_integrity=True,
            rough_passes=0,
            finish_passes=1,
            spark_out_passes=0,
        ),
        targets=targets,
        max_steps_per_block=4,
        machine_dir=DUALWHEEL_DIR,
    )
    assert syn.certification.verdict == "PASS", (
        f"Failed {recipe_id} 6F β={helix_deg}: {syn.certification.failure_reasons}"
    )
    assert len(syn.certification.flute_results) == 6
    assert len(syn.certification.radial_slice_results) >= 2
    for rs in syn.certification.radial_slice_results:
        assert rs.slice_pass is True
        for rf in rs.flute_results:
            assert rf.overcut_detected is False, rf.overcut_reasons
            assert rf.flute_pass is True


def test_fix2_http_endpoint_studio_6flute_override_passes() -> None:
    """Fix 2 end-to-end API check via FastAPI TestClient matching Studio `GcodeDebuggerPanel` request."""
    app = create_app(machines_dir=STUDIO_ROOT / "machines")
    client = TestClient(app)
    resp = client.post(
        "/api/machines/mr_ae20_dualwheel_grinder/cam/synthesize-mr-ae20-dualwheel",
        json={
            "tool_recipe_id": "10mm_4flute_standard",
            "flute_c_angles_deg": [0.0, 56.0, 120.0, 180.0, 236.0, 300.0],
            "c0_datum_deg": 0.0,
            "helix_angle_deg": 30.0,
            "cycle_mode": "complete_single_setup_regrind",
            "verify_all_flutes_integrity": True,
            "rough_passes": 0,
            "finish_passes": 1,
            "spark_out_passes": 0,
            "targets": {
                "target_primary_clearance_deg": 8.0,
                "target_secondary_clearance_deg": 20.0,
                "target_land_width_mm": 0.82,
            },
            "max_steps_per_block": 4,
            "sync_to_session": False,
            "include_smc600_package": False,
            "include_pvt_package": True,
            "allow_live_hardware": False,
        },
    )
    assert resp.status_code == 200, resp.text
    payload = resp.json()
    assert payload["verdict"] == "PASS", payload.get("failure_reasons")
    assert payload["probing_summary"]["all_flutes_integrity_verified"] is True
    assert payload["probing_summary"]["detected_flute_count"] == 6
