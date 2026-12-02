"""Milestone M19 TDD Suite — Hardware-Faithful `MR-AE20` Motor-Top 2-Station Probe 3D Geometry,
6-Step Real End-Mill Grinding Workflow (`Probe1 -> Z=0 Face-Off -> Re-Probe1 -> Probe2 -> Gash -> Dual-Relief`
across `2..6` Equal/Unequal Flutes), Dynamic Stock Sensor Sync & HMI Probe Origin/Speed Calibration (`ReviewOnly=1`).
"""

from __future__ import annotations

import csv
import hashlib
import io
import json
import math
from pathlib import Path
from typing import Dict, List

from fastapi.testclient import TestClient
import numpy as np
import pytest

from machine_sim.cam.mr_ae20_dualwheel_synthesizer import (
    MrAe20DualWheelCamParams,
    run_mr_ae20_dualwheel_sil,
    synthesize_mr_ae20_dualwheel_cam,
)
from machine_sim.cam.mr_ae20_probing import (
    MrAe20MountingUncertainty,
    MrAe20ProbingConfig,
    run_mr_ae20_two_station_probing,
)
from machine_sim.cam.smc600_basic_post import compile_smc600_basic_package
from machine_sim.cam.smc600_bench_sil import (
    DEFAULT_WORKSPACE_BENCH_STATUS_JSON,
    run_smc600_bench_sil_qualification,
    run_smc600_pvt_bench_sil,
)
from machine_sim.cam.smc600_pvt_post import compile_smc600_pvt_package
from machine_sim.certification.grinder_cert_gate import CertificationTargets, GrinderToolRecipe
from machine_sim.core.collision_engine import CollisionEngine, ProcessIOState
from machine_sim.core.geometry_builder import build_link_solid, build_workpiece_blank_solid
from machine_sim.core.kinematic_tree import KinematicTreeSolver
from machine_sim.core.manifest_schema import CylinderGeometrySpec, MachineManifest
from machine_sim.core.virtual_sensors import VirtualSensorEngine
from machine_sim.drivers.trajectory_player import (
    WORKPIECE_ID,
    TrajectoryPlayer,
    home_axes_for_manifest,
)
from machine_sim.hmi import (
    build_default_operator_hmi_profile,
    build_mr_ae20_cam_params_from_hmi_values,
    export_operator_hmi_register_map,
    render_register_map_csv,
    render_register_map_markdown,
)
from machine_sim.plugins.grinding_subtractive import GrindingSubtractivePlugin
from machine_sim.server.app import create_app

STUDIO_ROOT = Path(__file__).resolve().parents[2]
DUALWHEEL_DIR = STUDIO_ROOT / "machines" / "mr_ae20_dualwheel_grinder"
LEGACY_4AXIS_JSON = STUDIO_ROOT / "machines" / "mr_ae20_4axis_grinder" / "machine.json"


# ===========================================================================
# M19.1 — Motor-Top 2-Station Probe 3D Geometry & Zero Cross-Slide Collision
# ===========================================================================


def test_m19_1_motor_top_two_probe_3d_geometry_and_zero_cross_slide_collision_18_to_58mm() -> None:
    """Verify `setter_housing`, `ltc1_rotary_setter` (`IN21`) & `ltc0_axial_setter` (`IN20`)
    sit on top of `z_slide_head` (`Y < 0`, above wheel center `~+45.8 mm`) in exact operator left->right
    order (`Wheel #1 -> Wheel #2 -> ltc1 -> ltc0`), and lowering `q_Z = -46..-55 mm` has `0` CRITICAL crashes
    across `stickout = 18..58 mm`.
    """
    manifest = MachineManifest.load_file(DUALWHEEL_DIR / "machine.json")
    solids = {lk.id: build_link_solid(lk, base_dir=DUALWHEEL_DIR) for lk in manifest.links}
    solver = KinematicTreeSolver(manifest)

    # 1. J_Z travel limits widened for deep motor-top probing (`[-65, +77.5]`)
    j_z = manifest.get_joint(manifest.axis_mapping["Z"])
    assert j_z.limits is not None
    assert float(j_z.limits[0]) <= -65.0
    assert float(j_z.limits[1]) >= 77.5

    q0 = {"X": 0.0, "Y": 0.0, "Z": 0.0, "C": 0.0}
    st0 = solver.solve(q0, enforce_limits=False)

    # 2. Canonical M16-M18 axes preserved
    np.testing.assert_allclose(st0.mount_poses["workpiece"][:3, 2], [1.0, 0.0, 0.0], atol=1e-6)
    np.testing.assert_allclose(st0.link_poses["grinding_wheel"][:3, 2], [0.0, 1.0, 0.0], atol=1e-6)
    z_wheel_center_0 = float(st0.link_poses["grinding_wheel"][2, 3])
    z_wp_center = float(st0.mount_poses["workpiece"][2, 3])
    assert z_wheel_center_0 == pytest.approx(z_wp_center, abs=1e-6)

    def _world_aabb(link_id: str, kin_state=st0) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        pose = kin_state.link_poses[link_id]
        sol = solids[link_id]
        c_w = (pose[:3, :3] @ sol.local_center) + pose[:3, 3]
        he_w = np.abs(pose[:3, :3]) @ sol.local_half_extents
        return c_w - he_w, c_w + he_w, c_w

    # 3. Compact motor box `z_slide_head` (`z_local_max ≈ +36 mm < R_wheel2 = 62.5 mm`, `Y < 0`)
    motor_min, motor_max, _ = _world_aabb("z_slide_head")
    motor_z_local_max = float(motor_max[2] - z_wheel_center_0)
    assert 28.0 <= motor_z_local_max <= 38.0
    assert float(motor_max[1]) < 0.0

    # 4. Compact +X extent of `y_saddle` & `x_table` (`X_max < +12.0 mm` at q_X = 0 and probing strokes)
    saddle_min, saddle_max, _ = _world_aabb("y_saddle")
    table_min, table_max, _ = _world_aabb("x_table")
    assert float(saddle_max[0]) < 12.0
    assert float(table_max[0]) < 12.0

    # 5. Motor-top 2-station probe housing & sensors (`Y < 0`, above wheel center)
    housing_min, housing_max, housing_c = _world_aabb("setter_housing")
    ltc1_min, ltc1_max, ltc1_c = _world_aabb("ltc1_rotary_setter")
    ltc0_min, ltc0_max, ltc0_c = _world_aabb("ltc0_axial_setter")

    assert float(housing_max[1]) < 0.0, "setter_housing must be on motor side (Y < 0)"
    assert float(housing_min[2] - z_wheel_center_0) >= motor_z_local_max - 1.0

    # ltc1_rotary_setter: visible horizontal flat blade in lower-left recess, bottom at z_local ≈ +45.0 mm, Y ≈ -39 mm
    ltc1_bottom_z_local = float(ltc1_min[2] - z_wheel_center_0)
    assert ltc1_bottom_z_local == pytest.approx(45.0, abs=1.0)
    assert float(ltc1_c[1]) == pytest.approx(-39.0, abs=3.0)
    assert float(ltc1_max[1] - ltc1_min[1]) >= 8.0
    assert float(ltc1_max[2] - ltc1_min[2]) >= 1.0

    # ltc0_axial_setter: Ø8-10 mm round alloy button on front face at Y ≈ -68 mm, center at z_local ≈ +45.8 mm
    ltc0_link = manifest.get_link("ltc0_axial_setter")
    assert isinstance(ltc0_link.geometry, CylinderGeometrySpec)
    ltc0_diam_mm = 2.0 * float(ltc0_link.geometry.radius)
    assert 8.0 <= ltc0_diam_mm <= 10.0
    ltc0_center_z_local = float(ltc0_c[2] - z_wheel_center_0)
    assert ltc0_center_z_local == pytest.approx(45.8, abs=1.0)
    assert float(ltc0_c[1]) == pytest.approx(-68.0, abs=3.0)

    # Exact left-to-right ordering viewed from operator front (+Y looking -Y):
    # Wheel #1 (+Y outer) > Wheel #2 (+Y inner) > ltc1_rotary_setter (-39) > ltc0_axial_setter (-68)
    y_wheel1_center = 18.0
    y_wheel2_center = 5.0
    assert y_wheel1_center > y_wheel2_center > float(ltc1_c[1]) > float(ltc0_c[1])

    # 6. Zero CRITICAL collisions when head lowers to q_Z = -46..-55 mm across stickout = 18..58 mm
    col = CollisionEngine(manifest, solids)
    x_collet_0 = float(st0.mount_poses["workpiece"][0, 3])
    x_ltc0_front = float(ltc0_min[0])
    x_ltc1_center = float(ltc1_c[0])

    for stickout_mm in (18.0, 26.0, 35.0, 46.0, 58.0):
        for diam_mm in (4.0, 10.0, 20.0):
            wp = build_workpiece_blank_solid(
                diameter_mm=diam_mm, length_mm=stickout_mm + 25.0, stickout_mm=stickout_mm
            )
            col.set_dynamic_solid(WORKPIECE_ID, wp, mount_name="workpiece")

            # Station 1 approach & deep Z sweep (-45.8 .. -55.0 mm)
            qx_s1_app = (x_ltc0_front - 1.5) - x_collet_0 - stickout_mm
            for qz_test in (-45.8, -50.0, -55.0):
                st_s1 = solver.solve(
                    {"X": qx_s1_app, "Y": float(ltc0_c[1]), "Z": qz_test, "C": 0.0},
                    enforce_limits=True,
                )
                rep_s1 = col.check(st_s1, ProcessIOState(spindle_on=False, is_rapid=False))
                assert rep_s1.has_fatal_crash is False, (
                    f"Fatal crash at stickout={stickout_mm}, D={diam_mm}, q_Z={qz_test}: "
                    f"{[(e.a, e.b, e.level) for e in rep_s1.events]}"
                )

            # Station 2 safe-high pocket entry (tool inside lower-left cutout notch!)
            r_t = 0.5 * diam_mm
            qz_s2_high = (z_wp_center + r_t + 4.0) - float(ltc1_min[2])
            qx_s2_in = (x_ltc1_center + 2.5) - x_collet_0 - stickout_mm
            qy_s2 = float(ltc1_min[1]) - 0.55 * r_t
            st_s2 = solver.solve(
                {"X": qx_s2_in, "Y": qy_s2, "Z": qz_s2_high, "C": 0.0},
                enforce_limits=True,
            )
            rep_s2 = col.check(st_s2, ProcessIOState(spindle_on=False, is_rapid=False))
            assert rep_s2.has_fatal_crash is False, (
                f"Station 2 pocket crash at stickout={stickout_mm}, D={diam_mm}: "
                f"{[(e.a, e.b, e.level) for e in rep_s2.events]}"
            )


def test_m19_1_sample_cycle_executes_real_6step_workflow_collision_free() -> None:
    """Verify `machines/mr_ae20_dualwheel_grinder/sample_cycle.json` executes the 6-step physical workflow."""
    manifest = MachineManifest.load_file(DUALWHEEL_DIR / "machine.json")
    cycle_data = json.loads((DUALWHEEL_DIR / "sample_cycle.json").read_text(encoding="utf-8"))
    solids = {lk.id: build_link_solid(lk, base_dir=DUALWHEEL_DIR) for lk in manifest.links}

    wp_spec = cycle_data["workpiece"]
    plugin = GrindingSubtractivePlugin(
        wheel_manifold=solids["grinding_wheel"].manifold,
        wheel_spec=manifest.get_link("grinding_wheel").geometry,
    )
    plugin.initialize_workpiece(wp_spec)

    player = TrajectoryPlayer.from_manifest_and_cycle(
        manifest, DUALWHEEL_DIR, cycle_data, solids=solids, process_plugin=plugin
    )
    summary = player.run_all(stop_on_crash=True)
    assert summary.crashed is False
    in20_events = [ev for ev in summary.probe_events if ev.plc_input == "IN20"]
    in21_events = [ev for ev in summary.probe_events if ev.plc_input == "IN21"]
    assert len(in20_events) >= 2, "sample_cycle.json must latch IN20 twice (Step 1 + Step 3 Re-Probe)"
    assert len(in21_events) >= 1, "sample_cycle.json must latch IN21 (Step 4 Rotary Flute Probe)"


# ===========================================================================
# M19.2 — 6-Step Closed-Loop Workflow, Dynamic Sensor Sync, Dual-IN20 & 2..6 Flutes
# ===========================================================================


def test_m19_2_step1_probe_rejects_rapid_premature_hit_and_max_search_miss() -> None:
    """Verify Step 1 rejects premature rapid `G0` contact and search-window timeout safely."""
    manifest = MachineManifest.load_file(DUALWHEEL_DIR / "machine.json")
    recipe = GrinderToolRecipe(
        recipe_id="m19_s1_guard",
        name="M19 Step 1 Guard",
        diameter_mm=10.0,
        num_flutes=4,
        flute_length_mm=20.0,
        overall_length_mm=75.0,
        shank_diameter_mm=10.0,
        stickout_mm=38.0,
        helix_angle_deg=35.0,
    )

    # 1. Premature contact during rapid approach (stickout +2.5 mm > approach_clearance_mm = 1.2 mm)
    with pytest.raises(ValueError, match="RAPID|PREMATURE|APPROACH"):
        run_mr_ae20_two_station_probing(
            manifest,
            recipe,
            mounting=MrAe20MountingUncertainty(stickout_offset_mm=2.5, actual_c0_deg=15.0),
            config=MrAe20ProbingConfig(
                pocket_x_approach_clearance_mm=1.2,
                max_search_distance_mm=6.0,
            ),
            machine_dir=DUALWHEEL_DIR,
        )

    # 2. Search window exceeded without touch (approach 2.0 mm + stickout -1.5 mm = 3.5 mm > max_search 2.2 mm)
    with pytest.raises(ValueError, match="SEARCH|EXCEEDED|failed to latch"):
        run_mr_ae20_two_station_probing(
            manifest,
            recipe,
            mounting=MrAe20MountingUncertainty(stickout_offset_mm=-1.5, actual_c0_deg=15.0),
            config=MrAe20ProbingConfig(
                pocket_x_approach_clearance_mm=2.0,
                max_search_distance_mm=2.2,
            ),
            machine_dir=DUALWHEEL_DIR,
        )


def test_m19_2_six_step_workflow_reprobe_x0_squared_dynamic_sensor_sync_and_dual_in20_sil() -> None:
    """Verify exact 6-step physical workflow:
    Step 1 (`IN20` raw) -> Step 2 (`q_Z=0` Face-Off `C+360°`, +2nd Y step on Ø20/W2=7.5)
    -> Step 3 (`M5` `spindle_on=False` Re-Probe `IN20` on dynamically cut stock `X0_squared`)
    -> Step 4 (`IN21` continuous `+C` unwrapped, `c0_error <= 0.05°` at `X0_squared`)
    -> Step 5 (`Wheel #1` `q_Z > 0` Gash) -> Step 6 (`Wheel #2` `q_Z < 0` Secondary -> Primary + `reference_tip_z_mm`),
    passing `HeadlessBatchRunner`, `127.0.0.1` SoftPLC SIL, and `SMC604-BAS` BASIC/PVT Bench SIL.
    """
    bench_before = hashlib.sha256(DEFAULT_WORKSPACE_BENCH_STATUS_JSON.read_bytes()).hexdigest()
    legacy_before = hashlib.sha256(LEGACY_4AXIS_JSON.read_bytes()).hexdigest()

    manifest = MachineManifest.load_file(DUALWHEEL_DIR / "machine.json")

    # Test with faceoff_stock_mm = 0.30 mm (> default max_apex_drop_mm = 0.25 mm!) so certification
    # ONLY passes if Step 2 physically removed 0.30 mm, Step 3 re-latched X0_squared (+0.30 mm),
    # and Metrology evaluated apex_drop at reference_tip_z_mm = X0_squared!
    recipe_10 = GrinderToolRecipe(
        recipe_id="m19_6step_d10",
        name="M19 6-Step D10",
        diameter_mm=10.0,
        num_flutes=4,
        flute_length_mm=22.0,
        overall_length_mm=75.0,
        shank_diameter_mm=10.0,
        stickout_mm=38.0,
        helix_angle_deg=35.0,
        primary_clearance_deg=8.0,
        secondary_clearance_deg=20.0,
        primary_land_width_mm=0.95,
        flute_c_angles_deg=[0.0, 85.0, 180.0, 265.0],
    )
    params_10 = MrAe20DualWheelCamParams(
        cycle_mode="endface_only",
        faceoff_stock_mm=0.30,
        pocket_x_approach_clearance_mm=3.0,
        max_search_distance_mm=7.5,
        probe_fast_feed_mm_min=480.0,
        probe_feed_mm_min=60.0,
        wheel1_wear_mm=0.3,
        wheel2_wear_mm=0.5,
        rough_passes=0,
        finish_passes=1,
        spark_out_passes=0,
    )
    mnt = MrAe20MountingUncertainty(stickout_offset_mm=0.65, actual_c0_deg=143.2)

    syn = synthesize_mr_ae20_dualwheel_cam(
        manifest,
        recipe_10,
        params=params_10,
        mounting=mnt,
        machine_dir=DUALWHEEL_DIR,
    )
    assert syn.certification.verdict == "PASS", syn.certification.failure_reasons
    assert syn.faceoff_removed_volume_mm3 > 0.5
    assert syn.gash_removed_volume_mm3 > 0.0

    # Verify raw stickout (38.65 mm) vs squared stickout (38.35 mm) and X0_squared shift (+0.30 mm)
    assert syn.probing.raw_measured_stickout_mm == pytest.approx(38.65, abs=0.002)
    assert syn.probing.measured_stickout_mm == pytest.approx(38.35, abs=0.003)
    assert (
        syn.probing.latched_x0_squared_axis_mm - syn.probing.raw_latched_x0_axis_mm
    ) == pytest.approx(0.30, abs=0.003)
    assert syn.resolved_targets.reference_tip_z_mm == pytest.approx(38.35, abs=0.003)

    # Verify HeadlessBatchRunner actually latched IN20 TWICE on dynamic stock (Pass 2 X == Pass 1 X + 0.30 mm!)
    probe_evs = syn.certification.datum_summary.probe_events
    in20_evs = [e for e in probe_evs if e.get("plc_input") == "IN20"]
    in21_evs = [e for e in probe_evs if e.get("plc_input") == "IN21"]
    assert len(in20_evs) == 2, f"Expected 2 IN20 latches in batch certification, got {len(in20_evs)}"
    assert len(in21_evs) == 1
    dx_reprobe = float(in20_evs[1]["latched_axes"]["X"]) - float(in20_evs[0]["latched_axes"]["X"])
    assert dx_reprobe == pytest.approx(0.30, abs=0.005)

    # Verify 6-step segment structure, q_Z == 0 during Op 1 Face-Off, M5 before Step 3, and monotonic unwrapped C!
    segs = syn.motion_plan.segments
    ltc0_segs = [s for s in segs if s.phase == "probe_search_ltc0"]
    ltc1_segs = [s for s in segs if s.phase == "probe_search_ltc1"]
    faceoff_segs = [s for s in segs if s.facet_kind == "faceoff" and s.spindle_on]
    gash_segs = [s for s in segs if s.facet_kind == "gash" and s.spindle_on]
    sec_segs = [s for s in segs if s.facet_kind == "secondary" and s.spindle_on]
    prim_segs = [s for s in segs if s.facet_kind == "primary" and s.spindle_on]

    assert len(ltc0_segs) == 2
    assert len(ltc1_segs) == 1
    assert len(faceoff_segs) >= 4
    assert ltc0_segs[0].segment_index < faceoff_segs[0].segment_index
    assert faceoff_segs[-1].segment_index < ltc0_segs[1].segment_index
    assert ltc0_segs[1].segment_index < ltc1_segs[0].segment_index
    assert ltc1_segs[0].segment_index < gash_segs[0].segment_index
    assert gash_segs[-1].segment_index < sec_segs[0].segment_index
    assert sec_segs[-1].segment_index < prim_segs[0].segment_index

    # Step 1 & Step 3 must have spindle_on=False and q_Z ≈ -45.8 mm; Step 2 has q_Z == 0.0 mm; Step 5 has q_Z > 0; Step 6 has q_Z < 0
    assert all(not s.spindle_on for s in segs if s.arm_probe)
    assert float(ltc0_segs[0].target_axes["Z"]) == pytest.approx(-45.8, abs=1.0)
    assert float(ltc0_segs[1].target_axes["Z"]) == pytest.approx(-45.8, abs=1.0)
    assert all(abs(float(s.target_axes["Z"])) <= 1e-5 for s in faceoff_segs)
    assert sum(float(s.delta_axes["C"]) for s in faceoff_segs) >= 360.0 - 1e-3
    assert all(float(s.target_axes["Z"]) > 20.0 for s in gash_segs)
    assert all(float(s.target_axes["Z"]) < -2.0 for s in sec_segs)
    assert all(float(s.target_axes["Z"]) < 0.0 for s in prim_segs)

    # C axis must NEVER rewind backward across the entire 6-step program!
    for s in segs:
        assert float(s.target_axes["C"]) >= float(s.start_axes["C"]) - 1e-6, (
            f"Backward C rewind detected at seg {s.segment_index} ({s.phase}): "
            f"{s.start_axes['C']} -> {s.target_axes['C']}"
        )

    # Verify Ø20 mm with narrow dressed W_wheel2 = 7.5 mm triggers automatic 2nd Y step during Op 1 Face-Off!
    recipe_20 = recipe_10.model_copy(
        update={
            "recipe_id": "m19_faceoff_d20_w75",
            "diameter_mm": 20.0,
            "shank_diameter_mm": 20.0,
            "primary_land_width_mm": 1.15,
        }
    )
    syn_20 = synthesize_mr_ae20_dualwheel_cam(
        manifest,
        recipe_20,
        params=params_10.model_copy(
            update={
                "faceoff_stock_mm": 0.12,
                "wheel2_width_mm": 7.5,
            }
        ),
        mounting=MrAe20MountingUncertainty(stickout_offset_mm=-0.40, actual_c0_deg=52.0),
        machine_dir=DUALWHEEL_DIR,
    )
    assert syn_20.certification.verdict == "PASS", syn_20.certification.failure_reasons
    faceoff_y_vals = {
        round(float(s.target_axes["Y"]), 3)
        for s in syn_20.motion_plan.segments
        if s.facet_kind == "faceoff" and s.spindle_on
    }
    assert len(faceoff_y_vals) >= 2, f"Expected >=2 Y positions on Ø20 with W2=7.5, got {faceoff_y_vals}"

    # Verify boundary case faceoff_stock_mm == 0.0 (cleanly skips Step 2 & Step 3)
    syn_zero_fo = synthesize_mr_ae20_dualwheel_cam(
        manifest,
        recipe_10,
        params=params_10.model_copy(update={"faceoff_stock_mm": 0.0}),
        mounting=mnt,
        machine_dir=DUALWHEEL_DIR,
    )
    assert syn_zero_fo.certification.verdict == "PASS"
    assert syn_zero_fo.faceoff_removed_volume_mm3 == 0.0
    assert sum(1 for s in syn_zero_fo.motion_plan.segments if s.phase == "probe_search_ltc0") == 1

    # Verify 127.0.0.1 SoftPLC SIL & SMC604-BAS BASIC + Bench SIL on 2-pass IN20 plan
    sil_rep = run_mr_ae20_dualwheel_sil(syn, host="127.0.0.1", allow_live_hardware=False)
    assert sil_rep.sil_pass is True, sil_rep.failure_reasons
    assert sil_rep.probe_in20_latched is True
    assert sil_rep.probe_in21_latched is True

    bas_pkg = compile_smc600_basic_package(
        syn.motion_plan, syn.certification, allow_live_hardware=False
    )
    assert bas_pkg.review_only == 1
    assert bas_pkg.static_audit.audit_pass is True
    assert bas_pkg.static_audit.sdk_export_count == 1014
    assert "DatumOffsetX=DatumOffsetX+LatchPosX-NominalLatchX" in bas_pkg.basic_source
    in20_hmi_steps = [s for s in bas_pkg.hmi_recipe.steps if s.arm_probe_in20]
    assert len(in20_hmi_steps) == 2

    bench_bas = run_smc600_bench_sil_qualification(
        plan=syn.motion_plan,
        manifest=syn.effective_manifest,
        tool_recipe=syn.tool_recipe,
        host="127.0.0.1",
        allow_live_hardware=False,
        machine_dir=DUALWHEEL_DIR,
    )
    assert bench_bas.qualification_status == "SIL_SIMULATED_PASS"
    assert bench_bas.passed_cases == 9

    assert hashlib.sha256(DEFAULT_WORKSPACE_BENCH_STATUS_JSON.read_bytes()).hexdigest() == bench_before
    assert hashlib.sha256(LEGACY_4AXIS_JSON.read_bytes()).hexdigest() == legacy_before


@pytest.mark.parametrize(
    ("diameter_mm", "num_flutes", "flute_angles", "helix_deg", "cycle_mode"),
    [
        (6.0, 2, [0.0, 172.0], 30.0, "endface_only"),
        (8.0, 3, [0.0, 115.0, 235.0], -32.0, "endface_only"),
        (10.0, 5, [0.0, 72.0, 144.0, 216.0, 288.0], 35.0, "endface_only"),
        (12.0, 5, [0.0, 68.0, 140.0, 214.0, 286.0], 38.0, "complete_single_setup_regrind"),
        (10.0, 6, [0.0, 60.0, 120.0, 180.0, 240.0, 300.0], 35.0, "endface_only"),
        (16.0, 6, [0.0, 56.0, 120.0, 176.0, 240.0, 296.0], -35.0, "complete_single_setup_regrind"),
    ],
)
def test_m19_2_probing_and_6step_cam_across_2_to_6_equal_and_unequal_flutes(
    diameter_mm: float,
    num_flutes: int,
    flute_angles: List[float],
    helix_deg: float,
    cycle_mode: str,
) -> None:
    """Verify full `2..6` equal & unequal flute probing (`c0_error <= 0.05°`, all-flute integrity)
    and 6-step End-Face / Complete Single-Setup Regrind + PVT compilation.
    """
    manifest = MachineManifest.load_file(DUALWHEEL_DIR / "machine.json")
    land_w = round(max(0.42, min(0.95, 0.082 * diameter_mm)), 3)
    stickout = 58.0 if cycle_mode != "endface_only" else 38.0
    recipe = GrinderToolRecipe(
        recipe_id=f"m19_z{num_flutes}_d{int(diameter_mm)}",
        name=f"M19 Z{num_flutes} D{diameter_mm}",
        diameter_mm=diameter_mm,
        num_flutes=num_flutes,
        flute_length_mm=16.0,
        overall_length_mm=85.0,
        shank_diameter_mm=diameter_mm,
        stickout_mm=stickout,
        helix_angle_deg=helix_deg,
        primary_clearance_deg=8.0,
        secondary_clearance_deg=20.0,
        primary_land_width_mm=land_w,
        flute_c_angles_deg=flute_angles,
    )
    actual_c0 = 127.4
    syn = synthesize_mr_ae20_dualwheel_cam(
        manifest,
        recipe,
        params=MrAe20DualWheelCamParams(
            cycle_mode=cycle_mode,  # type: ignore[arg-type]
            faceoff_stock_mm=0.10,
            verify_all_flutes_integrity=True,
            rough_passes=0,
            finish_passes=1,
            spark_out_passes=0,
        ),
        mounting=MrAe20MountingUncertainty(stickout_offset_mm=-0.35, actual_c0_deg=actual_c0),
        machine_dir=DUALWHEEL_DIR,
    )
    assert syn.certification.verdict == "PASS", (
        f"Failed D{diameter_mm} Z{num_flutes} ({cycle_mode}): {syn.certification.failure_reasons}"
    )
    assert len(syn.certification.flute_results) == num_flutes
    assert syn.probing.detected_flute_count == num_flutes
    assert syn.probing.all_flutes_integrity_verified is True

    sym_p = syn.probing.symmetry_period_deg
    fo_removed = float(syn.probing.faceoff_stock_removed_mm)
    true_c0_squared = actual_c0 + (
        360.0 * fo_removed * math.tan(math.radians(helix_deg)) / (math.pi * diameter_mm)
    )
    c0_err = abs((syn.probing.c0_datum_deg - true_c0_squared + 0.5 * sym_p) % sym_p - 0.5 * sym_p)
    assert c0_err <= 0.05, f"C0 error {c0_err:.4f} deg > 0.05 deg on Z{num_flutes}"

    if cycle_mode == "complete_single_setup_regrind":
        pvt_pkg = compile_smc600_pvt_package(
            syn.motion_plan, syn.certification, allow_live_hardware=False
        )
        assert pvt_pkg.static_audit.audit_pass is True
        assert pvt_pkg.kinematic_audit.audit_pass is True
        assert "DatumOffsetX=DatumOffsetX+LatchPosX-NominalLatchX" in pvt_pkg.basic_source
        pvt_bench = run_smc600_pvt_bench_sil(
            pvt_pkg,
            plan=syn.motion_plan,
            manifest=syn.effective_manifest,
            tool_recipe=syn.tool_recipe,
            host="127.0.0.1",
            allow_live_hardware=False,
            machine_dir=DUALWHEEL_DIR,
        )
        assert pvt_bench.qualification_status == "SIL_SIMULATED_PASS"
        assert pvt_bench.passed_cases == 11


# ===========================================================================
# M19.3 — Operator HMI (Tab 1 & Tab 3 Probe Calibration, 2..6 Flutes & API)
# ===========================================================================


def test_m19_3_operator_hmi_profile_probe_calibration_registers_and_fastapi_bridge() -> None:
    """Verify `mr_ae20_dualwheel_grinder` OperatorHmiProfile defaults to `endface_only`,
    exposes `faceoff_stock_mm` + `2..6` equal/unequal `flute_mode` + PIN-locked Tab 3
    2-Probe Origin & Safe Search Calibration exported 1:1 to Weintek/MCGS and wired to CAM API.
    """
    manifest = MachineManifest.load_file(DUALWHEEL_DIR / "machine.json")
    profile = build_default_operator_hmi_profile(manifest)

    fields_by_id = {
        fld.field_id: (grp.tab_target, fld)
        for grp in profile.parameter_groups
        for fld in grp.fields
    }

    # 1. Tab 1 defaults & 2..6 equal/unequal flutes
    assert fields_by_id["cycle_mode"][1].default_value == "endface_only"
    assert "faceoff_stock_mm" in fields_by_id
    assert fields_by_id["faceoff_stock_mm"][0] == "recipe"
    assert 0.08 <= float(fields_by_id["faceoff_stock_mm"][1].default_value) <= 0.15

    flute_opts = {opt.value for opt in fields_by_id["flute_mode"][1].options}
    expected_flute_modes = {
        "2_equal",
        "2_unequal",
        "3_equal",
        "3_unequal",
        "4_equal",
        "4_unequal_85_95",
        "5_equal",
        "5_unequal",
        "6_equal",
        "6_unequal",
    }
    assert expected_flute_modes.issubset(flute_opts)

    # 2. Tab 3 PIN-locked 2-Station Probe Origin & Safe Search Calibration fields
    probe_cal_fields = (
        "setter_offset_x_mm",
        "setter_offset_y_mm",
        "setter_offset_z_mm",
        "pocket_x_approach_clearance_mm",
        "max_search_distance_mm",
        "probe_fast_feed_mm_min",
        "probe_latch_feed_mm_min",
    )
    for fid in probe_cal_fields:
        assert fid in fields_by_id, f"Missing Tab 3 probe calibration field '{fid}'"
        tab_t, fld = fields_by_id[fid]
        assert tab_t == "calibration"
        assert fld.requires_pin is True
        assert fld.modbus_register is not None

    # 3. Export 1:1 non-overlapping Weintek/MCGS register map (.json/.csv/.md)
    reg_doc = export_operator_hmi_register_map(profile, manifest=manifest)
    assert reg_doc.zero_overlap_verified is True
    exported_keys = {e.entry_id for e in reg_doc.entries}
    for fid in ("faceoff_stock_mm", *probe_cal_fields):
        assert f"hmi_{fid}" in exported_keys, f"hmi_{fid} missing in exported register map"
    csv_rows = list(csv.DictReader(io.StringIO(render_register_map_csv(reg_doc))))
    assert len(csv_rows) == len(reg_doc.entries)
    md_text = render_register_map_markdown(reg_doc)
    assert "setter_offset_x_mm" in md_text and "probe_latch_feed_mm_min" in md_text

    # 4. Bridge HMI values -> CAM params & FastAPI endpoint
    hmi_vals: Dict[str, object] = {
        "diameter_mm": 12.0,
        "flute_mode": "6_unequal",
        "cycle_mode": "endface_only",
        "faceoff_stock_mm": 0.12,
        "setter_offset_x_mm": 0.08,
        "setter_offset_y_mm": -0.05,
        "setter_offset_z_mm": 0.04,
        "pocket_x_approach_clearance_mm": 3.2,
        "max_search_distance_mm": 7.5,
        "probe_fast_feed_mm_min": 540.0,
        "probe_latch_feed_mm_min": 55.0,
        "rough_passes": 0,
        "finish_passes": 1,
        "spark_out_passes": 0,
    }
    rec_6u, cam_p = build_mr_ae20_cam_params_from_hmi_values(hmi_vals)
    assert rec_6u.num_flutes == 6
    assert rec_6u.pitch_mode == "unequal"
    assert cam_p.cycle_mode == "endface_only"
    assert cam_p.faceoff_stock_mm == pytest.approx(0.12)
    assert cam_p.setter_offset_xyz_mm == pytest.approx((0.08, -0.05, 0.04))
    assert cam_p.pocket_x_approach_clearance_mm == pytest.approx(3.2)
    assert cam_p.max_search_distance_mm == pytest.approx(7.5)
    assert cam_p.probe_fast_feed_mm_min == pytest.approx(540.0)
    assert cam_p.probe_feed_mm_min == pytest.approx(55.0)

    client = TestClient(create_app())
    r_syn = client.post(
        "/api/machines/mr_ae20_dualwheel_grinder/cam/synthesize-mr-ae20-dualwheel",
        json={
            "tool_recipe": rec_6u.model_dump(mode="json"),
            "flute_c_angles_deg": list(rec_6u.flute_c_angles_deg),
            "cycle_mode": "endface_only",
            "faceoff_stock_mm": 0.12,
            "setter_offset_xyz_mm": [0.08, -0.05, 0.04],
            "pocket_x_approach_clearance_mm": 3.2,
            "max_search_distance_mm": 7.5,
            "probe_fast_feed_mm_min": 540.0,
            "probe_latch_feed_mm_min": 55.0,
            "stickout_offset_mm": 0.40,
            "actual_c0_deg": 93.5,
            "rough_passes": 0,
            "finish_passes": 1,
            "spark_out_passes": 0,
            "include_smc600_package": True,
            "sync_to_session": True,
            "allow_live_hardware": False,
        },
    )
    assert r_syn.status_code == 200, r_syn.text
    body = r_syn.json()
    assert body["verdict"] == "PASS", body.get("failure_reasons")
    assert len(body["flute_results"]) == 6
    assert body["probing_summary"]["c0_error_deg"] <= 0.05
    assert body["dualwheel_summary"]["faceoff_removed_volume_mm3"] > 0.0
    assert body["smc600_package"]["review_only"] == 1
    assert body["smc600_package"]["bench_sil_status"] == "SIL_SIMULATED_PASS"

    # Metrology slice endpoint must inspect at the new squared tip reference_tip_z_mm cleanly
    r_slice = client.post(
        "/api/machines/mr_ae20_dualwheel_grinder/metrology/slice",
        json={"run_default_cycle": False},
    )
    assert r_slice.status_code == 200, r_slice.text
    assert r_slice.json()["report"]["undercut_detected"] is False

    # Re-exporting SMC600 package from cache must preserve effective manifest (setter_offset_xyz_mm)
    r_exp = client.post(
        "/api/machines/mr_ae20_dualwheel_grinder/cam/export-smc600-package",
        json={"allow_live_hardware": False},
    )
    assert r_exp.status_code == 200, r_exp.text
    assert r_exp.json()["smc600_package"]["bench_sil_status"] == "SIL_SIMULATED_PASS"


@pytest.mark.parametrize(
    ("diameter_mm", "flute_mode", "helix_deg", "cycle_mode", "include_chamfer"),
    [
        (4.0, "6_unequal", -42.0, "endface_only", False),
        (4.0, "6_unequal", -42.0, "complete_single_setup_regrind", True),
        (6.0, "5_unequal", -40.0, "complete_single_setup_regrind", True),
        (6.0, "6_unequal", -42.0, "complete_single_setup_regrind", True),
        (20.0, "6_unequal", 42.0, "complete_single_setup_regrind", True),
    ],
)
def test_m19_2_hmi_small_and_large_5_to_6_unequal_flutes_complete_regrind_with_chamfer(
    diameter_mm: float,
    flute_mode: str,
    helix_deg: float,
    cycle_mode: str,
    include_chamfer: bool,
) -> None:
    """Verify HMI defaults (`primary=10°` on Ø4-6 mm, `include_corner_chamfer=True`, `|β|=40..42°`)
    pass both End-Face & Radial OD Metrology with zero neighbor-flute gouging across `5..6` unequal flutes.
    """
    manifest = MachineManifest.load_file(DUALWHEEL_DIR / "machine.json")
    hmi_input: Dict[str, object] = {
        "diameter_mm": diameter_mm,
        "flute_mode": flute_mode,
        "helix_angle_deg": helix_deg,
        "cycle_mode": cycle_mode,
        "include_corner_chamfer": include_chamfer,
        "faceoff_stock_mm": 0.10,
        "rough_passes": 0,
        "finish_passes": 1,
        "spark_out_passes": 0,
    }
    if cycle_mode == "endface_only":
        hmi_input["primary_clearance_deg"] = 10.0
        hmi_input["secondary_clearance_deg"] = 22.0
    recipe, params = build_mr_ae20_cam_params_from_hmi_values(hmi_input)
    syn = synthesize_mr_ae20_dualwheel_cam(
        manifest,
        recipe,
        params=params,
        mounting=MrAe20MountingUncertainty(stickout_offset_mm=-0.35, actual_c0_deg=110.0),
        machine_dir=DUALWHEEL_DIR,
    )
    assert syn.certification.verdict == "PASS", (
        f"Failed D={diameter_mm} {flute_mode} β={helix_deg} {cycle_mode} ch={include_chamfer}: "
        f"{syn.certification.failure_reasons}"
    )
    if include_chamfer and cycle_mode == "complete_single_setup_regrind":
        assert syn.chamfer_removed_volume_mm3 > 0.0


def test_m19_2_large_faceoff_stock_negative_stickout_armed_window_and_frame_metadata() -> None:
    """Verify large `faceoff_stock_mm = 1.20 mm` + `stickout_offset_mm = -1.50 mm` + pre-populated
    `measured_stickout_mm` completes quickly, arms Step 1 across full approach clearance, and preserves
    `FrameRecord` source metadata across multi-stage `HeadlessBatchRunner` sync.
    """
    import time

    manifest = MachineManifest.load_file(DUALWHEEL_DIR / "machine.json")
    recipe, params = build_mr_ae20_cam_params_from_hmi_values(
        {
            "diameter_mm": 10.0,
            "flute_mode": "4_unequal_85_95",
            "cycle_mode": "endface_only",
            "faceoff_stock_mm": 1.20,
            "pocket_x_approach_clearance_mm": 3.5,
            "max_search_distance_mm": 8.0,
            "rough_passes": 0,
            "finish_passes": 1,
            "spark_out_passes": 0,
        }
    )
    recipe_with_stale_meas = recipe.model_copy(update={"measured_stickout_mm": 38.0})
    t0 = time.perf_counter()
    syn = synthesize_mr_ae20_dualwheel_cam(
        manifest,
        recipe_with_stale_meas,
        params=params,
        mounting=MrAe20MountingUncertainty(stickout_offset_mm=-1.50, actual_c0_deg=77.0),
        machine_dir=DUALWHEEL_DIR,
    )
    elapsed_s = time.perf_counter() - t0
    assert elapsed_s < 120.0, f"Large faceoff_stock_mm=1.20 took {elapsed_s:.2f}s (>= 120s)"
    assert syn.certification.verdict == "PASS", syn.certification.failure_reasons
    expected_raw = float(recipe.stickout_mm) - 1.50
    assert syn.probing.raw_measured_stickout_mm == pytest.approx(expected_raw, abs=0.003)
    assert syn.probing.measured_stickout_mm == pytest.approx(expected_raw - 1.20, abs=0.004)
    assert syn.probing.faceoff_stock_removed_mm == pytest.approx(1.20, abs=0.005)

    # Step 1 armed search must begin >= 3.0 mm before raw_latched_x0 so +1.5 mm proud tools never hit unarmed!
    first_in20 = next(s for s in syn.motion_plan.segments if s.phase == "probe_search_ltc0")
    armed_pre_margin = float(syn.probing.raw_latched_x0_axis_mm) - float(first_in20.start_axes["X"])
    assert armed_pre_margin >= 3.0, (
        f"Step 1 armed G38.2 pre-latch margin {armed_pre_margin:.3f} mm < 3.0 mm (unarmed crash risk!)"
    )

    # Multi-stage HeadlessBatchRunner must preserve G-code debugger FrameRecord metadata
    assert any(bool(f.source_text) for f in syn.frames)
    assert any(f.step_id is not None for f in syn.frames)


def test_m19_3_configurator_custom_registers_around_ieee434_448_and_6step_air_cut() -> None:
    """Verify HMI Configurator overlap guard around `IEEE434..448`, custom `IEEE450` Weintek/MCGS export,
    and Safe `Air-Cut Dry-Run` on 6-step `mr_ae20_dualwheel_grinder` cycle (`0` collisions, `soft_limits_pass`).
    """
    from machine_sim.hmi.air_cut import AirCutDryRunConfig, compile_air_cut_dry_run
    from machine_sim.hmi.pin_auth import DEFAULT_ENGINEER_PIN

    client = TestClient(create_app())
    prof = client.get("/api/machines/mr_ae20_dualwheel_grinder/operator-hmi").json()

    # 1. Attempting to add a custom field at address 449 (overlapping probe_latch_feed_mm_min [448..449]) must fail 400
    bad_prof = json.loads(json.dumps(prof))
    bad_prof["parameter_groups"][-1]["fields"].append(
        {
            "field_id": "custom_overlap_449",
            "label": {"label_vi": "Trùng 449", "label_en": "Overlap 449"},
            "field_type": "number",
            "default_value": 1.0,
            "min_value": 0.0,
            "max_value": 10.0,
            "step": 0.1,
            "unit": "mm",
            "options": [],
            "requires_pin": True,
            "visible": True,
            "modbus_register": {
                "register_type": "IEEE_FLOAT32",
                "address": 449,
                "description": "overlaps 448..449",
            },
        }
    )
    r_bad = client.put(
        "/api/machines/mr_ae20_dualwheel_grinder/operator-hmi",
        json={"profile": bad_prof, "engineer_pin": DEFAULT_ENGINEER_PIN, "persist": False},
    )
    assert r_bad.status_code == 400

    # 2. Adding a custom field at IEEE450 succeeds and exports 1:1 in JSON/CSV/MD
    good_prof = json.loads(json.dumps(prof))
    good_prof["parameter_groups"][-1]["fields"].append(
        {
            "field_id": "custom_spark_dwell_s",
            "label": {"label_vi": "Thời gian dừng bóng", "label_en": "Spark Dwell Time"},
            "field_type": "number",
            "default_value": 0.25,
            "min_value": 0.0,
            "max_value": 5.0,
            "step": 0.05,
            "unit": "s",
            "options": [],
            "requires_pin": True,
            "visible": True,
            "modbus_register": {
                "register_type": "IEEE_FLOAT32",
                "address": 450,
                "description": "IEEE450 custom dwell",
            },
        }
    )
    r_good = client.put(
        "/api/machines/mr_ae20_dualwheel_grinder/operator-hmi",
        json={"profile": good_prof, "engineer_pin": DEFAULT_ENGINEER_PIN, "persist": False},
    )
    assert r_good.status_code == 200, r_good.text

    reg_json = client.get(
        "/api/machines/mr_ae20_dualwheel_grinder/operator-hmi/register-map/json"
    ).json()
    assert reg_json["zero_overlap_verified"] is True
    assert any(
        e["entry_id"] == "hmi_custom_spark_dwell_s" and e["weintek_address_1based"] == "4x_451"
        for e in reg_json["entries"]
    )
    reg_csv = client.get(
        "/api/machines/mr_ae20_dualwheel_grinder/operator-hmi/register-map/csv"
    ).text
    assert "hmi_custom_spark_dwell_s" in reg_csv and "400451" in reg_csv

    # Reset back to factory default
    r_rst = client.post(
        "/api/machines/mr_ae20_dualwheel_grinder/operator-hmi/reset-default",
        json={"engineer_pin": DEFAULT_ENGINEER_PIN, "persist": False},
    )
    assert r_rst.status_code == 200

    # 3. Safe Air-Cut Dry-Run on 6-step cycle passes soft limits & 0 collisions
    manifest = MachineManifest.load_file(DUALWHEEL_DIR / "machine.json")
    rec_air, prm_air = build_mr_ae20_cam_params_from_hmi_values(
        {
            "diameter_mm": 10.0,
            "flute_mode": "5_unequal",
            "cycle_mode": "endface_only",
            "faceoff_stock_mm": 0.12,
            "rough_passes": 0,
            "finish_passes": 1,
            "spark_out_passes": 0,
        }
    )
    syn_air = synthesize_mr_ae20_dualwheel_cam(
        manifest, rec_air, params=prm_air, machine_dir=DUALWHEEL_DIR
    )
    air_pkg = compile_air_cut_dry_run(
        manifest=syn_air.effective_manifest,
        motion_plan=syn_air.motion_plan,
        certification_report=syn_air.certification,
        gcode_text=syn_air.gcode_text,
        config=AirCutDryRunConfig(air_cut_z_offset_mm=15.0, air_cut_x_retract_mm=20.0),
        machine_dir=DUALWHEEL_DIR,
        workpiece_solid=syn_air.initial_workpiece_solid,
    )
    assert air_pkg.review_only == 1
    assert air_pkg.soft_limits_pass is True
    assert air_pkg.critical_collision_count == 0
    assert air_pkg.setter_collision_count == 0


def test_m19_2_d20_6unequal_explicit_sec20_beta42_and_complete_regrind_aircut_dry_run() -> None:
    """Regression test: explicit `secondary_clearance_deg = 20.0` (including Studio `targets` payload)
    on `Ø20 mm` `6_unequal` `β = 42°` `complete_single_setup_regrind` + `include_corner_chamfer = True`
    passes certification with zero `cutting_edge_overcut`, AND `compile_air_cut_dry_run` with
    `resolveRecommendedAirCutOffsets` (`air_cut_z_offset_mm = 0.0`, `air_cut_x_retract_mm = 55.0`)
    passes soft limits & 0 collisions under `J_Z.limits = [-65.0, +77.5]`.
    """
    from machine_sim.hmi.air_cut import AirCutDryRunConfig, compile_air_cut_dry_run

    manifest = MachineManifest.load_file(DUALWHEEL_DIR / "machine.json")
    j_z = manifest.get_joint(manifest.axis_mapping["Z"])
    assert j_z.limits == (-65.0, 77.5)

    recipe_20_sec20, params_20 = build_mr_ae20_cam_params_from_hmi_values(
        {
            "diameter_mm": 20.0,
            "flute_mode": "6_unequal",
            "helix_angle_deg": 42.0,
            "secondary_clearance_deg": 20.0,
            "cycle_mode": "complete_single_setup_regrind",
            "include_corner_chamfer": True,
            "faceoff_stock_mm": 0.10,
            "rough_passes": 0,
            "finish_passes": 1,
            "spark_out_passes": 0,
        }
    )
    assert recipe_20_sec20.secondary_clearance_deg == pytest.approx(20.0)
    # Emulate Studio GcodeDebuggerPanel passing explicit CertificationTargets with secondary=20.0
    studio_like_targets = CertificationTargets.model_validate(
        {
            **CertificationTargets.from_tool_recipe(recipe_20_sec20).model_dump(),
            "target_primary_clearance_deg": 8.0,
            "target_secondary_clearance_deg": 20.0,
            "target_land_width_mm": float(recipe_20_sec20.primary_land_width_mm),
        }
    )
    syn_20 = synthesize_mr_ae20_dualwheel_cam(
        manifest,
        recipe_20_sec20,
        params=params_20,
        mounting=MrAe20MountingUncertainty(stickout_offset_mm=-0.35, actual_c0_deg=110.0),
        targets=studio_like_targets,
        machine_dir=DUALWHEEL_DIR,
    )
    assert syn_20.certification.verdict == "PASS", (
        f"Failed Ø20 6_unequal β=42.0 with secondary_clearance_deg=20.0: "
        f"{syn_20.certification.failure_reasons}"
    )
    assert len(syn_20.certification.radial_slice_results) >= 2
    for rs in syn_20.certification.radial_slice_results:
        assert rs.slice_pass is True
        for fr in rs.flute_results:
            assert fr.overcut_detected is False, fr.overcut_reasons
            assert fr.measured_outer_diameter_mm >= 19.92

    # Also verify left-hand β = -42° (`|β| = 42°`) full 3D CAM certification + (0.0, 55.0) Air-Cut Dry-Run!
    rec_neg42, params_neg42 = build_mr_ae20_cam_params_from_hmi_values(
        {
            "diameter_mm": 20.0,
            "flute_mode": "6_unequal",
            "helix_angle_deg": -42.0,
            "secondary_clearance_deg": 20.0,
            "cycle_mode": "complete_single_setup_regrind",
            "include_corner_chamfer": True,
            "faceoff_stock_mm": 0.10,
            "rough_passes": 0,
            "finish_passes": 1,
            "spark_out_passes": 0,
        }
    )
    targets_neg42 = CertificationTargets.model_validate(
        {
            **CertificationTargets.from_tool_recipe(rec_neg42).model_dump(),
            "target_primary_clearance_deg": 8.0,
            "target_secondary_clearance_deg": 20.0,
            "target_land_width_mm": float(rec_neg42.primary_land_width_mm),
        }
    )
    syn_neg42 = synthesize_mr_ae20_dualwheel_cam(
        manifest,
        rec_neg42,
        params=params_neg42,
        mounting=MrAe20MountingUncertainty(stickout_offset_mm=0.35, actual_c0_deg=42.0),
        targets=targets_neg42,
        machine_dir=DUALWHEEL_DIR,
    )
    assert syn_neg42.certification.verdict == "PASS", (
        f"Failed Ø20 6_unequal β=-42.0 with secondary_clearance_deg=20.0: "
        f"{syn_neg42.certification.failure_reasons}"
    )
    for rs_n in syn_neg42.certification.radial_slice_results:
        assert rs_n.slice_pass is True
        for fr_n in rs_n.flute_results:
            assert fr_n.overcut_detected is False, fr_n.overcut_reasons
            assert fr_n.measured_outer_diameter_mm >= 19.92

    for syn_case in (syn_20, syn_neg42):
        air_pkg_20 = compile_air_cut_dry_run(
            manifest=syn_case.effective_manifest,
            motion_plan=syn_case.motion_plan,
            certification_report=syn_case.certification,
            gcode_text=syn_case.gcode_text,
            workpiece_solid=syn_case.initial_workpiece_solid,
            config=AirCutDryRunConfig(
                air_cut_z_offset_mm=0.0,
                air_cut_x_retract_mm=55.0,
                force_spindle_off=True,
            ),
            machine_dir=DUALWHEEL_DIR,
            allow_live_hardware=False,
        )
        assert air_pkg_20.review_only == 1
        assert air_pkg_20.allow_live_hardware is False
        assert air_pkg_20.soft_limits_pass is True
        assert air_pkg_20.critical_collision_count == 0
        assert air_pkg_20.workpiece_contact_count == 0
        assert air_pkg_20.collet_collision_count == 0
        assert air_pkg_20.setter_collision_count == 0
        assert air_pkg_20.pvt_package is not None
        assert air_pkg_20.pvt_package.static_audit.audit_pass is True
        assert air_pkg_20.pvt_package.kinematic_audit.audit_pass is True


def test_m19_2_explicit_sec20_intermediate_helices_studio_targets_and_aircut_subdivision_guard() -> None:
    """Verify explicit `secondary_clearance_deg = 20.0` across `Ø12..20 mm` `5_unequal` / `6_unequal`
    intermediate & steep helices (`β = 35°, 38°, ±42°`), Studio `GcodeDebuggerPanel` 4-flute recipe override,
    and `compile_air_cut_dry_run` intermediate-subdivision collision detection on `<= 2.5 mm` segments.
    """
    from machine_sim.cam.endface_synthesizer import Smc606MotionPlan, Smc606MotionSegment
    from machine_sim.certification.workspace_catalog import load_workspace_tool_recipes
    from machine_sim.hmi.air_cut import (
        AirCutCollisionViolationError,
        AirCutDryRunConfig,
        compile_air_cut_dry_run,
    )

    manifest = MachineManifest.load_file(DUALWHEEL_DIR / "machine.json")

    # 1. Exact Studio GcodeDebuggerPanel flow: 12mm_4flute_long (land=1.2) overridden to 6_unequal, β=42°, sec=20°
    ws_tools = {t.recipe_id: t for t in load_workspace_tool_recipes()}
    d12_ws = ws_tools["12mm_4flute_long"]
    studio_tool_12 = GrinderToolRecipe.model_validate(
        {
            **d12_ws.model_dump(),
            "num_flutes": 6,
            "flute_c_angles_deg": [0.0, 56.0, 120.0, 176.0, 240.0, 296.0],
            "helix_angle_deg": 42.0,
        }
    )
    studio_targets_12 = CertificationTargets.model_validate(
        {
            **CertificationTargets.from_tool_recipe(studio_tool_12).model_dump(),
            "target_primary_clearance_deg": float(d12_ws.primary_clearance_deg),
            "target_secondary_clearance_deg": 20.0,
            "target_land_width_mm": float(d12_ws.primary_land_width_mm),
        }
    )
    syn_st12 = synthesize_mr_ae20_dualwheel_cam(
        manifest,
        studio_tool_12,
        params=MrAe20DualWheelCamParams(
            cycle_mode="complete_single_setup_regrind",
            include_corner_chamfer=True,
            chamfer_width_mm=0.75,
            chamfer_angle_deg=45.0,
            rough_passes=0,
            finish_passes=1,
            spark_out_passes=0,
        ),
        targets=studio_targets_12,
        max_steps_per_block=4,
        machine_dir=DUALWHEEL_DIR,
    )
    assert syn_st12.certification.verdict == "PASS", syn_st12.certification.failure_reasons

    # 2. Explicit secondary_clearance_deg = 20.0 across Ø16..20 mm 5/6-unequal intermediate & steep helices
    for d_mm, f_mode, beta_deg in (
        (16.0, "6_unequal", 38.0),
        (16.0, "6_unequal", 42.0),
        (16.0, "6_unequal", -42.0),
        (20.0, "5_unequal", 38.0),
        (20.0, "5_unequal", -42.0),
        (20.0, "6_unequal", 35.0),
        (20.0, "6_unequal", 38.0),
    ):
        rec_k, prm_k = build_mr_ae20_cam_params_from_hmi_values(
            {
                "diameter_mm": d_mm,
                "flute_mode": f_mode,
                "helix_angle_deg": beta_deg,
                "secondary_clearance_deg": 20.0,
                "cycle_mode": "complete_single_setup_regrind",
                "include_corner_chamfer": True,
                "rough_passes": 0,
                "finish_passes": 1,
                "spark_out_passes": 0,
            }
        )
        syn_k = synthesize_mr_ae20_dualwheel_cam(
            manifest,
            rec_k,
            params=prm_k,
            max_steps_per_block=4,
            machine_dir=DUALWHEEL_DIR,
        )
        assert syn_k.certification.verdict == "PASS", (
            f"Failed explicit sec=20 on D={d_mm} {f_mode} β={beta_deg}: "
            f"{syn_k.certification.failure_reasons}"
        )
        for rs_k in syn_k.certification.radial_slice_results:
            for fr_k in rs_k.flute_results:
                assert fr_k.overcut_detected is False, fr_k.overcut_reasons

    # 3. Air-Cut intermediate-subdivision & start-pose guard:
    #    With air_cut_x_retract_mm = 15.0 (dx_shift = -15.0) and stickout = 40.0 (qx_touch = -42.5):
    #    Pre-shift X = -26.0 -> post-shift X = -41.0 -> X_tip = +19.0 mm (1.5 mm inside Wheel #2 rim +17.5!)
    #    Target pre-shift X = -28.2 -> post-shift X = -43.2 -> X_tip = +16.8 mm (0.7 mm CLEAR of Wheel #2 rim +17.5!)
    #    Segment distance = 2.2 mm (<= 2.5 mm!). At u=0.0, 0.33, 0.67 it COLLIDES with Wheel #2; at u=1.0 it is CLEAR!
    rec_g = GrinderToolRecipe(
        recipe_id="air_subdiv_guard",
        name="Air Subdiv Guard",
        diameter_mm=12.0,
        num_flutes=4,
        flute_length_mm=18.0,
        overall_length_mm=65.0,
        shank_diameter_mm=12.0,
        stickout_mm=40.0,
    )
    seg_graze = syn_st12.motion_plan.segments[0].model_copy(
        update={
            "segment_index": 0,
            "phase": "pre_approach",
            "motion_domain": "xyz_linear_mm",
            "start_axes": {"X": -26.0, "Y": 3.5, "Z": 0.0, "C": 0.0},
            "target_axes": {"X": -28.2, "Y": 3.5, "Z": 0.0, "C": 0.0},
            "delta_axes": {"X": -2.2, "Y": 0.0, "Z": 0.0, "C": 0.0},
            "distance_mm": 2.2,
            "rotary_span_deg": 0.0,
            "spindle_on": False,
            "is_rapid": False,
            "arm_probe": False,
            "gcode_line": 1,
        }
    )
    seg_home = syn_st12.motion_plan.segments[0].model_copy(
        update={
            "segment_index": 1,
            "phase": "return_home",
            "motion_domain": "xyz_linear_mm",
            "start_axes": {"X": -28.2, "Y": 3.5, "Z": 0.0, "C": 0.0},
            "target_axes": {"X": -120.0, "Y": 0.0, "Z": 65.0, "C": 0.0},
            "delta_axes": {"X": -91.8, "Y": -3.5, "Z": 65.0, "C": 0.0},
            "distance_mm": 112.5,
            "rotary_span_deg": 0.0,
            "spindle_on": False,
            "is_rapid": True,
            "arm_probe": False,
            "gcode_line": 2,
        }
    )
    graze_plan = syn_st12.motion_plan.model_copy(
        update={
            "total_segments": 2,
            "total_cycle_time_s": 2.6,
            "segments": [seg_graze, seg_home],
        }
    )
    graze_cert = syn_st12.certification.model_copy(update={"tool_recipe": rec_g})
    with pytest.raises(AirCutCollisionViolationError):
        compile_air_cut_dry_run(
            manifest=manifest,
            motion_plan=graze_plan,
            certification_report=graze_cert,
            gcode_text="G90 G21\nG1 X-28.2 Y3.5 Z0.0 F1200\nG53 G0 X-120.0 Y0.0 Z65.0\nM30\n",
            config=AirCutDryRunConfig(
                air_cut_z_offset_mm=0.0,
                air_cut_x_retract_mm=15.0,
                force_spindle_off=True,
                interpolation_samples_per_segment=6,
            ),
            machine_dir=DUALWHEEL_DIR,
            allow_live_hardware=False,
        )



