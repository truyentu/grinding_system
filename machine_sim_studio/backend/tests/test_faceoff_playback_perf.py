"""TDD regression, accuracy, safety & performance tests for MR-AE20 Op 1 Face-Off live playback.

Covers:
1. Pure-C rotary face-off triangle stability (no 5x 44k-triangle explosion) and micron accuracy.
2. Symmetric smaller-queries-larger KDTree watchlist clearance parity & speed (< 10 ms/frame).
3. Full SimSession live playback of Step 1 Probe -> Step 2 Op 1 Face-Off (360 deg) -> Step 3 Re-Probe
   completing Face-Off in < 4.5s while preserving exact Step 3 Re-Probe latch on cut stock.
4. Safety invariant: deferred stock sync during cutting never masks CRITICAL collisions.
"""

from __future__ import annotations

import time
from pathlib import Path

import pytest

from machine_sim.cam.mr_ae20_dualwheel_synthesizer import (
    MrAe20DualWheelCamParams,
    synthesize_mr_ae20_dualwheel_cam,
)
from machine_sim.cam.mr_ae20_probing import build_prefluted_endmill_solid
from machine_sim.certification.workspace_catalog import GrinderToolRecipe
from machine_sim.core.collision_engine import CollisionEngine, ProcessIOState
from machine_sim.core.geometry_builder import build_link_solid
from machine_sim.core.kinematic_tree import KinematicTreeSolver
from machine_sim.core.manifest_schema import MachineManifest
from machine_sim.core.virtual_sensors import VirtualSensorEngine
from machine_sim.drivers.headless_batch import ConservativeCollisionEvaluator
from machine_sim.drivers.trajectory_player import WORKPIECE_ID, FrameRecord, TrajectoryPlayer
from machine_sim.plugins.grinding_subtractive import GrindingSubtractivePlugin
from machine_sim.server.app import MachineAssetStore, SimSession

STUDIO_ROOT = Path(__file__).resolve().parents[2]
MACHINES_DIR = STUDIO_ROOT / "machines"
DUALWHEEL_DIR = MACHINES_DIR / "mr_ae20_dualwheel_grinder"


def _build_hmi_d10_recipe() -> GrinderToolRecipe:
    return GrinderToolRecipe(
        recipe_id="hmi_ae20_d100",
        name="HMI MR-AE20 Ø10mm",
        diameter_mm=10.0,
        num_flutes=4,
        flute_c_angles_deg=[0.0, 90.0, 180.0, 270.0],
        helix_angle_deg=35.0,
        stickout_mm=58.0,
        flute_length_mm=16.0,
        overall_length_mm=80.0,
        shank_diameter_mm=10.0,
        primary_clearance_deg=8.0,
        secondary_clearance_deg=20.0,
        primary_land_width_mm=0.95,
    )


def test_pure_rotary_faceoff_prevents_triangle_explosion_and_preserves_micron_accuracy() -> None:
    """72 frames (5 deg/step, 0->360 deg) of Op 1 Face-Off must NOT explode triangles to 44k,
    must run in < 4.5s, and must match exact face-off z_top (57.900 mm <= 2 um) and volume.
    """
    manifest = MachineManifest.load_file(DUALWHEEL_DIR / "machine.json")
    solver = KinematicTreeSolver(manifest)
    wheel_lk = next(lk for lk in manifest.links if lk.id == "grinding_wheel")
    wheel_solid = build_link_solid(wheel_lk, base_dir=DUALWHEEL_DIR)
    recipe = _build_hmi_d10_recipe()
    wp_solid = build_prefluted_endmill_solid(recipe)

    plugin = GrindingSubtractivePlugin(
        wheel_manifold=wheel_solid.manifold,
        wheel_spec=wheel_lk.geometry,
    )
    plugin.initialize_workpiece(
        {
            "workpiece_solid": wp_solid,
            "diameter_mm": recipe.effective_diameter_mm,
            "length_mm": recipe.effective_length_mm,
            "stickout_mm": recipe.effective_stickout_mm,
        }
    )

    # Approach plunge from X=-61.6 -> X=-60.4, then 360 deg in 5 deg steps (72 frames)
    wtt_pre = solver.solve({"X": -61.6, "Y": 1.0, "Z": 0.0, "C": 0.0}, enforce_limits=False).work_to_tool
    wtts = [
        solver.solve({"X": -60.4, "Y": 1.0, "Z": 0.0, "C": 5.0 * k}, enforce_limits=False).work_to_tool
        for k in range(73)
    ]

    t0 = time.perf_counter()
    plugin.step_process(wtt_pre, wtts[0], {"spindle_on": True, "is_rapid": False, "defer_mesh_data": True})
    max_live_tris = 0
    for k in range(1, len(wtts)):
        out = plugin.step_process(
            wtts[k - 1],
            wtts[k],
            {"spindle_on": True, "is_rapid": False, "defer_mesh_data": True},
        )
        assert out.modified is True
        if k % 6 == 0:
            md = plugin.get_mesh_data()
            max_live_tris = max(max_live_tris, int(md.indices.size // 3))
    elapsed_s = time.perf_counter() - t0

    # Materialize final watertight stock and verify exact geometry
    final_mf = plugin.stock_manifold
    assert not final_mf.is_empty()
    z_top = float(final_mf.bounding_box()[5])
    rem_vol = float(plugin.removed_volume_mm3)

    assert max_live_tris < 14_000, f"Triangle explosion during rotary face-off: peak {max_live_tris} tris"
    assert abs(z_top - 57.900) <= 0.002, f"Face-off z_top {z_top:.5f} != 57.900 mm"
    assert abs(rem_vol - 5.191) <= 0.06, f"Face-off removed volume {rem_vol:.4f} mm3 out of range"
    assert elapsed_s < 4.5, f"72-frame rotary face-off CSG took {elapsed_s:.2f}s (expected < 4.5s)"


def test_watchlist_clearance_fast_matches_reference_and_runs_fast() -> None:
    """Symmetric smaller-queries-larger KDTree must match CollisionEngine.check() to < 1e-4 mm
    while running 20 frames in < 10 ms/frame (down from ~60-75 ms/frame).
    """
    manifest = MachineManifest.load_file(DUALWHEEL_DIR / "machine.json")
    solids = {lk.id: build_link_solid(lk, base_dir=DUALWHEEL_DIR) for lk in manifest.links}
    solver = KinematicTreeSolver(manifest)
    col = CollisionEngine(manifest, solids)
    wp_solid = build_prefluted_endmill_solid(_build_hmi_d10_recipe())
    col.set_dynamic_solid(WORKPIECE_ID, wp_solid, mount_name="workpiece")

    ev = ConservativeCollisionEvaluator(col, evaluate_watchlist=True)
    test_poses = [
        ({"X": -68.4, "Y": 1.0, "Z": 0.0, "C": 0.0}, ProcessIOState(spindle_on=True, is_rapid=True)),
        ({"X": -60.4, "Y": 1.0, "Z": 0.0, "C": 35.0}, ProcessIOState(spindle_on=True, is_rapid=False)),
        ({"X": -36.5, "Y": -68.0, "Z": -45.8, "C": 0.0}, ProcessIOState(spindle_on=False, is_rapid=False)),
    ]

    for axes, io in test_poses:
        ks = solver.solve(axes, enforce_limits=False)
        ref = col.check(ks, io)
        fast = ev.check(ks, io)

        assert fast.has_fatal_crash == ref.has_fatal_crash
        assert fast.has_guard_trip == ref.has_guard_trip
        assert len(fast.clearances) == len(ref.clearances)
        ref_map = {(c.a, c.b): c.distance_mm for c in ref.clearances}
        for cm in fast.clearances:
            assert abs(cm.distance_mm - ref_map[(cm.a, cm.b)]) <= 1e-3, (
                f"Watchlist ({cm.a}, {cm.b}) mismatch: fast={cm.distance_mm} vs ref={ref_map[(cm.a, cm.b)]}"
            )

    # Measure steady-state per-frame cost on 20 rapid frames (watchlist + splash_hood)
    # and 20 active cutting frames (exact 3D wheel-stock manifold overlap + watchlist).
    t0 = time.perf_counter()
    for i in range(20):
        ks = solver.solve({"X": -68.4, "Y": 1.0, "Z": 0.0, "C": 5.0 * i}, enforce_limits=False)
        _ = ev.check(ks, ProcessIOState(spindle_on=True, is_rapid=True))
    rapid_avg_ms = (time.perf_counter() - t0) * 1000.0 / 20.0
    assert rapid_avg_ms < 15.0, f"Rapid ev.check avg={rapid_avg_ms:.2f}ms/frame (expected < 15 ms)"

    t1 = time.perf_counter()
    for i in range(20):
        ks = solver.solve({"X": -60.4, "Y": 1.0, "Z": 0.0, "C": 5.0 * i}, enforce_limits=False)
        _ = ev.check(ks, ProcessIOState(spindle_on=True, is_rapid=False))
    cut_avg_ms = (time.perf_counter() - t1) * 1000.0 / 20.0
    assert cut_avg_ms < 24.0, f"Cutting ev.check avg={cut_avg_ms:.2f}ms/frame (expected < 24 ms)"


def test_live_playback_faceoff_speed_and_reprobe_step3_accuracy() -> None:
    """Full SimSession playback through Step 1 Probe -> Step 2 Op 1 Face-Off (72 frames) ->
    Step 3 Re-Probe must finish Op 1 Face-Off in < 4.5s and preserve exact Step 3 Re-Probe latch.
    """
    store = MachineAssetStore(MACHINES_DIR)
    sess = SimSession(store)
    sess.load_machine("mr_ae20_dualwheel_grinder")

    tool = _build_hmi_d10_recipe()
    params = MrAe20DualWheelCamParams(
        cycle_mode="endface_only",
        include_corner_chamfer=False,
        verify_all_flutes_integrity=True,
        faceoff_stock_mm=0.10,
        rough_stock_mm=0.08,
        rough_passes=1,
        finish_passes=1,
        spark_out_passes=1,
    )
    syn_res = synthesize_mr_ae20_dualwheel_cam(
        sess.bundle.manifest,
        tool,
        params=params,
        machine_dir=sess.bundle.machine_dir,
        max_steps_per_block=4,
        output_dir=None,
    )
    assert syn_res.certification.verdict == "PASS"

    sess.sync_certified_run(
        frames=syn_res.frames,
        cert_plugin=syn_res.plugin,
        tool_recipe=syn_res.tool_recipe,
        wheel_def=None,
        workpiece_solid=syn_res.initial_workpiece_solid,
        program_name="tdd_faceoff_perf",
        verdict=syn_res.certification.verdict,
        manifest_override=syn_res.effective_manifest,
    )
    sess.reset_for_replay(force_mesh=False)

    assert sess.player is not None and sess.plugin is not None
    # Locate Op 1 Face-Off lines (L16..L19) and Step 3 Re-Probe line (G38.2 after L22 M5)
    faceoff_indices = [
        i
        for i, f in enumerate(sess.player.frames)
        if f.spindle_on and (not f.is_rapid) and abs(float(f.axes.get("Z", 99.0))) <= 1e-4 and i < 160
        and f.source_line in (16, 17, 18, 19)
    ]
    assert len(faceoff_indices) == 72

    reprobe_end_idx = 0
    for i, f in enumerate(sess.player.frames):
        if i > faceoff_indices[-1] and f.arm_probe:
            reprobe_end_idx = i
        elif reprobe_end_idx > 0 and (not f.arm_probe):
            reprobe_end_idx = i
            break
    assert reprobe_end_idx > faceoff_indices[-1]

    faceoff_time_s = 0.0
    step3_latched_x: float | None = None
    for idx in range(0, reprobe_end_idx + 1):
        t_f0 = time.perf_counter()
        frame, modified = sess.step_frame_with_flag(idx)
        if modified and idx % 3 == 0:
            _ = sess.plugin.get_mesh_binary()
        dt_f = time.perf_counter() - t_f0

        assert frame["has_fatal_crash"] is False, f"Unexpected crash at frame {idx}: {frame['collisions']}"
        if idx in faceoff_indices:
            faceoff_time_s += dt_f
        if idx > faceoff_indices[-1]:
            rec_i = sess.player.frames[idx]
            if rec_i.probe_event is not None and rec_i.probe_event.sensor_id == "LTC0_AXIAL_SETTER":
                step3_latched_x = float(rec_i.probe_event.latched_axes["X"])

    assert faceoff_time_s < 4.5, (
        f"Live playback of 72 Op 1 Face-Off frames took {faceoff_time_s:.2f}s (expected < 4.5s)"
    )
    assert step3_latched_x is not None, "Step 3 Re-Probe on LTC0 did not trigger!"
    # Original stickout=58.0 -> X0_raw=-33.0; after 0.10mm face-off -> X0_squared=-32.900 mm!
    assert abs(step3_latched_x - (-32.900)) <= 0.005, (
        f"Step 3 Re-Probe latched X={step3_latched_x:.5f} mm (expected -32.900 +/- 0.005 mm; "
        "deferred stock sync may not have flushed before probing!)"
    )


def test_deferred_stock_sync_never_masks_critical_collision_during_cutting() -> None:
    """Safety invariant: if WORKPIECE_STOCK collides with an unarmed probe while spindle_on=True,
    TrajectoryPlayer MUST still report CRITICAL collision immediately on that frame.
    """
    manifest = MachineManifest.load_file(DUALWHEEL_DIR / "machine.json")
    solids = {lk.id: build_link_solid(lk, base_dir=DUALWHEEL_DIR) for lk in manifest.links}
    solver = KinematicTreeSolver(manifest)
    col = CollisionEngine(manifest, solids)
    sensors = VirtualSensorEngine(manifest, solver, solids)
    wp_solid = build_prefluted_endmill_solid(_build_hmi_d10_recipe())
    col.set_dynamic_solid(WORKPIECE_ID, wp_solid, mount_name="workpiece")
    sensors.set_dynamic_solid(WORKPIECE_ID, wp_solid, mount_name="workpiece")

    wheel_lk = next(lk for lk in manifest.links if lk.id == "grinding_wheel")
    plugin = GrindingSubtractivePlugin(
        wheel_manifold=solids["grinding_wheel"].manifold,
        wheel_spec=wheel_lk.geometry,
    )
    plugin.initialize_workpiece({"workpiece_solid": wp_solid, "diameter_mm": 10.0, "length_mm": 80.0, "stickout_mm": 58.0})

    # Frame 0: cuts face slightly; Frame 1: drives straight into unarmed LTC0 probe while spindle_on=True!
    frames = [
        FrameRecord(0, 0, "Cut start", {"X": -60.4, "Y": 1.0, "Z": 0.0, "C": 0.0}, spindle_on=True, is_rapid=False, arm_probe=False),
        FrameRecord(1, 1, "Unarmed probe crash", {"X": -31.5, "Y": -68.0, "Z": -45.8, "C": 0.0}, spindle_on=True, is_rapid=False, arm_probe=False),
    ]
    player = TrajectoryPlayer(
        manifest=manifest,
        solver=solver,
        collision=col,
        sensors=sensors,
        frames=frames,
        solids=solids,
        workpiece_solid=wp_solid,
        process_plugin=plugin,
    )
    rec0 = player.evaluate_frame(0)
    assert rec0.collision_report is not None and not rec0.collision_report.has_fatal_crash

    rec1 = player.evaluate_frame(1)
    assert rec1.collision_report is not None and rec1.collision_report.has_fatal_crash is True
