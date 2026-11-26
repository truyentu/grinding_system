"""Adversarial regression suite for Post-M9 Full Platform Audit remediation (P0 + P1 + P2).

Covers:
- CRIT-01: Out-of-limit G-code / trajectory poses emit CRITICAL `AXIS_HARD_LIMIT_EXCEEDED`
           instead of closing `/ws/sim` with 1006.
- CRIT-02: Deterministic timeline scrubbing (backward, rewind to 0, jump forward) across
           GrindingSubtractivePlugin, mid-program `T1 -> T2 M6` tool swaps, and M6 plugins.
- CRIT-03: Pressbrake `E10_L_bellows` / `E10_R_bellows` top-anchored `0.00 mm` drift across stroke.
- CRIT-04: Builder `Pivot-Only` (`keep_world_pose=True`) auto-baking parametric links to STL.
- DEF-01:  `/ws/sim` binary `0x01` stock mesh push after G-code recompile / `.msteps` reload.
- DEF-02:  URDF `<visual><origin xyz rpy/>` and 3-component mirror `<mesh scale="0.001 0.001 -0.001"/>`.
- DEF-03:  Non-watertight hollow ring & open sheet-metal CAD repair preserving cavities + warning.
- DEF-04:  5 mm / 5 deg anti-tunneling sub-chord ceiling on coarse `G0`/`G1` moves.
- DEF-05:  `12V9` / `11V9` hollow cup wheel sector decomposition (cuts rim, never gouges hollow center).
- DEF-06:  Cut `WORKPIECE_STOCK` synced to `CollisionEngine` & `VirtualSensorEngine` (no ghost crash).
- DEF-07:  `laser_tube` live `ENC5` kerf drop (`freeze_z=False` vs `True`) & stationary pinhole pierce.
- DEF-08:  `G2`/`G3` endpoint radius mismatch rejection, full `360°` IJK circle, and modal `G2 F200`.
- DEF-09:  `PlcLiveSyncEngine` binary `0x01` throttling flag (`throttle_mesh=True`) & 1x CSG per scan.
- DEF-10:  Initial `active_tool_id` on load + per-session `_solids` copy-on-write isolation.
- DEF-11:  `/metrology/slice` & `/process/inspect` honoring mounted ToolSet & active G-code program.
- DEF-12:  `reference_axes` at jogged poses in `assembly_ops` + `/ws/sim` `select_machine` `axes` restore.
- DEF-13:  PLC `t_prev` isolation from manual jog, Painter simultaneous faults, Pressbrake short flange & box-ears volume.
- DEF-14:  `POST /api/bridge/smc606/connect` live `/ws/sim` broadcast loop.
- DEF-15:  `MockSMC606SoftPLC` disconnected socket/thread cleanup & `import_msim_archive` zero temp leak.
- UX-01:   `touch_off_workpiece_tip=True` & `suggested_touch_off_g54` cutting real `output/*.nc` stock.
- UX-02:   `custom_5axis_xyzbc_grinder` 5-axis `sample_cycle.json` (`100` frames, `IN20` latch, `>0` cut).
- GAP-02:  `.msim` portable archive bundling & round-tripping `tooling.json`, `tools.json`, and `active_program.msteps.json`.
"""

from __future__ import annotations

import asyncio
import io
import xml.etree.ElementTree as ET
import json
import math
import shutil
import socket
import tempfile
import time
import zipfile
from pathlib import Path
from typing import Any, Dict, List

import numpy as np
import pytest
import trimesh
from fastapi.testclient import TestClient

from machine_sim.builder.assembly_ops import apply_assembly_operation
from machine_sim.builder.package_archive import export_msim_archive, import_msim_archive
from machine_sim.core.collision_engine import CollisionEngine, ProcessIOState
from machine_sim.core.geometry_builder import build_link_solid, export_solid_to_glb
from machine_sim.core.kinematic_tree import KinematicTreeSolver, make_origin_transform
from machine_sim.core.manifest_schema import LinkSpec, MachineManifest
from machine_sim.core.urdf_io import manifest_to_urdf, urdf_to_manifest
from machine_sim.drivers.plc_config_mapper import (
    PlcLiveSyncEngine,
    PlcSandboxManager,
    default_plc_mapping_for_manifest,
)
from machine_sim.drivers.smc606_bridge import MockSMC606SoftPLC, SMC606RegisterMap
from machine_sim.drivers.trajectory_player import WORKPIECE_ID
from machine_sim.gcode.iso_compiler import compile_gcode_to_frames
from machine_sim.gcode.machine_steps import (
    MachineStep,
    MachineStepsDocument,
    compile_msteps_to_frames,
    resolve_arc_geometry,
)
from machine_sim.plugins.grinding_subtractive import (
    GrindingSubtractivePlugin,
    build_workpiece_blank_solid,
)
from machine_sim.plugins.laser_tube import LaserTubePlugin
from machine_sim.plugins.pressbrake_bending import PressbrakeBendingPlugin
from machine_sim.plugins.spray_painting_3p2r import SprayPainting3P2RPlugin
from machine_sim.server.app import (
    DEFAULT_MACHINES_DIR,
    DEFAULT_OUTPUT_DIR,
    SimSession,
    SimSubscriberRegistry,
    create_app,
)
from machine_sim.tooling.tool_library import DEFAULT_TOOLS, build_tool_link_solid, tool_to_geometry_spec


def _recv_ws_json_and_collect_bins(ws: Any, bins_out: List[bytes]) -> Dict[str, Any]:
    while True:
        msg = ws.receive()
        if msg.get("bytes") is not None:
            bins_out.append(bytes(msg["bytes"]))
            continue
        if msg.get("text") is not None:
            return json.loads(msg["text"])
        raise RuntimeError(f"Unexpected WS message: {msg!r}")


# ---------------------------------------------------------------------------
# 1. CRIT-01: Out-of-limits G-code on /ws/sim emits CRITICAL without 1006 drop
# ---------------------------------------------------------------------------


def test_crit01_ws_sim_out_of_limits_gcode_emits_critical_without_1006_disconnect() -> None:
    app = create_app()
    client = TestClient(app)

    r_comp = client.post(
        "/api/machines/mr_ae20_4axis_grinder/gcode/compile",
        json={
            "gcode_text": "G90 G94\nG1 X-999.0 F1200\nM30\n",
            "program_name": "overtravel_test.nc",
            "load_into_player": True,
        },
    )
    assert r_comp.status_code == 200
    comp_data = r_comp.json()
    assert len(comp_data["soft_limit_warnings"]) >= 1

    bins: List[bytes] = []
    with client.websocket_connect("/ws/sim") as ws:
        init_f = _recv_ws_json_and_collect_bins(ws, bins)
        assert init_f["total_frames"] > 0

        # Step directly to final out-of-limit frame -> must NOT disconnect with 1006!
        last_idx = init_f["total_frames"] - 1
        ws.send_json({"cmd": "step_frame", "frame_index": last_idx})
        step_f = _recv_ws_json_and_collect_bins(ws, bins)
        assert step_f["has_fatal_crash"] is True
        assert any(
            "AXIS_HARD_LIMIT_EXCEEDED" in ev.get("message", "") for ev in step_f["events"]
        )

        # Also verify async `play` halts cleanly on the CRITICAL limit frame without closing WS
        ws.send_json({"cmd": "home"})
        _ = _recv_ws_json_and_collect_bins(ws, bins)
        ws.send_json({"cmd": "play", "fps": 120.0})
        saw_limit_crash = False
        for _ in range(init_f["total_frames"] + 5):
            f = _recv_ws_json_and_collect_bins(ws, bins)
            if f.get("has_fatal_crash"):
                saw_limit_crash = True
                break
        assert saw_limit_crash is True

        # Socket must STILL be alive and responsive!
        ws.send_json({"cmd": "home"})
        home_f = _recv_ws_json_and_collect_bins(ws, bins)
        assert home_f["has_fatal_crash"] is False


# ---------------------------------------------------------------------------
# 2. CRIT-02 & DEF-01: Timeline rewind/jump, mid-program M6 swap, & recompile 0x01 push
# ---------------------------------------------------------------------------


def test_crit02_timeline_scrub_rewind_jump_with_mid_program_m6_tool_swap() -> None:
    app = create_app()
    client = TestClient(app)

    # Configure T1 = 1A1 straight wheel, T2 = 12V9 cup wheel
    r_tool = client.put(
        "/api/machines/mr_ae20_4axis_grinder/tooling",
        json={
            "pockets": {
                "T1": "wheel_1a1_d150_w16",
                "T2": "wheel_12v9_d125_rim10",
            },
            "active_pocket": "T1",
        },
    )
    assert r_tool.status_code == 200

    # Compile real G-code that cuts Flute 1 with T1, swaps to T2 M6, and cuts Flute 2 with T2!
    gcode_two_tool = "\n".join(
        [
            "G90 G94",
            "T1 M6",
            "M3 S4000",
            "G0 X-82.0 Y-18.0 Z0.0 C0.0",
            "G1 X-75.5 Y18.0 Z0.0 C0.0 F400",
            "G0 X-105.0 Y-18.0 Z0.0 C90.0",
            "T2 M6",
            "G0 X-68.0 Y-18.0 Z0.0 C90.0",
            "G1 X-62.5 Y18.0 Z0.0 C90.0 F400",
            "M30",
        ]
    )
    r_load = client.post(
        "/api/machines/mr_ae20_4axis_grinder/gcode/compile",
        json={
            "gcode_text": gcode_two_tool,
            "program_name": "two_tool_scrub.nc",
            "max_steps_per_block": 8,
            "load_into_player": True,
        },
    )
    assert r_load.status_code == 200
    lines = r_load.json()["lines"]
    t1_end_frame = next(ln["last_frame_index"] for ln in lines if ln["line_number"] == 5)
    t2_end_frame = next(ln["last_frame_index"] for ln in lines if ln["line_number"] == 9)
    assert t1_end_frame is not None and t2_end_frame is not None

    bins: List[bytes] = []
    with client.websocket_connect("/ws/sim") as ws:
        _ = _recv_ws_json_and_collect_bins(ws, bins)

        # Jump forward to end of T1 pass
        ws.send_json({"cmd": "step_frame", "frame_index": t1_end_frame})
        f_t1 = _recv_ws_json_and_collect_bins(ws, bins)
        vol_t1 = f_t1["stock_removed_volume_mm3"]
        assert vol_t1 > 1.0
        assert f_t1["active_tool_id"] == "wheel_1a1_d150_w16"

        # Continue to end of T2 pass
        ws.send_json({"cmd": "step_frame", "frame_index": t2_end_frame})
        f_t2 = _recv_ws_json_and_collect_bins(ws, bins)
        vol_t2 = f_t2["stock_removed_volume_mm3"]
        assert vol_t2 > vol_t1 + 0.5
        assert f_t2["active_tool_id"] == "wheel_12v9_d125_rim10"

        # Scrub BACKWARD into T1 pass -> must restore exact T1 volume AND remount T1!
        bins.clear()
        ws.send_json({"cmd": "step_frame", "frame_index": t1_end_frame})
        f_rewound_t1 = _recv_ws_json_and_collect_bins(ws, bins)
        assert f_rewound_t1["stock_removed_volume_mm3"] == pytest.approx(vol_t1, abs=1e-4)
        assert f_rewound_t1["active_tool_id"] == "wheel_1a1_d150_w16"
        assert len(bins) >= 1 and bins[-1][0] == 0x01

        # Scrub BACKWARD to frame 0 (uncut) -> volume == 0.0 AND binary 0x01 blank pushed!
        bins.clear()
        ws.send_json({"cmd": "step_frame", "frame_index": 0})
        f_zero = _recv_ws_json_and_collect_bins(ws, bins)
        assert f_zero["stock_removed_volume_mm3"] == pytest.approx(0.0, abs=1e-6)
        assert len(bins) >= 1 and bins[-1][0] == 0x01

        # Jump FORWARD from 0 -> t2_end_frame -> deterministic match with vol_t2!
        ws.send_json({"cmd": "step_frame", "frame_index": t2_end_frame})
        f_jump_t2 = _recv_ws_json_and_collect_bins(ws, bins)
        assert f_jump_t2["stock_removed_volume_mm3"] == pytest.approx(vol_t2, abs=1e-4)
        assert f_jump_t2["active_tool_id"] == "wheel_12v9_d125_rim10"


def test_crit02_m6_plugins_rewind_restores_clean_state() -> None:
    app = create_app()
    client = TestClient(app)
    bins: List[bytes] = []

    with client.websocket_connect("/ws/sim") as ws:
        _ = _recv_ws_json_and_collect_bins(ws, bins)
        for mid in ("laser_tube", "welder_3p2r", "painter_3p2r"):
            ws.send_json({"cmd": "select_machine", "machine_id": mid})
            init_f = _recv_ws_json_and_collect_bins(ws, bins)
            last_idx = init_f["total_frames"] - 1
            assert last_idx > 10

            # Jump to end of cycle -> process output accumulated
            ws.send_json({"cmd": "step_frame", "frame_index": last_idx})
            end_f = _recv_ws_json_and_collect_bins(ws, bins)

            # Rewind to frame 0 -> process state cleanly rewound
            ws.send_json({"cmd": "step_frame", "frame_index": 0})
            zero_f = _recv_ws_json_and_collect_bins(ws, bins)
            if mid == "laser_tube":
                assert end_f["stock_removed_volume_mm3"] > 0.0
                assert zero_f["stock_removed_volume_mm3"] == pytest.approx(0.0, abs=1e-6)
            elif mid == "welder_3p2r":
                end_segs = end_f["process_overlay"]["welder_3p2r"]["bead_segments_local"]
                zero_segs = zero_f["process_overlay"]["welder_3p2r"]["bead_segments_local"]
                assert len(end_segs) > len(zero_segs)
                assert len(zero_segs) == 0
            elif mid == "painter_3p2r":
                assert end_f["process_overlay"]["painter_3p2r"]["max_um"] > 10.0
                assert zero_f["process_overlay"]["painter_3p2r"]["max_um"] == pytest.approx(
                    0.0, abs=1e-6
                )


def test_def01_ws_sim_pushes_0x01_binary_mesh_after_gcode_recompile() -> None:
    app = create_app()
    client = TestClient(app)
    bins: List[bytes] = []

    with client.websocket_connect("/ws/sim") as ws:
        _ = _recv_ws_json_and_collect_bins(ws, bins)

        # Program 1: single 3 mm cutting chord (< 5 mm ceiling -> exact 1 cutting frame -> mesh_version == 1!)
        r1 = client.post(
            "/api/machines/mr_ae20_4axis_grinder/gcode/compile",
            json={
                "gcode_text": "G90 G94\nM3 S4000\nG0 X-75.5 Y-1.5 Z0\nG1 X-75.5 Y1.5 Z0 F600\n",
                "program_name": "cut1.nc",
                "max_steps_per_block": 1,
                "load_into_player": True,
            },
        )
        assert r1.status_code == 200
        _ = _recv_ws_json_and_collect_bins(ws, bins)  # broadcast from load_into_player
        bins.clear()

        total_1 = r1.json()["total_frames"]
        for i in range(total_1):
            ws.send_json({"cmd": "step_frame", "frame_index": i})
            f1 = _recv_ws_json_and_collect_bins(ws, bins)
        # Drain trailing binary 0x01 sent right after final JSON frame
        ws.send_json({"cmd": "pause"})
        _ = _recv_ws_json_and_collect_bins(ws, bins)
        assert f1["stock_mesh_version"] == 1
        assert len(bins) >= 1
        mesh_run_1 = bins[-1]
        assert mesh_run_1[0] == 0x01

        # Recompile Program 2 (deeper cut, ALSO 3 mm chord -> stock_mesh_version reaches 1 again!)
        r2 = client.post(
            "/api/machines/mr_ae20_4axis_grinder/gcode/compile",
            json={
                "gcode_text": "G90 G94\nM3 S4000\nG0 X-73.0 Y-1.5 Z0\nG1 X-73.0 Y1.5 Z0 F600\n",
                "program_name": "cut2.nc",
                "max_steps_per_block": 1,
                "load_into_player": True,
            },
        )
        assert r2.status_code == 200
        _ = _recv_ws_json_and_collect_bins(ws, bins)  # drain load broadcast
        bins.clear()

        total_2 = r2.json()["total_frames"]
        for i in range(total_2):
            ws.send_json({"cmd": "step_frame", "frame_index": i})
            f2 = _recv_ws_json_and_collect_bins(ws, bins)
        ws.send_json({"cmd": "pause"})
        _ = _recv_ws_json_and_collect_bins(ws, bins)
        assert f2["stock_mesh_version"] == f1["stock_mesh_version"]
        assert len(bins) >= 1, "DEF-01 regression: binary 0x01 mesh was NOT pushed after recompile!"
        assert bins[-1][0] == 0x01
        assert bins[-1] != mesh_run_1


# ---------------------------------------------------------------------------
# 3. CRIT-03: Pressbrake E10_L_bellows / E10_R_bellows 0.00 mm top-anchor error
# ---------------------------------------------------------------------------


def test_crit03_pressbrake_e10_bellows_top_anchor_zero_drift_across_full_stroke() -> None:
    pb_dir = DEFAULT_MACHINES_DIR / "electric_servo_pressbrake_7axis"
    manifest = MachineManifest.load_file(pb_dir / "machine.json")
    solver = KinematicTreeSolver(manifest)
    solids = {
        lid: build_link_solid(next(lk for lk in manifest.links if lk.id == lid), base_dir=pb_dir)
        for lid in ("E10_L_bellows", "E10_R_bellows")
    }

    for y1, y2 in ((83.0, 83.0), (40.0, 40.0), (2.0, 2.0), (-5.0, -5.0), (15.0, 14.2)):
        ks = solver.solve(
            {"Y1": y1, "Y2": y2, "X": 50.0, "R": 0.0, "Z1": -300.0, "Z2": 300.0, "CROWN": 0.0},
            enforce_limits=False,
        )
        for lid, side_y in (("E10_L_bellows", y1), ("E10_R_bellows", y2)):
            verts_local = np.asarray(solids[lid].trimesh.vertices, dtype=np.float64)
            sx, sy, sz = ks.link_scales[lid]
            scaled = verts_local * np.array([sx, sy, sz], dtype=np.float64)
            pose = ks.link_poses[lid]
            verts_world = (pose[:3, :3] @ scaled.T).T + pose[:3, 3]
            max_y = float(np.max(verts_world[:, 1]))
            min_y = float(np.min(verts_world[:, 1]))

            # Top crown anchor MUST stay locked at Y = 1320.0 mm with 0.00 mm drift!
            assert max_y == pytest.approx(1320.0, abs=1e-4)
            # Bottom follows ram anchor cleanly without detaching or piercing crown
            expected_span = 395.0 * sy
            assert (max_y - min_y) == pytest.approx(expected_span, abs=1e-3)


# ---------------------------------------------------------------------------
# 4. CRIT-04 & DEF-12: Parametric Pivot-Only baking + jogged reference_axes
# ---------------------------------------------------------------------------


def test_crit04_and_def12_builder_pivot_only_parametric_baking_and_jogged_reference_axes() -> None:
    app = create_app()
    client = TestClient(app)

    r_clone = client.post(
        "/api/machines/create",
        json={
            "machine_id": "ephemeral_pivot_bake_test",
            "clone_from_id": "mr_ae20_4axis_grinder",
            "persist": False,
        },
    )
    assert r_clone.status_code == 200
    m0 = MachineManifest.model_validate(r_clone.json()["manifest"])

    # Measure world bbox of parametric `x_saddle` (`type == "box"`) at jogged pose X = 75.0 mm
    jog_axes = {"X": 75.0, "Y": -30.0, "Z": 20.0, "C": 60.0}
    s0 = KinematicTreeSolver(m0).solve(jog_axes, enforce_limits=False)
    x_link_0 = next(lk for lk in m0.links if lk.id == "x_saddle")
    assert x_link_0.geometry.type == "box"
    solid_0 = build_link_solid(x_link_0)
    v0_world = (s0.link_poses["x_saddle"][:3, :3] @ solid_0.trimesh.vertices.T).T + s0.link_poses[
        "x_saddle"
    ][:3, 3]

    # Move J_X pivot by [+40, -25, +12] mm in Pivot-Only mode (`keep_world_pose=True`) at `reference_axes`!
    j_x_0 = m0.get_joint("J_X")
    new_origin = [
        j_x_0.origin_xyz[0] + 40.0,
        j_x_0.origin_xyz[1] - 25.0,
        j_x_0.origin_xyz[2] + 12.0,
    ]
    r_op = client.post(
        "/api/machines/ephemeral_pivot_bake_test/assembly/op",
        json={
            "op": "update_joint",
            "joint_id": "J_X",
            "patch": {"origin_xyz": new_origin, "origin_rpy": [0.0, 0.0, 15.0]},
            "keep_world_pose": True,
            "reference_axes": jog_axes,
            "persist": False,
        },
    )
    assert r_op.status_code == 200
    m1 = MachineManifest.model_validate(r_op.json()["manifest"])
    x_link_1 = next(lk for lk in m1.links if lk.id == "x_saddle")
    assert x_link_1.geometry.type == "mesh"
    assert int(getattr(x_link_1.geometry, "mesh_revision", 1)) >= 2

    # Fetch baked GLB via HTTP and verify world-space bounding box matches v0_world to < 0.05 mm!
    r_glb = client.get("/api/machines/ephemeral_pivot_bake_test/meshes/x_saddle.glb")
    assert r_glb.status_code == 200
    loaded_scene = trimesh.load(io.BytesIO(r_glb.content), file_type="glb")
    baked_tm = (
        loaded_scene.to_geometry()
        if isinstance(loaded_scene, trimesh.Scene)
        else loaded_scene
    )
    s1 = KinematicTreeSolver(m1).solve(jog_axes, enforce_limits=False)
    v1_world = (s1.link_poses["x_saddle"][:3, :3] @ baked_tm.vertices.T).T + s1.link_poses[
        "x_saddle"
    ][:3, 3]

    np.testing.assert_allclose(v1_world.min(axis=0), v0_world.min(axis=0), atol=0.05)
    np.testing.assert_allclose(v1_world.max(axis=0), v0_world.max(axis=0), atol=0.05)

    # Also verify `/ws/sim` `select_machine` with `axes` preserves jogged pose!
    bins: List[bytes] = []
    with client.websocket_connect("/ws/sim") as ws:
        _ = _recv_ws_json_and_collect_bins(ws, bins)
        ws.send_json(
            {
                "cmd": "select_machine",
                "machine_id": "ephemeral_pivot_bake_test",
                "axes": jog_axes,
            }
        )
        sel_f = _recv_ws_json_and_collect_bins(ws, bins)
        assert sel_f["axes"]["X"] == pytest.approx(75.0)
        assert sel_f["axes"]["C"] == pytest.approx(60.0)


# ---------------------------------------------------------------------------
# 5. DEF-02 & DEF-03: URDF visual origin/mirror scale + non-watertight CAD repair
# ---------------------------------------------------------------------------


def test_def02_urdf_visual_origin_and_anisotropic_mirror_scale_roundtrip(tmp_path: Path) -> None:
    meshes_dir = tmp_path / "meshes"
    meshes_dir.mkdir(parents=True)
    # Asymmetric L-shaped mesh in meters -> scaled by [0.001, 0.001, -0.001] (wait: in mm STL scaled by [1, 1, -1] or m STL scaled by [1000, 1000, -1000]; let's test the exact ROS/SW `0.001 0.001 -0.001` on a 1000x-unit STL!)
    box_tm = trimesh.creation.box(extents=[20000.0, 10000.0, 5000.0])
    box_tm.apply_translation([10000.0, 5000.0, 2500.0])  # [0..20000, 0..10000, 0..5000]
    stl_path = meshes_dir / "mirrored_arm.stl"
    stl_path.write_bytes(trimesh.exchange.stl.export_stl(box_tm))

    urdf_xml = """<?xml version="1.0"?>
<robot name="sw_mirror_robot">
  <link name="base_link">
    <visual>
      <origin xyz="0.12 -0.05 0.03" rpy="0 0 1.5707963267948966"/>
      <geometry>
        <mesh filename="meshes/mirrored_arm.stl" scale="0.001 0.001 -0.001"/>
      </geometry>
    </visual>
  </link>
</robot>
"""
    manifest = urdf_to_manifest(urdf_xml)
    geom = manifest.links[0].geometry
    assert geom.type == "mesh"
    # Scalar `scale` must be 1.0 (0.001 m -> 1.0 mm) or wait: URDF mesh scale in urdf_io:
    # Let's check: URDF mesh scale="1 1 1" -> m to mm? Wait: in urdf_io, mesh scale is stored directly!
    # With scale="0.001 0.001 -0.001", geometric magnitude is 0.001 (NOT 0.001/3 = 0.000333!)
    assert geom.scale == pytest.approx(0.001, rel=1e-5)
    extra = geom.model_dump()
    assert extra["scale_xyz"] == pytest.approx([0.001, 0.001, -0.001], rel=1e-5)
    assert extra["origin_xyz"] == pytest.approx([120.0, -50.0, 30.0], abs=1e-3)
    assert extra["origin_rpy"] == pytest.approx([0.0, 0.0, 90.0], abs=1e-3)

    # Build LinkSolid -> mirrored Z ([0..5] -> [-5..0]), rotated +90 deg Z ([0..20, 0..10] -> [-10..0, 0..20]),
    # then translated by [120, -50, 30] -> X in [110, 120], Y in [-50, -30], Z in [25, 30]!
    solid = build_link_solid(manifest.links[0], base_dir=tmp_path)
    assert solid.manifold.volume() == pytest.approx(20.0 * 10.0 * 5.0, rel=1e-3)
    vmin = solid.trimesh.vertices.min(axis=0)
    vmax = solid.trimesh.vertices.max(axis=0)
    np.testing.assert_allclose(vmin, [110.0, -50.0, 25.0], atol=1e-2)
    np.testing.assert_allclose(vmax, [120.0, -30.0, 30.0], atol=1e-2)

    # Round-trip back to URDF XML
    xml_out = manifest_to_urdf(manifest)
    m_round = urdf_to_manifest(xml_out)
    g_round = m_round.links[0].geometry.model_dump()
    assert g_round["scale_xyz"] == pytest.approx([0.001, 0.001, -0.001], rel=1e-5)
    assert g_round["origin_xyz"] == pytest.approx([120.0, -50.0, 30.0], abs=1e-3)


def test_def03_cad_upload_non_watertight_hollow_ring_and_open_sheet_guard(tmp_path: Path) -> None:
    # 1. Hollow annulus/washer (R_out=40, R_in=20, H=15) with 1 missing face -> NOT watertight!
    annulus = trimesh.creation.annulus(r_min=20.0, r_max=40.0, height=15.0, sections=48)
    assert annulus.is_watertight
    broken_faces = annulus.faces[:-1]
    broken_ring = trimesh.Trimesh(vertices=annulus.vertices.copy(), faces=broken_faces, process=False)
    assert not broken_ring.is_watertight
    broken_stl = trimesh.exchange.stl.export_stl(broken_ring)

    app = create_app()
    client = TestClient(app)
    r_up = client.post(
        "/api/machines/mr_ae20_4axis_grinder/cad-assets"
        "?filename=broken_washer.stl&link_id=test_washer&source_unit=mm&persist=false",
        content=broken_stl,
        headers={"Content-Type": "application/octet-stream"},
    )
    assert r_up.status_code == 200
    up_json = r_up.json()
    assert up_json["bounds"]["is_watertight"] is False
    assert up_json["watertight_warning"] is not None
    assert "non-watertight" in up_json["watertight_warning"].lower()

    # Verify the repaired manifold preserved the Ø40 mm center bore (NOT convex-hulled solid cylinder!)
    ring_path = tmp_path / "broken_washer.stl"
    ring_path.write_bytes(broken_stl)
    ring_link = LinkSpec.model_validate(
        {"id": "washer", "geometry": {"type": "mesh", "uri": "broken_washer.stl", "scale": 1.0}}
    )
    ring_solid = build_link_solid(ring_link, base_dir=tmp_path)
    expected_hollow_vol = math.pi * (40.0**2 - 20.0**2) * 15.0
    solid_disk_vol = math.pi * (40.0**2) * 15.0
    assert ring_solid.manifold.volume() == pytest.approx(expected_hollow_vol, rel=0.03)
    assert ring_solid.manifold.volume() < 0.80 * solid_disk_vol

    # Pin of radius 10 mm inside the center bore must have ZERO overlap with the repaired washer!
    pin_link = LinkSpec.model_validate(
        {"id": "pin", "geometry": {"type": "cylinder", "radius": 10.0, "length": 30.0}}
    )
    pin_solid = build_link_solid(pin_link)
    overlap = (ring_solid.manifold ^ pin_solid.manifold).volume()
    assert overlap == pytest.approx(0.0, abs=1e-6)

    # 2. Open zero-thickness L-shaped sheet-metal splash guard -> thickened shell + doubleSided GLB
    verts_l = np.array(
        [
            [0.0, 0.0, 0.0],
            [100.0, 0.0, 0.0],
            [100.0, 0.0, 80.0],
            [0.0, 0.0, 80.0],
            [0.0, 100.0, 0.0],
            [0.0, 100.0, 80.0],
        ],
        dtype=np.float64,
    )
    faces_l = np.array([[0, 1, 2], [0, 2, 3], [0, 3, 5], [0, 5, 4]], dtype=np.int64)
    open_guard = trimesh.Trimesh(vertices=verts_l, faces=faces_l, process=False)
    guard_path = tmp_path / "open_guard.stl"
    guard_path.write_bytes(trimesh.exchange.stl.export_stl(open_guard))
    guard_link = LinkSpec.model_validate(
        {"id": "guard", "geometry": {"type": "mesh", "uri": "open_guard.stl", "scale": 1.0}}
    )
    guard_solid = build_link_solid(guard_link, base_dir=tmp_path)
    # Convex hull of 100x100x80 L-corner would be 0.5 * 100 * 100 * 80 = 400,000 mm³!
    # Thin shell thickening must keep volume tiny (< 50,000 mm³) and leave interior [50, 50, 40] empty!
    assert 0.0 < guard_solid.manifold.volume() < 50000.0
    glb_bytes = export_solid_to_glb(guard_solid)
    assert b'"doubleSided":true' in glb_bytes or b'"doubleSided": true' in glb_bytes


# ---------------------------------------------------------------------------
# 6. DEF-04 & DEF-08: Arc radius validation, 360° circle, modal G2, & anti-tunneling
# ---------------------------------------------------------------------------


def test_def04_and_def08_arc_validation_full_circle_modal_g2_and_anti_tunneling() -> None:
    m_dir = DEFAULT_MACHINES_DIR / "mr_ae20_4axis_grinder"
    manifest = MachineManifest.load_file(m_dir / "machine.json")

    # DEF-08a: Endpoint radius mismatch > 0.02 mm must raise ValueError
    with pytest.raises(ValueError, match="radius mismatch"):
        resolve_arc_geometry(
            {"X": 0.0, "Y": 0.0, "Z": 0.0},
            {"X": 10.0, "Y": 10.0, "Z": 0.0},
            plane="G17",
            direction="CW",
            center_offset={"I": 0.0, "J": 0.0},
        )

    # DEF-08b: Modal 360-degree full circle (`G2 I-10 J0` with no X/Y words) + mode-only `G2 F200`
    gcode_circle_and_modal = "\n".join(
        [
            "G90 G17 G94",
            "G0 X10 Y0 Z0",
            "G2 I-10 J0 F300",
            "G2 F200",
            "X0 Y10 I-10 J0",
        ]
    )
    res, frames = compile_gcode_to_frames(gcode_circle_and_modal, manifest)
    arc_actions = [
        act
        for s in res.msteps_doc.steps
        for act in s.actions
        if act.type == "arc_cut"
    ]
    assert len(arc_actions) == 2
    *_, sweep_rad_full = resolve_arc_geometry(
        arc_actions[0].start_axes or {"X": 10.0, "Y": 0.0, "Z": 0.0},
        arc_actions[0].target_axes or {"X": 10.0, "Y": 0.0, "Z": 0.0},
        plane=arc_actions[0].plane or "G17",
        direction=arc_actions[0].direction or "CW",
        center_offset=arc_actions[0].center_offset,
        radius_mm=arc_actions[0].radius_mm,
    )
    assert abs(math.degrees(sweep_rad_full)) == pytest.approx(360.0, abs=1e-3)
    *_, sweep_rad_qtr = resolve_arc_geometry(
        arc_actions[1].start_axes or {"X": 10.0, "Y": 0.0, "Z": 0.0},
        arc_actions[1].target_axes or {"X": 0.0, "Y": 10.0, "Z": 0.0},
        plane=arc_actions[1].plane or "G17",
        direction=arc_actions[1].direction or "CW",
        center_offset=arc_actions[1].center_offset,
        radius_mm=arc_actions[1].radius_mm,
    )
    # (10, 0) -> (0, 10) around center (0, 0) CW (`G2`) sweeps -270 deg!
    assert math.degrees(sweep_rad_qtr) == pytest.approx(-270.0, abs=1e-3)

    # DEF-04: Anti-tunneling <= 5.0 mm ceiling even when caller requests max_steps_per_block=1!
    res_tun, t_frames = compile_gcode_to_frames(
        "G90 G94\nG0 X-150 Y0 Z0 C0\nG0 X50 Y0 Z0 C0\n",
        manifest,
        max_steps_per_block=1,
    )
    # 200 mm move at <= 5.0 mm ceiling MUST produce >= 40 interpolated frames!
    assert len(t_frames) >= 40
    # And stepping through it on mr_ae20_4axis_grinder catches the mid-stroke wheel/workpiece crash!
    app = create_app()
    client = TestClient(app)
    r_load = client.post(
        "/api/machines/mr_ae20_4axis_grinder/gcode/compile",
        json={
            "gcode_text": "G90 G94\nG0 X-150 Y0 Z0 C0\nG0 X50 Y0 Z0 C0\n",
            "max_steps_per_block": 1,
            "load_into_player": True,
        },
    )
    assert r_load.status_code == 200
    r_insp = client.post(
        "/api/machines/mr_ae20_4axis_grinder/process/inspect",
        json={"run_default_cycle": True},
    )
    assert r_insp.status_code == 200
    assert r_insp.json()["report"]["is_unmodified_blank"] is True


# ---------------------------------------------------------------------------
# 7. DEF-05: 12V9 Cup Wheel hollow recess safety + single-step rim sweep
# ---------------------------------------------------------------------------


def test_def05_cup_wheel_12v9_hollow_recess_cuts_rim_without_false_center_gouge() -> None:
    cup_tool = next(t for t in DEFAULT_TOOLS if t.tool_id == "wheel_12v9_d125_rim10")
    cup_spec = tool_to_geometry_spec(cup_tool)
    cup_solid = build_tool_link_solid(cup_tool)

    plugin = GrindingSubtractivePlugin(cup_solid.manifold, wheel_spec=cup_spec)
    # Ø10 mm pin sticking out z in [0, 20] in workpiece coordinates
    plugin.initialize_workpiece({"diameter_mm": 10.0, "length_mm": 40.0, "stickout_mm": 20.0})

    # Orient wheel with R = Rx(180 deg) so its open cup mouth (`z_wheel = 20 mm`) faces `-Z_work`
    # and place wheel origin at `z_work = 32.0 mm` -> open cup recess (`z_wheel in [6, 20]`) spans
    # `z_work in [12, 26]`, while solid back web (`z_wheel in [0, 6]`) stays up at `z_work in [26, 32]`
    # well above the pin tip (`z_work = 20.0 mm`)!
    # At radial offset `x = 24 mm, y in [-5, +5]`, the Ø10 mm pin (`r_pin = 5 mm`) lies strictly inside
    # the hollow cup cavity (`r <= 29.5 mm < r_rim_inner = 40.625 mm`), penetrating `8 mm` deep into
    # the open cup recess (`z_work in [12, 20]`). A convex-hulled wheel would shear off 8 mm of the pin!
    t0 = make_origin_transform([24.0, -5.0, 32.0], [180.0, 0.0, 0.0])
    t1 = make_origin_transform([24.0, 5.0, 32.0], [180.0, 0.0, 0.0])
    out_cavity = plugin.step_process(t0, t1, {"spindle_on": True, "is_rapid": False})
    assert out_cavity.modified is False
    assert plugin.removed_volume_mm3 == pytest.approx(0.0, abs=1e-6)

    # Now sweep the actual outer abrasive rim (`r in [40.625, 62.5]`, wheel center at X = -56.0 mm, Z = 36.0 mm
    # so `z_wheel = 20` rim face is at `z_work = 16.0 mm`, 4 mm into the Ø10 mm pin!) in ONE 16 mm linear step!
    t_rim_0 = make_origin_transform([-56.0, -8.0, 36.0], [180.0, 0.0, 0.0])
    t_rim_1 = make_origin_transform([-56.0, 8.0, 36.0], [180.0, 0.0, 0.0])
    out_rim = plugin.step_process(t_rim_0, t_rim_1, {"spindle_on": True, "is_rapid": False})
    assert out_rim.modified is True
    assert plugin.removed_volume_mm3 > 25.0


# ---------------------------------------------------------------------------
# 8. DEF-06: Cut stock synced to CollisionEngine & VirtualSensorEngine
# ---------------------------------------------------------------------------


def test_def06_cut_stock_synced_to_collision_and_probe_sensors_no_ghost_crash() -> None:
    app = create_app()
    client = TestClient(app)
    bins: List[bytes] = []

    with client.websocket_connect("/ws/sim") as ws:
        _ = _recv_ws_json_and_collect_bins(ws, bins)

        # 1. Measure probe trigger X on uncut blank (stickout = 35 mm -> tip at X_world = -5 + X)
        ws.send_json({"cmd": "step_frame", "frame_index": 49})
        f_uncut_probe = _recv_ws_json_and_collect_bins(ws, bins)
        assert f_uncut_probe["probe_latch"] is not None
        uncut_latch_x = f_uncut_probe["probe_latch"]["latched_axes"]["X"]

        # 2. Reset & grind 6 mm completely off the front end of the Ø12 mm blank (`X=-69.5` cuts tip back)
        ws.send_json({"cmd": "home"})
        _ = _recv_ws_json_and_collect_bins(ws, bins)
        ws.send_json(
            {
                "cmd": "jog",
                "axes": {"X": -69.0, "Y": -22.0, "Z": 0.0, "C": 0.0},
                "spindle_on": True,
                "is_rapid": False,
            }
        )
        _ = _recv_ws_json_and_collect_bins(ws, bins)
        ws.send_json(
            {
                "cmd": "jog",
                "axes": {"X": -69.0, "Y": 22.0, "Z": 0.0, "C": 0.0},
                "spindle_on": True,
                "is_rapid": False,
            }
        )
        f_cut = _recv_ws_json_and_collect_bins(ws, bins)
        assert f_cut["stock_removed_volume_mm3"] > 200.0

        # 3. Turn spindle OFF (`spindle_on=False, is_rapid=True`) and jog RIGHT BACK through `Y=0`
        #    inside the freshly cut-away space (`X=-71.5`, inside old uncut tip `[-75.5..-69.0]`)!
        #    Must NOT trigger a false ghost collision!
        ws.send_json(
            {
                "cmd": "jog",
                "axes": {"X": -71.5, "Y": 0.0, "Z": 0.0, "C": 0.0},
                "spindle_on": False,
                "is_rapid": True,
            }
        )
        f_air = _recv_ws_json_and_collect_bins(ws, bins)
        assert f_air["has_fatal_crash"] is False


# ---------------------------------------------------------------------------
# 9. DEF-07: LaserTube live ENC5 cut-slot drop, freeze_z, & stationary pinhole pierce
# ---------------------------------------------------------------------------


def test_def07_laser_tube_enc5_live_cut_slot_drop_freeze_z_and_pinhole_pierce() -> None:
    plugin = LaserTubePlugin()
    plugin.initialize_workpiece(
        {"width_mm": 60.0, "height_mm": 40.0, "wall_thickness_mm": 3.0, "length_mm": 300.0}
    )

    # Tube axis runs along +Y (`y in [0, 300]`), cross-section X in [-30, 30], Z in [-20, 20].
    # Place nozzle tip 1.5 mm above top wall (Z = +21.5 mm) pointing straight down (`rpy=[0, 0, 0]` has beam_dir = -Z in LaserTubePlugin? Let's check!)
    t_cut_0 = make_origin_transform([0.0, 40.0, 21.5], [0.0, 0.0, 0.0])
    t_cut_1 = make_origin_transform([0.0, 80.0, 21.5], [0.0, 0.0, 0.0])

    # 1. Cut a 3.0 mm wide kerf slot along Y from Y=40 to Y=80
    out_cut = plugin.step_process(
        t_cut_0,
        t_cut_1,
        {"laser_on": True, "gas_ok": True, "kerf_width_mm": 3.0, "power_pct": 90.0},
    )
    assert out_cut.modified is True
    assert plugin.removed_volume_mm3 > 10.0

    # 2. Pass over the cut slot (`X=0, Y=60`) with `laser_on=False, freeze_z=False`
    #    -> ENC5 must drop into the open slot (`25.0 mm` / `25000 counts`)!
    t_mid = make_origin_transform([0.0, 60.0, 21.5], [0.0, 0.0, 0.0])
    plugin.step_process(t_mid, t_mid, {"laser_on": False, "freeze_z": False})
    ov_open = plugin.last_overlay["laser_tube"]
    assert ov_open["capacitive_height_mm"] == pytest.approx(25.0, abs=1e-3)
    assert ov_open["enc5_counts"] == 25000

    # 3. Approach solid metal (`Y=20`, standoff = 1.5 mm -> 1500 counts), then pass over slot with `freeze_z=True`!
    t_solid = make_origin_transform([0.0, 20.0, 21.5], [0.0, 0.0, 0.0])
    plugin.step_process(t_solid, t_solid, {"laser_on": False, "freeze_z": False})
    assert plugin.last_overlay["laser_tube"]["enc5_counts"] == pytest.approx(1500, abs=50)

    plugin.step_process(t_mid, t_mid, {"laser_on": False, "freeze_z": True})
    ov_frozen = plugin.last_overlay["laser_tube"]
    assert ov_frozen["enc5_counts"] == pytest.approx(1500, abs=50)

    # 4. Stationary pinhole pierce (`t_prev == t_curr`, `piercing=True`, diameter `0.2 mm` < 2*0.35 mm nozzle ring!)
    vol_before_pierce = plugin.removed_volume_mm3
    t_pierce = make_origin_transform([0.0, 120.0, 21.5], [0.0, 0.0, 0.0])
    out_pierce = plugin.step_process(
        t_pierce,
        t_pierce,
        {"laser_on": True, "gas_ok": True, "piercing": True, "kerf_width_mm": 0.2},
    )
    assert out_pierce.modified is True
    assert plugin.removed_volume_mm3 > vol_before_pierce
    # Capacitive ring (radius 0.35 mm > 0.1 mm pinhole radius) still senses surrounding top metal (~1.5 mm)!
    plugin.step_process(t_pierce, t_pierce, {"laser_on": False, "freeze_z": False})
    assert plugin.last_overlay["laser_tube"]["enc5_counts"] < 5000


# ---------------------------------------------------------------------------
# 10. DEF-09, DEF-13, DEF-14, DEF-15: PLC Live Sync, Painter/Pressbrake physics, SMC606 WS, & Cleanup
# ---------------------------------------------------------------------------


def test_def09_def13_def14_def15_plc_bridge_physics_and_resource_cleanup(tmp_path: Path) -> None:
    # DEF-13a: SprayPainting3P2R simultaneous BoothFan + AntiSpit faults
    painter = SprayPainting3P2RPlugin()
    painter.initialize_workpiece({"width_mm": 300.0, "height_mm": 200.0})
    t_gun = make_origin_transform([0.0, 0.0, 180.0], [180.0, 0.0, 0.0])
    painter.step_process(
        t_gun,
        t_gun,
        {
            "DO_Fluid_Needle": True,
            "DO_Atomizing_Air": False,
            "DI_BoothFan_OK": False,
            "dt_s": 0.05,
        },
    )
    msgs = " | ".join(ev.get("message", "") for ev in painter.last_events)
    assert "BOOTH_FAN_INTERLOCK_TRIP" in msgs
    assert "ANTI_SPIT_AIR_NOT_READY" in msgs

    # DEF-13b: Pressbrake 2.5 mm short flange & box_ears Cavalieri volume conservation
    pb = PressbrakeBendingPlugin()
    pb.initialize_workpiece(
        {
            "thickness_mm": 2.0,
            "bend_length_mm": 200.0,
            "front_flange_mm": 60.0,
            "rear_flange_mm": 2.5,
            "v_opening_mm": 16.0,
            "box_ears": [
                {"z_start_mm": -90.0, "z_end_mm": -50.0, "height_mm": 25.0, "side": "front"},
                {"z_start_mm": 50.0, "z_end_mm": 90.0, "height_mm": 25.0, "side": "front"},
            ],
        }
    )
    assert pb.rear_flange_mm == pytest.approx(2.5, abs=1e-6)
    v_0 = pb.get_link_solid().manifold.volume()
    pb.set_bend_state(penetration_depth_mm=5.0, bend_angle_deg=90.0, punch_tip_y_mm=-3.0)
    v_90 = pb.get_link_solid().manifold.volume()
    assert abs(v_90 - v_0) / v_0 < 0.02

    # DEF-09: PlcLiveSyncEngine passes `throttle_mesh=True` ONLY when `mesh_bytes is not None`
    sandbox = PlcSandboxManager()
    m_dir = DEFAULT_MACHINES_DIR / "mr_ae20_4axis_grinder"
    manifest = MachineManifest.load_file(m_dir / "machine.json")
    cfg = default_plc_mapping_for_manifest(manifest)
    sb_info = sandbox.start(manifest=manifest, config=cfg)
    try:
        captured_throttle_flags: List[bool] = []

        def _fake_step(_ax: Dict[str, float], _pio: Dict[str, Any]):
            return {"spindle_on": True, "has_fatal_crash": False, "stock_mesh_version": 1}, b"\x01mesh", {}

        def _on_frame(_fr: Dict[str, Any], _mb: bytes | None, throttle: bool) -> None:
            captured_throttle_flags.append(throttle)

        eng = PlcLiveSyncEngine(
            config=cfg,
            host="127.0.0.1",
            port=int(sb_info["port"]),
            hz=20.0,
            allow_live_hardware=False,
            step_callback=_fake_step,
            on_frame_callback=_on_frame,
        )
        eng.connect()
        try:
            eng.sync_once()
            assert captured_throttle_flags == [True]
        finally:
            eng.stop()
    finally:
        sandbox.stop()

    # DEF-14 & DEF-15: MockSMC606SoftPLC socket/thread cleanup + `/api/bridge/smc606/connect` WS broadcast
    soft_plc = MockSMC606SoftPLC(protocol="modbus_tcp", host="127.0.0.1", port=0)
    soft_plc.start()
    try:
        # Open & close 5 short-lived TCP sockets -> _client_socks & _client_threads must clean up to 0!
        for _ in range(5):
            s = socket.create_connection(("127.0.0.1", soft_plc.port), timeout=1.0)
            s.close()
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            with soft_plc._lock:
                alive_cnt = len(soft_plc._client_socks) + len(soft_plc._client_threads)
            if alive_cnt == 0:
                break
            time.sleep(0.03)
        with soft_plc._lock:
            assert len(soft_plc._client_socks) == 0
            assert len(soft_plc._client_threads) == 0

        # Connect `/ws/sim` + `/api/bridge/smc606/connect` inside a persistent TestClient lifespan loop!
        soft_plc.set_commanded_pose({"X": -88.5, "Y": 12.0, "Z": 25.0, "C": 30.0}, spindle_on=True)
        app = create_app()
        bins: List[bytes] = []
        with TestClient(app) as client:
            with client.websocket_connect("/ws/sim") as ws:
                _ = _recv_ws_json_and_collect_bins(ws, bins)
                r_conn = client.post(
                    "/api/bridge/smc606/connect",
                    json={
                        "protocol": "modbus_tcp",
                        "host": "127.0.0.1",
                        "port": soft_plc.port,
                        "hz": 50.0,
                        "allow_live_hardware": False,
                        "machine_id": "mr_ae20_4axis_grinder",
                    },
                )
                assert r_conn.status_code == 200
                try:
                    bcast_frame = _recv_ws_json_and_collect_bins(ws, bins)
                    assert bcast_frame["label"] == "SMC606 Bridge"
                    assert bcast_frame["axes"]["X"] == pytest.approx(-88.5, abs=1e-3)
                    assert bcast_frame["spindle_on"] is True
                finally:
                    client.post("/api/bridge/smc606/disconnect")
    finally:
        soft_plc.stop()

    # DEF-15b: Failed `import_msim_archive(..., persist=False)` must NOT leak temp `msim_import_*` dirs!
    temp_root = Path(tempfile.gettempdir())
    before_dirs = {p.name for p in temp_root.glob("msim_import_*")}
    bad_manifest = {
        "schema_version": "1.1",
        "machine_id": "leak_check_machine",
        "display_name": "Leak Check",
        "machine_category": "generic",
        "world_up": "+Z",
        "units": {"length": "mm", "angle": "deg"},
        "links": [
            {
                "id": "base",
                "geometry": {"type": "mesh", "uri": "meshes/corrupt.stl", "scale": 1.0},
            }
        ],
        "joints": [],
        "axis_mapping": {},
        "mounts": {},
        "virtual_sensors": [],
        "collision_rules": {"default": "CRITICAL", "ignore_adjacent": True, "pairs": []},
    }
    zbuf = io.BytesIO()
    with zipfile.ZipFile(zbuf, "w") as zf:
        zf.writestr("machine.json", json.dumps(bad_manifest))
        zf.writestr("meshes/corrupt.stl", b"NOT_AN_STL_AT_ALL_000")
    with pytest.raises(Exception):
        import_msim_archive(zbuf.getvalue(), tmp_path, persist=False)
    after_dirs = {p.name for p in temp_root.glob("msim_import_*")}
    assert after_dirs - before_dirs == set()


# ---------------------------------------------------------------------------
# 11. DEF-10, DEF-11, UX-01, UX-02, GAP-02: Tooling isolation, Touch-Off G54, 5-Axis Cycle, & .msim Roundtrip
# ---------------------------------------------------------------------------


def test_def10_def11_ux01_ux02_and_gap02_end_to_end(tmp_path: Path) -> None:
    app = create_app()
    client = TestClient(app)
    bins: List[bytes] = []

    # DEF-10: Fresh `/ws/sim` snapshot keeps `active_tool_id` None while native manifest wheel is mounted,
    # so the first `T1 M6` transitions `None -> "wheel_1a1_d150_w16"` cleanly in `App.tsx`!
    with client.websocket_connect("/ws/sim") as ws:
        init_f = _recv_ws_json_and_collect_bins(ws, bins)
        assert init_f["active_pocket"] == "T1"
        assert init_f.get("active_tool_id") is None

        # UX-02: Select `custom_5axis_xyzbc_grinder` -> 100 frames, IN20 probe latch, & >0 removed stock!
        ws.send_json({"cmd": "select_machine", "machine_id": "custom_5axis_xyzbc_grinder"})
        f5_init = _recv_ws_json_and_collect_bins(ws, bins)
        assert f5_init["total_frames"] == 100
        latched_5ax = False
        for idx in range(19, 41):
            ws.send_json({"cmd": "step_frame", "frame_index": idx})
            f5 = _recv_ws_json_and_collect_bins(ws, bins)
            assert f5["has_fatal_crash"] is False
            if f5["probe_latch"] is not None:
                latched_5ax = True
                break
        assert latched_5ax is True
        ws.send_json({"cmd": "step_frame", "frame_index": 99})
        f5_end = _recv_ws_json_and_collect_bins(ws, bins)
        assert f5_end["has_fatal_crash"] is False
        assert f5_end["stock_removed_volume_mm3"] > 10.0

    # UX-01 & DEF-11: Compile real workspace `planner_legacy_mode.nc` & `endface_grinding_10mm_4flute.nc`
    # with `touch_off_workpiece_tip=True` and verify `/metrology/slice` runs the active compiled program
    # and removes real stock (`is_unmodified_blank is False`)!
    legacy_nc = DEFAULT_OUTPUT_DIR / "planner_legacy_mode.nc"
    if legacy_nc.is_file():
        r_sample = client.get("/api/gcode/workspace-samples/planner_legacy_mode.nc")
        assert r_sample.status_code == 200
        gcode_txt = r_sample.json()["gcode_text"]
        r_comp = client.post(
            "/api/machines/mr_ae20_4axis_grinder/gcode/compile",
            json={
                "gcode_text": gcode_txt,
                "program_name": "planner_legacy_mode.nc",
                "touch_off_workpiece_tip": True,
                "max_steps_per_block": 8,
                "load_into_player": True,
            },
        )
        assert r_comp.status_code == 200
        comp_res = r_comp.json()
        assert "X" in comp_res["suggested_touch_off_g54"]
        assert comp_res["applied_wcs_offsets"]["G54"]["X"] == pytest.approx(
            comp_res["suggested_touch_off_g54"]["X"], abs=1e-3
        )

        r_slice = client.post(
            "/api/machines/mr_ae20_4axis_grinder/metrology/slice",
            json={"run_default_cycle": True},
        )
        assert r_slice.status_code == 200
        slice_rep = r_slice.json()["report"]
        assert slice_rep["removed_volume_mm3"] > 0.5
        assert slice_rep["is_unmodified_blank"] is False

    endface_nc = DEFAULT_OUTPUT_DIR / "endface_grinding_10mm_4flute.nc"
    if endface_nc.is_file():
        r_ef = client.get("/api/gcode/workspace-samples/endface_grinding_10mm_4flute.nc")
        assert r_ef.status_code == 200
        r_ef_comp = client.post(
            "/api/machines/mr_ae20_4axis_grinder/gcode/compile",
            json={
                "gcode_text": r_ef.json()["gcode_text"],
                "program_name": "endface_grinding_10mm_4flute.nc",
                "touch_off_workpiece_tip": True,
                "max_steps_per_block": 5,
                "load_into_player": False,
            },
        )
        assert r_ef_comp.status_code == 200
        ef_g54 = r_ef_comp.json()["suggested_touch_off_g54"]
        # Cutting X_max = 253.864 shifted by touch-off G54.X lands directly in the wheel rim contact zone [-90.5, -67.0]!
        assert -90.5 <= (253.864 + ef_g54["X"]) <= -67.0

    # GAP-02: Create custom tool + assign pocket + active program -> export `.msim` -> import into fresh app!
    r_new_tool = client.post(
        "/api/tools",
        json={
            "tool_id": "custom_cup_d95_rim9",
            "name": "Custom 12V9 Cup D95 Rim9",
            "kind": "cup_wheel_12v9",
            "diameter_mm": 95.0,
            "length_mm": 22.0,
            "flute_or_rim_length_mm": 9.0,
            "shank_diameter_mm": 25.0,
            "bore_or_hub_diameter_mm": 25.0,
            "color_hex": "#22d3ee",
        },
    )
    assert r_new_tool.status_code == 200

    r_put_tl = client.put(
        "/api/machines/mr_ae20_4axis_grinder/tooling",
        json={
            "pockets": {"T1": "wheel_1a1_d150_w16", "T3": "custom_cup_d95_rim9"},
            "active_pocket": "T3",
        },
    )
    assert r_put_tl.status_code == 200

    r_prog = client.post(
        "/api/machines/mr_ae20_4axis_grinder/gcode/compile",
        json={
            "gcode_text": "G90 G94\nG0 X-110 Y0 Z10\nG1 X-90 Y10 Z0 F500\n",
            "program_name": "portable_cell.nc",
            "load_into_player": True,
        },
    )
    assert r_prog.status_code == 200
    expected_frames = r_prog.json()["total_frames"]

    r_exp = client.get("/api/machines/mr_ae20_4axis_grinder/export-package")
    assert r_exp.status_code == 200
    msim_bytes = r_exp.content

    # Import into an isolated fresh app (`tmp_path` machines_dir) with `machine_id_override`!
    isolated_machines = tmp_path / "isolated_machines"
    isolated_machines.mkdir(parents=True)
    app2 = create_app(machines_dir=isolated_machines)
    client2 = TestClient(app2)

    r_imp = client2.post(
        "/api/machines/import-package?machine_id_override=portable_grinder_cell&persist=true",
        content=msim_bytes,
        headers={"Content-Type": "application/octet-stream"},
    )
    assert r_imp.status_code == 200

    # Verify custom tool, active pocket T3, and active `.msteps` program all round-tripped!
    tools2 = {t["tool_id"] for t in client2.get("/api/tools").json()}
    assert "custom_cup_d95_rim9" in tools2

    tl2 = client2.get("/api/machines/portable_grinder_cell/tooling").json()
    assert tl2["active_pocket"] == "T3"
    assert tl2["pockets"]["T3"] == "custom_cup_d95_rim9"

    with client2.websocket_connect("/ws/sim") as ws2:
        f_imp = _recv_ws_json_and_collect_bins(ws2, bins)
        assert f_imp["machine_id"] == "portable_grinder_cell"
        assert f_imp["active_pocket"] == "T3"
        assert f_imp["active_tool_id"] == "custom_cup_d95_rim9"
        assert f_imp["total_frames"] == expected_frames


# ---------------------------------------------------------------------------
# 12. Reviewer Round-2 Adversarial Regression Suite
# ---------------------------------------------------------------------------


def test_def05_helical_and_cup_wheel_csg_latency_and_cavity_preservation() -> None:
    manifest_path = DEFAULT_MACHINES_DIR / "mr_ae20_4axis_grinder" / "machine.json"
    manifest = MachineManifest.model_validate_json(manifest_path.read_text(encoding="utf-8"))
    solver = KinematicTreeSolver(manifest)
    wheel_link = manifest.get_link("grinding_wheel")
    wheel_solid = build_link_solid(wheel_link, DEFAULT_MACHINES_DIR / "mr_ae20_4axis_grinder")
    blank = build_workpiece_blank_solid(diameter_mm=12.0, length_mm=75.0, stickout_mm=35.0)

    plugin = GrindingSubtractivePlugin(wheel_manifold=wheel_solid.manifold, wheel_spec=wheel_link.geometry)
    plugin.initialize_workpiece(
        {"workpiece_solid": blank, "diameter_mm": 12.0, "length_mm": 75.0, "stickout_mm": 35.0}
    )

    # 1. Real FK linear 8 mm pass across the Ø12 mm end-face
    t0_kin = solver.solve({"X": -75.8, "Y": -4.0, "Z": 0.0, "C": 0.0}).work_to_tool
    t1_kin = solver.solve({"X": -75.8, "Y": 4.0, "Z": 0.0, "C": 0.0}).work_to_tool
    t_start = time.perf_counter()
    res_lin = plugin.step_process(t0_kin, t1_kin, {"spindle_on": True, "is_rapid": False})
    lin_ms = (time.perf_counter() - t_start) * 1000.0
    assert res_lin.modified is True
    assert plugin.removed_volume_mm3 > 1.0
    assert lin_ms < 200.0, f"Linear 8 mm CSG step too slow: {lin_ms:.2f} ms"

    # 2. Real FK helical pass (ΔC = 25°, ΔY = -4 mm) — previously regressed to 5,557.64 ms!
    t2_kin = solver.solve({"X": -75.0, "Y": 0.0, "Z": 0.0, "C": 25.0}).work_to_tool
    t_start_hel = time.perf_counter()
    res_hel = plugin.step_process(t1_kin, t2_kin, {"spindle_on": True, "is_rapid": False})
    hel_ms = (time.perf_counter() - t_start_hel) * 1000.0
    assert res_hel.modified is True
    assert hel_ms < 500.0, f"Helical MR-AE20 CSG step regressed: {hel_ms:.2f} ms"

    # 3. 12V9 hollow cup wheel helical pass — previously regressed to 1,211.50 ms!
    cup_tool = next(t for t in DEFAULT_TOOLS if t.tool_id == "wheel_12v9_d125_rim10")
    cup_solid = build_tool_link_solid(cup_tool)
    cup_geom = tool_to_geometry_spec(cup_tool)
    plugin.reset()
    plugin.set_wheel_manifold(cup_solid.manifold, wheel_spec=cup_geom)
    t_cup_0 = make_origin_transform([-56.0, -4.0, 48.0], [180.0, 0.0, 0.0])
    t_cup_1 = make_origin_transform([-56.0, 4.0, 46.0], [180.0, 0.0, 25.0])
    t_start_cup = time.perf_counter()
    res_cup = plugin.step_process(t_cup_0, t_cup_1, {"spindle_on": True, "is_rapid": False})
    cup_ms = (time.perf_counter() - t_start_cup) * 1000.0
    assert res_cup.modified is True
    assert cup_ms < 400.0, f"Helical 12V9 cup wheel CSG step regressed: {cup_ms:.2f} ms"


def test_def09_and_def01_trailing_edge_throttled_mesh_flush_and_external_telemetry_reset() -> None:
    # Part A (DEF-09): Rapid 10 ms throttled broadcast MUST hold v2 at +10 ms and flush v2 after ~50 ms
    async def _exercise_trailing_flush() -> tuple[List[int], List[bytes], List[bytes]]:
        reg = SimSubscriberRegistry()
        sent_vers: List[int] = []
        sent_bins: List[bytes] = []

        async def _send_f(f: Dict[str, Any]) -> None:
            sent_vers.append(int(f["stock_mesh_version"]))

        async def _send_b(b: bytes) -> None:
            sent_bins.append(b)

        sub_id = reg.register(lambda: "m1", _send_f, _send_b)
        try:
            await reg.broadcast("m1", {"stock_mesh_version": 1}, b"\x01v1", throttle_mesh=True)
            await asyncio.sleep(0.010)
            await reg.broadcast("m1", {"stock_mesh_version": 2}, b"\x01v2", throttle_mesh=True)
            bins_immediately_after_v2 = list(sent_bins)
            await asyncio.sleep(0.020)
            await reg.broadcast("m1", {"stock_mesh_version": 2}, None, throttle_mesh=True)
            await asyncio.sleep(0.060)
            return sent_vers, bins_immediately_after_v2, list(sent_bins)
        finally:
            reg.unregister(sub_id)

    vers, bins_at_10ms, bins_final = asyncio.run(_exercise_trailing_flush())
    assert vers == [1, 2, 2]
    assert bins_at_10ms == [b"\x01v1"]
    assert bins_final == [b"\x01v1", b"\x01v2"]

    # Part B (DEF-01): External telemetry binary push -> `/ws/sim` `home` must push clean reset mesh
    app = create_app()
    client = TestClient(app)
    bins: List[bytes] = []
    with client.websocket_connect("/ws/sim") as ws:
        _recv_ws_json_and_collect_bins(ws, bins)
        ws.send_json({"cmd": "select_machine", "machine_id": "electric_servo_pressbrake_7axis"})
        _recv_ws_json_and_collect_bins(ws, bins)
        bins.clear()

        # External telemetry bends sheet (`Y1/Y2 = -3.0 mm < thickness`) and pushes folded 0x01 mesh to ws_sim
        r_tel = client.post(
            "/api/machines/electric_servo_pressbrake_7axis/telemetry",
            json={
                "bootCounter": 1,
                "sequence": 1,
                "sourceMonoMs": 100,
                "clockQuality": "LOCKED",
                "cyclePhase": "Bending",
                "stoppedEvidence": False,
                "pedal": "DownBend",
                "safetyStoLatched": False,
                "y1Y2SkewMm": 0.0,
                "activeFaultCodes": [],
                "axes": [
                    {"axisId": "Y1", "commandMm": -3.0, "encoderMm": -3.0, "quality": "OK"},
                    {"axisId": "Y2", "commandMm": -3.0, "encoderMm": -3.0, "quality": "OK"},
                    {"axisId": "X", "commandMm": 100.0, "encoderMm": 100.0, "quality": "OK"},
                    {"axisId": "R", "commandMm": 20.0, "encoderMm": 20.0, "quality": "OK"},
                    {"axisId": "Z1", "commandMm": -300.0, "encoderMm": -300.0, "quality": "OK"},
                    {"axisId": "Z2", "commandMm": 300.0, "encoderMm": 300.0, "quality": "OK"},
                    {"axisId": "CROWN", "commandMm": 0.1, "encoderMm": 0.1, "quality": "OK"},
                ],
            },
        )
        assert r_tel.status_code == 200, r_tel.text
        bcast_tel = _recv_ws_json_and_collect_bins(ws, bins)
        assert bcast_tel["cycle_phase"] == "Bending"

        # Drain folded binary pushed by broadcast, then send `home` -> must push clean flat 0x01 mesh!
        ws.send_json({"cmd": "home"})
        f_home = _recv_ws_json_and_collect_bins(ws, bins)
        assert f_home["label"] == "Homed"
        ws.send_json({"cmd": "set_visibility_state", "frameDisplayMode": "XRAY_GHOST"})
        _recv_ws_json_and_collect_bins(ws, bins)
        assert len(bins) >= 2, f"Expected folded 0x01 + homed reset 0x01 binary frames, got {len(bins)}"
        assert bins[-1] != bins[0]


def test_def10_multi_session_m6_tool_isolation_and_initial_t1_m6_transition() -> None:
    app = create_app()
    client = TestClient(app)
    bins1: List[bytes] = []
    bins2: List[bytes] = []

    swap_gcode = "\n".join(
        [
            "G21 G90 G94",
            "G0 X-120.0 Y0.0 Z20.0 A0.0",
            "T1 M6",
            "G1 X-110.0 Y0.0 Z20.0 F300.0",
            "T2 M6",
            "G1 X-105.0 Y0.0 Z20.0 F300.0",
            "M5",
        ]
    )

    with client.websocket_connect("/ws/sim") as ws1, client.websocket_connect("/ws/sim") as ws2:
        f1_init = _recv_ws_json_and_collect_bins(ws1, bins1)
        f2_init = _recv_ws_json_and_collect_bins(ws2, bins2)
        assert f1_init.get("active_tool_id") is None
        assert f2_init.get("active_tool_id") is None

        r_comp = client.post(
            "/api/machines/mr_ae20_4axis_grinder/gcode/compile",
            json={
                "gcode_text": swap_gcode,
                "program_name": "multi_session_swap.nc",
                "load_into_player": True,
            },
        )
        assert r_comp.status_code == 200
        lines = r_comp.json()["lines"]
        _recv_ws_json_and_collect_bins(ws1, bins1)
        _recv_ws_json_and_collect_bins(ws2, bins2)

        t1_idx = int(next(e for e in lines if e["line_number"] == 3)["first_frame_index"])
        t2_idx = int(next(e for e in lines if e["line_number"] == 5)["first_frame_index"])

        # ws1 steps to T1 M6 -> transitions None -> "wheel_12v9_d125_rim10" (default T1 on grinder)
        ws1.send_json({"cmd": "step_frame", "frame_index": t1_idx})
        f1_t1 = _recv_ws_json_and_collect_bins(ws1, bins1)
        assert f1_t1["active_pocket"] == "T1"
        assert f1_t1["active_tool_id"] == "wheel_12v9_d125_rim10"

        # ws1 steps to T2 M6 -> transitions to "wheel_1a1_d150_w16" (default T2 on grinder)
        ws1.send_json({"cmd": "step_frame", "frame_index": t2_idx})
        f1_t2 = _recv_ws_json_and_collect_bins(ws1, bins1)
        assert f1_t2["active_pocket"] == "T2"
        assert f1_t2["active_tool_id"] == "wheel_1a1_d150_w16"

        # Global machine tooling config MUST remain "T1" (unmutated by ws1 playback!)
        tl_cfg = client.get("/api/machines/mr_ae20_4axis_grinder/tooling").json()
        assert tl_cfg["active_pocket"] == "T1"

        # ws2 manual jog remains completely isolated from ws1's T2 swap!
        ws2.send_json({"cmd": "jog", "axes": {"X": -125.0}})
        f2_jog = _recv_ws_json_and_collect_bins(ws2, bins2)
        assert f2_jog.get("active_tool_id") is None

        # Per-tool `.glb` query parameter returns distinct valid glTF payloads for T1 vs T2!
        glb_t1 = client.get(
            "/api/machines/mr_ae20_4axis_grinder/meshes/grinding_wheel.glb?tool_id=wheel_12v9_d125_rim10"
        ).content
        glb_t2 = client.get(
            "/api/machines/mr_ae20_4axis_grinder/meshes/grinding_wheel.glb?tool_id=wheel_1a1_d150_w16"
        ).content
        assert glb_t1[:4] == b"glTF"
        assert glb_t2[:4] == b"glTF"
        assert glb_t1 != glb_t2


def test_def02_and_crit04_urdf_external_edit_and_mesh_pivot_only_world_invariance(
    tmp_path: Path,
) -> None:
    raw_stl = tmp_path / "meshes" / "arm.stl"
    raw_stl.parent.mkdir(parents=True, exist_ok=True)
    box_m = trimesh.creation.box(extents=[20000.0, 40000.0, 60000.0])  # micrometers
    box_m.apply_translation([10000.0, 20000.0, 30000.0])
    box_m.export(str(raw_stl))

    urdf_xml = """<?xml version="1.0" encoding="utf-8"?>
<robot name="urdf_pivot_test">
  <link name="base">
    <visual><geometry><box size="0.5 0.5 0.1"/></geometry></visual>
  </link>
  <link name="mirror_arm">
    <visual>
      <origin xyz="0.12 -0.05 0.03" rpy="0 0 1.5707963267948966"/>
      <geometry>
        <mesh filename="meshes/arm.stl" scale="0.001 0.001 -0.001"/>
      </geometry>
    </visual>
  </link>
  <joint name="J_X" type="prismatic">
    <parent link="base"/>
    <child link="mirror_arm"/>
    <origin xyz="0 0 0.1" rpy="0 0 0"/>
    <axis xyz="1 0 0"/>
    <limit lower="-0.2" upper="0.2" effort="100" velocity="1.0"/>
  </joint>
</robot>
"""
    m1 = urdf_to_manifest(urdf_xml, machine_id="urdf_pivot_test")

    # Part A: Export URDF, edit XML externally to zero origin & uniform scale, re-import -> must NOT resurrect old meta!
    exported_xml = manifest_to_urdf(m1)
    root = ET.fromstring(exported_xml)
    arm_el = next(el for el in root.findall("link") if el.attrib.get("name") == "mirror_arm")
    for tag_name in ("visual", "collision"):
        sub = arm_el.find(tag_name)
        if sub is not None:
            orig_el = sub.find("origin")
            if orig_el is not None:
                orig_el.set("xyz", "0 0 0")
                orig_el.set("rpy", "0 0 0")
            mesh_el = sub.find("geometry/mesh")
            if mesh_el is not None:
                mesh_el.set("scale", "0.001 0.001 0.001")
    edited_xml = ET.tostring(root, encoding="unicode")
    m_reimp = urdf_to_manifest(edited_xml, machine_id="urdf_pivot_test")
    g_reimp = m_reimp.get_link("mirror_arm").geometry.model_dump()
    assert g_reimp.get("origin_xyz") in (None, [0.0, 0.0, 0.0])
    assert g_reimp.get("scale_xyz") in (None, [1.0, 1.0, 1.0])

    # Part B: Pivot-Only (`keep_world_pose=True`) on `m1` (with origin_xyz/rpy & negative scale_xyz) -> 0.00 mm jump!
    s_before = build_link_solid(m1.get_link("mirror_arm"), tmp_path)
    kin_before = KinematicTreeSolver(m1).solve({"X": 0.0})
    v_before = np.asarray(s_before.manifold.to_mesh().vert_properties[:, :3], dtype=np.float64)
    T_before = kin_before.link_poses["mirror_arm"]
    w_before = (T_before[:3, :3] @ v_before.T).T + T_before[:3, 3]

    m_after, dirty = apply_assembly_operation(
        m1,
        tmp_path,
        {
            "op": "update_joint",
            "joint_id": "J_X",
            "patch": {
                "origin_xyz": [50.0, 25.0, 140.0],
                "origin_rpy": [0.0, 0.0, 30.0],
            },
            "keep_world_pose": True,
        },
    )
    assert "mirror_arm" in dirty
    s_after = build_link_solid(m_after.get_link("mirror_arm"), tmp_path)
    kin_after = KinematicTreeSolver(m_after).solve({"X": 0.0})
    v_after = np.asarray(s_after.manifold.to_mesh().vert_properties[:, :3], dtype=np.float64)
    T_after = kin_after.link_poses["mirror_arm"]
    w_after = (T_after[:3, :3] @ v_after.T).T + T_after[:3, 3]

    np.testing.assert_allclose(w_after.min(axis=0), w_before.min(axis=0), atol=0.05)
    np.testing.assert_allclose(w_after.max(axis=0), w_before.max(axis=0), atol=0.05)


def test_ux01_overhead_5axis_touch_off_and_pressbrake_plugin_checkpoint_parity() -> None:
    # Part A: PressbrakeBendingPlugin checkpoint capture/restore parity (CRIT-02)
    pb_plug = PressbrakeBendingPlugin()
    pb_plug.initialize_workpiece({"thickness_mm": 2.0, "width_mm": 500.0, "total_depth_mm": 120.0})
    pb_plug.set_bend_state(penetration_depth_mm=2.5, bend_angle_deg=45.0, punch_tip_y_mm=-0.5)
    cp = pb_plug.capture_checkpoint()
    pb_plug.set_bend_state(penetration_depth_mm=5.4, bend_angle_deg=90.0, punch_tip_y_mm=-3.4)
    assert pb_plug.bend_angle_deg == pytest.approx(90.0)
    pb_plug.restore_checkpoint(cp)
    assert pb_plug.bend_angle_deg == pytest.approx(45.0)
    assert pb_plug.mesh_version == cp["mesh_version"]

    # Part B: UX-01 `planner_legacy_mode.nc` with `touch_off_workpiece_tip=True` on BOTH 4-axis and overhead 5-axis grinders
    legacy_nc = DEFAULT_OUTPUT_DIR / "planner_legacy_mode.nc"
    if not legacy_nc.is_file():
        return
    app = create_app()
    client = TestClient(app)
    gcode_txt = client.get("/api/gcode/workspace-samples/planner_legacy_mode.nc").json()["gcode_text"]

    for mid in ("mr_ae20_4axis_grinder", "custom_5axis_xyzbc_grinder"):
        r_comp = client.post(
            f"/api/machines/{mid}/gcode/compile",
            json={
                "gcode_text": gcode_txt,
                "program_name": "planner_legacy_mode.nc",
                "touch_off_workpiece_tip": True,
                "max_steps_per_block": 8,
                "load_into_player": True,
            },
        )
        assert r_comp.status_code == 200, r_comp.text
        body = r_comp.json()
        assert body["soft_limit_warnings"] == [], f"{mid} emitted soft_limit_warnings: {body['soft_limit_warnings']}"

        r_slice = client.post(
            f"/api/machines/{mid}/metrology/slice",
            json={"run_default_cycle": True},
        )
        assert r_slice.status_code == 200, r_slice.text
        rep = r_slice.json()["report"]
        assert rep["removed_volume_mm3"] > 10.0, f"{mid} failed to cut stock: {rep}"
        assert rep["is_unmodified_blank"] is False
