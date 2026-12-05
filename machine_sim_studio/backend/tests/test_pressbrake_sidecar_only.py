"""TDD test suite for M4-U4 Wave A — Pressbrake-Only Sidecar & Native OpenGL Mesh Bundle.

Verifies:
1. Zero-Grinder Isolation:
   - Fresh interpreter importing `pressbrake_sidecar_app` loads 0 grinder/CAM/G-code/HMI/SPA modules.
   - `GET /api/machines` returns pressbrake machines only.
   - HTTP 404 for `/`, `/api/gcode/*`, `/api/cam/*`, `/api/grinding/*`, `/api/grinder/*`,
     `/api/hmi/*`, `/api/machines/mr_ae20_4axis_grinder*`, and non-pressbrake WS targets.
2. Native OpenGL `scene-bundle` + `links/{link_id}/mesh.bin`:
   - Exact camelCase schema, 5 envelope fields, `workpieceLinkId == "E22_sheet_metal"`,
     `initialMatrix4x4` matching `SimStateFrame.link_matrices` 1:1.
   - 12-byte `<B3xII` (`0x01`, 3 pad bytes, V, I) + `float32[V*6]` + `uint32[I]` parity with
     `encode_workpiece_mesh_binary`, finite coords/normals, index `< V`, across analytic links,
     CAD `.STL` replacement (preserving `E24` metadata), segmented `E14/E16` tooling, and `E22`.
   - Path traversal / unsafe `machine_id` & `link_id` rejection.
3. End-to-end Pressbrake sidecar workflows:
   - Offline `POST /api/machines/{id}/program`, `WS /ws/sim` (`play/pause/step/reset`),
     16-slot v1.3.0 `WS /ws/telemetry` broadcast, `variants/generate` (3/8/12-axis),
     `assembly/op`, `.msim` roundtrip, and blocking non-pressbrake `.msim` imports.
4. Hard loopback security middleware:
   - HTTP `403` (`HARDWARE_TRANSPORT_FORBIDDEN`) for non-loopback peers, spoofed `Host`,
     `X-Forwarded-For`, `X-Real-IP`, `Forwarded`, and non-loopback WebSocket upgrades.
"""

from __future__ import annotations

import json
import os
import shutil
import struct
import subprocess
import sys
from pathlib import Path
from typing import Any, Dict, List

import numpy as np
import pytest
import trimesh
from fastapi.testclient import TestClient
from starlette.websockets import WebSocketDisconnect

from machine_sim.builder.package_archive import export_msim_archive
from machine_sim.core.manifest_schema import MachineManifest
from machine_sim.plugins.base_plugin import (
    WORKPIECE_MESH_FRAME_TYPE,
    WORKPIECE_MESH_HEADER_BYTES,
    WORKPIECE_MESH_HEADER_STRUCT,
    decode_workpiece_mesh_binary,
)
from machine_sim.pressbrake_sidecar_app import (
    HARDWARE_TRANSPORT_FORBIDDEN_CODE,
    create_pressbrake_sidecar_app,
)

STUDIO_ROOT = Path(__file__).resolve().parents[2]
MACHINES_DIR = STUDIO_ROOT / "machines"
PRESSBRAKE_DIR = MACHINES_DIR / "electric_servo_pressbrake_7axis"
SAMPLE_PROGRAM_PATH = PRESSBRAKE_DIR / "sample_program.json"
GRINDER_DIR = MACHINES_DIR / "mr_ae20_4axis_grinder"


def _assert_valid_binary_mesh(raw: bytes, *, label: str) -> tuple[int, int]:
    assert len(raw) >= WORKPIECE_MESH_HEADER_BYTES, f"{label}: binary mesh too short ({len(raw)} B)"
    frame_type, v_count, i_count = WORKPIECE_MESH_HEADER_STRUCT.unpack_from(raw, 0)
    assert frame_type == WORKPIECE_MESH_FRAME_TYPE, f"{label}: expected 0x01, got 0x{frame_type:02x}"
    assert raw[1:4] == b"\x00\x00\x00", f"{label}: non-zero alignment pad bytes"
    assert v_count > 0 and i_count > 0, f"{label}: empty mesh (V={v_count}, I={i_count})"
    assert i_count % 3 == 0, f"{label}: indexCount={i_count} not multiple of 3"
    expected_len = 12 + v_count * 24 + i_count * 4
    assert len(raw) == expected_len, f"{label}: len={len(raw)} != expected {expected_len}"

    decoded = decode_workpiece_mesh_binary(raw)
    assert decoded.vertices.shape == (v_count, 3)
    assert decoded.normals.shape == (v_count, 3)
    assert decoded.indices.shape == (i_count,)
    assert np.all(np.isfinite(decoded.vertices)), f"{label}: non-finite vertices"
    assert np.all(np.isfinite(decoded.normals)), f"{label}: non-finite normals"
    assert int(decoded.indices.max()) < v_count, f"{label}: index out of bounds"
    norm_lens = np.linalg.norm(decoded.normals, axis=1)
    assert np.allclose(norm_lens, 1.0, atol=1e-3), f"{label}: non-unit normals"
    return v_count, i_count


def _make_stl_box_bytes(extents: tuple[float, float, float]) -> bytes:
    box = trimesh.creation.box(extents=extents)
    exported = box.export(file_type="stl")
    return bytes(exported) if not isinstance(exported, bytes) else exported


# ---------------------------------------------------------------------------
# 1. Zero-Grinder Isolation (Modules, Routes, REST 404, WS Rejection)
# ---------------------------------------------------------------------------


def test_zero_grinder_module_isolation_in_fresh_subprocess() -> None:
    env = dict(os.environ)
    env["PYTHONPATH"] = str(STUDIO_ROOT / "backend" / "src")
    code = (
        "import json, sys; "
        "import machine_sim.pressbrake_sidecar_app as mod; "
        "app = mod.create_pressbrake_sidecar_app(); "
        "mods = sorted(k for k in sys.modules if k.startswith('machine_sim')); "
        "routes = sorted(getattr(r, 'path', '') for r in app.routes); "
        "print(json.dumps({'modules': mods, 'routes': routes}))"
    )
    proc = subprocess.run(
        [sys.executable, "-c", code],
        env=env,
        capture_output=True,
        text=True,
        check=True,
    )
    payload = json.loads(proc.stdout)
    loaded_mods: List[str] = payload["modules"]
    routes: List[str] = payload["routes"]

    forbidden_mod_tokens = (
        "grinding",
        "mr_ae20",
        "machine_sim.cam",
        "machine_sim.gcode",
        "machine_sim.certification",
        "machine_sim.hmi",
        "machine_sim.server",
        "laser_tube",
        "arc_welding",
        "spray_painting",
        "headless_batch",
        "tool_library",
    )
    for mod_name in loaded_mods:
        low = mod_name.lower()
        for tok in forbidden_mod_tokens:
            assert tok not in low, f"Forbidden module '{mod_name}' loaded in pressbrake sidecar!"

    forbidden_route_tokens = (
        "/api/gcode",
        "/api/cam",
        "/api/grinder",
        "/api/grinding",
        "/api/hmi",
        "/metrology",
        "/certification",
        "/plc-sandbox",
        "/urdf",
    )
    assert "/" not in routes, "React SPA root '/' must NOT be mounted on pressbrake sidecar"
    for route_path in routes:
        for tok in forbidden_route_tokens:
            assert tok not in route_path, f"Forbidden route '{route_path}' exposed on pressbrake sidecar"


def test_zero_grinder_http_and_ws_isolation() -> None:
    app = create_pressbrake_sidecar_app(machines_dir=MACHINES_DIR)
    with TestClient(app) as client:
        r_health = client.get("/api/pressbrake/health")
        assert r_health.status_code == 200
        assert r_health.json()["ok"] is True
        assert r_health.json()["schema_version"] == "1.3.0"
        assert r_health.json()["hardware_authorized"] is False

        r_machines = client.get("/api/machines")
        assert r_machines.status_code == 200
        machines = r_machines.json()
        assert len(machines) >= 1
        assert all(m["machine_category"] == "pressbrake" for m in machines)
        machine_ids = {m["machine_id"] for m in machines}
        assert "electric_servo_pressbrake_7axis" in machine_ids
        assert "mr_ae20_4axis_grinder" not in machine_ids
        assert "custom_5axis_xyzbc_grinder" not in machine_ids
        assert "laser_tube" not in machine_ids

        # Forbidden SPA, grinder, G-code, CAM, HMI routes -> 404
        for method, path in (
            ("GET", "/"),
            ("GET", "/api/gcode/workspace-samples"),
            ("POST", "/api/machines/electric_servo_pressbrake_7axis/gcode/compile"),
            ("GET", "/api/cam/status"),
            ("POST", "/api/machines/mr_ae20_4axis_grinder/cam/synthesize-endface"),
            ("GET", "/api/grinding/status"),
            ("GET", "/api/grinder/workspace-library"),
            ("GET", "/api/hmi/profiles"),
            ("GET", "/api/machines/mr_ae20_4axis_grinder"),
            ("GET", "/api/machines/mr_ae20_4axis_grinder/package/export"),
            ("POST", "/api/machines/mr_ae20_4axis_grinder/program"),
            ("GET", "/api/pressbrake/machines/mr_ae20_4axis_grinder/scene-bundle"),
            ("GET", "/api/pressbrake/machines/mr_ae20_4axis_grinder/links/base_bed/mesh.bin"),
            ("GET", "/api/machines/laser_tube"),
        ):
            resp = client.request(method, path)
            assert resp.status_code == 404, f"{method} {path} returned {resp.status_code}, expected 404"

        # WS /ws/sim & /ws/telemetry must reject mr_ae20_4axis_grinder
        with client.websocket_connect("/ws/sim?machine_id=mr_ae20_4axis_grinder") as ws_bad:
            err = ws_bad.receive_json()
            assert err["type"] == "error"

        with client.websocket_connect("/ws/telemetry?machine_id=mr_ae20_4axis_grinder") as ws_bad_t:
            err = ws_bad_t.receive_json()
            assert err["type"] == "error"


# ---------------------------------------------------------------------------
# 2. Scene Bundle + Binary Link Mesh Parity (`<B3xII` 0x01) & Path Sanitization
# ---------------------------------------------------------------------------


def test_scene_bundle_and_binary_link_meshes_full_parity() -> None:
    app = create_pressbrake_sidecar_app(machines_dir=MACHINES_DIR)
    with TestClient(app) as client:
        r_bundle = client.get("/api/pressbrake/machines/electric_servo_pressbrake_7axis/scene-bundle")
        assert r_bundle.status_code == 200
        bundle = r_bundle.json()

        assert bundle["machineId"] == "electric_servo_pressbrake_7axis"
        assert bundle["schemaVersion"] == "1.3.0"
        assert bundle["workpieceLinkId"] == "E22_sheet_metal"

        env = bundle["envelope"]
        assert env["bendingLengthMm"] == pytest.approx(2500.0)
        assert env["maxDaylightMm"] == pytest.approx(420.0)
        assert env["throatDepthMm"] == pytest.approx(350.0)
        assert env["screwCenterDistanceMm"] == pytest.approx(2150.0)
        assert env["maxStrokeMm"] == pytest.approx(200.0)

        links_by_id: Dict[str, Dict[str, Any]] = {lk["linkId"]: lk for lk in bundle["links"]}
        for required_id in (
            "E01_side_frame_L",
            "E01_side_frame_R",
            "E09_upper_ram",
            "E12_aopd_laser_guard",
            "E14_upper_punch",
            "E16_lower_vdie",
            "E22_sheet_metal",
            "E24_top_hood",
            "E25_side_guards",
        ):
            assert required_id in links_by_id, f"Missing link '{required_id}' in scene-bundle"

        assert links_by_id["E24_top_hood"]["elementCode"] == "E24"
        assert links_by_id["E24_top_hood"]["visibilityGroup"] == "SHELL_HOOD"
        assert links_by_id["E24_top_hood"]["defaultVisibility"] == "XRAY_GHOST"
        assert links_by_id["E24_top_hood"]["xrayAlpha"] == pytest.approx(0.18)
        assert links_by_id["E12_aopd_laser_guard"]["featureFlag"] == "AOPD_ENABLED"
        assert links_by_id["E22_sheet_metal"]["elementCode"] == "E22"
        assert links_by_id["E22_sheet_metal"]["visibilityGroup"] == "WORKPIECE"

        # Verify initialMatrix4x4 matches SimStateFrame.link_matrices 1:1 on /ws/sim
        with client.websocket_connect("/ws/sim?machine_id=electric_servo_pressbrake_7axis") as ws:
            initial_frame = ws.receive_json()
            assert initial_frame["type"] == "sim_state"
            ws_matrices = initial_frame["link_matrices"]
            for link_id, meta in links_by_id.items():
                assert len(meta["initialMatrix4x4"]) == 16
                assert all(np.isfinite(meta["initialMatrix4x4"]))
                assert len(meta["baseColorRgb"]) == 3
                assert all(0.0 <= c <= 1.0 for c in meta["baseColorRgb"])
                assert meta["meshUrl"] == (
                    f"/api/pressbrake/machines/electric_servo_pressbrake_7axis/links/{link_id}/mesh.bin"
                )
                assert link_id in ws_matrices, f"Missing '{link_id}' in SimStateFrame.link_matrices"
                assert meta["initialMatrix4x4"] == pytest.approx(ws_matrices[link_id], abs=1e-6)

        # Fetch and strictly validate EVERY link binary mesh (box, cylinder, revolved, extruded, E22)
        for link_id, meta in links_by_id.items():
            r_bin = client.get(meta["meshUrl"])
            assert r_bin.status_code == 200, f"mesh.bin failed for {link_id}: {r_bin.status_code}"
            assert r_bin.headers["content-type"].startswith("application/octet-stream")
            _assert_valid_binary_mesh(r_bin.content, label=link_id)

        # Path traversal & invalid ID sanitization
        for bad_path in (
            "/api/pressbrake/machines/..%2Fmr_ae20/scene-bundle",
            "/api/pressbrake/machines/bad..id/scene-bundle",
            "/api/pressbrake/machines/electric_servo_pressbrake_7axis/links/..%2Fsecret/mesh.bin",
            "/api/pressbrake/machines/electric_servo_pressbrake_7axis/links/bad..link/mesh.bin",
            "/api/pressbrake/machines/electric_servo_pressbrake_7axis/links/nonexistent_link/mesh.bin",
        ):
            r_bad = client.get(bad_path)
            assert r_bad.status_code in (400, 404), f"{bad_path} returned {r_bad.status_code}"


# ---------------------------------------------------------------------------
# 3. CAD STL Replacement, Assembly Op & Segmented Tooling Binary Mesh Updates
# ---------------------------------------------------------------------------


def test_cad_stl_replace_assembly_op_and_segmented_tooling_binary_meshes() -> None:
    app = create_pressbrake_sidecar_app(machines_dir=MACHINES_DIR)
    with TestClient(app) as client:
        mid = "electric_servo_pressbrake_7axis"
        orig_hood = client.get(f"/api/pressbrake/machines/{mid}/links/E24_top_hood/mesh.bin").content
        v_orig, _ = _assert_valid_binary_mesh(orig_hood, label="E24_orig")

        # Upload STL replacing E24_top_hood with replace_existing=true -> preserves metadata!
        stl_bytes = _make_stl_box_bytes((500.0, 400.0, 2600.0))
        r_cad = client.post(
            f"/api/machines/{mid}/cad-assets",
            params={
                "filename": "custom_hood.stl",
                "link_id": "E24_top_hood",
                "replace_existing": "true",
                "persist": "false",
            },
            content=stl_bytes,
            headers={"content-type": "application/octet-stream"},
        )
        assert r_cad.status_code == 200, r_cad.text

        bundle = client.get(f"/api/pressbrake/machines/{mid}/scene-bundle").json()
        hood_meta = next(lk for lk in bundle["links"] if lk["linkId"] == "E24_top_hood")
        assert hood_meta["elementCode"] == "E24"
        assert hood_meta["visibilityGroup"] == "SHELL_HOOD"
        assert hood_meta["defaultVisibility"] == "XRAY_GHOST"
        assert hood_meta["xrayAlpha"] == pytest.approx(0.18)

        new_hood = client.get(f"/api/pressbrake/machines/{mid}/links/E24_top_hood/mesh.bin").content
        v_new, _ = _assert_valid_binary_mesh(new_hood, label="E24_stl_replaced")
        assert v_new != v_orig  # Box STL (36 verts) differs from U-channel extruded profile

        # Assembly op (`update_joint`) updates initialMatrix4x4 in scene-bundle
        r_asm = client.post(
            f"/api/machines/{mid}/assembly/op",
            json={
                "op": "update_joint",
                "joint_id": "J_E24_TOP_HOOD",
                "patch": {
                    "origin_xyz": [15.0, 25.0, 1250.0],
                    "origin_rpy": [0.0, 0.0, 0.0],
                },
                "persist": False,
            },
        )
        assert r_asm.status_code == 200, r_asm.text
        bundle_after_asm = client.get(f"/api/pressbrake/machines/{mid}/scene-bundle").json()
        hood_after = next(lk for lk in bundle_after_asm["links"] if lk["linkId"] == "E24_top_hood")
        assert hood_after["initialMatrix4x4"][12] == pytest.approx(15.0, abs=1e-4)
        assert hood_after["initialMatrix4x4"][13] == pytest.approx(25.0, abs=1e-4)

        # Mount segmented upper punch & lower die -> mesh.bin serves updated segmented solids
        r_tool = client.put(
            f"/api/pressbrake/machines/{mid}/tooling",
            json={
                "machine_id": mid,
                "bed_length_mm": 2500.0,
                "upper_stations": [
                    {
                        "station_id": "ST1",
                        "tool_id": "BIU-013",
                        "z_start_mm": 600.0,
                        "segments": [
                            {"offset_mm": 0.0, "length_mm": 400.0, "horn_left_mm": 25.0},
                            {"offset_mm": 600.0, "length_mm": 500.0, "horn_right_mm": 25.0},
                        ],
                    }
                ],
                "lower_stations": [
                    {
                        "station_id": "ST1_DIE",
                        "tool_id": "OZU-013",
                        "z_start_mm": 600.0,
                        "segments": [
                            {"offset_mm": 0.0, "length_mm": 1100.0},
                        ],
                    }
                ],
            },
        )
        assert r_tool.status_code == 200, r_tool.text
        punch_bin = client.get(f"/api/pressbrake/machines/{mid}/links/E14_upper_punch/mesh.bin").content
        die_bin = client.get(f"/api/pressbrake/machines/{mid}/links/E16_lower_vdie/mesh.bin").content
        _assert_valid_binary_mesh(punch_bin, label="E14_segmented")
        _assert_valid_binary_mesh(die_bin, label="E16_segmented")


# ---------------------------------------------------------------------------
# 4. WS /ws/sim + WS /ws/telemetry (16-Slot v1.3.0) + Offline Program
# ---------------------------------------------------------------------------


def test_ws_sim_play_pause_step_reset_and_ws_telemetry_16slot() -> None:
    app = create_pressbrake_sidecar_app(machines_dir=MACHINES_DIR)
    sample_prog = json.loads(SAMPLE_PROGRAM_PATH.read_text(encoding="utf-8"))

    with TestClient(app) as client:
        mid = "electric_servo_pressbrake_7axis"
        r_prog = client.post(f"/api/machines/{mid}/program", json=sample_prog)
        assert r_prog.status_code == 200, r_prog.text
        prog_summary = r_prog.json()
        assert prog_summary["total_frames"] >= 40

        with client.websocket_connect(f"/ws/sim?machine_id={mid}") as ws_sim:
            f0 = ws_sim.receive_json()
            assert f0["type"] == "sim_state"
            assert f0["total_frames"] == prog_summary["total_frames"]

            # Step to a Bending frame -> expect JSON SimStateFrame + 0x01 binary E22
            ws_sim.send_json({"cmd": "step", "frame_index": 35})
            f_step = ws_sim.receive_json()
            assert f_step["type"] == "sim_state"
            assert f_step["frame_index"] == 35
            bin_step = ws_sim.receive_bytes()
            _assert_valid_binary_mesh(bin_step, label="E22_step")

            # Play & Pause
            ws_sim.send_json({"cmd": "play", "fps": 120.0})
            got_play_frame = False
            for _ in range(5):
                msg = ws_sim.receive()
                if msg.get("text"):
                    parsed = json.loads(msg["text"])
                    if parsed.get("type") == "sim_state":
                        got_play_frame = True
                        break
            assert got_play_frame
            ws_sim.send_json({"cmd": "pause"})
            paused_seen = False
            for _ in range(10):
                msg = ws_sim.receive()
                if msg.get("text"):
                    parsed = json.loads(msg["text"])
                    if parsed.get("label") == "Paused":
                        paused_seen = True
                        break
            assert paused_seen

            # Reset -> returns Idle SimStateFrame + flat E22 binary mesh
            ws_sim.send_json({"cmd": "reset"})
            reset_frame = None
            reset_bin = None
            for _ in range(10):
                msg = ws_sim.receive()
                if msg.get("text"):
                    parsed = json.loads(msg["text"])
                    if parsed.get("label") == "Reset":
                        reset_frame = parsed
                elif msg.get("bytes") and reset_frame is not None:
                    reset_bin = msg["bytes"]
                if reset_frame is not None and reset_bin is not None:
                    break
            assert reset_frame is not None
            assert reset_frame["workpiece_deform"]["hinge_angles_deg"][0] == pytest.approx(180.0)
            assert reset_bin is not None
            _assert_valid_binary_mesh(reset_bin, label="E22_reset")

            # Live 16-Slot v1.3.0 PascalCase Telemetry over /ws/telemetry -> broadcast to /ws/sim
            pascal_16slot = {
                "BootCounter": 2,
                "Sequence": 55,
                "SourceMonoMs": 12000,
                "ReceiveMonoMs": 12002,
                "ClockQuality": "VALID_SIM",
                "CyclePhase": "Bending",
                "SubPhase": "BendingPress",
                "TriggerMode": "RobotAutoCell",
                "StoppedEvidence": False,
                "Pedal": "DownBend",
                "SafetyStoLatched": False,
                "Y1Y2SkewMm": 0.0,
                "AutomationHandshake": {
                    "ReadyToLoad": False,
                    "PartSeatedOnFingers": True,
                    "AtPinchPointClamped": True,
                    "AtBdcWaitRobotGrip": False,
                    "RobotPermitMotion": True,
                },
                "ActiveFaultCodes": [],
                "Axes": [
                    {"AxisId": "Y1", "CommandMm": 144.58, "EncoderMm": 144.58, "Quality": "VALID_SIM"},
                    {"AxisId": "Y2", "CommandMm": 144.58, "EncoderMm": 144.58, "Quality": "VALID_SIM"},
                    {"AxisId": "X", "CommandMm": 100.0, "EncoderMm": 100.0, "Quality": "VALID_SIM"},
                    {"AxisId": "R", "CommandMm": 20.0, "EncoderMm": 20.0, "Quality": "VALID_SIM"},
                    {"AxisId": "Z1", "CommandMm": 550.0, "EncoderMm": 550.0, "Quality": "VALID_SIM"},
                    {"AxisId": "Z2", "CommandMm": 1950.0, "EncoderMm": 1950.0, "Quality": "VALID_SIM"},
                    {"AxisId": "CROWN", "CommandMm": 0.12, "EncoderMm": 0.12, "Quality": "VALID_SIM"},
                    {"AxisId": "X2", "CommandMm": None, "EncoderMm": None, "Quality": "UNMAPPED"},
                    {"AxisId": "R2", "CommandMm": None, "EncoderMm": None, "Quality": "NOT_INSTALLED"},
                    {"AxisId": "SF1", "CommandMm": None, "EncoderMm": None, "Quality": "NOT_INSTALLED"},
                    {"AxisId": "SF2", "CommandMm": None, "EncoderMm": None, "Quality": "NOT_INSTALLED"},
                    {"AxisId": "Y3", "CommandMm": None, "EncoderMm": None, "Quality": "UNMAPPED"},
                    {"AxisId": "Y4", "CommandMm": None, "EncoderMm": None, "Quality": "UNMAPPED"},
                    {"AxisId": "AUX1", "CommandMm": None, "EncoderMm": None, "Quality": "UNMAPPED"},
                    {"AxisId": "AUX2", "CommandMm": None, "EncoderMm": None, "Quality": "UNMAPPED"},
                    {"AxisId": "AUX3", "CommandMm": None, "EncoderMm": None, "Quality": "UNMAPPED"},
                ],
            }
            with client.websocket_connect(f"/ws/telemetry?machine_id={mid}") as ws_tel:
                ws_tel.send_json(pascal_16slot)
                tel_ack = ws_tel.receive_json()
                assert tel_ack["type"] == "sim_state"
                assert tel_ack["pressbrake_state"]["motion_source_mode"] == "LIVE_TWIN_RO"
                assert tel_ack["pressbrake_state"]["sub_phase"] == "BendingPress"
                assert tel_ack["workpiece_deform"]["hinge_angles_deg"][0] < 100.0

                # Broadcast arrives on /ws/sim (JSON + 0x01 binary E22 mesh)
                b_frame = None
                b_mesh = None
                for _ in range(10):
                    msg = ws_sim.receive()
                    if msg.get("text"):
                        parsed = json.loads(msg["text"])
                        if parsed.get("pressbrake_state", {}).get("sequence") == 55:
                            b_frame = parsed
                    elif msg.get("bytes") and b_frame is not None:
                        b_mesh = msg["bytes"]
                    if b_frame is not None and b_mesh is not None:
                        break
                assert b_frame is not None
                assert b_frame["pressbrake_state"]["sequence"] == 55
                assert b_mesh is not None
                _assert_valid_binary_mesh(b_mesh, label="E22_ws_telemetry_broadcast")


# ---------------------------------------------------------------------------
# 5. Variants (3 / 8 / 12 Axis) + .msim Roundtrip & Blocking Non-Pressbrake .msim
# ---------------------------------------------------------------------------


def test_variants_3_8_12_axis_and_msim_roundtrip_and_block_grinder_package(tmp_path: Path) -> None:
    tmp_machines = tmp_path / "machines"
    shutil.copytree(PRESSBRAKE_DIR, tmp_machines / "electric_servo_pressbrake_7axis")
    app = create_pressbrake_sidecar_app(machines_dir=tmp_machines)

    with TestClient(app) as client:
        for preset, expected_len, expected_link in (
            ("3axis", 1250.0, "E06_C_servo_gearbox"),
            ("8axis", 3200.0, "E18_bg_x2_carriage"),
            ("12axis", 4000.0, "E27_sf1_arm"),
        ):
            vid = f"pb_test_{preset}"
            r_gen = client.post(
                "/api/pressbrake/variants/generate",
                json={
                    "machine_id": vid,
                    "preset": preset,
                    "throat_depth_mm": 410.0,
                    "persist": False,
                },
            )
            assert r_gen.status_code == 200, r_gen.text

            r_sb = client.get(f"/api/pressbrake/machines/{vid}/scene-bundle")
            assert r_sb.status_code == 200, r_sb.text
            sb = r_sb.json()
            assert sb["envelope"]["bendingLengthMm"] == pytest.approx(expected_len)
            assert sb["envelope"]["throatDepthMm"] == pytest.approx(410.0)
            link_ids = {lk["linkId"] for lk in sb["links"]}
            assert expected_link in link_ids
            assert "E22_sheet_metal" in link_ids

            r_bin = client.get(f"/api/pressbrake/machines/{vid}/links/{expected_link}/mesh.bin")
            assert r_bin.status_code == 200
            _assert_valid_binary_mesh(r_bin.content, label=f"{vid}:{expected_link}")

        # .msim export -> import roundtrip on sidecar
        r_exp = client.get("/api/machines/electric_servo_pressbrake_7axis/package/export")
        assert r_exp.status_code == 200
        assert len(r_exp.content) > 100

        r_imp = client.post(
            "/api/machines/package/import",
            params={"machine_id_override": "pb_imported_clone", "persist": "false"},
            content=r_exp.content,
            headers={"content-type": "application/octet-stream"},
        )
        assert r_imp.status_code == 200, r_imp.text
        assert r_imp.json()["machine_id"] == "pb_imported_clone"
        r_imp_sb = client.get("/api/pressbrake/machines/pb_imported_clone/scene-bundle")
        assert r_imp_sb.status_code == 200

        # Non-pressbrake (grinder) .msim MUST be rejected BEFORE writing anything to disk!
        grinder_manifest = MachineManifest.load_file(GRINDER_DIR / "machine.json")
        grinder_msim = export_msim_archive(grinder_manifest, GRINDER_DIR)
        r_block = client.post(
            "/api/machines/package/import",
            params={"machine_id_override": "sneaky_grinder", "persist": "true"},
            content=grinder_msim,
            headers={"content-type": "application/octet-stream"},
        )
        assert r_block.status_code == 400
        assert "NON_PRESSBRAKE_PACKAGE_FORBIDDEN" in r_block.text
        assert not (tmp_machines / "sneaky_grinder").exists()


# ---------------------------------------------------------------------------
# 6. Hard Loopback Security Middleware (HTTP 403 HARDWARE_TRANSPORT_FORBIDDEN)
# ---------------------------------------------------------------------------


def test_loopback_middleware_enforces_http_403_and_ws_denial() -> None:
    app = create_pressbrake_sidecar_app(machines_dir=MACHINES_DIR)

    # Valid loopback peers & hosts -> 200
    for client_host, host_hdr in (
        ("127.0.0.1", "127.0.0.1:8000"),
        ("127.0.0.2", "127.0.0.1:8000"),
        ("::1", "[::1]:8000"),
        ("127.0.0.1", "localhost:8000"),
        ("testclient", "testserver"),
    ):
        with TestClient(app, client=(client_host, 54321)) as c_ok:
            r_ok = c_ok.get("/api/pressbrake/health", headers={"Host": host_hdr})
            assert r_ok.status_code == 200, (
                f"Expected 200 for peer={client_host}, Host={host_hdr}, got {r_ok.status_code}"
            )

    # Non-loopback peer IP (even with spoofed Host: 127.0.0.1) -> 403 HARDWARE_TRANSPORT_FORBIDDEN
    for bad_peer in ("192.168.1.50", "10.0.0.5", "172.16.0.10", "8.8.8.8", "2001:db8::1"):
        with TestClient(app, client=(bad_peer, 54321)) as c_bad:
            r = c_bad.get("/api/pressbrake/health", headers={"Host": "127.0.0.1:8000"})
            assert r.status_code == 403
            body = r.json()
            assert body["error_code"] == HARDWARE_TRANSPORT_FORBIDDEN_CODE
            assert HARDWARE_TRANSPORT_FORBIDDEN_CODE in body["detail"]

    # Spoofed Host / proxy headers from loopback / testclient -> 403 HARDWARE_TRANSPORT_FORBIDDEN
    with TestClient(app) as c_tc:
        for hdrs in (
            {"Host": "192.168.1.50:8000"},
            {"Host": "evil.example.com"},
            {"Host": "127.0.0.1@evil.com"},
            {"X-Forwarded-For": "192.168.1.99"},
            {"X-Forwarded-For": "127.0.0.1, 10.0.0.1"},
            {"X-Real-IP": "10.0.0.5"},
            {"X-Forwarded-Host": "evil.example.com"},
            {"Forwarded": "for=192.168.1.99;proto=http"},
        ):
            r = c_tc.get("/api/pressbrake/health", headers=hdrs)
            assert r.status_code == 403, f"Expected 403 for headers={hdrs}, got {r.status_code}"
            assert r.json()["error_code"] == HARDWARE_TRANSPORT_FORBIDDEN_CODE

    # Real loopback socket cannot spoof TestClient's `Host: testserver`
    with TestClient(app, client=("127.0.0.1", 54321)) as c_real:
        r_spoof = c_real.get("/api/pressbrake/health", headers={"Host": "testserver"})
        assert r_spoof.status_code == 403
        assert r_spoof.json()["error_code"] == HARDWARE_TRANSPORT_FORBIDDEN_CODE

    # Non-loopback WebSocket upgrade must be rejected before accept
    with TestClient(app, client=("192.168.1.50", 54321)) as c_ws_bad:
        with pytest.raises(WebSocketDisconnect):
            with c_ws_bad.websocket_connect("/ws/sim"):
                pass

    # HIL Modbus connect to non-loopback host -> HTTP 403
    with TestClient(app) as c_ok:
        r_hil = c_ok.post(
            "/api/pressbrake/hil/connect",
            json={"machine_id": "electric_servo_pressbrake_7axis", "host": "192.168.1.100", "port": 502},
        )
        assert r_hil.status_code == 403
