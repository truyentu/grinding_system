"""TDD integration & v1.1 contract parity tests for FastAPI REST + 60 Hz WS /ws/sim (M2)."""

from __future__ import annotations

import json
import math
import struct
from pathlib import Path
from typing import Any

import pytest
from fastapi.testclient import TestClient

from machine_sim.plugins.base_plugin import (
    WORKPIECE_MESH_FRAME_TYPE,
    decode_workpiece_mesh_binary,
)
from machine_sim.server.app import create_app

STUDIO_ROOT = Path(__file__).resolve().parents[2]
WIRE_SCHEMA_PATH = STUDIO_ROOT / "docs" / "contracts" / "wire-protocol.v1.1.schema.json"
WIRE_SCHEMA: dict[str, Any] = json.loads(WIRE_SCHEMA_PATH.read_text(encoding="utf-8"))

SIM_FRAME_SCHEMA = WIRE_SCHEMA["$defs"]["SimStateFrame"]
COLLISION_EVENT_SCHEMA = WIRE_SCHEMA["$defs"]["CollisionEventDto"]
COLLISION_LEVELS = set(WIRE_SCHEMA["$defs"]["CollisionLevel"]["enum"])
WORLD_UP_VALUES = set(SIM_FRAME_SCHEMA["properties"]["world_up"]["enum"])
REQUIRED_SIM_FRAME_FIELDS = set(SIM_FRAME_SCHEMA["required"])
REQUIRED_EVENT_FIELDS = set(COLLISION_EVENT_SCHEMA["required"])
REQUIRED_CLEARANCE_FIELDS = set(
    SIM_FRAME_SCHEMA["properties"]["clearances"]["items"]["required"]
)


def assert_valid_sim_state_frame(frame: dict[str, Any]) -> None:
    """Strictly validate a SimStateFrame payload against wire-protocol.v1.1.schema.json."""
    missing = REQUIRED_SIM_FRAME_FIELDS - set(frame.keys())
    assert not missing, f"SimStateFrame missing required schema fields: {sorted(missing)}"

    assert frame["schema_version"] == SIM_FRAME_SCHEMA["properties"]["schema_version"]["const"]
    assert frame["type"] == SIM_FRAME_SCHEMA["properties"]["type"]["const"]
    assert isinstance(frame["machine_id"], str) and len(frame["machine_id"]) > 0
    assert frame["world_up"] in WORLD_UP_VALUES
    assert isinstance(frame["label"], str)
    assert isinstance(frame["axes"], dict)
    for axis_name, val in frame["axes"].items():
        assert isinstance(axis_name, str)
        assert isinstance(val, (int, float)) and math.isfinite(val)

    assert isinstance(frame["spindle_on"], bool)
    assert isinstance(frame["has_fatal_crash"], bool)
    assert isinstance(frame["total_frames"], int) and frame["total_frames"] >= 0
    assert isinstance(frame["frame_index"], int) and frame["frame_index"] >= 0

    # Events parity
    assert isinstance(frame["events"], list)
    for ev in frame["events"]:
        ev_missing = REQUIRED_EVENT_FIELDS - set(ev.keys())
        assert not ev_missing, f"CollisionEventDto missing required fields: {sorted(ev_missing)}"
        assert ev["level"] in COLLISION_LEVELS
        assert isinstance(ev["severity"], str) and ev["severity"] in COLLISION_LEVELS
        assert isinstance(ev["overlap_volume_mm3"], (int, float))
        assert isinstance(ev["message"], str)
        assert isinstance(ev["point"], list) and len(ev["point"]) == 3
        assert all(isinstance(v, (int, float)) and math.isfinite(v) for v in ev["point"])

    # Clearances parity
    assert isinstance(frame["clearances"], list)
    for clr in frame["clearances"]:
        clr_missing = REQUIRED_CLEARANCE_FIELDS - set(clr.keys())
        assert not clr_missing, f"Clearance missing required fields: {sorted(clr_missing)}"
        assert isinstance(clr["distance_mm"], (int, float)) and clr["distance_mm"] >= 0.0
        assert isinstance(clr["point_a"], list) and len(clr["point_a"]) == 3
        assert isinstance(clr["point_b"], list) and len(clr["point_b"]) == 3

    # Probe latch parity
    latch = frame["probe_latch"]
    if latch is not None:
        assert isinstance(latch, dict)
        for key in (
            "sensor_id",
            "plc_input",
            "latched_axes",
            "overtravel_mm",
            "overtravel_exceeded",
            "fault_code",
        ):
            assert key in latch, f"probe_latch missing field '{key}'"
        assert isinstance(latch["sensor_id"], str)
        assert isinstance(latch["plc_input"], str)
        assert isinstance(latch["latched_axes"], dict)
        assert isinstance(latch["overtravel_mm"], (int, float))
        assert isinstance(latch["overtravel_exceeded"], bool)
        assert latch["fault_code"] is None or isinstance(latch["fault_code"], str)

    # Link matrices parity (column-major 16 floats with rigid homogeneous bottom row)
    assert isinstance(frame["link_matrices"], dict) and len(frame["link_matrices"]) > 0
    for body_id, mat in frame["link_matrices"].items():
        assert isinstance(body_id, str)
        assert isinstance(mat, list) and len(mat) == 16
        assert all(isinstance(v, (int, float)) and math.isfinite(v) for v in mat)
        # Column-major bottom row lives at indices 3, 7, 11, 15
        assert abs(mat[3]) < 1e-9
        assert abs(mat[7]) < 1e-9
        assert abs(mat[11]) < 1e-9
        assert abs(mat[15] - 1.0) < 1e-9

    if "link_scales" in frame:
        assert isinstance(frame["link_scales"], dict)
        for body_id, scale in frame["link_scales"].items():
            assert isinstance(body_id, str)
            assert isinstance(scale, list) and len(scale) == 3
            assert all(isinstance(v, (int, float)) and math.isfinite(v) for v in scale)

    if "stock_removed_volume_mm3" in frame:
        assert isinstance(frame["stock_removed_volume_mm3"], (int, float))
        assert frame["stock_removed_volume_mm3"] >= 0.0
    if "stock_mesh_version" in frame:
        assert isinstance(frame["stock_mesh_version"], int)
        assert frame["stock_mesh_version"] >= 0


def _recv_ws_json(ws: Any, binary_frames: list[bytes] | None = None) -> dict[str, Any]:
    """Receive next JSON frame from /ws/sim while validating any interleaved 0x01 binary frames."""
    for _ in range(32):
        raw = ws.receive()
        if "bytes" in raw and raw["bytes"] is not None:
            payload = bytes(raw["bytes"])
            assert len(payload) >= 12
            assert payload[0] == WORKPIECE_MESH_FRAME_TYPE
            decode_workpiece_mesh_binary(payload)
            if binary_frames is not None:
                binary_frames.append(payload)
            continue
        if "text" in raw and raw["text"] is not None:
            return json.loads(raw["text"])
    raise AssertionError("Timed out waiting for JSON WebSocket frame on /ws/sim")


def test_rest_machines_manifest_glb_streaming_and_traversal_protection() -> None:
    app = create_app()
    client = TestClient(app)

    # 1. GET /api/machines (primary default machine mr_ae20_4axis_grinder first, then alphabetical)
    r_list = client.get("/api/machines")
    assert r_list.status_code == 200
    machines = r_list.json()
    assert machines[0]["machine_id"] == "mr_ae20_4axis_grinder"
    by_id = {m["machine_id"]: m for m in machines}
    assert "mr_ae20_4axis_grinder" in by_id
    assert "custom_5axis_xyzbc_grinder" in by_id

    for mid in ("mr_ae20_4axis_grinder", "custom_5axis_xyzbc_grinder"):
        summary = by_id[mid]
        assert set(summary.keys()) == {
            "machine_id",
            "display_name",
            "world_up",
            "machine_category",
            "axes",
        }
        assert summary["world_up"] == "+Z"
        assert summary["machine_category"] == "grinder"
    assert set(by_id["mr_ae20_4axis_grinder"]["axes"]) == {"X", "Y", "Z", "C"}
    assert set(by_id["custom_5axis_xyzbc_grinder"]["axes"]) == {"X", "Y", "Z", "B", "C"}

    # 2. GET /api/machines/{machine_id}
    r_4ax = client.get("/api/machines/mr_ae20_4axis_grinder")
    assert r_4ax.status_code == 200
    d_4ax = r_4ax.json()
    assert d_4ax["schema_version"] == "1.1"
    assert d_4ax["has_workpiece"] is True
    assert d_4ax["default_cycle_summary"] is not None
    assert isinstance(d_4ax["default_cycle_summary"]["cycle_name"], str)
    assert d_4ax["default_cycle_summary"]["total_frames"] == 152

    r_5ax = client.get("/api/machines/custom_5axis_xyzbc_grinder")
    assert r_5ax.status_code == 200
    d_5ax = r_5ax.json()
    assert d_5ax["schema_version"] == "1.1"
    assert d_5ax["has_workpiece"] is True
    assert d_5ax["default_cycle_summary"] is not None
    assert d_5ax["default_cycle_summary"]["total_frames"] == 100

    # Ephemeral blank machine without sample_cycle.json still reports default_cycle_summary == None
    r_blank = client.post(
        "/api/machines/create",
        json={"machine_id": "ephemeral_no_cycle_check", "persist": False},
    )
    assert r_blank.status_code == 200
    assert r_blank.json()["manifest"]["default_cycle_summary"] is None

    # 3. Unknown ID -> 404; path traversal -> rejected (400 or 404)
    assert client.get("/api/machines/nonexistent_machine").status_code == 404
    assert client.get("/api/machines/..%2Fdocs").status_code in (400, 404)
    assert client.get("/api/machines/..%5Cdocs").status_code in (400, 404)

    # 4. GET /api/machines/{id}/meshes/{body_id}.glb (links + WORKPIECE_STOCK + caching)
    for body_id in ("base", "splash_hood", "grinding_wheel", "tool_setter", "WORKPIECE_STOCK"):
        r_glb = client.get(f"/api/machines/mr_ae20_4axis_grinder/meshes/{body_id}.glb")
        assert r_glb.status_code == 200
        assert r_glb.headers["content-type"] == "model/gltf-binary"
        assert r_glb.content[:4] == b"glTF"

    # Cached fetch returns identical bytes
    r_glb_cached = client.get("/api/machines/mr_ae20_4axis_grinder/meshes/grinding_wheel.glb")
    assert r_glb_cached.status_code == 200
    assert r_glb_cached.content[:4] == b"glTF"

    # 5-axis B-rotary table mesh + WORKPIECE_STOCK
    r_b_glb = client.get("/api/machines/custom_5axis_xyzbc_grinder/meshes/b_rotary_table.glb")
    assert r_b_glb.status_code == 200
    assert r_b_glb.content[:4] == b"glTF"

    assert (
        client.get("/api/machines/mr_ae20_4axis_grinder/meshes/missing_body.glb").status_code
        == 404
    )
    assert (
        client.get("/api/machines/mr_ae20_4axis_grinder/meshes/..%2Fmachine.glb").status_code
        in (400, 404)
    )


def test_websocket_sim_contract_parity_jog_step_probe_home_play_pause_and_switch() -> None:
    app = create_app()
    client = TestClient(app)

    with client.websocket_connect("/ws/sim") as ws:
        # Initial snapshot
        init_frame = ws.receive_json()
        assert_valid_sim_state_frame(init_frame)
        assert init_frame["machine_id"] == "mr_ae20_4axis_grinder"
        assert init_frame["world_up"] == "+Z"
        assert init_frame["has_fatal_crash"] is False
        assert init_frame["probe_latch"] is None
        assert init_frame["total_frames"] == 152
        assert init_frame["frame_index"] == 0
        assert "grinding_wheel" in init_frame["link_matrices"]
        assert "splash_hood" in init_frame["link_matrices"]
        assert "WORKPIECE_STOCK" in init_frame["link_matrices"]

        # Jog command
        ws.send_json(
            {
                "cmd": "jog",
                "axes": {"X": -95.0, "Y": 10.0, "Z": 30.0, "C": 45.0},
                "spindle_on": True,
                "is_rapid": False,
            }
        )
        jog_frame = ws.receive_json()
        assert_valid_sim_state_frame(jog_frame)
        assert jog_frame["axes"]["X"] == -95.0
        assert jog_frame["axes"]["C"] == 45.0
        assert jog_frame["spindle_on"] is True
        assert jog_frame["link_matrices"]["WORKPIECE_STOCK"] != init_frame["link_matrices"]["WORKPIECE_STOCK"]

        # Home command resets axes and cursor
        ws.send_json({"cmd": "home"})
        home_frame = ws.receive_json()
        assert_valid_sim_state_frame(home_frame)
        assert home_frame["axes"]["X"] == -120.0
        assert home_frame["axes"]["C"] == 0.0
        assert home_frame["spindle_on"] is False
        assert home_frame["frame_index"] == 0
        assert home_frame["probe_latch"] is None

        # Step sequentially through probe segment (frames 25..49) until LTC0 triggers
        latched_frame = None
        for idx in range(24, 50):
            ws.send_json({"cmd": "step_frame", "frame_index": idx})
            f = ws.receive_json()
            assert_valid_sim_state_frame(f)
            assert f["has_fatal_crash"] is False
            if f["probe_latch"] is not None and latched_frame is None:
                latched_frame = f
                break
        assert latched_frame is not None, "Expected LTC0_TOOL_SETTER probe_latch during Waypoint 3"
        assert latched_frame["probe_latch"]["sensor_id"] == "LTC0_TOOL_SETTER"
        assert latched_frame["probe_latch"]["plc_input"] == "IN20"
        assert latched_frame["probe_latch"]["overtravel_exceeded"] is False
        assert latched_frame["probe_latch"]["fault_code"] is None

        # Step to Flute 1 grinding pass final frame (index 96) -> PROCESS contact, zero crash
        grind_bins: list[bytes] = []
        ws.send_json({"cmd": "step_frame", "frame_index": 96})
        grind_frame = _recv_ws_json(ws, grind_bins)
        assert_valid_sim_state_frame(grind_frame)
        assert grind_frame["has_fatal_crash"] is False
        assert any(ev["level"] == "PROCESS" for ev in grind_frame["events"])

        # Play + Pause (~60 Hz async streaming)
        ws.send_json({"cmd": "home"})
        _ = _recv_ws_json(ws, grind_bins)
        ws.send_json({"cmd": "play"})
        streamed = [_recv_ws_json(ws, grind_bins) for _ in range(4)]
        ws.send_json({"cmd": "pause"})
        # Drain until we receive the Paused confirmation frame (some queued play frames may arrive first)
        paused_frame = None
        for _ in range(15):
            msg = _recv_ws_json(ws, grind_bins)
            assert_valid_sim_state_frame(msg)
            if msg["label"] == "Paused":
                paused_frame = msg
                break
        assert paused_frame is not None
        for f in streamed:
            assert_valid_sim_state_frame(f)
        assert streamed[-1]["frame_index"] > streamed[0]["frame_index"]

        # Switch machine to 5-axis custom_5axis_xyzbc_grinder
        ws.send_json({"cmd": "select_machine", "machine_id": "custom_5axis_xyzbc_grinder"})
        m5_frame = _recv_ws_json(ws, grind_bins)
        assert_valid_sim_state_frame(m5_frame)
        assert m5_frame["machine_id"] == "custom_5axis_xyzbc_grinder"
        assert "B" in m5_frame["axes"]
        assert "b_rotary_table" in m5_frame["link_matrices"]
        assert m5_frame["total_frames"] == 100

        ws.send_json({"cmd": "jog", "axes": {"B": 35.0, "C": 20.0}})
        m5_jog = ws.receive_json()
        assert_valid_sim_state_frame(m5_jog)
        assert m5_jog["axes"]["B"] == 35.0
        assert m5_jog["link_matrices"]["WORKPIECE_STOCK"] != m5_frame["link_matrices"]["WORKPIECE_STOCK"]


def test_visibility_hidden_still_reports_critical_crash_safety_invariant() -> None:
    """Non-Negotiable Safety Invariant: set_visibility_state(HIDDEN) NEVER skips collisions."""
    app = create_app()
    client = TestClient(app)

    with client.websocket_connect("/ws/sim") as ws:
        init_frame = ws.receive_json()
        assert_valid_sim_state_frame(init_frame)

        # Hide shell/frame display mode
        ws.send_json(
            {
                "cmd": "set_visibility_state",
                "frameDisplayMode": "HIDDEN",
                "shell_visibility": "HIDDEN",
            }
        )
        vis_frame = ws.receive_json()
        assert_valid_sim_state_frame(vis_frame)
        assert vis_frame["has_fatal_crash"] is False

        # Crash 1: x_saddle into z_column (SHELL_FRAME) while frameDisplayMode == HIDDEN!
        ws.send_json({"cmd": "jog", "axes": {"X": 80.0, "Y": 0.0, "Z": 60.0, "C": 0.0}})
        crash_frame_1 = ws.receive_json()
        assert_valid_sim_state_frame(crash_frame_1)
        assert crash_frame_1["has_fatal_crash"] is True
        assert any(
            ev["level"] == "CRITICAL" and {ev["a"], ev["b"]} == {"x_saddle", "z_column"}
            for ev in crash_frame_1["events"]
        )

        # Crash 2: grinding_wheel into WORKPIECE_STOCK with spindle_on=False while HIDDEN!
        ws.send_json(
            {
                "cmd": "jog",
                "axes": {"X": -75.0, "Y": 0.0, "Z": 0.0, "C": 0.0},
                "spindle_on": False,
                "is_rapid": False,
            }
        )
        crash_frame_2 = ws.receive_json()
        assert_valid_sim_state_frame(crash_frame_2)
        assert crash_frame_2["has_fatal_crash"] is True
        assert any(
            ev["level"] == "CRITICAL"
            and {ev["a"], ev["b"]} == {"grinding_wheel", "WORKPIECE_STOCK"}
            for ev in crash_frame_2["events"]
        )


def test_websocket_play_stops_on_fatal_crash_and_rejects_bad_machine_select(tmp_path: Path) -> None:
    """Verify async `play` halts on first CRITICAL crash and rejects bad `select_machine` IDs."""
    src_dir = STUDIO_ROOT / "machines" / "mr_ae20_4axis_grinder"
    dst_dir = tmp_path / "mr_ae20_crash_test"
    dst_dir.mkdir(parents=True, exist_ok=True)

    manifest_data = json.loads((src_dir / "machine.json").read_text(encoding="utf-8"))
    manifest_data["machine_id"] = "mr_ae20_crash_test"
    (dst_dir / "machine.json").write_text(json.dumps(manifest_data), encoding="utf-8")

    # Short 2-waypoint cycle that crashes into workpiece with spindle_on=False
    crash_cycle = {
        "cycle_name": "Spindle-Off Crash Test",
        "workpiece": {"diameter_mm": 12.0, "length_mm": 75.0, "stickout_mm": 35.0},
        "waypoints": [
            {
                "label": "1. Approach Safe",
                "axes": {"X": -82.0, "Y": 0.0, "Z": 0.0, "C": 0.0},
                "spindle_on": False,
                "is_rapid": False,
                "arm_probe": False,
                "steps": 4,
            },
            {
                "label": "2. Crash Spindle Off",
                "axes": {"X": -74.0, "Y": 0.0, "Z": 0.0, "C": 0.0},
                "spindle_on": False,
                "is_rapid": False,
                "arm_probe": False,
                "steps": 12,
            },
        ],
    }
    (dst_dir / "sample_cycle.json").write_text(json.dumps(crash_cycle), encoding="utf-8")

    app = create_app(machines_dir=tmp_path)
    client = TestClient(app)

    assert client.get("/api/machines/nonexistent_id/meshes/base.glb").status_code == 404

    with client.websocket_connect("/ws/sim") as ws:
        init_frame = ws.receive_json()
        assert_valid_sim_state_frame(init_frame)
        assert init_frame["total_frames"] == 16

        # Path traversal via WS select_machine returns error without dropping socket
        ws.send_json({"cmd": "select_machine", "machine_id": "../docs"})
        err_msg = ws.receive_json()
        assert err_msg["type"] == "error"

        # Async play halts strictly on first CRITICAL crash before frame 15
        ws.send_json({"cmd": "play", "fps": 120.0})
        crash_frame = None
        received_frames = []
        for _ in range(16):
            frame = ws.receive_json()
            assert_valid_sim_state_frame(frame)
            received_frames.append(frame)
            if frame["has_fatal_crash"]:
                crash_frame = frame
                break

        assert crash_frame is not None
        assert crash_frame["frame_index"] < 15
        assert any(
            ev["level"] == "CRITICAL"
            and {ev["a"], ev["b"]} == {"grinding_wheel", "WORKPIECE_STOCK"}
            for ev in crash_frame["events"]
        )
        # Socket remains responsive after auto-stop on crash
        ws.send_json({"cmd": "home"})
        homed = ws.receive_json()
        assert_valid_sim_state_frame(homed)
        assert homed["has_fatal_crash"] is False


def test_m3_binary_mesh_stream_metrology_ws_reset_stock_and_rest_slice() -> None:
    """Verify M3 incremental 0x01 binary mesh stream, WS inspect_metrology / reset_stock,
    and REST POST /api/machines/{machine_id}/metrology/slice.
    """
    app = create_app()
    client = TestClient(app)

    # 1. REST POST /api/machines/{id}/metrology/slice (unground blank vs full default cycle)
    r_blank = client.post(
        "/api/machines/mr_ae20_4axis_grinder/metrology/slice",
        json={
            "radius_mm": 4.5,
            "flute_angle_deg": 0.0,
            "min_land_width_mm": 0.3,
            "run_default_cycle": False,
        },
    )
    assert r_blank.status_code == 200
    blank_body = r_blank.json()
    assert blank_body["machine_id"] == "mr_ae20_4axis_grinder"
    blank_rep = blank_body["report"]
    assert blank_rep["removed_volume_mm3"] == pytest.approx(0.0, abs=1e-6)
    assert blank_rep["remaining_volume_mm3"] > 1000.0
    assert blank_rep["primary_clearance_deg"] == pytest.approx(0.0, abs=0.1)
    assert blank_rep["undercut_detected"] is True
    assert len(blank_rep["profile_2d"]) >= 2

    r_cut = client.post(
        "/api/machines/mr_ae20_4axis_grinder/metrology/slice",
        json={
            "radius_mm": 4.5,
            "flute_angle_deg": 0.0,
            "min_land_width_mm": 0.3,
            "run_default_cycle": True,
        },
    )
    assert r_cut.status_code == 200
    cut_body = r_cut.json()
    assert cut_body["machine_id"] == "mr_ae20_4axis_grinder"
    cut_rep = cut_body["report"]
    assert cut_rep["removed_volume_mm3"] > 1.0
    assert cut_rep["remaining_volume_mm3"] < blank_rep["remaining_volume_mm3"]
    assert set(cut_rep["slice_plane"].keys()) == {"origin", "normal", "u_axis", "v_axis"}
    assert len(cut_rep["profile_2d"]) >= 2
    assert len(cut_rep["facets"]) >= 1

    assert (
        client.post("/api/machines/nonexistent_machine/metrology/slice", json={}).status_code
        == 404
    )

    # 2. WebSocket /ws/sim: binary 0x01 mesh stream + inspect_metrology + reset_stock
    with client.websocket_connect("/ws/sim") as ws:
        init_frame = _recv_ws_json(ws)
        assert_valid_sim_state_frame(init_frame)
        assert init_frame["stock_removed_volume_mm3"] == pytest.approx(0.0, abs=1e-6)
        assert init_frame["stock_mesh_version"] == 0

        # Step through Flute 1 grinding pass (frames 84..96) -> must emit 0x01 binary mesh frames
        binary_frames: list[bytes] = []
        last_frame: dict[str, Any] = init_frame
        for idx in range(84, 97):
            ws.send_json({"cmd": "step_frame", "frame_index": idx})
            last_frame = _recv_ws_json(ws, binary_frames)
            assert_valid_sim_state_frame(last_frame)

        # Drain the trailing binary frame from the final step_frame(96) via inspect_metrology
        ws.send_json(
            {
                "cmd": "inspect_metrology",
                "query": {
                    "radius_mm": 4.5,
                    "flute_angle_deg": 0.0,
                    "min_land_width_mm": 0.3,
                    "plane_origin": None,
                    "plane_normal": None,
                },
            }
        )
        metro_msg = _recv_ws_json(ws, binary_frames)
        assert metro_msg["type"] == "metrology_report"
        assert metro_msg["machine_id"] == "mr_ae20_4axis_grinder"
        rep = metro_msg["report"]
        assert rep["removed_volume_mm3"] > 0.5
        assert rep["remaining_volume_mm3"] > 0.0
        assert isinstance(rep["undercut_detected"], bool)
        assert isinstance(rep["undercut_reasons"], list)
        assert len(rep["profile_2d"]) >= 2
        assert len(rep["facets"]) >= 1

        # Verify at least one genuine binary 0x01 frame arrived with exact locked 12-byte layout
        assert len(binary_frames) >= 1
        assert last_frame["stock_removed_volume_mm3"] > 0.5
        assert last_frame["stock_mesh_version"] >= 1
        sample_bin = binary_frames[-1]
        magic, v_count, i_count = struct.unpack("<B3xII", sample_bin[:12])
        assert magic == 0x01
        assert v_count > 0 and i_count > 0 and i_count % 3 == 0
        assert len(sample_bin) == 12 + v_count * 24 + i_count * 4
        decoded = decode_workpiece_mesh_binary(sample_bin)
        assert decoded.vertices.shape == (v_count, 3)
        assert decoded.normals.shape == (v_count, 3)
        assert decoded.indices.shape == (i_count,)

        # 3. WS reset_stock -> restores blank, emits SimStateFrame + fresh 0x01 binary frame
        reset_bins: list[bytes] = []
        ws.send_json({"cmd": "reset_stock"})
        reset_frame = _recv_ws_json(ws, reset_bins)
        assert_valid_sim_state_frame(reset_frame)
        assert reset_frame["stock_removed_volume_mm3"] == pytest.approx(0.0, abs=1e-6)
        assert reset_frame["stock_mesh_version"] == 0

        # Confirm the binary 0x01 fresh stock frame arrived right after reset_stock
        ws.send_json(
            {
                "cmd": "inspect_metrology",
                "query": {"radius_mm": 4.5, "flute_angle_deg": 0.0},
            }
        )
        post_reset_metro = _recv_ws_json(ws, reset_bins)
        assert post_reset_metro["type"] == "metrology_report"
        assert post_reset_metro["report"]["removed_volume_mm3"] == pytest.approx(0.0, abs=1e-6)
        assert len(reset_bins) >= 1
        fresh_mesh = decode_workpiece_mesh_binary(reset_bins[-1])
        assert fresh_mesh.vertices.shape[0] > 0
        assert fresh_mesh.indices.shape[0] > 0

        # 4. WS play through Flute 1 grinding pass -> throttled 0x01 binary frames + pause flush
        play_bins: list[bytes] = []
        ws.send_json({"cmd": "step_frame", "frame_index": 82})
        _ = _recv_ws_json(ws, play_bins)
        ws.send_json({"cmd": "play", "fps": 120.0})
        last_play_frame = None
        for _ in range(30):
            f = _recv_ws_json(ws, play_bins)
            assert_valid_sim_state_frame(f)
            last_play_frame = f
            if f["frame_index"] >= 96:
                break
        ws.send_json({"cmd": "pause"})
        paused = None
        for _ in range(20):
            f = _recv_ws_json(ws, play_bins)
            assert_valid_sim_state_frame(f)
            if f["label"] == "Paused":
                paused = f
                break
        assert paused is not None
        assert last_play_frame is not None and last_play_frame["frame_index"] >= 96
        # Drain any mesh flushed right after pause via inspect_metrology
        ws.send_json({"cmd": "inspect_metrology", "query": {"radius_mm": 4.5, "flute_angle_deg": 0.0}})
        after_play_metro = _recv_ws_json(ws, play_bins)
        assert after_play_metro["type"] == "metrology_report"
        assert after_play_metro["report"]["removed_volume_mm3"] > 0.5
        assert len(play_bins) >= 1


def test_m4_builder_manifest_put_urdf_export_import_and_ws_update_joint_origin(
    tmp_path: Path,
) -> None:
    """Verify M4 Visual Machine Builder REST + URDF + WS update_joint_origin contracts."""
    import shutil
    import time as _time
    import xml.etree.ElementTree as ET

    # Copy mr_ae20 into isolated tmp_path so persist=True tests never touch real machines/
    src_dir = STUDIO_ROOT / "machines" / "mr_ae20_4axis_grinder"
    dst_dir = tmp_path / "mr_ae20_4axis_grinder"
    shutil.copytree(src_dir, dst_dir)

    app = create_app(machines_dir=tmp_path)
    client = TestClient(app)

    # 1. GET /api/machines/{id}/urdf -> valid application/xml with meters & radians
    r_urdf = client.get("/api/machines/mr_ae20_4axis_grinder/urdf")
    assert r_urdf.status_code == 200
    assert "xml" in r_urdf.headers["content-type"]
    urdf_xml = r_urdf.text
    root = ET.fromstring(urdf_xml)
    assert root.tag == "robot"
    assert root.attrib["name"] == "mr_ae20_4axis_grinder"
    assert client.get("/api/machines/nonexistent_id/urdf").status_code == 404

    # 2. POST /api/machines/import-urdf (in-memory persist=False) -> registered & servable
    r_imp = client.post(
        "/api/machines/import-urdf",
        json={
            "urdf_xml": urdf_xml,
            "machine_id": "imported_mr_ae20_mem",
            "persist": False,
        },
    )
    assert r_imp.status_code == 200
    imp_body = r_imp.json()
    assert imp_body["machine_id"] == "imported_mr_ae20_mem"
    assert imp_body["persisted"] is False
    assert imp_body["manifest"]["machine_id"] == "imported_mr_ae20_mem"
    assert imp_body["manifest"]["has_workpiece"] is True
    assert not (tmp_path / "imported_mr_ae20_mem").exists()

    # In-memory imported machine is immediately listed, queryable, and streams .glb meshes
    listed_ids = {m["machine_id"] for m in client.get("/api/machines").json()}
    assert "imported_mr_ae20_mem" in listed_ids
    r_imp_glb = client.get("/api/machines/imported_mr_ae20_mem/meshes/grinding_wheel.glb")
    assert r_imp_glb.status_code == 200
    assert r_imp_glb.content[:4] == b"glTF"

    # Malformed URDF & unsafe machine_id rejected with 400
    assert (
        client.post(
            "/api/machines/import-urdf",
            json={"urdf_xml": "<robot><broken>", "persist": False},
        ).status_code
        == 400
    )
    assert (
        client.post(
            "/api/machines/import-urdf",
            json={"urdf_xml": urdf_xml, "machine_id": "../escape", "persist": False},
        ).status_code
        == 400
    )

    # 3. PUT /api/machines/{id}/manifest (persist=False then persist=True in tmp_path)
    orig_manifest = client.get("/api/machines/mr_ae20_4axis_grinder").json()
    updated_manifest = {
        k: v
        for k, v in orig_manifest.items()
        if k not in ("has_workpiece", "default_cycle_summary")
    }
    for j in updated_manifest["joints"]:
        if j["id"] == "J_Workhead_Mount":
            j["origin_xyz"] = [5.0, -3.0, 95.0]
            j["origin_rpy"] = [0.0, 85.0, 0.0]

    # Mismatched machine_id rejected with 400
    r_mismatch = client.put(
        "/api/machines/other_machine_id/manifest",
        json={"manifest": updated_manifest, "persist": False},
    )
    assert r_mismatch.status_code == 400

    # Valid PUT with persist=False refreshes memory without writing disk
    r_put_mem = client.put(
        "/api/machines/mr_ae20_4axis_grinder/manifest",
        json={"manifest": updated_manifest, "persist": False},
    )
    assert r_put_mem.status_code == 200
    put_mem_body = r_put_mem.json()
    assert put_mem_body["machine_id"] == "mr_ae20_4axis_grinder"
    assert put_mem_body["persisted"] is False
    assert put_mem_body["manifest"]["has_workpiece"] is True
    wh_mem = next(
        j for j in put_mem_body["manifest"]["joints"] if j["id"] == "J_Workhead_Mount"
    )
    assert wh_mem["origin_xyz"] == [5.0, -3.0, 95.0]
    disk_before = json.loads((dst_dir / "machine.json").read_text(encoding="utf-8"))
    wh_disk_before = next(j for j in disk_before["joints"] if j["id"] == "J_Workhead_Mount")
    assert wh_disk_before["origin_xyz"] == [0.0, 0.0, 82.0]

    # Valid PUT with persist=True writes to tmp_path/mr_ae20_4axis_grinder/machine.json
    r_put_disk = client.put(
        "/api/machines/mr_ae20_4axis_grinder/manifest",
        json={"manifest": updated_manifest, "persist": True},
    )
    assert r_put_disk.status_code == 200
    assert r_put_disk.json()["persisted"] is True
    disk_after = json.loads((dst_dir / "machine.json").read_text(encoding="utf-8"))
    wh_disk_after = next(j for j in disk_after["joints"] if j["id"] == "J_Workhead_Mount")
    assert wh_disk_after["origin_xyz"] == [5.0, -3.0, 95.0]

    # 4. WS /ws/sim additive command `update_joint_origin`
    with client.websocket_connect("/ws/sim") as ws:
        init_frame = _recv_ws_json(ws)
        assert_valid_sim_state_frame(init_frame)
        c_wh_before = init_frame["link_matrices"]["c_workhead"]

        ws.send_json(
            {
                "cmd": "update_joint_origin",
                "joint_id": "J_Workhead_Mount",
                "origin_xyz": [12.0, -4.0, 110.0],
                "origin_rpy": [0.0, 90.0, 0.0],
            }
        )
        upd_frame = _recv_ws_json(ws)
        assert_valid_sim_state_frame(upd_frame)
        assert upd_frame["label"] == "Builder: J_Workhead_Mount"
        assert upd_frame["link_matrices"]["c_workhead"] != c_wh_before
        # Column-major translation delta: +7 in X (12-5), -1 in Y (-4 - -3), +15 in Z (110-95)
        assert upd_frame["link_matrices"]["c_workhead"][12] == pytest.approx(
            c_wh_before[12] + 7.0, abs=1e-6
        )
        assert upd_frame["link_matrices"]["c_workhead"][13] == pytest.approx(
            c_wh_before[13] - 1.0, abs=1e-6
        )
        assert upd_frame["link_matrices"]["c_workhead"][14] == pytest.approx(
            c_wh_before[14] + 15.0, abs=1e-6
        )

        # Invalid joint_id returns structured error without dropping socket
        ws.send_json(
            {
                "cmd": "update_joint_origin",
                "joint_id": "J_NONEXISTENT",
                "origin_xyz": [0.0, 0.0, 0.0],
                "origin_rpy": [0.0, 0.0, 0.0],
            }
        )
        err = _recv_ws_json(ws)
        assert err["type"] == "error"

    assert _time.perf_counter() > 0


def test_m4_smc606_bridge_rest_safety_guard_and_loopback_lifecycle() -> None:
    """Verify /api/bridge/smc606/{status,connect,disconnect} + HTTP 403 safety guard."""
    import time as _time

    from machine_sim.drivers.smc606_bridge import MockSMC606SoftPLC

    app = create_app()
    with TestClient(app) as client:
        # 1. Initial disconnected status matches locked schema
        r0 = client.get("/api/bridge/smc606/status")
        assert r0.status_code == 200
        s0 = r0.json()
        assert s0["connected"] is False
        assert s0["protocol"] == "modbus_tcp"
        assert s0["host"] == "127.0.0.1"
        assert s0["allow_live_hardware"] is False
        assert s0["machine_id"] == "mr_ae20_4axis_grinder"
        assert set(s0["virtual_io"].keys()) == {
            "IN20_Probe",
            "EL_P",
            "EL_N",
            "group_stop_interlock",
        }

        # 2. Safety Guard: non-loopback 192.168.1.3 with allow_live_hardware=False -> HTTP 403!
        r_blocked = client.post(
            "/api/bridge/smc606/connect",
            json={
                "protocol": "modbus_tcp",
                "host": "192.168.1.3",
                "port": 502,
                "hz": 50.0,
                "allow_live_hardware": False,
            },
        )
        assert r_blocked.status_code == 403

        # 3. Live loopback connect -> runs 50 Hz loop -> disconnect cleanly
        with MockSMC606SoftPLC(protocol="modbus_tcp") as plc:
            plc.set_commanded_pose({"X": -120.0, "Y": 0.0, "Z": 60.0, "C": 0.0})
            r_conn = client.post(
                "/api/bridge/smc606/connect",
                json={
                    "protocol": "modbus_tcp",
                    "host": plc.host,
                    "port": plc.port,
                    "hz": 50.0,
                    "allow_live_hardware": False,
                    "machine_id": "mr_ae20_4axis_grinder",
                },
            )
            assert r_conn.status_code == 200
            sc = r_conn.json()
            assert sc["connected"] is True
            assert sc["port"] == plc.port

            _time.sleep(0.12)
            r_mid = client.get("/api/bridge/smc606/status")
            assert r_mid.status_code == 200
            sm = r_mid.json()
            assert sm["connected"] is True
            assert sm["cycle_count"] >= 2
            assert sm["virtual_io"]["group_stop_interlock"] is False

            # Trigger X negative hard limit on SoftPLC -> reflected in REST status!
            plc.set_commanded_pose({"X": -150.0, "Y": 0.0, "Z": 60.0, "C": 0.0})
            _time.sleep(0.08)
            r_lim = client.get("/api/bridge/smc606/status")
            assert r_lim.status_code == 200
            sl = r_lim.json()
            assert sl["virtual_io"]["EL_N"]["X"] is True
            assert sl["virtual_io"]["group_stop_interlock"] is True

            # Disconnect
            r_disc = client.post("/api/bridge/smc606/disconnect")
            assert r_disc.status_code == 200
            sd = r_disc.json()
            assert sd["connected"] is False


def test_m5_pressbrake_rest_program_telemetry_ws_broadcast_and_play_cycle() -> None:
    """Verify M5 Pressbrake REST /program, /telemetry, WS /ws/telemetry -> /ws/sim broadcast,
    0x01 binary E22 mesh stream, and default sample_program.json Play Cycle.
    """
    app = create_app()
    client = TestClient(app)

    # 1. Pressbrake appears in /api/machines with +Y world_up and all 7 axes
    machines = {m["machine_id"]: m for m in client.get("/api/machines").json()}
    assert "electric_servo_pressbrake_7axis" in machines
    pb = machines["electric_servo_pressbrake_7axis"]
    assert pb["world_up"] == "+Y"
    assert pb["machine_category"] == "pressbrake"
    assert set(pb["axes"]) == {"Y1", "Y2", "X", "R", "Z1", "Z2", "CROWN"}

    # 2. GET /api/machines/electric_servo_pressbrake_7axis returns default_cycle_summary & has_workpiece
    r_pb = client.get("/api/machines/electric_servo_pressbrake_7axis")
    assert r_pb.status_code == 200
    pb_manifest = r_pb.json()
    assert pb_manifest["world_up"] == "+Y"
    assert pb_manifest["has_workpiece"] is True
    assert pb_manifest["default_cycle_summary"] is not None
    assert pb_manifest["default_cycle_summary"]["total_frames"] >= 40

    # Key E01..E26 & WORKPIECE_STOCK / E22_sheet_metal .glb meshes stream cleanly
    for body_id in (
        "E01_side_frame_L",
        "E09_upper_ram",
        "E12_aopd_laser_guard",
        "E14_upper_punch",
        "E16_lower_vdie",
        "E20_bg_z1_finger",
        "E24_top_hood",
        "WORKPIECE_STOCK",
        "E22_sheet_metal",
    ):
        r_glb = client.get(f"/api/machines/electric_servo_pressbrake_7axis/meshes/{body_id}.glb")
        assert r_glb.status_code == 200, f"Failed to fetch {body_id}.glb"
        assert r_glb.content[:4] == b"glTF"

    # 3. POST /api/machines/{id}/program validates Pressbrake.Contracts v1.2.0 DTOs
    sample_prog = json.loads(
        (
            STUDIO_ROOT
            / "machines"
            / "electric_servo_pressbrake_7axis"
            / "sample_program.json"
        ).read_text(encoding="utf-8")
    )
    r_prog = client.post(
        "/api/machines/electric_servo_pressbrake_7axis/program",
        json=sample_prog,
    )
    assert r_prog.status_code == 200
    prog_res = r_prog.json()
    assert prog_res["machine_id"] == "electric_servo_pressbrake_7axis"
    assert prog_res["part_id"] == "P-BOX-01"
    assert prog_res["total_frames"] >= 40
    assert "Bending" in prog_res["phases"]
    assert "Decompression" in prog_res["phases"]
    assert prog_res["estimated_cycle_s"] > 0.0
    assert prog_res["max_penetration_mm"] == pytest.approx(5.42, abs=1e-4)

    # Invalid program payload -> 400 or 422
    assert (
        client.post(
            "/api/machines/electric_servo_pressbrake_7axis/program",
            json={"part": {"bad": True}},
        ).status_code
        in (400, 422)
    )

    # 4. POST /api/machines/{id}/telemetry returns exact SimStateFrame v1.1
    telemetry_payload = {
        "bootCounter": 1,
        "sequence": 1042,
        "sourceMonoMs": 41680,
        "clockQuality": "VALID_SIM",
        "cyclePhase": "Bending",
        "stoppedEvidence": False,
        "pedal": "DownBend",
        "safetyStoLatched": False,
        "y1Y2SkewMm": -0.004,
        "activeFaultCodes": [],
        "axes": [
            {"axisId": "Y1", "commandMm": 148.250, "encoderMm": 148.252, "quality": "VALID_SIM"},
            {"axisId": "Y2", "commandMm": 148.250, "encoderMm": 148.248, "quality": "VALID_SIM"},
            {"axisId": "X", "commandMm": 100.0, "encoderMm": 100.0, "quality": "VALID_SIM"},
            {"axisId": "R", "commandMm": 20.0, "encoderMm": 20.0, "quality": "VALID_SIM"},
            {"axisId": "Z1", "commandMm": 550.0, "encoderMm": 550.0, "quality": "VALID_SIM"},
            {"axisId": "Z2", "commandMm": 1950.0, "encoderMm": 1950.0, "quality": "VALID_SIM"},
            {"axisId": "CROWN", "commandMm": 0.12, "encoderMm": 0.12, "quality": "VALID_SIM"},
        ],
    }
    r_tel = client.post(
        "/api/machines/electric_servo_pressbrake_7axis/telemetry",
        json=telemetry_payload,
    )
    assert r_tel.status_code == 200
    tel_frame = r_tel.json()
    assert_valid_sim_state_frame(tel_frame)
    assert tel_frame["world_up"] == "+Y"
    assert tel_frame["cycle_phase"] == "Bending"
    assert tel_frame["pressbrake_state"]["pedal"] == "DownBend"
    assert tel_frame["pressbrake_state"]["crowning_mm"] == pytest.approx(0.12, abs=1e-6)
    assert tel_frame["workpiece_deform"]["penetration_depth_mm"] == pytest.approx(1.75, abs=1e-3)
    assert "E10_L_bellows" in tel_frame["link_scales"]
    assert "E10_R_bellows" in tel_frame["link_scales"]

    # 5. WS /ws/telemetry broadcasts SimStateFrame + binary 0x01 E22 mesh to /ws/sim subscriber!
    with client.websocket_connect("/ws/sim") as ws_sim:
        _ = _recv_ws_json(ws_sim)  # initial grinder frame
        ws_sim.send_json(
            {"cmd": "select_machine", "machine_id": "electric_servo_pressbrake_7axis"}
        )
        pb_init = _recv_ws_json(ws_sim)
        assert_valid_sim_state_frame(pb_init)
        assert pb_init["machine_id"] == "electric_servo_pressbrake_7axis"
        assert pb_init["world_up"] == "+Y"
        assert pb_init["total_frames"] >= 40

        with client.websocket_connect(
            "/ws/telemetry?machine_id=electric_servo_pressbrake_7axis"
        ) as ws_tel:
            tel_bdc = dict(telemetry_payload)
            tel_bdc["sequence"] = 1043
            tel_bdc["axes"] = [
                {"axisId": "Y1", "commandMm": 144.58, "encoderMm": 144.58, "quality": "VALID_SIM"},
                {"axisId": "Y2", "commandMm": 144.58, "encoderMm": 144.58, "quality": "VALID_SIM"},
                {"axisId": "X", "commandMm": 100.0, "encoderMm": 100.0, "quality": "VALID_SIM"},
                {"axisId": "R", "commandMm": 20.0, "encoderMm": 20.0, "quality": "VALID_SIM"},
                {"axisId": "Z1", "commandMm": 550.0, "encoderMm": 550.0, "quality": "VALID_SIM"},
                {"axisId": "Z2", "commandMm": 1950.0, "encoderMm": 1950.0, "quality": "VALID_SIM"},
                {"axisId": "CROWN", "commandMm": 0.12, "encoderMm": 0.12, "quality": "VALID_SIM"},
            ]
            ws_tel.send_json(tel_bdc)
            tel_ack = ws_tel.receive_json()
            assert_valid_sim_state_frame(tel_ack)
            assert tel_ack["cycle_phase"] == "Bending"
            assert tel_ack["workpiece_deform"]["penetration_depth_mm"] == pytest.approx(5.42, abs=1e-3)

            # Subscriber on /ws/sim receives the broadcast SimStateFrame + 0x01 binary E22 mesh!
            sim_bins: list[bytes] = []
            broadcast_frame = _recv_ws_json(ws_sim, sim_bins)
            assert_valid_sim_state_frame(broadcast_frame)
            assert broadcast_frame["cycle_phase"] == "Bending"
            assert broadcast_frame["workpiece_deform"]["penetration_depth_mm"] == pytest.approx(
                5.42, abs=1e-3
            )

        # 6. Play / step_frame on default sample_program.json exercises bending & 0x01 E22 stream
        play_bins: list[bytes] = []
        ws_sim.send_json({"cmd": "home"})
        _ = _recv_ws_json(ws_sim, play_bins)
        # Step to a Bending frame around the middle of the cycle
        mid_idx = max(1, pb_init["total_frames"] // 2)
        ws_sim.send_json({"cmd": "step_frame", "frame_index": mid_idx})
        mid_frame = _recv_ws_json(ws_sim, play_bins)
        assert_valid_sim_state_frame(mid_frame)
        assert mid_frame["world_up"] == "+Y"
        assert "cycle_phase" in mid_frame
        assert "workpiece_deform" in mid_frame
        assert "pressbrake_state" in mid_frame
        # Step through bend peak to confirm binary 0x01 E22 mesh arrives
        for idx in range(0, pb_init["total_frames"], max(1, pb_init["total_frames"] // 10)):
            ws_sim.send_json({"cmd": "step_frame", "frame_index": idx})
            f = _recv_ws_json(ws_sim, play_bins)
            assert_valid_sim_state_frame(f)
        assert len(play_bins) >= 1

        # 7. Async Play Cycle + Pause on pressbrake streams SimStateFrame v1.1 cleanly
        ws_sim.send_json({"cmd": "home"})
        _ = _recv_ws_json(ws_sim, play_bins)
        ws_sim.send_json({"cmd": "play", "fps": 120.0})
        streamed_pb = [_recv_ws_json(ws_sim, play_bins) for _ in range(4)]
        ws_sim.send_json({"cmd": "pause"})
        paused_pb = None
        for _ in range(20):
            m = _recv_ws_json(ws_sim, play_bins)
            assert_valid_sim_state_frame(m)
            if m["label"] == "Paused":
                paused_pb = m
                break
        assert paused_pb is not None
        assert streamed_pb[-1]["frame_index"] > streamed_pb[0]["frame_index"]
        assert all(f["world_up"] == "+Y" for f in streamed_pb)


def test_m6_multi_machine_rest_ws_overlays_binary_mesh_reset_and_inspect() -> None:
    """Verify M6 REST discovery, .glb meshes, POST /process/inspect, and /ws/sim
    process_overlay + 0x01 binary mesh + reset_stock + safety trips for laser_tube,
    welder_3p2r, and painter_3p2r.
    """
    app = create_app()
    client = TestClient(app)

    # 1. GET /api/machines keeps mr_ae20_4axis_grinder FIRST and lists all 3 M6 machines
    machines_list = client.get("/api/machines").json()
    assert machines_list[0]["machine_id"] == "mr_ae20_4axis_grinder"
    by_id = {m["machine_id"]: m for m in machines_list}
    for mid, cat, req_axes in (
        ("laser_tube", "laser_tube", {"X", "Y", "Z", "A1", "U"}),
        ("welder_3p2r", "welder_3p2r", {"X", "Y", "Z", "R", "T", "P1"}),
        ("painter_3p2r", "painter_3p2r", {"X", "Y", "Z", "R", "T", "P1"}),
    ):
        assert mid in by_id
        assert by_id[mid]["machine_category"] == cat
        assert by_id[mid]["world_up"] == "+Z"
        assert req_axes.issubset(set(by_id[mid]["axes"]))

        r_m = client.get(f"/api/machines/{mid}")
        assert r_m.status_code == 200
        d_m = r_m.json()
        assert d_m["has_workpiece"] is True
        assert d_m["default_cycle_summary"] is not None
        assert d_m["default_cycle_summary"]["total_frames"] >= 20

        r_wp = client.get(f"/api/machines/{mid}/meshes/WORKPIECE_STOCK.glb")
        assert r_wp.status_code == 200
        assert r_wp.content[:4] == b"glTF"

    # 2. POST /api/machines/{id}/process/inspect with run_default_cycle=True
    r_ins_laser = client.post(
        "/api/machines/laser_tube/process/inspect",
        json={"run_default_cycle": True},
    )
    assert r_ins_laser.status_code == 200
    b_laser = r_ins_laser.json()
    assert b_laser["machine_id"] == "laser_tube"
    assert b_laser["report"]["removed_volume_mm3"] > 5.0

    r_ins_weld = client.post(
        "/api/machines/welder_3p2r/process/inspect",
        json={"run_default_cycle": True},
    )
    assert r_ins_weld.status_code == 200
    b_weld = r_ins_weld.json()
    assert b_weld["machine_id"] == "welder_3p2r"
    assert b_weld["report"]["deposited_volume_mm3"] > 50.0

    r_ins_paint = client.post(
        "/api/machines/painter_3p2r/process/inspect",
        json={"run_default_cycle": True},
    )
    assert r_ins_paint.status_code == 200
    b_paint = r_ins_paint.json()
    assert b_paint["machine_id"] == "painter_3p2r"
    assert b_paint["report"]["nominal_count"] > 100
    assert len(b_paint["report"]["heatmap_grid"]["thickness_um"]) == 651

    # 3. WS /ws/sim across all 3 M6 machines
    with client.websocket_connect("/ws/sim") as ws:
        _ = _recv_ws_json(ws)  # initial grinder frame

        # --- A. Laser Tube ---
        ws.send_json({"cmd": "select_machine", "machine_id": "laser_tube"})
        lt_init = _recv_ws_json(ws)
        assert_valid_sim_state_frame(lt_init)
        assert lt_init["machine_id"] == "laser_tube"
        assert lt_init["process_overlay"]["kind"] == "laser_tube"
        assert "enc5_counts" in lt_init["process_overlay"]["laser_tube"]

        lt_bins: list[bytes] = []
        lt_last = lt_init
        for idx in range(min(45, lt_init["total_frames"])):
            ws.send_json({"cmd": "step_frame", "frame_index": idx})
            lt_last = _recv_ws_json(ws, lt_bins)
            assert_valid_sim_state_frame(lt_last)
            assert lt_last["has_fatal_crash"] is False
        # Drain trailing binary mesh via reset_stock
        ws.send_json({"cmd": "reset_stock"})
        lt_reset = _recv_ws_json(ws, lt_bins)
        assert_valid_sim_state_frame(lt_reset)
        assert lt_reset["stock_removed_volume_mm3"] == pytest.approx(0.0, abs=1e-6)
        # Verify at least one binary 0x01 mesh arrived
        ws.send_json({"cmd": "home"})
        _ = _recv_ws_json(ws, lt_bins)
        assert len(lt_bins) >= 1

        # Tip crash trip on jog (Z = 30.15 -> 0.15 mm < 0.25 mm)
        ws.send_json(
            {
                "cmd": "jog",
                "axes": {"X": 0.0, "Y": 200.0, "Z": 30.15, "A1": 0.0, "U": 0.0},
                "process_io": {"laser_on": True, "piercing": True},
            }
        )
        lt_crash = _recv_ws_json(ws, lt_bins)
        assert_valid_sim_state_frame(lt_crash)
        assert lt_crash["has_fatal_crash"] is True
        assert lt_crash["process_overlay"]["laser_tube"]["tip_crash"] is True
        assert any(
            ev["level"] == "CRITICAL" and "TIP_CRASH_TRIP" in ev["message"]
            for ev in lt_crash["events"]
        )

        # --- B. Arc Welder 3P2R ---
        ws.send_json({"cmd": "select_machine", "machine_id": "welder_3p2r"})
        w_init = _recv_ws_json(ws)
        assert_valid_sim_state_frame(w_init)
        assert w_init["machine_id"] == "welder_3p2r"
        assert w_init["process_overlay"]["kind"] == "welder_3p2r"

        w_bins: list[bytes] = []
        w_last = w_init
        for idx in range(min(35, w_init["total_frames"])):
            ws.send_json({"cmd": "step_frame", "frame_index": idx})
            w_last = _recv_ws_json(ws, w_bins)
            assert_valid_sim_state_frame(w_last)
            assert w_last["has_fatal_crash"] is False
        assert len(w_last["process_overlay"]["welder_3p2r"]["bead_segments_local"]) >= 1

        ws.send_json({"cmd": "reset_stock"})
        w_reset = _recv_ws_json(ws, w_bins)
        assert_valid_sim_state_frame(w_reset)
        assert len(w_reset["process_overlay"]["welder_3p2r"]["bead_segments_local"]) == 0
        ws.send_json({"cmd": "home"})
        _ = _recv_ws_json(ws, w_bins)
        assert len(w_bins) >= 1

        # Cable-twist CRITICAL trip on R = 275 deg
        ws.send_json({"cmd": "jog", "axes": {"R": 275.0}})
        w_twist = _recv_ws_json(ws, w_bins)
        assert_valid_sim_state_frame(w_twist)
        assert w_twist["has_fatal_crash"] is True
        assert w_twist["process_overlay"]["welder_3p2r"]["cable_twist_level"] == "CRITICAL"
        assert any(
            ev["level"] == "CRITICAL" and "WELD_CABLE_TWIST_LIMIT_EXCEEDED" in ev["message"]
            for ev in w_twist["events"]
        )

        # --- C. Spray Painter 3P2R ---
        ws.send_json({"cmd": "select_machine", "machine_id": "painter_3p2r"})
        p_init = _recv_ws_json(ws)
        assert_valid_sim_state_frame(p_init)
        assert p_init["machine_id"] == "painter_3p2r"
        assert p_init["process_overlay"]["kind"] == "painter_3p2r"
        assert len(p_init["process_overlay"]["painter_3p2r"]["heatmap_grid"]["thickness_um"]) == 651

        p_bins: list[bytes] = []
        p_last = p_init
        for idx in range(min(35, p_init["total_frames"])):
            ws.send_json({"cmd": "step_frame", "frame_index": idx})
            p_last = _recv_ws_json(ws, p_bins)
            assert_valid_sim_state_frame(p_last)
            assert p_last["has_fatal_crash"] is False
        assert p_last["process_overlay"]["painter_3p2r"]["max_um"] > 10.0

        ws.send_json({"cmd": "reset_stock"})
        p_reset = _recv_ws_json(ws, p_bins)
        assert_valid_sim_state_frame(p_reset)
        assert p_reset["process_overlay"]["painter_3p2r"]["max_um"] == pytest.approx(0.0, abs=1e-9)

        # Booth fan interlock trip on jog
        ws.send_json(
            {
                "cmd": "jog",
                "axes": {"X": 1250.0, "Y": 600.0, "Z": 183.0},
                "process_io": {
                    "DO_Fluid_Needle": True,
                    "DO_Atomizing_Air": True,
                    "DI_BoothFan_OK": False,
                },
            }
        )
        p_fan = _recv_ws_json(ws, p_bins)
        assert_valid_sim_state_frame(p_fan)
        assert p_fan["has_fatal_crash"] is True
        assert any(
            ev["level"] == "CRITICAL" and "BOOTH_FAN_INTERLOCK_TRIP" in ev["message"]
            for ev in p_fan["events"]
        )


def _make_m7_step_box_bytes(dx: float, dy: float, dz: float) -> bytes:
    """Create a minimal ISO-10303-21 AP214 STEP box [0..dx, 0..dy, 0..dz] in mm."""
    step = f"""ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('M7 REST STEP Box'),'2;1');
FILE_NAME('box.step','2026-11-25T00:00:00',('MachineSim'),('Kamira'),'','','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN {{ 1 0 10303 214 1 1 1 1 }}'));
ENDSEC;
DATA;
#10 = APPLICATION_CONTEXT ( 'automotive design' );
#11 = APPLICATION_PROTOCOL_DEFINITION ( 'international standard', 'automotive_design', 2000, #10 );
#12 = PRODUCT_CONTEXT ( 'part definition', #10, 'mechanical' );
#13 = PRODUCT ( 'Box', 'Box', '', ( #12 ) );
#14 = PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE ( 'ANY', '', #13, .NOT_KNOWN. );
#15 = PRODUCT_DEFINITION_CONTEXT ( 'part definition', #10, 'design' );
#16 = PRODUCT_DEFINITION ( 'design', '', #14, #15 );
#17 = PRODUCT_DEFINITION_SHAPE ( '', '', #16 );
#18 = SHAPE_DEFINITION_REPRESENTATION ( #17, #19 );
#19 = ADVANCED_BREP_SHAPE_REPRESENTATION ( 'Box', ( #20, #30 ), #25 );
#20 = AXIS2_PLACEMENT_3D ( 'NONE', #21, #22, #23 );
#21 = CARTESIAN_POINT ( 'NONE', ( 0.0, 0.0, 0.0 ) );
#22 = DIRECTION ( 'NONE', ( 0.0, 0.0, 1.0 ) );
#23 = DIRECTION ( 'NONE', ( 1.0, 0.0, 0.0 ) );
#25 = ( GEOMETRIC_REPRESENTATION_CONTEXT ( 3 ) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT ( ( #28 ) ) GLOBAL_UNIT_ASSIGNED_CONTEXT ( ( #26, #27, #29 ) ) REPRESENTATION_CONTEXT ( 'NONE', 'WORKSPACE' ) );
#26 = ( LENGTH_UNIT ( ) NAMED_UNIT ( * ) SI_UNIT ( .MILLI., .METRE. ) );
#27 = ( NAMED_UNIT ( * ) PLANE_ANGLE_UNIT ( ) SI_UNIT ( $, .RADIAN. ) );
#28 = UNCERTAINTY_MEASURE_WITH_UNIT ( LENGTH_MEASURE ( 1.E-05 ), #26, 'distance_accuracy_value', 'NONE' );
#29 = ( NAMED_UNIT ( * ) SI_UNIT ( $, .STERADIAN. ) SOLID_ANGLE_UNIT ( ) );
#30 = MANIFOLD_SOLID_BREP ( 'Box', #31 );
#31 = CLOSED_SHELL ( 'NONE', ( #40, #50, #60, #70, #80, #90 ) );
#100 = CARTESIAN_POINT ( '', ( 0.0, 0.0, 0.0 ) );
#101 = CARTESIAN_POINT ( '', ( {dx}, 0.0, 0.0 ) );
#102 = CARTESIAN_POINT ( '', ( {dx}, {dy}, 0.0 ) );
#103 = CARTESIAN_POINT ( '', ( 0.0, {dy}, 0.0 ) );
#104 = CARTESIAN_POINT ( '', ( 0.0, 0.0, {dz} ) );
#105 = CARTESIAN_POINT ( '', ( {dx}, 0.0, {dz} ) );
#106 = CARTESIAN_POINT ( '', ( {dx}, {dy}, {dz} ) );
#107 = CARTESIAN_POINT ( '', ( 0.0, {dy}, {dz} ) );
#110 = VERTEX_POINT ( '', #100 );
#111 = VERTEX_POINT ( '', #101 );
#112 = VERTEX_POINT ( '', #102 );
#113 = VERTEX_POINT ( '', #103 );
#114 = VERTEX_POINT ( '', #104 );
#115 = VERTEX_POINT ( '', #105 );
#116 = VERTEX_POINT ( '', #106 );
#117 = VERTEX_POINT ( '', #107 );
#120 = DIRECTION ( '', ( 1.0, 0.0, 0.0 ) );
#121 = DIRECTION ( '', ( -1.0, 0.0, 0.0 ) );
#122 = DIRECTION ( '', ( 0.0, 1.0, 0.0 ) );
#123 = DIRECTION ( '', ( 0.0, -1.0, 0.0 ) );
#124 = DIRECTION ( '', ( 0.0, 0.0, 1.0 ) );
#125 = DIRECTION ( '', ( 0.0, 0.0, -1.0 ) );
#130 = VECTOR ( '', #120, 1.0 );
#131 = VECTOR ( '', #121, 1.0 );
#132 = VECTOR ( '', #122, 1.0 );
#133 = VECTOR ( '', #123, 1.0 );
#134 = VECTOR ( '', #124, 1.0 );
#135 = VECTOR ( '', #125, 1.0 );
#140 = LINE ( '', #100, #130 );
#141 = LINE ( '', #101, #132 );
#142 = LINE ( '', #102, #131 );
#143 = LINE ( '', #103, #133 );
#144 = LINE ( '', #104, #130 );
#145 = LINE ( '', #105, #132 );
#146 = LINE ( '', #106, #131 );
#147 = LINE ( '', #107, #133 );
#148 = LINE ( '', #100, #134 );
#149 = LINE ( '', #101, #134 );
#150 = LINE ( '', #102, #134 );
#151 = LINE ( '', #103, #134 );
#160 = EDGE_CURVE ( '', #110, #111, #140, .T. );
#161 = EDGE_CURVE ( '', #111, #112, #141, .T. );
#162 = EDGE_CURVE ( '', #112, #113, #142, .T. );
#163 = EDGE_CURVE ( '', #113, #110, #143, .T. );
#164 = EDGE_CURVE ( '', #114, #115, #144, .T. );
#165 = EDGE_CURVE ( '', #115, #116, #145, .T. );
#166 = EDGE_CURVE ( '', #116, #117, #146, .T. );
#167 = EDGE_CURVE ( '', #117, #114, #147, .T. );
#168 = EDGE_CURVE ( '', #110, #114, #148, .T. );
#169 = EDGE_CURVE ( '', #111, #115, #149, .T. );
#170 = EDGE_CURVE ( '', #112, #116, #150, .T. );
#171 = EDGE_CURVE ( '', #113, #117, #151, .T. );
#40 = ADVANCED_FACE ( '', ( #240 ), #340, .T. );
#240 = FACE_OUTER_BOUND ( '', #241, .T. );
#241 = EDGE_LOOP ( '', ( #400, #401, #402, #403 ) );
#400 = ORIENTED_EDGE ( '', *, *, #163, .F. );
#401 = ORIENTED_EDGE ( '', *, *, #162, .F. );
#402 = ORIENTED_EDGE ( '', *, *, #161, .F. );
#403 = ORIENTED_EDGE ( '', *, *, #160, .F. );
#340 = PLANE ( '', #341 );
#341 = AXIS2_PLACEMENT_3D ( '', #100, #125, #120 );
#50 = ADVANCED_FACE ( '', ( #250 ), #350, .T. );
#250 = FACE_OUTER_BOUND ( '', #251, .T. );
#251 = EDGE_LOOP ( '', ( #410, #411, #412, #413 ) );
#410 = ORIENTED_EDGE ( '', *, *, #164, .T. );
#411 = ORIENTED_EDGE ( '', *, *, #165, .T. );
#412 = ORIENTED_EDGE ( '', *, *, #166, .T. );
#413 = ORIENTED_EDGE ( '', *, *, #167, .T. );
#350 = PLANE ( '', #351 );
#351 = AXIS2_PLACEMENT_3D ( '', #104, #124, #120 );
#60 = ADVANCED_FACE ( '', ( #260 ), #360, .T. );
#260 = FACE_OUTER_BOUND ( '', #261, .T. );
#261 = EDGE_LOOP ( '', ( #420, #421, #422, #423 ) );
#420 = ORIENTED_EDGE ( '', *, *, #160, .T. );
#421 = ORIENTED_EDGE ( '', *, *, #169, .T. );
#422 = ORIENTED_EDGE ( '', *, *, #164, .F. );
#423 = ORIENTED_EDGE ( '', *, *, #168, .F. );
#360 = PLANE ( '', #361 );
#361 = AXIS2_PLACEMENT_3D ( '', #100, #123, #120 );
#70 = ADVANCED_FACE ( '', ( #270 ), #370, .T. );
#270 = FACE_OUTER_BOUND ( '', #271, .T. );
#271 = EDGE_LOOP ( '', ( #430, #431, #432, #433 ) );
#430 = ORIENTED_EDGE ( '', *, *, #161, .T. );
#431 = ORIENTED_EDGE ( '', *, *, #170, .T. );
#432 = ORIENTED_EDGE ( '', *, *, #165, .F. );
#433 = ORIENTED_EDGE ( '', *, *, #169, .F. );
#370 = PLANE ( '', #371 );
#371 = AXIS2_PLACEMENT_3D ( '', #101, #120, #122 );
#80 = ADVANCED_FACE ( '', ( #280 ), #380, .T. );
#280 = FACE_OUTER_BOUND ( '', #281, .T. );
#281 = EDGE_LOOP ( '', ( #440, #441, #442, #443 ) );
#440 = ORIENTED_EDGE ( '', *, *, #162, .T. );
#441 = ORIENTED_EDGE ( '', *, *, #171, .T. );
#442 = ORIENTED_EDGE ( '', *, *, #166, .F. );
#443 = ORIENTED_EDGE ( '', *, *, #170, .F. );
#380 = PLANE ( '', #381 );
#381 = AXIS2_PLACEMENT_3D ( '', #102, #122, #121 );
#90 = ADVANCED_FACE ( '', ( #290 ), #390, .T. );
#290 = FACE_OUTER_BOUND ( '', #291, .T. );
#291 = EDGE_LOOP ( '', ( #450, #451, #452, #453 ) );
#450 = ORIENTED_EDGE ( '', *, *, #163, .T. );
#451 = ORIENTED_EDGE ( '', *, *, #168, .T. );
#452 = ORIENTED_EDGE ( '', *, *, #167, .F. );
#453 = ORIENTED_EDGE ( '', *, *, #171, .F. );
#390 = PLANE ( '', #391 );
#391 = AXIS2_PLACEMENT_3D ( '', #103, #121, #123 );
ENDSEC;
END-ISO-10303-21;
"""
    return step.encode("utf-8")


def test_m7_rest_create_cad_assets_assembly_op_and_msim_package(tmp_path: Path) -> None:
    """Verify M7 REST endpoints: create/clone, binary cad-assets (STEP/STL), assembly/op
    (including Pivot-Only glb_cache invalidation), and .msim export/import-package.
    """
    import base64
    import io
    import shutil
    import zipfile

    import trimesh

    # Seed isolated tmp_path with mr_ae20_4axis_grinder so default sorting is verified
    shutil.copytree(
        STUDIO_ROOT / "machines" / "mr_ae20_4axis_grinder",
        tmp_path / "mr_ae20_4axis_grinder",
    )

    app = create_app(machines_dir=tmp_path)
    client = TestClient(app)

    # 1. Create blank machine with alphabetically earlier ID -> mr_ae20 stays FIRST!
    r_create = client.post(
        "/api/machines/create",
        json={
            "machine_id": "a_custom_grinder",
            "display_name": "Alpha Custom Grinder",
            "machine_category": "grinder",
            "world_up": "+Z",
            "clone_from_id": None,
            "persist": True,
        },
    )
    assert r_create.status_code == 200
    c_body = r_create.json()
    assert c_body["machine_id"] == "a_custom_grinder"
    assert c_body["persisted"] is True
    assert c_body["manifest"]["links"][0]["id"] == "base_link"
    assert c_body["manifest"]["links"][0]["geometry"]["size"] == [600.0, 600.0, 80.0]

    # Duplicate create rejected with 409
    assert (
        client.post(
            "/api/machines/create",
            json={"machine_id": "a_custom_grinder", "persist": False},
        ).status_code
        == 409
    )

    # Default machine mr_ae20_4axis_grinder MUST still sort first
    listed = client.get("/api/machines").json()
    assert listed[0]["machine_id"] == "mr_ae20_4axis_grinder"
    assert any(m["machine_id"] == "a_custom_grinder" for m in listed)

    # Clone existing machine with persist=False (must NOT create disk dir)
    r_clone = client.post(
        "/api/machines/create",
        json={
            "machine_id": "cloned_mem_grinder",
            "display_name": "Cloned In-Memory Grinder",
            "clone_from_id": "mr_ae20_4axis_grinder",
            "persist": False,
        },
    )
    assert r_clone.status_code == 200
    assert r_clone.json()["persisted"] is False
    assert r_clone.json()["manifest"]["machine_category"] == "grinder"
    assert not (tmp_path / "cloned_mem_grinder").exists()

    # 2. Upload real ISO-10303-21 STEP box (100x50x20 mm) via application/octet-stream
    step_bytes = _make_m7_step_box_bytes(100.0, 50.0, 20.0)
    r_step = client.post(
        "/api/machines/a_custom_grinder/cad-assets",
        params={
            "filename": "spindle_head.step",
            "link_id": "spindle_head",
            "parent_link_id": "base_link",
            "joint_type": "revolute",
            "axis_name": "C",
            "source_unit": "auto",
            "color_hex": "#38bdf8",
            "persist": True,
        },
        content=step_bytes,
        headers={"Content-Type": "application/octet-stream"},
    )
    assert r_step.status_code == 200
    s_body = r_step.json()
    assert s_body["machine_id"] == "a_custom_grinder"
    assert s_body["link_id"] == "spindle_head"
    assert s_body["joint_id"] == "J_spindle_head"
    assert s_body["detected_unit"] == "mm"
    assert s_body["applied_scale_to_mm"] == pytest.approx(1000.0, abs=1e-6)
    assert s_body["bounds"]["bbox_extents_mm"] == pytest.approx([100.0, 50.0, 20.0], abs=0.1)

    # Optional JSON data_base64 upload also works
    stl_mesh = trimesh.creation.box([40.0, 40.0, 40.0])
    stl_mesh.apply_translation([250.0, 120.0, 340.0])
    stl_b64 = base64.b64encode(bytes(stl_mesh.export(file_type="stl"))).decode("ascii")
    r_stl = client.post(
        "/api/machines/a_custom_grinder/cad-assets",
        json={
            "filename": "rotary_lug.stl",
            "link_id": "rotary_lug",
            "parent_link_id": "spindle_head",
            "joint_type": "fixed",
            "source_unit": "mm",
            "data_base64": stl_b64,
            "persist": True,
        },
    )
    assert r_stl.status_code == 200
    assert r_stl.json()["bounds"]["bbox_extents_mm"] == pytest.approx([40.0, 40.0, 40.0], abs=0.1)

    # Fetch GLB before Pivot-Only update (populates glb_cache)
    r_glb_before = client.get("/api/machines/a_custom_grinder/meshes/spindle_head.glb")
    assert r_glb_before.status_code == 200
    assert r_glb_before.content[:4] == b"glTF"

    # 3. Pivot-Only assembly/op invalidates glb_cache and bumps mesh_revision
    r_op = client.post(
        "/api/machines/a_custom_grinder/assembly/op",
        json={
            "op": "update_joint",
            "joint_id": "J_spindle_head",
            "patch": {
                "type": "revolute",
                "origin_xyz": [50.0, 25.0, 10.0],
                "origin_rpy": [0.0, 0.0, 0.0],
                "axis": [0.0, 0.0, 1.0],
                "continuous": True,
            },
            "axis_name": "C",
            "keep_world_pose": True,
            "persist": True,
        },
    )
    assert r_op.status_code == 200
    op_manifest = r_op.json()["manifest"]
    spindle_link = next(l for l in op_manifest["links"] if l["id"] == "spindle_head")
    assert spindle_link["geometry"]["mesh_revision"] == 2
    assert spindle_link["cad_bounds"]["bbox_min_mm"] == pytest.approx([-50.0, -25.0, -10.0], abs=0.1)

    r_glb_after = client.get("/api/machines/a_custom_grinder/meshes/spindle_head.glb")
    assert r_glb_after.status_code == 200
    assert r_glb_after.content != r_glb_before.content

    # update_link color change also invalidates glb_cache
    r_color = client.post(
        "/api/machines/a_custom_grinder/assembly/op",
        json={
            "op": "update_link",
            "link_id": "spindle_head",
            "patch": {"color_hex": "#f97316"},
            "persist": True,
        },
    )
    assert r_color.status_code == 200
    r_glb_colored = client.get("/api/machines/a_custom_grinder/meshes/spindle_head.glb")
    assert r_glb_colored.content != r_glb_after.content

    # Cycle rejection via assembly/op returns 400
    r_cycle = client.post(
        "/api/machines/a_custom_grinder/assembly/op",
        json={
            "op": "reparent_link",
            "link_id": "spindle_head",
            "new_parent_link_id": "rotary_lug",
        },
    )
    assert r_cycle.status_code == 400

    # 4. Export & Re-import .msim archive + Zip-Slip rejection
    r_exp = client.get("/api/machines/a_custom_grinder/export-package")
    assert r_exp.status_code == 200
    msim_bytes = r_exp.content
    assert len(msim_bytes) > 200

    r_imp = client.post(
        "/api/machines/import-package",
        params={"machine_id_override": "reimported_grinder", "persist": True},
        content=msim_bytes,
        headers={"Content-Type": "application/octet-stream"},
    )
    assert r_imp.status_code == 200
    assert r_imp.json()["machine_id"] == "reimported_grinder"
    assert r_imp.json()["persisted"] is True
    r_imp_glb = client.get("/api/machines/reimported_grinder/meshes/spindle_head.glb")
    assert r_imp_glb.status_code == 200
    assert r_imp_glb.content[:4] == b"glTF"

    # Import in-memory (persist=False) does not touch tmp_path/<override>
    r_imp_mem = client.post(
        "/api/machines/import-package",
        params={"machine_id_override": "mem_only_grinder", "persist": False},
        content=msim_bytes,
        headers={"Content-Type": "application/octet-stream"},
    )
    assert r_imp_mem.status_code == 200
    assert r_imp_mem.json()["persisted"] is False
    assert not (tmp_path / "mem_only_grinder").exists()
    assert (
        client.get("/api/machines/mem_only_grinder/meshes/spindle_head.glb").status_code == 200
    )

    # Zip-Slip archive rejected with 400
    bad_zip = io.BytesIO()
    with zipfile.ZipFile(bad_zip, "w") as zf:
        zf.writestr("../evil.txt", b"bad")
        zf.writestr("machine.json", "{}")
    r_bad = client.post(
        "/api/machines/import-package",
        params={"persist": False},
        content=bad_zip.getvalue(),
        headers={"Content-Type": "application/octet-stream"},
    )
    assert r_bad.status_code == 400

    # WS /ws/sim loads created machine and executes Pivot-Only C-axis jog cleanly
    with client.websocket_connect("/ws/sim") as ws:
        _ = _recv_ws_json(ws)
        ws.send_json({"cmd": "select_machine", "machine_id": "a_custom_grinder"})
        f_init = _recv_ws_json(ws)
        assert_valid_sim_state_frame(f_init)
        assert f_init["machine_id"] == "a_custom_grinder"
        ws.send_json({"cmd": "jog", "axes": {"C": 90.0}})
        f_jog = _recv_ws_json(ws)
        assert_valid_sim_state_frame(f_jog)
        assert f_jog["axes"]["C"] == 90.0
        assert f_jog["link_matrices"]["spindle_head"] != f_init["link_matrices"]["spindle_head"]


def test_m8_rest_gcode_msteps_tooling_hot_swap_and_ws_playback() -> None:
    """Verify M8 REST endpoints, ToolSet/Tooling hot-swap, G-code compile, .msteps load, and /ws/sim."""
    app = create_app()
    client = TestClient(app)

    # 1. Workspace .nc samples (READ-ONLY from Grinding_control/output/)
    r_samples = client.get("/api/gcode/workspace-samples")
    assert r_samples.status_code == 200
    samples = r_samples.json()
    by_name = {s["filename"]: s for s in samples}
    for fname in (
        "endface_grinding_10mm_4flute.nc",
        "planner_legacy_mode.nc",
        "planner_research_mode.nc",
    ):
        assert fname in by_name
        assert by_name[fname]["size_bytes"] > 1000
        assert by_name[fname]["line_count"] >= 90

    r_endface = client.get("/api/gcode/workspace-samples/endface_grinding_10mm_4flute.nc")
    assert r_endface.status_code == 200
    nc_text = r_endface.json()["gcode_text"]
    assert "8.0°" in nc_text
    assert "G93" in nc_text

    # Path traversal & unknown sample rejected
    assert client.get("/api/gcode/workspace-samples/..%2Fsecret.nc").status_code in (400, 404)
    assert client.get("/api/gcode/workspace-samples/nonexistent.nc").status_code == 404

    # 2. ToolSet REST: GET /api/tools & POST /api/tools
    r_tools = client.get("/api/tools")
    assert r_tools.status_code == 200
    tool_ids = {t["tool_id"] for t in r_tools.json()}
    assert {
        "wheel_1a1_d150_w16",
        "wheel_12v9_d125_rim10",
        "wheel_11v9_d100_rim8",
        "endmill_flat_d10_l75",
        "endmill_ball_d8_l65",
        "chamfer_90deg_d12",
        "disk_cutter_d80_w4",
        "drill_118deg_d6",
    }.issubset(tool_ids)

    r_add_tool = client.post(
        "/api/tools",
        json={
            "tool_id": "custom_wheel_d110",
            "name": "Custom Wheel D110",
            "kind": "grinding_wheel_1a1",
            "diameter_mm": 110.0,
            "length_mm": 14.0,
            "flute_or_rim_length_mm": 14.0,
            "shank_diameter_mm": 25.0,
            "bore_or_hub_diameter_mm": 25.0,
            "color_hex": "#22d3ee",
        },
    )
    assert r_add_tool.status_code == 200
    assert r_add_tool.json()["tool_id"] == "custom_wheel_d110"
    assert any(t["tool_id"] == "custom_wheel_d110" for t in client.get("/api/tools").json())

    # Invalid bore >= diameter rejected
    assert (
        client.post(
            "/api/tools",
            json={
                "tool_id": "bad_wheel",
                "name": "Bad",
                "kind": "grinding_wheel_1a1",
                "diameter_mm": 50.0,
                "length_mm": 10.0,
                "flute_or_rim_length_mm": 10.0,
                "shank_diameter_mm": 20.0,
                "bore_or_hub_diameter_mm": 60.0,
            },
        ).status_code
        in (400, 422)
    )

    # 3. Tooling GET & PUT live hot-swap + GLB cache invalidation + mesh_revision increment
    glb_orig = client.get("/api/machines/mr_ae20_4axis_grinder/meshes/grinding_wheel.glb").content
    assert glb_orig[:4] == b"glTF"

    r_tooling_get = client.get("/api/machines/mr_ae20_4axis_grinder/tooling")
    assert r_tooling_get.status_code == 200
    assert r_tooling_get.json()["target_tool_link_id"] == "grinding_wheel"

    r_put_t1 = client.put(
        "/api/machines/mr_ae20_4axis_grinder/tooling",
        json={
            "pockets": {
                "T1": "wheel_1a1_d150_w16",
                "T2": "wheel_12v9_d125_rim10",
                "T3": "endmill_flat_d10_l75",
            },
            "active_pocket": "T1",
        },
    )
    assert r_put_t1.status_code == 200
    put1_body = r_put_t1.json()
    assert put1_body["tooling"]["active_pocket"] == "T1"
    wheel_link_1 = next(
        l for l in put1_body["manifest"]["links"] if l["id"] == "grinding_wheel"
    )
    rev1 = wheel_link_1["geometry"]["mesh_revision"]
    assert rev1 >= 2

    glb_t1 = client.get("/api/machines/mr_ae20_4axis_grinder/meshes/grinding_wheel.glb").content
    assert glb_t1[:4] == b"glTF"
    assert glb_t1 != glb_orig

    # 4. Connect /ws/sim and compile real G-code + test broadcast, MSTEPS load & T1->T2 swap
    with client.websocket_connect("/ws/sim") as ws:
        init_f = _recv_ws_json(ws)
        assert_valid_sim_state_frame(init_f)

        # Compile endface_grinding_10mm_4flute.nc with auto_fit_wcs=True and load_into_player=True
        r_comp = client.post(
            "/api/machines/mr_ae20_4axis_grinder/gcode/compile",
            json={
                "gcode_text": nc_text,
                "program_name": "endface_grinding_10mm_4flute.nc",
                "dialect": "auto",
                "auto_fit_wcs": True,
                "max_steps_per_block": 30,
                "load_into_player": True,
            },
        )
        assert r_comp.status_code == 200
        comp_body = r_comp.json()
        assert comp_body["resolved_dialect"] == "grinder_4axis"
        assert comp_body["applied_axis_aliases"] == {"A": "C"}
        assert comp_body["soft_limit_warnings"] == []
        assert comp_body["total_frames"] > 100

        # /ws/sim receives broadcast frame 0 cleanly
        bcast_f = _recv_ws_json(ws)
        assert_valid_sim_state_frame(bcast_f)
        assert bcast_f["frame_index"] == 0
        assert bcast_f["total_frames"] == comp_body["total_frames"]
        assert bcast_f.get("gcode_line") is not None

        # Compile multi-tool program (T1 M6 -> T2 M6) and test live tool swap during step_frame
        swap_gcode = "\n".join(
            [
                "G21 G90 G94",
                "T1 M6",
                "G0 X-110.0 Y0.0 Z20.0 A0.0",
                "M3 S3500",
                "G1 X-100.0 Y0.0 Z20.0 F300.0",
                "T2 M6",
                "G1 X-95.0 Y0.0 Z20.0 F300.0",
                "M5",
            ]
        )
        r_swap_comp = client.post(
            "/api/machines/mr_ae20_4axis_grinder/gcode/compile",
            json={
                "gcode_text": swap_gcode,
                "program_name": "tool_swap_test.nc",
                "load_into_player": False,
            },
        )
        assert r_swap_comp.status_code == 200
        msteps_doc = r_swap_comp.json()["msteps_doc"]

        # Load via POST /api/machines/{id}/msteps/load
        r_load = client.post(
            "/api/machines/mr_ae20_4axis_grinder/msteps/load",
            json={"msteps_doc": msteps_doc, "load_into_player": True},
        )
        assert r_load.status_code == 200
        load_body = r_load.json()
        assert load_body["total_frames"] >= 4
        bcast_load = _recv_ws_json(ws)
        assert_valid_sim_state_frame(bcast_load)
        assert bcast_load["frame_index"] == 0

        # Find frame index for T2 M6 line (line 6)
        t2_line = next(e for e in load_body["lines"] if e["line_number"] == 6)
        t2_idx = int(t2_line["first_frame_index"])
        assert bcast_load.get("active_pocket") == "T1"
        assert bcast_load.get("active_tool_id") == "wheel_1a1_d150_w16"

        ws.send_json({"cmd": "step_frame", "frame_index": t2_idx})
        f_t2 = _recv_ws_json(ws)
        assert_valid_sim_state_frame(f_t2)
        assert f_t2["active_pocket"] == "T2"
        assert f_t2["active_tool_id"] == "wheel_12v9_d125_rim10"
        assert f_t2["gcode_line"] == 6

        glb_t2 = client.get("/api/machines/mr_ae20_4axis_grinder/meshes/grinding_wheel.glb").content
        assert glb_t2[:4] == b"glTF"
        assert glb_t2 != glb_t1
        m_after = client.get("/api/machines/mr_ae20_4axis_grinder").json()
        rev2 = next(l for l in m_after["links"] if l["id"] == "grinding_wheel")["geometry"][
            "mesh_revision"
        ]
        assert rev2 > rev1


def _wait_ws_sim_frame(
    ws: Any,
    predicate: Any,
    *,
    binary_frames: list[bytes] | None = None,
    max_frames: int = 80,
) -> dict[str, Any]:
    for _ in range(max_frames):
        frame = _recv_ws_json(ws, binary_frames=binary_frames)
        assert_valid_sim_state_frame(frame)
        if predicate(frame):
            return frame
    raise AssertionError("Did not observe matching SimStateFrame on /ws/sim within frame budget")


def test_m9_plc_config_rest_sandbox_safety_and_live_sync_ws_sim(tmp_path: Path) -> None:
    import time

    dist_dir = tmp_path / "dist"
    (dist_dir / "assets").mkdir(parents=True)
    (dist_dir / "index.html").write_text("<html><body>M9 Studio</body></html>", encoding="utf-8")
    (dist_dir / "assets" / "app.js").write_text("console.log('ok');", encoding="utf-8")

    app = create_app(frontend_dist_dir=dist_dir)
    with TestClient(app) as client:
        # 1. Single-port SPA serving alongside REST API
        assert client.get("/").status_code == 200
        assert "M9 Studio" in client.get("/?embed=true&machine=electric_servo_pressbrake_7axis").text
        assert client.get("/assets/app.js").status_code == 200
        assert client.get("/api/machines").status_code == 200
        assert client.get("/api/nonexistent_m9").status_code == 404

        # 2. PLC Config CRUD + Reset Default + .msim roundtrip
        assert client.get("/api/machines/unknown_machine/plc-config").status_code == 404
        r_cfg = client.get("/api/machines/mr_ae20_4axis_grinder/plc-config")
        assert r_cfg.status_code == 200
        cfg = r_cfg.json()
        assert cfg["machine_id"] == "mr_ae20_4axis_grinder"
        assert len(cfg["rules"]) >= 7

        # Update scale on X rule (in-memory persist=False) & verify .msim carries plc_mapping.json
        edited = dict(cfg)
        edited_rules = [dict(r) for r in cfg["rules"]]
        edited_rules[0]["scale"] = 2.0
        edited["rules"] = edited_rules
        r_put = client.put(
            "/api/machines/mr_ae20_4axis_grinder/plc-config",
            json={"config": edited, "persist": False},
        )
        assert r_put.status_code == 200
        assert r_put.json()["rules"][0]["scale"] == pytest.approx(2.0)

        r_bad_put = client.put(
            "/api/machines/mr_ae20_4axis_grinder/plc-config",
            json={"config": {**edited, "machine_id": "laser_tube"}, "persist": False},
        )
        assert r_bad_put.status_code == 400

        msim_bytes = client.get("/api/machines/mr_ae20_4axis_grinder/export-package").content
        r_imp = client.post(
            "/api/machines/import-package?machine_id_override=m9_imported_copy&persist=false",
            content=msim_bytes,
            headers={"content-type": "application/octet-stream"},
        )
        assert r_imp.status_code == 200
        r_imp_cfg = client.get("/api/machines/m9_imported_copy/plc-config")
        assert r_imp_cfg.status_code == 200
        assert r_imp_cfg.json()["rules"][0]["scale"] == pytest.approx(2.0)

        r_reset = client.post("/api/machines/mr_ae20_4axis_grinder/plc-config/reset-default")
        assert r_reset.status_code == 200
        assert r_reset.json()["rules"][0]["scale"] == pytest.approx(1.0)

        # 3. Hardware Safety Guard blocks 192.168.1.3 when allow_live_hardware=false
        r_block_test = client.post(
            "/api/machines/mr_ae20_4axis_grinder/plc-config/test-read",
            json={"host": "192.168.1.3", "port": 502, "allow_live_hardware": False},
        )
        assert r_block_test.status_code == 403
        r_block_sync = client.post(
            "/api/machines/mr_ae20_4axis_grinder/plc-config/live-sync/start",
            json={"host": "192.168.1.3", "port": 502, "hz": 30.0, "allow_live_hardware": False},
        )
        assert r_block_sync.status_code == 403

        # Writing to stopped sandbox fails cleanly
        assert (
            client.post(
                "/api/plc-sandbox/write",
                json={"data_type": "HOLDING_FLOAT32_BE", "address": 30000, "value": 10.0},
            ).status_code
            in (400, 409)
        )

        # 4. Full Grinder Loopback Digital Twin over SoftPLC Sandbox + Live Sync + /ws/sim
        r_sb = client.post(
            "/api/plc-sandbox/start",
            json={"machine_id": "mr_ae20_4axis_grinder"},
        )
        assert r_sb.status_code == 200
        sb = r_sb.json()
        assert sb["running"] is True
        assert sb["host"] == "127.0.0.1"
        sb_port = int(sb["port"])
        assert sb_port > 0

        binary_frames: list[bytes] = []
        with client.websocket_connect("/ws/sim") as ws:
            init_f = _recv_ws_json(ws, binary_frames=binary_frames)
            assert_valid_sim_state_frame(init_f)

            r_ls = client.post(
                "/api/machines/mr_ae20_4axis_grinder/plc-config/live-sync/start",
                json={"host": "127.0.0.1", "port": sb_port, "hz": 40.0, "allow_live_hardware": False},
            )
            assert r_ls.status_code == 200
            assert r_ls.json()["running"] is True

            # Approach & arm probe (LTC0 / IN20_Probe)
            for addr, val in ((30000, -75.0), (30002, -90.0), (30004, -40.0), (30006, 0.0)):
                assert (
                    client.post(
                        "/api/plc-sandbox/write",
                        json={"data_type": "HOLDING_FLOAT32_BE", "address": addr, "value": val},
                    ).status_code
                    == 200
                )
            _wait_ws_sim_frame(
                ws,
                lambda f: abs(f["axes"].get("X", 0.0) - (-75.0)) < 1e-3
                and abs(f["axes"].get("Y", 0.0) - (-90.0)) < 1e-3,
                binary_frames=binary_frames,
            )

            # Arm probe bit 2 of DWS[0], then step X -> -54.0 to touch setter
            assert (
                client.post(
                    "/api/plc-sandbox/write",
                    json={"data_type": "HOLDING_BITMASK", "address": 0, "bit_index": 2, "value": True},
                ).status_code
                == 200
            )
            _wait_ws_sim_frame(ws, lambda _f: True, binary_frames=binary_frames)
            assert (
                client.post(
                    "/api/plc-sandbox/write",
                    json={"data_type": "HOLDING_FLOAT32_BE", "address": 30000, "value": -54.0},
                ).status_code
                == 200
            )
            probe_f = _wait_ws_sim_frame(
                ws,
                lambda f: f["probe_latch"] is not None,
                binary_frames=binary_frames,
            )
            assert probe_f["probe_latch"]["plc_input"] == "IN20"

            r_probe_read = client.post(
                "/api/machines/mr_ae20_4axis_grinder/plc-config/test-read",
                json={"host": "127.0.0.1", "port": sb_port},
            )
            assert r_probe_read.status_code == 200
            assert r_probe_read.json()["decoded_feedback"]["IN20_Probe"] is True

            # Disarm probe, approach clear (-82, 0, 0) BEFORE starting spindle & plunging -75.8
            assert (
                client.post(
                    "/api/plc-sandbox/write",
                    json={"data_type": "HOLDING_BITMASK", "address": 0, "bit_index": 2, "value": False},
                ).status_code
                == 200
            )
            for addr, val in ((30000, -82.0), (30002, 0.0), (30004, 0.0)):
                assert (
                    client.post(
                        "/api/plc-sandbox/write",
                        json={"data_type": "HOLDING_FLOAT32_BE", "address": addr, "value": val},
                    ).status_code
                    == 200
                )
            _wait_ws_sim_frame(
                ws,
                lambda f: abs(f["axes"].get("X", 0.0) - (-82.0)) < 1e-3
                and abs(f["axes"].get("Y", 0.0)) < 1e-3
                and abs(f["axes"].get("Z", 0.0)) < 1e-3,
                binary_frames=binary_frames,
            )
            assert (
                client.post(
                    "/api/plc-sandbox/write",
                    json={"data_type": "HOLDING_BITMASK", "address": 0, "bit_index": 0, "value": True},
                ).status_code
                == 200
            )
            assert (
                client.post(
                    "/api/plc-sandbox/write",
                    json={"data_type": "HOLDING_FLOAT32_BE", "address": 30000, "value": -75.8},
                ).status_code
                == 200
            )
            cut_f = _wait_ws_sim_frame(
                ws,
                lambda f: f["spindle_on"] is True
                and abs(f["axes"].get("X", 0.0) - (-75.8)) < 1e-3
                and (f.get("stock_removed_volume_mm3") or 0.0) > 0.0,
                binary_frames=binary_frames,
            )
            assert cut_f["stock_mesh_version"] >= 1
            if not binary_frames:
                _wait_ws_sim_frame(
                    ws,
                    lambda _f: len(binary_frames) >= 1,
                    binary_frames=binary_frames,
                )
            assert len(binary_frames) >= 1

            # Stop spindle & poke over-limit X=999 -> triggers GroupStopInterlock feedback coil
            assert (
                client.post(
                    "/api/plc-sandbox/write",
                    json={"data_type": "HOLDING_BITMASK", "address": 0, "bit_index": 0, "value": False},
                ).status_code
                == 200
            )
            assert (
                client.post(
                    "/api/plc-sandbox/write",
                    json={"data_type": "HOLDING_FLOAT32_BE", "address": 30000, "value": 999.0},
                ).status_code
                == 200
            )
            _wait_ws_sim_frame(
                ws,
                lambda f: abs(f["axes"].get("X", 0.0) - 999.0) < 1e-2,
                binary_frames=binary_frames,
            )
            deadline = time.monotonic() + 1.0
            interlock_seen = False
            while time.monotonic() < deadline:
                fb_check = client.post(
                    "/api/machines/mr_ae20_4axis_grinder/plc-config/test-read",
                    json={"host": "127.0.0.1", "port": sb_port},
                ).json()["decoded_feedback"]
                if fb_check.get("GroupStopInterlock") is True:
                    interlock_seen = True
                    break
                time.sleep(0.03)
            assert interlock_seen is True

            assert (
                client.post("/api/machines/mr_ae20_4axis_grinder/plc-config/live-sync/stop").status_code
                == 200
            )
            assert (
                client.get("/api/machines/mr_ae20_4axis_grinder/plc-config/live-sync/status").json()["running"]
                is False
            )

            # 5. Laser Tube live-sync writes ENC5_Counts (HOLDING_INT32_BE @ 30040)
            ws.send_json({"cmd": "select_machine", "machine_id": "laser_tube"})
            _wait_ws_sim_frame(ws, lambda f: f["machine_id"] == "laser_tube")

            r_sb_lt = client.post("/api/plc-sandbox/start", json={"machine_id": "laser_tube"})
            assert r_sb_lt.status_code == 200
            lt_port = int(r_sb_lt.json()["port"])

            r_ls_lt = client.post(
                "/api/machines/laser_tube/plc-config/live-sync/start",
                json={"host": "127.0.0.1", "port": lt_port, "hz": 40.0},
            )
            assert r_ls_lt.status_code == 200
            for addr, val in ((30000, 0.0), (30002, 200.0), (30004, 31.0), (30006, 0.0), (30008, 0.0)):
                assert (
                    client.post(
                        "/api/plc-sandbox/write",
                        json={"data_type": "HOLDING_FLOAT32_BE", "address": addr, "value": val},
                    ).status_code
                    == 200
                )
            assert (
                client.post(
                    "/api/plc-sandbox/write",
                    json={"data_type": "HOLDING_BITMASK", "address": 0, "bit_index": 0, "value": True},
                ).status_code
                == 200
            )
            lt_f = _wait_ws_sim_frame(
                ws,
                lambda f: f["machine_id"] == "laser_tube"
                and abs(f["axes"].get("Z", 0.0) - 31.0) < 1e-3
                and f.get("process_overlay") is not None
                and (f["process_overlay"].get("laser_tube") or {}).get("enc5_counts") == 1000,
            )
            assert lt_f["process_overlay"]["laser_tube"]["enc5_counts"] == 1000

            deadline = time.monotonic() + 1.0
            enc5_plc = None
            while time.monotonic() < deadline:
                lt_read = client.post(
                    "/api/machines/laser_tube/plc-config/test-read",
                    json={"host": "127.0.0.1", "port": lt_port},
                ).json()
                enc5_plc = lt_read["decoded_feedback"].get("ENC5_Counts")
                if enc5_plc == 1000:
                    break
                time.sleep(0.03)
            assert enc5_plc == 1000

        assert client.post("/api/machines/laser_tube/plc-config/live-sync/stop").status_code == 200
        assert client.post("/api/plc-sandbox/stop").status_code == 200
        assert client.get("/api/plc-sandbox/status").json()["running"] is False




