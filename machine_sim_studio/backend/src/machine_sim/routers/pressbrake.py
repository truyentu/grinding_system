"""Modular FastAPI Router for Shared Pressbrake Platform v1.3.0 (`M4-U3` §3.8 / `M4-U4`).

Exposes all `/api/pressbrake/*` endpoints cleanly outside `server/app.py`:
- `GET  /api/pressbrake/health`
- `GET  /api/pressbrake/machines/{machine_id}/scene-bundle` (Native OpenGL 3D scene manifest)
- `GET  /api/pressbrake/machines/{machine_id}/links/{link_id}/mesh.bin` (12-byte `<B3xII` binary mesh)
- `POST /api/pressbrake/variants/generate`
- `GET  /api/pressbrake/tooling/catalog`
- `POST /api/pressbrake/tooling/catalog`
- `PUT  /api/pressbrake/machines/{machine_id}/tooling`
- `POST /api/pressbrake/machines/{machine_id}/workpiece/reset`
- `POST /api/pressbrake/machines/{machine_id}/workpiece/step/{bend_index}`
- `POST /api/pressbrake/hil/connect` (starts 60 Hz background poll + broadcast + auto reverse feedback)
- `POST /api/pressbrake/hil/disconnect`
- `GET  /api/pressbrake/hil/status`
- `POST /api/pressbrake/replay/load` (path-traversal & excluded-directory guarded)
- `POST /api/pressbrake/replay/control` (broadcasts to `/ws/sim` + `sourceMonoMs`-paced `play` loop)
"""

from __future__ import annotations

import asyncio
import re
import tempfile
import threading
import time
import weakref
from pathlib import Path
from typing import Any, Dict, List, Literal, Optional, Tuple

import numpy as np
from fastapi import FastAPI, HTTPException, Response
from pydantic import BaseModel, ConfigDict, Field

from machine_sim.builder.pressbrake_variant_generator import (
    PressbrakePresetName,
    build_preset_drive_config,
    generate_pressbrake_variant_manifest,
)
from machine_sim.core.geometry_builder import LinkSolid
from machine_sim.core.kinematic_tree import matrix_to_column_major_list
from machine_sim.drivers.pressbrake_hil_driver import (
    FeedbackMode,
    PressbrakeHilModbusDriver,
)
from machine_sim.drivers.pressbrake_replay import (
    PressbrakeJsonlReplayController,
    ReplayAction,
)
from machine_sim.drivers.pressbrake_telemetry import (
    WORKPIECE_STOCK_ID,
    MachineCalibrationLimitsDto,
    MachineDriveConfigDto,
)
from machine_sim.drivers.smc606_bridge import is_loopback_host
from machine_sim.plugins.base_plugin import (
    MeshData,
    encode_workpiece_mesh_binary,
    manifold_to_mesh_data,
)
from machine_sim.plugins.pressbrake_bending import SHEET_BODY_ID, SHEET_COLOR_HEX
from machine_sim.routers.pressbrake_v2 import register_pressbrake_v2_routes
from machine_sim.tooling.pressbrake_tooling import (
    DieToolDef,
    PressbrakeToolCatalog,
    PressbrakeToolingSetup,
    PunchToolDef,
    ToolGeometryMode,
    build_segmented_tooling_solid,
    parse_dxf_2d_profile,
)

HARDWARE_AUTHORIZED: bool = False
_EXCLUDED_PATH_TOKENS = ("606bas", "dmc_motion")
_SAFE_ID_RE = re.compile(r"^[A-Za-z0-9_-]+$")
_ELEMENT_CODE_RE = re.compile(r"^(E\d{2})(?:_|$)")


class VariantGenerateRequest(BaseModel):
    model_config = ConfigDict(extra="ignore")

    machine_id: Optional[str] = None
    display_name: Optional[str] = None
    preset: Optional[PressbrakePresetName] = None
    drive: Optional[MachineDriveConfigDto] = None
    calibration: Optional[MachineCalibrationLimitsDto] = None
    bending_length_mm: Optional[float] = None
    throat_depth_mm: float = 350.0
    persist: bool = False
    register_in_store: bool = True


class CatalogUpsertRequest(BaseModel):
    model_config = ConfigDict(extra="ignore")

    kind: Literal["punch", "die"]
    tool_id: str = Field(min_length=1)
    name: str = Field(min_length=1)
    geometry_mode: Optional[ToolGeometryMode] = None
    dxf_text: Optional[str] = None
    profile_xy: Optional[List[Tuple[float, float]]] = None
    mesh_uri: Optional[str] = None
    height_mm: Optional[float] = None
    v_opening_mm: Optional[float] = 24.0
    radius_mm: float = 1.0
    angle_deg: float = 86.0
    max_load_ton_per_meter: Optional[float] = None
    color_hex: Optional[str] = None


class StepCommitRequest(BaseModel):
    model_config = ConfigDict(extra="ignore")

    side: Literal["front", "rear"] = "rear"
    flip_part: bool = False
    next_rear_flange_mm: Optional[float] = None
    next_front_flange_mm: Optional[float] = None
    direction: Literal["up", "down"] = "up"


class HilConnectRequest(BaseModel):
    model_config = ConfigDict(extra="ignore")

    machine_id: str = "electric_servo_pressbrake_7axis"
    host: str = "127.0.0.1"
    port: int = Field(default=502, ge=1, le=65535)
    unit_id: int = Field(default=1, ge=0, le=255)
    poll_hz: float = Field(default=60.0, ge=1.0, le=120.0)
    allow_live_hardware: bool = False
    feedback_mode: FeedbackMode = "softplc_fc16"
    virtual_plc_bridge_url: Optional[str] = None
    bridge_session_token: Optional[str] = None


class ReplayLoadRequest(BaseModel):
    model_config = ConfigDict(extra="ignore")

    machine_id: str = "electric_servo_pressbrake_7axis"
    jsonl_text: Optional[str] = None
    file_path: Optional[str] = None
    source_label: str = "inline.jsonl"


class ReplayControlRequest(BaseModel):
    model_config = ConfigDict(extra="ignore")

    action: ReplayAction
    machine_id: str = "electric_servo_pressbrake_7axis"
    index: Optional[int] = None
    delta: int = 1
    multiplier: float = 1.0


def _validate_safe_pressbrake_id(raw_id: str, label: str) -> str:
    """Reject traversal tokens (`..`, `/`, `\\`, NUL) and non-identifier characters."""
    if (
        not raw_id
        or "\x00" in raw_id
        or ".." in raw_id
        or "/" in raw_id
        or "\\" in raw_id
        or not _SAFE_ID_RE.match(raw_id)
    ):
        raise HTTPException(status_code=400, detail=f"Invalid {label}: '{raw_id}'")
    return raw_id


def _parse_hex_rgb_float(color_hex: Optional[str]) -> List[float]:
    """Parse `#RRGGBB` / `#RRGGBBAA` into normalized `[r, g, b]` floats in `[0.0, 1.0]`."""
    raw = (color_hex or "#8899aa").strip().lstrip("#")
    if len(raw) in (6, 8):
        try:
            r = int(raw[0:2], 16) / 255.0
            g = int(raw[2:4], 16) / 255.0
            b = int(raw[4:6], 16) / 255.0
            return [round(r, 6), round(g, 6), round(b, 6)]
        except ValueError:
            pass
    return [round(136 / 255.0, 6), round(153 / 255.0, 6), round(170 / 255.0, 6)]


def _trimesh_to_mesh_data(tm: Any, version: int = 0) -> MeshData:
    """Extract unshared flat-shaded `[px,py,pz]` & `[nx,ny,nz]` from a `trimesh.Trimesh`."""
    verts_raw = np.asarray(tm.vertices, dtype=np.float64)
    tris = np.asarray(tm.faces, dtype=np.int64)
    if verts_raw.size == 0 or tris.size == 0:
        return MeshData(
            vertices=np.zeros((0, 3), dtype=np.float32),
            normals=np.zeros((0, 3), dtype=np.float32),
            indices=np.zeros((0,), dtype=np.uint32),
            version=int(version),
        )
    tri_pts = verts_raw[tris]  # (T, 3, 3)
    finite_mask = np.all(np.isfinite(tri_pts), axis=(1, 2))
    cross = np.cross(tri_pts[:, 1, :] - tri_pts[:, 0, :], tri_pts[:, 2, :] - tri_pts[:, 0, :])
    lengths = np.linalg.norm(cross, axis=1)
    valid = finite_mask & np.isfinite(lengths) & (lengths > 1e-12)
    if not np.any(valid):
        return MeshData(
            vertices=np.zeros((0, 3), dtype=np.float32),
            normals=np.zeros((0, 3), dtype=np.float32),
            indices=np.zeros((0,), dtype=np.uint32),
            version=int(version),
        )
    tri_pts = tri_pts[valid]
    face_normals = cross[valid] / lengths[valid, None]
    vertices = np.ascontiguousarray(tri_pts.reshape(-1, 3), dtype=np.float32)
    normals = np.ascontiguousarray(np.repeat(face_normals, 3, axis=0), dtype=np.float32)
    indices = np.arange(vertices.shape[0], dtype=np.uint32)
    return MeshData(
        vertices=vertices,
        normals=normals,
        indices=indices,
        version=int(version),
    )


def encode_link_solid_binary(solid: LinkSolid, *, version: int = 0) -> bytes:
    """Encode any `LinkSolid` (analytic, CAD STL/STEP, segmented tooling) into `<B3xII` binary format."""
    mesh_data: Optional[MeshData] = None
    if solid.visual_trimesh is not None:
        candidate = _trimesh_to_mesh_data(solid.visual_trimesh, version=version)
        if candidate.vertices.shape[0] > 0 and candidate.indices.size > 0:
            mesh_data = candidate
    if mesh_data is None:
        mesh_data = manifold_to_mesh_data(solid.manifold, version=version)
    return encode_workpiece_mesh_binary(mesh_data)


def _infer_element_code(link: Any, manifest: Any) -> str:
    extra = getattr(link, "model_extra", None) or {}
    code = extra.get("element_code")
    if isinstance(code, str) and code.strip():
        return code.strip()
    m_extra = getattr(manifest, "model_extra", None) or {}
    scene_map = m_extra.get("scene_graph_elements")
    if isinstance(scene_map, dict):
        for el_code, link_ids in scene_map.items():
            if isinstance(link_ids, list) and link.id in link_ids:
                return str(el_code)
    match = _ELEMENT_CODE_RE.match(str(link.id))
    return match.group(1) if match else ""


def _infer_scene_group(link: Any) -> str:
    extra = getattr(link, "model_extra", None) or {}
    grp = extra.get("scene_group")
    return grp.strip() if isinstance(grp, str) and grp.strip() else "GRP_CUSTOM"


def _compute_pressbrake_envelope(
    manifest: Any,
    *,
    drive_hint: Optional[Any] = None,
    stored_envelope: Optional[Dict[str, float]] = None,
) -> Dict[str, float]:
    """Derive canonical pressbrake machine envelope dimensions (mm) for Native OpenGL framing."""
    stored = stored_envelope or {}

    bending_length_mm: Optional[float] = stored.get("bendingLengthMm")
    if bending_length_mm is None:
        for link in manifest.links:
            if link.id == "E02_lower_bed" and getattr(link.geometry, "type", None) == "box":
                bending_length_mm = float(link.geometry.size[2])
                break
            if link.id == "E16_lower_vdie" and getattr(link.geometry, "type", None) == "extruded_profile":
                bending_length_mm = float(link.geometry.extrude_depth)
                break
    if bending_length_mm is None and "workpiece" in manifest.mounts:
        wp_z = float(manifest.mounts["workpiece"].origin_xyz[2])
        if wp_z > 0.0:
            bending_length_mm = 2.0 * wp_z
    if bending_length_mm is None and drive_hint is not None:
        bending_length_mm = float(drive_hint.bendingLengthMm)
    if bending_length_mm is None or bending_length_mm <= 0.0:
        bending_length_mm = 2500.0

    screw_center_mm: Optional[float] = stored.get("screwCenterDistanceMm")
    if screw_center_mm is None:
        for joint in manifest.joints:
            if joint.type == "dual_gantry_coupled" and joint.dual_gantry is not None:
                screw_center_mm = float(joint.dual_gantry.span_mm)
                break
    if screw_center_mm is None and drive_hint is not None:
        screw_center_mm = float(drive_hint.screwCenterDistanceMm)
    if screw_center_mm is None or screw_center_mm <= 0.0:
        screw_center_mm = max(300.0, bending_length_mm - 350.0)

    throat_depth_mm: Optional[float] = stored.get("throatDepthMm")
    if throat_depth_mm is None:
        for link in manifest.links:
            if (
                link.id in ("E01_side_frame_L", "E01_side_frame_R")
                and getattr(link.geometry, "type", None) == "extruded_profile"
            ):
                notch_xs = [
                    float(pt[0])
                    for pt in link.geometry.profile_xy
                    if -50.0 <= float(pt[1]) <= 300.0 and float(pt[0]) > 0.0
                ]
                if notch_xs:
                    throat_depth_mm = max(notch_xs)
                    break
    if throat_depth_mm is None or throat_depth_mm <= 0.0:
        throat_depth_mm = 350.0

    max_daylight_mm: Optional[float] = stored.get("maxDaylightMm")
    if max_daylight_mm is None and drive_hint is not None:
        max_daylight_mm = float(drive_hint.maxDaylightMm)
    if max_daylight_mm is None or max_daylight_mm <= 0.0:
        max_daylight_mm = 420.0

    max_stroke_mm: Optional[float] = stored.get("maxStrokeMm")
    if max_stroke_mm is None and drive_hint is not None:
        max_stroke_mm = float(drive_hint.maxStrokeMm)
    if max_stroke_mm is None or max_stroke_mm <= 0.0:
        max_stroke_mm = 200.0

    return {
        "bendingLengthMm": round(float(bending_length_mm), 3),
        "maxDaylightMm": round(float(max_daylight_mm), 3),
        "throatDepthMm": round(float(throat_depth_mm), 3),
        "screwCenterDistanceMm": round(float(screw_center_mm), 3),
        "maxStrokeMm": round(float(max_stroke_mm), 3),
    }


def _validate_safe_replay_file_path(raw_path: str, allowed_roots: List[Path]) -> Path:
    """Reject path traversal (`..`), excluded vendor docs, non-`.jsonl`, and out-of-root files."""
    if not raw_path or "\x00" in raw_path:
        raise HTTPException(status_code=400, detail="Invalid replay file_path")
    norm_str = raw_path.replace("\\", "/")
    parts = [seg for seg in norm_str.split("/") if seg]
    if any(seg == ".." for seg in parts):
        raise HTTPException(
            status_code=403,
            detail=f"Path traversal ('..') forbidden in replay file_path: '{raw_path}'",
        )
    low = norm_str.lower()
    if any(tok in low for tok in _EXCLUDED_PATH_TOKENS):
        raise HTTPException(
            status_code=403,
            detail=f"Access to excluded reference path forbidden: '{raw_path}'",
        )
    p = Path(raw_path).resolve()
    if p.suffix.lower() != ".jsonl":
        raise HTTPException(
            status_code=400,
            detail=f"Replay file must have .jsonl extension, got '{p.name}'",
        )
    if not any(p.is_relative_to(root.resolve()) for root in allowed_roots if root is not None):
        raise HTTPException(
            status_code=403,
            detail=f"Replay file_path outside allowed roots: '{raw_path}'",
        )
    if not p.is_file():
        raise HTTPException(status_code=404, detail=f"Replay file not found: {p}")
    return p


def register_pressbrake_routes(
    app: FastAPI,
    *,
    store: Any,
    pb_manager: Any,
    sim_subscribers: Any,
    session_registry: Any = None,
) -> None:
    """Register all modular `/api/pressbrake/*` endpoints on `app`."""
    tool_catalog = PressbrakeToolCatalog(load_defaults=True)
    replay_ctrl = PressbrakeJsonlReplayController()
    variant_envelopes: Dict[str, Dict[str, float]] = {}
    mesh_cache_lock = threading.Lock()
    mesh_bin_cache: Dict[Tuple[str, str], Tuple[weakref.ReferenceType[Any], bytes]] = {}
    hil_lock = threading.Lock()
    hil_state: Dict[str, Any] = {
        "driver": None,
        "machine_id": None,
        "poll_hz": 60.0,
        "stop_event": None,
        "thread": None,
    }
    replay_state: Dict[str, Any] = {
        "stop_event": None,
        "thread": None,
    }

    def _schedule_broadcast(
        loop: Optional[asyncio.AbstractEventLoop],
        machine_id: str,
        sim_frame: Dict[str, Any],
        mesh_bytes: Optional[bytes],
        *,
        throttle_mesh: bool = True,
    ) -> None:
        if loop is None or loop.is_closed():
            return
        if hasattr(sim_subscribers, "has_subscribers") and not sim_subscribers.has_subscribers(machine_id):
            return
        coro = sim_subscribers.broadcast(
            machine_id, sim_frame, mesh_bytes, throttle_mesh=throttle_mesh
        )
        try:
            fut = asyncio.run_coroutine_threadsafe(coro, loop)
        except RuntimeError:
            coro.close()
            return
        fut.add_done_callback(lambda f: None if f.cancelled() else f.exception())

    def _stop_hil_worker() -> None:
        with hil_lock:
            stop_ev = hil_state.get("stop_event")
            th = hil_state.get("thread")
            hil_state["stop_event"] = None
            hil_state["thread"] = None
        if stop_ev is not None:
            stop_ev.set()
        if th is not None and th.is_alive():
            th.join(timeout=1.5)

    def _stop_replay_worker() -> None:
        stop_ev = replay_state.get("stop_event")
        th = replay_state.get("thread")
        replay_state["stop_event"] = None
        replay_state["thread"] = None
        if stop_ev is not None:
            stop_ev.set()
        if th is not None and th.is_alive():
            th.join(timeout=1.5)

    def _hil_poll_worker(
        hil: PressbrakeHilModbusDriver,
        machine_id: str,
        poll_hz: float,
        stop_ev: threading.Event,
        loop: Optional[asyncio.AbstractEventLoop],
    ) -> None:
        """60 Hz background HIL thread: atomic read -> Twin ingest -> /ws/sim broadcast -> auto reverse feedback."""
        period_s = 1.0 / max(1.0, float(poll_hz))
        drv = pb_manager.get_driver(machine_id)
        last_fb_sig: Tuple[bool, bool] = (False, False)
        while not stop_ev.is_set() and hil.connected:
            t0 = time.perf_counter()
            try:
                snap = hil.read_atomic_snapshot()
                tf = hil.snapshot_to_telemetry_frame(snap)
                sim_frame, mesh_bytes = drv.ingest_telemetry(
                    tf,
                    motion_source_mode="HIL_LOOPBACK",
                )
                _schedule_broadcast(loop, machine_id, sim_frame, mesh_bytes, throttle_mesh=True)
                events = sim_frame.get("events", ())
                aopd_trip = any(
                    ev.get("level") == "GUARD_TRIP"
                    and "E12_aopd_laser_guard" in {ev.get("a"), ev.get("b")}
                    for ev in events
                )
                crit_crash = bool(sim_frame.get("has_fatal_crash"))
                sig = (aopd_trip, crit_crash)
                if (aopd_trip or crit_crash) and sig != last_fb_sig:
                    hil.send_reverse_feedback(
                        aopd_blocked=aopd_trip,
                        critical_crash=crit_crash,
                        request_stop=True,
                    )
                last_fb_sig = sig
            except Exception as exc:
                hil._last_error = str(exc)
            elapsed = time.perf_counter() - t0
            stop_ev.wait(max(0.001, period_s - elapsed))

    def _replay_play_worker(
        machine_id: str,
        stop_ev: threading.Event,
        loop: Optional[asyncio.AbstractEventLoop],
    ) -> None:
        """Background `.jsonl` playback thread paced by `sourceMonoMs` and `speed` multiplier."""
        drv = pb_manager.get_driver(machine_id)
        delay_s = replay_ctrl.compute_delay_after_cursor_s()
        while delay_s is not None and not stop_ev.is_set():
            if stop_ev.wait(delay_s):
                break
            sim_frame, mesh_bytes, delay_s = replay_ctrl.step_play_tick(drv)
            if sim_frame is None:
                break
            _schedule_broadcast(loop, machine_id, sim_frame, mesh_bytes, throttle_mesh=False)

    @app.get("/api/pressbrake/health")
    def pressbrake_health() -> Dict[str, Any]:
        return {
            "ok": True,
            "service": "machine_sim_studio.pressbrake",
            "schema_version": "1.3.0",
            "hardware_authorized": HARDWARE_AUTHORIZED,
        }

    @app.get("/api/pressbrake/machines/{machine_id}/scene-bundle")
    def get_pressbrake_scene_bundle(machine_id: str) -> Dict[str, Any]:
        _validate_safe_pressbrake_id(machine_id, "machine_id")
        bundle = store.get_bundle(machine_id)
        if bundle.manifest.machine_category != "pressbrake":
            raise HTTPException(
                status_code=404,
                detail=f"Pressbrake machine '{machine_id}' not found",
            )
        drv = pb_manager.get_driver(machine_id)
        kin_state = drv.solver.solve(enforce_limits=False)
        drive_hint = (
            bundle.pressbrake_program.drive
            if getattr(bundle, "pressbrake_program", None) is not None
            and bundle.pressbrake_program.drive is not None
            else drv.program.drive
        )
        envelope = _compute_pressbrake_envelope(
            bundle.manifest,
            drive_hint=drive_hint,
            stored_envelope=variant_envelopes.get(machine_id),
        )

        links_out: List[Dict[str, Any]] = []
        seen_ids: set[str] = set()
        for link in bundle.manifest.links:
            seen_ids.add(link.id)
            pose = kin_state.link_poses.get(link.id, np.eye(4, dtype=np.float64))
            solid = bundle.solids.get(link.id)
            color_hex = (
                solid.color_hex
                if solid is not None
                else getattr(link.geometry, "color_hex", "#8899aa")
            )
            scale = kin_state.link_scales.get(link.id, (1.0, 1.0, 1.0))
            links_out.append(
                {
                    "linkId": link.id,
                    "elementCode": _infer_element_code(link, bundle.manifest),
                    "sceneGroup": _infer_scene_group(link),
                    "visibilityGroup": link.visibility_group or "SHELL_FRAME",
                    "defaultVisibility": link.default_visibility,
                    "xrayAlpha": round(float(link.xray_alpha), 4),
                    "featureFlag": link.feature_flag,
                    "baseColorRgb": _parse_hex_rgb_float(color_hex),
                    "initialMatrix4x4": matrix_to_column_major_list(pose),
                    "initialScale": [float(scale[0]), float(scale[1]), float(scale[2])],
                    "meshUrl": f"/api/pressbrake/machines/{machine_id}/links/{link.id}/mesh.bin",
                }
            )

        if SHEET_BODY_ID not in seen_ids:
            wp_pose = kin_state.mount_poses.get("workpiece", np.eye(4, dtype=np.float64))
            links_out.append(
                {
                    "linkId": SHEET_BODY_ID,
                    "elementCode": "E22",
                    "sceneGroup": "GRP_06_WORKPIECE",
                    "visibilityGroup": "WORKPIECE",
                    "defaultVisibility": "SOLID",
                    "xrayAlpha": 0.18,
                    "featureFlag": "ALWAYS",
                    "baseColorRgb": _parse_hex_rgb_float(SHEET_COLOR_HEX),
                    "initialMatrix4x4": matrix_to_column_major_list(wp_pose),
                    "initialScale": [1.0, 1.0, 1.0],
                    "meshUrl": f"/api/pressbrake/machines/{machine_id}/links/{SHEET_BODY_ID}/mesh.bin",
                }
            )

        return {
            "machineId": bundle.manifest.machine_id,
            "displayName": bundle.manifest.display_name,
            "worldUp": bundle.manifest.world_up,
            "schemaVersion": "1.3.0",
            "axes": list(bundle.manifest.axis_mapping.keys()),
            "runtimeOptions": {
                "yFeedbackMode": bundle.manifest.runtime_options.y_feedback_mode or "WithLinearScale",
                "aopdLaserGuardInstalled": bool(
                    bundle.manifest.runtime_options.aopd_laser_guard_installed
                ),
                "defaultCameraPreset": bundle.manifest.runtime_options.default_camera_preset,
            },
            "envelope": envelope,
            "workpieceLinkId": SHEET_BODY_ID,
            "links": links_out,
        }

    @app.get("/api/pressbrake/machines/{machine_id}/links/{link_id}/mesh.bin")
    def get_pressbrake_link_mesh_binary(machine_id: str, link_id: str) -> Response:
        _validate_safe_pressbrake_id(machine_id, "machine_id")
        _validate_safe_pressbrake_id(link_id, "link_id")
        bundle = store.get_bundle(machine_id)
        if bundle.manifest.machine_category != "pressbrake":
            raise HTTPException(
                status_code=404,
                detail=f"Pressbrake machine '{machine_id}' not found",
            )

        if link_id in (SHEET_BODY_ID, WORKPIECE_STOCK_ID):
            drv = pb_manager.get_driver(machine_id)
            payload = drv.plugin.get_mesh_binary()
            return Response(
                content=payload,
                media_type="application/octet-stream",
                headers={"Cache-Control": "no-store"},
            )

        solid = bundle.solids.get(link_id)
        if solid is None:
            raise HTTPException(
                status_code=404,
                detail=f"Link '{link_id}' not found on machine '{machine_id}'",
            )

        cache_key = (machine_id, link_id)
        with mesh_cache_lock:
            cached_entry = mesh_bin_cache.get(cache_key)
            if cached_entry is not None and cached_entry[0]() is solid:
                return Response(content=cached_entry[1], media_type="application/octet-stream")

        payload = encode_link_solid_binary(solid)
        with mesh_cache_lock:
            mesh_bin_cache[cache_key] = (weakref.ref(solid), payload)
        return Response(content=payload, media_type="application/octet-stream")

    @app.post("/api/pressbrake/variants/generate")
    def generate_pressbrake_variant(req: VariantGenerateRequest) -> Dict[str, Any]:
        try:
            if req.drive is not None:
                drive = req.drive
            elif req.preset is not None:
                drive = build_preset_drive_config(
                    req.preset, bending_length_mm=req.bending_length_mm
                )
            else:
                drive = build_preset_drive_config(
                    "7axis", bending_length_mm=req.bending_length_mm
                )
            manifest = generate_pressbrake_variant_manifest(
                drive,
                calibration=req.calibration,
                throat_depth_mm=req.throat_depth_mm,
                machine_id=req.machine_id,
                display_name=req.display_name,
            )
            variant_envelopes[manifest.machine_id] = {
                "bendingLengthMm": float(drive.bendingLengthMm),
                "maxDaylightMm": float(drive.maxDaylightMm),
                "throatDepthMm": max(200.0, float(req.throat_depth_mm)),
                "screwCenterDistanceMm": float(drive.screwCenterDistanceMm),
                "maxStrokeMm": float(drive.maxStrokeMm),
            }
            persisted = False
            if req.register_in_store:
                if hasattr(pb_manager, "invalidate"):
                    pb_manager.invalidate(manifest.machine_id)
                _, persisted = store.register_manifest(manifest, persist=req.persist)
                with mesh_cache_lock:
                    stale_keys = [k for k in mesh_bin_cache if k[0] == manifest.machine_id]
                    for k in stale_keys:
                        mesh_bin_cache.pop(k, None)
            return {
                "ok": True,
                "machine_id": manifest.machine_id,
                "persisted": persisted,
                "manifest": manifest.model_dump(),
            }
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

    @app.get("/api/pressbrake/tooling/catalog")
    def get_pressbrake_tooling_catalog() -> Dict[str, Any]:
        return tool_catalog.to_dict()

    @app.post("/api/pressbrake/tooling/catalog")
    def upsert_pressbrake_tooling_catalog(req: CatalogUpsertRequest) -> Dict[str, Any]:
        try:
            profile_xy = req.profile_xy
            geom_mode: ToolGeometryMode = req.geometry_mode or "parametric"
            height_mm = req.height_mm
            if req.dxf_text:
                parsed = parse_dxf_2d_profile(req.dxf_text, role=req.kind)
                profile_xy = parsed.profile_xy
                geom_mode = "profile_2d"
                if height_mm is None:
                    height_mm = parsed.height_mm
            elif req.mesh_uri:
                geom_mode = "mesh_3d"
            elif profile_xy:
                geom_mode = "profile_2d"

            if req.kind == "punch":
                tool_p = PunchToolDef(
                    tool_id=req.tool_id,
                    name=req.name,
                    geometry_mode=geom_mode,
                    height_mm=height_mm if height_mm is not None else 120.0,
                    radius_mm=req.radius_mm,
                    angle_deg=req.angle_deg,
                    max_load_ton_per_meter=req.max_load_ton_per_meter,
                    profile_xy=profile_xy,
                    mesh_uri=req.mesh_uri,
                    color_hex=req.color_hex or "#8E9CA8",
                )
                tool_catalog.upsert_punch(tool_p)
                return {"ok": True, "kind": "punch", "tool": tool_p.model_dump()}

            tool_d = DieToolDef(
                tool_id=req.tool_id,
                name=req.name,
                geometry_mode=geom_mode,
                v_opening_mm=req.v_opening_mm if req.v_opening_mm is not None else 24.0,
                height_mm=height_mm if height_mm is not None else 60.0,
                radius_mm=req.radius_mm,
                angle_deg=req.angle_deg,
                max_load_ton_per_meter=req.max_load_ton_per_meter,
                profile_xy=profile_xy,
                mesh_uri=req.mesh_uri,
                color_hex=req.color_hex or "#7D8B99",
            )
            tool_catalog.upsert_die(tool_d)
            return {"ok": True, "kind": "die", "tool": tool_d.model_dump()}
        except (ValueError, KeyError) as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

    @app.put("/api/pressbrake/machines/{machine_id}/tooling")
    def mount_pressbrake_segmented_tooling(
        machine_id: str,
        setup: PressbrakeToolingSetup,
    ) -> Dict[str, Any]:
        bundle = store.get_bundle(machine_id)
        drv = pb_manager.get_driver(machine_id)
        z_center = (
            float(bundle.manifest.mounts["workpiece"].origin_xyz[2])
            if "workpiece" in bundle.manifest.mounts
            else 0.5 * float(setup.bed_length_mm)
        )
        try:
            upper_solid = (
                build_segmented_tooling_solid(
                    setup.upper_stations,
                    tool_catalog,
                    is_punch=True,
                    z_center_mm=z_center,
                    base_dir=bundle.machine_dir,
                )
                if setup.upper_stations
                else None
            )
            lower_solid = (
                build_segmented_tooling_solid(
                    setup.lower_stations,
                    tool_catalog,
                    is_punch=False,
                    z_center_mm=z_center,
                    base_dir=bundle.machine_dir,
                )
                if setup.lower_stations
                else None
            )
        except (KeyError, ValueError, FileNotFoundError) as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

        drv.update_tooling_solids(
            upper_punch_solid=upper_solid,
            lower_die_solid=lower_solid,
        )
        if upper_solid is not None:
            bundle.solids["E14_upper_punch"] = upper_solid
            bundle.glb_cache.pop("E14_upper_punch", None)
            with mesh_cache_lock:
                mesh_bin_cache.pop((machine_id, "E14_upper_punch"), None)
        if lower_solid is not None:
            bundle.solids["E16_lower_vdie"] = lower_solid
            bundle.glb_cache.pop("E16_lower_vdie", None)
            with mesh_cache_lock:
                mesh_bin_cache.pop((machine_id, "E16_lower_vdie"), None)

        return {
            "ok": True,
            "machine_id": machine_id,
            "upper_stations": len(setup.upper_stations),
            "lower_stations": len(setup.lower_stations),
        }

    @app.post("/api/pressbrake/machines/{machine_id}/workpiece/reset")
    def reset_pressbrake_workpiece(machine_id: str) -> Dict[str, Any]:
        drv = pb_manager.get_driver(machine_id)
        return drv.reset_workpiece()

    @app.post("/api/pressbrake/machines/{machine_id}/workpiece/step/{bend_index}")
    def commit_pressbrake_workpiece_step(
        machine_id: str,
        bend_index: int,
        req: Optional[StepCommitRequest] = None,
    ) -> Dict[str, Any]:
        drv = pb_manager.get_driver(machine_id)
        body = req or StepCommitRequest()
        return drv.commit_step(
            bend_index,
            side=body.side,
            flip_part=body.flip_part,
            next_rear_flange_mm=body.next_rear_flange_mm,
            next_front_flange_mm=body.next_front_flange_mm,
            direction=body.direction,
        )

    @app.post("/api/pressbrake/hil/connect")
    async def hil_connect(req: HilConnectRequest) -> Dict[str, Any]:
        # Hard safety invariant: hardware_authorized=False -> non-loopback ALWAYS HTTP 403!
        if not HARDWARE_AUTHORIZED and not is_loopback_host(req.host):
            raise HTTPException(
                status_code=403,
                detail=(
                    f"Blocked HIL Modbus TCP connection to non-loopback host '{req.host}' "
                    "(hardware_authorized=False; loopback 127.0.0.1/::1 only)."
                ),
            )
        # Verify machine driver exists before opening Modbus connection
        pb_manager.get_driver(req.machine_id)
        try:
            hil = PressbrakeHilModbusDriver(
                host=req.host,
                port=req.port,
                unit_id=req.unit_id,
                allow_live_hardware=False,
                feedback_mode=req.feedback_mode,
                virtual_plc_bridge_url=req.virtual_plc_bridge_url,
                bridge_session_token=req.bridge_session_token,
            )
            await asyncio.to_thread(hil.connect)
        except PermissionError as exc:
            raise HTTPException(status_code=403, detail=str(exc)) from exc
        except OSError as exc:
            raise HTTPException(status_code=502, detail=f"HIL connect failed: {exc}") from exc

        await asyncio.to_thread(_stop_hil_worker)
        loop = asyncio.get_running_loop()
        stop_ev = threading.Event()
        worker = threading.Thread(
            target=_hil_poll_worker,
            args=(hil, req.machine_id, req.poll_hz, stop_ev, loop),
            name=f"pb-hil-{req.machine_id}",
            daemon=True,
        )
        with hil_lock:
            prev = hil_state.get("driver")
            if prev is not None:
                prev.disconnect()
            hil_state["driver"] = hil
            hil_state["machine_id"] = req.machine_id
            hil_state["poll_hz"] = float(req.poll_hz)
            hil_state["stop_event"] = stop_ev
            hil_state["thread"] = worker
            worker.start()
            return {
                **hil.status_dict(),
                "machine_id": req.machine_id,
                "poll_hz": float(req.poll_hz),
            }

    @app.post("/api/pressbrake/hil/disconnect")
    async def hil_disconnect() -> Dict[str, Any]:
        await asyncio.to_thread(_stop_hil_worker)
        with hil_lock:
            prev = hil_state.get("driver")
            if prev is not None:
                prev.disconnect()
            hil_state["driver"] = None
            hil_state["machine_id"] = None
        return {"connected": False, "hardware_authorized": HARDWARE_AUTHORIZED}

    @app.get("/api/pressbrake/hil/status")
    def hil_status() -> Dict[str, Any]:
        with hil_lock:
            drv = hil_state.get("driver")
            if drv is None:
                return {"connected": False, "hardware_authorized": HARDWARE_AUTHORIZED}
            return {
                **drv.status_dict(),
                "machine_id": hil_state.get("machine_id"),
                "poll_hz": hil_state.get("poll_hz", 60.0),
            }

    @app.post("/api/pressbrake/replay/load")
    async def replay_load(req: ReplayLoadRequest) -> Dict[str, Any]:
        await asyncio.to_thread(_stop_replay_worker)
        try:
            if req.jsonl_text is not None:
                return replay_ctrl.load_jsonl_text(
                    req.jsonl_text, source_label=req.source_label
                )
            if req.file_path is not None:
                allowed_roots: List[Path] = [Path(tempfile.gettempdir())]
                if getattr(store, "machines_dir", None) is not None:
                    allowed_roots.append(Path(store.machines_dir))
                safe_path = _validate_safe_replay_file_path(req.file_path, allowed_roots)
                return replay_ctrl.load_jsonl_file(safe_path)
            raise ValueError("Provide either 'jsonl_text' or 'file_path'")
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

    @app.post("/api/pressbrake/replay/control")
    async def replay_control(req: ReplayControlRequest) -> Dict[str, Any]:
        drv = pb_manager.get_driver(req.machine_id)
        if req.action in ("pause", "seek", "step", "jump_to_fault", "play"):
            await asyncio.to_thread(_stop_replay_worker)
        try:
            res, mesh_bytes = await asyncio.to_thread(
                replay_ctrl.control_with_mesh,
                req.action,
                driver=drv,
                index=req.index,
                delta=req.delta,
                multiplier=req.multiplier,
            )
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

        sim_frame = res.get("sim_frame")
        if sim_frame is not None:
            await sim_subscribers.broadcast(
                req.machine_id, sim_frame, mesh_bytes, throttle_mesh=False
            )

        if req.action == "play" and res.get("playing"):
            loop = asyncio.get_running_loop()
            stop_ev = threading.Event()
            worker = threading.Thread(
                target=_replay_play_worker,
                args=(req.machine_id, stop_ev, loop),
                name=f"pb-replay-{req.machine_id}",
                daemon=True,
            )
            replay_state["stop_event"] = stop_ev
            replay_state["thread"] = worker
            worker.start()

        return res

    register_pressbrake_v2_routes(
        app,
        pb_manager=pb_manager,
        sim_subscribers=sim_subscribers,
    )
