"""Modular FastAPI Router for Shared Pressbrake Platform v1.3.0 (`M4-U3` §3.8).

Exposes all `/api/pressbrake/*` endpoints cleanly outside `server/app.py`:
- `GET  /api/pressbrake/health`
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
import tempfile
import threading
import time
from pathlib import Path
from typing import Any, Dict, List, Literal, Optional, Tuple

from fastapi import FastAPI, HTTPException
from pydantic import BaseModel, ConfigDict, Field

from machine_sim.builder.pressbrake_variant_generator import (
    PressbrakePresetName,
    build_preset_drive_config,
    generate_pressbrake_variant_manifest,
)
from machine_sim.drivers.pressbrake_hil_driver import (
    FeedbackMode,
    PressbrakeHilModbusDriver,
)
from machine_sim.drivers.pressbrake_replay import (
    PressbrakeJsonlReplayController,
    ReplayAction,
)
from machine_sim.drivers.pressbrake_telemetry import (
    MachineCalibrationLimitsDto,
    MachineDriveConfigDto,
)
from machine_sim.drivers.smc606_bridge import is_loopback_host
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
            persisted = False
            if req.register_in_store:
                _, persisted = store.register_manifest(manifest, persist=req.persist)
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
        if lower_solid is not None:
            bundle.solids["E16_lower_vdie"] = lower_solid
            bundle.glb_cache.pop("E16_lower_vdie", None)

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
