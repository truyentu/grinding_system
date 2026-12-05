"""Modular FastAPI Router for Shared Pressbrake Platform v1.3.0 (`M4-U3` §3.8).

Exposes all `/api/pressbrake/*` endpoints cleanly outside `server/app.py`:
- `GET  /api/pressbrake/health`
- `POST /api/pressbrake/variants/generate`
- `GET  /api/pressbrake/tooling/catalog`
- `POST /api/pressbrake/tooling/catalog`
- `PUT  /api/pressbrake/machines/{machine_id}/tooling`
- `POST /api/pressbrake/machines/{machine_id}/workpiece/reset`
- `POST /api/pressbrake/machines/{machine_id}/workpiece/step/{bend_index}`
- `POST /api/pressbrake/hil/connect`
- `POST /api/pressbrake/hil/disconnect`
- `GET  /api/pressbrake/hil/status`
- `POST /api/pressbrake/replay/load`
- `POST /api/pressbrake/replay/control`
"""

from __future__ import annotations

import threading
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
    hil_state: Dict[str, Any] = {"driver": None, "machine_id": None}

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
    def hil_connect(req: HilConnectRequest) -> Dict[str, Any]:
        # Hard safety invariant: hardware_authorized=False -> non-loopback ALWAYS HTTP 403!
        if not HARDWARE_AUTHORIZED and not is_loopback_host(req.host):
            raise HTTPException(
                status_code=403,
                detail=(
                    f"Blocked HIL Modbus TCP connection to non-loopback host '{req.host}' "
                    "(hardware_authorized=False; loopback 127.0.0.1/::1 only)."
                ),
            )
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
            hil.connect()
        except PermissionError as exc:
            raise HTTPException(status_code=403, detail=str(exc)) from exc
        except OSError as exc:
            raise HTTPException(status_code=502, detail=f"HIL connect failed: {exc}") from exc

        with hil_lock:
            prev = hil_state.get("driver")
            if prev is not None:
                prev.disconnect()
            hil_state["driver"] = hil
            hil_state["machine_id"] = req.machine_id
            return {**hil.status_dict(), "machine_id": req.machine_id}

    @app.post("/api/pressbrake/hil/disconnect")
    def hil_disconnect() -> Dict[str, Any]:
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
            return {**drv.status_dict(), "machine_id": hil_state.get("machine_id")}

    @app.post("/api/pressbrake/replay/load")
    def replay_load(req: ReplayLoadRequest) -> Dict[str, Any]:
        try:
            if req.jsonl_text is not None:
                return replay_ctrl.load_jsonl_text(
                    req.jsonl_text, source_label=req.source_label
                )
            if req.file_path is not None:
                p = Path(req.file_path)
                if not p.is_file():
                    raise HTTPException(status_code=404, detail=f"Replay file not found: {p}")
                return replay_ctrl.load_jsonl_file(p)
            raise ValueError("Provide either 'jsonl_text' or 'file_path'")
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

    @app.post("/api/pressbrake/replay/control")
    def replay_control(req: ReplayControlRequest) -> Dict[str, Any]:
        drv = pb_manager.get_driver(req.machine_id)
        try:
            return replay_ctrl.control(
                req.action,
                driver=drv,
                index=req.index,
                delta=req.delta,
                multiplier=req.multiplier,
            )
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
