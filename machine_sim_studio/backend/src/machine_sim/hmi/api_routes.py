"""FastAPI Route Registration for `M18` Operator Touch HMI, Register Map Export & Commissioning Pack."""

from __future__ import annotations

import asyncio
from dataclasses import dataclass
import threading
from typing import Any, Dict, Optional, Tuple

from fastapi import FastAPI, HTTPException, Response
from pydantic import BaseModel, ConfigDict, Field, ValidationError

from machine_sim.cam.endface_synthesizer import Smc606MotionPlan
from machine_sim.certification.grinder_cert_gate import GrinderCertificationReport
from machine_sim.gcode import MachineStepsDocument, compile_gcode_to_msteps
from machine_sim.hmi.air_cut import (
    AirCutDryRunConfig,
    AirCutDryRunPackage,
    compile_air_cut_dry_run,
    compile_non_grinder_air_cut_dry_run,
)
from machine_sim.hmi.commissioning_pack import (
    CommissioningPackConfig,
    generate_smc600_commissioning_pack,
)
from machine_sim.hmi.default_profiles import (
    build_default_operator_hmi_profile,
    evaluate_hmi_dualwheel_micrometer_calibration,
)
from machine_sim.hmi.pin_auth import (
    hash_engineer_pin,
    verify_engineer_pin,
)
from machine_sim.hmi.register_map_exporter import (
    export_operator_hmi_register_map,
    render_register_map_csv,
    render_register_map_markdown,
)
from machine_sim.hmi.schema import OperatorHmiProfile, OperatorHmiStore


class VerifyPinRequest(BaseModel):
    model_config = ConfigDict(extra="ignore")

    pin: str = ""


class UpdateOperatorHmiRequest(BaseModel):
    model_config = ConfigDict(extra="ignore")

    profile: Dict[str, Any]
    engineer_pin: str = ""
    new_engineer_pin: Optional[str] = None
    persist: bool = False


class ResetOperatorHmiRequest(BaseModel):
    model_config = ConfigDict(extra="ignore")

    engineer_pin: str = ""
    persist: bool = False


class CalibrateDualWheelMicrometerRequest(BaseModel):
    model_config = ConfigDict(extra="ignore")

    engineer_pin: str = ""
    wheel1_measured_diameter_mm: float = Field(default=120.0, gt=40.0, le=250.0)
    wheel2_measured_diameter_mm: float = Field(default=125.0, gt=40.0, le=250.0)
    wheel2_measured_width_mm: float = Field(default=10.0, gt=3.0, le=25.0)
    spacer_measured_width_mm: float = Field(default=4.5, ge=1.0, le=20.0)
    wheel1_bevel_angle_deg: float = Field(default=44.53, ge=15.0, le=75.0)
    min_collet_clearance_mm: float = Field(default=2.0, gt=0.0, le=20.0)
    check_helical_od_envelope: bool = True
    apply_to_profile: bool = True
    persist: bool = False


class GenerateCommissioningPackRequest(BaseModel):
    model_config = ConfigDict(extra="ignore")

    linear_jog_test_mm: float = Field(default=1.0, gt=0.05, le=50.0)
    rotary_jog_test_deg: float = Field(default=5.0, gt=0.1, le=90.0)
    sensor_wiring_polarity: str = "NC"
    air_cut_enabled: bool = False
    air_cut_z_offset_mm: float = Field(default=15.0, ge=0.0, le=250.0)
    air_cut_x_retract_mm: float = Field(default=20.0, ge=0.0, le=250.0)
    force_spindle_off: bool = True
    sync_air_cut_to_session: bool = False
    smc606_plan: Optional[Dict[str, Any]] = None
    certification_report: Optional[Dict[str, Any]] = None
    gcode_text: Optional[str] = None
    allow_live_hardware: bool = False


@dataclass
class CachedCommissioningArtifacts:
    program_stem: str
    bas_bytes: bytes
    checklist_md_bytes: bytes
    checklist_json_bytes: bytes
    air_cut_nc_bytes: bytes = b""
    air_cut_bas_bytes: bytes = b""
    air_cut_pvt_bytes: bytes = b""


class CommissioningArtifactCache:
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._items: Dict[str, CachedCommissioningArtifacts] = {}

    def put(self, machine_id: str, item: CachedCommissioningArtifacts) -> None:
        with self._lock:
            self._items[machine_id] = item

    def get(self, machine_id: str) -> Optional[CachedCommissioningArtifacts]:
        with self._lock:
            return self._items.get(machine_id)


def register_operator_hmi_routes(
    app: FastAPI,
    *,
    store: Any,
    cert_artifact_cache: Any,
    program_manager: Any,
    session_registry: Any,
    sim_subscribers: Any,
) -> OperatorHmiStore:
    """Register all M18 Operator HMI, Register Map, Wheel Calibration & Commissioning endpoints."""
    hmi_store = OperatorHmiStore(default_builder=build_default_operator_hmi_profile)
    comm_cache = CommissioningArtifactCache()

    @app.get("/api/machines/{machine_id}/operator-hmi")
    def get_operator_hmi_profile(machine_id: str) -> Dict[str, Any]:
        bundle = store.get_bundle(machine_id)
        base_manifest = bundle.base_manifest or bundle.manifest
        prof = hmi_store.get_profile(base_manifest)
        return prof.model_dump(mode="json")

    @app.post("/api/machines/{machine_id}/operator-hmi/verify-pin")
    def post_verify_operator_hmi_pin(
        machine_id: str, body: VerifyPinRequest
    ) -> Dict[str, Any]:
        bundle = store.get_bundle(machine_id)
        base_manifest = bundle.base_manifest or bundle.manifest
        prof = hmi_store.get_profile(base_manifest)
        ok = verify_engineer_pin(body.pin, prof.engineer_pin_sha256)
        return {"machine_id": bundle.machine_id, "valid": ok}

    @app.put("/api/machines/{machine_id}/operator-hmi")
    def put_operator_hmi_profile(
        machine_id: str, body: UpdateOperatorHmiRequest
    ) -> Dict[str, Any]:
        bundle = store.get_bundle(machine_id)
        base_manifest = bundle.base_manifest or bundle.manifest
        current_prof = hmi_store.get_profile(base_manifest)

        if not verify_engineer_pin(body.engineer_pin, current_prof.engineer_pin_sha256):
            raise HTTPException(
                status_code=403,
                detail="Invalid or missing Engineer PIN for Operator HMI configuration update.",
            )

        raw_prof = dict(body.profile)
        raw_prof["machine_id"] = bundle.machine_id
        if body.new_engineer_pin is not None and body.new_engineer_pin != "":
            try:
                raw_prof["engineer_pin_sha256"] = hash_engineer_pin(body.new_engineer_pin)
            except ValueError as exc:
                raise HTTPException(status_code=400, detail=str(exc)) from exc
        else:
            # Preserve active PIN hash unless explicitly rotated
            raw_prof["engineer_pin_sha256"] = current_prof.engineer_pin_sha256

        try:
            validated = OperatorHmiProfile.model_validate(raw_prof)
            # Also confirm 1:1 export non-overlap against system registers
            _ = export_operator_hmi_register_map(validated, manifest=base_manifest)
            saved = hmi_store.set_profile(
                base_manifest, validated, persist=bool(body.persist)
            )
        except (ValidationError, ValueError) as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

        return {
            "machine_id": bundle.machine_id,
            "persisted": bool(body.persist),
            "profile": saved.model_dump(mode="json"),
        }

    @app.post("/api/machines/{machine_id}/operator-hmi/reset-default")
    def post_reset_operator_hmi_profile(
        machine_id: str, body: ResetOperatorHmiRequest
    ) -> Dict[str, Any]:
        bundle = store.get_bundle(machine_id)
        base_manifest = bundle.base_manifest or bundle.manifest
        current_prof = hmi_store.get_profile(base_manifest)
        if not verify_engineer_pin(body.engineer_pin, current_prof.engineer_pin_sha256):
            raise HTTPException(
                status_code=403,
                detail="Invalid or missing Engineer PIN for Operator HMI reset.",
            )
        reset_prof = hmi_store.reset_profile(base_manifest, persist=bool(body.persist))
        return {
            "machine_id": bundle.machine_id,
            "persisted": bool(body.persist),
            "profile": reset_prof.model_dump(mode="json"),
        }

    @app.post("/api/machines/{machine_id}/operator-hmi/calibrate-wheels")
    def post_calibrate_dualwheel_micrometer(
        machine_id: str, body: CalibrateDualWheelMicrometerRequest
    ) -> Dict[str, Any]:
        bundle = store.get_bundle(machine_id)
        base_manifest = bundle.base_manifest or bundle.manifest
        current_prof = hmi_store.get_profile(base_manifest)

        if not verify_engineer_pin(body.engineer_pin, current_prof.engineer_pin_sha256):
            raise HTTPException(
                status_code=403,
                detail="Engineer PIN required to calibrate wheel diameters & spacer gap.",
            )

        try:
            eval_res = evaluate_hmi_dualwheel_micrometer_calibration(
                base_manifest,
                wheel1_measured_diameter_mm=body.wheel1_measured_diameter_mm,
                wheel2_measured_diameter_mm=body.wheel2_measured_diameter_mm,
                wheel2_measured_width_mm=body.wheel2_measured_width_mm,
                spacer_measured_width_mm=body.spacer_measured_width_mm,
                wheel1_bevel_angle_deg=body.wheel1_bevel_angle_deg,
                min_collet_clearance_mm=body.min_collet_clearance_mm,
                check_helical_od_envelope=body.check_helical_od_envelope,
                machine_dir=bundle.machine_dir,
            )
        except (ValueError, ValidationError) as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

        if body.apply_to_profile:
            upd_map = {
                "wheel1_measured_diameter_mm": body.wheel1_measured_diameter_mm,
                "wheel2_measured_diameter_mm": body.wheel2_measured_diameter_mm,
                "wheel2_measured_width_mm": body.wheel2_measured_width_mm,
                "spacer_measured_width_mm": body.spacer_measured_width_mm,
                "wheel1_bevel_angle_deg": body.wheel1_bevel_angle_deg,
            }
            raw_p = current_prof.model_dump(mode="python")
            for grp in raw_p.get("parameter_groups", []):
                for fld in grp.get("fields", []):
                    fid = fld.get("field_id")
                    if fid in upd_map:
                        lo = fld.get("min_value")
                        hi = fld.get("max_value")
                        val = float(upd_map[fid])
                        if (lo is None or val >= float(lo)) and (hi is None or val <= float(hi)):
                            fld["default_value"] = val
            try:
                updated_prof = OperatorHmiProfile.model_validate(raw_p)
                hmi_store.set_profile(
                    base_manifest, updated_prof, persist=bool(body.persist)
                )
            except (ValidationError, ValueError):
                pass

        return eval_res.model_dump(mode="json")

    @app.get("/api/machines/{machine_id}/operator-hmi/register-map/{format_kind}")
    def get_operator_hmi_register_map(
        machine_id: str, format_kind: str
    ) -> Response:
        bundle = store.get_bundle(machine_id)
        base_manifest = bundle.base_manifest or bundle.manifest
        prof = hmi_store.get_profile(base_manifest)
        doc = export_operator_hmi_register_map(prof, manifest=base_manifest)

        fmt = format_kind.strip().lower()
        stem = f"{bundle.machine_id}_weintek_mcgs_register_map"
        if fmt == "json":
            return Response(
                content=(doc.model_dump_json(indent=2) + "\n").encode("utf-8"),
                media_type="application/json",
                headers={"Content-Disposition": f'attachment; filename="{stem}.json"'},
            )
        if fmt == "csv":
            csv_txt = render_register_map_csv(doc)
            return Response(
                content=csv_txt.encode("utf-8"),
                media_type="text/csv; charset=utf-8",
                headers={"Content-Disposition": f'attachment; filename="{stem}.csv"'},
            )
        if fmt in ("markdown", "md"):
            md_txt = render_register_map_markdown(doc)
            return Response(
                content=md_txt.encode("utf-8"),
                media_type="text/markdown; charset=utf-8",
                headers={"Content-Disposition": f'attachment; filename="{stem}.md"'},
            )
        raise HTTPException(
            status_code=400,
            detail=f"Unsupported register-map format '{format_kind}'. Expected json, csv, or markdown.",
        )

    @app.post("/api/machines/{machine_id}/commissioning/generate")
    async def post_generate_commissioning_pack(
        machine_id: str, body: GenerateCommissioningPackRequest
    ) -> Dict[str, Any]:
        if body.allow_live_hardware:
            raise HTTPException(
                status_code=403,
                detail="Live hardware execution is strictly forbidden (allow_live_hardware=False required).",
            )
        bundle = store.get_bundle(machine_id)
        base_manifest = bundle.base_manifest or bundle.manifest

        polarity = "NO" if str(body.sensor_wiring_polarity).strip().upper() == "NO" else "NC"
        try:
            comm_cfg = CommissioningPackConfig(
                linear_jog_test_mm=body.linear_jog_test_mm,
                rotary_jog_test_deg=body.rotary_jog_test_deg,
                sensor_wiring_polarity=polarity,  # type: ignore[arg-type]
            )
            air_cfg = (
                AirCutDryRunConfig(
                    air_cut_z_offset_mm=body.air_cut_z_offset_mm,
                    air_cut_x_retract_mm=body.air_cut_x_retract_mm,
                    force_spindle_off=body.force_spindle_off,
                )
                if body.air_cut_enabled
                else None
            )
        except (ValidationError, ValueError) as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

        plan_opt: Optional[Smc606MotionPlan] = None
        cert_opt: Optional[GrinderCertificationReport] = None
        nc_str = body.gcode_text or ""
        use_non_grinder_air_cut = False

        if body.air_cut_enabled:
            if body.smc606_plan is not None and body.certification_report is not None:
                try:
                    plan_opt = Smc606MotionPlan.model_validate(body.smc606_plan)
                    cert_opt = GrinderCertificationReport.model_validate(
                        body.certification_report
                    )
                except (ValidationError, ValueError) as exc:
                    raise HTTPException(status_code=400, detail=str(exc)) from exc
            else:
                cached = cert_artifact_cache.get(bundle.machine_id)
                if cached is not None and cached.smc606_bytes and cached.json_bytes:
                    plan_opt = Smc606MotionPlan.model_validate_json(cached.smc606_bytes)
                    cert_opt = GrinderCertificationReport.model_validate_json(cached.json_bytes)
                    if not nc_str and cached.nc_bytes:
                        nc_str = cached.nc_bytes.decode("utf-8", errors="replace")
                elif base_manifest.machine_category != "grinder":
                    use_non_grinder_air_cut = True
                else:
                    raise HTTPException(
                        status_code=404,
                        detail=(
                            f"No synthesized CAM plan cached for '{bundle.machine_id}' to transform into Air-Cut. "
                            "Synthesize a CAM cycle first or disable air_cut_enabled."
                        ),
                    )

        active_prog_tuple = program_manager.get_program(bundle.machine_id)
        active_prog_frames = active_prog_tuple[1] if active_prog_tuple is not None else None
        active_manifest_ovr = program_manager.get_manifest_override(bundle.machine_id)
        eff_manifest_for_air = active_manifest_ovr or bundle.manifest

        def _exec_all() -> Tuple[Any, Optional[AirCutDryRunPackage]]:
            c_pack = generate_smc600_commissioning_pack(
                base_manifest,
                config=comm_cfg,
                machine_dir=bundle.machine_dir,
                allow_live_hardware=False,
            )
            a_pack: Optional[AirCutDryRunPackage] = None
            if air_cfg is not None:
                if plan_opt is not None and cert_opt is not None:
                    a_pack = compile_air_cut_dry_run(
                        manifest=eff_manifest_for_air,
                        motion_plan=plan_opt,
                        certification_report=cert_opt,
                        gcode_text=nc_str,
                        workpiece_solid=bundle.workpiece_solid,
                        config=air_cfg,
                        machine_dir=bundle.machine_dir,
                        allow_live_hardware=False,
                    )
                elif use_non_grinder_air_cut:
                    a_pack = compile_non_grinder_air_cut_dry_run(
                        manifest=eff_manifest_for_air,
                        cycle_data=bundle.cycle_data,
                        pressbrake_program=bundle.pressbrake_program,
                        active_frames=active_prog_frames,
                        workpiece_solid=bundle.workpiece_solid,
                        config=air_cfg,
                        machine_dir=bundle.machine_dir,
                        allow_live_hardware=False,
                    )
            return c_pack, a_pack

        try:
            c_pack_obj, air_pack_opt = await asyncio.to_thread(_exec_all)
        except PermissionError as exc:
            raise HTTPException(status_code=403, detail=str(exc)) from exc
        except (ValueError, ValidationError) as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

        air_bas_b = b""
        air_pvt_b = b""
        air_nc_b = b""
        if air_pack_opt is not None:
            air_nc_b = air_pack_opt.air_cut_gcode.encode("utf-8")
            if air_pack_opt.pvt_package is not None:
                air_bas_b = air_pack_opt.pvt_package.basic_source.encode("utf-8")
                air_pvt_b = air_pack_opt.pvt_package.pvt_json_text.encode("utf-8")
            elif air_pack_opt.basic_package is not None:
                air_bas_b = air_pack_opt.basic_package.basic_source.encode("utf-8")
            elif air_pack_opt.standalone_basic_source:
                air_bas_b = air_pack_opt.standalone_basic_source.encode("utf-8")

        comm_cache.put(
            bundle.machine_id,
            CachedCommissioningArtifacts(
                program_stem=c_pack_obj.program_name,
                bas_bytes=c_pack_obj.basic_source.encode("utf-8"),
                checklist_md_bytes=c_pack_obj.checklist_markdown.encode("utf-8"),
                checklist_json_bytes=c_pack_obj.checklist_json.encode("utf-8"),
                air_cut_nc_bytes=air_nc_b,
                air_cut_bas_bytes=air_bas_b,
                air_cut_pvt_bytes=air_pvt_b,
            ),
        )

        if (
            body.sync_air_cut_to_session
            and air_pack_opt is not None
            and (air_pack_opt.frames or air_pack_opt.pressbrake_frames)
        ):
            sessions = session_registry.sessions_for_machine(bundle.machine_id)
            bcast_frame: Optional[Dict[str, Any]] = None
            if base_manifest.machine_category == "pressbrake" and air_pack_opt.pressbrake_frames:
                for idx_s, sess in enumerate(sessions):
                    if sess.pb_driver is not None:
                        sess.pb_driver.cycle_frames = list(air_pack_opt.pressbrake_frames)
                        sess.pb_cursor = 0
                    if idx_s == 0:
                        bcast_frame = sess.snapshot("Safe Air-Cut Loaded")
            else:
                try:
                    comp_res = await asyncio.to_thread(
                        compile_gcode_to_msteps,
                        air_pack_opt.air_cut_gcode,
                        eff_manifest_for_air,
                        program_name=f"{air_pack_opt.program_name}.nc",
                        touch_off_workpiece_tip=False,
                        workpiece_solid=bundle.workpiece_solid,
                    )
                    msteps_doc = comp_res.msteps_doc
                except ValueError:
                    msteps_doc = MachineStepsDocument(
                        machine_id=bundle.machine_id,
                        program_name=f"{air_pack_opt.program_name}.nc",
                        steps=[],
                    )
                init_pock, init_tid = program_manager.get_initial_tool(bundle.machine_id)
                program_manager.set_program(
                    bundle.machine_id,
                    msteps_doc,
                    air_pack_opt.frames,
                    f"{air_pack_opt.program_name}.nc",
                    manifest_override=active_manifest_ovr,
                    initial_pocket=init_pock,
                    initial_tool_id=init_tid,
                )
                for idx_s, sess in enumerate(sessions):
                    sess.load_machine(bundle.machine_id)
                    if idx_s == 0:
                        bcast_frame = sess.snapshot("Safe Air-Cut Loaded")

            if bcast_frame is not None:
                await sim_subscribers.broadcast(
                    bundle.machine_id, bcast_frame, None, throttle_mesh=False
                )

        return {
            "machine_id": bundle.machine_id,
            "review_only": 1,
            "allow_live_hardware": False,
            "commissioning_pack": c_pack_obj.to_summary_dict(),
            "air_cut_summary": (
                air_pack_opt.to_summary_dict() if air_pack_opt is not None else None
            ),
        }

    @app.get("/api/machines/{machine_id}/commissioning/latest/{artifact_kind}")
    def get_latest_commissioning_artifact(
        machine_id: str, artifact_kind: str
    ) -> Response:
        bundle = store.get_bundle(machine_id)
        cached = comm_cache.get(bundle.machine_id)
        if cached is None:
            raise HTTPException(
                status_code=404,
                detail=f"No commissioning pack cached for machine '{bundle.machine_id}'",
            )
        kind = artifact_kind.strip().lower()
        if kind in ("bas", "basic"):
            return Response(
                content=cached.bas_bytes,
                media_type="text/plain; charset=utf-8",
                headers={
                    "Content-Disposition": f'attachment; filename="{cached.program_stem}.bas"'
                },
            )
        if kind in ("checklist_md", "md", "markdown"):
            return Response(
                content=cached.checklist_md_bytes,
                media_type="text/markdown; charset=utf-8",
                headers={
                    "Content-Disposition": f'attachment; filename="{cached.program_stem}.checklist.md"'
                },
            )
        if kind in ("checklist_json", "json"):
            return Response(
                content=cached.checklist_json_bytes,
                media_type="application/json",
                headers={
                    "Content-Disposition": f'attachment; filename="{cached.program_stem}.checklist.json"'
                },
            )
        if kind == "air_cut_nc":
            if not cached.air_cut_nc_bytes:
                raise HTTPException(status_code=404, detail="Air-Cut .nc artifact not generated.")
            return Response(
                content=cached.air_cut_nc_bytes,
                media_type="text/plain; charset=utf-8",
                headers={
                    "Content-Disposition": f'attachment; filename="{bundle.machine_id}_aircut.nc"'
                },
            )
        if kind == "air_cut_bas":
            if not cached.air_cut_bas_bytes:
                raise HTTPException(status_code=404, detail="Air-Cut .bas artifact not generated.")
            return Response(
                content=cached.air_cut_bas_bytes,
                media_type="text/plain; charset=utf-8",
                headers={
                    "Content-Disposition": f'attachment; filename="{bundle.machine_id}_aircut.bas"'
                },
            )
        if kind == "air_cut_pvt":
            if not cached.air_cut_pvt_bytes:
                raise HTTPException(
                    status_code=404,
                    detail="Air-Cut .pvt.json artifact unavailable (requires helical/swept cycle).",
                )
            return Response(
                content=cached.air_cut_pvt_bytes,
                media_type="application/json",
                headers={
                    "Content-Disposition": f'attachment; filename="{bundle.machine_id}_aircut.pvt.json"'
                },
            )
        raise HTTPException(
            status_code=400,
            detail=f"Unsupported commissioning artifact_kind '{artifact_kind}'.",
        )

    return hmi_store
