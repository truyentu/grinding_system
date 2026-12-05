"""FastAPI REST + 60 Hz WebSocket `/ws/sim` & `/ws/telemetry` backend conforming to Wire Protocol v1.1 (M2/M3/M4/M5).

Endpoints:
- GET  /api/machines
- GET  /api/machines/{machine_id}
- PUT  /api/machines/{machine_id}/manifest
- GET  /api/machines/{machine_id}/urdf
- POST /api/machines/import-urdf
- GET  /api/machines/{machine_id}/meshes/{body_id}.glb
- POST /api/machines/{machine_id}/metrology/slice
- POST /api/machines/{machine_id}/program
- POST /api/machines/{machine_id}/telemetry
- GET  /api/bridge/smc606/status
- POST /api/bridge/smc606/connect
- POST /api/bridge/smc606/disconnect
- WS   /ws/sim  (SimStateFrame v1.1 @ ~60 Hz JSON + 10-20 Hz binary 0x01 stock/E22 mesh)
- WS   /ws/telemetry (25-60 Hz .NET Pressbrake.Core TelemetryFrame -> /ws/sim broadcast)

Safety Invariant:
`set_visibility_state` records UI display preferences ONLY and NEVER disables
or skips collision checks on hidden/X-rayed links.
"""

from __future__ import annotations

import asyncio
import base64
import binascii
from contextlib import asynccontextmanager
import json
import math
import re
import shutil
import sys
import tempfile
import threading
import time
import weakref
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, AsyncIterator, Awaitable, Callable, Dict, List, Mapping, Optional, Set, Tuple, Union

import numpy as np
from fastapi import FastAPI, HTTPException, Query, Request, Response, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, ConfigDict, Field, ValidationError

from machine_sim.builder import (
    DEFAULT_MAX_FACES,
    apply_assembly_operation,
    attach_imported_cad_link,
    clone_machine_package,
    create_blank_manifest,
    export_msim_archive,
    import_cad_bytes,
    import_msim_archive,
)
from machine_sim.cam import (
    BallNoseCamParams,
    BallNoseCycleMode,
    DualWheelDressingCalibration,
    EndfaceCamParams,
    EndGeometryMode,
    FlutingCycleMode,
    FlutingFromSolidParams,
    HelicalCycleMode,
    HelicalRegrindParams,
    MrAe20DualWheelCamParams,
    MrAe20DualWheelCycleMode,
    MrAe20MountingUncertainty,
    Smc606MotionPlan,
    compile_smc600_basic_package,
    compile_smc600_pvt_package,
    render_smc600_bench_sil_markdown,
    render_smc600_pvt_bench_sil_markdown,
    run_mr_ae20_dualwheel_sil,
    run_smc600_bench_sil_qualification,
    run_smc600_pvt_bench_sil,
    run_smc606_closed_loop_sil,
    synthesize_ballnose_5axis_cam,
    synthesize_endface_cam,
    synthesize_fluting_from_solid_cam,
    synthesize_helical_regrind_cam,
    synthesize_mr_ae20_dualwheel_cam,
)
from machine_sim.cam.smc600_basic_post import LatchFamily
from machine_sim.certification.grinder_cert_gate import GrinderCertificationReport
from machine_sim.certification import (
    CertificationTargets,
    DEFAULT_WORKSPACE_TOOL_LIB_DIR,
    DEFAULT_WORKSPACE_WHEEL_LIB_DIR,
    DatumMode,
    GrinderToolRecipe,
    GrinderWheelRecipe,
    load_workspace_tool_recipes,
    load_workspace_wheel_recipes,
    run_grinder_cam_certification,
    sync_workspace_wheels_to_store,
    wheel_recipe_to_tool_definition,
)
from machine_sim.core.collision_engine import (
    CollisionEngine,
    CollisionReport,
    ProcessIOState,
)
from machine_sim.core.geometry_builder import (
    LinkSolid,
    build_link_solid,
    build_workpiece_blank_solid,
    export_solid_to_glb,
)
from machine_sim.core.kinematic_tree import (
    KinematicState,
    KinematicTreeSolver,
    matrix_to_column_major_list,
)
from machine_sim.core.manifest_schema import (
    MachineCategory,
    MachineManifest,
    WorldUp,
)
from machine_sim.core.urdf_io import manifest_to_urdf, urdf_to_manifest
from machine_sim.core.virtual_sensors import ProbeTriggerEvent, VirtualSensorEngine
from machine_sim.drivers.pressbrake_telemetry import (
    MachineCalibrationLimitsDto,
    PressbrakeProgramRequest,
    PressbrakeTelemetryDriver,
    TelemetryFrame,
    build_pressbrake_sim_state_frame,
)
from machine_sim.drivers.plc_config_mapper import (
    PlcDataType,
    PlcLiveSyncEngine,
    PlcMappingConfig,
    PlcSandboxManager,
    default_plc_mapping_for_manifest,
    test_read_plc_mapping,
)
from machine_sim.drivers.smc606_bridge import (
    BridgeProtocol,
    BridgeStepResult,
    SMC606_LiveBridgeDriver,
    is_loopback_host,
)
from machine_sim.drivers.trajectory_player import (
    WORKPIECE_ID,
    FrameRecord,
    TrajectoryPlayer,
    home_axes_for_manifest,
)
from machine_sim.gcode import (
    GcodeDialect,
    MachineStepsDocument,
    compile_gcode_to_frames,
    compile_msteps_to_frames,
    decode_gcode_bytes,
)
from machine_sim.hmi.api_routes import register_operator_hmi_routes
from machine_sim.routers.pressbrake import register_pressbrake_routes
from machine_sim.plugins.arc_welding_3p2r import ArcWelding3P2RPlugin
from machine_sim.plugins.grinding_subtractive import GrindingSubtractivePlugin
from machine_sim.plugins.laser_tube import LaserTubePlugin
from machine_sim.plugins.pressbrake_bending import (
    SHEET_BODY_ID,
    PressbrakeBendingPlugin,
    compute_bend_angle_from_penetration,
    evaluate_pressbrake_safety,
    generate_8phase_cycle,
)
from machine_sim.plugins.spray_painting_3p2r import SprayPainting3P2RPlugin
from machine_sim.tooling import (
    DEFAULT_TOOLS,
    MachineToolingConfig,
    ToolDefinition,
    ToolLibraryStore,
    build_tool_link_solid,
    default_tooling_config_for_manifest,
    resolve_target_tool_link_id,
    tool_to_geometry_spec,
)

DEFAULT_MACHINES_DIR = Path(__file__).resolve().parents[4] / "machines"
DEFAULT_OUTPUT_DIR = Path(__file__).resolve().parents[5] / "output"
DEFAULT_FRONTEND_DIST_DIR = Path(__file__).resolve().parents[4] / "frontend" / "dist"
DEFAULT_MACHINE_ID = "mr_ae20_4axis_grinder"
M6_PROCESS_CATEGORIES = frozenset({"laser_tube", "welder_3p2r", "painter_3p2r"})
_GCODE_SAMPLE_SUFFIXES = frozenset({".nc", ".iso", ".gcode"})
BINARY_MESH_MIN_INTERVAL_S = 0.06  # ~16.6 Hz throttled binary mesh stream (10-20 Hz spec)
_SAFE_ID_RE = re.compile(r"^[A-Za-z0-9_-]+$")


def _resolve_certification_targets(
    resolved_tool: GrinderToolRecipe,
    raw_targets: Optional[Mapping[str, Any]],
) -> CertificationTargets:
    """Merge optional API target overrides onto tool-recipe defaults without polluting `model_fields_set`."""
    overrides: Dict[str, Any] = {}
    if raw_targets is not None:
        for k, v in raw_targets.items():
            if k == "target_secondary_clearance_deg" or v is not None:
                overrides[k] = v
    return CertificationTargets.from_tool_recipe(resolved_tool, **overrides)


def _create_m6_plugin(
    category: str,
    workpiece_cfg: Optional[Dict[str, Any]] = None,
) -> Any:
    """Instantiate and initialize the matching M6 process plugin for a machine category."""
    if category == "laser_tube":
        plugin: Any = LaserTubePlugin()
    elif category == "welder_3p2r":
        plugin = ArcWelding3P2RPlugin()
    elif category == "painter_3p2r":
        plugin = SprayPainting3P2RPlugin()
    else:
        raise ValueError(f"Unsupported M6 machine category: '{category}'")
    if workpiece_cfg:
        plugin.initialize_workpiece(workpiece_cfg)
    return plugin


def _expand_cycle_process_io(cycle_data: Optional[Dict[str, Any]]) -> List[Dict[str, Any]]:
    """Expand per-waypoint `process_io` + `dt_s` to align 1:1 with `TrajectoryPlayer.frames`."""
    if cycle_data is None:
        return []
    expanded: List[Dict[str, Any]] = []
    for wp in cycle_data.get("waypoints", ()):
        steps = max(1, int(wp.get("steps", 10)))
        raw_pio = wp.get("process_io")
        pio: Dict[str, Any] = dict(raw_pio) if isinstance(raw_pio, dict) else {}
        if "dt_s" in wp and "dt_s" not in pio:
            pio["dt_s"] = float(wp["dt_s"])
        for _ in range(steps):
            expanded.append(dict(pio))
    return expanded


class ProcessInspectRequest(BaseModel):
    """Request body for `POST /api/machines/{machine_id}/process/inspect`."""

    model_config = ConfigDict(extra="allow")

    run_default_cycle: bool = False
    query: Optional[Dict[str, Any]] = None


class MetrologySliceRequest(BaseModel):
    """Request body for `POST /api/machines/{machine_id}/metrology/slice`."""

    model_config = ConfigDict(extra="allow")

    radius_mm: Optional[float] = None
    flute_angle_deg: float = 0.0
    min_land_width_mm: float = 0.3
    max_apex_drop_mm: Optional[float] = None
    plane_origin: Optional[List[float]] = None
    plane_normal: Optional[List[float]] = None
    u_axis: Optional[List[float]] = None
    v_axis: Optional[List[float]] = None
    run_default_cycle: bool = False
    query: Optional[Dict[str, Any]] = None


class UpdateManifestRequest(BaseModel):
    """Request body for `PUT /api/machines/{machine_id}/manifest`."""

    manifest: Dict[str, Any]
    persist: bool = False


class ImportUrdfRequest(BaseModel):
    """Request body for `POST /api/machines/import-urdf`."""

    urdf_xml: str
    machine_id: Optional[str] = None
    persist: bool = False


class CreateMachineRequest(BaseModel):
    """Request body for `POST /api/machines/create`."""

    machine_id: str
    display_name: Optional[str] = None
    machine_category: MachineCategory = "generic"
    world_up: WorldUp = "+Z"
    clone_from_id: Optional[str] = None
    persist: bool = True


class AssemblyOpRequest(BaseModel):
    """Request body for `POST /api/machines/{machine_id}/assembly/op`."""

    model_config = ConfigDict(extra="allow")

    op: str
    persist: bool = True
    reference_axes: Optional[Dict[str, float]] = None


class Smc606ConnectRequest(BaseModel):
    """Request body for `POST /api/bridge/smc606/connect`."""

    protocol: BridgeProtocol = "modbus_tcp"
    host: str = "127.0.0.1"
    port: Optional[int] = None
    hz: float = 50.0
    allow_live_hardware: bool = False
    machine_id: Optional[str] = None


class GcodeCompileRequest(BaseModel):
    """Request body for `POST /api/machines/{machine_id}/gcode/compile`."""

    gcode_text: str
    program_name: str = "program.nc"
    dialect: GcodeDialect = "auto"
    wcs_offsets: Optional[Dict[str, Dict[str, float]]] = None
    axis_alias_map: Optional[Dict[str, str]] = None
    auto_fit_wcs: bool = False
    touch_off_workpiece_tip: bool = False
    max_steps_per_block: int = Field(default=30, ge=1, le=200)
    load_into_player: bool = True


class ToolingUpdateRequest(BaseModel):
    """Request body for `PUT /api/machines/{machine_id}/tooling`."""

    pockets: Optional[Dict[str, str]] = None
    active_pocket: Optional[str] = None
    target_tool_link_id: Optional[str] = None


class PlcConfigUpdateRequest(BaseModel):
    """Request body for `PUT /api/machines/{machine_id}/plc-config`."""

    config: PlcMappingConfig
    persist: bool = False


class PlcConfigResetRequest(BaseModel):
    """Optional request body for `POST /api/machines/{machine_id}/plc-config/reset-default`."""

    persist: bool = False


class PlcSandboxStartRequest(BaseModel):
    """Optional request body for `POST /api/plc-sandbox/start`."""

    machine_id: Optional[str] = None


class PlcSandboxWriteRequest(BaseModel):
    """Request body for `POST /api/plc-sandbox/write`."""

    data_type: PlcDataType
    address: int = Field(ge=0, le=65535)
    bit_index: int = Field(default=0, ge=0, le=15)
    value: float | bool


class PlcTestReadRequest(BaseModel):
    """Request body for `POST /api/machines/{machine_id}/plc-config/test-read`."""

    host: str = "127.0.0.1"
    port: int = Field(ge=1, le=65535)
    allow_live_hardware: bool = False


class PlcLiveSyncStartRequest(BaseModel):
    """Request body for `POST /api/machines/{machine_id}/plc-config/live-sync/start`."""

    host: str = "127.0.0.1"
    port: int = Field(ge=1, le=65535)
    hz: float = Field(default=30.0, ge=1.0, le=250.0)
    allow_live_hardware: bool = False


class GrinderCertificationRunRequest(BaseModel):
    """Request body for `POST /api/machines/{machine_id}/certification/run` (M10.4)."""

    model_config = ConfigDict(extra="ignore")

    workspace_sample_filename: Optional[str] = None
    gcode_text: Optional[str] = None
    program_name: Optional[str] = None
    tool_recipe_id: Optional[str] = "10mm_4flute_standard"
    tool_recipe: Optional[Dict[str, Any]] = None
    flute_c_angles_deg: Optional[List[float]] = None
    c0_datum_deg: Optional[float] = None
    wheel_recipe_id: Optional[str] = None
    targets: Optional[Dict[str, Any]] = None
    datum_mode: DatumMode = "auto_probe_and_touch_off"
    wcs_offsets: Optional[Dict[str, Dict[str, float]]] = None
    max_steps_per_block: int = Field(default=4, ge=1, le=200)
    sync_to_session: bool = True
    allow_live_hardware: bool = False


class GrinderCamSynthesizeRequest(BaseModel):
    """Request body for `POST /api/machines/{machine_id}/cam/synthesize-endface` (M11.3)."""

    model_config = ConfigDict(extra="ignore")

    program_name: Optional[str] = None
    tool_recipe_id: Optional[str] = "10mm_4flute_standard"
    tool_recipe: Optional[Dict[str, Any]] = None
    flute_c_angles_deg: Optional[List[float]] = None
    c0_datum_deg: Optional[float] = None
    wheel_recipe_id: Optional[str] = None
    wheel_wear_mm: Optional[float] = Field(default=None, ge=0.0, le=20.0)
    rough_stock_mm: float = Field(default=0.10, ge=0.0, le=2.0)
    rough_passes: int = Field(default=2, ge=0, le=25)
    finish_passes: int = Field(default=1, ge=1, le=15)
    spark_out_passes: int = Field(default=1, ge=0, le=10)
    cut_feed_mm_min: float = Field(default=240.0, gt=1.0, le=10000.0)
    plunge_feed_mm_min: Optional[float] = Field(default=None, gt=1.0, le=5000.0)
    safe_retract_mm: float = Field(default=12.0, ge=2.0, le=80.0)
    include_setter_probe: bool = True
    targets: Optional[Dict[str, Any]] = None
    max_steps_per_block: int = Field(default=4, ge=1, le=200)
    sync_to_session: bool = True
    run_sil_verification: bool = False
    include_smc600_package: bool = True
    latch_family: LatchFamily = "channel_20170308"
    allow_live_hardware: bool = False


class GrinderHelicalSynthesizeRequest(BaseModel):
    """Request body for `POST /api/machines/{machine_id}/cam/synthesize-helical-regrind` (M13.3)."""

    model_config = ConfigDict(extra="ignore")

    program_name: Optional[str] = None
    tool_recipe_id: Optional[str] = "10mm_4flute_standard"
    tool_recipe: Optional[Dict[str, Any]] = None
    flute_c_angles_deg: Optional[List[float]] = None
    c0_datum_deg: Optional[float] = None
    helix_angle_deg: Optional[float] = Field(default=None, gt=-85.0, lt=85.0)
    wheel_recipe_id: Optional[str] = None
    wheel_wear_mm: Optional[float] = Field(default=None, ge=0.0, le=20.0)
    cycle_mode: HelicalCycleMode = "helical_od_gash"
    include_end_gash: bool = True
    include_gullet_pass: bool = True
    rough_stock_mm: float = Field(default=0.08, ge=0.0, le=2.0)
    rough_passes: int = Field(default=1, ge=0, le=25)
    finish_passes: int = Field(default=1, ge=1, le=15)
    spark_out_passes: int = Field(default=1, ge=0, le=10)
    cut_feed_mm_min: float = Field(default=240.0, gt=1.0, le=10000.0)
    plunge_feed_mm_min: Optional[float] = Field(default=None, gt=1.0, le=5000.0)
    safe_retract_mm: float = Field(default=14.0, ge=2.0, le=80.0)
    include_setter_probe: bool = True
    targets: Optional[Dict[str, Any]] = None
    max_steps_per_block: int = Field(default=4, ge=1, le=200)
    sync_to_session: bool = True
    run_sil_verification: bool = False
    include_pvt_package: bool = True
    latch_family: LatchFamily = "channel_20170308"
    allow_live_hardware: bool = False


class GrinderBallNoseSynthesizeRequest(BaseModel):
    """Request body for `POST /api/machines/{machine_id}/cam/synthesize-ballnose-5axis` (M14.3)."""

    model_config = ConfigDict(extra="ignore")

    program_name: Optional[str] = None
    tool_recipe_id: Optional[str] = "10mm_4flute_standard"
    tool_recipe: Optional[Dict[str, Any]] = None
    flute_c_angles_deg: Optional[List[float]] = None
    c0_datum_deg: Optional[float] = None
    helix_angle_deg: Optional[float] = Field(default=None, gt=-85.0, lt=85.0)
    wheel_recipe_id: Optional[str] = None
    wheel_wear_mm: Optional[float] = Field(default=None, ge=0.0, le=20.0)
    cycle_mode: BallNoseCycleMode = "ball_nose"
    corner_radius_mm: Optional[float] = None
    chamfer_width_mm: float = Field(default=0.75, ge=0.15, le=3.5)
    chamfer_angle_deg: float = Field(default=45.0, ge=15.0, le=75.0)
    flute_length_mm: Optional[float] = Field(default=None, gt=2.0, le=80.0)
    include_ball_gash: bool = True
    rough_stock_mm: float = Field(default=0.08, ge=0.0, le=2.0)
    rough_passes: int = Field(default=1, ge=0, le=25)
    finish_passes: int = Field(default=1, ge=1, le=15)
    spark_out_passes: int = Field(default=1, ge=0, le=10)
    cut_feed_mm_min: float = Field(default=240.0, gt=1.0, le=10000.0)
    plunge_feed_mm_min: Optional[float] = Field(default=None, gt=1.0, le=5000.0)
    safe_retract_mm: float = Field(default=14.0, ge=2.0, le=80.0)
    include_setter_probe: bool = True
    targets: Optional[Dict[str, Any]] = None
    max_steps_per_block: int = Field(default=4, ge=1, le=200)
    sync_to_session: bool = True
    run_sil_verification: bool = False
    include_pvt_package: bool = True
    latch_family: LatchFamily = "channel_20170308"
    allow_live_hardware: bool = False


class GrinderFlutingFromSolidSynthesizeRequest(BaseModel):
    """Request body for `POST /api/machines/{machine_id}/cam/synthesize-fluting-from-solid` (M15.3)."""

    model_config = ConfigDict(extra="ignore")

    program_name: Optional[str] = None
    tool_recipe_id: Optional[str] = "10mm_4flute_standard"
    tool_recipe: Optional[Dict[str, Any]] = None
    flute_c_angles_deg: Optional[List[float]] = None
    c0_datum_deg: Optional[float] = None
    helix_angle_deg: Optional[float] = Field(default=None, gt=-85.0, lt=85.0)
    wheel_recipe_id: Optional[str] = None
    relief_wheel_recipe_id: Optional[str] = None
    wheel_wear_mm: Optional[float] = Field(default=None, ge=0.0, le=20.0)
    relief_wheel_wear_mm: Optional[float] = Field(default=None, ge=0.0, le=20.0)
    cycle_mode: FlutingCycleMode = "fluting_from_solid"
    end_geometry_mode: EndGeometryMode = "flat_end"
    target_radial_rake_deg: float = Field(default=10.0, ge=-5.0, le=18.0)
    core_diameter_start_mm: Optional[float] = Field(default=None, gt=0.8, le=19.0)
    core_diameter_end_mm: Optional[float] = Field(default=None, gt=0.8, le=19.0)
    core_taper_deg: Optional[float] = Field(default=None, ge=-8.0, le=12.0)
    corner_radius_mm: Optional[float] = None
    chamfer_width_mm: float = Field(default=0.75, ge=0.15, le=3.5)
    chamfer_angle_deg: float = Field(default=45.0, ge=15.0, le=75.0)
    flute_length_mm: Optional[float] = Field(default=None, gt=2.0, le=80.0)
    allow_4axis_manual_swivel_setup: bool = True
    manual_wheelhead_swivel_deg: Optional[float] = Field(default=None, ge=-80.0, le=80.0)
    rough_stock_mm: float = Field(default=0.12, ge=0.0, le=2.5)
    rough_passes: int = Field(default=1, ge=0, le=25)
    finish_passes: int = Field(default=1, ge=1, le=15)
    spark_out_passes: int = Field(default=1, ge=0, le=10)
    cut_feed_mm_min: float = Field(default=220.0, gt=1.0, le=10000.0)
    plunge_feed_mm_min: Optional[float] = Field(default=None, gt=1.0, le=5000.0)
    safe_retract_mm: float = Field(default=14.0, ge=2.0, le=80.0)
    include_setter_probe: bool = True
    targets: Optional[Dict[str, Any]] = None
    max_steps_per_block: int = Field(default=4, ge=1, le=200)
    sync_to_session: bool = True
    run_sil_verification: bool = False
    include_pvt_package: bool = True
    latch_family: LatchFamily = "channel_20170308"
    allow_live_hardware: bool = False


class MrAe20DualWheelSynthesizeRequest(BaseModel):
    """Request body for `POST /api/machines/{machine_id}/cam/synthesize-mr-ae20-dualwheel` (M16.3)."""

    model_config = ConfigDict(extra="ignore")

    program_name: Optional[str] = None
    tool_recipe_id: Optional[str] = "10mm_4flute_standard"
    tool_recipe: Optional[Dict[str, Any]] = None
    flute_c_angles_deg: Optional[List[float]] = None
    c0_datum_deg: Optional[float] = None
    helix_angle_deg: Optional[float] = Field(default=None, gt=-85.0, lt=85.0)
    cycle_mode: MrAe20DualWheelCycleMode = "endface_only"
    verify_all_flutes_integrity: bool = False
    max_radial_runout_mm: float = Field(default=0.06, gt=0.002, le=1.0)
    max_radial_chip_mm: float = Field(default=0.08, gt=0.002, le=1.5)
    dressing_calibration: Optional[Dict[str, Any]] = None
    include_corner_chamfer: bool = False
    chamfer_width_mm: float = Field(default=0.35, gt=0.05, le=4.0)
    chamfer_angle_deg: float = Field(default=45.0, ge=15.0, le=75.0)
    stickout_offset_mm: float = Field(default=0.0, ge=-1.5, le=1.5)
    actual_c0_deg: float = Field(default=0.0, ge=-720.0, le=720.0)
    wheel1_wear_mm: float = Field(default=0.0, ge=0.0, le=12.0)
    wheel2_wear_mm: float = Field(default=0.0, ge=0.0, le=12.0)
    wheel2_width_mm: float = Field(default=10.0, gt=3.0, le=25.0)
    wheel1_nominal_diameter_mm: float = Field(default=120.0, gt=50.0, le=250.0)
    wheel2_nominal_diameter_mm: float = Field(default=125.0, gt=50.0, le=250.0)
    spacer_width_mm: float = Field(default=4.5, ge=2.0, le=15.0)
    setter_offset_xyz_mm: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    faceoff_stock_mm: float = Field(default=0.10, ge=0.0, le=1.5)
    pocket_x_approach_clearance_mm: float = Field(default=3.5, ge=0.5, le=40.0)
    max_search_distance_mm: float = Field(default=8.5, ge=0.5, le=40.0)
    probe_fast_feed_mm_min: float = Field(default=480.0, gt=5.0, le=5000.0)
    probe_feed_mm_min: float = Field(default=60.0, gt=1.0, le=600.0)
    probe_latch_feed_mm_min: Optional[float] = Field(default=None, gt=1.0, le=600.0)
    gash_quadrant_angle_deg: float = Field(default=28.0, ge=12.0, le=48.0)
    gash_axial_depth_mm: Optional[float] = Field(default=None, gt=0.1, le=4.0)
    rough_stock_mm: float = Field(default=0.08, ge=0.0, le=2.0)
    rough_passes: int = Field(default=1, ge=0, le=25)
    finish_passes: int = Field(default=1, ge=1, le=15)
    spark_out_passes: int = Field(default=1, ge=0, le=10)
    cut_feed_mm_min: float = Field(default=220.0, gt=1.0, le=10000.0)
    plunge_feed_mm_min: Optional[float] = Field(default=None, gt=1.0, le=5000.0)
    safe_retract_mm: float = Field(default=8.0, ge=2.0, le=80.0)
    targets: Optional[Dict[str, Any]] = None
    max_steps_per_block: int = Field(default=4, ge=1, le=200)
    sync_to_session: bool = True
    run_sil_verification: bool = False
    include_smc600_package: bool = True
    include_pvt_package: bool = True
    latch_family: LatchFamily = "channel_20170308"
    allow_live_hardware: bool = False


class Smc600ExportPackageRequest(BaseModel):
    """Request body for `POST /api/machines/{machine_id}/cam/export-smc600-package` (M12.3)."""

    model_config = ConfigDict(extra="ignore")

    latch_family: LatchFamily = "channel_20170308"
    smc606_plan: Optional[Dict[str, Any]] = None
    certification_report: Optional[Dict[str, Any]] = None
    allow_live_hardware: bool = False


@dataclass
class _CachedCertificationArtifacts:
    program_stem: str
    json_bytes: bytes
    markdown_bytes: bytes
    stl_bytes: bytes
    nc_bytes: bytes = b""
    smc606_bytes: bytes = b""
    pvt_bytes: bytes = b""
    bas_bytes: bytes = b""
    hmi_recipe_bytes: bytes = b""
    bench_sil_json_bytes: bytes = b""
    bench_sil_md_bytes: bytes = b""


class CertificationArtifactCache:
    """Thread-safe per-machine cache of latest CAM, certification, and SMC600 BASIC/PVT/SIL artifacts."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._items: Dict[str, _CachedCertificationArtifacts] = {}

    def put(
        self,
        machine_id: str,
        *,
        program_name: str,
        json_bytes: bytes,
        markdown_bytes: bytes,
        stl_bytes: bytes,
        nc_bytes: bytes = b"",
        smc606_bytes: bytes = b"",
        pvt_bytes: bytes = b"",
        bas_bytes: bytes = b"",
        hmi_recipe_bytes: bytes = b"",
        bench_sil_json_bytes: bytes = b"",
        bench_sil_md_bytes: bytes = b"",
    ) -> None:
        raw_stem = Path(program_name).stem or "program"
        safe_stem = re.sub(r"[^A-Za-z0-9._-]+", "_", raw_stem).strip("_") or "program"
        with self._lock:
            self._items[machine_id] = _CachedCertificationArtifacts(
                program_stem=safe_stem,
                json_bytes=json_bytes,
                markdown_bytes=markdown_bytes,
                stl_bytes=stl_bytes,
                nc_bytes=nc_bytes,
                smc606_bytes=smc606_bytes,
                pvt_bytes=pvt_bytes,
                bas_bytes=bas_bytes,
                hmi_recipe_bytes=hmi_recipe_bytes,
                bench_sil_json_bytes=bench_sil_json_bytes,
                bench_sil_md_bytes=bench_sil_md_bytes,
            )

    def update_smc600_package(
        self,
        machine_id: str,
        *,
        bas_bytes: bytes,
        hmi_recipe_bytes: bytes,
        bench_sil_json_bytes: bytes,
        bench_sil_md_bytes: bytes,
    ) -> bool:
        with self._lock:
            cur = self._items.get(machine_id)
            if cur is None:
                return False
            cur.bas_bytes = bas_bytes
            cur.hmi_recipe_bytes = hmi_recipe_bytes
            cur.bench_sil_json_bytes = bench_sil_json_bytes
            cur.bench_sil_md_bytes = bench_sil_md_bytes
            return True

    def get(self, machine_id: str) -> Optional[_CachedCertificationArtifacts]:
        with self._lock:
            return self._items.get(machine_id)


def _validate_sample_filename(filename: str, output_dir: Path) -> Path:
    if (
        not filename
        or "/" in filename
        or "\\" in filename
        or ".." in filename
        or "\x00" in filename
        or Path(filename).name != filename
    ):
        raise HTTPException(status_code=400, detail=f"Invalid sample filename: '{filename}'")
    if Path(filename).suffix.lower() not in _GCODE_SAMPLE_SUFFIXES:
        raise HTTPException(status_code=400, detail=f"Unsupported G-code file extension: '{filename}'")
    root = output_dir.resolve()
    candidate = (root / filename).resolve()
    if candidate.parent != root or not candidate.is_file():
        raise HTTPException(status_code=404, detail=f"Workspace sample '{filename}' not found")
    return candidate


def _validate_safe_id(raw_id: str, label: str) -> str:
    if not raw_id or not _SAFE_ID_RE.match(raw_id):
        raise HTTPException(status_code=400, detail=f"Invalid {label}: '{raw_id}'")
    return raw_id


def _resolve_machine_dir(machines_dir: Path, machine_id: str) -> Path:
    _validate_safe_id(machine_id, "machine_id")
    root = machines_dir.resolve()
    candidate = (root / machine_id).resolve()
    if candidate.parent != root:
        raise HTTPException(status_code=400, detail=f"Invalid machine_id: '{machine_id}'")
    if not (candidate / "machine.json").is_file():
        raise HTTPException(status_code=404, detail=f"Machine '{machine_id}' not found")
    return candidate


@dataclass
class MachineAssetBundle:
    """Cached immutable machine manifest, solids, cycle data, and exported .glb payloads."""

    machine_id: str
    machine_dir: Path
    manifest: MachineManifest
    solids: Dict[str, LinkSolid]
    workpiece_solid: Optional[LinkSolid]
    cycle_data: Optional[Dict[str, Any]]
    default_cycle_summary: Optional[Dict[str, Any]]
    glb_cache: Dict[str, bytes] = field(default_factory=dict)
    pressbrake_program: Optional[PressbrakeProgramRequest] = None
    base_solids: Dict[str, LinkSolid] = field(default_factory=dict)
    base_manifest: Optional[MachineManifest] = None
    tool_glb_cache: Dict[Tuple[str, str], bytes] = field(default_factory=dict)

    def get_glb_bytes(self, body_id: str) -> bytes:
        _validate_safe_id(body_id, "body_id")
        cached = self.glb_cache.get(body_id)
        if cached is not None:
            return cached

        solid: Optional[LinkSolid]
        if body_id == WORKPIECE_ID or (
            self.manifest.machine_category == "pressbrake" and body_id == SHEET_BODY_ID
        ):
            solid = self.workpiece_solid
        else:
            solid = self.solids.get(body_id)

        if solid is None:
            raise HTTPException(
                status_code=404,
                detail=f"Body '{body_id}' not found on machine '{self.machine_id}'",
            )
        glb_bytes = export_solid_to_glb(solid)
        self.glb_cache[body_id] = glb_bytes
        return glb_bytes


def _cleanup_ephemeral_dirs(dirs: Dict[str, Path]) -> None:
    for path in list(dirs.values()):
        shutil.rmtree(path, ignore_errors=True)
    dirs.clear()


class MachineAssetStore:
    """In-memory cache of machine manifests, watertight solids, and .glb mesh streams."""

    def __init__(self, machines_dir: Path) -> None:
        self.machines_dir = Path(machines_dir)
        self._bundles: Dict[str, MachineAssetBundle] = {}
        self._ephemeral_dirs: Dict[str, Path] = {}
        weakref.finalize(self, _cleanup_ephemeral_dirs, self._ephemeral_dirs)

    def cleanup_ephemeral_dirs(self) -> None:
        _cleanup_ephemeral_dirs(self._ephemeral_dirs)

    def has_machine(self, machine_id: str) -> bool:
        _validate_safe_id(machine_id, "machine_id")
        if machine_id in self._bundles:
            return True
        return (self.machines_dir / machine_id / "machine.json").is_file()

    def ensure_writable_work_dir(self, machine_id: str, *, persist: bool) -> Path:
        _validate_safe_id(machine_id, "machine_id")
        root = self.machines_dir.resolve()
        disk_dir = (root / machine_id).resolve()
        if disk_dir.parent != root:
            raise HTTPException(status_code=400, detail=f"Invalid machine_id: '{machine_id}'")

        if persist:
            eph = self._ephemeral_dirs.pop(machine_id, None)
            disk_dir.mkdir(parents=True, exist_ok=True)
            if eph is not None and eph.is_dir():
                for folder_name in ("meshes", "cad_raw"):
                    src_sub = eph / folder_name
                    if src_sub.is_dir():
                        shutil.copytree(src_sub, disk_dir / folder_name, dirs_exist_ok=True)
                for aux_name in (
                    "sample_cycle.json",
                    "sample_program.json",
                    "plc_mapping.json",
                    "tooling.json",
                    "tools.json",
                    "active_program.msteps.json",
                ):
                    src_aux = eph / aux_name
                    if src_aux.is_file():
                        shutil.copy2(src_aux, disk_dir / aux_name)
                shutil.rmtree(eph, ignore_errors=True)
            return disk_dir

        existing_eph = self._ephemeral_dirs.get(machine_id)
        if existing_eph is not None and existing_eph.is_dir():
            return existing_eph.resolve()

        eph = Path(tempfile.mkdtemp(prefix=f"msim_mem_{machine_id}_")).resolve()
        if disk_dir.is_dir():
            for folder_name in ("meshes", "cad_raw"):
                src_sub = disk_dir / folder_name
                if src_sub.is_dir():
                    shutil.copytree(src_sub, eph / folder_name, dirs_exist_ok=True)
            for aux_name in (
                "sample_cycle.json",
                "sample_program.json",
                "plc_mapping.json",
                "tooling.json",
                "tools.json",
                "active_program.msteps.json",
            ):
                src_aux = disk_dir / aux_name
                if src_aux.is_file():
                    shutil.copy2(src_aux, eph / aux_name)
        self._ephemeral_dirs[machine_id] = eph
        return eph

    def list_machines(self) -> List[Dict[str, Any]]:
        entries: Dict[str, Dict[str, Any]] = {}
        if self.machines_dir.is_dir():
            for entry in sorted(self.machines_dir.iterdir(), key=lambda p: p.name):
                manifest_file = entry / "machine.json"
                if entry.is_dir() and manifest_file.is_file():
                    manifest = MachineManifest.load_file(manifest_file)
                    entries[manifest.machine_id] = {
                        "machine_id": manifest.machine_id,
                        "display_name": manifest.display_name,
                        "world_up": manifest.world_up,
                        "machine_category": manifest.machine_category,
                        "axes": list(manifest.axis_mapping.keys()),
                    }
        for mid, bundle in self._bundles.items():
            m = bundle.manifest
            entries[mid] = {
                "machine_id": m.machine_id,
                "display_name": m.display_name,
                "world_up": m.world_up,
                "machine_category": m.machine_category,
                "axes": list(m.axis_mapping.keys()),
            }
        out = list(entries.values())
        out.sort(key=lambda m: (0 if m["machine_id"] == DEFAULT_MACHINE_ID else 1, m["machine_id"]))
        return out

    def default_machine_id(self) -> str:
        preferred = self.machines_dir / DEFAULT_MACHINE_ID / "machine.json"
        if DEFAULT_MACHINE_ID in self._bundles or preferred.is_file():
            return DEFAULT_MACHINE_ID
        available = self.list_machines()
        if available:
            return str(available[0]["machine_id"])
        raise FileNotFoundError(f"No valid machine packages found in {self.machines_dir}")

    def get_bundle(self, machine_id: str) -> MachineAssetBundle:
        _validate_safe_id(machine_id, "machine_id")
        cached = self._bundles.get(machine_id)
        if cached is not None:
            return cached

        m_dir = _resolve_machine_dir(self.machines_dir, machine_id)
        manifest = MachineManifest.load_file(m_dir / "machine.json")
        return self._build_and_cache_bundle(manifest, m_dir)

    def _build_and_cache_bundle(
        self,
        manifest: MachineManifest,
        m_dir: Path,
        *,
        existing: Optional[MachineAssetBundle] = None,
        dirty_links: Optional[Set[str]] = None,
    ) -> MachineAssetBundle:
        try:
            if existing is not None and dirty_links is not None:
                solids: Dict[str, LinkSolid] = {}
                for link in manifest.links:
                    if link.id in dirty_links or link.id not in existing.solids:
                        solids[link.id] = build_link_solid(link, base_dir=m_dir)
                    else:
                        solids[link.id] = existing.solids[link.id]
                next_glb_cache = {
                    k: v
                    for k, v in existing.glb_cache.items()
                    if k in solids and k not in dirty_links
                }
            else:
                solids = {
                    link.id: build_link_solid(link, base_dir=m_dir) for link in manifest.links
                }
                next_glb_cache = {}
        except (ValueError, FileNotFoundError, TypeError) as exc:
            raise HTTPException(
                status_code=400, detail=f"Failed to build machine link geometry: {exc}"
            ) from exc

        cycle_data: Optional[Dict[str, Any]] = existing.cycle_data if existing is not None else None
        default_cycle_summary: Optional[Dict[str, Any]] = (
            existing.default_cycle_summary if existing is not None else None
        )
        pressbrake_program: Optional[PressbrakeProgramRequest] = (
            existing.pressbrake_program if existing is not None else None
        )

        workpiece_solid: Optional[LinkSolid] = None
        if manifest.machine_category == "pressbrake":
            prog_file = m_dir / "sample_program.json"
            if pressbrake_program is None and prog_file.is_file():
                pressbrake_program = PressbrakeProgramRequest.model_validate(
                    json.loads(prog_file.read_text(encoding="utf-8"))
                )
            pb_plugin = PressbrakeBendingPlugin()
            if pressbrake_program is not None:
                step0 = pressbrake_program.part.bends[0]
                pb_plugin.initialize_workpiece(
                    {
                        "thickness_mm": float(pressbrake_program.part.thicknessMm),
                        "bend_length_mm": float(step0.bendLengthMm),
                        "front_flange_mm": max(120.0, float(step0.backgaugeXMm) * 2.0),
                        "rear_flange_mm": float(step0.backgaugeXMm),
                        "v_opening_mm": float(pressbrake_program.die.vOpeningMm),
                    }
                )
                pb_frames = generate_8phase_cycle(
                    part=pressbrake_program.part,
                    punch=pressbrake_program.punch,
                    die=pressbrake_program.die,
                    drive=pressbrake_program.drive,
                    calibration=pressbrake_program.calibration,
                )
                default_cycle_summary = {
                    "cycle_name": str(pressbrake_program.part.name),
                    "total_frames": int(len(pb_frames)),
                }
            workpiece_solid = pb_plugin.get_link_solid()
        else:
            cycle_file = m_dir / "sample_cycle.json"
            if cycle_data is None and cycle_file.is_file():
                cycle_data = json.loads(cycle_file.read_text(encoding="utf-8"))
                waypoints = cycle_data.get("waypoints", ())
                total_frames = sum(max(1, int(wp.get("steps", 10))) for wp in waypoints)
                default_cycle_summary = {
                    "cycle_name": str(cycle_data.get("cycle_name", "Cycle")),
                    "total_frames": int(total_frames),
                }

            if manifest.machine_category in M6_PROCESS_CATEGORIES:
                wp_cfg = cycle_data.get("workpiece") if cycle_data is not None else None
                m6_plugin = _create_m6_plugin(
                    manifest.machine_category,
                    wp_cfg if isinstance(wp_cfg, dict) else None,
                )
                workpiece_solid = m6_plugin.get_link_solid()
            elif cycle_data is not None and cycle_data.get("workpiece") is not None:
                wp_cfg = cycle_data["workpiece"]
                workpiece_solid = build_workpiece_blank_solid(
                    diameter_mm=float(wp_cfg["diameter_mm"]),
                    length_mm=float(wp_cfg["length_mm"]),
                    stickout_mm=float(wp_cfg.get("stickout_mm", wp_cfg["length_mm"])),
                )
            elif "workpiece" in manifest.mounts:
                workpiece_solid = build_workpiece_blank_solid(
                    diameter_mm=12.0,
                    length_mm=75.0,
                    stickout_mm=35.0,
                )

        bundle = MachineAssetBundle(
            machine_id=manifest.machine_id,
            machine_dir=m_dir,
            manifest=manifest,
            solids=solids,
            workpiece_solid=workpiece_solid,
            cycle_data=cycle_data,
            default_cycle_summary=default_cycle_summary,
            glb_cache=next_glb_cache,
            pressbrake_program=pressbrake_program,
            base_solids=dict(solids),
            base_manifest=manifest,
        )
        self._bundles[manifest.machine_id] = bundle
        return bundle

    def register_manifest(
        self,
        manifest: MachineManifest,
        *,
        persist: bool = False,
        machine_dir_override: Optional[Path] = None,
        dirty_links: Optional[Set[str]] = None,
    ) -> Tuple[MachineAssetBundle, bool]:
        """Register or refresh an in-memory machine bundle and optionally persist machine.json."""
        _validate_safe_id(manifest.machine_id, "machine_id")
        root = self.machines_dir.resolve()
        disk_dir = (root / manifest.machine_id).resolve()
        if disk_dir.parent != root:
            raise HTTPException(
                status_code=400, detail=f"Invalid machine_id: '{manifest.machine_id}'"
            )

        if persist:
            target_dir = self.ensure_writable_work_dir(manifest.machine_id, persist=True)
        elif machine_dir_override is not None:
            resolved_override = Path(machine_dir_override).resolve()
            old_eph = self._ephemeral_dirs.get(manifest.machine_id)
            if (
                old_eph is not None
                and old_eph.resolve() != resolved_override
                and old_eph.resolve().parent != root
                and old_eph.is_dir()
            ):
                shutil.rmtree(old_eph, ignore_errors=True)
            # Never mark an actual `machines/<id>` package directory as ephemeral!
            if resolved_override.parent != root:
                self._ephemeral_dirs[manifest.machine_id] = resolved_override
            target_dir = resolved_override
        elif manifest.machine_id in self._ephemeral_dirs:
            target_dir = self._ephemeral_dirs[manifest.machine_id]
        else:
            target_dir = disk_dir

        existing = self._bundles.get(manifest.machine_id)
        bundle = self._build_and_cache_bundle(
            manifest,
            target_dir,
            existing=existing,
            dirty_links=dirty_links,
        )

        persisted = False
        if persist:
            target_dir.mkdir(parents=True, exist_ok=True)
            manifest_path = target_dir / "machine.json"
            manifest_path.write_text(
                json.dumps(manifest.model_dump(), indent=2, ensure_ascii=False) + "\n",
                encoding="utf-8",
            )
            persisted = True

        return bundle, persisted


def _serialize_probe_latch(event: Optional[ProbeTriggerEvent]) -> Optional[Dict[str, Any]]:
    if event is None:
        return None
    return {
        "sensor_id": event.sensor_id,
        "plc_input": event.plc_input,
        "latched_axes": {k: round(float(v), 5) for k, v in event.latched_axes.items()},
        "overtravel_mm": round(float(event.overtravel_mm), 5),
        "overtravel_exceeded": bool(event.overtravel_exceeded),
        "fault_code": event.fault_code,
    }


def _build_sim_state_frame(
    *,
    manifest: MachineManifest,
    label: str,
    axes: Dict[str, float],
    spindle_on: bool,
    kin_state: KinematicState,
    collision_report: CollisionReport,
    probe_latch: Optional[ProbeTriggerEvent],
    total_frames: int,
    frame_index: int,
    has_workpiece: bool,
    stock_removed_volume_mm3: Optional[float] = None,
    stock_mesh_version: Optional[int] = None,
    process_overlay: Optional[Dict[str, Any]] = None,
    extra_events: Optional[List[Dict[str, Any]]] = None,
    gcode_line: Optional[int] = None,
    gcode_block: Optional[str] = None,
    active_pocket: Optional[str] = None,
    active_tool_id: Optional[str] = None,
    feed_mode: Optional[str] = None,
) -> Dict[str, Any]:
    link_matrices: Dict[str, List[float]] = {
        lid: matrix_to_column_major_list(mat)
        for lid, mat in kin_state.link_poses.items()
    }
    if has_workpiece and "workpiece" in kin_state.mount_poses:
        link_matrices[WORKPIECE_ID] = matrix_to_column_major_list(
            kin_state.mount_poses["workpiece"]
        )

    events = [
        {
            "a": ev.a,
            "b": ev.b,
            "level": ev.level,
            "severity": ev.severity,
            "overlap_volume_mm3": round(float(ev.overlap_volume_mm3), 6),
            "point": (
                [float(ev.point[0]), float(ev.point[1]), float(ev.point[2])]
                if ev.point is not None
                else [0.0, 0.0, 0.0]
            ),
            "message": ev.message,
        }
        for ev in collision_report.events
    ]
    plugin_fatal = False
    if extra_events:
        for raw_ev in extra_events:
            lvl = str(raw_ev.get("level", "ADVISORY"))
            pt_raw = raw_ev.get("point", [0.0, 0.0, 0.0])
            pt = (
                [float(pt_raw[0]), float(pt_raw[1]), float(pt_raw[2])]
                if isinstance(pt_raw, (list, tuple)) and len(pt_raw) == 3
                else [0.0, 0.0, 0.0]
            )
            events.append(
                {
                    "a": str(raw_ev.get("a", "PROCESS")),
                    "b": str(raw_ev.get("b", "WORKPIECE_STOCK")),
                    "level": lvl,
                    "severity": str(raw_ev.get("severity", lvl)),
                    "overlap_volume_mm3": round(float(raw_ev.get("overlap_volume_mm3", 0.0)), 6),
                    "point": pt,
                    "message": str(raw_ev.get("message", "")),
                }
            )
            if lvl in ("CRITICAL", "GUARD_TRIP"):
                plugin_fatal = True

    clearances = [
        {
            "a": clr.a,
            "b": clr.b,
            "distance_mm": round(float(clr.distance_mm), 4),
            "point_a": [float(clr.point_a[0]), float(clr.point_a[1]), float(clr.point_a[2])],
            "point_b": [float(clr.point_b[0]), float(clr.point_b[1]), float(clr.point_b[2])],
        }
        for clr in collision_report.clearances
    ]

    frame: Dict[str, Any] = {
        "schema_version": "1.1",
        "type": "sim_state",
        "machine_id": manifest.machine_id,
        "world_up": manifest.world_up,
        "label": label,
        "axes": {k: float(v) for k, v in axes.items()},
        "spindle_on": bool(spindle_on),
        "has_fatal_crash": bool(collision_report.has_fatal_crash) or plugin_fatal,
        "events": events,
        "clearances": clearances,
        "probe_latch": _serialize_probe_latch(probe_latch),
        "total_frames": int(total_frames),
        "frame_index": int(frame_index),
        "link_matrices": link_matrices,
    }
    if kin_state.link_scales:
        frame["link_scales"] = {
            lid: [float(sx), float(sy), float(sz)]
            for lid, (sx, sy, sz) in kin_state.link_scales.items()
        }
    if stock_removed_volume_mm3 is not None:
        frame["stock_removed_volume_mm3"] = round(float(stock_removed_volume_mm3), 6)
    if stock_mesh_version is not None:
        frame["stock_mesh_version"] = int(stock_mesh_version)
    if process_overlay is not None:
        frame["process_overlay"] = process_overlay
    if gcode_line is not None:
        frame["gcode_line"] = int(gcode_line)
    if gcode_block is not None:
        frame["gcode_block"] = str(gcode_block)
    if active_pocket is not None:
        frame["active_pocket"] = str(active_pocket)
    if active_tool_id is not None:
        frame["active_tool_id"] = str(active_tool_id)
    if feed_mode is not None:
        frame["feed_mode"] = str(feed_mode)
    return frame


class MachineToolingManager:
    """Thread-safe decoupled ToolSet/Tooling pocket manager & live mesh hot-swapper (M8)."""

    def __init__(self, store: MachineAssetStore, tool_library: ToolLibraryStore) -> None:
        self._store = store
        self._tool_library = tool_library
        self._lock = threading.Lock()
        self._configs: Dict[str, MachineToolingConfig] = {}
        self._mounted_tool_ids: Dict[str, Optional[str]] = {}

    def get_config(self, machine_id: str) -> MachineToolingConfig:
        bundle = self._store.get_bundle(machine_id)
        with self._lock:
            cfg = self._configs.get(bundle.machine_id)
            if cfg is None:
                cfg = self._load_or_default_unlocked(bundle)
                self._configs[bundle.machine_id] = cfg
            return cfg.model_copy(deep=True)

    def get_optional_saved_config(self, machine_id: str) -> Optional[MachineToolingConfig]:
        with self._lock:
            cfg = self._configs.get(machine_id)
            return cfg.model_copy(deep=True) if cfg is not None else None

    def _load_or_default_unlocked(self, bundle: MachineAssetBundle) -> MachineToolingConfig:
        tools_file = bundle.machine_dir / "tools.json"
        if tools_file.is_file():
            try:
                raw_tools = json.loads(tools_file.read_text(encoding="utf-8"))
                if isinstance(raw_tools, list):
                    for item in raw_tools:
                        t_def = ToolDefinition.model_validate(item)
                        self._tool_library.upsert_tool(t_def)
            except (OSError, UnicodeDecodeError, json.JSONDecodeError, ValidationError, ValueError):
                pass

        tooling_file = bundle.machine_dir / "tooling.json"
        if tooling_file.is_file():
            try:
                raw_cfg = json.loads(tooling_file.read_text(encoding="utf-8"))
                cfg = MachineToolingConfig.model_validate(raw_cfg).model_copy(
                    update={"machine_id": bundle.machine_id}
                )
                target_link = resolve_target_tool_link_id(
                    bundle.manifest, cfg.target_tool_link_id
                )
                cfg.target_tool_link_id = target_link
                if (
                    cfg.active_pocket is not None
                    and cfg.active_pocket in cfg.pockets
                    and target_link is not None
                ):
                    tid = cfg.pockets[cfg.active_pocket]
                    if self._tool_library.has_tool(tid):
                        tool = self._tool_library.get_tool(tid)
                        self._apply_tool_to_bundle_unlocked(bundle, target_link, tool)
                        self._mounted_tool_ids[bundle.machine_id] = tid
                return cfg
            except (OSError, UnicodeDecodeError, json.JSONDecodeError, ValidationError, ValueError):
                pass
        return default_tooling_config_for_manifest(bundle.manifest)

    def reload_from_dir(self, machine_id: str, machine_dir: Path) -> None:
        bundle = self._store.get_bundle(machine_id)
        with self._lock:
            self._configs.pop(bundle.machine_id, None)
            self._mounted_tool_ids.pop(bundle.machine_id, None)
            if (Path(machine_dir) / "tools.json").is_file() or (
                Path(machine_dir) / "tooling.json"
            ).is_file():
                self._configs[bundle.machine_id] = self._load_or_default_unlocked(bundle)

    def resolve_pocket_tool(self, machine_id: str, pocket_id: Optional[str]) -> Optional[str]:
        if not pocket_id:
            return None
        cfg = self.get_config(machine_id)
        return cfg.pockets.get(pocket_id)

    def get_mounted_tool_id(self, machine_id: str) -> Optional[str]:
        with self._lock:
            return self._mounted_tool_ids.get(machine_id)

    def _apply_tool_to_bundle_unlocked(
        self,
        bundle: MachineAssetBundle,
        target_link_id: str,
        tool: ToolDefinition,
        *,
        update_base_solids: bool = True,
    ) -> LinkSolid:
        new_solid = build_tool_link_solid(tool)
        next_solids = dict(bundle.solids)
        next_solids[target_link_id] = new_solid
        bundle.solids = next_solids
        if update_base_solids:
            next_base = dict(bundle.base_solids or bundle.solids)
            next_base[target_link_id] = new_solid
            bundle.base_solids = next_base

        manifest_data = bundle.manifest.model_dump()
        for link_dict in manifest_data["links"]:
            if link_dict["id"] == target_link_id:
                prev_rev = int(link_dict.get("geometry", {}).get("mesh_revision", 1))
                geom_dict = tool_to_geometry_spec(tool).model_dump()
                geom_dict["mesh_revision"] = prev_rev + 1
                link_dict["geometry"] = geom_dict
                break
        bundle.manifest = MachineManifest.model_validate(manifest_data)
        if update_base_solids:
            bundle.base_manifest = bundle.manifest
        bundle.glb_cache.pop(target_link_id, None)
        return new_solid

    def mount_playback_tool_for_session(
        self,
        machine_id: str,
        *,
        tool_id: str,
        target_link_id: Optional[str] = None,
    ) -> Tuple[Optional[str], Optional[LinkSolid], Optional[Any]]:
        """Mount a tool during session M6 playback without mutating global active_pocket or base_solids."""
        bundle = self._store.get_bundle(machine_id)
        if not self._tool_library.has_tool(tool_id):
            return None, None, None
        tool = self._tool_library.get_tool(tool_id)
        with self._lock:
            cfg = self._configs.get(bundle.machine_id)
            if cfg is None:
                cfg = default_tooling_config_for_manifest(bundle.manifest)
                self._configs[bundle.machine_id] = cfg
            resolved_link = resolve_target_tool_link_id(
                bundle.manifest,
                target_link_id if target_link_id is not None else cfg.target_tool_link_id,
            )
            if resolved_link is None:
                return None, None, None
            new_solid = self._apply_tool_to_bundle_unlocked(
                bundle, resolved_link, tool, update_base_solids=False
            )
            return resolved_link, new_solid, tool_to_geometry_spec(tool)

    def mount_tool_on_bundle(
        self,
        machine_id: str,
        *,
        tool_id: str,
        pocket_id: Optional[str] = None,
        target_link_id: Optional[str] = None,
    ) -> Tuple[Optional[str], Optional[LinkSolid]]:
        bundle = self._store.get_bundle(machine_id)
        if not self._tool_library.has_tool(tool_id):
            return None, None
        tool = self._tool_library.get_tool(tool_id)
        with self._lock:
            cfg = self._configs.get(bundle.machine_id)
            if cfg is None:
                cfg = default_tooling_config_for_manifest(bundle.manifest)
                self._configs[bundle.machine_id] = cfg
            resolved_link = resolve_target_tool_link_id(
                bundle.manifest,
                target_link_id if target_link_id is not None else cfg.target_tool_link_id,
            )
            if resolved_link is None:
                return None, None
            new_solid = self._apply_tool_to_bundle_unlocked(bundle, resolved_link, tool)
            if pocket_id is not None:
                cfg.active_pocket = pocket_id
            self._mounted_tool_ids[bundle.machine_id] = tool_id
            return resolved_link, new_solid

    def update_tooling(
        self,
        machine_id: str,
        req: ToolingUpdateRequest,
    ) -> Tuple[MachineToolingConfig, MachineAssetBundle, Optional[str], Optional[LinkSolid], Optional[str]]:
        bundle = self._store.get_bundle(machine_id)
        with self._lock:
            cfg = self._configs.get(bundle.machine_id)
            if cfg is None:
                cfg = default_tooling_config_for_manifest(bundle.manifest)
                self._configs[bundle.machine_id] = cfg

            try:
                target_link = resolve_target_tool_link_id(
                    bundle.manifest,
                    req.target_tool_link_id if req.target_tool_link_id is not None else cfg.target_tool_link_id,
                )
            except ValueError as exc:
                raise HTTPException(status_code=400, detail=str(exc)) from exc

            next_pockets = (
                {str(k): str(v) for k, v in req.pockets.items()}
                if req.pockets is not None
                else dict(cfg.pockets)
            )
            for pocket_name, tid in next_pockets.items():
                if not self._tool_library.has_tool(tid):
                    raise HTTPException(
                        status_code=404,
                        detail=f"Pocket '{pocket_name}' references unknown tool_id '{tid}'",
                    )

            next_active = req.active_pocket if req.active_pocket is not None else cfg.active_pocket
            if next_active is not None and next_active not in next_pockets:
                raise HTTPException(
                    status_code=400,
                    detail=f"active_pocket '{next_active}' not present in pockets",
                )

            cfg.target_tool_link_id = target_link
            cfg.pockets = next_pockets
            cfg.active_pocket = next_active

            mounted_solid: Optional[LinkSolid] = None
            mounted_tool_id: Optional[str] = None
            if next_active is not None and target_link is not None:
                mounted_tool_id = next_pockets[next_active]
                tool = self._tool_library.get_tool(mounted_tool_id)
                mounted_solid = self._apply_tool_to_bundle_unlocked(bundle, target_link, tool)
                self._mounted_tool_ids[bundle.machine_id] = mounted_tool_id

            return cfg.model_copy(deep=True), bundle, target_link, mounted_solid, mounted_tool_id


class GcodeProgramManager:
    """Thread-safe store of active compiled G-code / MachineSteps programs per machine."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._programs: Dict[str, Tuple[MachineStepsDocument, List[FrameRecord], str]] = {}
        self._terminal_checkpoints: Dict[str, Dict[str, Any]] = {}
        self._manifest_overrides: Dict[str, MachineManifest] = {}
        self._initial_tools: Dict[str, Tuple[Optional[str], Optional[str]]] = {}

    def set_program(
        self,
        machine_id: str,
        doc: MachineStepsDocument,
        frames: List[FrameRecord],
        program_name: str,
        *,
        terminal_checkpoint: Optional[Dict[str, Any]] = None,
        manifest_override: Optional[MachineManifest] = None,
        initial_pocket: Optional[str] = None,
        initial_tool_id: Optional[str] = None,
    ) -> None:
        with self._lock:
            self._programs[machine_id] = (doc, list(frames), program_name)
            if terminal_checkpoint is not None:
                self._terminal_checkpoints[machine_id] = terminal_checkpoint
            else:
                self._terminal_checkpoints.pop(machine_id, None)
            if manifest_override is not None:
                self._manifest_overrides[machine_id] = manifest_override
            else:
                self._manifest_overrides.pop(machine_id, None)
            if initial_pocket is not None or initial_tool_id is not None:
                self._initial_tools[machine_id] = (initial_pocket, initial_tool_id)
            else:
                self._initial_tools.pop(machine_id, None)

    def get_terminal_checkpoint(self, machine_id: str) -> Optional[Dict[str, Any]]:
        with self._lock:
            return self._terminal_checkpoints.get(machine_id)

    def get_manifest_override(self, machine_id: str) -> Optional[MachineManifest]:
        with self._lock:
            return self._manifest_overrides.get(machine_id)

    def get_initial_tool(self, machine_id: str) -> Tuple[Optional[str], Optional[str]]:
        with self._lock:
            return self._initial_tools.get(machine_id, (None, None))

    def get_program(
        self, machine_id: str
    ) -> Optional[Tuple[MachineStepsDocument, List[FrameRecord], str]]:
        with self._lock:
            entry = self._programs.get(machine_id)
            if entry is None:
                return None
            doc, frames, name = entry
            return doc, list(frames), name

    def clear_program(self, machine_id: str) -> None:
        with self._lock:
            self._programs.pop(machine_id, None)
            self._terminal_checkpoints.pop(machine_id, None)
            self._manifest_overrides.pop(machine_id, None)
            self._initial_tools.pop(machine_id, None)

    def reload_from_dir(
        self,
        machine_id: str,
        machine_dir: Path,
        manifest: MachineManifest,
    ) -> None:
        prog_file = Path(machine_dir) / "active_program.msteps.json"
        with self._lock:
            self._programs.pop(machine_id, None)
        if not prog_file.is_file():
            return
        try:
            raw = json.loads(prog_file.read_text(encoding="utf-8"))
            doc = MachineStepsDocument.model_validate(raw).model_copy(
                update={"machine_id": machine_id}
            )
            frames, _lines = compile_msteps_to_frames(doc, manifest)
            self.set_program(machine_id, doc, frames, doc.program_name)
        except (OSError, UnicodeDecodeError, json.JSONDecodeError, ValidationError, ValueError):
            pass


class SimSessionRegistry:
    """Thread-safe registry of live `/ws/sim` SimSession instances for REST synchronization."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._sessions: List["SimSession"] = []

    def register(self, session: "SimSession") -> None:
        with self._lock:
            if session not in self._sessions:
                self._sessions.append(session)

    def unregister(self, session: "SimSession") -> None:
        with self._lock:
            self._sessions = [s for s in self._sessions if s is not session]

    def sessions_for_machine(self, machine_id: str) -> List["SimSession"]:
        with self._lock:
            return [s for s in self._sessions if s.current_machine_id == machine_id]


class SimSession:
    """Per-connection simulation session backed by shared cached machine assets."""

    def __init__(
        self,
        store: MachineAssetStore,
        initial_machine_id: Optional[str] = None,
        *,
        tooling_manager: Optional[MachineToolingManager] = None,
        program_manager: Optional[GcodeProgramManager] = None,
    ) -> None:
        self.store = store
        self.tooling_manager = tooling_manager
        self.program_manager = program_manager
        self.bundle: Optional[MachineAssetBundle] = None
        self._manifest: Optional[MachineManifest] = None
        self._solids: Dict[str, LinkSolid] = {}
        self.solver: Optional[KinematicTreeSolver] = None
        self.collision: Optional[CollisionEngine] = None
        self.sensors: Optional[VirtualSensorEngine] = None
        self.player: Optional[TrajectoryPlayer] = None
        self.plugin: Optional[Any] = None
        self.pb_driver: Optional[PressbrakeTelemetryDriver] = None
        self.pb_cursor: int = 0
        self.axes: Dict[str, float] = {}
        self.spindle_on: bool = False
        self.is_rapid: bool = False
        self.cycle_started: bool = False
        self.active_pocket: Optional[str] = None
        self.active_tool_id: Optional[str] = None
        self._initial_active_pocket: Optional[str] = None
        self._initial_active_tool_id: Optional[str] = None
        self._is_m6_machine: bool = False
        self._frame_process_io: List[Dict[str, Any]] = []
        self._last_plugin_events: List[Dict[str, Any]] = []
        self._last_process_overlay: Optional[Dict[str, Any]] = None
        self._last_m6_frame_index: Optional[int] = None
        self._m6_checkpoints: Dict[int, Dict[str, Any]] = {}
        self._mesh_epoch: int = 0
        self._synced_stock_obj_id: Optional[Any] = None
        self._last_work_to_tool: np.ndarray = np.eye(4, dtype=np.float64)
        self._plc_prev_axes: Dict[str, float] = {}
        self._plc_in20_latched: bool = False
        self._plc_setter_overtravel_broken: bool = False
        self._plc_last_latch: Optional[ProbeTriggerEvent] = None
        self._plc_sil_stroke_poses: List[np.ndarray] = []
        self._session_lock = threading.Lock()
        # UI visibility preferences ONLY — NEVER passed to CollisionEngine!
        self.visibility_state: Dict[str, Any] = {"frameDisplayMode": "XRAY_GHOST"}
        self.load_machine(initial_machine_id or store.default_machine_id())

    @property
    def current_machine_id(self) -> Optional[str]:
        return self.bundle.machine_id if self.bundle is not None else None

    @property
    def total_cycle_frames(self) -> int:
        if self.pb_driver is not None:
            return len(self.pb_driver.cycle_frames)
        if self.player is not None:
            return len(self.player.frames)
        return 0

    @property
    def current_cycle_cursor(self) -> int:
        if self.pb_driver is not None:
            return self.pb_cursor
        if self.player is not None:
            return self.player.cursor
        return 0

    @property
    def active_mesh_version(self) -> Optional[int]:
        if self.pb_driver is not None:
            return self.pb_driver.plugin.mesh_version
        if self.plugin is not None:
            return self.plugin.mesh_version
        return None

    def _effective_mesh_epoch(self) -> int:
        player_epoch = self.player.plugin_replay_epoch if self.player is not None else 0
        return self._mesh_epoch + player_epoch

    @property
    def active_mesh_token(self) -> Tuple[int, Optional[int]]:
        return (self._effective_mesh_epoch(), self.active_mesh_version)

    def _flush_plc_sil_stroke_unlocked(self) -> bool:
        """Flush buffered headless-SIL cutting poses in a single BVH `step_process_sequence` pass."""
        if not self._plc_sil_stroke_poses:
            return False
        poses = list(self._plc_sil_stroke_poses)
        self._plc_sil_stroke_poses.clear()
        if isinstance(self.plugin, GrindingSubtractivePlugin) and len(poses) >= 2:
            out = self.plugin.step_process_sequence(
                poses,
                {
                    "spindle_on": True,
                    "is_rapid": False,
                    "defer_mesh_data": True,
                    "label": "PLC Live Sync",
                },
            )
            return bool(out.modified)
        return False

    def flush_plc_sil_stroke(self) -> bool:
        with self._session_lock:
            mod = self._flush_plc_sil_stroke_unlocked()
            if mod:
                self._sync_cut_stock_to_engines_unlocked()
            return mod

    def _sync_cut_stock_to_engines_unlocked(self) -> None:
        """DEF-06: Keep CollisionEngine & VirtualSensorEngine synced with cut workpiece stock."""
        if (
            self.plugin is None
            or self.collision is None
            or self.sensors is None
            or not hasattr(self.plugin, "stock_manifold")
            or not hasattr(self.plugin, "get_link_solid")
        ):
            return
        try:
            stock_tok: Any = (
                getattr(self.plugin, "stock_state_token")
                if hasattr(self.plugin, "stock_state_token")
                else id(getattr(self.plugin, "stock_manifold"))
            )
        except Exception:
            return
        if stock_tok == self._synced_stock_obj_id:
            return
        cut_solid = self.plugin.get_link_solid()
        if cut_solid is not None:
            self.collision.set_dynamic_solid(WORKPIECE_ID, cut_solid, mount_name="workpiece")
            self.sensors.set_dynamic_solid(WORKPIECE_ID, cut_solid, mount_name="workpiece")
            final_tok: Any = (
                getattr(self.plugin, "stock_state_token")
                if hasattr(self.plugin, "stock_state_token")
                else id(getattr(self.plugin, "stock_manifold"))
            )
            self._synced_stock_obj_id = final_tok
            if self.player is not None:
                self.player._synced_stock_obj_id = final_tok
                if self.player._fast_collision is not None and type(self.collision) is CollisionEngine:
                    self.player._fast_collision.refresh_dynamic_solid(WORKPIECE_ID, cut_solid)
                    self.player._fast_collision_sig = self.player._collision_cache_signature()

    def _plugin_telemetry(self) -> Tuple[Optional[float], Optional[int]]:
        if self.plugin is None:
            return None, None
        return self.plugin.removed_volume_mm3, self.plugin.mesh_version

    def _build_m6_io(
        self,
        kin_state: KinematicState,
        *,
        base_io: Optional[Dict[str, Any]] = None,
        spindle_on: bool = False,
        is_rapid: bool = False,
    ) -> Dict[str, Any]:
        io_dict: Dict[str, Any] = dict(base_io) if base_io else {}
        io_dict.setdefault("spindle_on", bool(spindle_on))
        io_dict.setdefault("is_rapid", bool(is_rapid))
        io_dict["axes"] = dict(self.axes)
        io_dict["t_world_work"] = kin_state.mount_poses.get(
            "workpiece", np.eye(4, dtype=np.float64)
        )
        io_dict["t_world_tool"] = kin_state.mount_poses.get(
            "active_tool",
            kin_state.mount_poses.get("tool", np.eye(4, dtype=np.float64)),
        )
        if "J_A1" in kin_state.joint_values and "J_A2" in kin_state.joint_values:
            io_dict.setdefault("a1_deg", float(kin_state.joint_values["J_A1"]))
            io_dict.setdefault("a2_deg", float(kin_state.joint_values["J_A2"]))
        if "R" in self.axes:
            io_dict.setdefault("wrist_r_deg", float(self.axes["R"]))
        return io_dict

    def _refresh_m6_idle_overlay_unlocked(self, kin_state: KinematicState) -> None:
        if not self._is_m6_machine or self.plugin is None:
            self._last_process_overlay = None
            self._last_plugin_events = []
            return
        idle_io = self._build_m6_io(
            kin_state,
            base_io={
                "laser_on": False,
                "DO_ArcStart": False,
                "DO_Fluid_Needle": False,
                "DO_Atomizing_Air": False,
                "DI_BoothFan_OK": True,
                "DI_TorchCrash_OK": True,
                "gas_ok": True,
            },
            spindle_on=False,
            is_rapid=False,
        )
        self.plugin.step_process(kin_state.work_to_tool, kin_state.work_to_tool, idle_io)
        self._last_process_overlay = self.plugin.last_overlay
        self._last_plugin_events = list(self.plugin.last_events)

    def load_machine(self, machine_id: str) -> None:
        with self._session_lock:
            bundle = self.store.get_bundle(machine_id)
            if self.tooling_manager is not None:
                # Ensure disk tooling.json / tools.json (if present) are loaded & mounted
                tooling_cfg: Optional[MachineToolingConfig] = self.tooling_manager.get_config(
                    bundle.machine_id
                )
            else:
                tooling_cfg = None

            has_mounted_bundle_tool = (
                self.tooling_manager is not None
                and self.tooling_manager.get_mounted_tool_id(bundle.machine_id) is not None
            )
            prog_manifest_override = (
                self.program_manager.get_manifest_override(bundle.machine_id)
                if self.program_manager is not None
                else None
            )
            prog_init_pocket, prog_init_tool_id = (
                self.program_manager.get_initial_tool(bundle.machine_id)
                if self.program_manager is not None
                else (None, None)
            )
            session_manifest = (
                prog_manifest_override
                if prog_manifest_override is not None
                else (
                    bundle.manifest
                    if has_mounted_bundle_tool
                    else (bundle.base_manifest or bundle.manifest)
                )
            )
            if prog_manifest_override is not None and has_mounted_bundle_tool:
                # Preserve mounted wheel geometry revision on top of swiveled kinematics
                mounted_wheel_geom = next(
                    (lk.geometry for lk in bundle.manifest.links if lk.id == "grinding_wheel"),
                    None,
                )
                if mounted_wheel_geom is not None:
                    m_dump = session_manifest.model_dump()
                    for lk_d in m_dump["links"]:
                        if lk_d["id"] == "grinding_wheel":
                            lk_d["geometry"] = mounted_wheel_geom.model_dump()
                            break
                    session_manifest = MachineManifest.model_validate(m_dump)
            session_solids = dict(
                bundle.solids
                if has_mounted_bundle_tool
                else (bundle.base_solids or bundle.solids)
            )
            if prog_manifest_override is not None and (not has_mounted_bundle_tool):
                ref_manifest = bundle.base_manifest or bundle.manifest
                ref_geoms = {lk.id: lk.geometry for lk in ref_manifest.links}
                for lk_ovr in session_manifest.links:
                    if ref_geoms.get(lk_ovr.id) != lk_ovr.geometry:
                        session_solids[lk_ovr.id] = build_link_solid(
                            lk_ovr, base_dir=bundle.machine_dir
                        )
            solver = KinematicTreeSolver(session_manifest)
            collision = CollisionEngine(session_manifest, session_solids)
            sensors = VirtualSensorEngine(session_manifest, solver, session_solids)

            pb_driver: Optional[PressbrakeTelemetryDriver] = None
            plugin: Optional[Any] = None
            player: Optional[TrajectoryPlayer] = None
            is_m6 = session_manifest.machine_category in M6_PROCESS_CATEGORIES
            frame_process_io: List[Dict[str, Any]] = []

            if session_manifest.machine_category == "pressbrake":
                pb_driver = PressbrakeTelemetryDriver(
                    session_manifest,
                    solids=session_solids,
                    base_dir=bundle.machine_dir,
                    initial_program=bundle.pressbrake_program,
                )
                solver = pb_driver.solver
                collision = pb_driver.collision
            else:
                if bundle.workpiece_solid is not None:
                    collision.set_dynamic_solid(
                        WORKPIECE_ID, bundle.workpiece_solid, mount_name="workpiece"
                    )
                    sensors.set_dynamic_solid(
                        WORKPIECE_ID, bundle.workpiece_solid, mount_name="workpiece"
                    )

                target_tool_link = (
                    resolve_target_tool_link_id(
                        session_manifest,
                        tooling_cfg.target_tool_link_id if tooling_cfg is not None else None,
                    )
                    or "grinding_wheel"
                )
                if is_m6:
                    wp_cfg = (
                        bundle.cycle_data.get("workpiece")
                        if bundle.cycle_data is not None
                        else None
                    )
                    plugin = _create_m6_plugin(
                        session_manifest.machine_category,
                        wp_cfg if isinstance(wp_cfg, dict) else None,
                    )
                    frame_process_io = _expand_cycle_process_io(bundle.cycle_data)
                elif (
                    session_manifest.machine_category == "grinder"
                    and bundle.workpiece_solid is not None
                    and target_tool_link in session_solids
                ):
                    init_wheel_solid = session_solids[target_tool_link]
                    wheel_link_spec = next(
                        (lk.geometry for lk in session_manifest.links if lk.id == target_tool_link),
                        None,
                    )
                    if (
                        prog_init_tool_id is not None
                        and self.tooling_manager is not None
                    ):
                        _lnk, init_t1_solid, init_t1_geom = (
                            self.tooling_manager.mount_playback_tool_for_session(
                                bundle.machine_id,
                                tool_id=prog_init_tool_id,
                            )
                        )
                        if init_t1_solid is not None:
                            init_wheel_solid = init_t1_solid
                        if init_t1_geom is not None:
                            wheel_link_spec = init_t1_geom
                    plugin = GrindingSubtractivePlugin(
                        wheel_manifold=init_wheel_solid.manifold,
                        wheel_spec=wheel_link_spec,
                    )
                    stock_params: Dict[str, Any] = {"workpiece_solid": bundle.workpiece_solid}
                    if bundle.cycle_data is not None and bundle.cycle_data.get("workpiece") is not None:
                        wp_cfg = bundle.cycle_data["workpiece"]
                        stock_params["diameter_mm"] = float(wp_cfg["diameter_mm"])
                        stock_params["length_mm"] = float(wp_cfg["length_mm"])
                        stock_params["stickout_mm"] = float(
                            wp_cfg.get("stickout_mm", wp_cfg["length_mm"])
                        )
                    plugin.initialize_workpiece(stock_params)

                if (
                    self.program_manager is not None
                    and self.program_manager.get_program(bundle.machine_id) is not None
                ):
                    prog_doc, prog_frames, prog_name = self.program_manager.get_program(bundle.machine_id)  # type: ignore[misc]
                    player = TrajectoryPlayer.from_manifest_and_frames(
                        session_manifest,
                        bundle.machine_dir,
                        prog_frames,
                        cycle_name=prog_name,
                        solids=session_solids,
                        workpiece_solid=bundle.workpiece_solid,
                        solver=solver,
                        collision=collision,
                        sensors=sensors,
                        process_plugin=None if is_m6 else plugin,
                        start_axes=prog_doc.initial_axes or home_axes_for_manifest(session_manifest),
                    )
                    player.tool_swap_callback = self._maybe_swap_tool_for_frame_unlocked
                    term_cp = self.program_manager.get_terminal_checkpoint(bundle.machine_id)
                    if term_cp is not None and prog_frames and (not is_m6):
                        player._plugin_checkpoints[len(prog_frames) - 1] = term_cp
                elif bundle.cycle_data is not None:
                    player = TrajectoryPlayer.from_manifest_and_cycle(
                        session_manifest,
                        bundle.machine_dir,
                        bundle.cycle_data,
                        solids=session_solids,
                        workpiece_solid=bundle.workpiece_solid,
                        solver=solver,
                        collision=collision,
                        sensors=sensors,
                        process_plugin=None if is_m6 else plugin,
                    )
                    player.tool_swap_callback = self._maybe_swap_tool_for_frame_unlocked

            self.bundle = bundle
            self._manifest = session_manifest
            self._solids = session_solids
            self.solver = solver
            self.collision = collision
            self.sensors = sensors
            self.player = player
            self.plugin = plugin
            self.pb_driver = pb_driver
            self.pb_cursor = 0
            self.axes = home_axes_for_manifest(session_manifest)
            self.spindle_on = False
            self.is_rapid = False
            self.cycle_started = False
            self.active_pocket = None
            self.active_tool_id = None
            if self.tooling_manager is not None and tooling_cfg is not None:
                self.active_pocket = tooling_cfg.active_pocket
                mounted_tid = self.tooling_manager.get_mounted_tool_id(bundle.machine_id)
                if mounted_tid is not None:
                    self.active_tool_id = mounted_tid
                    self._initial_active_pocket = (
                        prog_init_pocket
                        if prog_init_pocket is not None
                        else tooling_cfg.active_pocket
                    )
                    self._initial_active_tool_id = (
                        prog_init_tool_id if prog_init_tool_id is not None else mounted_tid
                    )
                else:
                    self._initial_active_pocket = prog_init_pocket
                    self._initial_active_tool_id = prog_init_tool_id
            else:
                self._initial_active_pocket = prog_init_pocket
                self._initial_active_tool_id = prog_init_tool_id
            self._is_m6_machine = is_m6
            self._frame_process_io = frame_process_io
            self._last_m6_frame_index = None
            self._m6_checkpoints.clear()
            self._mesh_epoch += 1
            self._synced_stock_obj_id = None
            self._last_plugin_events = []
            self._last_process_overlay = None
            home_kin = solver.solve(self.axes, enforce_limits=False)
            self._last_work_to_tool = home_kin.work_to_tool
            self._plc_prev_axes = dict(self.axes)
            self._plc_in20_latched = False
            self._plc_setter_overtravel_broken = False
            self._plc_last_latch = None
            if is_m6:
                self._refresh_m6_idle_overlay_unlocked(home_kin)

    def _active_manifest_unlocked(self) -> MachineManifest:
        assert self.bundle is not None
        return self._manifest if self._manifest is not None else self.bundle.manifest

    def restore_axes(self, axes_map: Mapping[str, Any]) -> None:
        """Restore valid machine axes after an in-place manifest refresh (`DEF-12`)."""
        with self._session_lock:
            if self.bundle is None or self.solver is None:
                return
            active_manifest = self._active_manifest_unlocked()
            for ax_name, raw_val in axes_map.items():
                if str(ax_name) in active_manifest.axis_mapping:
                    try:
                        val = float(raw_val)
                    except (TypeError, ValueError):
                        continue
                    if math.isfinite(val):
                        self.axes[str(ax_name)] = val
            curr_kin = self.solver.solve(self.axes, enforce_limits=False)
            self._last_work_to_tool = curr_kin.work_to_tool
            self._plc_prev_axes = dict(self.axes)

    def _sync_tool_solid_unlocked(
        self,
        link_id: str,
        new_solid: LinkSolid,
        *,
        pocket_id: Optional[str] = None,
        tool_id: Optional[str] = None,
        wheel_geom_override: Optional[Any] = None,
        clear_active_tool: bool = False,
    ) -> None:
        assert self.bundle is not None
        next_solids = dict(self._solids)
        next_solids[link_id] = new_solid
        self._solids = next_solids

        active_manifest = self._active_manifest_unlocked()
        if wheel_geom_override is not None:
            manifest_data = active_manifest.model_dump()
            for link_dict in manifest_data["links"]:
                if link_dict["id"] == link_id:
                    prev_rev = int(link_dict.get("geometry", {}).get("mesh_revision", 1))
                    geom_dict = wheel_geom_override.model_dump()
                    geom_dict["mesh_revision"] = max(prev_rev + 1, int(geom_dict.get("mesh_revision", 1)))
                    link_dict["geometry"] = geom_dict
                    break
            active_manifest = MachineManifest.model_validate(manifest_data)
            self._manifest = active_manifest

        solver = KinematicTreeSolver(active_manifest)
        collision = CollisionEngine(active_manifest, self._solids)
        sensors = VirtualSensorEngine(active_manifest, solver, self._solids)
        if self.bundle.workpiece_solid is not None:
            collision.set_dynamic_solid(
                WORKPIECE_ID, self.bundle.workpiece_solid, mount_name="workpiece"
            )
            sensors.set_dynamic_solid(
                WORKPIECE_ID, self.bundle.workpiece_solid, mount_name="workpiece"
            )
        self.solver = solver
        self.collision = collision
        self.sensors = sensors
        self._synced_stock_obj_id = None
        self._sync_cut_stock_to_engines_unlocked()
        if self.player is not None:
            self.player.update_solids_and_engines(
                manifest=active_manifest,
                solids=self._solids,
                collision=collision,
                sensors=sensors,
            )
        target_tool_link = resolve_target_tool_link_id(active_manifest)
        if isinstance(self.plugin, GrindingSubtractivePlugin) and link_id == (
            target_tool_link or "grinding_wheel"
        ):
            self._flush_plc_sil_stroke_unlocked()
            wheel_geom = wheel_geom_override or next(
                (lk.geometry for lk in active_manifest.links if lk.id == link_id),
                None,
            )
            self.plugin.set_wheel_manifold(new_solid.manifold, wheel_spec=wheel_geom)
        if pocket_id is not None:
            self.active_pocket = pocket_id
        if clear_active_tool:
            self.active_tool_id = None
        elif tool_id is not None:
            self.active_tool_id = tool_id

    def sync_tool_solid(
        self,
        link_id: str,
        new_solid: LinkSolid,
        *,
        pocket_id: Optional[str] = None,
        tool_id: Optional[str] = None,
    ) -> Dict[str, Any]:
        with self._session_lock:
            if self.bundle is None:
                raise RuntimeError("No machine loaded")
            self._manifest = self.bundle.base_manifest or self.bundle.manifest
            self._initial_active_pocket = pocket_id
            self._initial_active_tool_id = tool_id
            self._sync_tool_solid_unlocked(
                link_id,
                new_solid,
                pocket_id=pocket_id,
                tool_id=tool_id,
            )
            return self._snapshot_unlocked("Tool Mounted")

    def load_compiled_frames(
        self,
        frames: List[FrameRecord],
        *,
        program_name: str = "G-Code Program",
        initial_axes: Optional[Dict[str, float]] = None,
    ) -> Tuple[Dict[str, Any], Optional[bytes]]:
        """Install compiled G-code/MachineSteps frames into the live session and reset stock."""
        with self._session_lock:
            assert self.bundle is not None and self.solver is not None
            assert self.collision is not None and self.sensors is not None
            if self.pb_driver is not None:
                raise HTTPException(
                    status_code=400,
                    detail="Pressbrake machines do not support TrajectoryPlayer G-code loading",
                )

            had_cut = self.plugin is not None and (
                self.plugin.removed_volume_mm3 > 0.0
                or self.plugin.mesh_version > 0
                or getattr(self.plugin, "deposited_volume_mm3", 0.0) > 0.0
            )
            if self.plugin is not None:
                self.plugin.reset()
            self._synced_stock_obj_id = None
            self._sync_cut_stock_to_engines_unlocked()

            prog_override = (
                self.program_manager.get_manifest_override(self.bundle.machine_id)
                if self.program_manager is not None
                else None
            )
            if prog_override is None and self._manifest is not None and self._manifest != self.bundle.manifest:
                self._manifest = self.bundle.manifest
                self.solver = KinematicTreeSolver(self._manifest)
                self.collision = CollisionEngine(self._manifest, self._solids)
                self.sensors = VirtualSensorEngine(self._manifest, self.solver, self._solids)
                if self.bundle.workpiece_solid is not None:
                    self.collision.set_dynamic_solid(
                        WORKPIECE_ID, self.bundle.workpiece_solid, mount_name="workpiece"
                    )
                    self.sensors.set_dynamic_solid(
                        WORKPIECE_ID, self.bundle.workpiece_solid, mount_name="workpiece"
                    )
                self._synced_stock_obj_id = None
                self._sync_cut_stock_to_engines_unlocked()

            active_manifest = self._active_manifest_unlocked()
            start_axes = (
                dict(initial_axes)
                if initial_axes
                else home_axes_for_manifest(active_manifest)
            )
            self.player = TrajectoryPlayer.from_manifest_and_frames(
                active_manifest,
                self.bundle.machine_dir,
                frames,
                cycle_name=program_name,
                solids=self._solids,
                workpiece_solid=self.bundle.workpiece_solid,
                solver=self.solver,
                collision=self.collision,
                sensors=self.sensors,
                process_plugin=None if self._is_m6_machine else self.plugin,
                start_axes=start_axes,
            )
            self.player.tool_swap_callback = self._maybe_swap_tool_for_frame_unlocked
            self.axes = dict(start_axes)
            self.spindle_on = False
            self.is_rapid = False
            self.cycle_started = False
            self._frame_process_io = []
            self._last_m6_frame_index = None
            self._m6_checkpoints.clear()
            self._mesh_epoch += 1
            self._last_plugin_events = []
            self._last_process_overlay = None
            home_kin = self.solver.solve(self.axes, enforce_limits=False)
            self._last_work_to_tool = home_kin.work_to_tool
            if self._is_m6_machine:
                self._refresh_m6_idle_overlay_unlocked(home_kin)

            bin_payload = (
                self.plugin.get_mesh_binary()
                if (had_cut and self.plugin is not None)
                else None
            )
            if frames:
                frame0, _ = self._step_frame_unlocked(0)
                self.cycle_started = False
                return frame0, bin_payload
            return self._snapshot_unlocked("Program Loaded"), bin_payload

    def sync_certified_run(
        self,
        *,
        frames: List[FrameRecord],
        cert_plugin: GrindingSubtractivePlugin,
        tool_recipe: GrinderToolRecipe,
        wheel_def: Optional[ToolDefinition],
        workpiece_solid: LinkSolid,
        program_name: str,
        verdict: str,
        initial_axes: Optional[Dict[str, float]] = None,
        fallback_latch: Optional[ProbeTriggerEvent] = None,
        manifest_override: Optional[MachineManifest] = None,
        initial_pocket: Optional[str] = None,
        initial_tool_id: Optional[str] = None,
        active_pocket: Optional[str] = None,
    ) -> Tuple[Dict[str, Any], bytes]:
        """Synchronize completed M10 CAM certification trajectory & post-grind 3D stock into session."""
        with self._session_lock:
            assert self.bundle is not None and self.solver is not None
            assert self.collision is not None and self.sensors is not None

            if manifest_override is not None:
                self._manifest = manifest_override
            else:
                self._manifest = self.bundle.manifest
                self.solver = KinematicTreeSolver(self._manifest)
                self.collision = CollisionEngine(self._manifest, self._solids)
                self.sensors = VirtualSensorEngine(self._manifest, self.solver, self._solids)
                if self.bundle.workpiece_solid is not None:
                    self.collision.set_dynamic_solid(
                        WORKPIECE_ID, self.bundle.workpiece_solid, mount_name="workpiece"
                    )
                    self.sensors.set_dynamic_solid(
                        WORKPIECE_ID, self.bundle.workpiece_solid, mount_name="workpiece"
                    )
            self._initial_active_pocket = initial_pocket
            self._initial_active_tool_id = initial_tool_id

            if wheel_def is not None:
                wheel_solid = build_tool_link_solid(wheel_def)
                wheel_geom = tool_to_geometry_spec(wheel_def)
                self._sync_tool_solid_unlocked(
                    "grinding_wheel",
                    wheel_solid,
                    pocket_id=active_pocket,
                    tool_id=wheel_def.tool_id,
                    wheel_geom_override=wheel_geom,
                )
            else:
                if manifest_override is not None:
                    ovr_wheel_lk = next(
                        (lk for lk in manifest_override.links if lk.id == "grinding_wheel"),
                        None,
                    )
                    if ovr_wheel_lk is not None:
                        ovr_wheel_solid = build_link_solid(
                            ovr_wheel_lk, base_dir=self.bundle.machine_dir
                        )
                        self._sync_tool_solid_unlocked(
                            "grinding_wheel",
                            ovr_wheel_solid,
                            wheel_geom_override=ovr_wheel_lk.geometry,
                            clear_active_tool=True,
                        )
                else:
                    base_manifest = self.bundle.base_manifest or self.bundle.manifest
                    base_solids = self.bundle.base_solids or self.bundle.solids
                    if "grinding_wheel" in base_solids:
                        native_geom = next(
                            (lk.geometry for lk in base_manifest.links if lk.id == "grinding_wheel"),
                            None,
                        )
                        self._sync_tool_solid_unlocked(
                            "grinding_wheel",
                            base_solids["grinding_wheel"],
                            wheel_geom_override=native_geom,
                            clear_active_tool=True,
                        )

            active_manifest = self._active_manifest_unlocked()
            active_wheel_solid = self._solids["grinding_wheel"]
            active_wheel_geom = next(
                (lk.geometry for lk in active_manifest.links if lk.id == "grinding_wheel"),
                None,
            )

            init_cp_wheel_solid = active_wheel_solid
            init_cp_wheel_geom = active_wheel_geom
            if (
                initial_tool_id is not None
                and self.tooling_manager is not None
                and (wheel_def is None or initial_tool_id != wheel_def.tool_id)
            ):
                _lnk_i, s_t1, g_t1 = self.tooling_manager.mount_playback_tool_for_session(
                    self.bundle.machine_id,
                    tool_id=initial_tool_id,
                )
                if s_t1 is not None:
                    init_cp_wheel_solid = s_t1
                if g_t1 is not None:
                    init_cp_wheel_geom = g_t1

            session_plugin = GrindingSubtractivePlugin(
                wheel_manifold=init_cp_wheel_solid.manifold,
                wheel_spec=init_cp_wheel_geom,
            )
            session_plugin.initialize_workpiece(
                {
                    "workpiece_solid": workpiece_solid,
                    "diameter_mm": tool_recipe.effective_diameter_mm,
                    "length_mm": tool_recipe.effective_length_mm,
                    "stickout_mm": tool_recipe.effective_stickout_mm,
                }
            )
            initial_cp = session_plugin.capture_checkpoint()
            session_plugin.restore_checkpoint(cert_plugin.capture_checkpoint())
            self.plugin = session_plugin

            start_axes = (
                dict(initial_axes)
                if initial_axes
                else home_axes_for_manifest(active_manifest)
            )
            cloned_frames: List[FrameRecord] = [
                FrameRecord(
                    frame_index=f.frame_index,
                    segment_index=f.segment_index,
                    label=f.label,
                    axes=dict(f.axes),
                    spindle_on=f.spindle_on,
                    is_rapid=f.is_rapid,
                    arm_probe=f.arm_probe,
                    kin_state=f.kin_state,
                    collision_report=f.collision_report,
                    probe_event=f.probe_event,
                    process_io=dict(f.process_io) if f.process_io else None,
                    process_output=f.process_output,
                    source_line=f.source_line,
                    source_text=f.source_text,
                    active_pocket=f.active_pocket,
                    active_tool_id=f.active_tool_id,
                    feed_mode=f.feed_mode,
                )
                for f in frames
            ]

            self.player = TrajectoryPlayer.from_manifest_and_frames(
                active_manifest,
                self.bundle.machine_dir,
                cloned_frames,
                cycle_name=program_name,
                solids=self._solids,
                workpiece_solid=workpiece_solid,
                solver=self.solver,
                collision=self.collision,
                sensors=self.sensors,
                process_plugin=session_plugin,
                start_axes=start_axes,
            )
            self.player.tool_swap_callback = self._maybe_swap_tool_for_frame_unlocked
            init_wtt = self.solver.solve(start_axes, enforce_limits=False).work_to_tool
            self.player._plugin_checkpoints[-1] = {
                "plugin": initial_cp,
                "last_work_to_tool": init_wtt.copy(),
                "last_plugin_frame_index": None,
            }

            self._mesh_epoch += 1
            self._synced_stock_obj_id = None
            self._sync_cut_stock_to_engines_unlocked()

            last_probe = fallback_latch
            for f in cloned_frames:
                if f.probe_event is not None:
                    last_probe = f.probe_event

            if cloned_frames:
                last_idx = len(cloned_frames) - 1
                last_rec = self.player.frames[last_idx]
                kin_st = (
                    last_rec.kin_state
                    if last_rec.kin_state is not None
                    else self.solver.solve(last_rec.axes, enforce_limits=False)
                )
                col_rep = (
                    last_rec.collision_report
                    if last_rec.collision_report is not None
                    else self.collision.check(
                        kin_st,
                        ProcessIOState(
                            spindle_on=last_rec.spindle_on,
                            is_rapid=last_rec.is_rapid,
                        ),
                    )
                )
                last_rec.kin_state = kin_st
                last_rec.collision_report = col_rep
                self.player.cursor = last_idx
                self.player.last_latch = last_probe
                self.player._last_plugin_frame_index = last_idx
                self.player._last_work_to_tool = kin_st.work_to_tool.copy()
                self.player._plugin_checkpoints[last_idx] = {
                    "plugin": session_plugin.capture_checkpoint(),
                    "last_work_to_tool": kin_st.work_to_tool.copy(),
                    "last_plugin_frame_index": last_idx,
                }
                self.axes = dict(last_rec.axes)
                self.spindle_on = bool(last_rec.spindle_on)
                self.is_rapid = bool(last_rec.is_rapid)
                self.cycle_started = True
                self._last_work_to_tool = kin_st.work_to_tool
                self._plc_prev_axes = dict(self.axes)

                sim_frame = _build_sim_state_frame(
                    manifest=active_manifest,
                    label=f"Certified {verdict}: {program_name}",
                    axes=self.axes,
                    spindle_on=self.spindle_on,
                    kin_state=kin_st,
                    collision_report=col_rep,
                    probe_latch=last_probe,
                    total_frames=len(cloned_frames),
                    frame_index=last_idx,
                    has_workpiece=True,
                    stock_removed_volume_mm3=session_plugin.removed_volume_mm3,
                    stock_mesh_version=session_plugin.mesh_version,
                    gcode_line=last_rec.source_line,
                    gcode_block=last_rec.source_text,
                    active_pocket=last_rec.active_pocket or self.active_pocket,
                    active_tool_id=last_rec.active_tool_id or self.active_tool_id,
                    feed_mode=last_rec.feed_mode,
                )
            else:
                self.axes = dict(start_axes)
                self.spindle_on = False
                self.is_rapid = False
                self.cycle_started = False
                sim_frame = self._snapshot_unlocked(f"Certified {verdict}: {program_name}")

            return sim_frame, session_plugin.get_mesh_binary()

    def _snapshot_pressbrake_unlocked(
        self,
        label: str = "Manual Jog",
        cycle_phase: str = "Idle",
    ) -> Dict[str, Any]:
        assert self.pb_driver is not None and self.bundle is not None
        kin_state = self.pb_driver.solver.solve(self.axes, enforce_limits=False)
        calib = self.pb_driver.program.calibration or MachineCalibrationLimitsDto()
        report = evaluate_pressbrake_safety(
            manifest=self.pb_driver.manifest,
            collision_engine=self.pb_driver.collision,
            kin_state=kin_state,
            plugin=self.pb_driver.plugin,
            cycle_phase=cycle_phase,
            punch=self.pb_driver.program.punch,
            die=self.pb_driver.program.die,
            calibration=calib,
        )
        skew_val = (
            float(kin_state.y1_y2_skew_mm)
            if kin_state.y1_y2_skew_mm is not None
            else float(self.axes.get("Y2", 0.0) - self.axes.get("Y1", 0.0))
        )
        return build_pressbrake_sim_state_frame(
            manifest=self.pb_driver.manifest,
            label=label,
            axes=self.axes,
            kin_state=kin_state,
            collision_report=report,
            total_frames=len(self.pb_driver.cycle_frames),
            frame_index=self.pb_cursor,
            cycle_phase=cycle_phase,
            pedal="Released",
            safety_sto_latched=False,
            y1_y2_skew_mm=skew_val,
            crowning_mm=float(self.axes.get("CROWN", 0.0)),
            active_fault_codes=[],
            workpiece_deform=self.pb_driver.plugin.workpiece_deform,
            mesh_version=self.pb_driver.plugin.mesh_version,
        )

    def _snapshot_unlocked(self, label: str = "Manual Jog") -> Dict[str, Any]:
        assert self.bundle is not None and self.solver is not None and self.collision is not None
        if self.pb_driver is not None:
            return self._snapshot_pressbrake_unlocked(label=label, cycle_phase="Idle")
        self._sync_cut_stock_to_engines_unlocked()
        kin_state = self.solver.solve(self.axes, enforce_limits=False)
        report = self.collision.check(
            kin_state,
            ProcessIOState(spindle_on=self.spindle_on, is_rapid=self.is_rapid),
        )
        total_frames = len(self.player.frames) if self.player is not None else 0
        frame_index = self.player.cursor if self.player is not None else 0
        latch = self.player.last_latch if self.player is not None else None
        removed_vol, mesh_ver = self._plugin_telemetry()
        cur_rec = (
            self.player.frames[frame_index]
            if (self.player is not None and 0 <= frame_index < total_frames)
            else None
        )
        active_manifest = self._active_manifest_unlocked()
        return _build_sim_state_frame(
            manifest=active_manifest,
            label=label,
            axes=self.axes,
            spindle_on=self.spindle_on,
            kin_state=kin_state,
            collision_report=report,
            probe_latch=latch,
            total_frames=total_frames,
            frame_index=frame_index,
            has_workpiece=self.bundle.workpiece_solid is not None,
            stock_removed_volume_mm3=removed_vol,
            stock_mesh_version=mesh_ver,
            process_overlay=self._last_process_overlay,
            extra_events=self._last_plugin_events if self._is_m6_machine else None,
            gcode_line=cur_rec.source_line if cur_rec is not None else None,
            gcode_block=cur_rec.source_text if cur_rec is not None else None,
            active_pocket=(
                cur_rec.active_pocket
                if (self.cycle_started and cur_rec is not None and cur_rec.active_pocket is not None)
                else self.active_pocket
            ),
            active_tool_id=(
                cur_rec.active_tool_id
                if (self.cycle_started and cur_rec is not None and cur_rec.active_tool_id is not None)
                else self.active_tool_id
            ),
            feed_mode=cur_rec.feed_mode if cur_rec is not None else None,
        )

    def snapshot(self, label: str = "Manual Jog") -> Dict[str, Any]:
        with self._session_lock:
            return self._snapshot_unlocked(label)

    def jog_with_flag(
        self,
        axes_update: Dict[str, Any],
        *,
        spindle_on: Optional[bool] = None,
        is_rapid: Optional[bool] = None,
        process_io: Optional[Dict[str, Any]] = None,
    ) -> Tuple[Dict[str, Any], bool]:
        with self._session_lock:
            assert self.bundle is not None and self.solver is not None and self.collision is not None
            for axis_name, val in axes_update.items():
                self.axes[str(axis_name)] = float(val)
            if spindle_on is not None:
                self.spindle_on = bool(spindle_on)
            if is_rapid is not None:
                self.is_rapid = bool(is_rapid)

            if self.pb_driver is not None:
                y1 = float(self.axes.get("Y1", 83.0))
                y2 = float(self.axes.get("Y2", y1))
                y_tip = 0.5 * (y1 + y2)
                t = self.pb_driver.plugin.thickness_mm
                step0 = self.pb_driver.program.part.bends[0]
                d_max = (
                    float(step0.calculation.penetrationDepthMm)
                    if (step0.calculation and step0.calculation.penetrationDepthMm)
                    else 5.42
                )
                if y_tip < t:
                    d_est = max(0.0, t - y_tip)
                    alpha_est = compute_bend_angle_from_penetration(
                        d_est, d_max, float(step0.targetAngleDeg)
                    )
                    modified = self.pb_driver.plugin.set_bend_state(
                        penetration_depth_mm=d_est,
                        bend_angle_deg=alpha_est,
                        punch_tip_y_mm=y_tip,
                    )
                    phase = "Bending"
                else:
                    modified = self.pb_driver.plugin.set_bend_state(
                        penetration_depth_mm=0.0,
                        bend_angle_deg=self.pb_driver.plugin.bend_angle_deg,
                        punch_tip_y_mm=y_tip,
                    )
                    phase = "Idle"
                return self._snapshot_pressbrake_unlocked(label="Manual Jog", cycle_phase=phase), modified

            if not self.spindle_on or self.is_rapid:
                self._sync_cut_stock_to_engines_unlocked()
            kin_state = self.solver.solve(self.axes, enforce_limits=False)
            report = self.collision.check(
                kin_state,
                ProcessIOState(spindle_on=self.spindle_on, is_rapid=self.is_rapid),
            )
            t_prev = self._last_work_to_tool
            t_curr = kin_state.work_to_tool
            self._last_work_to_tool = t_curr

            modified = False
            if self.plugin is not None:
                if self._is_m6_machine:
                    m6_io = self._build_m6_io(
                        kin_state,
                        base_io=process_io,
                        spindle_on=self.spindle_on,
                        is_rapid=self.is_rapid,
                    )
                    m6_io["label"] = "Manual Jog"
                    out = self.plugin.step_process(t_prev, t_curr, m6_io)
                    modified = bool(out.modified)
                    self._last_plugin_events = list(self.plugin.last_events)
                    self._last_process_overlay = self.plugin.last_overlay
                else:
                    out = self.plugin.step_process(
                        t_prev,
                        t_curr,
                        {
                            "spindle_on": self.spindle_on,
                            "is_rapid": self.is_rapid,
                            "label": "Manual Jog",
                        },
                    )
                    modified = out.modified
                if modified:
                    self._sync_cut_stock_to_engines_unlocked()

            total_frames = len(self.player.frames) if self.player is not None else 0
            frame_index = self.player.cursor if self.player is not None else 0
            latch = self.player.last_latch if self.player is not None else None
            removed_vol, mesh_ver = self._plugin_telemetry()
            active_manifest = self._active_manifest_unlocked()
            frame = _build_sim_state_frame(
                manifest=active_manifest,
                label="Manual Jog",
                axes=self.axes,
                spindle_on=self.spindle_on,
                kin_state=kin_state,
                collision_report=report,
                probe_latch=latch,
                total_frames=total_frames,
                frame_index=frame_index,
                has_workpiece=self.bundle.workpiece_solid is not None,
                stock_removed_volume_mm3=removed_vol,
                stock_mesh_version=mesh_ver,
                process_overlay=self._last_process_overlay,
                extra_events=self._last_plugin_events if self._is_m6_machine else None,
                active_pocket=self.active_pocket,
                active_tool_id=self.active_tool_id,
            )
            return frame, modified

    def jog(
        self,
        axes_update: Dict[str, Any],
        *,
        spindle_on: Optional[bool] = None,
        is_rapid: Optional[bool] = None,
        process_io: Optional[Dict[str, Any]] = None,
    ) -> Dict[str, Any]:
        frame, _ = self.jog_with_flag(
            axes_update,
            spindle_on=spindle_on,
            is_rapid=is_rapid,
            process_io=process_io,
        )
        return frame

    def apply_plc_step(
        self,
        axes_update: Dict[str, Any],
        process_io: Dict[str, Any],
    ) -> Tuple[Dict[str, Any], Optional[bytes], Dict[str, Any]]:
        """Apply one live PLC scan (`axes` + `process_io`) and return `(frame, mesh_bytes, feedback)`."""
        with self._session_lock:
            assert self.bundle is not None and self.solver is not None and self.collision is not None
            active_manifest = self._active_manifest_unlocked()
            prev_axes = dict(self._plc_prev_axes) if self._plc_prev_axes else dict(self.axes)
            joint_to_axis = {
                jid: ax for ax, jid in active_manifest.axis_mapping.items()
            }
            for raw_key, val in axes_update.items():
                key = str(raw_key)
                target_ax = (
                    key
                    if key in active_manifest.axis_mapping
                    else joint_to_axis.get(key, key)
                )
                self.axes[target_ax] = float(val)

            if "spindle_on" in process_io:
                self.spindle_on = bool(process_io["spindle_on"])
            else:
                for p_flag in ("laser_on", "DO_ArcStart", "DO_Fluid_Needle"):
                    if p_flag in process_io:
                        self.spindle_on = bool(process_io[p_flag])
                        break
            if "is_rapid" in process_io:
                self.is_rapid = bool(process_io["is_rapid"])
            arm_probe = bool(process_io.get("arm_probe", False))

            # Evaluate joint hard limits (EL+ / EL-)
            el_p: Dict[str, bool] = {}
            el_n: Dict[str, bool] = {}
            for ax, jid in active_manifest.axis_mapping.items():
                joint = active_manifest.get_joint(jid)
                if joint.limits is not None and not joint.continuous:
                    lo, hi = joint.limits
                    v = float(self.axes.get(ax, 0.0))
                    el_p[ax] = v > float(hi) + 1e-9
                    el_n[ax] = v < float(lo) - 1e-9
                else:
                    el_p[ax] = False
                    el_n[ax] = False

            if self.pb_driver is not None:
                y1 = float(self.axes.get("Y1", 83.0))
                y2 = float(self.axes.get("Y2", y1))
                y_tip = 0.5 * (y1 + y2)
                t = self.pb_driver.plugin.thickness_mm
                step0 = self.pb_driver.program.part.bends[0]
                d_max = (
                    float(step0.calculation.penetrationDepthMm)
                    if (step0.calculation and step0.calculation.penetrationDepthMm)
                    else 5.42
                )
                if y_tip < t:
                    d_est = max(0.0, t - y_tip)
                    alpha_est = compute_bend_angle_from_penetration(
                        d_est, d_max, float(step0.targetAngleDeg)
                    )
                    modified = self.pb_driver.plugin.set_bend_state(
                        penetration_depth_mm=d_est,
                        bend_angle_deg=alpha_est,
                        punch_tip_y_mm=y_tip,
                    )
                    phase = "Bending"
                else:
                    modified = self.pb_driver.plugin.set_bend_state(
                        penetration_depth_mm=0.0,
                        bend_angle_deg=self.pb_driver.plugin.bend_angle_deg,
                        punch_tip_y_mm=y_tip,
                    )
                    phase = "Idle"
                frame = self._snapshot_pressbrake_unlocked(label="PLC Live Sync", cycle_phase=phase)
                mesh_bytes = self.pb_driver.plugin.get_mesh_binary() if modified else None
                self._plc_prev_axes = dict(self.axes)
                any_limit = any(el_p.values()) or any(el_n.values())
                critical_crash = bool(frame.get("has_fatal_crash", False))
                feedback: Dict[str, Any] = {
                    "IN20_Probe": False,
                    "GroupStopInterlock": bool(any_limit or critical_crash),
                    "CriticalCrash": critical_crash,
                    "SetterOvertravel": False,
                }
                for ax in el_p:
                    feedback[f"EL_P:{ax}"] = el_p[ax]
                    feedback[f"EL_N:{ax}"] = el_n[ax]
                return frame, mesh_bytes, feedback

            headless_sil = bool(getattr(self, "_plc_headless_sil_mode", False))
            if arm_probe or not self.spindle_on or self.is_rapid:
                if headless_sil:
                    self._flush_plc_sil_stroke_unlocked()
                self._sync_cut_stock_to_engines_unlocked()
            kin_state = self.solver.solve(self.axes, enforce_limits=False)
            sensor_ids = {s.id for s in active_manifest.virtual_sensors}
            if not arm_probe:
                self._plc_in20_latched = False
                self._plc_setter_overtravel_broken = False
                self._plc_last_latch = None
            elif (
                not self._plc_in20_latched
                and sensor_ids
                and self.sensors is not None
            ):
                probe_io = ProcessIOState(
                    spindle_on=self.spindle_on,
                    is_rapid=self.is_rapid,
                    armed_probes=set(sensor_ids),
                )
                ev = self.sensors.check_step(
                    prev_axes,
                    self.axes,
                    probe_io,
                    auto_disarm=False,
                )
                if ev is not None:
                    self._plc_in20_latched = True
                    self._plc_last_latch = ev
                    self._plc_setter_overtravel_broken = bool(ev.overtravel_exceeded)

            armed_for_collision = set(sensor_ids) if arm_probe else set()
            report = self.collision.check(
                kin_state,
                ProcessIOState(
                    spindle_on=self.spindle_on,
                    is_rapid=self.is_rapid,
                    armed_probes=armed_for_collision,
                ),
            )
            # DEF-13: Compute t_prev strictly from PLC prev_axes so manual WS jogs never clobber PLC sweep
            t_prev = self.solver.solve(prev_axes, enforce_limits=False).work_to_tool
            t_curr = kin_state.work_to_tool
            self._last_work_to_tool = t_curr

            modified = False
            if self.plugin is not None:
                if self._is_m6_machine:
                    m6_io = self._build_m6_io(
                        kin_state,
                        base_io=process_io,
                        spindle_on=self.spindle_on,
                        is_rapid=self.is_rapid,
                    )
                    m6_io["label"] = "PLC Live Sync"
                    out = self.plugin.step_process(t_prev, t_curr, m6_io)
                    modified = bool(out.modified)
                    self._last_plugin_events = list(self.plugin.last_events)
                    self._last_process_overlay = self.plugin.last_overlay
                elif headless_sil and isinstance(self.plugin, GrindingSubtractivePlugin):
                    if self.spindle_on and (not self.is_rapid) and (not arm_probe):
                        if float(np.linalg.norm(t_curr[:3, 3] - t_prev[:3, 3])) <= 150.0:
                            if not self._plc_sil_stroke_poses:
                                self._plc_sil_stroke_poses = [t_prev.copy(), t_curr.copy()]
                            else:
                                self._plc_sil_stroke_poses.append(t_curr.copy())
                        else:
                            modified = self._flush_plc_sil_stroke_unlocked()
                            self._plc_sil_stroke_poses = [t_curr.copy()]
                    else:
                        modified = self._flush_plc_sil_stroke_unlocked()
                else:
                    # Guard against single-tick UI register teleports (>150 mm) freezing CSG batch_boolean
                    sweep_prev = (
                        t_prev
                        if float(np.linalg.norm(t_curr[:3, 3] - t_prev[:3, 3])) <= 150.0
                        else t_curr
                    )
                    out = self.plugin.step_process(
                        sweep_prev,
                        t_curr,
                        {
                            "spindle_on": self.spindle_on,
                            "is_rapid": self.is_rapid,
                            "defer_mesh_data": headless_sil,
                            "label": "PLC Live Sync",
                        },
                    )
                    modified = bool(out.modified)
                if modified and (not headless_sil):
                    self._sync_cut_stock_to_engines_unlocked()

            mesh_bytes = (
                self.plugin.get_mesh_binary()
                if (modified and self.plugin is not None and (not headless_sil))
                else None
            )
            total_frames = len(self.player.frames) if self.player is not None else 0
            frame_index = self.player.cursor if self.player is not None else 0
            latch = self._plc_last_latch or (
                self.player.last_latch if self.player is not None else None
            )
            removed_vol, mesh_ver = self._plugin_telemetry()
            frame = _build_sim_state_frame(
                manifest=active_manifest,
                label="PLC Live Sync",
                axes=self.axes,
                spindle_on=self.spindle_on,
                kin_state=kin_state,
                collision_report=report,
                probe_latch=latch,
                total_frames=total_frames,
                frame_index=frame_index,
                has_workpiece=self.bundle.workpiece_solid is not None,
                stock_removed_volume_mm3=removed_vol,
                stock_mesh_version=mesh_ver,
                process_overlay=self._last_process_overlay,
                extra_events=self._last_plugin_events if self._is_m6_machine else None,
                active_pocket=self.active_pocket,
                active_tool_id=self.active_tool_id,
            )

            any_limit = any(el_p.values()) or any(el_n.values())
            critical_crash = bool(frame.get("has_fatal_crash", False))
            setter_broken = bool(self._plc_setter_overtravel_broken)
            group_stop = bool(any_limit or critical_crash or setter_broken)

            feedback = {
                "IN20_Probe": bool(self._plc_in20_latched),
                "GroupStopInterlock": group_stop,
                "CriticalCrash": critical_crash,
                "SetterOvertravel": setter_broken,
            }
            for ax in el_p:
                feedback[f"EL_P:{ax}"] = el_p[ax]
                feedback[f"EL_N:{ax}"] = el_n[ax]
            if isinstance(self._last_process_overlay, dict):
                lt_overlay = self._last_process_overlay.get("laser_tube")
                if isinstance(lt_overlay, dict) and "enc5_counts" in lt_overlay:
                    feedback["ENC5_Counts"] = int(lt_overlay["enc5_counts"])
                elif "enc5_counts" in self._last_process_overlay:
                    feedback["ENC5_Counts"] = int(self._last_process_overlay["enc5_counts"])

            self._plc_prev_axes = dict(self.axes)
            return frame, mesh_bytes, feedback

    def sync_plc_mirror_state(
        self,
        axes_snapshot: Mapping[str, float],
        *,
        spindle_on: bool,
        is_rapid: bool,
    ) -> None:
        """DEF-09: Lightweight state sync for extra WS sessions without re-running Boolean CSG."""
        with self._session_lock:
            self.axes = {str(k): float(v) for k, v in axes_snapshot.items()}
            self.spindle_on = bool(spindle_on)
            self.is_rapid = bool(is_rapid)
            self._plc_prev_axes = dict(self.axes)
            if self.solver is not None:
                self._last_work_to_tool = self.solver.solve(
                    self.axes, enforce_limits=False
                ).work_to_tool

    def _restore_initial_tool_unlocked(self) -> None:
        assert self.bundle is not None
        if self._initial_active_tool_id is not None:
            if self.active_tool_id != self._initial_active_tool_id and self.tooling_manager is not None:
                link_id, new_solid, tool_geom = self.tooling_manager.mount_playback_tool_for_session(
                    self.bundle.machine_id,
                    tool_id=self._initial_active_tool_id,
                )
                if link_id is not None and new_solid is not None:
                    self._sync_tool_solid_unlocked(
                        link_id,
                        new_solid,
                        pocket_id=self._initial_active_pocket,
                        tool_id=self._initial_active_tool_id,
                        wheel_geom_override=tool_geom,
                    )
        elif self.active_tool_id is not None:
            base_manifest = self.bundle.base_manifest or self.bundle.manifest
            base_solids = self.bundle.base_solids or self.bundle.solids
            target_link = resolve_target_tool_link_id(base_manifest)
            if target_link is not None and target_link in base_solids:
                native_geom = next(
                    (lk.geometry for lk in base_manifest.links if lk.id == target_link),
                    None,
                )
                default_pocket = (
                    self.tooling_manager.get_config(self.bundle.machine_id).active_pocket
                    if self.tooling_manager is not None
                    else None
                )
                self._sync_tool_solid_unlocked(
                    target_link,
                    base_solids[target_link],
                    pocket_id=default_pocket,
                    wheel_geom_override=native_geom,
                    clear_active_tool=True,
                )

    def _maybe_swap_tool_for_frame_unlocked(self, rec: FrameRecord) -> None:
        assert self.bundle is not None
        target_pocket = (
            rec.active_pocket
            if rec.active_pocket is not None
            else self._initial_active_pocket
        )
        target_tool_id = rec.active_tool_id
        if target_tool_id is None and target_pocket is not None and self.tooling_manager is not None:
            target_tool_id = self.tooling_manager.resolve_pocket_tool(
                self.bundle.machine_id, target_pocket
            )
        if target_tool_id is None and rec.active_pocket is None:
            target_tool_id = self._initial_active_tool_id

        if target_tool_id is not None and self.tooling_manager is not None:
            plugin_wheel_desynced = (
                isinstance(self.plugin, GrindingSubtractivePlugin)
                and "grinding_wheel" in self._solids
                and self.plugin._wheel_manifold is not self._solids["grinding_wheel"].manifold
            )
            if self.active_tool_id != target_tool_id or plugin_wheel_desynced:
                link_id, new_solid, tool_geom = self.tooling_manager.mount_playback_tool_for_session(
                    self.bundle.machine_id,
                    tool_id=target_tool_id,
                )
                if link_id is not None and new_solid is not None:
                    self._sync_tool_solid_unlocked(
                        link_id,
                        new_solid,
                        pocket_id=target_pocket,
                        tool_id=target_tool_id,
                        wheel_geom_override=tool_geom,
                    )
                    return
        elif target_tool_id is None and self.active_tool_id is not None and self._initial_active_tool_id is None:
            self._restore_initial_tool_unlocked()
            return

        if target_pocket is not None:
            self.active_pocket = target_pocket
        if target_tool_id is not None:
            self.active_tool_id = target_tool_id

    def _step_m6_frame_at_unlocked(self, idx: int, t_prev: np.ndarray) -> Tuple[bool, np.ndarray]:
        assert self.player is not None and self.plugin is not None and self.solver is not None
        f_rec = self.player.frames[idx]
        kin = (
            f_rec.kin_state
            if f_rec.kin_state is not None
            else self.solver.solve(f_rec.axes, enforce_limits=False)
        )
        prev_axes = self.axes
        self.axes = dict(f_rec.axes)
        wp_io: Dict[str, Any] = (
            dict(self._frame_process_io[idx])
            if idx < len(self._frame_process_io)
            else {}
        )
        if f_rec.process_io:
            wp_io.update(f_rec.process_io)
        m6_io = self._build_m6_io(
            kin,
            base_io=wp_io,
            spindle_on=f_rec.spindle_on,
            is_rapid=f_rec.is_rapid,
        )
        m6_io["frame_index"] = idx
        m6_io["label"] = f_rec.label
        out = self.plugin.step_process(t_prev, kin.work_to_tool, m6_io)
        self.axes = prev_axes
        return bool(out.modified), kin.work_to_tool

    def _step_frame_unlocked(self, frame_index: int) -> Tuple[Dict[str, Any], bool]:
        assert self.bundle is not None
        if self.pb_driver is not None:
            if not self.pb_driver.cycle_frames:
                return self._snapshot_pressbrake_unlocked("No Cycle Loaded"), False
            idx = max(0, min(len(self.pb_driver.cycle_frames) - 1, int(frame_index)))
            if self.cycle_started and idx != self.pb_cursor + 1:
                self._mesh_epoch += 1
            frame, modified = self.pb_driver.evaluate_cycle_frame(idx)
            self.pb_cursor = idx
            self.axes = dict(frame["axes"])
            self.cycle_started = True
            return frame, modified

        if self.player is None or not self.player.frames:
            return self._snapshot_unlocked("No Cycle Loaded"), False

        idx = max(0, min(len(self.player.frames) - 1, int(frame_index)))
        rec = self.player.evaluate_frame(idx)
        assert rec.kin_state is not None and rec.collision_report is not None

        self.axes = dict(rec.axes)
        self.spindle_on = rec.spindle_on
        self.is_rapid = rec.is_rapid
        self.cycle_started = True

        if self._is_m6_machine and self.plugin is not None and self.solver is not None:
            has_m6_cp = hasattr(self.plugin, "capture_checkpoint") and hasattr(
                self.plugin, "restore_checkpoint"
            )
            if has_m6_cp and -1 not in self._m6_checkpoints:
                init_wtt = self.solver.solve(
                    self.player.home_axes(), enforce_limits=False
                ).work_to_tool
                self._m6_checkpoints[-1] = {
                    "plugin": self.plugin.capture_checkpoint(),
                    "last_wtt": init_wtt.copy(),
                }

            expected_m6 = 0 if self._last_m6_frame_index is None else (self._last_m6_frame_index + 1)
            if idx == expected_m6 or not has_m6_cp:
                if self._last_m6_frame_index == idx - 1:
                    t_prev = self._last_work_to_tool
                elif idx > 0:
                    prev_rec = self.player.frames[idx - 1]
                    prev_kin = (
                        prev_rec.kin_state
                        if prev_rec.kin_state is not None
                        else self.solver.solve(prev_rec.axes, enforce_limits=False)
                    )
                    t_prev = prev_kin.work_to_tool
                else:
                    t_prev = self.solver.solve(
                        self.player.home_axes(), enforce_limits=False
                    ).work_to_tool
                modified, t_curr = self._step_m6_frame_at_unlocked(idx, t_prev)
                if has_m6_cp and idx % 25 == 0:
                    self._m6_checkpoints[idx] = {
                        "plugin": self.plugin.capture_checkpoint(),
                        "last_wtt": t_curr.copy(),
                    }
            else:
                # Non-sequential M6 scrub: restore nearest checkpoint < idx and replay deterministically
                self._mesh_epoch += 1
                cp_idx = max(k for k in self._m6_checkpoints if k < idx)
                cp_entry = self._m6_checkpoints[cp_idx]
                self.plugin.restore_checkpoint(cp_entry["plugin"])
                t_prev = cp_entry["last_wtt"].copy()
                modified = False
                for k in range(cp_idx + 1, idx + 1):
                    mod_k, t_curr = self._step_m6_frame_at_unlocked(k, t_prev)
                    t_prev = t_curr
                    if k == idx:
                        modified = mod_k
                    if k % 25 == 0:
                        self._m6_checkpoints[k] = {
                            "plugin": self.plugin.capture_checkpoint(),
                            "last_wtt": t_curr.copy(),
                        }
                modified = True

            self._last_m6_frame_index = idx
            self._last_plugin_events = list(self.plugin.last_events)
            self._last_process_overlay = self.plugin.last_overlay
        else:
            modified = (
                bool(rec.process_output.modified)
                if rec.process_output is not None
                else False
            )
            # Defer Trimesh/KDTree engine sync during continuous cutting; flush immediately on
            # probe, spindle-off, rapid move, or terminal frame (TrajectoryPlayer already guards safety).
            if (
                rec.arm_probe
                or (not rec.spindle_on)
                or rec.is_rapid
                or idx == len(self.player.frames) - 1
            ):
                self._sync_cut_stock_to_engines_unlocked()

        self._last_work_to_tool = rec.kin_state.work_to_tool
        removed_vol, mesh_ver = self._plugin_telemetry()
        active_manifest = self._active_manifest_unlocked()
        frame = _build_sim_state_frame(
            manifest=active_manifest,
            label=rec.label,
            axes=self.axes,
            spindle_on=self.spindle_on,
            kin_state=rec.kin_state,
            collision_report=rec.collision_report,
            probe_latch=self.player.last_latch,
            total_frames=len(self.player.frames),
            frame_index=idx,
            has_workpiece=self.bundle.workpiece_solid is not None,
            stock_removed_volume_mm3=removed_vol,
            stock_mesh_version=mesh_ver,
            process_overlay=self._last_process_overlay,
            extra_events=self._last_plugin_events if self._is_m6_machine else None,
            gcode_line=rec.source_line,
            gcode_block=rec.source_text,
            active_pocket=rec.active_pocket or self.active_pocket,
            active_tool_id=rec.active_tool_id or self.active_tool_id,
            feed_mode=rec.feed_mode,
        )
        return frame, modified

    def step_frame_with_flag(self, frame_index: int) -> Tuple[Dict[str, Any], bool]:
        with self._session_lock:
            return self._step_frame_unlocked(frame_index)

    def step_frame(self, frame_index: int) -> Dict[str, Any]:
        frame, _ = self.step_frame_with_flag(frame_index)
        return frame

    def pause_snapshot(self) -> Dict[str, Any]:
        with self._session_lock:
            assert self.bundle is not None
            if self.pb_driver is not None:
                if self.cycle_started and self.pb_driver.cycle_frames:
                    frame, _ = self.pb_driver.evaluate_cycle_frame(self.pb_cursor)
                    frame["label"] = "Paused"
                    return frame
                return self._snapshot_pressbrake_unlocked("Paused")
            if self.player is not None and self.cycle_started and self.player.frames:
                self._sync_cut_stock_to_engines_unlocked()
                rec = self.player.frames[self.player.cursor]
                if rec.kin_state is not None and rec.collision_report is not None:
                    removed_vol, mesh_ver = self._plugin_telemetry()
                    active_manifest = self._active_manifest_unlocked()
                    return _build_sim_state_frame(
                        manifest=active_manifest,
                        label="Paused",
                        axes=self.axes,
                        spindle_on=self.spindle_on,
                        kin_state=rec.kin_state,
                        collision_report=rec.collision_report,
                        probe_latch=self.player.last_latch,
                        total_frames=len(self.player.frames),
                        frame_index=self.player.cursor,
                        has_workpiece=self.bundle.workpiece_solid is not None,
                        stock_removed_volume_mm3=removed_vol,
                        stock_mesh_version=mesh_ver,
                        process_overlay=self._last_process_overlay,
                        extra_events=self._last_plugin_events if self._is_m6_machine else None,
                        gcode_line=rec.source_line,
                        gcode_block=rec.source_text,
                        active_pocket=rec.active_pocket or self.active_pocket,
                        active_tool_id=rec.active_tool_id or self.active_tool_id,
                        feed_mode=rec.feed_mode,
                    )
            return self._snapshot_unlocked("Paused")

    def home_with_flag(self, *, force_mesh: bool = False) -> Tuple[Dict[str, Any], Optional[bytes]]:
        with self._session_lock:
            assert self.bundle is not None and self.solver is not None
            self._mesh_epoch += 1
            active_manifest = self._active_manifest_unlocked()
            if self.pb_driver is not None:
                had_fold = force_mesh or (self.pb_driver.plugin.mesh_version > 0)
                self.axes = home_axes_for_manifest(active_manifest)
                self.pb_cursor = 0
                self.cycle_started = False
                self.pb_driver.plugin.reset()
                bin_payload = self.pb_driver.plugin.get_mesh_binary() if had_fold else None
                return self._snapshot_pressbrake_unlocked("Homed", cycle_phase="Idle"), bin_payload

            had_cut = self.plugin is not None and (
                force_mesh
                or self.plugin.removed_volume_mm3 > 0.0
                or self.plugin.mesh_version > 0
                or getattr(self.plugin, "deposited_volume_mm3", 0.0) > 0.0
            )
            self._restore_initial_tool_unlocked()
            active_manifest = self._active_manifest_unlocked()
            self.axes = home_axes_for_manifest(active_manifest)
            self.spindle_on = False
            self.is_rapid = False
            self.cycle_started = False
            self._last_m6_frame_index = None
            self._m6_checkpoints.clear()
            if self.player is not None:
                self.player.reset()
            if self.plugin is not None and (self._is_m6_machine or self.player is None):
                self.plugin.reset()
            self._synced_stock_obj_id = None
            self._sync_cut_stock_to_engines_unlocked()
            home_kin = self.solver.solve(self.axes, enforce_limits=False)
            self._last_work_to_tool = home_kin.work_to_tool
            self._plc_prev_axes = dict(self.axes)
            if self._is_m6_machine:
                self._refresh_m6_idle_overlay_unlocked(home_kin)
            bin_payload = (
                self.plugin.get_mesh_binary()
                if (had_cut and self.plugin is not None)
                else None
            )
            return self._snapshot_unlocked("Homed"), bin_payload

    def home(self) -> Dict[str, Any]:
        frame, _ = self.home_with_flag()
        return frame

    def reset_stock(self) -> Tuple[Dict[str, Any], Optional[bytes]]:
        """Re-initialize the unground/unbent/uncoated workpiece blank without altering current axes."""
        with self._session_lock:
            self._mesh_epoch += 1
            bin_payload: Optional[bytes] = None
            if self.pb_driver is not None:
                self.pb_driver.plugin.reset()
                bin_payload = self.pb_driver.plugin.get_mesh_binary()
                return self._snapshot_pressbrake_unlocked("Stock Reset", cycle_phase="Idle"), bin_payload
            if self.plugin is not None:
                self.plugin.reset()
                self._last_m6_frame_index = None
                self._m6_checkpoints.clear()
                if self.player is not None:
                    self.player._plugin_checkpoints.clear()
                    self.player._last_plugin_frame_index = None
                self._synced_stock_obj_id = None
                self._sync_cut_stock_to_engines_unlocked()
                if self._is_m6_machine and self.solver is not None:
                    curr_kin = self.solver.solve(self.axes, enforce_limits=False)
                    self._refresh_m6_idle_overlay_unlocked(curr_kin)
                bin_payload = self.plugin.get_mesh_binary()
            return self._snapshot_unlocked("Stock Reset"), bin_payload

    def reset_for_replay(self, *, force_mesh: bool = False) -> Optional[bytes]:
        """Reset playback trajectory & stock blank before restarting a completed cycle."""
        with self._session_lock:
            assert self.solver is not None
            self._mesh_epoch += 1
            if self.pb_driver is not None:
                had_fold = force_mesh or (self.pb_driver.plugin.mesh_version > 0)
                self.pb_driver.plugin.reset()
                self.pb_cursor = 0
                self.cycle_started = False
                return self.pb_driver.plugin.get_mesh_binary() if had_fold else None

            had_cut = self.plugin is not None and (
                force_mesh
                or self.plugin.removed_volume_mm3 > 0.0
                or self.plugin.mesh_version > 0
                or getattr(self.plugin, "deposited_volume_mm3", 0.0) > 0.0
            )
            self._restore_initial_tool_unlocked()
            self._last_m6_frame_index = None
            self._m6_checkpoints.clear()
            if self.player is not None:
                self.player.reset()
            if self.plugin is not None and (self._is_m6_machine or self.player is None):
                self.plugin.reset()
            self._synced_stock_obj_id = None
            self._sync_cut_stock_to_engines_unlocked()
            self.cycle_started = False
            curr_kin = self.solver.solve(self.axes, enforce_limits=False)
            self._last_work_to_tool = curr_kin.work_to_tool
            if self._is_m6_machine:
                self._refresh_m6_idle_overlay_unlocked(curr_kin)
            if had_cut and self.plugin is not None:
                return self.plugin.get_mesh_binary()
            return None

    def get_mesh_binary_if_stale(
        self,
        last_pushed_version: Union[int, Tuple[int, Optional[int]]],
    ) -> Tuple[Optional[bytes], Union[int, Tuple[int, Optional[int]]]]:
        with self._session_lock:
            epoch = self._effective_mesh_epoch()
            if self.pb_driver is not None:
                ver = self.pb_driver.plugin.mesh_version
                if isinstance(last_pushed_version, tuple):
                    tok = (epoch, ver)
                    if (ver == 0 and last_pushed_version[1] == 0) or tok == last_pushed_version:
                        return None, tok
                    return self.pb_driver.plugin.get_mesh_binary(), tok
                if ver == last_pushed_version:
                    return None, last_pushed_version
                return self.pb_driver.plugin.get_mesh_binary(), ver
            if self.plugin is None:
                return None, last_pushed_version
            ver = self.plugin.mesh_version
            if isinstance(last_pushed_version, tuple):
                tok = (epoch, ver)
                if (ver == 0 and last_pushed_version[1] == 0) or tok == last_pushed_version:
                    return None, tok
                return self.plugin.get_mesh_binary(), tok
            if ver == last_pushed_version:
                return None, last_pushed_version
            return self.plugin.get_mesh_binary(), ver

    def inspect_metrology(self, query: Dict[str, Any]) -> Dict[str, Any]:
        with self._session_lock:
            assert self.bundle is not None
            if self.plugin is None:
                raise HTTPException(
                    status_code=400,
                    detail=f"Machine '{self.bundle.machine_id}' does not support subtractive metrology",
                )
            eff_query = dict(query)
            if (
                self.bundle.machine_id == "mr_ae20_dualwheel_grinder"
                and "trailing_sign" not in eff_query
            ):
                eff_query["trailing_sign"] = -1
            return self.plugin.inspect_result(eff_query)

    def set_visibility_state(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        """Store UI visibility preferences ONLY — collision checking remains 100% intact."""
        with self._session_lock:
            for key, value in payload.items():
                if key != "cmd":
                    self.visibility_state[key] = value
            return self._snapshot_unlocked("Visibility Updated")

    def update_joint_origin(
        self,
        joint_id: str,
        origin_xyz: Any,
        origin_rpy: Any,
    ) -> Dict[str, Any]:
        """Update a joint's parent-local origin_xyz/origin_rpy and rebuild FK/collision cleanly."""
        if (
            not isinstance(origin_xyz, (list, tuple))
            or len(origin_xyz) != 3
            or not isinstance(origin_rpy, (list, tuple))
            or len(origin_rpy) != 3
        ):
            raise ValueError("origin_xyz and origin_rpy must each be 3-element numeric arrays")
        xyz = [float(v) for v in origin_xyz]
        rpy = [float(v) for v in origin_rpy]
        if not all(math.isfinite(v) for v in xyz + rpy):
            raise ValueError("origin_xyz and origin_rpy must contain finite numbers")

        with self._session_lock:
            assert self.bundle is not None
            active_manifest = self._active_manifest_unlocked()
            manifest_data = active_manifest.model_dump()
            found = False
            for j in manifest_data["joints"]:
                if j["id"] == joint_id:
                    j["origin_xyz"] = xyz
                    j["origin_rpy"] = rpy
                    found = True
                    break
            if not found:
                raise ValueError(
                    f"Unknown joint_id '{joint_id}' on machine '{self.bundle.machine_id}'"
                )

            try:
                updated_manifest = MachineManifest.model_validate(manifest_data)
            except ValidationError as exc:
                raise ValueError(f"Invalid updated manifest: {exc}") from exc

            solver = KinematicTreeSolver(updated_manifest)
            collision = CollisionEngine(updated_manifest, self._solids)
            sensors = VirtualSensorEngine(updated_manifest, solver, self._solids)
            if self.bundle.workpiece_solid is not None:
                collision.set_dynamic_solid(
                    WORKPIECE_ID, self.bundle.workpiece_solid, mount_name="workpiece"
                )
                sensors.set_dynamic_solid(
                    WORKPIECE_ID, self.bundle.workpiece_solid, mount_name="workpiece"
                )

            # Update session-local bundle copy without mutating other sessions prematurely
            self.bundle = MachineAssetBundle(
                machine_id=self.bundle.machine_id,
                machine_dir=self.bundle.machine_dir,
                manifest=updated_manifest,
                solids=dict(self._solids),
                workpiece_solid=self.bundle.workpiece_solid,
                cycle_data=self.bundle.cycle_data,
                default_cycle_summary=self.bundle.default_cycle_summary,
                glb_cache=self.bundle.glb_cache,
                base_solids=self.bundle.base_solids,
                base_manifest=self.bundle.base_manifest,
                tool_glb_cache=self.bundle.tool_glb_cache,
            )
            self._manifest = updated_manifest
            self.solver = solver
            self.collision = collision
            self.sensors = sensors
            self._synced_stock_obj_id = None
            self._sync_cut_stock_to_engines_unlocked()
            self._last_work_to_tool = solver.solve(
                self.axes, enforce_limits=False
            ).work_to_tool
            return self._snapshot_unlocked(f"Builder: {joint_id}")


class SMC606BridgeManager:
    """Thread-safe lifecycle manager for the app's SMC606-IEC live SIL/HIL bridge."""

    def __init__(
        self,
        store: MachineAssetStore,
        sim_subscribers: Optional["SimSubscriberRegistry"] = None,
    ) -> None:
        self._store = store
        self._sim_subscribers = sim_subscribers
        self._lock = threading.Lock()
        self._driver: Optional[SMC606_LiveBridgeDriver] = None
        self._last_protocol: BridgeProtocol = "modbus_tcp"
        self._last_host: str = "127.0.0.1"
        self._last_port: int = 502
        self._last_hz: float = 50.0
        self._last_allow_live: bool = False
        self._last_machine_id: Optional[str] = None

    def _default_machine_id(self) -> str:
        if self._last_machine_id is not None:
            return self._last_machine_id
        try:
            return self._store.default_machine_id()
        except FileNotFoundError:
            return DEFAULT_MACHINE_ID

    def get_status(self) -> Dict[str, Any]:
        with self._lock:
            if self._driver is not None:
                return self._driver.get_status()
            return {
                "connected": False,
                "protocol": self._last_protocol,
                "host": self._last_host,
                "port": int(self._last_port),
                "hz": float(self._last_hz),
                "allow_live_hardware": bool(self._last_allow_live),
                "machine_id": self._default_machine_id(),
                "cycle_count": 0,
                "last_step_ms": 0.0,
                "virtual_io": {
                    "IN20_Probe": False,
                    "EL_P": {},
                    "EL_N": {},
                    "group_stop_interlock": False,
                },
            }

    def connect(
        self,
        req: Smc606ConnectRequest,
        *,
        loop: Optional[asyncio.AbstractEventLoop] = None,
    ) -> Dict[str, Any]:
        if not req.allow_live_hardware and not is_loopback_host(req.host):
            raise HTTPException(
                status_code=403,
                detail=(
                    f"Connection to non-loopback PLC host '{req.host}' blocked while "
                    "allow_live_hardware=false."
                ),
            )
        target_machine_id = req.machine_id or self._store.default_machine_id()
        bundle = self._store.get_bundle(target_machine_id)
        port = req.port if req.port is not None else (502 if req.protocol == "modbus_tcp" else 5000)

        last_sig: List[Any] = [None]
        last_bcast_at: List[float] = [0.0]

        def _on_bridge_step(result: BridgeStepResult) -> None:
            if (
                self._sim_subscribers is None
                or loop is None
                or loop.is_closed()
                or not self._sim_subscribers.has_subscribers(bundle.machine_id)
            ):
                return
            now = time.monotonic()
            sig = (
                tuple(sorted((k, round(float(v), 5)) for k, v in result.axes.items())),
                bool(result.spindle_on),
                bool(result.is_rapid),
                bool(result.in20_probe),
                bool(result.critical_crash),
                bool(result.group_stop_interlock),
            )
            if last_sig[0] is not None and sig == last_sig[0] and (now - last_bcast_at[0]) < 0.25:
                return
            last_sig[0] = sig
            last_bcast_at[0] = now
            frame = _build_sim_state_frame(
                manifest=bundle.manifest,
                label="SMC606 Bridge",
                axes=result.axes,
                spindle_on=result.spindle_on,
                kin_state=result.kin_state,
                collision_report=result.collision_report,
                probe_latch=result.probe_event,
                total_frames=0,
                frame_index=0,
                has_workpiece=bundle.workpiece_solid is not None,
            )
            coro = self._sim_subscribers.broadcast(
                bundle.machine_id, frame, None, throttle_mesh=True
            )
            try:
                fut = asyncio.run_coroutine_threadsafe(coro, loop)
            except RuntimeError:
                coro.close()
                return
            fut.add_done_callback(lambda f: None if f.cancelled() else f.exception())

        with self._lock:
            if self._driver is not None:
                self._driver.stop()
                self._driver = None
            try:
                driver = SMC606_LiveBridgeDriver(
                    bundle.manifest,
                    protocol=req.protocol,
                    host=req.host,
                    port=port,
                    hz=req.hz,
                    allow_live_hardware=req.allow_live_hardware,
                    base_dir=bundle.machine_dir,
                    solids=bundle.solids,
                    workpiece_solid=bundle.workpiece_solid,
                    on_step_callback=_on_bridge_step,
                )
                driver.start()
            except PermissionError as exc:
                raise HTTPException(status_code=403, detail=str(exc)) from exc
            except (OSError, ConnectionError, TimeoutError) as exc:
                raise HTTPException(
                    status_code=502,
                    detail=f"Failed to connect SMC606 bridge to {req.host}:{port}: {exc}",
                ) from exc

            self._driver = driver
            self._last_protocol = req.protocol
            self._last_host = req.host
            self._last_port = int(port)
            self._last_hz = float(req.hz)
            self._last_allow_live = bool(req.allow_live_hardware)
            self._last_machine_id = bundle.machine_id
            return driver.get_status()

    def disconnect(self) -> Dict[str, Any]:
        with self._lock:
            if self._driver is not None:
                self._driver.stop()
                status = self._driver.get_status()
                self._driver = None
                return status
        return self.get_status()


DEFAULT_PRESSBRAKE_MACHINE_ID = "electric_servo_pressbrake_7axis"


@dataclass
class _SimSubscriber:
    """Active `/ws/sim` subscriber handle for telemetry broadcast fanout."""

    sub_id: int
    get_machine_id: Callable[[], Optional[str]]
    send_frame: Callable[[Dict[str, Any]], Awaitable[None]]
    send_bytes: Callable[[bytes], Awaitable[None]]
    last_mesh_push_time: float = 0.0
    pending_mesh_bytes: Optional[bytes] = None
    trailing_flush_task: Optional[asyncio.Task[None]] = None


class SimSubscriberRegistry:
    """Async-safe registry of connected `/ws/sim` clients receiving live telemetry broadcasts."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._next_id = 1
        self._subs: Dict[int, _SimSubscriber] = {}

    def register(
        self,
        get_machine_id: Callable[[], Optional[str]],
        send_frame: Callable[[Dict[str, Any]], Awaitable[None]],
        send_bytes: Callable[[bytes], Awaitable[None]],
    ) -> int:
        with self._lock:
            sid = self._next_id
            self._next_id += 1
            self._subs[sid] = _SimSubscriber(
                sub_id=sid,
                get_machine_id=get_machine_id,
                send_frame=send_frame,
                send_bytes=send_bytes,
            )
            return sid

    def unregister(self, sub_id: int) -> None:
        task_to_cancel: Optional[asyncio.Task[None]] = None
        with self._lock:
            sub = self._subs.pop(sub_id, None)
            if sub is not None:
                sub.pending_mesh_bytes = None
                task_to_cancel = sub.trailing_flush_task
                sub.trailing_flush_task = None
        if task_to_cancel is not None and not task_to_cancel.done():
            task_to_cancel.cancel()

    def has_subscribers(self, machine_id: str) -> bool:
        with self._lock:
            return any(sub.get_machine_id() == machine_id for sub in self._subs.values())

    async def _flush_pending_after(self, sub: _SimSubscriber, delay: float) -> None:
        try:
            await asyncio.sleep(max(0.0, delay))
            while True:
                with self._lock:
                    if sub.sub_id not in self._subs:
                        sub.pending_mesh_bytes = None
                        return
                    payload = sub.pending_mesh_bytes
                    if payload is None:
                        return
                    rem = BINARY_MESH_MIN_INTERVAL_S - (
                        time.perf_counter() - sub.last_mesh_push_time
                    )
                    if rem <= 1e-4:
                        sub.pending_mesh_bytes = None
                if rem > 1e-4:
                    await asyncio.sleep(rem)
                    continue
                await sub.send_bytes(payload)
                sub.last_mesh_push_time = time.perf_counter()
                with self._lock:
                    if sub.pending_mesh_bytes is None:
                        return
        except asyncio.CancelledError:
            return
        except Exception:
            with self._lock:
                self._subs.pop(sub.sub_id, None)
                sub.pending_mesh_bytes = None
        finally:
            with self._lock:
                if sub.trailing_flush_task is asyncio.current_task():
                    sub.trailing_flush_task = None

    async def broadcast(
        self,
        machine_id: str,
        frame: Dict[str, Any],
        mesh_bytes: Optional[bytes] = None,
        *,
        throttle_mesh: bool = True,
    ) -> None:
        with self._lock:
            targets = [
                sub for sub in self._subs.values() if sub.get_machine_id() == machine_id
            ]
        stale_ids: List[int] = []
        now = time.perf_counter()
        for sub in targets:
            try:
                await sub.send_frame(frame)
                if mesh_bytes is not None:
                    elapsed = now - sub.last_mesh_push_time
                    if (not throttle_mesh) or (elapsed >= BINARY_MESH_MIN_INTERVAL_S):
                        task_to_cancel: Optional[asyncio.Task[None]] = None
                        with self._lock:
                            sub.pending_mesh_bytes = None
                            if (
                                sub.trailing_flush_task is not None
                                and not sub.trailing_flush_task.done()
                            ):
                                task_to_cancel = sub.trailing_flush_task
                                sub.trailing_flush_task = None
                        if task_to_cancel is not None:
                            task_to_cancel.cancel()
                        await sub.send_bytes(mesh_bytes)
                        sub.last_mesh_push_time = time.perf_counter()
                    else:
                        delay = max(0.001, BINARY_MESH_MIN_INTERVAL_S - elapsed)
                        with self._lock:
                            sub.pending_mesh_bytes = mesh_bytes
                            if (
                                sub.trailing_flush_task is None
                                or sub.trailing_flush_task.done()
                            ):
                                sub.trailing_flush_task = asyncio.create_task(
                                    self._flush_pending_after(sub, delay)
                                )
                elif (now - sub.last_mesh_push_time) >= BINARY_MESH_MIN_INTERVAL_S:
                    pending_payload: Optional[bytes] = None
                    task_to_cancel_idle: Optional[asyncio.Task[None]] = None
                    with self._lock:
                        if sub.pending_mesh_bytes is not None:
                            pending_payload = sub.pending_mesh_bytes
                            sub.pending_mesh_bytes = None
                            if (
                                sub.trailing_flush_task is not None
                                and not sub.trailing_flush_task.done()
                            ):
                                task_to_cancel_idle = sub.trailing_flush_task
                                sub.trailing_flush_task = None
                    if task_to_cancel_idle is not None:
                        task_to_cancel_idle.cancel()
                    if pending_payload is not None:
                        await sub.send_bytes(pending_payload)
                        sub.last_mesh_push_time = time.perf_counter()
            except Exception:
                stale_ids.append(sub.sub_id)
        if stale_ids:
            for sid in stale_ids:
                self.unregister(sid)


class PressbrakeRuntimeManager:
    """Shared thread-safe per-machine `PressbrakeTelemetryDriver` manager for REST & WS."""

    def __init__(self, store: MachineAssetStore) -> None:
        self._store = store
        self._lock = threading.Lock()
        self._drivers: Dict[str, PressbrakeTelemetryDriver] = {}

    def get_driver(self, machine_id: str) -> PressbrakeTelemetryDriver:
        bundle = self._store.get_bundle(machine_id)
        if bundle.manifest.machine_category != "pressbrake":
            raise HTTPException(
                status_code=400,
                detail=(
                    f"Machine '{machine_id}' has category '{bundle.manifest.machine_category}', "
                    "not 'pressbrake'"
                ),
            )
        with self._lock:
            drv = self._drivers.get(machine_id)
            if drv is None:
                drv = PressbrakeTelemetryDriver(
                    bundle.manifest,
                    solids=bundle.solids,
                    base_dir=bundle.machine_dir,
                    initial_program=bundle.pressbrake_program,
                )
                self._drivers[machine_id] = drv
            return drv

    def configure_program(
        self,
        machine_id: str,
        program_req: PressbrakeProgramRequest,
    ) -> Dict[str, Any]:
        drv = self.get_driver(machine_id)
        summary = drv.configure_program(program_req)
        bundle = self._store.get_bundle(machine_id)
        bundle.pressbrake_program = program_req
        bundle.workpiece_solid = drv.plugin.get_link_solid()
        bundle.default_cycle_summary = {
            "cycle_name": str(program_req.part.name),
            "total_frames": int(summary["total_frames"]),
        }
        bundle.glb_cache.pop(WORKPIECE_ID, None)
        bundle.glb_cache.pop(SHEET_BODY_ID, None)
        return summary

    def invalidate(self, machine_id: str) -> None:
        with self._lock:
            self._drivers.pop(machine_id, None)


def _serialize_bundle_manifest(bundle: MachineAssetBundle) -> Dict[str, Any]:
    data = bundle.manifest.model_dump()
    data["has_workpiece"] = bundle.workpiece_solid is not None
    data["default_cycle_summary"] = bundle.default_cycle_summary
    return data


async def _read_binary_or_base64_payload(
    request: Request,
    *,
    allow_empty: bool = False,
) -> Tuple[bytes, Dict[str, Any]]:
    """Read raw binary body (`application/octet-stream`) or JSON `{data_base64}` fallback."""
    ctype = request.headers.get("content-type", "").lower()
    if "application/json" in ctype:
        try:
            payload = await request.json()
        except Exception as exc:
            raise HTTPException(status_code=400, detail=f"Invalid JSON payload: {exc}") from exc
        if not isinstance(payload, dict):
            raise HTTPException(status_code=400, detail="JSON body must be an object")
        b64_raw = payload.get("data_base64")
        if not isinstance(b64_raw, str) or not b64_raw.strip():
            raise HTTPException(status_code=400, detail="Missing 'data_base64' in JSON body")
        try:
            raw_bytes = base64.b64decode(b64_raw, validate=True)
        except (ValueError, binascii.Error) as exc:
            raise HTTPException(status_code=400, detail=f"Invalid base64 payload: {exc}") from exc
        return raw_bytes, payload

    raw_bytes = await request.body()
    if not allow_empty and not raw_bytes:
        raise HTTPException(status_code=400, detail="Empty binary request body")
    return raw_bytes, {}


class PlcConfigManager:
    """Thread-safe per-machine declarative PlcMappingConfig store (M9)."""

    def __init__(self, store: MachineAssetStore) -> None:
        self._store = store
        self._lock = threading.Lock()
        self._configs: Dict[str, PlcMappingConfig] = {}

    def get_config(self, machine_id: str) -> PlcMappingConfig:
        bundle = self._store.get_bundle(machine_id)
        with self._lock:
            cached = self._configs.get(bundle.machine_id)
            if cached is not None:
                return cached.model_copy(deep=True)
            disk_file = bundle.machine_dir / "plc_mapping.json"
            if disk_file.is_file():
                try:
                    raw = json.loads(disk_file.read_text(encoding="utf-8"))
                    cfg = PlcMappingConfig.model_validate(raw).model_copy(
                        update={"machine_id": bundle.machine_id}
                    )
                    self._configs[bundle.machine_id] = cfg
                    return cfg.model_copy(deep=True)
                except (OSError, UnicodeDecodeError, json.JSONDecodeError, ValidationError):
                    pass
            return default_plc_mapping_for_manifest(bundle.manifest)

    def get_optional_saved_config(self, machine_id: str) -> Optional[PlcMappingConfig]:
        with self._lock:
            cfg = self._configs.get(machine_id)
            return cfg.model_copy(deep=True) if cfg is not None else None

    def reload_from_dir(self, machine_id: str, machine_dir: Path) -> None:
        with self._lock:
            self._configs.pop(machine_id, None)
            disk_file = Path(machine_dir) / "plc_mapping.json"
            if disk_file.is_file():
                try:
                    raw = json.loads(disk_file.read_text(encoding="utf-8"))
                    cfg = PlcMappingConfig.model_validate(raw).model_copy(
                        update={"machine_id": machine_id}
                    )
                    self._configs[machine_id] = cfg
                except (OSError, UnicodeDecodeError, json.JSONDecodeError, ValidationError):
                    pass

    def update_config(
        self,
        machine_id: str,
        config: PlcMappingConfig,
        *,
        persist: bool = False,
    ) -> Tuple[PlcMappingConfig, bool]:
        bundle = self._store.get_bundle(machine_id)
        if config.machine_id != bundle.machine_id:
            raise HTTPException(
                status_code=400,
                detail=(
                    f"PlcMappingConfig machine_id '{config.machine_id}' does not match "
                    f"path parameter '{bundle.machine_id}'"
                ),
            )
        saved = config.model_copy(deep=True)
        with self._lock:
            self._configs[bundle.machine_id] = saved

        persisted = False
        if persist:
            work_dir = self._store.ensure_writable_work_dir(bundle.machine_id, persist=True)
            work_dir.mkdir(parents=True, exist_ok=True)
            (work_dir / "plc_mapping.json").write_text(
                json.dumps(saved.model_dump(), indent=2, ensure_ascii=False) + "\n",
                encoding="utf-8",
            )
            persisted = True
        return saved.model_copy(deep=True), persisted

    def reset_default(
        self,
        machine_id: str,
        *,
        persist: bool = False,
    ) -> Tuple[PlcMappingConfig, bool]:
        bundle = self._store.get_bundle(machine_id)
        cfg = default_plc_mapping_for_manifest(bundle.manifest)
        with self._lock:
            self._configs[bundle.machine_id] = cfg
        persisted = False
        if persist:
            work_dir = self._store.ensure_writable_work_dir(bundle.machine_id, persist=True)
            work_dir.mkdir(parents=True, exist_ok=True)
            (work_dir / "plc_mapping.json").write_text(
                json.dumps(cfg.model_dump(), indent=2, ensure_ascii=False) + "\n",
                encoding="utf-8",
            )
            persisted = True
        return cfg.model_copy(deep=True), persisted


class PlcLiveSyncManager:
    """Thread-safe manager coordinating per-machine `PlcLiveSyncEngine` loops & WS broadcasts."""

    def __init__(
        self,
        *,
        store: MachineAssetStore,
        config_manager: PlcConfigManager,
        session_registry: SimSessionRegistry,
        sim_subscribers: SimSubscriberRegistry,
        tooling_manager: MachineToolingManager,
        program_manager: GcodeProgramManager,
    ) -> None:
        self._store = store
        self._config_manager = config_manager
        self._session_registry = session_registry
        self._sim_subscribers = sim_subscribers
        self._tooling_manager = tooling_manager
        self._program_manager = program_manager
        self._lock = threading.Lock()
        self._engines: Dict[str, PlcLiveSyncEngine] = {}
        self._fallback_sessions: Dict[str, SimSession] = {}

    def _get_or_create_fallback(self, machine_id: str) -> SimSession:
        with self._lock:
            sess = self._fallback_sessions.get(machine_id)
            if sess is None:
                sess = SimSession(
                    self._store,
                    initial_machine_id=machine_id,
                    tooling_manager=self._tooling_manager,
                    program_manager=self._program_manager,
                )
                self._fallback_sessions[machine_id] = sess
            return sess

    def start(
        self,
        machine_id: str,
        req: PlcLiveSyncStartRequest,
        *,
        loop: Optional[asyncio.AbstractEventLoop],
    ) -> Dict[str, Any]:
        if not req.allow_live_hardware and not is_loopback_host(req.host):
            raise HTTPException(
                status_code=403,
                detail=(
                    f"Connection to non-loopback PLC host '{req.host}' blocked while "
                    "allow_live_hardware=false."
                ),
            )
        bundle = self._store.get_bundle(machine_id)
        cfg = self._config_manager.get_config(bundle.machine_id)
        mid = bundle.machine_id

        with self._lock:
            prev = self._engines.pop(mid, None)
            self._fallback_sessions.pop(mid, None)
        if prev is not None:
            prev.stop()

        def step_callback(
            axes: Dict[str, float],
            pio: Dict[str, Any],
        ) -> Tuple[Dict[str, Any], Optional[bytes], Dict[str, Any]]:
            sessions = self._session_registry.sessions_for_machine(mid)
            if sessions:
                frame, mesh_bytes, feedback = sessions[0].apply_plc_step(axes, pio)
                for extra_sess in sessions[1:]:
                    extra_sess.sync_plc_mirror_state(
                        frame["axes"],
                        spindle_on=bool(frame.get("spindle_on", False)),
                        is_rapid=sessions[0].is_rapid,
                    )
                return frame, mesh_bytes, feedback
            fallback = self._get_or_create_fallback(mid)
            return fallback.apply_plc_step(axes, pio)

        def on_frame_callback(
            frame: Dict[str, Any],
            mesh_bytes: Optional[bytes],
            throttle_mesh: bool,
        ) -> None:
            if loop is None or loop.is_closed():
                return
            if not self._sim_subscribers.has_subscribers(mid):
                return
            coro = self._sim_subscribers.broadcast(
                mid, frame, mesh_bytes, throttle_mesh=throttle_mesh
            )
            try:
                fut = asyncio.run_coroutine_threadsafe(coro, loop)
            except RuntimeError:
                coro.close()
                return
            fut.add_done_callback(
                lambda f: None if f.cancelled() else f.exception()
            )

        try:
            engine = PlcLiveSyncEngine(
                config=cfg,
                host=req.host,
                port=req.port,
                hz=req.hz,
                allow_live_hardware=req.allow_live_hardware,
                step_callback=step_callback,
                on_frame_callback=on_frame_callback,
            )
            engine.connect()
            engine.start()
        except PermissionError as exc:
            raise HTTPException(status_code=403, detail=str(exc)) from exc
        except (OSError, ConnectionError, TimeoutError) as exc:
            raise HTTPException(
                status_code=502,
                detail=f"Failed to start PLC live-sync to {req.host}:{req.port}: {exc}",
            ) from exc

        with self._lock:
            self._engines[mid] = engine
        return engine.get_status()

    def stop(self, machine_id: str) -> Dict[str, Any]:
        bundle = self._store.get_bundle(machine_id)
        mid = bundle.machine_id
        with self._lock:
            engine = self._engines.pop(mid, None)
            self._fallback_sessions.pop(mid, None)
        if engine is not None:
            engine.stop()
            return engine.get_status()
        return self._idle_status(mid)

    def status(self, machine_id: str) -> Dict[str, Any]:
        bundle = self._store.get_bundle(machine_id)
        mid = bundle.machine_id
        with self._lock:
            engine = self._engines.get(mid)
        if engine is not None:
            return engine.get_status()
        return self._idle_status(mid)

    def notify_config_updated(self, machine_id: str, cfg: PlcMappingConfig) -> None:
        with self._lock:
            engine = self._engines.get(machine_id)
        if engine is not None:
            engine.update_config(cfg)

    def stop_all(self) -> None:
        with self._lock:
            engines = list(self._engines.values())
            self._engines.clear()
            self._fallback_sessions.clear()
        for engine in engines:
            engine.stop()

    @staticmethod
    def _idle_status(machine_id: str) -> Dict[str, Any]:
        return {
            "running": False,
            "machine_id": machine_id,
            "host": None,
            "port": None,
            "hz": 30.0,
            "allow_live_hardware": False,
            "cycle_count": 0,
            "last_step_ms": 0.0,
            "last_error": None,
            "last_axes": {},
            "last_io": {},
            "last_feedback": {},
        }


def create_app(
    machines_dir: Path = DEFAULT_MACHINES_DIR,
    output_dir: Path = DEFAULT_OUTPUT_DIR,
    frontend_dist_dir: Optional[Path] = None,
    workspace_tool_lib_dir: Path = DEFAULT_WORKSPACE_TOOL_LIB_DIR,
    workspace_wheel_lib_dir: Path = DEFAULT_WORKSPACE_WHEEL_LIB_DIR,
) -> FastAPI:
    """Create and configure the MachineSim Studio v1.1 FastAPI application."""
    store = MachineAssetStore(Path(machines_dir))
    resolved_output_dir = Path(output_dir)
    resolved_tool_lib_dir = Path(workspace_tool_lib_dir)
    resolved_wheel_lib_dir = Path(workspace_wheel_lib_dir)
    resolved_dist_dir = (
        Path(frontend_dist_dir)
        if frontend_dist_dir is not None
        else DEFAULT_FRONTEND_DIST_DIR
    )
    sim_subscribers = SimSubscriberRegistry()
    bridge_manager = SMC606BridgeManager(store, sim_subscribers=sim_subscribers)
    pb_manager = PressbrakeRuntimeManager(store)
    tool_library = ToolLibraryStore()
    initial_synced_wheels = sync_workspace_wheels_to_store(resolved_wheel_lib_dir, tool_library)
    synced_wheel_tool_ids_set: Set[str] = {t.tool_id for t in initial_synced_wheels}
    cert_artifact_cache = CertificationArtifactCache()
    tooling_manager = MachineToolingManager(store, tool_library)
    program_manager = GcodeProgramManager()
    session_registry = SimSessionRegistry()
    plc_config_manager = PlcConfigManager(store)
    plc_sandbox_manager = PlcSandboxManager()
    plc_live_sync_manager = PlcLiveSyncManager(
        store=store,
        config_manager=plc_config_manager,
        session_registry=session_registry,
        sim_subscribers=sim_subscribers,
        tooling_manager=tooling_manager,
        program_manager=program_manager,
    )

    @asynccontextmanager
    async def _lifespan(_app: FastAPI) -> AsyncIterator[None]:
        if sys.platform == "win32":
            loop = asyncio.get_running_loop()
            prev_handler = loop.get_exception_handler()

            def _win32_benign_conn_reset_filter(
                ev_loop: asyncio.AbstractEventLoop,
                context: Dict[str, Any],
            ) -> None:
                exc = context.get("exception")
                if isinstance(exc, ConnectionResetError) or (
                    isinstance(exc, OSError) and getattr(exc, "winerror", None) == 10054
                ):
                    return
                if prev_handler is not None:
                    prev_handler(ev_loop, context)
                else:
                    ev_loop.default_exception_handler(context)

            loop.set_exception_handler(_win32_benign_conn_reset_filter)
        try:
            yield
        finally:
            plc_live_sync_manager.stop_all()
            plc_sandbox_manager.stop()
            bridge_manager.disconnect()
            store.cleanup_ephemeral_dirs()

    app = FastAPI(title="MachineSim Studio Engine", version="1.1.0", lifespan=_lifespan)
    app.add_middleware(
        CORSMiddleware,
        allow_origins=["*"],
        allow_methods=["*"],
        allow_headers=["*"],
    )

    @app.get("/api/machines")
    def list_machines() -> List[Dict[str, Any]]:
        return store.list_machines()

    @app.post("/api/machines/create")
    def post_create_machine(body: CreateMachineRequest) -> Dict[str, Any]:
        _validate_safe_id(body.machine_id, "machine_id")
        if store.has_machine(body.machine_id):
            raise HTTPException(
                status_code=409,
                detail=f"Machine '{body.machine_id}' already exists",
            )
        if body.clone_from_id:
            src_bundle = store.get_bundle(body.clone_from_id)
            work_dir = store.ensure_writable_work_dir(body.machine_id, persist=body.persist)
            try:
                manifest = clone_machine_package(
                    src_bundle.machine_dir,
                    src_bundle.manifest,
                    body.machine_id,
                    work_dir,
                    display_name=body.display_name,
                    machine_category=(
                        body.machine_category
                        if "machine_category" in body.model_fields_set
                        else None
                    ),
                    world_up=body.world_up if "world_up" in body.model_fields_set else None,
                    persist=body.persist,
                )
            except (ValueError, ValidationError, FileNotFoundError) as exc:
                raise HTTPException(status_code=400, detail=str(exc)) from exc
            bundle, persisted = store.register_manifest(
                manifest,
                persist=body.persist,
                machine_dir_override=None if body.persist else work_dir,
            )
        else:
            try:
                manifest = create_blank_manifest(
                    body.machine_id,
                    display_name=body.display_name,
                    machine_category=body.machine_category,
                    world_up=body.world_up,
                )
            except (ValueError, ValidationError) as exc:
                raise HTTPException(status_code=400, detail=str(exc)) from exc
            bundle, persisted = store.register_manifest(manifest, persist=body.persist)

        return {
            "machine_id": bundle.machine_id,
            "persisted": persisted,
            "manifest": _serialize_bundle_manifest(bundle),
        }

    @app.post("/api/machines/import-package")
    async def post_import_package(
        request: Request,
        machine_id_override: Optional[str] = Query(default=None),
        persist: bool = Query(default=True),
    ) -> Dict[str, Any]:
        raw_bytes, json_meta = await _read_binary_or_base64_payload(request)
        resolved_override = json_meta.get("machine_id_override", machine_id_override)
        resolved_persist = bool(json_meta.get("persist", persist))
        if resolved_override is not None and str(resolved_override).strip():
            _validate_safe_id(str(resolved_override).strip(), "machine_id_override")

        try:
            manifest, dest_dir, persisted = await asyncio.to_thread(
                import_msim_archive,
                raw_bytes,
                store.machines_dir,
                machine_id_override=(
                    str(resolved_override).strip()
                    if resolved_override is not None and str(resolved_override).strip()
                    else None
                ),
                persist=resolved_persist,
            )
        except (ValueError, ValidationError, FileNotFoundError) as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

        pb_manager.invalidate(manifest.machine_id)
        bundle, persisted_flag = store.register_manifest(
            manifest,
            persist=persisted,
            machine_dir_override=None if persisted else dest_dir,
        )
        plc_config_manager.reload_from_dir(bundle.machine_id, bundle.machine_dir)
        tooling_manager.reload_from_dir(bundle.machine_id, bundle.machine_dir)
        program_manager.reload_from_dir(
            bundle.machine_id, bundle.machine_dir, bundle.manifest
        )
        return {
            "machine_id": bundle.machine_id,
            "persisted": persisted_flag,
            "manifest": _serialize_bundle_manifest(bundle),
        }

    @app.get("/api/machines/{machine_id}")
    def get_machine(machine_id: str) -> Dict[str, Any]:
        bundle = store.get_bundle(machine_id)
        return _serialize_bundle_manifest(bundle)

    @app.post("/api/machines/{machine_id}/cad-assets")
    async def post_upload_cad_asset(
        machine_id: str,
        request: Request,
        filename: Optional[str] = Query(default=None),
        link_id: Optional[str] = Query(default=None),
        parent_link_id: Optional[str] = Query(default=None),
        joint_type: str = Query(default="fixed"),
        axis_name: Optional[str] = Query(default=None),
        source_unit: str = Query(default="auto"),
        color_hex: str = Query(default="#94a3b8"),
        visibility_group: Optional[str] = Query(default=None),
        default_visibility: Optional[str] = Query(default=None),
        attach_to_tree: bool = Query(default=True),
        replace_existing: bool = Query(default=False),
        persist: bool = Query(default=True),
        max_faces: int = Query(default=DEFAULT_MAX_FACES),
    ) -> Dict[str, Any]:
        raw_bytes, json_meta = await _read_binary_or_base64_payload(request)
        resolved_filename = json_meta.get("filename", filename)
        if not isinstance(resolved_filename, str) or not resolved_filename.strip():
            raise HTTPException(status_code=400, detail="Missing required 'filename' parameter")

        resolved_link_id = json_meta.get("link_id", link_id)
        resolved_parent = json_meta.get("parent_link_id", parent_link_id)
        resolved_joint_type = str(json_meta.get("joint_type", joint_type))
        resolved_axis_name = json_meta.get("axis_name", axis_name)
        resolved_source_unit = str(json_meta.get("source_unit", source_unit))
        resolved_color_hex = str(json_meta.get("color_hex", color_hex))
        resolved_vis_group = json_meta.get("visibility_group", visibility_group)
        resolved_def_vis = json_meta.get("default_visibility", default_visibility)
        if isinstance(resolved_def_vis, str) and not resolved_def_vis.strip():
            resolved_def_vis = None
        resolved_attach = bool(json_meta.get("attach_to_tree", attach_to_tree))
        resolved_replace = bool(json_meta.get("replace_existing", replace_existing))
        resolved_persist = bool(json_meta.get("persist", persist))
        resolved_max_faces = int(json_meta.get("max_faces", max_faces))

        if isinstance(resolved_vis_group, str) and not resolved_vis_group.strip():
            resolved_vis_group = None
        if isinstance(resolved_parent, str) and not resolved_parent.strip():
            resolved_parent = None
        if isinstance(resolved_axis_name, str) and not resolved_axis_name.strip():
            resolved_axis_name = None
        if isinstance(resolved_link_id, str) and not resolved_link_id.strip():
            resolved_link_id = None

        bundle = store.get_bundle(machine_id)
        work_dir = store.ensure_writable_work_dir(machine_id, persist=resolved_persist)
        existing_link_ids = [l.id for l in bundle.manifest.links]

        try:
            import_res = await asyncio.to_thread(
                import_cad_bytes,
                raw_bytes,
                filename=resolved_filename.strip(),
                machine_dir=work_dir,
                link_id=resolved_link_id,
                existing_link_ids=existing_link_ids,
                replace_existing=resolved_replace,
                source_unit=resolved_source_unit,  # type: ignore[arg-type]
                color_hex=resolved_color_hex,
                max_faces=resolved_max_faces,
                world_up=bundle.manifest.world_up,
            )
            resolved_joint_id: Optional[str] = None
            if resolved_attach:
                updated_manifest, resolved_joint_id = attach_imported_cad_link(
                    bundle.manifest,
                    import_res,
                    parent_link_id=resolved_parent,
                    joint_type=resolved_joint_type,  # type: ignore[arg-type]
                    axis_name=resolved_axis_name,
                    color_hex=resolved_color_hex,
                    visibility_group=resolved_vis_group,  # type: ignore[arg-type]
                    default_visibility=resolved_def_vis,  # type: ignore[arg-type]
                    replace_existing=resolved_replace,
                )
            else:
                updated_manifest = bundle.manifest
        except (ValueError, ValidationError, FileNotFoundError) as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

        pb_manager.invalidate(machine_id)
        if resolved_attach:
            bundle, persisted = store.register_manifest(
                updated_manifest,
                persist=resolved_persist,
                machine_dir_override=None if resolved_persist else work_dir,
                dirty_links={import_res.link_id},
            )
        else:
            persisted = resolved_persist

        return {
            "machine_id": bundle.machine_id,
            "persisted": persisted,
            "link_id": import_res.link_id,
            "joint_id": resolved_joint_id,
            "filename": import_res.safe_filename,
            "detected_unit": import_res.detected_unit,
            "applied_scale_to_mm": import_res.applied_scale_to_mm,
            "bounds": import_res.bounds.model_dump(),
            "watertight_warning": import_res.watertight_warning,
            "manifest": _serialize_bundle_manifest(bundle),
        }

    @app.post("/api/machines/{machine_id}/assembly/op")
    async def post_assembly_op(
        machine_id: str,
        body: AssemblyOpRequest,
    ) -> Dict[str, Any]:
        bundle = store.get_bundle(machine_id)
        persist = bool(body.persist)
        work_dir = store.ensure_writable_work_dir(machine_id, persist=persist)
        op_payload = body.model_dump()

        try:
            updated_manifest, dirty_links = await asyncio.to_thread(
                apply_assembly_operation,
                bundle.manifest,
                work_dir,
                op_payload,
            )
        except (ValueError, KeyError, FileNotFoundError, ValidationError) as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

        pb_manager.invalidate(machine_id)
        updated_bundle, persisted = store.register_manifest(
            updated_manifest,
            persist=persist,
            machine_dir_override=None if persist else work_dir,
            dirty_links=dirty_links,
        )
        return {
            "machine_id": updated_bundle.machine_id,
            "persisted": persisted,
            "manifest": _serialize_bundle_manifest(updated_bundle),
        }

    @app.get("/api/machines/{machine_id}/export-package")
    def get_export_package(machine_id: str) -> Response:
        bundle = store.get_bundle(machine_id)
        saved_tooling = tooling_manager.get_optional_saved_config(bundle.machine_id)
        builtin_tids = {t.tool_id for t in DEFAULT_TOOLS} | synced_wheel_tool_ids_set
        referenced_tids = set(saved_tooling.pockets.values()) if saved_tooling is not None else set()
        custom_tools = [
            t
            for t in tool_library.list_tools()
            if (t.tool_id not in builtin_tids) or (t.tool_id in referenced_tids)
        ]
        prog_entry = program_manager.get_program(bundle.machine_id)
        active_prog = prog_entry[0] if prog_entry is not None else None
        try:
            archive_bytes = export_msim_archive(
                bundle.manifest,
                bundle.machine_dir,
                plc_mapping=plc_config_manager.get_optional_saved_config(bundle.machine_id),
                tooling_config=saved_tooling,
                custom_tools=custom_tools if (saved_tooling is not None or any(t.tool_id not in builtin_tids for t in custom_tools)) else None,
                active_program=active_prog,
            )
        except (ValueError, FileNotFoundError) as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        return Response(
            content=archive_bytes,
            media_type="application/octet-stream",
            headers={
                "Content-Disposition": f'attachment; filename="{bundle.machine_id}.msim"'
            },
        )

    @app.put("/api/machines/{machine_id}/manifest")
    def put_machine_manifest(
        machine_id: str,
        body: UpdateManifestRequest,
    ) -> Dict[str, Any]:
        _validate_safe_id(machine_id, "machine_id")
        try:
            validated = MachineManifest.model_validate(body.manifest)
        except ValidationError as exc:
            raise HTTPException(status_code=400, detail=f"Invalid MachineManifest: {exc}") from exc
        if validated.machine_id != machine_id:
            raise HTTPException(
                status_code=400,
                detail=(
                    f"Manifest machine_id '{validated.machine_id}' does not match "
                    f"path parameter '{machine_id}'"
                ),
            )
        bundle, persisted = store.register_manifest(validated, persist=body.persist)
        return {
            "machine_id": bundle.machine_id,
            "persisted": persisted,
            "manifest": _serialize_bundle_manifest(bundle),
        }

    @app.get("/api/machines/{machine_id}/urdf")
    def get_machine_urdf(machine_id: str) -> Response:
        bundle = store.get_bundle(machine_id)
        xml_str = manifest_to_urdf(bundle.manifest)
        return Response(content=xml_str, media_type="application/xml")

    @app.post("/api/machines/import-urdf")
    def post_import_urdf(body: ImportUrdfRequest) -> Dict[str, Any]:
        if body.machine_id is not None:
            _validate_safe_id(body.machine_id, "machine_id")
        try:
            manifest = urdf_to_manifest(body.urdf_xml, machine_id=body.machine_id)
        except (ValueError, ValidationError) as exc:
            raise HTTPException(status_code=400, detail=f"Invalid URDF XML: {exc}") from exc
        _validate_safe_id(manifest.machine_id, "machine_id")
        bundle, persisted = store.register_manifest(manifest, persist=body.persist)
        return {
            "machine_id": bundle.machine_id,
            "persisted": persisted,
            "manifest": _serialize_bundle_manifest(bundle),
        }

    @app.get("/api/bridge/smc606/status")
    def get_smc606_status() -> Dict[str, Any]:
        return bridge_manager.get_status()

    @app.post("/api/bridge/smc606/connect")
    async def post_smc606_connect(body: Smc606ConnectRequest) -> Dict[str, Any]:
        loop = asyncio.get_running_loop()
        return bridge_manager.connect(body, loop=loop)

    @app.post("/api/bridge/smc606/disconnect")
    def post_smc606_disconnect() -> Dict[str, Any]:
        return bridge_manager.disconnect()

    @app.get("/api/machines/{machine_id}/meshes/{body_id}.glb")
    def get_body_glb(
        machine_id: str,
        body_id: str,
        tool_id: Optional[str] = Query(default=None),
    ) -> Response:
        bundle = store.get_bundle(machine_id)
        if tool_id is not None and tool_id.strip():
            clean_tid = tool_id.strip()
            cfg = tooling_manager.get_config(bundle.machine_id)
            target_link = resolve_target_tool_link_id(bundle.manifest, cfg.target_tool_link_id)
            if body_id == target_link and tool_library.has_tool(clean_tid):
                tool_def = tool_library.get_tool(clean_tid)
                cache_key = f"{body_id}:{clean_tid}:{tool_def.model_dump_json()}"
                cached_glb = bundle.tool_glb_cache.get(cache_key)
                if cached_glb is None:
                    tool_solid = build_tool_link_solid(tool_def)
                    cached_glb = export_solid_to_glb(tool_solid)
                    bundle.tool_glb_cache[cache_key] = cached_glb
                return Response(content=cached_glb, media_type="model/gltf-binary")
        glb_bytes = bundle.get_glb_bytes(body_id)
        return Response(content=glb_bytes, media_type="model/gltf-binary")

    @app.post("/api/machines/{machine_id}/program")
    def post_machine_program(
        machine_id: str,
        body: Dict[str, Any],
    ) -> Dict[str, Any]:
        _validate_safe_id(machine_id, "machine_id")
        bundle = store.get_bundle(machine_id)
        if bundle.manifest.machine_category != "pressbrake":
            raise HTTPException(
                status_code=400,
                detail=(
                    f"Machine '{machine_id}' does not accept Pressbrake PartProgramDto payloads"
                ),
            )
        try:
            req = PressbrakeProgramRequest.model_validate(body)
        except ValidationError as exc:
            raise HTTPException(status_code=422, detail=exc.errors()) from exc
        return pb_manager.configure_program(machine_id, req)

    @app.post("/api/machines/{machine_id}/telemetry")
    async def post_machine_telemetry(
        machine_id: str,
        body: TelemetryFrame,
    ) -> Dict[str, Any]:
        _validate_safe_id(machine_id, "machine_id")
        drv = pb_manager.get_driver(machine_id)
        sim_frame, mesh_bytes = await asyncio.to_thread(drv.ingest_telemetry, body)
        await sim_subscribers.broadcast(
            machine_id, sim_frame, mesh_bytes, throttle_mesh=False
        )
        return sim_frame

    @app.post("/api/machines/{machine_id}/metrology/slice")
    def post_metrology_slice(
        machine_id: str,
        body: Optional[MetrologySliceRequest] = None,
    ) -> Dict[str, Any]:
        req = body or MetrologySliceRequest()
        bundle = store.get_bundle(machine_id)
        session = SimSession(
            store,
            initial_machine_id=bundle.machine_id,
            tooling_manager=tooling_manager,
            program_manager=program_manager,
        )
        if session.plugin is None:
            raise HTTPException(
                status_code=400,
                detail=f"Machine '{bundle.machine_id}' does not support subtractive metrology",
            )
        if req.run_default_cycle and session.total_cycle_frames > 0:
            for idx in range(session.total_cycle_frames):
                frame, _ = session.step_frame_with_flag(idx)
                if frame.get("has_fatal_crash"):
                    break
        elif not req.run_default_cycle:
            term_cp_slice = program_manager.get_terminal_checkpoint(bundle.machine_id)
            if term_cp_slice is not None and "plugin" in term_cp_slice:
                session.plugin.restore_checkpoint(term_cp_slice["plugin"])
        if req.query is not None:
            query_dict = dict(req.query)
        else:
            query_dict = req.model_dump(
                exclude={"run_default_cycle", "query"},
                exclude_none=True,
            )
            if bundle.machine_id == "mr_ae20_dualwheel_grinder":
                cached_cert_art = cert_artifact_cache.get(bundle.machine_id)
                cached_cert_obj: Optional[GrinderCertificationReport] = None
                if cached_cert_art is not None and cached_cert_art.json_bytes:
                    try:
                        cached_cert_obj = GrinderCertificationReport.model_validate_json(
                            cached_cert_art.json_bytes
                        )
                    except (ValidationError, ValueError):
                        cached_cert_obj = None
                if "flute_angle_deg" not in req.model_fields_set:
                    if cached_cert_obj is not None and cached_cert_obj.flute_results:
                        query_dict["flute_angle_deg"] = float(
                            cached_cert_obj.flute_results[0].slice_azimuth_deg
                        )
                    else:
                        query_dict["flute_angle_deg"] = 90.0
                if (
                    "u_max" not in query_dict
                    and cached_cert_obj is not None
                    and cached_cert_obj.targets.endface_u_max_mm is not None
                ):
                    query_dict["u_max"] = float(cached_cert_obj.targets.endface_u_max_mm)
                if (
                    "reference_tip_z_mm" not in query_dict
                    and cached_cert_obj is not None
                    and cached_cert_obj.targets.reference_tip_z_mm is not None
                ):
                    query_dict["reference_tip_z_mm"] = float(
                        cached_cert_obj.targets.reference_tip_z_mm
                    )
        try:
            report = session.inspect_metrology(query_dict)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        return {
            "machine_id": bundle.machine_id,
            "report": report,
        }

    @app.post("/api/machines/{machine_id}/process/inspect")
    def post_process_inspect(
        machine_id: str,
        body: Optional[ProcessInspectRequest] = None,
    ) -> Dict[str, Any]:
        req = body or ProcessInspectRequest()
        bundle = store.get_bundle(machine_id)
        session = SimSession(
            store,
            initial_machine_id=bundle.machine_id,
            tooling_manager=tooling_manager,
            program_manager=program_manager,
        )
        if session.plugin is None and session.pb_driver is None:
            raise HTTPException(
                status_code=400,
                detail=f"Machine '{bundle.machine_id}' has no active process plugin",
            )
        if req.run_default_cycle and session.total_cycle_frames > 0:
            for idx in range(session.total_cycle_frames):
                frame, _ = session.step_frame_with_flag(idx)
                if frame.get("has_fatal_crash"):
                    break
        elif not req.run_default_cycle and session.plugin is not None:
            term_cp_slice = program_manager.get_terminal_checkpoint(bundle.machine_id)
            if term_cp_slice is not None and "plugin" in term_cp_slice:
                session.plugin.restore_checkpoint(term_cp_slice["plugin"])
        if req.query is not None:
            query_dict = dict(req.query)
        else:
            query_dict = req.model_dump(
                exclude={"run_default_cycle", "query"},
                exclude_none=True,
            )
            if bundle.machine_id == "mr_ae20_dualwheel_grinder":
                cached_cert_art = cert_artifact_cache.get(bundle.machine_id)
                cached_cert_obj: Optional[GrinderCertificationReport] = None
                if cached_cert_art is not None and cached_cert_art.json_bytes:
                    try:
                        cached_cert_obj = GrinderCertificationReport.model_validate_json(
                            cached_cert_art.json_bytes
                        )
                    except (ValidationError, ValueError):
                        cached_cert_obj = None
                if "flute_angle_deg" not in req.model_fields_set:
                    if cached_cert_obj is not None and cached_cert_obj.flute_results:
                        query_dict["flute_angle_deg"] = float(
                            cached_cert_obj.flute_results[0].slice_azimuth_deg
                        )
                    else:
                        query_dict["flute_angle_deg"] = 90.0
                if (
                    "u_max" not in query_dict
                    and cached_cert_obj is not None
                    and cached_cert_obj.targets.endface_u_max_mm is not None
                ):
                    query_dict["u_max"] = float(cached_cert_obj.targets.endface_u_max_mm)
                if (
                    "reference_tip_z_mm" not in query_dict
                    and cached_cert_obj is not None
                    and cached_cert_obj.targets.reference_tip_z_mm is not None
                ):
                    query_dict["reference_tip_z_mm"] = float(
                        cached_cert_obj.targets.reference_tip_z_mm
                    )
        try:
            if session.pb_driver is not None:
                report = session.pb_driver.plugin.inspect_result(query_dict)
            else:
                report = session.inspect_metrology(query_dict)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        return {
            "machine_id": bundle.machine_id,
            "machine_category": bundle.manifest.machine_category,
            "report": report,
        }

    # -----------------------------------------------------------------------
    # M8: G-Code / ISO -> MachineSteps & Decoupled ToolSet / Tooling
    # -----------------------------------------------------------------------

    @app.get("/api/gcode/workspace-samples")
    def get_gcode_workspace_samples() -> List[Dict[str, Any]]:
        if not resolved_output_dir.is_dir():
            return []
        entries: List[Dict[str, Any]] = []
        for entry in sorted(resolved_output_dir.iterdir(), key=lambda p: p.name.lower()):
            if entry.is_file() and entry.suffix.lower() in _GCODE_SAMPLE_SUFFIXES:
                raw = entry.read_bytes()
                decoded = decode_gcode_bytes(raw)
                entries.append(
                    {
                        "filename": entry.name,
                        "size_bytes": len(raw),
                        "line_count": len(decoded.splitlines()),
                    }
                )
        return entries

    @app.get("/api/gcode/workspace-samples/{filename}")
    def get_gcode_workspace_sample(filename: str) -> Dict[str, Any]:
        sample_path = _validate_sample_filename(filename, resolved_output_dir)
        raw = sample_path.read_bytes()
        return {
            "filename": sample_path.name,
            "gcode_text": decode_gcode_bytes(raw),
        }

    async def _load_program_into_sessions(
        machine_id: str,
        doc: MachineStepsDocument,
        frames: List[FrameRecord],
        program_name: str,
    ) -> None:
        program_manager.set_program(machine_id, doc, frames, program_name)
        sessions = session_registry.sessions_for_machine(machine_id)
        for sess in sessions:
            frame0, mesh_bytes = await asyncio.to_thread(
                sess.load_compiled_frames,
                frames,
                program_name=program_name,
                initial_axes=doc.initial_axes or None,
            )
            await sim_subscribers.broadcast(
                machine_id, frame0, mesh_bytes, throttle_mesh=False
            )
            break  # broadcast fans out to all subscribers on `machine_id`
        if len(sessions) > 1:
            for sess in sessions[1:]:
                await asyncio.to_thread(
                    sess.load_compiled_frames,
                    frames,
                    program_name=program_name,
                    initial_axes=doc.initial_axes or None,
                )

    @app.post("/api/machines/{machine_id}/gcode/compile")
    async def post_compile_gcode(
        machine_id: str,
        body: GcodeCompileRequest,
    ) -> Dict[str, Any]:
        bundle = store.get_bundle(machine_id)
        if body.load_into_player and bundle.manifest.machine_category == "pressbrake":
            raise HTTPException(
                status_code=400,
                detail="Pressbrake machines do not accept G-code TrajectoryPlayer loading",
            )
        tooling_cfg = tooling_manager.get_config(machine_id)
        mounted_tid = tooling_manager.get_mounted_tool_id(bundle.machine_id)
        base_solids = bundle.base_solids or bundle.solids
        target_tool_link = resolve_target_tool_link_id(
            bundle.manifest, tooling_cfg.target_tool_link_id
        )
        active_tool_solid = (
            base_solids.get(target_tool_link)
            if target_tool_link is not None
            else base_solids.get("grinding_wheel")
        )
        effective_initial_pocket = (
            tooling_cfg.active_pocket if mounted_tid is not None else None
        )
        try:
            result, frames = await asyncio.to_thread(
                compile_gcode_to_frames,
                body.gcode_text,
                bundle.base_manifest or bundle.manifest,
                program_name=body.program_name,
                dialect=body.dialect,
                wcs_offsets=body.wcs_offsets,
                axis_alias_map=body.axis_alias_map,
                auto_fit_wcs=body.auto_fit_wcs,
                touch_off_workpiece_tip=body.touch_off_workpiece_tip,
                tool_solid=active_tool_solid,
                workpiece_solid=bundle.workpiece_solid,
                max_steps_per_block=body.max_steps_per_block,
                tooling_pockets=tooling_cfg.pockets,
                initial_pocket=effective_initial_pocket,
            )
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

        if body.load_into_player:
            await _load_program_into_sessions(
                bundle.machine_id,
                result.msteps_doc,
                frames,
                body.program_name,
            )

        return result.model_dump()

    @app.post("/api/machines/{machine_id}/msteps/load")
    async def post_load_msteps(
        machine_id: str,
        body: Dict[str, Any],
    ) -> Dict[str, Any]:
        bundle = store.get_bundle(machine_id)
        if bundle.manifest.machine_category == "pressbrake":
            raise HTTPException(
                status_code=400,
                detail="Pressbrake machines do not support MachineSteps loading",
            )
        raw_doc = body.get("msteps_doc", body)
        max_steps = max(1, int(body.get("max_steps_per_block", 30)))
        load_into_player = bool(body.get("load_into_player", True))
        try:
            doc = MachineStepsDocument.model_validate(raw_doc)
            frames, lines = await asyncio.to_thread(
                compile_msteps_to_frames,
                doc,
                bundle.manifest,
                max_steps_per_block=max_steps,
            )
        except (ValidationError, ValueError) as exc:
            raise HTTPException(status_code=400, detail=f"Invalid MachineStepsDocument: {exc}") from exc

        if load_into_player:
            await _load_program_into_sessions(
                bundle.machine_id,
                doc,
                frames,
                doc.program_name,
            )

        est_duration = sum(float(step.duration_s) for step in doc.steps)
        return {
            "machine_id": bundle.machine_id,
            "program_name": doc.program_name,
            "total_lines": len(lines),
            "total_steps": len(doc.steps),
            "total_frames": len(frames),
            "estimated_duration_s": round(est_duration, 4),
            "lines": [entry.model_dump() for entry in lines],
            "msteps_doc": doc.model_dump(),
        }

    @app.get("/api/tools")
    def get_tools() -> List[Dict[str, Any]]:
        return [t.model_dump() for t in tool_library.list_tools()]

    @app.post("/api/tools")
    def post_upsert_tool(body: ToolDefinition) -> Dict[str, Any]:
        try:
            saved = tool_library.upsert_tool(body)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        return saved.model_dump()

    @app.get("/api/machines/{machine_id}/tooling")
    def get_machine_tooling(machine_id: str) -> Dict[str, Any]:
        cfg = tooling_manager.get_config(machine_id)
        data = cfg.model_dump()
        data["tooling"] = cfg.model_dump()
        return data

    @app.put("/api/machines/{machine_id}/tooling")
    async def put_machine_tooling(
        machine_id: str,
        body: ToolingUpdateRequest,
    ) -> Dict[str, Any]:
        cfg, bundle, target_link, mounted_solid, mounted_tool_id = tooling_manager.update_tooling(
            machine_id, body
        )
        if target_link is not None and mounted_solid is not None:
            sessions = session_registry.sessions_for_machine(bundle.machine_id)
            latest_frame: Optional[Dict[str, Any]] = None
            for sess in sessions:
                latest_frame = await asyncio.to_thread(
                    sess.sync_tool_solid,
                    target_link,
                    mounted_solid,
                    pocket_id=cfg.active_pocket,
                    tool_id=mounted_tool_id,
                )
            if latest_frame is not None:
                await sim_subscribers.broadcast(
                    bundle.machine_id, latest_frame, None, throttle_mesh=False
                )
        return {
            "machine_id": bundle.machine_id,
            "tooling": cfg.model_dump(),
            "manifest": _serialize_bundle_manifest(bundle),
        }

    # -----------------------------------------------------------------------
    # M9: Declarative PLC/CNC ConfigEditor, SoftPLC Sandbox & Live Sync
    # -----------------------------------------------------------------------

    @app.get("/api/machines/{machine_id}/plc-config")
    def get_machine_plc_config(machine_id: str) -> Dict[str, Any]:
        return plc_config_manager.get_config(machine_id).model_dump()

    @app.put("/api/machines/{machine_id}/plc-config")
    def put_machine_plc_config(
        machine_id: str,
        body: PlcConfigUpdateRequest,
    ) -> Dict[str, Any]:
        saved, persisted = plc_config_manager.update_config(
            machine_id, body.config, persist=body.persist
        )
        plc_live_sync_manager.notify_config_updated(saved.machine_id, saved)
        data = saved.model_dump()
        data["persisted"] = persisted
        data["config"] = saved.model_dump()
        return data

    @app.post("/api/machines/{machine_id}/plc-config/reset-default")
    def post_reset_machine_plc_config(
        machine_id: str,
        body: Optional[PlcConfigResetRequest] = None,
    ) -> Dict[str, Any]:
        persist = bool(body.persist) if body is not None else False
        cfg, persisted = plc_config_manager.reset_default(machine_id, persist=persist)
        plc_live_sync_manager.notify_config_updated(cfg.machine_id, cfg)
        data = cfg.model_dump()
        data["persisted"] = persisted
        data["config"] = cfg.model_dump()
        return data

    @app.post("/api/plc-sandbox/start")
    def post_plc_sandbox_start(
        body: Optional[PlcSandboxStartRequest] = None,
    ) -> Dict[str, Any]:
        req_mid = body.machine_id.strip() if (body is not None and body.machine_id) else None
        manifest: Optional[MachineManifest] = None
        cfg: Optional[PlcMappingConfig] = None
        if req_mid:
            bundle = store.get_bundle(req_mid)
            manifest = bundle.manifest
            cfg = plc_config_manager.get_config(bundle.machine_id)
        else:
            try:
                default_mid = store.default_machine_id()
                bundle = store.get_bundle(default_mid)
                manifest = bundle.manifest
                cfg = plc_config_manager.get_config(bundle.machine_id)
            except FileNotFoundError:
                pass
        return plc_sandbox_manager.start(manifest=manifest, config=cfg)

    @app.post("/api/plc-sandbox/stop")
    def post_plc_sandbox_stop() -> Dict[str, Any]:
        return plc_sandbox_manager.stop()

    @app.get("/api/plc-sandbox/status")
    def get_plc_sandbox_status() -> Dict[str, Any]:
        return plc_sandbox_manager.status()

    @app.post("/api/plc-sandbox/write")
    def post_plc_sandbox_write(body: PlcSandboxWriteRequest) -> Dict[str, Any]:
        try:
            return plc_sandbox_manager.write_value(
                body.data_type,
                body.address,
                body.value,
                bit_index=body.bit_index,
            )
        except RuntimeError as exc:
            raise HTTPException(status_code=409, detail=str(exc)) from exc
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

    @app.post("/api/machines/{machine_id}/plc-config/test-read")
    def post_machine_plc_test_read(
        machine_id: str,
        body: PlcTestReadRequest,
    ) -> Dict[str, Any]:
        if not body.allow_live_hardware and not is_loopback_host(body.host):
            raise HTTPException(
                status_code=403,
                detail=(
                    f"Connection to non-loopback PLC host '{body.host}' blocked while "
                    "allow_live_hardware=false."
                ),
            )
        cfg = plc_config_manager.get_config(machine_id)
        try:
            return test_read_plc_mapping(
                cfg,
                body.host,
                body.port,
                allow_live_hardware=body.allow_live_hardware,
            )
        except PermissionError as exc:
            raise HTTPException(status_code=403, detail=str(exc)) from exc
        except (OSError, ConnectionError, TimeoutError, RuntimeError, ValueError) as exc:
            raise HTTPException(
                status_code=502,
                detail=f"PLC ConnectionTester read failed on {body.host}:{body.port}: {exc}",
            ) from exc

    @app.post("/api/machines/{machine_id}/plc-config/live-sync/start")
    async def post_machine_plc_live_sync_start(
        machine_id: str,
        body: PlcLiveSyncStartRequest,
    ) -> Dict[str, Any]:
        loop = asyncio.get_running_loop()
        return plc_live_sync_manager.start(machine_id, body, loop=loop)

    @app.post("/api/machines/{machine_id}/plc-config/live-sync/stop")
    def post_machine_plc_live_sync_stop(machine_id: str) -> Dict[str, Any]:
        return plc_live_sync_manager.stop(machine_id)

    @app.get("/api/machines/{machine_id}/plc-config/live-sync/status")
    def get_machine_plc_live_sync_status(machine_id: str) -> Dict[str, Any]:
        return plc_live_sync_manager.status(machine_id)

    # -----------------------------------------------------------------------
    # M10.4: Closed-Loop Grinder CAM Certification Gate & Workspace Catalog
    # -----------------------------------------------------------------------

    @app.get("/api/grinder/workspace-library")
    def get_grinder_workspace_library() -> Dict[str, Any]:
        tools = load_workspace_tool_recipes(resolved_tool_lib_dir)
        wheels = load_workspace_wheel_recipes(resolved_wheel_lib_dir)
        synced = sync_workspace_wheels_to_store(resolved_wheel_lib_dir, tool_library)
        synced_wheel_tool_ids_set.update(t.tool_id for t in synced)
        return {
            "tools": [
                {
                    **t.model_dump(),
                    "effective_diameter_mm": round(t.effective_diameter_mm, 6),
                    "effective_length_mm": round(t.effective_length_mm, 6),
                    "effective_stickout_mm": round(t.effective_stickout_mm, 6),
                    "commanded_flute_c_angles_deg": t.commanded_flute_c_angles_deg,
                }
                for t in tools
            ],
            "wheels": [
                {
                    **w.model_dump(),
                    "effective_diameter_mm": round(w.effective_diameter_mm, 6),
                    "synced_tool_id": w.synced_tool_id,
                }
                for w in wheels
            ],
            "synced_wheel_tool_ids": [t.tool_id for t in synced],
        }

    def _resolve_cert_tool_recipe(body: GrinderCertificationRunRequest) -> GrinderToolRecipe:
        try:
            if body.tool_recipe is not None:
                raw_tr = dict(body.tool_recipe)
                fallback_id = (body.tool_recipe_id or "").strip() or str(
                    raw_tr.get("recipe_id") or "custom_tool_recipe"
                )
                if "diameter_mm" in raw_tr:
                    raw_tr.setdefault("recipe_id", fallback_id)
                    raw_tr.setdefault("name", str(raw_tr.get("name") or fallback_id))
                    recipe = GrinderToolRecipe.model_validate(raw_tr)
                else:
                    recipe = GrinderToolRecipe.from_workspace_dict(fallback_id, raw_tr)
            else:
                req_tid = (body.tool_recipe_id or "10mm_4flute_standard").strip()
                ws_tools = {
                    t.recipe_id: t for t in load_workspace_tool_recipes(resolved_tool_lib_dir)
                }
                if req_tid not in ws_tools:
                    raise HTTPException(
                        status_code=404,
                        detail=f"Workspace tool recipe '{req_tid}' not found",
                    )
                recipe = ws_tools[req_tid]

            overrides: Dict[str, Any] = {}
            if body.flute_c_angles_deg is not None and len(body.flute_c_angles_deg) > 0:
                overrides["num_flutes"] = len(body.flute_c_angles_deg)
                overrides["flute_c_angles_deg"] = [float(a) for a in body.flute_c_angles_deg]
            if body.c0_datum_deg is not None:
                overrides["c0_datum_deg"] = float(body.c0_datum_deg)
            if overrides:
                recipe = GrinderToolRecipe.model_validate({**recipe.model_dump(), **overrides})
            return recipe
        except HTTPException:
            raise
        except (ValidationError, ValueError, TypeError) as exc:
            raise HTTPException(status_code=400, detail=f"Invalid tool recipe: {exc}") from exc

    def _resolve_cert_wheel_recipe(
        wheel_recipe_id: Optional[str],
    ) -> Optional[GrinderWheelRecipe]:
        if wheel_recipe_id is None or not wheel_recipe_id.strip():
            return None
        wid = wheel_recipe_id.strip()
        wheels = load_workspace_wheel_recipes(resolved_wheel_lib_dir)
        for w in wheels:
            if w.recipe_id == wid or w.synced_tool_id == wid:
                return w
        raise HTTPException(
            status_code=404,
            detail=f"Workspace wheel recipe '{wid}' not found",
        )

    @app.post("/api/machines/{machine_id}/certification/run")
    async def post_run_grinder_certification(
        machine_id: str,
        body: GrinderCertificationRunRequest,
    ) -> Dict[str, Any]:
        if body.allow_live_hardware:
            raise HTTPException(
                status_code=403,
                detail=(
                    "Live hardware execution is strictly locked off "
                    "(allow_live_hardware=False required)."
                ),
            )
        bundle = store.get_bundle(machine_id)
        base_manifest = bundle.base_manifest or bundle.manifest
        if base_manifest.machine_category != "grinder" or not any(
            lk.id == "grinding_wheel" for lk in base_manifest.links
        ):
            raise HTTPException(
                status_code=400,
                detail=f"Machine '{bundle.machine_id}' is not a grinder package",
            )

        gcode_source: Union[str, bytes]
        if body.gcode_text is not None and body.gcode_text.strip():
            gcode_source = body.gcode_text
            resolved_prog_name = (
                (body.program_name or "").strip()
                or (body.workspace_sample_filename or "").strip()
                or "certified_program.nc"
            )
        elif body.workspace_sample_filename is not None and body.workspace_sample_filename.strip():
            sample_path = _validate_sample_filename(
                body.workspace_sample_filename.strip(),
                resolved_output_dir,
            )
            gcode_source = sample_path.read_bytes()
            resolved_prog_name = (body.program_name or "").strip() or sample_path.name
        else:
            raise HTTPException(
                status_code=400,
                detail="Provide either 'gcode_text' or 'workspace_sample_filename'.",
            )

        resolved_tool = _resolve_cert_tool_recipe(body)
        resolved_wheel = _resolve_cert_wheel_recipe(body.wheel_recipe_id)
        if resolved_wheel is not None:
            synced = sync_workspace_wheels_to_store(resolved_wheel_lib_dir, tool_library)
            synced_wheel_tool_ids_set.update(t.tool_id for t in synced)

        try:
            resolved_targets = _resolve_certification_targets(resolved_tool, body.targets)
        except (ValidationError, ValueError, TypeError) as exc:
            raise HTTPException(
                status_code=400,
                detail=f"Invalid certification targets: {exc}",
            ) from exc

        def _exec_cert() -> Tuple[
            Any,
            bytes,
            str,
            List[FrameRecord],
            GrindingSubtractivePlugin,
            Any,
            LinkSolid,
            Optional[ToolDefinition],
        ]:
            report_obj, stl_raw, md_raw, cert_frames, cert_plug = run_grinder_cam_certification(
                gcode_source,
                base_manifest,
                machine_dir=bundle.machine_dir,
                program_name=resolved_prog_name,
                tool_recipe=resolved_tool,
                wheel_recipe=resolved_wheel,
                targets=resolved_targets,
                datum_mode=body.datum_mode,
                wcs_offsets=body.wcs_offsets,
                max_steps_per_block=body.max_steps_per_block,
                output_dir=None,
                wheel_library_dir=resolved_wheel_lib_dir,
            )
            wp_solid = build_workpiece_blank_solid(
                diameter_mm=resolved_tool.effective_diameter_mm,
                length_mm=resolved_tool.effective_length_mm,
                stickout_mm=resolved_tool.effective_stickout_mm,
            )
            wheel_def_opt = (
                wheel_recipe_to_tool_definition(resolved_wheel)
                if resolved_wheel is not None
                else None
            )
            active_wheel_solid = (
                build_tool_link_solid(wheel_def_opt)
                if wheel_def_opt is not None
                else (bundle.base_solids or bundle.solids).get("grinding_wheel")
            )
            gcode_str = (
                decode_gcode_bytes(gcode_source)
                if isinstance(gcode_source, (bytes, bytearray))
                else str(gcode_source)
            )
            use_touch_off = body.datum_mode in ("auto_probe_and_touch_off", "touch_off_only")
            compile_res_obj, _ = compile_gcode_to_frames(
                gcode_str,
                base_manifest,
                program_name=resolved_prog_name,
                wcs_offsets=body.wcs_offsets,
                touch_off_workpiece_tip=use_touch_off,
                max_steps_per_block=body.max_steps_per_block,
                tool_solid=active_wheel_solid,
                workpiece_solid=wp_solid,
            )
            return (
                report_obj,
                stl_raw,
                md_raw,
                cert_frames,
                cert_plug,
                compile_res_obj,
                wp_solid,
                wheel_def_opt,
            )

        try:
            (
                report,
                stl_bytes,
                md_text,
                cert_frames,
                cert_plugin,
                compile_res,
                wp_solid,
                wheel_def_opt,
            ) = await asyncio.to_thread(_exec_cert)
        except (ValueError, ValidationError) as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

        raw_nc_bytes = (
            bytes(gcode_source)
            if isinstance(gcode_source, (bytes, bytearray))
            else str(gcode_source).encode("utf-8")
        )
        cert_artifact_cache.put(
            bundle.machine_id,
            program_name=resolved_prog_name,
            json_bytes=report.model_dump_json(indent=2).encode("utf-8"),
            markdown_bytes=md_text.encode("utf-8"),
            stl_bytes=stl_bytes,
            nc_bytes=raw_nc_bytes,
        )

        if body.sync_to_session:
            bundle.workpiece_solid = wp_solid
            bundle.glb_cache.pop(WORKPIECE_ID, None)
            if wheel_def_opt is not None:
                tooling_manager.mount_tool_on_bundle(
                    bundle.machine_id,
                    tool_id=wheel_def_opt.tool_id,
                    target_link_id="grinding_wheel",
                )
            program_manager.set_program(
                bundle.machine_id,
                compile_res.msteps_doc,
                cert_frames,
                resolved_prog_name,
            )

            fallback_probe: Optional[ProbeTriggerEvent] = None
            if report.datum_summary.probe_events:
                pe0 = report.datum_summary.probe_events[-1]
                fallback_probe = ProbeTriggerEvent(
                    sensor_id=str(pe0.get("sensor_id", "LTC0_TOOL_SETTER")),
                    plc_input=str(pe0.get("plc_input", "IN20")),
                    fraction_t=float(pe0.get("fraction_t", 0.5)),
                    latched_axes={
                        str(k): float(v)
                        for k, v in dict(pe0.get("latched_axes", {})).items()
                    },
                    overtravel_mm=float(pe0.get("overtravel_mm", 0.0)),
                    overtravel_exceeded=bool(pe0.get("overtravel_exceeded", False)),
                    fault_code=pe0.get("fault_code"),
                    bisection_iterations=int(pe0.get("bisection_iterations", 14)),
                )

            sessions = session_registry.sessions_for_machine(bundle.machine_id)
            bcast_frame: Optional[Dict[str, Any]] = None
            bcast_mesh: Optional[bytes] = None
            for idx_s, sess in enumerate(sessions):
                s_frame, s_mesh = await asyncio.to_thread(
                    sess.sync_certified_run,
                    frames=cert_frames,
                    cert_plugin=cert_plugin,
                    tool_recipe=resolved_tool,
                    wheel_def=wheel_def_opt,
                    workpiece_solid=wp_solid,
                    program_name=resolved_prog_name,
                    verdict=report.verdict,
                    initial_axes=compile_res.msteps_doc.initial_axes or None,
                    fallback_latch=fallback_probe,
                )
                if idx_s == 0:
                    bcast_frame = s_frame
                    bcast_mesh = s_mesh

            if bcast_frame is not None:
                await sim_subscribers.broadcast(
                    bundle.machine_id,
                    bcast_frame,
                    bcast_mesh,
                    throttle_mesh=False,
                )

        payload = report.model_dump()
        payload["compile_result"] = compile_res.model_dump()
        return payload

    @app.post("/api/machines/{machine_id}/cam/synthesize-endface")
    async def post_synthesize_grinder_endface_cam(
        machine_id: str,
        body: GrinderCamSynthesizeRequest,
    ) -> Dict[str, Any]:
        if body.allow_live_hardware:
            raise HTTPException(
                status_code=403,
                detail=(
                    "Live hardware execution is strictly locked off "
                    "(allow_live_hardware=False required)."
                ),
            )
        bundle = store.get_bundle(machine_id)
        base_manifest = bundle.base_manifest or bundle.manifest
        if base_manifest.machine_category != "grinder" or not any(
            lk.id == "grinding_wheel" for lk in base_manifest.links
        ):
            raise HTTPException(
                status_code=400,
                detail=f"Machine '{bundle.machine_id}' is not a grinder package",
            )

        cert_like_req = GrinderCertificationRunRequest(
            program_name=body.program_name,
            tool_recipe_id=body.tool_recipe_id,
            tool_recipe=body.tool_recipe,
            flute_c_angles_deg=body.flute_c_angles_deg,
            c0_datum_deg=body.c0_datum_deg,
            wheel_recipe_id=body.wheel_recipe_id,
            targets=body.targets,
            datum_mode="raw_wcs",
            max_steps_per_block=body.max_steps_per_block,
            sync_to_session=body.sync_to_session,
            allow_live_hardware=False,
        )
        resolved_tool = _resolve_cert_tool_recipe(cert_like_req)
        resolved_wheel = _resolve_cert_wheel_recipe(body.wheel_recipe_id)
        if resolved_wheel is not None:
            if body.wheel_wear_mm is not None:
                resolved_wheel = resolved_wheel.model_copy(
                    update={"current_wear_mm": float(body.wheel_wear_mm)}
                )
            synced = sync_workspace_wheels_to_store(resolved_wheel_lib_dir, tool_library)
            synced_wheel_tool_ids_set.update(t.tool_id for t in synced)
            if body.wheel_wear_mm is not None:
                w_worn_def = wheel_recipe_to_tool_definition(resolved_wheel)
                tool_library.upsert_tool(w_worn_def)
                synced_wheel_tool_ids_set.add(w_worn_def.tool_id)

        try:
            resolved_targets = _resolve_certification_targets(resolved_tool, body.targets)
        except (ValidationError, ValueError, TypeError) as exc:
            raise HTTPException(
                status_code=400,
                detail=f"Invalid certification targets: {exc}",
            ) from exc

        plunge_feed = (
            float(body.plunge_feed_mm_min)
            if body.plunge_feed_mm_min is not None
            else max(25.0, round(0.5 * float(body.cut_feed_mm_min), 3))
        )
        cam_params = EndfaceCamParams(
            rough_stock_mm=body.rough_stock_mm,
            rough_passes=body.rough_passes,
            finish_passes=body.finish_passes,
            spark_out_passes=body.spark_out_passes,
            cut_feed_mm_min=body.cut_feed_mm_min,
            plunge_feed_mm_min=plunge_feed,
            safe_retract_mm=body.safe_retract_mm,
            include_setter_probe=body.include_setter_probe,
        )
        resolved_prog_name = (
            (body.program_name or "").strip()
            or f"m11_{bundle.machine_id}_{resolved_tool.recipe_id}.nc"
        )

        def _build_smc600_summary(compiled_pkg: Any, bench_rep: Any) -> Dict[str, Any]:
            return {
                "controller_family": compiled_pkg.controller_family,
                "review_only": int(compiled_pkg.review_only),
                "allow_live_hardware": False,
                "hardware_connected": False,
                "latch_family": compiled_pkg.latch_family,
                "basic_sha256": compiled_pkg.basic_sha256,
                "static_audit_pass": bool(compiled_pkg.static_audit.audit_pass),
                "sdk_export_count": int(compiled_pkg.static_audit.sdk_export_count),
                "verified_smc_symbol_count": len(compiled_pkg.static_audit.verified_smc_symbols),
                "hmi_total_steps": int(compiled_pkg.hmi_recipe.total_steps),
                "bench_sil_status": bench_rep.qualification_status,
                "bench_sil_passed_cases": int(bench_rep.passed_cases),
                "bench_sil_total_cases": int(bench_rep.total_cases),
            }

        def _exec_synthesize() -> Tuple[
            Any,
            Any,
            LinkSolid,
            Optional[ToolDefinition],
            Optional[Any],
            Optional[Any],
            Optional[Any],
            str,
        ]:
            syn_res = synthesize_endface_cam(
                base_manifest,
                resolved_tool,
                wheel_recipe=resolved_wheel,
                params=cam_params,
                targets=resolved_targets,
                machine_dir=bundle.machine_dir,
                program_name=resolved_prog_name,
                max_steps_per_block=body.max_steps_per_block,
                output_dir=None,
                wheel_library_dir=resolved_wheel_lib_dir,
            )
            wp_solid = build_workpiece_blank_solid(
                diameter_mm=resolved_tool.effective_diameter_mm,
                length_mm=resolved_tool.effective_length_mm,
                stickout_mm=resolved_tool.effective_stickout_mm,
            )
            wheel_def_opt = (
                wheel_recipe_to_tool_definition(resolved_wheel)
                if resolved_wheel is not None
                else None
            )
            active_wheel_solid = (
                build_tool_link_solid(wheel_def_opt)
                if wheel_def_opt is not None
                else (bundle.base_solids or bundle.solids).get("grinding_wheel")
            )
            compile_res_obj, _ = compile_gcode_to_frames(
                syn_res.gcode_text,
                base_manifest,
                program_name=resolved_prog_name,
                touch_off_workpiece_tip=False,
                max_steps_per_block=body.max_steps_per_block,
                tool_solid=active_wheel_solid,
                workpiece_solid=wp_solid,
            )
            sil_rep = (
                run_smc606_closed_loop_sil(
                    syn_res.smc606_plan,
                    base_manifest,
                    tool_recipe=syn_res.certification_report.tool_recipe,
                    wheel_recipe=resolved_wheel,
                    targets=resolved_targets,
                    host="127.0.0.1",
                    allow_live_hardware=False,
                    machine_dir=bundle.machine_dir,
                )
                if body.run_sil_verification
                else None
            )
            smc_pkg_opt: Optional[Any] = None
            bench_sil_opt: Optional[Any] = None
            bench_sil_md_str = ""
            if (
                body.include_smc600_package
                and syn_res.certification_report.verdict == "PASS"
                and syn_res.certification_report.smc604_606_release_authorized
            ):
                smc_pkg_opt = compile_smc600_basic_package(
                    syn_res.smc606_plan,
                    syn_res.certification_report,
                    latch_family=body.latch_family,
                    allow_live_hardware=False,
                )
                bench_sil_opt = run_smc600_bench_sil_qualification(
                    plan=syn_res.smc606_plan,
                    manifest=base_manifest,
                    tool_recipe=syn_res.certification_report.tool_recipe,
                    wheel_recipe=resolved_wheel,
                    host="127.0.0.1",
                    allow_live_hardware=False,
                    machine_dir=bundle.machine_dir,
                )
                bench_sil_md_str = render_smc600_bench_sil_markdown(bench_sil_opt)
            return (
                syn_res,
                compile_res_obj,
                wp_solid,
                wheel_def_opt,
                sil_rep,
                smc_pkg_opt,
                bench_sil_opt,
                bench_sil_md_str,
            )

        try:
            (
                syn_res,
                compile_res,
                wp_solid,
                wheel_def_opt,
                sil_rep,
                smc_pkg_opt,
                bench_sil_opt,
                bench_sil_md_str,
            ) = await asyncio.to_thread(_exec_synthesize)
        except (ValueError, ValidationError) as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

        report = syn_res.certification_report
        cert_artifact_cache.put(
            bundle.machine_id,
            program_name=resolved_prog_name,
            json_bytes=report.model_dump_json(indent=2).encode("utf-8"),
            markdown_bytes=syn_res.markdown_report.encode("utf-8"),
            stl_bytes=syn_res.stl_bytes,
            nc_bytes=syn_res.gcode_text.encode("utf-8"),
            smc606_bytes=syn_res.smc606_plan.model_dump_json(indent=2).encode("utf-8"),
            bas_bytes=smc_pkg_opt.basic_source.encode("utf-8") if smc_pkg_opt is not None else b"",
            hmi_recipe_bytes=(
                smc_pkg_opt.hmi_recipe.model_dump_json(indent=2).encode("utf-8")
                if smc_pkg_opt is not None
                else b""
            ),
            bench_sil_json_bytes=(
                bench_sil_opt.model_dump_json(indent=2).encode("utf-8")
                if bench_sil_opt is not None
                else b""
            ),
            bench_sil_md_bytes=(
                bench_sil_md_str.encode("utf-8") if bench_sil_opt is not None else b""
            ),
        )

        if body.sync_to_session:
            bundle.workpiece_solid = wp_solid
            bundle.glb_cache.pop(WORKPIECE_ID, None)
            if wheel_def_opt is not None:
                tooling_manager.mount_tool_on_bundle(
                    bundle.machine_id,
                    tool_id=wheel_def_opt.tool_id,
                    target_link_id="grinding_wheel",
                )
            program_manager.set_program(
                bundle.machine_id,
                compile_res.msteps_doc,
                syn_res.frames,
                resolved_prog_name,
            )

            fallback_probe: Optional[ProbeTriggerEvent] = None
            if report.datum_summary.probe_events:
                pe0 = report.datum_summary.probe_events[-1]
                fallback_probe = ProbeTriggerEvent(
                    sensor_id=str(pe0.get("sensor_id", "LTC0_TOOL_SETTER")),
                    plc_input=str(pe0.get("plc_input", "IN20")),
                    fraction_t=float(pe0.get("fraction_t", 0.5)),
                    latched_axes={
                        str(k): float(v)
                        for k, v in dict(pe0.get("latched_axes", {})).items()
                    },
                    overtravel_mm=float(pe0.get("overtravel_mm", 0.0)),
                    overtravel_exceeded=bool(pe0.get("overtravel_exceeded", False)),
                    fault_code=pe0.get("fault_code"),
                    bisection_iterations=int(pe0.get("bisection_iterations", 14)),
                )

            sessions = session_registry.sessions_for_machine(bundle.machine_id)
            bcast_frame: Optional[Dict[str, Any]] = None
            bcast_mesh: Optional[bytes] = None
            for idx_s, sess in enumerate(sessions):
                s_frame, s_mesh = await asyncio.to_thread(
                    sess.sync_certified_run,
                    frames=syn_res.frames,
                    cert_plugin=syn_res.plugin,
                    tool_recipe=report.tool_recipe,
                    wheel_def=wheel_def_opt,
                    workpiece_solid=wp_solid,
                    program_name=resolved_prog_name,
                    verdict=report.verdict,
                    initial_axes=compile_res.msteps_doc.initial_axes or None,
                    fallback_latch=fallback_probe,
                )
                if idx_s == 0:
                    bcast_frame = s_frame
                    bcast_mesh = s_mesh

            if bcast_frame is not None:
                await sim_subscribers.broadcast(
                    bundle.machine_id,
                    bcast_frame,
                    bcast_mesh,
                    throttle_mesh=False,
                )

        payload = report.model_dump()
        payload["gcode_text"] = syn_res.gcode_text
        payload["smc606_plan"] = syn_res.smc606_plan.model_dump()
        payload["synthesis_params"] = syn_res.params.model_dump()
        payload["compile_result"] = compile_res.model_dump()
        payload["smc600_package"] = (
            _build_smc600_summary(smc_pkg_opt, bench_sil_opt)
            if (smc_pkg_opt is not None and bench_sil_opt is not None)
            else None
        )
        if sil_rep is not None:
            payload["sil_report"] = sil_rep.model_dump()
        return payload

    @app.post("/api/machines/{machine_id}/cam/synthesize-helical-regrind")
    async def post_synthesize_grinder_helical_regrind_cam(
        machine_id: str,
        body: GrinderHelicalSynthesizeRequest,
    ) -> Dict[str, Any]:
        if body.allow_live_hardware:
            raise HTTPException(
                status_code=403,
                detail=(
                    "Live hardware execution is strictly locked off "
                    "(allow_live_hardware=False required)."
                ),
            )
        bundle = store.get_bundle(machine_id)
        base_manifest = bundle.base_manifest or bundle.manifest
        if base_manifest.machine_category != "grinder" or not any(
            lk.id == "grinding_wheel" for lk in base_manifest.links
        ):
            raise HTTPException(
                status_code=400,
                detail=f"Machine '{bundle.machine_id}' is not a grinder package",
            )

        cert_like_req = GrinderCertificationRunRequest(
            program_name=body.program_name,
            tool_recipe_id=body.tool_recipe_id,
            tool_recipe=body.tool_recipe,
            flute_c_angles_deg=body.flute_c_angles_deg,
            c0_datum_deg=body.c0_datum_deg,
            wheel_recipe_id=body.wheel_recipe_id,
            targets=body.targets,
            datum_mode="raw_wcs",
            max_steps_per_block=body.max_steps_per_block,
            sync_to_session=body.sync_to_session,
            allow_live_hardware=False,
        )
        resolved_tool = _resolve_cert_tool_recipe(cert_like_req)
        if body.helix_angle_deg is not None:
            resolved_tool = resolved_tool.model_copy(
                update={"helix_angle_deg": float(body.helix_angle_deg)}
            )

        resolved_wheel = _resolve_cert_wheel_recipe(body.wheel_recipe_id)
        if resolved_wheel is not None:
            if body.wheel_wear_mm is not None:
                resolved_wheel = resolved_wheel.model_copy(
                    update={"current_wear_mm": float(body.wheel_wear_mm)}
                )
            synced = sync_workspace_wheels_to_store(resolved_wheel_lib_dir, tool_library)
            synced_wheel_tool_ids_set.update(t.tool_id for t in synced)
            if body.wheel_wear_mm is not None:
                w_worn_def = wheel_recipe_to_tool_definition(resolved_wheel)
                tool_library.upsert_tool(w_worn_def)
                synced_wheel_tool_ids_set.add(w_worn_def.tool_id)

        try:
            resolved_targets = _resolve_certification_targets(resolved_tool, body.targets)
        except (ValidationError, ValueError, TypeError) as exc:
            raise HTTPException(
                status_code=400,
                detail=f"Invalid certification targets: {exc}",
            ) from exc

        plunge_feed = (
            float(body.plunge_feed_mm_min)
            if body.plunge_feed_mm_min is not None
            else max(25.0, round(0.5 * float(body.cut_feed_mm_min), 3))
        )
        hel_params = HelicalRegrindParams(
            cycle_mode=body.cycle_mode,
            include_end_gash=body.include_end_gash,
            include_gullet_pass=body.include_gullet_pass,
            rough_stock_mm=body.rough_stock_mm,
            rough_passes=body.rough_passes,
            finish_passes=body.finish_passes,
            spark_out_passes=body.spark_out_passes,
            cut_feed_mm_min=body.cut_feed_mm_min,
            plunge_feed_mm_min=plunge_feed,
            safe_retract_mm=body.safe_retract_mm,
            include_setter_probe=body.include_setter_probe,
        )
        resolved_prog_name = (
            (body.program_name or "").strip()
            or f"m13_{body.cycle_mode}_{bundle.machine_id}_{resolved_tool.recipe_id}.nc"
        )

        def _exec_helical_synthesize() -> Tuple[
            Any,
            Any,
            LinkSolid,
            Optional[ToolDefinition],
            Optional[Any],
            Optional[Any],
        ]:
            syn_res = synthesize_helical_regrind_cam(
                base_manifest,
                resolved_tool,
                wheel_recipe=resolved_wheel,
                params=hel_params,
                targets=resolved_targets,
                machine_dir=bundle.machine_dir,
                program_name=resolved_prog_name,
                max_steps_per_block=body.max_steps_per_block,
                output_dir=None,
                wheel_library_dir=resolved_wheel_lib_dir,
            )
            wp_solid = build_workpiece_blank_solid(
                diameter_mm=resolved_tool.effective_diameter_mm,
                length_mm=resolved_tool.effective_length_mm,
                stickout_mm=resolved_tool.effective_stickout_mm,
            )
            wheel_def_opt = (
                wheel_recipe_to_tool_definition(resolved_wheel)
                if resolved_wheel is not None
                else None
            )
            active_wheel_solid = (
                build_tool_link_solid(wheel_def_opt)
                if wheel_def_opt is not None
                else (bundle.base_solids or bundle.solids).get("grinding_wheel")
            )
            compile_res_obj, _ = compile_gcode_to_frames(
                syn_res.gcode_text,
                base_manifest,
                program_name=resolved_prog_name,
                touch_off_workpiece_tip=False,
                max_steps_per_block=body.max_steps_per_block,
                tool_solid=active_wheel_solid,
                workpiece_solid=wp_solid,
            )
            sil_rep = (
                run_smc606_closed_loop_sil(
                    syn_res.smc606_plan,
                    base_manifest,
                    tool_recipe=syn_res.certification_report.tool_recipe,
                    wheel_recipe=resolved_wheel,
                    targets=syn_res.certification_report.targets,
                    host="127.0.0.1",
                    allow_live_hardware=False,
                    machine_dir=bundle.machine_dir,
                )
                if body.run_sil_verification
                else None
            )
            pvt_pkg_opt: Optional[Any] = None
            if (
                body.include_pvt_package
                and syn_res.certification_report.verdict == "PASS"
                and syn_res.certification_report.smc604_606_release_authorized
            ):
                pvt_pkg_opt = compile_smc600_pvt_package(
                    syn_res.smc606_plan,
                    syn_res.certification_report,
                    latch_family=body.latch_family,
                    allow_live_hardware=False,
                )
            return (
                syn_res,
                compile_res_obj,
                wp_solid,
                wheel_def_opt,
                sil_rep,
                pvt_pkg_opt,
            )

        try:
            (
                syn_res,
                compile_res,
                wp_solid,
                wheel_def_opt,
                sil_rep,
                pvt_pkg_opt,
            ) = await asyncio.to_thread(_exec_helical_synthesize)
        except PermissionError as exc:
            raise HTTPException(status_code=403, detail=str(exc)) from exc
        except (ValueError, ValidationError) as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

        report = syn_res.certification_report
        cert_artifact_cache.put(
            bundle.machine_id,
            program_name=resolved_prog_name,
            json_bytes=report.model_dump_json(indent=2).encode("utf-8"),
            markdown_bytes=syn_res.markdown_report.encode("utf-8"),
            stl_bytes=syn_res.stl_bytes,
            nc_bytes=syn_res.gcode_text.encode("utf-8"),
            smc606_bytes=syn_res.smc606_plan.model_dump_json(indent=2).encode("utf-8"),
            pvt_bytes=pvt_pkg_opt.pvt_json_text.encode("utf-8") if pvt_pkg_opt is not None else b"",
            bas_bytes=pvt_pkg_opt.basic_source.encode("utf-8") if pvt_pkg_opt is not None else b"",
        )

        if body.sync_to_session:
            bundle.workpiece_solid = wp_solid
            bundle.glb_cache.pop(WORKPIECE_ID, None)
            if wheel_def_opt is not None:
                tooling_manager.mount_tool_on_bundle(
                    bundle.machine_id,
                    tool_id=wheel_def_opt.tool_id,
                    target_link_id="grinding_wheel",
                )

            term_cp: Optional[Dict[str, Any]] = None
            if syn_res.frames:
                last_idx_f = len(syn_res.frames) - 1
                last_rec_f = syn_res.frames[last_idx_f]
                last_kin_f = (
                    last_rec_f.kin_state
                    if last_rec_f.kin_state is not None
                    else KinematicTreeSolver(base_manifest).solve(
                        last_rec_f.axes, enforce_limits=False
                    )
                )
                term_cp = {
                    "plugin": syn_res.plugin.capture_checkpoint(),
                    "last_work_to_tool": last_kin_f.work_to_tool.copy(),
                    "last_plugin_frame_index": last_idx_f,
                }

            program_manager.set_program(
                bundle.machine_id,
                compile_res.msteps_doc,
                syn_res.frames,
                resolved_prog_name,
                terminal_checkpoint=term_cp,
            )

            fallback_probe: Optional[ProbeTriggerEvent] = None
            if report.datum_summary.probe_events:
                pe0 = report.datum_summary.probe_events[-1]
                fallback_probe = ProbeTriggerEvent(
                    sensor_id=str(pe0.get("sensor_id", "LTC0_TOOL_SETTER")),
                    plc_input=str(pe0.get("plc_input", "IN20")),
                    fraction_t=float(pe0.get("fraction_t", 0.5)),
                    latched_axes={
                        str(k): float(v)
                        for k, v in dict(pe0.get("latched_axes", {})).items()
                    },
                    overtravel_mm=float(pe0.get("overtravel_mm", 0.0)),
                    overtravel_exceeded=bool(pe0.get("overtravel_exceeded", False)),
                    fault_code=pe0.get("fault_code"),
                    bisection_iterations=int(pe0.get("bisection_iterations", 14)),
                )

            sessions = session_registry.sessions_for_machine(bundle.machine_id)
            bcast_frame: Optional[Dict[str, Any]] = None
            bcast_mesh: Optional[bytes] = None
            for idx_s, sess in enumerate(sessions):
                s_frame, s_mesh = await asyncio.to_thread(
                    sess.sync_certified_run,
                    frames=syn_res.frames,
                    cert_plugin=syn_res.plugin,
                    tool_recipe=report.tool_recipe,
                    wheel_def=wheel_def_opt,
                    workpiece_solid=wp_solid,
                    program_name=resolved_prog_name,
                    verdict=report.verdict,
                    initial_axes=compile_res.msteps_doc.initial_axes or None,
                    fallback_latch=fallback_probe,
                )
                if idx_s == 0:
                    bcast_frame = s_frame
                    bcast_mesh = s_mesh

            if bcast_frame is not None:
                await sim_subscribers.broadcast(
                    bundle.machine_id,
                    bcast_frame,
                    bcast_mesh,
                    throttle_mesh=False,
                )

        payload = report.model_dump()
        payload["gcode_text"] = syn_res.gcode_text
        payload["smc606_plan"] = syn_res.smc606_plan.model_dump()
        payload["synthesis_params"] = syn_res.params.model_dump()
        payload["compile_result"] = compile_res.model_dump()
        payload["pvt_package"] = (
            pvt_pkg_opt.to_summary_dict() if pvt_pkg_opt is not None else None
        )
        if sil_rep is not None:
            payload["sil_report"] = sil_rep.model_dump()
        return payload

    @app.post("/api/machines/{machine_id}/cam/synthesize-ballnose-5axis")
    async def post_synthesize_grinder_ballnose_5axis_cam(
        machine_id: str,
        body: GrinderBallNoseSynthesizeRequest,
    ) -> Dict[str, Any]:
        if body.allow_live_hardware:
            raise HTTPException(
                status_code=403,
                detail=(
                    "Live hardware execution is strictly locked off "
                    "(allow_live_hardware=False required)."
                ),
            )
        bundle = store.get_bundle(machine_id)
        base_manifest = bundle.base_manifest or bundle.manifest
        if base_manifest.machine_category != "grinder" or not any(
            lk.id == "grinding_wheel" for lk in base_manifest.links
        ):
            raise HTTPException(
                status_code=400,
                detail=f"Machine '{bundle.machine_id}' is not a grinder package",
            )

        cert_like_req = GrinderCertificationRunRequest(
            program_name=body.program_name,
            tool_recipe_id=body.tool_recipe_id,
            tool_recipe=body.tool_recipe,
            flute_c_angles_deg=body.flute_c_angles_deg,
            c0_datum_deg=body.c0_datum_deg,
            wheel_recipe_id=body.wheel_recipe_id,
            targets=body.targets,
            datum_mode="raw_wcs",
            max_steps_per_block=body.max_steps_per_block,
            sync_to_session=body.sync_to_session,
            allow_live_hardware=False,
        )
        resolved_tool = _resolve_cert_tool_recipe(cert_like_req)
        if body.helix_angle_deg is not None:
            resolved_tool = resolved_tool.model_copy(
                update={"helix_angle_deg": float(body.helix_angle_deg)}
            )

        resolved_wheel = _resolve_cert_wheel_recipe(body.wheel_recipe_id)
        if (
            resolved_wheel is None
            and body.cycle_mode in ("ball_nose", "corner_radius")
            and resolved_wheel_lib_dir.is_dir()
        ):
            ws_wheels_default = load_workspace_wheel_recipes(resolved_wheel_lib_dir)
            if ws_wheels_default:
                resolved_wheel = next(
                    (w for w in ws_wheels_default if w.wheel_type.upper() == "12V9"),
                    ws_wheels_default[0],
                )
        if resolved_wheel is not None:
            if body.wheel_wear_mm is not None:
                resolved_wheel = resolved_wheel.model_copy(
                    update={"current_wear_mm": float(body.wheel_wear_mm)}
                )
            synced = sync_workspace_wheels_to_store(resolved_wheel_lib_dir, tool_library)
            synced_wheel_tool_ids_set.update(t.tool_id for t in synced)
            if body.wheel_wear_mm is not None:
                w_worn_def = wheel_recipe_to_tool_definition(resolved_wheel)
                tool_library.upsert_tool(w_worn_def)
                synced_wheel_tool_ids_set.add(w_worn_def.tool_id)

        try:
            resolved_targets = _resolve_certification_targets(resolved_tool, body.targets)
            plunge_feed = (
                float(body.plunge_feed_mm_min)
                if body.plunge_feed_mm_min is not None
                else max(25.0, round(0.5 * float(body.cut_feed_mm_min), 3))
            )
            ball_params = BallNoseCamParams(
                cycle_mode=body.cycle_mode,
                corner_radius_mm=body.corner_radius_mm,
                chamfer_width_mm=body.chamfer_width_mm,
                chamfer_angle_deg=body.chamfer_angle_deg,
                flute_length_mm=body.flute_length_mm,
                include_ball_gash=body.include_ball_gash,
                rough_stock_mm=body.rough_stock_mm,
                rough_passes=body.rough_passes,
                finish_passes=body.finish_passes,
                spark_out_passes=body.spark_out_passes,
                cut_feed_mm_min=body.cut_feed_mm_min,
                plunge_feed_mm_min=plunge_feed,
                safe_retract_mm=body.safe_retract_mm,
                include_setter_probe=body.include_setter_probe,
            )
        except (ValidationError, ValueError, TypeError) as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

        resolved_prog_name = (
            (body.program_name or "").strip()
            or f"m14_{body.cycle_mode}_{bundle.machine_id}_{resolved_tool.recipe_id}.nc"
        )

        def _exec_ballnose_synthesize() -> Tuple[
            Any,
            Any,
            LinkSolid,
            Optional[ToolDefinition],
            Optional[Any],
            Optional[Any],
            Optional[Any],
            str,
        ]:
            syn_res = synthesize_ballnose_5axis_cam(
                base_manifest,
                resolved_tool,
                wheel_recipe=resolved_wheel,
                params=ball_params,
                targets=resolved_targets,
                machine_dir=bundle.machine_dir,
                program_name=resolved_prog_name,
                max_steps_per_block=body.max_steps_per_block,
                output_dir=None,
                wheel_library_dir=resolved_wheel_lib_dir,
            )
            wp_solid = build_workpiece_blank_solid(
                diameter_mm=resolved_tool.effective_diameter_mm,
                length_mm=resolved_tool.effective_length_mm,
                stickout_mm=resolved_tool.effective_stickout_mm,
            )
            wheel_def_opt = (
                wheel_recipe_to_tool_definition(resolved_wheel)
                if resolved_wheel is not None
                else None
            )
            active_wheel_solid = (
                build_tool_link_solid(wheel_def_opt)
                if wheel_def_opt is not None
                else (bundle.base_solids or bundle.solids).get("grinding_wheel")
            )
            compile_res_obj, _ = compile_gcode_to_frames(
                syn_res.gcode_text,
                base_manifest,
                program_name=resolved_prog_name,
                touch_off_workpiece_tip=False,
                max_steps_per_block=body.max_steps_per_block,
                tool_solid=active_wheel_solid,
                workpiece_solid=wp_solid,
            )
            sil_rep = (
                run_smc606_closed_loop_sil(
                    syn_res.smc606_plan,
                    base_manifest,
                    tool_recipe=syn_res.certification_report.tool_recipe,
                    wheel_recipe=resolved_wheel,
                    targets=syn_res.certification_report.targets,
                    host="127.0.0.1",
                    allow_live_hardware=False,
                    machine_dir=bundle.machine_dir,
                )
                if body.run_sil_verification
                else None
            )
            pvt_pkg_opt: Optional[Any] = None
            pvt_bench_opt: Optional[Any] = None
            pvt_bench_md_str = ""
            if (
                body.include_pvt_package
                and syn_res.certification_report.verdict == "PASS"
                and syn_res.certification_report.smc604_606_release_authorized
            ):
                pvt_pkg_opt = compile_smc600_pvt_package(
                    syn_res.smc606_plan,
                    syn_res.certification_report,
                    latch_family=body.latch_family,
                    allow_live_hardware=False,
                )
                pvt_bench_opt = run_smc600_pvt_bench_sil(
                    pvt_pkg_opt,
                    plan=syn_res.smc606_plan,
                    manifest=base_manifest,
                    tool_recipe=syn_res.certification_report.tool_recipe,
                    wheel_recipe=resolved_wheel,
                    host="127.0.0.1",
                    allow_live_hardware=False,
                    machine_dir=bundle.machine_dir,
                )
                pvt_bench_md_str = render_smc600_pvt_bench_sil_markdown(pvt_bench_opt)
            return (
                syn_res,
                compile_res_obj,
                wp_solid,
                wheel_def_opt,
                sil_rep,
                pvt_pkg_opt,
                pvt_bench_opt,
                pvt_bench_md_str,
            )

        try:
            (
                syn_res,
                compile_res,
                wp_solid,
                wheel_def_opt,
                sil_rep,
                pvt_pkg_opt,
                pvt_bench_opt,
                pvt_bench_md_str,
            ) = await asyncio.to_thread(_exec_ballnose_synthesize)
        except PermissionError as exc:
            raise HTTPException(status_code=403, detail=str(exc)) from exc
        except (ValueError, ValidationError) as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

        report = syn_res.certification_report
        cert_artifact_cache.put(
            bundle.machine_id,
            program_name=resolved_prog_name,
            json_bytes=report.model_dump_json(indent=2).encode("utf-8"),
            markdown_bytes=syn_res.markdown_report.encode("utf-8"),
            stl_bytes=syn_res.stl_bytes,
            nc_bytes=syn_res.gcode_text.encode("utf-8"),
            smc606_bytes=syn_res.smc606_plan.model_dump_json(indent=2).encode("utf-8"),
            pvt_bytes=pvt_pkg_opt.pvt_json_text.encode("utf-8") if pvt_pkg_opt is not None else b"",
            bas_bytes=pvt_pkg_opt.basic_source.encode("utf-8") if pvt_pkg_opt is not None else b"",
            bench_sil_json_bytes=(
                pvt_bench_opt.model_dump_json(indent=2).encode("utf-8")
                if pvt_bench_opt is not None
                else b""
            ),
            bench_sil_md_bytes=(
                pvt_bench_md_str.encode("utf-8") if pvt_bench_opt is not None else b""
            ),
        )

        if body.sync_to_session:
            bundle.workpiece_solid = wp_solid
            bundle.glb_cache.pop(WORKPIECE_ID, None)
            if wheel_def_opt is not None:
                tooling_manager.mount_tool_on_bundle(
                    bundle.machine_id,
                    tool_id=wheel_def_opt.tool_id,
                    target_link_id="grinding_wheel",
                )

            term_cp: Optional[Dict[str, Any]] = None
            if syn_res.frames:
                last_idx_f = len(syn_res.frames) - 1
                last_rec_f = syn_res.frames[last_idx_f]
                last_kin_f = (
                    last_rec_f.kin_state
                    if last_rec_f.kin_state is not None
                    else KinematicTreeSolver(base_manifest).solve(
                        last_rec_f.axes, enforce_limits=False
                    )
                )
                term_cp = {
                    "plugin": syn_res.plugin.capture_checkpoint(),
                    "last_work_to_tool": last_kin_f.work_to_tool.copy(),
                    "last_plugin_frame_index": last_idx_f,
                }

            program_manager.set_program(
                bundle.machine_id,
                compile_res.msteps_doc,
                syn_res.frames,
                resolved_prog_name,
                terminal_checkpoint=term_cp,
            )

            fallback_probe: Optional[ProbeTriggerEvent] = None
            if report.datum_summary.probe_events:
                pe0 = report.datum_summary.probe_events[-1]
                fallback_probe = ProbeTriggerEvent(
                    sensor_id=str(pe0.get("sensor_id", "LTC0_TOOL_SETTER")),
                    plc_input=str(pe0.get("plc_input", "IN20")),
                    fraction_t=float(pe0.get("fraction_t", 0.5)),
                    latched_axes={
                        str(k): float(v)
                        for k, v in dict(pe0.get("latched_axes", {})).items()
                    },
                    overtravel_mm=float(pe0.get("overtravel_mm", 0.0)),
                    overtravel_exceeded=bool(pe0.get("overtravel_exceeded", False)),
                    fault_code=pe0.get("fault_code"),
                    bisection_iterations=int(pe0.get("bisection_iterations", 14)),
                )

            sessions = session_registry.sessions_for_machine(bundle.machine_id)
            bcast_frame: Optional[Dict[str, Any]] = None
            bcast_mesh: Optional[bytes] = None
            for idx_s, sess in enumerate(sessions):
                s_frame, s_mesh = await asyncio.to_thread(
                    sess.sync_certified_run,
                    frames=syn_res.frames,
                    cert_plugin=syn_res.plugin,
                    tool_recipe=report.tool_recipe,
                    wheel_def=wheel_def_opt,
                    workpiece_solid=wp_solid,
                    program_name=resolved_prog_name,
                    verdict=report.verdict,
                    initial_axes=compile_res.msteps_doc.initial_axes or None,
                    fallback_latch=fallback_probe,
                )
                if idx_s == 0:
                    bcast_frame = s_frame
                    bcast_mesh = s_mesh

            if bcast_frame is not None:
                await sim_subscribers.broadcast(
                    bundle.machine_id,
                    bcast_frame,
                    bcast_mesh,
                    throttle_mesh=False,
                )

        payload = report.model_dump()
        payload["gcode_text"] = syn_res.gcode_text
        payload["smc606_plan"] = syn_res.smc606_plan.model_dump()
        payload["synthesis_params"] = syn_res.params.model_dump()
        payload["compile_result"] = compile_res.model_dump()
        payload["pvt_package"] = (
            pvt_pkg_opt.to_summary_dict() if pvt_pkg_opt is not None else None
        )
        payload["pvt_bench_sil"] = (
            pvt_bench_opt.to_summary_dict() if pvt_bench_opt is not None else None
        )
        if sil_rep is not None:
            payload["sil_report"] = sil_rep.model_dump()
        return payload

    @app.post("/api/machines/{machine_id}/cam/synthesize-fluting-from-solid")
    async def post_synthesize_fluting_from_solid_cam(
        machine_id: str,
        body: GrinderFlutingFromSolidSynthesizeRequest,
    ) -> Dict[str, Any]:
        if body.allow_live_hardware:
            raise HTTPException(
                status_code=403,
                detail=(
                    "Live hardware execution is strictly locked off "
                    "(allow_live_hardware=False required)."
                ),
            )
        bundle = store.get_bundle(machine_id)
        base_manifest = bundle.base_manifest or bundle.manifest
        if base_manifest.machine_category != "grinder" or not any(
            lk.id == "grinding_wheel" for lk in base_manifest.links
        ):
            raise HTTPException(
                status_code=400,
                detail=f"Machine '{bundle.machine_id}' is not a grinder package",
            )

        cert_like_req = GrinderCertificationRunRequest(
            tool_recipe_id=body.tool_recipe_id,
            tool_recipe=body.tool_recipe,
            flute_c_angles_deg=body.flute_c_angles_deg,
            c0_datum_deg=body.c0_datum_deg,
            wheel_recipe_id=body.wheel_recipe_id,
            targets=body.targets,
            datum_mode="raw_wcs",
            max_steps_per_block=body.max_steps_per_block,
            sync_to_session=body.sync_to_session,
            allow_live_hardware=False,
        )
        resolved_tool = _resolve_cert_tool_recipe(cert_like_req)
        if body.helix_angle_deg is not None:
            resolved_tool = resolved_tool.model_copy(
                update={"helix_angle_deg": float(body.helix_angle_deg)}
            )

        if resolved_wheel_lib_dir.is_dir():
            synced_all = sync_workspace_wheels_to_store(resolved_wheel_lib_dir, tool_library)
            synced_wheel_tool_ids_set.update(t.tool_id for t in synced_all)

        resolved_flute_wheel = _resolve_cert_wheel_recipe(body.wheel_recipe_id)
        if resolved_flute_wheel is not None and body.wheel_wear_mm is not None:
            resolved_flute_wheel = resolved_flute_wheel.model_copy(
                update={"current_wear_mm": float(body.wheel_wear_mm)}
            )
            w_t1_worn_def = wheel_recipe_to_tool_definition(resolved_flute_wheel)
            tool_library.upsert_tool(w_t1_worn_def)
            synced_wheel_tool_ids_set.add(w_t1_worn_def.tool_id)

        resolved_relief_wheel = (
            _resolve_cert_wheel_recipe(body.relief_wheel_recipe_id)
            if body.relief_wheel_recipe_id
            else None
        )
        if resolved_relief_wheel is not None and body.relief_wheel_wear_mm is not None:
            resolved_relief_wheel = resolved_relief_wheel.model_copy(
                update={"current_wear_mm": float(body.relief_wheel_wear_mm)}
            )
            w_t2_worn_def = wheel_recipe_to_tool_definition(resolved_relief_wheel)
            tool_library.upsert_tool(w_t2_worn_def)
            synced_wheel_tool_ids_set.add(w_t2_worn_def.tool_id)

        try:
            resolved_targets_opt: Optional[CertificationTargets] = (
                _resolve_certification_targets(resolved_tool, body.targets)
                if body.targets is not None
                else None
            )

            plunge_feed = (
                float(body.plunge_feed_mm_min)
                if body.plunge_feed_mm_min is not None
                else max(25.0, round(0.45 * float(body.cut_feed_mm_min), 3))
            )
            fluting_params = FlutingFromSolidParams(
                cycle_mode=body.cycle_mode,
                end_geometry_mode=body.end_geometry_mode,
                target_radial_rake_deg=body.target_radial_rake_deg,
                core_diameter_start_mm=body.core_diameter_start_mm,
                core_diameter_end_mm=body.core_diameter_end_mm,
                core_taper_deg=float(body.core_taper_deg) if body.core_taper_deg is not None else 0.0,
                corner_radius_mm=body.corner_radius_mm,
                chamfer_width_mm=body.chamfer_width_mm,
                chamfer_angle_deg=body.chamfer_angle_deg,
                flute_length_mm=body.flute_length_mm,
                allow_4axis_manual_swivel_setup=body.allow_4axis_manual_swivel_setup,
                manual_wheelhead_swivel_deg=body.manual_wheelhead_swivel_deg,
                rough_stock_mm=body.rough_stock_mm,
                rough_passes=body.rough_passes,
                finish_passes=body.finish_passes,
                spark_out_passes=body.spark_out_passes,
                cut_feed_mm_min=body.cut_feed_mm_min,
                plunge_feed_mm_min=plunge_feed,
                safe_retract_mm=body.safe_retract_mm,
                include_setter_probe=body.include_setter_probe,
            )
        except (ValidationError, ValueError, TypeError) as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

        resolved_prog_name = (
            (body.program_name or "").strip()
            or f"m15_{body.cycle_mode}_{bundle.machine_id}_{resolved_tool.recipe_id}.nc"
        )

        def _exec_fluting_synthesize() -> Tuple[
            Any,
            Any,
            LinkSolid,
            Optional[ToolDefinition],
            Optional[ToolDefinition],
            Optional[Any],
            Optional[Any],
            Optional[Any],
            str,
        ]:
            syn_res = synthesize_fluting_from_solid_cam(
                base_manifest,
                resolved_tool,
                fluting_wheel_recipe=resolved_flute_wheel,
                relief_wheel_recipe=resolved_relief_wheel,
                params=fluting_params,
                targets=resolved_targets_opt,
                machine_dir=bundle.machine_dir,
                program_name=resolved_prog_name,
                max_steps_per_block=body.max_steps_per_block,
                output_dir=None,
                wheel_library_dir=resolved_wheel_lib_dir,
            )
            eff_manifest = syn_res.effective_manifest
            eff_recipe = syn_res.certification_report.tool_recipe
            wp_solid = build_workpiece_blank_solid(
                diameter_mm=eff_recipe.effective_diameter_mm,
                length_mm=eff_recipe.effective_length_mm,
                stickout_mm=eff_recipe.effective_stickout_mm,
            )
            w_t1_rec = syn_res.wheel_pockets.get("T1")
            w_t2_rec = syn_res.wheel_pockets.get("T2")
            w_def_t1 = (
                wheel_recipe_to_tool_definition(w_t1_rec)
                if w_t1_rec is not None
                else None
            )
            w_def_t2 = (
                wheel_recipe_to_tool_definition(w_t2_rec)
                if w_t2_rec is not None
                else None
            )
            if w_def_t1 is not None and not tool_library.has_tool(w_def_t1.tool_id):
                tool_library.upsert_tool(w_def_t1)
                synced_wheel_tool_ids_set.add(w_def_t1.tool_id)
            if w_def_t2 is not None and not tool_library.has_tool(w_def_t2.tool_id):
                tool_library.upsert_tool(w_def_t2)
                synced_wheel_tool_ids_set.add(w_def_t2.tool_id)

            tooling_pockets_map: Dict[str, str] = {}
            wheel_pockets_for_sil: Dict[str, GrinderWheelRecipe] = {}
            if w_def_t1 is not None and w_t1_rec is not None:
                tooling_pockets_map["T1"] = w_def_t1.tool_id
                wheel_pockets_for_sil["T1"] = w_t1_rec
            if w_def_t2 is not None and w_t2_rec is not None:
                tooling_pockets_map["T2"] = w_def_t2.tool_id
                wheel_pockets_for_sil["T2"] = w_t2_rec

            term_def = w_def_t2 if w_def_t2 is not None else w_def_t1
            active_wheel_solid = (
                build_tool_link_solid(term_def)
                if term_def is not None
                else (bundle.base_solids or bundle.solids).get("grinding_wheel")
            )
            compile_res_obj, _ = compile_gcode_to_frames(
                syn_res.gcode_text,
                eff_manifest,
                program_name=resolved_prog_name,
                touch_off_workpiece_tip=False,
                max_steps_per_block=body.max_steps_per_block,
                tooling_pockets=tooling_pockets_map or None,
                tool_solid=active_wheel_solid,
                workpiece_solid=wp_solid,
            )
            sil_rep = (
                run_smc606_closed_loop_sil(
                    syn_res.smc606_plan,
                    eff_manifest,
                    tool_recipe=eff_recipe,
                    wheel_recipe=w_t1_rec,
                    wheel_pockets=wheel_pockets_for_sil or None,
                    targets=syn_res.certification_report.targets,
                    host="127.0.0.1",
                    allow_live_hardware=False,
                    machine_dir=bundle.machine_dir,
                )
                if body.run_sil_verification
                else None
            )
            pvt_pkg_opt: Optional[Any] = None
            pvt_bench_opt: Optional[Any] = None
            pvt_bench_md_str = ""
            if (
                body.include_pvt_package
                and syn_res.certification_report.verdict == "PASS"
                and syn_res.certification_report.smc604_606_release_authorized
            ):
                pvt_pkg_opt = compile_smc600_pvt_package(
                    syn_res.smc606_plan,
                    syn_res.certification_report,
                    latch_family=body.latch_family,
                    allow_live_hardware=False,
                )
                pvt_bench_opt = run_smc600_pvt_bench_sil(
                    pvt_pkg_opt,
                    plan=syn_res.smc606_plan,
                    manifest=eff_manifest,
                    tool_recipe=eff_recipe,
                    wheel_recipe=w_t1_rec,
                    host="127.0.0.1",
                    allow_live_hardware=False,
                    machine_dir=bundle.machine_dir,
                )
                pvt_bench_md_str = render_smc600_pvt_bench_sil_markdown(pvt_bench_opt)
            return (
                syn_res,
                compile_res_obj,
                wp_solid,
                w_def_t1,
                w_def_t2,
                sil_rep,
                pvt_pkg_opt,
                pvt_bench_opt,
                pvt_bench_md_str,
            )

        try:
            (
                syn_res,
                compile_res,
                wp_solid,
                w_def_t1,
                w_def_t2,
                sil_rep,
                pvt_pkg_opt,
                pvt_bench_opt,
                pvt_bench_md_str,
            ) = await asyncio.to_thread(_exec_fluting_synthesize)
        except PermissionError as exc:
            raise HTTPException(status_code=403, detail=str(exc)) from exc
        except (ValueError, ValidationError) as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

        report = syn_res.certification_report
        cert_artifact_cache.put(
            bundle.machine_id,
            program_name=resolved_prog_name,
            json_bytes=report.model_dump_json(indent=2).encode("utf-8"),
            markdown_bytes=syn_res.markdown_report.encode("utf-8"),
            stl_bytes=syn_res.stl_bytes,
            nc_bytes=syn_res.gcode_text.encode("utf-8"),
            smc606_bytes=syn_res.smc606_plan.model_dump_json(indent=2).encode("utf-8"),
            pvt_bytes=pvt_pkg_opt.pvt_json_text.encode("utf-8") if pvt_pkg_opt is not None else b"",
            bas_bytes=pvt_pkg_opt.basic_source.encode("utf-8") if pvt_pkg_opt is not None else b"",
            bench_sil_json_bytes=(
                pvt_bench_opt.model_dump_json(indent=2).encode("utf-8")
                if pvt_bench_opt is not None
                else b""
            ),
            bench_sil_md_bytes=(
                pvt_bench_md_str.encode("utf-8") if pvt_bench_opt is not None else b""
            ),
        )

        if body.sync_to_session:
            bundle.workpiece_solid = wp_solid
            bundle.glb_cache.pop(WORKPIECE_ID, None)
            existing_cfg = tooling_manager.get_config(bundle.machine_id)
            merged_pockets = dict(existing_cfg.pockets)
            if w_def_t1 is not None:
                merged_pockets["T1"] = w_def_t1.tool_id
            if w_def_t2 is not None:
                merged_pockets["T2"] = w_def_t2.tool_id
            terminal_pocket = "T2" if w_def_t2 is not None else ("T1" if w_def_t1 is not None else None)
            terminal_wheel_def = w_def_t2 if w_def_t2 is not None else w_def_t1
            if merged_pockets and terminal_pocket is not None:
                tooling_manager.update_tooling(
                    bundle.machine_id,
                    ToolingUpdateRequest(
                        pockets=merged_pockets,
                        active_pocket=terminal_pocket,
                        target_tool_link_id="grinding_wheel",
                    ),
                )

            eff_manifest = syn_res.effective_manifest
            term_cp: Optional[Dict[str, Any]] = None
            if syn_res.frames:
                last_idx_f = len(syn_res.frames) - 1
                last_rec_f = syn_res.frames[last_idx_f]
                last_kin_f = (
                    last_rec_f.kin_state
                    if last_rec_f.kin_state is not None
                    else KinematicTreeSolver(eff_manifest).solve(
                        last_rec_f.axes, enforce_limits=False
                    )
                )
                term_cp = {
                    "plugin": syn_res.plugin.capture_checkpoint(),
                    "last_work_to_tool": last_kin_f.work_to_tool.copy(),
                    "last_plugin_frame_index": last_idx_f,
                }

            eff_manifest_override = eff_manifest if eff_manifest != base_manifest else None
            init_pkt_val = "T1" if w_def_t1 is not None else None
            init_tid_val = w_def_t1.tool_id if w_def_t1 is not None else None
            program_manager.set_program(
                bundle.machine_id,
                compile_res.msteps_doc,
                syn_res.frames,
                resolved_prog_name,
                terminal_checkpoint=term_cp,
                manifest_override=eff_manifest_override,
                initial_pocket=init_pkt_val,
                initial_tool_id=init_tid_val,
            )

            fallback_probe: Optional[ProbeTriggerEvent] = None
            if report.datum_summary.probe_events:
                pe0 = report.datum_summary.probe_events[-1]
                fallback_probe = ProbeTriggerEvent(
                    sensor_id=str(pe0.get("sensor_id", "LTC0_TOOL_SETTER")),
                    plc_input=str(pe0.get("plc_input", "IN20")),
                    fraction_t=float(pe0.get("fraction_t", 0.5)),
                    latched_axes={
                        str(k): float(v)
                        for k, v in dict(pe0.get("latched_axes", {})).items()
                    },
                    overtravel_mm=float(pe0.get("overtravel_mm", 0.0)),
                    overtravel_exceeded=bool(pe0.get("overtravel_exceeded", False)),
                    fault_code=pe0.get("fault_code"),
                    bisection_iterations=int(pe0.get("bisection_iterations", 14)),
                )

            sessions = session_registry.sessions_for_machine(bundle.machine_id)
            bcast_frame: Optional[Dict[str, Any]] = None
            bcast_mesh: Optional[bytes] = None
            for idx_s, sess in enumerate(sessions):
                s_frame, s_mesh = await asyncio.to_thread(
                    sess.sync_certified_run,
                    frames=syn_res.frames,
                    cert_plugin=syn_res.plugin,
                    tool_recipe=report.tool_recipe,
                    wheel_def=terminal_wheel_def,
                    workpiece_solid=wp_solid,
                    program_name=resolved_prog_name,
                    verdict=report.verdict,
                    initial_axes=compile_res.msteps_doc.initial_axes or None,
                    fallback_latch=fallback_probe,
                    manifest_override=eff_manifest if eff_manifest != base_manifest else None,
                    initial_pocket="T1" if w_def_t1 is not None else None,
                    initial_tool_id=w_def_t1.tool_id if w_def_t1 is not None else None,
                    active_pocket=terminal_pocket,
                )
                if idx_s == 0:
                    bcast_frame = s_frame
                    bcast_mesh = s_mesh

            if bcast_frame is not None:
                await sim_subscribers.broadcast(
                    bundle.machine_id,
                    bcast_frame,
                    bcast_mesh,
                    throttle_mesh=False,
                )

        payload = report.model_dump()
        payload["gcode_text"] = syn_res.gcode_text
        payload["smc606_plan"] = syn_res.smc606_plan.model_dump()
        payload["synthesis_params"] = syn_res.params.model_dump()
        payload["compile_result"] = compile_res.model_dump()
        payload["pvt_package"] = (
            pvt_pkg_opt.to_summary_dict() if pvt_pkg_opt is not None else None
        )
        payload["pvt_bench_sil"] = (
            pvt_bench_opt.to_summary_dict() if pvt_bench_opt is not None else None
        )
        if sil_rep is not None:
            payload["sil_report"] = sil_rep.model_dump()
        return payload

    @app.post("/api/machines/{machine_id}/cam/synthesize-mr-ae20-dualwheel")
    async def post_synthesize_mr_ae20_dualwheel_cam(
        machine_id: str,
        body: MrAe20DualWheelSynthesizeRequest,
    ) -> Dict[str, Any]:
        if body.allow_live_hardware:
            raise HTTPException(
                status_code=403,
                detail=(
                    "Live hardware execution is strictly locked off "
                    "(allow_live_hardware=False required)."
                ),
            )
        bundle = store.get_bundle(machine_id)
        base_manifest = bundle.base_manifest or bundle.manifest
        has_dual_setters = (
            base_manifest.machine_category == "grinder"
            and any(lk.id == "grinding_wheel" for lk in base_manifest.links)
            and any(lk.id == "ltc0_axial_setter" for lk in base_manifest.links)
            and any(lk.id == "ltc1_rotary_setter" for lk in base_manifest.links)
        )
        if not has_dual_setters:
            raise HTTPException(
                status_code=400,
                detail=(
                    f"Machine '{bundle.machine_id}' is not a dual-wheel 2-station grinder "
                    "('ltc0_axial_setter' + 'ltc1_rotary_setter' required, e.g. 'mr_ae20_dualwheel_grinder')."
                ),
            )

        cert_like_req = GrinderCertificationRunRequest(
            program_name=body.program_name,
            tool_recipe_id=body.tool_recipe_id,
            tool_recipe=body.tool_recipe,
            flute_c_angles_deg=body.flute_c_angles_deg,
            c0_datum_deg=body.c0_datum_deg,
            targets=body.targets,
            datum_mode="raw_wcs",
            max_steps_per_block=body.max_steps_per_block,
            sync_to_session=body.sync_to_session,
            allow_live_hardware=False,
        )
        resolved_tool = _resolve_cert_tool_recipe(cert_like_req)
        if body.helix_angle_deg is not None:
            resolved_tool = resolved_tool.model_copy(
                update={"helix_angle_deg": float(body.helix_angle_deg)}
            )

        try:
            resolved_targets_opt: Optional[CertificationTargets] = (
                _resolve_certification_targets(resolved_tool, body.targets)
                if body.targets is not None
                else None
            )

            plunge_feed = (
                float(body.plunge_feed_mm_min)
                if body.plunge_feed_mm_min is not None
                else max(25.0, round(0.55 * float(body.cut_feed_mm_min), 3))
            )
            dress_cal_opt = (
                DualWheelDressingCalibration.model_validate(body.dressing_calibration)
                if body.dressing_calibration is not None
                else None
            )
            eff_probe_latch_feed = (
                float(body.probe_latch_feed_mm_min)
                if body.probe_latch_feed_mm_min is not None
                else float(body.probe_feed_mm_min)
            )
            dw_params = MrAe20DualWheelCamParams(
                cycle_mode=body.cycle_mode,
                faceoff_stock_mm=body.faceoff_stock_mm,
                verify_all_flutes_integrity=body.verify_all_flutes_integrity,
                max_radial_runout_mm=body.max_radial_runout_mm,
                max_radial_chip_mm=body.max_radial_chip_mm,
                dressing_calibration=dress_cal_opt,
                include_corner_chamfer=body.include_corner_chamfer,
                chamfer_width_mm=body.chamfer_width_mm,
                chamfer_angle_deg=body.chamfer_angle_deg,
                wheel1_nominal_diameter_mm=body.wheel1_nominal_diameter_mm,
                wheel2_nominal_diameter_mm=body.wheel2_nominal_diameter_mm,
                wheel1_wear_mm=body.wheel1_wear_mm,
                wheel2_wear_mm=body.wheel2_wear_mm,
                wheel2_width_mm=body.wheel2_width_mm,
                spacer_width_mm=body.spacer_width_mm,
                setter_offset_xyz_mm=body.setter_offset_xyz_mm,
                pocket_x_approach_clearance_mm=body.pocket_x_approach_clearance_mm,
                max_search_distance_mm=body.max_search_distance_mm,
                probe_fast_feed_mm_min=body.probe_fast_feed_mm_min,
                probe_feed_mm_min=eff_probe_latch_feed,
                gash_quadrant_angle_deg=body.gash_quadrant_angle_deg,
                gash_axial_depth_mm=body.gash_axial_depth_mm,
                rough_stock_mm=body.rough_stock_mm,
                rough_passes=body.rough_passes,
                finish_passes=body.finish_passes,
                spark_out_passes=body.spark_out_passes,
                cut_feed_mm_min=body.cut_feed_mm_min,
                plunge_feed_mm_min=plunge_feed,
                safe_retract_mm=body.safe_retract_mm,
            )
            dw_mounting = MrAe20MountingUncertainty(
                stickout_offset_mm=body.stickout_offset_mm,
                actual_c0_deg=body.actual_c0_deg,
            )
        except (ValidationError, ValueError, TypeError) as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

        prog_prefix = (
            "m16_dualwheel"
            if body.cycle_mode == "endface_only"
            else f"m17_{body.cycle_mode}"
        )
        resolved_prog_name = (
            (body.program_name or "").strip()
            or f"{prog_prefix}_{bundle.machine_id}_{resolved_tool.recipe_id}.nc"
        )

        def _exec_dualwheel_synthesize() -> Tuple[
            Any,
            Any,
            Optional[Any],
            Optional[Any],
            Optional[Any],
            str,
            Optional[Any],
            Optional[Any],
            str,
        ]:
            syn_res = synthesize_mr_ae20_dualwheel_cam(
                base_manifest,
                resolved_tool,
                params=dw_params,
                mounting=dw_mounting,
                targets=resolved_targets_opt,
                machine_dir=bundle.machine_dir,
                program_name=resolved_prog_name,
                max_steps_per_block=body.max_steps_per_block,
                output_dir=None,
            )
            eff_wheel_lk = next(
                (lk for lk in syn_res.effective_manifest.links if lk.id == "grinding_wheel"),
                None,
            )
            eff_wheel_solid = (
                build_link_solid(eff_wheel_lk, base_dir=bundle.machine_dir)
                if eff_wheel_lk is not None
                else (bundle.base_solids or bundle.solids).get("grinding_wheel")
            )
            compile_res_obj, _ = compile_gcode_to_frames(
                syn_res.gcode_text,
                syn_res.effective_manifest,
                program_name=resolved_prog_name,
                touch_off_workpiece_tip=False,
                max_steps_per_block=body.max_steps_per_block,
                tool_solid=eff_wheel_solid,
                workpiece_solid=syn_res.initial_workpiece_solid,
            )
            sil_rep = (
                run_mr_ae20_dualwheel_sil(
                    syn_res,
                    host="127.0.0.1",
                    allow_live_hardware=False,
                    machine_dir=bundle.machine_dir,
                )
                if body.run_sil_verification
                else None
            )
            has_helical_pvt = any(
                seg.motion_domain in ("xyz_c_helical", "xyz_b_c_swept")
                for seg in syn_res.motion_plan.segments
            )
            smc_pkg_opt: Optional[Any] = None
            bench_sil_opt: Optional[Any] = None
            bench_sil_md_str = ""
            pvt_pkg_opt: Optional[Any] = None
            pvt_bench_opt: Optional[Any] = None
            pvt_bench_md_str = ""
            if (
                syn_res.certification.verdict == "PASS"
                and syn_res.certification.smc604_606_release_authorized
            ):
                if has_helical_pvt and body.include_pvt_package:
                    pvt_pkg_opt = compile_smc600_pvt_package(
                        syn_res.motion_plan,
                        syn_res.certification,
                        latch_family=body.latch_family,
                        allow_live_hardware=False,
                    )
                    pvt_bench_opt = run_smc600_pvt_bench_sil(
                        pvt_pkg_opt,
                        plan=syn_res.motion_plan,
                        manifest=syn_res.effective_manifest,
                        tool_recipe=syn_res.tool_recipe,
                        host="127.0.0.1",
                        allow_live_hardware=False,
                        machine_dir=bundle.machine_dir,
                    )
                    pvt_bench_md_str = render_smc600_pvt_bench_sil_markdown(pvt_bench_opt)
                elif (not has_helical_pvt) and body.include_smc600_package:
                    smc_pkg_opt = compile_smc600_basic_package(
                        syn_res.motion_plan,
                        syn_res.certification,
                        latch_family=body.latch_family,
                        allow_live_hardware=False,
                    )
                    bench_sil_opt = run_smc600_bench_sil_qualification(
                        plan=syn_res.motion_plan,
                        manifest=syn_res.effective_manifest,
                        tool_recipe=syn_res.tool_recipe,
                        host="127.0.0.1",
                        allow_live_hardware=False,
                        machine_dir=bundle.machine_dir,
                    )
                    bench_sil_md_str = render_smc600_bench_sil_markdown(bench_sil_opt)
            return (
                syn_res,
                compile_res_obj,
                sil_rep,
                smc_pkg_opt,
                bench_sil_opt,
                bench_sil_md_str,
                pvt_pkg_opt,
                pvt_bench_opt,
                pvt_bench_md_str,
            )

        try:
            (
                syn_res,
                compile_res,
                sil_rep,
                smc_pkg_opt,
                bench_sil_opt,
                bench_sil_md_str,
                pvt_pkg_opt,
                pvt_bench_opt,
                pvt_bench_md_str,
            ) = await asyncio.to_thread(_exec_dualwheel_synthesize)
        except PermissionError as exc:
            raise HTTPException(status_code=403, detail=str(exc)) from exc
        except (ValueError, ValidationError) as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

        report = syn_res.certification
        cert_artifact_cache.put(
            bundle.machine_id,
            program_name=resolved_prog_name,
            json_bytes=report.model_dump_json(indent=2).encode("utf-8"),
            markdown_bytes=syn_res.certification_markdown.encode("utf-8"),
            stl_bytes=syn_res.stl_bytes,
            nc_bytes=syn_res.gcode_text.encode("utf-8"),
            smc606_bytes=syn_res.motion_plan.model_dump_json(indent=2).encode("utf-8"),
            pvt_bytes=(
                pvt_pkg_opt.pvt_json_text.encode("utf-8") if pvt_pkg_opt is not None else b""
            ),
            bas_bytes=(
                pvt_pkg_opt.basic_source.encode("utf-8")
                if pvt_pkg_opt is not None
                else (
                    smc_pkg_opt.basic_source.encode("utf-8") if smc_pkg_opt is not None else b""
                )
            ),
            hmi_recipe_bytes=(
                smc_pkg_opt.hmi_recipe.model_dump_json(indent=2).encode("utf-8")
                if smc_pkg_opt is not None
                else b""
            ),
            bench_sil_json_bytes=(
                pvt_bench_opt.model_dump_json(indent=2).encode("utf-8")
                if pvt_bench_opt is not None
                else (
                    bench_sil_opt.model_dump_json(indent=2).encode("utf-8")
                    if bench_sil_opt is not None
                    else b""
                )
            ),
            bench_sil_md_bytes=(
                pvt_bench_md_str.encode("utf-8")
                if pvt_bench_opt is not None
                else (bench_sil_md_str.encode("utf-8") if bench_sil_opt is not None else b"")
            ),
        )

        if body.sync_to_session:
            wp_solid = syn_res.initial_workpiece_solid
            bundle.workpiece_solid = wp_solid
            bundle.glb_cache.pop(WORKPIECE_ID, None)
            eff_manifest = syn_res.effective_manifest
            term_cp: Optional[Dict[str, Any]] = None
            if syn_res.frames and syn_res.plugin is not None:
                last_idx_f = len(syn_res.frames) - 1
                last_rec_f = syn_res.frames[last_idx_f]
                last_kin_f = (
                    last_rec_f.kin_state
                    if last_rec_f.kin_state is not None
                    else KinematicTreeSolver(eff_manifest).solve(
                        last_rec_f.axes, enforce_limits=False
                    )
                )
                term_cp = {
                    "plugin": syn_res.plugin.capture_checkpoint(),
                    "last_work_to_tool": last_kin_f.work_to_tool.copy(),
                    "last_plugin_frame_index": last_idx_f,
                }

            eff_manifest_override = eff_manifest if eff_manifest != base_manifest else None
            program_manager.set_program(
                bundle.machine_id,
                compile_res.msteps_doc,
                syn_res.frames,
                resolved_prog_name,
                terminal_checkpoint=term_cp,
                manifest_override=eff_manifest_override,
            )

            fallback_probe: Optional[ProbeTriggerEvent] = None
            if report.datum_summary.probe_events:
                pe0 = report.datum_summary.probe_events[-1]
                fallback_probe = ProbeTriggerEvent(
                    sensor_id=str(pe0.get("sensor_id", "LTC1_ROTARY_SETTER")),
                    plc_input=str(pe0.get("plc_input", "IN21")),
                    fraction_t=float(pe0.get("fraction_t", 0.5)),
                    latched_axes={
                        str(k): float(v)
                        for k, v in dict(pe0.get("latched_axes", {})).items()
                    },
                    overtravel_mm=float(pe0.get("overtravel_mm", 0.0)),
                    overtravel_exceeded=bool(pe0.get("overtravel_exceeded", False)),
                    fault_code=pe0.get("fault_code"),
                    bisection_iterations=int(pe0.get("bisection_iterations", 20)),
                )

            if syn_res.plugin is not None:
                sessions = session_registry.sessions_for_machine(bundle.machine_id)
                bcast_frame: Optional[Dict[str, Any]] = None
                bcast_mesh: Optional[bytes] = None
                for idx_s, sess in enumerate(sessions):
                    s_frame, s_mesh = await asyncio.to_thread(
                        sess.sync_certified_run,
                        frames=syn_res.frames,
                        cert_plugin=syn_res.plugin,
                        tool_recipe=report.tool_recipe,
                        wheel_def=None,
                        workpiece_solid=wp_solid,
                        program_name=resolved_prog_name,
                        verdict=report.verdict,
                        initial_axes=compile_res.msteps_doc.initial_axes or None,
                        fallback_latch=fallback_probe,
                        manifest_override=eff_manifest_override,
                    )
                    if idx_s == 0:
                        bcast_frame = s_frame
                        bcast_mesh = s_mesh

                if bcast_frame is not None:
                    await sim_subscribers.broadcast(
                        bundle.machine_id,
                        bcast_frame,
                        bcast_mesh,
                        throttle_mesh=False,
                    )

        payload = report.model_dump()
        payload["gcode_text"] = syn_res.gcode_text
        payload["smc606_plan"] = syn_res.motion_plan.model_dump()
        payload["synthesis_params"] = syn_res.params.model_dump()
        payload["compile_result"] = compile_res.model_dump()
        true_stickout_mm = float(syn_res.probing.nominal_stickout_mm) + float(
            body.stickout_offset_mm
        )
        true_squared_stickout_mm = true_stickout_mm - float(
            syn_res.probing.faceoff_stock_removed_mm
        )
        stickout_err_um = round(
            abs(float(syn_res.probing.measured_stickout_mm) - true_squared_stickout_mm) * 1000.0,
            4,
        )
        sym_p = max(1e-6, float(syn_res.probing.symmetry_period_deg))
        d_eff_prob = max(0.5, float(syn_res.tool_recipe.effective_diameter_mm))
        fo_removed = float(syn_res.probing.faceoff_stock_removed_mm)
        c0_helix_shift_deg = (
            360.0
            * fo_removed
            * math.tan(math.radians(float(syn_res.tool_recipe.helix_angle_deg)))
            / (math.pi * d_eff_prob)
        )
        true_c0_at_squared_deg = float(body.actual_c0_deg) + c0_helix_shift_deg
        raw_c_diff = abs(float(syn_res.probing.c0_datum_deg) - true_c0_at_squared_deg) % sym_p
        c0_err_deg = round(min(raw_c_diff, sym_p - raw_c_diff), 5)
        ax_ots = [
            float(st.overtravel_mm)
            for st in syn_res.probing.steps
            if st.station == "station1_axial" and st.latched
        ]
        rot_ots = [
            float(st.overtravel_mm)
            for st in syn_res.probing.steps
            if st.station == "station2_rotary" and st.latched
        ]
        payload["probing_summary"] = {
            "latched_x0_mm": syn_res.probing.latched_x0_axis_mm,
            "raw_latched_x0_mm": syn_res.probing.raw_latched_x0_axis_mm,
            "latched_x0_squared_mm": syn_res.probing.latched_x0_squared_axis_mm,
            "raw_measured_stickout_mm": syn_res.probing.raw_measured_stickout_mm,
            "faceoff_stock_removed_mm": syn_res.probing.faceoff_stock_removed_mm,
            "measured_stickout_mm": syn_res.probing.measured_stickout_mm,
            "nominal_stickout_mm": syn_res.probing.nominal_stickout_mm,
            "stickout_offset_measured_mm": syn_res.probing.stickout_offset_measured_mm,
            "stickout_error_um": stickout_err_um,
            "c0_datum_deg": syn_res.probing.c0_datum_deg,
            "c0_error_deg": c0_err_deg,
            "symmetry_period_deg": syn_res.probing.symmetry_period_deg,
            "latched_c_raw_deg": list(syn_res.probing.latched_c_raw_deg),
            "flute_c_angles_deg": list(syn_res.probing.flute_c_angles_deg),
            "recovered_commanded_c_deg": list(syn_res.probing.recovered_commanded_c_deg),
            "helix_twist_comp_deg": syn_res.probing.helix_twist_comp_deg,
            "elevation_comp_deg": syn_res.probing.pad_elevation_comp_deg,
            "axial_overtravel_mm": ax_ots[-1] if ax_ots else syn_res.probing.max_overtravel_mm,
            "rotary_overtravel_mm": rot_ots[-1] if rot_ots else syn_res.probing.max_overtravel_mm,
            "max_peripheral_sweep_mm": syn_res.probing.max_peripheral_sweep_mm,
            "safe_z_lift_verified": syn_res.probing.z_lifted_before_x_retract,
            "all_flutes_integrity_verified": syn_res.probing.all_flutes_integrity_verified,
            "detected_flute_count": syn_res.probing.detected_flute_count,
            "radial_runout_est_mm": syn_res.probing.radial_runout_est_mm,
            "max_flute_pitch_residual_deg": syn_res.probing.max_flute_pitch_residual_deg,
        }
        payload["dualwheel_summary"] = {
            "cycle_mode": syn_res.cycle_mode,
            "wheel1_wear_mm": syn_res.params.wheel1_wear_mm,
            "wheel2_wear_mm": syn_res.params.wheel2_wear_mm,
            "wheel1_effective_radius_mm": syn_res.wheel1_effective_radius_mm,
            "wheel2_effective_radius_mm": syn_res.wheel2_effective_radius_mm,
            "wheel2_width_mm": syn_res.wheel2_width_mm,
            "wheel1_spacer_clearance_mm": syn_res.wheel1_spacer_clearance_mm,
            "z_wheel_primary_world_mm": syn_res.z_wheel_primary_world_mm,
            "z_wheel_secondary_world_mm": syn_res.z_wheel_secondary_world_mm,
            "z_axis_primary_mm": syn_res.z_axis_primary_mm,
            "z_axis_secondary_mm": syn_res.z_axis_secondary_mm,
            "x_axis_primary_finish_mm": syn_res.x_axis_primary_finish_mm,
            "x_axis_secondary_finish_mm": syn_res.x_axis_secondary_finish_mm,
            "min_y_inner_edge_mm": syn_res.min_y_inner_edge_mm,
            "used_y_step_traverse": syn_res.used_y_step_traverse,
            "faceoff_removed_volume_mm3": syn_res.faceoff_removed_volume_mm3,
            "gash_removed_volume_mm3": syn_res.gash_removed_volume_mm3,
            "od_removed_volume_mm3": syn_res.od_removed_volume_mm3,
            "chamfer_removed_volume_mm3": syn_res.chamfer_removed_volume_mm3,
            "secondary_land_span_mm": syn_res.secondary_land_span_mm,
        }
        payload["smc600_package"] = (
            {
                "controller_family": smc_pkg_opt.controller_family,
                "review_only": int(smc_pkg_opt.review_only),
                "allow_live_hardware": False,
                "hardware_connected": False,
                "latch_family": smc_pkg_opt.latch_family,
                "dual_station_latch": True,
                "basic_sha256": smc_pkg_opt.basic_sha256,
                "static_audit_pass": bool(smc_pkg_opt.static_audit.audit_pass),
                "sdk_export_count": int(smc_pkg_opt.static_audit.sdk_export_count),
                "verified_smc_symbol_count": len(smc_pkg_opt.static_audit.verified_smc_symbols),
                "hmi_total_steps": int(smc_pkg_opt.hmi_recipe.total_steps),
                "bench_sil_status": bench_sil_opt.qualification_status,
                "bench_sil_passed_cases": int(bench_sil_opt.passed_cases),
                "bench_sil_total_cases": int(bench_sil_opt.total_cases),
            }
            if (smc_pkg_opt is not None and bench_sil_opt is not None)
            else None
        )
        payload["pvt_package"] = (
            pvt_pkg_opt.to_summary_dict() if pvt_pkg_opt is not None else None
        )
        payload["pvt_bench_sil"] = (
            pvt_bench_opt.to_summary_dict() if pvt_bench_opt is not None else None
        )
        if sil_rep is not None:
            payload["sil_report"] = sil_rep.model_dump()
        return payload

    @app.post("/api/machines/{machine_id}/cam/export-smc600-package")
    async def post_export_smc600_package(
        machine_id: str,
        body: Smc600ExportPackageRequest,
    ) -> Dict[str, Any]:
        if body.allow_live_hardware:
            raise HTTPException(
                status_code=403,
                detail=(
                    "Live hardware execution is strictly locked off "
                    "(allow_live_hardware=False required)."
                ),
            )
        bundle = store.get_bundle(machine_id)
        base_manifest = bundle.base_manifest or bundle.manifest
        if base_manifest.machine_category != "grinder" or not any(
            lk.id == "grinding_wheel" for lk in base_manifest.links
        ):
            raise HTTPException(
                status_code=400,
                detail=f"Machine '{bundle.machine_id}' is not a grinder package",
            )

        cached = cert_artifact_cache.get(bundle.machine_id)
        if body.smc606_plan is not None and body.certification_report is not None:
            try:
                plan_obj = Smc606MotionPlan.model_validate(body.smc606_plan)
                cert_obj = GrinderCertificationReport.model_validate(body.certification_report)
            except (ValidationError, ValueError, TypeError) as exc:
                raise HTTPException(
                    status_code=400, detail=f"Invalid SMC600 export input: {exc}"
                ) from exc
        else:
            if cached is None or (not cached.smc606_bytes) or (not cached.json_bytes):
                raise HTTPException(
                    status_code=404,
                    detail=(
                        f"No synthesized SMC606 CAM run cached for machine '{bundle.machine_id}'. "
                        "Synthesize & certify CAM first."
                    ),
                )
            try:
                plan_obj = Smc606MotionPlan.model_validate_json(cached.smc606_bytes)
                cert_obj = GrinderCertificationReport.model_validate_json(cached.json_bytes)
            except (ValidationError, ValueError) as exc:
                raise HTTPException(
                    status_code=400, detail=f"Cached CAM run invalid for SMC600 export: {exc}"
                ) from exc

        resolved_wheel = (
            _resolve_cert_wheel_recipe(cert_obj.wheel_recipe_id)
            if cert_obj.wheel_recipe_id
            else None
        )

        eff_export_manifest = (
            program_manager.get_manifest_override(bundle.machine_id) or base_manifest
        )

        def _exec_export() -> Tuple[Any, Any, str]:
            pkg = compile_smc600_basic_package(
                plan_obj,
                cert_obj,
                latch_family=body.latch_family,
                allow_live_hardware=False,
            )
            bench_rep = run_smc600_bench_sil_qualification(
                plan=plan_obj,
                manifest=eff_export_manifest,
                tool_recipe=cert_obj.tool_recipe,
                wheel_recipe=resolved_wheel,
                host="127.0.0.1",
                allow_live_hardware=False,
                machine_dir=bundle.machine_dir,
            )
            bench_md = render_smc600_bench_sil_markdown(bench_rep)
            return pkg, bench_rep, bench_md

        try:
            pkg_obj, bench_rep_obj, bench_md_str = await asyncio.to_thread(_exec_export)
        except PermissionError as exc:
            raise HTTPException(status_code=403, detail=str(exc)) from exc
        except (ValueError, ValidationError) as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

        bas_b = pkg_obj.basic_source.encode("utf-8")
        hmi_b = pkg_obj.hmi_recipe.model_dump_json(indent=2).encode("utf-8")
        bs_json_b = bench_rep_obj.model_dump_json(indent=2).encode("utf-8")
        bs_md_b = bench_md_str.encode("utf-8")

        if not cert_artifact_cache.update_smc600_package(
            bundle.machine_id,
            bas_bytes=bas_b,
            hmi_recipe_bytes=hmi_b,
            bench_sil_json_bytes=bs_json_b,
            bench_sil_md_bytes=bs_md_b,
        ):
            cert_artifact_cache.put(
                bundle.machine_id,
                program_name=plan_obj.program_name,
                json_bytes=cert_obj.model_dump_json(indent=2).encode("utf-8"),
                markdown_bytes=b"",
                stl_bytes=b"",
                smc606_bytes=plan_obj.model_dump_json(indent=2).encode("utf-8"),
                bas_bytes=bas_b,
                hmi_recipe_bytes=hmi_b,
                bench_sil_json_bytes=bs_json_b,
                bench_sil_md_bytes=bs_md_b,
            )

        summary = {
            "controller_family": pkg_obj.controller_family,
            "review_only": int(pkg_obj.review_only),
            "allow_live_hardware": False,
            "hardware_connected": False,
            "latch_family": pkg_obj.latch_family,
            "basic_sha256": pkg_obj.basic_sha256,
            "static_audit_pass": bool(pkg_obj.static_audit.audit_pass),
            "sdk_export_count": int(pkg_obj.static_audit.sdk_export_count),
            "verified_smc_symbol_count": len(pkg_obj.static_audit.verified_smc_symbols),
            "hmi_total_steps": int(pkg_obj.hmi_recipe.total_steps),
            "bench_sil_status": bench_rep_obj.qualification_status,
            "bench_sil_passed_cases": int(bench_rep_obj.passed_cases),
            "bench_sil_total_cases": int(bench_rep_obj.total_cases),
        }
        return {
            "machine_id": bundle.machine_id,
            "program_name": plan_obj.program_name,
            "smc600_package": summary,
            "static_audit": pkg_obj.static_audit.model_dump(),
            "hmi_recipe": pkg_obj.hmi_recipe.model_dump(),
            "bench_sil_report": bench_rep_obj.model_dump(),
        }

    def _serve_cached_grinder_artifact(machine_id: str, artifact_kind: str) -> Response:
        bundle = store.get_bundle(machine_id)
        kind = artifact_kind.strip().lower()
        if kind not in (
            "json",
            "markdown",
            "md",
            "stl",
            "nc",
            "gcode",
            "smc606",
            "pvt",
            "pvt_json",
            "bas",
            "basic",
            "hmi_recipe",
            "bench_sil_json",
            "bench_sil",
            "bench_sil_md",
        ):
            raise HTTPException(
                status_code=400,
                detail=(
                    f"Unsupported artifact_kind '{artifact_kind}'. "
                    "Expected nc, smc606, pvt, bas, hmi_recipe, bench_sil_json, bench_sil_md, json, markdown, or stl."
                ),
            )
        cached = cert_artifact_cache.get(bundle.machine_id)
        if cached is None:
            raise HTTPException(
                status_code=404,
                detail=f"No certification/CAM run cached for machine '{bundle.machine_id}'",
            )
        if kind == "json":
            return Response(
                content=cached.json_bytes,
                media_type="application/json",
                headers={
                    "Content-Disposition": f'attachment; filename="{cached.program_stem}.cert.json"'
                },
            )
        if kind in ("markdown", "md"):
            return Response(
                content=cached.markdown_bytes,
                media_type="text/markdown; charset=utf-8",
                headers={
                    "Content-Disposition": f'attachment; filename="{cached.program_stem}.cert.md"'
                },
            )
        if kind in ("nc", "gcode"):
            if not cached.nc_bytes:
                raise HTTPException(status_code=404, detail="G-code (.nc) artifact unavailable.")
            return Response(
                content=cached.nc_bytes,
                media_type="text/plain; charset=utf-8",
                headers={
                    "Content-Disposition": f'attachment; filename="{cached.program_stem}.nc"'
                },
            )
        if kind == "smc606":
            if not cached.smc606_bytes:
                raise HTTPException(
                    status_code=404,
                    detail="SMC604/606 motion plan (.smc606.json) unavailable for this run.",
                )
            return Response(
                content=cached.smc606_bytes,
                media_type="application/json",
                headers={
                    "Content-Disposition": f'attachment; filename="{cached.program_stem}.smc606.json"'
                },
            )
        if kind in ("pvt", "pvt_json"):
            if not cached.pvt_bytes:
                raise HTTPException(
                    status_code=404,
                    detail="SMC600 PVT knot table (.pvt.json) unavailable (requires certified PASS helical run).",
                )
            return Response(
                content=cached.pvt_bytes,
                media_type="application/json",
                headers={
                    "Content-Disposition": f'attachment; filename="{cached.program_stem}.pvt.json"'
                },
            )
        if kind in ("bas", "basic"):
            if not cached.bas_bytes:
                raise HTTPException(
                    status_code=404,
                    detail="SMC600 BASIC (.bas) artifact unavailable (requires certified PASS run).",
                )
            return Response(
                content=cached.bas_bytes,
                media_type="text/plain; charset=utf-8",
                headers={
                    "Content-Disposition": f'attachment; filename="{cached.program_stem}.bas"'
                },
            )
        if kind == "hmi_recipe":
            if not cached.hmi_recipe_bytes:
                raise HTTPException(
                    status_code=404,
                    detail="SMC600 HMI recipe (.hmi_recipe.json) unavailable (requires certified PASS run).",
                )
            return Response(
                content=cached.hmi_recipe_bytes,
                media_type="application/json",
                headers={
                    "Content-Disposition": f'attachment; filename="{cached.program_stem}.hmi_recipe.json"'
                },
            )
        if kind in ("bench_sil_json", "bench_sil"):
            if not cached.bench_sil_json_bytes:
                raise HTTPException(
                    status_code=404,
                    detail="SMC600 SIL bench JSON (.bench_sil.json) unavailable.",
                )
            return Response(
                content=cached.bench_sil_json_bytes,
                media_type="application/json",
                headers={
                    "Content-Disposition": f'attachment; filename="{cached.program_stem}.bench_sil.json"'
                },
            )
        if kind == "bench_sil_md":
            if not cached.bench_sil_md_bytes:
                raise HTTPException(
                    status_code=404,
                    detail="SMC600 SIL bench Markdown (.bench_sil.md) unavailable.",
                )
            return Response(
                content=cached.bench_sil_md_bytes,
                media_type="text/markdown; charset=utf-8",
                headers={
                    "Content-Disposition": f'attachment; filename="{cached.program_stem}.bench_sil.md"'
                },
            )
        if not cached.stl_bytes:
            raise HTTPException(
                status_code=404,
                detail="Post-grind STL unavailable (empty remaining workpiece stock).",
            )
        return Response(
            content=cached.stl_bytes,
            media_type="model/stl",
            headers={
                "Content-Disposition": f'attachment; filename="{cached.program_stem}_ground.stl"'
            },
        )

    @app.get("/api/machines/{machine_id}/certification/latest/{artifact_kind}")
    def get_latest_certification_artifact(
        machine_id: str,
        artifact_kind: str,
    ) -> Response:
        return _serve_cached_grinder_artifact(machine_id, artifact_kind)

    @app.get("/api/machines/{machine_id}/cam/latest/{artifact_kind}")
    def get_latest_cam_artifact(
        machine_id: str,
        artifact_kind: str,
    ) -> Response:
        return _serve_cached_grinder_artifact(machine_id, artifact_kind)

    register_operator_hmi_routes(
        app,
        store=store,
        cert_artifact_cache=cert_artifact_cache,
        program_manager=program_manager,
        session_registry=session_registry,
        sim_subscribers=sim_subscribers,
    )

    register_pressbrake_routes(
        app,
        store=store,
        pb_manager=pb_manager,
        sim_subscribers=sim_subscribers,
        session_registry=session_registry,
    )

    @app.websocket("/ws/telemetry")
    async def ws_telemetry(
        ws: WebSocket,
        machine_id: str = Query(default=DEFAULT_PRESSBRAKE_MACHINE_ID),
    ) -> None:
        await ws.accept()
        try:
            _validate_safe_id(machine_id, "machine_id")
            drv = pb_manager.get_driver(machine_id)
        except HTTPException as exc:
            await ws.send_json({"type": "error", "detail": exc.detail})
            await ws.close(code=1008)
            return

        try:
            while True:
                raw_msg = await ws.receive_json()
                try:
                    tf = TelemetryFrame.model_validate(raw_msg)
                except ValidationError as exc:
                    await ws.send_json({"type": "error", "detail": str(exc)})
                    continue
                sim_frame, mesh_bytes = await asyncio.to_thread(
                    drv.ingest_telemetry, tf, motion_source_mode="LIVE_TWIN_RO"
                )
                await ws.send_json(sim_frame)
                await sim_subscribers.broadcast(
                    machine_id, sim_frame, mesh_bytes, throttle_mesh=True
                )
        except WebSocketDisconnect:
            return

    @app.websocket("/ws/sim")
    async def ws_sim(ws: WebSocket) -> None:
        await ws.accept()
        req_mid = (ws.query_params.get("machine_id") or "").strip()
        init_mid: Optional[str] = None
        if req_mid:
            try:
                _ = store.get_bundle(req_mid)
                init_mid = req_mid
            except HTTPException:
                init_mid = None
        session = SimSession(
            store,
            initial_machine_id=init_mid,
            tooling_manager=tooling_manager,
            program_manager=program_manager,
        )
        session_registry.register(session)
        send_lock = asyncio.Lock()
        play_task: Optional[asyncio.Task[None]] = None
        last_pushed_mesh_token: Tuple[int, Optional[int]] = session.active_mesh_token
        last_mesh_push_time: float = 0.0
        external_mesh_pushed: bool = False

        async def send_frame(payload: Dict[str, Any]) -> None:
            async with send_lock:
                await ws.send_json(payload)

        async def send_bytes(payload: bytes) -> None:
            async with send_lock:
                await ws.send_bytes(payload)

        async def send_bytes_external(payload: bytes) -> None:
            nonlocal last_pushed_mesh_token, last_mesh_push_time, external_mesh_pushed
            await send_bytes(payload)
            last_mesh_push_time = time.perf_counter()
            last_pushed_mesh_token = (-1, -1)
            external_mesh_pushed = True

        sub_id = sim_subscribers.register(
            get_machine_id=lambda: session.current_machine_id,
            send_frame=send_frame,
            send_bytes=send_bytes_external,
        )

        def _is_mesh_tok_stale(active_tok: Tuple[int, Optional[int]]) -> bool:
            if active_tok[1] is None:
                return False
            if active_tok[1] == 0 and last_pushed_mesh_token[1] == 0:
                return False
            return active_tok != last_pushed_mesh_token

        async def flush_pending_mesh(*, force: bool = False) -> None:
            nonlocal last_pushed_mesh_token, last_mesh_push_time, external_mesh_pushed
            check_tok: Union[int, Tuple[int, Optional[int]]] = (
                (-1, -1) if force else last_pushed_mesh_token
            )
            payload, new_tok = await asyncio.to_thread(
                session.get_mesh_binary_if_stale, check_tok
            )
            if isinstance(new_tok, tuple):
                last_pushed_mesh_token = new_tok
            if payload is not None:
                await send_bytes(payload)
                last_mesh_push_time = time.perf_counter()
                external_mesh_pushed = False

        async def stop_playback() -> None:
            nonlocal play_task
            if play_task is not None:
                task = play_task
                play_task = None
                if not task.done():
                    task.cancel()
                    try:
                        await task
                    except asyncio.CancelledError:
                        pass

        async def run_playback(fps: float) -> None:
            nonlocal play_task, last_pushed_mesh_token, last_mesh_push_time, external_mesh_pushed
            period = 1.0 / max(1.0, min(120.0, fps))
            try:
                total = session.total_cycle_frames
                if total <= 0:
                    await send_frame(session.snapshot("No Cycle Loaded"))
                    return

                if session.current_cycle_cursor >= total - 1:
                    reset_bin = await asyncio.to_thread(
                        session.reset_for_replay,
                        force_mesh=external_mesh_pushed,
                    )
                    last_pushed_mesh_token = session.active_mesh_token
                    external_mesh_pushed = False
                    if reset_bin is not None:
                        await send_bytes(reset_bin)
                        last_mesh_push_time = time.perf_counter()

                cur = session.current_cycle_cursor
                start_idx = cur + 1 if session.cycle_started and cur < total - 1 else cur

                for idx in range(start_idx, total):
                    t0 = time.perf_counter()
                    frame, _modified = await asyncio.to_thread(
                        session.step_frame_with_flag, idx
                    )
                    await send_frame(frame)

                    is_terminal = (idx == total - 1) or bool(frame["has_fatal_crash"])
                    active_tok = session.active_mesh_token
                    if _is_mesh_tok_stale(active_tok):
                        now = time.perf_counter()
                        if is_terminal or (now - last_mesh_push_time) >= BINARY_MESH_MIN_INTERVAL_S:
                            await flush_pending_mesh(force=False)

                    if frame["has_fatal_crash"]:
                        break
                    elapsed = time.perf_counter() - t0
                    delay = max(0.0, period - elapsed)
                    await asyncio.sleep(delay)
            except asyncio.CancelledError:
                raise
            except WebSocketDisconnect:
                return
            except Exception as exc:
                try:
                    await send_frame({"type": "error", "detail": str(exc)})
                except Exception:
                    pass
            finally:
                if play_task is asyncio.current_task():
                    play_task = None

        await send_frame(session.snapshot("Initial Pose"))

        try:
            while True:
                msg = await ws.receive_json()
                cmd = msg.get("cmd")

                try:
                    if cmd == "select_machine":
                        await stop_playback()
                        target_id = str(msg.get("machine_id", ""))
                        try:
                            session.load_machine(target_id)
                        except HTTPException as exc:
                            await send_frame({"type": "error", "detail": exc.detail})
                            continue
                        restore_axes_opt = msg.get("axes")
                        if isinstance(restore_axes_opt, dict):
                            session.restore_axes(restore_axes_opt)
                        last_pushed_mesh_token = session.active_mesh_token
                        last_mesh_push_time = 0.0
                        external_mesh_pushed = False
                        await send_frame(session.snapshot("Machine Loaded"))

                    elif cmd == "jog":
                        await stop_playback()
                        axes_raw = msg.get("axes", {})
                        spindle_opt = bool(msg["spindle_on"]) if "spindle_on" in msg else None
                        rapid_opt = bool(msg["is_rapid"]) if "is_rapid" in msg else None
                        pio_opt = (
                            msg["process_io"]
                            if isinstance(msg.get("process_io"), dict)
                            else None
                        )
                        frame, modified = await asyncio.to_thread(
                            session.jog_with_flag,
                            axes_raw if isinstance(axes_raw, dict) else {},
                            spindle_on=spindle_opt,
                            is_rapid=rapid_opt,
                            process_io=pio_opt,
                        )
                        await send_frame(frame)
                        active_tok = session.active_mesh_token
                        if modified or _is_mesh_tok_stale(active_tok):
                            await flush_pending_mesh(force=False)

                    elif cmd == "step_frame":
                        await stop_playback()
                        idx = int(msg.get("frame_index", 0))
                        frame, modified = await asyncio.to_thread(
                            session.step_frame_with_flag, idx
                        )
                        await send_frame(frame)
                        active_tok = session.active_mesh_token
                        if modified or _is_mesh_tok_stale(active_tok):
                            await flush_pending_mesh(force=False)

                    elif cmd == "home":
                        await stop_playback()
                        frame, reset_bin = await asyncio.to_thread(
                            session.home_with_flag,
                            force_mesh=external_mesh_pushed,
                        )
                        await send_frame(frame)
                        last_pushed_mesh_token = session.active_mesh_token
                        external_mesh_pushed = False
                        if reset_bin is not None:
                            await send_bytes(reset_bin)
                            last_mesh_push_time = time.perf_counter()

                    elif cmd == "reset_stock":
                        await stop_playback()
                        frame, reset_bin = await asyncio.to_thread(session.reset_stock)
                        await send_frame(frame)
                        last_pushed_mesh_token = session.active_mesh_token
                        external_mesh_pushed = False
                        if reset_bin is not None:
                            await send_bytes(reset_bin)
                            last_mesh_push_time = time.perf_counter()

                    elif cmd == "inspect_metrology":
                        query_raw = msg.get("query")
                        query = query_raw if isinstance(query_raw, dict) else {}
                        try:
                            report = await asyncio.to_thread(session.inspect_metrology, query)
                        except HTTPException as exc:
                            await send_frame({"type": "error", "detail": exc.detail})
                            continue
                        except ValueError as exc:
                            await send_frame({"type": "error", "detail": str(exc)})
                            continue
                        assert session.bundle is not None
                        await send_frame(
                            {
                                "type": "metrology_report",
                                "machine_id": session.bundle.machine_id,
                                "report": report,
                            }
                        )

                    elif cmd == "play":
                        await stop_playback()
                        fps = float(msg.get("fps", 60.0))
                        play_task = asyncio.create_task(run_playback(fps))

                    elif cmd == "pause":
                        await stop_playback()
                        await send_frame(session.pause_snapshot())
                        await flush_pending_mesh(force=False)

                    elif cmd == "set_visibility_state":
                        await send_frame(session.set_visibility_state(msg))

                    elif cmd == "update_joint_origin":
                        await stop_playback()
                        joint_id = str(msg.get("joint_id", ""))
                        origin_xyz = msg.get("origin_xyz")
                        origin_rpy = msg.get("origin_rpy")
                        try:
                            frame = await asyncio.to_thread(
                                session.update_joint_origin,
                                joint_id,
                                origin_xyz,
                                origin_rpy,
                            )
                        except (ValueError, HTTPException) as exc:
                            detail = exc.detail if isinstance(exc, HTTPException) else str(exc)
                            await send_frame({"type": "error", "detail": detail})
                            continue
                        await send_frame(frame)
                except WebSocketDisconnect:
                    raise
                except Exception as exc:
                    await send_frame({"type": "error", "detail": str(exc)})

        except WebSocketDisconnect:
            return
        finally:
            session_registry.unregister(session)
            sim_subscribers.unregister(sub_id)
            await stop_playback()

    # -----------------------------------------------------------------------
    # M9: Single-Port Production SPA Mount (strictly AFTER /api/* & /ws/*)
    # -----------------------------------------------------------------------

    index_html = resolved_dist_dir / "index.html"
    if resolved_dist_dir.is_dir() and index_html.is_file():
        dist_root = resolved_dist_dir.resolve()
        assets_dir = resolved_dist_dir / "assets"
        if assets_dir.is_dir():
            app.mount("/assets", StaticFiles(directory=str(assets_dir)), name="spa-assets")

        @app.get("/", include_in_schema=False)
        def serve_spa_root() -> FileResponse:
            return FileResponse(index_html)

        @app.get("/{spa_path:path}", include_in_schema=False)
        def serve_spa_fallback(spa_path: str) -> Response:
            if (
                spa_path == "api"
                or spa_path.startswith("api/")
                or spa_path == "ws"
                or spa_path.startswith("ws/")
                or spa_path in ("docs", "redoc", "openapi.json")
                or spa_path.startswith("docs/")
            ):
                raise HTTPException(status_code=404, detail="Not Found")
            clean_rel = spa_path.lstrip("/")
            if clean_rel and "\\" not in clean_rel and "\x00" not in clean_rel:
                candidate = (dist_root / clean_rel).resolve()
                if candidate.is_relative_to(dist_root) and candidate.is_file():
                    return FileResponse(candidate)
            return FileResponse(index_html)

    return app


app = create_app()
