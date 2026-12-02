"""Closed-Loop SMC604/606 SIL Runner over Loopback SoftPLC & SimSession (M11.2).

Executes a synthesized `Smc606MotionPlan` strictly over `127.0.0.1` loopback Modbus TCP
(`PlcSandboxManager` + `PlcLiveSyncEngine` -> `SimSession.apply_plc_step`) with
`allow_live_hardware=False` hard-locked:
1. Arms `DWS[0].2` (`arm_probe=True`) on `probe_search_ltc0`, monitors feedback coil `M0`
   (`IN20_Probe`), executes hardware-faithful single-shot `DSTP` input-stop upon latch
   (`< 0.1 um` bisection `q(t*)`, `overtravel <= 1.5 mm`), and verifies `IN20_Probe` release
   back to `False` upon retract.
2. Streams all multi-flute `Rough / Finish / Spark-Out` segments and retracted `C`-unwrap
   index segments through Modbus `HOLDING_FLOAT32_BE` registers into `SimSession.apply_plc_step`.
3. Verifies kinematic tracking fidelity, zero critical collisions, zero group-stop interlocks,
   watertight post-grind 3D stock, and 2D multi-flute slice metrology tolerances.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any, Dict, List, Literal, Mapping, Optional, Tuple, Union

from pydantic import BaseModel, ConfigDict, Field
import trimesh

from machine_sim.cam.endface_synthesizer import ControllerFamily, Smc606MotionPlan
from machine_sim.certification.grinder_cert_gate import (
    BallNoseFluteCertificationResult,
    CertificationTargets,
    FluteCertificationResult,
    RadialSliceCertificationSummary,
    _infer_workhead_reference_azimuth_deg,
    evaluate_ball_nose_for_plugin,
    evaluate_radial_slices_for_plugin,
)
from machine_sim.certification.workspace_catalog import (
    GrinderToolRecipe,
    GrinderWheelRecipe,
    wheel_recipe_to_tool_definition,
)
from machine_sim.core.geometry_builder import LinkSolid, build_workpiece_blank_solid
from machine_sim.core.kinematic_tree import KinematicTreeSolver
from machine_sim.core.manifest_schema import MachineManifest
from machine_sim.drivers.plc_config_mapper import (
    PlcBindingRule,
    PlcLiveSyncEngine,
    PlcMappingConfig,
    PlcSandboxManager,
    default_plc_mapping_for_manifest,
)
from machine_sim.drivers.smc606_bridge import SMC606RegisterMap, is_loopback_host
from machine_sim.drivers.trajectory_player import WORKPIECE_ID, FrameRecord, home_axes_for_manifest
from machine_sim.plugins.grinding_subtractive import GrindingSubtractivePlugin
from machine_sim.tooling.tool_library import build_tool_link_solid, tool_to_geometry_spec

_LINEAR_AXES = frozenset({"X", "Y", "Z"})


class Smc606SilVerificationReport(BaseModel):
    """Structured closed-loop loopback SIL verification report (`allow_live_hardware=False`)."""

    model_config = ConfigDict(extra="ignore")

    sil_pass: bool
    allow_live_hardware: Literal[False] = False
    host: Literal["127.0.0.1"] = "127.0.0.1"
    machine_id: str
    controller_family: ControllerFamily
    program_name: str
    total_segments_executed: int
    total_plc_scans: int
    probe_in20_latched: bool
    probe_in21_latched: bool = False
    probe_input_released_after_retract: bool
    probe_latched_axes: Dict[str, float] = Field(default_factory=dict)
    probe_stopped_axes: Dict[str, float] = Field(default_factory=dict)
    probe_overtravel_mm: float = 0.0
    probe_overtravel_ok: bool = True
    critical_crash_count: int = 0
    group_stop_interlock_triggered: bool = False
    max_kinematic_tracking_error_mm: float = 0.0
    max_rotary_tracking_error_deg: float = 0.0
    removed_volume_mm3: float = 0.0
    remaining_volume_mm3: float = 0.0
    is_watertight_stock: bool = False
    returned_to_home: bool = False
    all_flutes_pass: bool = False
    flute_results: List[FluteCertificationResult] = Field(default_factory=list)
    all_radial_slices_pass: bool = True
    radial_slice_results: List[RadialSliceCertificationSummary] = Field(default_factory=list)
    measured_core_taper_deg: Optional[float] = None
    core_taper_error_deg: Optional[float] = None
    core_taper_pass: bool = True
    all_ball_flutes_pass: bool = True
    ball_nose_results: List[BallNoseFluteCertificationResult] = Field(default_factory=list)
    final_axes: Dict[str, float] = Field(default_factory=dict)
    failure_reasons: List[str] = Field(default_factory=list)


def _enforce_sil_loopback_only(host: str, allow_live_hardware: bool) -> str:
    """Enforce strict `allow_live_hardware=False` AND `127.0.0.1` loopback-only execution."""
    if allow_live_hardware:
        raise PermissionError(
            "SMC604/606 SIL runner forbids live hardware execution "
            "(allow_live_hardware=False is hard-locked)."
        )
    cleaned = host.strip()
    if cleaned != "127.0.0.1" or (not is_loopback_host(cleaned)):
        raise PermissionError(
            f"SMC604/606 SIL runner only permits local loopback '127.0.0.1', got '{host}'."
        )
    return "127.0.0.1"


def _build_sil_plc_mapping(manifest: MachineManifest) -> PlcMappingConfig:
    """Extend default SMC606 Modbus mapping with `is_rapid` (`DWS[0].1`) & `SetterOvertravel` (`M3`)."""
    cfg = default_plc_mapping_for_manifest(manifest)
    existing_ids = {r.rule_id for r in cfg.rules}
    extra_rules: List[PlcBindingRule] = []
    if "bind_is_rapid" not in existing_ids:
        extra_rules.append(
            PlcBindingRule(
                rule_id="bind_is_rapid",
                enabled=True,
                kind="process_io",
                target_id="is_rapid",
                data_type="HOLDING_BITMASK",
                address=SMC606RegisterMap.DWS_CTRL_ADDR,
                bit_index=1,
                description="SMC606 DWS[0].1 -> is_rapid",
            )
        )
    if "fb_setter_overtravel" not in existing_ids:
        extra_rules.append(
            PlcBindingRule(
                rule_id="fb_setter_overtravel",
                enabled=True,
                kind="sim_feedback",
                target_id="SetterOvertravel",
                data_type="COIL",
                address=SMC606RegisterMap.COIL_SETTER_OVERTRAVEL_BROKEN,
                description="Sim -> SMC606 M3 SetterOvertravel",
            )
        )
    if extra_rules:
        cfg = cfg.model_copy(update={"rules": list(cfg.rules) + extra_rules})
    return cfg


def _poke_sandbox_command(
    sandbox: PlcSandboxManager,
    axis_rules: Mapping[str, PlcBindingRule],
    axes: Mapping[str, float],
    *,
    spindle_on: bool,
    is_rapid: bool,
    arm_probe: bool,
) -> None:
    """Write commanded pose (`DR[0..5]`) and control mask (`DWS[0]`) into loopback SoftPLC RAM."""
    for ax_name, rule in axis_rules.items():
        val = float(axes.get(ax_name, 0.0))
        sandbox.write_value(rule.data_type, rule.address, val, bit_index=rule.bit_index)

    dws0 = SMC606RegisterMap.BIT_CYCLE_RUNNING
    if spindle_on:
        dws0 |= SMC606RegisterMap.BIT_SPINDLE_ON
    if is_rapid:
        dws0 |= SMC606RegisterMap.BIT_IS_RAPID
    if arm_probe:
        dws0 |= SMC606RegisterMap.BIT_PROBE_ARMED
    sandbox.write_value("HOLDING_UINT16", SMC606RegisterMap.DWS_CTRL_ADDR, dws0)


def run_smc606_closed_loop_sil(
    plan: Smc606MotionPlan,
    manifest: MachineManifest,
    *,
    tool_recipe: GrinderToolRecipe,
    wheel_recipe: Optional[GrinderWheelRecipe] = None,
    wheel_pockets: Optional[Mapping[str, GrinderWheelRecipe]] = None,
    targets: Optional[CertificationTargets] = None,
    host: str = "127.0.0.1",
    allow_live_hardware: bool = False,
    machine_dir: Optional[Union[str, Path]] = None,
    steps_per_probe_segment: int = 12,
    steps_per_cut_segment: int = 2,
    steps_per_rapid_segment: int = 2,
    initial_workpiece_solid: Optional[LinkSolid] = None,
) -> Smc606SilVerificationReport:
    """Execute `plan` over local `127.0.0.1` Modbus TCP SoftPLC into `SimSession.apply_plc_step`."""
    safe_host = _enforce_sil_loopback_only(host, allow_live_hardware)
    if plan.allow_live_hardware:
        raise PermissionError("Smc606MotionPlan must have allow_live_hardware=False")

    from machine_sim.server.app import DEFAULT_MACHINES_DIR, MachineAssetStore, SimSession

    resolved_m_dir = (
        Path(machine_dir).resolve()
        if machine_dir is not None
        else (DEFAULT_MACHINES_DIR / manifest.machine_id).resolve()
    )
    machines_parent = resolved_m_dir.parent if resolved_m_dir.is_dir() else DEFAULT_MACHINES_DIR

    store = MachineAssetStore(machines_parent)
    load_mid = manifest.machine_id
    if not store.has_machine(manifest.machine_id):
        store.register_manifest(manifest, persist=False, machine_dir_override=resolved_m_dir)
    elif store.get_bundle(manifest.machine_id).manifest.model_dump() != manifest.model_dump():
        load_mid = f"{manifest.machine_id}__sil_setup"
        store.register_manifest(
            manifest.model_copy(update={"machine_id": load_mid}),
            persist=False,
            machine_dir_override=resolved_m_dir,
        )

    session = SimSession(store)
    session._plc_headless_sil_mode = True  # type: ignore[attr-defined]
    session.load_machine(load_mid)

    wp_solid = (
        initial_workpiece_solid
        if initial_workpiece_solid is not None
        else build_workpiece_blank_solid(
            diameter_mm=tool_recipe.effective_diameter_mm,
            length_mm=tool_recipe.effective_length_mm,
            stickout_mm=tool_recipe.effective_stickout_mm,
        )
    )
    assert session.bundle is not None
    session.bundle.workpiece_solid = wp_solid

    pocket_wheel_assets: Dict[str, Tuple[Any, Any, Any]] = {}
    if wheel_pockets:
        for raw_pkt, w_rec in wheel_pockets.items():
            pkt_k = str(raw_pkt).strip().upper()
            if not pkt_k.startswith("T"):
                pkt_k = f"T{pkt_k}"
            w_def_k = wheel_recipe_to_tool_definition(w_rec)
            pocket_wheel_assets[pkt_k] = (
                w_def_k,
                build_tool_link_solid(w_def_k),
                tool_to_geometry_spec(w_def_k),
            )
    initial_wheel_rec = wheel_recipe or (
        wheel_pockets.get("T1") if wheel_pockets and "T1" in wheel_pockets else None
    )

    with session._session_lock:
        if initial_wheel_rec is not None:
            w_def = wheel_recipe_to_tool_definition(initial_wheel_rec)
            w_solid = build_tool_link_solid(w_def)
            w_geom = tool_to_geometry_spec(w_def)
            session._sync_tool_solid_unlocked(
                "grinding_wheel",
                w_solid,
                tool_id=w_def.tool_id,
                wheel_geom_override=w_geom,
            )
        active_manifest = session._active_manifest_unlocked()
        active_w_solid = session._solids["grinding_wheel"]
        active_w_geom = next(
            (lk.geometry for lk in active_manifest.links if lk.id == "grinding_wheel"),
            None,
        )
        sil_plugin = GrindingSubtractivePlugin(
            wheel_manifold=active_w_solid.manifold,
            wheel_spec=active_w_geom,
        )
        sil_plugin.initialize_workpiece(
            {
                "diameter_mm": tool_recipe.effective_diameter_mm,
                "length_mm": tool_recipe.effective_length_mm,
                "stickout_mm": (
                    float(wp_solid.local_bounds[1, 2])
                    if initial_workpiece_solid is not None
                    else tool_recipe.effective_stickout_mm
                ),
                "workpiece_solid": initial_workpiece_solid,
            }
        )
        session.plugin = sil_plugin
        assert session.collision is not None and session.sensors is not None
        session.collision.set_dynamic_solid(WORKPIECE_ID, wp_solid, mount_name="workpiece")
        session.sensors.set_dynamic_solid(WORKPIECE_ID, wp_solid, mount_name="workpiece")
        session._synced_stock_obj_id = None
        session._sync_cut_stock_to_engines_unlocked()

    plc_cfg = _build_sil_plc_mapping(manifest)
    axis_rules = {
        r.target_id: r for r in plc_cfg.rules if r.enabled and r.kind == "axis_position"
    }

    sandbox = PlcSandboxManager()
    sync_engine: Optional[PlcLiveSyncEngine] = None

    total_scans = 0
    expected_in20_count = sum(1 for s in plan.segments if s.phase == "probe_search_ltc0")
    ltc0_expected = expected_in20_count > 0
    ltc1_expected = any(s.phase == "probe_search_ltc1" for s in plan.segments)
    probe_expected = ltc0_expected or ltc1_expected
    in20_latch_count = 0
    ltc0_latched = False
    ltc1_latched = False
    probe_latched = False
    probe_released = not probe_expected
    saw_retract_after_latch = False
    active_station_waiting_release: Optional[str] = None
    ltc0_released = not ltc0_expected
    ltc1_released = not ltc1_expected
    probe_latched_axes: Dict[str, float] = {}
    probe_stopped_axes: Dict[str, float] = {}
    probe_overtravel_mm = 0.0
    probe_overtravel_ok = True
    critical_crash_count = 0
    group_stop_triggered = False
    max_lin_err_mm = 0.0
    max_rot_err_deg = 0.0
    cutting_frame_records: List[FrameRecord] = []

    home = home_axes_for_manifest(manifest)
    curr_actual_axes: Dict[str, float] = {
        ax: float(home.get(ax, 0.0)) for ax in manifest.axis_mapping
    }

    try:
        sb_info = sandbox.start(manifest=manifest, config=plc_cfg)
        sb_port = int(sb_info["port"])

        sync_engine = PlcLiveSyncEngine(
            config=plc_cfg,
            host=safe_host,
            port=sb_port,
            hz=100.0,
            allow_live_hardware=False,
            step_callback=session.apply_plc_step,
        )
        sync_engine.connect()

        # Sync initial home pose cleanly before executing segments
        _poke_sandbox_command(
            sandbox,
            axis_rules,
            curr_actual_axes,
            spindle_on=False,
            is_rapid=True,
            arm_probe=False,
        )
        sync_engine.sync_once()
        total_scans += 1

        active_sil_pocket: Optional[str] = "T1" if "T1" in pocket_wheel_assets else None
        unsafe_sil_tool_change = False

        for seg in plan.segments:
            if seg.arm_probe:
                # Ensure any prior cutting stroke (e.g. Step 2 Op 1 Face-Off) is flushed & synced to VirtualSensorEngine!
                session.flush_plc_sil_stroke()
            seg_pkt = str(seg.active_pocket).strip().upper() if seg.active_pocket else None
            if seg_pkt and seg_pkt in pocket_wheel_assets and seg_pkt != active_sil_pocket:
                if seg.spindle_on:
                    unsafe_sil_tool_change = True
                w_def_s, w_sol_s, w_geo_s = pocket_wheel_assets[seg_pkt]
                with session._session_lock:
                    if session._flush_plc_sil_stroke_unlocked():
                        session._sync_cut_stock_to_engines_unlocked()
                    session._sync_tool_solid_unlocked(
                        "grinding_wheel",
                        w_sol_s,
                        tool_id=w_def_s.tool_id,
                        wheel_geom_override=w_geo_s,
                    )
                    if isinstance(session.plugin, GrindingSubtractivePlugin):
                        session.plugin.set_wheel_manifold(w_sol_s.manifold, wheel_spec=w_geo_s)
                active_sil_pocket = seg_pkt

            is_multiwheel_plan = len(pocket_wheel_assets) >= 2
            if seg.phase in ("probe_search_ltc0", "probe_search_ltc1"):
                n_sub = max(4, int(steps_per_probe_segment))
            elif seg.is_rapid:
                n_sub = (
                    1
                    if (seg.motion_domain == "stationary" or is_multiwheel_plan)
                    else max(1, int(steps_per_rapid_segment))
                )
            else:
                is_pre_segmented_helix = (
                    seg.motion_domain == "xyz_c_helical"
                    and "B" not in manifest.axis_mapping
                    and float(seg.rotary_span_deg) <= 2.2
                )
                rot_step_deg = (
                    15.0
                    if seg.phase == "faceoff_pass"
                    else (2.5 if is_multiwheel_plan else 2.0)
                )
                base_cut_sub = (
                    1
                    if (is_multiwheel_plan or is_pre_segmented_helix)
                    else int(steps_per_cut_segment)
                )
                n_sub = max(
                    1,
                    base_cut_sub,
                    int(math.ceil(float(seg.rotary_span_deg) / rot_step_deg)),
                )

            seg_origin = dict(curr_actual_axes)
            seg_target = {
                ax: float(seg.target_axes.get(ax, seg_origin.get(ax, 0.0)))
                for ax in manifest.axis_mapping
            }

            for step_i in range(1, n_sub + 1):
                frac = float(step_i) / float(n_sub)
                cmd_axes = {
                    ax: seg_origin[ax] + frac * (seg_target[ax] - seg_origin[ax])
                    for ax in manifest.axis_mapping
                }
                _poke_sandbox_command(
                    sandbox,
                    axis_rules,
                    cmd_axes,
                    spindle_on=seg.spindle_on,
                    is_rapid=seg.is_rapid,
                    arm_probe=seg.arm_probe,
                )
                sync_res = sync_engine.sync_once()
                total_scans += 1
                curr_actual_axes = dict(cmd_axes)

                decoded_axes = sync_res["axes"]
                for ax, target_val in cmd_axes.items():
                    actual_val = float(decoded_axes.get(ax, session.axes.get(ax, 0.0)))
                    err = abs(actual_val - target_val)
                    if ax in _LINEAR_AXES:
                        max_lin_err_mm = max(max_lin_err_mm, err)
                    else:
                        max_rot_err_deg = max(max_rot_err_deg, err)

                coils_now = (
                    sandbox._plc.get_feedback_coils()
                    if sandbox._plc is not None
                    else {
                        "IN20_Probe": bool(sync_res["feedback"].get("IN20_Probe", False)),
                        "group_stop_interlock": bool(
                            sync_res["feedback"].get("GroupStopInterlock", False)
                        ),
                        "critical_crash": bool(sync_res["feedback"].get("CriticalCrash", False)),
                        "setter_overtravel_broken": bool(
                            sync_res["feedback"].get("SetterOvertravel", False)
                        ),
                    }
                )

                if coils_now["critical_crash"]:
                    critical_crash_count += 1
                if coils_now["group_stop_interlock"]:
                    group_stop_triggered = True

                if seg.spindle_on and (not seg.is_rapid):
                    cutting_frame_records.append(
                        FrameRecord(
                            frame_index=total_scans,
                            segment_index=seg.segment_index,
                            label=seg.phase,
                            axes=dict(session.axes),
                            spindle_on=True,
                            is_rapid=False,
                            arm_probe=False,
                        )
                    )

                if seg.phase in ("probe_search_ltc0", "probe_search_ltc1") and coils_now["IN20_Probe"]:
                    ev = session._plc_last_latch
                    expected_plc_in = "IN20" if seg.phase == "probe_search_ltc0" else "IN21"
                    if ev is not None and str(ev.plc_input).strip().upper() == expected_plc_in:
                        probe_latched = True
                        probe_released = False
                        if seg.phase == "probe_search_ltc0":
                            in20_latch_count += 1
                            ltc0_latched = in20_latch_count >= expected_in20_count
                            ltc0_released = False
                            active_station_waiting_release = "ltc0"
                        else:
                            ltc1_latched = True
                            ltc1_released = False
                            active_station_waiting_release = "ltc1"
                        probe_stopped_axes = {k: round(float(v), 6) for k, v in cmd_axes.items()}
                        probe_latched_axes = {
                            k: round(float(v), 6) for k, v in ev.latched_axes.items()
                        }
                        curr_actual_axes = {
                            ax: float(ev.latched_axes.get(ax, cmd_axes.get(ax, 0.0)))
                            for ax in manifest.axis_mapping
                        }
                        rot_ot_mm = 0.0
                        if seg.phase == "probe_search_ltc1":
                            dc_ot = abs(
                                float(cmd_axes.get("C", 0.0))
                                - float(ev.latched_axes.get("C", 0.0))
                            )
                            rot_ot_mm = (
                                0.5
                                * float(tool_recipe.effective_diameter_mm)
                                * math.radians(dc_ot)
                            )
                        probe_overtravel_mm = max(
                            probe_overtravel_mm,
                            round(max(float(ev.overtravel_mm), rot_ot_mm), 6),
                        )
                        probe_overtravel_ok = (
                            probe_overtravel_ok
                            and (not ev.overtravel_exceeded)
                            and (rot_ot_mm <= 1.5 + 1e-9)
                            and (not coils_now["setter_overtravel_broken"])
                        )
                        # Single-shot DSTP Input-Stop: halt remaining probe forward steps immediately!
                        break

                if probe_latched and seg.phase == "probe_retract":
                    saw_retract_after_latch = True
                    target_plc_in = "IN20" if active_station_waiting_release == "ltc0" else "IN21"
                    phys_separated = True
                    if session.sensors is not None and session.solver is not None:
                        kin_ret = session.solver.solve(session.axes, enforce_limits=False)
                        for s_chk in active_manifest.virtual_sensors:
                            if s_chk.plc_input.strip().upper() == target_plc_in:
                                if session.sensors._detect_contact(s_chk, kin_ret, {}) is not None:
                                    phys_separated = False
                    if (not coils_now["IN20_Probe"]) and phys_separated:
                        if active_station_waiting_release == "ltc0":
                            ltc0_released = True
                            active_station_waiting_release = None
                        elif active_station_waiting_release == "ltc1":
                            ltc1_released = True
                            active_station_waiting_release = None
                        probe_released = ltc0_released and ltc1_released
        session.flush_plc_sil_stroke()
    finally:
        if sync_engine is not None:
            sync_engine.stop()
        sandbox.stop()
        store.cleanup_ephemeral_dirs()

    if probe_expected and saw_retract_after_latch and (not probe_released):
        probe_released = False

    # Inspect post-SIL 3D stock watertightness & multi-flute 2D metrology
    assert isinstance(session.plugin, GrindingSubtractivePlugin)
    post_plugin = session.plugin
    stl_bytes = b""
    is_watertight = False
    if (not post_plugin.stock_manifold.is_empty()) and post_plugin.remaining_volume_mm3 > 1e-6:
        stl_bytes = post_plugin.export_stl_bytes()
        if len(stl_bytes) > 84:
            tm = trimesh.load_mesh(trimesh.util.wrap_as_stream(stl_bytes), file_type="stl")
            is_watertight = bool(tm.is_watertight)

    resolved_targets = (
        targets if targets is not None else CertificationTargets.from_tool_recipe(tool_recipe)
    )
    solver = KinematicTreeSolver(manifest)
    c_cmd_list = (
        list(resolved_targets.endface_flute_c_deg)
        if resolved_targets.endface_flute_c_deg
        else (plan.unwrapped_flute_c_deg or tool_recipe.commanded_flute_c_angles_deg)
    )
    c_joint_sign = 1.0
    if "C" in manifest.axis_mapping:
        try:
            c_joint_sign = float(manifest.get_joint(manifest.axis_mapping["C"]).sign)
        except KeyError:
            c_joint_sign = 1.0

    phi_wh_ref = _infer_workhead_reference_azimuth_deg(
        cutting_frame_records,
        solver,
        manifest,
        c_cmd_list[0] if c_cmd_list else 0.0,
    )
    slice_r = (
        float(resolved_targets.slice_radius_mm)
        if resolved_targets.slice_radius_mm is not None
        else round(0.375 * float(tool_recipe.effective_diameter_mm), 5)
    )

    flute_results: List[FluteCertificationResult] = []
    if resolved_targets.check_endface_metrology:
        ef_u_max = (
            float(resolved_targets.endface_u_max_mm)
            if resolved_targets.endface_u_max_mm is not None
            else (
                round(2.15 * float(resolved_targets.target_land_width_mm), 4)
                if resolved_targets.check_radial_metrology
                else None
            )
        )
        for idx_f, c_cmd in enumerate(c_cmd_list, start=1):
            phi_deg = round((phi_wh_ref - c_joint_sign * float(c_cmd)) % 360.0, 5)
            ef_q: Dict[str, Any] = {
                "radius_mm": slice_r,
                "flute_angle_deg": phi_deg,
                "min_land_width_mm": resolved_targets.min_land_width_mm,
                "max_apex_drop_mm": resolved_targets.max_apex_drop_mm,
                "trailing_sign": int(resolved_targets.trailing_relief_sign),
            }
            if ef_u_max is not None:
                ef_q["u_max"] = ef_u_max
            if resolved_targets.reference_tip_z_mm is not None:
                ef_q["reference_tip_z_mm"] = float(resolved_targets.reference_tip_z_mm)
            met = post_plugin.inspect_result(ef_q)
            m_prim = met.get("primary_clearance_deg")
            m_sec = met.get("secondary_clearance_deg")
            m_land = float(met.get("land_width_mm", 0.0))
            undercut = bool(met.get("undercut_detected", False))
            u_reasons = [str(r) for r in met.get("undercut_reasons", [])]

            prim_err = (
                round(float(m_prim) - float(resolved_targets.target_primary_clearance_deg), 4)
                if m_prim is not None
                else None
            )
            prim_ok = (
                prim_err is not None and abs(prim_err) <= float(resolved_targets.primary_tol_deg)
            )

            if resolved_targets.target_secondary_clearance_deg is None:
                sec_err = None
                sec_ok = True
                land_err = round(m_land - float(resolved_targets.target_land_width_mm), 5)
                land_ok = m_land >= max(
                    float(resolved_targets.min_land_width_mm),
                    float(resolved_targets.target_land_width_mm)
                    - float(resolved_targets.land_tol_mm),
                )
            else:
                sec_err = (
                    round(float(m_sec) - float(resolved_targets.target_secondary_clearance_deg), 4)
                    if m_sec is not None
                    else None
                )
                sec_ok = (
                    sec_err is not None
                    and abs(sec_err) <= float(resolved_targets.secondary_tol_deg)
                )
                land_err = round(m_land - float(resolved_targets.target_land_width_mm), 5)
                land_ok = abs(land_err) <= float(resolved_targets.land_tol_mm)

            fl_pass = bool(prim_ok and sec_ok and land_ok and (not undercut))
            flute_results.append(
                FluteCertificationResult(
                    flute_index=idx_f,
                    commanded_c_deg=round(float(c_cmd), 5),
                    slice_azimuth_deg=phi_deg,
                    measured_primary_deg=round(float(m_prim), 4) if m_prim is not None else None,
                    primary_error_deg=prim_err,
                    primary_pass=prim_ok,
                    measured_secondary_deg=round(float(m_sec), 4) if m_sec is not None else None,
                    secondary_error_deg=sec_err,
                    secondary_pass=sec_ok,
                    measured_land_width_mm=round(m_land, 5),
                    land_error_mm=land_err,
                    land_pass=land_ok,
                    undercut_detected=undercut,
                    undercut_reasons=u_reasons,
                    facets=list(met.get("facets", [])),
                    profile_2d=list(met.get("profile_2d", [])),
                    slice_plane=dict(met.get("slice_plane", {})),
                    flute_pass=fl_pass,
                )
            )

    radial_slice_results: List[RadialSliceCertificationSummary] = []
    if resolved_targets.check_radial_metrology or resolved_targets.check_flute_gullet_metrology:
        radial_slice_results = evaluate_radial_slices_for_plugin(
            post_plugin,
            manifest,
            tool_recipe,
            resolved_targets,
        )

    measured_core_taper_deg: Optional[float] = None
    core_taper_error_deg: Optional[float] = None
    core_taper_pass = True
    if len(radial_slice_results) >= 2:
        sl_sorted = sorted(radial_slice_results, key=lambda s: s.z_slice_mm)
        dz_taper = float(sl_sorted[-1].z_slice_mm) - float(sl_sorted[0].z_slice_mm)
        if dz_taper > 1e-4:
            dr_core = 0.5 * (
                float(sl_sorted[0].measured_core_diameter_mm)
                - float(sl_sorted[-1].measured_core_diameter_mm)
            )
            measured_core_taper_deg = round(math.degrees(math.atan2(dr_core, dz_taper)), 4)
            if resolved_targets.target_core_taper_deg is not None:
                core_taper_error_deg = round(
                    measured_core_taper_deg - float(resolved_targets.target_core_taper_deg), 4
                )
                eff_taper_tol_deg = max(
                    float(resolved_targets.core_taper_tol_deg),
                    math.degrees(math.atan2(0.035, dz_taper)),
                )
                core_taper_pass = abs(core_taper_error_deg) <= eff_taper_tol_deg

    ball_nose_results: List[BallNoseFluteCertificationResult] = []
    if resolved_targets.check_ball_nose_metrology:
        ball_nose_results = evaluate_ball_nose_for_plugin(
            post_plugin,
            manifest,
            tool_recipe,
            resolved_targets,
        )

    final_axes = {k: round(float(v), 5) for k, v in session.axes.items()}
    returned_to_home = all(
        abs(float(final_axes.get(ax, 0.0)) - float(home.get(ax, 0.0))) <= 1e-2
        for ax in ("X", "Y", "Z")
        if ax in manifest.axis_mapping
    )
    all_flutes_ok = (
        (
            len(flute_results) == tool_recipe.num_flutes
            and all(f.flute_pass for f in flute_results)
        )
        if resolved_targets.check_endface_metrology
        else True
    )
    all_radial_ok = (
        (
            len(radial_slice_results) > 0
            and all(rs.slice_pass for rs in radial_slice_results)
            and bool(core_taper_pass)
        )
        if (resolved_targets.check_radial_metrology or resolved_targets.check_flute_gullet_metrology)
        else True
    )
    all_ball_ok = (
        (
            len(ball_nose_results) == tool_recipe.num_flutes
            and all(bf.flute_pass for bf in ball_nose_results)
        )
        if resolved_targets.check_ball_nose_metrology
        else True
    )

    failure_reasons: List[str] = []
    if unsafe_sil_tool_change:
        failure_reasons.append("SIL multi-wheel swap executed while spindle_on=True.")
    if ltc0_expected and (not ltc0_latched):
        failure_reasons.append("IN20 setter probe failed to latch during probe_search_ltc0.")
    if ltc1_expected and (not ltc1_latched):
        failure_reasons.append("IN21 rotary setter probe failed to latch during probe_search_ltc1.")
    if probe_expected and (not (ltc0_released and ltc1_released)):
        failure_reasons.append("Setter probe coil failed to release after probe_retract.")
    if not probe_overtravel_ok:
        failure_reasons.append(f"Setter probe overtravel exceeded ({probe_overtravel_mm:.4f} mm).")
    if critical_crash_count > 0 or group_stop_triggered:
        failure_reasons.append(
            f"SIL collision/interlock fault (critical_crashes={critical_crash_count}, group_stop={group_stop_triggered})."
        )
    if max_lin_err_mm > 1e-3 or max_rot_err_deg > 1e-3:
        failure_reasons.append(
            f"Kinematic tracking error exceeded 1e-3 (lin={max_lin_err_mm:.6f} mm, rot={max_rot_err_deg:.6f} deg)."
        )
    if not is_watertight or post_plugin.removed_volume_mm3 <= 1e-3:
        failure_reasons.append("Post-SIL 3D stock is empty or non-watertight.")
    if not returned_to_home:
        failure_reasons.append(f"Cycle did not return linear axes to home: {final_axes}")
    if not all_flutes_ok:
        failure_reasons.append("One or more flutes failed post-SIL 2D slice metrology.")
    if not all_radial_ok:
        failure_reasons.append(
            "One or more axial heights failed post-SIL transverse radial 2D slice metrology."
        )
    if not core_taper_pass:
        failure_reasons.append(
            f"Post-SIL axial core taper {measured_core_taper_deg}° out of tolerance "
            f"(target {resolved_targets.target_core_taper_deg}±{resolved_targets.core_taper_tol_deg}°)."
        )
    if not all_ball_ok:
        failure_reasons.append(
            "One or more flutes failed post-SIL meridional/normal-plane ball-nose metrology."
        )

    sil_pass = len(failure_reasons) == 0
    return Smc606SilVerificationReport(
        sil_pass=sil_pass,
        allow_live_hardware=False,
        host="127.0.0.1",
        machine_id=manifest.machine_id,
        controller_family=plan.controller_family,
        program_name=plan.program_name,
        total_segments_executed=len(plan.segments),
        total_plc_scans=total_scans,
        probe_in20_latched=(ltc0_latched if ltc0_expected else probe_latched),
        probe_in21_latched=ltc1_latched,
        probe_input_released_after_retract=(ltc0_released and ltc1_released),
        probe_latched_axes=probe_latched_axes,
        probe_stopped_axes=probe_stopped_axes,
        probe_overtravel_mm=probe_overtravel_mm,
        probe_overtravel_ok=probe_overtravel_ok,
        critical_crash_count=critical_crash_count,
        group_stop_interlock_triggered=group_stop_triggered,
        max_kinematic_tracking_error_mm=round(max_lin_err_mm, 7),
        max_rotary_tracking_error_deg=round(max_rot_err_deg, 7),
        removed_volume_mm3=round(post_plugin.removed_volume_mm3, 5),
        remaining_volume_mm3=round(post_plugin.remaining_volume_mm3, 5),
        is_watertight_stock=is_watertight,
        returned_to_home=returned_to_home,
        all_flutes_pass=all_flutes_ok,
        flute_results=flute_results,
        all_radial_slices_pass=all_radial_ok,
        radial_slice_results=radial_slice_results,
        measured_core_taper_deg=measured_core_taper_deg,
        core_taper_error_deg=core_taper_error_deg,
        core_taper_pass=core_taper_pass,
        all_ball_flutes_pass=all_ball_ok,
        ball_nose_results=ball_nose_results,
        final_axes=final_axes,
        failure_reasons=failure_reasons,
    )
