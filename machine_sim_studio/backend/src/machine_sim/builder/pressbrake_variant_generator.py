"""Multi-Variant Pressbrake Manifest Generator (3/5/7/8/12-Axis `E01..E28`, M4-U3 §3.3).

Generates validated `MachineManifest v1.1` packages from `MachineDriveConfigDto` and
`MachineCalibrationLimitsDto` with ZERO edits to `machine_sim.core`:
- `3axis` (`SingleScrewY`): `Y1, X, R` using prismatic `J_RAM_Y1` (no `dual_gantry_coupled`).
- `5axis` (`DualScrewY1Y2`): `Y1, Y2, X, R, CROWN`.
- `7axis` (`DualScrewY1Y2`): `Y1, Y2, X, R, Z1, Z2, CROWN` (canonical M5 topology).
- `8axis` (`DualScrewY1Y2`): `Y1, Y2, X, X2, R, Z1, Z2, CROWN` — TWO independent `prismatic`
  branches for `X`/`X2` (NEVER `dual_gantry_coupled`, preserving `y1_y2_skew_mm`!).
- `12axis` (`DualScrewY1Y2`): `Y1, Y2, X, R, Z1, Z2, CROWN, X2, R2, SF1, SF2` (+ `E27_sf1_arm`,
  `E28_sf2_arm` revolute `axis=[0,0,1], sign=-1, limits=[0,75]` raising `-X` front arm toward `+Y`).
- Preserves CRIT-03 (`E10_L/R_bellows` `origin_xyz.y = -110.0`), `mounts.workpiece = [0, 0, L/2]`,
  `E05/E11` `LINEAR_SCALE_ENABLED`, `E12` `AOPD_ENABLED`, `drivetrain_ratio`, and zero home crashes.
"""

from __future__ import annotations

from typing import Any, Dict, List, Literal, Optional, Sequence, Tuple

from machine_sim.builder.cad_importer import validate_safe_id
from machine_sim.core.manifest_schema import MachineManifest
from machine_sim.drivers.pressbrake_telemetry import (
    MachineCalibrationLimitsDto,
    MachineDriveAxisDto,
    MachineDriveConfigDto,
    YFeedbackModeDto,
)

PressbrakePresetName = Literal["3axis", "5axis", "7axis", "8axis", "12axis"]

_PRESET_SPECS: Dict[str, Tuple[str, float, Tuple[str, ...]]] = {
    "3axis": ("SingleScrewY", 1250.0, ("Y1", "X", "R")),
    "5axis": ("DualScrewY1Y2", 2000.0, ("Y1", "Y2", "X", "R", "CROWN")),
    "7axis": ("DualScrewY1Y2", 2500.0, ("Y1", "Y2", "X", "R", "Z1", "Z2", "CROWN")),
    "8axis": ("DualScrewY1Y2", 3200.0, ("Y1", "Y2", "X", "X2", "R", "Z1", "Z2", "CROWN")),
    "12axis": (
        "DualScrewY1Y2",
        4000.0,
        ("Y1", "Y2", "X", "R", "Z1", "Z2", "CROWN", "X2", "R2", "SF1", "SF2"),
    ),
}


def validate_pressbrake_drive_and_calibration(
    drive: MachineDriveConfigDto,
    calib: MachineCalibrationLimitsDto,
) -> None:
    """Enforce core physical & topology invariants from `MachineSettingsValidator.cs:37-65`."""
    bed_len = float(drive.bendingLengthMm)
    if bed_len < 300.0 or bed_len > 6000.0:
        raise ValueError(
            f"INVALID_BENDING_LENGTH: bendingLengthMm={bed_len} must be within [300.0, 6000.0]"
        )

    stroke = float(drive.maxStrokeMm)
    daylight = float(drive.maxDaylightMm)
    if stroke < 50.0 or stroke > 1000.0 or daylight < 50.0 or daylight > 1000.0 or stroke >= daylight:
        raise ValueError(
            f"INVALID_STROKE_DAYLIGHT: maxStrokeMm={stroke}, maxDaylightMm={daylight} "
            "(require both in [50, 1000] and maxStrokeMm < maxDaylightMm)"
        )

    dual = drive.ramTopology == "DualScrewY1Y2"
    if drive.axes:
        by_id = {ax.axisId: ax for ax in drive.axes}
        y1_en = bool(by_id["Y1"].enabled) if "Y1" in by_id else False
        y2_en = bool(by_id["Y2"].enabled) if "Y2" in by_id else False
        if not y1_en or (dual and not y2_en) or ((not dual) and y2_en):
            raise ValueError(
                f"INVALID_TOPOLOGY_AXIS_STATE: ramTopology={drive.ramTopology} incompatible with "
                f"Y1.enabled={y1_en}, Y2.enabled={y2_en}"
            )

    if dual:
        screw_d = float(drive.screwCenterDistanceMm)
        if screw_d < 300.0 or screw_d > 6500.0:
            raise ValueError(
                f"INVALID_SCREW_CENTER_DISTANCE: screwCenterDistanceMm={screw_d} outside [300.0, 6500.0]"
            )
        if drive.yFeedbackMode == "WithLinearScale":
            scale_d = float(drive.scaleCenterDistanceMm)
            if scale_d < 300.0 or scale_d > 6500.0:
                raise ValueError(
                    f"INVALID_SCALE_CENTER_DISTANCE: scaleCenterDistanceMm={scale_d} outside [300.0, 6500.0]"
                )

    jerk = float(calib.sCurveJerkMs)
    if jerk < 10.0 or jerk > 500.0:
        raise ValueError(f"INVALID_SCURVE_JERK: sCurveJerkMs={jerk} outside [10.0, 500.0]")

    skew_warn = float(calib.dynamicSkewWarningMm)
    skew_trip = float(calib.criticalSkewTripMm)
    if skew_warn < 0.05 or skew_warn > 2.00 or skew_trip < 0.20 or skew_trip > 5.00 or skew_trip <= skew_warn:
        raise ValueError(
            f"INVALID_SKEW_THRESHOLDS: dynamicSkewWarningMm={skew_warn}, criticalSkewTripMm={skew_trip}"
        )

    work_v = float(calib.maxWorkingSpeedMmS)
    if work_v <= 0.0:
        raise ValueError(f"INVALID_SPEED_LIMITS: maxWorkingSpeedMmS={work_v} must be > 0")
    if (not drive.aopdLaserGuardInstalled) and work_v > 10.0:
        raise ValueError(
            f"ISO12622_WORKING_SPEED_EXCEEDS_10MMS_WITHOUT_AOPD: maxWorkingSpeedMmS={work_v}"
        )
    if drive.aopdLaserGuardInstalled and work_v > 25.0:
        raise ValueError(
            f"MAX_WORKING_SPEED_EXCEEDS_25MMS: maxWorkingSpeedMmS={work_v}"
        )


def build_preset_drive_config(
    preset: PressbrakePresetName,
    *,
    bending_length_mm: Optional[float] = None,
    y_feedback_mode: YFeedbackModeDto = "WithLinearScale",
    aopd_laser_guard_installed: bool = True,
) -> MachineDriveConfigDto:
    """Build a canonical `MachineDriveConfigDto` for `3axis | 5axis | 7axis | 8axis | 12axis`."""
    key = str(preset).lower().strip()
    if key not in _PRESET_SPECS:
        raise ValueError(f"Unknown pressbrake preset '{preset}' (expected {sorted(_PRESET_SPECS)})")
    ram_topology, default_len, axis_ids = _PRESET_SPECS[key]
    bed_len = float(bending_length_mm) if bending_length_mm is not None else default_len
    if bed_len < 300.0 or bed_len > 6000.0:
        raise ValueError(
            f"INVALID_BENDING_LENGTH: bending_length_mm={bed_len} must be within [300.0, 6000.0]"
        )
    screw_span = max(300.0, bed_len - 350.0)
    scale_span = max(300.0, screw_span - 100.0)

    axes_dtos = [
        MachineDriveAxisDto(
            axisId=ax,
            enabled=True,
            channel=f"CH{idx}",
            motorPulsesPerRev=10000,
            gearboxNum=5.0 if ax in ("Y1", "Y2") else 1.0,
            gearboxDenom=1.0,
            pulleyTeethMotor=24.0,
            pulleyTeethScrew=48.0 if ax in ("Y1", "Y2") else 24.0,
            screwLeadUm=16000.0 if ax in ("Y1", "Y2") else 10000.0,
            invertPulseDir=False,
        )
        for idx, ax in enumerate(axis_ids)
    ]

    return MachineDriveConfigDto(
        ramTopology=ram_topology,  # type: ignore[arg-type]
        bendingLengthMm=bed_len,
        screwCenterDistanceMm=screw_span,
        scaleCenterDistanceMm=scale_span,
        yFeedbackMode=y_feedback_mode,
        aopdLaserGuardInstalled=aopd_laser_guard_installed,
        axes=axes_dtos,
    )


def _axis_ratio_params(drive: MachineDriveConfigDto, axis_id: str) -> Dict[str, Any]:
    for ax in drive.axes:
        if ax.axisId == axis_id:
            return {
                "gearbox_num": float(ax.gearboxNum),
                "gearbox_denom": float(ax.gearboxDenom),
                "pulley_teeth_motor": float(ax.pulleyTeethMotor),
                "pulley_teeth_screw": float(ax.pulleyTeethScrew),
                "screw_lead_mm": float(ax.screwLeadUm) / 1000.0,
                "invert_dir": bool(ax.invertPulseDir),
            }
    return {
        "gearbox_num": 5.0,
        "gearbox_denom": 1.0,
        "pulley_teeth_motor": 24.0,
        "pulley_teeth_screw": 48.0,
        "screw_lead_mm": 16.0,
        "invert_dir": False,
    }


def generate_pressbrake_variant_manifest(
    drive: MachineDriveConfigDto,
    *,
    calibration: Optional[MachineCalibrationLimitsDto] = None,
    throat_depth_mm: float = 350.0,
    machine_id: Optional[str] = None,
    display_name: Optional[str] = None,
) -> MachineManifest:
    """Generate a complete, validated, collision-free `MachineManifest v1.1` for any pressbrake variant."""
    calib = calibration or MachineCalibrationLimitsDto()
    validate_pressbrake_drive_and_calibration(drive, calib)
    enabled_axes = {ax.axisId for ax in drive.axes if ax.enabled}
    if not enabled_axes:
        if drive.ramTopology == "SingleScrewY":
            enabled_axes = {"Y1", "X", "R"}
        else:
            enabled_axes = {"Y1", "Y2", "X", "R", "Z1", "Z2", "CROWN"}

    is_single_y = drive.ramTopology == "SingleScrewY" or ("Y2" not in enabled_axes)
    has_crown = "CROWN" in enabled_axes
    has_z1_z2 = ("Z1" in enabled_axes) or ("Z2" in enabled_axes)
    has_x2 = "X2" in enabled_axes
    has_r2 = "R2" in enabled_axes
    has_sf1 = "SF1" in enabled_axes
    has_sf2 = "SF2" in enabled_axes

    bed_len = float(drive.bendingLengthMm)
    half_l = bed_len / 2.0
    screw_span = float(drive.screwCenterDistanceMm)
    # Keep visual drivetrain stations clear of each other (> 150 mm apart) & inside top bridge
    half_screw = max(85.0, min(half_l - 20.0 if half_l >= 105.0 else half_l, screw_span / 2.0))
    scale_span = float(drive.scaleCenterDistanceMm)
    half_scale = max(45.0, min(half_l - 30.0 if half_l >= 75.0 else half_l * 0.6, scale_span / 2.0))
    throat = max(200.0, float(throat_depth_mm))

    n_axes = len(enabled_axes)
    resolved_id = validate_safe_id(
        machine_id or f"electric_servo_pressbrake_{n_axes}axis",
        "machine_id",
    )
    resolved_name = (
        display_name.strip()
        if display_name and display_name.strip()
        else f"{n_axes}-Axis Electric Servo Pressbrake ({int(round(bed_len))} mm, {drive.ramTopology})"
    )

    # C-Frame side plate profile parameterized by throat_depth_mm
    back_x = max(990.0, throat + 640.0)
    c_frame_profile = [
        [-160.0, -898.0],
        [back_x, -898.0],
        [back_x, 1550.0],
        [-160.0, 1550.0],
        [-160.0, 350.0],
        [throat - 60.0, 350.0],
        [throat - 20.0, 330.0],
        [throat, 290.0],
        [throat, -40.0],
        [throat - 20.0, -80.0],
        [throat - 60.0, -100.0],
        [-160.0, -100.0],
    ]

    links: List[Dict[str, Any]] = []
    joints: List[Dict[str, Any]] = []
    axis_mapping: Dict[str, str] = {}
    scene_map: Dict[str, List[str]] = {
        "E01": ["E01_side_frame_L", "E01_side_frame_R"],
        "E02": ["E02_base_frame_root", "E02_lower_bed"],
        "E03": ["E03_top_drive_bridge"],
        "E04": ["E04_vertical_rails_L", "E04_vertical_rails_R"],
        "E05": ["E05_linear_scale_L", "E05_linear_scale_R"],
        "E06": [],
        "E07": [],
        "E08": [],
        "E09": ["E09_ram_left_carriage", "E09_upper_ram"],
        "E10": [],
        "E11": ["E11_scale_reader_L", "E11_scale_reader_R"],
        "E12": ["E12_aopd_laser_guard"],
        "E13": ["E13_punch_clamps"],
        "E14": ["E14_upper_punch"],
        "E15": ["E15_crowning_table"],
        "E16": ["E16_lower_vdie"],
        "E17": ["E17_bg_fixed_frame"],
        "E18": [],
        "E19": [],
        "E20": ["E20_bg_z1_finger"],
        "E21": ["E21_bg_z2_finger"],
        "E22": ["E22_sheet_metal", "WORKPIECE_STOCK"],
        "E23": ["E23_front_support_arms"],
        "E24": ["E24_top_hood"],
        "E25": ["E25_side_guards"],
        "E26": ["E26_hmi_pendant_pedal"],
    }

    # --- GRP_01: Static Frame (E01..E05, E23..E26) ---
    links.extend(
        [
            {
                "id": "E02_base_frame_root",
                "element_code": "E02",
                "scene_group": "GRP_01_STATIC_FRAME",
                "geometry": {
                    "type": "extruded_profile",
                    "profile_xy": [[-220.0, -940.0], [720.0, -940.0], [720.0, -900.0], [-220.0, -900.0]],
                    "extrude_depth": 300.0,
                    "color_hex": "#262B30",
                },
                "visibility_group": "SHELL_FRAME",
                "default_visibility": "SOLID",
            },
            {
                "id": "E02_lower_bed",
                "element_code": "E02",
                "scene_group": "GRP_01_STATIC_FRAME",
                "geometry": {"type": "box", "size": [110.0, 746.0, bed_len], "color_hex": "#262B30"},
                "visibility_group": "SHELL_FRAME",
                "default_visibility": "SOLID",
            },
            {
                "id": "E01_side_frame_L",
                "element_code": "E01",
                "scene_group": "GRP_01_STATIC_FRAME",
                "geometry": {
                    "type": "extruded_profile",
                    "profile_xy": c_frame_profile,
                    "extrude_depth": 65.0,
                    "color_hex": "#2C3238",
                },
                "visibility_group": "SHELL_FRAME",
                "default_visibility": "SOLID",
            },
            {
                "id": "E01_side_frame_R",
                "element_code": "E01",
                "scene_group": "GRP_01_STATIC_FRAME",
                "geometry": {
                    "type": "extruded_profile",
                    "profile_xy": c_frame_profile,
                    "extrude_depth": 65.0,
                    "color_hex": "#2C3238",
                },
                "visibility_group": "SHELL_FRAME",
                "default_visibility": "SOLID",
            },
            {
                "id": "E03_top_drive_bridge",
                "element_code": "E03",
                "scene_group": "GRP_01_STATIC_FRAME",
                "geometry": {"type": "box", "size": [480.0, 220.0, bed_len + 140.0], "color_hex": "#DCE2E8"},
                "visibility_group": "SHELL_FRAME",
                "default_visibility": "SOLID",
            },
            {
                "id": "E04_vertical_rails_L",
                "element_code": "E04",
                "scene_group": "GRP_01_STATIC_FRAME",
                "geometry": {"type": "box", "size": [40.0, 1070.0, 45.0], "color_hex": "#C2C9D1"},
                "visibility_group": "SHELL_FRAME",
                "default_visibility": "SOLID",
            },
            {
                "id": "E04_vertical_rails_R",
                "element_code": "E04",
                "scene_group": "GRP_01_STATIC_FRAME",
                "geometry": {"type": "box", "size": [40.0, 1070.0, 45.0], "color_hex": "#C2C9D1"},
                "visibility_group": "SHELL_FRAME",
                "default_visibility": "SOLID",
            },
            {
                "id": "E05_linear_scale_L",
                "element_code": "E05",
                "scene_group": "GRP_01_STATIC_FRAME",
                "geometry": {"type": "box", "size": [26.0, 1050.0, 30.0], "color_hex": "#CBD2D9"},
                "visibility_group": "SENSOR",
                "default_visibility": "SOLID",
                "feature_flag": "LINEAR_SCALE_ENABLED",
            },
            {
                "id": "E05_linear_scale_R",
                "element_code": "E05",
                "scene_group": "GRP_01_STATIC_FRAME",
                "geometry": {"type": "box", "size": [26.0, 1050.0, 30.0], "color_hex": "#CBD2D9"},
                "visibility_group": "SENSOR",
                "default_visibility": "SOLID",
                "feature_flag": "LINEAR_SCALE_ENABLED",
            },
            {
                "id": "E23_front_support_arms",
                "element_code": "E23",
                "scene_group": "GRP_01_STATIC_FRAME",
                "geometry": {
                    "type": "box",
                    "size": [360.0, 40.0, min(600.0, 0.35 * bed_len) if (has_sf1 or has_sf2) else max(120.0, 0.72 * bed_len)],
                    "color_hex": "#CBD5E1",
                },
                "visibility_group": "TOOLING",
                "default_visibility": "SOLID",
            },
            {
                "id": "E24_top_hood",
                "element_code": "E24",
                "scene_group": "GRP_01_STATIC_FRAME",
                "geometry": {
                    "type": "extruded_profile",
                    "profile_xy": [
                        [-160.0, 1545.0],
                        [-146.0, 1545.0],
                        [-146.0, 2046.0],
                        [366.0, 2046.0],
                        [366.0, 1545.0],
                        [380.0, 1545.0],
                        [380.0, 2060.0],
                        [-160.0, 2060.0],
                    ],
                    "extrude_depth": bed_len + 140.0,
                    "color_hex": "#EFF3F6",
                },
                "visibility_group": "SHELL_HOOD",
                "default_visibility": "XRAY_GHOST",
                "xray_alpha": 0.18,
            },
            {
                "id": "E25_side_guards",
                "element_code": "E25",
                "scene_group": "GRP_01_STATIC_FRAME",
                "geometry": {"type": "box", "size": [20.0, 1790.0, bed_len], "color_hex": "#F0B429"},
                "visibility_group": "SHELL_HOOD",
                "default_visibility": "XRAY_GHOST",
                "xray_alpha": 0.15,
            },
            {
                "id": "E26_hmi_pendant_pedal",
                "element_code": "E26",
                "scene_group": "GRP_01_STATIC_FRAME",
                "geometry": {"type": "box", "size": [80.0, 280.0, 380.0], "color_hex": "#2F6F7E"},
                "visibility_group": "SHELL_FRAME",
                "default_visibility": "SOLID",
            },
        ]
    )

    front_support_y = -125.0 if (has_sf1 or has_sf2) else -35.0
    joints.extend(
        [
            {"id": "J_E02_BED", "type": "fixed", "parent": "E02_base_frame_root", "child": "E02_lower_bed", "origin_xyz": [0.0, -525.0, half_l], "origin_rpy": [0.0, 0.0, 0.0]},
            {"id": "J_E01_FRAME_L", "type": "fixed", "parent": "E02_base_frame_root", "child": "E01_side_frame_L", "origin_xyz": [0.0, 0.0, -107.5], "origin_rpy": [0.0, 0.0, 0.0]},
            {"id": "J_E01_FRAME_R", "type": "fixed", "parent": "E02_base_frame_root", "child": "E01_side_frame_R", "origin_xyz": [0.0, 0.0, bed_len + 107.5], "origin_rpy": [0.0, 0.0, 0.0]},
            {"id": "J_E03_BRIDGE", "type": "fixed", "parent": "E02_base_frame_root", "child": "E03_top_drive_bridge", "origin_xyz": [120.0, 1430.0, half_l], "origin_rpy": [0.0, 0.0, 0.0]},
            {"id": "J_E04_RAIL_L", "type": "fixed", "parent": "E02_base_frame_root", "child": "E04_vertical_rails_L", "origin_xyz": [72.0, 775.0, -30.0], "origin_rpy": [0.0, 0.0, 0.0]},
            {"id": "J_E04_RAIL_R", "type": "fixed", "parent": "E02_base_frame_root", "child": "E04_vertical_rails_R", "origin_xyz": [72.0, 775.0, bed_len + 30.0], "origin_rpy": [0.0, 0.0, 0.0]},
            {"id": "J_E05_SCALE_L", "type": "fixed", "parent": "E02_base_frame_root", "child": "E05_linear_scale_L", "origin_xyz": [110.0, 775.0, half_l - half_scale], "origin_rpy": [0.0, 0.0, 0.0]},
            {"id": "J_E05_SCALE_R", "type": "fixed", "parent": "E02_base_frame_root", "child": "E05_linear_scale_R", "origin_xyz": [110.0, 775.0, half_l + half_scale], "origin_rpy": [0.0, 0.0, 0.0]},
            {"id": "J_E23_FRONT_SUPPORT", "type": "fixed", "parent": "E02_base_frame_root", "child": "E23_front_support_arms", "origin_xyz": [-260.0, front_support_y, half_l], "origin_rpy": [0.0, 0.0, 0.0]},
            {"id": "J_E24_TOP_HOOD", "type": "fixed", "parent": "E02_base_frame_root", "child": "E24_top_hood", "origin_xyz": [0.0, 0.0, half_l], "origin_rpy": [0.0, 0.0, 0.0]},
            {"id": "J_E25_SIDE_GUARDS", "type": "fixed", "parent": "E02_base_frame_root", "child": "E25_side_guards", "origin_xyz": [back_x + 60.0, 5.0, half_l], "origin_rpy": [0.0, 0.0, 0.0]},
            {"id": "J_E26_HMI_PENDANT", "type": "fixed", "parent": "E02_base_frame_root", "child": "E26_hmi_pendant_pedal", "origin_xyz": [-320.0, 220.0, bed_len + 280.0], "origin_rpy": [0.0, 0.0, 0.0]},
        ]
    )

    # --- GRP_02: Drivetrain (SingleScrewY vs DualScrewY1Y2) ---
    drivetrain_stations: List[Tuple[str, str, float, str]] = (
        [("C", "Y1", 0.0, "GRP_02A_DRIVETRAIN_LEFT_Y1")]
        if is_single_y
        else [
            ("L", "Y1", -half_screw, "GRP_02A_DRIVETRAIN_LEFT_Y1"),
            ("R", "Y2", half_screw, "GRP_02B_DRIVETRAIN_RIGHT_Y2"),
        ]
    )
    for tag, master_ax, z_off, grp_name in drivetrain_stations:
        ratio = _axis_ratio_params(drive, master_ax)
        srv_id = f"E06_{tag}_servo_gearbox"
        pul_id = f"E07_{tag}_driver_pulley_24T"
        blt_id = f"E07_{tag}_timing_belt"
        scr_id = f"E08_{tag}_ballscrew_48T"
        blw_id = f"E10_{tag}_bellows"
        scene_map["E06"].append(srv_id)
        scene_map["E07"].extend([pul_id, blt_id])
        scene_map["E08"].append(scr_id)
        scene_map["E10"].append(blw_id)

        links.extend(
            [
                {"id": srv_id, "element_code": "E06", "scene_group": grp_name, "geometry": {"type": "box", "size": [130.0, 360.0, 130.0], "color_hex": "#1E2226"}, "visibility_group": "ACTUATOR", "default_visibility": "SOLID"},
                {"id": pul_id, "element_code": "E07", "scene_group": grp_name, "geometry": {"type": "cylinder", "radius": 30.5, "length": 55.0, "sections": 48, "color_hex": "#3A424A"}, "visibility_group": "ACTUATOR", "default_visibility": "SOLID"},
                {"id": blt_id, "element_code": "E07", "scene_group": grp_name, "geometry": {"type": "box", "size": [136.0, 48.0, 120.0], "color_hex": "#1A1D20"}, "visibility_group": "ACTUATOR", "default_visibility": "SOLID"},
                {
                    "id": scr_id,
                    "element_code": "E08",
                    "scene_group": grp_name,
                    "geometry": {
                        "type": "revolved_profile",
                        "profile_rz": [[0.0, -335.0], [25.0, -335.0], [25.0, 372.0], [61.1, 372.0], [61.1, 428.0], [0.0, 428.0]],
                        "sections": 48,
                        "color_hex": "#D8DFE6",
                    },
                    "visibility_group": "ACTUATOR",
                    "default_visibility": "SOLID",
                },
                {
                    "id": blw_id,
                    "element_code": "E10",
                    "scene_group": "GRP_03_MOVING_RAM",
                    "geometry": {
                        "type": "extruded_profile",
                        "profile_xy": [[-42.0, -395.0], [42.0, -395.0], [42.0, 0.0], [-42.0, 0.0]],
                        "extrude_depth": 84.0,
                        "color_hex": "#1A1D20",
                    },
                    "visibility_group": "SAFETY_GUARD",
                    "default_visibility": "SOLID",
                },
            ]
        )

        joints.extend(
            [
                {"id": f"J_E06_{tag}_SERVO", "type": "fixed", "parent": "E03_top_drive_bridge", "child": srv_id, "origin_xyz": [120.0, 295.0, z_off], "origin_rpy": [0.0, 0.0, 0.0]},
                {
                    "id": f"J_E07_{tag}_DRIVER",
                    "type": "revolute",
                    "parent": "E03_top_drive_bridge",
                    "child": pul_id,
                    "origin_xyz": [120.0, 510.0, z_off],
                    "origin_rpy": [-90.0, 0.0, 0.0],
                    "axis": [0.0, 0.0, 1.0],
                    "continuous": True,
                    "drivetrain_ratio": {"master_axis": master_ax, **ratio, "stage": "driver_pulley"},
                },
                {
                    "id": f"J_E07_{tag}_BELT",
                    "type": "fixed",
                    "parent": "E03_top_drive_bridge",
                    "child": blt_id,
                    "origin_xyz": [15.0, 510.0, z_off],
                    "origin_rpy": [0.0, 0.0, 0.0],
                    "drivetrain_ratio": {"master_axis": master_ax, **ratio, "pulley_pitch_radius_mm": 61.1, "stage": "belt_uv"},
                },
                {
                    "id": f"J_E08_{tag}_SCREW",
                    "type": "revolute",
                    "parent": "E03_top_drive_bridge",
                    "child": scr_id,
                    "origin_xyz": [-120.0, 110.0, z_off],
                    "origin_rpy": [-90.0, 0.0, 0.0],
                    "axis": [0.0, 0.0, 1.0],
                    "continuous": True,
                    "drivetrain_ratio": {"master_axis": master_ax, **ratio, "stage": "screw"},
                },
                # CRIT-03 invariant: E10 bellows origin_xyz.y = -110.0
                {
                    "id": f"J_E10_{tag}_BELLOWS",
                    "type": "linear_stretch",
                    "parent": "E03_top_drive_bridge",
                    "child": blw_id,
                    "origin_xyz": [-120.0, -110.0, z_off],
                    "origin_rpy": [0.0, 0.0, 0.0],
                    "linear_stretch": {
                        "anchor_parent_link": "E03_top_drive_bridge",
                        "anchor_parent_xyz": [-120.0, -110.0, z_off],
                        "anchor_target_link": "E09_upper_ram",
                        "anchor_target_xyz": [0.0, 300.0, z_off],
                        "stretch_axis": [0.0, 1.0, 0.0],
                        "rest_length_mm": 395.0,
                        "min_length_mm": 80.0,
                        "max_length_mm": 560.0,
                    },
                },
            ]
        )

    # --- GRP_03: Moving Ram, Clamps, Punch, AOPD, Readers (E09, E11..E14) ---
    links.extend(
        [
            {
                "id": "E09_ram_left_carriage",
                "element_code": "E09",
                "scene_group": "GRP_03_MOVING_RAM",
                "geometry": {
                    "type": "extruded_profile",
                    "profile_xy": [[-45.0, 242.0], [48.0, 242.0], [48.0, 842.0], [-45.0, 842.0]],
                    "extrude_depth": 36.0,
                    "color_hex": "#DCE4EA",
                },
                "visibility_group": "ACTUATOR",
                "default_visibility": "SOLID",
            },
            {
                "id": "E09_upper_ram",
                "element_code": "E09",
                "scene_group": "GRP_03_MOVING_RAM",
                "geometry": {"type": "box", "size": [90.0, 600.0, max(120.0, bed_len - 44.0)], "color_hex": "#E6ECF0"},
                "visibility_group": "ACTUATOR",
                "default_visibility": "SOLID",
            },
            {
                "id": "E11_scale_reader_L",
                "element_code": "E11",
                "scene_group": "GRP_03_MOVING_RAM",
                "geometry": {"type": "box", "size": [36.0, 70.0, 42.0], "color_hex": "#1D4ED8"},
                "visibility_group": "SENSOR",
                "default_visibility": "SOLID",
                "feature_flag": "LINEAR_SCALE_ENABLED",
            },
            {
                "id": "E11_scale_reader_R",
                "element_code": "E11",
                "scene_group": "GRP_03_MOVING_RAM",
                "geometry": {"type": "box", "size": [36.0, 70.0, 42.0], "color_hex": "#1D4ED8"},
                "visibility_group": "SENSOR",
                "default_visibility": "SOLID",
                "feature_flag": "LINEAR_SCALE_ENABLED",
            },
            {
                "id": "E12_aopd_laser_guard",
                "element_code": "E12",
                "scene_group": "GRP_03_MOVING_RAM",
                "geometry": {"type": "box", "size": [20.0, 2.0, max(120.0, bed_len - 20.0)], "color_hex": "#F0B429"},
                "visibility_group": "SAFETY_GUARD",
                "default_visibility": "XRAY_GHOST",
                "xray_alpha": 0.30,
                "feature_flag": "AOPD_ENABLED",
            },
            {
                "id": "E13_punch_clamps",
                "element_code": "E13",
                "scene_group": "GRP_03_MOVING_RAM",
                "geometry": {"type": "box", "size": [75.0, 118.0, max(120.0, bed_len - 50.0)], "color_hex": "#22262A"},
                "visibility_group": "TOOLING",
                "default_visibility": "SOLID",
            },
            {
                "id": "E14_upper_punch",
                "element_code": "E14",
                "scene_group": "GRP_03_MOVING_RAM",
                "geometry": {
                    "type": "extruded_profile",
                    "profile_xy": [
                        [0.0, 0.0],
                        [0.383, 0.076],
                        [0.731, 0.318],
                        [26.55, 28.0],
                        [26.55, 72.0],
                        [13.0, 88.0],
                        [13.0, 120.0],
                        [-13.0, 120.0],
                        [-13.0, 88.0],
                        [-26.55, 72.0],
                        [-26.55, 28.0],
                        [-0.731, 0.318],
                        [-0.383, 0.076],
                    ],
                    "extrude_depth": max(100.0, bed_len - 100.0),
                    "color_hex": "#8E9CA8",
                },
                "visibility_group": "TOOLING",
                "default_visibility": "SOLID",
            },
        ]
    )

    if is_single_y:
        joints.append(
            {
                "id": "J_RAM_Y1",
                "type": "prismatic",
                "parent": "E02_base_frame_root",
                "child": "E09_ram_left_carriage",
                "origin_xyz": [0.0, 0.0, 0.0],
                "origin_rpy": [0.0, 0.0, 0.0],
                "axis": [0.0, 1.0, 0.0],
                "limits": [-50.0, 360.0],
                "home": 83.0,
            }
        )
        axis_mapping["Y1"] = "J_RAM_Y1"
    else:
        joints.append(
            {
                "id": "J_RAM_Y1Y2",
                "type": "dual_gantry_coupled",
                "parent": "E02_base_frame_root",
                "child": "E09_ram_left_carriage",
                "origin_xyz": [0.0, 0.0, 0.0],
                "origin_rpy": [0.0, 0.0, 0.0],
                "limits": [-50.0, 360.0],
                "home": 83.0,
                "dual_gantry": {
                    "primary_axis": "Y1",
                    "secondary_axis": "Y2",
                    "span_mm": screw_span,
                    "pivot_offset_xyz": [0.0, 0.0, half_l],
                    "translate_axis": [0.0, 1.0, 0.0],
                    "tilt_axis": [1.0, 0.0, 0.0],
                    "tilt_sign": -1,
                    "skew_warning_mm": float(calib.dynamicSkewWarningMm),
                    "skew_trip_mm": float(calib.criticalSkewTripMm),
                    "max_tilt_mm": float(calib.maxAllowedTiltMm),
                    "reference_mm": 350.0,
                    "pinch_y_mm": 150.0,
                },
            }
        )
        axis_mapping["Y1"] = "J_RAM_Y1Y2"
        axis_mapping["Y2"] = "J_RAM_Y1Y2"

    joints.extend(
        [
            {"id": "J_E09_RAM_BODY", "type": "fixed", "parent": "E09_ram_left_carriage", "child": "E09_upper_ram", "origin_xyz": [0.0, 542.0, half_l], "origin_rpy": [0.0, 0.0, 0.0]},
            {"id": "J_E11_READER_L", "type": "fixed", "parent": "E09_upper_ram", "child": "E11_scale_reader_L", "origin_xyz": [70.0, 0.0, -half_scale], "origin_rpy": [0.0, 0.0, 0.0]},
            {"id": "J_E11_READER_R", "type": "fixed", "parent": "E09_upper_ram", "child": "E11_scale_reader_R", "origin_xyz": [70.0, 0.0, half_scale], "origin_rpy": [0.0, 0.0, 0.0]},
            {"id": "J_E12_AOPD", "type": "fixed", "parent": "E09_upper_ram", "child": "E12_aopd_laser_guard", "origin_xyz": [0.0, -544.5, 0.0], "origin_rpy": [0.0, 0.0, 0.0]},
            {"id": "J_E13_CLAMPS", "type": "fixed", "parent": "E09_upper_ram", "child": "E13_punch_clamps", "origin_xyz": [0.0, -362.0, 0.0], "origin_rpy": [0.0, 0.0, 0.0]},
            {"id": "J_E14_PUNCH", "type": "fixed", "parent": "E13_punch_clamps", "child": "E14_upper_punch", "origin_xyz": [0.0, -180.0, 0.0], "origin_rpy": [0.0, 0.0, 0.0]},
        ]
    )

    # --- GRP_04: Lower Crowning & V-Die (E15, E16) ---
    links.extend(
        [
            {"id": "E15_crowning_table", "element_code": "E15", "scene_group": "GRP_04_LOWER_CROWNING_AND_DIE", "geometry": {"type": "box", "size": [90.0, 88.0, bed_len], "color_hex": "#2B3036"}, "visibility_group": "TOOLING", "default_visibility": "SOLID"},
            {
                "id": "E16_lower_vdie",
                "element_code": "E16",
                "scene_group": "GRP_04_LOWER_CROWNING_AND_DIE",
                "geometry": {
                    "type": "extruded_profile",
                    "profile_xy": [[-30.0, -60.0], [30.0, -60.0], [30.0, 0.0], [12.0, 0.0], [0.0, -12.87], [-12.0, 0.0], [-30.0, 0.0]],
                    "extrude_depth": bed_len,
                    "color_hex": "#7D8B99",
                },
                "visibility_group": "TOOLING",
                "default_visibility": "SOLID",
            },
        ]
    )
    if has_crown:
        joints.append(
            {
                "id": "J_CROWN",
                "type": "prismatic",
                "parent": "E02_base_frame_root",
                "child": "E15_crowning_table",
                "origin_xyz": [0.0, -105.0, half_l],
                "origin_rpy": [0.0, 0.0, 0.0],
                "axis": [0.0, 1.0, 0.0],
                "limits": [0.0, 5.0],
                "home": 0.0,
            }
        )
        axis_mapping["CROWN"] = "J_CROWN"
    else:
        joints.append(
            {
                "id": "J_E15_TABLE_FIXED",
                "type": "fixed",
                "parent": "E02_base_frame_root",
                "child": "E15_crowning_table",
                "origin_xyz": [0.0, -105.0, half_l],
                "origin_rpy": [0.0, 0.0, 0.0],
            }
        )
    joints.append(
        {"id": "J_E16_VDIE", "type": "fixed", "parent": "E15_crowning_table", "child": "E16_lower_vdie", "origin_xyz": [0.0, 105.0, 0.0], "origin_rpy": [0.0, 0.0, 0.0]}
    )

    # --- GRP_05: Backgauge Chain (Single X vs Independent Dual X/X2 + R/R2 + Z1/Z2) ---
    bg_frame_len = max(140.0, bed_len - 300.0) if bed_len >= 600.0 else max(140.0, bed_len - 120.0)
    links.append(
        {
            "id": "E17_bg_fixed_frame",
            "element_code": "E17",
            "scene_group": "GRP_05_BACKGAUGE_4AXIS_CHAIN",
            "geometry": {"type": "box", "size": [680.0, 140.0, bg_frame_len], "color_hex": "#374151"},
            "visibility_group": "ACTUATOR",
            "default_visibility": "SOLID",
        }
    )
    joints.append(
        {"id": "J_E17_BG_FRAME", "type": "fixed", "parent": "E02_base_frame_root", "child": "E17_bg_fixed_frame", "origin_xyz": [420.0, -320.0, half_l], "origin_rpy": [0.0, 0.0, 0.0]}
    )

    finger_geom = {
        "type": "extruded_profile",
        "profile_xy": [[0.5, -22.0], [119.0, -22.0], [119.0, 28.0], [45.0, 28.0], [25.0, 34.0], [25.0, 20.0], [0.5, 20.0]],
        "extrude_depth": 36.0,
        "color_hex": "#D9A441",
    }
    z1_home = round(0.22 * bed_len, 1)
    z2_home = round(0.78 * bed_len, 1)

    if has_x2:
        # TWO strictly independent prismatic branches (NEVER dual_gantry_coupled!)
        branch_z_off = 0.25 * bed_len
        branch_len = max(60.0, min(0.34 * bed_len, 2.0 * branch_z_off - 40.0))
        scene_map["E18"] = ["E18_bg_x1_carriage", "E18_bg_x2_carriage"]
        scene_map["E19"] = ["E19_bg_r1_beam", "E19_bg_r2_beam"]
        links.extend(
            [
                {"id": "E18_bg_x1_carriage", "element_code": "E18", "scene_group": "GRP_05_BACKGAUGE_4AXIS_CHAIN", "geometry": {"type": "box", "size": [100.0, 80.0, branch_len], "color_hex": "#3D454D"}, "visibility_group": "ACTUATOR", "default_visibility": "SOLID"},
                {"id": "E18_bg_x2_carriage", "element_code": "E18", "scene_group": "GRP_05_BACKGAUGE_4AXIS_CHAIN", "geometry": {"type": "box", "size": [100.0, 80.0, branch_len], "color_hex": "#3D454D"}, "visibility_group": "ACTUATOR", "default_visibility": "SOLID"},
                {"id": "E19_bg_r1_beam", "element_code": "E19", "scene_group": "GRP_05_BACKGAUGE_4AXIS_CHAIN", "geometry": {"type": "box", "size": [80.0, 80.0, branch_len], "color_hex": "#C8D0D8"}, "visibility_group": "ACTUATOR", "default_visibility": "SOLID"},
                {"id": "E19_bg_r2_beam", "element_code": "E19", "scene_group": "GRP_05_BACKGAUGE_4AXIS_CHAIN", "geometry": {"type": "box", "size": [80.0, 80.0, branch_len], "color_hex": "#C8D0D8"}, "visibility_group": "ACTUATOR", "default_visibility": "SOLID"},
                {"id": "E20_bg_z1_finger", "element_code": "E20", "scene_group": "GRP_05_BACKGAUGE_4AXIS_CHAIN", "geometry": finger_geom, "visibility_group": "TOOLING", "default_visibility": "SOLID"},
                {"id": "E21_bg_z2_finger", "element_code": "E21", "scene_group": "GRP_05_BACKGAUGE_4AXIS_CHAIN", "geometry": finger_geom, "visibility_group": "TOOLING", "default_visibility": "SOLID"},
            ]
        )
        joints.extend(
            [
                {"id": "J_BG_X", "type": "prismatic", "parent": "E17_bg_fixed_frame", "child": "E18_bg_x1_carriage", "origin_xyz": [-260.0, 120.0, -branch_z_off], "origin_rpy": [0.0, 0.0, 0.0], "axis": [1.0, 0.0, 0.0], "limits": [10.0, 650.0], "home": 100.0},
                {"id": "J_BG_X2", "type": "prismatic", "parent": "E17_bg_fixed_frame", "child": "E18_bg_x2_carriage", "origin_xyz": [-260.0, 120.0, branch_z_off], "origin_rpy": [0.0, 0.0, 0.0], "axis": [1.0, 0.0, 0.0], "limits": [10.0, 650.0], "home": 100.0},
                {"id": "J_BG_R", "type": "prismatic", "parent": "E18_bg_x1_carriage", "child": "E19_bg_r1_beam", "origin_xyz": [0.0, 135.0, 0.0], "origin_rpy": [0.0, 0.0, 0.0], "axis": [0.0, 1.0, 0.0], "limits": [0.0, 200.0], "home": 20.0},
            ]
        )
        axis_mapping["X"] = "J_BG_X"
        axis_mapping["X2"] = "J_BG_X2"
        axis_mapping["R"] = "J_BG_R"

        if has_r2:
            joints.append(
                {"id": "J_BG_R2", "type": "prismatic", "parent": "E18_bg_x2_carriage", "child": "E19_bg_r2_beam", "origin_xyz": [0.0, 135.0, 0.0], "origin_rpy": [0.0, 0.0, 0.0], "axis": [0.0, 1.0, 0.0], "limits": [0.0, 200.0], "home": 20.0}
            )
            axis_mapping["R2"] = "J_BG_R2"
        else:
            joints.append(
                {"id": "J_BG_R2_FIXED", "type": "fixed", "parent": "E18_bg_x2_carriage", "child": "E19_bg_r2_beam", "origin_xyz": [0.0, 155.0, 0.0], "origin_rpy": [0.0, 0.0, 0.0]}
            )

        joints.extend(
            [
                {"id": "J_BG_Z1", "type": "prismatic", "parent": "E19_bg_r1_beam", "child": "E20_bg_z1_finger", "origin_xyz": [-160.0, 65.0, -(half_l - branch_z_off)], "origin_rpy": [0.0, 0.0, 0.0], "axis": [0.0, 0.0, 1.0], "limits": [50.0, half_l - 60.0], "home": z1_home},
                {"id": "J_BG_Z2", "type": "prismatic", "parent": "E19_bg_r2_beam", "child": "E21_bg_z2_finger", "origin_xyz": [-160.0, 65.0, -(half_l + branch_z_off)], "origin_rpy": [0.0, 0.0, 0.0], "axis": [0.0, 0.0, 1.0], "limits": [half_l + 60.0, bed_len - 50.0], "home": z2_home},
            ]
        )
        axis_mapping["Z1"] = "J_BG_Z1"
        axis_mapping["Z2"] = "J_BG_Z2"
    else:
        scene_map["E18"] = ["E18_bg_x_carriage"]
        scene_map["E19"] = ["E19_bg_r_beam"]
        links.extend(
            [
                {"id": "E18_bg_x_carriage", "element_code": "E18", "scene_group": "GRP_05_BACKGAUGE_4AXIS_CHAIN", "geometry": {"type": "box", "size": [100.0, 80.0, max(120.0, bg_frame_len - 20.0 if bed_len < 800.0 else bed_len - 400.0)], "color_hex": "#3D454D"}, "visibility_group": "ACTUATOR", "default_visibility": "SOLID"},
                {"id": "E19_bg_r_beam", "element_code": "E19", "scene_group": "GRP_05_BACKGAUGE_4AXIS_CHAIN", "geometry": {"type": "box", "size": [80.0, 80.0, max(140.0, bed_len - 60.0 if bed_len < 800.0 else bed_len - 140.0)], "color_hex": "#C8D0D8"}, "visibility_group": "ACTUATOR", "default_visibility": "SOLID"},
                {"id": "E20_bg_z1_finger", "element_code": "E20", "scene_group": "GRP_05_BACKGAUGE_4AXIS_CHAIN", "geometry": finger_geom, "visibility_group": "TOOLING", "default_visibility": "SOLID"},
                {"id": "E21_bg_z2_finger", "element_code": "E21", "scene_group": "GRP_05_BACKGAUGE_4AXIS_CHAIN", "geometry": finger_geom, "visibility_group": "TOOLING", "default_visibility": "SOLID"},
            ]
        )
        joints.extend(
            [
                {"id": "J_BG_X", "type": "prismatic", "parent": "E17_bg_fixed_frame", "child": "E18_bg_x_carriage", "origin_xyz": [-260.0, 120.0, 0.0], "origin_rpy": [0.0, 0.0, 0.0], "axis": [1.0, 0.0, 0.0], "limits": [10.0, 650.0], "home": 100.0},
                {"id": "J_BG_R", "type": "prismatic", "parent": "E18_bg_x_carriage", "child": "E19_bg_r_beam", "origin_xyz": [0.0, 135.0, 0.0], "origin_rpy": [0.0, 0.0, 0.0], "axis": [0.0, 1.0, 0.0], "limits": [0.0, 200.0], "home": 20.0},
            ]
        )
        axis_mapping["X"] = "J_BG_X"
        axis_mapping["R"] = "J_BG_R"

        if has_z1_z2:
            joints.extend(
                [
                    {"id": "J_BG_Z1", "type": "prismatic", "parent": "E19_bg_r_beam", "child": "E20_bg_z1_finger", "origin_xyz": [-160.0, 65.0, -half_l], "origin_rpy": [0.0, 0.0, 0.0], "axis": [0.0, 0.0, 1.0], "limits": [50.0, half_l - 50.0], "home": z1_home},
                    {"id": "J_BG_Z2", "type": "prismatic", "parent": "E19_bg_r_beam", "child": "E21_bg_z2_finger", "origin_xyz": [-160.0, 65.0, -half_l], "origin_rpy": [0.0, 0.0, 0.0], "axis": [0.0, 0.0, 1.0], "limits": [half_l + 50.0, bed_len - 50.0], "home": z2_home},
                ]
            )
            axis_mapping["Z1"] = "J_BG_Z1"
            axis_mapping["Z2"] = "J_BG_Z2"
        else:
            joints.extend(
                [
                    {"id": "J_BG_Z1_FIXED", "type": "fixed", "parent": "E19_bg_r_beam", "child": "E20_bg_z1_finger", "origin_xyz": [-160.0, 65.0, z1_home - half_l], "origin_rpy": [0.0, 0.0, 0.0]},
                    {"id": "J_BG_Z2_FIXED", "type": "fixed", "parent": "E19_bg_r_beam", "child": "E21_bg_z2_finger", "origin_xyz": [-160.0, 65.0, z2_home - half_l], "origin_rpy": [0.0, 0.0, 0.0]},
                ]
            )

    # --- GRP_06: Front Sheet Followers SF1/SF2 (E27, E28) ---
    # Right-hand rule (+Y up, -X front, +Z right): axis=[0,0,1], sign=-1 lifts -X wing toward +Y!
    sf_profile = [[-460.0, -25.0], [-10.0, -25.0], [-10.0, 0.0], [-460.0, 0.0]]
    if has_sf1:
        scene_map["E27"] = ["E27_sf1_arm"]
        links.append(
            {
                "id": "E27_sf1_arm",
                "element_code": "E27",
                "scene_group": "GRP_06_SHEET_FOLLOWERS",
                "geometry": {"type": "extruded_profile", "profile_xy": sf_profile, "extrude_depth": 80.0, "color_hex": "#3B82F6"},
                "visibility_group": "ACTUATOR",
                "default_visibility": "SOLID",
            }
        )
        joints.append(
            {
                "id": "J_SF1",
                "type": "revolute",
                "parent": "E02_base_frame_root",
                "child": "E27_sf1_arm",
                "origin_xyz": [-80.0, -35.0, 0.25 * bed_len],
                "origin_rpy": [0.0, 0.0, 0.0],
                "axis": [0.0, 0.0, 1.0],
                "sign": -1,
                "limits": [0.0, 75.0],
                "home": 0.0,
            }
        )
        axis_mapping["SF1"] = "J_SF1"

    if has_sf2:
        scene_map["E28"] = ["E28_sf2_arm"]
        links.append(
            {
                "id": "E28_sf2_arm",
                "element_code": "E28",
                "scene_group": "GRP_06_SHEET_FOLLOWERS",
                "geometry": {"type": "extruded_profile", "profile_xy": sf_profile, "extrude_depth": 80.0, "color_hex": "#3B82F6"},
                "visibility_group": "ACTUATOR",
                "default_visibility": "SOLID",
            }
        )
        joints.append(
            {
                "id": "J_SF2",
                "type": "revolute",
                "parent": "E02_base_frame_root",
                "child": "E28_sf2_arm",
                "origin_xyz": [-80.0, -35.0, 0.75 * bed_len],
                "origin_rpy": [0.0, 0.0, 0.0],
                "axis": [0.0, 0.0, 1.0],
                "sign": -1,
                "limits": [0.0, 75.0],
                "home": 0.0,
            }
        )
        axis_mapping["SF2"] = "J_SF2"

    pairs: List[Dict[str, Any]] = [
        {"a": "E14_upper_punch", "b": "WORKPIECE_STOCK", "policy": "PROCESS_WHEN_BENDING", "tolerance_mm": 0.05},
        {"a": "E14_upper_punch", "b": "E22_sheet_metal", "policy": "PROCESS_WHEN_BENDING", "tolerance_mm": 0.05},
        {"a": "E16_lower_vdie", "b": "WORKPIECE_STOCK", "policy": "IGNORE"},
        {"a": "E16_lower_vdie", "b": "E22_sheet_metal", "policy": "IGNORE"},
        {"a": "E12_aopd_laser_guard", "b": "*", "policy": "GUARD_TRIP_WHEN_AOPD_ACTIVE"},
        {"a": "E23_front_support_arms", "b": "WORKPIECE_STOCK", "policy": "ADVISORY"},
        {"a": "E23_front_support_arms", "b": "E22_sheet_metal", "policy": "ADVISORY"},
        {"a": "E20_bg_z1_finger", "b": "WORKPIECE_STOCK", "policy": "ADVISORY"},
        {"a": "E21_bg_z2_finger", "b": "WORKPIECE_STOCK", "policy": "ADVISORY"},
        {"a": "E20_bg_z1_finger", "b": "E22_sheet_metal", "policy": "ADVISORY"},
        {"a": "E21_bg_z2_finger", "b": "E22_sheet_metal", "policy": "ADVISORY"},
        {"a": "E14_upper_punch", "b": "E20_bg_z1_finger", "policy": "CRITICAL"},
        {"a": "E14_upper_punch", "b": "E21_bg_z2_finger", "policy": "CRITICAL"},
        {"a": "E20_bg_z1_finger", "b": "E21_bg_z2_finger", "policy": "CRITICAL"},
    ]
    if has_sf1:
        pairs.append({"a": "E27_sf1_arm", "b": "E22_sheet_metal", "policy": "ADVISORY"})
        pairs.append({"a": "E27_sf1_arm", "b": "WORKPIECE_STOCK", "policy": "ADVISORY"})
    if has_sf2:
        pairs.append({"a": "E28_sf2_arm", "b": "E22_sheet_metal", "policy": "ADVISORY"})
        pairs.append({"a": "E28_sf2_arm", "b": "WORKPIECE_STOCK", "policy": "ADVISORY"})

    manifest_dict: Dict[str, Any] = {
        "schema_version": "1.1",
        "machine_id": resolved_id,
        "display_name": resolved_name,
        "machine_category": "pressbrake",
        "world_up": "+Y",
        "units": {"length": "mm", "angle": "deg"},
        "scene_graph_elements": scene_map,
        "links": links,
        "joints": joints,
        "axis_mapping": axis_mapping,
        "mounts": {
            "workpiece": {
                "parent_link": "E02_base_frame_root",
                "origin_xyz": [0.0, 0.0, half_l],
                "origin_rpy": [0.0, 0.0, 0.0],
            },
            "active_tool": {
                "parent_link": "E14_upper_punch",
                "origin_xyz": [0.0, 0.0, 0.0],
                "origin_rpy": [0.0, 0.0, 0.0],
            },
        },
        "virtual_sensors": [
            {
                "id": "AOPD_LASER_GUARD",
                "type": "aopd_laser_curtain",
                "sensor_link": "E12_aopd_laser_guard",
                "target_group": "WORKPIECE",
                "plc_input": "DI_AOPD_OSSD",
                "overtravel_limit_mm": 0.0,
            }
        ],
        "collision_rules": {
            "default": "CRITICAL",
            "ignore_adjacent": True,
            "advisory_threshold_mm": 5.0,
            "watchlist": [
                ["E14_upper_punch", "E20_bg_z1_finger"],
                ["E14_upper_punch", "E21_bg_z2_finger"],
                ["E20_bg_z1_finger", "E16_lower_vdie"],
                ["E21_bg_z2_finger", "E16_lower_vdie"],
            ],
            "pairs": pairs,
        },
        "runtime_options": {
            "y_feedback_mode": drive.yFeedbackMode,
            "aopd_laser_guard_installed": bool(drive.aopdLaserGuardInstalled),
            "default_camera_preset": "ISO_FRONT_RIGHT",
        },
    }
    return MachineManifest.model_validate(manifest_dict)
