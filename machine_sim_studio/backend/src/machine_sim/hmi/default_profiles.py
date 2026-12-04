"""Built-In `7/7` Ready-to-Run Shop-Floor `OperatorHmiProfile`s & `MR-AE20` Micrometer/CAM Bridge (M18.1)."""

from __future__ import annotations

from pathlib import Path
from typing import Any, Dict, List, Mapping, Optional, Tuple, Union

from pydantic import BaseModel, ConfigDict

from machine_sim.cam.mr_ae20_dualwheel_synthesizer import (
    MrAe20DualWheelCamParams,
    MrAe20DualWheelCycleMode,
)
from machine_sim.cam.mr_ae20_probing import (
    DualWheelCalibrationResult,
    DualWheelDressingCalibration,
    calibrate_dualwheel_pack,
)
from machine_sim.certification.workspace_catalog import (
    GrinderToolRecipe,
    load_workspace_tool_recipes,
)
from machine_sim.core.manifest_schema import MachineManifest
from machine_sim.hmi.pin_auth import DEFAULT_ENGINEER_PIN, hash_engineer_pin
from machine_sim.hmi.schema import (
    HmiModbusRegisterBinding,
    HmiParameterField,
    HmiParameterGroup,
    HmiQuickPreset,
    HmiSelectOption,
    HmiTouchJogConfig,
    LocalizedLabel,
    OperatorHmiProfile,
)

BUILTIN_HMI_MACHINE_IDS: Tuple[str, ...] = (
    "mr_ae20_dualwheel_grinder",
    "mr_ae20_4axis_grinder",
    "custom_5axis_xyzbc_grinder",
    "electric_servo_pressbrake_7axis",
    "laser_tube",
    "welder_3p2r",
    "painter_3p2r",
)


def list_builtin_hmi_machine_ids() -> Tuple[str, ...]:
    """Return the canonical tuple of all 7 built-in Studio machine IDs."""
    return BUILTIN_HMI_MACHINE_IDS


def _lbl(vi: str, en: str) -> LocalizedLabel:
    return LocalizedLabel(label_vi=vi, label_en=en)


def _f_num(
    fid: str,
    vi: str,
    en: str,
    default: float,
    lo: float,
    hi: float,
    step: float,
    unit: str,
    *,
    addr: int,
    reg_type: str = "IEEE_FLOAT32",
    pin: bool = False,
    cam_key: Optional[str] = None,
) -> HmiParameterField:
    return HmiParameterField(
        field_id=fid,
        label=_lbl(vi, en),
        field_type="number",
        default_value=int(default) if reg_type == "INT32" else float(default),
        min_value=float(lo),
        max_value=float(hi),
        step=float(step),
        unit=unit,
        requires_pin=pin,
        modbus_register=HmiModbusRegisterBinding(
            register_type=reg_type,  # type: ignore[arg-type]
            address=addr,
            description=f"{fid} ({unit})" if unit else fid,
        ),
        cam_param_key=cam_key or fid,
    )


def _f_sel(
    fid: str,
    vi: str,
    en: str,
    default: str,
    options: List[Tuple[str, str, str]],
    *,
    addr: int,
    pin: bool = False,
    cam_key: Optional[str] = None,
) -> HmiParameterField:
    return HmiParameterField(
        field_id=fid,
        label=_lbl(vi, en),
        field_type="select",
        default_value=default,
        options=[
            HmiSelectOption(value=val, label=_lbl(ovi, oen))
            for val, ovi, oen in options
        ],
        requires_pin=pin,
        modbus_register=HmiModbusRegisterBinding(
            register_type="INT32",
            address=addr,
            description=f"{fid} enum index",
        ),
        cam_param_key=cam_key or fid,
    )


def _f_bool(
    fid: str,
    vi: str,
    en: str,
    default: bool,
    *,
    coil_addr: int,
    pin: bool = False,
    cam_key: Optional[str] = None,
) -> HmiParameterField:
    return HmiParameterField(
        field_id=fid,
        label=_lbl(vi, en),
        field_type="boolean",
        default_value=default,
        requires_pin=pin,
        modbus_register=HmiModbusRegisterBinding(
            register_type="COIL",
            address=coil_addr,
            description=f"{fid} flag",
        ),
        cam_param_key=cam_key or fid,
    )


def _build_mr_ae20_dualwheel_profile() -> OperatorHmiProfile:
    # 9 standard ER32 collet diameters matching MEIRI MR-AE20 U2/U4: Ø4, 6, 8, 10, 12, 14, 16, 18, 20 mm
    er32_diams = (4, 6, 8, 10, 12, 14, 16, 18, 20)
    recipe_map = {
        4: "6mm_2flute",
        6: "6mm_2flute",
        8: "10mm_4flute_standard",
        10: "10mm_4flute_standard",
        12: "12mm_4flute_long",
        14: "12mm_4flute_long",
        16: "12mm_4flute_long",
        18: "12mm_4flute_long",
        20: "12mm_4flute_long",
    }
    presets: List[HmiQuickPreset] = []
    for d_mm in er32_diams:
        flutes_mode = "2_equal" if d_mm == 4 else ("3_equal" if d_mm == 6 else "4_equal")
        presets.append(
            HmiQuickPreset(
                preset_id=f"ae20_d{d_mm:02d}",
                label=_lbl(f"Dao Phay Ø{d_mm} mm", f"Ø{d_mm} mm End Mill"),
                badge=f"Ø{d_mm}",
                tool_recipe_id=recipe_map[d_mm],
                parameter_overrides={
                    "diameter_mm": float(d_mm),
                    "flute_mode": flutes_mode,
                    "rough_stock_mm": 0.05 if d_mm <= 6 else 0.08,
                },
            )
        )

    return OperatorHmiProfile(
        machine_id="mr_ae20_dualwheel_grinder",
        machine_category="grinder",
        controller_dialect="SMC604-BAS",
        default_language="vi",
        title=_lbl(
            "MR-AE20 Đá Kép Đồng Trục — Bàn Vận Hành Xưởng",
            "MR-AE20 Coaxial Dual-Wheel — Shop-Floor Operator HMI",
        ),
        subtitle=_lbl(
            "Chu Trình 6 Bước Thực Tế (IN20×2 + IN21) · 2..6 Me Đều/Lệch · Mặt Đầu + Thân Xoắn · SMC604-BAS",
            "6-Step Real Workflow (IN20×2 + IN21) · 2..6 Equal/Unequal Flutes · End-Face + Helical OD · SMC604-BAS",
        ),
        engineer_pin_sha256=hash_engineer_pin(DEFAULT_ENGINEER_PIN),
        default_air_cut_z_offset_mm=15.0,
        default_air_cut_x_retract_mm=20.0,
        quick_presets=presets,
        parameter_groups=[
            HmiParameterGroup(
                group_id="ae20_recipe_geom",
                label=_lbl("Thông Số Dao & Chế Độ Chu Trình", "Tool Geometry & Cycle Mode"),
                tab_target="recipe",
                fields=[
                    _f_num("diameter_mm", "Đường kính dao (Ø)", "Tool Diameter (Ø)", 10.0, 4.0, 20.0, 0.1, "mm", addr=400),
                    _f_sel(
                        "flute_mode",
                        "Số me & Phân bố góc C",
                        "Flutes & Pitch Layout",
                        "4_equal",
                        [
                            ("2_equal", "2 me chia đều (0°, 180°)", "2 Flutes Equal (0°, 180°)"),
                            ("2_unequal", "2 me lệch (0°, 172°)", "2 Flutes Unequal (0°, 172°)"),
                            ("3_equal", "3 me chia đều (120°)", "3 Flutes Equal (120°)"),
                            ("3_unequal", "3 me lệch (0/115/235°)", "3 Flutes Unequal (0/115/235°)"),
                            ("4_equal", "4 me chia đều (90°)", "4 Flutes Equal (90°)"),
                            ("4_unequal_85_95", "4 me lệch (0/85/180/265°)", "4 Flutes Unequal (0/85/180/265°)"),
                            ("5_equal", "5 me chia đều (72°)", "5 Flutes Equal (72°)"),
                            ("5_unequal", "5 me lệch (0/68/140/214/286°)", "5 Flutes Unequal (0/68/140/214/286°)"),
                            ("6_equal", "6 me chia đều (60°)", "6 Flutes Equal (60°)"),
                            ("6_unequal", "6 me lệch (0/56/120/176/240/296°)", "6 Flutes Unequal (0/56/120/176/240/296°)"),
                        ],
                        addr=402,
                    ),
                    _f_sel(
                        "cycle_mode",
                        "Chế độ mài sửa chu trình",
                        "Regrind Cycle Mode",
                        "endface_only",
                        [
                            ("endface_only", "Mài Mặt Đầu 6 Bước (Vạt Z=0 + Gash + Sec + Prim)", "6-Step End-Face Only (Z=0 Face-Off + Gash + Sec + Prim)"),
                            ("helical_od_only", "Mài Thân Xoắn OD (Đá #2)", "Helical OD Relief Only (Wheel #2)"),
                            ("complete_single_setup_regrind", "Đại Tu Toàn Bộ + Vát Góc", "Complete Single-Setup Regrind + Chamfer"),
                        ],
                        addr=404,
                    ),
                    _f_num("helix_angle_deg", "Góc xoắn me (β)", "Helix Angle (β)", 35.0, -42.0, 42.0, 0.5, "deg", addr=406),
                    _f_bool("include_corner_chamfer", "Bật vát mép mũi dao 4 trục", "Enable 4-Axis Corner Chamfer", True, coil_addr=100),
                    _f_num("chamfer_width_mm", "Bề rộng vát góc", "Chamfer Width", 0.35, 0.10, 2.00, 0.05, "mm", addr=408, pin=True),
                    _f_num("chamfer_angle_deg", "Góc vát mũi dao", "Chamfer Angle", 45.0, 30.0, 60.0, 1.0, "deg", addr=410, pin=True),
                ],
            ),
            HmiParameterGroup(
                group_id="ae20_process_cuts",
                label=_lbl("Lượng Mài Sửa & Công Nghệ Cắt", "Regrind Stock & Cutting Process"),
                tab_target="recipe",
                fields=[
                    _f_num("faceoff_stock_mm", "Lượng mài phẳng mặt đầu (Op 1 Z=0)", "End-Face Squaring Stock (Op 1 Z=0)", 0.10, 0.00, 1.00, 0.01, "mm", addr=434),
                    _f_num("rough_stock_mm", "Lượng mài sửa (ăn dư)", "Regrind Stock Allowance", 0.08, 0.00, 0.80, 0.01, "mm", addr=412),
                    _f_num("rough_passes", "Số lượt mài thô", "Rough Passes", 1, 0, 10, 1, "pass", addr=414, reg_type="INT32"),
                    _f_num("finish_passes", "Số lượt mài tinh", "Finish Passes", 1, 1, 5, 1, "pass", addr=416, reg_type="INT32"),
                    _f_num("spark_out_passes", "Số lượt mài bóng (Spark-out)", "Spark-Out Passes", 1, 0, 5, 1, "pass", addr=418, reg_type="INT32"),
                    _f_num("cut_feed_mm_min", "Tốc độ ăn dao mài", "Grinding Feedrate", 220.0, 40.0, 800.0, 10.0, "mm/min", addr=420, pin=True),
                    _f_bool("verify_all_flutes_integrity", "Quét kiểm tra mẻ lưỡi & độ đảo 1..Z", "All-Flute TIR & Chip Integrity Gate", True, coil_addr=101),
                ],
            ),
            HmiParameterGroup(
                group_id="ae20_dualwheel_panme",
                label=_lbl("Bù Đá Panme (#1 & #2) & Khe Spacer", "Micrometer Dual-Wheel & Spacer Calibration"),
                tab_target="calibration",
                fields=[
                    _f_num("wheel1_measured_diameter_mm", "Đường kính thực Đá #1 (12V9 panme)", "Wheel #1 Measured Ø (12V9 Micrometer)", 120.0, 80.0, 125.0, 0.01, "mm", addr=422, pin=True),
                    _f_num("wheel2_measured_diameter_mm", "Đường kính thực Đá #2 (1A1 panme)", "Wheel #2 Measured Ø (1A1 Micrometer)", 125.0, 80.0, 130.0, 0.01, "mm", addr=424, pin=True),
                    _f_num("wheel2_measured_width_mm", "Bề rộng thực vành Đá #2", "Wheel #2 Measured Rim Width", 10.0, 4.0, 20.0, 0.05, "mm", addr=426, pin=True),
                    _f_num("spacer_measured_width_mm", "Chiều dày thực vòng đệm Spacer", "Measured Spacer Gap Width", 4.5, 2.0, 15.0, 0.05, "mm", addr=428, pin=True),
                    _f_num("wheel1_bevel_angle_deg", "Góc côn Đá #1", "Wheel #1 Bevel Angle", 44.53, 20.0, 70.0, 0.1, "deg", addr=430, pin=True),
                    _f_num("stickout_offset_mm", "Bù chiều dài gá dao ΔX", "Mounting Stickout Offset ΔX", 0.0, -1.5, 1.5, 0.05, "mm", addr=432, pin=True),
                ],
            ),
            HmiParameterGroup(
                group_id="ae20_probe_origin_and_search",
                label=_lbl(
                    "Hiệu Chuẩn Vị Trí Gốc 2 Probe (LTC0/LTC1 so với Home & Đá) & Hành Trình Dò An Toàn",
                    "2-Station Probe Origin (LTC0/LTC1 vs Home & Wheel) & Safe Search Calibration",
                ),
                tab_target="calibration",
                fields=[
                    _f_num("setter_offset_x_mm", "Bù vị trí gốc Probe theo X (so với Home/Đá)", "Probe Origin Offset X (vs Home/Wheel)", 0.0, -15.0, 15.0, 0.005, "mm", addr=436, pin=True),
                    _f_num("setter_offset_y_mm", "Bù vị trí gốc Probe theo Y (so với Home/Đá)", "Probe Origin Offset Y (vs Home/Wheel)", 0.0, -15.0, 15.0, 0.005, "mm", addr=438, pin=True),
                    _f_num("setter_offset_z_mm", "Bù cao độ gốc Probe theo Z (so với tâm Đá)", "Probe Origin Elevation Offset Z (vs Wheel Center)", 0.0, -15.0, 15.0, 0.005, "mm", addr=440, pin=True),
                    _f_num("pocket_x_approach_clearance_mm", "Khoảng đệm dừng chạy nhanh trước Probe", "Rapid Approach Safety Clearance", 3.5, 0.5, 20.0, 0.1, "mm", addr=442, pin=True),
                    _f_num("max_search_distance_mm", "Quãng đường bò tìm chạm tối đa", "Max Probe Search Distance", 8.0, 1.5, 25.0, 0.1, "mm", addr=444, pin=True),
                    _f_num("probe_fast_feed_mm_min", "Tốc độ tiếp cận dò thô (F_fast)", "Probe Coarse Approach Feed (F_fast)", 480.0, 60.0, 3000.0, 10.0, "mm/min", addr=446, pin=True),
                    _f_num("probe_latch_feed_mm_min", "Tốc độ bò chạm chốt tinh (F_latch)", "Probe Fine Latch Feed (F_latch)", 60.0, 5.0, 300.0, 5.0, "mm/min", addr=448, pin=True),
                ],
            ),
        ],
        jog_config=HmiTouchJogConfig(
            jog_steps_mm=[0.001, 0.01, 0.1, 1.0],
            jog_steps_deg=[0.01, 0.1, 1.0, 5.0],
            slow_feed_mm_min=120.0,
            fast_feed_mm_min=1800.0,
            rotary_slow_deg_min=180.0,
            rotary_fast_deg_min=1080.0,
        ),
    )


def _build_mr_ae20_4axis_profile() -> OperatorHmiProfile:
    presets = [
        HmiQuickPreset(
            preset_id=f"ae20_4ax_d{d:02d}",
            label=_lbl(f"Dao Mặt Đầu Ø{d} mm", f"Ø{d} mm End-Face Mill"),
            badge=f"Ø{d}",
            tool_recipe_id=(
                "6mm_2flute"
                if d <= 6
                else ("10mm_4flute_standard" if d <= 10 else "12mm_4flute_long")
            ),
            parameter_overrides={"diameter_mm": float(d)},
        )
        for d in (4, 6, 8, 10, 12, 16, 20)
    ]
    return OperatorHmiProfile(
        machine_id="mr_ae20_4axis_grinder",
        machine_category="grinder",
        controller_dialect="SMC604-BAS",
        default_language="vi",
        title=_lbl("MR-AE20 4 Trục Đơn Đá — HMI Xưởng", "MR-AE20 4-Axis Single-Wheel — Shop HMI"),
        subtitle=_lbl("Dò LTC0 (IN20) · Mài Mặt Đầu & Xoắn 4 Trục", "LTC0 (IN20) Probe · 4-Axis End-Face & Helical Regrind"),
        default_air_cut_z_offset_mm=20.0,
        default_air_cut_x_retract_mm=15.0,
        quick_presets=presets,
        parameter_groups=[
            HmiParameterGroup(
                group_id="ae20_4ax_recipe",
                label=_lbl("Thông Số Dao & Chế Độ Mài", "Tool Recipe & Grinding Mode"),
                tab_target="recipe",
                fields=[
                    _f_num("diameter_mm", "Đường kính dao (Ø)", "Tool Diameter (Ø)", 10.0, 4.0, 20.0, 0.1, "mm", addr=400),
                    _f_sel(
                        "cycle_mode",
                        "Chế độ chu trình",
                        "Cycle Mode",
                        "endface",
                        [
                            ("endface", "Mài Mặt Đầu Tiêu Chuẩn (12V9)", "Standard End-Face Relief (12V9)"),
                            ("helical_od_gash", "Mài Lưng Xoắn OD + Gash", "Helical OD + End Gash"),
                        ],
                        addr=402,
                    ),
                    _f_num("rough_stock_mm", "Lượng mài sửa", "Regrind Stock", 0.10, 0.00, 1.00, 0.01, "mm", addr=404),
                    _f_num("rough_passes", "Lượt mài thô", "Rough Passes", 2, 0, 12, 1, "pass", addr=406, reg_type="INT32"),
                    _f_num("finish_passes", "Lượt mài tinh", "Finish Passes", 1, 1, 6, 1, "pass", addr=408, reg_type="INT32"),
                    _f_num("cut_feed_mm_min", "Tốc độ ăn dao", "Cut Feedrate", 240.0, 40.0, 900.0, 10.0, "mm/min", addr=410, pin=True),
                    _f_bool("include_setter_probe", "Tự động đối dao IN20 trước khi mài", "Auto IN20 Touch-Off Before Grind", True, coil_addr=100),
                ],
            ),
            HmiParameterGroup(
                group_id="ae20_4ax_cal",
                label=_lbl("Bù Mòn Đá & Hiệu Chuẩn Đầu Dò", "Wheel Wear & Setter Calibration"),
                tab_target="calibration",
                fields=[
                    _f_num("wheel_wear_mm", "Bù mòn bán kính đá", "Radial Wheel Wear", 0.0, 0.0, 12.0, 0.01, "mm", addr=412, pin=True),
                    _f_num("primary_clearance_deg", "Góc sát chính (α1)", "Primary Clearance (α1)", 8.0, 3.0, 18.0, 0.5, "deg", addr=414, pin=True),
                    _f_num("secondary_clearance_deg", "Góc sát phụ (α2)", "Secondary Clearance (α2)", 18.0, 10.0, 30.0, 0.5, "deg", addr=416, pin=True),
                ],
            ),
        ],
    )


def _build_custom_5axis_grinder_profile() -> OperatorHmiProfile:
    presets = [
        HmiQuickPreset(
            preset_id="g5_ball_d06",
            label=_lbl("Dao Cầu Ø6 (R3.0)", "Ø6 Ball-Nose (R3.0)"),
            badge="R3.0",
            tool_recipe_id="6mm_2flute",
            parameter_overrides={"diameter_mm": 6.0, "cycle_mode": "ball_nose"},
        ),
        HmiQuickPreset(
            preset_id="g5_cr_d08",
            label=_lbl("Dao Bo Góc Ø8 R1.0", "Ø8 Corner-Radius R1.0"),
            badge="R1.0",
            tool_recipe_id="10mm_4flute_standard",
            parameter_overrides={"diameter_mm": 8.0, "cycle_mode": "corner_radius", "corner_radius_mm": 1.0},
        ),
        HmiQuickPreset(
            preset_id="g5_cr_d10",
            label=_lbl("Dao Bo Góc Ø10 R1.5", "Ø10 Corner-Radius R1.5"),
            badge="R1.5",
            tool_recipe_id="10mm_4flute_standard",
            parameter_overrides={"diameter_mm": 10.0, "cycle_mode": "corner_radius", "corner_radius_mm": 1.5},
        ),
        HmiQuickPreset(
            preset_id="g5_flute_d10",
            label=_lbl("Tạo Rãnh Từ Phôi Đặc Ø10", "Ø10 Fluting from Solid"),
            badge="FLUTE",
            tool_recipe_id="10mm_4flute_standard",
            parameter_overrides={"diameter_mm": 10.0, "cycle_mode": "fluting_from_solid"},
        ),
        HmiQuickPreset(
            preset_id="g5_full_d12",
            label=_lbl("Chế Tạo Trọn Bộ 2 Đá Ø12", "Ø12 Complete 2-Wheel Tool"),
            badge="T1→T2",
            tool_recipe_id="12mm_4flute_long",
            parameter_overrides={"diameter_mm": 12.0, "cycle_mode": "complete_tool_multiwheel"},
        ),
    ]
    return OperatorHmiProfile(
        machine_id="custom_5axis_xyzbc_grinder",
        machine_category="grinder",
        controller_dialect="SMC606-BAS",
        default_language="vi",
        title=_lbl("Máy Mài CNC 5 Trục XYZBC — HMI Sản Xuất", "5-Axis XYZBC CNC Grinder — Shop HMI"),
        subtitle=_lbl("Dao Cầu · Dao Bo Góc Toroidal · Tạo Rãnh Từ Phôi Đặc (SMC606 PVT)", "Ball-Nose · Toroidal Corner-Radius · Fluting from Solid (SMC606 PVT)"),
        default_air_cut_z_offset_mm=20.0,
        default_air_cut_x_retract_mm=15.0,
        quick_presets=presets,
        parameter_groups=[
            HmiParameterGroup(
                group_id="g5_recipe",
                label=_lbl("Biên Dạng Mũi Dao & Rãnh Xoắn 5 Trục", "5-Axis Nose & Flute Recipe"),
                tab_target="recipe",
                fields=[
                    _f_num("diameter_mm", "Đường kính dao (Ø)", "Tool Diameter (Ø)", 10.0, 4.0, 20.0, 0.1, "mm", addr=400),
                    _f_sel(
                        "cycle_mode",
                        "Chu trình gia công 5 trục",
                        "5-Axis Cycle Mode",
                        "ball_nose",
                        [
                            ("ball_nose", "Dao Phay Cầu (XYZ+B+C)", "5-Axis Ball-Nose End Mill"),
                            ("corner_radius", "Dao Phay Bo Góc (Toroidal)", "5-Axis Corner-Radius (Toroidal)"),
                            ("fluting_from_solid", "Mài Mở Rãnh Từ Phôi Đặc", "Fluting-from-Solid Blank"),
                            ("complete_tool_multiwheel", "Chế Tạo Trọn Bộ 2 Đá (T1→T2)", "Multi-Wheel Complete Manufacturing"),
                        ],
                        addr=402,
                    ),
                    _f_num("corner_radius_mm", "Bán kính bo góc (R)", "Corner Radius (R)", 1.5, 0.5, 4.0, 0.1, "mm", addr=404),
                    _f_num("helix_angle_deg", "Góc xoắn me (β)", "Helix Angle (β)", 35.0, -45.0, 45.0, 0.5, "deg", addr=406),
                    _f_num("target_radial_rake_deg", "Góc trước hướng kính (γ)", "Target Radial Rake (γ)", 10.0, -5.0, 18.0, 0.5, "deg", addr=408, pin=True),
                    _f_num("rough_passes", "Lượt mài thô", "Rough Passes", 1, 0, 10, 1, "pass", addr=410, reg_type="INT32"),
                    _f_bool("include_ball_gash", "Mở rãnh thoát phoi tâm cầu", "Enable Center Ball Gash", True, coil_addr=100),
                ],
            ),
            HmiParameterGroup(
                group_id="g5_cal",
                label=_lbl("Bù Đá T1/T2 & Tốc Độ Cắt", "T1/T2 Wheel Wear & Feed"),
                tab_target="calibration",
                fields=[
                    _f_num("wheel_wear_mm", "Bù mòn Đá T1", "Wheel T1 Radial Wear", 0.0, 0.0, 15.0, 0.01, "mm", addr=412, pin=True),
                    _f_num("relief_wheel_wear_mm", "Bù mòn Đá T2", "Wheel T2 Radial Wear", 0.0, 0.0, 15.0, 0.01, "mm", addr=414, pin=True),
                    _f_num("cut_feed_mm_min", "Tốc độ ăn dao 5 trục", "5-Axis Cut Feedrate", 240.0, 40.0, 1200.0, 10.0, "mm/min", addr=416, pin=True),
                ],
            ),
        ],
    )


def _build_pressbrake_7axis_profile() -> OperatorHmiProfile:
    presets = [
        HmiQuickPreset(
            preset_id="pb_ss400_1p5_90",
            label=_lbl("Thép SS400 1.5mm × 90° (V12)", "SS400 1.5mm × 90° (V12)"),
            badge="1.5mm/90°",
            parameter_overrides={"sheet_thickness_mm": 1.5, "target_bend_angle_deg": 90.0, "v_die_opening_mm": "12"},
        ),
        HmiQuickPreset(
            preset_id="pb_ss400_2p0_90",
            label=_lbl("Thép SS400 2.0mm × 90° (V16)", "SS400 2.0mm × 90° (V16)"),
            badge="2.0mm/90°",
            parameter_overrides={"sheet_thickness_mm": 2.0, "target_bend_angle_deg": 90.0, "v_die_opening_mm": "16"},
        ),
        HmiQuickPreset(
            preset_id="pb_sus304_1p5_90",
            label=_lbl("Inox 304 1.5mm × 90° (V12)", "SUS304 1.5mm × 90° (V12)"),
            badge="SUS 1.5",
            parameter_overrides={"sheet_thickness_mm": 1.5, "target_bend_angle_deg": 90.0, "v_die_opening_mm": "12", "crowning_comp_mm": 0.35},
        ),
        HmiQuickPreset(
            preset_id="pb_al5052_3p0_120",
            label=_lbl("Nhôm 5052 3.0mm × 120° (V24)", "AL5052 3.0mm × 120° (V24)"),
            badge="AL 3.0",
            parameter_overrides={"sheet_thickness_mm": 3.0, "target_bend_angle_deg": 120.0, "v_die_opening_mm": "24"},
        ),
    ]
    return OperatorHmiProfile(
        machine_id="electric_servo_pressbrake_7axis",
        machine_category="pressbrake",
        controller_dialect="SMC606-IEC",
        default_language="vi",
        title=_lbl("Máy Chấn Servo Điện 7 Trục — HMI Vận Hành", "7-Axis All-Electric Servo Pressbrake — Operator HMI"),
        subtitle=_lbl("Đồng Bộ Kép Y1/Y2 · Cữ Sau X/R/Z1/Z2 · Bù Võng CROWN & Rèm AOPD", "Dual Y1/Y2 Sync · X/R/Z1/Z2 Backgauge · CROWN & AOPD Guard"),
        default_air_cut_z_offset_mm=25.0,
        default_air_cut_x_retract_mm=0.0,
        quick_presets=presets,
        parameter_groups=[
            HmiParameterGroup(
                group_id="pb_bend_recipe",
                label=_lbl("Thông Số Tôn, Cối V & Góc Chấn", "Sheet, V-Die & Bend Step"),
                tab_target="recipe",
                fields=[
                    _f_num("sheet_thickness_mm", "Chiều dày tôn (t)", "Sheet Thickness (t)", 2.0, 0.5, 12.0, 0.1, "mm", addr=400),
                    _f_num("target_bend_angle_deg", "Góc chấn mục tiêu", "Target Bend Angle", 90.0, 30.0, 175.0, 0.5, "deg", addr=402),
                    _f_sel(
                        "v_die_opening_mm",
                        "Khẩu độ cối V (mm)",
                        "Lower V-Die Opening (mm)",
                        "16",
                        [
                            ("8", "Cối V8 mm", "V8 mm Die"),
                            ("12", "Cối V12 mm", "V12 mm Die"),
                            ("16", "Cối V16 mm", "V16 mm Die"),
                            ("24", "Cối V24 mm", "V24 mm Die"),
                            ("32", "Cối V32 mm", "V32 mm Die"),
                        ],
                        addr=404,
                    ),
                    _f_num("backgauge_x_mm", "Cữ sau X", "Backgauge X Stop", 120.0, 10.0, 650.0, 0.5, "mm", addr=406),
                    _f_num("dwell_ms", "Thời gian giữ đáy chấn", "Bottom Dwell Time", 250, 0, 5000, 50, "ms", addr=408, reg_type="INT32", pin=True),
                ],
            ),
            HmiParameterGroup(
                group_id="pb_calib_safety",
                label=_lbl("Bù Võng Bàn CROWN & Bảo Vệ Laser AOPD", "Crowning & AOPD Safety"),
                tab_target="calibration",
                fields=[
                    _f_num("crowning_comp_mm", "Độ bù võng CROWN", "Crowning Compensation", 0.20, 0.0, 5.0, 0.02, "mm", addr=410, pin=True),
                    _f_num("mute_offset_mm", "Điểm chuyển tốc độ Mute", "Mute Transition Offset", 4.0, 1.0, 20.0, 0.5, "mm", addr=412, pin=True),
                    _f_bool("aopd_guard_enabled", "Giám sát rèm quang học AOPD", "AOPD Laser Guard Active", True, coil_addr=100, pin=True),
                ],
            ),
        ],
    )


def _build_laser_tube_profile() -> OperatorHmiProfile:
    presets = [
        HmiQuickPreset(
            preset_id="lt_round_40x1p5",
            label=_lbl("Ống Tròn Ø40×1.5 Inox", "Ø40×1.5 SUS Round Tube"),
            badge="Ø40×1.5",
            parameter_overrides={"tube_profile": "round", "tube_outer_mm": 40.0, "wall_thickness_mm": 1.5},
        ),
        HmiQuickPreset(
            preset_id="lt_rect_50x50x2",
            label=_lbl("Ống Hộp 50×50×2.0 Thép", "50×50×2.0 Steel Square Tube"),
            badge="50×50",
            parameter_overrides={"tube_profile": "square", "tube_outer_mm": 50.0, "wall_thickness_mm": 2.0},
        ),
        HmiQuickPreset(
            preset_id="lt_rect_60x40x3",
            label=_lbl("Ống Hộp 60×40×3.0 Thép", "60×40×3.0 Rectangular Tube"),
            badge="60×40",
            parameter_overrides={"tube_profile": "rectangular", "tube_outer_mm": 60.0, "wall_thickness_mm": 3.0},
        ),
        HmiQuickPreset(
            preset_id="lt_round_76x2p5",
            label=_lbl("Ống Tròn Ø76×2.5 Kết Cấu", "Ø76×2.5 Structural Pipe"),
            badge="Ø76",
            parameter_overrides={"tube_profile": "round", "tube_outer_mm": 76.0, "wall_thickness_mm": 2.5},
        ),
    ]
    return OperatorHmiProfile(
        machine_id="laser_tube",
        machine_category="laser_tube",
        controller_dialect="SMC606-IEC",
        default_language="vi",
        title=_lbl("Cắt Ống Laser Sợi Quang A1/A2 — HMI Xưởng", "Fiber Laser Tube Cutter A1/A2 — Shop HMI"),
        subtitle=_lbl("Mâm Cặp Kép Đồng Bộ A1/A2 · Điều Cao Điện Dung ENC5 (0.001 mm)", "Dual Sync Chucks A1/A2 · ENC5 Capacitive Height Control"),
        default_air_cut_z_offset_mm=20.0,
        default_air_cut_x_retract_mm=0.0,
        quick_presets=presets,
        parameter_groups=[
            HmiParameterGroup(
                group_id="lt_recipe",
                label=_lbl("Quy Cách Ống & Chế Độ Cắt Laser", "Tube Spec & Cutting Power"),
                tab_target="recipe",
                fields=[
                    _f_sel(
                        "tube_profile",
                        "Tiết diện ống",
                        "Tube Cross-Section",
                        "round",
                        [
                            ("round", "Ống tròn", "Round Tube"),
                            ("square", "Ống vuông", "Square Tube"),
                            ("rectangular", "Ống chữ nhật", "Rectangular Tube"),
                        ],
                        addr=400,
                    ),
                    _f_num("tube_outer_mm", "Kích thước ngoài ống", "Tube Outer Size", 50.0, 12.0, 160.0, 0.5, "mm", addr=402),
                    _f_num("wall_thickness_mm", "Chiều dày thành ống", "Wall Thickness", 2.0, 0.5, 10.0, 0.1, "mm", addr=404),
                    _f_num("cut_speed_mm_s", "Tốc độ cắt", "Cutting Speed", 45.0, 5.0, 250.0, 1.0, "mm/s", addr=406),
                    _f_num("pierce_delay_ms", "Thời gian đục lỗ", "Pierce Delay", 180, 0, 3000, 20, "ms", addr=408, reg_type="INT32", pin=True),
                ],
            ),
            HmiParameterGroup(
                group_id="lt_cal",
                label=_lbl("Công Suất Nguồn, Khí Trợ Cắt & Đầu Đo ENC5", "Laser Power, Gas & ENC5 Standoff"),
                tab_target="calibration",
                fields=[
                    _f_num("laser_power_pct", "Công suất nguồn Laser", "Laser Power", 75.0, 10.0, 100.0, 1.0, "%", addr=410, pin=True),
                    _f_num("standoff_height_mm", "Khoảng hở bép cắt ENC5", "Nozzle Standoff (ENC5)", 1.0, 0.4, 3.5, 0.05, "mm", addr=412, pin=True),
                    _f_bool("anti_perforation_guard", "Chống bắn xuyên thành ống đối diện", "Opposite-Wall Perforation Guard", True, coil_addr=100, pin=True),
                ],
            ),
        ],
    )


def _build_welder_3p2r_profile() -> OperatorHmiProfile:
    presets = [
        HmiQuickPreset(
            preset_id="wd_fillet_3mm",
            label=_lbl("Hàn Góc T 3mm (MIG Khí Trộn)", "3mm T-Fillet MIG Weld"),
            badge="T-3mm",
            parameter_overrides={"weld_current_a": 145.0, "arc_voltage_v": 19.5, "weave_amplitude_mm": 0.0},
        ),
        HmiQuickPreset(
            preset_id="wd_butt_5mm",
            label=_lbl("Hàn Giáp Mối 5mm", "5mm Butt Joint Weld"),
            badge="Butt-5",
            parameter_overrides={"weld_current_a": 190.0, "arc_voltage_v": 22.0, "weave_amplitude_mm": 1.5},
        ),
        HmiQuickPreset(
            preset_id="wd_weave_8mm",
            label=_lbl("Hàn Dao Động Weave 8mm", "8mm Weave Multi-Pass"),
            badge="Weave",
            parameter_overrides={"weld_current_a": 230.0, "arc_voltage_v": 24.5, "weave_amplitude_mm": 3.5},
        ),
        HmiQuickPreset(
            preset_id="wd_pos_p1",
            label=_lbl("Hàn Vòng Bàn Xoay P1", "P1 Positioner Circumferential"),
            badge="P1-360°",
            parameter_overrides={"weld_current_a": 175.0, "arc_voltage_v": 21.0, "travel_speed_mm_s": 8.0},
        ),
    ]
    return OperatorHmiProfile(
        machine_id="welder_3p2r",
        machine_category="welder_3p2r",
        controller_dialect="SMC606-IEC",
        default_language="vi",
        title=_lbl("Robot Hàn Hồ Quang Gantry 3P2R — HMI Xưởng", "5-DOF 3P2R Gantry Arc Welder — Shop HMI"),
        subtitle=_lbl("X/Y/Z/R/T + Bàn Xoay P1 · Dò Chạm Dây IN20 · Cảnh Báo Xoắn Cáp ±270°", "X/Y/Z/R/T + P1 Positioner · IN20 Wire Touch · ±270° Twist Guard"),
        default_air_cut_z_offset_mm=30.0,
        default_air_cut_x_retract_mm=0.0,
        quick_presets=presets,
        parameter_groups=[
            HmiParameterGroup(
                group_id="wd_recipe",
                label=_lbl("Chế Độ Hàn & Dao Động Mỏ", "Weld Schedule & Weave"),
                tab_target="recipe",
                fields=[
                    _f_sel(
                        "weld_mode",
                        "Chế độ nguồn hàn",
                        "Power Source Mode",
                        "synergic_mig",
                        [
                            ("synergic_mig", "MIG/MAG Synergic", "Synergic MIG/MAG"),
                            ("pulsed_mig", "MIG Xung Ít Bắn Tóe", "Low-Spatter Pulsed MIG"),
                        ],
                        addr=400,
                    ),
                    _f_num("travel_speed_mm_s", "Tốc độ di chuyển mỏ (TCP)", "TCP Travel Speed", 10.0, 2.0, 30.0, 0.5, "mm/s", addr=402),
                    _f_num("weave_amplitude_mm", "Biên độ lắc mỏ Weave", "Weave Amplitude", 1.5, 0.0, 8.0, 0.2, "mm", addr=404),
                    _f_num("gas_preflow_ms", "Thời gian thổi khí trước", "Shielding Gas Pre-Flow", 300, 50, 3000, 50, "ms", addr=406, reg_type="INT32", pin=True),
                    _f_bool("wire_touch_sense_in20", "Dò tìm mối hàn bằng chạm dây IN20", "Enable IN20 Wire Touch-Sensing", True, coil_addr=100),
                ],
            ),
            HmiParameterGroup(
                group_id="wd_cal",
                label=_lbl("Dòng Hàn, Điện Áp & Tầm Với Dây", "Current, Voltage & Stickout"),
                tab_target="calibration",
                fields=[
                    _f_num("weld_current_a", "Dòng điện hàn", "Welding Current", 180.0, 40.0, 350.0, 5.0, "A", addr=408, pin=True),
                    _f_num("arc_voltage_v", "Điện áp hồ quang", "Arc Voltage", 21.5, 14.0, 34.0, 0.2, "V", addr=410, pin=True),
                    _f_num("torch_stickout_mm", "Chiều dài dây nhô (Stickout)", "Wire Stickout", 15.0, 8.0, 25.0, 0.5, "mm", addr=412, pin=True),
                ],
            ),
        ],
    )


def _build_painter_3p2r_profile() -> OperatorHmiProfile:
    presets = [
        HmiQuickPreset(
            preset_id="pt_primer_45",
            label=_lbl("Sơn Lót Epoxy 45 µm", "45 µm Epoxy Primer"),
            badge="45 µm",
            parameter_overrides={"target_film_um": 45.0, "sweep_speed_mm_s": 380.0},
        ),
        HmiQuickPreset(
            preset_id="pt_pu_gloss_60",
            label=_lbl("Sơn Phủ PU Bóng 60 µm", "60 µm PU Gloss Topcoat"),
            badge="60 µm",
            parameter_overrides={"target_film_um": 60.0, "sweep_speed_mm_s": 320.0},
        ),
        HmiQuickPreset(
            preset_id="pt_cabinet_80",
            label=_lbl("Sơn Vỏ Tủ Điện 80 µm", "80 µm Enclosure Heavy Coat"),
            badge="80 µm",
            parameter_overrides={"target_film_um": 80.0, "sweep_speed_mm_s": 260.0},
        ),
        HmiQuickPreset(
            preset_id="pt_turntable_p1",
            label=_lbl("Phun Quanh Bàn Xoay P1", "P1 Turntable 360° Coat"),
            badge="P1",
            parameter_overrides={"target_film_um": 55.0, "gun_standoff_mm": 200.0},
        ),
    ]
    return OperatorHmiProfile(
        machine_id="painter_3p2r",
        machine_category="painter_3p2r",
        controller_dialect="SMC606-IEC",
        default_language="vi",
        title=_lbl("Giàn Phun Sơn Tự Động 3P2R — HMI Buồng Sơn", "5-DOF 3P2R Overhead Spray Painter — Booth HMI"),
        subtitle=_lbl("Bản Đồ Chiều Dày Màng Sơn (µm) · Cảnh Báo Thiếu Sơn / Chảy Sơn", "Film Thickness Heatmap (µm) · Under-Spray & Run-Sag Guard"),
        default_air_cut_z_offset_mm=40.0,
        default_air_cut_x_retract_mm=0.0,
        quick_presets=presets,
        parameter_groups=[
            HmiParameterGroup(
                group_id="pt_recipe",
                label=_lbl("Mục Tiêu Chiều Dày & Tốc Độ Quét Súng", "Target Film & Sweep Recipe"),
                tab_target="recipe",
                fields=[
                    _f_sel(
                        "coating_pattern",
                        "Kiểu quét súng sơn",
                        "Spray Pass Pattern",
                        "raster_xy",
                        [
                            ("raster_xy", "Quét Zíc-zắc Ngang", "Horizontal Raster"),
                            ("rotary_index_p1", "Phối Hợp Bàn Xoay P1", "P1 Turntable Indexing"),
                        ],
                        addr=400,
                    ),
                    _f_num("target_film_um", "Chiều dày màng sơn đích", "Target Film Thickness", 60.0, 20.0, 150.0, 2.0, "um", addr=402),
                    _f_num("gun_standoff_mm", "Khoảng cách súng – bề mặt", "Gun Standoff Distance", 180.0, 100.0, 320.0, 5.0, "mm", addr=404),
                    _f_num("sweep_speed_mm_s", "Tốc độ quét súng", "Gun Sweep Speed", 320.0, 80.0, 800.0, 10.0, "mm/s", addr=406),
                    _f_num("flash_off_s", "Thời gian chờ se mặt", "Flash-Off Time", 30, 0, 600, 5, "s", addr=408, reg_type="INT32", pin=True),
                ],
            ),
            HmiParameterGroup(
                group_id="pt_cal",
                label=_lbl("Áp Khí Xé Sơn, Lưu Lượng & Liên Động Quạt Hút", "Atomizing Air, Flow & Booth Interlock"),
                tab_target="calibration",
                fields=[
                    _f_num("atomizing_air_bar", "Áp suất khí xé sơn", "Atomizing Air Pressure", 3.2, 1.0, 6.5, 0.1, "bar", addr=410, pin=True),
                    _f_num("run_sag_limit_um", "Ngưỡng cảnh báo chảy sơn", "Run-Sag Limit", 110.0, 70.0, 250.0, 5.0, "um", addr=412, pin=True),
                    _f_bool("booth_exhaust_interlock", "Khóa liên động quạt hút buồng sơn", "Booth Exhaust Fan Interlock", True, coil_addr=100, pin=True),
                ],
            ),
        ],
    )


def _build_generic_fallback_profile(manifest: MachineManifest) -> OperatorHmiProfile:
    n_axes = len(manifest.axis_mapping)
    dialect = "SMC604-BAS" if n_axes <= 4 else "SMC606-BAS"
    return OperatorHmiProfile(
        machine_id=manifest.machine_id,
        machine_category=manifest.machine_category,
        controller_dialect=dialect,  # type: ignore[arg-type]
        default_language="vi",
        title=_lbl(f"{manifest.display_name} — HMI Xưởng", f"{manifest.display_name} — Shop HMI"),
        subtitle=_lbl("Cấu Hình Chuẩn Đa Máy MachineSim Studio", "Universal Multi-Machine Operator HMI"),
        default_air_cut_z_offset_mm=20.0,
        default_air_cut_x_retract_mm=15.0,
        quick_presets=[
            HmiQuickPreset(
                preset_id="std_slow",
                label=_lbl("Chế Độ An Toàn Tốc Độ Thấp", "Low-Speed Safe Preset"),
                badge="SAFE",
                parameter_overrides={"feed_override_pct": 50.0},
            ),
            HmiQuickPreset(
                preset_id="std_nom",
                label=_lbl("Chế Độ Sản Xuất 100%", "100% Production Preset"),
                badge="100%",
                parameter_overrides={"feed_override_pct": 100.0},
            ),
            HmiQuickPreset(
                preset_id="std_fine",
                label=_lbl("Chế Độ Tinh 75%", "75% Finish Preset"),
                badge="75%",
                parameter_overrides={"feed_override_pct": 75.0},
            ),
            HmiQuickPreset(
                preset_id="std_verify",
                label=_lbl("Kiểm Chứng Đầu Ca 30%", "30% First-Article Check"),
                badge="30%",
                parameter_overrides={"feed_override_pct": 30.0},
            ),
        ],
        parameter_groups=[
            HmiParameterGroup(
                group_id="gen_recipe",
                label=_lbl("Tham Số Vận Hành", "Operation Parameters"),
                tab_target="recipe",
                fields=[
                    _f_sel(
                        "run_mode",
                        "Chế độ chạy",
                        "Execution Mode",
                        "auto",
                        [("auto", "Tự động", "Automatic"), ("single_block", "Từng câu lệnh", "Single Block")],
                        addr=400,
                    ),
                    _f_num("feed_override_pct", "Hệ số tốc độ tiến dao", "Feedrate Override", 100.0, 10.0, 150.0, 5.0, "%", addr=402),
                    _f_num("repeat_count", "Số chu kỳ lặp", "Cycle Repeat Count", 1, 1, 100, 1, "pcs", addr=404, reg_type="INT32"),
                    _f_bool("dry_run_interlock", "Khóa trục chính khi thử đường chạy", "Spindle Interlock", False, coil_addr=100),
                ],
            ),
            HmiParameterGroup(
                group_id="gen_cal",
                label=_lbl("Hiệu Chuẩn Gốc Tọa Độ", "Work Offset Calibration"),
                tab_target="calibration",
                fields=[
                    _f_num("work_z_shift_mm", "Dịch gốc Z (G54)", "G54 Z Shift", 0.0, -50.0, 50.0, 0.01, "mm", addr=406, pin=True),
                ],
            ),
        ],
    )


def build_default_operator_hmi_profile(manifest: MachineManifest) -> OperatorHmiProfile:
    """Build the canonical `OperatorHmiProfile` for any of the 7 Studio machines or custom manifests."""
    mid = manifest.machine_id
    if mid == "mr_ae20_dualwheel_grinder":
        return _build_mr_ae20_dualwheel_profile()
    if mid == "mr_ae20_4axis_grinder":
        return _build_mr_ae20_4axis_profile()
    if mid == "custom_5axis_xyzbc_grinder":
        return _build_custom_5axis_grinder_profile()
    if mid == "electric_servo_pressbrake_7axis":
        return _build_pressbrake_7axis_profile()
    if mid == "laser_tube":
        return _build_laser_tube_profile()
    if mid == "welder_3p2r":
        return _build_welder_3p2r_profile()
    if mid == "painter_3p2r":
        return _build_painter_3p2r_profile()
    return _build_generic_fallback_profile(manifest)


class HmiDualWheelMicrometerEvaluation(BaseModel):
    """Result of micrometer (`panme`) Dual-Wheel #1/#2 + Spacer calibration & ER32 clearance audit."""

    model_config = ConfigDict(extra="ignore")

    wheel1_nominal_diameter_mm: float
    wheel2_nominal_diameter_mm: float
    wheel1_measured_diameter_mm: float
    wheel2_measured_diameter_mm: float
    wheel1_radial_dress_mm: float
    wheel2_radial_dress_mm: float
    wheel1_effective_radius_mm: float
    wheel2_effective_radius_mm: float
    wheel2_width_mm: float
    spacer_width_mm: float
    wheel1_bevel_angle_deg: float
    min_measured_collet_clearance_mm: float
    collet_clearance_pass: bool
    dressing_calibration: DualWheelDressingCalibration


def evaluate_hmi_dualwheel_micrometer_calibration(
    manifest: MachineManifest,
    *,
    wheel1_measured_diameter_mm: float,
    wheel2_measured_diameter_mm: float,
    wheel2_measured_width_mm: float = 10.0,
    spacer_measured_width_mm: float = 4.5,
    wheel1_bevel_angle_deg: float = 44.53,
    wheel1_nominal_diameter_mm: float = 120.0,
    wheel2_nominal_diameter_mm: float = 125.0,
    min_collet_clearance_mm: float = 2.0,
    tool_recipe: Optional[GrinderToolRecipe] = None,
    check_helical_od_envelope: bool = True,
    machine_dir: Optional[Union[str, Path]] = None,
) -> HmiDualWheelMicrometerEvaluation:
    """Convert shop-floor micrometer (`panme`) outer diameters into `DualWheelDressingCalibration`
    and verify `c_spindle_er32` 3D clearance via `calibrate_dualwheel_pack`.
    """
    w1_meas = float(wheel1_measured_diameter_mm)
    w2_meas = float(wheel2_measured_diameter_mm)
    w1_nom = max(w1_meas, float(wheel1_nominal_diameter_mm))
    w2_nom = max(w2_meas, float(wheel2_nominal_diameter_mm))

    dress1 = round(max(0.0, 0.5 * (w1_nom - w1_meas)), 6)
    dress2 = round(max(0.0, 0.5 * (w2_nom - w2_meas)), 6)

    cal = DualWheelDressingCalibration(
        wheel1_nominal_diameter_mm=w1_nom,
        wheel2_nominal_diameter_mm=w2_nom,
        wheel1_radial_dress_mm=dress1,
        wheel2_radial_dress_mm=dress2,
        wheel2_width_mm=float(wheel2_measured_width_mm),
        wheel1_bevel_angle_deg=float(wheel1_bevel_angle_deg),
        spacer_width_mm=float(spacer_measured_width_mm),
        min_collet_clearance_mm=float(min_collet_clearance_mm),
    )

    resolved_tool = tool_recipe
    if resolved_tool is None:
        lib = load_workspace_tool_recipes()
        if lib:
            seed_tool = next(
                (r for r in lib if r.recipe_id == "10mm_4flute_standard"),
                lib[0],
            )
            req_stickout = 58.0 if check_helical_od_envelope else float(seed_tool.stickout_mm or 38.0)
            resolved_tool = seed_tool.model_copy(update={"stickout_mm": req_stickout})

    res: DualWheelCalibrationResult = calibrate_dualwheel_pack(
        manifest,
        cal,
        tool_recipe=resolved_tool,
        check_helical_od_envelope=check_helical_od_envelope,
        machine_dir=machine_dir,
    )
    if not res.collet_clearance_pass:
        raise ValueError(
            "DUALWHEEL_COLLET_CLEARANCE_VIOLATION: Measured dual-wheel / spacer / stickout "
            f"leaves only {res.min_measured_collet_clearance_mm:.3f} mm clearance to c_spindle_er32 "
            f"(minimum required: {min_collet_clearance_mm:.3f} mm)."
        )

    return HmiDualWheelMicrometerEvaluation(
        wheel1_nominal_diameter_mm=w1_nom,
        wheel2_nominal_diameter_mm=w2_nom,
        wheel1_measured_diameter_mm=w1_meas,
        wheel2_measured_diameter_mm=w2_meas,
        wheel1_radial_dress_mm=dress1,
        wheel2_radial_dress_mm=dress2,
        wheel1_effective_radius_mm=res.wheel1_effective_radius_mm,
        wheel2_effective_radius_mm=res.wheel2_effective_radius_mm,
        wheel2_width_mm=res.wheel2_width_mm,
        spacer_width_mm=res.spacer_width_mm,
        wheel1_bevel_angle_deg=res.wheel1_bevel_angle_deg,
        min_measured_collet_clearance_mm=res.min_measured_collet_clearance_mm,
        collet_clearance_pass=res.collet_clearance_pass,
        dressing_calibration=cal,
    )


def build_mr_ae20_cam_params_from_hmi_values(
    hmi_values: Mapping[str, Any],
    *,
    base_recipe: Optional[GrinderToolRecipe] = None,
) -> Tuple[GrinderToolRecipe, MrAe20DualWheelCamParams]:
    """Translate shop-floor `OperatorHmiProfile` parameter values on `mr_ae20_dualwheel_grinder`
    directly into `(GrinderToolRecipe, MrAe20DualWheelCamParams)` for M17 CAM/PVT synthesis.
    """
    lib = {r.recipe_id: r for r in load_workspace_tool_recipes()}
    diam = float(hmi_values.get("diameter_mm", base_recipe.diameter_mm if base_recipe else 10.0))

    if base_recipe is not None:
        seed = base_recipe
    else:
        best_match = min(
            lib.values(),
            key=lambda r: abs(float(r.diameter_mm) - diam),
        )
        seed = best_match

    flute_mode = str(hmi_values.get("flute_mode", "4_equal"))
    flute_table: Dict[str, List[float]] = {
        "2_equal": [0.0, 180.0],
        "2_unequal": [0.0, 172.0],
        "3_equal": [0.0, 120.0, 240.0],
        "3_unequal": [0.0, 115.0, 235.0],
        "4_equal": [0.0, 90.0, 180.0, 270.0],
        "4_unequal_85_95": [0.0, 85.0, 180.0, 265.0],
        "5_equal": [0.0, 72.0, 144.0, 216.0, 288.0],
        "5_unequal": [0.0, 68.0, 140.0, 214.0, 286.0],
        "6_equal": [0.0, 60.0, 120.0, 180.0, 240.0, 300.0],
        "6_unequal": [0.0, 56.0, 120.0, 176.0, 240.0, 296.0],
    }
    flutes = list(flute_table.get(flute_mode, [0.0, 90.0, 180.0, 270.0]))
    n_flutes = len(flutes)

    raw_mode = str(hmi_values.get("cycle_mode", "endface_only"))
    cycle_mode: MrAe20DualWheelCycleMode = (
        raw_mode  # type: ignore[assignment]
        if raw_mode in ("endface_only", "helical_od_only", "complete_single_setup_regrind")
        else "endface_only"
    )

    helix = float(hmi_values.get("helix_angle_deg", seed.helix_angle_deg))
    default_land_ratio = 0.082 if n_flutes >= 5 else 0.095
    default_land_cap = 0.95 if n_flutes >= 5 else 1.15
    land_w = round(
        float(
            hmi_values.get(
                "primary_land_width_mm",
                max(0.42, min(default_land_cap, default_land_ratio * diam)),
            )
        ),
        4,
    )
    flute_len = round(
        float(
            hmi_values.get(
                "flute_length_mm",
                min(22.0, max(12.0, 1.6 * diam)),
            )
        ),
        3,
    )
    min_safe_stickout = 58.0 if cycle_mode != "endface_only" else 38.0
    default_stickout = round(max(min_safe_stickout, min(85.0, 34.0 + 2.4 * diam)), 3)
    eff_stickout = float(
        hmi_values.get(
            "stickout_mm",
            max(min_safe_stickout, float(base_recipe.stickout_mm or default_stickout))
            if base_recipe is not None
            else default_stickout,
        )
    )

    resolved_prim_deg = float(
        hmi_values.get(
            "primary_clearance_deg",
            8.0 if n_flutes >= 4 else float(seed.primary_clearance_deg),
        )
    )
    resolved_sec_deg = float(
        hmi_values.get(
            "secondary_clearance_deg",
            (18.0 if diam >= 16.0 else 20.0)
            if n_flutes >= 4
            else float(seed.secondary_clearance_deg or 20.0),
        )
    )

    resolved_recipe = GrinderToolRecipe.model_validate(
        {
            **seed.model_dump(mode="python"),
            "diameter_mm": diam,
            "measured_diameter_mm": diam,
            "num_flutes": n_flutes,
            "flute_c_angles_deg": flutes,
            "pitch_mode": "unequal" if "unequal" in flute_mode else "equal",
            "helix_angle_deg": helix,
            "flute_length_mm": flute_len,
            "primary_clearance_deg": resolved_prim_deg,
            "secondary_clearance_deg": resolved_sec_deg,
            "primary_land_width_mm": land_w,
            "stickout_mm": eff_stickout,
        }
    )

    w1_meas = float(hmi_values.get("wheel1_measured_diameter_mm", 120.0))
    w2_meas = float(hmi_values.get("wheel2_measured_diameter_mm", 125.0))
    w1_nom = max(120.0, w1_meas)
    w2_nom = max(125.0, w2_meas)
    w1_wear = round(max(0.0, 0.5 * (w1_nom - w1_meas)), 6)
    w2_wear = round(max(0.0, 0.5 * (w2_nom - w2_meas)), 6)
    w2_width = float(hmi_values.get("wheel2_measured_width_mm", 10.0))
    spacer_w = float(hmi_values.get("spacer_measured_width_mm", 4.5))
    bevel_deg = float(hmi_values.get("wheel1_bevel_angle_deg", 44.53))

    dressing_cal = DualWheelDressingCalibration(
        wheel1_nominal_diameter_mm=w1_nom,
        wheel2_nominal_diameter_mm=w2_nom,
        wheel1_radial_dress_mm=w1_wear,
        wheel2_radial_dress_mm=w2_wear,
        wheel2_width_mm=w2_width,
        wheel1_bevel_angle_deg=bevel_deg,
        spacer_width_mm=spacer_w,
    )

    setter_offset_xyz = (
        float(hmi_values.get("setter_offset_x_mm", 0.0)),
        float(hmi_values.get("setter_offset_y_mm", 0.0)),
        float(hmi_values.get("setter_offset_z_mm", 0.0)),
    )
    latch_feed = float(
        hmi_values.get(
            "probe_latch_feed_mm_min",
            hmi_values.get("probe_feed_mm_min", 60.0),
        )
    )

    cam_params = MrAe20DualWheelCamParams(
        cycle_mode=cycle_mode,
        faceoff_stock_mm=float(hmi_values.get("faceoff_stock_mm", 0.10)),
        verify_all_flutes_integrity=bool(hmi_values.get("verify_all_flutes_integrity", False)),
        dressing_calibration=dressing_cal,
        include_corner_chamfer=bool(hmi_values.get("include_corner_chamfer", False))
        and cycle_mode == "complete_single_setup_regrind",
        chamfer_width_mm=float(hmi_values.get("chamfer_width_mm", 0.35)),
        chamfer_angle_deg=float(hmi_values.get("chamfer_angle_deg", 45.0)),
        wheel1_nominal_diameter_mm=w1_nom,
        wheel2_nominal_diameter_mm=w2_nom,
        wheel1_wear_mm=w1_wear,
        wheel2_wear_mm=w2_wear,
        wheel2_width_mm=w2_width,
        wheel1_bevel_angle_deg=bevel_deg,
        spacer_width_mm=spacer_w,
        setter_offset_xyz_mm=setter_offset_xyz,
        pocket_x_approach_clearance_mm=float(
            hmi_values.get("pocket_x_approach_clearance_mm", 3.5)
        ),
        max_search_distance_mm=float(hmi_values.get("max_search_distance_mm", 8.5)),
        probe_fast_feed_mm_min=float(hmi_values.get("probe_fast_feed_mm_min", 480.0)),
        probe_feed_mm_min=latch_feed,
        rough_stock_mm=float(hmi_values.get("rough_stock_mm", 0.08)),
        rough_passes=int(hmi_values.get("rough_passes", 1)),
        finish_passes=int(hmi_values.get("finish_passes", 1)),
        spark_out_passes=int(hmi_values.get("spark_out_passes", 1)),
        cut_feed_mm_min=float(hmi_values.get("cut_feed_mm_min", 220.0)),
    )
    return resolved_recipe, cam_params
