"""Milestone M18 TDD Suite — Multi-Machine `OperatorHmiProfile` Engine, `PIN` Security,
`Weintek/MCGS` Modbus/IEEE Register Map Export, Safe `Air-Cut Dry-Run` Transform,
`SMC604/606` Cabinet Wiring / Polarity Commissioning Pack (`ReviewOnly=1`) & FastAPI Endpoints.
"""

from __future__ import annotations

import csv
import hashlib
import io
import json
from pathlib import Path
from typing import Dict

from fastapi.testclient import TestClient
from pydantic import ValidationError
import pytest

from machine_sim.cam.mr_ae20_dualwheel_synthesizer import synthesize_mr_ae20_dualwheel_cam
from machine_sim.cam.smc600_basic_post import verify_smc600_basic_source
from machine_sim.cam.smc600_pvt_post import compile_smc600_pvt_package
from machine_sim.certification.workspace_catalog import load_workspace_tool_recipes
from machine_sim.core.manifest_schema import MachineManifest
from machine_sim.hmi import (
    DEFAULT_ENGINEER_PIN,
    AirCutCollisionViolationError,
    AirCutDryRunConfig,
    CommissioningPackConfig,
    HmiModbusRegisterBinding,
    HmiParameterField,
    HmiParameterGroup,
    HmiQuickPreset,
    LocalizedLabel,
    OperatorHmiProfile,
    SoftLimitViolationError,
    build_default_operator_hmi_profile,
    build_mr_ae20_cam_params_from_hmi_values,
    compile_air_cut_dry_run,
    evaluate_hmi_dualwheel_micrometer_calibration,
    export_operator_hmi_register_map,
    generate_smc600_commissioning_pack,
    hash_engineer_pin,
    list_builtin_hmi_machine_ids,
    render_register_map_csv,
    render_register_map_markdown,
    verify_engineer_pin,
)
from machine_sim.server.app import create_app

STUDIO_ROOT = Path(__file__).resolve().parents[2]
MACHINES_DIR = STUDIO_ROOT / "machines"
WORKSPACE_ROOT = STUDIO_ROOT.parent
BENCH_LEDGER_PATH = WORKSPACE_ROOT / "docs" / "evidence" / "smc604-606-bench-status.json"

ALL_SEVEN_MACHINE_IDS = (
    "mr_ae20_dualwheel_grinder",
    "mr_ae20_4axis_grinder",
    "custom_5axis_xyzbc_grinder",
    "electric_servo_pressbrake_7axis",
    "laser_tube",
    "welder_3p2r",
    "painter_3p2r",
)


def _load_manifest(machine_id: str) -> MachineManifest:
    manifest_path = MACHINES_DIR / machine_id / "machine.json"
    return MachineManifest.model_validate_json(manifest_path.read_text(encoding="utf-8"))


def test_m18_all_seven_default_operator_hmi_profiles_and_pin_security() -> None:
    builtin_ids = set(list_builtin_hmi_machine_ids())
    assert builtin_ids == set(ALL_SEVEN_MACHINE_IDS)

    for machine_id in ALL_SEVEN_MACHINE_IDS:
        manifest = _load_manifest(machine_id)
        profile = build_default_operator_hmi_profile(manifest)
        assert profile.machine_id == machine_id
        assert profile.default_language == "vi"
        assert profile.title.label_vi.strip() != ""
        assert profile.title.label_en.strip() != ""
        assert len(profile.quick_presets) >= 4
        assert len(profile.parameter_groups) >= 2
        assert len(profile.jog_config.jog_steps_mm) >= 4
        assert profile.jog_config.jog_steps_mm == [0.001, 0.01, 0.1, 1.0]
        assert profile.jog_config.slow_feed_mm_min < profile.jog_config.fast_feed_mm_min
        assert verify_engineer_pin(DEFAULT_ENGINEER_PIN, profile.engineer_pin_sha256) is True
        assert verify_engineer_pin("0000", profile.engineer_pin_sha256) is False
        assert verify_engineer_pin("", profile.engineer_pin_sha256) is False

        # Every machine profile must include IEEE_FLOAT32, INT32, and COIL register mappings
        reg_types = {
            fld.modbus_register.register_type
            for grp in profile.parameter_groups
            for fld in grp.fields
            if fld.modbus_register is not None
        }
        assert {"IEEE_FLOAT32", "INT32", "COIL"}.issubset(reg_types), (
            f"{machine_id} missing one of IEEE_FLOAT32/INT32/COIL in {reg_types}"
        )

    # Deep verification of mr_ae20_dualwheel_grinder flagship shop-floor profile
    dw_manifest = _load_manifest("mr_ae20_dualwheel_grinder")
    dw_profile = build_default_operator_hmi_profile(dw_manifest)
    preset_diams = [
        float(p.parameter_overrides["diameter_mm"])
        for p in dw_profile.quick_presets
        if "diameter_mm" in p.parameter_overrides
    ]
    assert preset_diams == [4.0, 6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0]

    fields_by_id: Dict[str, HmiParameterField] = {
        fld.field_id: fld
        for grp in dw_profile.parameter_groups
        for fld in grp.fields
    }
    assert "flute_mode" in fields_by_id
    flute_opt_vals = {opt.value for opt in fields_by_id["flute_mode"].options}
    assert {"2_equal", "3_equal", "4_equal", "4_unequal_85_95"}.issubset(flute_opt_vals)

    assert "cycle_mode" in fields_by_id
    cycle_opt_vals = {opt.value for opt in fields_by_id["cycle_mode"].options}
    assert cycle_opt_vals == {
        "endface_only",
        "helical_od_only",
        "complete_single_setup_regrind",
    }

    for cal_fid in (
        "wheel1_measured_diameter_mm",
        "wheel2_measured_diameter_mm",
        "wheel2_measured_width_mm",
        "spacer_measured_width_mm",
    ):
        assert cal_fid in fields_by_id
        assert fields_by_id[cal_fid].requires_pin is True

    # Invalid PIN format checks on hash_engineer_pin
    for bad_pin in ("", "123", "123456789", "20a6", " 2026 "):
        with pytest.raises(ValueError):
            hash_engineer_pin(bad_pin)


def test_m18_operator_hmi_schema_rejects_duplicate_or_overlapping_modbus_and_bad_bounds() -> None:
    manifest = _load_manifest("mr_ae20_dualwheel_grinder")
    base = build_default_operator_hmi_profile(manifest)

    # 1. Adjacent 2-word overlap: IEEE_FLOAT32 at 400 ([400, 401]) + INT32 at 401 ([401, 402])
    raw_overlap = base.model_dump(mode="python")
    raw_overlap["parameter_groups"][0]["fields"][0]["modbus_register"] = {
        "register_type": "IEEE_FLOAT32",
        "address": 400,
    }
    raw_overlap["parameter_groups"][0]["fields"][1]["modbus_register"] = {
        "register_type": "INT32",
        "address": 401,
    }
    with pytest.raises(ValidationError, match="overlap|duplicate"):
        OperatorHmiProfile.model_validate(raw_overlap)

    # 2. Reserved Protocol v1 register collision (IEEE20 = address 20)
    raw_reserved = base.model_dump(mode="python")
    raw_reserved["parameter_groups"][0]["fields"][0]["modbus_register"] = {
        "register_type": "IEEE_FLOAT32",
        "address": 20,
    }
    with pytest.raises(ValidationError, match="reserved|Protocol v1|SMC606"):
        OperatorHmiProfile.model_validate(raw_reserved)

    # 3. Duplicate COIL address
    raw_coil_dup = base.model_dump(mode="python")
    raw_coil_dup["parameter_groups"][0]["fields"].append(
        HmiParameterField(
            field_id="extra_coil_a",
            label=LocalizedLabel(label_vi="Cờ A", label_en="Flag A"),
            field_type="boolean",
            default_value=False,
            modbus_register=HmiModbusRegisterBinding(register_type="COIL", address=150),
        ).model_dump(mode="python")
    )
    raw_coil_dup["parameter_groups"][0]["fields"].append(
        HmiParameterField(
            field_id="extra_coil_b",
            label=LocalizedLabel(label_vi="Cờ B", label_en="Flag B"),
            field_type="boolean",
            default_value=True,
            modbus_register=HmiModbusRegisterBinding(register_type="COIL", address=150),
        ).model_dump(mode="python")
    )
    with pytest.raises(ValidationError, match="COIL|duplicate|overlap"):
        OperatorHmiProfile.model_validate(raw_coil_dup)

    # 4. Invalid min > max on number field
    with pytest.raises(ValidationError):
        HmiParameterField(
            field_id="bad_num",
            label=LocalizedLabel(label_vi="Sai giới hạn", label_en="Bad bounds"),
            field_type="number",
            default_value=10.0,
            min_value=20.0,
            max_value=5.0,
            step=0.1,
            unit="mm",
        )

    # 5. Preset override outside field [min, max]
    raw_bad_preset = base.model_dump(mode="python")
    raw_bad_preset["quick_presets"].append(
        HmiQuickPreset(
            preset_id="preset_d99",
            label=LocalizedLabel(label_vi="Ø99 lỗi", label_en="Ø99 invalid"),
            parameter_overrides={"diameter_mm": 99.0},
        ).model_dump(mode="python")
    )
    with pytest.raises(ValidationError, match="diameter_mm"):
        OperatorHmiProfile.model_validate(raw_bad_preset)


def test_m18_mr_ae20_micrometer_wheel_calibration_and_m17_cam_synthesis_bridge() -> None:
    manifest = _load_manifest("mr_ae20_dualwheel_grinder")
    recipes = {r.recipe_id: r for r in load_workspace_tool_recipes()}
    tool_10 = recipes["10mm_4flute_standard"].model_copy(update={"stickout_mm": 58.0})

    cal_eval = evaluate_hmi_dualwheel_micrometer_calibration(
        manifest,
        wheel1_measured_diameter_mm=119.4,
        wheel2_measured_diameter_mm=124.2,
        wheel2_measured_width_mm=10.0,
        spacer_measured_width_mm=4.5,
        wheel1_bevel_angle_deg=44.53,
        tool_recipe=tool_10,
        machine_dir=MACHINES_DIR / "mr_ae20_dualwheel_grinder",
    )
    assert cal_eval.collet_clearance_pass is True
    assert cal_eval.min_measured_collet_clearance_mm >= 2.0
    assert abs(cal_eval.wheel1_radial_dress_mm - 0.30) < 1e-6
    assert abs(cal_eval.wheel2_radial_dress_mm - 0.40) < 1e-6

    # Unsafe over-dressed wheel + short stickout must reject with collet clearance error
    short_tool = tool_10.model_copy(update={"stickout_mm": 18.0})
    with pytest.raises(ValueError, match="DUALWHEEL_COLLET_CLEARANCE_VIOLATION|hub radius"):
        evaluate_hmi_dualwheel_micrometer_calibration(
            manifest,
            wheel1_measured_diameter_mm=118.0,
            wheel2_measured_diameter_mm=122.0,
            wheel2_measured_width_mm=10.0,
            spacer_measured_width_mm=4.5,
            tool_recipe=short_tool,
            machine_dir=MACHINES_DIR / "mr_ae20_dualwheel_grinder",
        )

    # Bridge HMI values -> M17 complete_single_setup_regrind + PVT synthesis
    hmi_values = {
        "diameter_mm": 10.0,
        "flute_mode": "4_equal",
        "cycle_mode": "complete_single_setup_regrind",
        "helix_angle_deg": 35.0,
        "include_corner_chamfer": True,
        "chamfer_width_mm": 0.35,
        "chamfer_angle_deg": 45.0,
        "rough_stock_mm": 0.08,
        "rough_passes": 0,
        "finish_passes": 1,
        "spark_out_passes": 0,
        "cut_feed_mm_min": 220.0,
        "verify_all_flutes_integrity": False,
        "wheel1_measured_diameter_mm": 119.6,
        "wheel2_measured_diameter_mm": 124.4,
        "wheel2_measured_width_mm": 10.0,
        "spacer_measured_width_mm": 4.5,
    }
    resolved_recipe, cam_params = build_mr_ae20_cam_params_from_hmi_values(
        hmi_values, base_recipe=tool_10
    )
    syn = synthesize_mr_ae20_dualwheel_cam(
        manifest,
        resolved_recipe,
        params=cam_params,
        machine_dir=MACHINES_DIR / "mr_ae20_dualwheel_grinder",
    )
    assert syn.certification.verdict == "PASS"
    pvt_pkg = compile_smc600_pvt_package(
        syn.motion_plan, syn.certification, allow_live_hardware=False
    )
    assert pvt_pkg.static_audit.audit_pass is True
    assert pvt_pkg.kinematic_audit.audit_pass is True


def test_m18_weintek_mcgs_modbus_ieee_register_map_export_json_csv_md() -> None:
    for machine_id in (
        "mr_ae20_dualwheel_grinder",
        "custom_5axis_xyzbc_grinder",
        "electric_servo_pressbrake_7axis",
    ):
        manifest = _load_manifest(machine_id)
        profile = build_default_operator_hmi_profile(manifest)
        reg_doc = export_operator_hmi_register_map(profile, manifest=manifest)
        assert reg_doc.machine_id == machine_id
        assert reg_doc.zero_overlap_verified is True

        # Must contain exact Protocol v1 registers: REG0, REG1, IEEE20..36, REG200..210, IEEE50..56, BIT0
        smc_symbols = {e.smc_basic_symbol for e in reg_doc.entries}
        for required_sym in (
            "modbus_reg(0)",
            "modbus_reg(1)",
            "modbus_ieee(20)",
            "modbus_ieee(22)",
            "modbus_ieee(24)",
            "modbus_ieee(26)",
            "modbus_ieee(30)",
            "modbus_ieee(32)",
            "modbus_ieee(34)",
            "modbus_ieee(36)",
            "modbus_reg(200)",
            "modbus_reg(201)",
            "modbus_reg(202)",
            "modbus_reg(203)",
            "modbus_reg(204)",
            "modbus_reg(208)",
            "modbus_ieee(50)",
            "modbus_ieee(56)",
            "modbus_bit(0)",
        ):
            assert required_sym in smc_symbols, f"Missing {required_sym} in {machine_id} register map"

        csv_text = render_register_map_csv(reg_doc)
        rows = list(csv.DictReader(io.StringIO(csv_text)))
        assert len(rows) == len(reg_doc.entries)
        assert all(r["weintek_address_1based"].startswith(("4x_", "0x_")) for r in rows)
        assert all(r["mcgs_address_1based"][0] in ("4", "0") for r in rows)

        md_text = render_register_map_markdown(reg_doc)
        assert "Weintek" in md_text and "MCGS" in md_text
        assert "Command 4" in md_text or "command 4" in md_text.lower()


def test_m18_air_cut_safe_offset_transform_3d_nc_basic_and_pvt_plus_soft_limit_guard() -> None:
    manifest = _load_manifest("mr_ae20_dualwheel_grinder")
    recipes = {r.recipe_id: r for r in load_workspace_tool_recipes()}
    tool_10 = recipes["10mm_4flute_standard"]

    # Synthesize both an endface_only run (BASIC) and helical complete run (PVT)
    _, cam_endface = build_mr_ae20_cam_params_from_hmi_values(
        {
            "diameter_mm": 10.0,
            "flute_mode": "4_equal",
            "cycle_mode": "endface_only",
            "rough_passes": 0,
            "finish_passes": 1,
            "spark_out_passes": 0,
        },
        base_recipe=tool_10,
    )
    syn_ef = synthesize_mr_ae20_dualwheel_cam(
        manifest,
        tool_10,
        params=cam_endface,
        machine_dir=MACHINES_DIR / "mr_ae20_dualwheel_grinder",
    )
    assert syn_ef.certification.verdict == "PASS"

    air_ef = compile_air_cut_dry_run(
        manifest=syn_ef.effective_manifest,
        motion_plan=syn_ef.motion_plan,
        certification_report=syn_ef.certification,
        gcode_text=syn_ef.gcode_text,
        workpiece_solid=syn_ef.initial_workpiece_solid,
        config=AirCutDryRunConfig(
            air_cut_z_offset_mm=15.0,
            air_cut_x_retract_mm=20.0,
            force_spindle_off=True,
        ),
        machine_dir=MACHINES_DIR / "mr_ae20_dualwheel_grinder",
        allow_live_hardware=False,
    )
    assert air_ef.review_only == 1
    assert air_ef.allow_live_hardware is False
    assert air_ef.soft_limits_pass is True
    assert air_ef.critical_collision_count == 0
    assert air_ef.workpiece_contact_count == 0
    assert air_ef.collet_collision_count == 0
    assert air_ef.setter_collision_count == 0
    assert air_ef.min_clearance_mm > 5.0
    assert all(not f.spindle_on for f in air_ef.frames)
    assert all(not seg.spindle_on and not seg.arm_probe for seg in air_ef.air_cut_plan.segments)
    assert "M3" not in [
        ln.split("(")[0].strip() for ln in air_ef.air_cut_gcode.splitlines()
    ]
    assert air_ef.basic_package is not None
    assert air_ef.basic_package.static_audit.audit_pass is True

    # Helical OD PVT Air-Cut
    _, cam_hel = build_mr_ae20_cam_params_from_hmi_values(
        {
            "diameter_mm": 10.0,
            "flute_mode": "4_equal",
            "cycle_mode": "helical_od_only",
            "rough_passes": 0,
            "finish_passes": 1,
            "spark_out_passes": 0,
        },
        base_recipe=tool_10,
    )
    syn_hel = synthesize_mr_ae20_dualwheel_cam(
        manifest,
        tool_10,
        params=cam_hel,
        machine_dir=MACHINES_DIR / "mr_ae20_dualwheel_grinder",
    )
    air_hel = compile_air_cut_dry_run(
        manifest=syn_hel.effective_manifest,
        motion_plan=syn_hel.motion_plan,
        certification_report=syn_hel.certification,
        gcode_text=syn_hel.gcode_text,
        workpiece_solid=syn_hel.initial_workpiece_solid,
        config=AirCutDryRunConfig(
            air_cut_z_offset_mm=0.0,
            air_cut_x_retract_mm=55.0,
            force_spindle_off=True,
        ),
        machine_dir=MACHINES_DIR / "mr_ae20_dualwheel_grinder",
        allow_live_hardware=False,
    )
    assert air_hel.soft_limits_pass is True
    assert air_hel.critical_collision_count == 0
    assert air_hel.workpiece_contact_count == 0
    assert air_hel.pvt_package is not None
    assert air_hel.pvt_package.static_audit.audit_pass is True
    assert air_hel.pvt_package.kinematic_audit.audit_pass is True
    assert air_hel.pvt_package.kinematic_audit.max_overshoot == 0.0

    # Negative guards: live hardware forbidden, insufficient offset rejected, soft-limit excursion rejected
    with pytest.raises(PermissionError):
        compile_air_cut_dry_run(
            manifest=syn_ef.effective_manifest,
            motion_plan=syn_ef.motion_plan,
            certification_report=syn_ef.certification,
            gcode_text=syn_ef.gcode_text,
            allow_live_hardware=True,
        )

    with pytest.raises(ValueError, match="15.0"):
        AirCutDryRunConfig(air_cut_z_offset_mm=5.0, air_cut_x_retract_mm=0.0)

    with pytest.raises(SoftLimitViolationError, match="Z"):
        compile_air_cut_dry_run(
            manifest=syn_ef.effective_manifest,
            motion_plan=syn_ef.motion_plan,
            certification_report=syn_ef.certification,
            gcode_text=syn_ef.gcode_text,
            config=AirCutDryRunConfig(
                air_cut_z_offset_mm=50.0,  # Station 1 Z=40 + 50 = 90 > +85 soft limit!
                air_cut_x_retract_mm=15.0,
            ),
            allow_live_hardware=False,
        )


def test_m18_commissioning_self_test_pack_basic_audit_and_loopback_sil_qualification() -> None:
    bench_before = BENCH_LEDGER_PATH.read_bytes()

    for machine_id, expected_family, expected_pins in (
        ("mr_ae20_dualwheel_grinder", "SMC604-BAS", [20, 21]),
        ("custom_5axis_xyzbc_grinder", "SMC606-BAS", [20]),
    ):
        manifest = _load_manifest(machine_id)
        pack = generate_smc600_commissioning_pack(
            manifest,
            config=CommissioningPackConfig(
                linear_jog_test_mm=1.0,
                rotary_jog_test_deg=5.0,
            ),
            machine_dir=MACHINES_DIR / machine_id,
            allow_live_hardware=False,
        )
        assert pack.review_only == 1
        assert pack.allow_live_hardware is False
        assert pack.controller_family == expected_family
        assert [s.input_no for s in pack.tested_sensors] == expected_pins
        assert len(pack.tested_axes) == 4  # axes 0..3 sequential self-test

        # Re-audit .bas independently against 1,014 PE SDK symbols & BASIC arities
        audit = verify_smc600_basic_source(
            pack.basic_source, controller_family=pack.controller_family
        )
        assert audit.audit_pass is True, audit.all_errors
        assert audit.sdk_export_count == 1014
        assert audit.review_only_locked is True
        assert "SMCReadInBit" in audit.verified_smc_symbols
        assert "SMCPmoveUnit" in audit.verified_smc_symbols

        # 127.0.0.1 loopback SIL qualification must pass 100% including fault-injection checks
        assert pack.sil_report.qualification_status == "SIL_SIMULATED_PASS"
        assert pack.sil_report.hardware_connected is False
        assert pack.sil_report.sensor_idle_and_tap_pass is True
        assert pack.sil_report.stuck_and_inverted_polarity_detected is True
        assert pack.sil_report.axis_jog_and_return_pass is True
        assert pack.sil_report.max_return_position_residual <= 1e-6
        assert "IN20" in pack.checklist_markdown
        assert "+1.0" in pack.checklist_markdown or "+1" in pack.checklist_markdown
        parsed_json = json.loads(pack.checklist_json)
        assert parsed_json["review_only"] == 1
        assert parsed_json["sil_qualification_status"] == "SIL_SIMULATED_PASS"

    # Negative guards
    manifest_dw = _load_manifest("mr_ae20_dualwheel_grinder")
    with pytest.raises(PermissionError):
        generate_smc600_commissioning_pack(manifest_dw, allow_live_hardware=True)

    with pytest.raises(SoftLimitViolationError):
        generate_smc600_commissioning_pack(
            manifest_dw,
            config=CommissioningPackConfig(linear_jog_test_mm=30.0, rotary_jog_test_deg=5.0),
            allow_live_hardware=False,
        )

    # Confirm physical bench ledger outside studio is 100% untouched
    assert BENCH_LEDGER_PATH.read_bytes() == bench_before


def test_m18_fastapi_operator_hmi_register_map_and_commissioning_endpoints() -> None:
    ae20_4axis_path = MACHINES_DIR / "mr_ae20_4axis_grinder" / "machine.json"
    ae20_dw_path = MACHINES_DIR / "mr_ae20_dualwheel_grinder" / "machine.json"
    sha_4axis_before = hashlib.sha256(ae20_4axis_path.read_bytes()).hexdigest()
    sha_dw_before = hashlib.sha256(ae20_dw_path.read_bytes()).hexdigest()

    client = TestClient(create_app())

    # 1. GET /api/machines/{id}/operator-hmi across all 7/7 machines
    for mid in ALL_SEVEN_MACHINE_IDS:
        r = client.get(f"/api/machines/{mid}/operator-hmi")
        assert r.status_code == 200, r.text
        body = r.json()
        assert body["machine_id"] == mid
        assert body["default_language"] == "vi"

    # 2. PIN verify endpoint
    r_ok = client.post(
        "/api/machines/mr_ae20_dualwheel_grinder/operator-hmi/verify-pin",
        json={"pin": DEFAULT_ENGINEER_PIN},
    )
    assert r_ok.status_code == 200 and r_ok.json()["valid"] is True

    r_bad_pin = client.post(
        "/api/machines/mr_ae20_dualwheel_grinder/operator-hmi/verify-pin",
        json={"pin": "9999"},
    )
    assert r_bad_pin.status_code == 200 and r_bad_pin.json()["valid"] is False

    # 3. PUT /api/machines/{id}/operator-hmi rejects wrong PIN (403) & invalid Modbus overlap (400/422)
    orig_profile = client.get("/api/machines/mr_ae20_dualwheel_grinder/operator-hmi").json()
    r_forbidden = client.put(
        "/api/machines/mr_ae20_dualwheel_grinder/operator-hmi",
        json={"profile": orig_profile, "engineer_pin": "1111", "persist": False},
    )
    assert r_forbidden.status_code == 403

    bad_mod_profile = json.loads(json.dumps(orig_profile))
    bad_mod_profile["parameter_groups"][0]["fields"][0]["modbus_register"] = {
        "register_type": "IEEE_FLOAT32",
        "address": 500,
    }
    bad_mod_profile["parameter_groups"][0]["fields"][1]["modbus_register"] = {
        "register_type": "INT32",
        "address": 501,
    }
    r_overlap = client.put(
        "/api/machines/mr_ae20_dualwheel_grinder/operator-hmi",
        json={
            "profile": bad_mod_profile,
            "engineer_pin": DEFAULT_ENGINEER_PIN,
            "persist": False,
        },
    )
    assert r_overlap.status_code in (400, 422)

    # Valid update: hide first preset, toggle requires_pin, change PIN to '5678'
    edited_profile = json.loads(json.dumps(orig_profile))
    edited_profile["quick_presets"][0]["visible"] = False
    edited_profile["parameter_groups"][0]["fields"][0]["requires_pin"] = True
    r_put = client.put(
        "/api/machines/mr_ae20_dualwheel_grinder/operator-hmi",
        json={
            "profile": edited_profile,
            "engineer_pin": DEFAULT_ENGINEER_PIN,
            "new_engineer_pin": "5678",
            "persist": False,
        },
    )
    assert r_put.status_code == 200, r_put.text
    updated = r_put.json()["profile"]
    assert updated["quick_presets"][0]["visible"] is False
    assert updated["parameter_groups"][0]["fields"][0]["requires_pin"] is True
    assert verify_engineer_pin("5678", updated["engineer_pin_sha256"]) is True

    # Reset back to default using new PIN '5678'
    r_reset = client.post(
        "/api/machines/mr_ae20_dualwheel_grinder/operator-hmi/reset-default",
        json={"engineer_pin": "5678", "persist": False},
    )
    assert r_reset.status_code == 200
    assert r_reset.json()["profile"]["quick_presets"][0]["visible"] is True

    # 4. Register map export endpoints (json | csv | markdown)
    for fmt, expected_ct in (
        ("json", "application/json"),
        ("csv", "text/csv"),
        ("markdown", "text/markdown"),
    ):
        r_map = client.get(
            f"/api/machines/mr_ae20_dualwheel_grinder/operator-hmi/register-map/{fmt}"
        )
        assert r_map.status_code == 200, r_map.text
        assert expected_ct in r_map.headers["content-type"]
        assert len(r_map.content) > 100

    # 5. Dual-wheel micrometer calibration endpoint
    r_cal_403 = client.post(
        "/api/machines/mr_ae20_dualwheel_grinder/operator-hmi/calibrate-wheels",
        json={
            "engineer_pin": "0000",
            "wheel1_measured_diameter_mm": 119.5,
            "wheel2_measured_diameter_mm": 124.5,
            "wheel2_measured_width_mm": 10.0,
            "spacer_measured_width_mm": 4.5,
        },
    )
    assert r_cal_403.status_code == 403

    r_cal_ok = client.post(
        "/api/machines/mr_ae20_dualwheel_grinder/operator-hmi/calibrate-wheels",
        json={
            "engineer_pin": DEFAULT_ENGINEER_PIN,
            "wheel1_measured_diameter_mm": 119.5,
            "wheel2_measured_diameter_mm": 124.5,
            "wheel2_measured_width_mm": 10.0,
            "spacer_measured_width_mm": 4.5,
        },
    )
    assert r_cal_ok.status_code == 200, r_cal_ok.text
    assert r_cal_ok.json()["collet_clearance_pass"] is True

    # 6. Commissioning & Air-Cut endpoint
    r_live_403 = client.post(
        "/api/machines/mr_ae20_dualwheel_grinder/commissioning/generate",
        json={"allow_live_hardware": True},
    )
    assert r_live_403.status_code == 403

    # Synthesize a fast certified CAM run first so Air-Cut can also transform the cached run
    r_syn = client.post(
        "/api/machines/mr_ae20_dualwheel_grinder/cam/synthesize-mr-ae20-dualwheel",
        json={
            "tool_recipe_id": "10mm_4flute_standard",
            "cycle_mode": "endface_only",
            "rough_passes": 0,
            "finish_passes": 1,
            "spark_out_passes": 0,
            "include_smc600_package": False,
        },
    )
    assert r_syn.status_code == 200

    r_comm_bad_lim = client.post(
        "/api/machines/mr_ae20_dualwheel_grinder/commissioning/generate",
        json={
            "air_cut_enabled": True,
            "air_cut_z_offset_mm": 55.0,
            "air_cut_x_retract_mm": 15.0,
        },
    )
    assert r_comm_bad_lim.status_code == 400

    r_comm = client.post(
        "/api/machines/mr_ae20_dualwheel_grinder/commissioning/generate",
        json={
            "air_cut_enabled": True,
            "air_cut_z_offset_mm": 15.0,
            "air_cut_x_retract_mm": 20.0,
            "force_spindle_off": True,
            "sync_air_cut_to_session": True,
        },
    )
    assert r_comm.status_code == 200, r_comm.text
    comm_body = r_comm.json()
    assert comm_body["review_only"] == 1
    assert comm_body["allow_live_hardware"] is False
    assert comm_body["commissioning_pack"]["sil_qualification_status"] == "SIL_SIMULATED_PASS"
    assert comm_body["air_cut_summary"]["soft_limits_pass"] is True
    assert comm_body["air_cut_summary"]["critical_collision_count"] == 0

    for art in ("bas", "checklist_md", "checklist_json", "air_cut_nc", "air_cut_bas"):
        r_dl = client.get(
            f"/api/machines/mr_ae20_dualwheel_grinder/commissioning/latest/{art}"
        )
        assert r_dl.status_code == 200, f"Failed downloading {art}: {r_dl.text}"
        assert len(r_dl.content) > 40

    # Frozen machine manifests must remain 100% byte-identical
    assert hashlib.sha256(ae20_4axis_path.read_bytes()).hexdigest() == sha_4axis_before
    assert hashlib.sha256(ae20_dw_path.read_bytes()).hexdigest() == sha_dw_before
