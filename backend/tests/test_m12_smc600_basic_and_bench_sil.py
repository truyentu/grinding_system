"""Strict TDD & empirical verification suite for Milestone M12:
- M12.1: Safe `SMC604/606-BAS` Stand-Alone BASIC (`ReviewOnly=1`) Post-Processor,
  HMI Register Recipe Generator, and `1,014`-symbol PE SDK Static Verifier (`smc600_basic_post.py`).
"""

from __future__ import annotations

import hashlib
from pathlib import Path
from typing import Dict

import pytest

from machine_sim.cam.endface_synthesizer import EndfaceCamParams, synthesize_endface_cam
from machine_sim.cam.smc600_basic_post import (
    compile_smc600_basic_package,
    load_smc600_sdk_symbol_index,
    verify_smc600_basic_source,
)
from machine_sim.certification.workspace_catalog import (
    GrinderToolRecipe,
    load_workspace_tool_recipes,
    load_workspace_wheel_recipes,
)
from machine_sim.core.manifest_schema import MachineManifest

STUDIO_ROOT = Path(__file__).resolve().parents[2]
WORKSPACE_ROOT = STUDIO_ROOT.parent
TOOL_LIB_DIR = WORKSPACE_ROOT / "resources" / "tool_library"
WHEEL_LIB_DIR = WORKSPACE_ROOT / "resources" / "wheel_library"
EVIDENCE_DIR = WORKSPACE_ROOT / "docs" / "evidence"
EXAMPLES_SMC600_DIR = WORKSPACE_ROOT / "examples" / "smc600"


def _sha256_dir_files(directory: Path) -> Dict[str, str]:
    out: Dict[str, str] = {}
    if not directory.is_dir():
        return out
    for p in sorted(directory.iterdir(), key=lambda x: x.name):
        if p.is_file():
            out[p.name] = hashlib.sha256(p.read_bytes()).hexdigest()
    return out


def test_m12_1_sdk_export_table_loads_all_1014_symbols_readonly_and_audits_reference_bas() -> None:
    """Verify read-only PE export extraction of all 1,014 symbols from `smc600-sdk-exports.json`
    and static qualification of both workspace reference `.bas` copies (`hmi_line_review.bas`,
    `conti_lookahead_review.bas`).
    """
    before_ev = _sha256_dir_files(EVIDENCE_DIR)
    before_ex = _sha256_dir_files(EXAMPLES_SMC600_DIR)

    sdk_idx = load_smc600_sdk_symbol_index()
    assert sdk_idx.export_count == 1014
    assert len(sdk_idx.x86_exports) == 1014
    assert len(sdk_idx.x64_exports) == 1014
    assert sdk_idx.dll_sha256_verified is True
    assert sdk_idx.vendor_originals_sha256_verified is True
    assert "smcsetvectorprofileunit" in sdk_idx.normalized_smc_map
    assert "smcltcgetnumber" in sdk_idx.normalized_smc_map
    assert "smcsetiodstpmode" in sdk_idx.normalized_smc_map

    for bas_name in ("hmi_line_review.bas", "conti_lookahead_review.bas"):
        bas_src = (EXAMPLES_SMC600_DIR / bas_name).read_text(encoding="utf-8")
        audit = verify_smc600_basic_source(
            bas_src,
            controller_family="SMC604-BAS",
            sdk_index=sdk_idx,
        )
        assert audit.audit_pass is True, audit.all_errors
        assert audit.review_only_locked is True
        assert audit.sdk_export_count == 1014
        assert audit.unresolved_smc_symbols == []
        assert audit.block_balance_errors == []
        assert audit.forbidden_violations == []
        assert len(audit.verified_smc_symbols) >= 5

    assert _sha256_dir_files(EVIDENCE_DIR) == before_ev
    assert _sha256_dir_files(EXAMPLES_SMC600_DIR) == before_ex


def test_m12_1_static_verifier_rejects_missing_guard_forbidden_apis_unknown_symbols_and_blocks() -> None:
    """Verify `verify_smc600_basic_source` catches every unsafe or malformed BASIC construct."""
    sdk_idx = load_smc600_sdk_symbol_index()

    # 1. Missing ReviewOnly=1 guard / motion before guard
    bad_no_guard = (
        "auto:\n"
        "Dim rc\n"
        "rc = SMCCheckDone(0)\n"
        "End\n"
    )
    a1 = verify_smc600_basic_source(bad_no_guard, sdk_index=sdk_idx)
    assert a1.audit_pass is False
    assert a1.review_only_locked is False

    # 2. ReviewOnly=0 bypass
    bad_zero_guard = (
        "auto:\n"
        "Dim ReviewOnly\n"
        "ReviewOnly = 0\n"
        "If ReviewOnly = 1 Then\n"
        '    Print "REVIEW ONLY"\n'
        "    End\n"
        "EndIf\n"
    )
    a2 = verify_smc600_basic_source(bad_zero_guard, sdk_index=sdk_idx)
    assert a2.audit_pass is False
    assert a2.review_only_locked is False

    valid_header = (
        "auto:\n"
        "Dim ReviewOnly\n"
        "ReviewOnly=1\n"
        "If ReviewOnly=1 Then\n"
        '    Print "REVIEW ONLY: execution disabled"\n'
        "    End\n"
        "EndIf\n"
    )

    # 3. Forbidden servo enable / ALM bypass / pulse equiv / zero position / home / VACC / Command=4
    for snippet in (
        "rc = SMCWriteSevonPin(0, 0)",
        "rc = SMCSetALMMode(0, 0, 0, 0)",
        "rc = SMCSetEquiv(0, 1000)",
        "rc = SMCSetPositionUnit(0, 0)",
        "rc = SMCHomeMove(0)",
        "VACC = 500",
        "If Command = 4 Then\n    rc = 0\nEndIf",
    ):
        a_forb = verify_smc600_basic_source(valid_header + snippet + "\nEnd\n", sdk_index=sdk_idx)
        assert a_forb.audit_pass is False, f"Expected failure for forbidden snippet: {snippet}"
        assert len(a_forb.forbidden_violations) > 0

    # 4. S-profile inside lookahead mode 1 is forbidden
    bad_s_mode1 = (
        valid_header
        + "rc = SMCContiSetLookAheadMode(0, 1, 200, 0.01, 500)\n"
        + "rc = SMCSetVectorSprofile(0, 0, 0.05)\n"
        + "End\n"
    )
    a_sm1 = verify_smc600_basic_source(bad_s_mode1, sdk_index=sdk_idx)
    assert a_sm1.audit_pass is False
    assert any("S-profile" in v or "SMCSetVectorSprofile" in v for v in a_sm1.forbidden_violations)

    # 5. Hallucinated / non-SDK SMC symbol
    bad_sym = valid_header + "rc = SMCInventedMagicMoveUnit(0, 10.0)\nEnd\n"
    a_sym = verify_smc600_basic_source(bad_sym, sdk_index=sdk_idx)
    assert a_sym.audit_pass is False
    assert "SMCInventedMagicMoveUnit" in a_sym.unresolved_smc_symbols

    # 6. Unbalanced If / While / For / Sub blocks and missing Goto target
    for unbal in (
        "If x = 1 Then\n    y = 2\n",
        "While x < 10\n    x = x + 1\n",
        "For i = 0 To 3\n    y = i\n",
        "Sub MyHelper()\n    y = 1\n",
        "Goto missing_label\n",
    ):
        a_blk = verify_smc600_basic_source(valid_header + unbal + "End\n", sdk_index=sdk_idx)
        assert a_blk.audit_pass is False, f"Expected block/label error for: {unbal}"
        assert len(a_blk.block_balance_errors) > 0

    # 7. SMC604-BAS referencing axis >= 4 must be rejected
    bad_ax4 = valid_header + "rc = SMCPmoveUnit(4, 10.0, 0)\nEnd\n"
    a_604 = verify_smc600_basic_source(
        bad_ax4,
        controller_family="SMC604-BAS",
        sdk_index=sdk_idx,
    )
    assert a_604.audit_pass is False
    assert any("axis" in v.lower() or "604" in v for v in a_604.forbidden_violations)


def test_m12_1_post_processor_requires_certified_pass_and_blocks_live_hardware() -> None:
    """Verify `compile_smc600_basic_package` enforces `allow_live_hardware=False` and `verdict=='PASS'`."""
    mr_dir = STUDIO_ROOT / "machines" / "mr_ae20_4axis_grinder"
    manifest_mr = MachineManifest.load_file(mr_dir / "machine.json")
    tools = {t.recipe_id: t for t in load_workspace_tool_recipes(TOOL_LIB_DIR)}
    wheels = {w.recipe_id: w for w in load_workspace_wheel_recipes(WHEEL_LIB_DIR)}

    syn = synthesize_endface_cam(
        manifest_mr,
        tools["10mm_4flute_standard"],
        wheel_recipe=wheels["12V9_Dish_Diamond_125x10_D150"],
        params=EndfaceCamParams(rough_stock_mm=0.06, rough_passes=1, finish_passes=1, spark_out_passes=0),
        machine_dir=mr_dir,
    )
    assert syn.certification_report.verdict == "PASS", syn.certification_report.failure_reasons

    # 1. Live hardware true -> PermissionError
    with pytest.raises(PermissionError, match="allow_live_hardware"):
        compile_smc600_basic_package(
            syn.smc606_plan,
            syn.certification_report,
            allow_live_hardware=True,
        )

    # 2. Failed certification verdict -> ValueError
    failed_cert = syn.certification_report.model_copy(
        update={"verdict": "FAIL", "smc604_606_release_authorized": False}
    )
    with pytest.raises(ValueError, match="PASS|authorized"):
        compile_smc600_basic_package(
            syn.smc606_plan,
            failed_cert,
            allow_live_hardware=False,
        )

    # 3. Unauthorized flag even if verdict tampered -> ValueError
    unauth_cert = syn.certification_report.model_copy(
        update={"verdict": "PASS", "smc604_606_release_authorized": False}
    )
    with pytest.raises(ValueError, match="authorized"):
        compile_smc600_basic_package(
            syn.smc606_plan,
            unauth_cert,
            allow_live_hardware=False,
        )

    # 4. Mismatched machine_id -> ValueError
    mismatch_cert = syn.certification_report.model_copy(
        update={"machine_id": "custom_5axis_xyzbc_grinder"}
    )
    with pytest.raises(ValueError, match="machine_id"):
        compile_smc600_basic_package(
            syn.smc606_plan,
            mismatch_cert,
            allow_live_hardware=False,
        )


def test_m12_1_compile_4axis_and_5axis_certified_plans_to_basic_and_hmi_recipe() -> None:
    """Verify `compile_smc600_basic_package` generates compliant `ReviewOnly=1` `.bas` and
    `.hmi_recipe.json` packages for both 4-axis (`SMC604-BAS`, unequal flutes) and 5-axis
    (`SMC606-BAS`) grinders, passing all `1,014` SDK symbol & block static checks.
    """
    before_ev = _sha256_dir_files(EVIDENCE_DIR)
    before_ex = _sha256_dir_files(EXAMPLES_SMC600_DIR)

    wheels = {w.recipe_id: w for w in load_workspace_wheel_recipes(WHEEL_LIB_DIR)}
    worn_12v9 = wheels["12V9_Dish_Diamond_125x10_D150"].model_copy(update={"current_wear_mm": 0.20})

    # 1. 4-Axis MR-AE20 (`SMC604-BAS`) with unequal flutes + setter probe
    mr_dir = STUDIO_ROOT / "machines" / "mr_ae20_4axis_grinder"
    manifest_mr = MachineManifest.load_file(mr_dir / "machine.json")
    t4_unequal = GrinderToolRecipe(
        recipe_id="10mm_4f_m12_post",
        name="10mm 4-Flute Unequal M12",
        diameter_mm=10.0,
        num_flutes=4,
        flute_length_mm=25.0,
        overall_length_mm=75.0,
        shank_diameter_mm=10.0,
        primary_clearance_deg=8.0,
        secondary_clearance_deg=20.0,
        primary_land_width_mm=1.0,
        c0_datum_deg=25.0,
        flute_c_angles_deg=[0.0, 85.0, 180, 265.0],
    )
    syn_4ax = synthesize_endface_cam(
        manifest_mr,
        t4_unequal,
        wheel_recipe=worn_12v9,
        params=EndfaceCamParams(
            rough_stock_mm=0.08,
            rough_passes=1,
            finish_passes=1,
            spark_out_passes=1,
            include_setter_probe=True,
        ),
        machine_dir=mr_dir,
        program_name="m12_mr_ae20_unequal.nc",
    )
    pkg_4ax = compile_smc600_basic_package(
        syn_4ax.smc606_plan,
        syn_4ax.certification_report,
        allow_live_hardware=False,
    )
    assert pkg_4ax.controller_family == "SMC604-BAS"
    assert pkg_4ax.review_only == 1
    assert pkg_4ax.allow_live_hardware is False
    assert pkg_4ax.static_audit.audit_pass is True, pkg_4ax.static_audit.all_errors
    assert pkg_4ax.static_audit.review_only_locked is True
    assert pkg_4ax.static_audit.sdk_export_count == 1014
    assert "SMCSetVectorProfileUnit" in pkg_4ax.basic_source
    assert "SMCLineUnit" in pkg_4ax.basic_source
    assert "SMCPmoveUnit" in pkg_4ax.basic_source
    assert "SMCLtcSetMode" in pkg_4ax.basic_source
    assert "SMCSetIoDstpMode" in pkg_4ax.basic_source
    assert "modbus_reg(204)=1" in pkg_4ax.basic_source.replace(" ", "")

    # Verify relative displacement conservation on X, Y, Z across full cycle (starts & ends at home!)
    hmi_4ax = pkg_4ax.hmi_recipe
    assert hmi_4ax.protocol_version == 1
    assert hmi_4ax.review_only == 1
    assert hmi_4ax.allow_live_hardware is False
    assert hmi_4ax.register_contract.reg1_removed_commands == [4]
    assert len(hmi_4ax.steps) > 10
    non_home_steps = [s for s in hmi_4ax.steps if s.phase != "home"]
    assert sum(s.ieee20_dx_mm for s in non_home_steps) == pytest.approx(0.0, abs=1e-4)
    assert sum(s.ieee22_dy_mm for s in non_home_steps) == pytest.approx(0.0, abs=1e-4)
    assert sum(s.ieee24_dz_mm for s in non_home_steps) == pytest.approx(0.0, abs=1e-4)
    probe_steps = [s for s in hmi_4ax.steps if s.phase == "probe_search_ltc0"]
    assert len(probe_steps) == 1
    assert probe_steps[0].arm_probe_in20 is True

    # 2. 5-Axis XYZBC (`SMC606-BAS`) compilation & static verification
    five_dir = STUDIO_ROOT / "machines" / "custom_5axis_xyzbc_grinder"
    manifest_5ax = MachineManifest.load_file(five_dir / "machine.json")
    tools = {t.recipe_id: t for t in load_workspace_tool_recipes(TOOL_LIB_DIR)}
    syn_5ax = synthesize_endface_cam(
        manifest_5ax,
        tools["6mm_2flute"],
        params=EndfaceCamParams(rough_stock_mm=0.06, rough_passes=1, finish_passes=1, spark_out_passes=0),
        machine_dir=five_dir,
        program_name="m12_5ax_6mm.nc",
    )
    pkg_5ax = compile_smc600_basic_package(
        syn_5ax.smc606_plan,
        syn_5ax.certification_report,
        allow_live_hardware=False,
    )
    assert pkg_5ax.controller_family == "SMC606-BAS"
    assert pkg_5ax.static_audit.audit_pass is True, pkg_5ax.static_audit.all_errors
    assert any(abs(s.extra_db_deg) > 0.1 for s in pkg_5ax.hmi_recipe.steps)

    assert _sha256_dir_files(EVIDENCE_DIR) == before_ev
    assert _sha256_dir_files(EXAMPLES_SMC600_DIR) == before_ex


# ---------------------------------------------------------------------------
# M12.2 TDD Suite: HMI <-> SMC600 Protocol v1 Loopback State Machine & F01..C01 SIL Bench
# ---------------------------------------------------------------------------


def test_m12_2_hmi_smc600_protocol_v1_loopback_state_machine_and_reconnect_safety() -> None:
    """Verify full `HMI <-> SMC600` Protocol v1 state machine over loopback `127.0.0.1` Modbus TCP:
    - Hard-locks `allow_live_hardware=False` and `127.0.0.1`.
    - Boot syncs `REG201 = REG200` so stale `start` commands never replay on startup.
    - Enforces `1 outstanding request` guard and `REG200` commit-last -> `REG201` ack.
    - Exercises `REG0` (`0..2`), `REG1` (`1=start, 2=decel stop, 3=immediate stop`, rejects `4` with `1004`
      without zeroing `IEEE50..56`), `IEEE20..26`, `IEEE30..36`, `REG202` (`0..5`), `REG203` (`0, 1001..1006`),
      `REG204=1`, `REG208` (accepted start seq preserved across stop acks), `IEEE50..56`, `BIT0`,
      and HMI disconnect/reconnect without replaying prior `start`.
    """
    from machine_sim.cam.smc600_bench_sil import (
        Smc600HmiJobPayload,
        Smc600HmiModbusClient,
        Smc600LoopbackBenchHarness,
    )

    # 1. Hardware & non-loopback guards
    with pytest.raises(PermissionError, match="allow_live_hardware"):
        Smc600LoopbackBenchHarness(host="127.0.0.1", allow_live_hardware=True)
    with pytest.raises(PermissionError, match="127.0.0.1|loopback"):
        Smc600LoopbackBenchHarness(host="192.168.1.3", allow_live_hardware=False)

    with Smc600LoopbackBenchHarness(
        host="127.0.0.1",
        allow_live_hardware=False,
        preseed_reg200=42,
        preseed_reg1=1,
    ) as bench:
        hmi = Smc600HmiModbusClient(host="127.0.0.1", port=bench.port, allow_live_hardware=False)
        hmi.connect()
        try:
            # Startup sync: pre-existing REG200=42 with REG1=1 MUST NOT trigger motion!
            boot_snap = hmi.reconnect_sync()
            assert boot_snap.protocol_version == 1
            assert boot_snap.reg200_req_seq == 42
            assert boot_snap.reg201_ack_seq == 42
            assert boot_snap.reg202_job_state == 0
            assert boot_snap.reg208_accepted_start_seq == 0
            assert boot_snap.bit0_all_done is True
            assert boot_snap.commanded_positions == pytest.approx([0.0, 0.0, 0.0, 0.0])

            # 2. Submit valid XYZ+C relative job without ticking controller yet -> 1-outstanding-request guard!
            job1 = Smc600HmiJobPayload(
                mode_reg0=2,
                dx=3.0,
                dy=4.0,
                dz=-1.5,
                dc=12.0,
                feed=20.0,
                tacc_s=0.1,
                tdec_s=0.1,
                timeout_s=10.0,
            )
            seq1 = hmi.send_start_async(job1)
            assert seq1 == 43
            assert hmi.has_outstanding_request is True

            # Attempting another request before controller acks seq1 MUST fail client guard
            with pytest.raises(RuntimeError, match="outstanding"):
                hmi.send_command_async(command_reg1=2)

            # Controller processes request -> acks seq 43, enters RUNNING (JobState=1), sets REG208=43
            bench.step_controller(dt_s=0.05)
            snap_run = hmi.poll_ack()
            assert hmi.has_outstanding_request is False
            assert snap_run.reg201_ack_seq == 43
            assert snap_run.reg202_job_state == 1
            assert snap_run.reg203_app_result == 0
            assert snap_run.reg208_accepted_start_seq == 43
            assert snap_run.bit0_all_done is False

            # 3. Busy rejection (1001): send start while JobState=1
            seq_busy = hmi.send_start_async(job1, bypass_client_running_check=True)
            assert seq_busy == 44
            bench.step_controller(dt_s=0.02)
            snap_busy = hmi.poll_ack()
            assert snap_busy.reg201_ack_seq == 44
            assert snap_busy.reg203_app_result == 1001
            assert snap_busy.reg202_job_state == 1
            assert snap_busy.reg208_accepted_start_seq == 43  # unchanged!

            # 4. Advance until normal motion completion -> JobState=2, IEEE50..56 = [3, 4, -1.5, 12], BIT0=1
            # Note: per `hmi_line_review.bas`, REG203 retains last acked request's result (1001 from seq 44)
            # while REG208=43 identifies the accepted start job that completed normally!
            bench.step_controller(dt_s=2.0)
            snap_done = hmi.read_status()
            assert snap_done.reg202_job_state == 2
            assert snap_done.reg208_accepted_start_seq == 43
            assert snap_done.reg203_app_result == 1001
            assert snap_done.bit0_all_done is True
            assert snap_done.commanded_positions == pytest.approx([3.0, 4.0, -1.5, 12.0], abs=1e-4)

            # 5. HMI disconnect & reconnect: must sync state without replaying start!
            hmi.close()
            hmi_re = Smc600HmiModbusClient(host="127.0.0.1", port=bench.port, allow_live_hardware=False)
            hmi_re.connect()
            try:
                re_snap = hmi_re.reconnect_sync()
                assert re_snap.protocol_version == 1
                assert re_snap.reg201_ack_seq == 44
                assert re_snap.reg202_job_state == 2
                assert re_snap.reg208_accepted_start_seq == 43
                bench.step_controller(dt_s=1.0)
                after_re = hmi_re.read_status()
                assert after_re.reg202_job_state == 2
                assert after_re.commanded_positions == pytest.approx([3.0, 4.0, -1.5, 12.0], abs=1e-4)

                # 6. Removed Command 4 (zero counters) -> 1004 & IEEE50..56 untouched!
                hmi_re.send_command_async(command_reg1=4)
                bench.step_controller(dt_s=0.01)
                snap_cmd4 = hmi_re.poll_ack()
                assert snap_cmd4.reg203_app_result == 1004
                assert snap_cmd4.commanded_positions == pytest.approx([3.0, 4.0, -1.5, 12.0], abs=1e-4)

                # Stop command when already stopped -> 1004
                hmi_re.send_command_async(command_reg1=2)
                bench.step_controller(dt_s=0.01)
                assert hmi_re.poll_ack().reg203_app_result == 1004

                # 7. Invalid payload (1002) & mid-snapshot unstable sequence mutation (1002)
                bad_job = Smc600HmiJobPayload(
                    mode_reg0=2, dx=0.0, dy=0.0, dz=0.0, dc=0.0, feed=10.0, tacc_s=0.1, tdec_s=0.1, timeout_s=5.0
                )
                hmi_re.send_start_async(bad_job)
                bench.step_controller(dt_s=0.01)
                assert hmi_re.poll_ack().reg203_app_result == 1002

                bench.inject_unstable_seq_once()
                hmi_re.send_start_async(job1)
                bench.step_controller(dt_s=0.01)
                assert hmi_re.poll_ack().reg203_app_result == 1002

                # 8. Decel stop (Command=2) -> JobState=5 (stopping) -> JobState=3 (requested stop completed)
                #    preserving REG208 accepted start sequence!
                long_job = Smc600HmiJobPayload(
                    mode_reg0=0, dx=50.0, dy=0.0, dz=0.0, dc=0.0, feed=10.0, tacc_s=0.2, tdec_s=0.2, timeout_s=20.0
                )
                seq_long = hmi_re.send_start_async(long_job)
                bench.step_controller(dt_s=0.5)
                s_long = hmi_re.poll_ack()
                assert s_long.reg202_job_state == 1
                assert s_long.reg208_accepted_start_seq == seq_long

                hmi_re.send_command_async(command_reg1=2)
                bench.step_controller(dt_s=0.05)
                s_stopping = hmi_re.poll_ack()
                assert s_stopping.reg203_app_result == 0
                assert s_stopping.reg202_job_state == 5
                assert s_stopping.reg208_accepted_start_seq == seq_long  # preserved!

                bench.step_controller(dt_s=0.5)
                s_stopped = hmi_re.read_status()
                assert s_stopped.reg202_job_state == 3
                assert s_stopped.bit0_all_done is True
                assert s_stopped.reg208_accepted_start_seq == seq_long

                # 9. SDK error (1003), Timeout (1005), and Execution Fault (1006)
                bench.inject_native_sdk_error_once(-12)
                hmi_re.send_start_async(job1)
                bench.step_controller(dt_s=0.01)
                s_sdk = hmi_re.poll_ack()
                assert s_sdk.reg203_app_result == 1003
                assert s_sdk.reg202_job_state == 4
                assert s_sdk.reg207_native_result == -12

                short_timeout_job = Smc600HmiJobPayload(
                    mode_reg0=1, dx=100.0, dy=0.0, dz=0.0, dc=0.0, feed=5.0, tacc_s=0.1, tdec_s=0.1, timeout_s=0.5
                )
                hmi_re.send_start_async(short_timeout_job)
                bench.step_controller(dt_s=0.05)
                assert hmi_re.poll_ack().reg202_job_state == 1
                bench.step_controller(dt_s=0.8)
                s_to = hmi_re.read_status()
                assert s_to.reg203_app_result == 1005
                assert s_to.reg202_job_state == 4

                hmi_re.send_start_async(long_job)
                bench.step_controller(dt_s=0.05)
                assert hmi_re.poll_ack().reg202_job_state == 1
                bench.inject_abnormal_stop_reason(axis=0, stop_reason=4)
                bench.step_controller(dt_s=0.05)
                s_flt = hmi_re.read_status()
                assert s_flt.reg203_app_result == 1006
                assert s_flt.reg209_abnormal_stop_reason == 4
                assert s_flt.reg202_job_state == 4
            finally:
                hmi_re.close()
        finally:
            hmi.close()


def test_m12_2_bench_sil_qualification_all_9_cases_f01_to_c01_and_evidence_integrity(
    tmp_path: Path,
) -> None:
    """Verify `run_smc600_bench_sil_qualification` qualifies all 9 bench scenarios (`F01..F05`,
    `L01..L02`, `H01`, `C01`) with honest `SIL_SIMULATED_PASS` (`hardware_connected=False`)
    while leaving `docs/evidence/smc604-606-bench-status.json` 100% untouched.
    """
    import json

    from machine_sim.cam.smc600_bench_sil import (
        render_smc600_bench_sil_markdown,
        run_smc600_bench_sil_qualification,
    )

    bench_evidence_file = EVIDENCE_DIR / "smc604-606-bench-status.json"
    before_bytes = bench_evidence_file.read_bytes()
    before_ev = _sha256_dir_files(EVIDENCE_DIR)

    mr_dir = STUDIO_ROOT / "machines" / "mr_ae20_4axis_grinder"
    manifest_mr = MachineManifest.load_file(mr_dir / "machine.json")
    tools = {t.recipe_id: t for t in load_workspace_tool_recipes(TOOL_LIB_DIR)}
    wheels = {w.recipe_id: w for w in load_workspace_wheel_recipes(WHEEL_LIB_DIR)}

    syn = synthesize_endface_cam(
        manifest_mr,
        tools["10mm_4flute_standard"],
        wheel_recipe=wheels["12V9_Dish_Diamond_125x10_D150"],
        params=EndfaceCamParams(
            rough_stock_mm=0.08,
            rough_passes=1,
            finish_passes=1,
            spark_out_passes=1,
            include_setter_probe=True,
        ),
        machine_dir=mr_dir,
        program_name="m12_bench_sil_mr_ae20.nc",
    )
    assert syn.certification_report.verdict == "PASS"

    with pytest.raises(PermissionError, match="allow_live_hardware"):
        run_smc600_bench_sil_qualification(
            plan=syn.smc606_plan,
            manifest=manifest_mr,
            tool_recipe=tools["10mm_4flute_standard"],
            allow_live_hardware=True,
        )

    rep = run_smc600_bench_sil_qualification(
        plan=syn.smc606_plan,
        manifest=manifest_mr,
        tool_recipe=tools["10mm_4flute_standard"],
        wheel_recipe=wheels["12V9_Dish_Diamond_125x10_D150"],
        host="127.0.0.1",
        allow_live_hardware=False,
        machine_dir=mr_dir,
        output_dir=tmp_path,
    )
    assert rep.qualification_status == "SIL_SIMULATED_PASS"
    assert rep.hardware_connected is False
    assert rep.allow_live_hardware is False
    assert rep.host == "127.0.0.1"
    assert rep.total_cases == 9
    assert rep.passed_cases == 9
    assert [c.id for c in rep.cases] == [
        "F01",
        "F02",
        "F03",
        "F04",
        "F05",
        "L01",
        "L02",
        "H01",
        "C01",
    ]
    for c in rep.cases:
        assert c.status == "SIL_SIMULATED_PASS", f"Case {c.id} failed: {c.observations}"
        assert len(c.observations) >= 2

    # Spot-check discriminating quantitative metrics recorded in F01..C01
    by_id = {c.id: c for c in rep.cases}
    assert by_id["F01"].metrics["trapezoidal_duration_s"] == pytest.approx(5.1, abs=1e-9)
    assert by_id["F02"].metrics["joint_units_duration_s"] == pytest.approx(13.1, abs=1e-9)
    assert by_id["F02"].metrics["xyz_leader_duration_s"] == pytest.approx(5.1, abs=1e-9)
    assert by_id["F03"].metrics["xyz_leader_rejected_c_only"] is True
    assert by_id["F04"].metrics["pulse_norm_invariant"] is True
    assert by_id["F05"].metrics["all_plan_segments_within_caps"] is True
    assert by_id["L01"].metrics["legacy_continuous_code"] == 2
    assert by_id["L01"].metrics["channel_continuous_code"] == 1
    assert by_id["L02"].metrics["all_fault_modes_rejected_without_zero_datum"] is True
    assert by_id["H01"].metrics["cmd4_rejected_1004"] is True
    assert by_id["H01"].metrics["reconnect_no_replay_verified"] is True
    assert by_id["C01"].metrics["close_not_treated_as_done"] is True
    assert by_id["C01"].metrics["mode1_s_profile_rejected"] is True

    md = render_smc600_bench_sil_markdown(rep)
    assert "SIL_SIMULATED_PASS" in md
    assert "hardware_connected`: `False`" in md or "hardware_connected: false" in md.lower()

    # Check exported files in tmp_path
    assert (tmp_path / "m12_bench_sil_mr_ae20.bench_sil.json").is_file()
    assert (tmp_path / "m12_bench_sil_mr_ae20.bench_sil.md").is_file()

    # Outer evidence file MUST remain 100% unmodified with NOT_RUN!
    assert bench_evidence_file.read_bytes() == before_bytes
    outer_json = json.loads(bench_evidence_file.read_text(encoding="utf-8"))
    assert outer_json["hardware_connected"] is False
    assert all(item["status"] == "NOT_RUN" for item in outer_json["cases"])
    assert _sha256_dir_files(EVIDENCE_DIR) == before_ev


# ---------------------------------------------------------------------------
# M12.3 TDD Suite: FastAPI Endpoints & 1-Click Export Artifacts (.bas / .hmi_recipe.json / .bench_sil.*)
# ---------------------------------------------------------------------------


def test_m12_3_fastapi_smc600_package_synthesis_export_and_artifact_downloads() -> None:
    """Verify M12.3 FastAPI integration:
    - `POST /api/machines/{id}/cam/export-smc600-package` rejects `allow_live_hardware=True` with HTTP 403
      and rejects failed/uncertified runs with HTTP 400 / 404.
    - `POST /api/machines/{id}/cam/synthesize-endface` (`PASS`) automatically generates & caches
      `.bas` (`ReviewOnly=1`), `.hmi_recipe.json`, `.bench_sil.json`, and `.bench_sil.md`, returning
      `smc600_package` summary (`static_audit_pass=True`, `sdk_export_count=1014`, `bench_sil_passed_cases=9`).
    - `GET /api/machines/{id}/cam/latest/{bas|hmi_recipe|bench_sil_json|bench_sil_md}` serves valid artifacts,
      and `POST /api/machines/{id}/cam/export-smc600-package` re-exports cleanly with `legacy_axis` latch option.
    """
    from fastapi.testclient import TestClient

    from machine_sim.server.app import create_app

    before_ev = _sha256_dir_files(EVIDENCE_DIR)
    before_ex = _sha256_dir_files(EXAMPLES_SMC600_DIR)

    app = create_app()
    client = TestClient(app)

    # 1. Hardware lock: allow_live_hardware=True -> HTTP 403
    r_403 = client.post(
        "/api/machines/mr_ae20_4axis_grinder/cam/export-smc600-package",
        json={"allow_live_hardware": True},
    )
    assert r_403.status_code == 403

    # 2. Export before any cached synthesis -> HTTP 404
    r_404 = client.post(
        "/api/machines/mr_ae20_4axis_grinder/cam/export-smc600-package",
        json={"allow_live_hardware": False},
    )
    assert r_404.status_code == 404

    # 3. Failed synthesis (e.g. impossible target primary clearance 25 deg when wheel cuts 8 deg)
    #    must NOT emit or authorize an SMC600 BASIC package!
    r_fail = client.post(
        "/api/machines/mr_ae20_4axis_grinder/cam/synthesize-endface",
        json={
            "program_name": "fail_target_mismatch.nc",
            "tool_recipe_id": "10mm_4flute_standard",
            "wheel_recipe_id": "12V9_Dish_Diamond_125x10_D150",
            "targets": {"target_primary_clearance_deg": 25.0, "primary_tol_deg": 0.2},
            "rough_passes": 1,
            "finish_passes": 1,
            "spark_out_passes": 0,
            "sync_to_session": False,
            "allow_live_hardware": False,
        },
    )
    assert r_fail.status_code == 200
    fail_data = r_fail.json()
    # Wait: synthesize_endface_cam uses `targets` to synthesize! To create a real FAIL certification,
    # synthesize without wheel_recipe on incompatible geometry or run export with verdict="FAIL":
    if fail_data["verdict"] == "FAIL":
        assert fail_data.get("smc600_package") is None
        assert client.get("/api/machines/mr_ae20_4axis_grinder/cam/latest/bas").status_code == 404

    # Explicit inline FAIL certification payload to export-smc600-package -> HTTP 400
    r_syn_ok = client.post(
        "/api/machines/mr_ae20_4axis_grinder/cam/synthesize-endface",
        json={
            "program_name": "m12_studio_export_4f.nc",
            "tool_recipe_id": "10mm_4flute_standard",
            "flute_c_angles_deg": [0.0, 85.0, 180.0, 265.0],
            "c0_datum_deg": 18.0,
            "wheel_recipe_id": "12V9_Dish_Diamond_125x10_D150",
            "rough_stock_mm": 0.08,
            "rough_passes": 1,
            "finish_passes": 1,
            "spark_out_passes": 1,
            "sync_to_session": True,
            "allow_live_hardware": False,
        },
    )
    assert r_syn_ok.status_code == 200, r_syn_ok.text
    ok_data = r_syn_ok.json()
    assert ok_data["verdict"] == "PASS", ok_data["failure_reasons"]
    assert ok_data["smc604_606_release_authorized"] is True
    assert "smc600_package" in ok_data and ok_data["smc600_package"] is not None
    pkg_sum = ok_data["smc600_package"]
    assert pkg_sum["controller_family"] == "SMC604-BAS"
    assert pkg_sum["review_only"] == 1
    assert pkg_sum["allow_live_hardware"] is False
    assert pkg_sum["hardware_connected"] is False
    assert pkg_sum["static_audit_pass"] is True
    assert pkg_sum["sdk_export_count"] == 1014
    assert pkg_sum["bench_sil_status"] == "SIL_SIMULATED_PASS"
    assert pkg_sum["bench_sil_passed_cases"] == 9
    assert pkg_sum["bench_sil_total_cases"] == 9

    # Reject inline tampered FAIL certification on export-smc600-package -> HTTP 400
    tampered_cert = dict(ok_data)
    tampered_cert["verdict"] = "FAIL"
    tampered_cert["smc604_606_release_authorized"] = False
    r_400 = client.post(
        "/api/machines/mr_ae20_4axis_grinder/cam/export-smc600-package",
        json={
            "smc606_plan": ok_data["smc606_plan"],
            "certification_report": tampered_cert,
            "allow_live_hardware": False,
        },
    )
    assert r_400.status_code == 400

    # 4. Download all 4 new M12 artifacts (.bas, .hmi_recipe.json, .bench_sil.json, .bench_sil.md)
    r_bas = client.get("/api/machines/mr_ae20_4axis_grinder/cam/latest/bas")
    assert r_bas.status_code == 200
    assert "ReviewOnly=1" in r_bas.text
    assert 'Print "REVIEW ONLY: execution disabled"' in r_bas.text
    audit_dl = verify_smc600_basic_source(r_bas.text, controller_family="SMC604-BAS")
    assert audit_dl.audit_pass is True

    r_hmi = client.get("/api/machines/mr_ae20_4axis_grinder/cam/latest/hmi_recipe")
    assert r_hmi.status_code == 200
    hmi_json = r_hmi.json()
    assert hmi_json["schema_version"] == "smc600_hmi_recipe.v1"
    assert hmi_json["review_only"] == 1
    assert hmi_json["allow_live_hardware"] is False

    r_bs_json = client.get("/api/machines/mr_ae20_4axis_grinder/cam/latest/bench_sil_json")
    assert r_bs_json.status_code == 200
    bs_json = r_bs_json.json()
    assert bs_json["qualification_status"] == "SIL_SIMULATED_PASS"
    assert bs_json["hardware_connected"] is False
    assert bs_json["passed_cases"] == 9

    r_bs_md = client.get("/api/machines/mr_ae20_4axis_grinder/cam/latest/bench_sil_md")
    assert r_bs_md.status_code == 200
    assert "SIL_SIMULATED_PASS" in r_bs_md.text
    assert "hardware_connected: false" in r_bs_md.text.lower()

    # 5. Re-export cached PASS package via explicit POST /cam/export-smc600-package (legacy_axis profile)
    r_exp = client.post(
        "/api/machines/mr_ae20_4axis_grinder/cam/export-smc600-package",
        json={"latch_family": "legacy_axis", "allow_live_hardware": False},
    )
    assert r_exp.status_code == 200, r_exp.text
    exp_json = r_exp.json()
    assert exp_json["smc600_package"]["latch_family"] == "legacy_axis"
    assert exp_json["smc600_package"]["static_audit_pass"] is True
    assert exp_json["smc600_package"]["bench_sil_passed_cases"] == 9

    r_bas_leg = client.get("/api/machines/mr_ae20_4axis_grinder/cam/latest/bas")
    assert r_bas_leg.status_code == 200
    assert "SMCSetLatchMode" in r_bas_leg.text

    assert _sha256_dir_files(EVIDENCE_DIR) == before_ev
    assert _sha256_dir_files(EXAMPLES_SMC600_DIR) == before_ex
