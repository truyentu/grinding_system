"""Strict TDD tests for Leadshine SMC606-IEC Live SIL/HIL Bridge (Milestone M4.3).

Grounded in `smc606 docs/SMC606_IEC_CAPABILITY_GUIDE.md` (§1.1, §3.1 #4/#6/#13, §4.9):
- Safety guard: rejects non-loopback IP (`192.168.1.3`) with `PermissionError` when
  `allow_live_hardware=False`.
- Genuine pure-stdlib Modbus TCP MBAP framing (`FC01`/`FC03`/`FC15`/`FC16`) AND
  Raw TCP newline-delimited JSON against a real localhost `MockSMC606SoftPLC` socket server.
- Full 10-step SIL cycle (Home -> C0 -> Align -> Probe IN20 -> Retract ->
  4-Flute Grind at C = 0, 90, 180, 270 deg -> Retract) over BOTH Modbus TCP and Raw TCP:
  - Verifies `IN20_Probe` coil (`M0`) latches `True` on contact and writes exact
    `< 0.1 um` latched `q(t*)` back into `DR[10..15]` (`30020..30031`).
  - Verifies mean and median core step latency `<= 2.0 ms/frame`.
- Hard-limit interlock per §3.1 #4: exceeding `EL+` or `EL-` on any axis asserts BOTH
  per-axis limit coils (`M4..M9` / `M10..M15`) AND `M1 = GroupStopInterlock`.
- Background 50 Hz loop `start()`/`stop()` and `get_status()` wire format parity.
"""

from __future__ import annotations

import statistics
import time
from pathlib import Path
from typing import Dict, List, Tuple

import pytest

from machine_sim.core.geometry_builder import build_link_solid, build_workpiece_blank_solid
from machine_sim.core.manifest_schema import MachineManifest
from machine_sim.drivers.smc606_bridge import (
    ModbusTcpClient,
    MockSMC606SoftPLC,
    SMC606_LiveBridgeDriver,
    SMC606RegisterMap,
    is_loopback_host,
)

STUDIO_ROOT = Path(__file__).resolve().parents[2]
MR_AE20_DIR = STUDIO_ROOT / "machines" / "mr_ae20_4axis_grinder"


def _load_mr_ae20_assets():
    manifest = MachineManifest.load_file(MR_AE20_DIR / "machine.json")
    solids = {link.id: build_link_solid(link, base_dir=MR_AE20_DIR) for link in manifest.links}
    wp_solid = build_workpiece_blank_solid(diameter_mm=12.0, length_mm=75.0, stickout_mm=35.0)
    return manifest, solids, wp_solid


def test_hardware_safety_guard_blocks_non_loopback_ip_by_default() -> None:
    manifest, solids, wp_solid = _load_mr_ae20_assets()

    assert is_loopback_host("127.0.0.1") is True
    assert is_loopback_host("localhost") is True
    assert is_loopback_host("::1") is True
    assert is_loopback_host("192.168.1.3") is False
    assert is_loopback_host("10.0.0.5") is False
    assert is_loopback_host("plc.shopfloor.local") is False

    # Default allow_live_hardware=False MUST reject SMC606 default IP 192.168.1.3
    with pytest.raises(PermissionError, match="allow_live_hardware"):
        SMC606_LiveBridgeDriver(
            manifest,
            protocol="modbus_tcp",
            host="192.168.1.3",
            port=502,
            solids=solids,
            workpiece_solid=wp_solid,
        )

    with pytest.raises(PermissionError, match="allow_live_hardware"):
        SMC606_LiveBridgeDriver(
            manifest,
            protocol="raw_tcp",
            host="192.168.1.3",
            port=5000,
            allow_live_hardware=False,
            solids=solids,
            workpiece_solid=wp_solid,
        )

    # Explicit opt-in passes host validation (does not connect until connect()/start())
    driver = SMC606_LiveBridgeDriver(
        manifest,
        protocol="modbus_tcp",
        host="192.168.1.3",
        port=502,
        allow_live_hardware=True,
        solids=solids,
        workpiece_solid=wp_solid,
    )
    assert driver.allow_live_hardware is True
    assert driver.connected is False


def test_modbus_tcp_mbap_framing_and_smc606_register_map_roundtrip() -> None:
    with MockSMC606SoftPLC(protocol="modbus_tcp") as plc:
        assert plc.host == "127.0.0.1"
        assert plc.port > 0

        client = ModbusTcpClient(plc.host, plc.port, unit_id=1, timeout_s=2.0)
        client.connect()
        try:
            # Write & read DR[0..5] @ 30000 (6 x float32 = 12 uint16 regs)
            cmd_floats = [-120.25, -45.5, 32.125, 90.0, -15.75, 0.0]
            regs = SMC606RegisterMap.pack_floats(cmd_floats)
            assert len(regs) == 12
            client.write_multiple_registers(SMC606RegisterMap.DR_CMD_POS_BASE, regs)
            read_regs = client.read_holding_registers(SMC606RegisterMap.DR_CMD_POS_BASE, 12)
            assert read_regs == regs
            unpacked = SMC606RegisterMap.unpack_floats(read_regs)
            assert unpacked == pytest.approx(cmd_floats, abs=1e-5)

            # Write & read DWS[0] @ 0
            dws0 = (
                SMC606RegisterMap.BIT_SPINDLE_ON
                | SMC606RegisterMap.BIT_PROBE_ARMED
                | SMC606RegisterMap.BIT_CYCLE_RUNNING
            )
            client.write_multiple_registers(SMC606RegisterMap.DWS_CTRL_ADDR, [dws0])
            assert client.read_holding_registers(SMC606RegisterMap.DWS_CTRL_ADDR, 1) == [dws0]

            # Write & read M0..M15 coils (FC15 + FC01)
            coils = [True, True, False, False, True, False, False, False, False, False, False, True, False, False, False, False]
            client.write_multiple_coils(0, coils)
            assert client.read_coils(0, 16) == coils
        finally:
            client.close()


def _interpolate_steps(
    start: Dict[str, float],
    target: Dict[str, float],
    steps: int,
) -> List[Dict[str, float]]:
    out: List[Dict[str, float]] = []
    for k in range(1, steps + 1):
        t = k / steps
        out.append({ax: start[ax] + t * (target[ax] - start[ax]) for ax in start})
    return out


@pytest.mark.parametrize("protocol", ["modbus_tcp", "raw_tcp"])
def test_smc606_10_step_sil_cycle_in20_latch_sub_0_1_um_and_latency_under_2ms(
    protocol: str,
) -> None:
    """Full 10-step SIL cycle over real loopback TCP sockets (Modbus TCP & Raw TCP):
    1. Home -> 2. C0 -> 3. Align -> 4. Probe IN20 -> 5. Retract ->
    6..9. 4-Flute Grind (C = 0, 90, 180, 270 deg) -> 10. Retract Home.
    """
    manifest, solids, wp_solid = _load_mr_ae20_assets()

    # 10-step SIL program: (label, target_axes, spindle_on, is_rapid, probe_armed, steps)
    sil_steps: List[Tuple[str, Dict[str, float], bool, bool, bool, int]] = [
        ("1. Home", {"X": -120.0, "Y": 0.0, "Z": 60.0, "C": 0.0}, False, True, False, 5),
        ("2. Index C0", {"X": -120.0, "Y": 0.0, "Z": 60.0, "C": 0.0}, False, True, False, 4),
        ("3. Align Setter", {"X": -75.0, "Y": -90.0, "Z": -40.0, "C": 0.0}, False, True, False, 8),
        ("4. Probe IN20", {"X": -54.0, "Y": -90.0, "Z": -40.0, "C": 0.0}, False, False, True, 16),
        ("5. Retract Post-Probe", {"X": -98.0, "Y": -20.0, "Z": 0.0, "C": 0.0}, True, True, False, 8),
        ("6. Flute 1 Grind C=0", {"X": -75.8, "Y": 20.0, "Z": 0.0, "C": 0.0}, True, False, False, 10),
        ("7. Flute 2 Grind C=90", {"X": -75.8, "Y": -20.0, "Z": 0.0, "C": 90.0}, True, False, False, 10),
        ("8. Flute 3 Grind C=180", {"X": -75.8, "Y": 20.0, "Z": 0.0, "C": 180.0}, True, False, False, 10),
        ("9. Flute 4 Grind C=270", {"X": -75.8, "Y": -20.0, "Z": 0.0, "C": 270.0}, True, False, False, 10),
        ("10. Retract Home", {"X": -120.0, "Y": 0.0, "Z": 60.0, "C": 270.0}, False, True, False, 8),
    ]

    with MockSMC606SoftPLC(protocol=protocol) as plc:
        driver = SMC606_LiveBridgeDriver(
            manifest,
            protocol=protocol,
            host=plc.host,
            port=plc.port,
            hz=50.0,
            allow_live_hardware=False,
            solids=solids,
            workpiece_solid=wp_solid,
        )
        driver.connect()
        try:
            curr_axes = {"X": -120.0, "Y": 0.0, "Z": 60.0, "C": 0.0}
            plc.set_commanded_pose(curr_axes, spindle_on=False, is_rapid=True, probe_armed=False)
            driver.sync_once()

            step_latencies_ms: List[float] = []
            probe_latched_in_plc: Dict[str, float] | None = None
            process_contact_flutes: set[int] = set()

            for step_idx, (label, target, spindle_on, is_rapid, probe_armed, n_sub) in enumerate(
                sil_steps
            ):
                # Safe retract before indexing between flutes 2, 3, 4
                if step_idx in (6, 7, 8):
                    safe_idx = {"X": -98.0, "Y": -target["Y"], "Z": 0.0, "C": target["C"]}
                    for q in _interpolate_steps(curr_axes, safe_idx, 4):
                        plc.set_commanded_pose(q, spindle_on=True, is_rapid=True, probe_armed=False)
                        res = driver.sync_once()
                        assert res.critical_crash is False
                        step_latencies_ms.append(res.core_step_ms)
                        curr_axes = q

                for q in _interpolate_steps(curr_axes, target, n_sub):
                    plc.set_commanded_pose(
                        q,
                        spindle_on=spindle_on,
                        is_rapid=is_rapid,
                        probe_armed=probe_armed,
                    )
                    res = driver.sync_once()
                    step_latencies_ms.append(res.core_step_ms)
                    curr_axes = q

                    # Never crash during valid 10-step SIL cycle
                    assert res.critical_crash is False, f"Unexpected crash in '{label}' at {q}"

                    if any(ev.level == "PROCESS" for ev in res.collision_report.events):
                        if step_idx in (5, 6, 7, 8):
                            process_contact_flutes.add(step_idx)

                    # On Step 4 (Probe IN20): mimic real PLC Input-Stop once IN20 coil asserts!
                    if probe_armed:
                        fb = plc.get_feedback_coils()
                        if fb["IN20_Probe"]:
                            probe_latched_in_plc = plc.get_latched_axes()
                            assert fb["setter_overtravel_broken"] is False
                            assert fb["group_stop_interlock"] is False
                            # PLC immediately halts probe search at latched pose q(t*)
                            curr_axes = {
                                ax: probe_latched_in_plc[ax] for ax in ("X", "Y", "Z", "C")
                            }
                            break

            # 1. Verify IN20 probe latched and wrote exact q(t*) (< 0.1 um) into DR[10..15]
            assert probe_latched_in_plc is not None, "Expected IN20_Probe coil to latch during Step 4"
            setter_solid = solids["tool_setter"]
            q_before = dict(probe_latched_in_plc)
            q_before["X"] -= 1e-4  # -0.1 um
            q_after = dict(probe_latched_in_plc)
            q_after["X"] += 1e-4  # +0.1 um
            st_b = driver.solver.solve(q_before, enforce_limits=False)
            st_a = driver.solver.solve(q_after, enforce_limits=False)
            inter_b = setter_solid.manifold.transform(
                st_b.link_poses["tool_setter"][:3, :]
            ) ^ wp_solid.manifold.transform(st_b.mount_poses["workpiece"][:3, :])
            inter_a = setter_solid.manifold.transform(
                st_a.link_poses["tool_setter"][:3, :]
            ) ^ wp_solid.manifold.transform(st_a.mount_poses["workpiece"][:3, :])
            assert inter_b.is_empty() or float(inter_b.volume()) == 0.0
            assert (not inter_a.is_empty()) and float(inter_a.volume()) > 0.0

            # 2. Verify all 4 flutes (C=0, 90, 180, 270 deg) had genuine PROCESS contact
            assert process_contact_flutes == {5, 6, 7, 8}, (
                f"Expected PROCESS contact on all 4 flutes, got {sorted(process_contact_flutes)}"
            )

            # 3. Verify core step latency <= 2.0 ms/frame (mean & median)
            mean_ms = statistics.mean(step_latencies_ms)
            median_ms = statistics.median(step_latencies_ms)
            assert mean_ms <= 2.0, f"{protocol} mean core step latency {mean_ms:.3f} ms > 2.0 ms"
            assert median_ms <= 2.0, f"{protocol} median core step latency {median_ms:.3f} ms > 2.0 ms"
        finally:
            driver.disconnect()


@pytest.mark.parametrize("protocol", ["modbus_tcp", "raw_tcp"])
def test_smc606_hard_limit_el_p_el_n_and_group_stop_interlock_feedback(protocol: str) -> None:
    """SMC606 §3.1 #4 safety interlock: EL+ / EL- trips assert BOTH per-axis coil AND GroupStopInterlock."""
    manifest, solids, wp_solid = _load_mr_ae20_assets()

    with MockSMC606SoftPLC(protocol=protocol) as plc:
        driver = SMC606_LiveBridgeDriver(
            manifest,
            protocol=protocol,
            host=plc.host,
            port=plc.port,
            solids=solids,
            workpiece_solid=wp_solid,
        )
        driver.connect()
        try:
            # 1. Safe pose -> all limits clear, group_stop_interlock False
            plc.set_commanded_pose({"X": -120.0, "Y": 0.0, "Z": 60.0, "C": 0.0})
            driver.sync_once()
            fb0 = plc.get_feedback_coils()
            assert fb0["group_stop_interlock"] is False
            assert fb0["critical_crash"] is False
            assert not any(fb0["EL_P"].values())
            assert not any(fb0["EL_N"].values())

            # 2. Exceed X negative hard limit (J_X lower = -140.0 mm -> X = -145.0 mm)
            plc.set_commanded_pose({"X": -145.0, "Y": 0.0, "Z": 60.0, "C": 0.0})
            driver.sync_once()
            fb_eln = plc.get_feedback_coils()
            assert fb_eln["EL_N"]["X"] is True
            assert fb_eln["EL_P"]["X"] is False
            assert fb_eln["group_stop_interlock"] is True

            # 3. Exceed Z positive hard limit (J_Z upper = +120.0 mm -> Z = +125.0 mm)
            plc.set_commanded_pose({"X": -120.0, "Y": 0.0, "Z": 125.0, "C": 0.0})
            driver.sync_once()
            fb_elp = plc.get_feedback_coils()
            assert fb_elp["EL_P"]["Z"] is True
            assert fb_elp["EL_N"]["X"] is False
            assert fb_elp["group_stop_interlock"] is True

            # 4. Critical geometric crash (x_saddle into z_column) -> M2 CriticalCrash + M1 GroupStopInterlock
            plc.set_commanded_pose({"X": 80.0, "Y": 0.0, "Z": 60.0, "C": 0.0})
            driver.sync_once()
            fb_crash = plc.get_feedback_coils()
            assert fb_crash["critical_crash"] is True
            assert fb_crash["group_stop_interlock"] is True
        finally:
            driver.disconnect()


def test_smc606_background_50hz_loop_and_status_contract() -> None:
    manifest, solids, wp_solid = _load_mr_ae20_assets()

    with MockSMC606SoftPLC(protocol="modbus_tcp") as plc:
        plc.set_commanded_pose({"X": -120.0, "Y": 0.0, "Z": 60.0, "C": 0.0})
        driver = SMC606_LiveBridgeDriver(
            manifest,
            protocol="modbus_tcp",
            host=plc.host,
            port=plc.port,
            hz=50.0,
            solids=solids,
            workpiece_solid=wp_solid,
        )
        driver.start()
        try:
            time.sleep(0.15)
            status = driver.get_status()
            assert status["connected"] is True
            assert status["protocol"] == "modbus_tcp"
            assert status["host"] == "127.0.0.1"
            assert status["port"] == plc.port
            assert status["hz"] == 50.0
            assert status["allow_live_hardware"] is False
            assert status["machine_id"] == "mr_ae20_4axis_grinder"
            assert status["cycle_count"] >= 3
            assert 0.0 <= status["last_step_ms"] <= 20.0
            assert set(status["virtual_io"].keys()) == {
                "IN20_Probe",
                "EL_P",
                "EL_N",
                "group_stop_interlock",
            }
        finally:
            driver.stop()

        after = driver.get_status()
        assert after["connected"] is False
