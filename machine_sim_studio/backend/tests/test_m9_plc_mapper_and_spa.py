"""Strict TDD tests for M9 PLC ConfigMapper, SoftPLC Sandbox, .msim plc_mapping, & SPA Mount."""

from __future__ import annotations

import hashlib
import io
import json
import struct
import time
import zipfile
from pathlib import Path
from typing import Any, Dict, List

import pytest
from fastapi.testclient import TestClient

from machine_sim.builder.package_archive import export_msim_archive, import_msim_archive
from machine_sim.core.manifest_schema import MachineManifest
from machine_sim.drivers.plc_config_mapper import (
    PlcBindingRule,
    PlcLiveSyncEngine,
    PlcMappingConfig,
    PlcSandboxManager,
    apply_rule_scaling,
    decode_coil_value,
    decode_holding_registers,
    default_plc_mapping_for_manifest,
    encode_coil_value,
    encode_holding_registers,
    test_read_plc_mapping,
)
from machine_sim.drivers.smc606_bridge import MockSMC606SoftPLC, ModbusTcpClient
from machine_sim.server.app import create_app

STUDIO_ROOT = Path(__file__).resolve().parents[2]
MACHINES_DIR = STUDIO_ROOT / "machines"


def _load_manifest(machine_id: str) -> MachineManifest:
    return MachineManifest.load_file(MACHINES_DIR / machine_id / "machine.json")


def test_plc_mapping_schema_validation_and_bounds() -> None:
    cfg = PlcMappingConfig(
        machine_id="mr_ae20_4axis_grinder",
        rules=[
            PlcBindingRule(
                rule_id="r1",
                kind="axis_position",
                target_id="X",
                data_type="HOLDING_FLOAT32_BE",
                address=30000,
            ),
            PlcBindingRule(
                rule_id="r2",
                kind="process_io",
                target_id="spindle_on",
                data_type="HOLDING_BITMASK",
                address=0,
                bit_index=15,
            ),
        ],
    )
    assert cfg.protocol == "modbus_tcp"
    assert cfg.unit_id == 1
    assert len(cfg.rules) == 2

    # 2-register types at address 65535 overflow 16-bit Modbus register space
    with pytest.raises(ValueError):
        PlcBindingRule(
            rule_id="bad_addr",
            kind="axis_position",
            target_id="X",
            data_type="HOLDING_FLOAT32_BE",
            address=65535,
        )

    # bit_index must be 0..15
    with pytest.raises(ValueError):
        PlcBindingRule(
            rule_id="bad_bit",
            kind="process_io",
            target_id="spindle_on",
            data_type="HOLDING_BITMASK",
            address=0,
            bit_index=16,
        )

    # Duplicate rule_id rejected
    with pytest.raises(ValueError):
        PlcMappingConfig(
            machine_id="mr_ae20_4axis_grinder",
            rules=[
                PlcBindingRule(
                    rule_id="dup",
                    kind="axis_position",
                    target_id="X",
                    data_type="HOLDING_FLOAT32_BE",
                    address=30000,
                ),
                PlcBindingRule(
                    rule_id="dup",
                    kind="axis_position",
                    target_id="Y",
                    data_type="HOLDING_FLOAT32_BE",
                    address=30002,
                ),
            ],
        )


def test_default_plc_mapping_for_all_machine_categories() -> None:
    # 1. Grinder
    grinder_cfg = default_plc_mapping_for_manifest(_load_manifest("mr_ae20_4axis_grinder"))
    by_target = {r.target_id: r for r in grinder_cfg.rules}
    assert by_target["X"].address == 30000
    assert by_target["X"].data_type == "HOLDING_FLOAT32_BE"
    assert by_target["Y"].address == 30002
    assert by_target["Z"].address == 30004
    assert by_target["C"].address == 30006
    assert by_target["spindle_on"].address == 0
    assert by_target["spindle_on"].data_type == "HOLDING_BITMASK"
    assert by_target["spindle_on"].bit_index == 0
    assert by_target["arm_probe"].address == 0
    assert by_target["arm_probe"].bit_index == 2
    assert by_target["IN20_Probe"].kind == "sim_feedback"
    assert by_target["IN20_Probe"].data_type == "COIL"
    assert by_target["IN20_Probe"].address == 0
    assert by_target["GroupStopInterlock"].address == 1
    assert by_target["CriticalCrash"].address == 2
    assert "ENC5_Counts" not in by_target

    # 2. Laser Tube
    laser_cfg = default_plc_mapping_for_manifest(_load_manifest("laser_tube"))
    l_targets = {r.target_id: r for r in laser_cfg.rules}
    assert l_targets["laser_on"].kind == "process_io"
    assert l_targets["laser_on"].address == 0
    assert l_targets["laser_on"].bit_index == 0
    assert l_targets["ENC5_Counts"].kind == "sim_feedback"
    assert l_targets["ENC5_Counts"].data_type == "HOLDING_INT32_BE"
    assert l_targets["ENC5_Counts"].address == 30040

    # 3. Welder 3P2R & Painter 3P2R
    welder_targets = {r.target_id: r for r in default_plc_mapping_for_manifest(_load_manifest("welder_3p2r")).rules}
    assert welder_targets["DO_ArcStart"].kind == "process_io"
    assert welder_targets["DO_ArcStart"].bit_index == 0

    painter_targets = {r.target_id: r for r in default_plc_mapping_for_manifest(_load_manifest("painter_3p2r")).rules}
    assert painter_targets["DO_Fluid_Needle"].kind == "process_io"
    assert painter_targets["DO_Fluid_Needle"].bit_index == 0


def test_all_7_data_type_codecs_and_modbus_roundtrip() -> None:
    # Unit codec checks
    assert decode_coil_value(encode_coil_value(True)) is True
    assert decode_coil_value(encode_coil_value(False)) is False

    for val in (-32768, -1234, 0, 32767):
        regs = encode_holding_registers("HOLDING_INT16", val)
        assert len(regs) == 1
        assert decode_holding_registers("HOLDING_INT16", regs) == val

    for val in (0, 1, 45678, 65535):
        regs = encode_holding_registers("HOLDING_UINT16", val)
        assert len(regs) == 1
        assert decode_holding_registers("HOLDING_UINT16", regs) == val

    for val in (-1234567, 0, 25000, 2147483647):
        regs = encode_holding_registers("HOLDING_INT32_BE", val)
        assert len(regs) == 2
        assert decode_holding_registers("HOLDING_INT32_BE", regs) == val

    for val in (-120.25, 0.0, 31.415, 987.625):
        be_regs = encode_holding_registers("HOLDING_FLOAT32_BE", val)
        cdab_regs = encode_holding_registers("HOLDING_FLOAT32_CDAB", val)
        assert len(be_regs) == 2 and len(cdab_regs) == 2
        assert cdab_regs == [be_regs[1], be_regs[0]]
        if val != 0.0:
            assert cdab_regs != be_regs
        assert decode_holding_registers("HOLDING_FLOAT32_BE", be_regs) == pytest.approx(val, abs=1e-5)
        assert decode_holding_registers("HOLDING_FLOAT32_CDAB", cdab_regs) == pytest.approx(val, abs=1e-5)

    # HOLDING_BITMASK preserves sibling bits
    reg_mask = encode_holding_registers("HOLDING_BITMASK", True, bit_index=0, existing_register=0)[0]
    reg_mask = encode_holding_registers("HOLDING_BITMASK", True, bit_index=5, existing_register=reg_mask)[0]
    assert reg_mask == ((1 << 0) | (1 << 5))
    assert decode_holding_registers("HOLDING_BITMASK", [reg_mask], bit_index=0) is True
    assert decode_holding_registers("HOLDING_BITMASK", [reg_mask], bit_index=5) is True
    assert decode_holding_registers("HOLDING_BITMASK", [reg_mask], bit_index=2) is False
    reg_mask = encode_holding_registers("HOLDING_BITMASK", False, bit_index=0, existing_register=reg_mask)[0]
    assert decode_holding_registers("HOLDING_BITMASK", [reg_mask], bit_index=0) is False
    assert decode_holding_registers("HOLDING_BITMASK", [reg_mask], bit_index=5) is True

    # Scaling & two_pos_link semantics
    r_axis = PlcBindingRule(
        rule_id="scaled_z",
        kind="axis_position",
        target_id="Z",
        data_type="HOLDING_INT32_BE",
        address=30010,
        scale=0.001,
        offset=-10.0,
    )
    assert apply_rule_scaling(r_axis, 12500) == pytest.approx(2.5, abs=1e-9)

    r_two_pos = PlcBindingRule(
        rule_id="tailstock_clamp",
        kind="two_pos_link",
        target_id="U",
        data_type="COIL",
        address=10,
        pos_when_false=-5.0,
        pos_when_true=42.5,
    )
    assert apply_rule_scaling(r_two_pos, False) == pytest.approx(-5.0)
    assert apply_rule_scaling(r_two_pos, True) == pytest.approx(42.5)

    # Full Modbus TCP wire roundtrip against real MockSMC606SoftPLC
    cfg = PlcMappingConfig(
        machine_id="test_codec",
        rules=[
            PlcBindingRule(rule_id="c0", kind="process_io", target_id="coil_flag", data_type="COIL", address=8),
            PlcBindingRule(rule_id="i16", kind="axis_position", target_id="A1", data_type="HOLDING_INT16", address=100, scale=0.1, offset=0.0),
            PlcBindingRule(rule_id="u16", kind="axis_position", target_id="A2", data_type="HOLDING_UINT16", address=101, scale=1.0, offset=-100.0),
            PlcBindingRule(rule_id="i32", kind="axis_position", target_id="A3", data_type="HOLDING_INT32_BE", address=102, scale=0.001, offset=0.0),
            PlcBindingRule(rule_id="f_be", kind="axis_position", target_id="X", data_type="HOLDING_FLOAT32_BE", address=30000),
            PlcBindingRule(rule_id="f_cdab", kind="axis_position", target_id="Y", data_type="HOLDING_FLOAT32_CDAB", address=30002),
            PlcBindingRule(rule_id="bm", kind="two_pos_link", target_id="U", data_type="HOLDING_BITMASK", address=0, bit_index=4, pos_when_false=0.0, pos_when_true=75.0),
        ],
    )
    with MockSMC606SoftPLC(protocol="modbus_tcp") as plc:
        cli = ModbusTcpClient(plc.host, plc.port)
        cli.connect()
        try:
            cli.write_multiple_coils(8, [True])
            cli.write_multiple_registers(100, encode_holding_registers("HOLDING_INT16", -450))
            cli.write_multiple_registers(101, encode_holding_registers("HOLDING_UINT16", 500))
            cli.write_multiple_registers(102, encode_holding_registers("HOLDING_INT32_BE", 25500))
            cli.write_multiple_registers(30000, encode_holding_registers("HOLDING_FLOAT32_BE", -88.125))
            cli.write_multiple_registers(30002, encode_holding_registers("HOLDING_FLOAT32_CDAB", 14.375))
            cli.write_multiple_registers(0, encode_holding_registers("HOLDING_BITMASK", True, bit_index=4, existing_register=0))
        finally:
            cli.close()

        res = test_read_plc_mapping(cfg, plc.host, plc.port)
        assert res["ok"] is True
        assert res["latency_ms"] >= 0.0
        assert res["decoded_io"]["coil_flag"] is True
        assert res["decoded_axes"]["A1"] == pytest.approx(-45.0, abs=1e-4)
        assert res["decoded_axes"]["A2"] == pytest.approx(400.0, abs=1e-4)
        assert res["decoded_axes"]["A3"] == pytest.approx(25.5, abs=1e-4)
        assert res["decoded_axes"]["X"] == pytest.approx(-88.125, abs=1e-4)
        assert res["decoded_axes"]["Y"] == pytest.approx(14.375, abs=1e-4)
        assert res["decoded_axes"]["U"] == pytest.approx(75.0, abs=1e-4)
        assert set(res["rule_values"].keys()) == {"c0", "i16", "u16", "i32", "f_be", "f_cdab", "bm"}


def test_hardware_safety_blocks_non_loopback_host() -> None:
    manifest = _load_manifest("mr_ae20_4axis_grinder")
    cfg = default_plc_mapping_for_manifest(manifest)

    with pytest.raises(PermissionError, match="allow_live_hardware"):
        test_read_plc_mapping(cfg, "192.168.1.3", 502, allow_live_hardware=False)

    with pytest.raises(PermissionError, match="allow_live_hardware"):
        PlcLiveSyncEngine(
            config=cfg,
            host="192.168.1.3",
            port=502,
            allow_live_hardware=False,
            step_callback=lambda _axes, _io: ({}, None, {}),
        )


def test_sandbox_manager_home_init_write_poker_and_live_sync() -> None:
    manifest = _load_manifest("mr_ae20_4axis_grinder")
    cfg = default_plc_mapping_for_manifest(manifest)
    sandbox = PlcSandboxManager()
    try:
        st0 = sandbox.status()
        assert st0["running"] is False
        assert st0["port"] is None

        st1 = sandbox.start(manifest=manifest, config=cfg)
        assert st1["running"] is True
        assert st1["host"] == "127.0.0.1"
        port = int(st1["port"])
        assert port > 0

        # Home axes initialized in SoftPLC registers (mr_ae20 home: X=-120, Y=0, Z=60, C=0)
        read0 = test_read_plc_mapping(cfg, "127.0.0.1", port)
        assert read0["decoded_axes"]["X"] == pytest.approx(-120.0, abs=1e-4)
        assert read0["decoded_axes"]["Z"] == pytest.approx(60.0, abs=1e-4)

        # Poke float & bitmask bits (sibling bits preserved)
        sandbox.write_value("HOLDING_FLOAT32_BE", 30000, -75.8)
        sandbox.write_value("HOLDING_BITMASK", 0, True, bit_index=0)
        sandbox.write_value("HOLDING_BITMASK", 0, True, bit_index=2)
        read1 = test_read_plc_mapping(cfg, "127.0.0.1", port)
        assert read1["decoded_axes"]["X"] == pytest.approx(-75.8, abs=1e-4)
        assert read1["decoded_io"]["spindle_on"] is True
        assert read1["decoded_io"]["arm_probe"] is True

        # LiveSyncEngine drives callback and writes sim_feedback back to PLC
        seen_axes: List[Dict[str, float]] = []

        def fake_step(axes: Dict[str, float], pio: Dict[str, Any]):
            seen_axes.append(dict(axes))
            feedback = {
                "IN20_Probe": bool(pio.get("arm_probe", False)),
                "GroupStopInterlock": float(axes.get("X", 0.0)) < -100.0,
                "CriticalCrash": False,
            }
            return {"axes": axes}, None, feedback

        engine = PlcLiveSyncEngine(
            config=cfg,
            host="127.0.0.1",
            port=port,
            hz=40.0,
            allow_live_hardware=False,
            step_callback=fake_step,
        )
        engine.start()
        try:
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline and engine.get_status()["cycle_count"] < 3:
                time.sleep(0.02)
            assert engine.get_status()["running"] is True
            assert engine.get_status()["cycle_count"] >= 3
            assert len(seen_axes) >= 3
            assert seen_axes[-1]["X"] == pytest.approx(-75.8, abs=1e-4)

            fb = test_read_plc_mapping(cfg, "127.0.0.1", port)["decoded_feedback"]
            assert fb["IN20_Probe"] is True
            assert fb["GroupStopInterlock"] is False
            assert fb["CriticalCrash"] is False
        finally:
            engine.stop()
            assert engine.get_status()["running"] is False
    finally:
        sandbox.stop()
        assert sandbox.status()["running"] is False


def test_msim_archive_export_import_with_optional_plc_mapping(tmp_path: Path) -> None:
    src_dir = tmp_path / "src_machine"
    src_dir.mkdir(parents=True)
    orig_manifest = _load_manifest("mr_ae20_4axis_grinder")
    (src_dir / "machine.json").write_text(
        json.dumps(orig_manifest.model_dump(), indent=2), encoding="utf-8"
    )
    custom_cfg = default_plc_mapping_for_manifest(orig_manifest)
    custom_cfg.rules[0].scale = 0.5
    custom_cfg.rules[0].offset = 12.5
    (src_dir / "plc_mapping.json").write_text(
        json.dumps(custom_cfg.model_dump(), indent=2), encoding="utf-8"
    )

    archive_bytes = export_msim_archive(orig_manifest, src_dir)
    with zipfile.ZipFile(io.BytesIO(archive_bytes), mode="r") as zf:
        assert "plc_mapping.json" in zf.namelist()
        pkg_meta = json.loads(zf.read("msim_package.json").decode("utf-8"))
        assert "plc_mapping.json" in pkg_meta["sha256"]

    target_machines = tmp_path / "machines_out"
    imported_manifest, dest_dir, persisted = import_msim_archive(
        archive_bytes,
        target_machines,
        machine_id_override="imported_grinder_m9",
        persist=True,
    )
    assert persisted is True
    assert imported_manifest.machine_id == "imported_grinder_m9"
    imported_plc_file = dest_dir / "plc_mapping.json"
    assert imported_plc_file.is_file()
    imported_cfg = PlcMappingConfig.model_validate(
        json.loads(imported_plc_file.read_text(encoding="utf-8"))
    )
    assert imported_cfg.machine_id == "imported_grinder_m9"
    assert imported_cfg.rules[0].scale == pytest.approx(0.5)
    assert imported_cfg.rules[0].offset == pytest.approx(12.5)

    # Backward compatibility: archive WITHOUT plc_mapping.json imports cleanly
    legacy_dir = tmp_path / "legacy_machine"
    legacy_dir.mkdir(parents=True)
    (legacy_dir / "machine.json").write_text(
        json.dumps(orig_manifest.model_dump(), indent=2), encoding="utf-8"
    )
    legacy_bytes = export_msim_archive(orig_manifest, legacy_dir)
    with zipfile.ZipFile(io.BytesIO(legacy_bytes), mode="r") as zf:
        assert "plc_mapping.json" not in zf.namelist()
    _, legacy_dest, _ = import_msim_archive(
        legacy_bytes,
        target_machines,
        machine_id_override="legacy_grinder_m7",
        persist=True,
    )
    assert not (legacy_dest / "plc_mapping.json").exists()

    # Tampered plc_mapping.json SHA-256 must be rejected
    tampered_buf = io.BytesIO()
    with zipfile.ZipFile(io.BytesIO(archive_bytes), mode="r") as src_zf:
        with zipfile.ZipFile(tampered_buf, mode="w", compression=zipfile.ZIP_DEFLATED) as dst_zf:
            for item in src_zf.infolist():
                payload = src_zf.read(item.filename)
                if item.filename == "plc_mapping.json":
                    payload = payload.replace(b"12.5", b"99.9")
                dst_zf.writestr(item.filename, payload)
    with pytest.raises(ValueError, match="SHA-256"):
        import_msim_archive(tampered_buf.getvalue(), target_machines, persist=False)


def test_single_port_spa_serving_and_api_404_isolation(tmp_path: Path) -> None:
    dist_dir = tmp_path / "dist"
    assets_dir = dist_dir / "assets"
    assets_dir.mkdir(parents=True)
    (dist_dir / "index.html").write_text(
        "<!doctype html><html><body>MachineSim M9 SPA</body></html>",
        encoding="utf-8",
    )
    (assets_dir / "index-abc123.js").write_text("console.log('m9-spa');", encoding="utf-8")
    (dist_dir / "favicon.ico").write_bytes(b"ICONDATA")
    secret_file = tmp_path / "secret.txt"
    secret_file.write_text("TOP_SECRET", encoding="utf-8")

    app = create_app(frontend_dist_dir=dist_dir)
    with TestClient(app) as client:
        r_root = client.get("/")
        assert r_root.status_code == 200
        assert "text/html" in r_root.headers["content-type"]
        assert "MachineSim M9 SPA" in r_root.text

        r_embed = client.get("/?embed=true&machine=electric_servo_pressbrake_7axis")
        assert r_embed.status_code == 200
        assert "text/html" in r_embed.headers["content-type"]
        assert "MachineSim M9 SPA" in r_embed.text

        r_asset = client.get("/assets/index-abc123.js")
        assert r_asset.status_code == 200
        assert "m9-spa" in r_asset.text

        r_fav = client.get("/favicon.ico")
        assert r_fav.status_code == 200
        assert r_fav.content == b"ICONDATA"

        r_api = client.get("/api/machines")
        assert r_api.status_code == 200
        assert isinstance(r_api.json(), list)

        r_api_404 = client.get("/api/nonexistent_endpoint")
        assert r_api_404.status_code == 404
        assert "detail" in r_api_404.json()

        r_docs = client.get("/docs")
        assert r_docs.status_code == 200

        # Traversal outside dist_dir must never return secret_file contents
        r_trav = client.get("/..%2Fsecret.txt")
        assert "TOP_SECRET" not in r_trav.text


def test_plc_config_persist_cdab_two_pos_and_lifespan_shutdown(tmp_path: Path) -> None:
    import shutil
    import threading

    machines_tmp = tmp_path / "machines"
    shutil.copytree(MACHINES_DIR / "mr_ae20_4axis_grinder", machines_tmp / "mr_ae20_4axis_grinder")

    app = create_app(machines_dir=machines_tmp, frontend_dist_dir=tmp_path / "no_dist")
    with TestClient(app) as client:
        # Persist custom CDAB + two_pos_link rules to disk
        cfg = client.get("/api/machines/mr_ae20_4axis_grinder/plc-config").json()
        for rule in cfg["rules"]:
            if rule["target_id"] == "X":
                rule["data_type"] = "HOLDING_FLOAT32_CDAB"
            elif rule["target_id"] == "Z":
                rule["kind"] = "two_pos_link"
                rule["data_type"] = "COIL"
                rule["address"] = 12
                rule["pos_when_false"] = 10.0
                rule["pos_when_true"] = 45.0

        r_put = client.put(
            "/api/machines/mr_ae20_4axis_grinder/plc-config",
            json={"config": cfg, "persist": True},
        )
        assert r_put.status_code == 200
        assert r_put.json()["persisted"] is True
        disk_cfg = machines_tmp / "mr_ae20_4axis_grinder" / "plc_mapping.json"
        assert disk_cfg.is_file()

        # Start sandbox & live-sync, poke CDAB + two_pos_link, verify live-sync status
        sb = client.post("/api/plc-sandbox/start", json={"machine_id": "mr_ae20_4axis_grinder"}).json()
        sb_port = int(sb["port"])
        assert client.post(
            "/api/plc-sandbox/write",
            json={"data_type": "HOLDING_FLOAT32_CDAB", "address": 30000, "value": -95.25},
        ).status_code == 200
        assert client.post(
            "/api/plc-sandbox/write",
            json={"data_type": "COIL", "address": 12, "value": True},
        ).status_code == 200

        assert client.post(
            "/api/machines/mr_ae20_4axis_grinder/plc-config/live-sync/start",
            json={"host": "127.0.0.1", "port": sb_port, "hz": 40.0},
        ).status_code == 200

        deadline = time.monotonic() + 2.0
        st = {}
        while time.monotonic() < deadline:
            st = client.get("/api/machines/mr_ae20_4axis_grinder/plc-config/live-sync/status").json()
            if st["cycle_count"] >= 2 and abs(st["last_axes"].get("X", 0.0) - (-95.25)) < 1e-3:
                break
            time.sleep(0.03)
        assert st["last_axes"]["X"] == pytest.approx(-95.25, abs=1e-4)
        assert st["last_axes"]["Z"] == pytest.approx(45.0, abs=1e-4)

        # Reset default with persist=True
        r_rst = client.post(
            "/api/machines/mr_ae20_4axis_grinder/plc-config/reset-default",
            json={"persist": True},
        )
        assert r_rst.status_code == 200
        assert r_rst.json()["persisted"] is True
        reloaded = PlcMappingConfig.model_validate(json.loads(disk_cfg.read_text(encoding="utf-8")))
        assert reloaded.rules[0].data_type == "HOLDING_FLOAT32_BE"
        # Intentionally leave sandbox & live-sync running across TestClient exit to test lifespan cleanup

    # Lifespan shutdown must have stopped BOTH PlcLiveSync and MockSMC606SoftPLC threads cleanly
    active_names = {t.name for t in threading.enumerate()}
    assert not any(name.startswith("PlcLiveSync-") for name in active_names)
    assert not any(f"-{sb_port}" in name for name in active_names)

