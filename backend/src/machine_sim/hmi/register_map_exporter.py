"""External Standalone HMI Register Map Exporter (`Weintek EasyBuilder Pro` / `MCGS McgsPro`) (M18.1).

Generates `.json`, `.csv`, and `.md` register maps aligned 1:1 with:
- `SMC604/606-BAS` Protocol v1 (`examples/smc600/README.md` / `Smc600HmiRegisterContract`):
  `REG0`, `REG1` (Command `4` zero-counters removed), `IEEE20..26`, `IEEE30..36`,
  `REG200` (commit last) -> `REG201` ack, `REG202..210`, `IEEE50..56`, `BIT0`, AND
- `SMC606-IEC` SoftPLC / Bridge (`SMC606RegisterMap`): `DWS[0]`, `DR[0..5]` (`30000..30010`),
  `DR[10..15]` (`30020..30030`), `M0..M15` (`0..15`), AND
- Custom per-machine `OperatorHmiProfile` technology & calibration registers (`IEEE_FLOAT32` / `INT32` / `COIL`).
"""

from __future__ import annotations

import csv
import io
from typing import Dict, List, Literal, Optional, Tuple

from pydantic import BaseModel, ConfigDict, Field

from machine_sim.core.manifest_schema import MachineManifest
from machine_sim.drivers.smc606_bridge import SMC606RegisterMap
from machine_sim.hmi.schema import OperatorHmiProfile, modbus_word_span_for_type

RegisterMapSection = Literal[
    "smc600_bas_handshake",
    "smc600_bas_telemetry",
    "smc606_iec_bridge",
    "operator_hmi_recipe",
]
ModbusAddressSpace = Literal["holding_4x", "coil_0x"]


def format_weintek_1based(space: ModbusAddressSpace, wire_0based: int) -> str:
    """Format 1-based Weintek EasyBuilder Pro address (`4x_1`, `0x_1`, etc.)."""
    prefix = "0x" if space == "coil_0x" else "4x"
    return f"{prefix}_{int(wire_0based) + 1}"


def format_mcgs_1based(space: ModbusAddressSpace, wire_0based: int) -> str:
    """Format 1-based MCGS McgsPro 6-digit Modbus address (`400001`, `000001`, `430001`)."""
    one_based = int(wire_0based) + 1
    if space == "coil_0x":
        return f"0{one_based:05d}"
    return f"4{one_based:05d}"


class HmiRegisterMapEntry(BaseModel):
    """Single row in the Weintek / MCGS Modbus & IEEE-754 Float Register Map."""

    model_config = ConfigDict(extra="forbid")

    entry_id: str
    section: RegisterMapSection
    label_vi: str
    label_en: str
    data_type: Literal["IEEE_FLOAT32", "INT32", "INT16", "UINT16", "COIL"]
    modbus_space: ModbusAddressSpace
    wire_address_0based: int
    word_count: int
    weintek_address_1based: str
    mcgs_address_1based: str
    smc_basic_symbol: str
    smc606_iec_symbol: str
    direction: Literal["HMI->SMC", "SMC->HMI", "R/W"]
    word_order: str = "ABCD_BIG_ENDIAN"
    unit: str = ""
    min_value: Optional[float] = None
    max_value: Optional[float] = None
    requires_pin: bool = False
    notes: str = ""


class OperatorHmiRegisterMapDocument(BaseModel):
    """Complete verified Modbus/IEEE register map document for external Weintek / MCGS panels."""

    model_config = ConfigDict(extra="forbid")

    schema_version: Literal["operator_hmi_register_map.v1"] = "operator_hmi_register_map.v1"
    machine_id: str
    controller_dialect: str
    protocol: Literal["modbus_tcp_rtu"] = "modbus_tcp_rtu"
    float_word_order: Literal["ABCD_BIG_ENDIAN_IEEE754"] = "ABCD_BIG_ENDIAN_IEEE754"
    removed_legacy_commands: List[str] = Field(
        default_factory=lambda: ["REG1 Command=4 (legacy zero counters — strictly removed)"]
    )
    zero_overlap_verified: bool = True
    entries: List[HmiRegisterMapEntry]


def _make_entry(
    *,
    entry_id: str,
    section: RegisterMapSection,
    vi: str,
    en: str,
    dtype: Literal["IEEE_FLOAT32", "INT32", "INT16", "UINT16", "COIL"],
    space: ModbusAddressSpace,
    addr: int,
    words: int,
    bas_sym: str,
    iec_sym: str,
    direction: Literal["HMI->SMC", "SMC->HMI", "R/W"],
    unit: str = "",
    lo: Optional[float] = None,
    hi: Optional[float] = None,
    pin: bool = False,
    notes: str = "",
) -> HmiRegisterMapEntry:
    return HmiRegisterMapEntry(
        entry_id=entry_id,
        section=section,
        label_vi=vi,
        label_en=en,
        data_type=dtype,
        modbus_space=space,
        wire_address_0based=addr,
        word_count=words,
        weintek_address_1based=format_weintek_1based(space, addr),
        mcgs_address_1based=format_mcgs_1based(space, addr),
        smc_basic_symbol=bas_sym,
        smc606_iec_symbol=iec_sym,
        direction=direction,
        word_order="BIT" if dtype == "COIL" else "ABCD_BIG_ENDIAN",
        unit=unit,
        min_value=lo,
        max_value=hi,
        requires_pin=pin,
        notes=notes,
    )


def export_operator_hmi_register_map(
    profile: OperatorHmiProfile,
    *,
    manifest: Optional[MachineManifest] = None,
) -> OperatorHmiRegisterMapDocument:
    """Build and verify a complete zero-overlap Weintek / MCGS Modbus & IEEE-754 Register Map."""
    entries: List[HmiRegisterMapEntry] = [
        # 1. Normative SMC604/606-BAS Protocol v1 Handshake & Motion Snapshot
        _make_entry(
            entry_id="sys_reg0_mode",
            section="smc600_bas_handshake",
            vi="Chế độ nhóm trục (0=XY, 1=XYZ, 2=XYZ+C, 5=Thay đá)",
            en="Motion Mode (0=XY, 1=XYZ, 2=XYZ+C, 5=WheelSwap)",
            dtype="INT16",
            space="holding_4x",
            addr=0,
            words=1,
            bas_sym="modbus_reg(0)",
            iec_sym="DWS[0] (Shared 4x_1)",
            direction="HMI->SMC",
            lo=0,
            hi=5,
            notes="Protocol v1 mode selector; in SMC606-IEC mode wire 0 acts as DWS[0] control bitmask.",
        ),
        _make_entry(
            entry_id="sys_reg1_command",
            section="smc600_bas_handshake",
            vi="Lệnh điều khiển (1=Chạy, 2=Dừng giảm tốc, 3=Dừng khẩn)",
            en="Command (1=Start, 2=Decel Stop, 3=Immediate Stop)",
            dtype="UINT16",
            space="holding_4x",
            addr=1,
            words=1,
            bas_sym="modbus_reg(1)",
            iec_sym="DWS[1]",
            direction="HMI->SMC",
            lo=1,
            hi=3,
            notes="Command 4 (legacy zero counters) is REMOVED and returns AppResult=1004.",
        ),
        _make_entry(
            entry_id="sys_ieee20_dx",
            section="smc600_bas_handshake",
            vi="Lượng dịch tương đối ΔX",
            en="Relative Displacement dX",
            dtype="IEEE_FLOAT32",
            space="holding_4x",
            addr=20,
            words=2,
            bas_sym="modbus_ieee(20)",
            iec_sym="DR[10_local]",
            direction="HMI->SMC",
            unit="mm",
        ),
        _make_entry(
            entry_id="sys_ieee22_dy",
            section="smc600_bas_handshake",
            vi="Lượng dịch tương đối ΔY",
            en="Relative Displacement dY",
            dtype="IEEE_FLOAT32",
            space="holding_4x",
            addr=22,
            words=2,
            bas_sym="modbus_ieee(22)",
            iec_sym="DR[11_local]",
            direction="HMI->SMC",
            unit="mm",
        ),
        _make_entry(
            entry_id="sys_ieee24_dz",
            section="smc600_bas_handshake",
            vi="Lượng dịch tương đối ΔZ",
            en="Relative Displacement dZ",
            dtype="IEEE_FLOAT32",
            space="holding_4x",
            addr=24,
            words=2,
            bas_sym="modbus_ieee(24)",
            iec_sym="DR[12_local]",
            direction="HMI->SMC",
            unit="mm",
        ),
        _make_entry(
            entry_id="sys_ieee26_dc",
            section="smc600_bas_handshake",
            vi="Lượng quay tương đối ΔC (đã unwrap)",
            en="Relative Displacement dC (Unwrapped)",
            dtype="IEEE_FLOAT32",
            space="holding_4x",
            addr=26,
            words=2,
            bas_sym="modbus_ieee(26)",
            iec_sym="DR[13_local]",
            direction="HMI->SMC",
            unit="deg",
        ),
        _make_entry(
            entry_id="sys_ieee30_feed",
            section="smc600_bas_handshake",
            vi="Tốc độ vector điều khiển",
            en="Controller Vector Feed",
            dtype="IEEE_FLOAT32",
            space="holding_4x",
            addr=30,
            words=2,
            bas_sym="modbus_ieee(30)",
            iec_sym="DR[15_local]",
            direction="HMI->SMC",
            unit="unit/s",
        ),
        _make_entry(
            entry_id="sys_ieee32_tacc",
            section="smc600_bas_handshake",
            vi="Thời gian tăng tốc Tacc",
            en="Acceleration Time Tacc",
            dtype="IEEE_FLOAT32",
            space="holding_4x",
            addr=32,
            words=2,
            bas_sym="modbus_ieee(32)",
            iec_sym="DR[16_local]",
            direction="HMI->SMC",
            unit="s",
            lo=0.005,
            hi=60.0,
        ),
        _make_entry(
            entry_id="sys_ieee34_tdec",
            section="smc600_bas_handshake",
            vi="Thời gian giảm tốc Tdec",
            en="Deceleration Time Tdec",
            dtype="IEEE_FLOAT32",
            space="holding_4x",
            addr=34,
            words=2,
            bas_sym="modbus_ieee(34)",
            iec_sym="DR[17_local]",
            direction="HMI->SMC",
            unit="s",
            lo=0.005,
            hi=60.0,
        ),
        _make_entry(
            entry_id="sys_ieee36_timeout",
            section="smc600_bas_handshake",
            vi="Giới hạn thời gian bước chạy Timeout",
            en="Step Watchdog Timeout",
            dtype="IEEE_FLOAT32",
            space="holding_4x",
            addr=36,
            words=2,
            bas_sym="modbus_ieee(36)",
            iec_sym="DR[18_local]",
            direction="HMI->SMC",
            unit="s",
            lo=0.1,
            hi=3600.0,
        ),
        _make_entry(
            entry_id="sys_reg200_req_seq",
            section="smc600_bas_handshake",
            vi="Số thứ tự yêu cầu RequestSeq (ghi sau cùng)",
            en="Request Sequence (Write LAST to commit)",
            dtype="UINT16",
            space="holding_4x",
            addr=200,
            words=1,
            bas_sym="modbus_reg(200)",
            iec_sym="DWU[200]",
            direction="HMI->SMC",
            notes="Max 1 outstanding request; write REG200 strictly after payload registers.",
        ),
        _make_entry(
            entry_id="sys_reg201_ack_seq",
            section="smc600_bas_telemetry",
            vi="Số thứ tự xác nhận AckSeq",
            en="Processed Sequence Ack",
            dtype="UINT16",
            space="holding_4x",
            addr=201,
            words=1,
            bas_sym="modbus_reg(201)",
            iec_sym="DWU[201]",
            direction="SMC->HMI",
        ),
        _make_entry(
            entry_id="sys_reg202_job_state",
            section="smc600_bas_telemetry",
            vi="Trạng thái chu trình (0..5)",
            en="Job State (0=Idle,1=Run,2=Done,3=Stopped,4=Fault,5=Stopping)",
            dtype="UINT16",
            space="holding_4x",
            addr=202,
            words=1,
            bas_sym="modbus_reg(202)",
            iec_sym="DWU[202]",
            direction="SMC->HMI",
            lo=0,
            hi=5,
        ),
        _make_entry(
            entry_id="sys_reg203_app_result",
            section="smc600_bas_telemetry",
            vi="Mã kết quả ứng dụng (0 / 1001..1012)",
            en="Application Result Code (0=OK, 1001..1012)",
            dtype="UINT16",
            space="holding_4x",
            addr=203,
            words=1,
            bas_sym="modbus_reg(203)",
            iec_sym="DWU[203]",
            direction="SMC->HMI",
        ),
        _make_entry(
            entry_id="sys_reg204_proto_ver",
            section="smc600_bas_telemetry",
            vi="Phiên bản giao thức (=1)",
            en="Protocol Version (=1)",
            dtype="UINT16",
            space="holding_4x",
            addr=204,
            words=1,
            bas_sym="modbus_reg(204)",
            iec_sym="DWU[204]",
            direction="SMC->HMI",
        ),
        _make_entry(
            entry_id="sys_reg207_native_rc",
            section="smc600_bas_telemetry",
            vi="Mã trả về SDK gốc (signed 16-bit)",
            en="Native LTSMC Return Code",
            dtype="INT16",
            space="holding_4x",
            addr=207,
            words=1,
            bas_sym="modbus_reg(207)",
            iec_sym="DWS[207]",
            direction="SMC->HMI",
        ),
        _make_entry(
            entry_id="sys_reg208_accepted_seq",
            section="smc600_bas_telemetry",
            vi="Seq của lệnh Start đang hiệu lực",
            en="Accepted Start Job Sequence",
            dtype="UINT16",
            space="holding_4x",
            addr=208,
            words=1,
            bas_sym="modbus_reg(208)",
            iec_sym="DWU[208]",
            direction="SMC->HMI",
        ),
        _make_entry(
            entry_id="sys_reg209_stop_reason",
            section="smc600_bas_telemetry",
            vi="Mã dừng bất thường / mã chẩn đoán cảm biến",
            en="Last Abnormal Stop Reason / Sensor Fault Pin",
            dtype="UINT16",
            space="holding_4x",
            addr=209,
            words=1,
            bas_sym="modbus_reg(209)",
            iec_sym="DWU[209]",
            direction="SMC->HMI",
        ),
        _make_entry(
            entry_id="sys_reg210_abort_rc",
            section="smc600_bas_telemetry",
            vi="Mã trả về lệnh dừng khẩn",
            en="Last Abort Return Code",
            dtype="INT16",
            space="holding_4x",
            addr=210,
            words=1,
            bas_sym="modbus_reg(210)",
            iec_sym="DWS[210]",
            direction="SMC->HMI",
        ),
        _make_entry(
            entry_id="sys_ieee50_cmd_x",
            section="smc600_bas_telemetry",
            vi="Tọa độ phát xung trục 0 (X)",
            en="Axis 0 (X) Commanded Position",
            dtype="IEEE_FLOAT32",
            space="holding_4x",
            addr=50,
            words=2,
            bas_sym="modbus_ieee(50)",
            iec_sym="DR[25_bas]",
            direction="SMC->HMI",
            unit="mm",
        ),
        _make_entry(
            entry_id="sys_ieee52_cmd_y",
            section="smc600_bas_telemetry",
            vi="Tọa độ phát xung trục 1 (Y)",
            en="Axis 1 (Y) Commanded Position",
            dtype="IEEE_FLOAT32",
            space="holding_4x",
            addr=52,
            words=2,
            bas_sym="modbus_ieee(52)",
            iec_sym="DR[26_bas]",
            direction="SMC->HMI",
            unit="mm",
        ),
        _make_entry(
            entry_id="sys_ieee54_cmd_z",
            section="smc600_bas_telemetry",
            vi="Tọa độ phát xung trục 2 (Z)",
            en="Axis 2 (Z) Commanded Position",
            dtype="IEEE_FLOAT32",
            space="holding_4x",
            addr=54,
            words=2,
            bas_sym="modbus_ieee(54)",
            iec_sym="DR[27_bas]",
            direction="SMC->HMI",
            unit="mm",
        ),
        _make_entry(
            entry_id="sys_ieee56_cmd_c",
            section="smc600_bas_telemetry",
            vi="Tọa độ phát xung trục 3 (C)",
            en="Axis 3 (C) Commanded Position",
            dtype="IEEE_FLOAT32",
            space="holding_4x",
            addr=56,
            words=2,
            bas_sym="modbus_ieee(56)",
            iec_sym="DR[28_bas]",
            direction="SMC->HMI",
            unit="deg",
        ),
        _make_entry(
            entry_id="sys_bit0_all_done",
            section="smc600_bas_telemetry",
            vi="Cờ tất cả các trục CheckDone=1 (M0 trong IEC = IN20)",
            en="All Axes CheckDone=1 Coil (IEC M0 = IN20_Probe)",
            dtype="COIL",
            space="coil_0x",
            addr=0,
            words=1,
            bas_sym="modbus_bit(0)",
            iec_sym="M0 (IN20_Probe)",
            direction="SMC->HMI",
        ),
    ]

    # 2. SMC606-IEC High-Address Bridge Telemetry (`DR[0..5]` @ 30000..30010, `DR[10..15]` @ 30020..30030, `M1..M3`)
    axis_names = (
        list(manifest.axis_mapping.keys())
        if manifest is not None
        else list(SMC606RegisterMap.DEFAULT_AXIS_ORDER[:4])
    )
    for idx, ax_name in enumerate(axis_names[:6]):
        wire_cmd = SMC606RegisterMap.DR_CMD_POS_BASE + 2 * idx
        wire_ltc = SMC606RegisterMap.DR_LATCH_POS_BASE + 2 * idx
        entries.append(
            _make_entry(
                entry_id=f"iec_dr_cmd_{ax_name.lower()}",
                section="smc606_iec_bridge",
                vi=f"Tọa độ lệnh SMC606-IEC trục {ax_name}",
                en=f"SMC606-IEC Commanded Position ({ax_name})",
                dtype="IEEE_FLOAT32",
                space="holding_4x",
                addr=wire_cmd,
                words=2,
                bas_sym=f"modbus_ieee({wire_cmd})",
                iec_sym=f"DR[{2 * idx}]",
                direction="SMC->HMI",
            )
        )
        entries.append(
            _make_entry(
                entry_id=f"iec_dr_latch_{ax_name.lower()}",
                section="smc606_iec_bridge",
                vi=f"Tọa độ chốt Latch LTC trục {ax_name}",
                en=f"SMC606-IEC High-Speed Latch q(t*) ({ax_name})",
                dtype="IEEE_FLOAT32",
                space="holding_4x",
                addr=wire_ltc,
                words=2,
                bas_sym=f"modbus_ieee({wire_ltc})",
                iec_sym=f"DR[{20 + 2 * idx}]",
                direction="SMC->HMI",
            )
        )

    for coil_addr, cid, vi_c, en_c in (
        (SMC606RegisterMap.COIL_GROUP_STOP_INTERLOCK, "iec_m1_group_stop", "Liên động dừng nhóm trục (EL+/EL-)", "Group Stop Interlock (EL+/EL-)"),
        (SMC606RegisterMap.COIL_CRITICAL_CRASH, "iec_m2_crash", "Báo động va chạm nghiêm trọng", "Critical Crash Alarm"),
        (SMC606RegisterMap.COIL_SETTER_OVERTRAVEL_BROKEN, "iec_m3_overtravel", "Quá hành trình đầu dò (>1.5mm)", "Probe Overtravel Fault (>1.5mm)"),
    ):
        entries.append(
            _make_entry(
                entry_id=cid,
                section="smc606_iec_bridge",
                vi=vi_c,
                en=en_c,
                dtype="COIL",
                space="coil_0x",
                addr=coil_addr,
                words=1,
                bas_sym=f"modbus_bit({coil_addr})",
                iec_sym=f"M{coil_addr}",
                direction="SMC->HMI",
            )
        )

    # 3. Custom OperatorHmiProfile Recipe & Calibration Fields
    for grp in profile.parameter_groups:
        for fld in grp.fields:
            mb = fld.modbus_register
            if mb is None:
                continue
            is_coil = mb.register_type == "COIL"
            space: ModbusAddressSpace = "coil_0x" if is_coil else "holding_4x"
            words = modbus_word_span_for_type(mb.register_type)
            if mb.register_type == "IEEE_FLOAT32":
                bas_sym = f"modbus_ieee({mb.address})"
                iec_sym = f"DR[{mb.address // 2}]"
            elif mb.register_type == "INT32":
                bas_sym = f"modbus_long({mb.address})"
                iec_sym = f"DDS[{mb.address // 2}]"
            else:
                bas_sym = f"modbus_bit({mb.address})"
                iec_sym = f"M{mb.address}"

            entries.append(
                _make_entry(
                    entry_id=f"hmi_{fld.field_id}",
                    section="operator_hmi_recipe",
                    vi=fld.label.label_vi,
                    en=fld.label.label_en,
                    dtype=mb.register_type,
                    space=space,
                    addr=mb.address,
                    words=words,
                    bas_sym=bas_sym,
                    iec_sym=iec_sym,
                    direction="R/W",
                    unit=fld.unit,
                    lo=fld.min_value,
                    hi=fld.max_value,
                    pin=fld.requires_pin,
                    notes=f"Group: {grp.group_id}" + (" [PIN Protected]" if fld.requires_pin else ""),
                )
            )

    # Final exhaustive non-overlap verification across ALL entries in the exported document
    holding_spans: List[Tuple[int, int, str]] = []
    coil_seen: Dict[int, str] = {}
    for ent in entries:
        if ent.modbus_space == "coil_0x":
            if ent.wire_address_0based in coil_seen:
                raise ValueError(
                    f"Register map coil collision at {ent.wire_address_0based}: "
                    f"{coil_seen[ent.wire_address_0based]} vs {ent.entry_id}"
                )
            coil_seen[ent.wire_address_0based] = ent.entry_id
        else:
            lo = ent.wire_address_0based
            hi = lo + ent.word_count - 1
            for plo, phi, pid in holding_spans:
                if not (hi < plo or lo > phi):
                    raise ValueError(
                        f"Register map holding overlap: {ent.entry_id} [{lo}..{hi}] vs {pid} [{plo}..{phi}]"
                    )
            holding_spans.append((lo, hi, ent.entry_id))

    return OperatorHmiRegisterMapDocument(
        machine_id=profile.machine_id,
        controller_dialect=profile.controller_dialect,
        zero_overlap_verified=True,
        entries=entries,
    )


def render_register_map_csv(doc: OperatorHmiRegisterMapDocument) -> str:
    """Serialize `OperatorHmiRegisterMapDocument` to UTF-8 CSV for Weintek / MCGS tag import."""
    buf = io.StringIO()
    fieldnames = [
        "entry_id",
        "section",
        "label_vi",
        "label_en",
        "data_type",
        "modbus_space",
        "wire_address_0based",
        "word_count",
        "weintek_address_1based",
        "mcgs_address_1based",
        "smc_basic_symbol",
        "smc606_iec_symbol",
        "direction",
        "word_order",
        "unit",
        "min_value",
        "max_value",
        "requires_pin",
        "notes",
    ]
    writer = csv.DictWriter(buf, fieldnames=fieldnames, lineterminator="\n")
    writer.writeheader()
    for ent in doc.entries:
        writer.writerow(ent.model_dump(mode="json"))
    return buf.getvalue()


def render_register_map_markdown(doc: OperatorHmiRegisterMapDocument) -> str:
    """Render human-readable Weintek / MCGS Modbus & IEEE-754 Register Map Markdown table."""
    lines: List[str] = [
        f"# Weintek / MCGS Modbus & IEEE-754 Float Register Map — `{doc.machine_id}`",
        "",
        f"- **Controller Dialect:** `{doc.controller_dialect}`",
        f"- **Float32 Word Order:** `{doc.float_word_order}` (`2 × 16-bit` Holding Words)",
        f"- **Zero-Overlap Verified:** `{'PASS' if doc.zero_overlap_verified else 'FAIL'}` (`{len(doc.entries)}` mapped entries)",
        "- **Protocol v1 Safety Note:** `REG1 Command 4` (legacy zero counters) is **strictly removed** (`AppResult = 1004`); always commit `REG200` (`4x_201`) **last** with at most `1` outstanding request.",
        "",
        "| ID | Section | Nhãn (VI) / Label (EN) | Type | Wire (0-based) | Weintek (1-based) | MCGS (1-based) | SMC BASIC | SMC606-IEC | Dir | Range / Unit | PIN |",
        "| :--- | :--- | :--- | :--- | ---: | :--- | :--- | :--- | :--- | :--- | :--- | :---: |",
    ]
    for e in doc.entries:
        rng = ""
        if e.min_value is not None and e.max_value is not None:
            rng = f"`[{e.min_value}..{e.max_value}]`"
        if e.unit:
            rng = f"{rng} {e.unit}".strip()
        pin_txt = "LOCKED" if e.requires_pin else "-"
        lines.append(
            f"| `{e.entry_id}` | `{e.section}` | {e.label_vi} / *{e.label_en}* | `{e.data_type}` | "
            f"`{e.wire_address_0based}` ({e.word_count}w) | `{e.weintek_address_1based}` | "
            f"`{e.mcgs_address_1based}` | `{e.smc_basic_symbol}` | `{e.smc606_iec_symbol}` | "
            f"`{e.direction}` | {rng or '-'} | {pin_txt} |"
        )
    lines.append("")
    return "\n".join(lines)
