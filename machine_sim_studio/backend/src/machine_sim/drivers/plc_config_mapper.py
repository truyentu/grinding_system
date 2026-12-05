"""Declarative PLC/CNC Variable Mapper, Modbus TCP Codecs, SoftPLC Sandbox & Live Sync (M9).

Builds on `machine_sim.drivers.smc606_bridge` (`ModbusTcpClient`, `MockSMC606SoftPLC`,
`is_loopback_host`) with ZERO modifications to `machine_sim.core`.

Safety Invariant:
`allow_live_hardware: bool = False` by default on every network operation. Non-loopback
hosts (e.g., `192.168.1.3`) raise `PermissionError` unless explicitly authorized.
"""

from __future__ import annotations

import math
import struct
import threading
import time
from typing import Any, Callable, Dict, List, Literal, Mapping, Optional, Sequence, Tuple, Union

from pydantic import BaseModel, ConfigDict, Field, field_validator, model_validator

from machine_sim.core.manifest_schema import MachineManifest
from machine_sim.drivers.smc606_bridge import (
    ModbusTcpClient,
    MockSMC606SoftPLC,
    SMC606RegisterMap,
    is_loopback_host,
)
from machine_sim.drivers.trajectory_player import home_axes_for_manifest

PlcDataType = Literal[
    "COIL",
    "HOLDING_INT16",
    "HOLDING_UINT16",
    "HOLDING_INT32_BE",
    "HOLDING_INT32_CDAB",
    "HOLDING_UINT32_CDAB",
    "HOLDING_FLOAT32_BE",
    "HOLDING_FLOAT32_CDAB",
    "HOLDING_BITMASK",
]

PlcBindingKind = Literal[
    "axis_position",
    "two_pos_link",
    "process_io",
    "sim_feedback",
]

_TWO_REG_TYPES = frozenset(
    {
        "HOLDING_INT32_BE",
        "HOLDING_INT32_CDAB",
        "HOLDING_UINT32_CDAB",
        "HOLDING_FLOAT32_BE",
        "HOLDING_FLOAT32_CDAB",
    }
)
_BOOL_TYPES = frozenset({"COIL", "HOLDING_BITMASK"})
_MAX_MODBUS_READ_REGS = 120
_MAX_MODBUS_READ_COILS = 1000


def ensure_loopback_or_authorized(host: str, allow_live_hardware: bool) -> None:
    """Enforce loopback-only safety unless `allow_live_hardware=True` is explicitly passed."""
    if not allow_live_hardware and not is_loopback_host(host):
        raise PermissionError(
            f"Blocked PLC connection to non-loopback host '{host}' because "
            "allow_live_hardware=False. Set allow_live_hardware=True only with "
            "explicit hardware authorization."
        )


def register_count_for_data_type(data_type: PlcDataType) -> int:
    """Return 16-bit Modbus register span (or 1 for COIL bit)."""
    return 2 if data_type in _TWO_REG_TYPES else 1


class PlcBindingRule(BaseModel):
    """Single declarative mapping rule between a Modbus coil/register and a Digital Twin target."""

    model_config = ConfigDict(extra="ignore")

    rule_id: str = Field(min_length=1)
    enabled: bool = True
    kind: PlcBindingKind
    target_id: str = Field(min_length=1)
    data_type: PlcDataType
    address: int = Field(ge=0, le=65535)
    bit_index: int = Field(default=0, ge=0, le=15)
    scale: float = 1.0
    offset: float = 0.0
    pos_when_false: float = 0.0
    pos_when_true: float = 50.0
    description: str = ""

    @field_validator("scale", "offset", "pos_when_false", "pos_when_true")
    @classmethod
    def _validate_finite_float(cls, val: float) -> float:
        num = float(val)
        if not math.isfinite(num):
            raise ValueError(f"Numeric rule parameter must be finite, got {val!r}")
        return num

    @model_validator(mode="after")
    def _validate_address_width(self) -> "PlcBindingRule":
        if self.data_type in _TWO_REG_TYPES and self.address > 65534:
            raise ValueError(
                f"2-register data_type '{self.data_type}' at address {self.address} "
                "exceeds 16-bit Modbus register space (max 65534)"
            )
        return self


class PlcMappingConfig(BaseModel):
    """Complete declarative PLC/CNC mapping profile for a machine."""

    model_config = ConfigDict(extra="ignore")

    machine_id: str = Field(min_length=1)
    protocol: Literal["modbus_tcp"] = "modbus_tcp"
    unit_id: int = Field(default=1, ge=0, le=255)
    poll_hz: float = Field(default=50.0, ge=1.0, le=250.0)
    rules: List[PlcBindingRule] = Field(default_factory=list)

    @field_validator("poll_hz")
    @classmethod
    def _validate_poll_hz(cls, val: float) -> float:
        num = float(val)
        if not math.isfinite(num):
            raise ValueError(f"poll_hz must be finite, got {val!r}")
        return num

    @model_validator(mode="after")
    def _validate_unique_rule_ids(self) -> "PlcMappingConfig":
        seen: set[str] = set()
        for rule in self.rules:
            if rule.rule_id in seen:
                raise ValueError(f"Duplicate rule_id '{rule.rule_id}' in PlcMappingConfig")
            seen.add(rule.rule_id)
        return self


def _primary_process_flag_for_category(category: str) -> str:
    if category == "laser_tube":
        return "laser_on"
    if category == "welder_3p2r":
        return "DO_ArcStart"
    if category == "painter_3p2r":
        return "DO_Fluid_Needle"
    return "spindle_on"


def default_plc_mapping_for_manifest(manifest: MachineManifest) -> PlcMappingConfig:
    """Generate sensible category-aware SMC606-IEC default Modbus TCP binding rules."""
    rules: List[PlcBindingRule] = []
    used_ids: set[str] = set()

    def _unique_id(base: str) -> str:
        cand = base
        suffix = 2
        while cand in used_ids:
            cand = f"{base}_{suffix}"
            suffix += 1
        used_ids.add(cand)
        return cand

    for idx, axis_name in enumerate(manifest.axis_mapping.keys()):
        addr = SMC606RegisterMap.DR_CMD_POS_BASE + (2 * idx)
        dr_idx = 2 * idx
        hmi_addr = addr + 1
        rules.append(
            PlcBindingRule(
                rule_id=_unique_id(f"bind_{axis_name.lower()}_pos"),
                enabled=True,
                kind="axis_position",
                target_id=axis_name,
                data_type="HOLDING_FLOAT32_BE",
                address=addr,
                bit_index=0,
                scale=1.0,
                offset=0.0,
                description=f"SMC606 DR[{dr_idx}] (HMI 4x_{hmi_addr}) -> {axis_name} Axis",
            )
        )

    primary_flag = _primary_process_flag_for_category(manifest.machine_category)
    rules.append(
        PlcBindingRule(
            rule_id=_unique_id(f"bind_{primary_flag.lower()}"),
            enabled=True,
            kind="process_io",
            target_id=primary_flag,
            data_type="HOLDING_BITMASK",
            address=SMC606RegisterMap.DWS_CTRL_ADDR,
            bit_index=0,
            description=f"SMC606 DWS[0].0 (HMI 4x_1 bit 0) -> {primary_flag}",
        )
    )
    rules.append(
        PlcBindingRule(
            rule_id=_unique_id("bind_arm_probe"),
            enabled=True,
            kind="process_io",
            target_id="arm_probe",
            data_type="HOLDING_BITMASK",
            address=SMC606RegisterMap.DWS_CTRL_ADDR,
            bit_index=2,
            description="SMC606 DWS[0].2 (HMI 4x_1 bit 2) -> arm_probe",
        )
    )

    rules.extend(
        [
            PlcBindingRule(
                rule_id=_unique_id("fb_in20_probe"),
                enabled=True,
                kind="sim_feedback",
                target_id="IN20_Probe",
                data_type="COIL",
                address=SMC606RegisterMap.COIL_IN20_PROBE,
                description="Sim -> SMC606 M0 (HMI 0x_1) IN20_Probe",
            ),
            PlcBindingRule(
                rule_id=_unique_id("fb_group_stop_interlock"),
                enabled=True,
                kind="sim_feedback",
                target_id="GroupStopInterlock",
                data_type="COIL",
                address=SMC606RegisterMap.COIL_GROUP_STOP_INTERLOCK,
                description="Sim -> SMC606 M1 (HMI 0x_2) GroupStopInterlock",
            ),
            PlcBindingRule(
                rule_id=_unique_id("fb_critical_crash"),
                enabled=True,
                kind="sim_feedback",
                target_id="CriticalCrash",
                data_type="COIL",
                address=SMC606RegisterMap.COIL_CRITICAL_CRASH,
                description="Sim -> SMC606 M2 (HMI 0x_3) CriticalCrash",
            ),
        ]
    )

    if manifest.machine_category == "laser_tube":
        rules.append(
            PlcBindingRule(
                rule_id=_unique_id("fb_enc5_counts"),
                enabled=True,
                kind="sim_feedback",
                target_id="ENC5_Counts",
                data_type="HOLDING_INT32_BE",
                address=30040,
                description="Sim -> SMC606 DR[20] (HMI 4x_30041) ENC5 Capacitive Height Counts (um)",
            )
        )

    return PlcMappingConfig(
        machine_id=manifest.machine_id,
        protocol="modbus_tcp",
        unit_id=1,
        poll_hz=50.0,
        rules=rules,
    )


def _to_bool(value: Union[float, int, bool]) -> bool:
    if isinstance(value, bool):
        return value
    if isinstance(value, int):
        return value != 0
    num = float(value)
    if not math.isfinite(num):
        return False
    return abs(num) > 0.0


def encode_coil_value(value: Union[float, int, bool]) -> bool:
    """Encode a Python scalar/bool to a single Modbus coil state."""
    return _to_bool(value)


def decode_coil_value(coil: bool) -> bool:
    """Decode a Modbus coil state to Python bool."""
    return bool(coil)


def encode_holding_registers(
    data_type: PlcDataType,
    value: Union[float, int, bool],
    *,
    bit_index: int = 0,
    existing_register: int = 0,
) -> List[int]:
    """Encode a Python scalar/bool into 1 or 2 uint16 holding registers."""
    if data_type == "COIL":
        raise ValueError("Use encode_coil_value() for COIL data_type")
    if bit_index < 0 or bit_index > 15:
        raise ValueError(f"bit_index must be 0..15, got {bit_index}")

    if data_type == "HOLDING_BITMASK":
        mask = 1 << bit_index
        base = int(existing_register) & 0xFFFF
        updated = (base | mask) if _to_bool(value) else (base & (~mask & 0xFFFF))
        return [updated]

    num = (1.0 if value else 0.0) if isinstance(value, bool) else float(value)
    if not math.isfinite(num):
        raise ValueError(f"Cannot encode non-finite value {value!r} for {data_type}")

    if data_type == "HOLDING_INT16":
        ival = max(-32768, min(32767, int(round(num))))
        return [struct.unpack(">H", struct.pack(">h", ival))[0]]

    if data_type == "HOLDING_UINT16":
        uval = max(0, min(65535, int(round(num))))
        return [uval]

    if data_type == "HOLDING_INT32_BE":
        i32 = max(-2147483648, min(2147483647, int(round(num))))
        hi, lo = struct.unpack(">HH", struct.pack(">i", i32))
        return [int(hi), int(lo)]

    if data_type == "HOLDING_INT32_CDAB":
        raw_int = int(value) if (isinstance(value, int) and not isinstance(value, bool)) else int(round(num))
        i32 = max(-2147483648, min(2147483647, raw_int))
        u32 = i32 & 0xFFFFFFFF
        return [int(u32 & 0xFFFF), int((u32 >> 16) & 0xFFFF)]

    if data_type == "HOLDING_UINT32_CDAB":
        raw_int = int(value) if (isinstance(value, int) and not isinstance(value, bool)) else int(round(num))
        u32 = max(0, min(0xFFFFFFFF, raw_int))
        return [int(u32 & 0xFFFF), int((u32 >> 16) & 0xFFFF)]

    if data_type == "HOLDING_FLOAT32_BE":
        hi, lo = struct.unpack(">HH", struct.pack(">f", num))
        return [int(hi), int(lo)]

    if data_type == "HOLDING_FLOAT32_CDAB":
        hi, lo = struct.unpack(">HH", struct.pack(">f", num))
        return [int(lo), int(hi)]

    raise ValueError(f"Unsupported PlcDataType: {data_type!r}")


def decode_holding_registers(
    data_type: PlcDataType,
    registers: Sequence[int],
    *,
    bit_index: int = 0,
) -> Union[float, int, bool]:
    """Decode 1 or 2 uint16 holding registers according to `data_type`."""
    if data_type == "COIL":
        raise ValueError("Use decode_coil_value() for COIL data_type")
    if bit_index < 0 or bit_index > 15:
        raise ValueError(f"bit_index must be 0..15, got {bit_index}")

    need = register_count_for_data_type(data_type)
    if len(registers) < need:
        raise ValueError(f"{data_type} requires {need} register(s), got {len(registers)}")

    r0 = int(registers[0]) & 0xFFFF
    if data_type == "HOLDING_BITMASK":
        return bool((r0 >> bit_index) & 1)
    if data_type == "HOLDING_INT16":
        return int(struct.unpack(">h", struct.pack(">H", r0))[0])
    if data_type == "HOLDING_UINT16":
        return int(r0)

    r1 = int(registers[1]) & 0xFFFF
    if data_type == "HOLDING_INT32_BE":
        return int(struct.unpack(">i", struct.pack(">HH", r0, r1))[0])
    if data_type == "HOLDING_INT32_CDAB":
        u32 = ((r1 & 0xFFFF) << 16) | (r0 & 0xFFFF)
        return int(u32 - 0x100000000) if (u32 & 0x80000000) else int(u32)
    if data_type == "HOLDING_UINT32_CDAB":
        return int(((r1 & 0xFFFF) << 16) | (r0 & 0xFFFF))
    if data_type == "HOLDING_FLOAT32_BE":
        val = float(struct.unpack(">f", struct.pack(">HH", r0, r1))[0])
        return val if math.isfinite(val) else 0.0
    if data_type == "HOLDING_FLOAT32_CDAB":
        val = float(struct.unpack(">f", struct.pack(">HH", r1, r0))[0])
        return val if math.isfinite(val) else 0.0

    raise ValueError(f"Unsupported PlcDataType: {data_type!r}")


def apply_rule_scaling(
    rule: PlcBindingRule,
    raw_value: Union[float, int, bool],
) -> Union[float, bool]:
    """Convert raw decoded PLC value into simulation engineering units or flag."""
    if rule.kind == "axis_position":
        num = (1.0 if raw_value else 0.0) if isinstance(raw_value, bool) else float(raw_value)
        scaled = (num * float(rule.scale)) + float(rule.offset)
        return scaled if math.isfinite(scaled) else 0.0

    if rule.kind == "two_pos_link":
        return float(rule.pos_when_true if _to_bool(raw_value) else rule.pos_when_false)

    if rule.kind == "process_io":
        if rule.data_type in _BOOL_TYPES:
            return _to_bool(raw_value)
        num = float(raw_value)
        scaled = (num * float(rule.scale)) + float(rule.offset)
        return scaled if math.isfinite(scaled) else 0.0

    # sim_feedback
    if rule.data_type in _BOOL_TYPES:
        return _to_bool(raw_value)
    if rule.data_type in (
        "HOLDING_INT16",
        "HOLDING_UINT16",
        "HOLDING_INT32_BE",
        "HOLDING_INT32_CDAB",
        "HOLDING_UINT32_CDAB",
    ):
        return int(raw_value)
    return float(raw_value)


def _merge_contiguous_spans(
    spans: Sequence[Tuple[int, int]],
    max_span_len: int,
) -> List[Tuple[int, int]]:
    """Merge contiguous or overlapping [start, end) address spans without reading gap addresses."""
    if not spans:
        return []
    ordered = sorted(spans)
    merged: List[Tuple[int, int]] = [ordered[0]]
    for start, end in ordered[1:]:
        prev_start, prev_end = merged[-1]
        if start <= prev_end and (max(prev_end, end) - prev_start) <= max_span_len:
            merged[-1] = (prev_start, max(prev_end, end))
        else:
            merged.append((start, end))
    return merged


def _read_rules_over_modbus(
    client: ModbusTcpClient,
    rules: Sequence[PlcBindingRule],
) -> Tuple[Dict[int, bool], Dict[int, int]]:
    coil_spans: List[Tuple[int, int]] = []
    reg_spans: List[Tuple[int, int]] = []
    for rule in rules:
        if not rule.enabled:
            continue
        if rule.data_type == "COIL":
            coil_spans.append((rule.address, rule.address + 1))
        else:
            count = register_count_for_data_type(rule.data_type)
            reg_spans.append((rule.address, rule.address + count))

    coils: Dict[int, bool] = {}
    for start, end in _merge_contiguous_spans(coil_spans, _MAX_MODBUS_READ_COILS):
        bits = client.read_coils(start, end - start)
        for idx, bit in enumerate(bits):
            coils[start + idx] = bool(bit)

    regs: Dict[int, int] = {}
    for start, end in _merge_contiguous_spans(reg_spans, _MAX_MODBUS_READ_REGS):
        vals = client.read_holding_registers(start, end - start)
        for idx, val in enumerate(vals):
            regs[start + idx] = int(val) & 0xFFFF

    return coils, regs


def _decode_rules_snapshot(
    rules: Sequence[PlcBindingRule],
    coils: Mapping[int, bool],
    regs: Mapping[int, int],
) -> Tuple[Dict[str, float], Dict[str, Union[bool, float]], Dict[str, Any], Dict[str, Any]]:
    decoded_axes: Dict[str, float] = {}
    decoded_io: Dict[str, Union[bool, float]] = {}
    decoded_feedback: Dict[str, Any] = {}
    rule_values: Dict[str, Any] = {}

    for rule in rules:
        if not rule.enabled:
            continue
        if rule.data_type == "COIL":
            raw: Union[float, int, bool] = decode_coil_value(coils.get(rule.address, False))
        else:
            cnt = register_count_for_data_type(rule.data_type)
            reg_slice = [regs.get(rule.address + i, 0) for i in range(cnt)]
            raw = decode_holding_registers(
                rule.data_type, reg_slice, bit_index=rule.bit_index
            )

        val = apply_rule_scaling(rule, raw)
        rule_values[rule.rule_id] = val
        if rule.kind in ("axis_position", "two_pos_link"):
            decoded_axes[rule.target_id] = float(val)
        elif rule.kind == "process_io":
            decoded_io[rule.target_id] = val
        elif rule.kind == "sim_feedback":
            decoded_feedback[rule.target_id] = val

    return decoded_axes, decoded_io, decoded_feedback, rule_values


def _write_feedback_over_modbus(
    client: ModbusTcpClient,
    rules: Sequence[PlcBindingRule],
    feedback: Mapping[str, Any],
) -> Dict[str, Any]:
    """Write `sim_feedback` values back to PLC coils and holding registers."""
    coil_writes: Dict[int, bool] = {}
    reg_writes: Dict[int, int] = {}
    bitmask_rules: List[Tuple[PlcBindingRule, bool]] = []
    written_feedback: Dict[str, Any] = {}

    for rule in rules:
        if not rule.enabled or rule.kind != "sim_feedback":
            continue
        if rule.target_id not in feedback:
            continue
        fb_val = feedback[rule.target_id]
        written_feedback[rule.target_id] = fb_val
        if rule.data_type == "COIL":
            coil_writes[rule.address] = encode_coil_value(fb_val)
        elif rule.data_type == "HOLDING_BITMASK":
            bitmask_rules.append((rule, encode_coil_value(fb_val)))
        else:
            encoded = encode_holding_registers(rule.data_type, fb_val)
            for offset, reg_val in enumerate(encoded):
                reg_writes[rule.address + offset] = reg_val

    if bitmask_rules:
        bit_addrs = sorted({r.address for r, _ in bitmask_rules})
        for start, end in _merge_contiguous_spans(
            [(a, a + 1) for a in bit_addrs], _MAX_MODBUS_READ_REGS
        ):
            cur_vals = client.read_holding_registers(start, end - start)
            for idx, v in enumerate(cur_vals):
                addr = start + idx
                if addr not in reg_writes:
                    reg_writes[addr] = int(v) & 0xFFFF
        for rule, bit_val in bitmask_rules:
            cur = reg_writes.get(rule.address, 0)
            reg_writes[rule.address] = encode_holding_registers(
                "HOLDING_BITMASK",
                bit_val,
                bit_index=rule.bit_index,
                existing_register=cur,
            )[0]

    # Batch contiguous coil writes via FC15
    if coil_writes:
        sorted_c = sorted(coil_writes.keys())
        run_start = sorted_c[0]
        run_vals: List[bool] = [coil_writes[run_start]]
        for addr in sorted_c[1:]:
            if addr == run_start + len(run_vals) and len(run_vals) < _MAX_MODBUS_READ_COILS:
                run_vals.append(coil_writes[addr])
            else:
                client.write_multiple_coils(run_start, run_vals)
                run_start = addr
                run_vals = [coil_writes[addr]]
        client.write_multiple_coils(run_start, run_vals)

    # Batch contiguous register writes via FC16
    if reg_writes:
        sorted_r = sorted(reg_writes.keys())
        run_start = sorted_r[0]
        run_regs: List[int] = [reg_writes[run_start]]
        for addr in sorted_r[1:]:
            if addr == run_start + len(run_regs) and len(run_regs) < _MAX_MODBUS_READ_REGS:
                run_regs.append(reg_writes[addr])
            else:
                client.write_multiple_registers(run_start, run_regs)
                run_start = addr
                run_regs = [reg_writes[addr]]
        client.write_multiple_registers(run_start, run_regs)

    return written_feedback


def test_read_plc_mapping(
    config: PlcMappingConfig,
    host: str,
    port: int,
    *,
    allow_live_hardware: bool = False,
    timeout_s: float = 2.0,
) -> Dict[str, Any]:
    """Perform a single safe ConnectionTester Modbus TCP read & decode cycle."""
    ensure_loopback_or_authorized(host, allow_live_hardware)
    t0 = time.perf_counter()
    client = ModbusTcpClient(host, int(port), unit_id=config.unit_id, timeout_s=timeout_s)
    client.connect()
    try:
        coils, regs = _read_rules_over_modbus(client, config.rules)
    finally:
        client.close()

    latency_ms = round((time.perf_counter() - t0) * 1000.0, 3)
    decoded_axes, decoded_io, decoded_feedback, rule_values = _decode_rules_snapshot(
        config.rules, coils, regs
    )
    return {
        "ok": True,
        "latency_ms": latency_ms,
        "decoded_axes": decoded_axes,
        "decoded_io": decoded_io,
        "decoded_feedback": decoded_feedback,
        "rule_values": rule_values,
    }


test_read_plc_mapping.__test__ = False  # type: ignore[attr-defined]


class PlcSandboxManager:
    """Thread-safe local loopback SoftPLC (`127.0.0.1:0`) with register/coil poker."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._plc: Optional[MockSMC606SoftPLC] = None

    def _initialize_ram_from_manifest(
        self,
        plc: MockSMC606SoftPLC,
        manifest: Optional[MachineManifest],
        config: Optional[PlcMappingConfig],
    ) -> None:
        if manifest is None:
            return
        cfg = config if config is not None else default_plc_mapping_for_manifest(manifest)
        home = home_axes_for_manifest(manifest)
        joint_to_axis = {jid: ax for ax, jid in manifest.axis_mapping.items()}

        with plc._lock:
            plc._registers.clear()
            plc._coils.clear()
            plc._registers[SMC606RegisterMap.DWS_CTRL_ADDR] = 0
            for i in range(SMC606RegisterMap.NUM_AXES * 2):
                plc._registers[SMC606RegisterMap.DR_CMD_POS_BASE + i] = 0
                plc._registers[SMC606RegisterMap.DR_LATCH_POS_BASE + i] = 0
            for i in range(SMC606RegisterMap.TOTAL_COILS):
                plc._coils[i] = False

            for rule in cfg.rules:
                if not rule.enabled:
                    continue
                if rule.kind == "axis_position":
                    ax_key = (
                        rule.target_id
                        if rule.target_id in home
                        else joint_to_axis.get(rule.target_id, "")
                    )
                    if ax_key not in home:
                        continue
                    eng_val = float(home[ax_key])
                    raw_val = (
                        (eng_val - float(rule.offset)) / float(rule.scale)
                        if abs(float(rule.scale)) > 1e-12
                        else eng_val
                    )
                    self._write_ram_unlocked(plc, rule.data_type, rule.address, raw_val, rule.bit_index)
                elif rule.kind == "two_pos_link":
                    ax_key = (
                        rule.target_id
                        if rule.target_id in home
                        else joint_to_axis.get(rule.target_id, "")
                    )
                    if ax_key not in home:
                        continue
                    eng_val = float(home[ax_key])
                    flag = abs(eng_val - rule.pos_when_true) < abs(eng_val - rule.pos_when_false)
                    self._write_ram_unlocked(plc, rule.data_type, rule.address, flag, rule.bit_index)

    @staticmethod
    def _write_ram_unlocked(
        plc: MockSMC606SoftPLC,
        data_type: PlcDataType,
        address: int,
        value: Union[float, int, bool],
        bit_index: int = 0,
    ) -> None:
        if data_type == "COIL":
            plc._coils[address] = encode_coil_value(value)
            return
        existing = plc._registers.get(address, 0)
        encoded = encode_holding_registers(
            data_type, value, bit_index=bit_index, existing_register=existing
        )
        for offset, reg_val in enumerate(encoded):
            plc._registers[address + offset] = reg_val

    def start(
        self,
        manifest: Optional[MachineManifest] = None,
        config: Optional[PlcMappingConfig] = None,
    ) -> Dict[str, Any]:
        with self._lock:
            if self._plc is None:
                axis_order = (
                    tuple(manifest.axis_mapping.keys())
                    if manifest is not None and manifest.axis_mapping
                    else SMC606RegisterMap.DEFAULT_AXIS_ORDER
                )
                plc = MockSMC606SoftPLC(
                    protocol="modbus_tcp",
                    host="127.0.0.1",
                    port=0,
                    axis_order=axis_order,
                )
                plc.start()
                self._plc = plc
            else:
                plc = self._plc
            self._initialize_ram_from_manifest(plc, manifest, config)
            return {
                "running": True,
                "host": "127.0.0.1",
                "port": int(plc.port),
            }

    def stop(self) -> Dict[str, Any]:
        with self._lock:
            plc = self._plc
            self._plc = None
        if plc is not None:
            plc.stop()
        return {"running": False, "host": "127.0.0.1", "port": None}

    def status(self) -> Dict[str, Any]:
        with self._lock:
            if self._plc is None:
                return {"running": False, "host": "127.0.0.1", "port": None}
            return {"running": True, "host": "127.0.0.1", "port": int(self._plc.port)}

    def write_value(
        self,
        data_type: PlcDataType,
        address: int,
        value: Union[float, int, bool],
        bit_index: int = 0,
    ) -> Dict[str, Any]:
        if address < 0 or address > 65535:
            raise ValueError(f"Modbus address out of range 0..65535: {address}")
        if data_type in _TWO_REG_TYPES and address > 65534:
            raise ValueError(f"2-register data_type '{data_type}' requires address <= 65534")
        if bit_index < 0 or bit_index > 15:
            raise ValueError(f"bit_index out of range 0..15: {bit_index}")

        with self._lock:
            plc = self._plc
            if plc is None:
                raise RuntimeError("SoftPLC Sandbox is not running")
            with plc._lock:
                self._write_ram_unlocked(plc, data_type, address, value, bit_index)
            port = int(plc.port)

        return {
            "ok": True,
            "data_type": data_type,
            "address": int(address),
            "bit_index": int(bit_index),
            "value": value,
            "port": port,
        }


LiveStepCallback = Callable[
    [Dict[str, float], Dict[str, Any]],
    Tuple[Dict[str, Any], Optional[bytes], Dict[str, Any]],
]
LiveFrameCallback = Callable[[Dict[str, Any], Optional[bytes], bool], None]


class PlcLiveSyncEngine:
    """Background polling loop bridging any mapped Modbus TCP PLC with live simulation."""

    def __init__(
        self,
        *,
        config: PlcMappingConfig,
        host: str,
        port: int,
        hz: float = 30.0,
        allow_live_hardware: bool = False,
        step_callback: LiveStepCallback,
        on_frame_callback: Optional[LiveFrameCallback] = None,
        timeout_s: float = 2.0,
    ) -> None:
        ensure_loopback_or_authorized(host, allow_live_hardware)
        self._config = config.model_copy(deep=True)
        self.host = host
        self.port = int(port)
        self.hz = max(1.0, min(250.0, float(hz)))
        self.allow_live_hardware = bool(allow_live_hardware)
        self._step_callback = step_callback
        self._on_frame_callback = on_frame_callback
        self._timeout_s = float(timeout_s)

        self._io_lock = threading.Lock()
        self._state_lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._client: Optional[ModbusTcpClient] = None

        self._cycle_count: int = 0
        self._last_step_ms: float = 0.0
        self._last_error: Optional[str] = None
        self._last_axes: Dict[str, float] = {}
        self._last_io: Dict[str, Any] = {}
        self._last_feedback: Dict[str, Any] = {}
        self._last_broadcast_sig: Optional[Tuple[Any, ...]] = None
        self._last_broadcast_at: float = 0.0

    def update_config(self, config: PlcMappingConfig) -> None:
        with self._state_lock:
            self._config = config.model_copy(deep=True)
            self._last_broadcast_sig = None

    def connect(self) -> None:
        ensure_loopback_or_authorized(self.host, self.allow_live_hardware)
        with self._io_lock:
            if self._client is None:
                self._client = ModbusTcpClient(
                    self.host,
                    self.port,
                    unit_id=self._config.unit_id,
                    timeout_s=self._timeout_s,
                )
            self._client.connect()

    def disconnect(self) -> None:
        with self._io_lock:
            if self._client is not None:
                self._client.close()
                self._client = None

    def sync_once(self) -> Dict[str, Any]:
        t0 = time.perf_counter()
        with self._state_lock:
            cfg = self._config

        plc_to_sim_rules = [r for r in cfg.rules if r.enabled and r.kind != "sim_feedback"]
        sim_to_plc_rules = [r for r in cfg.rules if r.enabled and r.kind == "sim_feedback"]

        with self._io_lock:
            if self._client is None or not self._client.connected:
                raise ConnectionError("PlcLiveSyncEngine Modbus client is not connected")
            coils, regs = _read_rules_over_modbus(self._client, plc_to_sim_rules)

        decoded_axes, decoded_io, _fb_unused, _rule_vals = _decode_rules_snapshot(
            plc_to_sim_rules, coils, regs
        )
        frame, mesh_bytes, feedback = self._step_callback(decoded_axes, decoded_io)

        with self._io_lock:
            if self._client is None or not self._client.connected:
                raise ConnectionError("PlcLiveSyncEngine Modbus client is not connected")
            written_fb = _write_feedback_over_modbus(self._client, sim_to_plc_rules, feedback)

        step_ms = round((time.perf_counter() - t0) * 1000.0, 3)
        now = time.monotonic()
        sig = (
            tuple(sorted((k, round(float(v), 5)) for k, v in decoded_axes.items())),
            tuple(sorted((k, v) for k, v in decoded_io.items())),
            bool(frame.get("spindle_on")),
            bool(frame.get("has_fatal_crash")),
            frame.get("stock_mesh_version"),
            frame.get("probe_latch") is not None,
            len(frame.get("events", ())),
            tuple(sorted((k, v) for k, v in written_fb.items())),
        )
        should_broadcast = (
            self._last_broadcast_sig is None
            or mesh_bytes is not None
            or sig != self._last_broadcast_sig
            or (now - self._last_broadcast_at) >= 0.25
        )
        if should_broadcast:
            self._last_broadcast_sig = sig
            self._last_broadcast_at = now
            if self._on_frame_callback is not None:
                self._on_frame_callback(frame, mesh_bytes, mesh_bytes is not None)

        with self._state_lock:
            self._cycle_count += 1
            self._last_step_ms = step_ms
            self._last_error = None
            self._last_axes = dict(decoded_axes)
            self._last_io = dict(decoded_io)
            self._last_feedback = dict(written_fb)

        return {
            "axes": decoded_axes,
            "process_io": decoded_io,
            "feedback": written_fb,
            "step_ms": step_ms,
        }

    def start(self) -> None:
        if self._client is None or not self._client.connected:
            self.connect()
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_event.clear()
        thread = threading.Thread(
            target=self._run_loop,
            name=f"PlcLiveSync-{self._config.machine_id}-{self.host}:{self.port}",
            daemon=True,
        )
        self._thread = thread
        thread.start()

    def _run_loop(self) -> None:
        period = 1.0 / self.hz
        while not self._stop_event.is_set():
            t0 = time.perf_counter()
            try:
                self.sync_once()
            except (ConnectionError, OSError, RuntimeError, ValueError) as exc:
                with self._state_lock:
                    self._last_error = str(exc)
                break
            elapsed = time.perf_counter() - t0
            wait_s = max(0.0, period - elapsed)
            if self._stop_event.wait(wait_s):
                break

    def stop(self) -> None:
        self._stop_event.set()
        thread = self._thread
        self._thread = None
        if thread is not None:
            thread.join(timeout=2.0)
        self.disconnect()

    def get_status(self) -> Dict[str, Any]:
        with self._state_lock:
            running = bool(
                self._thread is not None
                and self._thread.is_alive()
                and not self._stop_event.is_set()
            )
            return {
                "running": running,
                "machine_id": self._config.machine_id,
                "host": self.host,
                "port": self.port,
                "hz": float(self.hz),
                "allow_live_hardware": self.allow_live_hardware,
                "cycle_count": int(self._cycle_count),
                "last_step_ms": float(self._last_step_ms),
                "last_error": self._last_error,
                "last_axes": dict(self._last_axes),
                "last_io": dict(self._last_io),
                "last_feedback": dict(self._last_feedback),
            }
