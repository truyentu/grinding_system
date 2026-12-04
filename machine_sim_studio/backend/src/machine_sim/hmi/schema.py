"""Bilingual Shop-Floor `OperatorHmiProfile` Schema, Non-Overlapping Modbus/IEEE Validator & Store (M18.1).

Stored centrally under `backend/src/machine_sim/hmi/` (with optional persisted runtime overrides in
`machine_sim_studio/hmi_profiles/`) so `machines/*/machine.json` remain 100% untouched.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import re
import threading
from typing import Any, Callable, Dict, List, Literal, Optional, Tuple, Union

from pydantic import BaseModel, ConfigDict, Field, field_validator, model_validator

from machine_sim.core.manifest_schema import MachineCategory, MachineManifest
from machine_sim.hmi.pin_auth import (
    DEFAULT_ENGINEER_PIN,
    hash_engineer_pin,
    is_valid_pin_sha256,
)

HmiLanguage = Literal["vi", "en"]
HmiFieldType = Literal["number", "select", "boolean"]
HmiModbusRegisterType = Literal["IEEE_FLOAT32", "INT32", "COIL"]
HmiScalarValue = Union[bool, int, float, str]

_SAFE_KEY_RE = re.compile(r"^[A-Za-z0-9_.-]+$")

# Reserved system Modbus ranges (`SMC604/606-BAS` Protocol v1 + `SMC606-IEC` SoftPLC Bridge)
# User OperatorHmiProfile parameters must NOT overlap these system ranges!
RESERVED_HOLDING_RANGES: Tuple[Tuple[int, int, str], ...] = (
    (0, 60, "SMC604/606-BAS Protocol v1 (REG0..1, IEEE20..36, IEEE50..56) / SMC606-IEC DWS[0]"),
    (200, 220, "SMC604/606-BAS Protocol v1 Handshake & Status (REG200..210)"),
    (30000, 30060, "SMC606-IEC Bridge Commanded/Latch DR[0..15] & ENC5 (30000..30060)"),
)
RESERVED_COIL_RANGES: Tuple[Tuple[int, int, str], ...] = (
    (0, 31, "SMC604/606-BAS BIT0 CheckDone & SMC606-IEC Virtual I/O Coils M0..M15 (0..31)"),
)

DEFAULT_HMI_PROFILES_DIR = Path(__file__).resolve().parents[4] / "hmi_profiles"


def modbus_word_span_for_type(reg_type: HmiModbusRegisterType) -> int:
    """Return 16-bit register span for holding types, or 1 bit for COIL."""
    if reg_type in ("IEEE_FLOAT32", "INT32"):
        return 2
    return 1


class LocalizedLabel(BaseModel):
    """Bilingual Vietnamese / English label (`{ label_vi, label_en }`)."""

    model_config = ConfigDict(extra="forbid")

    label_vi: str = Field(min_length=1)
    label_en: str = Field(min_length=1)

    @field_validator("label_vi", "label_en")
    @classmethod
    def _strip_and_check_nonempty(cls, v: str) -> str:
        cleaned = str(v).strip()
        if not cleaned:
            raise ValueError("Localized label_vi and label_en must not be blank")
        return cleaned

    def resolve(self, lang: HmiLanguage = "vi") -> str:
        return self.label_en if lang == "en" else self.label_vi


class HmiModbusRegisterBinding(BaseModel):
    """Non-overlapping Modbus TCP / RTU binding for Weintek / MCGS & SMC604/606."""

    model_config = ConfigDict(extra="forbid")

    register_type: HmiModbusRegisterType
    address: int = Field(ge=0, le=65535)
    description: str = ""

    @model_validator(mode="after")
    def _check_bounds_and_reserved(self) -> "HmiModbusRegisterBinding":
        width = modbus_word_span_for_type(self.register_type)
        end_addr = self.address + width - 1
        if self.register_type != "COIL" and end_addr > 65535:
            raise ValueError(
                f"2-word Modbus register '{self.register_type}' at address {self.address} "
                "exceeds 16-bit holding register limit (max 65534)."
            )
        if self.register_type == "COIL":
            for lo, hi, reason in RESERVED_COIL_RANGES:
                if lo <= self.address <= hi:
                    raise ValueError(
                        f"COIL address {self.address} overlaps reserved range [{lo}..{hi}] ({reason})."
                    )
        else:
            for lo, hi, reason in RESERVED_HOLDING_RANGES:
                if not (end_addr < lo or self.address > hi):
                    raise ValueError(
                        f"Holding register {self.register_type} [{self.address}..{end_addr}] "
                        f"overlaps reserved range [{lo}..{hi}] ({reason})."
                    )
        return self


class HmiSelectOption(BaseModel):
    """Single choice inside a `'select'` parameter field."""

    model_config = ConfigDict(extra="forbid")

    value: str = Field(min_length=1)
    label: LocalizedLabel


class HmiParameterField(BaseModel):
    """Single shop-floor technology / calibration parameter field."""

    model_config = ConfigDict(extra="forbid")

    field_id: str = Field(min_length=1)
    label: LocalizedLabel
    field_type: HmiFieldType
    default_value: HmiScalarValue
    min_value: Optional[float] = None
    max_value: Optional[float] = None
    step: Optional[float] = None
    unit: str = ""
    options: List[HmiSelectOption] = Field(default_factory=list)
    requires_pin: bool = False
    visible: bool = True
    modbus_register: Optional[HmiModbusRegisterBinding] = None
    cam_param_key: Optional[str] = None

    @field_validator("field_id")
    @classmethod
    def _validate_field_id(cls, v: str) -> str:
        cleaned = v.strip()
        if not cleaned or not _SAFE_KEY_RE.fullmatch(cleaned):
            raise ValueError(f"Invalid field_id '{v}'")
        return cleaned

    @model_validator(mode="after")
    def _validate_field_domain(self) -> "HmiParameterField":
        if self.field_type == "number":
            if isinstance(self.default_value, bool) or not isinstance(
                self.default_value, (int, float)
            ):
                raise ValueError(
                    f"Numeric field '{self.field_id}' requires numeric default_value, got {self.default_value!r}"
                )
            dval = float(self.default_value)
            if not math.isfinite(dval):
                raise ValueError(f"Numeric field '{self.field_id}' default_value must be finite")
            if self.min_value is None or self.max_value is None:
                raise ValueError(
                    f"Numeric field '{self.field_id}' must specify both min_value and max_value"
                )
            if not (math.isfinite(self.min_value) and math.isfinite(self.max_value)):
                raise ValueError(f"Numeric field '{self.field_id}' min/max must be finite")
            if self.min_value > self.max_value:
                raise ValueError(
                    f"Numeric field '{self.field_id}' has min_value ({self.min_value}) > max_value ({self.max_value})"
                )
            if dval < self.min_value - 1e-9 or dval > self.max_value + 1e-9:
                raise ValueError(
                    f"Numeric field '{self.field_id}' default_value ({dval}) outside [{self.min_value}, {self.max_value}]"
                )
            if self.step is not None and (not math.isfinite(self.step) or self.step <= 0.0):
                raise ValueError(f"Numeric field '{self.field_id}' step must be > 0")
            if self.modbus_register is not None and self.modbus_register.register_type == "COIL":
                raise ValueError(
                    f"Numeric field '{self.field_id}' cannot bind to 1-bit COIL register"
                )

        elif self.field_type == "select":
            if not self.options:
                raise ValueError(f"Select field '{self.field_id}' must declare >= 1 options")
            opt_vals = [o.value for o in self.options]
            if len(set(opt_vals)) != len(opt_vals):
                raise ValueError(f"Select field '{self.field_id}' has duplicate option values")
            if not isinstance(self.default_value, str) or self.default_value not in opt_vals:
                raise ValueError(
                    f"Select field '{self.field_id}' default_value {self.default_value!r} not in {opt_vals}"
                )
            if self.modbus_register is not None and self.modbus_register.register_type == "COIL":
                raise ValueError(
                    f"Select field '{self.field_id}' cannot bind to 1-bit COIL register"
                )

        elif self.field_type == "boolean":
            if not isinstance(self.default_value, bool):
                raise ValueError(
                    f"Boolean field '{self.field_id}' requires bool default_value, got {self.default_value!r}"
                )

        return self


class HmiParameterGroup(BaseModel):
    """Logical group of operator / technician parameters."""

    model_config = ConfigDict(extra="forbid")

    group_id: str = Field(min_length=1)
    label: LocalizedLabel
    tab_target: Literal["recipe", "calibration"] = "recipe"
    fields: List[HmiParameterField] = Field(min_length=1)


class HmiQuickPreset(BaseModel):
    """Large touch button preset in Tab 1 (`Vận Hành / Recipe`), e.g. `Ø4..20 mm`."""

    model_config = ConfigDict(extra="forbid")

    preset_id: str = Field(min_length=1)
    label: LocalizedLabel
    badge: str = ""
    visible: bool = True
    tool_recipe_id: Optional[str] = None
    parameter_overrides: Dict[str, HmiScalarValue] = Field(default_factory=dict)


class HmiTouchJogConfig(BaseModel):
    """Touch-pad manual jog increments and slow/fast speed limits."""

    model_config = ConfigDict(extra="forbid")

    jog_steps_mm: List[float] = Field(
        default_factory=lambda: [0.001, 0.01, 0.1, 1.0], min_length=1
    )
    jog_steps_deg: List[float] = Field(
        default_factory=lambda: [0.01, 0.1, 1.0, 5.0], min_length=1
    )
    slow_feed_mm_min: float = Field(default=120.0, gt=0.0, le=10000.0)
    fast_feed_mm_min: float = Field(default=1500.0, gt=0.0, le=30000.0)
    rotary_slow_deg_min: float = Field(default=180.0, gt=0.0, le=7200.0)
    rotary_fast_deg_min: float = Field(default=1080.0, gt=0.0, le=18000.0)

    @model_validator(mode="after")
    def _validate_jog_config(self) -> "HmiTouchJogConfig":
        for name, seq in (("jog_steps_mm", self.jog_steps_mm), ("jog_steps_deg", self.jog_steps_deg)):
            for v in seq:
                if not math.isfinite(v) or v <= 0.0:
                    raise ValueError(f"{name} values must be finite and > 0, got {v}")
        if self.slow_feed_mm_min > self.fast_feed_mm_min:
            raise ValueError("slow_feed_mm_min cannot exceed fast_feed_mm_min")
        if self.rotary_slow_deg_min > self.rotary_fast_deg_min:
            raise ValueError("rotary_slow_deg_min cannot exceed rotary_fast_deg_min")
        return self


class OperatorHmiProfile(BaseModel):
    """Complete bilingual, PIN-gated, Modbus-mapped Shop-Floor Touch HMI Profile for one machine."""

    model_config = ConfigDict(extra="forbid")

    schema_version: Literal["operator_hmi.v1"] = "operator_hmi.v1"
    machine_id: str = Field(min_length=1)
    machine_category: MachineCategory
    controller_dialect: Literal["SMC604-BAS", "SMC606-BAS", "SMC606-IEC"] = "SMC604-BAS"
    default_language: HmiLanguage = "vi"
    lite_2d_default: bool = False
    title: LocalizedLabel
    subtitle: LocalizedLabel
    engineer_pin_sha256: str = Field(
        default_factory=lambda: hash_engineer_pin(DEFAULT_ENGINEER_PIN)
    )
    default_air_cut_z_offset_mm: float = Field(default=15.0, ge=15.0, le=120.0)
    default_air_cut_x_retract_mm: float = Field(default=20.0, ge=0.0, le=150.0)
    quick_presets: List[HmiQuickPreset] = Field(default_factory=list)
    parameter_groups: List[HmiParameterGroup] = Field(min_length=1)
    jog_config: HmiTouchJogConfig = Field(default_factory=HmiTouchJogConfig)

    @field_validator("engineer_pin_sha256")
    @classmethod
    def _check_pin_hash(cls, v: str) -> str:
        norm = v.strip().lower()
        if not is_valid_pin_sha256(norm):
            raise ValueError("engineer_pin_sha256 must be a valid 64-character lowercase SHA-256 hex string")
        return norm

    @model_validator(mode="after")
    def _validate_uniqueness_modbus_and_presets(self) -> "OperatorHmiProfile":
        seen_group_ids: set[str] = set()
        fields_by_id: Dict[str, HmiParameterField] = {}
        holding_intervals: List[Tuple[int, int, str]] = []
        coil_addresses: Dict[int, str] = {}

        for grp in self.parameter_groups:
            if grp.group_id in seen_group_ids:
                raise ValueError(f"Duplicate group_id '{grp.group_id}' in OperatorHmiProfile")
            seen_group_ids.add(grp.group_id)

            for fld in grp.fields:
                if fld.field_id in fields_by_id:
                    raise ValueError(f"Duplicate field_id '{fld.field_id}' in OperatorHmiProfile")
                fields_by_id[fld.field_id] = fld

                mb = fld.modbus_register
                if mb is not None:
                    if mb.register_type == "COIL":
                        if mb.address in coil_addresses:
                            other = coil_addresses[mb.address]
                            raise ValueError(
                                f"Duplicate COIL Modbus address {mb.address} between "
                                f"'{other}' and '{fld.field_id}'"
                            )
                        coil_addresses[mb.address] = fld.field_id
                    else:
                        span = modbus_word_span_for_type(mb.register_type)
                        lo = mb.address
                        hi = mb.address + span - 1
                        for prev_lo, prev_hi, prev_fid in holding_intervals:
                            if not (hi < prev_lo or lo > prev_hi):
                                raise ValueError(
                                    f"Overlapping/duplicate Modbus holding register range: "
                                    f"'{fld.field_id}' [{lo}..{hi}] overlaps '{prev_fid}' [{prev_lo}..{prev_hi}]"
                                )
                        holding_intervals.append((lo, hi, fld.field_id))

        seen_preset_ids: set[str] = set()
        for preset in self.quick_presets:
            if preset.preset_id in seen_preset_ids:
                raise ValueError(f"Duplicate preset_id '{preset.preset_id}' in OperatorHmiProfile")
            seen_preset_ids.add(preset.preset_id)

            for fid, val in preset.parameter_overrides.items():
                if fid not in fields_by_id:
                    raise ValueError(
                        f"Quick preset '{preset.preset_id}' references unknown field_id '{fid}'"
                    )
                target = fields_by_id[fid]
                if target.field_type == "number":
                    if isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(float(val)):
                        raise ValueError(
                            f"Preset '{preset.preset_id}' override for '{fid}' must be finite number"
                        )
                    fval = float(val)
                    assert target.min_value is not None and target.max_value is not None
                    if fval < target.min_value - 1e-9 or fval > target.max_value + 1e-9:
                        raise ValueError(
                            f"Preset '{preset.preset_id}' override {fid}={fval} outside [{target.min_value}, {target.max_value}]"
                        )
                elif target.field_type == "select":
                    allowed = {o.value for o in target.options}
                    if not isinstance(val, str) or val not in allowed:
                        raise ValueError(
                            f"Preset '{preset.preset_id}' override {fid}={val!r} not in {sorted(allowed)}"
                        )
                elif target.field_type == "boolean":
                    if not isinstance(val, bool):
                        raise ValueError(
                            f"Preset '{preset.preset_id}' override {fid}={val!r} must be bool"
                        )
        return self


class OperatorHmiStore:
    """Thread-safe runtime & optional disk store for per-machine `OperatorHmiProfile`s."""

    def __init__(
        self,
        *,
        default_builder: Callable[[MachineManifest], OperatorHmiProfile],
        profiles_dir: Optional[Path] = None,
    ) -> None:
        self._default_builder = default_builder
        self._profiles_dir = (profiles_dir or DEFAULT_HMI_PROFILES_DIR).resolve()
        self._lock = threading.Lock()
        self._memory: Dict[str, OperatorHmiProfile] = {}

    def _disk_path(self, machine_id: str) -> Path:
        return self._profiles_dir / f"{machine_id}.operator_hmi.json"

    def get_profile(self, manifest: MachineManifest) -> OperatorHmiProfile:
        mid = manifest.machine_id
        with self._lock:
            cached = self._memory.get(mid)
            if cached is not None:
                return cached.model_copy(deep=True)
            disk_file = self._disk_path(mid)
            if disk_file.is_file():
                loaded = OperatorHmiProfile.model_validate_json(
                    disk_file.read_text(encoding="utf-8")
                )
                self._memory[mid] = loaded
                return loaded.model_copy(deep=True)
            built = self._default_builder(manifest)
            self._memory[mid] = built
            return built.model_copy(deep=True)

    def set_profile(
        self,
        manifest: MachineManifest,
        profile: OperatorHmiProfile,
        *,
        persist: bool = False,
    ) -> OperatorHmiProfile:
        if profile.machine_id != manifest.machine_id:
            raise ValueError(
                f"Profile machine_id '{profile.machine_id}' does not match '{manifest.machine_id}'"
            )
        validated = OperatorHmiProfile.model_validate(profile.model_dump(mode="python"))
        with self._lock:
            self._memory[manifest.machine_id] = validated
            if persist:
                self._profiles_dir.mkdir(parents=True, exist_ok=True)
                self._disk_path(manifest.machine_id).write_text(
                    json.dumps(validated.model_dump(mode="json"), indent=2, ensure_ascii=False) + "\n",
                    encoding="utf-8",
                )
        return validated.model_copy(deep=True)

    def reset_profile(
        self,
        manifest: MachineManifest,
        *,
        persist: bool = False,
    ) -> OperatorHmiProfile:
        built = self._default_builder(manifest)
        with self._lock:
            self._memory[manifest.machine_id] = built
            if persist:
                disk_file = self._disk_path(manifest.machine_id)
                if disk_file.is_file():
                    disk_file.unlink()
        return built.model_copy(deep=True)
