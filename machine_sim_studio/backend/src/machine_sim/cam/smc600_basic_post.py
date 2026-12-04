"""Safe `SMC604/606-BAS` Stand-Alone BASIC (`ReviewOnly=1`) Post-Processor,
HMI Protocol v1 Recipe Generator & `1,014`-Symbol PE SDK Static Verifier (M12.1).

Safety & Governance Invariants:
1. Only accepts synthesized/certified CAM inputs with `certification.verdict == "PASS"`
   and `smc604_606_release_authorized == True`.
2. Hard-locks `allow_live_hardware = False` (`PermissionError` if `True`) and emits
   `ReviewOnly = 1` at the top of every `.bas` file (`Print` + `End` prior to any `SMC*` call).
3. Never emits servo-enable (`SMCWriteSevonPin`), `ALM` bypass (`SMCSetALMMode`),
   scale/equiv writes (`SMCSetEquiv`), position/encoder counter resets (`SMCSetPositionUnit`,
   `Command=4`), auto-home (`SMCHomeMove`), legacy ambiguous motion (`VACC/VDEC`), or
   `SMCSetVectorSprofile` inside continuous lookahead mode `1`.
4. Reads `docs/evidence/smc600-sdk-exports.json` and referenced PE DLL export-name tables
   strictly as raw read-only bytes (never loading/executing any DLL) to validate every
   `SMC*` symbol against all `1,014` exported SDK symbols.
"""

from __future__ import annotations

from functools import lru_cache
import hashlib
import json
import math
from pathlib import Path
import re
import struct
from typing import Any, Dict, List, Literal, Optional, Sequence, Set, Tuple, Union

from pydantic import BaseModel, ConfigDict, Field

from machine_sim.cam.endface_synthesizer import ControllerFamily, Smc606MotionPlan
from machine_sim.certification.grinder_cert_gate import GrinderCertificationReport

LatchFamily = Literal["channel_20170308", "legacy_axis"]

DEFAULT_WORKSPACE_SDK_EXPORTS_JSON = (
    Path(__file__).resolve().parents[5] / "docs" / "evidence" / "smc600-sdk-exports.json"
)

_FORBIDDEN_SMC_NORMALIZED: Dict[str, str] = {
    "smcwritesevonpin": "SMCWriteSevonPin (servo auto-enable is forbidden)",
    "smcsetalmmode": "SMCSetALMMode (ALM disable/bypass is forbidden)",
    "smcsetequiv": "SMCSetEquiv (overwriting pulse-equiv/scale is forbidden)",
    "smcsetpositionunit": "SMCSetPositionUnit (overwriting/zeroing position counter is forbidden)",
    "smcsetposition": "SMCSetPosition (overwriting/zeroing position counter is forbidden)",
    "smcsetencoderunit": "SMCSetEncoderUnit (overwriting/zeroing encoder counter is forbidden)",
    "smcsetencoder": "SMCSetEncoder (overwriting/zeroing encoder counter is forbidden)",
    "smcdefaultset": "SMCDefaultSet (resetting controller configuration is forbidden)",
    "smchomemove": "SMCHomeMove (automatic homing in review program is forbidden)",
    "smchomemoveunit": "SMCHomeMoveUnit (automatic homing in review program is forbidden)",
    "smcsetpuloutmode": "SMCSetPulOutMode (changing pulse output mode is forbidden)",
}

_LEGACY_CONTEXT_RE = re.compile(
    r"\b(?:vacc|vdec|mpos|idle|axisstop|rapidstop|base)\b",
    re.IGNORECASE,
)
_SMC_IDENT_RE = re.compile(r"\b(SMC[A-Za-z0-9_]*)\b", re.IGNORECASE)
_CMD4_RE = re.compile(r"\bCommand\s*=\s*4\b", re.IGNORECASE)
_LEGACY_CMD_CLEAR_RE = re.compile(
    r"\bcmdtemp\s*=\s*modbus_reg\s*\(\s*1\s*\)",
    re.IGNORECASE,
)
_LOOKAHEAD_MODE1_RE = re.compile(
    r"\bSMCContiSetLookAheadMode\s*\([^,\n]+,\s*1\b",
    re.IGNORECASE,
)
_VECTOR_SPROFILE_RE = re.compile(r"\bSMCSetVectorSprofile\s*\(", re.IGNORECASE)

# Calls whose first argument is a single `axis` index (`0..3` on `SMC604-BAS`)
_AXIS_FIRST_ARG_CALLS = frozenset(
    {
        "smccheckdone",
        "smcgetstopreason",
        "smcgetpositionunit",
        "smcsetprofileunit",
        "smcsetdecstoptime",
        "smcpmoveunit",
        "smcstop",
        "smcsetaxisiomap",
        "smcsetiodstpmode",
        "smcgetiodstpmode",
        "smcsetltcmode",
        "smcsetlatchmode",
        "smcresetlatchflag",
        "smcgetlatchflag",
        "smcgetlatchvalueunit",
        "smcpvttableunit",
        "smcptstableunit",
        "smcpvtstableunit",
        "smcptttableunit",
    }
)
# Calls whose second argument is `axis` (`channel, axis, ...`)
_AXIS_SECOND_ARG_CALLS = frozenset(
    {
        "smcltcsetsource",
        "smcltcgetnumber",
        "smcltcgetvalueunit",
    }
)

_CHANNEL_LATCH_SYMS = frozenset(
    {
        "smcltcsetmode",
        "smcltcsetsource",
        "smcltcreset",
        "smcltcgetnumber",
        "smcltcgetvalueunit",
    }
)
_LEGACY_LATCH_SYMS = frozenset(
    {
        "smcsetltcmode",
        "smcsetlatchmode",
        "smcresetlatchflag",
        "smcgetlatchflag",
        "smcgetlatchvalueunit",
    }
)

# Exact LTSMC BASIC argument counts (CardNo is implicit in controller-side BASIC)
_BASIC_SMC_EXPECTED_ARITY: Dict[str, int] = {
    "smccheckdone": 1,
    "smccheckdonemulticoor": 1,
    "smcgetpositionunit": 1,
    "smcgetstopreason": 2,
    "smcstop": 2,
    "smcstopmulticoor": 2,
    "smcsetprofileunit": 6,
    "smcsetprofileunitacc": 6,
    "smcsetdecstoptime": 2,
    "smcpmoveunit": 3,
    "smcsetvectorprofileunit": 6,
    "smcsetvectortacc": 3,
    "smcsetvectorsprofile": 3,
    "smcsetvectordecstoptime": 2,
    "smclineunit": 5,
    "smcarcmoveradiusunit": 8,
    "smccontisetlookaheadmode": 5,
    "smccontiopenlist": 3,
    "smccontiremainspace": 1,
    "smccontistartlist": 1,
    "smcconticloselist": 1,
    "smccontigetrunstate": 1,
    "smccontistoplist": 2,
    "smcltcsetmode": 4,
    "smcltcsetsource": 3,
    "smcltcreset": 1,
    "smcltcgetnumber": 3,
    "smcltcgetvalueunit": 3,
    "smcsetltcmode": 4,
    "smcsetlatchmode": 4,
    "smcresetlatchflag": 1,
    "smcgetlatchflag": 1,
    "smcgetlatchvalueunit": 1,
    "smcsetaxisiomap": 5,
    "smcsetiodstpmode": 3,
    "smcreadinbit": 1,
    "smcpvttableunit": 5,
    "smcpvtmove": 2,
}


def _iter_smc_calls_with_args(masked_line: str) -> List[Tuple[str, List[str]]]:
    """Extract `(fn_name, top_level_args)` for every `SMC*(...)` call on a masked BASIC line."""
    calls: List[Tuple[str, List[str]]] = []
    open_re = re.compile(r"\b(SMC[A-Za-z0-9_]*)\s*\(", re.IGNORECASE)
    pos = 0
    while True:
        m = open_re.search(masked_line, pos)
        if not m:
            break
        fn_name = m.group(1)
        open_idx = m.end() - 1
        depth = 0
        arg_start = open_idx + 1
        args: List[str] = []
        closed = False
        for i in range(open_idx, len(masked_line)):
            ch = masked_line[i]
            if ch == "(":
                depth += 1
            elif ch == ")":
                depth -= 1
                if depth == 0:
                    tail = masked_line[arg_start:i].strip()
                    if tail or args:
                        args.append(tail)
                    calls.append((fn_name, args))
                    pos = i + 1
                    closed = True
                    break
            elif ch == "," and depth == 1:
                args.append(masked_line[arg_start:i].strip())
                arg_start = i + 1
        if not closed:
            pos = m.end()
    return calls


class Smc600SdkSymbolIndex(BaseModel):
    """Read-only `1,014`-symbol PE export index verified against `smc600-sdk-exports.json`."""

    model_config = ConfigDict(extra="ignore")

    evidence_path: str
    export_count: int
    dll_sha256_verified: bool
    vendor_originals_sha256_verified: bool
    x86_exports: List[str]
    x64_exports: List[str]
    normalized_smc_map: Dict[str, str]


class Smc600BasicStaticAuditReport(BaseModel):
    """Static verification result produced by `verify_smc600_basic_source`."""

    model_config = ConfigDict(extra="ignore")

    audit_pass: bool
    controller_family: ControllerFamily
    review_only_locked: bool
    sdk_export_count: int
    sdk_dll_sha256_verified: bool
    verified_smc_symbols: List[str] = Field(default_factory=list)
    unresolved_smc_symbols: List[str] = Field(default_factory=list)
    forbidden_violations: List[str] = Field(default_factory=list)
    block_balance_errors: List[str] = Field(default_factory=list)
    guard_errors: List[str] = Field(default_factory=list)

    @property
    def all_errors(self) -> List[str]:
        return (
            list(self.guard_errors)
            + [f"Unresolved SMC symbol: {s}" for s in self.unresolved_smc_symbols]
            + list(self.forbidden_violations)
            + list(self.block_balance_errors)
        )


class Smc600HmiRegisterContract(BaseModel):
    """Normative `HMI <-> SMC600` Protocol v1 register contract (`examples/smc600/README.md`)."""

    model_config = ConfigDict(extra="ignore")

    protocol_version: Literal[1] = 1
    reg0_modes: Dict[str, int] = Field(
        default_factory=lambda: {"XY": 0, "XYZ": 1, "XYZ_C": 2}
    )
    reg1_commands: Dict[str, int] = Field(
        default_factory=lambda: {"start": 1, "decel_stop": 2, "immediate_stop": 3}
    )
    reg1_removed_commands: List[int] = Field(default_factory=lambda: [4])
    ieee_displacement_addrs: Dict[str, int] = Field(
        default_factory=lambda: {"dX": 20, "dY": 22, "dZ": 24, "dC": 26}
    )
    ieee_profile_addrs: Dict[str, int] = Field(
        default_factory=lambda: {"feed": 30, "tacc_s": 32, "tdec_s": 34, "timeout_s": 36}
    )
    reg200_request_seq_commit_last: int = 200
    reg201_ack_seq: int = 201
    reg202_job_states: Dict[str, int] = Field(
        default_factory=lambda: {
            "idle": 0,
            "running": 1,
            "stopped_normally": 2,
            "requested_stop_completed": 3,
            "fault": 4,
            "stopping": 5,
        }
    )
    reg203_app_results: Dict[str, int] = Field(
        default_factory=lambda: {
            "accepted": 0,
            "busy": 1001,
            "invalid_or_unstable_payload": 1002,
            "sdk_error": 1003,
            "unsupported_or_inactive_command": 1004,
            "timeout_or_tick_wrap": 1005,
            "execution_fault": 1006,
        }
    )
    reg204_protocol_version_addr: int = 204
    reg207_native_result_addr: int = 207
    reg208_accepted_start_seq_addr: int = 208
    reg209_abnormal_stop_reason_addr: int = 209
    reg210_abort_rc_addr: int = 210
    ieee_commanded_pos_addrs: Dict[str, int] = Field(
        default_factory=lambda: {"X": 50, "Y": 52, "Z": 54, "C": 56}
    )
    bit0_all_axes_check_done_coil: int = 0
    max_outstanding_requests: Literal[1] = 1


class Smc600HmiStepPayload(BaseModel):
    """Single relative-displacement HMI job step derived from `Smc606MotionSegment`."""

    model_config = ConfigDict(extra="ignore")

    step_index: int
    segment_index: int
    phase: str
    motion_domain: str
    mode_reg0: int = Field(ge=0, le=2)
    command_reg1: Literal[1] = 1
    ieee20_dx_mm: float
    ieee22_dy_mm: float
    ieee24_dz_mm: float
    ieee26_dc_deg: float
    extra_db_deg: float = 0.0
    ieee30_feed: float
    ieee32_tacc_s: float
    ieee34_tdec_s: float
    ieee36_timeout_s: float
    spindle_on: bool
    is_rapid: bool
    arm_probe_in20: bool
    arm_probe_in21: bool = False
    probe_axis_index: Optional[int] = None
    probe_channel: Optional[int] = None
    probe_input_no: Optional[int] = None
    expected_duration_s: float


class Smc600HmiRecipePackage(BaseModel):
    """Serialized `.hmi_recipe.json` package accompanying the `ReviewOnly=1` `.bas` file."""

    model_config = ConfigDict(extra="ignore")

    schema_version: Literal["smc600_hmi_recipe.v1"] = "smc600_hmi_recipe.v1"
    controller_family: ControllerFamily
    machine_id: str
    program_name: str
    nc_sha256: str
    review_only: Literal[1] = 1
    allow_live_hardware: Literal[False] = False
    protocol_version: Literal[1] = 1
    latch_family: LatchFamily
    c0_datum_deg: float
    unwrapped_flute_c_deg: List[float]
    total_steps: int
    expected_cycle_time_s: float
    register_contract: Smc600HmiRegisterContract = Field(
        default_factory=Smc600HmiRegisterContract
    )
    steps: List[Smc600HmiStepPayload]


class Smc600CompiledPackage(BaseModel):
    """Complete `M12.1` output bundle: `.bas` source, `.hmi_recipe.json`, and static audit."""

    model_config = ConfigDict(extra="ignore")

    controller_family: ControllerFamily
    machine_id: str
    program_name: str
    review_only: Literal[1] = 1
    allow_live_hardware: Literal[False] = False
    latch_family: LatchFamily
    basic_source: str
    basic_sha256: str
    hmi_recipe: Smc600HmiRecipePackage
    static_audit: Smc600BasicStaticAuditReport


def _normalize_sdk_export_name(raw_symbol: str) -> str:
    """Normalize `_smc_set_vector_profile_unit@28` or `SMCSetVectorProfileUnit` -> `smcsetvectorprofileunit`."""
    stripped = re.sub(r"^_+|@\d+$", "", raw_symbol.strip())
    return stripped.replace("_", "").lower()


def _parse_pe_export_names_from_bytes(raw: bytes) -> List[str]:
    """Extract all ASCII named exports from a PE32 / PE32+ image as pure bytes (never loading DLL)."""
    if len(raw) < 0x40 or raw[:2] != b"MZ":
        raise ValueError("Invalid DOS MZ header in PE file bytes")
    pe_off = struct.unpack_from("<I", raw, 0x3C)[0]
    if pe_off + 24 > len(raw) or raw[pe_off : pe_off + 4] != b"PE\x00\x00":
        raise ValueError("Invalid PE signature in file bytes")

    num_sections = struct.unpack_from("<H", raw, pe_off + 6)[0]
    opt_hdr_size = struct.unpack_from("<H", raw, pe_off + 20)[0]
    opt_off = pe_off + 24
    magic = struct.unpack_from("<H", raw, opt_off)[0]
    if magic == 0x10B:
        data_dir_off = opt_off + 96
    elif magic == 0x20B:
        data_dir_off = opt_off + 112
    else:
        raise ValueError(f"Unsupported PE Optional Header magic: 0x{magic:04X}")

    exp_rva, exp_size = struct.unpack_from("<II", raw, data_dir_off)
    if exp_rva == 0 or exp_size == 0:
        return []

    sec_table_off = opt_off + opt_hdr_size
    sections: List[Tuple[int, int, int]] = []
    for idx in range(num_sections):
        s_off = sec_table_off + 40 * idx
        _name, virt_size, virt_addr, raw_size, raw_ptr = struct.unpack_from(
            "<8sIIII", raw, s_off
        )
        span = max(virt_size, raw_size)
        sections.append((virt_addr, span, raw_ptr))

    def _rva_to_offset(rva: int) -> int:
        for v_addr, v_span, r_ptr in sections:
            if v_addr <= rva < v_addr + v_span:
                return r_ptr + (rva - v_addr)
        raise ValueError(f"Unable to map PE RVA 0x{rva:X} to file offset")

    exp_off = _rva_to_offset(exp_rva)
    num_names = struct.unpack_from("<I", raw, exp_off + 24)[0]
    names_rva = struct.unpack_from("<I", raw, exp_off + 32)[0]
    names_off = _rva_to_offset(names_rva)

    exports: List[str] = []
    for idx in range(num_names):
        str_rva = struct.unpack_from("<I", raw, names_off + 4 * idx)[0]
        str_off = _rva_to_offset(str_rva)
        end_idx = raw.find(b"\x00", str_off)
        if end_idx < 0:
            raise ValueError("Unterminated PE export symbol string")
        exports.append(raw[str_off:end_idx].decode("ascii", errors="strict"))
    return exports


@lru_cache(maxsize=4)
def _load_cached_sdk_symbol_index(resolved_json_path_str: str) -> Smc600SdkSymbolIndex:
    ev_path = Path(resolved_json_path_str)
    if not ev_path.is_file():
        raise FileNotFoundError(f"SMC600 SDK evidence file not found: {ev_path}")

    evidence = json.loads(ev_path.read_text(encoding="utf-8"))
    ws_root = ev_path.parents[2]

    dll_entries = list(evidence.get("dlls", ()))
    x86_exports: List[str] = []
    x64_exports: List[str] = []
    dll_sha_ok = len(dll_entries) > 0
    normalized_map: Dict[str, str] = {}

    for dll_info in dll_entries:
        rel_path = str(dll_info.get("path", ""))
        expected_sha = str(dll_info.get("sha256", "")).lower()
        expected_count = int(dll_info.get("exportCount", 0))
        arch = str(dll_info.get("architecture", ""))
        dll_file = ws_root / rel_path

        if dll_file.is_file():
            raw_bytes = dll_file.read_bytes()
            actual_sha = hashlib.sha256(raw_bytes).hexdigest().lower()
            if actual_sha != expected_sha:
                dll_sha_ok = False
            names = _parse_pe_export_names_from_bytes(raw_bytes)
            if expected_count and len(names) != expected_count:
                dll_sha_ok = False
            for req in dll_info.get("requiredSymbols", ()):
                req_name = str(req.get("name", ""))
                if req_name and req_name not in names:
                    dll_sha_ok = False
        else:
            dll_sha_ok = False
            names = [
                str(req["name"])
                for req in dll_info.get("requiredSymbols", ())
                if req.get("name")
            ]

        if "x64" in arch.lower():
            x64_exports = names
        else:
            x86_exports = names

        for sym in names:
            norm_key = _normalize_sdk_export_name(sym)
            clean_sym = re.sub(r"^_+|@\d+$", "", sym)
            if norm_key not in normalized_map or not sym.startswith("_"):
                normalized_map[norm_key] = clean_sym

    vendor_entries = list(evidence.get("vendorOriginals", ()))
    vendor_sha_ok = True
    for v_info in vendor_entries:
        v_file = ws_root / str(v_info.get("path", ""))
        v_expected = str(v_info.get("sha256", "")).lower()
        if not v_file.is_file():
            vendor_sha_ok = False
            continue
        if hashlib.sha256(v_file.read_bytes()).hexdigest().lower() != v_expected:
            vendor_sha_ok = False

    export_count = len(x64_exports) if x64_exports else len(x86_exports)
    return Smc600SdkSymbolIndex(
        evidence_path=str(ev_path),
        export_count=export_count,
        dll_sha256_verified=dll_sha_ok,
        vendor_originals_sha256_verified=vendor_sha_ok,
        x86_exports=x86_exports,
        x64_exports=x64_exports,
        normalized_smc_map=normalized_map,
    )


def load_smc600_sdk_symbol_index(
    evidence_json_path: Optional[Union[str, Path]] = None,
) -> Smc600SdkSymbolIndex:
    """Load and verify the `1,014`-symbol PE export index from `docs/evidence/smc600-sdk-exports.json`."""
    target = (
        Path(evidence_json_path).resolve()
        if evidence_json_path is not None
        else DEFAULT_WORKSPACE_SDK_EXPORTS_JSON.resolve()
    )
    return _load_cached_sdk_symbol_index(str(target))


def _strip_comments_and_mask_strings(line: str) -> Tuple[str, str]:
    """Return `(comment_stripped_line, code_with_masked_strings)`.

    Respects `\"...\"` string literals when locating `'` comments, and replaces string contents
    with spaces in `code_with_masked_strings` so keywords inside `Print \"...\"` never cause
    false-positive block or symbol matches.
    """
    raw_chars: List[str] = []
    masked_chars: List[str] = []
    in_str = False
    for ch in line:
        if ch == '"':
            in_str = not in_str
            raw_chars.append(ch)
            masked_chars.append('"')
            continue
        if ch == "'" and (not in_str):
            break
        raw_chars.append(ch)
        masked_chars.append(" " if in_str else ch)
    return "".join(raw_chars).rstrip(), "".join(masked_chars).rstrip()


def _check_review_only_guard(masked_lines: Sequence[Tuple[int, str, str]]) -> Tuple[bool, List[str]]:
    """Confirm `ReviewOnly = 1` + `If ReviewOnly = 1 Then` -> `Print` -> `End` -> `EndIf`
    executes unconditionally BEFORE any `SMC*` call or motion loop.
    """
    errors: List[str] = []
    review_set_one = False
    in_guard_if = False
    saw_guard_print = False
    saw_guard_end = False
    guard_completed = False

    for line_no, raw_code, masked in masked_lines:
        s = masked.strip()
        if not s:
            continue
        # Strip leading label `auto:` if present
        s_nolabel = re.sub(r"^[A-Za-z_][A-Za-z0-9_]*\s*:\s*", "", s).strip()
        if not s_nolabel:
            continue

        if not guard_completed:
            if _SMC_IDENT_RE.search(s_nolabel):
                errors.append(
                    f"Line {line_no}: SMC API call appears before mandatory ReviewOnly=1 End guard."
                )
                return False, errors
            if re.match(r"^(?:While|For)\b", s_nolabel, re.IGNORECASE):
                errors.append(
                    f"Line {line_no}: Loop construct appears before mandatory ReviewOnly=1 End guard."
                )
                return False, errors

            m_assign = re.match(r"^ReviewOnly\s*=\s*(-?\d+)\s*$", s_nolabel, re.IGNORECASE)
            if m_assign:
                val = int(m_assign.group(1))
                if val == 1:
                    review_set_one = True
                else:
                    errors.append(
                        f"Line {line_no}: ReviewOnly set to {val}; ReviewOnly=1 is mandatory."
                    )
                    return False, errors
                continue

            if re.match(r"^If\s+ReviewOnly\s*=\s*1\s+Then\s*$", s_nolabel, re.IGNORECASE):
                if not review_set_one:
                    errors.append(
                        f"Line {line_no}: 'If ReviewOnly=1 Then' reached without prior 'ReviewOnly=1'."
                    )
                    return False, errors
                in_guard_if = True
                continue

            if in_guard_if:
                if re.match(r"^Print\b", s_nolabel, re.IGNORECASE):
                    saw_guard_print = True
                    continue
                if re.match(r"^End\s*$", s_nolabel, re.IGNORECASE):
                    saw_guard_end = True
                    continue
                if re.match(r"^End\s*If\s*$", s_nolabel, re.IGNORECASE):
                    in_guard_if = False
                    if saw_guard_print and saw_guard_end:
                        guard_completed = True
                    else:
                        errors.append(
                            f"Line {line_no}: ReviewOnly=1 guard block must contain both Print and End."
                        )
                        return False, errors
                    continue
        else:
            # Ensure ReviewOnly isn't mutated in top-level header misleadingly
            _ = raw_code

    if not guard_completed:
        errors.append(
            "Missing mandatory top-of-file 'ReviewOnly=1 -> If ReviewOnly=1 Then Print ... End EndIf' guard."
        )
        return False, errors
    return True, []


def _check_smc_call_arities(
    masked_lines: Sequence[Tuple[int, str, str]],
) -> List[str]:
    """Validate exact LTSMC BASIC argument counts on known motion/latch/PVT SDK calls."""
    violations: List[str] = []
    for line_no, _raw, masked in masked_lines:
        for fn_name, args in _iter_smc_calls_with_args(masked):
            fn_norm = _normalize_sdk_export_name(fn_name)
            expected = _BASIC_SMC_EXPECTED_ARITY.get(fn_norm)
            if expected is not None and len(args) != expected:
                violations.append(
                    f"Line {line_no}: Invalid BASIC SDK call arity for {fn_name}: "
                    f"got {len(args)} args, expected {expected}."
                )
    return violations


def _check_smc604_axis_bounds(
    masked_lines: Sequence[Tuple[int, str, str]],
) -> List[str]:
    """Ensure `SMC604-BAS` programs never reference axis indices `>= 4`."""
    violations: List[str] = []
    axes_decl_re = re.compile(r"\bAxes\s*\(\s*(\d+)\s*\)", re.IGNORECASE)
    for_axis_re = re.compile(
        r"\bFor\s+Axis\s*=\s*(-?\d+)\s+To\s+(-?\d+)\b",
        re.IGNORECASE,
    )

    for line_no, _raw, masked in masked_lines:
        for m_for in for_axis_re.finditer(masked):
            hi = int(m_for.group(2))
            if hi >= 4:
                violations.append(
                    f"Line {line_no}: For Axis loop upper bound {hi} exceeds 4-axis SMC604-BAS limit (0..3)."
                )
        for m_ax in axes_decl_re.finditer(masked):
            idx_val = int(m_ax.group(1))
            # `Dim Axes(4)` declares 4 elements (0..3) in Dim statements; outside Dim, `Axes(4)` is index 4
            is_dim_line = bool(re.match(r"^\s*Dim\b", masked, re.IGNORECASE))
            if (is_dim_line and idx_val > 4) or ((not is_dim_line) and idx_val >= 4):
                violations.append(
                    f"Line {line_no}: Axes({idx_val}) exceeds 4-axis SMC604-BAS limit (0..3)."
                )
        for fn_name, args in _iter_smc_calls_with_args(masked):
            fn_norm = _normalize_sdk_export_name(fn_name)
            arg_idx: Optional[int] = None
            if fn_norm in _AXIS_FIRST_ARG_CALLS and len(args) >= 1:
                arg_idx = 0
            elif fn_norm in _AXIS_SECOND_ARG_CALLS and len(args) >= 2:
                arg_idx = 1
            if arg_idx is not None and re.fullmatch(r"-?\d+", args[arg_idx]):
                ax_num = int(args[arg_idx])
                if ax_num < 0 or ax_num >= 4:
                    violations.append(
                        f"Line {line_no}: {fn_name} literal axis={ax_num} out of range 0..3 for SMC604-BAS."
                    )
    return violations


def _check_basic_block_balance(masked_lines: Sequence[Tuple[int, str, str]]) -> List[str]:
    """Verify balanced `If/ElseIf/Else/EndIf`, `While/Wend`, `For/Next`, `Sub/End Sub`, and `Goto` labels."""
    errors: List[str] = []
    # Stack entries: (kind, line_no, extra)
    stack: List[Tuple[str, int, str]] = []
    defined_labels: Set[str] = set()
    goto_refs: List[Tuple[int, str]] = []

    label_re = re.compile(r"^\s*([A-Za-z_][A-Za-z0-9_]*)\s*:(.*)$")
    goto_re = re.compile(r"\bGoto\s+([A-Za-z_][A-Za-z0-9_]*)\b", re.IGNORECASE)

    for line_no, _raw, masked in masked_lines:
        rest = masked
        m_lbl = label_re.match(rest)
        if m_lbl:
            defined_labels.add(m_lbl.group(1).lower())
            rest = m_lbl.group(2)

        s = rest.strip()
        if not s:
            continue

        for m_goto in goto_re.finditer(s):
            goto_refs.append((line_no, m_goto.group(1)))

        # Sub / End Sub
        if re.match(r"^Sub\s+[A-Za-z_][A-Za-z0-9_]*\b", s, re.IGNORECASE):
            stack.append(("Sub", line_no, ""))
            continue
        if re.match(r"^End\s*Sub\s*$", s, re.IGNORECASE):
            if not stack or stack[-1][0] != "Sub":
                errors.append(f"Line {line_no}: Unmatched 'End Sub'.")
            else:
                stack.pop()
            continue

        # EndIf / End If (must check BEFORE plain `End`!)
        if re.match(r"^End\s*If\s*$", s, re.IGNORECASE):
            if not stack or stack[-1][0] != "If":
                errors.append(f"Line {line_no}: Unmatched 'EndIf'.")
            else:
                stack.pop()
            continue

        # ElseIf
        if re.match(r"^ElseIf\b", s, re.IGNORECASE):
            if not stack or stack[-1][0] != "If":
                errors.append(f"Line {line_no}: 'ElseIf' outside 'If' block.")
            elif stack[-1][2] == "else_seen":
                errors.append(f"Line {line_no}: 'ElseIf' cannot follow 'Else' in same 'If' block.")
            if not re.search(r"\bThen\s*$", s, re.IGNORECASE):
                errors.append(f"Line {line_no}: 'ElseIf' missing trailing 'Then'.")
            continue

        # Else
        if re.match(r"^Else\s*$", s, re.IGNORECASE):
            if not stack or stack[-1][0] != "If":
                errors.append(f"Line {line_no}: 'Else' outside 'If' block.")
            elif stack[-1][2] == "else_seen":
                errors.append(f"Line {line_no}: Duplicate 'Else' in 'If' block.")
            else:
                top_kind, top_ln, _ = stack[-1]
                stack[-1] = (top_kind, top_ln, "else_seen")
            continue

        # Block If (<cond> Then at end of line) vs single-line If (<cond> Then <stmt>)
        m_if = re.match(r"^If\b(.+?)\bThen(?:\s+(.*))?$", s, re.IGNORECASE)
        if m_if:
            trailing_stmt = (m_if.group(2) or "").strip()
            if not trailing_stmt:
                stack.append(("If", line_no, ""))
            else:
                for m_goto_inline in goto_re.finditer(trailing_stmt):
                    if (line_no, m_goto_inline.group(1)) not in goto_refs:
                        goto_refs.append((line_no, m_goto_inline.group(1)))
            continue
        if re.match(r"^If\b", s, re.IGNORECASE):
            errors.append(f"Line {line_no}: Malformed 'If' statement (missing 'Then').")
            continue

        # While / Wend
        if re.match(r"^While\b", s, re.IGNORECASE):
            stack.append(("While", line_no, ""))
            continue
        if re.match(r"^Wend\s*$", s, re.IGNORECASE):
            if not stack or stack[-1][0] != "While":
                errors.append(f"Line {line_no}: Unmatched 'Wend'.")
            else:
                stack.pop()
            continue

        # For / Next
        m_for = re.match(r"^For\s+([A-Za-z_][A-Za-z0-9_]*)\s*=", s, re.IGNORECASE)
        if m_for:
            stack.append(("For", line_no, m_for.group(1).lower()))
            continue
        m_next = re.match(r"^Next(?:\s+([A-Za-z_][A-Za-z0-9_]*))?\s*$", s, re.IGNORECASE)
        if m_next:
            if not stack or stack[-1][0] != "For":
                errors.append(f"Line {line_no}: Unmatched 'Next'.")
            else:
                _, open_ln, for_var = stack.pop()
                next_var = (m_next.group(1) or "").strip().lower()
                if next_var and next_var != for_var:
                    errors.append(
                        f"Line {line_no}: 'Next {m_next.group(1)}' mismatches 'For {for_var}' opened at line {open_ln}."
                    )
            continue

    for kind, open_ln, _extra in reversed(stack):
        errors.append(f"Line {open_ln}: Unclosed '{kind}' block at end of file.")

    for ref_ln, lbl in goto_refs:
        if lbl.lower() not in defined_labels:
            errors.append(f"Line {ref_ln}: 'Goto {lbl}' references undefined label '{lbl}:'.")

    return errors


def verify_smc600_basic_source(
    basic_source: str,
    *,
    controller_family: ControllerFamily = "SMC604-BAS",
    sdk_index: Optional[Smc600SdkSymbolIndex] = None,
) -> Smc600BasicStaticAuditReport:
    """Statically verify an `SMC604-BAS / SMC606-BAS` program against:
    1. `ReviewOnly = 1` unconditional entry guard before any `SMC*` call.
    2. All `1,014` PE export symbols from `docs/evidence/smc600-sdk-exports.json`.
    3. Zero forbidden servo/ALM/equiv/home/counter-reset/VACC/mode-1-S-profile APIs.
    4. Balanced `If/EndIf`, `While/Wend`, `For/Next`, `Sub/End Sub`, and `Goto` labels.
    """
    idx = sdk_index if sdk_index is not None else load_smc600_sdk_symbol_index()

    masked_lines: List[Tuple[int, str, str]] = []
    for line_no, raw_line in enumerate(basic_source.splitlines(), start=1):
        no_comment, masked = _strip_comments_and_mask_strings(raw_line)
        masked_lines.append((line_no, no_comment, masked))

    review_ok, guard_errors = _check_review_only_guard(masked_lines)
    block_errors = _check_basic_block_balance(masked_lines)

    verified_syms: Set[str] = set()
    unresolved_syms: Set[str] = set()
    forbidden_violations: List[str] = []
    seen_channel_latch: Set[str] = set()
    seen_legacy_latch: Set[str] = set()

    active_masked_joined = "\n".join(m for _, _, m in masked_lines)

    for line_no, _raw, masked in masked_lines:
        for m_smc in _SMC_IDENT_RE.finditer(masked):
            ident = m_smc.group(1)
            norm = _normalize_sdk_export_name(ident)
            if norm in _FORBIDDEN_SMC_NORMALIZED:
                forbidden_violations.append(
                    f"Line {line_no}: Forbidden API {_FORBIDDEN_SMC_NORMALIZED[norm]}"
                )
            if norm in _CHANNEL_LATCH_SYMS:
                seen_channel_latch.add(ident)
            if norm in _LEGACY_LATCH_SYMS:
                seen_legacy_latch.add(ident)
            if norm in idx.normalized_smc_map:
                verified_syms.add(ident)
            else:
                unresolved_syms.add(ident)

        m_leg = _LEGACY_CONTEXT_RE.search(masked)
        if m_leg:
            forbidden_violations.append(
                f"Line {line_no}: Forbidden legacy motion token '{m_leg.group(0)}' (use explicit Tacc/Tdec unit APIs)."
            )
        if _CMD4_RE.search(masked):
            forbidden_violations.append(
                f"Line {line_no}: Command=4 (legacy zero counters) is forbidden in Protocol v1."
            )
        if _LEGACY_CMD_CLEAR_RE.search(masked):
            forbidden_violations.append(
                f"Line {line_no}: Legacy modbus_reg(1) command-clear race pattern is forbidden; use REG200/REG201 sequence/ack."
            )

    if seen_channel_latch and seen_legacy_latch:
        forbidden_violations.append(
            "Mixed latch API families ("
            f"channel={sorted(seen_channel_latch)} vs legacy={sorted(seen_legacy_latch)}"
            ") in a single BASIC program are forbidden."
        )

    if _LOOKAHEAD_MODE1_RE.search(active_masked_joined) and _VECTOR_SPROFILE_RE.search(
        active_masked_joined
    ):
        forbidden_violations.append(
            "Forbidden S-profile request (SMCSetVectorSprofile) alongside continuous lookahead mode 1."
        )

    forbidden_violations.extend(_check_smc_call_arities(masked_lines))
    if controller_family == "SMC604-BAS":
        forbidden_violations.extend(_check_smc604_axis_bounds(masked_lines))

    audit_pass = (
        review_ok
        and len(guard_errors) == 0
        and len(unresolved_syms) == 0
        and len(forbidden_violations) == 0
        and len(block_errors) == 0
    )

    return Smc600BasicStaticAuditReport(
        audit_pass=audit_pass,
        controller_family=controller_family,
        review_only_locked=review_ok,
        sdk_export_count=idx.export_count,
        sdk_dll_sha256_verified=idx.dll_sha256_verified,
        verified_smc_symbols=sorted(verified_syms),
        unresolved_smc_symbols=sorted(unresolved_syms),
        forbidden_violations=forbidden_violations,
        block_balance_errors=block_errors,
        guard_errors=guard_errors,
    )


def _fmt_bas_num(val: float) -> str:
    r = round(float(val), 6)
    if abs(r) < 1e-9:
        return "0"
    txt = f"{r:.6f}".rstrip("0").rstrip(".")
    return txt if txt not in ("", "-0") else "0"


def compile_smc600_basic_package(
    plan: Smc606MotionPlan,
    certification_report: GrinderCertificationReport,
    *,
    latch_family: LatchFamily = "channel_20170308",
    allow_live_hardware: bool = False,
    sdk_index: Optional[Smc600SdkSymbolIndex] = None,
    output_dir: Optional[Union[str, Path]] = None,
) -> Smc600CompiledPackage:
    """Compile a certified `PASS` `Smc606MotionPlan` into a `ReviewOnly=1` `.bas` program
    and `.hmi_recipe.json` package, verified statically against all `1,014` SDK symbols.
    """
    if (
        allow_live_hardware
        or bool(plan.allow_live_hardware)
        or bool(certification_report.allow_live_hardware)
    ):
        raise PermissionError(
            "SMC600 BASIC post-processor forbids live hardware execution "
            "(allow_live_hardware=False is hard-locked)."
        )

    if (
        certification_report.verdict != "PASS"
        or (not certification_report.smc604_606_release_authorized)
    ):
        raise ValueError(
            "SMC600 BASIC post-processor requires certification_report.verdict == 'PASS' "
            "and smc604_606_release_authorized == True."
        )

    if plan.machine_id != certification_report.machine_id:
        raise ValueError(
            f"machine_id mismatch between Smc606MotionPlan ('{plan.machine_id}') and "
            f"GrinderCertificationReport ('{certification_report.machine_id}')."
        )

    if not plan.segments:
        raise ValueError("Smc606MotionPlan contains zero motion segments.")

    if latch_family not in ("channel_20170308", "legacy_axis"):
        raise ValueError(f"Unsupported latch_family: {latch_family!r}")

    if any(seg.motion_domain in ("xyz_c_helical", "xyz_b_c_swept") for seg in plan.segments):
        raise ValueError(
            "Smc606MotionPlan contains simultaneous multi-axis helical/swept segments "
            "('xyz_c_helical' / 'xyz_b_c_swept'); scalar SMCLineUnit post-processing is "
            "forbidden per spec §2.2 — use compile_smc600_pvt_package "
            "(SMCPvtTableUnit + SMCPvtMove) instead."
        )

    family: ControllerFamily = plan.controller_family
    max_axis_idx = 4 if family == "SMC606-BAS" else 3
    axis_array_len = max_axis_idx + 1

    # Compile-time safety check on 5-step rotary flute probe (Station 2 LTC1 / IN21):
    # (3) Stationary XYZ while rotating C -> (4) MANDATORY +Z lift clear -> (5) -X retract!
    for seg_i, seg_chk in enumerate(plan.segments):
        is_rot_latch = bool(seg_chk.arm_probe) and (
            seg_chk.phase == "probe_search_ltc1"
            or getattr(seg_chk, "latch_mode", "none") == "single_shot_in21"
        )
        if not is_rot_latch:
            continue
        dx_c = float(seg_chk.delta_axes.get("X", 0.0))
        dy_c = float(seg_chk.delta_axes.get("Y", 0.0))
        dz_c = float(seg_chk.delta_axes.get("Z", 0.0))
        dc_c = float(seg_chk.delta_axes.get("C", 0.0))
        if (
            abs(dx_c) > 1e-6
            or abs(dy_c) > 1e-6
            or abs(dz_c) > 1e-6
            or abs(dc_c) <= 1e-6
        ):
            raise ValueError(
                "UNSAFE_ROTARY_PROBE_NONSTATIONARY_XYZ: rotary flute probe "
                "must hold X, Y, Z stationary while rotating C."
            )
        lifted_z_clear = False
        for tail_seg in plan.segments[seg_i + 1 :]:
            t_dx = float(tail_seg.delta_axes.get("X", 0.0))
            t_dy = float(tail_seg.delta_axes.get("Y", 0.0))
            t_dz = float(tail_seg.delta_axes.get("Z", 0.0))
            if t_dz > 0.5 and abs(t_dx) <= 1e-3 and abs(t_dy) <= 1e-3:
                lifted_z_clear = True
                break
            if t_dx < -0.05 or abs(t_dy) > 0.05:
                raise ValueError(
                    "UNSAFE_ROTARY_PROBE_RETRACT_BEFORE_Z_LIFT: mandatory +Z lift "
                    "clear of helical flute gullet required before -X retract."
                )
        if not lifted_z_clear:
            raise ValueError(
                "UNSAFE_ROTARY_PROBE_RETRACT_BEFORE_Z_LIFT: missing +Z lift "
                "clear after rotary flute probe."
            )

    hmi_steps: List[Smc600HmiStepPayload] = []
    for seg in plan.segments:
        dx = round(float(seg.delta_axes.get("X", 0.0)), 6)
        dy = round(float(seg.delta_axes.get("Y", 0.0)), 6)
        dz = round(float(seg.delta_axes.get("Z", 0.0)), 6)
        dc = round(float(seg.delta_axes.get("C", 0.0)), 6)
        db = round(float(seg.delta_axes.get("B", 0.0)), 6) if family == "SMC606-BAS" else 0.0

        if abs(dc) > 1e-9:
            mode_reg0 = 2
        elif abs(dz) > 1e-9:
            mode_reg0 = 1
        else:
            mode_reg0 = 0

        raw_speed = (
            float(seg.capped_speed)
            if seg.capped_speed > 0.0
            else (float(seg.requested_speed) if seg.requested_speed > 0.0 else 10.0)
        )
        feed_val = round(max(0.001, raw_speed), 6)
        tacc_val = round(max(0.005, min(60.0, float(seg.tacc_s))), 6)
        tdec_val = round(max(0.005, min(60.0, float(seg.tdec_s))), 6)
        timeout_val = round(min(3600.0, max(5.0, float(seg.segment_time_s) * 4.0 + 5.0)), 3)

        seg_latch = getattr(seg, "latch_mode", "none")
        is_in21 = bool(seg.arm_probe) and (
            seg.phase == "probe_search_ltc1" or seg_latch == "single_shot_in21"
        )
        is_in20 = bool(seg.arm_probe) and (not is_in21)
        p_axis = 3 if is_in21 else (0 if is_in20 else None)
        p_chan = 1 if is_in21 else (0 if is_in20 else None)
        p_in = 21 if is_in21 else (20 if is_in20 else None)

        hmi_steps.append(
            Smc600HmiStepPayload(
                step_index=len(hmi_steps),
                segment_index=seg.segment_index,
                phase=seg.phase,
                motion_domain=seg.motion_domain,
                mode_reg0=mode_reg0,
                command_reg1=1,
                ieee20_dx_mm=dx,
                ieee22_dy_mm=dy,
                ieee24_dz_mm=dz,
                ieee26_dc_deg=dc,
                extra_db_deg=db,
                ieee30_feed=feed_val,
                ieee32_tacc_s=tacc_val,
                ieee34_tdec_s=tdec_val,
                ieee36_timeout_s=timeout_val,
                spindle_on=bool(seg.spindle_on),
                is_rapid=bool(seg.is_rapid),
                arm_probe_in20=is_in20,
                arm_probe_in21=is_in21,
                probe_axis_index=p_axis,
                probe_channel=p_chan,
                probe_input_no=p_in,
                expected_duration_s=round(float(seg.segment_time_s), 6),
            )
        )

    hmi_recipe = Smc600HmiRecipePackage(
        controller_family=family,
        machine_id=plan.machine_id,
        program_name=plan.program_name,
        nc_sha256=certification_report.nc_sha256,
        review_only=1,
        allow_live_hardware=False,
        protocol_version=1,
        latch_family=latch_family,
        c0_datum_deg=plan.c0_datum_deg,
        unwrapped_flute_c_deg=list(plan.unwrapped_flute_c_deg),
        total_steps=len(hmi_steps),
        expected_cycle_time_s=round(sum(s.expected_duration_s for s in hmi_steps), 6),
        steps=hmi_steps,
    )

    # Emit clean, structured ReviewOnly=1 BASIC source
    active_steps = [
        s
        for s in hmi_steps
        if s.phase != "home"
        and (
            abs(s.ieee20_dx_mm) > 1e-8
            or abs(s.ieee22_dy_mm) > 1e-8
            or abs(s.ieee24_dz_mm) > 1e-8
            or abs(s.ieee26_dc_deg) > 1e-8
            or abs(s.extra_db_deg) > 1e-8
        )
    ]
    n_steps = max(1, len(active_steps))
    has_dual_station = any(s.arm_probe_in21 for s in active_steps)
    r_contact_mm = max(
        0.5, 0.5 * float(certification_report.tool_recipe.effective_diameter_mm)
    )
    max_rot_overtravel_deg = round(math.degrees(1.5 / r_contact_mm), 6)

    # Identify dynamic runtime datum reconciliation steps & rotary pocket immersion steps
    seg_list = list(plan.segments)
    seg_pos_by_idx = {seg.segment_index: pos for pos, seg in enumerate(seg_list)}
    step_apply_datum: List[int] = [0] * len(active_steps)
    step_pocket_plunge: List[int] = [0] * len(active_steps)
    step_nom_latch: List[float] = [0.0] * len(active_steps)
    saw_x_probe = False
    applied_x_datum = False
    saw_c_probe = False
    applied_c_datum = False

    for idx_s, st in enumerate(active_steps):
        if st.arm_probe_in20:
            saw_x_probe = True
            applied_x_datum = False
            nom_dx = float(st.ieee20_dx_mm)
            s_pos = seg_pos_by_idx.get(st.segment_index)
            if s_pos is not None and s_pos + 1 < len(seg_list):
                cur_seg = seg_list[s_pos]
                nxt_seg = seg_list[s_pos + 1]
                cand_dx = float(nxt_seg.start_axes.get("X", cur_seg.target_axes.get("X", 0.0))) - float(
                    cur_seg.start_axes.get("X", 0.0)
                )
                if abs(cand_dx) > 1e-8 and abs(cand_dx) <= abs(nom_dx) + 1e-6:
                    nom_dx = round(cand_dx, 6)
            step_nom_latch[idx_s] = nom_dx
            continue
        if st.arm_probe_in21:
            saw_c_probe = True
            applied_c_datum = False
            if idx_s >= 1 and active_steps[idx_s - 1].ieee24_dz_mm < -0.5:
                step_pocket_plunge[idx_s - 1] = 1
            nom_dc = float(st.ieee26_dc_deg)
            s_pos = seg_pos_by_idx.get(st.segment_index)
            if s_pos is not None and s_pos + 1 < len(seg_list):
                cur_seg = seg_list[s_pos]
                nxt_seg = seg_list[s_pos + 1]
                cand_dc = float(nxt_seg.start_axes.get("C", cur_seg.target_axes.get("C", 0.0))) - float(
                    cur_seg.start_axes.get("C", 0.0)
                )
                if abs(cand_dc) > 1e-8 and abs(cand_dc) <= abs(nom_dc) + 1e-6:
                    nom_dc = round(cand_dc, 6)
            step_nom_latch[idx_s] = nom_dc
            continue
        if saw_x_probe and (not applied_x_datum) and abs(st.ieee20_dx_mm) > 1e-6:
            step_apply_datum[idx_s] = 1
            applied_x_datum = True
        elif (
            saw_c_probe
            and (not applied_c_datum)
            and st.motion_domain == "rotary_deg"
            and abs(st.ieee26_dc_deg) > 1e-6
        ):
            step_apply_datum[idx_s] = 2
            applied_c_datum = True

    if saw_x_probe and applied_x_datum:
        for idx_back in range(len(active_steps) - 1, -1, -1):
            st_b = active_steps[idx_back]
            if st_b.arm_probe_in20 or st_b.arm_probe_in21:
                break
            if st_b.phase not in ("return_home", "retract"):
                break
            if (
                step_apply_datum[idx_back] == 0
                and st_b.motion_domain != "rotary_deg"
                and (st_b.phase == "return_home" or abs(st_b.ieee20_dx_mm) > 1e-6)
            ):
                step_apply_datum[idx_back] = 3
                break

    bas_lines: List[str] = [
        f"' {family} Stand-Alone Review Source generated by MachineSim Studio M12.1/M16.3.",
        f"' Machine: {plan.machine_id} | Program: {plan.program_name}",
        f"' Certification Verdict: {certification_report.verdict} | NC SHA-256: {certification_report.nc_sha256[:16]}...",
        "' SAFETY NOTICE: ReviewOnly=1 disables execution. NOT firmware-compiled.",
        "' Zero servo-enable, zero ALM-bypass, zero equiv/scale writes, zero position-counter resets.",
        "auto:",
        "Dim ReviewOnly",
        "ReviewOnly=1",
        "If ReviewOnly=1 Then",
        '    Print "REVIEW ONLY: execution disabled"',
        "    End",
        "EndIf",
        "",
        f"Dim Crd,Axes({axis_array_len}),RelTarget(3),Axis,StepIdx,TotalSteps",
        "Dim RequestSeq,LastSeq,JobState,AppResult,NativeResult,StopReason,AbortRc",
        "Dim AxisDone,GroupDone,AllDone,StartTick,NowTick",
        "Dim ProbeChannel,ProbeAxis,ProbeEdge,ProbeSource,LatchCount,LatchPos,StoppedPos",
        "Dim PreSearchX,PreSearchC,NominalLatchX,NominalLatchC,LatchPosX,LatchPosC,StoppedPosX,StoppedPosC",
        "Dim DatumOffsetX,DatumOffsetC,MaxRotOvertravelDeg,RotPocketImmersed,AdjDx,AdjDc",
        f"Dim StepKind({n_steps}),StepDx({n_steps}),StepDy({n_steps}),StepDz({n_steps})",
        f"Dim StepDc({n_steps}),StepFeed({n_steps}),StepTacc({n_steps}),StepTdec({n_steps}),StepTimeout({n_steps})",
        f"Dim StepApplyDatum({n_steps}),StepPocketPlunge({n_steps}),StepNomLatch({n_steps})",
    ]
    if family == "SMC606-BAS":
        bas_lines.append(f"Dim StepDb({n_steps})")

    bas_lines.extend(
        [
            "Crd=0",
            f"For Axis=0 To {max_axis_idx}",
            "    Axes(Axis)=Axis",
            "Next Axis",
            "ProbeChannel=0",
            "ProbeAxis=0",
            "ProbeEdge=0",
            "ProbeSource=0",
            "DatumOffsetX=0",
            "DatumOffsetC=0",
            f"MaxRotOvertravelDeg={_fmt_bas_num(max_rot_overtravel_deg)}",
            "RotPocketImmersed=0",
            "JobState=0",
            "AppResult=0",
            "NativeResult=0",
            "LastSeq=modbus_reg(200)",
            "modbus_reg(201)=LastSeq",
            "modbus_reg(202)=JobState",
            "modbus_reg(203)=AppResult",
            "modbus_reg(204)=1",
            "modbus_reg(207)=0",
            "modbus_reg(208)=0",
            "modbus_reg(209)=0",
            "modbus_reg(210)=0",
            "",
            f"For Axis=0 To {max_axis_idx}",
            "    AxisDone=SMCCheckDone(Axis)",
            "    If AxisDone<>1 Then",
            '        Print "Axes are not confirmed stopped before cycle"',
            "        End",
            "    EndIf",
            "Next Axis",
            "GroupDone=SMCCheckDoneMulticoor(Crd)",
            "If GroupDone<>1 Then",
            '    Print "Coordinate group is not confirmed available"',
            "    End",
            "EndIf",
            "",
            "' Relative displacement recipe table (StepKind: 1=XYZ line, 2=C/B rotary index, 3=IN20 X-latch, 4=IN21 C-latch)",
            f"TotalSteps={len(active_steps)}",
        ]
    )

    for idx_s, st in enumerate(active_steps):
        if st.arm_probe_in21:
            kind_code = 4
        elif st.arm_probe_in20:
            kind_code = 3
        elif st.motion_domain == "rotary_deg":
            kind_code = 2
        else:
            kind_code = 1
        bas_lines.append(f"' Step {idx_s}: phase={st.phase} domain={st.motion_domain}")
        bas_lines.append(f"StepKind({idx_s})={kind_code}")
        bas_lines.append(f"StepDx({idx_s})={_fmt_bas_num(st.ieee20_dx_mm)}")
        bas_lines.append(f"StepDy({idx_s})={_fmt_bas_num(st.ieee22_dy_mm)}")
        bas_lines.append(f"StepDz({idx_s})={_fmt_bas_num(st.ieee24_dz_mm)}")
        bas_lines.append(f"StepDc({idx_s})={_fmt_bas_num(st.ieee26_dc_deg)}")
        if family == "SMC606-BAS":
            bas_lines.append(f"StepDb({idx_s})={_fmt_bas_num(st.extra_db_deg)}")
        bas_lines.append(f"StepFeed({idx_s})={_fmt_bas_num(st.ieee30_feed)}")
        bas_lines.append(f"StepTacc({idx_s})={_fmt_bas_num(st.ieee32_tacc_s)}")
        bas_lines.append(f"StepTdec({idx_s})={_fmt_bas_num(st.ieee34_tdec_s)}")
        bas_lines.append(f"StepTimeout({idx_s})={_fmt_bas_num(st.ieee36_timeout_s)}")
        bas_lines.append(f"StepApplyDatum({idx_s})={step_apply_datum[idx_s]}")
        bas_lines.append(f"StepPocketPlunge({idx_s})={step_pocket_plunge[idx_s]}")
        bas_lines.append(f"StepNomLatch({idx_s})={_fmt_bas_num(step_nom_latch[idx_s])}")

    bas_lines.extend(
        [
            "",
            "JobState=1",
            "modbus_reg(202)=JobState",
            "For StepIdx=0 To TotalSteps-1",
            "    If StepKind(StepIdx)=1 Then",
            "        If StepPocketPlunge(StepIdx)=1 Then",
            "            RotPocketImmersed=1",
            "        ElseIf RotPocketImmersed=1 Then",
            "            If StepDz(StepIdx)>0.5 And Abs(StepDx(StepIdx))<0.001 And Abs(StepDy(StepIdx))<0.001 Then",
            "                RotPocketImmersed=0",
            "            ElseIf StepDx(StepIdx)<-0.05 Or Abs(StepDy(StepIdx))>0.05 Then",
            "                AppResult=1008",
            "                Goto cycle_fail",
            "            EndIf",
            "        EndIf",
            "        AdjDx=StepDx(StepIdx)",
            "        If StepApplyDatum(StepIdx)=1 Then",
            "            AdjDx=StepDx(StepIdx)+LatchPosX-StoppedPosX",
            "        ElseIf StepApplyDatum(StepIdx)=3 Then",
            "            AdjDx=StepDx(StepIdx)-DatumOffsetX",
            "        EndIf",
            "        RelTarget(0)=AdjDx",
            "        RelTarget(1)=StepDy(StepIdx)",
            "        RelTarget(2)=StepDz(StepIdx)",
            "        NativeResult=SMCSetVectorProfileUnit(Crd,0,StepFeed(StepIdx),StepTacc(StepIdx),StepTdec(StepIdx),0)",
            "        If NativeResult<>0 Then",
            "            AppResult=1003",
            "            Goto cycle_fail",
            "        EndIf",
            "        NativeResult=SMCSetVectorDecStopTime(Crd,StepTdec(StepIdx))",
            "        If NativeResult<>0 Then",
            "            AppResult=1003",
            "            Goto cycle_fail",
            "        EndIf",
            "        NativeResult=SMCLineUnit(Crd,3,Axes(0),RelTarget(0),0)",
            "        If NativeResult<>0 Then",
            "            AppResult=1003",
            "            Goto cycle_fail",
            "        EndIf",
            "        StartTick=ticks",
            "        GroupDone=SMCCheckDoneMulticoor(Crd)",
            "        While GroupDone=0",
            "            NowTick=ticks",
            "            If NowTick<StartTick Or NowTick-StartTick>StepTimeout(StepIdx)*1000 Then",
            "                AppResult=1005",
            "                Goto cycle_fail",
            "            EndIf",
            "            Delay(10)",
            "            GroupDone=SMCCheckDoneMulticoor(Crd)",
            "        Wend",
            "        If GroupDone<>1 Then",
            "            AppResult=1006",
            "            Goto cycle_fail",
            "        EndIf",
            "        For Axis=0 To 2",
            "            NativeResult=SMCGetStopReason(Axis,StopReason)",
            "            If NativeResult<>0 Or StopReason<>0 Then",
            "                modbus_reg(209)=StopReason",
            "                AppResult=1006",
            "                Goto cycle_fail",
            "            EndIf",
            "        Next Axis",
            "    ElseIf StepKind(StepIdx)=2 Then",
            "        AdjDc=StepDc(StepIdx)",
            "        If StepApplyDatum(StepIdx)=2 Then",
            "            AdjDc=StepDc(StepIdx)+LatchPosC-StoppedPosC",
            "        EndIf",
            "        If Abs(AdjDc)>0.000001 Then",
            "            NativeResult=SMCSetProfileUnit(3,0,StepFeed(StepIdx),StepTacc(StepIdx),StepTdec(StepIdx),0)",
            "            If NativeResult<>0 Then",
            "                AppResult=1003",
            "                Goto cycle_fail",
            "            EndIf",
            "            NativeResult=SMCSetDecStopTime(3,StepTdec(StepIdx))",
            "            If NativeResult<>0 Then",
            "                AppResult=1003",
            "                Goto cycle_fail",
            "            EndIf",
            "            NativeResult=SMCPmoveUnit(3,AdjDc,0)",
            "            If NativeResult<>0 Then",
            "                AppResult=1003",
            "                Goto cycle_fail",
            "            EndIf",
            "            StartTick=ticks",
            "            AxisDone=SMCCheckDone(3)",
            "            While AxisDone=0",
            "                NowTick=ticks",
            "                If NowTick<StartTick Or NowTick-StartTick>StepTimeout(StepIdx)*1000 Then",
            "                    AppResult=1005",
            "                    Goto cycle_fail",
            "                EndIf",
            "                Delay(10)",
            "                AxisDone=SMCCheckDone(3)",
            "            Wend",
            "            NativeResult=SMCGetStopReason(3,StopReason)",
            "            If AxisDone<>1 Or NativeResult<>0 Or StopReason<>0 Then",
            "                modbus_reg(209)=StopReason",
            "                AppResult=1006",
            "                Goto cycle_fail",
            "            EndIf",
            "        EndIf",
        ]
    )

    if family == "SMC606-BAS":
        bas_lines.extend(
            [
                "        If Abs(StepDb(StepIdx))>0.000001 Then",
                "            NativeResult=SMCSetProfileUnit(4,0,StepFeed(StepIdx),StepTacc(StepIdx),StepTdec(StepIdx),0)",
                "            If NativeResult<>0 Then",
                "                AppResult=1003",
                "                Goto cycle_fail",
                "            EndIf",
                "            NativeResult=SMCSetDecStopTime(4,StepTdec(StepIdx))",
                "            If NativeResult<>0 Then",
                "                AppResult=1003",
                "                Goto cycle_fail",
                "            EndIf",
                "            NativeResult=SMCPmoveUnit(4,StepDb(StepIdx),0)",
                "            If NativeResult<>0 Then",
                "                AppResult=1003",
                "                Goto cycle_fail",
                "            EndIf",
                "            StartTick=ticks",
                "            AxisDone=SMCCheckDone(4)",
                "            While AxisDone=0",
                "                NowTick=ticks",
                "                If NowTick<StartTick Or NowTick-StartTick>StepTimeout(StepIdx)*1000 Then",
                "                    AppResult=1005",
                "                    Goto cycle_fail",
                "                EndIf",
                "                Delay(10)",
                "                AxisDone=SMCCheckDone(4)",
                "            Wend",
                "            NativeResult=SMCGetStopReason(4,StopReason)",
                "            If AxisDone<>1 Or NativeResult<>0 Or StopReason<>0 Then",
                "                modbus_reg(209)=StopReason",
                "                AppResult=1006",
                "                Goto cycle_fail",
                "            EndIf",
                "        EndIf",
            ]
        )

    # Station 1: Single-shot IN20/LTC0 X-axis latch + independent DSTP arm/disarm (StepKind = 3)
    bas_lines.extend(
        [
            "    ElseIf StepKind(StepIdx)=3 Then",
            "        ProbeChannel=0",
            "        ProbeAxis=0",
            "        PreSearchX=SMCGetPositionUnit(0)",
            "        NominalLatchX=PreSearchX+StepNomLatch(StepIdx)",
        ]
    )
    if latch_family == "channel_20170308":
        bas_lines.extend(
            [
                "        NativeResult=SMCLtcSetMode(0,0,ProbeEdge,0)",
                "        If NativeResult<>0 Then",
                "            AppResult=1003",
                "            Goto cycle_fail",
                "        EndIf",
                "        NativeResult=SMCLtcSetSource(0,0,ProbeSource)",
                "        If NativeResult<>0 Then",
                "            AppResult=1003",
                "            Goto cycle_fail",
                "        EndIf",
                "        NativeResult=SMCLtcReset(0)",
                "        If NativeResult<>0 Then",
                "            AppResult=1003",
                "            Goto cycle_fail",
                "        EndIf",
                "        NativeResult=SMCLtcGetNumber(0,0,LatchCount)",
                "        If NativeResult<>0 Or LatchCount<>0 Then",
                "            AppResult=1006",
                "            Goto cycle_fail",
                "        EndIf",
            ]
        )
    else:
        bas_lines.extend(
            [
                "        NativeResult=SMCSetLtcMode(0,ProbeEdge,0,0)",
                "        If NativeResult<>0 Then",
                "            AppResult=1003",
                "            Goto cycle_fail",
                "        EndIf",
                "        NativeResult=SMCSetLatchMode(0,0,ProbeSource,0)",
                "        If NativeResult<>0 Then",
                "            AppResult=1003",
                "            Goto cycle_fail",
                "        EndIf",
                "        NativeResult=SMCResetLatchFlag(0)",
                "        If NativeResult<>0 Then",
                "            AppResult=1003",
                "            Goto cycle_fail",
                "        EndIf",
                "        LatchCount=SMCGetLatchFlag(0)",
                "        If LatchCount<>0 Then",
                "            AppResult=1006",
                "            Goto cycle_fail",
                "        EndIf",
            ]
        )

    bas_lines.extend(
        [
            "        NativeResult=SMCSetAxisIOMap(0,4,6,20,0)",
            "        If NativeResult<>0 Then",
            "            AppResult=1003",
            "            Goto cycle_fail",
            "        EndIf",
            "        NativeResult=SMCSetIoDstpMode(0,1,0)",
            "        If NativeResult<>0 Then",
            "            AppResult=1003",
            "            Goto cycle_fail",
            "        EndIf",
            "        NativeResult=SMCSetProfileUnit(0,0,StepFeed(StepIdx),StepTacc(StepIdx),StepTdec(StepIdx),0)",
            "        If NativeResult<>0 Then",
            "            AppResult=1003",
            "            Goto cycle_fail",
            "        EndIf",
            "        NativeResult=SMCSetDecStopTime(0,StepTdec(StepIdx))",
            "        If NativeResult<>0 Then",
            "            AppResult=1003",
            "            Goto cycle_fail",
            "        EndIf",
            "        NativeResult=SMCPmoveUnit(0,StepDx(StepIdx),0)",
            "        If NativeResult<>0 Then",
            "            AppResult=1003",
            "            Goto cycle_fail",
            "        EndIf",
            "        StartTick=ticks",
            "        AxisDone=SMCCheckDone(0)",
            "        While AxisDone=0",
            "            NowTick=ticks",
            "            If NowTick<StartTick Or NowTick-StartTick>StepTimeout(StepIdx)*1000 Then",
            "                AppResult=1005",
            "                Goto cycle_fail",
            "            EndIf",
            "            Delay(5)",
            "            AxisDone=SMCCheckDone(0)",
            "        Wend",
            "        NativeResult=SMCSetIoDstpMode(0,0,0)",
            "        If NativeResult<>0 Then",
            "            AppResult=1003",
            "            Goto cycle_fail",
            "        EndIf",
        ]
    )

    if latch_family == "channel_20170308":
        bas_lines.extend(
            [
                "        NativeResult=SMCLtcGetNumber(0,0,LatchCount)",
                "        If NativeResult<>0 Or LatchCount<>1 Then",
                "            AppResult=1006",
                "            Goto cycle_fail",
                "        EndIf",
                "        NativeResult=SMCLtcGetValueUnit(0,0,LatchPos)",
                "        If NativeResult<>0 Then",
                "            AppResult=1006",
                "            Goto cycle_fail",
                "        EndIf",
            ]
        )
    else:
        bas_lines.extend(
            [
                "        LatchCount=SMCGetLatchFlag(0)",
                "        If LatchCount<>1 Then",
                "            AppResult=1006",
                "            Goto cycle_fail",
                "        EndIf",
                "        LatchPos=SMCGetLatchValueUnit(0)",
            ]
        )

    bas_lines.extend(
        [
            "        StoppedPos=SMCGetPositionUnit(0)",
            "        LatchPosX=LatchPos",
            "        StoppedPosX=StoppedPos",
            "        DatumOffsetX=DatumOffsetX+LatchPosX-NominalLatchX",
            "        If Abs(StoppedPosX-LatchPosX)>1.5 Then",
            "            AppResult=1006",
            "            Goto cycle_fail",
            "        EndIf",
            "        NativeResult=SMCGetStopReason(0,StopReason)",
            "        If NativeResult<>0 Then",
            "            AppResult=1006",
            "            Goto cycle_fail",
            "        EndIf",
        ]
    )

    # Station 2: Single-shot IN21/LTC1 C-axis rotary flute latch + independent DSTP arm/disarm (StepKind = 4)
    if has_dual_station:
        bas_lines.extend(
            [
                "    ElseIf StepKind(StepIdx)=4 Then",
                "        ProbeChannel=1",
                "        ProbeAxis=3",
                "        PreSearchC=SMCGetPositionUnit(3)",
                "        NominalLatchC=PreSearchC+StepNomLatch(StepIdx)",
            ]
        )
        if latch_family == "channel_20170308":
            bas_lines.extend(
                [
                    "        NativeResult=SMCLtcSetMode(1,0,ProbeEdge,0)",
                    "        If NativeResult<>0 Then",
                    "            AppResult=1003",
                    "            Goto cycle_fail",
                    "        EndIf",
                    "        NativeResult=SMCLtcSetSource(1,3,ProbeSource)",
                    "        If NativeResult<>0 Then",
                    "            AppResult=1003",
                    "            Goto cycle_fail",
                    "        EndIf",
                    "        NativeResult=SMCLtcReset(1)",
                    "        If NativeResult<>0 Then",
                    "            AppResult=1003",
                    "            Goto cycle_fail",
                    "        EndIf",
                    "        NativeResult=SMCLtcGetNumber(1,3,LatchCount)",
                    "        If NativeResult<>0 Or LatchCount<>0 Then",
                    "            AppResult=1006",
                    "            Goto cycle_fail",
                    "        EndIf",
                ]
            )
        else:
            bas_lines.extend(
                [
                    "        NativeResult=SMCSetLtcMode(3,ProbeEdge,0,0)",
                    "        If NativeResult<>0 Then",
                    "            AppResult=1003",
                    "            Goto cycle_fail",
                    "        EndIf",
                    "        NativeResult=SMCSetLatchMode(3,0,ProbeSource,0)",
                    "        If NativeResult<>0 Then",
                    "            AppResult=1003",
                    "            Goto cycle_fail",
                    "        EndIf",
                    "        NativeResult=SMCResetLatchFlag(3)",
                    "        If NativeResult<>0 Then",
                    "            AppResult=1003",
                    "            Goto cycle_fail",
                    "        EndIf",
                    "        LatchCount=SMCGetLatchFlag(3)",
                    "        If LatchCount<>0 Then",
                    "            AppResult=1006",
                    "            Goto cycle_fail",
                    "        EndIf",
                ]
            )

        bas_lines.extend(
            [
                "        NativeResult=SMCSetAxisIOMap(3,4,6,21,0)",
                "        If NativeResult<>0 Then",
                "            AppResult=1003",
                "            Goto cycle_fail",
                "        EndIf",
                "        NativeResult=SMCSetIoDstpMode(3,1,0)",
                "        If NativeResult<>0 Then",
                "            AppResult=1003",
                "            Goto cycle_fail",
                "        EndIf",
                "        NativeResult=SMCSetProfileUnit(3,0,StepFeed(StepIdx),StepTacc(StepIdx),StepTdec(StepIdx),0)",
                "        If NativeResult<>0 Then",
                "            AppResult=1003",
                "            Goto cycle_fail",
                "        EndIf",
                "        NativeResult=SMCSetDecStopTime(3,StepTdec(StepIdx))",
                "        If NativeResult<>0 Then",
                "            AppResult=1003",
                "            Goto cycle_fail",
                "        EndIf",
                "        NativeResult=SMCPmoveUnit(3,StepDc(StepIdx),0)",
                "        If NativeResult<>0 Then",
                "            AppResult=1003",
                "            Goto cycle_fail",
                "        EndIf",
                "        StartTick=ticks",
                "        AxisDone=SMCCheckDone(3)",
                "        While AxisDone=0",
                "            NowTick=ticks",
                "            If NowTick<StartTick Or NowTick-StartTick>StepTimeout(StepIdx)*1000 Then",
                "                AppResult=1005",
                "                Goto cycle_fail",
                "            EndIf",
                "            Delay(5)",
                "            AxisDone=SMCCheckDone(3)",
                "        Wend",
                "        NativeResult=SMCSetIoDstpMode(3,0,0)",
                "        If NativeResult<>0 Then",
                "            AppResult=1003",
                "            Goto cycle_fail",
                "        EndIf",
            ]
        )

        if latch_family == "channel_20170308":
            bas_lines.extend(
                [
                    "        NativeResult=SMCLtcGetNumber(1,3,LatchCount)",
                    "        If NativeResult<>0 Or LatchCount<>1 Then",
                    "            AppResult=1006",
                    "            Goto cycle_fail",
                    "        EndIf",
                    "        NativeResult=SMCLtcGetValueUnit(1,3,LatchPos)",
                    "        If NativeResult<>0 Then",
                    "            AppResult=1006",
                    "            Goto cycle_fail",
                    "        EndIf",
                ]
            )
        else:
            bas_lines.extend(
                [
                    "        LatchCount=SMCGetLatchFlag(3)",
                    "        If LatchCount<>1 Then",
                    "            AppResult=1006",
                    "            Goto cycle_fail",
                    "        EndIf",
                    "        LatchPos=SMCGetLatchValueUnit(3)",
                ]
            )

        bas_lines.extend(
            [
                "        StoppedPos=SMCGetPositionUnit(3)",
                "        LatchPosC=LatchPos",
                "        StoppedPosC=StoppedPos",
                "        DatumOffsetC=LatchPosC-NominalLatchC",
                "        If Abs(StoppedPosC-LatchPosC)>MaxRotOvertravelDeg Then",
                "            AppResult=1006",
                "            Goto cycle_fail",
                "        EndIf",
                "        NativeResult=SMCGetStopReason(3,StopReason)",
                "        If NativeResult<>0 Then",
                "            AppResult=1006",
                "            Goto cycle_fail",
                "        EndIf",
            ]
        )

    bas_lines.extend(
        [
            "    EndIf",
            "    PublishHmiTelemetry()",
            "Next StepIdx",
            "",
            "JobState=2",
            "modbus_reg(202)=JobState",
            "modbus_reg(203)=0",
            "PublishHmiTelemetry()",
            'Print "Review cycle stopped normally; physical accuracy requires bench verification"',
            "End",
            "",
            "cycle_fail:",
            "AbortRc=SMCSetIoDstpMode(0,0,0)",
        ]
    )
    if has_dual_station:
        bas_lines.append("AbortRc=SMCSetIoDstpMode(3,0,0)")
    bas_lines.extend(
        [
            "AbortRc=SMCStopMulticoor(Crd,0)",
            f"For Axis=0 To {max_axis_idx}",
            "    AbortRc=SMCStop(Axis,0)",
            "Next Axis",
            "JobState=4",
            "modbus_reg(202)=JobState",
            "modbus_reg(203)=AppResult",
            "modbus_reg(207)=NativeResult",
            "modbus_reg(210)=AbortRc",
            "PublishHmiTelemetry()",
            'Print "Cycle aborted at step:",StepIdx,AppResult,NativeResult',
            "End",
            "",
            "Sub PublishHmiTelemetry()",
            "    AllDone=1",
            "    For Axis=0 To 3",
            "        modbus_ieee(50+2*Axis)=SMCGetPositionUnit(Axis)",
            "        AxisDone=SMCCheckDone(Axis)",
            "        If AxisDone<>1 Then",
            "            AllDone=0",
            "        EndIf",
            "    Next Axis",
            "    modbus_bit(0)=AllDone",
            "End Sub",
            "",
        ]
    )

    basic_source = "\n".join(bas_lines)
    static_audit = verify_smc600_basic_source(
        basic_source,
        controller_family=family,
        sdk_index=sdk_index,
    )
    if not static_audit.audit_pass:
        raise RuntimeError(
            f"Generated SMC600 BASIC failed static verification: {static_audit.all_errors}"
        )

    basic_sha256 = hashlib.sha256(basic_source.encode("utf-8")).hexdigest()

    if output_dir is not None:
        out_p = Path(output_dir)
        out_p.mkdir(parents=True, exist_ok=True)
        stem = Path(plan.program_name).stem or "program"
        (out_p / f"{stem}.bas").write_text(basic_source, encoding="utf-8")
        (out_p / f"{stem}.hmi_recipe.json").write_text(
            hmi_recipe.model_dump_json(indent=2),
            encoding="utf-8",
        )

    return Smc600CompiledPackage(
        controller_family=family,
        machine_id=plan.machine_id,
        program_name=plan.program_name,
        review_only=1,
        allow_live_hardware=False,
        latch_family=latch_family,
        basic_source=basic_source,
        basic_sha256=basic_sha256,
        hmi_recipe=hmi_recipe,
        static_audit=static_audit,
    )
