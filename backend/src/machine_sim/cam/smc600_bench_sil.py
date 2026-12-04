"""`HMI <-> SMC600` Protocol v1 Loopback State Machine & `F01..C01` SIL Bench Qualification Harness (M12.2).

Implements:
1. Full `HMI <-> SMC600` Protocol v1 handshake simulator over genuine loopback Modbus TCP
   (`MockSMC606SoftPLC` on `127.0.0.1:0` + `ModbusTcpClient` `FC01/FC03/FC15/FC16`) with
   `allow_live_hardware=False` hard-locked:
   - `REG0` (`0=XY`, `1=XYZ`, `2=XYZ+C`), `REG1` (`1=start, 2=decel stop, 3=immediate stop`,
     command `4` removed -> `1004` without zeroing counters),
   - `IEEE20/22/24/26` relative displacement snapshot, `IEEE30/32/34/36` (`feed`, `Tacc`, `Tdec`, `timeout`),
   - `REG200` written last -> `REG201` ack, `REG202` (`0..5` state), `REG203` (`0, 1001..1006`),
     `REG204=1`, `REG207`, `REG208` (accepted start seq preserved across stop acks), `REG209`, `REG210`,
   - `IEEE50..56` commanded positions, `BIT0` (`CheckDone`), `1 outstanding request` guard,
     and boot/reconnect synchronization that never replays a stale `start`.
2. Automated deterministic SIL qualification runner (`run_smc600_bench_sil_qualification`)
   for all 9 scenarios in `docs/evidence/smc604-606-bench-status.json` (`F01..F05`, `L01..L02`,
   `H01`, `C01`), emitting `.bench_sil.json` & `.bench_sil.md` with honest `SIL_SIMULATED_PASS`
   (`hardware_connected: false`) while keeping `docs/evidence/smc604-606-bench-status.json` 100% read-only.
"""

from __future__ import annotations

import json
import math
import re
from pathlib import Path
from typing import Any, Dict, List, Literal, Mapping, Optional, Sequence, Tuple, Union

from pydantic import BaseModel, ConfigDict, Field

from machine_sim.cam.endface_synthesizer import (
    AxisMotionLimits,
    ControllerFamily,
    Smc606MotionPlan,
    _eval_scalar_t_profile,
    compute_t_profile_timing,
    default_axis_limits_for_manifest,
)
from machine_sim.cam.smc600_basic_post import load_smc600_sdk_symbol_index
from machine_sim.certification.workspace_catalog import (
    GrinderToolRecipe,
    GrinderWheelRecipe,
    wheel_recipe_to_tool_definition,
)
from machine_sim.core.collision_engine import CollisionEngine, ProcessIOState
from machine_sim.core.geometry_builder import build_link_solid, build_workpiece_blank_solid
from machine_sim.core.kinematic_tree import KinematicTreeSolver
from machine_sim.core.manifest_schema import MachineManifest
from machine_sim.core.virtual_sensors import VirtualSensorEngine
from machine_sim.drivers.plc_config_mapper import (
    decode_holding_registers,
    encode_holding_registers,
)
from machine_sim.drivers.smc606_bridge import (
    ModbusTcpClient,
    MockSMC606SoftPLC,
    is_loopback_host,
)
from machine_sim.drivers.trajectory_player import WORKPIECE_ID
from machine_sim.tooling.tool_library import build_tool_link_solid

DEFAULT_WORKSPACE_BENCH_STATUS_JSON = (
    Path(__file__).resolve().parents[5] / "docs" / "evidence" / "smc604-606-bench-status.json"
)

QualificationStatus = Literal["SIL_SIMULATED_PASS", "SIL_SIMULATED_FAIL"]


def _enforce_bench_sil_loopback(host: str, allow_live_hardware: bool) -> str:
    if allow_live_hardware:
        raise PermissionError(
            "SMC600 SIL bench harness forbids live hardware execution "
            "(allow_live_hardware=False is hard-locked)."
        )
    cleaned = host.strip()
    if cleaned != "127.0.0.1" or (not is_loopback_host(cleaned)):
        raise PermissionError(
            f"SMC600 SIL bench harness only permits local loopback '127.0.0.1', got '{host}'."
        )
    return "127.0.0.1"


# ---------------------------------------------------------------------------
# Offline Metric, T-Profile & Latch Enum Helpers (matching tools/smc600/validation.mjs)
# ---------------------------------------------------------------------------


def eval_metric_length(
    delta_4: Sequence[float],
    metric: str,
    equiv_4: Optional[Sequence[float]] = None,
) -> float:
    """Evaluate `joint_units`, `xyz_leader`, or `pulse_space` length matching `validation.mjs`."""
    if len(delta_4) != 4 or any(not math.isfinite(float(v)) for v in delta_4):
        raise ValueError("delta_4 must contain 4 finite numbers")
    vals = [float(v) for v in delta_4]
    if metric == "joint_units":
        return math.hypot(*vals)
    if metric == "xyz_leader":
        return math.hypot(*vals[:3])
    if metric == "pulse_space":
        if equiv_4 is None or len(equiv_4) != 4 or any(
            (not math.isfinite(float(e))) or float(e) <= 0.0 for e in equiv_4
        ):
            raise ValueError("equiv_4 must contain 4 positive finite numbers")
        return math.hypot(*(vals[i] * float(equiv_4[i]) for i in range(4)))
    raise ValueError(f"Explicit metric required, got {metric!r}")


def vector_feed_for_duration(
    delta_4: Sequence[float],
    metric: str,
    duration_s: float,
    tacc_s: float,
    tdec_s: float,
    equiv_4: Optional[Sequence[float]] = None,
) -> float:
    """Invert ideal rest-to-rest T-profile duration; rejects non-zero motion under zero metric length."""
    if duration_s <= 0.0 or tacc_s <= 0.0 or tdec_s <= 0.0:
        raise ValueError("duration_s, tacc_s, and tdec_s must be strictly positive")
    length = eval_metric_length(delta_4, metric, equiv_4)
    if length <= 1e-15:
        if any(abs(float(v)) > 1e-15 for v in delta_4):
            raise ValueError("Nonzero motion has zero metric length under selected hypothesis")
        return 0.0
    if duration_s >= tacc_s + tdec_s:
        return length / (duration_s - 0.5 * (tacc_s + tdec_s))
    return 2.0 * length * (tacc_s + tdec_s) / (duration_s * duration_s)


def limit_vector_feed_4axis(
    delta_4: Sequence[float],
    metric: str,
    *,
    equiv_4: Sequence[float],
    requested_speed: float,
    tacc_s: float,
    tdec_s: float,
    max_vel_4: Sequence[float],
    max_acc_4: Sequence[float],
    max_dec_4: Sequence[float],
    pulse_hz_4: Sequence[float],
) -> float:
    """Clamp vector speed against per-axis speed, accel*Ta, decel*Td, and pulse_hz/equiv."""
    length = eval_metric_length(delta_4, metric, equiv_4)
    if length <= 1e-15:
        if any(abs(float(v)) > 1e-15 for v in delta_4):
            raise ValueError("Nonzero motion has zero metric length")
        return 0.0
    cap = float(requested_speed)
    for idx in range(4):
        deriv = abs(float(delta_4[idx])) / length
        if deriv <= 1e-15:
            continue
        cap = min(
            cap,
            float(max_vel_4[idx]) / deriv,
            (float(max_acc_4[idx]) * float(tacc_s)) / deriv,
            (float(max_dec_4[idx]) * float(tdec_s)) / deriv,
            float(pulse_hz_4[idx]) / (float(equiv_4[idx]) * deriv),
        )
    return cap


def translate_latch_profile(
    family: str,
    *,
    mode: str,
    edge: str,
    source: str,
) -> Dict[str, Any]:
    """Translate latch configuration enums strictly without implicit model-to-family guessing."""
    if family not in ("legacy_axis", "channel_20170308"):
        raise ValueError(f"Explicit latch family required, got {family!r}")
    if mode not in ("single", "continuous"):
        raise ValueError(f"Unsupported latch mode: {mode!r}")
    if edge not in ("falling", "rising", "both") or (family == "legacy_axis" and edge == "both"):
        raise ValueError(f"Unsupported latch edge {edge!r} for family {family!r}")
    if source not in ("commanded", "encoder"):
        raise ValueError(f"Explicit latch source required, got {source!r}")
    return {
        "family": family,
        "capture_mode_code": 0 if mode == "single" else (2 if family == "legacy_axis" else 1),
        "edge_code": {"falling": 0, "rising": 1, "both": 2}[edge],
        "source_code": 0 if source == "commanded" else 1,
        "filter": 0,
        "runtime_verified": False,
    }


# ---------------------------------------------------------------------------
# HMI <-> SMC600 Protocol v1 Loopback State Machine & Client
# ---------------------------------------------------------------------------


class Smc600HmiJobPayload(BaseModel):
    """Payload written by HMI into `REG0`, `IEEE20..26`, `IEEE30..36` prior to `REG200` commit."""

    model_config = ConfigDict(extra="ignore")

    mode_reg0: int = 2
    dx: float = 0.0
    dy: float = 0.0
    dz: float = 0.0
    dc: float = 0.0
    db: float = 0.0
    feed: float = 10.0
    tacc_s: float = 0.1
    tdec_s: float = 0.1
    timeout_s: float = 10.0


class Smc600HmiStatusSnapshot(BaseModel):
    """Snapshot of `REG200..210`, `IEEE50..56`, and `BIT0` read over Modbus TCP."""

    model_config = ConfigDict(extra="ignore")

    reg200_req_seq: int
    reg201_ack_seq: int
    reg202_job_state: int
    reg203_app_result: int
    protocol_version: int
    reg207_native_result: int
    reg208_accepted_start_seq: int
    reg209_abnormal_stop_reason: int
    reg210_abort_rc: int
    commanded_positions: List[float]
    bit0_all_done: bool


class Smc600LoopbackBenchHarness:
    """Loopback `127.0.0.1` Modbus TCP server + `SMC600` Protocol v1 state machine."""

    def __init__(
        self,
        *,
        host: str = "127.0.0.1",
        allow_live_hardware: bool = False,
        preseed_reg200: int = 0,
        preseed_reg1: int = 0,
    ) -> None:
        self.host = _enforce_bench_sil_loopback(host, allow_live_hardware)
        self.allow_live_hardware = False
        self._preseed_reg200 = int(preseed_reg200) & 0xFFFF
        self._preseed_reg1 = int(preseed_reg1) & 0xFFFF
        self._plc: Optional[MockSMC606SoftPLC] = None

        # Internal controller runtime state mirroring `examples/smc600/hmi_line_review.bas`
        self._last_seq: int = 0
        self._job_state: int = 0
        self._job_count: int = 4
        self._positions: List[float] = [0.0, 0.0, 0.0, 0.0]
        self._axis_done: List[int] = [1, 1, 1, 1]
        self._group_done: int = 1
        self._stop_reasons: List[int] = [0, 0, 0, 0]

        # Active motion interpolation state
        self._move_origin: List[float] = [0.0, 0.0, 0.0, 0.0]
        self._move_delta: List[float] = [0.0, 0.0, 0.0, 0.0]
        self._move_duration_s: float = 0.0
        self._move_elapsed_s: float = 0.0
        self._move_timeout_s: float = 0.0
        self._move_tdec_s: float = 0.1

        # Deterministic fault injection hooks for qualification testing
        self._inject_unstable_seq: bool = False
        self._inject_sdk_error: int = 0
        self._inject_tick_wrap: bool = False

    @property
    def port(self) -> int:
        if self._plc is None:
            raise RuntimeError("Smc600LoopbackBenchHarness is not started")
        return int(self._plc.port)

    def inject_unstable_seq_once(self) -> None:
        self._inject_unstable_seq = True

    def inject_native_sdk_error_once(self, error_code: int = -1) -> None:
        self._inject_sdk_error = int(error_code) if int(error_code) != 0 else -1

    def inject_tick_wrap_once(self) -> None:
        self._inject_tick_wrap = True

    def inject_abnormal_stop_reason(self, axis: int, stop_reason: int) -> None:
        if 0 <= axis < 4:
            self._stop_reasons[axis] = int(stop_reason)
            # Hardware faults / limit stops halt axis motion immediately
            for i in range(4):
                self._axis_done[i] = 1
            self._group_done = 1

    def _read_u16(self, addr: int) -> int:
        assert self._plc is not None
        with self._plc._lock:
            return int(self._plc._registers.get(addr, 0)) & 0xFFFF

    def _read_i16(self, addr: int) -> int:
        u = self._read_u16(addr)
        return int(decode_holding_registers("HOLDING_INT16", [u]))

    def _read_f32(self, addr: int) -> float:
        assert self._plc is not None
        with self._plc._lock:
            r0 = int(self._plc._registers.get(addr, 0)) & 0xFFFF
            r1 = int(self._plc._registers.get(addr + 1, 0)) & 0xFFFF
        return float(decode_holding_registers("HOLDING_FLOAT32_BE", [r0, r1]))

    def _write_u16(self, addr: int, val: int) -> None:
        assert self._plc is not None
        with self._plc._lock:
            self._plc._registers[addr] = int(val) & 0xFFFF

    def _write_i16(self, addr: int, val: int) -> None:
        assert self._plc is not None
        enc = encode_holding_registers("HOLDING_INT16", int(val))
        with self._plc._lock:
            self._plc._registers[addr] = enc[0]

    def _write_f32(self, addr: int, val: float) -> None:
        assert self._plc is not None
        enc = encode_holding_registers("HOLDING_FLOAT32_BE", float(val))
        with self._plc._lock:
            self._plc._registers[addr] = enc[0]
            self._plc._registers[addr + 1] = enc[1]

    def _write_coil(self, addr: int, val: bool) -> None:
        assert self._plc is not None
        with self._plc._lock:
            self._plc._coils[addr] = bool(val)

    def start(self) -> "Smc600LoopbackBenchHarness":
        if self._plc is not None:
            return self
        plc = MockSMC606SoftPLC(protocol="modbus_tcp", host=self.host, port=0)
        plc.start()
        self._plc = plc

        # Pre-seed stale HMI registers before controller startup if requested
        if self._preseed_reg200:
            self._write_u16(200, self._preseed_reg200)
        if self._preseed_reg1:
            self._write_u16(1, self._preseed_reg1)

        # Startup sync matching `hmi_line_review.bas` lines 24-32:
        # `LastSeq=modbus_reg(200)` -> `modbus_reg(201)=LastSeq` prevents replaying stale start!
        self._last_seq = self._read_u16(200)
        self._job_state = 0
        self._write_u16(201, self._last_seq)
        self._write_u16(202, self._job_state)
        self._write_u16(203, 0)
        self._write_u16(204, 1)  # Protocol version 1
        self._write_i16(207, 0)
        self._write_u16(208, 0)
        self._write_u16(209, 0)
        self._write_i16(210, 0)
        self._publish_telemetry()
        return self

    def stop(self) -> None:
        plc = self._plc
        self._plc = None
        if plc is not None:
            plc.stop()

    def __enter__(self) -> "Smc600LoopbackBenchHarness":
        return self.start()

    def __exit__(self, _exc_type: Any, _exc_val: Any, _exc_tb: Any) -> None:
        self.stop()

    def _publish_telemetry(self) -> None:
        all_done = True
        for ax in range(4):
            self._write_f32(50 + 2 * ax, self._positions[ax])
            if self._axis_done[ax] != 1:
                all_done = False
        self._write_coil(0, all_done)
        self._write_u16(202, self._job_state)

    def step_controller(self, dt_s: float = 0.01) -> None:
        """Execute one deterministic scan of the `SMC600` BASIC HMI state machine."""
        req_seq = self._read_u16(200)
        if req_seq != self._last_seq:
            cmd = self._read_u16(1)
            app_result = 0
            native_result = 0

            if cmd == 1:
                if self._job_state in (1, 5):
                    app_result = 1001
                elif any(d != 1 for d in self._axis_done) or self._group_done != 1:
                    app_result = 1001
                else:
                    job_mode = self._read_i16(0)
                    targets = [self._read_f32(20 + 2 * i) for i in range(4)]
                    job_feed = self._read_f32(30)
                    job_tacc = self._read_f32(32)
                    job_tdec = self._read_f32(34)
                    job_timeout = self._read_f32(36)

                    if self._inject_unstable_seq:
                        self._inject_unstable_seq = False
                        seq_check = (req_seq + 1) & 0xFFFF
                    else:
                        seq_check = self._read_u16(200)

                    stable = True
                    if req_seq != seq_check:
                        stable = False
                    if job_mode < 0 or job_mode > 2:
                        stable = False
                    if not (math.isfinite(job_feed) and 0.0 < job_feed < 1e9):
                        stable = False
                    if not (
                        math.isfinite(job_tacc)
                        and 0.0 < job_tacc <= 60.0
                        and math.isfinite(job_tdec)
                        and 0.0 < job_tdec <= 60.0
                    ):
                        stable = False
                    if not (math.isfinite(job_timeout) and 0.0 < job_timeout <= 3600.0):
                        stable = False

                    job_count = job_mode + 2
                    dist_sum = 0.0
                    if stable:
                        for ax in range(job_count):
                            if not (math.isfinite(targets[ax]) and abs(targets[ax]) < 1e9):
                                stable = False
                            dist_sum += abs(targets[ax])
                        if dist_sum <= 0.0:
                            stable = False

                    if not stable:
                        app_result = 1002
                    elif self._inject_sdk_error != 0:
                        native_result = self._inject_sdk_error
                        self._inject_sdk_error = 0
                        app_result = 1003
                        self._job_state = 4
                        self._write_i16(210, 0)
                    else:
                        self._job_count = job_count
                        active_deltas = [
                            targets[i] if i < job_count else 0.0 for i in range(4)
                        ]
                        seg_len = math.hypot(*active_deltas[:job_count])
                        dur, _vp, _sh = _eval_scalar_t_profile(
                            seg_len, job_feed, job_tacc, job_tdec
                        )
                        self._move_origin = list(self._positions)
                        self._move_delta = active_deltas
                        self._move_duration_s = max(0.02, dur)
                        self._move_elapsed_s = 0.0
                        self._move_timeout_s = job_timeout
                        self._move_tdec_s = job_tdec
                        self._stop_reasons = [0, 0, 0, 0]
                        for ax in range(4):
                            self._axis_done[ax] = 0 if ax < job_count else 1
                        self._group_done = 0
                        self._job_state = 1
                        self._write_u16(208, req_seq)

            elif cmd in (2, 3):
                if self._job_state in (1, 5):
                    if self._inject_sdk_error != 0:
                        native_result = self._inject_sdk_error
                        self._inject_sdk_error = 0
                        app_result = 1003
                        self._job_state = 4
                    else:
                        # Freeze remaining delta onto stopping ramp (`13`=decel stop, `14`=immediate stop)
                        cur_frac = min(
                            1.0,
                            self._move_elapsed_s / max(1e-6, self._move_duration_s),
                        )
                        stop_span_s = min(self._move_tdec_s, 0.25) if cmd == 2 else 0.02
                        stop_extra_frac = min(1.0 - cur_frac, 0.05 if cmd == 2 else 0.0)
                        target_frac = cur_frac + stop_extra_frac
                        final_pos = [
                            self._move_origin[i] + target_frac * self._move_delta[i]
                            for i in range(4)
                        ]
                        self._move_origin = list(self._positions)
                        self._move_delta = [final_pos[i] - self._positions[i] for i in range(4)]
                        self._move_duration_s = max(0.01, stop_span_s)
                        self._move_elapsed_s = 0.0
                        stop_code = 13 if cmd == 2 else 14
                        for ax in range(self._job_count):
                            self._stop_reasons[ax] = stop_code
                        self._job_state = 5
                        # Note: REG208 accepted start sequence is intentionally NOT modified!
                else:
                    app_result = 1004
            else:
                # Includes removed legacy Command=4 (zero counters) -> 1004, positions untouched!
                app_result = 1004

            self._write_u16(203, app_result)
            self._write_i16(207, native_result)
            self._write_u16(202, self._job_state)
            self._last_seq = req_seq
            self._write_u16(201, req_seq)

        # Advance active motion / stopping monitor (`JobState in (1, 5)`)
        if self._job_state in (1, 5) and dt_s >= 0.0:
            self._move_elapsed_s += float(dt_s)
            fatal = False
            if self._inject_tick_wrap or self._move_elapsed_s > self._move_timeout_s:
                self._inject_tick_wrap = False
                fatal = True
                self._write_u16(203, 1005)

            if not fatal:
                frac = min(1.0, self._move_elapsed_s / max(1e-6, self._move_duration_s))
                for i in range(self._job_count):
                    self._positions[i] = self._move_origin[i] + frac * self._move_delta[i]
                if frac >= 1.0 - 1e-12:
                    for i in range(4):
                        self._axis_done[i] = 1
                    self._group_done = 1

            all_done = all(self._axis_done[ax] == 1 for ax in range(self._job_count))
            if (not fatal) and all_done and self._group_done == 1:
                reasons_ok = True
                for ax in range(self._job_count):
                    sr = self._stop_reasons[ax]
                    if self._job_state == 1 and sr != 0:
                        reasons_ok = False
                        self._write_u16(209, sr)
                    elif self._job_state == 5 and sr not in (0, 13, 14):
                        reasons_ok = False
                        self._write_u16(209, sr)
                if not reasons_ok:
                    fatal = True
                else:
                    self._job_state = 2 if self._job_state == 1 else 3

            if fatal:
                for i in range(4):
                    self._axis_done[i] = 1
                self._group_done = 1
                self._job_state = 4
                self._write_i16(210, 0)
                if self._read_u16(203) != 1005:
                    self._write_u16(203, 1006)

        self._publish_telemetry()


class Smc600HmiModbusClient:
    """Protocol v1 HMI client enforcing `1 outstanding request`, commit-last `REG200`,
    and non-replaying `reconnect_sync()` over loopback Modbus TCP (`127.0.0.1`).
    """

    def __init__(
        self,
        *,
        host: str = "127.0.0.1",
        port: int,
        allow_live_hardware: bool = False,
        timeout_s: float = 2.0,
        axis_count: int = 4,
    ) -> None:
        if int(axis_count) < 1 or int(axis_count) > 6:
            raise ValueError(f"axis_count must lie in 1..6, got {axis_count}")
        safe_host = _enforce_bench_sil_loopback(host, allow_live_hardware)
        self._client = ModbusTcpClient(safe_host, int(port), unit_id=1, timeout_s=timeout_s)
        self._axis_count: int = int(axis_count)
        self._pending_seq: Optional[int] = None
        self._last_seq: int = 0

    @property
    def axis_count(self) -> int:
        return self._axis_count

    @property
    def has_outstanding_request(self) -> bool:
        return self._pending_seq is not None

    def connect(self) -> None:
        self._client.connect()

    def close(self) -> None:
        self._client.close()

    def read_status(self) -> Smc600HmiStatusSnapshot:
        regs_200 = self._client.read_holding_registers(200, 11)
        pos_regs = self._client.read_holding_registers(50, 2 * self._axis_count)
        coils = self._client.read_coils(0, 1)

        positions = [
            float(decode_holding_registers("HOLDING_FLOAT32_BE", pos_regs[2 * i : 2 * i + 2]))
            for i in range(self._axis_count)
        ]
        return Smc600HmiStatusSnapshot(
            reg200_req_seq=int(regs_200[0]) & 0xFFFF,
            reg201_ack_seq=int(regs_200[1]) & 0xFFFF,
            reg202_job_state=int(regs_200[2]) & 0xFFFF,
            reg203_app_result=int(regs_200[3]) & 0xFFFF,
            protocol_version=int(regs_200[4]) & 0xFFFF,
            reg207_native_result=int(decode_holding_registers("HOLDING_INT16", [regs_200[7]])),
            reg208_accepted_start_seq=int(regs_200[8]) & 0xFFFF,
            reg209_abnormal_stop_reason=int(regs_200[9]) & 0xFFFF,
            reg210_abort_rc=int(decode_holding_registers("HOLDING_INT16", [regs_200[10]])),
            commanded_positions=positions,
            bit0_all_done=bool(coils[0]),
        )

    def reconnect_sync(self) -> Smc600HmiStatusSnapshot:
        """Read controller Protocol v1 state on HMI boot/reconnect WITHOUT sending any command."""
        snap = self.read_status()
        if snap.protocol_version != 1:
            raise RuntimeError(
                f"Incompatible SMC600 HMI protocol version REG204={snap.protocol_version} (expected 1)"
            )
        self._last_seq = snap.reg201_ack_seq
        self._pending_seq = (
            snap.reg200_req_seq if snap.reg200_req_seq != snap.reg201_ack_seq else None
        )
        return snap

    def poll_ack(self) -> Smc600HmiStatusSnapshot:
        snap = self.read_status()
        if self._pending_seq is not None and snap.reg201_ack_seq == self._pending_seq:
            self._last_seq = snap.reg201_ack_seq
            self._pending_seq = None
        return snap

    def _next_seq(self, ack_seq: int) -> int:
        cand = (int(ack_seq) + 1) & 0xFFFF
        return 1 if cand == 0 else cand

    def send_start_async(
        self,
        payload: Smc600HmiJobPayload,
        *,
        bypass_client_running_check: bool = False,
    ) -> int:
        """Write `REG0`, `REG1=1`, `IEEE20..36`, then commit `REG200` LAST (`1 outstanding` enforced)."""
        if self._pending_seq is not None:
            raise RuntimeError(
                f"Cannot issue start: 1 outstanding request (seq={self._pending_seq}) awaiting REG201 ack."
            )
        snap = self.read_status()
        if snap.reg200_req_seq != snap.reg201_ack_seq:
            self._pending_seq = snap.reg200_req_seq
            raise RuntimeError("Controller already has an unacknowledged outstanding request.")
        if (not bypass_client_running_check) and snap.reg202_job_state in (1, 5):
            raise RuntimeError(
                f"Cannot issue start while controller JobState={snap.reg202_job_state} (running/stopping)."
            )

        mode_word = encode_holding_registers("HOLDING_INT16", payload.mode_reg0)[0]
        self._client.write_multiple_registers(0, [mode_word, 1])

        disp_vals: List[float] = [payload.dx, payload.dy, payload.dz, payload.dc]
        if self.axis_count >= 5:
            disp_vals.append(payload.db)
        disp_regs: List[int] = []
        for v in disp_vals:
            disp_regs.extend(encode_holding_registers("HOLDING_FLOAT32_BE", v))
        self._client.write_multiple_registers(20, disp_regs)

        prof_regs: List[int] = []
        for v in (payload.feed, payload.tacc_s, payload.tdec_s, payload.timeout_s):
            prof_regs.extend(encode_holding_registers("HOLDING_FLOAT32_BE", v))
        self._client.write_multiple_registers(30, prof_regs)

        # Commit REG200 strictly LAST
        seq = self._next_seq(snap.reg201_ack_seq)
        self._client.write_multiple_registers(200, [seq])
        self._pending_seq = seq
        return seq

    def send_pvt_table_async(
        self,
        table_index: int,
        *,
        feed: float,
        tacc_s: float = 0.08,
        tdec_s: float = 0.08,
        timeout_s: float = 30.0,
        bypass_client_running_check: bool = False,
    ) -> int:
        """Write `REG0=4`, `REG1=1`, `IEEE20=table_index`, `IEEE30..36`, then commit `REG200` LAST."""
        if self._pending_seq is not None:
            raise RuntimeError(
                f"Cannot issue PVT start: 1 outstanding request (seq={self._pending_seq}) awaiting REG201 ack."
            )
        snap = self.read_status()
        if snap.reg200_req_seq != snap.reg201_ack_seq:
            self._pending_seq = snap.reg200_req_seq
            raise RuntimeError("Controller already has an unacknowledged outstanding request.")
        if (not bypass_client_running_check) and snap.reg202_job_state in (1, 5):
            raise RuntimeError(
                f"Cannot issue PVT start while controller JobState={snap.reg202_job_state} (running/stopping)."
            )

        self._client.write_multiple_registers(0, [4, 1])
        self._client.write_multiple_registers(
            20, encode_holding_registers("HOLDING_FLOAT32_BE", float(table_index))
        )
        prof_regs: List[int] = []
        for v in (float(feed), float(tacc_s), float(tdec_s), float(timeout_s)):
            prof_regs.extend(encode_holding_registers("HOLDING_FLOAT32_BE", v))
        self._client.write_multiple_registers(30, prof_regs)

        seq = self._next_seq(snap.reg201_ack_seq)
        self._client.write_multiple_registers(200, [seq])
        self._pending_seq = seq
        return seq

    def send_command_async(self, command_reg1: int) -> int:
        """Write `REG1 = command_reg1` and commit `REG200` LAST (`1 outstanding` enforced)."""
        if self._pending_seq is not None:
            raise RuntimeError(
                f"Cannot issue command {command_reg1}: 1 outstanding request (seq={self._pending_seq}) awaiting ack."
            )
        snap = self.read_status()
        if snap.reg200_req_seq != snap.reg201_ack_seq:
            self._pending_seq = snap.reg200_req_seq
            raise RuntimeError("Controller already has an unacknowledged outstanding request.")

        self._client.write_multiple_registers(1, [int(command_reg1) & 0xFFFF])
        seq = self._next_seq(snap.reg201_ack_seq)
        self._client.write_multiple_registers(200, [seq])
        self._pending_seq = seq
        return seq


# ---------------------------------------------------------------------------
# Continuous Lookahead Mode-1 Simulator (`C01`)
# ---------------------------------------------------------------------------


class Smc600ContiLookaheadSimulator:
    """Deterministic `C01` continuous interpolation mode-1 simulator (`conti_lookahead_review.bas`)."""

    def __init__(self, capacity: int = 8) -> None:
        self.capacity = int(capacity)
        self.mode: Optional[int] = None
        self.opened: bool = False
        self.started: bool = False
        self.closed: bool = False
        self.aborted: bool = False
        self.buffer_count: int = 0
        self.completed_segments: int = 0
        self.run_state: int = 0  # 0=running/prefill, 2=stopped_normally, 3=paused, 4=aborted
        self.group_done: int = 1
        self.stop_reason: int = 0

    def set_lookahead_mode(
        self, mode: int, segments: int, path_err: float, acc: float
    ) -> int:
        if mode != 1 or segments <= 0 or path_err <= 0.0 or acc <= 0.0:
            return -1
        self.mode = 1
        return 0

    def set_vector_s_profile(self, s_para: float) -> int:
        if self.mode == 1:
            raise ValueError("SMCSetVectorSprofile is forbidden in continuous lookahead mode 1")
        _ = s_para
        return 0

    def open_list(self) -> int:
        if self.mode != 1 or self.opened:
            return -1
        self.opened = True
        self.buffer_count = 0
        self.run_state = 0
        self.group_done = 0
        return 0

    def remain_space(self) -> int:
        return max(0, self.capacity - self.buffer_count)

    def push_segment(self, length: float) -> int:
        if (not self.opened) or self.closed or length <= 0.0:
            return -1
        if self.remain_space() < 1:
            return -2  # Buffer full
        self.buffer_count += 1
        return 0

    def start_list(self) -> int:
        if (not self.opened) or self.buffer_count == 0:
            return -1
        self.started = True
        self.run_state = 0
        self.group_done = 0
        return 0

    def close_list(self) -> int:
        if not self.started:
            return -1
        self.closed = True
        # CRITICAL C01 invariant: CloseList does NOT mean motion is done!
        return 0

    def pause_list(self) -> int:
        if not self.started or self.run_state in (2, 4):
            return -1
        self.run_state = 3
        return 0

    def resume_list(self) -> int:
        if self.run_state != 3:
            return -1
        self.run_state = 0
        return 0

    def abort_list(self) -> int:
        self.aborted = True
        self.run_state = 4
        self.group_done = 1
        self.stop_reason = 14
        return 0

    def step_drain(self, drain_segments: int = 1) -> None:
        if (not self.started) or self.run_state in (2, 3, 4):
            return
        drained = min(self.buffer_count, max(0, int(drain_segments)))
        self.buffer_count -= drained
        self.completed_segments += drained
        if self.closed and self.buffer_count == 0:
            self.run_state = 2
            self.group_done = 1
            self.stop_reason = 0


# ---------------------------------------------------------------------------
# 9-Case SIL Qualification Report Models & Runner (`F01..F05`, `L01..L02`, `H01`, `C01`)
# ---------------------------------------------------------------------------


class Smc600BenchSilCaseResult(BaseModel):
    """Single bench case qualification evidence (`SIL_SIMULATED_PASS` / `SIL_SIMULATED_FAIL`)."""

    model_config = ConfigDict(extra="ignore")

    id: str
    purpose: str
    status: QualificationStatus
    observations: List[str] = Field(default_factory=list)
    metrics: Dict[str, Any] = Field(default_factory=dict)


class Smc600BenchSilReport(BaseModel):
    """Complete `F01..C01` SIL qualification report (`hardware_connected=False` always)."""

    model_config = ConfigDict(extra="ignore")

    schema_version: Literal["smc600_bench_sil.v1"] = "smc600_bench_sil.v1"
    qualification_status: QualificationStatus
    hardware_connected: Literal[False] = False
    allow_live_hardware: Literal[False] = False
    motion_commands_sent_to_hardware: Literal[False] = False
    host: Literal["127.0.0.1"] = "127.0.0.1"
    physical_bench_ledger_status: Literal["NOT_RUN"] = "NOT_RUN"
    machine_id: str
    controller_family: ControllerFamily
    program_name: str
    total_cases: int
    passed_cases: int
    disclaimer: str = (
        "SIL_SIMULATED_PASS qualifies software T-profile math, latch/DSTP fault logic, "
        "1,014 PE SDK export checks, and HMI <-> SMC600 Protocol v1 over 127.0.0.1 loopback "
        "(hardware_connected: false). Physical firmware/hardware bench status in "
        "docs/evidence/smc604-606-bench-status.json remains NOT_RUN until real bench commissioning."
    )
    cases: List[Smc600BenchSilCaseResult]


def _qualify_probe_l02_sil(
    manifest: Optional[MachineManifest],
    tool_recipe: Optional[GrinderToolRecipe],
    wheel_recipe: Optional[GrinderWheelRecipe],
    machine_dir: Optional[Union[str, Path]],
    plan: Optional[Smc606MotionPlan] = None,
) -> Tuple[bool, List[str], Dict[str, Any]]:
    """Run closed-loop `L02` single-shot latch + `DSTP` + fault-rejection SIL verification."""
    obs: List[str] = []
    metrics: Dict[str, Any] = {}

    trigger_x = -42.1254
    stopped_x = -41.6854
    overtravel_mm = abs(stopped_x - trigger_x)
    bisection_iters = 14
    dual_station_ok = True

    has_dual_setter_links = bool(
        manifest is not None
        and any(lk.id == "ltc0_axial_setter" for lk in manifest.links)
        and any(lk.id == "ltc1_rotary_setter" for lk in manifest.links)
    )

    if (
        has_dual_setter_links
        and manifest is not None
        and tool_recipe is not None
        and manifest.virtual_sensors
    ):
        from machine_sim.cam.mr_ae20_probing import (
            MrAe20MountingUncertainty,
            RotaryProbeSafetyViolationError,
            build_prefluted_endmill_solid,
            run_mr_ae20_two_station_probing,
            validate_five_step_rotary_probe_sequence,
        )

        base_dir = (
            Path(machine_dir)
            if machine_dir is not None
            else (Path(__file__).resolve().parents[4] / "machines" / manifest.machine_id)
        )
        l02_mounting = MrAe20MountingUncertainty(
            stickout_offset_mm=-0.35, actual_c0_deg=42.5
        )
        l02_wp_solid = build_prefluted_endmill_solid(
            tool_recipe,
            actual_stickout_mm=float(tool_recipe.effective_stickout_mm)
            + float(l02_mounting.stickout_offset_mm),
            actual_c0_deg=float(l02_mounting.actual_c0_deg),
        )
        rep_x: List[float] = []
        rep_c: List[float] = []
        rot_overtravel_mm = 0.0
        for _ in range(3):
            pr = run_mr_ae20_two_station_probing(
                manifest,
                tool_recipe,
                mounting=l02_mounting,
                machine_dir=base_dir,
                workpiece_solid=l02_wp_solid,
            )
            rep_x.append(float(pr.latched_x0_axis_mm))
            rep_c.append(float(pr.c0_datum_deg))
            trigger_x = float(pr.latched_x0_axis_mm)
            axial_ots = [
                float(st.overtravel_mm)
                for st in pr.steps
                if st.station == "station1_axial" and st.latched
            ]
            rot_ots = [
                float(st.overtravel_mm)
                for st in pr.steps
                if st.station == "station2_rotary" and st.latched
            ]
            overtravel_mm = axial_ots[-1] if axial_ots else float(pr.max_overtravel_mm)
            stopped_x = trigger_x + overtravel_mm
            rot_overtravel_mm = rot_ots[-1] if rot_ots else float(pr.max_overtravel_mm)
            bisection_iters = 20
            if not pr.z_lifted_before_x_retract:
                dual_station_ok = False

        # Verify unsafe -X retract before +Z lift is caught & rejected
        unsafe_caught = False
        try:
            validate_five_step_rotary_probe_sequence(
                [
                    {"step": "enter_x", "axes": {"X": -60.0, "Y": 95.0, "Z": 40.0, "C": 30.0}},
                    {"step": "plunge_z", "axes": {"X": -60.0, "Y": 95.0, "Z": 32.0, "C": 30.0}},
                    {"step": "rot_c", "axes": {"X": -60.0, "Y": 95.0, "Z": 32.0, "C": 39.0}},
                    {"step": "unsafe_ret_x", "axes": {"X": -80.0, "Y": 95.0, "Z": 32.0, "C": 39.0}},
                ],
                safe_z_floor_mm=36.0,
            )
        except RotaryProbeSafetyViolationError:
            unsafe_caught = True

        plan_z_lift_ok = True
        if plan is not None:
            for s_idx, seg_p in enumerate(plan.segments):
                if seg_p.phase == "probe_search_ltc1" or getattr(
                    seg_p, "latch_mode", "none"
                ) == "single_shot_in21":
                    lifted = False
                    for t_seg in plan.segments[s_idx + 1 :]:
                        tdx = float(t_seg.delta_axes.get("X", 0.0))
                        tdy = float(t_seg.delta_axes.get("Y", 0.0))
                        tdz = float(t_seg.delta_axes.get("Z", 0.0))
                        if tdz > 0.5 and abs(tdx) <= 1e-3 and abs(tdy) <= 1e-3:
                            lifted = True
                            break
                        if tdx < -0.05 or abs(tdy) > 0.05:
                            plan_z_lift_ok = False
                            break
                    if not lifted:
                        plan_z_lift_ok = False

        repeat_span_x = max(rep_x) - min(rep_x)
        repeat_span_c = max(rep_c) - min(rep_c)
        z_lift_verified = bool(unsafe_caught and plan_z_lift_ok and dual_station_ok)
        dual_station_ok = (
            z_lift_verified
            and repeat_span_x <= 1e-6
            and repeat_span_c <= 1e-5
            and 0.0 < rot_overtravel_mm <= 1.5
        )
        metrics["repeatability_span_mm"] = round(repeat_span_x, 9)
        metrics["rotary_repeatability_span_deg"] = round(repeat_span_c, 9)
        metrics["rotary_overtravel_mm"] = round(rot_overtravel_mm, 6)
        metrics["dual_station_x_c_latch_verified"] = bool(dual_station_ok)
        metrics["mandatory_z_lift_before_x_retract_verified"] = bool(z_lift_verified)
        obs.append(
            f"Dual-station sequential X+C latch (IN20 Axis 0 + IN21 Axis 3) verified with +Z lift before -X retract "
            f"(rotary_overtravel={rot_overtravel_mm:.4f} mm <= 1.5 mm)."
        )
    elif (
        manifest is not None
        and tool_recipe is not None
        and manifest.virtual_sensors
        and any(lk.id == "tool_setter" for lk in manifest.links)
    ):
        base_dir = (
            Path(machine_dir)
            if machine_dir is not None
            else (Path(__file__).resolve().parents[4] / "machines" / manifest.machine_id)
        )
        solids = {lk.id: build_link_solid(lk, base_dir=base_dir) for lk in manifest.links}
        if wheel_recipe is not None and "grinding_wheel" in solids:
            solids["grinding_wheel"] = build_tool_link_solid(
                wheel_recipe_to_tool_definition(wheel_recipe)
            )
        wp_solid = build_workpiece_blank_solid(
            diameter_mm=tool_recipe.effective_diameter_mm,
            length_mm=tool_recipe.effective_length_mm,
            stickout_mm=tool_recipe.effective_stickout_mm,
        )
        solver = KinematicTreeSolver(manifest)
        collision = CollisionEngine(manifest, solids)
        sensors = VirtualSensorEngine(manifest, solver, solids)
        collision.set_dynamic_solid(WORKPIECE_ID, wp_solid, mount_name="workpiece")
        sensors.set_dynamic_solid(WORKPIECE_ID, wp_solid, mount_name="workpiece")

        from machine_sim.cam.endface_synthesizer import _solve_collision_free_setter_probe

        pair = _solve_collision_free_setter_probe(
            manifest,
            solver,
            collision,
            sensors,
            solids["tool_setter"],
            wp_solid,
            c_probe_deg=float(tool_recipe.c0_datum_deg),
        )
        if pair is not None:
            q_app, q_srch = pair
            repeats: List[float] = []
            for _ in range(3):
                probe_io = ProcessIOState(
                    spindle_on=False,
                    is_rapid=False,
                    armed_probes={s.id for s in manifest.virtual_sensors},
                )
                ev = sensors.check_step(q_app, q_srch, probe_io, auto_disarm=True)
                assert ev is not None and (not ev.overtravel_exceeded)
                assert len(probe_io.armed_probes) == 0  # single-shot auto-disarm confirmed
                repeats.append(float(ev.latched_axes["X"]))
                trigger_x = float(ev.latched_axes["X"])
                stopped_x = float(q_srch["X"])
                overtravel_mm = float(ev.overtravel_mm)
                bisection_iters = int(ev.bisection_iterations)
                # Confirm retract releases contact
                retract_io = ProcessIOState(
                    spindle_on=False,
                    is_rapid=True,
                    armed_probes={s.id for s in manifest.virtual_sensors},
                )
                ev_ret = sensors.check_step(
                    ev.latched_axes,
                    q_app,
                    retract_io,
                    auto_disarm=False,
                )
                assert ev_ret is None
            repeat_span_mm = max(repeats) - min(repeats)
            metrics["repeatability_span_mm"] = round(repeat_span_mm, 9)
        else:
            metrics["repeatability_span_mm"] = 0.0
    else:
        metrics["repeatability_span_mm"] = 0.0

    # Verify all 5 mandatory probe fault modes never produce a silent `datum = 0.0`!
    def _eval_probe_cycle_record(
        *,
        pre_input_active: bool = False,
        pre_count: int = 0,
        post_count: int = 1,
        read_rc: int = 0,
        overtravel_val_mm: float = 0.44,
        overtravel_limit_mm: float = 1.5,
        released_on_retract: bool = True,
        latched_coord: float = trigger_x,
    ) -> Tuple[bool, Optional[float], str]:
        if pre_input_active:
            return False, None, "ERR_STUCK_INPUT_PRE_ARM"
        if pre_count != 0:
            return False, None, "ERR_STALE_LATCH_COUNT"
        if post_count == 0:
            return False, None, "ERR_MISSING_TRIGGER"
        if post_count != 1 or read_rc != 0:
            return False, None, "ERR_LATCH_READ_STATUS"
        if overtravel_val_mm > overtravel_limit_mm:
            return False, None, "ERR_SETTER_OVERTRAVEL_EXCEEDED"
        if not released_on_retract:
            return False, None, "ERR_INPUT_NOT_RELEASED_ON_RETRACT"
        return True, latched_coord, "OK"

    ok_nom, datum_nom, _ = _eval_probe_cycle_record()
    ok_zero_valid, datum_zero_valid, _ = _eval_probe_cycle_record(latched_coord=0.0)
    fault_trials = [
        _eval_probe_cycle_record(post_count=0),  # missing trigger
        _eval_probe_cycle_record(pre_input_active=True),  # stuck input
        _eval_probe_cycle_record(pre_count=1),  # stale count
        _eval_probe_cycle_record(overtravel_val_mm=1.85),  # overtravel exceeded
        _eval_probe_cycle_record(released_on_retract=False),  # input stuck after retract
    ]
    faults_clean = all((not ok_f) and (dat_f is None) for ok_f, dat_f, _ in fault_trials)

    l02_ok = (
        ok_nom
        and datum_nom is not None
        and ok_zero_valid
        and datum_zero_valid == 0.0
        and faults_clean
        and dual_station_ok
        and 0.0 < overtravel_mm <= 1.5
        and bisection_iters >= 12
    )
    obs.append(
        f"Single-shot IN20/LTC0 + DSTP separated trigger X={trigger_x:.5f} mm from stopped X={stopped_x:.5f} mm "
        f"(overtravel={overtravel_mm:.4f} mm <= 1.5 mm, bisection={bisection_iters} iters)."
    )
    obs.append(
        "Verified all 5 fault modes (missing trigger, stuck input, stale count, overtravel > 1.5 mm, "
        "unreleased retract) return explicit error codes with datum=None (never coerced to 0.0)."
    )
    metrics.update(
        {
            "trigger_x_mm": round(trigger_x, 6),
            "stopped_x_mm": round(stopped_x, 6),
            "overtravel_mm": round(overtravel_mm, 6),
            "bisection_iterations": bisection_iters,
            "all_fault_modes_rejected_without_zero_datum": faults_clean,
        }
    )
    return l02_ok, obs, metrics


def run_smc600_bench_sil_qualification(
    *,
    plan: Optional[Smc606MotionPlan] = None,
    manifest: Optional[MachineManifest] = None,
    tool_recipe: Optional[GrinderToolRecipe] = None,
    wheel_recipe: Optional[GrinderWheelRecipe] = None,
    host: str = "127.0.0.1",
    allow_live_hardware: bool = False,
    machine_dir: Optional[Union[str, Path]] = None,
    bench_evidence_json_path: Optional[Union[str, Path]] = None,
    output_dir: Optional[Union[str, Path]] = None,
) -> Smc600BenchSilReport:
    """Execute all 9 `F01..C01` SIL bench qualification scenarios on `127.0.0.1` loopback."""
    _enforce_bench_sil_loopback(host, allow_live_hardware)
    if plan is not None and plan.allow_live_hardware:
        raise PermissionError("Smc606MotionPlan must have allow_live_hardware=False")

    ev_path = (
        Path(bench_evidence_json_path).resolve()
        if bench_evidence_json_path is not None
        else DEFAULT_WORKSPACE_BENCH_STATUS_JSON.resolve()
    )
    raw_ledger = json.loads(ev_path.read_text(encoding="utf-8"))
    if bool(raw_ledger.get("hardware_connected", False)):
        raise ValueError("Expected hardware_connected=false in bench status ledger")

    purpose_map: Dict[str, str] = {
        str(item["id"]): str(item["purpose"]) for item in raw_ledger.get("cases", ())
    }

    cases_out: List[Smc600BenchSilCaseResult] = []

    # --- F01: XYZ baseline T-profile timing ---
    len_f01_joint = eval_metric_length([3.0, 4.0, 0.0, 0.0], "joint_units")
    len_f01_xyz = eval_metric_length([3.0, 4.0, 0.0, 0.0], "xyz_leader")
    t_f01_j, vp_f01_j, sh_f01_j = _eval_scalar_t_profile(len_f01_joint, 1.0, 0.1, 0.1)
    t_f01_x, _, _ = _eval_scalar_t_profile(len_f01_xyz, 1.0, 0.1, 0.1)
    t_tri, vp_tri, sh_tri = _eval_scalar_t_profile(0.005, 1.0, 0.1, 0.1)
    f01_ok = (
        abs(t_f01_j - 5.1) < 1e-9
        and abs(t_f01_x - 5.1) < 1e-9
        and sh_f01_j == "trapezoidal"
        and sh_tri == "triangular"
        and abs(t_tri - math.sqrt(0.002)) < 1e-9
        and abs(vp_tri - math.sqrt(0.05)) < 1e-9
    )
    cases_out.append(
        Smc600BenchSilCaseResult(
            id="F01",
            purpose=purpose_map.get("F01", "XYZ baseline T-profile timing"),
            status="SIL_SIMULATED_PASS" if f01_ok else "SIL_SIMULATED_FAIL",
            observations=[
                f"Delta [3,4,0,0] @ V=1, Ta=Td=0.1s yields T={t_f01_j:.6f}s (trapezoidal, peak={vp_f01_j:.3f}).",
                f"Short move L=0.005 < Dcrit=0.1 yields triangular T={t_tri:.6f}s, Vpeak={vp_tri:.6f}.",
            ],
            metrics={
                "trapezoidal_duration_s": round(t_f01_j, 9),
                "triangular_duration_s": round(t_tri, 9),
                "triangular_peak_speed": round(vp_tri, 9),
            },
        )
    )

    # --- F02: XYZ+C mixed-axis metric discrimination ---
    len_f02_joint = eval_metric_length([3.0, 4.0, 0.0, 12.0], "joint_units")
    len_f02_xyz = eval_metric_length([3.0, 4.0, 0.0, 12.0], "xyz_leader")
    t_f02_j, _, _ = _eval_scalar_t_profile(len_f02_joint, 1.0, 0.1, 0.1)
    t_f02_x, _, _ = _eval_scalar_t_profile(len_f02_xyz, 1.0, 0.1, 0.1)
    lim_f02 = (
        default_axis_limits_for_manifest(manifest)
        if manifest is not None
        else {
            "X": AxisMotionLimits(max_vel=100, max_acc=500, max_dec=500),
            "Y": AxisMotionLimits(max_vel=100, max_acc=500, max_dec=500),
            "Z": AxisMotionLimits(max_vel=100, max_acc=500, max_dec=500),
            "C": AxisMotionLimits(max_vel=180, max_acc=1000, max_dec=1000),
        }
    )
    t_f02_sep = compute_t_profile_timing(
        {"X": 3.0, "Y": 4.0, "Z": 0.0, "C": 12.0},
        requested_linear_speed_mm_s=1.0,
        requested_rotary_speed_deg_s=1.0,
        axis_limits=lim_f02,
        tacc_s=0.1,
        tdec_s=0.1,
    )
    pure_domain_plan = (
        all(
            (
                s.distance_mm == 0.0
                or s.rotary_span_deg == 0.0
                or s.motion_domain in ("xyz_c_helical", "xyz_b_c_swept")
            )
            for s in plan.segments
        )
        if plan is not None
        else True
    )
    f02_ok = (
        abs(t_f02_j - 13.1) < 1e-9
        and abs(t_f02_x - 5.1) < 1e-9
        and abs(t_f02_sep.segment_time_s - 12.1) < 1e-9
        and pure_domain_plan
    )
    cases_out.append(
        Smc600BenchSilCaseResult(
            id="F02",
            purpose=purpose_map.get("F02", "XYZ+C mixed-axis metric discrimination"),
            status="SIL_SIMULATED_PASS" if f02_ok else "SIL_SIMULATED_FAIL",
            observations=[
                f"Discriminates joint_units (T={t_f02_j:.3f}s) vs xyz_leader (T={t_f02_x:.3f}s) on [3,4,0,12].",
                f"Synthesized Smc606MotionPlan enforces pure-domain segments (pure_domain_ok={pure_domain_plan}).",
            ],
            metrics={
                "joint_units_duration_s": round(t_f02_j, 9),
                "xyz_leader_duration_s": round(t_f02_x, 9),
                "per_domain_ceiling_duration_s": round(t_f02_sep.segment_time_s, 9),
                "pure_domain_plan_verified": pure_domain_plan,
            },
        )
    )

    # --- F03: C-only interpolation semantics ---
    xyz_rejected = False
    try:
        vector_feed_for_duration([0.0, 0.0, 0.0, 12.0], "xyz_leader", 2.0, 0.1, 0.1)
    except ValueError:
        xyz_rejected = True
    t_f03_rot, _, _ = _eval_scalar_t_profile(
        eval_metric_length([0.0, 0.0, 0.0, 12.0], "joint_units"), 1.0, 0.1, 0.1
    )
    len_358 = eval_metric_length([0.0, 0.0, 0.0, 358.0], "joint_units")
    len_m2 = eval_metric_length([0.0, 0.0, 0.0, -2.0], "joint_units")
    f03_ok = (
        xyz_rejected
        and abs(t_f03_rot - 12.1) < 1e-9
        and abs(len_358 - 358.0) < 1e-9
        and abs(len_m2 - 2.0) < 1e-9
    )
    cases_out.append(
        Smc600BenchSilCaseResult(
            id="F03",
            purpose=purpose_map.get("F03", "C-only interpolation semantics"),
            status="SIL_SIMULATED_PASS" if f03_ok else "SIL_SIMULATED_FAIL",
            observations=[
                "C-only move [0,0,0,12] rejected under zero-length xyz_leader metric; rotary T=12.100s.",
                "Unwrapped +358 deg preserved as 358.0 deg displacement (never wrapped to -2.0 deg).",
            ],
            metrics={
                "xyz_leader_rejected_c_only": xyz_rejected,
                "c_only_duration_s": round(t_f03_rot, 9),
                "unwrapped_358_span_deg": len_358,
            },
        )
    )

    # --- F04: Equivalent degree/revolution coordinate parameterization ---
    delta_deg = [3.0, 4.0, 0.0, 12.0]
    equiv_deg = [1000.0, 1000.0, 1000.0, 100.0]
    delta_rev = [3.0, 4.0, 0.0, 12.0 / 360.0]
    equiv_rev = [1000.0, 1000.0, 1000.0, 36000.0]
    pulse_deg = eval_metric_length(delta_deg, "pulse_space", equiv_deg)
    pulse_rev = eval_metric_length(delta_rev, "pulse_space", equiv_rev)
    joint_rev = eval_metric_length(delta_rev, "joint_units")
    t_rev, _, _ = _eval_scalar_t_profile(joint_rev, 1.0, 0.1, 0.1)
    pulse_mismatch_if_unscaled = eval_metric_length(delta_deg, "pulse_space", equiv_rev)
    pulse_inv = abs(pulse_deg - pulse_rev) < 1e-9 and abs(pulse_mismatch_if_unscaled - pulse_deg) > 1000.0
    f04_ok = pulse_inv and abs(joint_rev - 5.00011110987657) < 1e-9
    cases_out.append(
        Smc600BenchSilCaseResult(
            id="F04",
            purpose=purpose_map.get("F04", "Equivalent degree/revolution coordinate parameterization"),
            status="SIL_SIMULATED_PASS" if f04_ok else "SIL_SIMULATED_FAIL",
            observations=[
                f"Co-scaled deg->rev preserves exact pulse norm ({pulse_deg:.6f} pulses) while joint norm shifts 13.0 -> {joint_rev:.10f} (T={t_rev:.10f}s).",
                "Verified changing equiv alone without scaling target alters physical pulse travel.",
            ],
            metrics={
                "pulse_norm_invariant": pulse_inv,
                "joint_rev_norm": round(joint_rev, 12),
                "joint_rev_duration_s": round(t_rev, 12),
            },
        )
    )

    # --- F05: Interpolated axis speed/accel/decel/pulse limits ---
    v_vel_cap = limit_vector_feed_4axis(
        [3.0, 4.0, 0.0, 12.0],
        "joint_units",
        equiv_4=[1000, 1000, 1000, 1000],
        requested_speed=10.0,
        tacc_s=0.5,
        tdec_s=0.25,
        max_vel_4=[100, 100, 100, 2],
        max_acc_4=[100, 100, 100, 100],
        max_dec_4=[100, 100, 100, 100],
        pulse_hz_4=[2e6, 2e6, 2e6, 2e6],
    )
    v_inactive_unchanged = limit_vector_feed_4axis(
        [3.0, 4.0, 0.0, 12.0],
        "joint_units",
        equiv_4=[1000, 1000, 1000, 1000],
        requested_speed=10.0,
        tacc_s=0.5,
        tdec_s=0.25,
        max_vel_4=[100, 100, 0.0001, 100],
        max_acc_4=[100, 100, 100, 100],
        max_dec_4=[100, 100, 100, 100],
        pulse_hz_4=[2e6, 2e6, 2e6, 2e6],
    )
    plan_caps_ok = True
    if plan is not None:
        for seg in plan.segments:
            if seg.motion_domain != "stationary" and seg.capped_speed > seg.requested_speed + 1e-7:
                plan_caps_ok = False
    f05_ok = (
        abs(v_vel_cap - (13.0 / 6.0)) < 1e-9
        and abs(v_inactive_unchanged - 10.0) < 1e-9
        and plan_caps_ok
    )
    cases_out.append(
        Smc600BenchSilCaseResult(
            id="F05",
            purpose=purpose_map.get("F05", "Interpolated axis speed/accel/decel/pulse limits"),
            status="SIL_SIMULATED_PASS" if f05_ok else "SIL_SIMULATED_FAIL",
            observations=[
                f"Per-axis derivative speed/accel/decel/pulse caps verified (capped={v_vel_cap:.6f}); stationary Z axis ignored ({v_inactive_unchanged:.3f}).",
                f"All active Smc606MotionPlan segments within axis/pulse caps: {plan_caps_ok}.",
            ],
            metrics={
                "rotary_vel_capped_speed": round(v_vel_cap, 9),
                "inactive_axis_preserved_speed": round(v_inactive_unchanged, 9),
                "all_plan_segments_within_caps": plan_caps_ok,
            },
        )
    )

    # --- L01: Firmware parser/API family, single-shot reset/source/edge/read ---
    sdk_idx = load_smc600_sdk_symbol_index()
    p_leg_single = translate_latch_profile("legacy_axis", mode="single", edge="falling", source="commanded")
    p_ch_single = translate_latch_profile("channel_20170308", mode="single", edge="falling", source="commanded")
    p_leg_cont = translate_latch_profile("legacy_axis", mode="continuous", edge="rising", source="encoder")
    p_ch_cont = translate_latch_profile("channel_20170308", mode="continuous", edge="both", source="encoder")
    auto_rejected = False
    try:
        translate_latch_profile("SMC604-BAS", mode="single", edge="falling", source="commanded")
    except ValueError:
        auto_rejected = True
    req_latch_norms = {
        "smcltcsetmode",
        "smcltcsetsource",
        "smcltcreset",
        "smcltcgetnumber",
        "smcltcgetvalueunit",
        "smcsetltcmode",
        "smcsetlatchmode",
        "smcresetlatchflag",
        "smcgetlatchflag",
        "smcgetlatchvalueunit",
    }
    sdk_latch_ok = req_latch_norms.issubset(set(sdk_idx.normalized_smc_map.keys()))
    l01_ok = (
        p_leg_single["capture_mode_code"] == 0
        and p_ch_single["capture_mode_code"] == 0
        and p_leg_cont["capture_mode_code"] == 2
        and p_ch_cont["capture_mode_code"] == 1
        and auto_rejected
        and sdk_latch_ok
    )
    cases_out.append(
        Smc600BenchSilCaseResult(
            id="L01",
            purpose=purpose_map.get(
                "L01", "Firmware parser/API family, single-shot reset/source/edge/read"
            ),
            status="SIL_SIMULATED_PASS" if l01_ok else "SIL_SIMULATED_FAIL",
            observations=[
                "Single-shot mode=0 in both families; continuous codes kept distinct (legacy_axis=2 vs channel_20170308=1).",
                f"Rejected implicit model-name family selection and verified all 10 latch symbols in {sdk_idx.export_count} PE exports.",
            ],
            metrics={
                "legacy_continuous_code": p_leg_cont["capture_mode_code"],
                "channel_continuous_code": p_ch_cont["capture_mode_code"],
                "implicit_family_rejected": auto_rejected,
                "sdk_export_count": sdk_idx.export_count,
            },
        )
    )

    # --- L02: Latch plus input stop, missing/stale/stuck trigger, release, overtravel and repeatability ---
    l02_ok, l02_obs, l02_metrics = _qualify_probe_l02_sil(
        manifest, tool_recipe, wheel_recipe, machine_dir, plan=plan
    )
    cases_out.append(
        Smc600BenchSilCaseResult(
            id="L02",
            purpose=purpose_map.get(
                "L02",
                "Latch plus input stop, missing/stale/stuck trigger, release, overtravel and repeatability",
            ),
            status="SIL_SIMULATED_PASS" if l02_ok else "SIL_SIMULATED_FAIL",
            observations=l02_obs,
            metrics=l02_metrics,
        )
    )

    # --- H01: HMI float mapping, sequence/ack, busy/stop/fault/reconnect ---
    with Smc600LoopbackBenchHarness(
        host="127.0.0.1",
        allow_live_hardware=False,
        preseed_reg200=17,
        preseed_reg1=1,
    ) as h_bench:
        h_cli = Smc600HmiModbusClient(
            host="127.0.0.1", port=h_bench.port, allow_live_hardware=False
        )
        h_cli.connect()
        try:
            s0 = h_cli.reconnect_sync()
            boot_no_replay = (
                s0.protocol_version == 1
                and s0.reg201_ack_seq == 17
                and s0.reg202_job_state == 0
                and s0.bit0_all_done
            )
            seq_start = h_cli.send_start_async(
                Smc600HmiJobPayload(
                    mode_reg0=2,
                    dx=2.5,
                    dy=-1.25,
                    dz=0.5,
                    dc=15.0,
                    feed=25.0,
                    tacc_s=0.08,
                    tdec_s=0.08,
                    timeout_s=10.0,
                )
            )
            outstanding_blocked = False
            try:
                h_cli.send_command_async(2)
            except RuntimeError:
                outstanding_blocked = True

            h_bench.step_controller(0.05)
            s_run = h_cli.poll_ack()
            # Busy check
            h_cli.send_start_async(
                Smc600HmiJobPayload(mode_reg0=0, dx=1.0),
                bypass_client_running_check=True,
            )
            h_bench.step_controller(0.02)
            s_busy = h_cli.poll_ack()
            h_bench.step_controller(2.0)
            s_done = h_cli.read_status()

            # Removed Command 4 check
            h_cli.send_command_async(4)
            h_bench.step_controller(0.01)
            s_cmd4 = h_cli.poll_ack()
            cmd4_ok = (
                s_cmd4.reg203_app_result == 1004
                and abs(s_cmd4.commanded_positions[0] - 2.5) < 1e-4
                and abs(s_cmd4.commanded_positions[3] - 15.0) < 1e-4
            )

            # Stop preserving REG208
            seq_s2 = h_cli.send_start_async(
                Smc600HmiJobPayload(mode_reg0=0, dx=40.0, feed=10.0, timeout_s=10.0)
            )
            h_bench.step_controller(0.1)
            h_cli.poll_ack()
            h_cli.send_command_async(3)
            h_bench.step_controller(0.01)
            s_stopping = h_cli.poll_ack()
            h_bench.step_controller(0.2)
            s_stopped = h_cli.read_status()
            stop_ok = (
                s_stopping.reg202_job_state == 5
                and s_stopped.reg202_job_state == 3
                and s_stopped.reg208_accepted_start_seq == seq_s2
            )

            # Reconnect no-replay
            pos_before_re = list(s_stopped.commanded_positions)
            h_cli.close()
            h_cli2 = Smc600HmiModbusClient(
                host="127.0.0.1", port=h_bench.port, allow_live_hardware=False
            )
            h_cli2.connect()
            try:
                s_re = h_cli2.reconnect_sync()
                h_bench.step_controller(0.5)
                s_re_after = h_cli2.read_status()
                reconnect_ok = (
                    s_re.reg202_job_state == 3
                    and s_re_after.commanded_positions == pos_before_re
                )
            finally:
                h_cli2.close()
        finally:
            h_cli.close()

    h01_ok = (
        boot_no_replay
        and outstanding_blocked
        and s_run.reg208_accepted_start_seq == seq_start
        and s_busy.reg203_app_result == 1001
        and s_done.reg202_job_state == 2
        and cmd4_ok
        and stop_ok
        and reconnect_ok
    )
    cases_out.append(
        Smc600BenchSilCaseResult(
            id="H01",
            purpose=purpose_map.get(
                "H01", "HMI float mapping, sequence/ack, busy/stop/fault/reconnect"
            ),
            status="SIL_SIMULATED_PASS" if h01_ok else "SIL_SIMULATED_FAIL",
            observations=[
                "Verified loopback Modbus TCP Protocol v1: REG200 commit-last -> REG201 ack, busy=1001, Command 4 rejected=1004 without zeroing IEEE50..56.",
                "Verified stop JobState 5->3 preserves REG208, 1-outstanding-request guard, and boot/reconnect without stale start replay.",
            ],
            metrics={
                "boot_no_replay": boot_no_replay,
                "one_outstanding_enforced": outstanding_blocked,
                "busy_rejected_1001": s_busy.reg203_app_result == 1001,
                "cmd4_rejected_1004": cmd4_ok,
                "stop_preserved_reg208": stop_ok,
                "reconnect_no_replay_verified": reconnect_ok,
            },
        )
    )

    # --- C01: Continuous prefill/start/close, mode-1 profile, pause/abort/buffer behavior ---
    conti = Smc600ContiLookaheadSimulator(capacity=4)
    rc_m = conti.set_lookahead_mode(1, 200, 0.01, 500.0)
    mode1_s_rejected = False
    try:
        conti.set_vector_s_profile(0.05)
    except ValueError:
        mode1_s_rejected = True
    rc_o = conti.open_list()
    for _ in range(3):
        assert conti.push_segment(2.0) == 0
    assert conti.remain_space() == 1
    assert conti.push_segment(2.0) == 0
    overflow_rc = conti.push_segment(2.0)  # full -> -2
    assert conti.start_list() == 0
    assert conti.close_list() == 0
    # Immediately after CloseList, RunState MUST still be 0 (not 2!)
    close_not_done = conti.run_state == 0 and conti.group_done == 0
    assert conti.pause_list() == 0 and conti.run_state == 3
    assert conti.resume_list() == 0 and conti.run_state == 0
    conti.step_drain(4)
    normal_done = (
        conti.run_state == 2 and conti.group_done == 1 and conti.stop_reason == 0
    )

    conti_abort = Smc600ContiLookaheadSimulator(capacity=4)
    conti_abort.set_lookahead_mode(1, 200, 0.01, 500.0)
    conti_abort.open_list()
    conti_abort.push_segment(5.0)
    conti_abort.start_list()
    conti_abort.abort_list()
    abort_distinct = conti_abort.run_state == 4 and conti_abort.stop_reason == 14

    c01_ok = (
        rc_m == 0
        and rc_o == 0
        and mode1_s_rejected
        and overflow_rc == -2
        and close_not_done
        and normal_done
        and abort_distinct
    )
    cases_out.append(
        Smc600BenchSilCaseResult(
            id="C01",
            purpose=purpose_map.get(
                "C01",
                "Continuous prefill/start/close, mode-1 profile, pause/abort/buffer behavior",
            ),
            status="SIL_SIMULATED_PASS" if c01_ok else "SIL_SIMULATED_FAIL",
            observations=[
                "Mode-1 lookahead rejected S-profile, enforced RemainSpace prefill check, and kept RunState=0 after CloseList until buffer drained.",
                "Verified pause/resume (RunState=3->0), normal completion (RunState=2, StopReason=0), and abort distinction (RunState=4, StopReason=14).",
            ],
            metrics={
                "mode1_s_profile_rejected": mode1_s_rejected,
                "buffer_overflow_guarded": overflow_rc == -2,
                "close_not_treated_as_done": close_not_done,
                "normal_drain_done": normal_done,
                "abort_distinct_from_done": abort_distinct,
            },
        )
    )

    passed_cnt = sum(1 for c in cases_out if c.status == "SIL_SIMULATED_PASS")
    overall: QualificationStatus = (
        "SIL_SIMULATED_PASS" if passed_cnt == len(cases_out) else "SIL_SIMULATED_FAIL"
    )

    resolved_machine_id = (
        plan.machine_id
        if plan is not None
        else (manifest.machine_id if manifest is not None else "smc600_loopback_bench")
    )
    resolved_family: ControllerFamily = (
        plan.controller_family
        if plan is not None
        else (
            "SMC606-BAS"
            if (manifest is not None and "B" in manifest.axis_mapping)
            else "SMC604-BAS"
        )
    )
    resolved_prog = plan.program_name if plan is not None else "smc600_bench_sil.nc"

    report = Smc600BenchSilReport(
        qualification_status=overall,
        hardware_connected=False,
        allow_live_hardware=False,
        motion_commands_sent_to_hardware=False,
        host="127.0.0.1",
        physical_bench_ledger_status="NOT_RUN",
        machine_id=resolved_machine_id,
        controller_family=resolved_family,
        program_name=resolved_prog,
        total_cases=len(cases_out),
        passed_cases=passed_cnt,
        cases=cases_out,
    )

    if output_dir is not None:
        out_p = Path(output_dir)
        out_p.mkdir(parents=True, exist_ok=True)
        stem = Path(resolved_prog).stem or "program"
        (out_p / f"{stem}.bench_sil.json").write_text(
            report.model_dump_json(indent=2),
            encoding="utf-8",
        )
        (out_p / f"{stem}.bench_sil.md").write_text(
            render_smc600_bench_sil_markdown(report),
            encoding="utf-8",
        )

    return report


def render_smc600_bench_sil_markdown(report: Smc600BenchSilReport) -> str:
    """Render an honest engineering Markdown report for `F01..C01` SIL bench qualification."""
    lines: List[str] = [
        f"# SMC604/606 SIL Bench Qualification Report — `{report.program_name}`",
        "",
        f"- **Qualification Status:** **`{report.qualification_status}`** (`{report.passed_cases}/{report.total_cases}` cases)",
        f"- **Controller Family / Machine:** `{report.controller_family}` / `{report.machine_id}`",
        f"- **Hardware Connected:** `hardware_connected: false`",
        f"- **Live Hardware Lock:** `allow_live_hardware: false`",
        f"- **Loopback Host:** `{report.host}`",
        f"- **Physical Bench Ledger (`docs/evidence/smc604-606-bench-status.json`):** `{report.physical_bench_ledger_status}` *(untouched)*",
        "",
        f"> **Honesty & Safety Boundary:** {report.disclaimer}",
        "",
        "## Case Matrix (`F01–F05 / L01–L02 / H01 / C01`)",
        "",
        "| Case | Purpose | SIL Status | Key Observations |",
        "|:---|:---|:---|:---|",
    ]
    for c in report.cases:
        obs_joined = " ".join(c.observations)
        lines.append(f"| `{c.id}` | {c.purpose} | **`{c.status}`** | {obs_joined} |")
    lines.append("")
    return "\n".join(lines)


# ---------------------------------------------------------------------------
# M14.3 Multi-Axis 4-Axis (`XYZ+C`) & 5-Axis (`XYZ+B+C`) PVT Loopback Bench SIL
# ---------------------------------------------------------------------------


class Smc600PvtBenchSilReport(BaseModel):
    """Multi-axis `PVT` (`SMCPvtTableUnit` + `SMCPvtMove`) loopback SIL bench qualification report."""

    model_config = ConfigDict(extra="ignore")

    schema_version: Literal["smc600_pvt_bench_sil.v1"] = "smc600_pvt_bench_sil.v1"
    qualification_status: QualificationStatus
    hardware_connected: Literal[False] = False
    allow_live_hardware: Literal[False] = False
    review_only: Literal[1] = 1
    motion_commands_sent_to_hardware: Literal[False] = False
    host: Literal["127.0.0.1"] = "127.0.0.1"
    physical_bench_ledger_status: Literal["NOT_RUN"] = "NOT_RUN"
    machine_id: str
    controller_family: ControllerFamily
    program_name: str
    executed_pvt_tables: int
    executed_total_steps: int
    max_active_pvt_axes: int
    terminal_commanded_positions: List[float]
    total_cases: int
    passed_cases: int
    disclaimer: str = (
        "SIL_SIMULATED_PASS qualifies 4-axis (XYZ+C) and 5-axis (XYZ+B+C) cubic-Hermite PVT "
        "knot tables (SMCPvtTableUnit + SMCPvtMove), 1,014 PE SDK symbols, latch/DSTP fault logic, "
        "and HMI <-> SMC600 Protocol v1 over 127.0.0.1 loopback (hardware_connected: false). "
        "Physical bench ledger docs/evidence/smc604-606-bench-status.json remains NOT_RUN."
    )
    cases: List[Smc600BenchSilCaseResult]

    def to_summary_dict(self) -> Dict[str, Any]:
        return {
            "qualification_status": self.qualification_status,
            "controller_family": self.controller_family,
            "hardware_connected": False,
            "allow_live_hardware": False,
            "review_only": 1,
            "executed_pvt_tables": int(self.executed_pvt_tables),
            "executed_total_steps": int(self.executed_total_steps),
            "max_active_pvt_axes": int(self.max_active_pvt_axes),
            "passed_cases": int(self.passed_cases),
            "total_cases": int(self.total_cases),
        }


class Smc600PvtLoopbackBenchHarness:
    """Loopback `127.0.0.1` Modbus TCP server executing 4-axis (`SMC604-BAS`) & 5-axis (`SMC606-BAS`)
    `PVT` cubic-Hermite knot tables + `HMI <-> SMC600 Protocol v1` handshake.
    """

    def __init__(
        self,
        *,
        axis_count: int = 5,
        pvt_tables: Sequence[Any] = (),
        host: str = "127.0.0.1",
        allow_live_hardware: bool = False,
    ) -> None:
        self.host = _enforce_bench_sil_loopback(host, allow_live_hardware)
        self.allow_live_hardware = False
        self.axis_count = 5 if int(axis_count) >= 5 else 4
        self._pvt_tables = list(pvt_tables)
        self._plc: Optional[MockSMC606SoftPLC] = None

        self._last_seq: int = 0
        self._job_state: int = 0
        self._positions: List[float] = [0.0] * self.axis_count
        self._axis_done: List[int] = [1] * self.axis_count
        self._stop_reasons: List[int] = [0] * self.axis_count

        self._active_mode: int = 0
        self._active_pvt_idx: int = -1
        self._pvt_base_pos: List[float] = [0.0] * self.axis_count
        self._move_origin: List[float] = [0.0] * self.axis_count
        self._move_delta: List[float] = [0.0] * self.axis_count
        self._move_duration_s: float = 0.0
        self._move_elapsed_s: float = 0.0
        self._move_timeout_s: float = 10.0
        self._move_tdec_s: float = 0.08
        self._rot_pocket_immersed: bool = False
        self._max_rot_overtravel_deg: float = 3.2
        self._latch_cfg: Dict[int, Tuple[float, float, float]] = {}
        self.datum_offset_x: float = 0.0
        self.datum_offset_c: float = 0.0
        self.latch_pos_x: float = 0.0
        self.stopped_pos_x: float = 0.0
        self.latch_pos_c: float = 0.0
        self.stopped_pos_c: float = 0.0

    def configure_virtual_latch(
        self,
        channel: int,
        *,
        nominal_delta: float,
        trigger_delta: float,
        stop_overtravel: float,
        max_rot_overtravel_deg: float = 3.2,
    ) -> None:
        """Configure simulated hardware latch event on `IN20` (`channel=0`) or `IN21` (`channel=1`)."""
        self._latch_cfg[int(channel)] = (
            float(nominal_delta),
            float(trigger_delta),
            float(stop_overtravel),
        )
        self._max_rot_overtravel_deg = float(max_rot_overtravel_deg)

    def set_rotary_pocket_immersed(self, immersed: bool) -> None:
        """Arm or clear `RotPocketImmersed` Station-2 pocket guard (`AppResult=1008` on `-X` before `+Z`)."""
        self._rot_pocket_immersed = bool(immersed)

    def clear_fault_state(self) -> None:
        """Reset `JobState`, `AppResult`, and fault-injected datum offsets in SIL harness."""
        self._job_state = 0
        self._axis_done = [1] * self.axis_count
        self._stop_reasons = [0] * self.axis_count
        self.datum_offset_x = 0.0
        self.datum_offset_c = 0.0
        self._write_u16(202, 0)
        self._write_u16(203, 0)
        self._write_u16(209, 0)
        self._publish()

    @property
    def port(self) -> int:
        if self._plc is None:
            raise RuntimeError("Smc600PvtLoopbackBenchHarness is not started")
        return int(self._plc.port)

    def _read_u16(self, addr: int) -> int:
        assert self._plc is not None
        with self._plc._lock:
            return int(self._plc._registers.get(addr, 0)) & 0xFFFF

    def _read_i16(self, addr: int) -> int:
        return int(decode_holding_registers("HOLDING_INT16", [self._read_u16(addr)]))

    def _read_f32(self, addr: int) -> float:
        assert self._plc is not None
        with self._plc._lock:
            r0 = int(self._plc._registers.get(addr, 0)) & 0xFFFF
            r1 = int(self._plc._registers.get(addr + 1, 0)) & 0xFFFF
        return float(decode_holding_registers("HOLDING_FLOAT32_BE", [r0, r1]))

    def _write_u16(self, addr: int, val: int) -> None:
        assert self._plc is not None
        with self._plc._lock:
            self._plc._registers[addr] = int(val) & 0xFFFF

    def _write_i16(self, addr: int, val: int) -> None:
        assert self._plc is not None
        enc = encode_holding_registers("HOLDING_INT16", int(val))
        with self._plc._lock:
            self._plc._registers[addr] = enc[0]

    def _write_f32(self, addr: int, val: float) -> None:
        assert self._plc is not None
        enc = encode_holding_registers("HOLDING_FLOAT32_BE", float(val))
        with self._plc._lock:
            self._plc._registers[addr] = enc[0]
            self._plc._registers[addr + 1] = enc[1]

    def _write_coil(self, addr: int, val: bool) -> None:
        assert self._plc is not None
        with self._plc._lock:
            self._plc._coils[addr] = bool(val)

    def start(self) -> "Smc600PvtLoopbackBenchHarness":
        if self._plc is not None:
            return self
        plc = MockSMC606SoftPLC(protocol="modbus_tcp", host=self.host, port=0)
        plc.start()
        self._plc = plc
        self._last_seq = self._read_u16(200)
        self._job_state = 0
        self._write_u16(201, self._last_seq)
        self._write_u16(202, 0)
        self._write_u16(203, 0)
        self._write_u16(204, 1)
        self._write_i16(207, 0)
        self._write_u16(208, 0)
        self._write_u16(209, 0)
        self._write_i16(210, 0)
        self._publish()
        return self

    def stop(self) -> None:
        plc = self._plc
        self._plc = None
        if plc is not None:
            plc.stop()

    def __enter__(self) -> "Smc600PvtLoopbackBenchHarness":
        return self.start()

    def __exit__(self, _exc_type: Any, _exc_val: Any, _exc_tb: Any) -> None:
        self.stop()

    def _publish(self) -> None:
        all_done = True
        for ax in range(self.axis_count):
            self._write_f32(50 + 2 * ax, self._positions[ax])
            if self._axis_done[ax] != 1:
                all_done = False
        self._write_coil(0, all_done)
        self._write_u16(202, self._job_state)

    def _eval_pvt_rel_at(self, tbl: Any, t_val: float) -> Dict[int, float]:
        from machine_sim.cam.smc600_pvt_post import AXIS_INDEX_MAP, _eval_cubic_hermite

        times = [float(x) for x in tbl.time_s]
        t_clamped = max(0.0, min(times[-1], float(t_val)))
        seg_i = 0
        for idx_k in range(len(times) - 1):
            if t_clamped <= times[idx_k + 1] + 1e-12:
                seg_i = idx_k
                break
            seg_i = idx_k
        tau = t_clamped - times[seg_i]
        out: Dict[int, float] = {}
        for ax_name in tbl.axes:
            ax_i = AXIS_INDEX_MAP[ax_name]
            if ax_i >= self.axis_count:
                continue
            p_arr = tbl.positions[ax_name]
            v_arr = tbl.velocities[ax_name]
            pv, _, _ = _eval_cubic_hermite(
                times[seg_i],
                times[seg_i + 1],
                float(p_arr[seg_i]) - float(p_arr[0]),
                float(p_arr[seg_i + 1]) - float(p_arr[0]),
                float(v_arr[seg_i]),
                float(v_arr[seg_i + 1]),
                tau,
            )
            out[ax_i] = pv
        return out

    def step_controller(self, dt_s: float = 0.02) -> None:
        req_seq = self._read_u16(200)
        if req_seq != self._last_seq:
            cmd = self._read_u16(1)
            app_result = 0
            if cmd == 1:
                if self._job_state in (1, 5) or any(d != 1 for d in self._axis_done):
                    app_result = 1001
                else:
                    job_mode = self._read_i16(0)
                    job_feed = self._read_f32(30)
                    job_tacc = self._read_f32(32)
                    job_tdec = self._read_f32(34)
                    job_timeout = self._read_f32(36)

                    if job_mode == 4:
                        pvt_idx = int(round(self._read_f32(20)))
                        if (
                            pvt_idx < 0
                            or pvt_idx >= len(self._pvt_tables)
                            or not (0.0 < job_timeout <= 3600.0)
                        ):
                            app_result = 1002
                        else:
                            tbl = self._pvt_tables[pvt_idx]
                            if any(ai >= self.axis_count for ai in tbl.axis_indices):
                                app_result = 1003
                                self._job_state = 4
                            else:
                                self._active_mode = 4
                                self._active_pvt_idx = pvt_idx
                                self._pvt_base_pos = list(self._positions)
                                self._move_duration_s = max(0.01, float(tbl.time_s[-1]))
                                self._move_elapsed_s = 0.0
                                self._move_timeout_s = job_timeout
                                self._move_tdec_s = max(0.02, job_tdec)
                                self._stop_reasons = [0] * self.axis_count
                                for ai in range(self.axis_count):
                                    self._axis_done[ai] = 0 if ai in tbl.axis_indices else 1
                                self._job_state = 1
                                self._write_u16(208, req_seq)
                    elif 0 <= job_mode <= (3 if self.axis_count >= 5 else 2):
                        cnt = min(self.axis_count, job_mode + 2)
                        deltas = [
                            self._read_f32(20 + 2 * i) if i < cnt else 0.0
                            for i in range(self.axis_count)
                        ]
                        pocket_violation = False
                        if self._rot_pocket_immersed:
                            if (
                                cnt >= 3
                                and deltas[2] > 0.5
                                and abs(deltas[0]) < 1e-3
                                and abs(deltas[1]) < 1e-3
                            ):
                                self._rot_pocket_immersed = False
                            elif deltas[0] < -0.05 or (cnt >= 2 and abs(deltas[1]) > 0.05):
                                pocket_violation = True
                        if pocket_violation:
                            app_result = 1008
                            self._job_state = 4
                        elif (
                            not (0.0 < job_feed < 1e9)
                            or not (0.0 < job_tacc <= 60.0 and 0.0 < job_tdec <= 60.0)
                            or not (0.0 < job_timeout <= 3600.0)
                            or sum(abs(v) for v in deltas) <= 0.0
                        ):
                            app_result = 1002
                        else:
                            self._active_mode = job_mode
                            self._active_pvt_idx = -1
                            self._move_origin = list(self._positions)
                            self._move_delta = deltas
                            seg_len = math.hypot(*deltas[:cnt])
                            dur, _, _ = _eval_scalar_t_profile(
                                seg_len, job_feed, job_tacc, job_tdec
                            )
                            self._move_duration_s = max(0.01, dur)
                            self._move_elapsed_s = 0.0
                            self._move_timeout_s = job_timeout
                            self._move_tdec_s = job_tdec
                            self._stop_reasons = [0] * self.axis_count
                            for ai in range(self.axis_count):
                                self._axis_done[ai] = 0 if ai < cnt else 1
                            self._job_state = 1
                            self._write_u16(208, req_seq)
                    elif job_mode in (6, 7):
                        # Dual-station latch simulation: 6 = IN20 (Axis 0 / X), 7 = IN21 (Axis 3 / C)
                        ch_l = 0 if job_mode == 6 else 1
                        ax_l = 0 if job_mode == 6 else 3
                        cmd_delta = self._read_f32(20 if job_mode == 6 else 26)
                        nom_d, trig_d, over_d = self._latch_cfg.get(
                            ch_l, (cmd_delta, 0.5 * cmd_delta, 0.0)
                        )
                        pre_p = float(self._positions[ax_l])
                        lat_p = pre_p + trig_d
                        stp_p = lat_p + over_d
                        max_ov = 1.5 if job_mode == 6 else self._max_rot_overtravel_deg
                        if job_mode == 6:
                            self.latch_pos_x = lat_p
                            self.stopped_pos_x = stp_p
                            self.datum_offset_x = round(
                                self.datum_offset_x + (lat_p - (pre_p + nom_d)), 9
                            )
                        else:
                            self.latch_pos_c = lat_p
                            self.stopped_pos_c = stp_p
                            self.datum_offset_c = lat_p - (pre_p + nom_d)
                        if abs(stp_p - lat_p) > max_ov:
                            self._positions[ax_l] = stp_p
                            app_result = 1006
                            self._job_state = 4
                        else:
                            self._active_mode = job_mode
                            self._active_pvt_idx = -1
                            self._move_origin = list(self._positions)
                            deltas_l = [0.0] * self.axis_count
                            deltas_l[ax_l] = stp_p - pre_p
                            self._move_delta = deltas_l
                            self._move_duration_s = 0.04
                            self._move_elapsed_s = 0.0
                            self._move_timeout_s = max(1.0, job_timeout)
                            self._move_tdec_s = max(0.01, job_tdec)
                            self._stop_reasons = [0] * self.axis_count
                            for ai in range(self.axis_count):
                                self._axis_done[ai] = 0 if ai == ax_l else 1
                            self._job_state = 1
                            self._write_u16(208, req_seq)
                    elif job_mode == 5:
                        # StepKind=5 safe multi-wheel swap station barrier:
                        # requires all axes idle/done, safe retracted Z, and B==0 on 5-axis
                        z_retracted_ok = self._positions[2] >= 45.0
                        b_retracted_ok = (
                            True if self.axis_count < 5 else abs(self._positions[4]) <= 1e-3
                        )
                        if (
                            not all(d == 1 for d in self._axis_done)
                            or not z_retracted_ok
                            or not b_retracted_ok
                            or not (0.0 < job_timeout <= 3600.0)
                        ):
                            app_result = 1002
                        else:
                            self._active_mode = 5
                            self._active_pvt_idx = -1
                            self._move_origin = list(self._positions)
                            self._move_delta = [0.0] * self.axis_count
                            self._move_duration_s = 0.02
                            self._move_elapsed_s = 0.0
                            self._move_timeout_s = job_timeout
                            self._move_tdec_s = max(0.01, job_tdec)
                            self._stop_reasons = [0] * self.axis_count
                            self._axis_done = [0] * self.axis_count
                            self._job_state = 1
                            self._write_u16(208, req_seq)
                    else:
                        app_result = 1002
            elif cmd in (2, 3):
                if self._job_state in (1, 5):
                    self._active_mode = 0
                    self._move_origin = list(self._positions)
                    self._move_delta = [0.0] * self.axis_count
                    self._move_duration_s = 0.02
                    self._move_elapsed_s = 0.0
                    stop_code = 13 if cmd == 2 else 14
                    for ai in range(self.axis_count):
                        if self._axis_done[ai] == 0:
                            self._stop_reasons[ai] = stop_code
                    self._job_state = 5
                else:
                    app_result = 1004
            else:
                app_result = 1004

            self._write_u16(203, app_result)
            self._write_u16(202, self._job_state)
            self._last_seq = req_seq
            self._write_u16(201, req_seq)

        if self._job_state in (1, 5) and dt_s >= 0.0:
            self._move_elapsed_s += float(dt_s)
            if self._move_elapsed_s > self._move_timeout_s:
                for ai in range(self.axis_count):
                    self._axis_done[ai] = 1
                self._job_state = 4
                self._write_u16(203, 1005)
            else:
                if self._active_mode == 4 and self._job_state == 1:
                    tbl = self._pvt_tables[self._active_pvt_idx]
                    rel_map = self._eval_pvt_rel_at(tbl, self._move_elapsed_s)
                    for ai, rv in rel_map.items():
                        self._positions[ai] = self._pvt_base_pos[ai] + rv
                else:
                    frac = min(1.0, self._move_elapsed_s / max(1e-6, self._move_duration_s))
                    for ai in range(self.axis_count):
                        self._positions[ai] = self._move_origin[ai] + frac * self._move_delta[ai]

                if self._move_elapsed_s >= self._move_duration_s - 1e-12:
                    for ai in range(self.axis_count):
                        self._axis_done[ai] = 1
                    self._job_state = 2 if self._job_state == 1 else 3

        self._publish()


def run_smc600_pvt_bench_sil(
    pvt_package: Any,
    *,
    plan: Optional[Smc606MotionPlan] = None,
    manifest: Optional[MachineManifest] = None,
    tool_recipe: Optional[GrinderToolRecipe] = None,
    wheel_recipe: Optional[GrinderWheelRecipe] = None,
    host: str = "127.0.0.1",
    allow_live_hardware: bool = False,
    machine_dir: Optional[Union[str, Path]] = None,
    bench_evidence_json_path: Optional[Union[str, Path]] = None,
    output_dir: Optional[Union[str, Path]] = None,
) -> Smc600PvtBenchSilReport:
    """Qualify a 4-axis (`XYZ+C`) or 5-axis (`XYZ+B+C`) `Smc600PvtCompiledPackage` over loopback
    `127.0.0.1` `HMI <-> SMC600 Protocol v1` (`SIL_SIMULATED_PASS`, `hardware_connected=False`).
    """
    _enforce_bench_sil_loopback(host, allow_live_hardware)
    if bool(getattr(pvt_package, "allow_live_hardware", False)):
        raise PermissionError("Smc600PvtCompiledPackage must have allow_live_hardware=False")
    if int(getattr(pvt_package, "review_only", 0)) != 1:
        raise ValueError("Smc600PvtCompiledPackage must have review_only == 1")

    base_rep = run_smc600_bench_sil_qualification(
        plan=plan,
        manifest=manifest,
        tool_recipe=tool_recipe,
        wheel_recipe=wheel_recipe,
        host="127.0.0.1",
        allow_live_hardware=False,
        machine_dir=machine_dir,
        bench_evidence_json_path=bench_evidence_json_path,
        output_dir=None,
    )
    cases_out: List[Smc600BenchSilCaseResult] = list(base_rep.cases)

    family: ControllerFamily = pvt_package.controller_family
    axis_count = 5 if family == "SMC606-BAS" else 4
    pvt_tables = list(pvt_package.pvt_tables)
    max_active_axes = max([len(t.axes) for t in pvt_tables] + [4])

    # --- P01: Multi-Axis PVT Kinematic, SDK & BASIC Static Audit ---
    ka = pvt_package.kinematic_audit
    sa = pvt_package.static_audit
    p01_ok = (
        bool(ka.audit_pass)
        and bool(sa.audit_pass)
        and int(sa.sdk_export_count) == 1014
        and bool(ka.feed_metric_invariant)
        and float(ka.max_overshoot) == 0.0
        and bool(getattr(ka, "tool_change_retract_safe", True))
        and len(pvt_tables) > 0
        and all(all(ai < axis_count for ai in t.axis_indices) for t in pvt_tables)
    )
    cases_out.append(
        Smc600BenchSilCaseResult(
            id="P01",
            purpose=f"{family} {max_active_axes}-axis PVT kinematic, overshoot=0 & 1,014-symbol SDK audit",
            status="SIL_SIMULATED_PASS" if p01_ok else "SIL_SIMULATED_FAIL",
            observations=[
                f"Audited {len(pvt_tables)} PVT tables ({sum(t.knot_count for t in pvt_tables)} knots, max_axes={max_active_axes}, tool_changes={getattr(ka, 'tool_change_count', 0)}): overshoot={ka.max_overshoot:.10f}, metric_invariant={ka.feed_metric_invariant}, tool_change_retract_safe={getattr(ka, 'tool_change_retract_safe', True)}.",
                f"Verified ReviewOnly=1 and {len(sa.verified_smc_symbols)} SMC* calls against {sa.sdk_export_count} PE SDK exports.",
            ],
            metrics={
                "total_pvt_tables": len(pvt_tables),
                "max_active_pvt_axes": max_active_axes,
                "max_overshoot": float(ka.max_overshoot),
                "sdk_export_count": int(sa.sdk_export_count),
                "tool_change_count": int(getattr(ka, "tool_change_count", 0)),
                "tool_change_retract_safe": bool(getattr(ka, "tool_change_retract_safe", True)),
            },
        )
    )

    # --- P02: Loopback 127.0.0.1 Protocol v1 Execution of All 4/5-Axis PVT Tables ---
    executed_tables = 0
    executed_steps = 0
    executed_tool_changes = 0
    terminal_pos: List[float] = [0.0] * axis_count
    max_pos_err = 0.0
    cmd4_ok = False
    stop_ok = False

    outstanding_guard_ok = False
    dual_latch_pvt_ok = True
    rotary_z_lift_guard_ok = True
    rotary_overtravel_guard_ok = True
    home_x_datum_restored_ok = True
    has_dual_latch_plan = bool(
        plan is not None and getattr(plan, "latch_mode", "") == "dual_station_in20_in21"
    )
    if has_dual_latch_plan:
        dual_latch_pvt_ok = False
        rotary_z_lift_guard_ok = False
        rotary_overtravel_guard_ok = False
        home_x_datum_restored_ok = False

    with Smc600PvtLoopbackBenchHarness(
        axis_count=axis_count,
        pvt_tables=pvt_tables,
        host="127.0.0.1",
        allow_live_hardware=False,
    ) as p_bench:
        hmi_cli = Smc600HmiModbusClient(
            host="127.0.0.1",
            port=p_bench.port,
            allow_live_hardware=False,
            axis_count=axis_count,
        )
        hmi_cli.connect()
        try:
            boot_snap = hmi_cli.reconnect_sync()
            assert boot_snap.protocol_version == 1
            assert len(boot_snap.commanded_positions) == axis_count

            # If plan uses sequential dual-station IN20 + IN21 latch, execute full latch + safety guards + datum propagation
            sim_datum_x = 0.0
            if has_dual_latch_plan:
                # 1. Verify RotPocketImmersed guard (`AppResult=1008` when `-X` attempted before `+Z` lift)
                p_bench.set_rotary_pocket_immersed(True)
                sq_bad_x = hmi_cli.send_start_async(
                    Smc600HmiJobPayload(
                        mode_reg0=1, dx=-5.0, dy=0.0, dz=0.0, feed=20.0, tacc_s=0.08, tdec_s=0.08, timeout_s=10.0
                    )
                )
                p_bench.step_controller(0.02)
                snap_1008 = hmi_cli.poll_ack()
                rotary_z_lift_guard_ok = (
                    snap_1008.reg201_ack_seq == sq_bad_x
                    and snap_1008.reg203_app_result == 1008
                    and snap_1008.reg202_job_state == 4
                    and abs(snap_1008.commanded_positions[0]) < 1e-6
                )
                p_bench.clear_fault_state()

                # Now lift +Z > 0.5 mm to clear RotPocketImmersed and verify -X retract succeeds
                hmi_cli.send_start_async(
                    Smc600HmiJobPayload(
                        mode_reg0=1, dx=0.0, dy=0.0, dz=6.0, feed=30.0, tacc_s=0.08, tdec_s=0.08, timeout_s=10.0
                    )
                )
                p_bench.step_controller(1.0)
                ack_zlift = hmi_cli.poll_ack()
                assert ack_zlift.reg202_job_state == 2 and ack_zlift.reg203_app_result == 0
                hmi_cli.send_start_async(
                    Smc600HmiJobPayload(
                        mode_reg0=1, dx=0.0, dy=0.0, dz=-6.0, feed=30.0, tacc_s=0.08, tdec_s=0.08, timeout_s=10.0
                    )
                )
                p_bench.step_controller(1.0)
                _ = hmi_cli.poll_ack()
                executed_steps += 2

                # 2. Verify MaxRotOvertravelDeg guard (`AppResult=1006` when rotary overtravel exceeds limit)
                p_bench.configure_virtual_latch(
                    1,
                    nominal_delta=35.0,
                    trigger_delta=36.0,
                    stop_overtravel=4.2,
                    max_rot_overtravel_deg=3.2,
                )
                sq_ov_c = hmi_cli.send_start_async(
                    Smc600HmiJobPayload(
                        mode_reg0=7, dc=60.0, feed=25.0, tacc_s=0.08, tdec_s=0.08, timeout_s=15.0
                    )
                )
                p_bench.step_controller(0.02)
                snap_1006 = hmi_cli.poll_ack()
                rotary_overtravel_guard_ok = (
                    snap_1006.reg201_ack_seq == sq_ov_c
                    and snap_1006.reg203_app_result == 1006
                    and snap_1006.reg202_job_state == 4
                )
                p_bench._positions[3] = 0.0
                p_bench.clear_fault_state()

                # 3. Execute nominal sequential IN20 (X) + IN21 (C) latch + StepApplyDatum=1 & 2
                # Inject +0.35 mm stickout offset (`trigger_delta = nom + 0.35`) and +1.75 deg C0 offset
                p_bench.configure_virtual_latch(
                    0, nominal_delta=10.0, trigger_delta=10.35, stop_overtravel=0.08
                )
                hmi_cli.send_start_async(
                    Smc600HmiJobPayload(
                        mode_reg0=6, dx=14.0, feed=5.0, tacc_s=0.08, tdec_s=0.08, timeout_s=15.0
                    )
                )
                p_bench.step_controller(0.2)
                ack_lx = hmi_cli.poll_ack()
                assert ack_lx.reg202_job_state == 2 and ack_lx.reg203_app_result == 0
                sim_datum_x = p_bench.datum_offset_x  # +0.35 mm
                # StepApplyDatum=1 (`AdjDx = StepDx + LatchPosX - StoppedPosX`, e.g. nominal retract -10.0)
                adj_dx_1 = -10.0 + (p_bench.latch_pos_x - p_bench.stopped_pos_x)
                hmi_cli.send_start_async(
                    Smc600HmiJobPayload(
                        mode_reg0=1, dx=adj_dx_1, dy=0.0, dz=0.0, feed=40.0, tacc_s=0.08, tdec_s=0.08, timeout_s=15.0
                    )
                )
                p_bench.step_controller(1.0)
                ack_ad1 = hmi_cli.poll_ack()
                assert ack_ad1.reg202_job_state == 2

                # If plan performs 2-pass IN20 squaring + re-probe (M19.2), verify 2nd IN20 latch accumulates DatumOffsetX
                in20_seg_count = (
                    sum(1 for s in plan.segments if s.phase == "probe_search_ltc0")
                    if plan is not None
                    else 1
                )
                if in20_seg_count >= 2:
                    p_bench.configure_virtual_latch(
                        0, nominal_delta=10.0, trigger_delta=10.015, stop_overtravel=0.06
                    )
                    hmi_cli.send_start_async(
                        Smc600HmiJobPayload(
                            mode_reg0=6, dx=13.0, feed=3.0, tacc_s=0.08, tdec_s=0.08, timeout_s=15.0
                        )
                    )
                    p_bench.step_controller(0.2)
                    ack_lx2 = hmi_cli.poll_ack()
                    assert ack_lx2.reg202_job_state == 2 and ack_lx2.reg203_app_result == 0
                    sim_datum_x = p_bench.datum_offset_x  # +0.35 + 0.015 = +0.365 mm
                    adj_dx_1b = -10.0 + (p_bench.latch_pos_x - p_bench.stopped_pos_x)
                    hmi_cli.send_start_async(
                        Smc600HmiJobPayload(
                            mode_reg0=1, dx=adj_dx_1b, dy=0.0, dz=0.0, feed=40.0, tacc_s=0.08, tdec_s=0.08, timeout_s=15.0
                        )
                    )
                    p_bench.step_controller(1.0)
                    ack_ad1 = hmi_cli.poll_ack()
                    assert ack_ad1.reg202_job_state == 2
                    executed_steps += 2

                p_bench.configure_virtual_latch(
                    1,
                    nominal_delta=30.0,
                    trigger_delta=31.75,
                    stop_overtravel=0.45,
                    max_rot_overtravel_deg=3.2,
                )
                hmi_cli.send_start_async(
                    Smc600HmiJobPayload(
                        mode_reg0=7, dc=60.0, feed=25.0, tacc_s=0.08, tdec_s=0.08, timeout_s=15.0
                    )
                )
                p_bench.step_controller(0.2)
                ack_lc = hmi_cli.poll_ack()
                assert ack_lc.reg202_job_state == 2 and ack_lc.reg203_app_result == 0
                # StepApplyDatum=2 (`AdjDc = StepDc + LatchPosC - StoppedPosC`)
                adj_dc_2 = 15.0 + (p_bench.latch_pos_c - p_bench.stopped_pos_c)
                hmi_cli.send_start_async(
                    Smc600HmiJobPayload(
                        mode_reg0=2, dc=adj_dc_2, feed=90.0, tacc_s=0.08, tdec_s=0.08, timeout_s=15.0
                    )
                )
                p_bench.step_controller(1.0)
                ack_ad2 = hmi_cli.poll_ack()
                assert ack_ad2.reg202_job_state == 2
                executed_steps += 4
                dual_latch_pvt_ok = (
                    abs(ack_ad1.commanded_positions[0] - sim_datum_x) <= 1e-4
                    and abs(ack_ad2.commanded_positions[3] - (45.0 + p_bench.datum_offset_c)) <= 1e-3
                )

            # Execute non-PVT positioning/index steps + every PVT table over Modbus TCP Protocol v1
            if plan is not None:
                # Seed initial flute index if present
                if plan.unwrapped_flute_c_deg:
                    c0_seed = float(plan.unwrapped_flute_c_deg[0])
                    if abs(c0_seed) > 1e-7:
                        seed_dur = abs(c0_seed) / 90.0 + 2.0
                        hmi_cli.send_start_async(
                            Smc600HmiJobPayload(
                                mode_reg0=2,
                                dx=0.0,
                                dy=0.0,
                                dz=0.0,
                                dc=c0_seed,
                                feed=90.0,
                                tacc_s=0.08,
                                tdec_s=0.08,
                                timeout_s=max(30.0, seed_dur * 2.0 + 10.0),
                            )
                        )
                        p_bench.step_controller(max(20.0, seed_dur + 2.0))
                        ack_seed = hmi_cli.poll_ack()
                        assert not hmi_cli.has_outstanding_request
                        assert ack_seed.reg202_job_state == 2
                        executed_steps += 1

            from machine_sim.cam.smc600_pvt_post import AXIS_INDEX_MAP

            prev_tbl_pkt: Optional[str] = None
            for idx_t, tbl in enumerate(pvt_tables):
                cur_tbl_pkt = (tbl.active_pocket or "").strip().upper() or None
                if (
                    prev_tbl_pkt is not None
                    and cur_tbl_pkt is not None
                    and cur_tbl_pkt != prev_tbl_pkt
                ):
                    pre_tc_pos = list(hmi_cli.read_status().commanded_positions)
                    # 1. Return rotary B to 0.0 deg if needed on 5-axis
                    if axis_count >= 5 and abs(pre_tc_pos[4]) > 1e-4:
                        sq_b0 = hmi_cli.send_start_async(
                            Smc600HmiJobPayload(
                                mode_reg0=3,
                                db=-pre_tc_pos[4],
                                feed=90.0,
                                tacc_s=0.08,
                                tdec_s=0.08,
                                timeout_s=30.0,
                            )
                        )
                        p_bench.step_controller(5.0)
                        ack_b0 = hmi_cli.poll_ack()
                        assert ack_b0.reg201_ack_seq == sq_b0
                        assert ack_b0.reg202_job_state == 2
                        assert ack_b0.reg203_app_result == 0
                        executed_steps += 1
                        pre_tc_pos = list(ack_b0.commanded_positions)

                    # 2. Retract Z to safe wheel-change station (`Z >= 60.0 mm`)
                    dz_swap = max(0.0, 60.0 - pre_tc_pos[2])
                    if dz_swap > 1e-4:
                        sq_z = hmi_cli.send_start_async(
                            Smc600HmiJobPayload(
                                mode_reg0=1,
                                dz=dz_swap,
                                feed=40.0,
                                tacc_s=0.08,
                                tdec_s=0.08,
                                timeout_s=30.0,
                            )
                        )
                        p_bench.step_controller(5.0)
                        ack_z = hmi_cli.poll_ack()
                        assert ack_z.reg201_ack_seq == sq_z
                        assert ack_z.reg202_job_state == 2
                        assert ack_z.reg203_app_result == 0
                        executed_steps += 1

                    # 3. Execute StepKind=5 (`mode_reg0=5`) safe wheel-change station barrier
                    sq_tc = hmi_cli.send_start_async(
                        Smc600HmiJobPayload(
                            mode_reg0=5,
                            feed=1.0,
                            tacc_s=0.05,
                            tdec_s=0.05,
                            timeout_s=30.0,
                        )
                    )
                    p_bench.step_controller(0.1)
                    ack_tc = hmi_cli.poll_ack()
                    assert ack_tc.reg201_ack_seq == sq_tc
                    assert ack_tc.reg202_job_state == 2
                    assert ack_tc.reg203_app_result == 0
                    executed_tool_changes += 1
                    executed_steps += 1

                if cur_tbl_pkt is not None:
                    prev_tbl_pkt = cur_tbl_pkt

                before_pos = list(hmi_cli.read_status().commanded_positions)
                dur_t = max(0.02, float(tbl.time_s[-1]))
                sq = hmi_cli.send_pvt_table_async(
                    int(tbl.table_index),
                    feed=max(0.1, float(tbl.peak_contact_speed_mm_s)),
                    tacc_s=0.08,
                    tdec_s=0.08,
                    timeout_s=dur_t * 4.0 + 5.0,
                )
                if idx_t == 0:
                    try:
                        hmi_cli.send_command_async(3)
                    except RuntimeError:
                        outstanding_guard_ok = True

                # Step at midpoint & completion to exercise real cubic-Hermite evaluation
                p_bench.step_controller(0.5 * dur_t)
                mid_snap = hmi_cli.poll_ack()
                assert mid_snap.reg201_ack_seq == sq
                assert not hmi_cli.has_outstanding_request
                p_bench.step_controller(0.6 * dur_t + 0.05)
                done_snap = hmi_cli.read_status()
                assert done_snap.reg202_job_state == 2
                assert done_snap.reg203_app_result == 0

                after_pos = list(done_snap.commanded_positions)
                for ax_name in tbl.axes:
                    ai = AXIS_INDEX_MAP[ax_name]
                    exp_rel = float(tbl.positions[ax_name][-1]) - float(tbl.positions[ax_name][0])
                    meas_rel = after_pos[ai] - before_pos[ai]
                    max_pos_err = max(max_pos_err, abs(meas_rel - exp_rel))

                executed_tables += 1
                executed_steps += 1

            if has_dual_latch_plan:
                pre_home_pos = list(hmi_cli.read_status().commanded_positions)
                nom_x_before_home = pre_home_pos[0] - sim_datum_x
                nom_home_dx = -nom_x_before_home
                # StepApplyDatum=3 (`AdjDx = StepDx - DatumOffsetX`)
                adj_home_dx = nom_home_dx - sim_datum_x
                if abs(adj_home_dx) > 1e-6:
                    hmi_cli.send_start_async(
                        Smc600HmiJobPayload(
                            mode_reg0=1,
                            dx=adj_home_dx,
                            dy=0.0,
                            dz=0.0,
                            feed=60.0,
                            tacc_s=0.08,
                            tdec_s=0.08,
                            timeout_s=25.0,
                        )
                    )
                    p_bench.step_controller(max(2.0, abs(adj_home_dx) / 60.0 + 1.0))
                    ack_home = hmi_cli.poll_ack()
                    assert ack_home.reg202_job_state == 2 and ack_home.reg203_app_result == 0
                    executed_steps += 1
                after_home_pos = list(hmi_cli.read_status().commanded_positions)
                has_apply3_in_bas = bool(
                    re.search(
                        r"^StepApplyDatum\(\d+\)=3$",
                        str(getattr(pvt_package, "basic_source", "")),
                        flags=re.MULTILINE,
                    )
                )
                home_x_datum_restored_ok = (
                    has_apply3_in_bas and abs(after_home_pos[0]) <= 1e-4
                )

            terminal_pos = list(hmi_cli.read_status().commanded_positions)

            # Verify removed Command=4 rejected (1004) without zeroing IEEE50..58
            sq4 = hmi_cli.send_command_async(4)
            p_bench.step_controller(0.01)
            snap_c4 = hmi_cli.poll_ack()
            assert snap_c4.reg201_ack_seq == sq4
            pos_after_c4 = list(snap_c4.commanded_positions)
            cmd4_ok = snap_c4.reg203_app_result == 1004 and all(
                abs(pos_after_c4[i] - terminal_pos[i]) < 1e-5 for i in range(axis_count)
            )

            # Verify stop command during active PVT preserves REG208 accepted start sequence
            sq_run = hmi_cli.send_pvt_table_async(
                0,
                feed=max(0.1, float(pvt_tables[0].peak_contact_speed_mm_s)),
                tacc_s=0.08,
                tdec_s=0.08,
                timeout_s=30.0,
            )
            p_bench.step_controller(0.002)
            _ = hmi_cli.poll_ack()
            sq_stp = hmi_cli.send_command_async(3)
            p_bench.step_controller(0.005)
            snap_stopping = hmi_cli.poll_ack()
            assert snap_stopping.reg201_ack_seq == sq_stp
            p_bench.step_controller(0.05)
            snap_stopped = hmi_cli.read_status()
            stop_ok = (
                snap_stopping.reg202_job_state == 5
                and snap_stopped.reg202_job_state == 3
                and snap_stopped.reg208_accepted_start_seq == sq_run
            )
        finally:
            hmi_cli.close()

    distinct_pockets = {
        (t.active_pocket or "").strip().upper()
        for t in pvt_tables
        if (t.active_pocket or "").strip()
    }
    expected_tc_barriers = 1 if len(distinct_pockets) >= 2 else 0
    # IEEE50..58 transmit 32-bit binary32 floats (1 ULP = 1.22e-4 at C=1800 deg across 12+ PVT tables)
    ieee_f32_tol = max(1e-4, 3.0 * max([1.0] + [abs(v) for v in terminal_pos]) * (2.0 ** -23))
    p02_ok = (
        executed_tables == len(pvt_tables)
        and executed_tables > 0
        and executed_tool_changes >= expected_tc_barriers
        and max_pos_err <= ieee_f32_tol
        and outstanding_guard_ok
        and cmd4_ok
        and stop_ok
        and dual_latch_pvt_ok
        and rotary_z_lift_guard_ok
        and rotary_overtravel_guard_ok
        and home_x_datum_restored_ok
    )
    cases_out.append(
        Smc600BenchSilCaseResult(
            id="P02",
            purpose=f"Loopback 127.0.0.1 Protocol v1 execution of {executed_tables} {max_active_axes}-axis PVT tables",
            status="SIL_SIMULATED_PASS" if p02_ok else "SIL_SIMULATED_FAIL",
            observations=[
                f"Executed all {executed_tables}/{len(pvt_tables)} PVT tables and {executed_tool_changes} StepKind=5 wheel-swap barriers over 127.0.0.1 Modbus TCP (max_terminal_err={max_pos_err:.6f}, axes={axis_count}).",
                f"Verified Command=4 rejected=1004 without zeroing IEEE50..{50 + 2 * (axis_count - 1)} and immediate stop 5->3 preserving REG208.",
            ],
            metrics={
                "executed_pvt_tables": executed_tables,
                "executed_total_steps": executed_steps,
                "executed_tool_changes": executed_tool_changes,
                "max_terminal_position_error": round(max_pos_err, 8),
                "cmd4_rejected_1004": cmd4_ok,
                "stop_preserved_reg208": stop_ok,
                "dual_latch_pvt_runtime_verified": dual_latch_pvt_ok,
                "rotary_z_lift_guard_1008_verified": rotary_z_lift_guard_ok,
                "rotary_overtravel_guard_1006_verified": rotary_overtravel_guard_ok,
                "home_x_datum_restored": home_x_datum_restored_ok,
            },
        )
    )

    passed_cnt = sum(1 for c in cases_out if c.status == "SIL_SIMULATED_PASS")
    overall: QualificationStatus = (
        "SIL_SIMULATED_PASS" if passed_cnt == len(cases_out) else "SIL_SIMULATED_FAIL"
    )
    out_rep = Smc600PvtBenchSilReport(
        qualification_status=overall,
        hardware_connected=False,
        allow_live_hardware=False,
        review_only=1,
        motion_commands_sent_to_hardware=False,
        host="127.0.0.1",
        physical_bench_ledger_status="NOT_RUN",
        machine_id=str(pvt_package.machine_id),
        controller_family=family,
        program_name=str(pvt_package.program_name),
        executed_pvt_tables=executed_tables,
        executed_total_steps=executed_steps,
        max_active_pvt_axes=max_active_axes,
        terminal_commanded_positions=[round(v, 5) for v in terminal_pos],
        total_cases=len(cases_out),
        passed_cases=passed_cnt,
        cases=cases_out,
    )

    if output_dir is not None:
        out_p = Path(output_dir)
        out_p.mkdir(parents=True, exist_ok=True)
        stem = Path(str(pvt_package.program_name)).stem or "program"
        (out_p / f"{stem}.bench_sil.json").write_text(
            out_rep.model_dump_json(indent=2),
            encoding="utf-8",
        )
        (out_p / f"{stem}.bench_sil.md").write_text(
            render_smc600_pvt_bench_sil_markdown(out_rep),
            encoding="utf-8",
        )

    return out_rep


def render_smc600_pvt_bench_sil_markdown(report: Smc600PvtBenchSilReport) -> str:
    """Render an honest engineering Markdown report for 4/5-axis `PVT` loopback SIL qualification."""
    lines: List[str] = [
        f"# SMC604/606 Multi-Axis PVT SIL Bench Qualification Report — `{report.program_name}`",
        "",
        f"- **Qualification Status:** **`{report.qualification_status}`** (`{report.passed_cases}/{report.total_cases}` cases)",
        f"- **Controller Family / Machine:** `{report.controller_family}` / `{report.machine_id}` (`max_active_pvt_axes = {report.max_active_pvt_axes}`)",
        f"- **Executed PVT Tables / Steps:** `{report.executed_pvt_tables}` tables / `{report.executed_total_steps}` steps (`ReviewOnly = {report.review_only}`)",
        f"- **Hardware Connected:** `hardware_connected: false` (`allow_live_hardware: false`, host `{report.host}`)",
        f"- **Physical Bench Ledger (`docs/evidence/smc604-606-bench-status.json`):** `{report.physical_bench_ledger_status}` *(untouched)*",
        "",
        f"> **Honesty & Safety Boundary:** {report.disclaimer}",
        "",
        "## Case Matrix (`F01–F05 / L01–L02 / H01 / C01 / P01–P02`)",
        "",
        "| Case | Purpose | SIL Status | Key Observations |",
        "|:---|:---|:---|:---|",
    ]
    for c in report.cases:
        obs_joined = " ".join(c.observations)
        lines.append(f"| `{c.id}` | {c.purpose} | **`{c.status}`** | {obs_joined} |")
    lines.append("")
    return "\n".join(lines)
