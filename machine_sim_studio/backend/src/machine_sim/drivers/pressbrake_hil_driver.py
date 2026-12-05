"""Mode B Pressbrake HIL Modbus TCP Driver (`M4-U3` §2.2 & `smc606_register_map.json`).

Implements bit-for-bit 1:1 parity with `docs/contracts/smc606_register_map.json`,
`Smc606RegisterMap.g.cs`, `Smc606ModbusMapper.cs`, and `VirtualPlcStateEngine.cs`:
- 0-based Modbus word addressing: `word_addr = 10000 + dds_index * 2`
  (`HOLDING_INT32_CDAB` / `HOLDING_UINT32_CDAB`, LowWordFirst).
- Exact 4 atomic FC03 chunks (`<= 60` DINTs / `<= 120` words, even word count):
  1. `DDS[0..22]`   -> `(10000, 46)`
  2. `DDS[64..123]` -> `(10128, 120)`
  3. `DDS[124..183]`-> `(10248, 120)`
  4. `DDS[184..192]`-> `(10368, 18)`
- SystemHeader `DDS[0..22]` exact register offsets:
  - `DDS[0]` MagicHeader (`0x50423630`), `DDS[1]` MapSchemaVersion, `DDS[2]` BootCounter,
  - `DDS[3]` CoreHeartbeatSeq, `DDS[4]` PlcAckSeq, `DDS[5]` CyclePhaseCode,
  - `DDS[6]` SubPhaseCode, `DDS[7]` TriggerModeCode, `DDS[8]` PedalStateCode,
  - `DDS[9]` SafetyFlags, `DDS[10]` AutomationHandshakeBits, `DDS[11]` ActiveFaultBitmask,
  - `DDS[12]` Y1Y2SkewNm, `DDS[13]` TelemetryFrameSeqHead, `DDS[14]` SchemaFingerprintCrc32 (`0xE7FE7A80`),
  - `DDS[15]` HostCmdCode, `DDS[16]` HostCmdSeq, `DDS[17..18]` HostCmdParam0/1,
  - `DDS[19]` HostSimPedalCode, `DDS[20]` HostSimRobotBits, `DDS[21]` HostCmdResultCode,
  - `DDS[22]` PlcMonoMs.
- AxisTelemetry `DDS[64..191]` (16 slots x stride 8 DINTs) + `DDS[192]` TelemetryFrameSeqTail:
  - `+0 CmdPosUm, +1 ActPosUm, +2 MotorEquivUm, +3 ActVelUmS, +4 ActTorquePermille,`
    `+5 AxisStateCode, +6 AxisErrorCode, +7 SlotFlags`.
  - `(slotFlags & 0x03) == 0` -> `commandMm=None, encoderMm=None, quality="UNMAPPED"`.
  - `(slotFlags & 0x40) != 0` -> `quality="FAULT"` (`SlotFlags.Fault` bit 6).
- Safety invariant: loopback-only (`127.0.0.1`, `::1`, `localhost`) when `allow_live_hardware=False`
  (non-loopback raises `PermissionError`, mapped to HTTP 403 by `routers/pressbrake.py`).
- Reverse sensor feedback preserving `DDS[14] == 0xE7FE7A80`:
  - Branch B1 (`virtual_plc_http`): direct loopback HTTP POST (`http.client`, zero proxy lookup)
    to `VirtualPlcHilBridge` with `X-Hil-Session-Token`.
  - Branch B2 (`softplc_fc16`): FC16 writes to `DDS[19]` (`HostSimPedalCode`),
    `DDS[15..16]` (`HostCmdCode`/`HostCmdSeq`), and `DDS[20]` (`HostSimRobotBits`).
"""

from __future__ import annotations

import http.client
import json
import socket
import struct
import threading
import time
import urllib.parse
from dataclasses import dataclass, field
from typing import Any, Dict, List, Literal, Optional, Sequence, Tuple

from machine_sim.drivers.plc_config_mapper import (
    decode_holding_registers,
    encode_holding_registers,
    ensure_loopback_or_authorized,
)
from machine_sim.drivers.pressbrake_telemetry import (
    CANONICAL_SLOT_IDS,
    SUB_PHASES,
    AutomationHandshakeDto,
    TelemetryAxisSample,
    TelemetryFrame,
)
from machine_sim.drivers.smc606_bridge import ModbusTcpClient, is_loopback_host

MODBUS_WORD_BASE_0 = 10000
DDS_STRIDE_WORDS = 2
MAX_DINTS_PER_FRAME = 60
MAX_MODBUS_WORDS_PER_FRAME = 120

MAGIC_HEADER_VALUE = 0x50423630
SCHEMA_FINGERPRINT_CRC32 = 0xE7FE7A80

# Exact SystemHeader DDS[0..22] offsets from `smc606_register_map.json` / `Smc606RegisterMap.g.cs`
DDS_MAGIC = 0
DDS_MAP_SCHEMA_VERSION = 1
DDS_BOOT_COUNTER = 2
DDS_CORE_HEARTBEAT_SEQ = 3
DDS_PLC_ACK_SEQ = 4
DDS_CYCLE_PHASE_CODE = 5
DDS_SUB_PHASE_CODE = 6
DDS_TRIGGER_MODE_CODE = 7
DDS_PEDAL_STATE_CODE = 8
DDS_SAFETY_FLAGS = 9
DDS_AUTOMATION_HANDSHAKE_BITS = 10
DDS_ACTIVE_FAULT_BITMASK = 11
DDS_Y1Y2_SKEW_NM = 12
DDS_SNAP_SEQ_HEAD = 13
DDS_SCHEMA_CRC32 = 14
DDS_HOST_CMD = 15
DDS_HOST_CMD_SEQ = 16
DDS_HOST_CMD_PARAM0 = 17
DDS_HOST_CMD_PARAM1 = 18
DDS_HOST_SIM_PEDAL_CODE = 19
DDS_HOST_SIM_ROBOT_BITS = 20
DDS_HOST_CMD_RESULT_CODE = 21
DDS_PLC_MONO_MS = 22

# Exact AxisTelemetry DDS[64..192] offsets (stride 8 DINTs)
DDS_SLOT_BASE = 64
DDS_SLOT_STRIDE = 8
AXIS_OFF_CMD_POS_UM = 0
AXIS_OFF_ACT_POS_UM = 1
AXIS_OFF_MOTOR_EQUIV_UM = 2
AXIS_OFF_ACT_VEL_UM_S = 3
AXIS_OFF_ACT_TORQUE_PERMILLE = 4
AXIS_OFF_AXIS_STATE_CODE = 5
AXIS_OFF_AXIS_ERROR_CODE = 6
AXIS_OFF_SLOT_FLAGS = 7
DDS_SNAP_SEQ_TAIL = 192

# HostCmd & PedalCode constants
HOST_CMD_REQUEST_STOP = 3
PEDAL_CODE_UNKNOWN = 0
PEDAL_CODE_RELEASED = 1
PEDAL_CODE_READY_MID = 2
PEDAL_CODE_DOWN_BEND = 3
PEDAL_CODE_EMERGENCY_STOP = 4

# SafetyFlags bitmask (DDS[9])
SAFE_BIT_STOPPED_EVIDENCE = 1 << 0
SAFE_BIT_ALL_AXES_HOMED = 1 << 1
SAFE_BIT_HEARTBEAT_HEALTHY = 1 << 2
SAFE_BIT_SAFETY_STO_LATCHED = 1 << 3
SAFE_BIT_ESTOP_ACTIVE = 1 << 4
SAFE_BIT_AOPD_BEAM_BLOCKED = 1 << 5
SAFE_BIT_GUARD_DOOR_OPEN = 1 << 6
SAFE_BIT_LINEAR_SCALE_ACTIVE = 1 << 7
SAFE_BIT_DUAL_SCREW_MODE = 1 << 8

# HandshakeBits bitmask (DDS[10] PLC->PC and DDS[20] PC->PLC)
HANDSHAKE_BIT_READY_TO_LOAD = 1 << 0       # 0x001
HANDSHAKE_BIT_PART_SEATED = 1 << 1         # 0x002
HANDSHAKE_BIT_AT_PINCH_POINT = 1 << 2      # 0x004
HANDSHAKE_BIT_AT_BDC_WAIT_GRIP = 1 << 3    # 0x008
HANDSHAKE_BIT_PERMIT_APPROACH = 1 << 8     # 0x100
HANDSHAKE_BIT_READY_TO_BEND = 1 << 9       # 0x200
HANDSHAKE_BIT_HOLDING_PART = 1 << 10       # 0x400

# SlotFlags bitmask (AxisTelemetry offset +7)
SLOT_BIT_ENABLED = 1 << 0                  # 0x01
SLOT_BIT_MAPPED = 1 << 1                   # 0x02
SLOT_BIT_SERVO_ON = 1 << 2                 # 0x04
SLOT_BIT_HOMED = 1 << 3                    # 0x08
SLOT_BIT_IN_POSITION = 1 << 4              # 0x10
SLOT_BIT_MOVING = 1 << 5                   # 0x20
SLOT_BIT_FAULT = 1 << 6                    # 0x40
SLOT_BIT_SCALE_FEEDBACK_ACTIVE = 1 << 7    # 0x80

# Exact CyclePhase enum (0..8, else "Unknown") from `smc606_register_map.json` & `Smc606ModbusMapper.cs`
_CYCLE_PHASE_BY_CODE: Dict[int, str] = {
    0: "Idle",
    1: "Preparing",
    2: "Positioning",
    3: "Bending",
    4: "Returning",
    5: "Completed",
    6: "StopRequested",
    7: "Stopped",
    8: "FaultStopped",
}

# Exact PedalCode enum (0..4) from `smc606_register_map.json` & `Smc606ModbusMapper.cs`
_PEDAL_BY_CODE: Dict[int, str] = {
    0: "Unknown",
    1: "Released",
    2: "ReadyMid",
    3: "DownBend",
    4: "EmergencyStop",
}

# Exact TriggerMode enum (0..1) from `smc606_register_map.json` & `Smc606ModbusMapper.cs`
_TRIGGER_MODE_BY_CODE: Dict[int, str] = {
    0: "OperatorPedal",
    1: "RobotAutoCell",
}

# Exact FaultBits bit positions 0..11 from `smc606_register_map.json:976-1039` & `Smc606ModbusMapper.cs:185-196`
_FAULT_BIT_NAMES: Tuple[Tuple[int, str], ...] = (
    (1 << 0, "SMC606_SAFETY_STO"),
    (1 << 1, "SMC606_PEDAL_EMERGENCY_STOP"),
    (1 << 2, "SMC606_Y1_Y2_SKEW_FAULT"),
    (1 << 3, "SMC606_BELT_SLIP"),
    (1 << 4, "SMC606_HEARTBEAT_TIMEOUT"),
    (1 << 5, "SMC606_AOPD_VIOLATION"),
    (1 << 6, "SMC606_HARD_LIMIT_TRIPPED"),
    (1 << 7, "SMC606_DRIVE_ALARM"),
    (1 << 8, "SMC606_THERMAL_I2T_FAULT"),
    (1 << 9, "SMC606_RECIPE_CRC32_MISMATCH"),
    (1 << 10, "SMC606_CFG_CRC32_MISMATCH"),
    (1 << 11, "SMC606_GUARD_DOOR_FAULT"),
)

FeedbackMode = Literal["softplc_fc16", "virtual_plc_http"]


@dataclass(frozen=True)
class HilChunkSpec:
    """Single atomic FC03 chunk reading `<= 60` DINTs (`<= 120` 16-bit Modbus words)."""

    start_dds: int
    dint_count: int
    start_word: int
    word_count: int


def dds_to_modbus_word(dds_index: int) -> int:
    return MODBUS_WORD_BASE_0 + int(dds_index) * DDS_STRIDE_WORDS


HIL_FC03_CHUNKS: Tuple[HilChunkSpec, ...] = (
    HilChunkSpec(0, 23, dds_to_modbus_word(0), 23 * 2),
    HilChunkSpec(64, 60, dds_to_modbus_word(64), 60 * 2),
    HilChunkSpec(124, 60, dds_to_modbus_word(124), 60 * 2),
    HilChunkSpec(184, 9, dds_to_modbus_word(184), 9 * 2),
)


@dataclass
class HilSlotReading:
    slot_index: int
    axis_id: str
    command_um: int
    actual_um: int
    motor_equiv_um: int
    velocity_um_s: int
    torque_permille: int
    axis_state_code: int
    axis_error_code: int
    slot_flags: int

    @property
    def is_mapped(self) -> bool:
        return (self.slot_flags & (SLOT_BIT_ENABLED | SLOT_BIT_MAPPED)) != 0

    @property
    def has_fault(self) -> bool:
        return (self.slot_flags & SLOT_BIT_FAULT) != 0


@dataclass
class HilAtomicSnapshot:
    magic: int
    schema_crc32: int
    boot_counter: int
    core_heartbeat_seq: int
    plc_ack_seq: int
    cycle_phase_code: int
    sub_phase_code: int
    trigger_mode_code: int
    pedal_state_code: int
    safety_flags: int
    automation_handshake_bits: int
    fault_bitmask: int
    y1_y2_skew_nm: int
    head_seq: int
    tail_seq: int
    plc_mono_ms: int
    slots: List[HilSlotReading] = field(default_factory=list)
    receive_mono_ms: int = 0


def _decode_dint_array_cdab(words: Sequence[int]) -> List[int]:
    if len(words) % 2 != 0:
        raise ValueError(f"Expected even number of Modbus words for DINTs, got {len(words)}")
    return [
        int(decode_holding_registers("HOLDING_INT32_CDAB", (words[i], words[i + 1])))
        for i in range(0, len(words), 2)
    ]


class PressbrakeHilModbusDriver:
    """Loopback-guarded Mode B HIL driver speaking Smc606RegisterMap CDAB over Modbus TCP."""

    def __init__(
        self,
        *,
        host: str = "127.0.0.1",
        port: int = 502,
        unit_id: int = 1,
        allow_live_hardware: bool = False,
        feedback_mode: FeedbackMode = "softplc_fc16",
        virtual_plc_bridge_url: Optional[str] = None,
        bridge_session_token: Optional[str] = None,
        timeout_s: float = 2.0,
    ) -> None:
        ensure_loopback_or_authorized(host, allow_live_hardware)
        if virtual_plc_bridge_url:
            parsed = urllib.parse.urlparse(virtual_plc_bridge_url)
            b_host = parsed.hostname or ""
            if not allow_live_hardware and not is_loopback_host(b_host):
                raise PermissionError(
                    f"Blocked VirtualPlcHilBridge URL on non-loopback host '{b_host}'"
                )
        self.host = host
        self.port = int(port)
        self.unit_id = int(unit_id)
        self.allow_live_hardware = bool(allow_live_hardware)
        self.feedback_mode: FeedbackMode = feedback_mode
        self.virtual_plc_bridge_url = virtual_plc_bridge_url
        self.bridge_session_token = bridge_session_token
        self.timeout_s = float(timeout_s)

        self._client: Optional[ModbusTcpClient] = None
        self._lock = threading.Lock()
        self._cmd_seq: int = 0
        self._last_snapshot: Optional[HilAtomicSnapshot] = None
        self._read_count: int = 0
        self._feedback_sent_count: int = 0
        self._last_error: Optional[str] = None

    @property
    def connected(self) -> bool:
        return self._client is not None and self._client.connected

    def connect(self) -> None:
        ensure_loopback_or_authorized(self.host, self.allow_live_hardware)
        with self._lock:
            if self._client is None:
                self._client = ModbusTcpClient(
                    self.host,
                    self.port,
                    unit_id=self.unit_id,
                    timeout_s=self.timeout_s,
                )
            self._client.connect()

    def disconnect(self) -> None:
        with self._lock:
            if self._client is not None:
                self._client.close()
                self._client = None

    def read_atomic_snapshot(self, *, max_retries: int = 3) -> HilAtomicSnapshot:
        """Read all 4 FC03 chunks atomically, checking Magic, CRC32, and HeadSeq==TailSeq."""
        retries = max(1, int(max_retries))
        last_err = "Unknown torn read"
        for _attempt in range(retries):
            with self._lock:
                if self._client is None or not self._client.connected:
                    raise ConnectionError("PressbrakeHilModbusDriver is not connected")
                dds_map: Dict[int, int] = {}
                for chunk in HIL_FC03_CHUNKS:
                    words = self._client.read_holding_registers(chunk.start_word, chunk.word_count)
                    dints = _decode_dint_array_cdab(words)
                    for offset, val in enumerate(dints):
                        dds_map[chunk.start_dds + offset] = val

            magic = dds_map[DDS_MAGIC] & 0xFFFFFFFF
            if magic != MAGIC_HEADER_VALUE:
                raise RuntimeError(
                    f"Invalid SMC606 magic header: expected 0x{MAGIC_HEADER_VALUE:08X}, got 0x{magic:08X}"
                )

            schema_crc = dds_map[DDS_SCHEMA_CRC32] & 0xFFFFFFFF
            if schema_crc != SCHEMA_FINGERPRINT_CRC32:
                raise RuntimeError(
                    f"SMC606 Schema CRC32 mismatch: expected 0x{SCHEMA_FINGERPRINT_CRC32:08X}, "
                    f"got 0x{schema_crc:08X}"
                )

            head_seq = dds_map[DDS_SNAP_SEQ_HEAD]
            tail_seq = dds_map[DDS_SNAP_SEQ_TAIL]
            if head_seq != tail_seq:
                last_err = f"Torn Modbus snapshot: HeadSeq={head_seq} != TailSeq={tail_seq}"
                continue

            slots: List[HilSlotReading] = []
            for s in range(16):
                base = DDS_SLOT_BASE + s * DDS_SLOT_STRIDE
                slots.append(
                    HilSlotReading(
                        slot_index=s,
                        axis_id=CANONICAL_SLOT_IDS[s],
                        command_um=dds_map[base + AXIS_OFF_CMD_POS_UM],
                        actual_um=dds_map[base + AXIS_OFF_ACT_POS_UM],
                        motor_equiv_um=dds_map[base + AXIS_OFF_MOTOR_EQUIV_UM],
                        velocity_um_s=dds_map[base + AXIS_OFF_ACT_VEL_UM_S],
                        torque_permille=dds_map[base + AXIS_OFF_ACT_TORQUE_PERMILLE],
                        axis_state_code=dds_map[base + AXIS_OFF_AXIS_STATE_CODE],
                        axis_error_code=dds_map[base + AXIS_OFF_AXIS_ERROR_CODE],
                        slot_flags=dds_map[base + AXIS_OFF_SLOT_FLAGS] & 0xFFFFFFFF,
                    )
                )

            snap = HilAtomicSnapshot(
                magic=magic,
                schema_crc32=schema_crc,
                boot_counter=max(0, dds_map[DDS_BOOT_COUNTER]),
                core_heartbeat_seq=dds_map[DDS_CORE_HEARTBEAT_SEQ],
                plc_ack_seq=dds_map[DDS_PLC_ACK_SEQ],
                cycle_phase_code=dds_map[DDS_CYCLE_PHASE_CODE],
                sub_phase_code=dds_map[DDS_SUB_PHASE_CODE],
                trigger_mode_code=dds_map[DDS_TRIGGER_MODE_CODE],
                pedal_state_code=dds_map[DDS_PEDAL_STATE_CODE],
                safety_flags=dds_map[DDS_SAFETY_FLAGS] & 0xFFFFFFFF,
                automation_handshake_bits=dds_map[DDS_AUTOMATION_HANDSHAKE_BITS] & 0xFFFFFFFF,
                fault_bitmask=dds_map[DDS_ACTIVE_FAULT_BITMASK] & 0xFFFFFFFF,
                y1_y2_skew_nm=dds_map[DDS_Y1Y2_SKEW_NM],
                head_seq=head_seq,
                tail_seq=tail_seq,
                plc_mono_ms=max(0, dds_map[DDS_PLC_MONO_MS]),
                slots=slots,
                receive_mono_ms=int(time.monotonic() * 1000.0),
            )
            self._last_snapshot = snap
            self._read_count += 1
            self._last_error = None
            return snap

        raise RuntimeError(f"Failed atomic snapshot after {retries} attempts: {last_err}")

    def snapshot_to_telemetry_frame(self, snap: HilAtomicSnapshot) -> TelemetryFrame:
        """Convert verified `HilAtomicSnapshot` into canonical v1.3.0 `TelemetryFrame` matching `Smc606ModbusMapper.cs`."""
        phase = _CYCLE_PHASE_BY_CODE.get(snap.cycle_phase_code, "Unknown")
        sub_phase = (
            SUB_PHASES[snap.sub_phase_code]
            if 0 <= snap.sub_phase_code < len(SUB_PHASES)
            else "None"
        )
        trigger_mode = _TRIGGER_MODE_BY_CODE.get(snap.trigger_mode_code, "OperatorPedal")
        pedal = _PEDAL_BY_CODE.get(snap.pedal_state_code, "Unknown")

        # Exact SafetyFlags bit positions from `smc606_register_map.json:884-932`
        stopped_evidence = bool(snap.safety_flags & SAFE_BIT_STOPPED_EVIDENCE)
        sto_latched = bool(snap.safety_flags & SAFE_BIT_SAFETY_STO_LATCHED)

        fault_codes = [
            name for mask, name in _FAULT_BIT_NAMES if (snap.fault_bitmask & mask) != 0
        ]

        axes: List[TelemetryAxisSample] = []
        for sr in snap.slots:
            if not sr.is_mapped:
                axes.append(
                    TelemetryAxisSample(
                        axisId=sr.axis_id,  # type: ignore[arg-type]
                        commandMm=None,
                        encoderMm=None,
                        quality="UNMAPPED",
                    )
                )
            else:
                axes.append(
                    TelemetryAxisSample(
                        axisId=sr.axis_id,  # type: ignore[arg-type]
                        commandMm=sr.command_um / 1000.0,
                        encoderMm=sr.actual_um / 1000.0,
                        quality="FAULT" if sr.has_fault else "VALID_SIM",
                    )
                )

        # All 5 AutomationHandshake flags reside in DDS[10] (`AutomationHandshakeBits`)
        hs_bits = snap.automation_handshake_bits
        hs = AutomationHandshakeDto(
            readyToLoad=bool(hs_bits & HANDSHAKE_BIT_READY_TO_LOAD),
            partSeatedOnFingers=bool(hs_bits & HANDSHAKE_BIT_PART_SEATED),
            atPinchPointClamped=bool(hs_bits & HANDSHAKE_BIT_AT_PINCH_POINT),
            atBdcWaitRobotGrip=bool(hs_bits & HANDSHAKE_BIT_AT_BDC_WAIT_GRIP),
            robotPermitMotion=bool(hs_bits & HANDSHAKE_BIT_PERMIT_APPROACH),
        )

        return TelemetryFrame(
            bootCounter=snap.boot_counter,
            sequence=max(0, snap.head_seq),
            sourceMonoMs=snap.plc_mono_ms,
            receiveMonoMs=snap.receive_mono_ms,
            clockQuality="VALID_SIM",
            cyclePhase=phase,  # type: ignore[arg-type]
            subPhase=sub_phase,  # type: ignore[arg-type]
            triggerMode=trigger_mode,  # type: ignore[arg-type]
            stoppedEvidence=stopped_evidence,
            pedal=pedal,  # type: ignore[arg-type]
            safetyStoLatched=sto_latched,
            y1Y2SkewMm=snap.y1_y2_skew_nm / 1_000_000.0,
            automationHandshake=hs,
            activeFaultCodes=fault_codes,
            axes=axes,
        )

    def send_reverse_feedback(
        self,
        *,
        aopd_blocked: bool = False,
        critical_crash: bool = False,
        guard_door_open: bool = False,
        request_stop: bool = False,
        part_seated: bool = False,
        permit_approach: bool = False,
        ready_to_bend: bool = False,
        holding_part: bool = False,
    ) -> Dict[str, Any]:
        """Inject physical/sensor feedback back into VirtualPlc (B1 HTTP) or SoftPLC (B2 FC16).

        Strictly preserves `DDS[14] == 0xE7FE7A80` (never touches SchemaFingerprintCrc32).
        """
        if self.feedback_mode == "virtual_plc_http":
            if not self.virtual_plc_bridge_url:
                raise ValueError("virtual_plc_bridge_url is required for feedback_mode='virtual_plc_http'")
            parsed = urllib.parse.urlparse(self.virtual_plc_bridge_url)
            b_host = parsed.hostname or ""
            if not self.allow_live_hardware and not is_loopback_host(b_host):
                raise PermissionError(f"Blocked non-loopback HTTP bridge host '{b_host}'")
            payload = {
                "aopdBeamBlocked": bool(aopd_blocked),
                "criticalCrash": bool(critical_crash),
                "guardDoorOpen": bool(guard_door_open),
                "requestStop": bool(request_stop or critical_crash),
                "robotSignals": {
                    "partSeated": bool(part_seated),
                    "permitApproach": bool(permit_approach),
                    "readyToBend": bool(ready_to_bend),
                    "holdingPart": bool(holding_part),
                },
            }
            data = json.dumps(payload).encode("utf-8")
            headers = {
                "Content-Type": "application/json",
                "Content-Length": str(len(data)),
                "Connection": "close",
            }
            if self.bridge_session_token:
                headers["X-Hil-Session-Token"] = self.bridge_session_token
            port = parsed.port or (443 if parsed.scheme == "https" else 80)
            path_q = parsed.path or "/"
            if parsed.query:
                path_q = f"{path_q}?{parsed.query}"
            conn = http.client.HTTPConnection(b_host, port, timeout=self.timeout_s)
            try:
                conn.request("POST", path_q, body=data, headers=headers)
                resp = conn.getresponse()
                body = resp.read().decode("utf-8", errors="replace")
                status_code = int(resp.status)
            finally:
                conn.close()
            if status_code >= 400:
                raise RuntimeError(f"VirtualPlcHilBridge returned HTTP {status_code}: {body}")
            self._feedback_sent_count += 1
            return {"mode": "virtual_plc_http", "status": status_code, "response": body}

        # Branch B2: SoftPLC FC16 (DDS[19]=4, DDS[15..16]=[3, seq++], DDS[20]=HandshakeBits)
        with self._lock:
            if self._client is None or not self._client.connected:
                raise ConnectionError("PressbrakeHilModbusDriver is not connected")
            if critical_crash or aopd_blocked or guard_door_open:
                self._client.write_multiple_registers(
                    dds_to_modbus_word(DDS_HOST_SIM_PEDAL_CODE),
                    encode_holding_registers("HOLDING_INT32_CDAB", PEDAL_CODE_EMERGENCY_STOP),
                )
            if request_stop or critical_crash or aopd_blocked:
                self._cmd_seq += 1
                cmd_words = (
                    encode_holding_registers("HOLDING_INT32_CDAB", HOST_CMD_REQUEST_STOP)
                    + encode_holding_registers("HOLDING_INT32_CDAB", self._cmd_seq)
                )
                self._client.write_multiple_registers(
                    dds_to_modbus_word(DDS_HOST_CMD),
                    cmd_words,
                )
            hs_mask = 0
            if part_seated:
                hs_mask |= HANDSHAKE_BIT_PART_SEATED
            if permit_approach:
                hs_mask |= HANDSHAKE_BIT_PERMIT_APPROACH
            if ready_to_bend:
                hs_mask |= HANDSHAKE_BIT_READY_TO_BEND
            if holding_part:
                hs_mask |= HANDSHAKE_BIT_HOLDING_PART
            self._client.write_multiple_registers(
                dds_to_modbus_word(DDS_HOST_SIM_ROBOT_BITS),
                encode_holding_registers("HOLDING_UINT32_CDAB", hs_mask),
            )
            self._feedback_sent_count += 1
            return {
                "mode": "softplc_fc16",
                "cmd_seq": self._cmd_seq,
                "handshake_mask": hs_mask,
            }

    def status_dict(self) -> Dict[str, Any]:
        return {
            "connected": self.connected,
            "host": self.host,
            "port": self.port,
            "feedback_mode": self.feedback_mode,
            "read_count": self._read_count,
            "feedback_sent_count": self._feedback_sent_count,
            "last_error": self._last_error,
            "hardware_authorized": False,
        }


# ---------------------------------------------------------------------------
# Loopback Mock VirtualPlc Modbus TCP Server (1:1 Smc606RegisterMap Layout)
# ---------------------------------------------------------------------------


class MockVirtualPlcModbusServer:
    """Real loopback Modbus TCP server speaking canonical `smc606_register_map.json` CDAB layout."""

    def __init__(self, *, host: str = "127.0.0.1", port: int = 0) -> None:
        if not is_loopback_host(host):
            raise PermissionError(f"MockVirtualPlcModbusServer must bind loopback, got '{host}'")
        self.host = host
        self._requested_port = int(port)
        self.port: int = 0
        self._lock = threading.Lock()
        self._regs: Dict[int, int] = {}
        self._torn_reads_remaining: int = 0
        self._stop_event = threading.Event()
        self._srv_sock: Optional[socket.socket] = None
        self._accept_thread: Optional[threading.Thread] = None

        # Initialize canonical SMC606 SystemHeader registers matching `smc606_register_map.json`
        self.write_dds(DDS_MAGIC, MAGIC_HEADER_VALUE)
        self.write_dds(DDS_MAP_SCHEMA_VERSION, 1)
        self.write_dds(DDS_BOOT_COUNTER, 1)
        self.write_dds(DDS_CORE_HEARTBEAT_SEQ, 1)
        self.write_dds(DDS_PLC_ACK_SEQ, 1)
        self.write_dds(DDS_CYCLE_PHASE_CODE, 3)  # CyclePhase.Bending = 3
        self.write_dds(DDS_SUB_PHASE_CODE, 5)    # SubPhase.BendingPress = 5
        self.write_dds(DDS_TRIGGER_MODE_CODE, 0) # TriggerMode.OperatorPedal = 0
        self.write_dds(DDS_PEDAL_STATE_CODE, PEDAL_CODE_DOWN_BEND)  # PedalCode.DownBend = 3
        self.write_dds(DDS_SAFETY_FLAGS, SAFE_BIT_ALL_AXES_HOMED | SAFE_BIT_HEARTBEAT_HEALTHY | SAFE_BIT_DUAL_SCREW_MODE, unsigned=True)
        self.write_dds(DDS_AUTOMATION_HANDSHAKE_BITS, 0, unsigned=True)
        self.write_dds(DDS_ACTIVE_FAULT_BITMASK, 0, unsigned=True)
        self.write_dds(DDS_Y1Y2_SKEW_NM, 0)
        self.write_dds(DDS_SNAP_SEQ_HEAD, 1)
        self.write_dds(DDS_SCHEMA_CRC32, SCHEMA_FINGERPRINT_CRC32, unsigned=True)
        self.write_dds(DDS_PLC_MONO_MS, 1000)
        self.write_dds(DDS_SNAP_SEQ_TAIL, 1)

    def write_dds(self, dds_index: int, value: int, *, unsigned: bool = False) -> None:
        dtype = "HOLDING_UINT32_CDAB" if unsigned else "HOLDING_INT32_CDAB"
        words = encode_holding_registers(dtype, value)
        base_w = dds_to_modbus_word(dds_index)
        with self._lock:
            self._regs[base_w] = words[0]
            self._regs[base_w + 1] = words[1]

    def read_dds(self, dds_index: int, *, unsigned: bool = False) -> int:
        dtype = "HOLDING_UINT32_CDAB" if unsigned else "HOLDING_INT32_CDAB"
        base_w = dds_to_modbus_word(dds_index)
        with self._lock:
            w0 = self._regs.get(base_w, 0)
            w1 = self._regs.get(base_w + 1, 0)
        return int(decode_holding_registers(dtype, (w0, w1)))

    def set_slot(
        self,
        slot_index: int,
        *,
        cmd_mm: float = 0.0,
        act_mm: float = 0.0,
        motor_equiv_mm: Optional[float] = None,
        vel_mm_s: float = 0.0,
        torque_permille: int = 0,
        axis_state_code: int = 1,
        axis_error_code: int = 0,
        flags: int = 0x0F,
    ) -> None:
        base = DDS_SLOT_BASE + int(slot_index) * DDS_SLOT_STRIDE
        equiv_um = int(round((act_mm if motor_equiv_mm is None else motor_equiv_mm) * 1000.0))
        self.write_dds(base + AXIS_OFF_CMD_POS_UM, int(round(cmd_mm * 1000.0)))
        self.write_dds(base + AXIS_OFF_ACT_POS_UM, int(round(act_mm * 1000.0)))
        self.write_dds(base + AXIS_OFF_MOTOR_EQUIV_UM, equiv_um)
        self.write_dds(base + AXIS_OFF_ACT_VEL_UM_S, int(round(vel_mm_s * 1000.0)))
        self.write_dds(base + AXIS_OFF_ACT_TORQUE_PERMILLE, int(torque_permille))
        self.write_dds(base + AXIS_OFF_AXIS_STATE_CODE, int(axis_state_code))
        self.write_dds(base + AXIS_OFF_AXIS_ERROR_CODE, int(axis_error_code))
        self.write_dds(base + AXIS_OFF_SLOT_FLAGS, int(flags) & 0xFFFFFFFF, unsigned=True)

    def inject_torn_reads(self, count: int) -> None:
        with self._lock:
            self._torn_reads_remaining = max(0, int(count))

    def start(self) -> None:
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((self.host, self._requested_port))
        srv.listen(8)
        srv.settimeout(0.2)
        self._srv_sock = srv
        self.port = int(srv.getsockname()[1])
        self._stop_event.clear()
        self._accept_thread = threading.Thread(target=self._accept_loop, daemon=True)
        self._accept_thread.start()

    def stop(self) -> None:
        self._stop_event.set()
        if self._srv_sock is not None:
            try:
                self._srv_sock.close()
            except OSError:
                pass
            self._srv_sock = None
        if self._accept_thread is not None:
            self._accept_thread.join(timeout=1.5)
            self._accept_thread = None

    def __enter__(self) -> "MockVirtualPlcModbusServer":
        self.start()
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        self.stop()

    def _accept_loop(self) -> None:
        while not self._stop_event.is_set() and self._srv_sock is not None:
            try:
                conn, _addr = self._srv_sock.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            threading.Thread(target=self._handle_client, args=(conn,), daemon=True).start()

    @staticmethod
    def _recv_exact(conn: socket.socket, n: int) -> Optional[bytes]:
        buf = bytearray()
        while len(buf) < n:
            chunk = conn.recv(n - len(buf))
            if not chunk:
                return None
            buf.extend(chunk)
        return bytes(buf)

    def _handle_client(self, conn: socket.socket) -> None:
        conn.settimeout(1.0)
        try:
            while not self._stop_event.is_set():
                try:
                    hdr = self._recv_exact(conn, 7)
                except socket.timeout:
                    continue
                if hdr is None:
                    break
                tx_id, proto_id, length, unit_id = struct.unpack(">HHHB", hdr)
                if proto_id != 0 or length < 2:
                    break
                pdu = self._recv_exact(conn, length - 1)
                if pdu is None:
                    break
                resp_pdu = self._dispatch_pdu(pdu)
                resp_mbap = struct.pack(">HHHB", tx_id, 0, 1 + len(resp_pdu), unit_id)
                conn.sendall(resp_mbap + resp_pdu)
        except OSError:
            pass
        finally:
            try:
                conn.close()
            except OSError:
                pass

    def _dispatch_pdu(self, pdu: bytes) -> bytes:
        fc = pdu[0]
        if fc == 0x03 and len(pdu) >= 5:
            start_addr, count = struct.unpack(">HH", pdu[1:5])
            tail_w0 = dds_to_modbus_word(DDS_SNAP_SEQ_TAIL)
            with self._lock:
                vals = [self._regs.get(start_addr + i, 0) & 0xFFFF for i in range(count)]
                if (
                    self._torn_reads_remaining > 0
                    and start_addr <= tail_w0
                    and (start_addr + count) >= (tail_w0 + 2)
                ):
                    self._torn_reads_remaining -= 1
                    head_w0 = dds_to_modbus_word(DDS_SNAP_SEQ_HEAD)
                    head_seq = int(
                        decode_holding_registers(
                            "HOLDING_INT32_CDAB",
                            (self._regs.get(head_w0, 0), self._regs.get(head_w0 + 1, 0)),
                        )
                    )
                    bad_words = encode_holding_registers("HOLDING_INT32_CDAB", head_seq + 99)
                    idx_rel = tail_w0 - start_addr
                    vals[idx_rel] = bad_words[0]
                    vals[idx_rel + 1] = bad_words[1]
            packed = struct.pack(f">{count}H", *vals)
            return struct.pack(">BB", 0x03, len(packed)) + packed

        if fc == 0x10 and len(pdu) >= 6:
            start_addr, count, byte_count = struct.unpack(">HHB", pdu[1:6])
            if byte_count == 2 * count and len(pdu) >= 6 + byte_count:
                vals = struct.unpack(f">{count}H", pdu[6 : 6 + byte_count])
                with self._lock:
                    for i, v in enumerate(vals):
                        self._regs[start_addr + i] = int(v) & 0xFFFF
                return struct.pack(">BHH", 0x10, start_addr, count)

        return struct.pack(">BB", fc | 0x80, 0x01)
