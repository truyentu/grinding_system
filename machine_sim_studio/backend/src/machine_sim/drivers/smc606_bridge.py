"""Leadshine SMC606-IEC Live SIL/HIL Bridge & Loopback SoftPLC (Milestone M4.3).

Grounded in `smc606 docs/SMC606_IEC_CAPABILITY_GUIDE.md` (§1.1, §3.1 #4/#6/#13, §4.9):
- Pure Python stdlib networking (`socket`, `struct`, `threading`, `json`, `ipaddress`).
- Genuine Modbus TCP MBAP framing (`FC01`, `FC03`, `FC15`, `FC16`) AND Raw TCP
  newline-delimited JSON protocol (default port `5000`).
- Real localhost `MockSMC606SoftPLC` TCP server (`127.0.0.1:0`) for end-to-end SIL testing.
- Industrial Hardware Safety Mandate:
  1. `allow_live_hardware: bool = False` by default — rejects any non-loopback host
     (including SMC606 default IP `192.168.1.3`) with `PermissionError`.
  2. Hard-limit group interlock (§3.1 #4): whenever ANY axis exceeds `EL+` or `EL-`,
     asserts BOTH per-axis limit coils (`M4..M9` / `M10..M15`) AND `M1 = GroupStopInterlock`.
"""

from __future__ import annotations

import ipaddress
import json
import socket
import struct
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import TYPE_CHECKING, Any, Callable, Dict, List, Literal, Mapping, Optional, Sequence, Tuple, Union

from machine_sim.core.collision_engine import (
    CollisionEngine,
    CollisionReport,
    ProcessIOState,
    _aabb_tuples_overlap,
    _compute_world_aabb_tuple,
)
from machine_sim.core.geometry_builder import LinkSolid, build_link_solid
from machine_sim.core.kinematic_tree import KinematicState, KinematicTreeSolver
from machine_sim.core.manifest_schema import MachineManifest
from machine_sim.core.virtual_sensors import ProbeTriggerEvent, VirtualSensorEngine
from machine_sim.drivers.trajectory_player import WORKPIECE_ID, home_axes_for_manifest

if TYPE_CHECKING:
    from machine_sim.drivers.headless_batch import ConservativeCollisionEvaluator

BridgeProtocol = Literal["modbus_tcp", "raw_tcp"]


def is_loopback_host(host: str) -> bool:
    """Return True iff `host` strictly refers to local loopback (`127.0.0.0/8`, `::1`, `localhost`)."""
    cleaned = host.strip().lower()
    if not cleaned:
        return False
    if cleaned == "localhost":
        return True
    if cleaned.startswith("[") and cleaned.endswith("]"):
        cleaned = cleaned[1:-1]
    try:
        return ipaddress.ip_address(cleaned).is_loopback
    except ValueError:
        return False


class SMC606RegisterMap:
    """SMC606-IEC 0-based wire protocol register & coil map (HMI lib §3.1 #13 / §4.9).

    PLC 0-based wire addresses corresponding to 1-based HMI addresses:
    - `DWS[0]`      -> wire `0`      (HMI `4x_1`)     : 16-bit control/status bitmask
    - `DR[0..5]`    -> wire `30000`  (HMI `4x_30001`) : 6 x float32 commanded axis positions
    - `DR[10..15]`  -> wire `30020`  (HMI `4x_30021`) : 6 x float32 latched `q(t*)` (`LTC0`)
    - `M0..M15`     -> wire `0..15`  (HMI `0x_1..16`) : virtual I/O & interlock coils
    """

    DEFAULT_AXIS_ORDER: Tuple[str, ...] = ("X", "Y", "Z", "C", "B", "U")
    NUM_AXES: int = 6

    DWS_CTRL_ADDR: int = 0
    DR_CMD_POS_BASE: int = 30000
    DR_LATCH_POS_BASE: int = 30020

    # DWS[0] control/status bitmask
    BIT_SPINDLE_ON: int = 1 << 0
    BIT_IS_RAPID: int = 1 << 1
    BIT_PROBE_ARMED: int = 1 << 2
    BIT_CYCLE_RUNNING: int = 1 << 3

    # Coils M0..M15 (wire addr 0..15)
    COIL_IN20_PROBE: int = 0
    COIL_GROUP_STOP_INTERLOCK: int = 1
    COIL_CRITICAL_CRASH: int = 2
    COIL_SETTER_OVERTRAVEL_BROKEN: int = 3
    COIL_EL_P_BASE: int = 4   # M4..M9  = EL+[0..5]
    COIL_EL_N_BASE: int = 10  # M10..M15 = EL-[0..5]
    TOTAL_COILS: int = 16

    @staticmethod
    def pack_floats(values: Sequence[float]) -> List[int]:
        """Pack float sequence into big-endian IEEE 754 float32 uint16 register pairs."""
        regs: List[int] = []
        for val in values:
            hi, lo = struct.unpack(">HH", struct.pack(">f", float(val)))
            regs.append(hi)
            regs.append(lo)
        return regs

    @staticmethod
    def unpack_floats(regs: Sequence[int]) -> List[float]:
        """Unpack big-endian IEEE 754 float32 uint16 register pairs into floats."""
        if len(regs) % 2 != 0:
            raise ValueError(f"Expected even number of 16-bit registers, got {len(regs)}")
        out: List[float] = []
        for i in range(0, len(regs), 2):
            hi = int(regs[i]) & 0xFFFF
            lo = int(regs[i + 1]) & 0xFFFF
            out.append(float(struct.unpack(">f", struct.pack(">HH", hi, lo))[0]))
        return out


def _recv_exact(sock: socket.socket, n_bytes: int) -> bytes:
    """Read exactly `n_bytes` from a blocking TCP socket, raising ConnectionError on EOF."""
    chunks: List[bytes] = []
    remaining = n_bytes
    while remaining > 0:
        data = sock.recv(remaining)
        if not data:
            raise ConnectionError("Peer closed TCP connection")
        chunks.append(data)
        remaining -= len(data)
    return b"".join(chunks)


class ModbusTcpClient:
    """Pure-stdlib Modbus TCP client with genuine MBAP framing (FC01/FC03/FC15/FC16)."""

    def __init__(
        self,
        host: str,
        port: int = 502,
        *,
        unit_id: int = 1,
        timeout_s: float = 2.0,
    ) -> None:
        self.host = host
        self.port = int(port)
        self.unit_id = int(unit_id) & 0xFF
        self.timeout_s = float(timeout_s)
        self._sock: Optional[socket.socket] = None
        self._tx_id: int = 0
        self._lock = threading.Lock()

    @property
    def connected(self) -> bool:
        return self._sock is not None

    def connect(self) -> None:
        with self._lock:
            if self._sock is not None:
                return
            sock = socket.create_connection((self.host, self.port), timeout=self.timeout_s)
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            sock.settimeout(self.timeout_s)
            self._sock = sock

    def close(self) -> None:
        with self._lock:
            if self._sock is not None:
                try:
                    self._sock.close()
                except OSError:
                    pass
                self._sock = None

    def _exchange(self, pdu: bytes) -> bytes:
        with self._lock:
            if self._sock is None:
                raise ConnectionError("ModbusTcpClient is not connected")
            self._tx_id = (self._tx_id + 1) & 0xFFFF
            if self._tx_id == 0:
                self._tx_id = 1
            tx_id = self._tx_id
            mbap = struct.pack(">HHHB", tx_id, 0, 1 + len(pdu), self.unit_id)
            self._sock.sendall(mbap + pdu)

            resp_hdr = _recv_exact(self._sock, 7)
            resp_tx, resp_proto, resp_len, _resp_unit = struct.unpack(">HHHB", resp_hdr)
            if resp_tx != tx_id or resp_proto != 0 or resp_len < 2:
                raise RuntimeError(
                    f"Invalid Modbus MBAP response header (tx={resp_tx}, proto={resp_proto}, len={resp_len})"
                )
            resp_pdu = _recv_exact(self._sock, resp_len - 1)
            if resp_pdu[0] & 0x80:
                exc_code = resp_pdu[1] if len(resp_pdu) > 1 else 0
                raise RuntimeError(
                    f"Modbus exception on FC 0x{resp_pdu[0] & 0x7F:02X}: code {exc_code}"
                )
            return resp_pdu

    def read_coils(self, address: int, count: int) -> List[bool]:
        """FC01: Read `count` coils starting at 0-based `address`."""
        pdu = struct.pack(">BHH", 0x01, int(address) & 0xFFFF, int(count) & 0xFFFF)
        resp = self._exchange(pdu)
        if resp[0] != 0x01 or len(resp) < 2:
            raise RuntimeError("Malformed FC01 response")
        byte_count = resp[1]
        data = resp[2 : 2 + byte_count]
        return [bool((data[i // 8] >> (i % 8)) & 1) for i in range(count)]

    def read_holding_registers(self, address: int, count: int) -> List[int]:
        """FC03: Read `count` 16-bit holding registers starting at 0-based `address`."""
        pdu = struct.pack(">BHH", 0x03, int(address) & 0xFFFF, int(count) & 0xFFFF)
        resp = self._exchange(pdu)
        if resp[0] != 0x03 or len(resp) < 2 + 2 * count:
            raise RuntimeError("Malformed FC03 response")
        return list(struct.unpack(f">{count}H", resp[2 : 2 + 2 * count]))

    def write_multiple_coils(self, address: int, values: Sequence[bool]) -> None:
        """FC15: Write multiple coils starting at 0-based `address` (LSB-first bit packing)."""
        count = len(values)
        byte_count = (count + 7) // 8
        buf = bytearray(byte_count)
        for idx, bit in enumerate(values):
            if bit:
                buf[idx // 8] |= 1 << (idx % 8)
        pdu = (
            struct.pack(">BHHB", 0x0F, int(address) & 0xFFFF, count, byte_count)
            + bytes(buf)
        )
        resp = self._exchange(pdu)
        if resp[0] != 0x0F:
            raise RuntimeError("Malformed FC15 response")

    def write_multiple_registers(self, address: int, values: Sequence[int]) -> None:
        """FC16: Write multiple 16-bit holding registers starting at 0-based `address`."""
        count = len(values)
        packed = struct.pack(f">{count}H", *(int(v) & 0xFFFF for v in values))
        pdu = (
            struct.pack(">BHHB", 0x10, int(address) & 0xFFFF, count, 2 * count)
            + packed
        )
        resp = self._exchange(pdu)
        if resp[0] != 0x10:
            raise RuntimeError("Malformed FC16 response")


class RawTcpClient:
    """Pure-stdlib Raw TCP client using newline-delimited JSON frames (default port 5000)."""

    def __init__(self, host: str, port: int = 5000, *, timeout_s: float = 2.0) -> None:
        self.host = host
        self.port = int(port)
        self.timeout_s = float(timeout_s)
        self._sock: Optional[socket.socket] = None
        self._rx_buf = bytearray()
        self._lock = threading.Lock()

    @property
    def connected(self) -> bool:
        return self._sock is not None

    def connect(self) -> None:
        with self._lock:
            if self._sock is not None:
                return
            sock = socket.create_connection((self.host, self.port), timeout=self.timeout_s)
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            sock.settimeout(self.timeout_s)
            self._sock = sock
            self._rx_buf.clear()

    def close(self) -> None:
        with self._lock:
            if self._sock is not None:
                try:
                    self._sock.close()
                except OSError:
                    pass
                self._sock = None
            self._rx_buf.clear()

    def _send_and_recv(self, payload: Mapping[str, Any]) -> Dict[str, Any]:
        with self._lock:
            if self._sock is None:
                raise ConnectionError("RawTcpClient is not connected")
            encoded = (json.dumps(payload, separators=(",", ":")) + "\n").encode("utf-8")
            self._sock.sendall(encoded)
            while True:
                nl_idx = self._rx_buf.find(b"\n")
                if nl_idx >= 0:
                    line = bytes(self._rx_buf[:nl_idx])
                    del self._rx_buf[: nl_idx + 1]
                    return json.loads(line.decode("utf-8"))
                chunk = self._sock.recv(4096)
                if not chunk:
                    raise ConnectionError("Peer closed Raw TCP connection")
                self._rx_buf.extend(chunk)

    def read_state(self) -> Dict[str, Any]:
        return self._send_and_recv({"cmd": "read_state"})

    def write_feedback(
        self,
        *,
        coils: Sequence[bool],
        latched_axes: Optional[Mapping[str, float]] = None,
    ) -> Dict[str, Any]:
        msg: Dict[str, Any] = {
            "cmd": "write_feedback",
            "coils": [bool(c) for c in coils],
        }
        if latched_axes is not None:
            msg["latched_axes"] = {k: float(v) for k, v in latched_axes.items()}
        return self._send_and_recv(msg)


class MockSMC606SoftPLC:
    """Real localhost TCP SIL SoftPLC server supporting both Modbus TCP MBAP and Raw TCP."""

    def __init__(
        self,
        *,
        protocol: BridgeProtocol = "modbus_tcp",
        host: str = "127.0.0.1",
        port: int = 0,
        axis_order: Sequence[str] = SMC606RegisterMap.DEFAULT_AXIS_ORDER,
    ) -> None:
        if not is_loopback_host(host):
            raise PermissionError("MockSMC606SoftPLC may only bind to a loopback address")
        self.protocol: BridgeProtocol = protocol
        self.host = host
        self._requested_port = int(port)
        self.port: int = int(port)
        self.axis_order: Tuple[str, ...] = tuple(axis_order[: SMC606RegisterMap.NUM_AXES])

        self._lock = threading.Lock()
        self._registers: Dict[int, int] = {SMC606RegisterMap.DWS_CTRL_ADDR: 0}
        for i in range(SMC606RegisterMap.NUM_AXES * 2):
            self._registers[SMC606RegisterMap.DR_CMD_POS_BASE + i] = 0
            self._registers[SMC606RegisterMap.DR_LATCH_POS_BASE + i] = 0
        self._coils: Dict[int, bool] = {i: False for i in range(SMC606RegisterMap.TOTAL_COILS)}

        self._stop_event = threading.Event()
        self._server_sock: Optional[socket.socket] = None
        self._accept_thread: Optional[threading.Thread] = None
        self._client_socks: List[socket.socket] = []
        self._client_threads: List[threading.Thread] = []

    def start(self) -> "MockSMC606SoftPLC":
        if self._server_sock is not None:
            return self
        self._stop_event.clear()
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((self.host, self._requested_port))
        srv.listen(8)
        srv.settimeout(0.1)
        self._server_sock = srv
        self.port = int(srv.getsockname()[1])

        t = threading.Thread(
            target=self._accept_loop,
            name=f"MockSMC606SoftPLC-{self.protocol}-{self.port}",
            daemon=True,
        )
        self._accept_thread = t
        t.start()
        return self

    def stop(self) -> None:
        self._stop_event.set()
        if self._server_sock is not None:
            try:
                self._server_sock.close()
            except OSError:
                pass
            self._server_sock = None
        with self._lock:
            socks = list(self._client_socks)
            self._client_socks.clear()
        for cs in socks:
            try:
                cs.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                cs.close()
            except OSError:
                pass
        if self._accept_thread is not None:
            self._accept_thread.join(timeout=1.5)
            self._accept_thread = None
        for ct in self._client_threads:
            ct.join(timeout=1.0)
        self._client_threads.clear()

    def __enter__(self) -> "MockSMC606SoftPLC":
        return self.start()

    def __exit__(self, _exc_type: Any, _exc_val: Any, _exc_tb: Any) -> None:
        self.stop()

    def _accept_loop(self) -> None:
        srv = self._server_sock
        while not self._stop_event.is_set() and srv is not None:
            try:
                conn, _addr = srv.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            conn.settimeout(0.2)
            handler = (
                self._handle_modbus_client
                if self.protocol == "modbus_tcp"
                else self._handle_raw_tcp_client
            )
            ct = threading.Thread(target=handler, args=(conn,), daemon=True)
            with self._lock:
                self._client_socks.append(conn)
                self._client_threads = [t for t in self._client_threads if t.is_alive()]
                self._client_threads.append(ct)
            ct.start()

    def _cleanup_client(self, conn: socket.socket, thread: threading.Thread) -> None:
        try:
            conn.close()
        except OSError:
            pass
        with self._lock:
            try:
                self._client_socks.remove(conn)
            except ValueError:
                pass
            try:
                self._client_threads.remove(thread)
            except ValueError:
                pass

    def _handle_modbus_client(self, conn: socket.socket) -> None:
        try:
            while not self._stop_event.is_set():
                try:
                    hdr = _recv_exact(conn, 7)
                except socket.timeout:
                    continue
                except (ConnectionError, OSError):
                    break
                tx_id, proto_id, length, unit_id = struct.unpack(">HHHB", hdr)
                if proto_id != 0 or length < 2:
                    break
                try:
                    pdu = _recv_exact(conn, length - 1)
                except (socket.timeout, ConnectionError, OSError):
                    break
                resp_pdu = self._process_modbus_pdu(pdu)
                resp_hdr = struct.pack(">HHHB", tx_id, 0, 1 + len(resp_pdu), unit_id)
                try:
                    conn.sendall(resp_hdr + resp_pdu)
                except OSError:
                    break
        finally:
            self._cleanup_client(conn, threading.current_thread())

    def _process_modbus_pdu(self, pdu: bytes) -> bytes:
        fc = pdu[0]
        with self._lock:
            if fc == 0x01 and len(pdu) >= 5:
                addr, count = struct.unpack(">HH", pdu[1:5])
                byte_count = (count + 7) // 8
                buf = bytearray(byte_count)
                for i in range(count):
                    if self._coils.get(addr + i, False):
                        buf[i // 8] |= 1 << (i % 8)
                return struct.pack(">BB", 0x01, byte_count) + bytes(buf)

            if fc == 0x03 and len(pdu) >= 5:
                addr, count = struct.unpack(">HH", pdu[1:5])
                vals = [self._registers.get(addr + i, 0) & 0xFFFF for i in range(count)]
                return struct.pack(f">BB{count}H", 0x03, 2 * count, *vals)

            if fc == 0x0F and len(pdu) >= 6:
                addr, count, byte_count = struct.unpack(">HHB", pdu[1:6])
                data = pdu[6 : 6 + byte_count]
                for i in range(count):
                    bit = bool((data[i // 8] >> (i % 8)) & 1) if (i // 8) < len(data) else False
                    self._coils[addr + i] = bit
                return struct.pack(">BHH", 0x0F, addr, count)

            if fc == 0x10 and len(pdu) >= 6:
                addr, count, byte_count = struct.unpack(">HHB", pdu[1:6])
                raw = pdu[6 : 6 + byte_count]
                vals = struct.unpack(f">{count}H", raw)
                for i, v in enumerate(vals):
                    self._registers[addr + i] = int(v) & 0xFFFF
                return struct.pack(">BHH", 0x10, addr, count)

        # Illegal function exception
        return struct.pack(">BB", (fc | 0x80) & 0xFF, 0x01)

    def _handle_raw_tcp_client(self, conn: socket.socket) -> None:
        rx_buf = bytearray()
        try:
            while not self._stop_event.is_set():
                try:
                    chunk = conn.recv(4096)
                except socket.timeout:
                    continue
                except OSError:
                    break
                if not chunk:
                    break
                rx_buf.extend(chunk)
                while True:
                    nl_idx = rx_buf.find(b"\n")
                    if nl_idx < 0:
                        break
                    line = bytes(rx_buf[:nl_idx])
                    del rx_buf[: nl_idx + 1]
                    if not line.strip():
                        continue
                    try:
                        req = json.loads(line.decode("utf-8"))
                        resp = self._process_raw_json(req)
                    except Exception as exc:  # pragma: no cover - defensive wire guard
                        resp = {"ok": False, "error": str(exc)}
                    try:
                        conn.sendall((json.dumps(resp, separators=(",", ":")) + "\n").encode("utf-8"))
                    except OSError:
                        return
        finally:
            self._cleanup_client(conn, threading.current_thread())

    def _process_raw_json(self, req: Mapping[str, Any]) -> Dict[str, Any]:
        cmd = req.get("cmd")
        with self._lock:
            if cmd == "read_state":
                regs = [
                    self._registers.get(SMC606RegisterMap.DR_CMD_POS_BASE + i, 0)
                    for i in range(SMC606RegisterMap.NUM_AXES * 2)
                ]
                floats = SMC606RegisterMap.unpack_floats(regs)
                dws0 = self._registers.get(SMC606RegisterMap.DWS_CTRL_ADDR, 0)
                return {
                    "ok": True,
                    "axes": {
                        ax: floats[idx] for idx, ax in enumerate(self.axis_order)
                    },
                    "dws0": int(dws0),
                    "spindle_on": bool(dws0 & SMC606RegisterMap.BIT_SPINDLE_ON),
                    "is_rapid": bool(dws0 & SMC606RegisterMap.BIT_IS_RAPID),
                    "probe_armed": bool(dws0 & SMC606RegisterMap.BIT_PROBE_ARMED),
                    "cycle_running": bool(dws0 & SMC606RegisterMap.BIT_CYCLE_RUNNING),
                }
            if cmd == "write_feedback":
                coils_in = req.get("coils", ())
                for idx, val in enumerate(coils_in):
                    self._coils[idx] = bool(val)
                latched_in = req.get("latched_axes")
                if isinstance(latched_in, Mapping):
                    vals = [float(latched_in.get(ax, 0.0)) for ax in self.axis_order]
                    packed = SMC606RegisterMap.pack_floats(vals)
                    for idx, rval in enumerate(packed):
                        self._registers[SMC606RegisterMap.DR_LATCH_POS_BASE + idx] = rval
                return {"ok": True}
        return {"ok": False, "error": f"Unknown command: {cmd!r}"}

    # --- PLC-side SIL control & inspection helpers ---

    def set_commanded_pose(
        self,
        axes: Mapping[str, float],
        *,
        spindle_on: bool = False,
        is_rapid: bool = False,
        probe_armed: bool = False,
        cycle_running: bool = True,
    ) -> None:
        """Write commanded 6-axis pose (`DR[0..5]`) and control mask (`DWS[0]`) into PLC RAM."""
        ordered = [float(axes.get(ax, 0.0)) for ax in self.axis_order]
        packed = SMC606RegisterMap.pack_floats(ordered)
        dws0 = 0
        if spindle_on:
            dws0 |= SMC606RegisterMap.BIT_SPINDLE_ON
        if is_rapid:
            dws0 |= SMC606RegisterMap.BIT_IS_RAPID
        if probe_armed:
            dws0 |= SMC606RegisterMap.BIT_PROBE_ARMED
        if cycle_running:
            dws0 |= SMC606RegisterMap.BIT_CYCLE_RUNNING

        with self._lock:
            for idx, rval in enumerate(packed):
                self._registers[SMC606RegisterMap.DR_CMD_POS_BASE + idx] = rval
            self._registers[SMC606RegisterMap.DWS_CTRL_ADDR] = dws0

    def get_feedback_coils(self) -> Dict[str, Any]:
        """Inspect virtual I/O feedback coils (`M0..M15`) currently stored in PLC RAM."""
        with self._lock:
            el_p = {
                ax: bool(self._coils.get(SMC606RegisterMap.COIL_EL_P_BASE + i, False))
                for i, ax in enumerate(self.axis_order)
            }
            el_n = {
                ax: bool(self._coils.get(SMC606RegisterMap.COIL_EL_N_BASE + i, False))
                for i, ax in enumerate(self.axis_order)
            }
            return {
                "IN20_Probe": bool(self._coils.get(SMC606RegisterMap.COIL_IN20_PROBE, False)),
                "group_stop_interlock": bool(
                    self._coils.get(SMC606RegisterMap.COIL_GROUP_STOP_INTERLOCK, False)
                ),
                "critical_crash": bool(
                    self._coils.get(SMC606RegisterMap.COIL_CRITICAL_CRASH, False)
                ),
                "setter_overtravel_broken": bool(
                    self._coils.get(SMC606RegisterMap.COIL_SETTER_OVERTRAVEL_BROKEN, False)
                ),
                "EL_P": el_p,
                "EL_N": el_n,
            }

    def get_latched_axes(self) -> Dict[str, float]:
        """Unpack latched `LTC0` (`IN20`) pose `q(t*)` from `DR[10..15]` (`30020..30031`)."""
        with self._lock:
            regs = [
                self._registers.get(SMC606RegisterMap.DR_LATCH_POS_BASE + i, 0)
                for i in range(SMC606RegisterMap.NUM_AXES * 2)
            ]
        floats = SMC606RegisterMap.unpack_floats(regs)
        return {ax: floats[idx] for idx, ax in enumerate(self.axis_order)}


@dataclass
class BridgeStepResult:
    """Single synchronized SIL/HIL scan result returned by `SMC606_LiveBridgeDriver.sync_once()`."""

    axes: Dict[str, float]
    spindle_on: bool
    is_rapid: bool
    probe_armed: bool
    kin_state: KinematicState
    collision_report: CollisionReport
    probe_event: Optional[ProbeTriggerEvent]
    in20_probe: bool
    el_p: Dict[str, bool]
    el_n: Dict[str, bool]
    group_stop_interlock: bool
    critical_crash: bool
    setter_overtravel_broken: bool
    latched_axes: Optional[Dict[str, float]]
    core_step_ms: float
    total_step_ms: float


class SMC606_LiveBridgeDriver:
    """50 Hz Live SIL/HIL Bridge synchronizing an SMC606-IEC SoftPLC/PLC with the headless core."""

    def __init__(
        self,
        manifest: MachineManifest,
        *,
        protocol: BridgeProtocol = "modbus_tcp",
        host: str = "127.0.0.1",
        port: Optional[int] = None,
        hz: float = 50.0,
        allow_live_hardware: bool = False,
        base_dir: Optional[Union[str, Path]] = None,
        solids: Optional[Dict[str, LinkSolid]] = None,
        workpiece_solid: Optional[LinkSolid] = None,
        solver: Optional[KinematicTreeSolver] = None,
        collision: Optional[CollisionEngine] = None,
        sensors: Optional[VirtualSensorEngine] = None,
        axis_order: Sequence[str] = SMC606RegisterMap.DEFAULT_AXIS_ORDER,
        unit_id: int = 1,
        timeout_s: float = 2.0,
        on_step_callback: Optional[Callable[[BridgeStepResult], None]] = None,
    ) -> None:
        if protocol not in ("modbus_tcp", "raw_tcp"):
            raise ValueError(f"Unsupported SMC606 protocol: {protocol!r}")
        if not allow_live_hardware and not is_loopback_host(host):
            raise PermissionError(
                f"Blocked connection to non-loopback PLC host '{host}' because "
                "allow_live_hardware=False. Set allow_live_hardware=True only with "
                "explicit hardware authorization."
            )

        self.manifest = manifest
        self.protocol: BridgeProtocol = protocol
        self.host = host
        self.port = int(port) if port is not None else (502 if protocol == "modbus_tcp" else 5000)
        self.hz = max(1.0, min(250.0, float(hz)))
        self.allow_live_hardware = bool(allow_live_hardware)
        self.axis_order: Tuple[str, ...] = tuple(axis_order[: SMC606RegisterMap.NUM_AXES])
        self.unit_id = int(unit_id)
        self.timeout_s = float(timeout_s)
        self._on_step_callback = on_step_callback

        self.solids: Dict[str, LinkSolid] = (
            dict(solids)
            if solids is not None
            else {link.id: build_link_solid(link, base_dir=base_dir) for link in manifest.links}
        )
        self.solver = solver if solver is not None else KinematicTreeSolver(manifest)
        self.collision = (
            collision if collision is not None else CollisionEngine(manifest, self.solids)
        )
        self.sensors = (
            sensors
            if sensors is not None
            else VirtualSensorEngine(manifest, self.solver, self.solids)
        )
        if workpiece_solid is not None:
            self.collision.set_dynamic_solid(
                WORKPIECE_ID, workpiece_solid, mount_name="workpiece"
            )
            self.sensors.set_dynamic_solid(
                WORKPIECE_ID, workpiece_solid, mount_name="workpiece"
            )

        # Exact real-time collision evaluator (conservative concave-shell pruning; all links active!)
        from machine_sim.drivers.headless_batch import ConservativeCollisionEvaluator

        self._evaluator = ConservativeCollisionEvaluator(
            self.collision, evaluate_watchlist=False
        )
        self._all_sensor_ids = {s.id for s in manifest.virtual_sensors}
        self._sensor_targets: List[Tuple[str, List[str]]] = [
            (s.sensor_link, self.sensors._resolve_target_ids(s))
            for s in manifest.virtual_sensors
        ]

        self._modbus_client: Optional[ModbusTcpClient] = None
        self._raw_client: Optional[RawTcpClient] = None
        self._io_lock = threading.Lock()
        self._state_lock = threading.Lock()
        self._stop_event = threading.Event()
        self._loop_thread: Optional[threading.Thread] = None

        self._prev_axes: Dict[str, float] = home_axes_for_manifest(manifest)
        self._in20_latched: bool = False
        self._setter_overtravel_broken: bool = False
        self._last_latched_axes: Optional[Dict[str, float]] = None
        self._last_probe_event: Optional[ProbeTriggerEvent] = None

        self.cycle_count: int = 0
        self.last_step_ms: float = 0.0
        self.last_result: Optional[BridgeStepResult] = None
        self._virtual_io: Dict[str, Any] = {
            "IN20_Probe": False,
            "EL_P": {},
            "EL_N": {},
            "group_stop_interlock": False,
        }

    @property
    def connected(self) -> bool:
        if self.protocol == "modbus_tcp":
            return self._modbus_client is not None and self._modbus_client.connected
        return self._raw_client is not None and self._raw_client.connected

    def connect(self) -> None:
        if not self.allow_live_hardware and not is_loopback_host(self.host):
            raise PermissionError(
                f"Blocked connection to non-loopback PLC host '{self.host}' (allow_live_hardware=False)"
            )
        with self._io_lock:
            if self.protocol == "modbus_tcp":
                if self._modbus_client is None:
                    self._modbus_client = ModbusTcpClient(
                        self.host,
                        self.port,
                        unit_id=self.unit_id,
                        timeout_s=self.timeout_s,
                    )
                self._modbus_client.connect()
            else:
                if self._raw_client is None:
                    self._raw_client = RawTcpClient(
                        self.host, self.port, timeout_s=self.timeout_s
                    )
                self._raw_client.connect()

    def disconnect(self) -> None:
        with self._io_lock:
            if self._modbus_client is not None:
                self._modbus_client.close()
                self._modbus_client = None
            if self._raw_client is not None:
                self._raw_client.close()
                self._raw_client = None

    def _read_plc_command(self) -> Tuple[Dict[str, float], bool, bool, bool]:
        with self._io_lock:
            if self.protocol == "modbus_tcp":
                if self._modbus_client is None or not self._modbus_client.connected:
                    raise ConnectionError("SMC606 Modbus TCP client is not connected")
                pos_regs = self._modbus_client.read_holding_registers(
                    SMC606RegisterMap.DR_CMD_POS_BASE, SMC606RegisterMap.NUM_AXES * 2
                )
                dws_regs = self._modbus_client.read_holding_registers(
                    SMC606RegisterMap.DWS_CTRL_ADDR, 1
                )
                floats = SMC606RegisterMap.unpack_floats(pos_regs)
                dws0 = dws_regs[0]
                axes_raw = {ax: floats[i] for i, ax in enumerate(self.axis_order)}
                return (
                    axes_raw,
                    bool(dws0 & SMC606RegisterMap.BIT_SPINDLE_ON),
                    bool(dws0 & SMC606RegisterMap.BIT_IS_RAPID),
                    bool(dws0 & SMC606RegisterMap.BIT_PROBE_ARMED),
                )
            if self._raw_client is None or not self._raw_client.connected:
                raise ConnectionError("SMC606 Raw TCP client is not connected")
            resp = self._raw_client.read_state()
            axes_in = resp.get("axes", {})
            axes_raw = {ax: float(axes_in.get(ax, 0.0)) for ax in self.axis_order}
            return (
                axes_raw,
                bool(resp.get("spindle_on", False)),
                bool(resp.get("is_rapid", False)),
                bool(resp.get("probe_armed", False)),
            )

    def _write_plc_feedback(
        self,
        coils: Sequence[bool],
        latched_axes: Optional[Mapping[str, float]],
    ) -> None:
        with self._io_lock:
            if self.protocol == "modbus_tcp":
                if self._modbus_client is None or not self._modbus_client.connected:
                    raise ConnectionError("SMC606 Modbus TCP client is not connected")
                if latched_axes is not None:
                    ordered = [float(latched_axes.get(ax, 0.0)) for ax in self.axis_order]
                    regs = SMC606RegisterMap.pack_floats(ordered)
                    self._modbus_client.write_multiple_registers(
                        SMC606RegisterMap.DR_LATCH_POS_BASE, regs
                    )
                self._modbus_client.write_multiple_coils(0, coils)
            else:
                if self._raw_client is None or not self._raw_client.connected:
                    raise ConnectionError("SMC606 Raw TCP client is not connected")
                self._raw_client.write_feedback(coils=coils, latched_axes=latched_axes)

    def _probe_aabb_may_contact(self, kin_state: KinematicState) -> bool:
        for s_link, targets in self._sensor_targets:
            s_gc = self._evaluator._geom_caches.get(s_link)
            s_pose = kin_state.link_poses.get(s_link)
            if s_gc is None or s_pose is None:
                continue
            s_aabb = _compute_world_aabb_tuple(s_gc.local_center, s_gc.local_half, s_pose)
            for tid in targets:
                t_gc = self._evaluator._geom_caches.get(tid)
                if t_gc is None:
                    continue
                if tid in kin_state.link_poses:
                    t_pose = kin_state.link_poses[tid]
                elif tid in self.collision._dynamic_solids:
                    _sol, mname = self.collision._dynamic_solids[tid]
                    t_pose = (
                        kin_state.mount_poses[mname]
                        if (mname is not None and mname in kin_state.mount_poses)
                        else None
                    )
                else:
                    t_pose = None
                if t_pose is None:
                    continue
                t_aabb = _compute_world_aabb_tuple(t_gc.local_center, t_gc.local_half, t_pose)
                if _aabb_tuples_overlap(s_aabb, t_aabb):
                    return True
        return False

    def sync_once(self) -> BridgeStepResult:
        """Perform one deterministic PLC-read -> Core-step -> PLC-feedback cycle."""
        t_total_0 = time.perf_counter()
        raw_axes, spindle_on, is_rapid, probe_armed = self._read_plc_command()

        # Restrict axis dict to machine's configured axes for FK & sensors
        active_axes: Dict[str, float] = {
            ax: float(raw_axes.get(ax, 0.0)) for ax in self.manifest.axis_mapping
        }

        t_core_0 = time.perf_counter()

        # 1. Forward Kinematics
        kin_state = self.solver.solve(active_axes, enforce_limits=False)

        # 2. Hard-limit evaluation (EL+ / EL-) per SMC606 §3.1 #4
        el_p: Dict[str, bool] = {}
        el_n: Dict[str, bool] = {}
        for ax in self.axis_order:
            jid = self.manifest.axis_mapping.get(ax)
            if jid is None:
                el_p[ax] = False
                el_n[ax] = False
                continue
            joint = self.manifest.get_joint(jid)
            if joint.limits is not None and not joint.continuous:
                lo, hi = joint.limits
                val = active_axes[ax]
                el_p[ax] = val > hi + 1e-9
                el_n[ax] = val < lo - 1e-9
            else:
                el_p[ax] = False
                el_n[ax] = False

        # 3. Virtual Probe (`LTC0` / `IN20`) with < 0.1 um bisection when armed
        probe_event: Optional[ProbeTriggerEvent] = None
        latched_to_write: Optional[Dict[str, float]] = None
        if not probe_armed:
            self._in20_latched = False
            self._setter_overtravel_broken = False
        elif not self._in20_latched and self._all_sensor_ids:
            if self._probe_aabb_may_contact(kin_state):
                probe_io = ProcessIOState(
                    spindle_on=spindle_on,
                    is_rapid=is_rapid,
                    armed_probes=set(self._all_sensor_ids),
                )
                ev = self.sensors.check_step(
                    self._prev_axes,
                    active_axes,
                    probe_io,
                    auto_disarm=False,
                )
                if ev is not None:
                    probe_event = ev
                    self._in20_latched = True
                    self._last_probe_event = ev
                    self._last_latched_axes = dict(ev.latched_axes)
                    self._setter_overtravel_broken = bool(ev.overtravel_exceeded)
                    latched_to_write = dict(ev.latched_axes)

        # 4. Exact 4-tier collision check (all active links including splash_hood!)
        col_io = ProcessIOState(
            spindle_on=spindle_on,
            is_rapid=is_rapid,
            armed_probes=set(self._all_sensor_ids) if probe_armed else set(),
        )
        col_report = self._evaluator.check(kin_state, col_io)

        # 5. SMC606 §3.1 #4 Group Stop Interlock
        any_limit = any(el_p.values()) or any(el_n.values())
        critical_crash = bool(col_report.has_fatal_crash)
        setter_broken = bool(self._setter_overtravel_broken)
        group_stop = bool(any_limit or critical_crash or setter_broken)

        core_step_ms = (time.perf_counter() - t_core_0) * 1000.0

        # Build M0..M15 coil image
        coils: List[bool] = [False] * SMC606RegisterMap.TOTAL_COILS
        coils[SMC606RegisterMap.COIL_IN20_PROBE] = bool(self._in20_latched)
        coils[SMC606RegisterMap.COIL_GROUP_STOP_INTERLOCK] = group_stop
        coils[SMC606RegisterMap.COIL_CRITICAL_CRASH] = critical_crash
        coils[SMC606RegisterMap.COIL_SETTER_OVERTRAVEL_BROKEN] = setter_broken
        for i, ax in enumerate(self.axis_order):
            coils[SMC606RegisterMap.COIL_EL_P_BASE + i] = bool(el_p.get(ax, False))
            coils[SMC606RegisterMap.COIL_EL_N_BASE + i] = bool(el_n.get(ax, False))

        self._write_plc_feedback(coils, latched_to_write)
        total_step_ms = (time.perf_counter() - t_total_0) * 1000.0

        result = BridgeStepResult(
            axes=active_axes,
            spindle_on=spindle_on,
            is_rapid=is_rapid,
            probe_armed=probe_armed,
            kin_state=kin_state,
            collision_report=col_report,
            probe_event=probe_event,
            in20_probe=bool(self._in20_latched),
            el_p={ax: bool(el_p[ax]) for ax in self.manifest.axis_mapping},
            el_n={ax: bool(el_n[ax]) for ax in self.manifest.axis_mapping},
            group_stop_interlock=group_stop,
            critical_crash=critical_crash,
            setter_overtravel_broken=setter_broken,
            latched_axes=dict(self._last_latched_axes) if self._last_latched_axes else None,
            core_step_ms=core_step_ms,
            total_step_ms=total_step_ms,
        )

        with self._state_lock:
            self._prev_axes = dict(active_axes)
            self.cycle_count += 1
            self.last_step_ms = core_step_ms
            self.last_result = result
            self._virtual_io = {
                "IN20_Probe": bool(self._in20_latched),
                "EL_P": dict(result.el_p),
                "EL_N": dict(result.el_n),
                "group_stop_interlock": group_stop,
            }

        if self._on_step_callback is not None:
            self._on_step_callback(result)

        return result

    def start(self) -> None:
        """Connect to the SoftPLC/PLC and start the background 50 Hz synchronization thread."""
        if not self.connected:
            self.connect()
        if self._loop_thread is not None and self._loop_thread.is_alive():
            return
        self._stop_event.clear()
        t = threading.Thread(
            target=self._run_loop,
            name=f"SMC606Bridge-{self.protocol}-{self.host}:{self.port}",
            daemon=True,
        )
        self._loop_thread = t
        t.start()

    def _run_loop(self) -> None:
        period = 1.0 / self.hz
        while not self._stop_event.is_set():
            t0 = time.perf_counter()
            try:
                self.sync_once()
            except (ConnectionError, OSError):
                break
            elapsed = time.perf_counter() - t0
            wait_s = max(0.0, period - elapsed)
            if self._stop_event.wait(wait_s):
                break

    def stop(self) -> None:
        """Stop the background 50 Hz loop cleanly and disconnect the TCP socket."""
        self._stop_event.set()
        if self._loop_thread is not None:
            self._loop_thread.join(timeout=2.0)
            self._loop_thread = None
        self.disconnect()

    def get_status(self) -> Dict[str, Any]:
        """Return locked Wire Protocol v1.1 SMC606 bridge status snapshot."""
        with self._state_lock:
            return {
                "connected": bool(self.connected),
                "protocol": self.protocol,
                "host": self.host,
                "port": int(self.port),
                "hz": float(self.hz),
                "allow_live_hardware": bool(self.allow_live_hardware),
                "machine_id": self.manifest.machine_id,
                "cycle_count": int(self.cycle_count),
                "last_step_ms": round(float(self.last_step_ms), 4),
                "virtual_io": {
                    "IN20_Probe": bool(self._virtual_io["IN20_Probe"]),
                    "EL_P": dict(self._virtual_io["EL_P"]),
                    "EL_N": dict(self._virtual_io["EL_N"]),
                    "group_stop_interlock": bool(self._virtual_io["group_stop_interlock"]),
                },
            }
