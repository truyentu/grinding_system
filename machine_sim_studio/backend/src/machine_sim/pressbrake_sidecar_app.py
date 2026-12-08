"""Pressbrake-Only Sidecar FastAPI Engine (`M4-U4`, 0% Grinder / MR-AE20 / G-code / CAM / SPA).

Standalone loopback-only (`127.0.0.1` / `::1` / `localhost`) backend designed to run beside
`Pressbrake.Hmi.Avalonia` (`OpenGlScene3DControl`) on Ubuntu 24.04 Kiosk and Windows x64.

Exposed API surface (Pressbrake machines ONLY — non-pressbrake machines return HTTP 404):
- All `/api/pressbrake/*` endpoints (`health`, `scene-bundle`, `links/{link_id}/mesh.bin`,
  `variants/generate`, `tooling/catalog`, `machines/{id}/tooling`, `machines/{id}/workpiece/*`,
  `hil/*`, `replay/*`).
- Restricted Pressbrake machine management:
  - `GET  /api/machines` (pressbrake category only)
  - `GET  /api/machines/{machine_id}`
  - `POST /api/machines/{machine_id}/program`
  - `POST /api/machines/{machine_id}/telemetry`
  - `POST /api/machines/{machine_id}/cad-assets`
  - `POST /api/machines/{machine_id}/assembly/op`
  - `GET  /api/machines/{machine_id}/package/export` (+ `/export-package` alias)
  - `POST /api/machines/package/import` (+ `/import-package` alias; blocks non-pressbrake `.msim`)
- Real-time WebSockets:
  - `WS /ws/sim` (60 Hz `SimStateFrame` + `<= 20 Hz` `0x01` binary `E22` + `play/pause/step/reset`)
  - `WS /ws/telemetry` (`Pressbrake.Contracts v1.3.0` 16-slot telemetry ingest -> `/ws/sim` fanout)

Zero imports from grinder, CAM, G-code, certification, operator HMI, M6 plugins, or React SPA.
"""

from __future__ import annotations

import asyncio
import base64
import binascii
from contextlib import asynccontextmanager
import ipaddress
import json
import os
import re
import shutil
import sys
import tempfile
import threading
import time
import weakref
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, AsyncIterator, Awaitable, Callable, Dict, List, Mapping, Optional, Set, Tuple, Union

from fastapi import Depends, FastAPI, HTTPException, Query, Request, Response, WebSocket, WebSocketDisconnect
from pydantic import BaseModel, ConfigDict, ValidationError

from machine_sim.builder.assembly_ops import apply_assembly_operation, attach_imported_cad_link
from machine_sim.builder.cad_importer import DEFAULT_MAX_FACES, import_cad_bytes
from machine_sim.builder.package_archive import export_msim_archive, import_msim_archive
from machine_sim.core.geometry_builder import LinkSolid, build_link_solid
from machine_sim.core.manifest_schema import MachineManifest
from machine_sim.drivers.pressbrake_telemetry import (
    WORKPIECE_STOCK_ID,
    MachineCalibrationLimitsDto,
    PressbrakeProgramRequest,
    PressbrakeTelemetryDriver,
    TelemetryFrame,
    build_pressbrake_sim_state_frame,
)
from machine_sim.plugins.pressbrake_bending import (
    SHEET_BODY_ID,
    PressbrakeBendingPlugin,
    compute_bend_angle_from_penetration,
    evaluate_pressbrake_safety,
    generate_8phase_cycle,
)
from machine_sim.routers.pressbrake import register_pressbrake_routes

DEFAULT_PRESSBRAKE_MACHINE_ID = "electric_servo_pressbrake_7axis"
BINARY_MESH_MIN_INTERVAL_S = 0.06  # ~16.6 Hz throttled binary E22 mesh stream (<= 20 Hz spec)
HARDWARE_TRANSPORT_FORBIDDEN_CODE = "HARDWARE_TRANSPORT_FORBIDDEN"
_SAFE_ID_RE = re.compile(r"^[A-Za-z0-9_-]+$")
_FORWARDED_PARAM_RE = re.compile(r'(?i)\b(?:for|host)\s*=\s*("[^"]*"|[^;,\s]+)')


def _resolve_default_machines_dir() -> Path:
    env_dir = os.environ.get("PRESSBRAKE_SIM_MACHINES_DIR", "").strip()
    if env_dir:
        return Path(env_dir)
    here = Path(__file__).resolve()
    for depth in (3, 2, 1):
        if depth < len(here.parents):
            candidate = here.parents[depth] / "machines"
            if candidate.is_dir():
                return candidate
    return here.parents[3] / "machines"


DEFAULT_MACHINES_DIR = _resolve_default_machines_dir()


# ---------------------------------------------------------------------------
# Strict Loopback-Only ASGI Guard (HTTP 403 HARDWARE_TRANSPORT_FORBIDDEN)
# ---------------------------------------------------------------------------


def _extract_host_without_port(raw_host: str) -> Optional[str]:
    """Parse an HTTP Host header / forwarded host token and strip optional `:port`."""
    cleaned = raw_host.strip().strip('"').strip()
    if not cleaned:
        return None
    if any(ch in cleaned for ch in ("\r", "\n", "\x00", " ", "\t", "/", "\\", "@")):
        return None

    if cleaned.startswith("["):
        end_idx = cleaned.find("]")
        if end_idx <= 1:
            return None
        addr = cleaned[1:end_idx]
        rest = cleaned[end_idx + 1 :]
        if rest:
            if not rest.startswith(":") or not rest[1:].isdigit():
                return None
            port = int(rest[1:])
            if port < 1 or port > 65535:
                return None
        return addr.lower()

    if cleaned.count(":") == 1:
        host_part, port_part = cleaned.rsplit(":", 1)
        if not host_part or not port_part.isdigit():
            return None
        port = int(port_part)
        if port < 1 or port > 65535:
            return None
        return host_part.lower()

    if ":" in cleaned:
        # Unbracketed IPv6 literal (e.g. `::1` in X-Forwarded-For / X-Real-IP)
        try:
            ipaddress.ip_address(cleaned)
            return cleaned.lower()
        except ValueError:
            return None

    return cleaned.lower()


def _is_strict_loopback_address(host: str) -> bool:
    """Return True iff `host` is strictly `localhost`, `127.0.0.0/8`, `::1`, or `::ffff:127.0.0.0/8`."""
    cleaned = host.strip().lower()
    if not cleaned:
        return False
    if cleaned == "localhost":
        return True
    if cleaned.startswith("[") and cleaned.endswith("]"):
        cleaned = cleaned[1:-1]
    try:
        addr = ipaddress.ip_address(cleaned)
    except ValueError:
        return False
    if addr.is_loopback:
        return True
    if isinstance(addr, ipaddress.IPv6Address) and addr.ipv4_mapped is not None:
        return bool(addr.ipv4_mapped.is_loopback)
    return False


def _validate_loopback_scope(scope: Mapping[str, Any]) -> Tuple[bool, str]:
    """Validate ASGI peer address, Host header, and proxy forwarding headers strictly."""
    client = scope.get("client")
    if not client or not isinstance(client, (tuple, list)) or not client[0]:
        return False, "Missing client peer address"

    client_host = str(client[0]).strip().lower()
    is_testclient = client_host == "testclient"
    if not (is_testclient or _is_strict_loopback_address(client_host)):
        return False, f"Non-loopback client peer '{client_host}' rejected"

    raw_headers = scope.get("headers") or ()
    host_values: List[str] = []
    for k_raw, v_raw in raw_headers:
        key = k_raw.decode("latin-1").lower()
        val = v_raw.decode("latin-1")

        if key == "host":
            host_values.append(val)
        elif key == "x-forwarded-for":
            hops = [part.strip() for part in val.split(",") if part.strip()]
            if not hops:
                return False, "Empty X-Forwarded-For header rejected"
            for hop in hops:
                hop_host = _extract_host_without_port(hop)
                if hop_host is None or not (
                    _is_strict_loopback_address(hop_host)
                    or (is_testclient and hop_host == "testclient")
                ):
                    return False, f"Non-loopback X-Forwarded-For hop '{hop}' rejected"
        elif key == "x-real-ip":
            real_ip = _extract_host_without_port(val)
            if real_ip is None or not _is_strict_loopback_address(real_ip):
                return False, f"Non-loopback X-Real-IP '{val}' rejected"
        elif key == "x-forwarded-host":
            fwd_host = _extract_host_without_port(val)
            if fwd_host is None or not _is_strict_loopback_address(fwd_host):
                return False, f"Non-loopback X-Forwarded-Host '{val}' rejected"
        elif key == "forwarded":
            matches = _FORWARDED_PARAM_RE.findall(val)
            if not matches:
                return False, f"Unparseable Forwarded header '{val}' rejected"
            for token in matches:
                parsed = _extract_host_without_port(token)
                if parsed is None or not _is_strict_loopback_address(parsed):
                    return False, f"Non-loopback Forwarded token '{token}' rejected"

    if len(host_values) > 1:
        return False, "Multiple Host headers rejected"

    if len(host_values) == 1:
        host_only = _extract_host_without_port(host_values[0])
        if host_only is None:
            return False, f"Malformed Host header '{host_values[0]}' rejected"
        host_allowed = _is_strict_loopback_address(host_only) or (
            is_testclient and host_only in ("testserver", "testclient")
        )
        if not host_allowed:
            return False, f"Non-loopback Host header '{host_values[0]}' rejected"

    return True, "ok"


class LoopbackOnlyMiddleware:
    """Pure ASGI middleware enforcing hard loopback isolation on all HTTP & WS traffic."""

    def __init__(self, app: Any) -> None:
        self.app = app

    async def __call__(
        self,
        scope: Dict[str, Any],
        receive: Callable[[], Awaitable[Dict[str, Any]]],
        send: Callable[[Dict[str, Any]], Awaitable[None]],
    ) -> None:
        scope_type = scope.get("type")
        if scope_type not in ("http", "websocket"):
            await self.app(scope, receive, send)
            return

        allowed, reason = _validate_loopback_scope(scope)
        if allowed:
            await self.app(scope, receive, send)
            return

        detail = f"{HARDWARE_TRANSPORT_FORBIDDEN_CODE}: {reason}"
        if scope_type == "http":
            body = json.dumps(
                {
                    "error_code": HARDWARE_TRANSPORT_FORBIDDEN_CODE,
                    "detail": detail,
                }
            ).encode("utf-8")
            await send(
                {
                    "type": "http.response.start",
                    "status": 403,
                    "headers": [
                        (b"content-type", b"application/json"),
                        (b"content-length", str(len(body)).encode("ascii")),
                    ],
                }
            )
            await send({"type": "http.response.body", "body": body})
            return

        # Reject WebSocket upgrade handshake before accept (Starlette/Uvicorn returns HTTP 403)
        await send(
            {
                "type": "websocket.close",
                "code": 1008,
                "reason": HARDWARE_TRANSPORT_FORBIDDEN_CODE,
            }
        )


# ---------------------------------------------------------------------------
# Pressbrake-Only Asset Store, Runtime Manager & Subscriber Hub
# ---------------------------------------------------------------------------


def _validate_safe_id(raw_id: str, label: str) -> str:
    if not raw_id or not _SAFE_ID_RE.match(raw_id):
        raise HTTPException(status_code=400, detail=f"Invalid {label}: '{raw_id}'")
    return raw_id


def _home_axes_for_manifest(manifest: MachineManifest) -> Dict[str, float]:
    joints_by_id = {j.id: j for j in manifest.joints}
    return {
        axis_name: float(joints_by_id[joint_id].home)
        for axis_name, joint_id in manifest.axis_mapping.items()
        if joint_id in joints_by_id
    }


def _cleanup_ephemeral_dirs(dirs: Dict[str, Path]) -> None:
    for path in list(dirs.values()):
        shutil.rmtree(path, ignore_errors=True)
    dirs.clear()


@dataclass
class PressbrakeAssetBundle:
    """In-memory Pressbrake machine manifest, solids, workpiece blank, and active program."""

    machine_id: str
    machine_dir: Path
    manifest: MachineManifest
    solids: Dict[str, LinkSolid]
    workpiece_solid: Optional[LinkSolid]
    default_cycle_summary: Optional[Dict[str, Any]]
    glb_cache: Dict[str, bytes] = field(default_factory=dict)
    pressbrake_program: Optional[PressbrakeProgramRequest] = None


class PressbrakeAssetStore:
    """Pressbrake-only asset store — strictly hides and returns 404 for all non-pressbrake machines."""

    def __init__(self, machines_dir: Path) -> None:
        self.machines_dir = Path(machines_dir)
        self._bundles: Dict[str, PressbrakeAssetBundle] = {}
        self._ephemeral_dirs: Dict[str, Path] = {}
        weakref.finalize(self, _cleanup_ephemeral_dirs, self._ephemeral_dirs)

    def cleanup_ephemeral_dirs(self) -> None:
        _cleanup_ephemeral_dirs(self._ephemeral_dirs)

    def list_machines(self) -> List[Dict[str, Any]]:
        entries: Dict[str, Dict[str, Any]] = {}
        if self.machines_dir.is_dir():
            for entry in sorted(self.machines_dir.iterdir(), key=lambda p: p.name):
                manifest_file = entry / "machine.json"
                if not (entry.is_dir() and manifest_file.is_file()):
                    continue
                try:
                    manifest = MachineManifest.load_file(manifest_file)
                except Exception:
                    continue
                if manifest.machine_category != "pressbrake":
                    continue
                entries[manifest.machine_id] = {
                    "machine_id": manifest.machine_id,
                    "display_name": manifest.display_name,
                    "world_up": manifest.world_up,
                    "machine_category": manifest.machine_category,
                    "axes": list(manifest.axis_mapping.keys()),
                }
        for mid, bundle in self._bundles.items():
            m = bundle.manifest
            if m.machine_category != "pressbrake":
                continue
            entries[mid] = {
                "machine_id": m.machine_id,
                "display_name": m.display_name,
                "world_up": m.world_up,
                "machine_category": m.machine_category,
                "axes": list(m.axis_mapping.keys()),
            }
        out = list(entries.values())
        out.sort(
            key=lambda m: (
                0 if m["machine_id"] == DEFAULT_PRESSBRAKE_MACHINE_ID else 1,
                m["machine_id"],
            )
        )
        return out

    def default_machine_id(self) -> str:
        available = self.list_machines()
        if not available:
            raise FileNotFoundError(
                f"No valid pressbrake machine packages found in {self.machines_dir}"
            )
        return str(available[0]["machine_id"])

    def ensure_writable_work_dir(self, machine_id: str, *, persist: bool) -> Path:
        _validate_safe_id(machine_id, "machine_id")
        root = self.machines_dir.resolve()
        disk_dir = (root / machine_id).resolve()
        if disk_dir.parent != root:
            raise HTTPException(status_code=400, detail=f"Invalid machine_id: '{machine_id}'")

        aux_names = (
            "sample_program.json",
            "pressbrake_tools.json",
            "pressbrake_tooling.json",
            "pressbrake_program.json",
            "machine_drive_config.json",
            "machine_calibration_limits.json",
        )

        if persist:
            eph = self._ephemeral_dirs.pop(machine_id, None)
            disk_dir.mkdir(parents=True, exist_ok=True)
            if eph is not None and eph.is_dir():
                for folder_name in ("meshes", "cad_raw", "tools_meshes"):
                    src_sub = eph / folder_name
                    if src_sub.is_dir():
                        shutil.copytree(src_sub, disk_dir / folder_name, dirs_exist_ok=True)
                for aux_name in aux_names:
                    src_aux = eph / aux_name
                    if src_aux.is_file():
                        shutil.copy2(src_aux, disk_dir / aux_name)
                shutil.rmtree(eph, ignore_errors=True)
            return disk_dir

        existing_eph = self._ephemeral_dirs.get(machine_id)
        if existing_eph is not None and existing_eph.is_dir():
            return existing_eph.resolve()

        eph = Path(tempfile.mkdtemp(prefix=f"pb_sidecar_{machine_id}_")).resolve()
        if disk_dir.is_dir():
            for folder_name in ("meshes", "cad_raw", "tools_meshes"):
                src_sub = disk_dir / folder_name
                if src_sub.is_dir():
                    shutil.copytree(src_sub, eph / folder_name, dirs_exist_ok=True)
            for aux_name in aux_names:
                src_aux = disk_dir / aux_name
                if src_aux.is_file():
                    shutil.copy2(src_aux, eph / aux_name)
        self._ephemeral_dirs[machine_id] = eph
        return eph

    def get_bundle(self, machine_id: str) -> PressbrakeAssetBundle:
        _validate_safe_id(machine_id, "machine_id")
        cached = self._bundles.get(machine_id)
        if cached is not None:
            return cached

        root = self.machines_dir.resolve()
        candidate = (root / machine_id).resolve()
        if candidate.parent != root:
            raise HTTPException(status_code=400, detail=f"Invalid machine_id: '{machine_id}'")
        manifest_path = candidate / "machine.json"
        if not manifest_path.is_file():
            raise HTTPException(
                status_code=404, detail=f"Pressbrake machine '{machine_id}' not found"
            )
        manifest = MachineManifest.load_file(manifest_path)
        if manifest.machine_category != "pressbrake":
            raise HTTPException(
                status_code=404, detail=f"Pressbrake machine '{machine_id}' not found"
            )
        return self._build_and_cache_bundle(manifest, candidate)

    def _build_and_cache_bundle(
        self,
        manifest: MachineManifest,
        m_dir: Path,
        *,
        existing: Optional[PressbrakeAssetBundle] = None,
        dirty_links: Optional[Set[str]] = None,
    ) -> PressbrakeAssetBundle:
        if manifest.machine_category != "pressbrake":
            raise HTTPException(
                status_code=400,
                detail=(
                    f"NON_PRESSBRAKE_MACHINE_FORBIDDEN: machine_category='{manifest.machine_category}'"
                ),
            )
        try:
            if existing is not None and dirty_links is not None:
                solids: Dict[str, LinkSolid] = {}
                for link in manifest.links:
                    if link.id in dirty_links or link.id not in existing.solids:
                        solids[link.id] = build_link_solid(link, base_dir=m_dir)
                    else:
                        solids[link.id] = existing.solids[link.id]
            else:
                solids = {
                    link.id: build_link_solid(link, base_dir=m_dir) for link in manifest.links
                }
        except (ValueError, FileNotFoundError, TypeError) as exc:
            raise HTTPException(
                status_code=400, detail=f"Failed to build pressbrake link geometry: {exc}"
            ) from exc

        pressbrake_program = existing.pressbrake_program if existing is not None else None
        default_cycle_summary = existing.default_cycle_summary if existing is not None else None

        prog_file = m_dir / "sample_program.json"
        if pressbrake_program is None and prog_file.is_file():
            pressbrake_program = PressbrakeProgramRequest.model_validate(
                json.loads(prog_file.read_text(encoding="utf-8"))
            )

        pb_plugin = PressbrakeBendingPlugin()
        if pressbrake_program is not None:
            step0 = pressbrake_program.part.bends[0]
            pb_plugin.initialize_workpiece(
                {
                    "thickness_mm": float(pressbrake_program.part.thicknessMm),
                    "bend_length_mm": float(step0.bendLengthMm),
                    "front_flange_mm": max(120.0, float(step0.backgaugeXMm) * 2.0),
                    "rear_flange_mm": float(step0.backgaugeXMm),
                    "v_opening_mm": float(pressbrake_program.die.vOpeningMm),
                }
            )
            pb_frames = generate_8phase_cycle(
                part=pressbrake_program.part,
                punch=pressbrake_program.punch,
                die=pressbrake_program.die,
                drive=pressbrake_program.drive,
                calibration=pressbrake_program.calibration,
            )
            default_cycle_summary = {
                "cycle_name": str(pressbrake_program.part.name),
                "total_frames": int(len(pb_frames)),
            }

        bundle = PressbrakeAssetBundle(
            machine_id=manifest.machine_id,
            machine_dir=m_dir,
            manifest=manifest,
            solids=solids,
            workpiece_solid=pb_plugin.get_link_solid(),
            default_cycle_summary=default_cycle_summary,
            pressbrake_program=pressbrake_program,
        )
        self._bundles[manifest.machine_id] = bundle
        return bundle

    def register_manifest(
        self,
        manifest: MachineManifest,
        *,
        persist: bool = False,
        machine_dir_override: Optional[Path] = None,
        dirty_links: Optional[Set[str]] = None,
    ) -> Tuple[PressbrakeAssetBundle, bool]:
        _validate_safe_id(manifest.machine_id, "machine_id")
        if manifest.machine_category != "pressbrake":
            raise HTTPException(
                status_code=400,
                detail=(
                    f"NON_PRESSBRAKE_MACHINE_FORBIDDEN: machine_category='{manifest.machine_category}'"
                ),
            )
        root = self.machines_dir.resolve()
        disk_dir = (root / manifest.machine_id).resolve()
        if disk_dir.parent != root:
            raise HTTPException(
                status_code=400, detail=f"Invalid machine_id: '{manifest.machine_id}'"
            )

        if persist:
            target_dir = self.ensure_writable_work_dir(manifest.machine_id, persist=True)
        elif machine_dir_override is not None:
            resolved_override = Path(machine_dir_override).resolve()
            old_eph = self._ephemeral_dirs.get(manifest.machine_id)
            if (
                old_eph is not None
                and old_eph.resolve() != resolved_override
                and old_eph.resolve().parent != root
                and old_eph.is_dir()
            ):
                shutil.rmtree(old_eph, ignore_errors=True)
            if resolved_override.parent != root:
                self._ephemeral_dirs[manifest.machine_id] = resolved_override
            target_dir = resolved_override
        elif manifest.machine_id in self._ephemeral_dirs:
            target_dir = self._ephemeral_dirs[manifest.machine_id]
        else:
            target_dir = disk_dir

        existing = self._bundles.get(manifest.machine_id)
        bundle = self._build_and_cache_bundle(
            manifest,
            target_dir,
            existing=existing,
            dirty_links=dirty_links,
        )

        persisted = False
        if persist:
            target_dir.mkdir(parents=True, exist_ok=True)
            (target_dir / "machine.json").write_text(
                json.dumps(manifest.model_dump(), indent=2, ensure_ascii=False) + "\n",
                encoding="utf-8",
            )
            persisted = True
        return bundle, persisted


@dataclass
class _SimSubscriber:
    sub_id: int
    get_machine_id: Callable[[], Optional[str]]
    send_frame: Callable[[Dict[str, Any]], Awaitable[None]]
    send_bytes: Callable[[bytes], Awaitable[None]]
    last_mesh_push_time: float = 0.0
    pending_mesh_bytes: Optional[bytes] = None
    trailing_flush_task: Optional[asyncio.Task[None]] = None


class PressbrakeSubscriberRegistry:
    """Async-safe `/ws/sim` fanout hub with `<= 20 Hz` binary `E22` mesh throttling."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._next_id = 1
        self._subs: Dict[int, _SimSubscriber] = {}

    def register(
        self,
        get_machine_id: Callable[[], Optional[str]],
        send_frame: Callable[[Dict[str, Any]], Awaitable[None]],
        send_bytes: Callable[[bytes], Awaitable[None]],
    ) -> int:
        with self._lock:
            sid = self._next_id
            self._next_id += 1
            self._subs[sid] = _SimSubscriber(
                sub_id=sid,
                get_machine_id=get_machine_id,
                send_frame=send_frame,
                send_bytes=send_bytes,
            )
            return sid

    def unregister(self, sub_id: int) -> None:
        task_to_cancel: Optional[asyncio.Task[None]] = None
        with self._lock:
            sub = self._subs.pop(sub_id, None)
            if sub is not None:
                sub.pending_mesh_bytes = None
                task_to_cancel = sub.trailing_flush_task
                sub.trailing_flush_task = None
        if task_to_cancel is not None and not task_to_cancel.done():
            task_to_cancel.cancel()

    def has_subscribers(self, machine_id: str) -> bool:
        with self._lock:
            return any(sub.get_machine_id() == machine_id for sub in self._subs.values())

    async def _flush_pending_after(self, sub: _SimSubscriber, delay: float) -> None:
        try:
            await asyncio.sleep(max(0.0, delay))
            while True:
                with self._lock:
                    if sub.sub_id not in self._subs:
                        sub.pending_mesh_bytes = None
                        return
                    payload = sub.pending_mesh_bytes
                    if payload is None:
                        return
                    rem = BINARY_MESH_MIN_INTERVAL_S - (
                        time.perf_counter() - sub.last_mesh_push_time
                    )
                    if rem <= 1e-4:
                        sub.pending_mesh_bytes = None
                if rem > 1e-4:
                    await asyncio.sleep(rem)
                    continue
                await sub.send_bytes(payload)
                sub.last_mesh_push_time = time.perf_counter()
                with self._lock:
                    if sub.pending_mesh_bytes is None:
                        return
        except asyncio.CancelledError:
            return
        except Exception:
            with self._lock:
                self._subs.pop(sub.sub_id, None)
                sub.pending_mesh_bytes = None
        finally:
            with self._lock:
                if sub.trailing_flush_task is asyncio.current_task():
                    sub.trailing_flush_task = None

    async def broadcast(
        self,
        machine_id: str,
        frame: Dict[str, Any],
        mesh_bytes: Optional[bytes] = None,
        *,
        throttle_mesh: bool = True,
    ) -> None:
        with self._lock:
            targets = [
                sub for sub in self._subs.values() if sub.get_machine_id() == machine_id
            ]
        stale_ids: List[int] = []
        now = time.perf_counter()
        for sub in targets:
            try:
                await sub.send_frame(frame)
                if mesh_bytes is not None:
                    elapsed = now - sub.last_mesh_push_time
                    if (not throttle_mesh) or (elapsed >= BINARY_MESH_MIN_INTERVAL_S):
                        task_to_cancel: Optional[asyncio.Task[None]] = None
                        with self._lock:
                            sub.pending_mesh_bytes = None
                            if (
                                sub.trailing_flush_task is not None
                                and not sub.trailing_flush_task.done()
                            ):
                                task_to_cancel = sub.trailing_flush_task
                                sub.trailing_flush_task = None
                        if task_to_cancel is not None:
                            task_to_cancel.cancel()
                        await sub.send_bytes(mesh_bytes)
                        sub.last_mesh_push_time = time.perf_counter()
                    else:
                        delay = max(0.001, BINARY_MESH_MIN_INTERVAL_S - elapsed)
                        with self._lock:
                            sub.pending_mesh_bytes = mesh_bytes
                            if (
                                sub.trailing_flush_task is None
                                or sub.trailing_flush_task.done()
                            ):
                                sub.trailing_flush_task = asyncio.create_task(
                                    self._flush_pending_after(sub, delay)
                                )
                elif (now - sub.last_mesh_push_time) >= BINARY_MESH_MIN_INTERVAL_S:
                    pending_payload: Optional[bytes] = None
                    task_to_cancel_idle: Optional[asyncio.Task[None]] = None
                    with self._lock:
                        if sub.pending_mesh_bytes is not None:
                            pending_payload = sub.pending_mesh_bytes
                            sub.pending_mesh_bytes = None
                            if (
                                sub.trailing_flush_task is not None
                                and not sub.trailing_flush_task.done()
                            ):
                                task_to_cancel_idle = sub.trailing_flush_task
                                sub.trailing_flush_task = None
                    if task_to_cancel_idle is not None:
                        task_to_cancel_idle.cancel()
                    if pending_payload is not None:
                        await sub.send_bytes(pending_payload)
                        sub.last_mesh_push_time = time.perf_counter()
            except Exception:
                stale_ids.append(sub.sub_id)
        if stale_ids:
            for sid in stale_ids:
                self.unregister(sid)


class PressbrakeRuntimeManager:
    """Thread-safe per-machine `PressbrakeTelemetryDriver` manager."""

    def __init__(self, store: PressbrakeAssetStore) -> None:
        self._store = store
        self._lock = threading.Lock()
        self._drivers: Dict[str, PressbrakeTelemetryDriver] = {}

    def get_driver(self, machine_id: str) -> PressbrakeTelemetryDriver:
        bundle = self._store.get_bundle(machine_id)
        with self._lock:
            drv = self._drivers.get(machine_id)
            if drv is None:
                drv = PressbrakeTelemetryDriver(
                    bundle.manifest,
                    solids=bundle.solids,
                    base_dir=bundle.machine_dir,
                    initial_program=bundle.pressbrake_program,
                )
                self._drivers[machine_id] = drv
            return drv

    def configure_program(
        self,
        machine_id: str,
        program_req: PressbrakeProgramRequest,
    ) -> Dict[str, Any]:
        drv = self.get_driver(machine_id)
        summary = drv.configure_program(program_req)
        bundle = self._store.get_bundle(machine_id)
        bundle.pressbrake_program = program_req
        bundle.workpiece_solid = drv.plugin.get_link_solid()
        bundle.default_cycle_summary = {
            "cycle_name": str(program_req.part.name),
            "total_frames": int(summary["total_frames"]),
        }
        bundle.glb_cache.pop(WORKPIECE_STOCK_ID, None)
        bundle.glb_cache.pop(SHEET_BODY_ID, None)
        return summary

    def invalidate(self, machine_id: str) -> None:
        with self._lock:
            self._drivers.pop(machine_id, None)


class PressbrakeSessionRegistry:
    """Thread-safe registry of live `/ws/sim` Pressbrake sessions."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._sessions: List["PressbrakeSimSession"] = []

    def register(self, session: "PressbrakeSimSession") -> None:
        with self._lock:
            if session not in self._sessions:
                self._sessions.append(session)

    def unregister(self, session: "PressbrakeSimSession") -> None:
        with self._lock:
            self._sessions = [s for s in self._sessions if s is not session]

    def sessions_for_machine(self, machine_id: str) -> List["PressbrakeSimSession"]:
        with self._lock:
            return [s for s in self._sessions if s.current_machine_id == machine_id]


class PressbrakeSimSession:
    """Per-connection `/ws/sim` session strictly for Pressbrake machines."""

    def __init__(
        self,
        store: PressbrakeAssetStore,
        pb_manager: PressbrakeRuntimeManager,
        initial_machine_id: Optional[str] = None,
    ) -> None:
        self.store = store
        self.pb_manager = pb_manager
        self._lock = threading.Lock()
        self._machine_id: str = ""
        self.pb_cursor: int = 0
        self.cycle_started: bool = False
        self.axes: Dict[str, float] = {}
        self._mesh_epoch: int = 0
        # UI visibility preferences ONLY — NEVER disables collision checks!
        self.visibility_state: Dict[str, Any] = {"frameDisplayMode": "XRAY_GHOST"}
        self.load_machine(initial_machine_id or store.default_machine_id())

    @property
    def current_machine_id(self) -> str:
        return self._machine_id

    def _driver(self) -> PressbrakeTelemetryDriver:
        return self.pb_manager.get_driver(self._machine_id)

    @property
    def total_cycle_frames(self) -> int:
        return len(self._driver().cycle_frames)

    @property
    def current_cycle_cursor(self) -> int:
        return self.pb_cursor

    @property
    def active_mesh_token(self) -> Tuple[int, int]:
        return (self._mesh_epoch, int(self._driver().plugin.mesh_version))

    def load_machine(self, machine_id: str) -> None:
        bundle = self.store.get_bundle(machine_id)
        _ = self.pb_manager.get_driver(bundle.machine_id)
        with self._lock:
            self._machine_id = bundle.machine_id
            self.axes = _home_axes_for_manifest(bundle.manifest)
            self.pb_cursor = 0
            self.cycle_started = False
            self._mesh_epoch += 1

    def restore_axes(self, axes_map: Mapping[str, Any]) -> None:
        with self._lock:
            for k, v in axes_map.items():
                self.axes[str(k)] = float(v)

    def _snapshot_unlocked(
        self,
        label: str = "Initial Pose",
        cycle_phase: str = "Idle",
    ) -> Dict[str, Any]:
        drv = self._driver()
        kin_state = drv.solver.solve(self.axes, enforce_limits=False)
        calib = drv.program.calibration or MachineCalibrationLimitsDto()
        report = evaluate_pressbrake_safety(
            manifest=drv.manifest,
            collision_engine=drv.collision,
            kin_state=kin_state,
            plugin=drv.plugin,
            cycle_phase=cycle_phase,
            punch=drv.program.punch,
            die=drv.program.die,
            calibration=calib,
        )
        skew_val = (
            float(kin_state.y1_y2_skew_mm)
            if kin_state.y1_y2_skew_mm is not None
            else float(self.axes.get("Y2", self.axes.get("Y1", 0.0)) - self.axes.get("Y1", 0.0))
        )
        return build_pressbrake_sim_state_frame(
            manifest=drv.manifest,
            label=label,
            axes=self.axes,
            kin_state=kin_state,
            collision_report=report,
            total_frames=len(drv.cycle_frames),
            frame_index=self.pb_cursor,
            cycle_phase=cycle_phase,
            pedal="Released",
            safety_sto_latched=False,
            y1_y2_skew_mm=skew_val,
            crowning_mm=float(self.axes.get("CROWN", 0.0)),
            active_fault_codes=[],
            workpiece_deform=drv.plugin.workpiece_deform,
            mesh_version=drv.plugin.mesh_version,
            extra_pressbrake_fields={
                "sub_phase": "None",
                "trigger_mode": "OperatorPedal",
                "automation_handshake": None,
                "sf1_angle_deg": float(self.axes.get("SF1", 0.0)),
                "sf2_angle_deg": float(self.axes.get("SF2", 0.0)),
                "active_bend_index": int(drv.plastic_memory.active.bend_index),
                "committed_bends": (
                    list(drv._cycle_committed_override)
                    if drv._cycle_committed_override is not None
                    else [cb.to_dict() for cb in drv.plastic_memory.committed_bends]
                ),
                "hooker_mode": drv.hooker.mode,
                "motion_source_mode": drv.motion_source_mode,
                "ghost_upper_tool": bool(drv.ghost_upper_tool),
                "crease_highlight": bool(drv.crease_highlight),
                "active_crease_hex": "#FF6D00",
                "completed_crease_hex": "#00BFA5",
            },
        )

    def snapshot(self, label: str = "Initial Pose") -> Dict[str, Any]:
        with self._lock:
            return self._snapshot_unlocked(label=label, cycle_phase="Idle")

    def step_frame_with_flag(self, frame_index: int) -> Tuple[Dict[str, Any], bool]:
        with self._lock:
            drv = self._driver()
            if not drv.cycle_frames:
                return self._snapshot_unlocked("No Cycle Loaded"), False
            idx = max(0, min(len(drv.cycle_frames) - 1, int(frame_index)))
            if self.cycle_started and idx != self.pb_cursor + 1:
                self._mesh_epoch += 1
            frame, modified = drv.evaluate_cycle_frame(idx)
            self.pb_cursor = idx
            self.axes = dict(frame["axes"])
            self.cycle_started = True
            return frame, modified

    def step_relative_with_flag(self, delta: int = 1) -> Tuple[Dict[str, Any], bool]:
        with self._lock:
            drv = self._driver()
            if not drv.cycle_frames:
                return self._snapshot_unlocked("No Cycle Loaded"), False
            if not self.cycle_started:
                target_idx = 0 if delta >= 0 else len(drv.cycle_frames) - 1
            else:
                target_idx = self.pb_cursor + int(delta)
            idx = max(0, min(len(drv.cycle_frames) - 1, target_idx))
            if self.cycle_started and idx != self.pb_cursor + 1:
                self._mesh_epoch += 1
            frame, modified = drv.evaluate_cycle_frame(idx)
            self.pb_cursor = idx
            self.axes = dict(frame["axes"])
            self.cycle_started = True
            return frame, modified

    def jog_with_flag(self, axes_update: Mapping[str, Any]) -> Tuple[Dict[str, Any], bool]:
        with self._lock:
            drv = self._driver()
            for axis_name, val in axes_update.items():
                self.axes[str(axis_name)] = float(val)
            y1 = float(self.axes.get("Y1", 83.0))
            y2 = float(self.axes.get("Y2", y1))
            y_tip = 0.5 * (y1 + y2)
            t = drv.plugin.thickness_mm
            step0 = drv.program.part.bends[0]
            d_max = (
                float(step0.calculation.penetrationDepthMm)
                if (step0.calculation and step0.calculation.penetrationDepthMm)
                else 5.42
            )
            if y_tip < t:
                d_est = max(0.0, t - y_tip)
                alpha_est = compute_bend_angle_from_penetration(
                    d_est, d_max, float(step0.targetAngleDeg)
                )
                modified = drv.plugin.set_bend_state(
                    penetration_depth_mm=d_est,
                    bend_angle_deg=alpha_est,
                    punch_tip_y_mm=y_tip,
                )
                phase = "Bending"
            else:
                modified = drv.plugin.set_bend_state(
                    penetration_depth_mm=0.0,
                    bend_angle_deg=drv.plugin.bend_angle_deg,
                    punch_tip_y_mm=y_tip,
                )
                phase = "Idle"
            return self._snapshot_unlocked(label="Manual Jog", cycle_phase=phase), modified

    def pause_snapshot(self) -> Dict[str, Any]:
        with self._lock:
            drv = self._driver()
            if self.cycle_started and drv.cycle_frames:
                frame, _ = drv.evaluate_cycle_frame(self.pb_cursor)
                frame["label"] = "Paused"
                return frame
            return self._snapshot_unlocked("Paused")

    def reset_with_flag(self, *, home_axes: bool = True, label: str = "Reset") -> Tuple[Dict[str, Any], bytes]:
        with self._lock:
            drv = self._driver()
            self._mesh_epoch += 1
            drv.reset_workpiece()
            if home_axes:
                self.axes = _home_axes_for_manifest(drv.manifest)
                self.pb_cursor = 0
                self.cycle_started = False
            bin_payload = drv.plugin.get_mesh_binary()
            return self._snapshot_unlocked(label=label, cycle_phase="Idle"), bin_payload

    def reset_for_replay(self, *, force_mesh: bool = False) -> Optional[bytes]:
        with self._lock:
            drv = self._driver()
            self._mesh_epoch += 1
            had_fold = force_mesh or (drv.plugin.mesh_version > 0)
            drv.reset_workpiece()
            self.pb_cursor = 0
            self.cycle_started = False
            return drv.plugin.get_mesh_binary() if had_fold else None

    def get_mesh_binary_if_stale(
        self,
        last_token: Tuple[int, int],
    ) -> Tuple[Optional[bytes], Tuple[int, int]]:
        with self._lock:
            drv = self._driver()
            cur_tok = (self._mesh_epoch, int(drv.plugin.mesh_version))
            if cur_tok == last_token:
                return None, cur_tok
            return drv.plugin.get_mesh_binary(), cur_tok

    def set_visibility_state(self, state: Mapping[str, Any]) -> Dict[str, Any]:
        with self._lock:
            for key, val in state.items():
                if key != "cmd":
                    self.visibility_state[key] = val
            return self._snapshot_unlocked(label="Visibility Updated")


# ---------------------------------------------------------------------------
# Helpers & Request Models
# ---------------------------------------------------------------------------


class AssemblyOpRequest(BaseModel):
    model_config = ConfigDict(extra="allow")

    op: str
    persist: bool = True
    reference_axes: Optional[Dict[str, float]] = None


def _serialize_bundle_manifest(bundle: PressbrakeAssetBundle) -> Dict[str, Any]:
    data = bundle.manifest.model_dump()
    data["has_workpiece"] = bundle.workpiece_solid is not None
    data["default_cycle_summary"] = bundle.default_cycle_summary
    return data


async def _read_binary_or_base64_payload(
    request: Request,
    *,
    allow_empty: bool = False,
) -> Tuple[bytes, Dict[str, Any]]:
    ctype = request.headers.get("content-type", "").lower()
    if "application/json" in ctype:
        try:
            payload = await request.json()
        except Exception as exc:
            raise HTTPException(status_code=400, detail=f"Invalid JSON payload: {exc}") from exc
        if not isinstance(payload, dict):
            raise HTTPException(status_code=400, detail="JSON body must be an object")
        b64_raw = payload.get("data_base64")
        if not isinstance(b64_raw, str) or not b64_raw.strip():
            raise HTTPException(status_code=400, detail="Missing 'data_base64' in JSON body")
        try:
            raw_bytes = base64.b64decode(b64_raw, validate=True)
        except (ValueError, binascii.Error) as exc:
            raise HTTPException(status_code=400, detail=f"Invalid base64 payload: {exc}") from exc
        return raw_bytes, payload

    raw_bytes = await request.body()
    if not allow_empty and not raw_bytes:
        raise HTTPException(status_code=400, detail="Empty binary request body")
    return raw_bytes, {}


# ---------------------------------------------------------------------------
# FastAPI Factory (`create_pressbrake_sidecar_app`)
# ---------------------------------------------------------------------------


def create_pressbrake_sidecar_app(
    machines_dir: Path = DEFAULT_MACHINES_DIR,
) -> FastAPI:
    """Create the Pressbrake-only loopback FastAPI sidecar application (0% Grinder/CAM/G-code/SPA)."""
    store = PressbrakeAssetStore(Path(machines_dir))
    sim_subscribers = PressbrakeSubscriberRegistry()
    pb_manager = PressbrakeRuntimeManager(store)
    session_registry = PressbrakeSessionRegistry()

    @asynccontextmanager
    async def _lifespan(_app: FastAPI) -> AsyncIterator[None]:
        if sys.platform == "win32":
            loop = asyncio.get_running_loop()
            prev_handler = loop.get_exception_handler()

            def _win32_benign_conn_reset_filter(
                ev_loop: asyncio.AbstractEventLoop,
                context: Dict[str, Any],
            ) -> None:
                exc = context.get("exception")
                if isinstance(exc, ConnectionResetError) or (
                    isinstance(exc, OSError) and getattr(exc, "winerror", None) == 10054
                ):
                    return
                if prev_handler is not None:
                    prev_handler(ev_loop, context)
                else:
                    ev_loop.default_exception_handler(context)

            loop.set_exception_handler(_win32_benign_conn_reset_filter)
        try:
            yield
        finally:
            store.cleanup_ephemeral_dirs()

    app = FastAPI(
        title="Pressbrake Native 3D Simulation Sidecar",
        version="1.3.0",
        lifespan=_lifespan,
    )
    app.add_middleware(LoopbackOnlyMiddleware)

    # 1. Full modular `/api/pressbrake/*` routes (including scene-bundle & links/{id}/mesh.bin)
    register_pressbrake_routes(
        app,
        store=store,
        pb_manager=pb_manager,
        sim_subscribers=sim_subscribers,
        session_registry=session_registry,
    )

    # 2. Restricted Pressbrake-only `/api/machines*` routes
    @app.get("/api/machines")
    def list_pressbrake_machines() -> List[Dict[str, Any]]:
        return store.list_machines()

    async def _handle_import_package(
        request: Request,
        machine_id_override: Optional[str],
        persist: bool,
    ) -> Dict[str, Any]:
        raw_bytes, json_meta = await _read_binary_or_base64_payload(request)
        resolved_override = json_meta.get("machine_id_override", machine_id_override)
        resolved_persist = bool(json_meta.get("persist", persist))
        if resolved_override is not None and str(resolved_override).strip():
            _validate_safe_id(str(resolved_override).strip(), "machine_id_override")

        try:
            manifest, dest_dir, persisted = await asyncio.to_thread(
                import_msim_archive,
                raw_bytes,
                store.machines_dir,
                machine_id_override=(
                    str(resolved_override).strip()
                    if resolved_override is not None and str(resolved_override).strip()
                    else None
                ),
                persist=resolved_persist,
                allowed_categories={"pressbrake"},
            )
        except (ValueError, ValidationError, FileNotFoundError) as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

        pb_manager.invalidate(manifest.machine_id)
        bundle, persisted_flag = store.register_manifest(
            manifest,
            persist=persisted,
            machine_dir_override=None if persisted else dest_dir,
        )
        return {
            "machine_id": bundle.machine_id,
            "persisted": persisted_flag,
            "manifest": _serialize_bundle_manifest(bundle),
        }

    @app.post("/api/machines/package/import")
    async def post_import_pressbrake_package(
        request: Request,
        machine_id_override: Optional[str] = Query(default=None),
        persist: bool = Query(default=True),
    ) -> Dict[str, Any]:
        return await _handle_import_package(request, machine_id_override, persist)

    @app.post("/api/machines/import-package")
    async def post_import_pressbrake_package_compat(
        request: Request,
        machine_id_override: Optional[str] = Query(default=None),
        persist: bool = Query(default=True),
    ) -> Dict[str, Any]:
        return await _handle_import_package(request, machine_id_override, persist)

    def _require_pressbrake_bundle(machine_id: str) -> PressbrakeAssetBundle:
        return store.get_bundle(machine_id)

    @app.get("/api/machines/{machine_id}")
    def get_pressbrake_machine(
        bundle: PressbrakeAssetBundle = Depends(_require_pressbrake_bundle),
    ) -> Dict[str, Any]:
        return _serialize_bundle_manifest(bundle)

    @app.post("/api/machines/{machine_id}/program")
    def post_pressbrake_program(
        machine_id: str,
        body: Dict[str, Any],
        _bundle: PressbrakeAssetBundle = Depends(_require_pressbrake_bundle),
    ) -> Dict[str, Any]:
        try:
            req = PressbrakeProgramRequest.model_validate(body)
        except ValidationError as exc:
            raise HTTPException(status_code=422, detail=exc.errors()) from exc
        summary = pb_manager.configure_program(machine_id, req)
        for sess in session_registry.sessions_for_machine(machine_id):
            with sess._lock:
                sess.pb_cursor = 0
                sess.cycle_started = False
                sess._mesh_epoch += 1
        return summary

    @app.post("/api/machines/{machine_id}/telemetry")
    async def post_pressbrake_telemetry(
        machine_id: str,
        body: TelemetryFrame,
        _bundle: PressbrakeAssetBundle = Depends(_require_pressbrake_bundle),
    ) -> Dict[str, Any]:
        drv = pb_manager.get_driver(machine_id)
        sim_frame, mesh_bytes = await asyncio.to_thread(drv.ingest_telemetry, body)
        await sim_subscribers.broadcast(
            machine_id, sim_frame, mesh_bytes, throttle_mesh=False
        )
        return sim_frame

    @app.post("/api/machines/{machine_id}/cad-assets")
    async def post_pressbrake_cad_asset(
        machine_id: str,
        request: Request,
        filename: Optional[str] = Query(default=None),
        link_id: Optional[str] = Query(default=None),
        parent_link_id: Optional[str] = Query(default=None),
        joint_type: str = Query(default="fixed"),
        axis_name: Optional[str] = Query(default=None),
        source_unit: str = Query(default="auto"),
        color_hex: str = Query(default="#94a3b8"),
        visibility_group: Optional[str] = Query(default=None),
        default_visibility: Optional[str] = Query(default=None),
        attach_to_tree: bool = Query(default=True),
        replace_existing: bool = Query(default=False),
        persist: bool = Query(default=True),
        max_faces: int = Query(default=DEFAULT_MAX_FACES),
    ) -> Dict[str, Any]:
        raw_bytes, json_meta = await _read_binary_or_base64_payload(request)
        resolved_filename = json_meta.get("filename", filename)
        if not isinstance(resolved_filename, str) or not resolved_filename.strip():
            raise HTTPException(status_code=400, detail="Missing required 'filename' parameter")

        resolved_link_id = json_meta.get("link_id", link_id)
        resolved_parent = json_meta.get("parent_link_id", parent_link_id)
        resolved_joint_type = str(json_meta.get("joint_type", joint_type))
        resolved_axis_name = json_meta.get("axis_name", axis_name)
        resolved_source_unit = str(json_meta.get("source_unit", source_unit))
        resolved_color_hex = str(json_meta.get("color_hex", color_hex))
        resolved_vis_group = json_meta.get("visibility_group", visibility_group)
        resolved_def_vis = json_meta.get("default_visibility", default_visibility)
        if isinstance(resolved_def_vis, str) and not resolved_def_vis.strip():
            resolved_def_vis = None
        resolved_attach = bool(json_meta.get("attach_to_tree", attach_to_tree))
        resolved_replace = bool(json_meta.get("replace_existing", replace_existing))
        resolved_persist = bool(json_meta.get("persist", persist))
        resolved_max_faces = int(json_meta.get("max_faces", max_faces))

        if isinstance(resolved_vis_group, str) and not resolved_vis_group.strip():
            resolved_vis_group = None
        if isinstance(resolved_parent, str) and not resolved_parent.strip():
            resolved_parent = None
        if isinstance(resolved_axis_name, str) and not resolved_axis_name.strip():
            resolved_axis_name = None
        if isinstance(resolved_link_id, str) and not resolved_link_id.strip():
            resolved_link_id = None

        bundle = store.get_bundle(machine_id)
        work_dir = store.ensure_writable_work_dir(machine_id, persist=resolved_persist)
        existing_link_ids = [lk.id for lk in bundle.manifest.links]

        try:
            import_res = await asyncio.to_thread(
                import_cad_bytes,
                raw_bytes,
                filename=resolved_filename.strip(),
                machine_dir=work_dir,
                link_id=resolved_link_id,
                existing_link_ids=existing_link_ids,
                replace_existing=resolved_replace,
                source_unit=resolved_source_unit,  # type: ignore[arg-type]
                color_hex=resolved_color_hex,
                max_faces=resolved_max_faces,
                world_up=bundle.manifest.world_up,
            )
            resolved_joint_id: Optional[str] = None
            if resolved_attach:
                updated_manifest, resolved_joint_id = attach_imported_cad_link(
                    bundle.manifest,
                    import_res,
                    parent_link_id=resolved_parent,
                    joint_type=resolved_joint_type,  # type: ignore[arg-type]
                    axis_name=resolved_axis_name,
                    color_hex=resolved_color_hex,
                    visibility_group=resolved_vis_group,  # type: ignore[arg-type]
                    default_visibility=resolved_def_vis,  # type: ignore[arg-type]
                    replace_existing=resolved_replace,
                )
            else:
                updated_manifest = bundle.manifest
        except (ValueError, ValidationError, FileNotFoundError) as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

        pb_manager.invalidate(machine_id)
        if resolved_attach:
            bundle, persisted = store.register_manifest(
                updated_manifest,
                persist=resolved_persist,
                machine_dir_override=None if resolved_persist else work_dir,
                dirty_links={import_res.link_id},
            )
        else:
            persisted = resolved_persist

        return {
            "machine_id": bundle.machine_id,
            "persisted": persisted,
            "link_id": import_res.link_id,
            "joint_id": resolved_joint_id,
            "filename": import_res.safe_filename,
            "detected_unit": import_res.detected_unit,
            "applied_scale_to_mm": import_res.applied_scale_to_mm,
            "bounds": import_res.bounds.model_dump(),
            "watertight_warning": import_res.watertight_warning,
            "manifest": _serialize_bundle_manifest(bundle),
        }

    @app.post("/api/machines/{machine_id}/assembly/op")
    async def post_pressbrake_assembly_op(
        machine_id: str,
        body: AssemblyOpRequest,
        bundle: PressbrakeAssetBundle = Depends(_require_pressbrake_bundle),
    ) -> Dict[str, Any]:
        persist = bool(body.persist)
        work_dir = store.ensure_writable_work_dir(machine_id, persist=persist)
        op_payload = body.model_dump()

        try:
            updated_manifest, dirty_links = await asyncio.to_thread(
                apply_assembly_operation,
                bundle.manifest,
                work_dir,
                op_payload,
            )
        except (ValueError, KeyError, FileNotFoundError, ValidationError) as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

        pb_manager.invalidate(machine_id)
        updated_bundle, persisted = store.register_manifest(
            updated_manifest,
            persist=persist,
            machine_dir_override=None if persist else work_dir,
            dirty_links=dirty_links,
        )
        return {
            "machine_id": updated_bundle.machine_id,
            "persisted": persisted,
            "manifest": _serialize_bundle_manifest(updated_bundle),
        }

    def _handle_export_package(machine_id: str) -> Response:
        bundle = store.get_bundle(machine_id)
        try:
            archive_bytes = export_msim_archive(
                bundle.manifest,
                bundle.machine_dir,
            )
        except (ValueError, FileNotFoundError) as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        return Response(
            content=archive_bytes,
            media_type="application/octet-stream",
            headers={
                "Content-Disposition": f'attachment; filename="{bundle.machine_id}.msim"'
            },
        )

    @app.get("/api/machines/{machine_id}/package/export")
    def get_export_pressbrake_package(machine_id: str) -> Response:
        return _handle_export_package(machine_id)

    @app.get("/api/machines/{machine_id}/export-package")
    def get_export_pressbrake_package_compat(machine_id: str) -> Response:
        return _handle_export_package(machine_id)

    # 3. WebSocket `/ws/telemetry` (Pressbrake 16-slot v1.3.0)
    @app.websocket("/ws/telemetry")
    async def ws_telemetry(
        ws: WebSocket,
        machine_id: str = Query(default=DEFAULT_PRESSBRAKE_MACHINE_ID),
    ) -> None:
        await ws.accept()
        try:
            _validate_safe_id(machine_id, "machine_id")
            drv = pb_manager.get_driver(machine_id)
        except HTTPException as exc:
            await ws.send_json({"type": "error", "detail": exc.detail})
            await ws.close(code=1008)
            return

        try:
            while True:
                raw_msg = await ws.receive_json()
                try:
                    tf = TelemetryFrame.model_validate(raw_msg)
                except ValidationError as exc:
                    await ws.send_json({"type": "error", "detail": str(exc)})
                    continue
                sim_frame, mesh_bytes = await asyncio.to_thread(
                    drv.ingest_telemetry, tf, motion_source_mode="LIVE_TWIN_RO"
                )
                await ws.send_json(sim_frame)
                await sim_subscribers.broadcast(
                    machine_id, sim_frame, mesh_bytes, throttle_mesh=True
                )
        except WebSocketDisconnect:
            return

    # 4. WebSocket `/ws/sim` (60 Hz SimStateFrame + <= 20 Hz 0x01 binary E22 + play/pause/step/reset)
    @app.websocket("/ws/sim")
    async def ws_sim(ws: WebSocket) -> None:
        await ws.accept()
        req_mid = (ws.query_params.get("machine_id") or "").strip()
        try:
            if req_mid:
                _ = store.get_bundle(req_mid)
                init_mid = req_mid
            else:
                init_mid = store.default_machine_id()
            session = PressbrakeSimSession(store, pb_manager, initial_machine_id=init_mid)
        except (HTTPException, FileNotFoundError) as exc:
            detail = exc.detail if isinstance(exc, HTTPException) else str(exc)
            await ws.send_json({"type": "error", "detail": detail})
            await ws.close(code=1008)
            return

        session_registry.register(session)
        send_lock = asyncio.Lock()
        play_task: Optional[asyncio.Task[None]] = None
        last_pushed_mesh_token: Tuple[int, int] = session.active_mesh_token
        last_mesh_push_time: float = 0.0
        external_mesh_pushed: bool = False

        async def send_frame(payload: Dict[str, Any]) -> None:
            async with send_lock:
                await ws.send_json(payload)

        async def send_bytes(payload: bytes) -> None:
            async with send_lock:
                await ws.send_bytes(payload)

        async def send_bytes_external(payload: bytes) -> None:
            nonlocal last_pushed_mesh_token, last_mesh_push_time, external_mesh_pushed
            await send_bytes(payload)
            last_mesh_push_time = time.perf_counter()
            last_pushed_mesh_token = (-1, -1)
            external_mesh_pushed = True

        sub_id = sim_subscribers.register(
            get_machine_id=lambda: session.current_machine_id,
            send_frame=send_frame,
            send_bytes=send_bytes_external,
        )

        def _is_mesh_tok_stale(active_tok: Tuple[int, int]) -> bool:
            if active_tok[1] == 0 and last_pushed_mesh_token[1] == 0:
                return False
            return active_tok != last_pushed_mesh_token

        async def flush_pending_mesh(*, force: bool = False) -> None:
            nonlocal last_pushed_mesh_token, last_mesh_push_time, external_mesh_pushed
            check_tok: Tuple[int, int] = (-1, -1) if force else last_pushed_mesh_token
            payload, new_tok = await asyncio.to_thread(
                session.get_mesh_binary_if_stale, check_tok
            )
            last_pushed_mesh_token = new_tok
            if payload is not None:
                await send_bytes(payload)
                last_mesh_push_time = time.perf_counter()
                external_mesh_pushed = False

        async def stop_playback() -> None:
            nonlocal play_task
            if play_task is not None:
                task = play_task
                play_task = None
                if not task.done():
                    task.cancel()
                    try:
                        await task
                    except asyncio.CancelledError:
                        pass

        async def run_playback(fps: float) -> None:
            nonlocal play_task, last_pushed_mesh_token, last_mesh_push_time, external_mesh_pushed
            period = 1.0 / max(1.0, min(120.0, fps))
            try:
                total = session.total_cycle_frames
                if total <= 0:
                    await send_frame(session.snapshot("No Cycle Loaded"))
                    return

                if session.current_cycle_cursor >= total - 1:
                    reset_bin = await asyncio.to_thread(
                        session.reset_for_replay,
                        force_mesh=external_mesh_pushed,
                    )
                    last_pushed_mesh_token = session.active_mesh_token
                    external_mesh_pushed = False
                    if reset_bin is not None:
                        await send_bytes(reset_bin)
                        last_mesh_push_time = time.perf_counter()

                cur = session.current_cycle_cursor
                start_idx = cur + 1 if session.cycle_started and cur < total - 1 else cur

                for idx in range(start_idx, total):
                    t0 = time.perf_counter()
                    frame, _modified = await asyncio.to_thread(
                        session.step_frame_with_flag, idx
                    )
                    await send_frame(frame)

                    is_terminal = (idx == total - 1) or bool(frame["has_fatal_crash"])
                    active_tok = session.active_mesh_token
                    if _is_mesh_tok_stale(active_tok):
                        now = time.perf_counter()
                        if is_terminal or (now - last_mesh_push_time) >= BINARY_MESH_MIN_INTERVAL_S:
                            await flush_pending_mesh(force=False)

                    if frame["has_fatal_crash"]:
                        break
                    elapsed = time.perf_counter() - t0
                    delay = max(0.0, period - elapsed)
                    await asyncio.sleep(delay)
            except asyncio.CancelledError:
                raise
            except WebSocketDisconnect:
                return
            except Exception as exc:
                try:
                    await send_frame({"type": "error", "detail": str(exc)})
                except Exception:
                    pass
            finally:
                if play_task is asyncio.current_task():
                    play_task = None

        await send_frame(session.snapshot("Initial Pose"))

        try:
            while True:
                msg = await ws.receive_json()
                cmd = msg.get("cmd")

                try:
                    if cmd == "select_machine":
                        await stop_playback()
                        target_id = str(msg.get("machine_id", ""))
                        try:
                            session.load_machine(target_id)
                        except HTTPException as exc:
                            await send_frame({"type": "error", "detail": exc.detail})
                            continue
                        restore_axes_opt = msg.get("axes")
                        if isinstance(restore_axes_opt, dict):
                            session.restore_axes(restore_axes_opt)
                        last_pushed_mesh_token = session.active_mesh_token
                        last_mesh_push_time = 0.0
                        external_mesh_pushed = False
                        await send_frame(session.snapshot("Machine Loaded"))

                    elif cmd == "jog":
                        await stop_playback()
                        axes_raw = msg.get("axes", {})
                        frame, modified = await asyncio.to_thread(
                            session.jog_with_flag,
                            axes_raw if isinstance(axes_raw, dict) else {},
                        )
                        await send_frame(frame)
                        if modified or _is_mesh_tok_stale(session.active_mesh_token):
                            await flush_pending_mesh(force=False)

                    elif cmd == "step":
                        await stop_playback()
                        if "frame_index" in msg and msg["frame_index"] is not None:
                            frame, modified = await asyncio.to_thread(
                                session.step_frame_with_flag, int(msg["frame_index"])
                            )
                        else:
                            delta = int(msg.get("delta", 1))
                            frame, modified = await asyncio.to_thread(
                                session.step_relative_with_flag, delta
                            )
                        await send_frame(frame)
                        if modified or _is_mesh_tok_stale(session.active_mesh_token):
                            await flush_pending_mesh(force=False)

                    elif cmd == "step_frame":
                        await stop_playback()
                        idx = int(msg.get("frame_index", 0))
                        frame, modified = await asyncio.to_thread(
                            session.step_frame_with_flag, idx
                        )
                        await send_frame(frame)
                        if modified or _is_mesh_tok_stale(session.active_mesh_token):
                            await flush_pending_mesh(force=False)

                    elif cmd in ("reset", "home"):
                        await stop_playback()
                        label = "Reset" if cmd == "reset" else "Homed"
                        frame, reset_bin = await asyncio.to_thread(
                            session.reset_with_flag, home_axes=True, label=label
                        )
                        await send_frame(frame)
                        last_pushed_mesh_token = session.active_mesh_token
                        external_mesh_pushed = False
                        await send_bytes(reset_bin)
                        last_mesh_push_time = time.perf_counter()

                    elif cmd == "reset_stock":
                        await stop_playback()
                        frame, reset_bin = await asyncio.to_thread(
                            session.reset_with_flag, home_axes=False, label="Stock Reset"
                        )
                        await send_frame(frame)
                        last_pushed_mesh_token = session.active_mesh_token
                        external_mesh_pushed = False
                        await send_bytes(reset_bin)
                        last_mesh_push_time = time.perf_counter()

                    elif cmd == "play":
                        await stop_playback()
                        fps = float(msg.get("fps", 60.0))
                        play_task = asyncio.create_task(run_playback(fps))

                    elif cmd == "pause":
                        await stop_playback()
                        await send_frame(session.pause_snapshot())
                        await flush_pending_mesh(force=False)

                    elif cmd == "set_visibility_state":
                        await send_frame(session.set_visibility_state(msg))

                    else:
                        await send_frame(
                            {"type": "error", "detail": f"Unsupported pressbrake command: '{cmd}'"}
                        )
                except WebSocketDisconnect:
                    raise
                except Exception as exc:
                    await send_frame({"type": "error", "detail": str(exc)})
        except WebSocketDisconnect:
            return
        finally:
            session_registry.unregister(session)
            sim_subscribers.unregister(sub_id)
            await stop_playback()

    return app


app = create_pressbrake_sidecar_app()


if __name__ == "__main__":
    import uvicorn

    port = int(os.environ.get("PRESSBRAKE_SIM_PORT", "8000"))
    uvicorn.run(app, host="127.0.0.1", port=port)
