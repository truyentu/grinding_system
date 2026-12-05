"""Portable `.msim` single-file machine archive export & security-hardened import (M7).

Archive layout:
- `msim_package.json`: format metadata + per-file SHA-256 checksums (`format_version: "1.0"`)
- `machine.json`: validated MachineManifest v1.1 with clean relative `meshes/<file>` URIs
- `meshes/*`: all referenced mesh assets
- `sample_cycle.json` / `sample_program.json` / `plc_mapping.json` (optional)
"""

from __future__ import annotations

import copy
import hashlib
import io
import json
import posixpath
import shutil
import tempfile
import zipfile
from datetime import datetime, timezone
from pathlib import Path, PurePosixPath
from typing import TYPE_CHECKING, Any, Collection, Dict, List, Optional, Sequence, Tuple

from pydantic import ValidationError

from machine_sim.builder.cad_importer import validate_safe_id
from machine_sim.core.geometry_builder import build_link_solid
from machine_sim.core.manifest_schema import MachineManifest

if TYPE_CHECKING:
    from machine_sim.drivers.plc_config_mapper import PlcMappingConfig
    from machine_sim.gcode.machine_steps import MachineStepsDocument
    from machine_sim.tooling.tool_library import MachineToolingConfig, ToolDefinition

MAX_ARCHIVE_UNCOMPRESSED_BYTES = 200 * 1024 * 1024  # 200 MB zip-bomb cap
_READ_CHUNK_BYTES = 256 * 1024
_S_IFLNK = 0o120000
_OPTIONAL_PRESSBRAKE_FILES: Tuple[str, ...] = (
    "pressbrake_tools.json",
    "pressbrake_tooling.json",
    "pressbrake_program.json",
    "machine_drive_config.json",
    "machine_calibration_limits.json",
)


def _validate_zip_entry_path(raw_name: str, *, allow_dir: bool = False) -> Optional[str]:
    """Reject Zip-Slip traversal, absolute paths, drive letters, and backslashes/null bytes."""
    if not raw_name or "\x00" in raw_name or ":" in raw_name:
        raise ValueError(f"Unsafe archive entry path rejected: '{raw_name}'")
    if raw_name.startswith(("/", "\\")) or "\\" in raw_name:
        raise ValueError(f"Unsafe archive entry path rejected: '{raw_name}'")

    is_dir = raw_name.endswith("/")
    if is_dir and not allow_dir:
        raise ValueError(f"Unexpected directory entry: '{raw_name}'")
    trimmed = raw_name[:-1] if is_dir else raw_name
    if not trimmed:
        return None if is_dir else _raise_bad_path(raw_name)

    parts = trimmed.split("/")
    for seg in parts:
        if not seg or seg in (".", ".."):
            raise ValueError(f"Path traversal segment rejected in archive: '{raw_name}'")

    p = PurePosixPath(trimmed)
    if p.is_absolute():
        raise ValueError(f"Absolute path rejected in archive: '{raw_name}'")
    return trimmed


def _raise_bad_path(raw_name: str) -> str:
    raise ValueError(f"Invalid archive entry path: '{raw_name}'")


def _validate_manifest_mesh_rel_uri(uri: str) -> str:
    norm = uri.replace("\\", "/")
    if norm.startswith(("/", "~")) or ":" in norm or "\x00" in norm:
        raise ValueError(f"Unsafe mesh URI in archive manifest: '{uri}'")
    parts = [p for p in norm.split("/") if p]
    if not parts or any(p in (".", "..") for p in parts):
        raise ValueError(f"Unsafe mesh URI traversal in archive manifest: '{uri}'")
    return posixpath.normpath("/".join(parts))


def export_msim_archive(
    manifest: MachineManifest,
    machine_dir: Path,
    *,
    plc_mapping: Optional[PlcMappingConfig] = None,
    tooling_config: Optional[MachineToolingConfig] = None,
    custom_tools: Optional[Sequence[ToolDefinition]] = None,
    active_program: Optional[MachineStepsDocument] = None,
) -> bytes:
    """Serialize `manifest`, referenced meshes, optional cycle/program/plc_mapping/tooling/msteps, and SHA-256 map to `.msim`."""
    m_dir = Path(machine_dir)
    data = copy.deepcopy(manifest.model_dump())

    entries: Dict[str, bytes] = {}
    used_mesh_names: Dict[str, str] = {}

    for link in data["links"]:
        geom = link.get("geometry", {})
        if geom.get("type") != "mesh":
            continue
        raw_uri = str(geom["uri"])
        raw_path = Path(raw_uri)
        src_path = raw_path if raw_path.is_absolute() else (m_dir / raw_path)
        if not src_path.is_file():
            raise FileNotFoundError(
                f"Cannot export .msim: mesh asset missing for link '{link['id']}': {src_path}"
            )
        mesh_bytes = src_path.read_bytes()
        base_name = Path(raw_uri.replace("\\", "/")).name
        if not base_name or base_name in (".", ".."):
            base_name = f"{link['id']}.stl"

        rel_uri = f"meshes/{base_name}"
        if rel_uri in used_mesh_names and used_mesh_names[rel_uri] != str(src_path.resolve()):
            stem = Path(base_name).stem
            suffix = Path(base_name).suffix or ".stl"
            rel_uri = f"meshes/{link['id']}_{stem}{suffix}"

        used_mesh_names[rel_uri] = str(src_path.resolve())
        geom["uri"] = rel_uri
        entries[rel_uri] = mesh_bytes

    # Validate cleaned manifest before writing archive
    MachineManifest.model_validate(data)
    entries["machine.json"] = (
        json.dumps(data, indent=2, ensure_ascii=False) + "\n"
    ).encode("utf-8")

    for aux_name in ("sample_cycle.json", "sample_program.json", *_OPTIONAL_PRESSBRAKE_FILES):
        aux_path = m_dir / aux_name
        if aux_path.is_file():
            entries[aux_name] = aux_path.read_bytes()

    tools_meshes_dir = m_dir / "tools_meshes"
    if tools_meshes_dir.is_dir():
        for tm_file in sorted(tools_meshes_dir.rglob("*")):
            if tm_file.is_symlink() or not tm_file.is_file():
                continue
            rel_posix = tm_file.relative_to(m_dir).as_posix()
            _validate_zip_entry_path(rel_posix, allow_dir=False)
            entries[rel_posix] = tm_file.read_bytes()

    if plc_mapping is not None:
        normalized_plc = plc_mapping.model_copy(update={"machine_id": manifest.machine_id})
        entries["plc_mapping.json"] = (
            json.dumps(normalized_plc.model_dump(), indent=2, ensure_ascii=False) + "\n"
        ).encode("utf-8")
    else:
        plc_path = m_dir / "plc_mapping.json"
        if plc_path.is_file():
            entries["plc_mapping.json"] = plc_path.read_bytes()

    if tooling_config is not None:
        normalized_tooling = tooling_config.model_copy(update={"machine_id": manifest.machine_id})
        entries["tooling.json"] = (
            json.dumps(normalized_tooling.model_dump(), indent=2, ensure_ascii=False) + "\n"
        ).encode("utf-8")
    else:
        tooling_path = m_dir / "tooling.json"
        if tooling_path.is_file():
            entries["tooling.json"] = tooling_path.read_bytes()

    if custom_tools is not None:
        if len(custom_tools) > 0:
            entries["tools.json"] = (
                json.dumps([t.model_dump() for t in custom_tools], indent=2, ensure_ascii=False) + "\n"
            ).encode("utf-8")
    else:
        tools_path = m_dir / "tools.json"
        if tools_path.is_file():
            entries["tools.json"] = tools_path.read_bytes()

    if active_program is not None:
        normalized_prog = active_program.model_copy(update={"machine_id": manifest.machine_id})
        entries["active_program.msteps.json"] = (
            json.dumps(normalized_prog.model_dump(), indent=2, ensure_ascii=False) + "\n"
        ).encode("utf-8")
    else:
        prog_path = m_dir / "active_program.msteps.json"
        if prog_path.is_file():
            entries["active_program.msteps.json"] = prog_path.read_bytes()

    sha_map = {
        name: hashlib.sha256(payload).hexdigest()
        for name, payload in sorted(entries.items())
    }
    pkg_meta = {
        "format_version": "1.0",
        "machine_id": manifest.machine_id,
        "created_utc": datetime.now(timezone.utc).isoformat(),
        "sha256": sha_map,
    }
    entries["msim_package.json"] = (
        json.dumps(pkg_meta, indent=2, ensure_ascii=False) + "\n"
    ).encode("utf-8")

    buf = io.BytesIO()
    with zipfile.ZipFile(buf, mode="w", compression=zipfile.ZIP_DEFLATED) as zf:
        for name in sorted(entries.keys()):
            zf.writestr(name, entries[name])
    return buf.getvalue()


def import_msim_archive(
    archive_bytes: bytes,
    target_machines_dir: Path,
    *,
    machine_id_override: Optional[str] = None,
    persist: bool = True,
    allowed_categories: Optional[Collection[str]] = None,
) -> Tuple[MachineManifest, Path, bool]:
    """Validate and extract a `.msim` archive safely into `target_machines_dir` (or temp dir).

    Enforces Zip-Slip rejection, symlink rejection, `<= 200 MB` uncompressed size cap,
    SHA-256 verification against `msim_package.json`, `MachineManifest` schema validation,
    and `build_link_solid` checks on all links before committing files to disk.
    """
    if not archive_bytes:
        raise ValueError("Uploaded .msim archive is empty")

    if machine_id_override is not None and machine_id_override.strip():
        validate_safe_id(machine_id_override.strip(), "machine_id_override")

    try:
        zf_ctx = zipfile.ZipFile(io.BytesIO(archive_bytes), mode="r")
    except zipfile.BadZipFile as exc:
        raise ValueError(f"Invalid .msim ZIP archive: {exc}") from exc

    extracted_files: Dict[str, bytes] = {}
    with zf_ctx as zf:
        infos = zf.infolist()
        if not infos:
            raise ValueError("Archive contains no entries")

        declared_total = 0
        for info in infos:
            unix_mode = (info.external_attr >> 16) & 0o170000
            if unix_mode == _S_IFLNK:
                raise ValueError(f"Symlink entry forbidden in .msim archive: '{info.filename}'")
            if info.file_size < 0:
                raise ValueError(f"Negative entry size in archive: '{info.filename}'")
            declared_total += info.file_size
            if declared_total > MAX_ARCHIVE_UNCOMPRESSED_BYTES:
                raise ValueError(
                    f"Archive exceeds maximum uncompressed limit of {MAX_ARCHIVE_UNCOMPRESSED_BYTES} bytes"
                )
            _validate_zip_entry_path(info.filename, allow_dir=info.is_dir())

        actual_total = 0
        for info in infos:
            if info.is_dir():
                continue
            clean_name = _validate_zip_entry_path(info.filename, allow_dir=False)
            assert clean_name is not None
            if clean_name in extracted_files:
                raise ValueError(f"Duplicate entry '{clean_name}' in .msim archive")

            chunks: List[bytes] = []
            with zf.open(info, mode="r") as stream:
                while True:
                    chunk = stream.read(_READ_CHUNK_BYTES)
                    if not chunk:
                        break
                    actual_total += len(chunk)
                    if actual_total > MAX_ARCHIVE_UNCOMPRESSED_BYTES:
                        raise ValueError(
                            f"Archive stream exceeds maximum uncompressed limit of "
                            f"{MAX_ARCHIVE_UNCOMPRESSED_BYTES} bytes"
                        )
                    chunks.append(chunk)
            extracted_files[clean_name] = b"".join(chunks)

    if "machine.json" not in extracted_files:
        raise ValueError("Archive missing required 'machine.json'")

    if "msim_package.json" in extracted_files:
        try:
            pkg_meta = json.loads(extracted_files["msim_package.json"].decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError) as exc:
            raise ValueError(f"Invalid msim_package.json: {exc}") from exc
        if pkg_meta.get("format_version") != "1.0":
            raise ValueError(
                f"Unsupported msim_package format_version: {pkg_meta.get('format_version')!r}"
            )
        digest_map = pkg_meta.get("sha256")
        if digest_map is None:
            digest_map = pkg_meta.get("sha256_manifest")
        if not isinstance(digest_map, dict) or "machine.json" not in digest_map:
            raise ValueError("msim_package.json missing SHA-256 entry for 'machine.json'")
        for rel_path, expected_hex in digest_map.items():
            clean_rel = _validate_zip_entry_path(str(rel_path), allow_dir=False)
            assert clean_rel is not None
            if clean_rel not in extracted_files:
                raise ValueError(f"Archive missing file listed in msim_package.json: '{clean_rel}'")
            actual_hex = hashlib.sha256(extracted_files[clean_rel]).hexdigest()
            if actual_hex.lower() != str(expected_hex).lower():
                raise ValueError(
                    f"SHA-256 mismatch for '{clean_rel}': expected {expected_hex}, got {actual_hex}"
                )

    try:
        manifest_data = json.loads(extracted_files["machine.json"].decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise ValueError(f"Invalid machine.json in archive: {exc}") from exc

    if machine_id_override is not None and machine_id_override.strip():
        manifest_data["machine_id"] = machine_id_override.strip()

    validate_safe_id(str(manifest_data.get("machine_id", "")), "machine_id")

    for link in manifest_data.get("links", ()):
        geom = link.get("geometry", {})
        if geom.get("type") == "mesh":
            clean_uri = _validate_manifest_mesh_rel_uri(str(geom.get("uri", "")))
            if clean_uri not in extracted_files:
                raise ValueError(
                    f"Archive missing mesh '{clean_uri}' referenced by link '{link.get('id')}'"
                )
            geom["uri"] = clean_uri

    try:
        manifest = MachineManifest.model_validate(manifest_data)
    except ValidationError as exc:
        raise ValueError(f"Invalid MachineManifest in .msim archive: {exc}") from exc

    if allowed_categories is not None and manifest.machine_category not in set(allowed_categories):
        raise ValueError(
            f"NON_PRESSBRAKE_PACKAGE_FORBIDDEN: machine_category='{manifest.machine_category}' "
            f"is not in allowed categories {sorted(set(allowed_categories))}"
        )

    imported_plc_mapping: Optional[Any] = None
    if "plc_mapping.json" in extracted_files:
        try:
            from machine_sim.drivers.plc_config_mapper import PlcMappingConfig

            plc_raw = json.loads(extracted_files["plc_mapping.json"].decode("utf-8"))
            imported_plc_mapping = PlcMappingConfig.model_validate(plc_raw).model_copy(
                update={"machine_id": manifest.machine_id}
            )
        except (UnicodeDecodeError, json.JSONDecodeError, ValidationError, ValueError) as exc:
            raise ValueError(f"Invalid plc_mapping.json in .msim archive: {exc}") from exc

    imported_tools: Optional[List[Any]] = None
    if "tools.json" in extracted_files:
        try:
            from machine_sim.tooling.tool_library import ToolDefinition

            tools_raw = json.loads(extracted_files["tools.json"].decode("utf-8"))
            if not isinstance(tools_raw, list):
                raise ValueError("tools.json must be a JSON array of ToolDefinition objects")
            imported_tools = [ToolDefinition.model_validate(item) for item in tools_raw]
        except (UnicodeDecodeError, json.JSONDecodeError, ValidationError, ValueError) as exc:
            raise ValueError(f"Invalid tools.json in .msim archive: {exc}") from exc

    imported_tooling: Optional[Any] = None
    if "tooling.json" in extracted_files:
        try:
            from machine_sim.tooling.tool_library import MachineToolingConfig

            tooling_raw = json.loads(extracted_files["tooling.json"].decode("utf-8"))
            imported_tooling = MachineToolingConfig.model_validate(tooling_raw).model_copy(
                update={"machine_id": manifest.machine_id}
            )
            if imported_tooling.target_tool_link_id is not None:
                manifest_link_ids = {lk.id for lk in manifest.links}
                if imported_tooling.target_tool_link_id not in manifest_link_ids:
                    raise ValueError(
                        f"target_tool_link_id '{imported_tooling.target_tool_link_id}' not found in manifest links"
                    )
        except (UnicodeDecodeError, json.JSONDecodeError, ValidationError, ValueError) as exc:
            raise ValueError(f"Invalid tooling.json in .msim archive: {exc}") from exc

    imported_program: Optional[Any] = None
    if "active_program.msteps.json" in extracted_files:
        try:
            from machine_sim.gcode.machine_steps import MachineStepsDocument

            prog_raw = json.loads(extracted_files["active_program.msteps.json"].decode("utf-8"))
            imported_program = MachineStepsDocument.model_validate(prog_raw).model_copy(
                update={"machine_id": manifest.machine_id}
            )
        except (UnicodeDecodeError, json.JSONDecodeError, ValidationError, ValueError) as exc:
            raise ValueError(f"Invalid active_program.msteps.json in .msim archive: {exc}") from exc

    committed_ephemeral = False
    staging_dir = Path(tempfile.mkdtemp(prefix=f"msim_import_{manifest.machine_id}_"))
    try:
        for rel_path, payload in extracted_files.items():
            if rel_path == "msim_package.json":
                continue
            out_path = (staging_dir / rel_path).resolve()
            if not out_path.is_relative_to(staging_dir.resolve()):
                raise ValueError(f"Refusing write outside destination directory: '{rel_path}'")
            out_path.parent.mkdir(parents=True, exist_ok=True)
            if rel_path == "machine.json":
                out_path.write_text(
                    json.dumps(manifest.model_dump(), indent=2, ensure_ascii=False) + "\n",
                    encoding="utf-8",
                )
            elif rel_path == "plc_mapping.json" and imported_plc_mapping is not None:
                out_path.write_text(
                    json.dumps(imported_plc_mapping.model_dump(), indent=2, ensure_ascii=False) + "\n",
                    encoding="utf-8",
                )
            elif rel_path == "tooling.json" and imported_tooling is not None:
                out_path.write_text(
                    json.dumps(imported_tooling.model_dump(), indent=2, ensure_ascii=False) + "\n",
                    encoding="utf-8",
                )
            elif rel_path == "tools.json" and imported_tools is not None:
                out_path.write_text(
                    json.dumps([t.model_dump() for t in imported_tools], indent=2, ensure_ascii=False) + "\n",
                    encoding="utf-8",
                )
            elif rel_path == "active_program.msteps.json" and imported_program is not None:
                out_path.write_text(
                    json.dumps(imported_program.model_dump(), indent=2, ensure_ascii=False) + "\n",
                    encoding="utf-8",
                )
            else:
                out_path.write_bytes(payload)

        for link in manifest.links:
            build_link_solid(link, base_dir=staging_dir)

        if imported_tools is not None:
            from machine_sim.tooling.tool_library import build_tool_link_solid

            for t_def in imported_tools:
                build_tool_link_solid(t_def, base_dir=staging_dir)

        if not persist:
            committed_ephemeral = True
            return manifest, staging_dir, False

        root = Path(target_machines_dir).resolve()
        root.mkdir(parents=True, exist_ok=True)
        dest_dir = (root / manifest.machine_id).resolve()
        if dest_dir.parent != root:
            raise ValueError(f"Unsafe target directory for machine_id '{manifest.machine_id}'")
        dest_dir.mkdir(parents=True, exist_ok=True)
        shutil.copytree(staging_dir, dest_dir, dirs_exist_ok=True)
        return manifest, dest_dir, True
    finally:
        if (persist or not committed_ephemeral) and staging_dir.exists():
            shutil.rmtree(staging_dir, ignore_errors=True)
