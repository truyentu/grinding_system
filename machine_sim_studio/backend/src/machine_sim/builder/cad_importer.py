"""Non-destructive multi-format CAD importer & unit normalizer (M7).

Supports `.stl`, `.step`/`.stp`, `.iges`/`.igs` (via `cascadio`), `.glb`/`.gltf`,
`.obj`, and `.ply`. Preserves untouched raw uploads in `cad_raw/`, normalizes
geometry to canonical millimeters (`mm`), welds/cleans/decimates meshes, writes
binary `.stl` assets to `meshes/<link_id>.stl`, validates `build_link_solid`,
and computes exact `CadBounds`.
"""

from __future__ import annotations

import io
import math
import re
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Literal, Optional, Tuple

import cascadio
import manifold3d as m3d
import numpy as np
import trimesh
from pydantic import BaseModel

from machine_sim.core.geometry_builder import LinkSolid, build_link_solid
from machine_sim.core.manifest_schema import MeshGeometrySpec, WorldUp

_SAFE_ID_RE = re.compile(r"^[A-Za-z0-9_-]+$")
_SANITIZE_SUB_RE = re.compile(r"[^A-Za-z0-9_-]+")

BREP_EXTENSIONS = frozenset({".step", ".stp", ".iges", ".igs"})
MESH_EXTENSIONS = frozenset({".stl", ".glb", ".gltf", ".obj", ".ply"})
SUPPORTED_CAD_EXTENSIONS = BREP_EXTENSIONS | MESH_EXTENSIONS

DEFAULT_MAX_FACES = 80_000
SourceUnit = Literal["auto", "mm", "cm", "m", "inch"]

UNIT_TO_MM: dict[str, float] = {
    "mm": 1.0,
    "cm": 10.0,
    "m": 1000.0,
    "inch": 25.4,
}


class CadBounds(BaseModel):
    """Canonical millimeter bounding-box & topology summary for an imported CAD mesh."""

    bbox_min_mm: Tuple[float, float, float]
    bbox_max_mm: Tuple[float, float, float]
    bbox_extents_mm: Tuple[float, float, float]
    centroid_mm: Tuple[float, float, float]
    bottom_center_mm: Tuple[float, float, float]
    top_center_mm: Tuple[float, float, float]
    vertex_count: int
    face_count: int
    is_watertight: bool


@dataclass(frozen=True)
class CadImportResult:
    """Result returned after importing and normalizing a CAD mesh into a machine dir."""

    link_id: str
    safe_filename: str
    mesh_rel_uri: str
    detected_unit: str
    applied_scale_to_mm: float
    bounds: CadBounds
    solid: LinkSolid
    watertight_warning: Optional[str] = None


def validate_safe_id(raw_id: str, label: str = "id") -> str:
    """Validate that an identifier matches `^[A-Za-z0-9_-]+$`."""
    if not raw_id or not _SAFE_ID_RE.match(raw_id):
        raise ValueError(f"Invalid {label}: '{raw_id}'")
    return raw_id


def sanitize_safe_id(raw: str, fallback: str = "cad_part") -> str:
    """Sanitize an arbitrary string (e.g. file stem) into a safe identifier."""
    cleaned = _SANITIZE_SUB_RE.sub("_", raw.strip()).strip("_-")
    return cleaned or fallback


def deduplicate_id(candidate: str, existing_ids: Iterable[str]) -> str:
    """Return `candidate` or `candidate_<n>` if `candidate` already exists."""
    existing = set(existing_ids)
    if candidate not in existing:
        return candidate
    idx = 2
    while f"{candidate}_{idx}" in existing:
        idx += 1
    return f"{candidate}_{idx}"


def sanitize_safe_filename(filename: str) -> str:
    """Validate & sanitize an uploaded CAD filename, blocking traversal and bad extensions."""
    if not filename or "\x00" in filename:
        raise ValueError("CAD filename must be non-empty")
    if "/" in filename or "\\" in filename or ".." in filename or ":" in filename:
        raise ValueError(f"Unsafe CAD filename rejected: '{filename}'")

    p = Path(filename)
    ext = p.suffix.lower()
    if ext not in SUPPORTED_CAD_EXTENSIONS:
        raise ValueError(
            f"Unsupported CAD extension '{ext}'. Supported: {sorted(SUPPORTED_CAD_EXTENSIONS)}"
        )
    safe_stem = sanitize_safe_id(p.stem, fallback="cad_asset")
    return f"{safe_stem}{ext}"


def detect_brep_unit(raw_bytes: bytes, ext: str) -> str:
    """Inspect ISO-10303-21 STEP or IGES unit declarations.

    Note: INCH STEP files also declare a secondary `SI_UNIT(.MILLI., .METRE.)`
    inside `LENGTH_MEASURE_WITH_UNIT(25.4, ...)`, so `CONVERSION_BASED_UNIT` is
    checked before `SI_UNIT`.
    """
    text = raw_bytes.decode("latin-1", errors="ignore")
    ext_lower = ext.lower()
    if ext_lower in (".step", ".stp"):
        upper = text.upper()
        if re.search(r"CONVERSION_BASED_UNIT\s*\(\s*['\"]INCH(?:ES)?['\"]", upper):
            return "inch"
        if re.search(r"LENGTH_MEASURE_WITH_UNIT\s*\(\s*LENGTH_MEASURE\s*\(\s*25\.4\s*\)", upper):
            return "inch"
        if re.search(
            r"SI_UNIT\s*\(\s*\.MILLI\.\s*,\s*\.METRE\.\s*\)", upper
        ):
            return "mm"
        if re.search(
            r"SI_UNIT\s*\(\s*\.CENTI\.\s*,\s*\.METRE\.\s*\)", upper
        ):
            return "cm"
        if re.search(
            r"SI_UNIT\s*\(\s*[\$*]\s*,\s*\.METRE\.\s*\)", upper
        ):
            return "m"
        return "mm"

    # IGES Global section (cols 1-72, 'G' at col 73)
    global_chunks: list[str] = []
    for line in text.splitlines():
        if len(line) >= 73 and line[72] == "G":
            global_chunks.append(line[:72])
    if global_chunks:
        g_joined = "".join(global_chunks)
        fields = g_joined.split(",")
        if len(fields) >= 15:
            flag = fields[13].strip()
            unit_name = fields[14].strip().upper()
            if flag == "1" or "IN" in unit_name:
                return "inch"
            if flag == "2" or "MM" in unit_name:
                return "mm"
            if flag == "6" or unit_name.endswith("M"):
                return "m"
            if flag == "10" or "CM" in unit_name:
                return "cm"
    return "mm"


def _load_raw_mesh_from_bytes(
    raw_bytes: bytes,
    ext: str,
) -> trimesh.Trimesh:
    """Load BREP (via cascadio -> GLB) or polygonal mesh bytes into a single Trimesh."""
    if ext in BREP_EXTENSIONS:
        ft = cascadio.STEP if ext in (".step", ".stp") else cascadio.IGES
        glb_bytes = cascadio.to_glb_bytes(
            raw_bytes,
            file_type=ft,
            tol_linear=0.05,
            tol_angular=0.5,
            merge_primitives=True,
        )
        if not glb_bytes:
            raise ValueError(f"Failed to tessellate CAD BREP ({ext}) via cascadio")
        loaded = trimesh.load(io.BytesIO(glb_bytes), file_type="glb", force="mesh")
    else:
        fmt = ext.lstrip(".")
        loaded = trimesh.load(io.BytesIO(raw_bytes), file_type=fmt, force="mesh")

    if isinstance(loaded, trimesh.Scene):
        dumped = loaded.dump(concatenate=True)
        tm = dumped
    else:
        tm = loaded

    if not isinstance(tm, trimesh.Trimesh) or len(tm.faces) == 0:
        raise ValueError("Imported CAD file contains no valid triangular faces")
    return tm


def _clean_trimesh(tm: trimesh.Trimesh) -> trimesh.Trimesh:
    """Weld duplicate vertices, drop degenerate/duplicate faces, and fix winding."""
    cleaned = tm.copy()
    cleaned.merge_vertices()
    cleaned.update_faces(cleaned.nondegenerate_faces())
    cleaned.update_faces(cleaned.unique_faces())
    cleaned.remove_unreferenced_vertices()
    if len(cleaned.faces) == 0 or len(cleaned.vertices) == 0:
        raise ValueError("Mesh contains zero valid faces after cleanup")
    cleaned.fix_normals()
    if cleaned.is_watertight and cleaned.volume < 0.0:
        cleaned.invert()
    return cleaned


def _vertex_cluster_decimate(tm: trimesh.Trimesh, max_faces: int) -> trimesh.Trimesh:
    """Deterministic grid vertex-clustering fallback when mesh is non-watertight."""
    verts = np.asarray(tm.vertices, dtype=np.float64)
    faces = np.asarray(tm.faces, dtype=np.int64)
    bmin = verts.min(axis=0)
    span = np.maximum(verts.max(axis=0) - bmin, 1e-6)

    bins = max(8, int(round(math.sqrt(max_faces * 0.5))))
    best_mesh: Optional[trimesh.Trimesh] = None
    for _ in range(18):
        cell_idx = np.floor(((verts - bmin) / span) * bins).astype(np.int64)
        _, unique_inv = np.unique(cell_idx, axis=0, return_inverse=True)
        n_new = int(unique_inv.max()) + 1
        sums = np.zeros((n_new, 3), dtype=np.float64)
        counts = np.zeros(n_new, dtype=np.int64)
        np.add.at(sums, unique_inv, verts)
        np.add.at(counts, unique_inv, 1)
        new_verts = sums / counts[:, None]

        remapped = unique_inv[faces]
        valid = (
            (remapped[:, 0] != remapped[:, 1])
            & (remapped[:, 1] != remapped[:, 2])
            & (remapped[:, 0] != remapped[:, 2])
        )
        new_faces = remapped[valid]
        if len(new_faces) > 0:
            candidate = trimesh.Trimesh(vertices=new_verts, faces=new_faces, process=True)
            candidate.update_faces(candidate.unique_faces())
            candidate.remove_unreferenced_vertices()
            if len(candidate.faces) <= max_faces and len(candidate.faces) > 0:
                best_mesh = candidate
                break
        next_bins = max(2, int(bins * 0.72))
        if next_bins == bins:
            break
        bins = next_bins

    if best_mesh is None:
        # Final safe fallback: keep convex hull or capped faces
        hull = tm.convex_hull
        if len(hull.faces) <= max_faces:
            return hull
        return trimesh.Trimesh(
            vertices=tm.vertices,
            faces=tm.faces[:max_faces],
            process=True,
        )
    return best_mesh


def _decimate_trimesh_to_max_faces(
    tm: trimesh.Trimesh,
    max_faces: int,
) -> trimesh.Trimesh:
    """Reduce triangle count <= `max_faces` via manifold3d simplify or vertex clustering."""
    if len(tm.faces) <= max_faces:
        return tm

    if tm.is_watertight:
        m_in = m3d.Mesh(
            vert_properties=np.ascontiguousarray(tm.vertices, dtype=np.float32),
            tri_verts=np.ascontiguousarray(tm.faces, dtype=np.uint32),
        )
        m_in.merge()
        mf = m3d.Manifold(m_in)
        if mf.status() == m3d.Error.NoError and not mf.is_empty():
            extents = np.asarray(tm.extents, dtype=np.float64)
            diag = max(float(np.linalg.norm(extents)), 1e-3)
            tol = max(1e-4 * diag, 1e-4)
            low_tol = 0.0
            high_mf: Optional[m3d.Manifold] = None
            high_tol = tol
            for _ in range(16):
                cand = mf.simplify(tol)
                if not cand.is_empty() and cand.num_tri() <= max_faces:
                    high_mf = cand
                    high_tol = tol
                    break
                low_tol = tol
                tol *= 2.0

            if high_mf is not None:
                # Refine tolerance via binary search to preserve maximum detail <= max_faces
                lo, hi = low_tol, high_tol
                best_mf = high_mf
                for _ in range(6):
                    mid = 0.5 * (lo + hi)
                    cand = mf.simplify(mid)
                    if not cand.is_empty() and cand.num_tri() <= max_faces:
                        best_mf = cand
                        hi = mid
                    else:
                        lo = mid
                out_m = best_mf.to_mesh64()
                out_tm = trimesh.Trimesh(
                    vertices=np.asarray(out_m.vert_properties[:, :3], dtype=np.float64),
                    faces=np.asarray(out_m.tri_verts, dtype=np.int64),
                    process=True,
                )
                return _clean_trimesh(out_tm)

    return _clean_trimesh(_vertex_cluster_decimate(tm, max_faces=max_faces))


def compute_cad_bounds(
    tm: trimesh.Trimesh,
    *,
    world_up: WorldUp = "+Z",
) -> CadBounds:
    """Compute exact millimeter bounds, centroid, bottom/top center, and watertightness."""
    bounds = np.asarray(tm.bounds, dtype=np.float64)
    bmin = bounds[0]
    bmax = bounds[1]
    extents = bmax - bmin
    mid = 0.5 * (bmin + bmax)

    centroid_arr = np.asarray(tm.centroid, dtype=np.float64)
    if centroid_arr.shape != (3,) or not np.all(np.isfinite(centroid_arr)):
        centroid_arr = mid

    if world_up == "+Y":
        bottom = (float(mid[0]), float(bmin[1]), float(mid[2]))
        top = (float(mid[0]), float(bmax[1]), float(mid[2]))
    else:
        bottom = (float(mid[0]), float(mid[1]), float(bmin[2]))
        top = (float(mid[0]), float(mid[1]), float(bmax[2]))

    return CadBounds(
        bbox_min_mm=(float(bmin[0]), float(bmin[1]), float(bmin[2])),
        bbox_max_mm=(float(bmax[0]), float(bmax[1]), float(bmax[2])),
        bbox_extents_mm=(float(extents[0]), float(extents[1]), float(extents[2])),
        centroid_mm=(float(centroid_arr[0]), float(centroid_arr[1]), float(centroid_arr[2])),
        bottom_center_mm=bottom,
        top_center_mm=top,
        vertex_count=int(len(tm.vertices)),
        face_count=int(len(tm.faces)),
        is_watertight=bool(tm.is_watertight),
    )


def _resolve_scale_and_detected_unit(
    raw_bytes: bytes,
    ext: str,
    source_unit: SourceUnit,
) -> Tuple[str, float]:
    if source_unit not in ("auto", "mm", "cm", "m", "inch"):
        raise ValueError(f"Unsupported source_unit: '{source_unit}'")

    if ext in BREP_EXTENSIONS:
        header_unit = detect_brep_unit(raw_bytes, ext)
        effective_unit = header_unit if source_unit == "auto" else source_unit
        # cascadio converts the BREP document's declared unit into meters in GLB.
        # When source_unit overrides a mistagged STEP file (e.g. m-tagged mm numbers),
        # invert header_unit->m and apply effective_unit->mm.
        scale_to_mm = 1000.0 * (UNIT_TO_MM[effective_unit] / UNIT_TO_MM[header_unit])
        return effective_unit, float(scale_to_mm)

    # Polygonal formats (.stl, .obj, .ply, .glb, .gltf): auto defaults to canonical mm (1.0)
    effective_unit = "mm" if source_unit == "auto" else source_unit
    return effective_unit, float(UNIT_TO_MM[effective_unit])


def import_cad_bytes(
    raw_bytes: bytes,
    *,
    filename: str,
    machine_dir: Path,
    link_id: Optional[str] = None,
    existing_link_ids: Iterable[str] = (),
    replace_existing: bool = False,
    source_unit: SourceUnit = "auto",
    color_hex: str = "#94a3b8",
    max_faces: int = DEFAULT_MAX_FACES,
    world_up: WorldUp = "+Z",
    save_raw: bool = True,
) -> CadImportResult:
    """Import CAD bytes into `machine_dir/meshes/<link_id>.stl` with unit normalization.

    Saves untouched source file under `machine_dir/cad_raw/<safe_filename>` when `save_raw=True`,
    normalizes scale to millimeters (`mm`), welds/cleans/decimates triangles, writes canonical
    binary STL, validates `build_link_solid`, and returns exact `CadBounds`.
    """
    if not raw_bytes:
        raise ValueError("Uploaded CAD file is empty")
    if max_faces < 100:
        raise ValueError(f"max_faces must be >= 100, got {max_faces}")

    safe_filename = sanitize_safe_filename(filename)
    ext = Path(safe_filename).suffix.lower()

    if link_id is not None and link_id.strip():
        resolved_link_id = validate_safe_id(link_id.strip(), label="link_id")
        if not replace_existing:
            resolved_link_id = deduplicate_id(resolved_link_id, existing_link_ids)
    else:
        stem_id = sanitize_safe_id(Path(safe_filename).stem, fallback="cad_part")
        resolved_link_id = (
            stem_id if replace_existing else deduplicate_id(stem_id, existing_link_ids)
        )

    detected_unit, applied_scale_to_mm = _resolve_scale_and_detected_unit(
        raw_bytes, ext, source_unit
    )

    tm = _load_raw_mesh_from_bytes(raw_bytes, ext)
    if applied_scale_to_mm != 1.0:
        tm = tm.copy()
        tm.apply_scale(applied_scale_to_mm)

    tm = _clean_trimesh(tm)
    if len(tm.faces) > max_faces:
        tm = _decimate_trimesh_to_max_faces(tm, max_faces=max_faces)

    # Persist raw CAD untouched + canonical binary STL
    if save_raw:
        cad_raw_dir = Path(machine_dir) / "cad_raw"
        cad_raw_dir.mkdir(parents=True, exist_ok=True)
        (cad_raw_dir / safe_filename).write_bytes(raw_bytes)

    meshes_dir = Path(machine_dir) / "meshes"
    meshes_dir.mkdir(parents=True, exist_ok=True)
    mesh_rel_uri = f"meshes/{resolved_link_id}.stl"
    stl_path = Path(machine_dir) / mesh_rel_uri
    stl_bytes = tm.export(file_type="stl")
    stl_path.write_bytes(bytes(stl_bytes) if not isinstance(stl_bytes, bytes) else stl_bytes)

    # Validate unmodified core solid builder on the exported STL
    solid = build_link_solid(
        MeshGeometrySpec(type="mesh", uri=mesh_rel_uri, scale=1.0, color_hex=color_hex),
        base_dir=machine_dir,
    )
    bounds = compute_cad_bounds(tm, world_up=world_up)
    watertight_warning: Optional[str] = None
    if not bounds.is_watertight:
        watertight_warning = (
            f"CAD mesh '{safe_filename}' is non-watertight; local hole-stitch / thin-shell "
            "applied while preserving visual mesh."
        )

    return CadImportResult(
        link_id=resolved_link_id,
        safe_filename=safe_filename,
        mesh_rel_uri=mesh_rel_uri,
        detected_unit=detected_unit,
        applied_scale_to_mm=applied_scale_to_mm,
        bounds=bounds,
        solid=solid,
        watertight_warning=watertight_warning,
    )
