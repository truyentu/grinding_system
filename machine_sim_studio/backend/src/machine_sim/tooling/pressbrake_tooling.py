"""Pressbrake 2D/DXF & 3D STL/GLB Tooling Catalog + Segmented Tooling Composer (M4-U3 §3.5).

Implements:
- `parse_dxf_2d_profile`: ASCII DXF `$INSUNITS` + `LWPOLYLINE`/`LINE`/`ARC` profile importer
  compatible with `.NET DxfProfileImporter.cs` (normalizing punch tip to `Y=0` and die shoulder
  plane to `Y=0`).
- `PressbrakeToolCatalog`: punch/die catalog supporting `parametric`, `profile_2d` (DXF),
  and `mesh_3d` (STL/GLB under `tools_meshes/`).
- `PressbrakeToolingSetup` + `build_segmented_tooling_solid`: composes multi-station,
  segmented, horn-equipped, and 180-deg Z-flipped punch/die assemblies into a single watertight
  `LinkSolid` via `manifold3d.Manifold.compose()` for `E14_upper_punch` / `E16_lower_vdie`.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, List, Literal, Mapping, Optional, Sequence, Tuple, Union

import manifold3d as m3d
import numpy as np
import trimesh
from pydantic import BaseModel, ConfigDict, Field

from machine_sim.core.geometry_builder import (
    LinkSolid,
    manifold_to_trimesh,
    sample_surface_points,
)

ToolGeometryMode = Literal["parametric", "profile_2d", "mesh_3d"]

_DXF_UNIT_TO_MM: Dict[int, float] = {
    0: 1.0,
    1: 25.4,     # inches
    2: 304.8,    # feet
    4: 1.0,      # mm
    5: 10.0,     # cm
    6: 1000.0,   # m
}


@dataclass(frozen=True)
class ParsedDxfProfile:
    profile_xy: List[Tuple[float, float]]
    width_mm: float
    height_mm: float
    units_code: int
    scale_to_mm: float


def _ensure_ccw_2d(pts: Sequence[Tuple[float, float]]) -> List[Tuple[float, float]]:
    cleaned: List[Tuple[float, float]] = []
    for x, y in pts:
        fx, fy = float(x), float(y)
        if not cleaned or math.hypot(fx - cleaned[-1][0], fy - cleaned[-1][1]) > 1e-6:
            cleaned.append((fx, fy))
    if len(cleaned) >= 2 and math.hypot(cleaned[0][0] - cleaned[-1][0], cleaned[0][1] - cleaned[-1][1]) <= 1e-6:
        cleaned.pop()
    if len(cleaned) < 3:
        raise ValueError(f"2D profile requires at least 3 distinct vertices, got {len(cleaned)}")
    area2 = 0.0
    n = len(cleaned)
    for i in range(n):
        x0, y0 = cleaned[i]
        x1, y1 = cleaned[(i + 1) % n]
        area2 += x0 * y1 - x1 * y0
    if abs(area2) < 1e-8:
        raise ValueError("2D profile has zero area")
    if area2 < 0.0:
        cleaned.reverse()
    return cleaned


def _sample_bulge_arc(
    p0: Tuple[float, float],
    p1: Tuple[float, float],
    bulge: float,
    arc_segments: int = 8,
) -> List[Tuple[float, float]]:
    if abs(bulge) < 1e-6:
        return []
    dx = p1[0] - p0[0]
    dy = p1[1] - p0[1]
    chord = math.hypot(dx, dy)
    if chord < 1e-7:
        return []
    theta = 4.0 * math.atan(bulge)
    radius = chord / (2.0 * abs(math.sin(0.5 * theta)))
    mx, my = 0.5 * (p0[0] + p1[0]), 0.5 * (p0[1] + p1[1])
    nx, ny = -dy / chord, dx / chord
    h = radius * math.cos(0.5 * theta) * (1.0 if bulge > 0.0 else -1.0)
    cx, cy = mx + h * nx, my + h * ny
    a0 = math.atan2(p0[1] - cy, p0[0] - cx)
    steps = max(2, int(arc_segments))
    pts: List[Tuple[float, float]] = []
    for i in range(1, steps):
        ang = a0 + theta * (i / steps)
        pts.append((cx + radius * math.cos(ang), cy + radius * math.sin(ang)))
    return pts


def parse_dxf_2d_profile(
    dxf_text: str,
    *,
    role: Literal["punch", "die"] = "punch",
    arc_segments: int = 12,
) -> ParsedDxfProfile:
    """Parse ASCII DXF `$INSUNITS`, `LWPOLYLINE`, `LINE`, and `ARC` into normalized mm 2D profile."""
    raw_lines = [line.strip() for line in dxf_text.splitlines()]
    pairs: List[Tuple[int, str]] = []
    i = 0
    while i + 1 < len(raw_lines):
        try:
            code = int(raw_lines[i])
        except ValueError:
            i += 1
            continue
        pairs.append((code, raw_lines[i + 1]))
        i += 2

    units_code = 4
    section = ""
    idx = 0
    n_pairs = len(pairs)
    polylines: List[List[Tuple[float, float]]] = []
    segments: List[Tuple[Tuple[float, float], Tuple[float, float]]] = []

    while idx < n_pairs:
        code, val = pairs[idx]
        if code == 0 and val == "SECTION":
            if idx + 1 < n_pairs and pairs[idx + 1][0] == 2:
                section = pairs[idx + 1][1].upper()
                idx += 2
                continue
        if code == 0 and val == "ENDSEC":
            section = ""
            idx += 1
            continue

        if section == "HEADER" and code == 9 and val.upper() == "$INSUNITS":
            if idx + 1 < n_pairs and pairs[idx + 1][0] == 70:
                try:
                    units_code = int(pairs[idx + 1][1])
                except ValueError:
                    units_code = 4
                idx += 2
                continue

        if section == "ENTITIES" and code == 0 and val == "LWPOLYLINE":
            idx += 1
            verts: List[Tuple[float, float, float]] = []
            cur_x: Optional[float] = None
            cur_y: Optional[float] = None
            cur_b: float = 0.0
            while idx < n_pairs and pairs[idx][0] != 0:
                c, v = pairs[idx]
                if c == 10:
                    if cur_x is not None and cur_y is not None:
                        verts.append((cur_x, cur_y, cur_b))
                    cur_x = float(v)
                    cur_y = None
                    cur_b = 0.0
                elif c == 20:
                    cur_y = float(v)
                elif c == 42:
                    cur_b = float(v)
                idx += 1
            if cur_x is not None and cur_y is not None:
                verts.append((cur_x, cur_y, cur_b))
            if len(verts) >= 3:
                poly_pts: List[Tuple[float, float]] = []
                for vi, (vx, vy, vb) in enumerate(verts):
                    poly_pts.append((vx, vy))
                    if abs(vb) > 1e-6:
                        nx_v, ny_v, _ = verts[(vi + 1) % len(verts)]
                        poly_pts.extend(_sample_bulge_arc((vx, vy), (nx_v, ny_v), vb, arc_segments))
                polylines.append(poly_pts)
            continue

        if section == "ENTITIES" and code == 0 and val == "LINE":
            idx += 1
            x1 = y1 = x2 = y2 = 0.0
            while idx < n_pairs and pairs[idx][0] != 0:
                c, v = pairs[idx]
                if c == 10:
                    x1 = float(v)
                elif c == 20:
                    y1 = float(v)
                elif c == 11:
                    x2 = float(v)
                elif c == 21:
                    y2 = float(v)
                idx += 1
            segments.append(((x1, y1), (x2, y2)))
            continue

        if section == "ENTITIES" and code == 0 and val == "ARC":
            idx += 1
            cx = cy = r = a_start = a_end = 0.0
            while idx < n_pairs and pairs[idx][0] != 0:
                c, v = pairs[idx]
                if c == 10:
                    cx = float(v)
                elif c == 20:
                    cy = float(v)
                elif c == 40:
                    r = float(v)
                elif c == 50:
                    a_start = float(v)
                elif c == 51:
                    a_end = float(v)
                idx += 1
            sweep = (a_end - a_start) % 360.0
            if sweep <= 1e-6:
                sweep = 360.0
            steps = max(4, int(arc_segments))
            prev_pt: Optional[Tuple[float, float]] = None
            for k in range(steps + 1):
                ang = math.radians(a_start + sweep * (k / steps))
                pt = (cx + r * math.cos(ang), cy + r * math.sin(ang))
                if prev_pt is not None:
                    segments.append((prev_pt, pt))
                prev_pt = pt
            continue

        idx += 1

    scale_mm = _DXF_UNIT_TO_MM.get(units_code, 1.0)

    raw_poly: Optional[List[Tuple[float, float]]] = None
    if polylines:
        raw_poly = max(polylines, key=len)
    elif segments:
        # Chain contiguous LINE/ARC segments into closed loop
        remaining = list(segments)
        chain: List[Tuple[float, float]] = [remaining[0][0], remaining[0][1]]
        remaining.pop(0)
        while remaining:
            tail = chain[-1]
            best_i = -1
            best_d = 1e9
            flip = False
            for si, (a, b) in enumerate(remaining):
                da = math.hypot(a[0] - tail[0], a[1] - tail[1])
                db = math.hypot(b[0] - tail[0], b[1] - tail[1])
                if da < best_d:
                    best_d, best_i, flip = da, si, False
                if db < best_d:
                    best_d, best_i, flip = db, si, True
            if best_i < 0:
                break
            a, b = remaining.pop(best_i)
            chain.append(a if flip else b)
        raw_poly = chain

    if not raw_poly or len(raw_poly) < 3:
        raise ValueError("DXF does not contain a valid closed 2D tool profile")

    scaled = [(x * scale_mm, y * scale_mm) for x, y in raw_poly]
    xs = [p[0] for p in scaled]
    ys = [p[1] for p in scaled]
    min_x, max_x = min(xs), max(xs)
    min_y, max_y = min(ys), max(ys)
    cx = 0.5 * (min_x + max_x)
    y_shift = min_y if role == "punch" else max_y

    normalized = _ensure_ccw_2d([(x - cx, y - y_shift) for x, y in scaled])
    return ParsedDxfProfile(
        profile_xy=normalized,
        width_mm=round(max_x - min_x, 4),
        height_mm=round(max_y - min_y, 4),
        units_code=units_code,
        scale_to_mm=scale_mm,
    )


# ---------------------------------------------------------------------------
# Pressbrake Tooling Catalog & Segmented Tooling Setup DTOs
# ---------------------------------------------------------------------------


class PunchToolDef(BaseModel):
    model_config = ConfigDict(extra="allow")

    tool_id: str = Field(min_length=1)
    name: str = Field(min_length=1)
    geometry_mode: ToolGeometryMode = "parametric"
    height_mm: float = Field(gt=0.0)
    radius_mm: float = Field(ge=0.0, default=1.0)
    angle_deg: float = Field(gt=0.0, le=180.0, default=86.0)
    max_load_ton_per_meter: Optional[float] = Field(default=None, gt=0.0)
    profile_xy: Optional[List[Tuple[float, float]]] = None
    mesh_uri: Optional[str] = None
    color_hex: str = "#8E9CA8"


class DieToolDef(BaseModel):
    model_config = ConfigDict(extra="allow")

    tool_id: str = Field(min_length=1)
    name: str = Field(min_length=1)
    geometry_mode: ToolGeometryMode = "parametric"
    v_opening_mm: float = Field(gt=0.0)
    height_mm: float = Field(gt=0.0)
    radius_mm: float = Field(ge=0.0, default=2.5)
    angle_deg: float = Field(gt=0.0, le=180.0, default=86.0)
    max_load_ton_per_meter: Optional[float] = Field(default=None, gt=0.0)
    profile_xy: Optional[List[Tuple[float, float]]] = None
    mesh_uri: Optional[str] = None
    color_hex: str = "#7D8B99"


class ToolSegmentSpec(BaseModel):
    model_config = ConfigDict(extra="ignore")

    offset_mm: float = 0.0
    length_mm: float = Field(gt=0.0)
    horn_left_mm: float = Field(ge=0.0, default=0.0)
    horn_right_mm: float = Field(ge=0.0, default=0.0)


class ToolStationSpec(BaseModel):
    model_config = ConfigDict(extra="ignore")

    station_id: str = Field(min_length=1)
    tool_id: str = Field(min_length=1)
    z_start_mm: float
    flipped_180_z: bool = False
    segments: List[ToolSegmentSpec] = Field(min_length=1)


class PressbrakeToolingSetup(BaseModel):
    model_config = ConfigDict(extra="ignore")

    machine_id: str = Field(min_length=1)
    bed_length_mm: float = Field(gt=0.0, default=2500.0)
    upper_stations: List[ToolStationSpec] = Field(default_factory=list)
    lower_stations: List[ToolStationSpec] = Field(default_factory=list)


class PressbrakeToolCatalog:
    """In-memory / JSON-serializable catalog of pressbrake punches & V-dies."""

    def __init__(self, *, load_defaults: bool = True) -> None:
        self.punches: Dict[str, PunchToolDef] = {}
        self.dies: Dict[str, DieToolDef] = {}
        if load_defaults:
            self.upsert_punch(
                PunchToolDef(
                    tool_id="BIU-013",
                    name="Wila BIU-013 Standard 86deg R1.0",
                    geometry_mode="parametric",
                    height_mm=120.0,
                    radius_mm=1.0,
                    angle_deg=86.0,
                    max_load_ton_per_meter=100.0,
                )
            )
            self.upsert_die(
                DieToolDef(
                    tool_id="OZU-013",
                    name="Wila OZU-013 V24 86deg R2.5",
                    geometry_mode="parametric",
                    v_opening_mm=24.0,
                    height_mm=60.0,
                    radius_mm=2.5,
                    angle_deg=86.0,
                    max_load_ton_per_meter=100.0,
                )
            )

    def upsert_punch(self, tool: PunchToolDef) -> PunchToolDef:
        self.punches[tool.tool_id] = tool
        return tool

    def upsert_die(self, tool: DieToolDef) -> DieToolDef:
        self.dies[tool.tool_id] = tool
        return tool

    def get_punch(self, tool_id: str) -> PunchToolDef:
        if tool_id not in self.punches:
            raise KeyError(f"Unknown punch tool_id '{tool_id}'")
        return self.punches[tool_id]

    def get_die(self, tool_id: str) -> DieToolDef:
        if tool_id not in self.dies:
            raise KeyError(f"Unknown die tool_id '{tool_id}'")
        return self.dies[tool_id]

    def to_dict(self) -> Dict[str, Any]:
        return {
            "punches": [p.model_dump() for p in self.punches.values()],
            "dies": [d.model_dump() for d in self.dies.values()],
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> "PressbrakeToolCatalog":
        cat = cls(load_defaults=False)
        for p in data.get("punches", ()):
            cat.upsert_punch(PunchToolDef.model_validate(p))
        for d in data.get("dies", ()):
            cat.upsert_die(DieToolDef.model_validate(d))
        return cat


# ---------------------------------------------------------------------------
# Segmented Tooling Manifold Composer (`manifold3d.Manifold.compose()`)
# ---------------------------------------------------------------------------


def _default_punch_profile(tool: PunchToolDef) -> List[Tuple[float, float]]:
    h = float(tool.height_mm)
    half_ang = math.radians(max(10.0, min(80.0, 0.5 * float(tool.angle_deg))))
    shoulder_y = min(h * 0.35, 28.0)
    shoulder_x = max(8.0, min(30.0, shoulder_y * math.tan(half_ang)))
    shank_x = min(shoulder_x, 13.0)
    r = max(0.2, min(4.0, float(tool.radius_mm)))
    return _ensure_ccw_2d(
        [
            (0.0, 0.0),
            (0.4 * r, 0.08 * r),
            (0.75 * r, 0.32 * r),
            (shoulder_x, shoulder_y),
            (shoulder_x, h * 0.62),
            (shank_x, h * 0.74),
            (shank_x, h),
            (-shank_x, h),
            (-shank_x, h * 0.74),
            (-shoulder_x, h * 0.62),
            (-shoulder_x, shoulder_y),
            (-0.75 * r, 0.32 * r),
            (-0.4 * r, 0.08 * r),
        ]
    )


def _default_die_profile(tool: DieToolDef) -> List[Tuple[float, float]]:
    h = float(tool.height_mm)
    hv = 0.5 * float(tool.v_opening_mm)
    hw = max(hv + 14.0, 30.0)
    half_ang = math.radians(max(10.0, min(80.0, 0.5 * float(tool.angle_deg))))
    v_depth = min(h * 0.75, hv / math.tan(half_ang))
    return _ensure_ccw_2d(
        [
            (-hw, -h),
            (hw, -h),
            (hw, 0.0),
            (hv, 0.0),
            (0.0, -v_depth),
            (-hv, 0.0),
            (-hw, 0.0),
        ]
    )


def _load_mesh_3d_manifold(
    mesh_uri: str,
    target_length_mm: float,
    base_dir: Optional[Path],
) -> m3d.Manifold:
    norm = mesh_uri.replace("\\", "/")
    if norm.startswith(("/", "~")) or ":" in norm or ".." in norm.split("/"):
        raise ValueError(f"Unsafe tool mesh_uri rejected: '{mesh_uri}'")
    p = (Path(base_dir) / norm) if base_dir is not None else Path(norm)
    if not p.is_file():
        raise FileNotFoundError(f"3D tool mesh not found: {p}")
    loaded = trimesh.load(str(p), force="mesh")
    tm = loaded.dump(concatenate=True) if isinstance(loaded, trimesh.Scene) else loaded
    if not isinstance(tm, trimesh.Trimesh) or len(tm.faces) == 0:
        raise ValueError(f"Invalid 3D tool mesh '{p}'")
    tm_copy = tm.copy()
    z_min, z_max = float(tm_copy.bounds[0][2]), float(tm_copy.bounds[1][2])
    z_span = z_max - z_min
    z_mid = 0.5 * (z_min + z_max)
    tm_copy.apply_translation([0.0, 0.0, -z_mid])
    if z_span > 1e-3 and abs(z_span - target_length_mm) > 1e-3:
        scale_z = float(target_length_mm) / z_span
        verts = np.asarray(tm_copy.vertices, dtype=np.float64)
        verts[:, 2] *= scale_z
        tm_copy.vertices = verts
    mesh = m3d.Mesh(
        vert_properties=np.asarray(tm_copy.vertices, dtype=np.float32),
        tri_verts=np.asarray(tm_copy.faces, dtype=np.uint32),
    )
    mf = m3d.Manifold(mesh)
    if mf.is_empty():
        raise ValueError(f"3D tool mesh '{p}' is not a valid watertight manifold")
    return mf


def _build_single_segment_manifold(
    tool: Union[PunchToolDef, DieToolDef],
    seg: ToolSegmentSpec,
    *,
    is_punch: bool,
    base_dir: Optional[Path],
) -> m3d.Manifold:
    length_z = float(seg.length_mm)
    if tool.geometry_mode == "mesh_3d" and tool.mesh_uri:
        mf = _load_mesh_3d_manifold(tool.mesh_uri, length_z, base_dir)
    else:
        if tool.geometry_mode == "profile_2d" and tool.profile_xy:
            profile = _ensure_ccw_2d(tool.profile_xy)
        elif isinstance(tool, PunchToolDef):
            profile = _default_punch_profile(tool)
        else:
            profile = _default_die_profile(tool)
        cs = m3d.CrossSection([profile])
        mf = m3d.Manifold.extrude(cs, height=length_z).translate([0.0, 0.0, -0.5 * length_z])

    # Optional horn ears for segmented box-bending punches
    if is_punch and (seg.horn_left_mm > 0.0 or seg.horn_right_mm > 0.0):
        bb = mf.bounding_box()
        x_w = max(8.0, min(24.0, float(bb[3] - bb[0]) * 0.5))
        y_top = float(bb[4])
        y_horn_h = max(12.0, min(40.0, float(bb[4] - bb[1]) * 0.35))
        if seg.horn_left_mm > 0.0:
            hl = float(seg.horn_left_mm)
            ear_l = m3d.Manifold.cube([x_w, y_horn_h, hl + 1.0], center=True).translate(
                [0.0, y_top - 0.5 * y_horn_h, -0.5 * length_z - 0.5 * hl + 0.5]
            )
            mf = mf + ear_l
        if seg.horn_right_mm > 0.0:
            hr = float(seg.horn_right_mm)
            ear_r = m3d.Manifold.cube([x_w, y_horn_h, hr + 1.0], center=True).translate(
                [0.0, y_top - 0.5 * y_horn_h, 0.5 * length_z + 0.5 * hr - 0.5]
            )
            mf = mf + ear_r
    return mf


def build_segmented_tooling_solid(
    stations: Sequence[ToolStationSpec],
    catalog: PressbrakeToolCatalog,
    *,
    is_punch: bool,
    z_center_mm: float = 1250.0,
    base_dir: Optional[Path] = None,
) -> LinkSolid:
    """Compose multi-station segmented tooling into one watertight `LinkSolid` via `Manifold.compose()`."""
    if not stations:
        raise ValueError("Tooling stations list cannot be empty")

    segment_manifolds: List[m3d.Manifold] = []
    color_hex = "#8E9CA8" if is_punch else "#7D8B99"

    for st in stations:
        tool: Union[PunchToolDef, DieToolDef] = (
            catalog.get_punch(st.tool_id) if is_punch else catalog.get_die(st.tool_id)
        )
        color_hex = tool.color_hex
        for seg in st.segments:
            seg_mf = _build_single_segment_manifold(
                tool, seg, is_punch=is_punch, base_dir=base_dir
            )
            if st.flipped_180_z:
                # 180-deg rotation around +Y reverses front/rear gooseneck orientation cleanly
                seg_mf = seg_mf.rotate([0.0, 180.0, 0.0])
            z_local = (float(st.z_start_mm) + float(seg.offset_mm) + 0.5 * float(seg.length_mm)) - float(z_center_mm)
            seg_mf = seg_mf.translate([0.0, 0.0, z_local])
            segment_manifolds.append(seg_mf)

    composed = m3d.Manifold.compose(segment_manifolds)
    if composed.is_empty():
        composed = m3d.Manifold.batch_boolean(segment_manifolds, m3d.OpType.Add)

    tm = manifold_to_trimesh(composed, color_hex=color_hex)
    pts = sample_surface_points(tm, n_samples=192)
    return LinkSolid(
        manifold=composed,
        trimesh=tm,
        surface_points=pts,
        color_hex=color_hex,
    )
