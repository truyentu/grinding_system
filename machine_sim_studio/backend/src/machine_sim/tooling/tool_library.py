"""Decoupled ToolSet (`ToolDefinition`) & Machine `Tooling` pocket assignment (M8)."""

from __future__ import annotations

import math
import threading
from typing import Dict, List, Literal, Optional, Tuple

from pydantic import BaseModel, ConfigDict, Field, model_validator

from machine_sim.core.geometry_builder import LinkSolid, build_link_solid
from machine_sim.core.manifest_schema import (
    MachineManifest,
    RevolvedProfileGeometrySpec,
)

ToolKind = Literal[
    "grinding_wheel_1a1",
    "cup_wheel_12v9",
    "flaring_cup_11v9",
    "flat_endmill",
    "ball_endmill",
    "pointed_chamfer",
    "disk_cutter",
    "drill",
]


class ToolDefinition(BaseModel):
    """Parametric definition of a grinding wheel or milling/drilling cutter."""

    model_config = ConfigDict(extra="allow")

    tool_id: str = Field(min_length=1)
    name: str = Field(min_length=1)
    kind: ToolKind
    diameter_mm: float = Field(gt=0.0)
    length_mm: float = Field(gt=0.0)
    flute_or_rim_length_mm: float = Field(gt=0.0)
    shank_diameter_mm: float = Field(gt=0.0)
    bore_or_hub_diameter_mm: float = Field(default=0.0, ge=0.0)
    tip_angle_deg: float = Field(default=180.0, gt=0.0, le=180.0)
    color_hex: str = "#38bdf8"
    sections: int = Field(default=64, ge=16, le=256)

    @model_validator(mode="after")
    def _validate_tool_proportions(self) -> ToolDefinition:
        if self.bore_or_hub_diameter_mm >= self.diameter_mm:
            raise ValueError(
                f"bore_or_hub_diameter_mm ({self.bore_or_hub_diameter_mm}) "
                f"must be < diameter_mm ({self.diameter_mm})"
            )
        return self


class MachineToolingConfig(BaseModel):
    """Per-machine tool pocket magazine and mounted active pocket assignment."""

    machine_id: str = Field(min_length=1)
    target_tool_link_id: Optional[str] = None
    pockets: Dict[str, str] = Field(default_factory=dict)
    active_pocket: Optional[str] = None


DEFAULT_TOOLS: Tuple[ToolDefinition, ...] = (
    ToolDefinition(
        tool_id="wheel_1a1_d150_w16",
        name="1A1 Straight Wheel D150xW16",
        kind="grinding_wheel_1a1",
        diameter_mm=150.0,
        length_mm=16.0,
        flute_or_rim_length_mm=16.0,
        shank_diameter_mm=32.0,
        bore_or_hub_diameter_mm=32.0,
        color_hex="#06b6d4",
        sections=96,
    ),
    ToolDefinition(
        tool_id="wheel_12v9_d125_rim10",
        name="12V9 Dish/Cup Wheel D125 Rim10",
        kind="cup_wheel_12v9",
        diameter_mm=125.0,
        length_mm=20.0,
        flute_or_rim_length_mm=10.0,
        shank_diameter_mm=32.0,
        bore_or_hub_diameter_mm=32.0,
        color_hex="#0ea5e9",
        sections=96,
    ),
    ToolDefinition(
        tool_id="wheel_11v9_d100_rim8",
        name="11V9 Flaring Cup Wheel D100 Rim8",
        kind="flaring_cup_11v9",
        diameter_mm=100.0,
        length_mm=32.0,
        flute_or_rim_length_mm=8.0,
        shank_diameter_mm=20.0,
        bore_or_hub_diameter_mm=20.0,
        color_hex="#38bdf8",
        sections=96,
    ),
    ToolDefinition(
        tool_id="endmill_flat_d10_l75",
        name="Flat Endmill D10 L75",
        kind="flat_endmill",
        diameter_mm=10.0,
        length_mm=75.0,
        flute_or_rim_length_mm=30.0,
        shank_diameter_mm=10.0,
        bore_or_hub_diameter_mm=0.0,
        color_hex="#eab308",
    ),
    ToolDefinition(
        tool_id="endmill_ball_d8_l65",
        name="Ball Endmill D8 L65",
        kind="ball_endmill",
        diameter_mm=8.0,
        length_mm=65.0,
        flute_or_rim_length_mm=24.0,
        shank_diameter_mm=10.0,
        bore_or_hub_diameter_mm=0.0,
        color_hex="#f59e0b",
    ),
    ToolDefinition(
        tool_id="chamfer_90deg_d12",
        name="Pointed Chamfer Mill 90° D12",
        kind="pointed_chamfer",
        diameter_mm=12.0,
        length_mm=60.0,
        flute_or_rim_length_mm=14.0,
        shank_diameter_mm=12.0,
        bore_or_hub_diameter_mm=0.0,
        tip_angle_deg=90.0,
        color_hex="#a855f7",
    ),
    ToolDefinition(
        tool_id="disk_cutter_d80_w4",
        name="Slitting Disk Cutter D80xW4",
        kind="disk_cutter",
        diameter_mm=80.0,
        length_mm=4.0,
        flute_or_rim_length_mm=4.0,
        shank_diameter_mm=22.0,
        bore_or_hub_diameter_mm=22.0,
        color_hex="#f97316",
        sections=72,
    ),
    ToolDefinition(
        tool_id="drill_118deg_d6",
        name="Twist Drill 118° D6 L80",
        kind="drill",
        diameter_mm=6.0,
        length_mm=80.0,
        flute_or_rim_length_mm=45.0,
        shank_diameter_mm=6.0,
        bore_or_hub_diameter_mm=0.0,
        tip_angle_deg=118.0,
        color_hex="#10b981",
    ),
)


def _stepped_shank_points(
    r_cut: float,
    r_shank: float,
    z_flute: float,
    total_len: float,
) -> List[Tuple[float, float]]:
    if abs(r_cut - r_shank) <= 1e-4 or z_flute >= total_len - 0.5:
        return [(r_cut, total_len), (0.0, total_len)]
    z_neck = min(total_len - 0.25, z_flute + min(2.0, 0.35 * (total_len - z_flute)))
    return [
        (r_cut, z_flute),
        (r_shank, z_neck),
        (r_shank, total_len),
        (0.0, total_len),
    ]


def tool_to_geometry_spec(tool: ToolDefinition) -> RevolvedProfileGeometrySpec:
    """Build exact v1.1 `RevolvedProfileGeometrySpec` for a parametric `ToolDefinition`."""
    r = 0.5 * float(tool.diameter_mm)
    length = float(tool.length_mm)
    flute_rim = min(length, float(tool.flute_or_rim_length_mm))
    r_shank = max(0.25, 0.5 * float(tool.shank_diameter_mm))
    r_bore = max(0.0, min(0.5 * float(tool.bore_or_hub_diameter_mm), r - 0.5))

    profile_rz: List[Tuple[float, float]]
    abrasive_segments: List[Tuple[int, int]] = []

    if tool.kind == "grinding_wheel_1a1":
        profile_rz = [(r_bore, 0.0), (r, 0.0), (r, length), (r_bore, length)]
        abrasive_segments = [(1, 2)]

    elif tool.kind == "disk_cutter":
        profile_rz = [(r_bore, 0.0), (r, 0.0), (r, length), (r_bore, length)]
        abrasive_segments = [(1, 2)]

    elif tool.kind == "cup_wheel_12v9":
        extra = tool.model_extra or {}
        if extra.get("wheel_angle_deg") is not None and float(extra["wheel_angle_deg"]) > 1.0:
            dish_deg = min(75.0, max(5.0, float(extra["wheel_angle_deg"])))
            dish_rad = math.radians(dish_deg)
            r_back_od = max(r_bore + 3.0, min(r - 2.0, r - length * math.tan(dish_rad)))
            rim_w = max(1.5, min(float(extra.get("rim_width_mm", flute_rim)), (r - r_bore) * 0.6))
            r_rim_inner = max(r_bore + 2.0, r - rim_w)
            z_web = max(1.5, min(length * 0.32, length - 2.0))
            r_outer_web = r_back_od + (r - r_back_od) * (z_web / max(length, 1e-6))
            r_inner_base = max(r_bore + 1.5, min(r_rim_inner, r_outer_web - max(2.0, 0.6 * rim_w)))
            profile_rz = [
                (r_bore, 0.0),
                (r_back_od, 0.0),
                (r, length),
                (r_rim_inner, length),
                (r_inner_base, z_web),
                (r_bore, z_web),
            ]
            abrasive_segments = [(1, 2), (2, 3)]
        else:
            r_hub_od = max(r_bore + 2.0, min(r * 0.58, r - 4.0))
            z_web = max(1.5, min(length * 0.3, length - 3.0))
            r_rim_inner = max(r_hub_od + 1.0, r - max(2.0, min(flute_rim, r * 0.35)))
            r_bevel = max(r_rim_inner + 0.5, r - min(flute_rim * 0.35, 5.0))
            profile_rz = [
                (r_bore, 0.0),
                (r_hub_od, 0.0),
                (r, length * 0.35),
                (r, length * 0.78),
                (r_bevel, length),
                (r_rim_inner, length),
                (r_rim_inner, z_web),
                (r_bore, z_web),
            ]
            abrasive_segments = [(2, 3), (3, 4), (4, 5)]

    elif tool.kind == "flaring_cup_11v9":
        extra = tool.model_extra or {}
        if extra.get("cup_height_mm") is not None or extra.get("wheel_angle_deg") is not None:
            raw_ang = float(extra.get("wheel_angle_deg", 70.0))
            flare_deg = max(0.0, min(42.0, (90.0 - raw_ang) if raw_ang > 45.0 else raw_ang))
            flare_rad = math.radians(flare_deg)
            wall_t = max(
                2.0,
                min(
                    float(extra.get("cup_wall_thickness_mm") or extra.get("rim_width_mm") or flute_rim),
                    (r - r_bore) * 0.55,
                ),
            )
            r_back_od = max(r_bore + 3.0, min(r - 1.5, r - length * math.tan(flare_rad)))
            r_rim_inner = max(r_bore + 2.0, r - wall_t)
            z_web = max(2.0, min(length * 0.22, length - 3.0))
            r_outer_web = r_back_od + (r - r_back_od) * (z_web / max(length, 1e-6))
            r_inner_base = max(r_bore + 1.5, min(r_rim_inner, r_outer_web - max(2.0, 0.75 * wall_t)))
            profile_rz = [
                (r_bore, 0.0),
                (r_back_od, 0.0),
                (r, length),
                (r_rim_inner, length),
                (r_inner_base, z_web),
                (r_bore, z_web),
            ]
            abrasive_segments = [(1, 2), (2, 3)]
        else:
            r_back_od = max(r_bore + 2.0, min(r * 0.68, r - 3.0))
            z_web = max(2.0, min(length * 0.25, length - 4.0))
            r_rim_inner = max(r_bore + 2.0, r - max(2.0, min(flute_rim, r * 0.35)))
            r_inner_base = r_bore + 0.3 * (r_rim_inner - r_bore)
            profile_rz = [
                (r_bore, 0.0),
                (r_back_od, 0.0),
                (r, length),
                (r_rim_inner, length),
                (r_inner_base, z_web),
                (r_bore, z_web),
            ]
            abrasive_segments = [(1, 2), (2, 3)]

    elif tool.kind == "flat_endmill":
        z_flute = min(length * 0.92, max(1.0, flute_rim))
        profile_rz = [(0.0, 0.0), (r, 0.0)] + _stepped_shank_points(r, r_shank, z_flute, length)
        abrasive_segments = [(0, 1), (1, 2)]

    elif tool.kind == "ball_endmill":
        r_ball = min(r, length * 0.45)
        z_flute = min(length * 0.92, max(r_ball + 1.0, flute_rim))
        n_arc = 8
        arc_pts = [
            (
                r * math.sin(0.5 * math.pi * i / n_arc),
                r_ball * (1.0 - math.cos(0.5 * math.pi * i / n_arc)),
            )
            for i in range(n_arc + 1)
        ]
        profile_rz = arc_pts + _stepped_shank_points(r, r_shank, z_flute, length)
        abrasive_segments = [(i, i + 1) for i in range(n_arc + 1)]

    elif tool.kind in ("pointed_chamfer", "drill"):
        clamped_angle = max(15.0, min(175.0, float(tool.tip_angle_deg)))
        half_rad = math.radians(0.5 * clamped_angle)
        z_flute = min(length * 0.92, max(2.0, flute_rim))
        z_tip = min(z_flute * 0.85, r / math.tan(half_rad))
        profile_rz = [(0.0, 0.0), (r, z_tip)] + _stepped_shank_points(r, r_shank, z_flute, length)
        abrasive_segments = [(0, 1), (1, 2)]

    else:
        raise ValueError(f"Unsupported tool kind: '{tool.kind}'")

    return RevolvedProfileGeometrySpec(
        type="revolved_profile",
        profile_rz=profile_rz,
        abrasive_segments=abrasive_segments,
        sections=int(tool.sections),
        color_hex=tool.color_hex,
    )


def build_tool_link_solid(
    tool: ToolDefinition,
    *,
    base_dir: Optional[Path] = None,
) -> LinkSolid:
    """Construct a watertight `LinkSolid` (`manifold3d` + `trimesh`) from `ToolDefinition`."""
    spec = tool_to_geometry_spec(tool)
    return build_link_solid(spec, base_dir=base_dir)


class ToolLibraryStore:
    """Thread-safe decoupled catalog of `ToolDefinition` items (`ToolSet`)."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._tools: Dict[str, ToolDefinition] = {
            tool.tool_id: tool.model_copy(deep=True) for tool in DEFAULT_TOOLS
        }

    def list_tools(self) -> List[ToolDefinition]:
        with self._lock:
            return [t.model_copy(deep=True) for t in self._tools.values()]

    def has_tool(self, tool_id: str) -> bool:
        with self._lock:
            return tool_id in self._tools

    def get_tool(self, tool_id: str) -> ToolDefinition:
        with self._lock:
            tool = self._tools.get(tool_id)
            if tool is None:
                raise KeyError(f"Unknown tool_id '{tool_id}'")
            return tool.model_copy(deep=True)

    def upsert_tool(self, tool: ToolDefinition) -> ToolDefinition:
        # Validate geometry constructs cleanly before storing
        build_tool_link_solid(tool)
        with self._lock:
            copy_tool = tool.model_copy(deep=True)
            self._tools[copy_tool.tool_id] = copy_tool
            return copy_tool.model_copy(deep=True)


def resolve_target_tool_link_id(
    manifest: MachineManifest,
    explicit_link_id: Optional[str] = None,
) -> Optional[str]:
    """Resolve the link ID replaced when swapping tools on `manifest`."""
    link_ids = {link.id for link in manifest.links}
    if explicit_link_id is not None and explicit_link_id.strip():
        target = explicit_link_id.strip()
        if target not in link_ids:
            raise ValueError(f"Unknown target_tool_link_id '{target}' on machine '{manifest.machine_id}'")
        return target

    if manifest.machine_category == "grinder" and "grinding_wheel" in link_ids:
        return "grinding_wheel"

    for mount_key in ("tool", "active_tool"):
        mount = manifest.mounts.get(mount_key)
        if mount is not None and mount.parent_link in link_ids:
            return mount.parent_link

    tooling_links = [link.id for link in manifest.links if link.visibility_group == "TOOLING"]
    if tooling_links:
        return tooling_links[-1]

    return None


def default_tooling_config_for_manifest(manifest: MachineManifest) -> MachineToolingConfig:
    """Create sensible default pocket assignments for a machine manifest."""
    target_link = resolve_target_tool_link_id(manifest)
    if manifest.machine_category == "grinder":
        pockets = {
            "T1": "wheel_12v9_d125_rim10",
            "T2": "wheel_1a1_d150_w16",
            "T3": "wheel_11v9_d100_rim8",
            "T4": "endmill_flat_d10_l75",
        }
    else:
        pockets = {
            "T1": "endmill_flat_d10_l75",
            "T2": "endmill_ball_d8_l65",
            "T3": "chamfer_90deg_d12",
            "T4": "drill_118deg_d6",
        }
    return MachineToolingConfig(
        machine_id=manifest.machine_id,
        target_tool_link_id=target_link,
        pockets=pockets,
        active_pocket="T1" if target_link is not None else None,
    )
