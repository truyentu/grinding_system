"""Read-only workspace tool & grinding wheel library synchronizer (M10).

Reads `Grinding_control/resources/tool_library/*.json` and
`Grinding_control/resources/wheel_library/*.json` strictly read-only without ever
creating, modifying, or deleting files outside `machine_sim_studio/`.

Supports:
- 2 / 3 / 4+ flute end mills with equal pitch (`360 / N`) or unequal flute pitch
  (`flute_c_angles_deg` / `flute_positions`) plus operator manual `C0` datum offset
  per `docs/PROJECT_STATUS.md` and `docs/workflow-custom-grinder-smc604-606-2026-11-08.md`.
- ISO 603 grinding wheels (`1A1`, `12V9`, `11V9`, `1F1`, `6A2`, `4A2`) with radial
  wear compensation (`diameter - 2 * current_wear`) mapped into `ToolDefinition` and
  `ToolLibraryStore`.
"""

from __future__ import annotations

import json
import re
from pathlib import Path
from typing import Any, Dict, List, Literal, Mapping, Optional

from pydantic import BaseModel, ConfigDict, Field, model_validator

from machine_sim.tooling.tool_library import ToolDefinition, ToolKind, ToolLibraryStore

STUDIO_ROOT = Path(__file__).resolve().parents[4]
WORKSPACE_ROOT = STUDIO_ROOT.parent
DEFAULT_WORKSPACE_TOOL_LIB_DIR = WORKSPACE_ROOT / "resources" / "tool_library"
DEFAULT_WORKSPACE_WHEEL_LIB_DIR = WORKSPACE_ROOT / "resources" / "wheel_library"

PitchMode = Literal["equal", "unequal"]
_SLUG_RE = re.compile(r"[^a-zA-Z0-9]+")


def _slugify_id(raw: str) -> str:
    cleaned = _SLUG_RE.sub("_", raw.strip()).strip("_").lower()
    return cleaned or "custom"


def _circular_angle_diff_deg(a: float, b: float) -> float:
    diff = (float(a) - float(b) + 180.0) % 360.0 - 180.0
    return abs(diff)


class GrinderToolRecipe(BaseModel):
    """End-mill workpiece & clearance recipe supporting equal and unequal C flute pitches."""

    model_config = ConfigDict(extra="ignore")

    recipe_id: str = Field(min_length=1)
    name: str = Field(min_length=1)
    diameter_mm: float = Field(gt=0.0)
    num_flutes: int = Field(default=4, ge=1, le=24)
    flute_length_mm: float = Field(default=25.0, gt=0.0)
    overall_length_mm: float = Field(default=75.0, gt=0.0)
    shank_diameter_mm: float = Field(default=10.0, gt=0.0)
    stickout_mm: Optional[float] = Field(default=None, gt=0.0)
    helix_angle_deg: float = Field(default=30.0, ge=-85.0, le=85.0)
    primary_clearance_deg: float = Field(default=8.0, gt=0.0, lt=60.0)
    secondary_clearance_deg: Optional[float] = Field(default=20.0, gt=0.0, lt=75.0)
    primary_land_width_mm: float = Field(default=1.0, gt=0.0)
    measured_diameter_mm: Optional[float] = Field(default=None, gt=0.0)
    measured_length_mm: Optional[float] = Field(default=None, gt=0.0)
    c0_datum_deg: float = Field(default=0.0)
    flute_c_angles_deg: List[float] = Field(default_factory=list)
    pitch_mode: PitchMode = "equal"

    @model_validator(mode="after")
    def _normalize_and_validate_flutes(self) -> "GrinderToolRecipe":
        if not self.flute_c_angles_deg:
            step = 360.0 / float(self.num_flutes)
            self.flute_c_angles_deg = [round(i * step, 6) for i in range(self.num_flutes)]
            self.pitch_mode = "equal"
        else:
            if len(self.flute_c_angles_deg) != self.num_flutes:
                raise ValueError(
                    f"flute_c_angles_deg length ({len(self.flute_c_angles_deg)}) "
                    f"must equal num_flutes ({self.num_flutes})"
                )
            cleaned = [float(a) for a in self.flute_c_angles_deg]
            for i in range(len(cleaned)):
                for j in range(i + 1, len(cleaned)):
                    if _circular_angle_diff_deg(cleaned[i], cleaned[j]) < 1e-3:
                        raise ValueError(
                            f"Flute C angles must be distinct modulo 360 deg; "
                            f"got duplicate angles {cleaned[i]} and {cleaned[j]}"
                        )
            self.flute_c_angles_deg = [round(v, 6) for v in cleaned]
            if self.num_flutes <= 1:
                self.pitch_mode = "equal"
            else:
                step = 360.0 / float(self.num_flutes)
                base = cleaned[0]
                is_eq = all(
                    _circular_angle_diff_deg(cleaned[idx] - base, idx * step) <= 1e-2
                    for idx in range(self.num_flutes)
                )
                self.pitch_mode = "equal" if is_eq else "unequal"

        if self.stickout_mm is None:
            eff_len = self.effective_length_mm
            self.stickout_mm = round(
                min(
                    eff_len,
                    max(
                        self.flute_length_mm + 10.0,
                        eff_len - 44.0,
                        min(eff_len * 0.5, 35.0),
                    ),
                ),
                4,
            )
        return self

    @property
    def effective_diameter_mm(self) -> float:
        return float(
            self.measured_diameter_mm
            if self.measured_diameter_mm is not None and self.measured_diameter_mm > 0.0
            else self.diameter_mm
        )

    @property
    def effective_length_mm(self) -> float:
        return float(
            self.measured_length_mm
            if self.measured_length_mm is not None and self.measured_length_mm > 0.0
            else self.overall_length_mm
        )

    @property
    def effective_stickout_mm(self) -> float:
        return float(self.stickout_mm if self.stickout_mm is not None else 35.0)

    @property
    def commanded_flute_c_angles_deg(self) -> List[float]:
        """Logical C index coordinates after adding operator manual C0 datum."""
        return [round(float(self.c0_datum_deg) + float(a), 6) for a in self.flute_c_angles_deg]

    @classmethod
    def from_workspace_dict(cls, recipe_id: str, raw: Mapping[str, Any]) -> "GrinderToolRecipe":
        """Parse a `resources/tool_library/*.json` ToolProfile dictionary."""
        diameter = float(raw.get("diameter_mm", raw.get("diameter", 10.0)))
        overall_len = float(raw.get("overall_length_mm", raw.get("overall_length", 75.0)))
        flute_len = float(raw.get("flute_length_mm", raw.get("flute_length", min(25.0, overall_len * 0.5))))
        shank_d = float(raw.get("shank_diameter_mm", raw.get("shank_diameter", diameter)))
        raw_flutes = raw.get("flute_c_angles_deg", raw.get("flute_positions"))
        flute_list = [float(x) for x in raw_flutes] if isinstance(raw_flutes, (list, tuple)) else []
        sec_raw = raw.get("secondary_clearance_deg", raw.get("secondary_clearance", 20.0))
        return cls(
            recipe_id=recipe_id,
            name=str(raw.get("name") or recipe_id),
            diameter_mm=diameter,
            num_flutes=int(raw.get("num_flutes", len(flute_list) or 4)),
            flute_length_mm=flute_len,
            overall_length_mm=overall_len,
            shank_diameter_mm=shank_d,
            stickout_mm=float(raw["stickout_mm"]) if raw.get("stickout_mm") is not None else None,
            helix_angle_deg=float(raw.get("helix_angle_deg", raw.get("helix_angle", 30.0))),
            primary_clearance_deg=float(raw.get("primary_clearance_deg", raw.get("primary_clearance", 8.0))),
            secondary_clearance_deg=float(sec_raw) if sec_raw is not None else None,
            primary_land_width_mm=float(
                raw.get("primary_land_width_mm", raw.get("primary_land_width", 1.0))
            ),
            measured_diameter_mm=(
                float(raw["measured_diameter"])
                if raw.get("measured_diameter") is not None
                else (
                    float(raw["measured_diameter_mm"])
                    if raw.get("measured_diameter_mm") is not None
                    else None
                )
            ),
            measured_length_mm=(
                float(raw["measured_length"])
                if raw.get("measured_length") is not None
                else (
                    float(raw["measured_length_mm"])
                    if raw.get("measured_length_mm") is not None
                    else None
                )
            ),
            c0_datum_deg=float(raw.get("c0_datum_deg", 0.0)),
            flute_c_angles_deg=flute_list,
        )


class GrinderWheelRecipe(BaseModel):
    """Grinding wheel specification parsed read-only from `resources/wheel_library/*.json`."""

    model_config = ConfigDict(extra="ignore")

    recipe_id: str = Field(min_length=1)
    name: str = Field(min_length=1)
    wheel_type: str = Field(default="1A1")
    diameter_mm: float = Field(gt=0.0)
    width_mm: float = Field(gt=0.0)
    bore_diameter_mm: float = Field(default=32.0, ge=0.0)
    wheel_angle_deg: float = Field(default=0.0, ge=0.0, le=89.0)
    edge_radius_mm: float = Field(default=0.0, ge=0.0)
    rim_width_mm: float = Field(default=10.0, gt=0.0)
    rim_depth_mm: float = Field(default=5.0, ge=0.0)
    cup_height_mm: float = Field(default=0.0, ge=0.0)
    cup_wall_thickness_mm: float = Field(default=0.0, ge=0.0)
    abrasive_type: str = "D"
    grit_size: int = 150
    concentration: int = 100
    bond_type: str = "B"
    max_rpm: int = 6000
    recommended_rpm: int = 3500
    peripheral_speed_m_s: float = 25.0
    current_wear_mm: float = Field(default=0.0, ge=0.0)
    spindle_direction: Literal["CW", "CCW"] = "CW"

    @property
    def effective_diameter_mm(self) -> float:
        eff = float(self.diameter_mm) - 2.0 * float(self.current_wear_mm)
        return max(float(self.bore_diameter_mm) + 2.0, eff)

    @property
    def synced_tool_id(self) -> str:
        return f"ws_wheel_{_slugify_id(self.recipe_id)}"

    @classmethod
    def from_workspace_dict(cls, recipe_id: str, raw: Mapping[str, Any]) -> "GrinderWheelRecipe":
        """Parse a `resources/wheel_library/*.json` WheelProfile dictionary."""
        width = float(raw.get("width_mm", raw.get("width", 12.0)))
        rim_w = float(raw.get("rim_width_mm", raw.get("rim_width", width)))
        spindle_dir_raw = str(raw.get("spindle_direction", "CW")).upper()
        spindle_dir: Literal["CW", "CCW"] = "CCW" if spindle_dir_raw == "CCW" else "CW"
        return cls(
            recipe_id=recipe_id,
            name=str(raw.get("name") or recipe_id),
            wheel_type=str(raw.get("wheel_type", "1A1")).strip().upper(),
            diameter_mm=float(raw.get("diameter_mm", raw.get("diameter", 125.0))),
            width_mm=width,
            bore_diameter_mm=float(raw.get("bore_diameter_mm", raw.get("bore_diameter", 32.0))),
            wheel_angle_deg=float(raw.get("wheel_angle_deg", raw.get("wheel_angle", 0.0))),
            edge_radius_mm=float(raw.get("edge_radius_mm", raw.get("edge_radius", 0.0))),
            rim_width_mm=max(0.5, rim_w),
            rim_depth_mm=float(raw.get("rim_depth_mm", raw.get("rim_depth", 4.0))),
            cup_height_mm=float(raw.get("cup_height_mm", raw.get("cup_height", 0.0))),
            cup_wall_thickness_mm=float(
                raw.get("cup_wall_thickness_mm", raw.get("cup_wall_thickness", 0.0))
            ),
            abrasive_type=str(raw.get("abrasive_type", "D")),
            grit_size=int(raw.get("grit_size", 150)),
            concentration=int(raw.get("concentration", 100)),
            bond_type=str(raw.get("bond_type", "B")),
            max_rpm=int(raw.get("max_rpm", 6000)),
            recommended_rpm=int(raw.get("recommended_rpm", 3500)),
            peripheral_speed_m_s=float(raw.get("peripheral_speed_m_s", raw.get("peripheral_speed", 25.0))),
            current_wear_mm=float(raw.get("current_wear_mm", raw.get("current_wear", 0.0))),
            spindle_direction=spindle_dir,
        )


def wheel_recipe_to_tool_definition(wheel: GrinderWheelRecipe) -> ToolDefinition:
    """Convert a workspace `GrinderWheelRecipe` into a watertight `ToolDefinition`."""
    wtype = wheel.wheel_type.upper()
    if wtype in ("12V9", "4A2"):
        kind: ToolKind = "cup_wheel_12v9"
        color = "#0ea5e9"
    elif wtype in ("11V9", "6A2"):
        kind = "flaring_cup_11v9"
        color = "#38bdf8"
    else:
        kind = "grinding_wheel_1a1"
        color = "#06b6d4" if wheel.abrasive_type.upper() == "D" else "#f59e0b"

    eff_diam = wheel.effective_diameter_mm
    bore = min(float(wheel.bore_diameter_mm), eff_diam - 2.0)
    axial_len = (
        max(float(wheel.width_mm), float(wheel.cup_height_mm))
        if kind == "flaring_cup_11v9" and wheel.cup_height_mm > 0.0
        else float(wheel.width_mm)
    )
    rim_len = max(0.5, min(axial_len, float(wheel.rim_width_mm)))

    return ToolDefinition(
        tool_id=wheel.synced_tool_id,
        name=wheel.name,
        kind=kind,
        diameter_mm=round(eff_diam, 6),
        length_mm=round(axial_len, 6),
        flute_or_rim_length_mm=round(rim_len, 6),
        shank_diameter_mm=round(max(8.0, bore if bore > 0.0 else 20.0), 6),
        bore_or_hub_diameter_mm=round(max(0.0, bore), 6),
        color_hex=color,
        sections=96,
        wheel_angle_deg=float(wheel.wheel_angle_deg),
        edge_radius_mm=float(wheel.edge_radius_mm),
        rim_width_mm=float(wheel.rim_width_mm),
        rim_depth_mm=float(wheel.rim_depth_mm),
        cup_height_mm=float(wheel.cup_height_mm),
        cup_wall_thickness_mm=float(wheel.cup_wall_thickness_mm),
        recommended_rpm=int(wheel.recommended_rpm),
        max_rpm=int(wheel.max_rpm),
        workspace_recipe_id=wheel.recipe_id,
    )


def load_workspace_tool_recipes(
    tool_library_dir: Path = DEFAULT_WORKSPACE_TOOL_LIB_DIR,
) -> List[GrinderToolRecipe]:
    """Load all end-mill recipes from `resources/tool_library/*.json` strictly read-only."""
    lib_dir = Path(tool_library_dir)
    if not lib_dir.is_dir():
        return []
    recipes: List[GrinderToolRecipe] = []
    for path in sorted(lib_dir.glob("*.json"), key=lambda p: p.name.lower()):
        if not path.is_file():
            continue
        raw_bytes = path.read_bytes()
        data = json.loads(raw_bytes.decode("utf-8-sig"))
        if isinstance(data, dict):
            recipes.append(GrinderToolRecipe.from_workspace_dict(path.stem, data))
    return recipes


def load_workspace_wheel_recipes(
    wheel_library_dir: Path = DEFAULT_WORKSPACE_WHEEL_LIB_DIR,
) -> List[GrinderWheelRecipe]:
    """Load all wheel profiles from `resources/wheel_library/*.json` strictly read-only."""
    lib_dir = Path(wheel_library_dir)
    if not lib_dir.is_dir():
        return []
    wheels: List[GrinderWheelRecipe] = []
    for path in sorted(lib_dir.glob("*.json"), key=lambda p: p.name.lower()):
        if not path.is_file():
            continue
        raw_bytes = path.read_bytes()
        data = json.loads(raw_bytes.decode("utf-8-sig"))
        if isinstance(data, dict):
            wheels.append(GrinderWheelRecipe.from_workspace_dict(path.stem, data))
    return wheels


def sync_workspace_wheels_to_store(
    wheel_library_dir: Path,
    store: ToolLibraryStore,
) -> List[ToolDefinition]:
    """Synchronize read-only workspace wheel profiles into `ToolLibraryStore`."""
    wheels = load_workspace_wheel_recipes(wheel_library_dir)
    synced: List[ToolDefinition] = []
    for wheel in wheels:
        t_def = wheel_recipe_to_tool_definition(wheel)
        saved = store.upsert_tool(t_def)
        synced.append(saved)
    return synced
