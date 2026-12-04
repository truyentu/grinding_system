"""
Wheel Profile Manager - Manage grinding wheel profiles and parameters

Grinding wheel types commonly used for end mill grinding:
- 1A1: Straight/Flat wheel (most common)
- 11V9: Flaring cup wheel
- 12V9: Dish wheel
- 1F1: Flat wheel with radius edge
- 6A2: Cup wheel
- 4A2: Relieved cup wheel

Research sources:
- ISO 603: Bonded abrasive products - Dimensions
- "4-Axis CNC Grinder Kinematics Research"
"""

import json
import logging
import math
import numpy as np
from pathlib import Path
from dataclasses import dataclass, asdict, field
from typing import Optional, List, Tuple
from enum import Enum

logger = logging.getLogger(__name__)


class WheelType(Enum):
    """Standard grinding wheel types per ISO 603."""
    FLAT_1A1 = "1A1"           # Straight/flat wheel
    DISH_12V9 = "12V9"         # Dish wheel (angled face)
    CUP_11V9 = "11V9"          # Flaring cup wheel
    CUP_6A2 = "6A2"            # Cup wheel
    FLAT_RADIUS_1F1 = "1F1"    # Flat with radius edge
    RELIEVED_CUP_4A2 = "4A2"   # Relieved cup wheel


class AbrasiveType(Enum):
    """Abrasive material types."""
    DIAMOND = "D"              # Diamond (for carbide)
    CBN = "B"                  # Cubic Boron Nitride (for HSS)
    ALUMINUM_OXIDE = "A"       # Aluminum Oxide
    SILICON_CARBIDE = "C"      # Silicon Carbide
    CERAMIC = "SG"             # Ceramic (Seeded Gel)


class BondType(Enum):
    """Bond types for grinding wheels."""
    RESIN = "B"                # Resin bond
    VITRIFIED = "V"            # Vitrified bond
    METAL = "M"                # Metal bond
    ELECTROPLATED = "E"        # Electroplated


@dataclass
class WheelProfile:
    """
    Complete grinding wheel profile.

    Includes geometry, material properties, and operational parameters.
    All dimensions in mm, angles in degrees.
    """
    # Identification
    name: str = "Standard Diamond Wheel"
    wheel_type: str = "1A1"    # WheelType enum value

    # Primary geometry (affects G-code positions)
    diameter: float = 125.0           # Outer diameter D
    width: float = 15.0               # Wheel width W (grinding face)
    bore_diameter: float = 32.0       # Center hole diameter H

    # Profile geometry (affects contact curve calculation)
    wheel_angle: float = 0.0          # Face angle for dish/cup wheels (degrees)
    edge_radius: float = 0.5          # Radius on grinding edge R
    rim_width: float = 10.0           # Width of abrasive rim X
    rim_depth: float = 5.0            # Depth of abrasive layer U

    # For cup/dish wheels (11V9, 12V9, 6A2)
    cup_height: float = 0.0           # Height of cup E
    cup_wall_thickness: float = 0.0   # Wall thickness T

    # Abrasive properties
    abrasive_type: str = "D"          # AbrasiveType enum value
    grit_size: int = 150              # Grit size (e.g., 150, 320, 600)
    concentration: int = 100          # Diamond/CBN concentration (25-150)
    bond_type: str = "B"              # BondType enum value

    # Operational parameters (affects G-code feed/speed)
    max_rpm: int = 6000               # Maximum safe RPM
    recommended_rpm: int = 3500       # Recommended operating RPM
    peripheral_speed: float = 25.0    # Recommended m/s (affects RPM calculation)

    # Wear and compensation
    wear_factor: float = 0.001        # mm wear per mm³ material removed
    current_wear: float = 0.0         # Accumulated wear (mm reduction in radius)
    dress_interval: int = 100         # Number of cycles between dressing
    last_dress_cycle: int = 0         # Cycle count at last dress

    # Position on machine
    spindle_direction: str = "CW"     # CW or CCW

    def get_effective_diameter(self) -> float:
        """Get diameter accounting for wear."""
        return self.diameter - 2 * self.current_wear

    def get_effective_radius(self) -> float:
        """Get radius accounting for wear."""
        return self.get_effective_diameter() / 2

    def calculate_rpm_from_speed(self, surface_speed_ms: float = None) -> int:
        """
        Calculate RPM from desired peripheral speed.

        Args:
            surface_speed_ms: Desired surface speed in m/s (default: recommended)

        Returns:
            RPM value (clamped to max_rpm)
        """
        speed = surface_speed_ms or self.peripheral_speed
        effective_d = self.get_effective_diameter()

        # v = π * D * n / 60000 (D in mm, v in m/s)
        # n = v * 60000 / (π * D)
        rpm = int(speed * 60000 / (math.pi * effective_d))

        return min(rpm, self.max_rpm)

    def needs_dressing(self, current_cycle: int) -> bool:
        """Check if wheel needs dressing."""
        return (current_cycle - self.last_dress_cycle) >= self.dress_interval

    def apply_wear(self, material_removed_mm3: float):
        """Apply wear based on material removed."""
        wear_amount = material_removed_mm3 * self.wear_factor
        self.current_wear += wear_amount
        logger.debug(f"Applied wear: {wear_amount:.4f}mm, total: {self.current_wear:.4f}mm")

    def reset_after_dress(self, cycle: int):
        """Reset wear tracking after dressing."""
        self.current_wear = 0.0
        self.last_dress_cycle = cycle
        logger.info(f"Wheel dressed at cycle {cycle}")


@dataclass
class WheelGeometry:
    """
    Calculated wheel geometry for path planning.

    These values are derived from WheelProfile and affect G-code generation.
    """
    # Contact point geometry
    contact_radius: float = 0.0       # Radius at contact point
    contact_angle: float = 0.0        # Angle at contact point

    # Profile curve (for envelope calculation)
    profile_points: List[Tuple[float, float]] = field(default_factory=list)

    # Effective grinding zone
    min_grind_radius: float = 0.0     # Inner limit of grinding
    max_grind_radius: float = 0.0     # Outer limit of grinding


class WheelProfileManager:
    """Manage grinding wheel profiles."""

    def __init__(self, library_path: Path = None):
        self.library_path = library_path or Path("resources/wheel_library")
        self.current_wheel: Optional[WheelProfile] = None
        self._profiles: dict[str, WheelProfile] = {}

        self._load_library()

    def _load_library(self):
        """Load wheel profiles from library."""
        if not self.library_path.exists():
            logger.warning(f"Wheel library path not found: {self.library_path}")
            return

        for file in self.library_path.glob("*.json"):
            try:
                with open(file, 'r') as f:
                    data = json.load(f)
                    profile = WheelProfile(**data)
                    self._profiles[profile.name] = profile
                    logger.debug(f"Loaded wheel profile: {profile.name}")
            except Exception as e:
                logger.error(f"Failed to load wheel profile {file}: {e}")

        logger.info(f"Loaded {len(self._profiles)} wheel profiles")

    def save_profile(self, profile: WheelProfile):
        """Save a wheel profile to library."""
        self._profiles[profile.name] = profile

        self.library_path.mkdir(parents=True, exist_ok=True)
        file_path = self.library_path / f"{profile.name.replace(' ', '_')}.json"

        try:
            with open(file_path, 'w') as f:
                json.dump(asdict(profile), f, indent=2)
            logger.info(f"Saved wheel profile: {profile.name}")
        except Exception as e:
            logger.error(f"Failed to save wheel profile: {e}")

    def get_profile(self, name: str) -> Optional[WheelProfile]:
        """Get a wheel profile by name."""
        return self._profiles.get(name)

    def delete_profile(self, name: str):
        """Delete a wheel profile from library."""
        if name in self._profiles:
            del self._profiles[name]

            # Delete file if exists
            file_path = self.library_path / f"{name.replace(' ', '_')}.json"
            if file_path.exists():
                try:
                    file_path.unlink()
                    logger.info(f"Deleted wheel profile: {name}")
                except Exception as e:
                    logger.error(f"Failed to delete profile file: {e}")
        else:
            logger.warning(f"Profile not found: {name}")

    def list_profiles(self) -> List[str]:
        """List all available profile names."""
        return list(self._profiles.keys())

    def set_current(self, profile: WheelProfile):
        """Set the current working wheel."""
        self.current_wheel = profile
        logger.info(f"Current wheel set: {profile.name}")

    def create_standard_profiles(self) -> List[WheelProfile]:
        """Create standard wheel profiles for common operations."""
        profiles = []

        # 1A1 Flat wheel for end face grinding
        profiles.append(WheelProfile(
            name="1A1 Diamond 125x15 D150",
            wheel_type="1A1",
            diameter=125.0,
            width=15.0,
            bore_diameter=32.0,
            wheel_angle=0.0,
            edge_radius=0.5,
            abrasive_type="D",
            grit_size=150,
            concentration=100,
            bond_type="B",
            max_rpm=6000,
            recommended_rpm=3500
        ))

        # 12V9 Dish wheel for flute grinding
        profiles.append(WheelProfile(
            name="12V9 Diamond 125x10 D150",
            wheel_type="12V9",
            diameter=125.0,
            width=10.0,
            bore_diameter=32.0,
            wheel_angle=45.0,  # 45° dish angle
            edge_radius=0.3,
            abrasive_type="D",
            grit_size=150,
            concentration=100,
            bond_type="B",
            max_rpm=5000,
            recommended_rpm=3000
        ))

        # 11V9 Cup wheel for clearance grinding
        profiles.append(WheelProfile(
            name="11V9 Diamond 100x8 D220",
            wheel_type="11V9",
            diameter=100.0,
            width=8.0,
            bore_diameter=20.0,
            wheel_angle=70.0,  # Cup angle
            cup_height=40.0,
            cup_wall_thickness=8.0,
            edge_radius=0.2,
            abrasive_type="D",
            grit_size=220,
            concentration=75,
            bond_type="B",
            max_rpm=8000,
            recommended_rpm=5000
        ))

        # 1A1 CBN wheel for HSS tools
        profiles.append(WheelProfile(
            name="1A1 CBN 150x20 B150",
            wheel_type="1A1",
            diameter=150.0,
            width=20.0,
            bore_diameter=32.0,
            wheel_angle=0.0,
            edge_radius=0.5,
            abrasive_type="B",  # CBN
            grit_size=150,
            concentration=100,
            bond_type="V",  # Vitrified
            max_rpm=4500,
            recommended_rpm=3000
        ))

        return profiles


def calculate_wheel_geometry(profile: WheelProfile,
                            clearance_angle: float) -> WheelGeometry:
    """
    Calculate wheel geometry for path planning.

    Args:
        profile: WheelProfile to calculate from
        clearance_angle: Desired clearance angle in degrees

    Returns:
        WheelGeometry with calculated values
    """
    geometry = WheelGeometry()

    R = profile.get_effective_radius()
    alpha = math.radians(clearance_angle)
    wheel_alpha = math.radians(profile.wheel_angle)

    if profile.wheel_type == "1A1":
        # Flat wheel - contact at edge
        geometry.contact_radius = R
        geometry.contact_angle = alpha
        geometry.min_grind_radius = R - profile.rim_width
        geometry.max_grind_radius = R

        # Profile is a straight line (width of wheel)
        geometry.profile_points = [
            (R, 0),
            (R, profile.width)
        ]

    elif profile.wheel_type == "12V9":
        # Dish wheel - angled face
        # Contact point depends on dish angle and clearance angle
        effective_angle = wheel_alpha - alpha

        geometry.contact_radius = R * math.cos(effective_angle)
        geometry.contact_angle = effective_angle
        geometry.min_grind_radius = R - profile.rim_width * math.cos(wheel_alpha)
        geometry.max_grind_radius = R

        # Profile is angled line
        w = profile.width
        geometry.profile_points = [
            (R, 0),
            (R - w * math.sin(wheel_alpha), w * math.cos(wheel_alpha))
        ]

    elif profile.wheel_type in ["11V9", "6A2"]:
        # Cup wheel - grinding on cup rim
        geometry.contact_radius = R
        geometry.contact_angle = alpha
        geometry.min_grind_radius = R - profile.cup_wall_thickness
        geometry.max_grind_radius = R

        # Profile is cup shape
        h = profile.cup_height
        t = profile.cup_wall_thickness
        geometry.profile_points = [
            (R, 0),
            (R, h),
            (R - t, h),
            (R - t, profile.width)
        ]

    else:
        # Default to flat wheel behavior
        geometry.contact_radius = R
        geometry.contact_angle = alpha
        geometry.min_grind_radius = R - profile.rim_width
        geometry.max_grind_radius = R

    return geometry


def calculate_wheel_position_for_clearance(
    profile: WheelProfile,
    clearance_angle: float,
    radial_position: float,
    tool_diameter: float
) -> Tuple[float, float, float]:
    """
    Calculate wheel center position to achieve desired clearance angle.

    This is the core function that affects G-code X, Y, Z positions.

    Args:
        profile: WheelProfile
        clearance_angle: Desired clearance angle in degrees
        radial_position: Distance from tool center (mm)
        tool_diameter: Tool diameter (mm)

    Returns:
        Tuple of (x_offset, y_offset, z_offset) for wheel center
    """
    Rw = profile.get_effective_radius()
    alpha = math.radians(clearance_angle)
    wheel_alpha = math.radians(profile.wheel_angle)

    if profile.wheel_type == "1A1":
        # Flat wheel
        # Z offset: wheel center above contact by Rw * cos(α)
        # X offset: radial position + Rw * sin(α)
        z_offset = Rw * math.cos(alpha)
        x_offset = radial_position + Rw * math.sin(alpha)
        y_offset = 0.0

    elif profile.wheel_type == "12V9":
        # Dish wheel - uses angled face
        # The dish angle allows achieving clearance with different geometry
        effective_alpha = alpha - wheel_alpha

        z_offset = Rw * math.cos(alpha) * math.cos(wheel_alpha)
        x_offset = radial_position + Rw * math.sin(alpha)
        # Y offset can be used to adjust contact point along dish
        y_offset = Rw * math.sin(wheel_alpha) * 0.1  # Small Y compensation

    elif profile.wheel_type in ["11V9", "6A2"]:
        # Cup wheel - uses rim for grinding
        z_offset = profile.cup_height + Rw * math.cos(alpha)
        x_offset = radial_position + Rw * math.sin(alpha)
        y_offset = 0.0

    else:
        # Default calculation
        z_offset = Rw * math.cos(alpha)
        x_offset = radial_position + Rw * math.sin(alpha)
        y_offset = 0.0

    # Apply edge radius compensation
    if profile.edge_radius > 0:
        # Slight adjustment for edge radius
        edge_comp = profile.edge_radius * (1 - math.cos(alpha))
        z_offset += edge_comp

    return x_offset, y_offset, z_offset
