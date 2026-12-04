"""
Tool Manager - Manage tool profiles and parameters
"""

import json
import logging
from pathlib import Path
from dataclasses import dataclass, asdict, field
from typing import Optional, List

logger = logging.getLogger(__name__)


@dataclass
class ToolProfile:
    """Tool profile data."""
    name: str = ""
    diameter: float = 10.0
    num_flutes: int = 4
    flute_length: float = 25.0
    overall_length: float = 75.0
    shank_diameter: float = 10.0
    helix_angle: float = 30.0
    primary_clearance: float = 8.0
    secondary_clearance: float = 20.0
    primary_land_width: float = 1.0

    # Measured values
    measured_diameter: Optional[float] = None
    measured_length: Optional[float] = None
    flute_positions: List[float] = field(default_factory=list)


class ToolManager:
    """Manage tool profiles."""

    def __init__(self, library_path: Path = None):
        self.library_path = library_path or Path("resources/tool_library")
        self.current_tool: Optional[ToolProfile] = None
        self._profiles: dict[str, ToolProfile] = {}

        self._load_library()

    def _load_library(self):
        """Load tool profiles from library."""
        if not self.library_path.exists():
            logger.warning(f"Tool library path not found: {self.library_path}")
            return

        for file in self.library_path.glob("*.json"):
            try:
                with open(file, 'r') as f:
                    data = json.load(f)
                    profile = ToolProfile(**data)
                    self._profiles[profile.name] = profile
                    logger.debug(f"Loaded tool profile: {profile.name}")
            except Exception as e:
                logger.error(f"Failed to load tool profile {file}: {e}")

        logger.info(f"Loaded {len(self._profiles)} tool profiles")

    def save_profile(self, profile: ToolProfile):
        """Save a tool profile to library."""
        self._profiles[profile.name] = profile

        if self.library_path.exists():
            file_path = self.library_path / f"{profile.name}.json"
            try:
                with open(file_path, 'w') as f:
                    json.dump(asdict(profile), f, indent=2)
                logger.info(f"Saved tool profile: {profile.name}")
            except Exception as e:
                logger.error(f"Failed to save tool profile: {e}")

    def get_profile(self, name: str) -> Optional[ToolProfile]:
        """Get a tool profile by name."""
        return self._profiles.get(name)

    def list_profiles(self) -> List[str]:
        """List all available profile names."""
        return list(self._profiles.keys())

    def create_from_params(self, params: dict) -> ToolProfile:
        """Create a tool profile from parameters dict."""
        return ToolProfile(**params)

    def set_current(self, profile: ToolProfile):
        """Set the current working tool."""
        self.current_tool = profile
        logger.info(f"Current tool set: {profile.name or 'Unnamed'}")

    def update_measured_values(self, diameter: float, length: float,
                              flute_positions: List[float]):
        """Update measured values for current tool."""
        if self.current_tool:
            self.current_tool.measured_diameter = diameter
            self.current_tool.measured_length = length
            self.current_tool.flute_positions = flute_positions
            logger.info(f"Updated measured values: D={diameter:.3f}, L={length:.3f}")
