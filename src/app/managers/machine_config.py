"""
Machine Configuration - Define machine setup with multiple wheels

Supports machines with multiple grinding wheels for different operations.
"""

import json
import logging
from pathlib import Path
from dataclasses import dataclass, asdict, field
from typing import Optional, List, Dict
from enum import Enum

from .wheel_profile import WheelProfile, WheelProfileManager

logger = logging.getLogger(__name__)


class OperationType(Enum):
    """Types of grinding operations."""
    END_FACE = "end_face"                    # Mài mặt đầu
    PRIMARY_CLEARANCE = "primary_clearance"  # Mài góc thoát chính
    SECONDARY_CLEARANCE = "secondary_clearance"  # Mài góc thoát phụ
    FLUTE = "flute"                          # Mài rãnh xoắn
    GASH = "gash"                            # Mài gash
    OD_RELIEF = "od_relief"                  # Mài relief OD


class WheelChangeMethod(Enum):
    """How wheels are changed."""
    MANUAL = "manual"           # Thay đá thủ công
    AUTOMATIC = "automatic"     # Tự động (wheel changer)
    WHEEL_PACK = "wheel_pack"   # Wheel pack trên 1 trục


@dataclass
class WheelStation:
    """A wheel station on the machine."""
    station_id: int                          # ID của station (1, 2, ...)
    wheel_profile: Optional[WheelProfile] = None
    operations: List[str] = field(default_factory=list)  # Operations this wheel handles
    position_offset_x: float = 0.0           # X offset từ vị trí chuẩn
    position_offset_y: float = 0.0           # Y offset
    position_offset_z: float = 0.0           # Z offset


@dataclass
class MachineConfig:
    """
    Complete machine configuration.

    Defines machine geometry, wheel stations, and operation mappings.
    """
    # Machine identification
    name: str = "4-Axis End Mill Grinder"
    controller: str = "Mach3"

    # Axis configuration
    num_linear_axes: int = 3                 # X, Y, Z
    num_rotary_axes: int = 1                 # A (tool rotation)
    has_b_axis: bool = False                 # B-axis (wheel tilt) - fixed on 4-axis

    # Machine geometry (mm)
    L1: float = 200.0                        # Distance from A-axis to wheel center
    B_fixed: float = 0.0                     # Fixed B-axis angle (degrees)

    # Wheel configuration
    num_wheel_stations: int = 2              # Số station đá mài
    wheel_change_method: str = "manual"      # manual, automatic, wheel_pack
    wheel_stations: List[WheelStation] = field(default_factory=list)

    # Safe positions
    safe_z: float = 50.0
    safe_x: float = 100.0
    home_position: Dict[str, float] = field(default_factory=lambda: {
        "X": 0.0, "Y": 0.0, "Z": 50.0, "A": 0.0
    })

    # Wheel change position (for manual change)
    wheel_change_position: Dict[str, float] = field(default_factory=lambda: {
        "X": 0.0, "Y": 0.0, "Z": 100.0, "A": 0.0
    })

    # Operation to wheel mapping
    operation_wheel_map: Dict[str, int] = field(default_factory=dict)

    def get_wheel_for_operation(self, operation: OperationType) -> Optional[WheelStation]:
        """Get the wheel station for a specific operation."""
        station_id = self.operation_wheel_map.get(operation.value)
        if station_id is not None:
            for station in self.wheel_stations:
                if station.station_id == station_id:
                    return station
        return None

    def get_active_wheel(self, station_id: int) -> Optional[WheelProfile]:
        """Get wheel profile at a station."""
        for station in self.wheel_stations:
            if station.station_id == station_id:
                return station.wheel_profile
        return None


def create_default_2wheel_config() -> MachineConfig:
    """
    Create default configuration for 2-wheel end mill grinder.

    Wheel 1 (1A1): End face grinding
    Wheel 2 (12V9): Clearance grinding
    """
    config = MachineConfig(
        name="4-Axis End Mill Grinder - 2 Wheel",
        controller="Mach3",
        num_wheel_stations=2,
        wheel_change_method="manual"
    )

    # Wheel 1: 1A1 Flat for end face
    wheel1 = WheelProfile(
        name="1A1 Diamond 125x15 D150",
        wheel_type="1A1",
        diameter=125.0,
        width=15.0,
        wheel_angle=0.0,
        edge_radius=0.5,
        abrasive_type="D",
        grit_size=150,
        recommended_rpm=3500
    )

    station1 = WheelStation(
        station_id=1,
        wheel_profile=wheel1,
        operations=[OperationType.END_FACE.value]
    )

    # Wheel 2: 12V9 Dish for clearance
    wheel2 = WheelProfile(
        name="12V9 Diamond 125x10 D150",
        wheel_type="12V9",
        diameter=125.0,
        width=10.0,
        wheel_angle=45.0,
        edge_radius=0.3,
        abrasive_type="D",
        grit_size=150,
        recommended_rpm=3000
    )

    station2 = WheelStation(
        station_id=2,
        wheel_profile=wheel2,
        operations=[
            OperationType.PRIMARY_CLEARANCE.value,
            OperationType.SECONDARY_CLEARANCE.value
        ]
    )

    config.wheel_stations = [station1, station2]

    # Map operations to wheels
    config.operation_wheel_map = {
        OperationType.END_FACE.value: 1,
        OperationType.PRIMARY_CLEARANCE.value: 2,
        OperationType.SECONDARY_CLEARANCE.value: 2
    }

    return config


@dataclass
class GrindingSequence:
    """
    A sequence of grinding operations.

    Defines which operations to perform and in what order.
    """
    name: str = "End Face Complete"
    operations: List[OperationType] = field(default_factory=list)

    # Per-operation parameters (optional overrides)
    operation_params: Dict[str, Dict] = field(default_factory=dict)


def create_endface_sequence() -> GrindingSequence:
    """Create standard end face grinding sequence."""
    return GrindingSequence(
        name="End Face Complete",
        operations=[
            OperationType.END_FACE,           # Mài mặt đầu (1A1)
            OperationType.PRIMARY_CLEARANCE,   # Mài góc thoát chính (12V9)
            OperationType.SECONDARY_CLEARANCE  # Mài góc thoát phụ (12V9)
        ]
    )


class MachineConfigManager:
    """Manage machine configurations."""

    def __init__(self, config_path: Path = None):
        self.config_path = config_path or Path("resources/machine_config")
        self.current_config: Optional[MachineConfig] = None
        self._configs: Dict[str, MachineConfig] = {}

    def load_config(self, name: str) -> Optional[MachineConfig]:
        """Load a machine configuration."""
        filepath = self.config_path / f"{name}.json"
        if filepath.exists():
            try:
                with open(filepath, 'r') as f:
                    data = json.load(f)
                    # Reconstruct wheel stations
                    stations = []
                    for s_data in data.get('wheel_stations', []):
                        wp_data = s_data.pop('wheel_profile', None)
                        station = WheelStation(**s_data)
                        if wp_data:
                            station.wheel_profile = WheelProfile(**wp_data)
                        stations.append(station)
                    data['wheel_stations'] = stations
                    config = MachineConfig(**data)
                    self._configs[name] = config
                    return config
            except Exception as e:
                logger.error(f"Failed to load config {name}: {e}")
        return None

    def save_config(self, config: MachineConfig, name: str):
        """Save a machine configuration."""
        self.config_path.mkdir(parents=True, exist_ok=True)
        filepath = self.config_path / f"{name}.json"

        # Convert to dict
        data = asdict(config)

        try:
            with open(filepath, 'w') as f:
                json.dump(data, f, indent=2)
            logger.info(f"Saved config: {name}")
        except Exception as e:
            logger.error(f"Failed to save config: {e}")

    def set_current(self, config: MachineConfig):
        """Set the current active configuration."""
        self.current_config = config
        logger.info(f"Active machine config: {config.name}")

    def get_default(self) -> MachineConfig:
        """Get default 2-wheel configuration."""
        return create_default_2wheel_config()
