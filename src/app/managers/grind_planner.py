"""
Grind Planner - Plan and coordinate grinding operations

Integrates research-based algorithms:
- PSO Optimization for wheel position
- G93 Inverse Time Feed for 4-axis motion
- Y-axis compensation for fixed B-axis
- Akima spline smoothing

Research sources:
- "4-Axis CNC Grinder Kinematics Research"
- "4-Axis CNC Post-Processor Development"
- "An Accurate Approach to Calculating Wheel Location"
"""

import logging
import math
import numpy as np
from dataclasses import dataclass, field
from typing import List, Optional, Tuple
from enum import Enum

from .tool_manager import ToolProfile
from .wheel_profile import (
    WheelProfile, WheelProfileManager, WheelGeometry,
    calculate_wheel_geometry, calculate_wheel_position_for_clearance
)
from .machine_config import (
    MachineConfig, OperationType, WheelStation,
    create_default_2wheel_config, GrindingSequence
)
from ..algorithms.pso_optimizer import PSOOptimizer, PSOConfig, PSOBounds
from ..algorithms.inverse_time_feed import (
    AxisPoint, InverseTimeFeedCalculator,
    calculate_akima_spline, adaptive_discretization
)

logger = logging.getLogger(__name__)


class AlgorithmMode(Enum):
    """Algorithm mode selection."""
    LEGACY = "legacy"           # Original simple geometry
    RESEARCH = "research"       # Research-based (PSO + G93)


@dataclass
class PathPoint:
    """A point in the toolpath."""
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    a: float = 0.0
    feed_rate: float = 0.0
    is_rapid: bool = False
    comment: str = ""

    # G93 inverse time feed value (when use_g93=True)
    f_inverse_time: float = 0.0

    def to_axis_point(self) -> AxisPoint:
        """Convert to AxisPoint for algorithm processing."""
        return AxisPoint(x=self.x, y=self.y, z=self.z, a=self.a)

    @staticmethod
    def from_axis_point(ap: AxisPoint, feed_rate: float = 0.0,
                       is_rapid: bool = False, comment: str = "") -> 'PathPoint':
        """Create PathPoint from AxisPoint."""
        return PathPoint(
            x=ap.x, y=ap.y, z=ap.z, a=ap.a,
            feed_rate=feed_rate, is_rapid=is_rapid, comment=comment
        )


@dataclass
class GrindingParams:
    """Grinding operation parameters."""
    depth_of_cut: float = 0.05
    feed_rate: float = 200.0
    plunge_rate: float = 50.0
    safe_z: float = 50.0
    safe_x: float = 100.0
    spark_out_passes: int = 2
    coolant_on: bool = True

    # Research-based algorithm options
    use_g93: bool = True              # Use inverse time feed (essential for 4-axis)
    use_pso: bool = True              # Use PSO optimization
    smoothing_enabled: bool = True     # Apply Akima spline
    adaptive_enabled: bool = True      # Adaptive discretization

    # PSO parameters
    pso_particles: int = 30
    pso_iterations: int = 100


@dataclass
class WheelParams:
    """
    Simple grinding wheel parameters (for backward compatibility).
    For full wheel profile, use WheelProfile from wheel_profile.py
    """
    diameter: float = 125.0
    width: float = 15.0
    spindle_speed: int = 3500
    angle: float = 45.0               # Wheel face angle (degrees)

    # Additional parameters from WheelProfile
    wheel_type: str = "1A1"           # 1A1, 12V9, 11V9, etc.
    edge_radius: float = 0.5          # Edge radius (mm)
    abrasive_type: str = "D"          # D=Diamond, B=CBN

    @classmethod
    def from_wheel_profile(cls, profile: WheelProfile) -> 'WheelParams':
        """Create WheelParams from full WheelProfile."""
        return cls(
            diameter=profile.diameter,
            width=profile.width,
            spindle_speed=profile.recommended_rpm,
            angle=profile.wheel_angle,
            wheel_type=profile.wheel_type,
            edge_radius=profile.edge_radius,
            abrasive_type=profile.abrasive_type
        )


@dataclass
class MachineParams:
    """Machine geometry parameters for inverse kinematics."""
    L1: float = 200.0                 # Distance from A-axis to wheel center (mm)
    Lw2: float = 62.5                 # Wheel radius (mm)
    B_fixed: float = 0.0              # Fixed B-axis angle (degrees)


class GrindPlanner:
    """
    Plan grinding operations using research-based algorithms.

    Supports two modes:
    - LEGACY: Original simple geometry (backward compatible)
    - RESEARCH: PSO optimization + G93 inverse time feed

    Supports multi-wheel machines:
    - Wheel 1 (1A1): End face grinding
    - Wheel 2 (12V9): Clearance grinding
    """

    def __init__(self, mode: AlgorithmMode = AlgorithmMode.RESEARCH,
                 machine_config: MachineConfig = None):
        self.mode = mode
        self.tool: Optional[ToolProfile] = None
        self.wheel: WheelParams = WheelParams()
        self.wheel_profile: Optional[WheelProfile] = None  # Full wheel profile
        self.params: GrindingParams = GrindingParams()
        self.machine: MachineParams = MachineParams()
        self.toolpath: List[PathPoint] = []

        # Multi-wheel support
        self.machine_config: MachineConfig = machine_config or create_default_2wheel_config()
        self.current_wheel_station: int = 1  # Active wheel station
        self.wheel_changes: List[Tuple[int, int]] = []  # (path_index, new_station)

        # Algorithm components
        self.pso: Optional[PSOOptimizer] = None
        self.g93_calc: Optional[InverseTimeFeedCalculator] = None

        logger.info(f"GrindPlanner initialized in {mode.value} mode")
        logger.info(f"Machine config: {self.machine_config.name}, "
                   f"{self.machine_config.num_wheel_stations} wheels")

    def set_tool(self, tool: ToolProfile):
        """Set the tool to grind."""
        self.tool = tool

        # Initialize algorithm components with tool radius
        if self.mode == AlgorithmMode.RESEARCH:
            self.g93_calc = InverseTimeFeedCalculator(tool_radius=tool.diameter / 2)
            self.pso = PSOOptimizer(
                config=PSOConfig(
                    num_particles=self.params.pso_particles,
                    max_iterations=self.params.pso_iterations
                )
            )

        logger.info(f"Tool set: D={tool.diameter}mm, {tool.num_flutes} flutes")

    def set_wheel(self, wheel: WheelParams):
        """Set the grinding wheel (simple params)."""
        self.wheel = wheel
        self.machine.Lw2 = wheel.diameter / 2
        logger.info(f"Wheel set: D={wheel.diameter}mm, type={wheel.wheel_type}")

    def set_wheel_profile(self, profile: WheelProfile):
        """
        Set the grinding wheel from full profile.

        This provides more accurate calculations based on wheel geometry.
        """
        self.wheel_profile = profile
        self.wheel = WheelParams.from_wheel_profile(profile)
        self.machine.Lw2 = profile.get_effective_radius()
        logger.info(f"Wheel profile set: {profile.name}, "
                   f"D={profile.diameter}mm, type={profile.wheel_type}")

    def set_params(self, params: GrindingParams):
        """Set grinding parameters."""
        self.params = params

        # Reinitialize PSO if params changed
        if self.mode == AlgorithmMode.RESEARCH and self.pso:
            self.pso = PSOOptimizer(
                config=PSOConfig(
                    num_particles=params.pso_particles,
                    max_iterations=params.pso_iterations
                )
            )

    def set_machine(self, machine: MachineParams):
        """Set machine geometry parameters."""
        self.machine = machine

    def set_machine_config(self, config: MachineConfig):
        """Set full machine configuration with multiple wheels."""
        self.machine_config = config
        self.machine.L1 = config.L1
        self.machine.B_fixed = config.B_fixed
        logger.info(f"Machine config set: {config.name}")

    def select_wheel_for_operation(self, operation: OperationType) -> Optional[WheelProfile]:
        """
        Select appropriate wheel for an operation.

        Returns the wheel profile and updates current wheel station.
        """
        station = self.machine_config.get_wheel_for_operation(operation)
        if station and station.wheel_profile:
            if station.station_id != self.current_wheel_station:
                # Record wheel change
                self.wheel_changes.append((len(self.toolpath), station.station_id))
                self.current_wheel_station = station.station_id
                logger.info(f"Wheel change: Station {station.station_id} "
                           f"({station.wheel_profile.name}) for {operation.value}")

            self.set_wheel_profile(station.wheel_profile)
            return station.wheel_profile

        logger.warning(f"No wheel configured for operation: {operation.value}")
        return None

    def get_wheel_for_clearance_type(self, clearance_type: str) -> Optional[WheelProfile]:
        """Get wheel for primary or secondary clearance."""
        if clearance_type == "primary":
            return self.select_wheel_for_operation(OperationType.PRIMARY_CLEARANCE)
        elif clearance_type == "secondary":
            return self.select_wheel_for_operation(OperationType.SECONDARY_CLEARANCE)
        return None

    def set_mode(self, mode: AlgorithmMode):
        """Switch algorithm mode."""
        self.mode = mode
        logger.info(f"Algorithm mode changed to: {mode.value}")

        # Reinitialize components if switching to research mode
        if mode == AlgorithmMode.RESEARCH and self.tool:
            self.set_tool(self.tool)

    def generate_endface_path(self) -> List[PathPoint]:
        """
        Generate toolpath for end face grinding.

        Uses research-based algorithm if mode is RESEARCH,
        otherwise falls back to legacy algorithm.

        Returns list of path points.
        """
        if not self.tool:
            logger.error("No tool set")
            return []

        if self.mode == AlgorithmMode.RESEARCH:
            return self._generate_endface_path_research()
        else:
            return self._generate_endface_path_legacy()

    def _generate_endface_path_research(self) -> List[PathPoint]:
        """
        Generate toolpath using research-based algorithm.

        Algorithm from "4-Axis CNC Grinder Kinematics Research":
        1. For each flute, calculate wheel position for clearance angles
        2. Use PSO optimization to fine-tune position (if enabled)
        3. Apply Y-axis compensation for fixed B-axis
        4. Apply smoothing and adaptive discretization
        5. Calculate G93 inverse time F values
        """
        logger.info("Generating end face path (RESEARCH mode)")
        self.toolpath = []

        axis_points: List[AxisPoint] = []

        # Start at safe position
        axis_points.append(AxisPoint(
            x=self.params.safe_x,
            y=0,
            z=self.params.safe_z,
            a=0
        ))

        # Generate path for each flute
        for flute in range(self.tool.num_flutes):
            flute_path = self._generate_flute_path_research(flute)
            axis_points.extend(flute_path)

        # Return to safe position
        axis_points.append(AxisPoint(
            x=self.params.safe_x,
            y=0,
            z=self.params.safe_z,
            a=0
        ))

        logger.info(f"Generated {len(axis_points)} raw path points")

        # Apply smoothing if enabled
        if self.params.smoothing_enabled and len(axis_points) > 4:
            axis_points = calculate_akima_spline(axis_points,
                                                 num_output=len(axis_points) * 2)
            logger.info(f"After smoothing: {len(axis_points)} points")

        # Apply adaptive discretization if enabled
        if self.params.adaptive_enabled:
            axis_points = adaptive_discretization(axis_points)
            logger.info(f"After adaptive discretization: {len(axis_points)} points")

        # Convert to PathPoints and calculate G93 F values
        self.toolpath = self._convert_to_path_points(axis_points)

        logger.info(f"Final toolpath: {len(self.toolpath)} points")
        return self.toolpath

    def _generate_flute_path_research(self, flute_index: int) -> List[AxisPoint]:
        """Generate path for a single flute using research algorithm."""
        path = []

        # Get flute angle
        if self.tool.flute_positions and len(self.tool.flute_positions) > flute_index:
            flute_angle = self.tool.flute_positions[flute_index]
        else:
            flute_angle = flute_index * (360.0 / self.tool.num_flutes)

        # Index to flute position (rapid move)
        path.append(AxisPoint(
            x=self.params.safe_x,
            y=0,
            z=self.params.safe_z,
            a=flute_angle
        ))

        # Select wheel for primary clearance (12V9)
        self.get_wheel_for_clearance_type("primary")

        # Primary clearance grinding
        primary_path = self._grind_clearance_research(
            flute_angle=flute_angle,
            clearance_angle=self.tool.primary_clearance,
            start_r=0.0,
            end_r=self.tool.primary_land_width,
            name="primary"
        )
        path.extend(primary_path)

        # Retract after primary
        if primary_path:
            path.append(AxisPoint(
                x=primary_path[-1].x,
                y=primary_path[-1].y,
                z=self.params.safe_z,
                a=flute_angle
            ))

        # Select wheel for secondary clearance (same 12V9, no change needed)
        self.get_wheel_for_clearance_type("secondary")

        # Secondary clearance grinding
        secondary_path = self._grind_clearance_research(
            flute_angle=flute_angle,
            clearance_angle=self.tool.secondary_clearance,
            start_r=self.tool.primary_land_width,
            end_r=self.tool.diameter / 2,
            name="secondary"
        )
        path.extend(secondary_path)

        # Retract after secondary
        if secondary_path:
            path.append(AxisPoint(
                x=secondary_path[-1].x,
                y=secondary_path[-1].y,
                z=self.params.safe_z,
                a=flute_angle
            ))

        # Spark-out passes
        for spark in range(self.params.spark_out_passes):
            path.extend(primary_path)
            path.extend(secondary_path)

        return path

    def _grind_clearance_research(self, flute_angle: float, clearance_angle: float,
                                   start_r: float, end_r: float, name: str) -> List[AxisPoint]:
        """
        Generate path for grinding clearance using research algorithm.

        Uses wheel profile for accurate position calculation based on wheel type.

        Key formulas from research papers:
        - Wheel position depends on wheel_type (1A1, 12V9, 11V9, etc.)
        - Machine coordinates via inverse kinematics
        """
        path = []

        # Discretize radial positions
        num_steps = max(5, int((end_r - start_r) / 0.5))  # 0.5mm steps
        radial_positions = np.linspace(start_r, end_r, num_steps)

        B_rad = math.radians(self.machine.B_fixed)

        for r in radial_positions:
            # Use wheel profile for accurate position calculation if available
            if self.wheel_profile:
                x_offset, y_offset_calc, z_offset = calculate_wheel_position_for_clearance(
                    self.wheel_profile,
                    clearance_angle,
                    r,
                    self.tool.diameter
                )
            else:
                # Fallback to simple calculation based on wheel type
                Rw = self.wheel.diameter / 2
                alpha = math.radians(clearance_angle)
                wheel_alpha = math.radians(self.wheel.angle)

                if self.wheel.wheel_type == "1A1":
                    # Flat wheel
                    z_offset = Rw * math.cos(alpha)
                    x_offset = r + Rw * math.sin(alpha)
                elif self.wheel.wheel_type == "12V9":
                    # Dish wheel - uses angled face
                    z_offset = Rw * math.cos(alpha) * math.cos(wheel_alpha)
                    x_offset = r + Rw * math.sin(alpha)
                elif self.wheel.wheel_type in ["11V9", "6A2"]:
                    # Cup wheel
                    z_offset = Rw * math.cos(alpha)
                    x_offset = r + Rw * math.sin(alpha)
                else:
                    # Default to flat wheel behavior
                    z_offset = Rw * math.cos(alpha)
                    x_offset = r + Rw * math.sin(alpha)

                # Apply edge radius compensation
                if self.wheel.edge_radius > 0:
                    edge_comp = self.wheel.edge_radius * (1 - math.cos(alpha))
                    z_offset += edge_comp

                y_offset_calc = 0.0

            # Y offset - use PSO optimization if enabled, otherwise use calculated
            y_offset = y_offset_calc
            if self.params.use_pso and self.pso:
                y_offset = self._optimize_y_offset(r, clearance_angle, flute_angle)

            # Apply inverse kinematics
            mach_x = self.machine.L1 + self.machine.Lw2 * math.cos(B_rad) - x_offset
            mach_y = y_offset
            mach_z = z_offset + self.machine.Lw2 * math.sin(B_rad)
            mach_a = flute_angle

            path.append(AxisPoint(x=mach_x, y=mach_y, z=mach_z, a=mach_a))

        return path

    def _optimize_y_offset(self, radial_pos: float, clearance_angle: float,
                           flute_angle: float) -> float:
        """
        Use PSO to optimize Y offset for best grinding result.

        The Y-axis acts as a "pseudo-orientation" variable to compensate
        for the fixed B-axis (the "missing 5th axis" in 4-axis grinding).

        This is a simplified version - full implementation would include
        profile matching and collision detection.
        """
        # For now, return a small optimization based on geometry
        # Full PSO would optimize against target profile

        # Simple heuristic: adjust Y based on clearance angle
        # Larger clearance angles may need Y compensation
        alpha = math.radians(clearance_angle)
        y_compensation = radial_pos * math.tan(alpha) * 0.1  # 10% compensation factor

        return y_compensation

    def _convert_to_path_points(self, axis_points: List[AxisPoint]) -> List[PathPoint]:
        """Convert AxisPoints to PathPoints with G93 F values."""
        if len(axis_points) < 2:
            return [PathPoint.from_axis_point(ap, is_rapid=True) for ap in axis_points]

        path_points = []

        # First point is rapid
        path_points.append(PathPoint.from_axis_point(
            axis_points[0],
            is_rapid=True,
            comment="Start position"
        ))

        # Calculate F values for subsequent points
        for i in range(1, len(axis_points)):
            p1 = axis_points[i-1]
            p2 = axis_points[i]

            # Check if this should be a rapid move (large Z change to safe_z)
            is_rapid = abs(p2.z - self.params.safe_z) < 0.1

            if is_rapid:
                path_points.append(PathPoint.from_axis_point(p2, is_rapid=True))
            else:
                # Calculate G93 F value if enabled
                f_value = 0.0
                if self.params.use_g93 and self.g93_calc:
                    f_value = self.g93_calc.calculate_f_value(
                        p1, p2, self.params.feed_rate
                    )

                pp = PathPoint.from_axis_point(p2, feed_rate=self.params.feed_rate)
                pp.f_inverse_time = f_value
                path_points.append(pp)

        return path_points

    def _generate_endface_path_legacy(self) -> List[PathPoint]:
        """
        Generate toolpath using legacy (simple geometry) algorithm.
        Kept for backward compatibility.
        """
        logger.info("Generating end face path (LEGACY mode)")
        self.toolpath = []

        # Initial position
        self.toolpath.append(PathPoint(
            x=0, y=0, z=self.params.safe_z, a=0,
            is_rapid=True, comment="Move to safe Z"
        ))

        # Generate path for each flute
        for flute in range(self.tool.num_flutes):
            flute_path = self._generate_flute_path_legacy(flute)
            self.toolpath.extend(flute_path)

        # Return to home
        self.toolpath.append(PathPoint(
            x=0, y=0, z=self.params.safe_z, a=0,
            is_rapid=True, comment="Return home"
        ))

        logger.info(f"Generated {len(self.toolpath)} path points")
        return self.toolpath

    def _generate_flute_path_legacy(self, flute_index: int) -> List[PathPoint]:
        """Generate path for a single flute (legacy algorithm)."""
        path = []

        # Calculate flute angle
        if self.tool.flute_positions and len(self.tool.flute_positions) > flute_index:
            flute_angle = self.tool.flute_positions[flute_index]
        else:
            flute_angle = flute_index * (360.0 / self.tool.num_flutes)

        # Index to flute
        path.append(PathPoint(
            x=0, y=0, z=self.params.safe_z, a=flute_angle,
            is_rapid=True, comment=f"Index to flute {flute_index + 1}"
        ))

        # Primary clearance
        primary_path = self._grind_clearance_legacy(
            flute_angle,
            self.tool.primary_clearance,
            self.tool.primary_land_width,
            "primary"
        )
        path.extend(primary_path)

        # Secondary clearance
        secondary_path = self._grind_clearance_legacy(
            flute_angle,
            self.tool.secondary_clearance,
            self.tool.diameter / 2 - self.tool.primary_land_width,
            "secondary"
        )
        path.extend(secondary_path)

        # Retract
        path.append(PathPoint(
            x=path[-1].x, y=path[-1].y, z=self.params.safe_z, a=flute_angle,
            is_rapid=True, comment="Retract"
        ))

        return path

    def _grind_clearance_legacy(self, flute_angle: float, clearance_angle: float,
                                width: float, name: str) -> List[PathPoint]:
        """Generate path for grinding a clearance facet (legacy algorithm)."""
        path = []

        # Calculate wheel position
        tool_radius = self.tool.diameter / 2
        wheel_radius = self.wheel.diameter / 2

        alpha_rad = math.radians(clearance_angle)
        flute_rad = math.radians(flute_angle)

        # Wheel center position
        offset_z = wheel_radius * math.cos(alpha_rad)
        offset_r = wheel_radius * math.sin(alpha_rad)

        x_pos = tool_radius * math.cos(flute_rad) + offset_r * math.cos(flute_rad)
        y_pos = tool_radius * math.sin(flute_rad) + offset_r * math.sin(flute_rad)
        z_pos = offset_z

        # Approach
        path.append(PathPoint(
            x=x_pos, y=y_pos, z=self.params.safe_z, a=flute_angle,
            is_rapid=True, comment=f"Approach {name} clearance"
        ))

        # Plunge
        path.append(PathPoint(
            x=x_pos, y=y_pos, z=z_pos, a=flute_angle,
            feed_rate=self.params.plunge_rate, comment=f"Plunge for {name}"
        ))

        # Grind across land
        end_x = x_pos + width * math.cos(flute_rad)
        end_y = y_pos + width * math.sin(flute_rad)

        path.append(PathPoint(
            x=end_x, y=end_y, z=z_pos, a=flute_angle,
            feed_rate=self.params.feed_rate, comment=f"Grind {name} clearance"
        ))

        # Spark-out passes
        for i in range(self.params.spark_out_passes):
            path.append(PathPoint(
                x=x_pos, y=y_pos, z=z_pos, a=flute_angle,
                feed_rate=self.params.feed_rate, comment=f"Spark-out {i+1}"
            ))
            path.append(PathPoint(
                x=end_x, y=end_y, z=z_pos, a=flute_angle,
                feed_rate=self.params.feed_rate
            ))

        return path

    def estimate_time(self, rapid_rate: float = 5000.0) -> float:
        """
        Estimate total machining time.

        For RESEARCH mode with G93, uses the inverse time values.
        For LEGACY mode, calculates from feed rates.

        Returns time in seconds.
        """
        total_time = 0.0

        for i in range(1, len(self.toolpath)):
            prev = self.toolpath[i - 1]
            curr = self.toolpath[i]

            if curr.is_rapid:
                # Rapid move - calculate from distance
                dx = curr.x - prev.x
                dy = curr.y - prev.y
                dz = curr.z - prev.z
                dist = math.sqrt(dx*dx + dy*dy + dz*dz)
                if rapid_rate > 0:
                    total_time += (dist / rapid_rate) * 60.0
            else:
                # Feed move
                if self.params.use_g93 and curr.f_inverse_time > 0:
                    # G93 mode: F is inverse time (1/min)
                    # Time = 1 / F (in minutes)
                    total_time += (1.0 / curr.f_inverse_time) * 60.0
                else:
                    # Standard mode: F is feed rate (mm/min)
                    dx = curr.x - prev.x
                    dy = curr.y - prev.y
                    dz = curr.z - prev.z
                    dist = math.sqrt(dx*dx + dy*dy + dz*dz)
                    rate = curr.feed_rate if curr.feed_rate > 0 else self.params.feed_rate
                    if rate > 0:
                        total_time += (dist / rate) * 60.0

        return total_time

    def get_gcode_feed_string(self, point: PathPoint) -> str:
        """
        Get the appropriate feed rate string for G-code output.

        Returns F value string based on mode (G93 or G94).
        """
        if self.params.use_g93 and point.f_inverse_time > 0:
            return f"F{point.f_inverse_time:.3f}"
        elif point.feed_rate > 0:
            return f"F{point.feed_rate:.1f}"
        return ""
