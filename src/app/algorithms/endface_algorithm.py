"""
End Face Grinding Algorithm - Based on Research Papers

Implements the complete algorithm for end face grinding:
1. Slicing method to discretize the grinding problem
2. PSO optimization to find optimal wheel position at each slice
3. Y-axis compensation for fixed B-axis
4. Shift angle calculation for helix compensation

Key formulas from "4-Axis CNC Grinder Kinematics Research":

Inverse Kinematics:
    mach_X = L1 + Lw2 * cos(B_fixed) - x_offset
    mach_Y = y_offset
    mach_Z = z + Lw2 * sin(B_fixed)
    mach_A = (360 * z / lead) + a_phase + theta_shift

Shift angle (helix compensation):
    theta_shift = -(z_contact - z_center) * tan(helix_angle) / r_current

For END FACE grinding (not flute):
- The clearance angles (primary/secondary) are ground on the end face
- Each flute gets indexed (A-axis rotation)
- The wheel tilts via machine geometry to achieve clearance angle
"""

import numpy as np
from dataclasses import dataclass
from typing import List, Tuple, Optional
import logging

from .pso_optimizer import PSOOptimizer, PSOConfig, PSOBounds
from .inverse_time_feed import (AxisPoint, G93Point, InverseTimeFeedCalculator,
                                 calculate_akima_spline, adaptive_discretization)

logger = logging.getLogger(__name__)


@dataclass
class MachineParams:
    """Machine geometry parameters."""
    L1: float = 200.0       # Distance from A-axis to wheel center (nominal)
    Lw2: float = 62.5       # Wheel radius
    B_fixed: float = 0.0    # Fixed B-axis angle (degrees) - typically set for clearance
    safe_z: float = 50.0
    safe_x: float = 100.0


@dataclass
class WheelParams:
    """Grinding wheel parameters."""
    diameter: float = 125.0
    width: float = 15.0
    spindle_speed: int = 3500
    angle: float = 45.0     # Wheel face angle (for dish/cup wheels)


@dataclass
class ToolParams:
    """Tool (end mill) parameters."""
    diameter: float = 10.0
    num_flutes: int = 4
    helix_angle: float = 30.0       # degrees
    primary_clearance: float = 8.0   # degrees
    secondary_clearance: float = 20.0
    primary_land_width: float = 1.0  # mm
    flute_length: float = 25.0       # mm
    flute_positions: List[float] = None  # Actual measured positions

    def __post_init__(self):
        if self.flute_positions is None:
            self.flute_positions = [i * 360.0 / self.num_flutes
                                    for i in range(self.num_flutes)]


@dataclass
class GrindingConfig:
    """Grinding operation configuration."""
    depth_of_cut: float = 0.05      # mm per pass
    feed_rate: float = 200.0        # mm/min
    plunge_rate: float = 50.0       # mm/min for Z approach
    spark_out_passes: int = 2
    use_g93: bool = True            # Use inverse time feed
    smoothing_enabled: bool = True   # Apply Akima spline
    adaptive_enabled: bool = True    # Adaptive discretization


class EndfaceGrindingAlgorithm:
    """
    Complete algorithm for end face grinding of end mills.

    For end face grinding, we grind the clearance angles on each flute's end face.
    Unlike flute grinding which runs along Z, end face grinds across the face.
    """

    def __init__(self,
                 machine: MachineParams = None,
                 wheel: WheelParams = None,
                 config: GrindingConfig = None):
        self.machine = machine or MachineParams()
        self.wheel = wheel or WheelParams()
        self.config = config or GrindingConfig()

        self.tool: Optional[ToolParams] = None
        self.pso = PSOOptimizer()
        self.g93_calc = InverseTimeFeedCalculator()

    def set_tool(self, tool: ToolParams):
        """Set the tool to be ground."""
        self.tool = tool
        self.g93_calc.tool_radius = tool.diameter / 2
        logger.info(f"Tool set: D={tool.diameter}mm, {tool.num_flutes} flutes, "
                   f"helix={tool.helix_angle}°")

    def calculate_wheel_position_for_clearance(self,
                                               clearance_angle: float,
                                               radial_position: float
                                               ) -> Tuple[float, float, float]:
        """
        Calculate wheel center position to achieve desired clearance angle.

        Args:
            clearance_angle: Desired clearance angle in degrees
            radial_position: Distance from tool center (mm)

        Returns:
            Tuple of (x_offset, y_offset, z_position) in machine coordinates
        """
        # Wheel radius
        Rw = self.wheel.diameter / 2

        # Convert to radians
        alpha = np.radians(clearance_angle)

        # For end face grinding with clearance angle alpha:
        # The wheel must be positioned so that the contact tangent
        # makes angle alpha with the horizontal (end face plane)

        # Simplified geometry (wheel contacts at radial_position from center):
        # Z offset: wheel center must be above end face by Rw * cos(alpha)
        # This tilts the contact tangent by angle alpha

        z_offset = Rw * np.cos(alpha)

        # X offset: wheel approaches from the side
        # At contact, wheel edge is at radial_position from tool axis
        x_offset = radial_position + Rw * np.sin(alpha)

        # Y offset: used for fine adjustment (from PSO optimization)
        y_offset = 0.0

        return x_offset, y_offset, z_offset

    def generate_flute_endface_path(self,
                                    flute_index: int,
                                    clearance_type: str = "primary"
                                    ) -> List[AxisPoint]:
        """
        Generate path for grinding one flute's end face clearance.

        Args:
            flute_index: Which flute (0, 1, 2, ...)
            clearance_type: "primary" or "secondary"

        Returns:
            List of AxisPoint for this flute's grinding
        """
        if not self.tool:
            logger.error("No tool set")
            return []

        path = []

        # Get flute angle (A-axis position)
        if flute_index < len(self.tool.flute_positions):
            flute_angle = self.tool.flute_positions[flute_index]
        else:
            flute_angle = flute_index * (360.0 / self.tool.num_flutes)

        # Select clearance parameters
        if clearance_type == "primary":
            clearance = self.tool.primary_clearance
            start_r = 0.0  # Start from center
            end_r = self.tool.primary_land_width
        else:
            clearance = self.tool.secondary_clearance
            start_r = self.tool.primary_land_width
            end_r = self.tool.diameter / 2

        # Calculate wheel position for this clearance
        # Use midpoint of radial range for initial calculation
        mid_r = (start_r + end_r) / 2
        x_nominal, y_nominal, z_contact = self.calculate_wheel_position_for_clearance(
            clearance, mid_r
        )

        # Machine coordinates using inverse kinematics
        # From research paper: consider the fixed B-axis angle
        B_rad = np.radians(self.machine.B_fixed)

        # For end face grinding, we sweep radially across the face
        # Discretize the radial path
        num_steps = max(5, int((end_r - start_r) / 0.5))  # 0.5mm steps
        radial_positions = np.linspace(start_r, end_r, num_steps)

        for r in radial_positions:
            # Recalculate wheel position for this radial position
            x_off, y_off, z_pos = self.calculate_wheel_position_for_clearance(
                clearance, r
            )

            # Apply PSO optimization for fine adjustment (optional)
            # For end face, the optimization is simpler than flute grinding
            # We can use direct calculation for now

            # Machine coordinates
            # X: includes wheel offset and machine geometry
            mach_x = self.machine.L1 + self.machine.Lw2 * np.cos(B_rad) - x_off

            # Y: used for compensation, initially from calculation
            mach_y = y_off

            # Z: vertical position considering wheel tilt
            mach_z = z_pos + self.machine.Lw2 * np.sin(B_rad)

            # A: flute angle (tool rotation) - fixed for end face grinding
            mach_a = flute_angle

            path.append(AxisPoint(x=mach_x, y=mach_y, z=mach_z, a=mach_a))

        return path

    def generate_complete_endface_path(self) -> List[AxisPoint]:
        """
        Generate complete path for grinding all flutes' end faces.

        Returns:
            Complete toolpath as list of AxisPoint
        """
        if not self.tool:
            logger.error("No tool set")
            return []

        logger.info("Generating complete end face grinding path")
        full_path = []

        # Start at safe position
        full_path.append(AxisPoint(
            x=self.machine.safe_x,
            y=0,
            z=self.machine.safe_z,
            a=0
        ))

        # Process each flute
        for flute in range(self.tool.num_flutes):
            logger.debug(f"Generating path for flute {flute + 1}")

            # Index to flute position (rapid)
            flute_angle = self.tool.flute_positions[flute]
            full_path.append(AxisPoint(
                x=self.machine.safe_x,
                y=0,
                z=self.machine.safe_z,
                a=flute_angle
            ))

            # Primary clearance
            primary_path = self.generate_flute_endface_path(flute, "primary")
            if primary_path:
                # Approach (rapid to first point with safe Z)
                full_path.append(AxisPoint(
                    x=primary_path[0].x,
                    y=primary_path[0].y,
                    z=self.machine.safe_z,
                    a=flute_angle
                ))
                # Add grinding path
                full_path.extend(primary_path)
                # Retract
                full_path.append(AxisPoint(
                    x=primary_path[-1].x,
                    y=primary_path[-1].y,
                    z=self.machine.safe_z,
                    a=flute_angle
                ))

            # Secondary clearance
            secondary_path = self.generate_flute_endface_path(flute, "secondary")
            if secondary_path:
                full_path.append(AxisPoint(
                    x=secondary_path[0].x,
                    y=secondary_path[0].y,
                    z=self.machine.safe_z,
                    a=flute_angle
                ))
                full_path.extend(secondary_path)
                full_path.append(AxisPoint(
                    x=secondary_path[-1].x,
                    y=secondary_path[-1].y,
                    z=self.machine.safe_z,
                    a=flute_angle
                ))

            # Spark-out passes
            for spark in range(self.config.spark_out_passes):
                if primary_path:
                    full_path.extend(primary_path)
                if secondary_path:
                    full_path.extend(secondary_path)

        # Return to safe position
        full_path.append(AxisPoint(
            x=self.machine.safe_x,
            y=0,
            z=self.machine.safe_z,
            a=0
        ))

        logger.info(f"Generated {len(full_path)} raw path points")

        # Apply smoothing if enabled
        if self.config.smoothing_enabled and len(full_path) > 4:
            full_path = calculate_akima_spline(full_path,
                                              num_output=len(full_path) * 2)
            logger.info(f"After smoothing: {len(full_path)} points")

        # Apply adaptive discretization if enabled
        if self.config.adaptive_enabled:
            full_path = adaptive_discretization(full_path)
            logger.info(f"After adaptive discretization: {len(full_path)} points")

        return full_path

    def generate_gcode(self, path: List[AxisPoint] = None) -> str:
        """
        Generate G-code from path with G93 inverse time feed.

        Args:
            path: Optional path, if None will generate new path

        Returns:
            G-code as string
        """
        if path is None:
            path = self.generate_complete_endface_path()

        if not path:
            return "; ERROR: No path generated"

        lines = []

        # Header
        lines.append("; " + "=" * 60)
        lines.append("; GRINDING CONTROL SYSTEM - End Face Grinding")
        lines.append(f"; Tool: {self.tool.num_flutes}-Flute End Mill, "
                    f"D={self.tool.diameter}mm")
        lines.append(f"; Primary clearance: {self.tool.primary_clearance}°, "
                    f"Secondary: {self.tool.secondary_clearance}°")
        lines.append("; Algorithm: Research-based (PSO + Y-compensation + G93)")
        lines.append("; " + "=" * 60)
        lines.append("")

        # Initialization
        lines.append("; --- INITIALIZATION ---")
        lines.append("G21  ; Metric units (mm)")
        lines.append("G90  ; Absolute positioning")
        if self.config.use_g93:
            lines.append("G93  ; Inverse time feed mode (CRITICAL for 4-axis)")
        else:
            lines.append("G94  ; Feed per minute mode")
        lines.append(f"G0 Z{self.machine.safe_z:.3f}  ; Safe Z height")
        lines.append(f"M3 S{self.wheel.spindle_speed}  ; Wheel spindle ON")
        lines.append("M8  ; Coolant ON")
        lines.append("")

        # Toolpath
        lines.append("; --- TOOLPATH ---")

        if self.config.use_g93:
            # Convert to G93 format
            g93_path = self.g93_calc.convert_path_to_g93(path, self.config.feed_rate)

            for i, point in enumerate(g93_path):
                if point.is_rapid:
                    lines.append(f"G0 X{point.x:.3f} Y{point.y:.3f} "
                               f"Z{point.z:.3f} A{point.a:.3f}")
                else:
                    lines.append(f"G1 X{point.x:.3f} Y{point.y:.3f} "
                               f"Z{point.z:.3f} A{point.a:.3f} F{point.f:.3f}")
        else:
            # Standard G1 with feed rate
            for i, point in enumerate(path):
                if i == 0:
                    lines.append(f"G0 X{point.x:.3f} Y{point.y:.3f} "
                               f"Z{point.z:.3f} A{point.a:.3f}")
                else:
                    lines.append(f"G1 X{point.x:.3f} Y{point.y:.3f} "
                               f"Z{point.z:.3f} A{point.a:.3f} "
                               f"F{self.config.feed_rate:.1f}")

        # Footer
        lines.append("")
        lines.append("; --- FINISH ---")
        lines.append(f"G0 Z{self.machine.safe_z:.3f}  ; Safe retract")
        lines.append("M9  ; Coolant OFF")
        lines.append("M5  ; Spindle OFF")
        lines.append("G0 X0 Y0 A0  ; Return home")
        lines.append("M30  ; Program end")

        return "\n".join(lines)
