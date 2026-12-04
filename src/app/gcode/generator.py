"""
G-code Generator - Generate G-code from toolpath

Supports both G94 (feed per minute) and G93 (inverse time feed) modes.
G93 is essential for 4-axis simultaneous grinding operations.

Research source: "4-Axis CNC Post-Processor Development"
"""

import logging
from datetime import datetime
from typing import List, Optional
from pathlib import Path

from ..managers.grind_planner import PathPoint, GrindPlanner, AlgorithmMode
from ..managers.tool_manager import ToolProfile

logger = logging.getLogger(__name__)


class GCodeGenerator:
    """Generate G-code from toolpath."""

    def __init__(self, use_g93: bool = True):
        """
        Initialize generator.

        Args:
            use_g93: If True, use G93 inverse time feed mode (recommended for 4-axis)
        """
        self.lines: List[str] = []
        self.line_number = 10
        self.use_line_numbers = True
        self.decimal_places = 3

        # Machine settings
        self.safe_z = 50.0
        self.spindle_speed = 3500
        self.coolant_enabled = True

        # Feed mode
        self.use_g93 = use_g93

    def reset(self):
        """Reset generator state."""
        self.lines = []
        self.line_number = 10

    def _format_value(self, value: float) -> str:
        """Format a numeric value."""
        return f"{value:.{self.decimal_places}f}"

    def _add_line(self, code: str, comment: str = ""):
        """Add a line of G-code."""
        if self.use_line_numbers:
            line = f"N{self.line_number} {code}"
            self.line_number += 10
        else:
            line = code

        if comment:
            line += f"  ; {comment}"

        self.lines.append(line)

    def _add_comment(self, comment: str):
        """Add a comment line."""
        self.lines.append(f"; {comment}")

    def _add_blank(self):
        """Add a blank line."""
        self.lines.append("")

    def generate_header(self, tool: Optional[ToolProfile] = None,
                       operation: str = "End Face Grinding"):
        """Generate G-code header."""
        self._add_comment("=" * 60)
        self._add_comment("GRINDING CONTROL SYSTEM - Generated G-code")
        if tool:
            self._add_comment(f"Tool: {tool.num_flutes}-Flute End Mill, D={tool.diameter}mm")
            self._add_comment(f"Primary clearance: {tool.primary_clearance} deg")
            self._add_comment(f"Secondary clearance: {tool.secondary_clearance} deg")
        self._add_comment(f"Operation: {operation}")
        self._add_comment(f"Feed mode: {'G93 Inverse Time' if self.use_g93 else 'G94 Feed/min'}")
        self._add_comment(f"Generated: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}")
        if self.use_g93:
            self._add_comment("Algorithm: Research-based (PSO + Y-compensation + G93)")
        self._add_comment("=" * 60)
        self._add_blank()

    def generate_init(self):
        """Generate initialization code."""
        self._add_comment("--- INITIALIZATION ---")
        self._add_line("G21", "Metric units (mm)")
        self._add_line("G90", "Absolute positioning")

        if self.use_g93:
            self._add_line("G93", "Inverse time feed mode (CRITICAL for 4-axis)")
        else:
            self._add_line("G94", "Feed per minute mode")

        self._add_line("G17", "XY plane")
        self._add_line(f"G0 Z{self._format_value(self.safe_z)}", "Safe Z")
        self._add_line(f"M3 S{self.spindle_speed}", "Spindle ON")
        if self.coolant_enabled:
            self._add_line("M8", "Coolant ON")
        self._add_blank()

    def generate_footer(self):
        """Generate footer/shutdown code."""
        self._add_blank()
        self._add_comment("--- FINISH ---")
        self._add_line(f"G0 Z{self._format_value(self.safe_z)}", "Safe retract")
        if self.coolant_enabled:
            self._add_line("M9", "Coolant OFF")
        self._add_line("M5", "Spindle OFF")
        self._add_line("G0 X0 Y0 A0", "Return home")
        self._add_line("M30", "Program end")

    def generate_path(self, path: List[PathPoint], planner: Optional[GrindPlanner] = None):
        """
        Generate G-code for a toolpath.

        Args:
            path: List of PathPoints
            planner: Optional GrindPlanner for accessing feed string helper
        """
        self._add_comment("--- TOOLPATH ---")

        current_feed = 0.0
        wheel_change_indices = {}

        # Build wheel change lookup if planner has wheel changes
        if planner and hasattr(planner, 'wheel_changes'):
            for path_idx, station_id in planner.wheel_changes:
                wheel_change_indices[path_idx] = station_id

        for i, point in enumerate(path):
            # Check for wheel change at this point
            if i in wheel_change_indices:
                station_id = wheel_change_indices[i]
                self._generate_wheel_change(station_id, planner)

            # Build coordinate string
            coords = []
            coords.append(f"X{self._format_value(point.x)}")
            coords.append(f"Y{self._format_value(point.y)}")
            coords.append(f"Z{self._format_value(point.z)}")
            coords.append(f"A{self._format_value(point.a)}")
            coord_str = " ".join(coords)

            if point.is_rapid:
                self._add_line(f"G0 {coord_str}", point.comment)
            else:
                # Get feed rate string
                if self.use_g93 and point.f_inverse_time > 0:
                    # G93 mode: always include F value (required for each move)
                    feed_str = f" F{self._format_value(point.f_inverse_time)}"
                    coord_str += feed_str
                elif planner:
                    # Use planner's helper method
                    feed_str = planner.get_gcode_feed_string(point)
                    if feed_str:
                        coord_str += f" {feed_str}"
                else:
                    # Standard G94 mode: include F if changed
                    if point.feed_rate != current_feed and point.feed_rate > 0:
                        coord_str += f" F{self._format_value(point.feed_rate)}"
                        current_feed = point.feed_rate

                self._add_line(f"G1 {coord_str}", point.comment)

    def _generate_wheel_change(self, station_id: int, planner: Optional[GrindPlanner] = None):
        """
        Generate G-code for wheel change.

        For manual wheel change: Pause and prompt operator
        For automatic: Use wheel changer M-codes
        """
        self._add_blank()
        self._add_comment(f"--- WHEEL CHANGE: Station {station_id} ---")

        # Get wheel info if planner available
        wheel_name = f"Station {station_id}"
        wheel_rpm = self.spindle_speed

        if planner and planner.machine_config:
            station = None
            for s in planner.machine_config.wheel_stations:
                if s.station_id == station_id:
                    station = s
                    break

            if station and station.wheel_profile:
                wheel_name = station.wheel_profile.name
                wheel_rpm = station.wheel_profile.recommended_rpm

            # Check wheel change method
            change_method = planner.machine_config.wheel_change_method

            if change_method == "manual":
                # Manual wheel change - pause for operator
                self._add_comment(f"Change to: {wheel_name}")
                self._add_line("M5", "Spindle OFF")
                self._add_line(f"G0 Z{self._format_value(self.safe_z)}", "Safe retract")

                # Move to wheel change position
                if planner.machine_config.wheel_change_position:
                    pos = planner.machine_config.wheel_change_position
                    self._add_line(f"G0 X{pos.get('X', 0):.3f} Y{pos.get('Y', 0):.3f}",
                                  "Wheel change position")

                self._add_line("M0", f"PAUSE - Change wheel to: {wheel_name}")
                self._add_line(f"M3 S{wheel_rpm}", f"Spindle ON - {wheel_name}")

            elif change_method == "automatic":
                # Automatic wheel changer (example M-codes)
                self._add_line("M5", "Spindle OFF")
                self._add_line(f"G0 Z{self._format_value(self.safe_z)}", "Safe retract")
                self._add_line(f"M6 T{station_id}", f"Auto change to {wheel_name}")
                self._add_line(f"M3 S{wheel_rpm}", "Spindle ON")

            elif change_method == "wheel_pack":
                # Wheel pack - just change spindle speed
                self._add_comment(f"Select wheel {station_id} on pack: {wheel_name}")
                self._add_line(f"M3 S{wheel_rpm}", f"Adjust speed for {wheel_name}")

        self._add_blank()

    def generate(self, path: List[PathPoint],
                tool: Optional[ToolProfile] = None,
                planner: Optional[GrindPlanner] = None) -> str:
        """
        Generate complete G-code program.

        Args:
            path: List of PathPoints
            tool: Optional tool profile for header info
            planner: Optional GrindPlanner for accessing settings

        Returns the G-code as a string.
        """
        self.reset()

        # Update settings from planner if available
        if planner:
            self.use_g93 = planner.params.use_g93
            self.safe_z = planner.params.safe_z
            if planner.wheel:
                self.spindle_speed = planner.wheel.spindle_speed
            self.coolant_enabled = planner.params.coolant_on

        self.generate_header(tool)
        self.generate_init()
        self.generate_path(path, planner)
        self.generate_footer()

        return "\n".join(self.lines)

    def generate_from_planner(self, planner: GrindPlanner) -> str:
        """
        Generate G-code directly from a GrindPlanner.

        Automatically uses the planner's tool, path, and settings.
        """
        if not planner.toolpath:
            logger.warning("Planner has no toolpath, generating new one")
            planner.generate_endface_path()

        return self.generate(
            path=planner.toolpath,
            tool=planner.tool,
            planner=planner
        )

    def save(self, filepath: Path, path: List[PathPoint],
            tool: Optional[ToolProfile] = None,
            planner: Optional[GrindPlanner] = None):
        """Generate and save G-code to file."""
        gcode = self.generate(path, tool, planner)

        with open(filepath, 'w') as f:
            f.write(gcode)

        logger.info(f"G-code saved to {filepath}")

    def save_from_planner(self, filepath: Path, planner: GrindPlanner):
        """Generate and save G-code from a planner."""
        gcode = self.generate_from_planner(planner)

        with open(filepath, 'w') as f:
            f.write(gcode)

        logger.info(f"G-code saved to {filepath}")
        return filepath
