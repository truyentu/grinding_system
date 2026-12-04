"""
Probe Manager - Handle touch probe operations
"""

import logging
from dataclasses import dataclass
from typing import Optional, List, Callable

logger = logging.getLogger(__name__)


@dataclass
class ProbeResult:
    """Result of a probing operation."""
    success: bool
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    a: float = 0.0
    error_message: str = ""


@dataclass
class ProbeConfig:
    """Probe configuration."""
    position_x: float = 100.0
    position_y: float = 0.0
    position_z: float = 50.0
    diameter: float = 4.0
    feed_rate: float = 100.0
    search_distance: float = 50.0


class ProbeManager:
    """Manage probing operations."""

    def __init__(self, config: ProbeConfig = None):
        self.config = config or ProbeConfig()
        self._gcode_sender: Optional[Callable] = None
        self._position_reader: Optional[Callable] = None

    def set_gcode_sender(self, sender: Callable[[str], bool]):
        """Set the G-code sender function."""
        self._gcode_sender = sender

    def set_position_reader(self, reader: Callable[[], tuple]):
        """Set the position reader function."""
        self._position_reader = reader

    def _send_gcode(self, code: str) -> bool:
        """Send G-code command."""
        if self._gcode_sender:
            logger.debug(f"Sending: {code}")
            return self._gcode_sender(code)
        else:
            logger.warning("No G-code sender configured")
            return False

    def _get_position(self) -> tuple:
        """Get current machine position."""
        if self._position_reader:
            return self._position_reader()
        return (0.0, 0.0, 0.0, 0.0)

    def probe_tool_length(self) -> ProbeResult:
        """
        Probe tool length.

        Moves to probe position and probes down to find tool tip.
        Returns the measured tool length.
        """
        logger.info("Starting tool length probing")

        # Move to probe XY position
        self._send_gcode(f"G0 X{self.config.position_x} Y{self.config.position_y}")

        # Move to safe Z
        self._send_gcode(f"G0 Z{self.config.position_z + 20}")

        # Probe down
        probe_z = self.config.position_z - self.config.search_distance
        self._send_gcode(f"G38.2 Z{probe_z} F{self.config.feed_rate}")

        # Get probe contact position
        pos = self._get_position()

        # Calculate tool length
        tool_length = self.config.position_z - pos[2]

        logger.info(f"Tool length measured: {tool_length:.3f} mm")

        return ProbeResult(
            success=True,
            z=pos[2],
            error_message=""
        )

    def probe_tool_diameter(self) -> ProbeResult:
        """
        Probe tool diameter.

        Probes from +X and -X directions to measure diameter.
        """
        logger.info("Starting tool diameter probing")

        results = []

        # Probe from +X direction
        self._send_gcode(f"G0 X{self.config.position_x + 30}")
        self._send_gcode(f"G38.2 X{self.config.position_x - 30} F{self.config.feed_rate}")
        pos1 = self._get_position()
        results.append(pos1[0])

        # Retract
        self._send_gcode(f"G0 X{self.config.position_x + 30}")

        # Probe from -X direction
        self._send_gcode(f"G0 X{self.config.position_x - 30}")
        self._send_gcode(f"G38.2 X{self.config.position_x + 30} F{self.config.feed_rate}")
        pos2 = self._get_position()
        results.append(pos2[0])

        # Calculate diameter
        diameter = abs(results[1] - results[0]) - self.config.diameter

        logger.info(f"Tool diameter measured: {diameter:.3f} mm")

        return ProbeResult(
            success=True,
            x=diameter,
            error_message=""
        )

    def detect_flutes(self, num_flutes: int) -> List[float]:
        """
        Detect angular positions of flutes.

        Rotates A-axis slowly while monitoring probe contact.
        Returns list of angular positions for each flute.
        """
        logger.info(f"Detecting {num_flutes} flutes")

        flute_positions = []
        expected_spacing = 360.0 / num_flutes

        for i in range(num_flutes):
            # Start slightly before expected position
            start_angle = i * expected_spacing - 10.0
            if start_angle < 0:
                start_angle += 360.0

            # Move to start position
            self._send_gcode(f"G0 A{start_angle}")

            # Probe rotation (slow rotation until contact)
            end_angle = start_angle + 20.0
            self._send_gcode(f"G38.2 A{end_angle} F10")

            # Get detected position
            pos = self._get_position()
            flute_positions.append(pos[3])

            logger.debug(f"Flute {i+1} detected at {pos[3]:.2f}°")

        logger.info(f"Flute positions: {flute_positions}")
        return flute_positions

    def full_tool_measurement(self, num_flutes: int) -> dict:
        """
        Perform full tool measurement sequence.

        Returns dict with all measured values.
        """
        logger.info("Starting full tool measurement")

        results = {
            "length": 0.0,
            "diameter": 0.0,
            "flute_positions": [],
            "success": True
        }

        # Probe length
        length_result = self.probe_tool_length()
        if length_result.success:
            results["length"] = self.config.position_z - length_result.z
        else:
            results["success"] = False
            return results

        # Probe diameter
        dia_result = self.probe_tool_diameter()
        if dia_result.success:
            results["diameter"] = dia_result.x
        else:
            results["success"] = False
            return results

        # Detect flutes
        results["flute_positions"] = self.detect_flutes(num_flutes)

        logger.info("Full tool measurement complete")
        return results
