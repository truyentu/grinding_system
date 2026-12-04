"""
Mach Post-Processor - Post-processor specific to Mach3/Mach4
"""

import logging
import re
from typing import List

logger = logging.getLogger(__name__)


class MachPostProcessor:
    """Post-processor for Mach3/Mach4 controllers."""

    # Mach-specific settings
    PROBE_CODE = "G31"  # Mach uses G31 for probing

    def __init__(self):
        self.controller = "mach3"  # or "mach4"

    def process(self, gcode_lines: List[str]) -> List[str]:
        """
        Process G-code for Mach compatibility.

        Args:
            gcode_lines: List of G-code lines

        Returns:
            Processed G-code lines
        """
        processed = []

        for line in gcode_lines:
            # Convert standard probe codes to Mach format
            if "G38.2" in line:
                line = line.replace("G38.2", self.PROBE_CODE)
            elif "G38.3" in line:
                line = line.replace("G38.3", self.PROBE_CODE)

            # Ensure proper line endings
            line = line.rstrip()

            processed.append(line)

        return processed

    def add_probe_subroutine(self) -> List[str]:
        """
        Generate Mach probing subroutine.

        Returns G-code lines for probe subroutine.
        """
        lines = [
            "; --- PROBE SUBROUTINE ---",
            "; Call with: M98 P1000",
            "O1000",
            f"  {self.PROBE_CODE} Z-50 F100  ; Probe down",
            "  G0 Z#5063                     ; Store probed Z",
            "  #100 = #5063                  ; Save to variable",
            "  M99                           ; Return",
            ""
        ]
        return lines

    def generate_tool_probe_cycle(self, safe_z: float = 50.0,
                                  probe_feed: float = 100.0) -> List[str]:
        """
        Generate complete tool probing cycle for Mach.

        Returns G-code lines for probing cycle.
        """
        lines = [
            "; ================================================",
            "; TOOL PROBING CYCLE",
            "; ================================================",
            "",
            f"G0 Z{safe_z}              ; Move to safe Z",
            "G0 X100 Y0               ; Move to probe position",
            "",
            "; Probe tool length",
            f"{self.PROBE_CODE} Z-50 F{probe_feed}  ; Probe down",
            "#100 = #5063             ; Store Z position",
            f"G0 Z{safe_z}              ; Retract",
            "",
            "; Probe diameter from +X",
            "G0 X130                  ; Offset for probe",
            f"{self.PROBE_CODE} X70 F{probe_feed/2}  ; Probe toward tool",
            "#101 = #5061             ; Store X position",
            "G0 X130                  ; Retract",
            "",
            "; Probe diameter from -X",
            "G0 X70                   ; Offset for probe",
            f"{self.PROBE_CODE} X130 F{probe_feed/2} ; Probe toward tool",
            "#102 = #5061             ; Store X position",
            "G0 X70                   ; Retract",
            "",
            "; Calculate diameter",
            "#103 = [#102 - #101 - 4.0]  ; Diameter = X2 - X1 - probe_dia",
            "",
            f"G0 Z{safe_z}              ; Safe retract",
            "G0 X0 Y0                 ; Return home",
            "",
            "; Results stored in:",
            ";   #100 = Tool length (Z contact)",
            ";   #103 = Tool diameter",
            ""
        ]
        return lines

    def convert_file(self, input_path: str, output_path: str):
        """
        Convert a G-code file for Mach compatibility.

        Args:
            input_path: Path to input G-code file
            output_path: Path to output file
        """
        with open(input_path, 'r') as f:
            lines = f.readlines()

        # Process lines
        processed = self.process([line.rstrip() for line in lines])

        # Write output
        with open(output_path, 'w') as f:
            f.write('\n'.join(processed))

        logger.info(f"Converted {input_path} -> {output_path}")


class MachConnection:
    """
    Handle connection to Mach3/Mach4.

    Note: Actual implementation requires Mach's COM interface (Windows only)
    This is a placeholder for the interface.
    """

    def __init__(self):
        self.connected = False
        self._mach = None

    def connect(self) -> bool:
        """
        Connect to Mach3/Mach4.

        Returns True if connection successful.
        """
        try:
            # For Mach3, use COM interface
            # import win32com.client
            # self._mach = win32com.client.Dispatch("Mach4.Document")
            # self.connected = True

            logger.warning("Mach connection not implemented - simulation mode")
            self.connected = False
            return False

        except Exception as e:
            logger.error(f"Failed to connect to Mach: {e}")
            self.connected = False
            return False

    def disconnect(self):
        """Disconnect from Mach."""
        self._mach = None
        self.connected = False

    def send_gcode(self, code: str) -> bool:
        """
        Send G-code line to Mach.

        Returns True if successful.
        """
        if not self.connected:
            logger.warning(f"Not connected, cannot send: {code}")
            return False

        try:
            # self._mach.Code(code)
            return True
        except Exception as e:
            logger.error(f"Failed to send G-code: {e}")
            return False

    def get_position(self) -> tuple:
        """
        Get current machine position.

        Returns (X, Y, Z, A) tuple.
        """
        if not self.connected:
            return (0.0, 0.0, 0.0, 0.0)

        try:
            # x = self._mach.GetOEMDRO(800)
            # y = self._mach.GetOEMDRO(801)
            # z = self._mach.GetOEMDRO(802)
            # a = self._mach.GetOEMDRO(803)
            # return (x, y, z, a)
            return (0.0, 0.0, 0.0, 0.0)
        except Exception as e:
            logger.error(f"Failed to get position: {e}")
            return (0.0, 0.0, 0.0, 0.0)

    def is_moving(self) -> bool:
        """Check if machine is currently moving."""
        if not self.connected:
            return False

        try:
            # return self._mach.IsMoving()
            return False
        except Exception:
            return False
