"""
Inverse Time Feed Calculator - G93 mode for 4-axis simultaneous motion

Based on: "4-Axis CNC Post-Processor Development"

G93 Inverse Time Feed is ESSENTIAL for 4-axis grinding because:
1. Linear axes (XYZ) and rotary axis (A) have different units (mm vs degrees)
2. Standard G94 (mm/min) doesn't work for simultaneous 4-axis motion
3. G93: F = 1 / Time_in_minutes, controller calculates speed for each axis

Formula:
    Time = segment_length / desired_feed_rate
    F_value = 1.0 / Time = desired_feed_rate / segment_length
"""

import numpy as np
from dataclasses import dataclass
from typing import List, Tuple
import logging

logger = logging.getLogger(__name__)


@dataclass
class AxisPoint:
    """A point with all 4 axis positions."""
    x: float
    y: float
    z: float
    a: float  # degrees

    def to_array(self) -> np.ndarray:
        return np.array([self.x, self.y, self.z, self.a])


@dataclass
class G93Point:
    """A point with G93 inverse time F value."""
    x: float
    y: float
    z: float
    a: float
    f: float  # Inverse time value (1/min)
    is_rapid: bool = False
    comment: str = ""


class InverseTimeFeedCalculator:
    """
    Calculate G93 inverse time feed values for 4-axis motion.

    The key challenge: How to "add" linear and rotary motion?
    Solution: Convert A-axis to equivalent linear distance using tool radius.

    equivalent_distance = sqrt(dx^2 + dy^2 + dz^2 + (r * d_theta)^2)

    Where r is the effective radius at which the rotation occurs,
    and d_theta is the rotation in radians.
    """

    def __init__(self, tool_radius: float = 5.0):
        """
        Args:
            tool_radius: Radius of the tool being ground (mm)
                        Used to convert rotary motion to equivalent linear
        """
        self.tool_radius = tool_radius

    def calculate_segment_time(self,
                              p1: AxisPoint,
                              p2: AxisPoint,
                              feed_rate: float) -> float:
        """
        Calculate time for a segment at given feed rate.

        Args:
            p1: Start point
            p2: End point
            feed_rate: Desired tangential feed rate (mm/min)

        Returns:
            Time in minutes
        """
        # Linear distance
        dx = p2.x - p1.x
        dy = p2.y - p1.y
        dz = p2.z - p1.z
        linear_dist = np.sqrt(dx**2 + dy**2 + dz**2)

        # Rotary distance (convert degrees to equivalent linear at tool radius)
        da_deg = p2.a - p1.a
        da_rad = np.radians(da_deg)
        rotary_dist = abs(da_rad * self.tool_radius)

        # Combined distance (Euclidean in 4D space)
        total_dist = np.sqrt(linear_dist**2 + rotary_dist**2)

        if total_dist < 1e-9:
            return 0.0

        return total_dist / feed_rate

    def calculate_f_value(self,
                         p1: AxisPoint,
                         p2: AxisPoint,
                         feed_rate: float,
                         min_f: float = 0.1,
                         max_f: float = 1000.0) -> float:
        """
        Calculate G93 F value (inverse time).

        Args:
            p1: Start point
            p2: End point
            feed_rate: Desired tangential feed rate (mm/min)
            min_f: Minimum F value to prevent very slow moves
            max_f: Maximum F value to prevent controller overflow

        Returns:
            F value for G93 mode (1/minutes)
        """
        time = self.calculate_segment_time(p1, p2, feed_rate)

        if time < 1e-9:
            return max_f

        f_value = 1.0 / time

        # Clamp to valid range
        return np.clip(f_value, min_f, max_f)

    def convert_path_to_g93(self,
                           path: List[AxisPoint],
                           feed_rate: float) -> List[G93Point]:
        """
        Convert a path of points to G93 format with inverse time F values.

        Args:
            path: List of axis points
            feed_rate: Desired feed rate (mm/min)

        Returns:
            List of G93 points with F values
        """
        if len(path) < 2:
            logger.warning("Path too short for G93 conversion")
            return []

        g93_path = []

        # First point (no F needed)
        p0 = path[0]
        g93_path.append(G93Point(
            x=p0.x, y=p0.y, z=p0.z, a=p0.a,
            f=0, is_rapid=True, comment="Start position"
        ))

        # Calculate F for each segment
        for i in range(1, len(path)):
            p1 = path[i-1]
            p2 = path[i]

            f_value = self.calculate_f_value(p1, p2, feed_rate)

            g93_path.append(G93Point(
                x=p2.x, y=p2.y, z=p2.z, a=p2.a,
                f=f_value, is_rapid=False
            ))

        return g93_path

    def generate_gcode_line(self, point: G93Point) -> str:
        """Generate a single G-code line from a G93 point."""
        if point.is_rapid:
            return f"G0 X{point.x:.3f} Y{point.y:.3f} Z{point.z:.3f} A{point.a:.3f}"
        else:
            line = f"G1 X{point.x:.3f} Y{point.y:.3f} Z{point.z:.3f} A{point.a:.3f} F{point.f:.3f}"
            if point.comment:
                line += f"  ; {point.comment}"
            return line


def calculate_akima_spline(points: List[AxisPoint],
                          num_output: int = 100) -> List[AxisPoint]:
    """
    Apply Akima spline interpolation for trajectory smoothing.

    Based on: "4-Axis CNC Post-Processor Development"
    Akima splines avoid the oscillation problems of cubic splines.
    """
    from scipy.interpolate import Akima1DInterpolator

    if len(points) < 4:
        return points

    # Extract arrays
    t = np.linspace(0, 1, len(points))
    x = np.array([p.x for p in points])
    y = np.array([p.y for p in points])
    z = np.array([p.z for p in points])
    a = np.array([p.a for p in points])

    # Create Akima interpolators
    t_new = np.linspace(0, 1, num_output)

    try:
        x_interp = Akima1DInterpolator(t, x)(t_new)
        y_interp = Akima1DInterpolator(t, y)(t_new)
        z_interp = Akima1DInterpolator(t, z)(t_new)
        a_interp = Akima1DInterpolator(t, a)(t_new)

        return [AxisPoint(x=x_interp[i], y=y_interp[i],
                         z=z_interp[i], a=a_interp[i])
                for i in range(num_output)]

    except Exception as e:
        logger.warning(f"Akima interpolation failed: {e}, using original points")
        return points


def adaptive_discretization(points: List[AxisPoint],
                           max_chord_error: float = 0.01,
                           min_step: int = 2) -> List[AxisPoint]:
    """
    Apply adaptive discretization based on local curvature.

    Based on: "4-Axis CNC Post-Processor Development"
    Adds more points in high-curvature regions, fewer in straight sections.
    """
    if len(points) < 3:
        return points

    result = [points[0]]

    i = 0
    while i < len(points) - 1:
        # Look ahead to find segment end
        j = min(i + min_step, len(points) - 1)

        # Calculate chord error
        while j < len(points) - 1:
            p0 = np.array([points[i].x, points[i].y, points[i].z])
            p1 = np.array([points[j].x, points[j].y, points[j].z])

            # Check all intermediate points
            max_error = 0.0
            for k in range(i + 1, j):
                pk = np.array([points[k].x, points[k].y, points[k].z])
                # Distance from chord
                chord = p1 - p0
                chord_len = np.linalg.norm(chord)
                if chord_len > 1e-9:
                    t = np.dot(pk - p0, chord) / (chord_len**2)
                    t = np.clip(t, 0, 1)
                    closest = p0 + t * chord
                    error = np.linalg.norm(pk - closest)
                    max_error = max(max_error, error)

            if max_error > max_chord_error:
                break

            j += 1

        result.append(points[j])
        i = j

    return result
