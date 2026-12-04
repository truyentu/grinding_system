"""
Tests for grinding algorithms - Based on research papers
"""

import pytest
import numpy as np
from pathlib import Path

from app.algorithms.pso_optimizer import PSOOptimizer, PSOConfig, PSOBounds
from app.algorithms.inverse_time_feed import (
    AxisPoint, G93Point, InverseTimeFeedCalculator,
    calculate_akima_spline, adaptive_discretization
)
from app.algorithms.endface_algorithm import (
    EndfaceGrindingAlgorithm, MachineParams, WheelParams,
    ToolParams, GrindingConfig
)


class TestPSOOptimizer:
    """Tests for PSO optimizer."""

    def test_initialization(self):
        """Test PSO initialization with default config."""
        pso = PSOOptimizer()
        assert pso.config.num_particles == 30
        assert pso.config.max_iterations == 100

    def test_custom_config(self):
        """Test PSO with custom config."""
        config = PSOConfig(num_particles=20, max_iterations=50)
        pso = PSOOptimizer(config=config)
        assert pso.config.num_particles == 20
        assert pso.config.max_iterations == 50

    def test_simple_optimization(self):
        """Test PSO on a simple quadratic function."""
        pso = PSOOptimizer(
            config=PSOConfig(num_particles=20, max_iterations=50),
            bounds=PSOBounds(x_min=-10, x_max=10,
                           y_min=-10, y_max=10,
                           a_min=-10, a_max=10)
        )

        # Minimize f(x,y,a) = x^2 + y^2 + a^2
        # Optimum at (0, 0, 0)
        def objective(params):
            return np.sum(params**2)

        best_pos, best_val = pso.optimize(objective)

        # Should find near-zero solution
        assert best_val < 1.0
        assert np.all(np.abs(best_pos) < 2.0)

    def test_constrained_optimization(self):
        """Test PSO with constraints."""
        pso = PSOOptimizer(
            config=PSOConfig(num_particles=30, max_iterations=100),
            bounds=PSOBounds(x_min=0, x_max=10,
                           y_min=0, y_max=10,
                           a_min=0, a_max=10)
        )

        def objective(params):
            x, y, a = params
            return (x - 5)**2 + (y - 5)**2 + a**2

        # Constraint: x + y < 8
        def constraint(params):
            return params[0] + params[1] < 8

        best_pos, best_val = pso.optimize(objective, constraint)

        # Should satisfy constraint
        assert best_pos[0] + best_pos[1] < 8


class TestInverseTimeFeed:
    """Tests for G93 inverse time feed calculator."""

    def test_initialization(self):
        """Test calculator initialization."""
        calc = InverseTimeFeedCalculator(tool_radius=5.0)
        assert calc.tool_radius == 5.0

    def test_segment_time_linear_only(self):
        """Test time calculation for linear motion only."""
        calc = InverseTimeFeedCalculator(tool_radius=5.0)

        p1 = AxisPoint(x=0, y=0, z=0, a=0)
        p2 = AxisPoint(x=100, y=0, z=0, a=0)  # 100mm in X

        feed_rate = 100.0  # mm/min

        time = calc.calculate_segment_time(p1, p2, feed_rate)

        # 100mm / 100mm/min = 1 minute
        assert abs(time - 1.0) < 0.001

    def test_segment_time_with_rotation(self):
        """Test time calculation with rotary motion."""
        calc = InverseTimeFeedCalculator(tool_radius=5.0)

        p1 = AxisPoint(x=0, y=0, z=0, a=0)
        p2 = AxisPoint(x=0, y=0, z=0, a=90)  # 90 degree rotation

        feed_rate = 100.0  # mm/min

        time = calc.calculate_segment_time(p1, p2, feed_rate)

        # Rotary distance = 90° * π/180 * 5mm = 7.85mm
        # Time = 7.85 / 100 = 0.0785 min
        expected_time = (np.radians(90) * 5.0) / feed_rate
        assert abs(time - expected_time) < 0.001

    def test_f_value_calculation(self):
        """Test F value calculation for G93."""
        calc = InverseTimeFeedCalculator(tool_radius=5.0)

        p1 = AxisPoint(x=0, y=0, z=0, a=0)
        p2 = AxisPoint(x=50, y=0, z=0, a=0)  # 50mm in X

        feed_rate = 200.0  # mm/min

        f_value = calc.calculate_f_value(p1, p2, feed_rate)

        # Time = 50 / 200 = 0.25 min
        # F = 1 / 0.25 = 4.0
        assert abs(f_value - 4.0) < 0.01

    def test_convert_path_to_g93(self):
        """Test converting path to G93 format."""
        calc = InverseTimeFeedCalculator(tool_radius=5.0)

        path = [
            AxisPoint(x=0, y=0, z=50, a=0),
            AxisPoint(x=10, y=0, z=0, a=0),
            AxisPoint(x=20, y=0, z=0, a=90),
        ]

        g93_path = calc.convert_path_to_g93(path, feed_rate=200.0)

        assert len(g93_path) == 3
        assert g93_path[0].is_rapid  # First point is rapid
        assert not g93_path[1].is_rapid  # Second is feed
        assert g93_path[1].f > 0  # Has F value
        assert g93_path[2].f > 0


class TestAkimaSpline:
    """Tests for Akima spline interpolation."""

    def test_basic_interpolation(self):
        """Test basic Akima interpolation."""
        points = [
            AxisPoint(x=0, y=0, z=0, a=0),
            AxisPoint(x=10, y=5, z=2, a=45),
            AxisPoint(x=20, y=0, z=4, a=90),
            AxisPoint(x=30, y=-5, z=6, a=135),
            AxisPoint(x=40, y=0, z=8, a=180),
        ]

        result = calculate_akima_spline(points, num_output=20)

        assert len(result) == 20
        # Start and end should be close to original
        assert abs(result[0].x - points[0].x) < 0.1
        assert abs(result[-1].x - points[-1].x) < 0.1

    def test_too_few_points(self):
        """Test with too few points (should return original)."""
        points = [
            AxisPoint(x=0, y=0, z=0, a=0),
            AxisPoint(x=10, y=0, z=0, a=90),
        ]

        result = calculate_akima_spline(points, num_output=20)

        # Should return original points (not enough for interpolation)
        assert len(result) == 2


class TestAdaptiveDiscretization:
    """Tests for adaptive discretization."""

    def test_straight_line_reduction(self):
        """Test that straight lines get reduced points."""
        # Create a straight line with many points
        points = [AxisPoint(x=i*10, y=0, z=0, a=0) for i in range(20)]

        result = adaptive_discretization(points, max_chord_error=0.01)

        # Should have fewer points (straight line needs only endpoints)
        assert len(result) < len(points)

    def test_curved_path_preservation(self):
        """Test that curved paths keep more points."""
        # Create a curved path (sine wave)
        points = [
            AxisPoint(x=i*10, y=np.sin(i*0.5)*5, z=0, a=i*10)
            for i in range(20)
        ]

        result = adaptive_discretization(points, max_chord_error=0.1)

        # Should keep more points than a straight line would
        assert len(result) >= 3


class TestEndfaceGrindingAlgorithm:
    """Tests for complete end face grinding algorithm."""

    def test_initialization(self):
        """Test algorithm initialization."""
        algo = EndfaceGrindingAlgorithm()
        assert algo.machine is not None
        assert algo.wheel is not None
        assert algo.config is not None
        assert algo.tool is None

    def test_set_tool(self):
        """Test setting tool parameters."""
        algo = EndfaceGrindingAlgorithm()
        tool = ToolParams(diameter=10.0, num_flutes=4, helix_angle=30.0)
        algo.set_tool(tool)

        assert algo.tool is not None
        assert algo.tool.diameter == 10.0
        assert algo.tool.num_flutes == 4
        assert algo.g93_calc.tool_radius == 5.0

    def test_wheel_position_calculation(self):
        """Test wheel position calculation for clearance angle."""
        algo = EndfaceGrindingAlgorithm()
        tool = ToolParams(diameter=10.0, num_flutes=4)
        algo.set_tool(tool)

        x, y, z = algo.calculate_wheel_position_for_clearance(
            clearance_angle=8.0,  # 8 degree primary clearance
            radial_position=3.0   # 3mm from center
        )

        # Should have valid positions
        assert x > 0  # Wheel approaches from side
        assert z > 0  # Wheel center above contact point

    def test_generate_flute_path(self):
        """Test generating path for one flute."""
        algo = EndfaceGrindingAlgorithm()
        tool = ToolParams(diameter=10.0, num_flutes=4)
        algo.set_tool(tool)

        path = algo.generate_flute_endface_path(flute_index=0, clearance_type="primary")

        assert len(path) > 0
        # Check that path has valid coordinates
        for point in path:
            assert not np.isnan(point.x)
            assert not np.isnan(point.y)
            assert not np.isnan(point.z)

    def test_generate_complete_path(self):
        """Test generating complete path for all flutes."""
        algo = EndfaceGrindingAlgorithm(
            config=GrindingConfig(smoothing_enabled=False, adaptive_enabled=False)
        )
        tool = ToolParams(diameter=10.0, num_flutes=2)
        algo.set_tool(tool)

        path = algo.generate_complete_endface_path()

        assert len(path) > 0
        # Should start at safe position
        assert path[0].z == algo.machine.safe_z

    def test_generate_gcode(self):
        """Test G-code generation."""
        algo = EndfaceGrindingAlgorithm(
            config=GrindingConfig(
                use_g93=True,
                smoothing_enabled=False,
                adaptive_enabled=False
            )
        )
        tool = ToolParams(diameter=10.0, num_flutes=2)
        algo.set_tool(tool)

        gcode = algo.generate_gcode()

        assert "G21" in gcode  # Metric
        assert "G90" in gcode  # Absolute
        assert "G93" in gcode  # Inverse time feed
        assert "M30" in gcode  # Program end

    def test_gcode_has_f_values_in_g93_mode(self):
        """Test that G93 mode includes F values on G1 lines."""
        algo = EndfaceGrindingAlgorithm(
            config=GrindingConfig(
                use_g93=True,
                smoothing_enabled=False,
                adaptive_enabled=False
            )
        )
        tool = ToolParams(diameter=10.0, num_flutes=2)
        algo.set_tool(tool)

        gcode = algo.generate_gcode()

        # Count G1 lines with F values
        g1_lines = [line for line in gcode.split('\n') if line.startswith('G1')]

        # Should have G1 lines with F values
        assert len(g1_lines) > 0

        # Each G1 should have F value
        for line in g1_lines:
            assert 'F' in line


class TestIntegrationWithRealToolProfile:
    """Integration tests with real tool profiles from project."""

    def test_load_6mm_2flute_profile(self):
        """Test loading and using 6mm 2-flute profile."""
        # Profile values from resources/tool_library/6mm_2flute.json
        tool = ToolParams(
            diameter=6.0,
            num_flutes=2,
            helix_angle=30.0,
            primary_clearance=10.0,
            secondary_clearance=22.0,
            primary_land_width=0.8
        )

        algo = EndfaceGrindingAlgorithm()
        algo.set_tool(tool)

        path = algo.generate_complete_endface_path()
        assert len(path) > 0

    def test_load_10mm_4flute_profile(self):
        """Test loading and using 10mm 4-flute profile."""
        # Profile values from resources/tool_library/10mm_4flute_standard.json
        tool = ToolParams(
            diameter=10.0,
            num_flutes=4,
            helix_angle=30.0,
            primary_clearance=8.0,
            secondary_clearance=20.0,
            primary_land_width=1.0
        )

        algo = EndfaceGrindingAlgorithm()
        algo.set_tool(tool)

        gcode = algo.generate_gcode()

        # Verify G-code mentions 4-flute
        assert "4-Flute" in gcode

    def test_load_12mm_long_profile(self):
        """Test loading and using 12mm 4-flute long profile."""
        # Profile values from resources/tool_library/12mm_4flute_long.json
        tool = ToolParams(
            diameter=12.0,
            num_flutes=4,
            helix_angle=35.0,  # Different helix angle
            primary_clearance=8.0,
            secondary_clearance=18.0,
            primary_land_width=1.2
        )

        algo = EndfaceGrindingAlgorithm()
        algo.set_tool(tool)

        gcode = algo.generate_gcode()

        assert "D=12" in gcode
