"""
Tests for G-code generation
"""

import pytest
from app.gcode.generator import GCodeGenerator
from app.managers.grind_planner import PathPoint, GrindPlanner
from app.managers.tool_manager import ToolProfile


class TestGCodeGenerator:
    """Tests for GCodeGenerator class."""

    def test_initialization(self):
        """Test generator initialization."""
        gen = GCodeGenerator()
        assert gen.lines == []
        assert gen.line_number == 10

    def test_reset(self):
        """Test reset functionality."""
        gen = GCodeGenerator()
        gen.lines = ["test"]
        gen.line_number = 100
        gen.reset()
        assert gen.lines == []
        assert gen.line_number == 10

    def test_format_value(self):
        """Test numeric formatting."""
        gen = GCodeGenerator()
        gen.decimal_places = 3
        assert gen._format_value(10.12345) == "10.123"
        assert gen._format_value(0.1) == "0.100"

    def test_generate_header(self):
        """Test header generation."""
        gen = GCodeGenerator()
        tool = ToolProfile(name="Test", diameter=10.0, num_flutes=4)
        gen.generate_header(tool, "Test Operation")

        gcode = "\n".join(gen.lines)
        assert "GRINDING CONTROL SYSTEM" in gcode
        assert "4-Flute End Mill" in gcode
        assert "Test Operation" in gcode

    def test_generate_init(self):
        """Test initialization code generation."""
        gen = GCodeGenerator()
        gen.generate_init()

        gcode = "\n".join(gen.lines)
        assert "G21" in gcode  # Metric
        assert "G90" in gcode  # Absolute
        assert "M3" in gcode   # Spindle on

    def test_generate_footer(self):
        """Test footer generation."""
        gen = GCodeGenerator()
        gen.generate_footer()

        gcode = "\n".join(gen.lines)
        assert "M5" in gcode   # Spindle off
        assert "M30" in gcode  # Program end

    def test_generate_path(self):
        """Test toolpath generation."""
        gen = GCodeGenerator()

        path = [
            PathPoint(x=0, y=0, z=50, a=0, is_rapid=True),
            PathPoint(x=10, y=0, z=0, a=0, feed_rate=200),
            PathPoint(x=20, y=0, z=0, a=0, feed_rate=200),
        ]

        gen.generate_path(path)

        gcode = "\n".join(gen.lines)
        assert "G0" in gcode  # Rapid move
        assert "G1" in gcode  # Feed move
        assert "F200" in gcode  # Feed rate

    def test_complete_generation(self):
        """Test complete G-code generation."""
        gen = GCodeGenerator()
        tool = ToolProfile(diameter=10.0, num_flutes=4)

        path = [
            PathPoint(x=0, y=0, z=50, a=0, is_rapid=True),
            PathPoint(x=10, y=0, z=0, a=0, feed_rate=200),
        ]

        gcode = gen.generate(path, tool)

        # Check structure
        assert "GRINDING CONTROL SYSTEM" in gcode
        assert "G21" in gcode
        assert "M30" in gcode


class TestGrindPlanner:
    """Tests for GrindPlanner class."""

    def test_initialization(self):
        """Test planner initialization."""
        planner = GrindPlanner()
        assert planner.tool is None
        assert planner.toolpath == []

    def test_set_tool(self):
        """Test setting tool."""
        planner = GrindPlanner()
        tool = ToolProfile(diameter=12.0, num_flutes=3)
        planner.set_tool(tool)

        assert planner.tool is not None
        assert planner.tool.diameter == 12.0
        assert planner.tool.num_flutes == 3

    def test_generate_endface_path_no_tool(self):
        """Test path generation without tool set."""
        planner = GrindPlanner()
        path = planner.generate_endface_path()
        assert path == []

    def test_generate_endface_path(self):
        """Test end face path generation."""
        planner = GrindPlanner()
        tool = ToolProfile(diameter=10.0, num_flutes=4)
        planner.set_tool(tool)

        path = planner.generate_endface_path()

        assert len(path) > 0
        # First should be safe Z move
        assert path[0].is_rapid
        assert path[0].z == planner.params.safe_z

    def test_estimate_time(self):
        """Test time estimation."""
        planner = GrindPlanner()
        tool = ToolProfile(diameter=10.0, num_flutes=2)
        planner.set_tool(tool)
        planner.generate_endface_path()

        time = planner.estimate_time()
        assert time > 0


class TestPathPoint:
    """Tests for PathPoint class."""

    def test_rapid_creation(self):
        """Test rapid point creation."""
        pt = PathPoint(x=10, y=20, z=30, a=45, is_rapid=True)
        assert pt.is_rapid
        assert pt.x == 10
        assert pt.y == 20
        assert pt.z == 30
        assert pt.a == 45

    def test_feed_creation(self):
        """Test feed point creation."""
        pt = PathPoint(x=10, y=20, z=30, a=45, feed_rate=200)
        assert not pt.is_rapid
        assert pt.feed_rate == 200
