"""
Tests for manager classes
"""

import pytest
from pathlib import Path
import tempfile
import json

from app.managers.tool_manager import ToolManager, ToolProfile
from app.managers.probe_manager import ProbeManager, ProbeConfig
from app.managers.grind_planner import (
    GrindPlanner, GrindingParams, WheelParams, MachineParams,
    PathPoint, AlgorithmMode
)


class TestToolProfile:
    """Tests for ToolProfile class."""

    def test_default_values(self):
        """Test default profile values."""
        profile = ToolProfile()
        assert profile.diameter == 10.0
        assert profile.num_flutes == 4
        assert profile.helix_angle == 30.0
        assert profile.primary_clearance == 8.0
        assert profile.secondary_clearance == 20.0

    def test_custom_values(self):
        """Test custom profile values."""
        profile = ToolProfile(
            name="Custom Tool",
            diameter=12.0,
            num_flutes=3,
            helix_angle=35.0
        )
        assert profile.name == "Custom Tool"
        assert profile.diameter == 12.0
        assert profile.num_flutes == 3


class TestToolManager:
    """Tests for ToolManager class."""

    def test_initialization(self):
        """Test manager initialization."""
        manager = ToolManager()
        assert manager.current_tool is None

    def test_set_current(self):
        """Test setting current tool."""
        manager = ToolManager()
        profile = ToolProfile(name="Test", diameter=8.0)
        manager.set_current(profile)

        assert manager.current_tool is not None
        assert manager.current_tool.diameter == 8.0

    def test_create_from_params(self):
        """Test creating profile from params dict."""
        manager = ToolManager()
        params = {
            "name": "From Dict",
            "diameter": 6.0,
            "num_flutes": 2
        }
        profile = manager.create_from_params(params)

        assert profile.name == "From Dict"
        assert profile.diameter == 6.0
        assert profile.num_flutes == 2

    def test_update_measured_values(self):
        """Test updating measured values."""
        manager = ToolManager()
        profile = ToolProfile(name="Test")
        manager.set_current(profile)

        manager.update_measured_values(
            diameter=9.95,
            length=74.5,
            flute_positions=[0.0, 90.1, 180.2, 270.1]
        )

        assert manager.current_tool.measured_diameter == 9.95
        assert manager.current_tool.measured_length == 74.5
        assert len(manager.current_tool.flute_positions) == 4

    def test_save_and_load_profile(self):
        """Test saving and loading profiles."""
        with tempfile.TemporaryDirectory() as tmpdir:
            manager = ToolManager(library_path=Path(tmpdir))

            profile = ToolProfile(name="SaveTest", diameter=15.0)
            manager.save_profile(profile)

            # Check file was created
            file_path = Path(tmpdir) / "SaveTest.json"
            assert file_path.exists()

            # Reload manager and check profile
            manager2 = ToolManager(library_path=Path(tmpdir))
            loaded = manager2.get_profile("SaveTest")

            assert loaded is not None
            assert loaded.diameter == 15.0


class TestProbeManager:
    """Tests for ProbeManager class."""

    def test_initialization(self):
        """Test probe manager initialization."""
        manager = ProbeManager()
        assert manager.config.position_x == 100.0
        assert manager.config.diameter == 4.0

    def test_custom_config(self):
        """Test custom probe config."""
        config = ProbeConfig(
            position_x=150.0,
            diameter=6.0,
            feed_rate=50.0
        )
        manager = ProbeManager(config)

        assert manager.config.position_x == 150.0
        assert manager.config.diameter == 6.0

    def test_full_measurement_no_sender(self):
        """Test measurement without G-code sender returns defaults."""
        manager = ProbeManager()
        result = manager.full_tool_measurement(4)

        # Without sender, should still return structure
        assert "length" in result
        assert "diameter" in result
        assert "flute_positions" in result


class TestGrindingParams:
    """Tests for GrindingParams class."""

    def test_default_values(self):
        """Test default grinding params."""
        params = GrindingParams()
        assert params.depth_of_cut == 0.05
        assert params.feed_rate == 200.0
        assert params.spark_out_passes == 2

    def test_research_algorithm_defaults(self):
        """Test research algorithm default settings."""
        params = GrindingParams()
        assert params.use_g93 == True
        assert params.use_pso == True
        assert params.smoothing_enabled == True
        assert params.adaptive_enabled == True


class TestWheelParams:
    """Tests for WheelParams class."""

    def test_default_values(self):
        """Test default wheel params."""
        params = WheelParams()
        assert params.diameter == 125.0
        assert params.width == 15.0
        assert params.spindle_speed == 3500


class TestMachineParams:
    """Tests for MachineParams class."""

    def test_default_values(self):
        """Test default machine params."""
        params = MachineParams()
        assert params.L1 == 200.0
        assert params.Lw2 == 62.5
        assert params.B_fixed == 0.0


class TestGrindPlannerResearchMode:
    """Tests for GrindPlanner in RESEARCH mode."""

    def test_initialization_research_mode(self):
        """Test planner initialization in research mode."""
        planner = GrindPlanner(mode=AlgorithmMode.RESEARCH)
        assert planner.mode == AlgorithmMode.RESEARCH
        assert planner.tool is None
        assert planner.toolpath == []

    def test_set_tool_initializes_algorithms(self):
        """Test that setting tool initializes algorithm components."""
        planner = GrindPlanner(mode=AlgorithmMode.RESEARCH)
        tool = ToolProfile(diameter=12.0, num_flutes=3)
        planner.set_tool(tool)

        assert planner.tool is not None
        assert planner.g93_calc is not None
        assert planner.pso is not None
        assert planner.g93_calc.tool_radius == 6.0

    def test_generate_endface_path_research(self):
        """Test end face path generation in research mode."""
        planner = GrindPlanner(mode=AlgorithmMode.RESEARCH)
        # Disable smoothing/adaptive for simpler testing
        planner.params.smoothing_enabled = False
        planner.params.adaptive_enabled = False

        tool = ToolProfile(diameter=10.0, num_flutes=2)
        planner.set_tool(tool)

        path = planner.generate_endface_path()

        assert len(path) > 0
        # First should be at safe position
        assert path[0].z == planner.params.safe_z
        # Should have G93 F values on non-rapid points
        non_rapid = [p for p in path if not p.is_rapid]
        for p in non_rapid:
            assert p.f_inverse_time > 0 or p.feed_rate > 0

    def test_path_point_conversion(self):
        """Test PathPoint to/from AxisPoint conversion."""
        from app.algorithms.inverse_time_feed import AxisPoint

        pp = PathPoint(x=10, y=20, z=30, a=45, feed_rate=200)
        ap = pp.to_axis_point()

        assert ap.x == 10
        assert ap.y == 20
        assert ap.z == 30
        assert ap.a == 45

        pp2 = PathPoint.from_axis_point(ap, feed_rate=100, is_rapid=True)
        assert pp2.x == 10
        assert pp2.feed_rate == 100
        assert pp2.is_rapid == True


class TestGrindPlannerLegacyMode:
    """Tests for GrindPlanner in LEGACY mode (backward compatibility)."""

    def test_initialization_legacy_mode(self):
        """Test planner initialization in legacy mode."""
        planner = GrindPlanner(mode=AlgorithmMode.LEGACY)
        assert planner.mode == AlgorithmMode.LEGACY
        assert planner.tool is None
        assert planner.toolpath == []

    def test_set_tool(self):
        """Test setting tool in legacy mode."""
        planner = GrindPlanner(mode=AlgorithmMode.LEGACY)
        tool = ToolProfile(diameter=12.0, num_flutes=3)
        planner.set_tool(tool)

        assert planner.tool is not None
        assert planner.tool.diameter == 12.0
        assert planner.tool.num_flutes == 3

    def test_generate_endface_path_legacy(self):
        """Test end face path generation in legacy mode."""
        planner = GrindPlanner(mode=AlgorithmMode.LEGACY)
        tool = ToolProfile(diameter=10.0, num_flutes=4)
        planner.set_tool(tool)

        path = planner.generate_endface_path()

        assert len(path) > 0
        # First should be safe Z move
        assert path[0].is_rapid
        assert path[0].z == planner.params.safe_z

    def test_generate_endface_path_no_tool(self):
        """Test path generation without tool set."""
        planner = GrindPlanner(mode=AlgorithmMode.LEGACY)
        path = planner.generate_endface_path()
        assert path == []

    def test_estimate_time(self):
        """Test time estimation."""
        planner = GrindPlanner(mode=AlgorithmMode.LEGACY)
        tool = ToolProfile(diameter=10.0, num_flutes=2)
        planner.set_tool(tool)
        planner.generate_endface_path()

        time = planner.estimate_time()
        assert time > 0


class TestGrindPlannerModeSwitch:
    """Tests for switching between modes."""

    def test_switch_legacy_to_research(self):
        """Test switching from legacy to research mode."""
        planner = GrindPlanner(mode=AlgorithmMode.LEGACY)
        tool = ToolProfile(diameter=10.0, num_flutes=4)
        planner.set_tool(tool)

        planner.set_mode(AlgorithmMode.RESEARCH)

        assert planner.mode == AlgorithmMode.RESEARCH
        assert planner.g93_calc is not None
        assert planner.pso is not None

    def test_switch_research_to_legacy(self):
        """Test switching from research to legacy mode."""
        planner = GrindPlanner(mode=AlgorithmMode.RESEARCH)
        tool = ToolProfile(diameter=10.0, num_flutes=4)
        planner.set_tool(tool)

        planner.set_mode(AlgorithmMode.LEGACY)

        assert planner.mode == AlgorithmMode.LEGACY

    def test_path_differs_between_modes(self):
        """Test that paths are different between modes."""
        tool = ToolProfile(diameter=10.0, num_flutes=2)

        # Legacy mode
        planner_legacy = GrindPlanner(mode=AlgorithmMode.LEGACY)
        planner_legacy.set_tool(tool)
        path_legacy = planner_legacy.generate_endface_path()

        # Research mode (disable post-processing for fair comparison)
        planner_research = GrindPlanner(mode=AlgorithmMode.RESEARCH)
        planner_research.params.smoothing_enabled = False
        planner_research.params.adaptive_enabled = False
        planner_research.set_tool(tool)
        path_research = planner_research.generate_endface_path()

        # Paths should be different
        # (Research mode uses different coordinate system and inverse kinematics)
        assert len(path_legacy) != len(path_research) or \
               path_legacy[1].x != path_research[1].x
