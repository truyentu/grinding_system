"""
Tests for wheel profile management
"""

import pytest
import math
from pathlib import Path
import tempfile

from app.managers.wheel_profile import (
    WheelProfile, WheelProfileManager, WheelType, AbrasiveType, BondType,
    WheelGeometry, calculate_wheel_geometry, calculate_wheel_position_for_clearance
)


class TestWheelProfile:
    """Tests for WheelProfile class."""

    def test_default_values(self):
        """Test default profile values."""
        profile = WheelProfile()
        assert profile.diameter == 125.0
        assert profile.width == 15.0
        assert profile.wheel_type == "1A1"
        assert profile.abrasive_type == "D"

    def test_custom_values(self):
        """Test custom profile values."""
        profile = WheelProfile(
            name="Custom Wheel",
            diameter=150.0,
            width=20.0,
            wheel_type="12V9",
            wheel_angle=45.0
        )
        assert profile.name == "Custom Wheel"
        assert profile.diameter == 150.0
        assert profile.wheel_type == "12V9"
        assert profile.wheel_angle == 45.0

    def test_effective_diameter_no_wear(self):
        """Test effective diameter with no wear."""
        profile = WheelProfile(diameter=125.0)
        assert profile.get_effective_diameter() == 125.0
        assert profile.get_effective_radius() == 62.5

    def test_effective_diameter_with_wear(self):
        """Test effective diameter accounting for wear."""
        profile = WheelProfile(diameter=125.0, current_wear=0.5)
        # Wear reduces radius by 0.5, so diameter reduces by 1.0
        assert profile.get_effective_diameter() == 124.0
        assert profile.get_effective_radius() == 62.0

    def test_calculate_rpm(self):
        """Test RPM calculation from surface speed."""
        profile = WheelProfile(
            diameter=125.0,
            max_rpm=6000,
            peripheral_speed=25.0
        )

        # v = π * D * n / 60000
        # n = v * 60000 / (π * D) = 25 * 60000 / (π * 125) ≈ 3820
        rpm = profile.calculate_rpm_from_speed()
        assert 3800 <= rpm <= 3850

    def test_calculate_rpm_clamped_to_max(self):
        """Test that RPM is clamped to max_rpm."""
        profile = WheelProfile(
            diameter=50.0,  # Small diameter = high RPM
            max_rpm=6000,
            peripheral_speed=30.0
        )

        rpm = profile.calculate_rpm_from_speed()
        assert rpm == 6000  # Clamped to max

    def test_needs_dressing(self):
        """Test dressing interval check."""
        profile = WheelProfile(
            dress_interval=100,
            last_dress_cycle=0
        )

        assert not profile.needs_dressing(50)
        assert profile.needs_dressing(100)
        assert profile.needs_dressing(150)

    def test_apply_wear(self):
        """Test wear application."""
        profile = WheelProfile(
            wear_factor=0.001,  # 0.001mm per mm³
            current_wear=0.0
        )

        profile.apply_wear(1000)  # 1000mm³ removed
        assert abs(profile.current_wear - 1.0) < 0.001

    def test_reset_after_dress(self):
        """Test reset after dressing."""
        profile = WheelProfile(current_wear=1.5, last_dress_cycle=50)
        profile.reset_after_dress(100)

        assert profile.current_wear == 0.0
        assert profile.last_dress_cycle == 100


class TestWheelProfileManager:
    """Tests for WheelProfileManager class."""

    def test_initialization(self):
        """Test manager initialization."""
        with tempfile.TemporaryDirectory() as tmpdir:
            manager = WheelProfileManager(library_path=Path(tmpdir))
            assert manager.current_wheel is None

    def test_save_and_load(self):
        """Test saving and loading profiles."""
        with tempfile.TemporaryDirectory() as tmpdir:
            manager = WheelProfileManager(library_path=Path(tmpdir))

            profile = WheelProfile(name="Test Wheel", diameter=100.0)
            manager.save_profile(profile)

            # Reload and check
            manager2 = WheelProfileManager(library_path=Path(tmpdir))
            loaded = manager2.get_profile("Test Wheel")

            assert loaded is not None
            assert loaded.diameter == 100.0

    def test_create_standard_profiles(self):
        """Test creating standard profiles."""
        with tempfile.TemporaryDirectory() as tmpdir:
            manager = WheelProfileManager(library_path=Path(tmpdir))
            profiles = manager.create_standard_profiles()

            assert len(profiles) == 4

            # Check types
            types = [p.wheel_type for p in profiles]
            assert "1A1" in types
            assert "12V9" in types
            assert "11V9" in types

    def test_set_current(self):
        """Test setting current wheel."""
        manager = WheelProfileManager()
        profile = WheelProfile(name="Active Wheel")
        manager.set_current(profile)

        assert manager.current_wheel is not None
        assert manager.current_wheel.name == "Active Wheel"


class TestWheelGeometryCalculation:
    """Tests for wheel geometry calculations."""

    def test_flat_wheel_geometry(self):
        """Test geometry calculation for flat 1A1 wheel."""
        profile = WheelProfile(
            wheel_type="1A1",
            diameter=125.0,
            rim_width=10.0
        )

        geometry = calculate_wheel_geometry(profile, clearance_angle=8.0)

        assert geometry.contact_radius == 62.5
        assert geometry.min_grind_radius == 52.5  # 62.5 - 10
        assert geometry.max_grind_radius == 62.5
        assert len(geometry.profile_points) == 2

    def test_dish_wheel_geometry(self):
        """Test geometry calculation for 12V9 dish wheel."""
        profile = WheelProfile(
            wheel_type="12V9",
            diameter=125.0,
            wheel_angle=45.0,
            rim_width=8.0
        )

        geometry = calculate_wheel_geometry(profile, clearance_angle=8.0)

        # Dish wheel has angled contact
        assert geometry.contact_radius < 62.5
        assert len(geometry.profile_points) == 2


class TestWheelPositionCalculation:
    """Tests for wheel position calculation."""

    def test_flat_wheel_position(self):
        """Test position calculation for flat wheel."""
        profile = WheelProfile(
            wheel_type="1A1",
            diameter=125.0,
            edge_radius=0.5
        )

        x, y, z = calculate_wheel_position_for_clearance(
            profile,
            clearance_angle=8.0,
            radial_position=3.0,
            tool_diameter=10.0
        )

        # For 8° clearance:
        # z = R * cos(8°) ≈ 62.5 * 0.99 ≈ 61.9
        # x = r + R * sin(8°) ≈ 3 + 62.5 * 0.139 ≈ 11.7
        assert z > 60.0
        assert x > 10.0
        assert abs(y) < 1.0  # Y should be near zero for flat wheel

    def test_dish_wheel_position(self):
        """Test position calculation for dish wheel."""
        profile = WheelProfile(
            wheel_type="12V9",
            diameter=125.0,
            wheel_angle=45.0,
            edge_radius=0.3
        )

        x, y, z = calculate_wheel_position_for_clearance(
            profile,
            clearance_angle=8.0,
            radial_position=3.0,
            tool_diameter=10.0
        )

        # Dish wheel has different Z calculation due to angled face
        assert z > 0
        assert x > 0
        # Dish wheel may have non-zero Y compensation
        assert isinstance(y, float)

    def test_cup_wheel_position(self):
        """Test position calculation for cup wheel."""
        profile = WheelProfile(
            wheel_type="11V9",
            diameter=100.0,
            cup_height=40.0,
            edge_radius=0.2
        )

        x, y, z = calculate_wheel_position_for_clearance(
            profile,
            clearance_angle=8.0,
            radial_position=3.0,
            tool_diameter=10.0
        )

        # Cup wheel has higher Z due to cup height
        assert z > 40.0  # Should be > cup_height
        assert x > 0

    def test_position_varies_with_clearance(self):
        """Test that position changes with clearance angle."""
        profile = WheelProfile(wheel_type="1A1", diameter=125.0)

        x1, y1, z1 = calculate_wheel_position_for_clearance(
            profile, clearance_angle=8.0, radial_position=3.0, tool_diameter=10.0
        )

        x2, y2, z2 = calculate_wheel_position_for_clearance(
            profile, clearance_angle=20.0, radial_position=3.0, tool_diameter=10.0
        )

        # Larger clearance = lower Z (wheel tilts more)
        assert z2 < z1
        # Larger clearance = larger X offset
        assert x2 > x1


class TestWheelTypes:
    """Tests for different wheel types."""

    def test_wheel_type_enum(self):
        """Test WheelType enum values."""
        assert WheelType.FLAT_1A1.value == "1A1"
        assert WheelType.DISH_12V9.value == "12V9"
        assert WheelType.CUP_11V9.value == "11V9"

    def test_abrasive_type_enum(self):
        """Test AbrasiveType enum values."""
        assert AbrasiveType.DIAMOND.value == "D"
        assert AbrasiveType.CBN.value == "B"
        assert AbrasiveType.ALUMINUM_OXIDE.value == "A"

    def test_bond_type_enum(self):
        """Test BondType enum values."""
        assert BondType.RESIN.value == "B"
        assert BondType.VITRIFIED.value == "V"
        assert BondType.METAL.value == "M"


class TestIntegrationWithGrindPlanner:
    """Integration tests with GrindPlanner."""

    def _create_empty_machine_config(self):
        """Create machine config without auto-selection for testing."""
        from app.managers.machine_config import MachineConfig
        return MachineConfig(
            name="Test Config",
            wheel_stations=[],
            operation_wheel_map={}
        )

    def test_set_wheel_profile_in_planner(self):
        """Test setting wheel profile in GrindPlanner."""
        from app.managers.grind_planner import GrindPlanner, AlgorithmMode
        from app.managers.tool_manager import ToolProfile

        planner = GrindPlanner(mode=AlgorithmMode.RESEARCH,
                               machine_config=self._create_empty_machine_config())

        # Set wheel profile
        wheel_profile = WheelProfile(
            name="Test Wheel",
            wheel_type="1A1",
            diameter=125.0,
            recommended_rpm=3500
        )
        planner.set_wheel_profile(wheel_profile)

        assert planner.wheel_profile is not None
        assert planner.wheel.diameter == 125.0
        assert planner.wheel.wheel_type == "1A1"
        assert planner.machine.Lw2 == 62.5

    def test_path_generation_with_wheel_profile(self):
        """Test path generation uses wheel profile."""
        from app.managers.grind_planner import GrindPlanner, AlgorithmMode
        from app.managers.tool_manager import ToolProfile

        planner = GrindPlanner(mode=AlgorithmMode.RESEARCH,
                               machine_config=self._create_empty_machine_config())
        planner.params.smoothing_enabled = False
        planner.params.adaptive_enabled = False

        # Set wheel profile
        wheel_profile = WheelProfile(
            wheel_type="1A1",
            diameter=125.0
        )
        planner.set_wheel_profile(wheel_profile)

        # Set tool
        tool = ToolProfile(diameter=10.0, num_flutes=2)
        planner.set_tool(tool)

        # Generate path
        path = planner.generate_endface_path()

        assert len(path) > 0

    def test_different_wheel_types_produce_different_paths(self):
        """Test that different wheel types produce different paths."""
        from app.managers.grind_planner import GrindPlanner, AlgorithmMode
        from app.managers.tool_manager import ToolProfile

        tool = ToolProfile(diameter=10.0, num_flutes=2)

        # Use empty machine config to prevent auto-selection
        empty_config = self._create_empty_machine_config()

        # 1A1 flat wheel
        planner1 = GrindPlanner(mode=AlgorithmMode.RESEARCH,
                                machine_config=empty_config)
        planner1.params.smoothing_enabled = False
        planner1.params.adaptive_enabled = False
        planner1.set_wheel_profile(WheelProfile(wheel_type="1A1", diameter=125.0))
        planner1.set_tool(tool)
        path1 = planner1.generate_endface_path()

        # 12V9 dish wheel
        planner2 = GrindPlanner(mode=AlgorithmMode.RESEARCH,
                                machine_config=empty_config)
        planner2.params.smoothing_enabled = False
        planner2.params.adaptive_enabled = False
        planner2.set_wheel_profile(WheelProfile(
            wheel_type="12V9",
            diameter=125.0,
            wheel_angle=45.0
        ))
        planner2.set_tool(tool)
        path2 = planner2.generate_endface_path()

        # Paths should be different due to different wheel geometry
        # Compare a non-rapid point
        non_rapid1 = [p for p in path1 if not p.is_rapid]
        non_rapid2 = [p for p in path2 if not p.is_rapid]

        if non_rapid1 and non_rapid2:
            # Z values should differ due to wheel angle
            assert non_rapid1[0].z != non_rapid2[0].z or \
                   non_rapid1[0].y != non_rapid2[0].y
