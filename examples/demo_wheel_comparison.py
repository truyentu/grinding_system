"""
Demo comparing different wheel types and their effect on G-code.

Shows how wheel profile parameters affect:
- X, Y, Z positions
- Path shape
- G-code output
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent / "src"))

from app.managers.tool_manager import ToolProfile
from app.managers.wheel_profile import (
    WheelProfile, WheelProfileManager,
    calculate_wheel_position_for_clearance
)
from app.managers.grind_planner import GrindPlanner, AlgorithmMode
from app.gcode.generator import GCodeGenerator


def compare_wheel_positions():
    """Compare wheel positions for different wheel types."""
    print("=" * 70)
    print("WHEEL POSITION COMPARISON FOR 8° CLEARANCE")
    print("=" * 70)
    print()

    # Define different wheel profiles
    wheels = [
        WheelProfile(
            name="1A1 Flat",
            wheel_type="1A1",
            diameter=125.0,
            wheel_angle=0.0,
            edge_radius=0.5
        ),
        WheelProfile(
            name="12V9 Dish 45°",
            wheel_type="12V9",
            diameter=125.0,
            wheel_angle=45.0,
            edge_radius=0.3
        ),
        WheelProfile(
            name="11V9 Cup",
            wheel_type="11V9",
            diameter=100.0,
            wheel_angle=70.0,
            cup_height=40.0,
            edge_radius=0.2
        ),
    ]

    clearance_angle = 8.0
    radial_position = 3.0
    tool_diameter = 10.0

    print(f"Parameters: clearance={clearance_angle}°, radial={radial_position}mm, tool_D={tool_diameter}mm")
    print()
    print(f"{'Wheel Type':<20} {'X offset':>12} {'Y offset':>12} {'Z offset':>12}")
    print("-" * 70)

    for wheel in wheels:
        x, y, z = calculate_wheel_position_for_clearance(
            wheel, clearance_angle, radial_position, tool_diameter
        )
        print(f"{wheel.name:<20} {x:>12.3f} {y:>12.3f} {z:>12.3f}")

    print()


def compare_gcode_output():
    """Compare G-code output for different wheel types."""
    print("=" * 70)
    print("G-CODE OUTPUT COMPARISON")
    print("=" * 70)
    print()

    # Common tool
    tool = ToolProfile(
        name="10mm 4-Flute",
        diameter=10.0,
        num_flutes=4,
        primary_clearance=8.0,
        secondary_clearance=20.0
    )

    # Different wheels
    wheel_configs = [
        ("1A1 Flat Wheel", WheelProfile(
            name="1A1 Diamond 125x15",
            wheel_type="1A1",
            diameter=125.0,
            wheel_angle=0.0,
            recommended_rpm=3500
        )),
        ("12V9 Dish Wheel (45°)", WheelProfile(
            name="12V9 Diamond 125x10",
            wheel_type="12V9",
            diameter=125.0,
            wheel_angle=45.0,
            recommended_rpm=3000
        )),
        ("11V9 Cup Wheel", WheelProfile(
            name="11V9 Diamond 100x8",
            wheel_type="11V9",
            diameter=100.0,
            wheel_angle=70.0,
            cup_height=40.0,
            recommended_rpm=5000
        )),
    ]

    output_dir = Path(__file__).parent.parent / "output" / "wheel_comparison"
    output_dir.mkdir(parents=True, exist_ok=True)

    for name, wheel_profile in wheel_configs:
        print(f"\n{name}")
        print("-" * 50)

        planner = GrindPlanner(mode=AlgorithmMode.RESEARCH)
        planner.params.smoothing_enabled = False
        planner.params.adaptive_enabled = False
        planner.set_wheel_profile(wheel_profile)
        planner.set_tool(tool)

        path = planner.generate_endface_path()
        print(f"Path points: {len(path)}")

        # Generate G-code
        generator = GCodeGenerator(use_g93=True)
        gcode = generator.generate_from_planner(planner)
        print(f"G-code lines: {len(gcode.split(chr(10)))}")

        # Save to file
        filename = name.replace(" ", "_").replace("(", "").replace(")", "").replace("°", "deg")
        filepath = output_dir / f"{filename}.nc"
        with open(filepath, 'w') as f:
            f.write(gcode)
        print(f"Saved to: {filepath}")

        # Show first few G1 lines
        g1_lines = [l for l in gcode.split('\n') if l.strip().startswith('G1')][:3]
        print("First 3 G1 moves:")
        for line in g1_lines:
            print(f"  {line[:70]}")


def show_parameter_effects():
    """Show how each parameter affects G-code."""
    print("\n" + "=" * 70)
    print("PARAMETER EFFECTS ON G-CODE")
    print("=" * 70)

    print("""
+---------------------------------------------------------------------+
|                    WHEEL PROFILE PARAMETERS                         |
+---------------------+-----------------------------------------------+
| Parameter           | Effect on G-code                              |
+---------------------+-----------------------------------------------+
| diameter            | X, Z offset (larger D = further from tool)    |
| wheel_type          | Calculation method for all positions          |
| wheel_angle         | Z offset, Y compensation (dish/cup only)      |
| edge_radius         | Fine Z adjustment for edge contact            |
| recommended_rpm     | M3 S{rpm} command                             |
| current_wear        | Reduces effective diameter -> changes X, Z    |
| cup_height          | Z offset for cup wheels (11V9, 6A2)           |
+---------------------+-----------------------------------------------+
|                    END MILL PARAMETERS                              |
+---------------------+-----------------------------------------------+
| diameter            | Radial sweep range, contact positions         |
| num_flutes          | A-axis indexing (360/n), path repetition      |
| primary_clearance   | Z height (larger = lower Z)                   |
| secondary_clearance | Z height for second pass                      |
| primary_land_width  | Radial sweep distance                         |
| helix_angle         | A-axis shift angle compensation               |
| flute_positions     | Actual A values instead of theoretical        |
+---------------------+-----------------------------------------------+

FORMULAS:

1A1 Flat Wheel:
    Z_offset = R_wheel x cos(clearance_angle)
    X_offset = radial_pos + R_wheel x sin(clearance_angle)
    Y_offset = 0 (or from PSO optimization)

12V9 Dish Wheel:
    Z_offset = R_wheel x cos(clearance) x cos(wheel_angle)
    X_offset = radial_pos + R_wheel x sin(clearance)
    Y_offset = R_wheel x sin(wheel_angle) x 0.1 (compensation)

11V9/6A2 Cup Wheel:
    Z_offset = cup_height + R_wheel x cos(clearance)
    X_offset = radial_pos + R_wheel x sin(clearance)
    Y_offset = 0

All -> Machine Coordinates:
    mach_X = L1 + Lw2 x cos(B_fixed) - X_offset
    mach_Y = Y_offset
    mach_Z = Z_offset + Lw2 x sin(B_fixed)
    mach_A = flute_angle + shift_angle
""")


def main():
    print("GRINDING CONTROL SYSTEM - Wheel Profile Comparison")
    print()

    compare_wheel_positions()
    compare_gcode_output()
    show_parameter_effects()

    print("\n" + "=" * 70)
    print("SUMMARY")
    print("=" * 70)
    print("""
Wheel type selection affects:
1. Contact geometry -> Path shape
2. Z offset calculation -> Clearance accuracy
3. Y compensation -> Profile matching
4. Edge contact -> Surface finish

Recommended wheel types:
- End face grinding: 1A1 (flat) or 12V9 (dish)
- Flute grinding: 12V9 (dish) or 1F1 (flat with radius)
- Gash grinding: 11V9 (cup) or 6A2 (cup)
""")


if __name__ == "__main__":
    main()
