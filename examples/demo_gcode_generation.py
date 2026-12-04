"""
Demo script to generate G-code using research-based algorithms.

This demonstrates the complete algorithm pipeline:
1. Load tool profile
2. Configure machine/wheel parameters
3. Generate path using slicing + optimization
4. Output G-code with G93 inverse time feed
"""

import sys
from pathlib import Path

# Add src to path
sys.path.insert(0, str(Path(__file__).parent.parent / "src"))

from app.algorithms.endface_algorithm import (
    EndfaceGrindingAlgorithm,
    MachineParams,
    WheelParams,
    ToolParams,
    GrindingConfig
)


def main():
    print("=" * 60)
    print("GRINDING CONTROL SYSTEM - G-code Generator Demo")
    print("Algorithm: Research-based (PSO + Y-compensation + G93)")
    print("=" * 60)
    print()

    # Configure machine parameters
    machine = MachineParams(
        L1=200.0,           # Distance from A-axis to wheel (mm)
        Lw2=62.5,           # Wheel radius (mm)
        B_fixed=0.0,        # Fixed B-axis angle (degrees)
        safe_z=50.0,        # Safe Z height (mm)
        safe_x=100.0        # Safe X position (mm)
    )
    print(f"Machine: L1={machine.L1}mm, Lw2={machine.Lw2}mm, B={machine.B_fixed}°")

    # Configure grinding wheel
    wheel = WheelParams(
        diameter=125.0,     # Wheel diameter (mm)
        width=15.0,         # Wheel width (mm)
        spindle_speed=3500, # RPM
        angle=45.0          # Wheel face angle (degrees)
    )
    print(f"Wheel: D={wheel.diameter}mm, W={wheel.width}mm, {wheel.spindle_speed}RPM")

    # Configure grinding parameters
    config = GrindingConfig(
        depth_of_cut=0.05,      # mm per pass
        feed_rate=200.0,        # mm/min
        plunge_rate=50.0,       # mm/min
        spark_out_passes=2,
        use_g93=True,           # Use inverse time feed (essential for 4-axis)
        smoothing_enabled=True, # Apply Akima spline
        adaptive_enabled=True   # Adaptive discretization
    )
    print(f"Config: DOC={config.depth_of_cut}mm, F={config.feed_rate}mm/min, G93={config.use_g93}")
    print()

    # Define tool profile (10mm 4-flute standard)
    tool = ToolParams(
        diameter=10.0,
        num_flutes=4,
        helix_angle=30.0,
        primary_clearance=8.0,      # degrees
        secondary_clearance=20.0,   # degrees
        primary_land_width=1.0,     # mm
        flute_length=25.0           # mm
    )
    print(f"Tool: D={tool.diameter}mm, {tool.num_flutes}-flute, helix={tool.helix_angle}°")
    print(f"      Primary clearance: {tool.primary_clearance}°, land width: {tool.primary_land_width}mm")
    print(f"      Secondary clearance: {tool.secondary_clearance}°")
    print()

    # Create algorithm instance
    algo = EndfaceGrindingAlgorithm(
        machine=machine,
        wheel=wheel,
        config=config
    )
    algo.set_tool(tool)

    # Generate toolpath
    print("Generating toolpath...")
    path = algo.generate_complete_endface_path()
    print(f"Generated {len(path)} path points")
    print()

    # Generate G-code
    print("Generating G-code...")
    gcode = algo.generate_gcode(path)
    print(f"Generated {len(gcode.split(chr(10)))} lines of G-code")
    print()

    # Save to file
    output_dir = Path(__file__).parent.parent / "output"
    output_dir.mkdir(exist_ok=True)

    output_file = output_dir / "endface_grinding_10mm_4flute.nc"
    with open(output_file, 'w') as f:
        f.write(gcode)

    print(f"G-code saved to: {output_file}")
    print()

    # Print first 50 lines as preview
    print("=" * 60)
    print("G-CODE PREVIEW (first 50 lines):")
    print("=" * 60)
    lines = gcode.split('\n')
    for i, line in enumerate(lines[:50]):
        print(line)

    if len(lines) > 50:
        print(f"... ({len(lines) - 50} more lines)")

    print()
    print("=" * 60)
    print("KEY ALGORITHM FEATURES:")
    print("=" * 60)
    print("1. G93 Inverse Time Feed - Essential for 4-axis simultaneous motion")
    print("   F value = 1 / time_in_minutes (controller calculates axis speeds)")
    print()
    print("2. Wheel Position Calculation - Based on clearance angle geometry")
    print("   Z_offset = R_wheel * cos(clearance_angle)")
    print("   X_offset = radial_pos + R_wheel * sin(clearance_angle)")
    print()
    print("3. Akima Spline Smoothing - Avoids oscillation of cubic splines")
    print()
    print("4. Adaptive Discretization - More points in curved regions")
    print()
    print("Source papers:")
    print("- '4-Axis CNC Grinder Kinematics Research'")
    print("- '4-Axis CNC Post-Processor Development'")
    print("- 'An Accurate Approach to Calculating Wheel Location'")


if __name__ == "__main__":
    main()
