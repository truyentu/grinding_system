"""
Demo script using integrated GrindPlanner with research algorithms.

Shows how to use GrindPlanner in both modes:
- RESEARCH: PSO + G93 (recommended for 4-axis grinding)
- LEGACY: Simple geometry (backward compatible)
"""

import sys
from pathlib import Path

# Add src to path
sys.path.insert(0, str(Path(__file__).parent.parent / "src"))

from app.managers.tool_manager import ToolProfile
from app.managers.grind_planner import (
    GrindPlanner, GrindingParams, WheelParams, MachineParams, AlgorithmMode
)
from app.gcode.generator import GCodeGenerator


def demo_research_mode():
    """Demo using research-based algorithm."""
    print("=" * 60)
    print("RESEARCH MODE (PSO + G93 Inverse Time Feed)")
    print("=" * 60)

    # Create planner in RESEARCH mode
    planner = GrindPlanner(mode=AlgorithmMode.RESEARCH)

    # Set machine parameters
    machine = MachineParams(
        L1=200.0,
        Lw2=62.5,
        B_fixed=0.0
    )
    planner.set_machine(machine)

    # Set wheel
    wheel = WheelParams(
        diameter=125.0,
        width=15.0,
        spindle_speed=3500
    )
    planner.set_wheel(wheel)

    # Set grinding parameters
    params = GrindingParams(
        feed_rate=200.0,
        plunge_rate=50.0,
        safe_z=50.0,
        spark_out_passes=2,
        use_g93=True,           # Essential for 4-axis
        use_pso=True,
        smoothing_enabled=True,
        adaptive_enabled=True
    )
    planner.set_params(params)

    # Set tool (10mm 4-flute)
    tool = ToolProfile(
        name="10mm 4-Flute Standard",
        diameter=10.0,
        num_flutes=4,
        helix_angle=30.0,
        primary_clearance=8.0,
        secondary_clearance=20.0,
        primary_land_width=1.0
    )
    planner.set_tool(tool)

    # Generate path
    print(f"\nTool: {tool.name}")
    print(f"Mode: {planner.mode.value}")
    print(f"G93: {params.use_g93}")
    print(f"PSO: {params.use_pso}")
    print()

    print("Generating toolpath...")
    path = planner.generate_endface_path()
    print(f"Generated {len(path)} path points")

    # Estimate time
    time_sec = planner.estimate_time()
    print(f"Estimated time: {time_sec:.1f} seconds ({time_sec/60:.1f} minutes)")

    # Generate G-code
    generator = GCodeGenerator(use_g93=True)
    gcode = generator.generate_from_planner(planner)
    print(f"Generated {len(gcode.split(chr(10)))} lines of G-code")

    # Save
    output_dir = Path(__file__).parent.parent / "output"
    output_dir.mkdir(exist_ok=True)

    output_file = output_dir / "planner_research_mode.nc"
    with open(output_file, 'w') as f:
        f.write(gcode)
    print(f"Saved to: {output_file}")

    return gcode


def demo_legacy_mode():
    """Demo using legacy algorithm."""
    print("\n" + "=" * 60)
    print("LEGACY MODE (Simple Geometry)")
    print("=" * 60)

    # Create planner in LEGACY mode
    planner = GrindPlanner(mode=AlgorithmMode.LEGACY)

    # Use default params but disable G93
    planner.params.use_g93 = False

    # Set tool (10mm 4-flute)
    tool = ToolProfile(
        name="10mm 4-Flute Standard",
        diameter=10.0,
        num_flutes=4,
        helix_angle=30.0,
        primary_clearance=8.0,
        secondary_clearance=20.0,
        primary_land_width=1.0
    )
    planner.set_tool(tool)

    print(f"\nTool: {tool.name}")
    print(f"Mode: {planner.mode.value}")
    print(f"G93: {planner.params.use_g93}")
    print()

    print("Generating toolpath...")
    path = planner.generate_endface_path()
    print(f"Generated {len(path)} path points")

    # Estimate time
    time_sec = planner.estimate_time()
    print(f"Estimated time: {time_sec:.1f} seconds ({time_sec/60:.1f} minutes)")

    # Generate G-code
    generator = GCodeGenerator(use_g93=False)
    gcode = generator.generate_from_planner(planner)
    print(f"Generated {len(gcode.split(chr(10)))} lines of G-code")

    # Save
    output_dir = Path(__file__).parent.parent / "output"
    output_dir.mkdir(exist_ok=True)

    output_file = output_dir / "planner_legacy_mode.nc"
    with open(output_file, 'w') as f:
        f.write(gcode)
    print(f"Saved to: {output_file}")

    return gcode


def compare_modes():
    """Compare output from both modes."""
    print("\n" + "=" * 60)
    print("COMPARISON: RESEARCH vs LEGACY")
    print("=" * 60)

    tool = ToolProfile(diameter=10.0, num_flutes=4)

    # Research mode
    planner_r = GrindPlanner(mode=AlgorithmMode.RESEARCH)
    planner_r.params.smoothing_enabled = False
    planner_r.params.adaptive_enabled = False
    planner_r.set_tool(tool)
    path_r = planner_r.generate_endface_path()

    # Legacy mode
    planner_l = GrindPlanner(mode=AlgorithmMode.LEGACY)
    planner_l.set_tool(tool)
    path_l = planner_l.generate_endface_path()

    print(f"\nResearch mode: {len(path_r)} points")
    print(f"Legacy mode: {len(path_l)} points")

    print("\nFirst 5 points comparison:")
    print("-" * 80)
    print(f"{'RESEARCH':^40} | {'LEGACY':^40}")
    print("-" * 80)

    for i in range(min(5, len(path_r), len(path_l))):
        pr = path_r[i]
        pl = path_l[i]
        print(f"X{pr.x:7.2f} Y{pr.y:7.2f} Z{pr.z:7.2f} A{pr.a:6.1f} | "
              f"X{pl.x:7.2f} Y{pl.y:7.2f} Z{pl.z:7.2f} A{pl.a:6.1f}")

    print("-" * 80)
    print("\nNote: Research mode uses machine-space coordinates (inverse kinematics)")
    print("      Legacy mode uses tool-centric coordinates")


def main():
    print("GRINDING CONTROL SYSTEM - GrindPlanner Integration Demo")
    print("Algorithm source: Research papers")
    print()

    # Run demos
    demo_research_mode()
    demo_legacy_mode()
    compare_modes()

    print("\n" + "=" * 60)
    print("SUMMARY")
    print("=" * 60)
    print("""
Key differences between modes:

RESEARCH MODE (recommended):
- Uses PSO optimization for wheel position
- Y-axis compensation for fixed B-axis
- G93 inverse time feed (essential for 4-axis)
- Akima spline smoothing
- Adaptive discretization
- Machine-space coordinates via inverse kinematics

LEGACY MODE (backward compatible):
- Simple trigonometric calculation
- Tool-centric coordinates
- G94 standard feed rate
- No optimization

For 4-axis simultaneous grinding, RESEARCH mode is strongly recommended.
""")


if __name__ == "__main__":
    main()
