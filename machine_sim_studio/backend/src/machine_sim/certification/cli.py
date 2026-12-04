"""CLI runner for the Closed-Loop Grinder CAM Certification Gate (`msim-certify-cam`)."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence

from machine_sim.certification.grinder_cert_gate import (
    CertificationTargets,
    DatumMode,
    run_grinder_cam_certification,
)
from machine_sim.certification.workspace_catalog import (
    DEFAULT_WORKSPACE_TOOL_LIB_DIR,
    DEFAULT_WORKSPACE_WHEEL_LIB_DIR,
    GrinderToolRecipe,
    GrinderWheelRecipe,
    STUDIO_ROOT,
    WORKSPACE_ROOT,
    load_workspace_tool_recipes,
    load_workspace_wheel_recipes,
)
from machine_sim.core.manifest_schema import MachineManifest


def _resolve_tool_recipe(
    spec: str,
    *,
    flute_c_angles_csv: Optional[str] = None,
    c0_datum_deg: Optional[float] = None,
) -> GrinderToolRecipe:
    cand_path = Path(spec)
    if cand_path.is_file():
        raw = json.loads(cand_path.read_bytes().decode("utf-8-sig"))
        recipe = GrinderToolRecipe.from_workspace_dict(cand_path.stem, raw)
    else:
        recipes = {r.recipe_id: r for r in load_workspace_tool_recipes(DEFAULT_WORKSPACE_TOOL_LIB_DIR)}
        if spec not in recipes:
            raise ValueError(
                f"Unknown tool recipe '{spec}'. Available: {sorted(recipes.keys())}"
            )
        recipe = recipes[spec]

    updates: Dict[str, Any] = {}
    if flute_c_angles_csv:
        angles = [float(tok.strip()) for tok in flute_c_angles_csv.split(",") if tok.strip()]
        updates["num_flutes"] = len(angles)
        updates["flute_c_angles_deg"] = angles
    if c0_datum_deg is not None:
        updates["c0_datum_deg"] = float(c0_datum_deg)
    if updates:
        recipe = GrinderToolRecipe(**{**recipe.model_dump(), **updates})
    return recipe


def _resolve_wheel_recipe(spec: Optional[str]) -> Optional[GrinderWheelRecipe]:
    if not spec:
        return None
    cand_path = Path(spec)
    if cand_path.is_file():
        raw = json.loads(cand_path.read_bytes().decode("utf-8-sig"))
        return GrinderWheelRecipe.from_workspace_dict(cand_path.stem, raw)
    wheels = {w.recipe_id: w for w in load_workspace_wheel_recipes(DEFAULT_WORKSPACE_WHEEL_LIB_DIR)}
    if spec not in wheels:
        raise ValueError(f"Unknown wheel recipe '{spec}'. Available: {sorted(wheels.keys())}")
    return wheels[spec]


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="msim-certify-cam",
        description="Closed-Loop Grinder CAM (.nc) -> 3D Boolean + Multi-Flute 2D Metrology Certification Gate.",
    )
    src_grp = parser.add_mutually_exclusive_group(required=True)
    src_grp.add_argument("--nc", type=str, help="Path to input .nc file to certify (read-only).")
    src_grp.add_argument(
        "--all-workspace-nc",
        action="store_true",
        help="Audit all .nc files in workspace output/*.nc (strictly read-only).",
    )
    parser.add_argument(
        "--machine",
        type=str,
        default="mr_ae20_4axis_grinder",
        help="Target grinder machine_id inside machine_sim_studio/machines/.",
    )
    parser.add_argument(
        "--tool-recipe",
        type=str,
        default="10mm_4flute_standard",
        help="Workspace tool recipe ID or JSON file path.",
    )
    parser.add_argument(
        "--wheel-recipe",
        type=str,
        default=None,
        help="Optional workspace wheel recipe ID or JSON file path.",
    )
    parser.add_argument(
        "--flute-c-angles",
        type=str,
        default=None,
        help="Optional comma-separated flute C angles in deg, e.g. '0,85,180,265'.",
    )
    parser.add_argument(
        "--c0-datum-deg",
        type=float,
        default=None,
        help="Optional manual C0 datum angle offset in degrees.",
    )
    parser.add_argument(
        "--datum-mode",
        type=str,
        choices=["auto_probe_and_touch_off", "touch_off_only", "raw_wcs"],
        default="auto_probe_and_touch_off",
        help="Datum calibration mode prior to cycle simulation.",
    )
    parser.add_argument("--target-primary-deg", type=float, default=None)
    parser.add_argument("--primary-tol-deg", type=float, default=0.5)
    parser.add_argument("--target-secondary-deg", type=float, default=None)
    parser.add_argument("--secondary-tol-deg", type=float, default=0.8)
    parser.add_argument(
        "--no-secondary-target",
        action="store_true",
        help="Disable secondary clearance target check (e.g. single-facet 4-axis mode).",
    )
    parser.add_argument("--target-land-mm", type=float, default=None)
    parser.add_argument("--land-tol-mm", type=float, default=0.15)
    parser.add_argument("--max-steps-per-block", type=int, default=4)
    parser.add_argument(
        "--out-dir",
        type=str,
        default=str(STUDIO_ROOT / "certifications" / "latest"),
        help="Output directory inside machine_sim_studio/ for .cert.json, .cert.md, and _ground.stl.",
    )
    parser.add_argument(
        "--require-pass",
        action="store_true",
        help="Exit with code 2 if any certified program receives verdict FAIL.",
    )
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(list(argv) if argv is not None else None)

    try:
        machine_dir = STUDIO_ROOT / "machines" / args.machine
        manifest_path = machine_dir / "machine.json"
        if not manifest_path.is_file():
            print(f"[ERROR] Machine manifest not found: {manifest_path}", file=sys.stderr)
            return 1
        manifest = MachineManifest.load_file(manifest_path)

        tool_recipe = _resolve_tool_recipe(
            args.tool_recipe,
            flute_c_angles_csv=args.flute_c_angles,
            c0_datum_deg=args.c0_datum_deg,
        )
        wheel_recipe = _resolve_wheel_recipe(args.wheel_recipe)

        overrides: Dict[str, Any] = {
            "primary_tol_deg": float(args.primary_tol_deg),
            "secondary_tol_deg": float(args.secondary_tol_deg),
            "land_tol_mm": float(args.land_tol_mm),
        }
        if args.target_primary_deg is not None:
            overrides["target_primary_clearance_deg"] = float(args.target_primary_deg)
        if args.no_secondary_target:
            overrides["target_secondary_clearance_deg"] = None
        elif args.target_secondary_deg is not None:
            overrides["target_secondary_clearance_deg"] = float(args.target_secondary_deg)
        if args.target_land_mm is not None:
            overrides["target_land_width_mm"] = float(args.target_land_mm)

        targets = CertificationTargets.from_tool_recipe(tool_recipe, **overrides)

        nc_paths: List[Path] = []
        if args.all_workspace_nc:
            ws_out = WORKSPACE_ROOT / "output"
            nc_paths = sorted(ws_out.glob("*.nc"), key=lambda p: p.name.lower())
            if not nc_paths:
                print(f"[ERROR] No .nc files found in {ws_out}", file=sys.stderr)
                return 1
        else:
            p = Path(args.nc)
            if not p.is_file():
                print(f"[ERROR] Input .nc file not found: {p}", file=sys.stderr)
                return 1
            nc_paths = [p]

        out_root = Path(args.out_dir).resolve()
        datum_mode: DatumMode = args.datum_mode  # type: ignore[assignment]
        any_failed = False

        for nc_path in nc_paths:
            raw_bytes = nc_path.read_bytes()
            target_out = out_root / nc_path.stem if args.all_workspace_nc else out_root
            report, _stl, _md, *_ = run_grinder_cam_certification(
                raw_bytes,
                manifest,
                machine_dir=machine_dir,
                program_name=nc_path.name,
                tool_recipe=tool_recipe,
                wheel_recipe=wheel_recipe,
                targets=targets,
                datum_mode=datum_mode,
                max_steps_per_block=args.max_steps_per_block,
                output_dir=target_out,
            )
            print(
                f"[{report.verdict}] {nc_path.name} | machine={report.machine_id} | "
                f"SMC604/606_release={report.smc604_606_release_authorized} | "
                f"removed={report.subtractive_summary.removed_volume_mm3:.2f} mm3 | "
                f"crashes={report.trajectory_safety.critical_crash_count} | "
                f"out={target_out}"
            )
            if report.verdict != "PASS":
                any_failed = True
                for reason in report.failure_reasons[:5]:
                    print(f"    - {reason}")

        if args.require_pass and any_failed:
            return 2
        return 0
    except Exception as exc:
        print(f"[ERROR] Certification gate failed: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())

