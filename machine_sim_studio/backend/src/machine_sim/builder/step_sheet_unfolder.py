"""On-controller ISO-10303-21 `.STEP` B-Rep AAG recognizer, 2D unfolder & Foil Hinge Tree (`STEP-3D-U1..U3`)."""

from __future__ import annotations

import io
import time
from pathlib import Path
from typing import Any, Dict, List

import cascadio
import numpy as np
import trimesh

from machine_sim.builder.step_aag_classifier import analyze_sheet_metal_aag
from machine_sim.builder.step_brep_parser import parse_step_brep
from machine_sim.builder.step_flat_pattern_2d import build_flat_pattern_2d
from machine_sim.builder.step_foil_hinge_builder import build_foil_hinge_tree
from machine_sim.builder.step_sheet_unfolder_clustering import ERR_INVALID_STEP


def unfold_step_sheet_metal(
    raw_bytes: bytes,
    *,
    filename: str = "imported_part.step",
    k_factor: float = 0.44,
    v_opening_mm: float = 24.0,
    use_din6935: bool = False,
) -> Dict[str, Any]:
    """Parse, classify via AAG, unfold to true 2D flat pattern, and emit 3D Foil Hinge Tree."""
    t0 = time.perf_counter()
    if not raw_bytes or len(raw_bytes) < 32:
        return {"ok": False, "error_code": ERR_INVALID_STEP, "detail": "Empty STEP payload"}
    ext = Path(filename).suffix.lower() or ".step"
    if ext not in (".step", ".stp"):
        return {"ok": False, "error_code": ERR_INVALID_STEP, "detail": f"Unsupported extension {ext}"}

    part_stem = Path(filename).stem or "STEP_PART"
    brep = parse_step_brep(raw_bytes, fallback_name=part_stem)
    try:
        glb_bytes = cascadio.to_glb_bytes(
            raw_bytes, file_type=cascadio.STEP, tol_linear=0.02, tol_angular=0.25, merge_primitives=True
        )
        if not glb_bytes:
            return {"ok": False, "error_code": ERR_INVALID_STEP, "detail": "STEP tessellation empty"}
        loaded = trimesh.load(io.BytesIO(glb_bytes), file_type="glb", force="mesh")
        tm = loaded.dump(concatenate=True) if isinstance(loaded, trimesh.Scene) else loaded
        if not isinstance(tm, trimesh.Trimesh) or len(tm.faces) == 0:
            return {"ok": False, "error_code": ERR_INVALID_STEP, "detail": "No valid faces"}
        tm = tm.copy()
        tm.apply_scale(1000.0)
        tm.merge_vertices()
    except Exception as exc:
        return {"ok": False, "error_code": ERR_INVALID_STEP, "detail": str(exc)}

    analysis = analyze_sheet_metal_aag(brep, tm, v_opening_mm=v_opening_mm)
    if not analysis.ok:
        return {
            "ok": False,
            "error_code": analysis.error_code,
            "detail": analysis.detail,
            "classification": analysis.classification,
            "diagnostics": analysis.diagnostics,
            "unfold_elapsed_ms": round((time.perf_counter() - t0) * 1000.0, 2),
        }

    k_in = None if use_din6935 else float(k_factor)
    flat = build_flat_pattern_2d(analysis, k_factor=k_in)
    foil_tree = build_foil_hinge_tree(brep.part_name or part_stem, analysis.thickness_mm, flat)

    # Populate bend positions (running position along primary flat axis)
    bends_out: List[Dict[str, Any]] = []
    run_pos = flat.straight_legs_mm[0] if flat.straight_legs_mm else 0.0
    for idx, b in enumerate(flat.bends):
        pos_mm = round(run_pos + 0.5 * b.ba_mm, 3) if foil_tree["allBendsParallel"] else round(b.hinge_origin_2d[0], 3)
        bends_out.append({
            "bendOrder": b.bend_order,
            "bendAngleDeg": b.included_beta_deg,
            "innerRadiusMm": b.inner_radius_mm,
            "bendLengthMm": b.bend_length_mm,
            "bendPositionMm": pos_mm,
            "bendAllowanceMm": b.ba_mm,
            "bendDeductionMm": b.bd_mm,
            "direction": b.direction,
            "bendKind": b.bend_kind,
            "isVirtualBend": b.is_virtual_bend,
            "effectiveKFactor": b.k_eff,
        })
        if idx + 1 < len(flat.straight_legs_mm):
            run_pos += b.ba_mm + flat.straight_legs_mm[idx + 1]

    flat_bend_lines = [
        {
            "bendId": b.bend_id,
            "bendOrder": b.bend_order,
            "start": {"xMm": b.p1_2d[0], "yMm": b.p1_2d[1]},
            "end": {"xMm": b.p2_2d[0], "yMm": b.p2_2d[1]},
            "includedAngleBetaDeg": b.included_beta_deg,
            "deflectionAngleThetaDeg": b.theta_deg,
            "direction": b.direction,
            "bendKind": b.bend_kind,
            "innerRadiusMm": b.inner_radius_mm,
            "bendAllowanceMm": b.ba_mm,
            "bendDeductionMm": b.bd_mm,
            "effectiveKFactor": b.k_eff,
            "bendLengthMm": b.bend_length_mm,
            "isVirtualBend": b.is_virtual_bend,
        }
        for b in flat.bends
    ]

    # For simple parallel open chains, match exact analytical straight+BA length; otherwise use 2D flat bounds
    if foil_tree["allBendsParallel"] and flat.bends:
        flat_len_mm = round(float(sum(flat.straight_legs_mm)) + sum(b.ba_mm for b in flat.bends), 4)
        flat_wid_mm = round(max(flat.height_mm, max(b.bend_length_mm for b in flat.bends)), 3)
    else:
        flat_len_mm = flat.width_mm
        flat_wid_mm = flat.height_mm

    tri_count = int(len(tm.faces))
    contour_legacy = [[x, y] for x, y in flat.outer_contour_2d] if flat.outer_contour_2d else [
        [0.0, 0.0], [flat_len_mm, 0.0], [flat_len_mm, flat_wid_mm], [0.0, flat_wid_mm]
    ]
    eff_k = flat.bends[0].k_eff if flat.bends else float(k_factor)
    elapsed_ms = round((time.perf_counter() - t0) * 1000.0, 2)

    return {
        "ok": True,
        "error_code": None,
        "part_name": brep.part_name or part_stem,
        "detected_unit": brep.unit,
        "classification": analysis.classification,
        "thickness_mm": analysis.thickness_mm,
        "k_factor": round(eff_k, 4),
        "flat_length_mm": flat_len_mm,
        "flat_width_mm": flat_wid_mm,
        "straight_legs_mm": flat.straight_legs_mm,
        "bends": bends_out,
        "flat_contour_2d": contour_legacy,
        "flat_pattern_2d": {
            "outerContour2D": [{"xMm": x, "yMm": y} for x, y in flat.outer_contour_2d],
            "innerHoleLoops2D": [[{"xMm": x, "yMm": y} for x, y in loop] for loop in flat.inner_hole_loops_2d],
            "bendLines2D": flat_bend_lines,
            "countersinks": [
                {
                    "center": {"xMm": cs["center"][0], "yMm": cs["center"][1]},
                    "throughDiameterMm": cs["throughDiameterMm"],
                    "outerDiameterMm": cs["outerDiameterMm"],
                    "coneAngleDeg": cs["coneAngleDeg"],
                    "flangeId": cs["flangeId"],
                }
                for cs in flat.countersinks
            ],
            "widthMm": flat.width_mm,
            "heightMm": flat.height_mm,
            "flatAreaMm2": flat.flat_area_mm2,
            "hasSelfOverlap": flat.has_self_overlap,
            "overlapPairs": flat.overlap_pairs,
        },
        "foil_hinge_tree": foil_tree,
        "diagnostics": flat.diagnostics,
        "mesh_vertex_count": int(len(tm.vertices)),
        "mesh_face_count": tri_count,
        "mesh_binary_bytes": 12 + tri_count * 84,
        "unfold_elapsed_ms": elapsed_ms,
    }
