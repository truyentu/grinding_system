"""TDD tests for M7 CAD Importer, Assembly Ops (Pivot-Only), and .msim Portable Archives."""

from __future__ import annotations

import hashlib
import io
import json
import zipfile
from pathlib import Path
from typing import Any, Dict

import manifold3d as m3d
import numpy as np
import pytest
import trimesh

from machine_sim.builder.assembly_ops import (
    apply_assembly_operation,
    attach_imported_cad_link,
    clone_machine_package,
    create_blank_manifest,
    matrix_to_rpy_deg,
    rpy_deg_to_matrix,
)
from machine_sim.builder.cad_importer import import_cad_bytes
from machine_sim.builder.package_archive import (
    MAX_ARCHIVE_UNCOMPRESSED_BYTES,
    export_msim_archive,
    import_msim_archive,
)
from machine_sim.core.collision_engine import CollisionEngine
from machine_sim.core.geometry_builder import build_link_solid
from machine_sim.core.kinematic_tree import KinematicTreeSolver, make_origin_transform
from machine_sim.core.manifest_schema import MachineManifest


def _make_step_box(dx: float, dy: float, dz: float, unit: str = "mm") -> bytes:
    """Build a valid ISO-10303-21 AP214 solid box [0..dx, 0..dy, 0..dz] in the given STEP unit."""
    extra = ""
    if unit == "mm":
        unit_block = "( LENGTH_UNIT ( ) NAMED_UNIT ( * ) SI_UNIT ( .MILLI., .METRE. ) )"
    elif unit == "cm":
        unit_block = "( LENGTH_UNIT ( ) NAMED_UNIT ( * ) SI_UNIT ( .CENTI., .METRE. ) )"
    elif unit == "m":
        unit_block = "( LENGTH_UNIT ( ) NAMED_UNIT ( * ) SI_UNIT ( $, .METRE. ) )"
    elif unit == "inch":
        unit_block = "( CONVERSION_BASED_UNIT ( 'INCH', #901 ) LENGTH_UNIT ( ) NAMED_UNIT ( #902 ) )"
        extra = (
            "#900 = ( LENGTH_UNIT ( ) NAMED_UNIT ( * ) SI_UNIT ( .MILLI., .METRE. ) );\n"
            "#901 = LENGTH_MEASURE_WITH_UNIT ( LENGTH_MEASURE ( 25.4 ), #900 );\n"
            "#902 = DIMENSIONAL_EXPONENTS ( 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 );\n"
        )
    else:
        raise ValueError(f"Unsupported synthetic STEP unit: {unit}")

    step_text = f"""ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('Synthetic STEP Box'),'2;1');
FILE_NAME('box.step','2026-11-25T00:00:00',('MachineSim'),('Kamira'),'','','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN {{ 1 0 10303 214 1 1 1 1 }}'));
ENDSEC;
DATA;
#10 = APPLICATION_CONTEXT ( 'automotive design' );
#11 = APPLICATION_PROTOCOL_DEFINITION ( 'international standard', 'automotive_design', 2000, #10 );
#12 = PRODUCT_CONTEXT ( 'part definition', #10, 'mechanical' );
#13 = PRODUCT ( 'Box', 'Box', '', ( #12 ) );
#14 = PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE ( 'ANY', '', #13, .NOT_KNOWN. );
#15 = PRODUCT_DEFINITION_CONTEXT ( 'part definition', #10, 'design' );
#16 = PRODUCT_DEFINITION ( 'design', '', #14, #15 );
#17 = PRODUCT_DEFINITION_SHAPE ( '', '', #16 );
#18 = SHAPE_DEFINITION_REPRESENTATION ( #17, #19 );
#19 = ADVANCED_BREP_SHAPE_REPRESENTATION ( 'Box', ( #20, #30 ), #25 );
#20 = AXIS2_PLACEMENT_3D ( 'NONE', #21, #22, #23 );
#21 = CARTESIAN_POINT ( 'NONE', ( 0.0, 0.0, 0.0 ) );
#22 = DIRECTION ( 'NONE', ( 0.0, 0.0, 1.0 ) );
#23 = DIRECTION ( 'NONE', ( 1.0, 0.0, 0.0 ) );
{extra}#25 = ( GEOMETRIC_REPRESENTATION_CONTEXT ( 3 ) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT ( ( #28 ) ) GLOBAL_UNIT_ASSIGNED_CONTEXT ( ( #26, #27, #29 ) ) REPRESENTATION_CONTEXT ( 'NONE', 'WORKSPACE' ) );
#26 = {unit_block};
#27 = ( NAMED_UNIT ( * ) PLANE_ANGLE_UNIT ( ) SI_UNIT ( $, .RADIAN. ) );
#28 = UNCERTAINTY_MEASURE_WITH_UNIT ( LENGTH_MEASURE ( 1.E-05 ), #26, 'distance_accuracy_value', 'NONE' );
#29 = ( NAMED_UNIT ( * ) SI_UNIT ( $, .STERADIAN. ) SOLID_ANGLE_UNIT ( ) );
#30 = MANIFOLD_SOLID_BREP ( 'Box', #31 );
#31 = CLOSED_SHELL ( 'NONE', ( #40, #50, #60, #70, #80, #90 ) );
#100 = CARTESIAN_POINT ( '', ( 0.0, 0.0, 0.0 ) );
#101 = CARTESIAN_POINT ( '', ( {dx}, 0.0, 0.0 ) );
#102 = CARTESIAN_POINT ( '', ( {dx}, {dy}, 0.0 ) );
#103 = CARTESIAN_POINT ( '', ( 0.0, {dy}, 0.0 ) );
#104 = CARTESIAN_POINT ( '', ( 0.0, 0.0, {dz} ) );
#105 = CARTESIAN_POINT ( '', ( {dx}, 0.0, {dz} ) );
#106 = CARTESIAN_POINT ( '', ( {dx}, {dy}, {dz} ) );
#107 = CARTESIAN_POINT ( '', ( 0.0, {dy}, {dz} ) );
#110 = VERTEX_POINT ( '', #100 );
#111 = VERTEX_POINT ( '', #101 );
#112 = VERTEX_POINT ( '', #102 );
#113 = VERTEX_POINT ( '', #103 );
#114 = VERTEX_POINT ( '', #104 );
#115 = VERTEX_POINT ( '', #105 );
#116 = VERTEX_POINT ( '', #106 );
#117 = VERTEX_POINT ( '', #107 );
#120 = DIRECTION ( '', ( 1.0, 0.0, 0.0 ) );
#121 = DIRECTION ( '', ( -1.0, 0.0, 0.0 ) );
#122 = DIRECTION ( '', ( 0.0, 1.0, 0.0 ) );
#123 = DIRECTION ( '', ( 0.0, -1.0, 0.0 ) );
#124 = DIRECTION ( '', ( 0.0, 0.0, 1.0 ) );
#125 = DIRECTION ( '', ( 0.0, 0.0, -1.0 ) );
#130 = VECTOR ( '', #120, 1.0 );
#131 = VECTOR ( '', #121, 1.0 );
#132 = VECTOR ( '', #122, 1.0 );
#133 = VECTOR ( '', #123, 1.0 );
#134 = VECTOR ( '', #124, 1.0 );
#135 = VECTOR ( '', #125, 1.0 );
#140 = LINE ( '', #100, #130 );
#141 = LINE ( '', #101, #132 );
#142 = LINE ( '', #102, #131 );
#143 = LINE ( '', #103, #133 );
#144 = LINE ( '', #104, #130 );
#145 = LINE ( '', #105, #132 );
#146 = LINE ( '', #106, #131 );
#147 = LINE ( '', #107, #133 );
#148 = LINE ( '', #100, #134 );
#149 = LINE ( '', #101, #134 );
#150 = LINE ( '', #102, #134 );
#151 = LINE ( '', #103, #134 );
#160 = EDGE_CURVE ( '', #110, #111, #140, .T. );
#161 = EDGE_CURVE ( '', #111, #112, #141, .T. );
#162 = EDGE_CURVE ( '', #112, #113, #142, .T. );
#163 = EDGE_CURVE ( '', #113, #110, #143, .T. );
#164 = EDGE_CURVE ( '', #114, #115, #144, .T. );
#165 = EDGE_CURVE ( '', #115, #116, #145, .T. );
#166 = EDGE_CURVE ( '', #116, #117, #146, .T. );
#167 = EDGE_CURVE ( '', #117, #114, #147, .T. );
#168 = EDGE_CURVE ( '', #110, #114, #148, .T. );
#169 = EDGE_CURVE ( '', #111, #115, #149, .T. );
#170 = EDGE_CURVE ( '', #112, #116, #150, .T. );
#171 = EDGE_CURVE ( '', #113, #117, #151, .T. );
#40 = ADVANCED_FACE ( '', ( #240 ), #340, .T. );
#240 = FACE_OUTER_BOUND ( '', #241, .T. );
#241 = EDGE_LOOP ( '', ( #400, #401, #402, #403 ) );
#400 = ORIENTED_EDGE ( '', *, *, #163, .F. );
#401 = ORIENTED_EDGE ( '', *, *, #162, .F. );
#402 = ORIENTED_EDGE ( '', *, *, #161, .F. );
#403 = ORIENTED_EDGE ( '', *, *, #160, .F. );
#340 = PLANE ( '', #341 );
#341 = AXIS2_PLACEMENT_3D ( '', #100, #125, #120 );
#50 = ADVANCED_FACE ( '', ( #250 ), #350, .T. );
#250 = FACE_OUTER_BOUND ( '', #251, .T. );
#251 = EDGE_LOOP ( '', ( #410, #411, #412, #413 ) );
#410 = ORIENTED_EDGE ( '', *, *, #164, .T. );
#411 = ORIENTED_EDGE ( '', *, *, #165, .T. );
#412 = ORIENTED_EDGE ( '', *, *, #166, .T. );
#413 = ORIENTED_EDGE ( '', *, *, #167, .T. );
#350 = PLANE ( '', #351 );
#351 = AXIS2_PLACEMENT_3D ( '', #104, #124, #120 );
#60 = ADVANCED_FACE ( '', ( #260 ), #360, .T. );
#260 = FACE_OUTER_BOUND ( '', #261, .T. );
#261 = EDGE_LOOP ( '', ( #420, #421, #422, #423 ) );
#420 = ORIENTED_EDGE ( '', *, *, #160, .T. );
#421 = ORIENTED_EDGE ( '', *, *, #169, .T. );
#422 = ORIENTED_EDGE ( '', *, *, #164, .F. );
#423 = ORIENTED_EDGE ( '', *, *, #168, .F. );
#360 = PLANE ( '', #361 );
#361 = AXIS2_PLACEMENT_3D ( '', #100, #123, #120 );
#70 = ADVANCED_FACE ( '', ( #270 ), #370, .T. );
#270 = FACE_OUTER_BOUND ( '', #271, .T. );
#271 = EDGE_LOOP ( '', ( #430, #431, #432, #433 ) );
#430 = ORIENTED_EDGE ( '', *, *, #161, .T. );
#431 = ORIENTED_EDGE ( '', *, *, #170, .T. );
#432 = ORIENTED_EDGE ( '', *, *, #165, .F. );
#433 = ORIENTED_EDGE ( '', *, *, #169, .F. );
#370 = PLANE ( '', #371 );
#371 = AXIS2_PLACEMENT_3D ( '', #101, #120, #122 );
#80 = ADVANCED_FACE ( '', ( #280 ), #380, .T. );
#280 = FACE_OUTER_BOUND ( '', #281, .T. );
#281 = EDGE_LOOP ( '', ( #440, #441, #442, #443 ) );
#440 = ORIENTED_EDGE ( '', *, *, #162, .T. );
#441 = ORIENTED_EDGE ( '', *, *, #171, .T. );
#442 = ORIENTED_EDGE ( '', *, *, #166, .F. );
#443 = ORIENTED_EDGE ( '', *, *, #170, .F. );
#380 = PLANE ( '', #381 );
#381 = AXIS2_PLACEMENT_3D ( '', #102, #122, #121 );
#90 = ADVANCED_FACE ( '', ( #290 ), #390, .T. );
#290 = FACE_OUTER_BOUND ( '', #291, .T. );
#291 = EDGE_LOOP ( '', ( #450, #451, #452, #453 ) );
#450 = ORIENTED_EDGE ( '', *, *, #163, .T. );
#451 = ORIENTED_EDGE ( '', *, *, #168, .T. );
#452 = ORIENTED_EDGE ( '', *, *, #167, .F. );
#453 = ORIENTED_EDGE ( '', *, *, #171, .F. );
#390 = PLANE ( '', #391 );
#391 = AXIS2_PLACEMENT_3D ( '', #103, #121, #123 );
ENDSEC;
END-ISO-10303-21;
"""
    return step_text.encode("utf-8")


def _world_mesh_vertices(
    manifest: MachineManifest,
    machine_dir: Path,
    kin_poses: Dict[str, np.ndarray],
) -> Dict[str, np.ndarray]:
    out: Dict[str, np.ndarray] = {}
    for link in manifest.links:
        solid = build_link_solid(link, base_dir=machine_dir)
        verts = np.asarray(solid.trimesh.vertices, dtype=np.float64)
        pose = kin_poses[link.id]
        out[link.id] = (pose[:3, :3] @ verts.T).T + pose[:3, 3]
    return out


def test_cad_importer_step_mm_inch_override_and_multi_format(tmp_path: Path) -> None:
    machine_dir = tmp_path / "cad_machine"
    machine_dir.mkdir(parents=True)

    # 1. Real ISO-10303-21 STEP box (100 x 50 x 20 mm) with source_unit='auto'
    step_mm_bytes = _make_step_box(100.0, 50.0, 20.0, unit="mm")
    res_step = import_cad_bytes(
        step_mm_bytes,
        filename="spindle_head.step",
        machine_dir=machine_dir,
        link_id="spindle_head",
        source_unit="auto",
    )
    assert res_step.detected_unit == "mm"
    assert res_step.applied_scale_to_mm == pytest.approx(1000.0, abs=1e-6)
    assert res_step.bounds.bbox_extents_mm == pytest.approx([100.0, 50.0, 20.0], abs=0.1)
    assert res_step.bounds.centroid_mm == pytest.approx([50.0, 25.0, 10.0], abs=0.1)
    assert res_step.bounds.bottom_center_mm == pytest.approx([50.0, 25.0, 0.0], abs=0.1)
    assert res_step.bounds.top_center_mm == pytest.approx([50.0, 25.0, 20.0], abs=0.1)
    assert res_step.bounds.is_watertight is True
    assert (machine_dir / "cad_raw" / "spindle_head.step").read_bytes() == step_mm_bytes
    assert (machine_dir / "meshes" / "spindle_head.stl").is_file()

    # 2. Inch STEP box (2.0 x 1.0 x 0.5 inch -> 50.8 x 25.4 x 12.7 mm)
    step_in_bytes = _make_step_box(2.0, 1.0, 0.5, unit="inch")
    res_in = import_cad_bytes(
        step_in_bytes,
        filename="inch_block.stp",
        machine_dir=machine_dir,
        link_id="inch_block",
        source_unit="auto",
    )
    assert res_in.detected_unit == "inch"
    assert res_in.bounds.bbox_extents_mm == pytest.approx([50.8, 25.4, 12.7], abs=0.1)

    # 3. Meter-tagged STEP authored with mm numbers (100x50x20) overridden via source_unit='mm'
    step_m_bug_bytes = _make_step_box(100.0, 50.0, 20.0, unit="m")
    res_override = import_cad_bytes(
        step_m_bug_bytes,
        filename="m_tagged_mm.step",
        machine_dir=machine_dir,
        link_id="m_tagged_mm",
        source_unit="mm",
    )
    assert res_override.detected_unit == "mm"
    assert res_override.bounds.bbox_extents_mm == pytest.approx([100.0, 50.0, 20.0], abs=0.1)

    # 4. STL (inch & cm), OBJ, PLY, GLB
    box_2x1x05 = trimesh.creation.box([2.0, 1.0, 0.5])
    res_stl_in = import_cad_bytes(
        bytes(box_2x1x05.export(file_type="stl")),
        filename="plate.stl",
        machine_dir=machine_dir,
        link_id="plate_in",
        source_unit="inch",
    )
    assert res_stl_in.applied_scale_to_mm == pytest.approx(25.4, abs=1e-6)
    assert res_stl_in.bounds.bbox_extents_mm == pytest.approx([50.8, 25.4, 12.7], abs=0.05)

    obj_box = trimesh.creation.box([60.0, 40.0, 30.0])
    res_obj = import_cad_bytes(
        str(obj_box.export(file_type="obj")).encode("utf-8"),
        filename="slide.obj",
        machine_dir=machine_dir,
        link_id="slide_obj",
        source_unit="auto",
    )
    assert res_obj.bounds.bbox_extents_mm == pytest.approx([60.0, 40.0, 30.0], abs=0.05)

    ply_box = trimesh.creation.box([40.0, 30.0, 20.0])
    res_ply = import_cad_bytes(
        bytes(ply_box.export(file_type="ply")),
        filename="guard.ply",
        machine_dir=machine_dir,
        link_id="guard_ply",
        source_unit="auto",
    )
    assert res_ply.bounds.bbox_extents_mm == pytest.approx([40.0, 30.0, 20.0], abs=0.05)

    glb_box = trimesh.creation.box([0.08, 0.04, 0.02])
    res_glb_m = import_cad_bytes(
        bytes(glb_box.export(file_type="glb")),
        filename="head.glb",
        machine_dir=machine_dir,
        link_id="head_glb",
        source_unit="m",
    )
    assert res_glb_m.bounds.bbox_extents_mm == pytest.approx([80.0, 40.0, 20.0], abs=0.05)

    # 5. High-poly decimation (> max_faces)
    hi_poly = trimesh.creation.icosphere(subdivisions=6, radius=25.0)
    assert len(hi_poly.faces) > 80_000
    res_dec = import_cad_bytes(
        bytes(hi_poly.export(file_type="stl")),
        filename="hi_sphere.stl",
        machine_dir=machine_dir,
        link_id="hi_sphere",
        source_unit="mm",
        max_faces=10_000,
    )
    assert res_dec.bounds.face_count <= 10_000
    assert res_dec.bounds.bbox_extents_mm == pytest.approx([50.0, 50.0, 50.0], abs=2.0)

    # 6. Safety rejections
    with pytest.raises(ValueError):
        import_cad_bytes(b"abc", filename="bad.dwg", machine_dir=machine_dir)
    with pytest.raises(ValueError):
        import_cad_bytes(b"", filename="empty.stl", machine_dir=machine_dir)
    with pytest.raises(ValueError):
        import_cad_bytes(b"NOT A STEP", filename="corrupt.step", machine_dir=machine_dir)


def test_pivot_only_keep_world_pose_zero_jump_and_clean_orbit(tmp_path: Path) -> None:
    """Assemble multi-part STL machine in CAD World Coordinates, shift revolute pivot to
    (250, 120, 340) with keep_world_pose=True, verify < 1e-4 mm vertex drift at home
    and clean rotation around (250, 120, 340).
    """
    m_dir = tmp_path / "cad_world_grinder"
    m_dir.mkdir(parents=True)
    manifest = create_blank_manifest(
        "cad_world_grinder",
        display_name="CAD World Grinder",
        machine_category="grinder",
        world_up="+Z",
    )

    # Rotary head STL located in CAD world coords centered at (250, 120, 340), off-center lug at +30 X
    head_mesh = trimesh.creation.box([80.0, 60.0, 40.0])
    head_mesh.apply_translation([250.0, 120.0, 340.0])
    head_res = import_cad_bytes(
        bytes(head_mesh.export(file_type="stl")),
        filename="rotary_head.stl",
        machine_dir=m_dir,
        link_id="rotary_head",
        source_unit="mm",
    )
    manifest, j_c_id = attach_imported_cad_link(
        manifest,
        head_res,
        parent_link_id="base_link",
        joint_type="revolute",
        joint_id="J_C",
        axis_name="C",
        origin_xyz=(0.0, 0.0, 0.0),
        origin_rpy=(0.0, 0.0, 0.0),
    )
    assert j_c_id == "J_C"

    # Grandchild spindle STL in CAD world coords centered at (280, 120, 390)
    spindle_mesh = trimesh.creation.cylinder(radius=15.0, height=60.0, sections=32)
    spindle_mesh.apply_translation([280.0, 120.0, 390.0])
    spindle_res = import_cad_bytes(
        bytes(spindle_mesh.export(file_type="stl")),
        filename="spindle_nose.stl",
        machine_dir=m_dir,
        link_id="spindle_nose",
        source_unit="mm",
    )
    manifest, _ = attach_imported_cad_link(
        manifest,
        spindle_res,
        parent_link_id="rotary_head",
        joint_type="fixed",
        joint_id="J_spindle",
        origin_xyz=(0.0, 0.0, 0.0),
        origin_rpy=(0.0, 0.0, 0.0),
    )

    # Attach workpiece mount on rotary_head in CAD world coordinates
    manifest, _ = apply_assembly_operation(
        manifest,
        m_dir,
        {
            "op": "set_mount",
            "mount_name": "workpiece",
            "parent_link": "rotary_head",
            "origin_xyz": [280.0, 120.0, 420.0],
            "origin_rpy": [0.0, 0.0, 0.0],
        },
    )

    solver_before = KinematicTreeSolver(manifest)
    state_before = solver_before.solve(enforce_limits=False)
    verts_before = _world_mesh_vertices(manifest, m_dir, state_before.link_poses)
    mount_before = state_before.mount_poses["workpiece"].copy()

    # Pivot-Only re-center J_C to (250, 120, 340) with non-trivial RPY [10, -15, 30]
    manifest_after, dirty_links = apply_assembly_operation(
        manifest,
        m_dir,
        {
            "op": "update_joint",
            "joint_id": "J_C",
            "patch": {
                "type": "revolute",
                "origin_xyz": [250.0, 120.0, 340.0],
                "origin_rpy": [10.0, -15.0, 30.0],
                "axis": [0.0, 0.0, 1.0],
                "continuous": True,
            },
            "axis_name": "C",
            "keep_world_pose": True,
        },
    )
    assert "rotary_head" in dirty_links
    assert manifest_after.get_link("rotary_head").geometry.model_extra["mesh_revision"] == 2

    solver_after = KinematicTreeSolver(manifest_after)
    state_after = solver_after.solve(enforce_limits=False)
    verts_after = _world_mesh_vertices(manifest_after, m_dir, state_after.link_poses)

    # Zero-jump invariant across parent, child, and grandchild links + mount
    max_drift_mm = 0.0
    for lid in ("base_link", "rotary_head", "spindle_nose"):
        assert verts_before[lid].shape == verts_after[lid].shape
        # Match vertices in case STL writer preserved vertex ordering
        drift = float(np.max(np.linalg.norm(verts_before[lid] - verts_after[lid], axis=1)))
        max_drift_mm = max(max_drift_mm, drift)

    mount_drift = float(
        np.linalg.norm(mount_before[:3, 3] - state_after.mount_poses["workpiece"][:3, 3])
    )
    assert max_drift_mm < 1e-4, f"Expected < 1e-4 mm vertex drift, got {max_drift_mm}"
    assert mount_drift < 1e-4

    # Rotating J_C now orbits around (250, 120, 340) along the tilted local Z axis!
    rot_state = solver_after.solve({"C": 90.0}, enforce_limits=False)
    pivot_world = np.array([250.0, 120.0, 340.0])
    # Mount at (280, 120, 420) sits at fixed radial distance from pivot_world
    dist_home = float(np.linalg.norm(mount_before[:3, 3] - pivot_world))
    dist_rot = float(np.linalg.norm(rot_state.mount_poses["workpiece"][:3, 3] - pivot_world))
    assert dist_rot == pytest.approx(dist_home, abs=1e-4)
    # And its world position actually moved by > 20 mm around the pivot
    assert (
        float(
            np.linalg.norm(
                rot_state.mount_poses["workpiece"][:3, 3] - mount_before[:3, 3]
            )
        )
        > 20.0
    )


def test_assembly_ops_links_reparent_cycles_mounts_sensors_and_pneumatic(tmp_path: Path) -> None:
    m_dir = tmp_path / "asm_ops"
    m_dir.mkdir(parents=True)
    manifest = create_blank_manifest("asm_ops", world_up="+Y")
    assert manifest.world_up == "+Y"
    assert manifest.root_link_id == "base_link"

    # Add two primitive links: column -> carriage -> finger
    manifest, _ = apply_assembly_operation(
        manifest,
        m_dir,
        {
            "op": "add_primitive_link",
            "link_id": "column",
            "geometry": {"type": "box", "size": [100.0, 300.0, 100.0], "color_hex": "#475569"},
            "visibility_group": "SHELL_FRAME",
            "parent_link_id": "base_link",
            "joint": {
                "id": "J_col",
                "type": "fixed",
                "origin_xyz": [50.0, 190.0, 0.0],
                "origin_rpy": [0.0, 0.0, 15.0],
            },
        },
    )
    manifest, _ = apply_assembly_operation(
        manifest,
        m_dir,
        {
            "op": "add_primitive_link",
            "link_id": "carriage",
            "geometry": {"type": "cylinder", "radius": 20.0, "length": 80.0},
            "parent_link_id": "column",
            "joint": {
                "id": "J_car",
                "type": "prismatic",
                "origin_xyz": [20.0, 40.0, 10.0],
                "origin_rpy": [5.0, -10.0, 0.0],
                "axis": [0.0, 1.0, 0.0],
                "limits": [-50.0, 50.0],
            },
            "axis_name": "Y",
        },
    )
    manifest, _ = apply_assembly_operation(
        manifest,
        m_dir,
        {
            "op": "add_primitive_link",
            "link_id": "finger",
            "geometry": {"type": "box", "size": [30.0, 20.0, 20.0]},
            "parent_link_id": "carriage",
            "joint": {
                "id": "J_finger",
                "type": "fixed",
                "origin_xyz": [0.0, 30.0, 0.0],
                "origin_rpy": [0.0, 0.0, 0.0],
            },
        },
    )

    # Pneumatic 2-pos update
    manifest, _ = apply_assembly_operation(
        manifest,
        m_dir,
        {
            "op": "update_joint",
            "joint_id": "J_finger",
            "patch": {
                "pneumatic_2pos": {"enabled": True, "stroke_retracted": 0.0, "stroke_extended": 45.0},
                "axis": [1.0, 0.0, 0.0],
            },
            "axis_name": "CLAMP",
            "keep_world_pose": False,
        },
    )
    j_finger = manifest.get_joint("J_finger")
    assert j_finger.type == "prismatic"
    assert j_finger.limits == (0.0, 45.0)
    assert manifest.axis_mapping["CLAMP"] == "J_finger"

    # Update link color
    manifest, dirty = apply_assembly_operation(
        manifest,
        m_dir,
        {"op": "update_link", "link_id": "finger", "patch": {"color_hex": "#22c55e"}},
    )
    assert "finger" in dirty
    assert manifest.get_link("finger").geometry.color_hex == "#22c55e"

    # Mount & sensor authoring
    manifest, _ = apply_assembly_operation(
        manifest,
        m_dir,
        {
            "op": "set_mount",
            "mount_name": "active_tool",
            "parent_link": "finger",
            "origin_xyz": [15.0, 0.0, 0.0],
            "origin_rpy": [0.0, 0.0, 0.0],
        },
    )
    manifest, _ = apply_assembly_operation(
        manifest,
        m_dir,
        {
            "op": "upsert_sensor",
            "sensor": {
                "id": "S_PROBE",
                "type": "contact_probe",
                "sensor_link": "carriage",
                "target_group": "workpiece",
                "plc_input": "IN21",
                "overtravel_limit_mm": 2.0,
            },
        },
    )
    assert len(manifest.virtual_sensors) == 1

    # Reparent cycle rejection: column cannot be reparented under finger
    with pytest.raises(ValueError):
        apply_assembly_operation(
            manifest,
            m_dir,
            {"op": "reparent_link", "link_id": "column", "new_parent_link_id": "finger"},
        )

    # Reparent finger directly under base_link with keep_world_pose=True
    pose_finger_before = KinematicTreeSolver(manifest).solve(enforce_limits=False).link_poses["finger"]
    manifest, _ = apply_assembly_operation(
        manifest,
        m_dir,
        {
            "op": "reparent_link",
            "link_id": "finger",
            "new_parent_link_id": "base_link",
            "keep_world_pose": True,
        },
    )
    pose_finger_after = KinematicTreeSolver(manifest).solve(enforce_limits=False).link_poses["finger"]
    assert np.allclose(pose_finger_before, pose_finger_after, atol=1e-7)

    # Cannot remove root link
    with pytest.raises(ValueError):
        apply_assembly_operation(manifest, m_dir, {"op": "remove_link", "link_id": "base_link"})

    # Add collision rule referencing 'carriage' then remove 'carriage' -> cleans sensors/mapping/rules!
    manifest_dict = manifest.model_dump()
    manifest_dict["collision_rules"]["watchlist"] = [["carriage", "finger"]]
    manifest_dict["collision_rules"]["pairs"] = [
        {"a": "carriage", "b": "base_link", "policy": "IGNORE"}
    ]
    manifest = MachineManifest.model_validate(manifest_dict)

    manifest, _ = apply_assembly_operation(
        manifest,
        m_dir,
        {"op": "remove_link", "link_id": "carriage", "reparent_children_to_parent": True},
    )
    assert "Y" not in manifest.axis_mapping
    assert manifest.virtual_sensors == []
    assert manifest.collision_rules.watchlist == []
    assert manifest.collision_rules.pairs == []

    # Remove mount & sensor ops
    manifest, _ = apply_assembly_operation(
        manifest, m_dir, {"op": "remove_mount", "mount_name": "active_tool"}
    )
    assert "active_tool" not in manifest.mounts


def test_msim_archive_roundtrip_and_security_guards(tmp_path: Path) -> None:
    src_dir = tmp_path / "src_machine"
    src_dir.mkdir()
    manifest = create_blank_manifest("src_machine", display_name="Portable Grinder")
    box_mesh = trimesh.creation.box([80.0, 60.0, 40.0])
    cad_res = import_cad_bytes(
        bytes(box_mesh.export(file_type="stl")),
        filename="head.stl",
        machine_dir=src_dir,
        link_id="head",
    )
    manifest, _ = attach_imported_cad_link(
        manifest,
        cad_res,
        parent_link_id="base_link",
        joint_type="prismatic",
        axis_name="X",
        origin_xyz=(0.0, 0.0, 60.0),
    )
    (src_dir / "sample_cycle.json").write_text(
        json.dumps({"cycle_name": "Demo", "waypoints": []}), encoding="utf-8"
    )

    archive_bytes = export_msim_archive(manifest, src_dir)
    with zipfile.ZipFile(io.BytesIO(archive_bytes), "r") as zf:
        names = set(zf.namelist())
        assert {"msim_package.json", "machine.json", "meshes/head.stl", "sample_cycle.json"} <= names
        pkg_meta = json.loads(zf.read("msim_package.json").decode("utf-8"))
        assert pkg_meta["format_version"] == "1.0"
        assert pkg_meta["machine_id"] == "src_machine"
        assert hashlib.sha256(zf.read("meshes/head.stl")).hexdigest() == pkg_meta["sha256"]["meshes/head.stl"]

    # Round-trip import under new ID & verify FK + Collision solve cleanly
    import_root = tmp_path / "imported_store"
    import_root.mkdir()
    imp_manifest, imp_dir, persisted = import_msim_archive(
        archive_bytes, import_root, machine_id_override="portable_copy", persist=True
    )
    assert persisted is True
    assert imp_manifest.machine_id == "portable_copy"
    assert (imp_dir / "meshes" / "head.stl").is_file()
    solids_src = {l.id: build_link_solid(l, base_dir=src_dir) for l in manifest.links}
    solids_imp = {l.id: build_link_solid(l, base_dir=imp_dir) for l in imp_manifest.links}
    st_src = KinematicTreeSolver(manifest).solve({"X": 15.0}, enforce_limits=False)
    st_imp = KinematicTreeSolver(imp_manifest).solve({"X": 15.0}, enforce_limits=False)
    assert np.allclose(st_src.link_poses["head"], st_imp.link_poses["head"], atol=1e-7)
    rep_src = CollisionEngine(manifest, solids_src).check(st_src)
    rep_imp = CollisionEngine(imp_manifest, solids_imp).check(st_imp)
    assert rep_src.has_fatal_crash == rep_imp.has_fatal_crash

    # Security 1: Zip-Slip traversal '..'
    bad_slip = io.BytesIO()
    with zipfile.ZipFile(bad_slip, "w") as zf:
        zf.writestr("../escape.txt", b"pwned")
        zf.writestr("machine.json", json.dumps(manifest.model_dump()))
    with pytest.raises(ValueError):
        import_msim_archive(bad_slip.getvalue(), import_root, persist=False)

    # Security 2: Absolute, Windows drive path, and symlink entry
    for bad_name in ("/etc/passwd", "C:\\evil.txt"):
        bad_abs = io.BytesIO()
        with zipfile.ZipFile(bad_abs, "w") as zf:
            zf.writestr(bad_name, b"pwned")
            zf.writestr("machine.json", json.dumps(manifest.model_dump()))
        with pytest.raises(ValueError):
            import_msim_archive(bad_abs.getvalue(), import_root, persist=False)

    bad_sym = io.BytesIO()
    with zipfile.ZipFile(bad_sym, "w") as zf:
        s_info = zipfile.ZipInfo("meshes/link_escape")
        s_info.create_system = 3
        s_info.external_attr = (0o120777 << 16)
        zf.writestr(s_info, b"/etc/passwd")
        zf.writestr("machine.json", json.dumps(manifest.model_dump()))
    with pytest.raises(ValueError):
        import_msim_archive(bad_sym.getvalue(), import_root, persist=False)

    # Security 3: Uncompressed bomb > 200 MB
    bad_bomb = io.BytesIO()
    with zipfile.ZipFile(bad_bomb, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        info = zipfile.ZipInfo("meshes/huge.stl")
        # Write 205 MB of zeros compressed (only ~200 KB in RAM!)
        zf.writestr(info, b"\x00" * (MAX_ARCHIVE_UNCOMPRESSED_BYTES + 1024 * 1024))
    with pytest.raises(ValueError):
        import_msim_archive(bad_bomb.getvalue(), import_root, persist=False)

    # Security 4: SHA-256 tamper rejection
    tampered = io.BytesIO()
    with zipfile.ZipFile(io.BytesIO(archive_bytes), "r") as zin, zipfile.ZipFile(tampered, "w") as zout:
        for item in zin.infolist():
            data = zin.read(item.filename)
            if item.filename == "sample_cycle.json":
                data = b'{"tampered": true}'
            zout.writestr(item.filename, data)
    with pytest.raises(ValueError):
        import_msim_archive(tampered.getvalue(), import_root, persist=False)


def test_rpy_matrix_roundtrip_including_gimbal_lock() -> None:
    for rpy in ([0.0, 0.0, 0.0], [15.0, -32.5, 110.0], [0.0, 90.0, 42.0], [0.0, -90.0, -75.0]):
        r1 = rpy_deg_to_matrix(rpy)
        rpy_back = matrix_to_rpy_deg(r1)
        r2 = rpy_deg_to_matrix(rpy_back)
        assert np.allclose(r1, r2, atol=1e-11)
