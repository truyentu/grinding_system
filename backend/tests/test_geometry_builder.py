"""TDD tests for machine_sim.core.geometry_builder (manifold3d + trimesh + GLB)."""

from __future__ import annotations

import io
import math
from pathlib import Path

import numpy as np
import pytest
import trimesh

from machine_sim.core.geometry_builder import (
    LinkSolid,
    build_link_solid,
    build_workpiece_blank_solid,
    export_solid_to_glb,
)
from machine_sim.core.manifest_schema import (
    BoxGeometrySpec,
    CylinderGeometrySpec,
    ExtrudedProfileGeometrySpec,
    MeshGeometrySpec,
    RevolvedProfileGeometrySpec,
)


def test_box_volume_watertight_and_surface_points() -> None:
    spec = BoxGeometrySpec(type="box", size=(40.0, 25.0, 10.0), color_hex="#336699")
    solid = build_link_solid(spec)

    assert isinstance(solid, LinkSolid)
    assert solid.trimesh.is_watertight
    assert not solid.manifold.is_empty()
    assert solid.color_hex == "#336699"
    assert solid.manifold.volume() == pytest.approx(40.0 * 25.0 * 10.0, rel=1e-6)
    assert solid.trimesh.volume == pytest.approx(10000.0, rel=1e-6)

    # Centered at origin
    bounds = solid.trimesh.bounds
    np.testing.assert_allclose(bounds[0], [-20.0, -12.5, -5.0], atol=1e-5)
    np.testing.assert_allclose(bounds[1], [20.0, 12.5, 5.0], atol=1e-5)
    assert solid.surface_points.ndim == 2
    assert solid.surface_points.shape[1] == 3
    assert solid.surface_points.shape[0] >= 100


def test_cylinder_volume_centered_along_z() -> None:
    spec = CylinderGeometrySpec(type="cylinder", radius=15.0, length=80.0, sections=96)
    solid = build_link_solid(spec)

    analytical = math.pi * (15.0**2) * 80.0
    assert solid.trimesh.is_watertight
    assert solid.manifold.volume() == pytest.approx(analytical, rel=5e-3)
    bounds = solid.trimesh.bounds
    assert bounds[0][2] == pytest.approx(-40.0, abs=1e-4)
    assert bounds[1][2] == pytest.approx(40.0, abs=1e-4)


def test_revolved_profile_1a1_wheel_ccw_and_cw_identical_volume() -> None:
    # Hollow 1A1 grinding wheel: OD=125 mm (r=62.5), bore=32 mm (r=16.0), width=10 mm
    ccw_profile = [
        (16.0, -5.0),
        (62.5, -5.0),
        (62.5, 5.0),
        (16.0, 5.0),
    ]
    cw_profile = list(reversed(ccw_profile))

    spec_ccw = RevolvedProfileGeometrySpec(
        type="revolved_profile",
        profile_rz=ccw_profile,
        abrasive_segments=[(1, 2)],
        sections=96,
        color_hex="#cccccc",
    )
    spec_cw = RevolvedProfileGeometrySpec(
        type="revolved_profile",
        profile_rz=cw_profile,
        abrasive_segments=[(1, 2)],
        sections=96,
        color_hex="#cccccc",
    )

    solid_ccw = build_link_solid(spec_ccw)
    solid_cw = build_link_solid(spec_cw)

    analytical = math.pi * (62.5**2 - 16.0**2) * 10.0
    assert solid_ccw.trimesh.is_watertight
    assert solid_cw.trimesh.is_watertight
    assert solid_ccw.manifold.volume() == pytest.approx(analytical, rel=5e-3)
    assert solid_cw.manifold.volume() == pytest.approx(solid_ccw.manifold.volume(), rel=1e-6)
    assert solid_ccw.abrasive_segments == [(1, 2)]


def test_extruded_profile_c_frame_ccw_and_cw_exact_volume() -> None:
    # Concave C-frame profile in XY: 600x800 outer minus 350x300 throat cutout
    # Area = 600*800 - 350*300 = 480000 - 105000 = 375000 mm^2
    c_frame_ccw = [
        (0.0, 0.0),
        (600.0, 0.0),
        (600.0, 800.0),
        (0.0, 800.0),
        (0.0, 550.0),
        (350.0, 550.0),
        (350.0, 250.0),
        (0.0, 250.0),
    ]
    c_frame_cw = list(reversed(c_frame_ccw))
    depth = 60.0
    expected_vol = 375_000.0 * depth

    solid_ccw = build_link_solid(
        ExtrudedProfileGeometrySpec(
            type="extruded_profile",
            profile_xy=c_frame_ccw,
            extrude_depth=depth,
        )
    )
    solid_cw = build_link_solid(
        ExtrudedProfileGeometrySpec(
            type="extruded_profile",
            profile_xy=c_frame_cw,
            extrude_depth=depth,
        )
    )

    assert solid_ccw.trimesh.is_watertight
    assert solid_cw.trimesh.is_watertight
    assert solid_ccw.manifold.volume() == pytest.approx(expected_vol, rel=1e-5)
    assert solid_cw.manifold.volume() == pytest.approx(expected_vol, rel=1e-5)


def test_mesh_loading_stl_and_glb_and_non_watertight_hull_fallback(
    tmp_path: Path,
) -> None:
    # 1. Watertight STL with scaling
    box_mesh = trimesh.creation.box(extents=[10.0, 20.0, 30.0])
    stl_path = tmp_path / "part.stl"
    box_mesh.export(stl_path)

    solid_stl = build_link_solid(
        MeshGeometrySpec(type="mesh", uri="part.stl", scale=2.0),
        base_dir=tmp_path,
    )
    assert solid_stl.trimesh.is_watertight
    assert solid_stl.manifold.volume() == pytest.approx(
        10.0 * 20.0 * 30.0 * (2.0**3), rel=1e-4
    )

    # 2. Watertight GLB
    glb_path = tmp_path / "part.glb"
    box_mesh.export(glb_path)
    solid_glb = build_link_solid(
        MeshGeometrySpec(type="mesh", uri="part.glb", scale=1.0),
        base_dir=tmp_path,
    )
    assert solid_glb.trimesh.is_watertight
    assert solid_glb.manifold.volume() == pytest.approx(6000.0, rel=1e-4)

    # 3. Non-watertight mesh (remove 2 faces from a box) -> convex-hull fallback
    broken = trimesh.creation.box(extents=[20.0, 20.0, 20.0])
    broken_open = trimesh.Trimesh(
        vertices=broken.vertices.copy(),
        faces=broken.faces[:-2].copy(),
        process=False,
    )
    assert not broken_open.is_watertight
    broken_path = tmp_path / "open_shell.stl"
    broken_open.export(broken_path)

    solid_hull = build_link_solid(
        MeshGeometrySpec(type="mesh", uri="open_shell.stl"),
        base_dir=tmp_path,
    )
    assert solid_hull.trimesh.is_watertight
    assert not solid_hull.manifold.is_empty()
    assert solid_hull.manifold.volume() == pytest.approx(8000.0, rel=1e-4)


def test_build_workpiece_blank_solid_geometry_and_stickout() -> None:
    solid = build_workpiece_blank_solid(
        diameter_mm=12.0,
        length_mm=75.0,
        stickout_mm=50.0,
    )
    analytical = math.pi * (6.0**2) * 75.0
    assert solid.trimesh.is_watertight
    assert solid.manifold.volume() == pytest.approx(analytical, rel=5e-3)
    bounds = solid.trimesh.bounds
    assert bounds[0][2] == pytest.approx(-25.0, abs=1e-4)
    assert bounds[1][2] == pytest.approx(50.0, abs=1e-4)

    with pytest.raises(ValueError):
        build_workpiece_blank_solid(diameter_mm=12.0, length_mm=50.0, stickout_mm=60.0)


def test_export_solid_to_glb_round_trip() -> None:
    solid = build_link_solid(
        BoxGeometrySpec(type="box", size=(30.0, 40.0, 50.0), color_hex="#ff8800")
    )
    glb_bytes = export_solid_to_glb(solid)
    assert isinstance(glb_bytes, bytes)
    assert len(glb_bytes) > 100
    assert glb_bytes[:4] == b"glTF"

    loaded = trimesh.load(io.BytesIO(glb_bytes), file_type="glb")
    if isinstance(loaded, trimesh.Scene):
        mesh = loaded.to_geometry()
    else:
        mesh = loaded
    assert mesh.volume == pytest.approx(30.0 * 40.0 * 50.0, rel=1e-4)
