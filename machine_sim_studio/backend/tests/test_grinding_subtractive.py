"""Strict TDD tests for Milestone M3: base_plugin binary codec, GrindingSubtractivePlugin,
and pure-NumPy 2D planar cross-section edge metrology.
"""

from __future__ import annotations

import io
import json
import math
import struct
from pathlib import Path

import manifold3d as m3d
import numpy as np
import pytest
import trimesh

from machine_sim.core.kinematic_tree import invert_rigid_transform, make_origin_transform
from machine_sim.core.manifest_schema import MachineManifest
from machine_sim.drivers.trajectory_player import TrajectoryPlayer
from machine_sim.plugins.base_plugin import (
    WORKPIECE_MESH_FRAME_TYPE,
    IProcessPlugin,
    MeshData,
    ProcessStepOutput,
    decode_workpiece_mesh_binary,
    encode_workpiece_mesh_binary,
    manifold_to_mesh_data,
)
from machine_sim.plugins.grinding_subtractive import GrindingSubtractivePlugin

STUDIO_ROOT = Path(__file__).resolve().parents[2]
MR_AE20_DIR = STUDIO_ROOT / "machines" / "mr_ae20_4axis_grinder"


def _analytical_two_facet_removed_volume_mm3(
    radius_mm: float,
    primary_deg: float,
    secondary_deg: float,
    land_width_mm: float,
) -> float:
    """Closed-form integral of material removed on y in [0, R] of a cylinder of radius R.

    Height removed:
      h(y) = y * tan(a1)                                    for 0 <= y <= w1
      h(y) = w1 * tan(a1) + (y - w1) * tan(a2)              for w1 <= y <= R
    Chord width at y is 2 * sqrt(R^2 - y^2).
    """
    r = float(radius_mm)
    w1 = float(land_width_mm)
    t1 = math.tan(math.radians(primary_deg))
    t2 = math.tan(math.radians(secondary_deg))

    def f1(a: float, b: float) -> float:
        # integral_a^b 2*y*sqrt(R^2 - y^2) dy = [-2/3 * (R^2 - y^2)^(3/2)]_a^b
        return (-2.0 / 3.0) * (
            max(0.0, r * r - b * b) ** 1.5 - max(0.0, r * r - a * a) ** 1.5
        )

    def f0(a: float, b: float) -> float:
        # integral_a^b 2*sqrt(R^2 - y^2) dy = [y*sqrt(R^2 - y^2) + R^2*asin(y/R)]_a^b
        def antideriv(y: float) -> float:
            return y * math.sqrt(max(0.0, r * r - y * y)) + r * r * math.asin(
                max(-1.0, min(1.0, y / r))
            )

        return antideriv(b) - antideriv(a)

    return t1 * f1(0.0, r) + (t2 - t1) * (f1(w1, r) - w1 * f0(w1, r))


def _make_flat_cutter_wheel(
    width_x: float = 6.0,
    length_y: float = 14.0,
    thickness_z: float = 12.0,
) -> m3d.Manifold:
    """Build a solid flat-faced wheel block whose cutting plane is local z=0, leading edge y=0.

    Local extents:
      x in [-width_x/2, +width_x/2]
      y in [0, length_y]
      z in [0, thickness_z]
    """
    return m3d.Manifold.cube([width_x, length_y, thickness_z], center=False).translate(
        [-0.5 * width_x, 0.0, 0.0]
    )


def _pose_for_relief_plane(
    x_mm: float,
    y_start_mm: float,
    z_start_mm: float,
    clearance_deg: float,
) -> np.ndarray:
    """Rigid 4x4 SE(3) pose placing flat cutter's leading edge at (x, y_start, z_start)
    with its z=0 bottom cutting plane sloping DOWN by `clearance_deg` as +Y increases.
    """
    return make_origin_transform(
        origin_xyz=(x_mm, y_start_mm, z_start_mm),
        origin_rpy_deg=(-clearance_deg, 0.0, 0.0),
    )


def test_binary_mesh_codec_round_trip_header_alignment_and_validation() -> None:
    cube = m3d.Manifold.cube([10.0, 20.0, 30.0], center=True)
    mesh = manifold_to_mesh_data(cube, version=7)

    assert isinstance(mesh, MeshData)
    assert mesh.version == 7
    assert mesh.vertices.dtype == np.float32
    assert mesh.normals.dtype == np.float32
    assert mesh.indices.dtype == np.uint32
    assert mesh.vertices.ndim == 2 and mesh.vertices.shape[1] == 3
    assert mesh.normals.shape == mesh.vertices.shape
    assert mesh.indices.ndim == 1 and mesh.indices.size == mesh.vertices.shape[0]
    assert mesh.indices.size % 3 == 0
    assert mesh.indices.size >= 36  # 12 triangles * 3 unshared vertices

    # Verify unit outward-pointing flat face normals
    norms = np.linalg.norm(mesh.normals.astype(np.float64), axis=1)
    np.testing.assert_allclose(norms, 1.0, atol=1e-5)
    tri_centers = mesh.vertices.reshape(-1, 3, 3).mean(axis=1)
    tri_normals = mesh.normals.reshape(-1, 3, 3)[:, 0, :]
    dots = np.sum(tri_centers * tri_normals, axis=1)
    assert np.all(dots > 0.0), "Flat face normals must point outward from centered cube"

    # Exact 12-byte <B3xII header + Float32 interleaved + Uint32 indices
    payload = encode_workpiece_mesh_binary(mesh)
    v_count = int(mesh.vertices.shape[0])
    i_count = int(mesh.indices.size)
    assert len(payload) == 12 + v_count * 24 + i_count * 4
    assert payload[0] == WORKPIECE_MESH_FRAME_TYPE == 0x01
    assert payload[1:4] == b"\x00\x00\x00"
    magic, hdr_v, hdr_i = struct.unpack("<B3xII", payload[:12])
    assert magic == 0x01
    assert hdr_v == v_count
    assert hdr_i == i_count

    decoded = decode_workpiece_mesh_binary(payload, version=7)
    assert decoded.version == 7
    np.testing.assert_array_equal(decoded.vertices, mesh.vertices)
    np.testing.assert_array_equal(decoded.normals, mesh.normals)
    np.testing.assert_array_equal(decoded.indices, mesh.indices)

    # Empty mesh round-trip
    empty = manifold_to_mesh_data(m3d.Manifold(), version=0)
    empty_bytes = encode_workpiece_mesh_binary(empty)
    assert len(empty_bytes) == 12
    decoded_empty = decode_workpiece_mesh_binary(empty_bytes)
    assert decoded_empty.vertices.shape == (0, 3)
    assert decoded_empty.normals.shape == (0, 3)
    assert decoded_empty.indices.shape == (0,)

    # Validation errors on malformed binary frames
    with pytest.raises(ValueError):
        decode_workpiece_mesh_binary(b"\x01\x00\x00")  # too short
    bad_magic = b"\x02" + payload[1:]
    with pytest.raises(ValueError):
        decode_workpiece_mesh_binary(bad_magic)
    with pytest.raises(ValueError):
        decode_workpiece_mesh_binary(payload[:-4])  # truncated
    bad_pad = b"\x01\xff\x00\x00" + payload[4:]
    with pytest.raises(ValueError):
        decode_workpiece_mesh_binary(bad_pad)


def test_analytical_ground_truth_fixture_1_primary_8deg_secondary_20deg_land_1_50mm() -> None:
    wheel = _make_flat_cutter_wheel(width_x=6.0, length_y=14.0, thickness_z=12.0)
    plugin = GrindingSubtractivePlugin(wheel_manifold=wheel)
    assert isinstance(plugin, IProcessPlugin)

    plugin.initialize_workpiece(
        {
            "diameter_mm": 12.0,
            "length_mm": 75.0,
            "stickout_mm": 35.0,
            "sections": 128,
        }
    )
    initial_vol = plugin.remaining_volume_mm3
    assert initial_vol == pytest.approx(math.pi * 6.0**2 * 75.0, rel=2e-3)
    assert plugin.mesh_version == 0

    z_tip = 35.0
    primary_deg = 8.0
    secondary_deg = 20.0
    land_w = 1.50
    z_break = z_tip - land_w * math.tan(math.radians(primary_deg))

    # Pass 1: Primary clearance 8.0 deg across X in [-12, +12]
    t1_prev = _pose_for_relief_plane(-12.0, 0.0, z_tip, primary_deg)
    t1_curr = _pose_for_relief_plane(+12.0, 0.0, z_tip, primary_deg)
    out1 = plugin.step_process(t1_prev, t1_curr, {"spindle_on": True, "is_rapid": False})
    assert isinstance(out1, ProcessStepOutput)
    assert out1.modified is True
    assert out1.removed_volume_mm3 > 10.0
    assert out1.mesh_version == 1
    assert out1.mesh_data is not None

    # Pass 2: Secondary clearance 20.0 deg starting at y = 1.50 mm
    t2_prev = _pose_for_relief_plane(-12.0, land_w, z_break, secondary_deg)
    t2_curr = _pose_for_relief_plane(+12.0, land_w, z_break, secondary_deg)
    out2 = plugin.step_process(t2_prev, t2_curr, {"spindle_on": True, "is_rapid": False})
    assert out2.modified is True
    assert out2.removed_volume_mm3 > 10.0
    assert out2.mesh_version == 2

    # Analytical removed volume verification
    expected_removed = _analytical_two_facet_removed_volume_mm3(
        radius_mm=6.0,
        primary_deg=primary_deg,
        secondary_deg=secondary_deg,
        land_width_mm=land_w,
    )
    assert plugin.removed_volume_mm3 == pytest.approx(expected_removed, rel=5e-3)
    assert plugin.remaining_volume_mm3 == pytest.approx(
        initial_vol - plugin.removed_volume_mm3, abs=1e-4
    )

    # 2D Edge Metrology at convenience (radius_mm=4.5, flute_angle_deg=0.0)
    report = plugin.inspect_result(
        {
            "radius_mm": 4.5,
            "flute_angle_deg": 0.0,
            "min_land_width_mm": 0.3,
        }
    )
    assert report["primary_clearance_deg"] == pytest.approx(8.0, abs=0.2)
    assert report["secondary_clearance_deg"] == pytest.approx(20.0, abs=0.2)
    assert report["land_width_mm"] == pytest.approx(1.50, abs=0.05)
    assert report["undercut_detected"] is False
    assert report["undercut_reasons"] == []
    assert report["removed_volume_mm3"] == pytest.approx(plugin.removed_volume_mm3, abs=1e-3)
    assert report["remaining_volume_mm3"] == pytest.approx(plugin.remaining_volume_mm3, abs=1e-3)

    sp = report["slice_plane"]
    np.testing.assert_allclose(sp["origin"], [4.5, 0.0, 35.0], atol=1e-5)
    np.testing.assert_allclose(sp["normal"], [1.0, 0.0, 0.0], atol=1e-5)
    np.testing.assert_allclose(sp["u_axis"], [0.0, 1.0, 0.0], atol=1e-5)
    np.testing.assert_allclose(sp["v_axis"], [0.0, 0.0, 1.0], atol=1e-5)
    assert len(report["profile_2d"]) >= 3
    assert len(report["facets"]) == 2
    assert report["facets"][0]["kind"] == "primary"
    assert report["facets"][1]["kind"] == "secondary"

    # Explicit plane_origin + plane_normal slicing produces identical metrology
    report_explicit = plugin.inspect_result(
        {
            "plane_origin": [4.5, 0.0, 35.0],
            "plane_normal": [1.0, 0.0, 0.0],
            "min_land_width_mm": 0.3,
        }
    )
    assert report_explicit["primary_clearance_deg"] == pytest.approx(8.0, abs=0.2)
    assert report_explicit["secondary_clearance_deg"] == pytest.approx(20.0, abs=0.2)
    assert report_explicit["land_width_mm"] == pytest.approx(1.50, abs=0.05)
    assert report_explicit["undercut_detected"] is False


def test_analytical_ground_truth_fixture_2_rotated_flute_c90_via_work_to_tool() -> None:
    """Prove rotary C-indexing frame-invariance using genuine ^Work T_Tool = (^World T_Work)^-1 ^World T_Tool."""
    wheel = _make_flat_cutter_wheel(width_x=6.0, length_y=14.0, thickness_z=12.0)
    plugin = GrindingSubtractivePlugin(wheel_manifold=wheel)
    plugin.initialize_workpiece(
        {
            "diameter_mm": 12.0,
            "length_mm": 75.0,
            "stickout_mm": 35.0,
            "sections": 128,
        }
    )

    z_tip = 35.0
    primary_deg = 6.0
    secondary_deg = 16.0
    land_w = 1.00
    z_break = z_tip - land_w * math.tan(math.radians(primary_deg))

    # Workpiece indexed by C = +90 deg around +Z in World Frame (with non-zero world offset!)
    t_world_work = make_origin_transform(
        origin_xyz=(120.0, -45.0, 80.0),
        origin_rpy_deg=(0.0, 0.0, 90.0),
    )
    # Tool sweeps in World Frame relative to the workpiece center (world origin shifted by [120, -45, 80])
    t_world_base = make_origin_transform(origin_xyz=(120.0, -45.0, 80.0), origin_rpy_deg=(0.0, 0.0, 0.0))
    inv_t_world_work = invert_rigid_transform(t_world_work)

    # Pass 1 (6.0 deg) in World Frame -> transform to Workpiece Local Frame via ^Work T_Tool
    w_t1_prev = inv_t_world_work @ (t_world_base @ _pose_for_relief_plane(-12.0, 0.0, z_tip, primary_deg))
    w_t1_curr = inv_t_world_work @ (t_world_base @ _pose_for_relief_plane(+12.0, 0.0, z_tip, primary_deg))
    out1 = plugin.step_process(w_t1_prev, w_t1_curr, {"spindle_on": True, "is_rapid": False})
    assert out1.modified is True

    # Pass 2 (16.0 deg, land = 1.00 mm)
    w_t2_prev = inv_t_world_work @ (t_world_base @ _pose_for_relief_plane(-12.0, land_w, z_break, secondary_deg))
    w_t2_curr = inv_t_world_work @ (t_world_base @ _pose_for_relief_plane(+12.0, land_w, z_break, secondary_deg))
    out2 = plugin.step_process(w_t2_prev, w_t2_curr, {"spindle_on": True, "is_rapid": False})
    assert out2.modified is True

    expected_removed = _analytical_two_facet_removed_volume_mm3(
        radius_mm=6.0,
        primary_deg=primary_deg,
        secondary_deg=secondary_deg,
        land_width_mm=land_w,
    )
    assert plugin.removed_volume_mm3 == pytest.approx(expected_removed, rel=5e-3)

    # Because ^World T_Work rotated by C=+90 deg, the fixed-world pass cuts Workpiece flute at -90 deg (270 deg)
    report = plugin.inspect_result(
        {
            "radius_mm": 4.2,
            "flute_angle_deg": 270.0,
            "min_land_width_mm": 0.3,
        }
    )
    assert report["primary_clearance_deg"] == pytest.approx(6.0, abs=0.2)
    assert report["secondary_clearance_deg"] == pytest.approx(16.0, abs=0.2)
    assert report["land_width_mm"] == pytest.approx(1.00, abs=0.05)
    assert report["undercut_detected"] is False
    assert report["undercut_reasons"] == []


def test_undercut_detection_negative_clearance_heel_drag() -> None:
    wheel = _make_flat_cutter_wheel(width_x=6.0, length_y=14.0, thickness_z=12.0)
    plugin = GrindingSubtractivePlugin(wheel_manifold=wheel)
    plugin.initialize_workpiece(
        {"diameter_mm": 12.0, "length_mm": 75.0, "stickout_mm": 35.0, "sections": 128}
    )

    # Cut a faulty -2.0 deg heel-drag slope starting at z = 34.82 (rises to ~34.96 at outer chord)
    t_prev = _pose_for_relief_plane(-12.0, 0.0, 34.82, -2.0)
    t_curr = _pose_for_relief_plane(+12.0, 0.0, 34.82, -2.0)
    out = plugin.step_process(t_prev, t_curr, {"spindle_on": True, "is_rapid": False})
    assert out.modified is True

    report = plugin.inspect_result(
        {"radius_mm": 4.5, "flute_angle_deg": 0.0, "min_land_width_mm": 0.3}
    )
    assert report["primary_clearance_deg"] == pytest.approx(-2.0, abs=0.2)
    assert report["undercut_detected"] is True
    assert len(report["undercut_reasons"]) >= 1


def test_undercut_detection_secondary_overfeed_narrow_land_wiped_edge_and_overhang() -> None:
    wheel = _make_flat_cutter_wheel(width_x=6.0, length_y=14.0, thickness_z=12.0)

    # Case A: Secondary pass over-feeds, shrinking primary land to 0.15 mm (< min_land_width_mm=0.30)
    plugin_narrow = GrindingSubtractivePlugin(wheel_manifold=wheel)
    plugin_narrow.initialize_workpiece(
        {"diameter_mm": 12.0, "length_mm": 75.0, "stickout_mm": 35.0, "sections": 128}
    )
    z_tip = 35.0
    w_narrow = 0.15
    z_break = z_tip - w_narrow * math.tan(math.radians(8.0))
    plugin_narrow.step_process(
        _pose_for_relief_plane(-12.0, 0.0, z_tip, 8.0),
        _pose_for_relief_plane(+12.0, 0.0, z_tip, 8.0),
        {"spindle_on": True, "is_rapid": False},
    )
    plugin_narrow.step_process(
        _pose_for_relief_plane(-12.0, w_narrow, z_break, 20.0),
        _pose_for_relief_plane(+12.0, w_narrow, z_break, 20.0),
        {"spindle_on": True, "is_rapid": False},
    )
    rep_narrow = plugin_narrow.inspect_result(
        {"radius_mm": 4.5, "flute_angle_deg": 0.0, "min_land_width_mm": 0.30}
    )
    assert rep_narrow["land_width_mm"] == pytest.approx(0.15, abs=0.05)
    assert rep_narrow["undercut_detected"] is True
    assert any("land" in r.lower() for r in rep_narrow["undercut_reasons"])

    # Case B: Secondary pass gouges right across cutting edge (u=0), dropping apex by 0.60 mm
    plugin_wiped = GrindingSubtractivePlugin(wheel_manifold=wheel)
    plugin_wiped.initialize_workpiece(
        {"diameter_mm": 12.0, "length_mm": 75.0, "stickout_mm": 35.0, "sections": 128}
    )
    plugin_wiped.step_process(
        _pose_for_relief_plane(-12.0, 0.0, z_tip, 8.0),
        _pose_for_relief_plane(+12.0, 0.0, z_tip, 8.0),
        {"spindle_on": True, "is_rapid": False},
    )
    # Start secondary pass at y=-2.0 so the 20 deg plane cuts cleanly through u=0 at z = z_tip - 0.60
    y_over = -2.0
    z_over_start = (z_tip - 0.60) - y_over * math.tan(math.radians(20.0))
    plugin_wiped.step_process(
        _pose_for_relief_plane(-12.0, y_over, z_over_start, 20.0),
        _pose_for_relief_plane(+12.0, y_over, z_over_start, 20.0),
        {"spindle_on": True, "is_rapid": False},
    )
    rep_wiped = plugin_wiped.inspect_result(
        {"radius_mm": 4.5, "flute_angle_deg": 0.0, "min_land_width_mm": 0.30}
    )
    assert rep_wiped["undercut_detected"] is True
    assert any("apex" in r.lower() for r in rep_wiped["undercut_reasons"])

    # Case C: Geometric re-entrant overhang (undercutting lip on trailing end-face flank)
    plugin_overhang = GrindingSubtractivePlugin(wheel_manifold=wheel)
    plugin_overhang.initialize_workpiece(
        {"diameter_mm": 12.0, "length_mm": 75.0, "stickout_mm": 35.0, "sections": 96}
    )
    plugin_overhang.step_process(
        _pose_for_relief_plane(-12.0, 0.0, z_tip, 8.0),
        _pose_for_relief_plane(+12.0, 0.0, z_tip, 8.0),
        {"spindle_on": True, "is_rapid": False},
    )
    # Clear trailing shoulder y >= 3.0 down to z = 33.0, then gouge back under the lip
    # from y = 3.0 back to y = 1.5 at z in [33.0, 34.0], creating a genuine du = -1.5 mm overhang.
    shoulder_cut = m3d.Manifold.cube([20.0, 6.0, 4.0], center=False).translate([-10.0, 3.0, 33.0])
    plugin_overhang.set_wheel_manifold(shoulder_cut)
    eye = np.eye(4, dtype=np.float64)
    plugin_overhang.step_process(eye, eye, {"spindle_on": True, "is_rapid": False})

    cave_cut = m3d.Manifold.cube([20.0, 3.0, 1.0], center=False).translate([-10.0, 1.5, 33.0])
    plugin_overhang.set_wheel_manifold(cave_cut)
    plugin_overhang.step_process(eye, eye, {"spindle_on": True, "is_rapid": False})
    rep_overhang = plugin_overhang.inspect_result(
        {"radius_mm": 4.5, "flute_angle_deg": 0.0, "min_land_width_mm": 0.30}
    )
    assert rep_overhang["undercut_detected"] is True
    assert any("overhang" in r.lower() for r in rep_overhang["undercut_reasons"])


def test_spindle_off_rapid_noop_and_hollow_wheel_bore_preservation() -> None:
    # Hollow ring wheel: inner bore radius=16 mm, outer radius=40 mm, thickness=10 mm
    ring_cs = m3d.CrossSection([[(16.0, 0.0), (40.0, 0.0), (40.0, 10.0), (16.0, 10.0)]])
    hollow_wheel = m3d.Manifold.revolve(ring_cs, circular_segments=64)

    plugin = GrindingSubtractivePlugin(wheel_manifold=hollow_wheel)
    plugin.initialize_workpiece(
        {"diameter_mm": 12.0, "length_mm": 75.0, "stickout_mm": 35.0, "sections": 64}
    )
    vol0 = plugin.remaining_volume_mm3

    # 1. Spindle OFF straight through stock -> strict no-op
    t_a = make_origin_transform(origin_xyz=(25.0, -20.0, 30.0), origin_rpy_deg=(0.0, 0.0, 0.0))
    t_b = make_origin_transform(origin_xyz=(25.0, +20.0, 30.0), origin_rpy_deg=(0.0, 0.0, 0.0))
    out_off = plugin.step_process(t_a, t_b, {"spindle_on": False, "is_rapid": False})
    assert out_off.modified is False
    assert out_off.removed_volume_mm3 == 0.0
    assert out_off.mesh_version == 0
    assert plugin.remaining_volume_mm3 == pytest.approx(vol0, abs=1e-9)

    # 2. Rapid move with spindle ON -> strict no-op
    out_rapid = plugin.step_process(t_a, t_b, {"spindle_on": True, "is_rapid": True})
    assert out_rapid.modified is False
    assert out_rapid.removed_volume_mm3 == 0.0
    assert out_rapid.mesh_version == 0
    assert plugin.remaining_volume_mm3 == pytest.approx(vol0, abs=1e-9)

    # 3. Hollow wheel centered around Ø12 blank (radius 6 mm strictly inside bore radius 16 mm):
    # Must NOT fill the bore via convex hull!
    t_bore_0 = make_origin_transform(origin_xyz=(0.0, 0.0, 20.0), origin_rpy_deg=(0.0, 0.0, 0.0))
    t_bore_1 = make_origin_transform(origin_xyz=(0.0, 0.0, 24.0), origin_rpy_deg=(0.0, 0.0, 0.0))
    out_bore = plugin.step_process(t_bore_0, t_bore_1, {"spindle_on": True, "is_rapid": False})
    assert out_bore.modified is False
    assert out_bore.removed_volume_mm3 == 0.0
    assert plugin.remaining_volume_mm3 == pytest.approx(vol0, abs=1e-9)


def test_mr_ae20_sample_cycle_genuine_volume_removal_stl_export_and_reset() -> None:
    manifest = MachineManifest.load_file(MR_AE20_DIR / "machine.json")
    cycle_data = json.loads((MR_AE20_DIR / "sample_cycle.json").read_text(encoding="utf-8"))

    player = TrajectoryPlayer.from_manifest_and_cycle(manifest, MR_AE20_DIR, cycle_data)
    assert player.workpiece_solid is not None
    wheel_solid = player.solids["grinding_wheel"]

    plugin = GrindingSubtractivePlugin(wheel_manifold=wheel_solid.manifold)
    plugin.initialize_workpiece(
        {
            "workpiece_solid": player.workpiece_solid,
            "diameter_mm": float(cycle_data["workpiece"]["diameter_mm"]),
            "length_mm": float(cycle_data["workpiece"]["length_mm"]),
            "stickout_mm": float(cycle_data["workpiece"]["stickout_mm"]),
        }
    )

    player_with_plugin = TrajectoryPlayer.from_manifest_and_cycle(
        manifest,
        MR_AE20_DIR,
        cycle_data,
        solids=player.solids,
        workpiece_solid=player.workpiece_solid,
        process_plugin=plugin,
    )
    summary = player_with_plugin.run_all(stop_on_crash=True)

    assert summary.crashed is False
    assert summary.total_frames_executed == len(player_with_plugin.frames)
    assert plugin.removed_volume_mm3 > 1.0
    assert summary.total_removed_volume_mm3 == pytest.approx(plugin.removed_volume_mm3, rel=1e-6)
    assert plugin.remaining_volume_mm3 > 0.0
    assert plugin.remaining_volume_mm3 < plugin.initial_volume_mm3
    assert plugin.mesh_version > 0

    # Remaining cut stock must be watertight and exportable to STL
    stl_bytes = plugin.export_stl_bytes()
    assert isinstance(stl_bytes, bytes) and len(stl_bytes) > 100
    loaded_stl = trimesh.load(io.BytesIO(stl_bytes), file_type="stl")
    assert loaded_stl.is_watertight
    assert loaded_stl.volume == pytest.approx(plugin.remaining_volume_mm3, rel=1e-3)

    # Reset restores original unground volume and resets version to 0
    fresh_mesh = plugin.reset()
    assert isinstance(fresh_mesh, MeshData)
    assert plugin.removed_volume_mm3 == 0.0
    assert plugin.mesh_version == 0
    assert plugin.remaining_volume_mm3 == pytest.approx(plugin.initial_volume_mm3, rel=1e-9)


def test_stl_path_initialization_wheel_spec_and_slerp_rotation_sweep(tmp_path: Path) -> None:
    """Verify stl_path + wheel_spec initialization and adaptive scipy SLERP rotational sweep."""
    # Export a cylindrical blank to STL and initialize strictly via stl_path + wheel_spec
    blank_tm = trimesh.creation.cylinder(radius=6.0, height=70.0, sections=64)
    blank_tm.apply_translation([0.0, 0.0, 0.0])  # z in [-35, +35]
    stl_file = tmp_path / "blank_workpiece.stl"
    blank_tm.export(stl_file)

    plugin = GrindingSubtractivePlugin()
    plugin.initialize_workpiece(
        {
            "stl_path": str(stl_file),
            "wheel_spec": {
                "type": "box",
                "size": [14.0, 14.0, 6.0],
                "color_hex": "#06b6d4",
            },
        }
    )
    assert plugin.initial_volume_mm3 == pytest.approx(math.pi * 6.0**2 * 70.0, rel=5e-3)

    # Sweep wheel across the top end face while simultaneously rotating 20 deg around +Z (SLERP!)
    t_prev = make_origin_transform(origin_xyz=(-8.0, 0.0, 36.5), origin_rpy_deg=(0.0, 0.0, 0.0))
    t_curr = make_origin_transform(origin_xyz=(+8.0, 0.0, 36.5), origin_rpy_deg=(0.0, 0.0, 20.0))
    out = plugin.step_process(t_prev, t_curr, {"spindle_on": True, "is_rapid": False})
    assert out.modified is True
    assert out.metrics["sub_steps"] >= 11  # >= 10 rotational steps for 20 deg / 2.0 deg
    # Wheel z spans [33.5, 39.5], removing top 1.5 mm of the Ø12 blank -> pi * 6^2 * 1.5 ≈ 169.6 mm^3
    assert plugin.removed_volume_mm3 == pytest.approx(math.pi * 6.0**2 * 1.5, rel=2e-2)

