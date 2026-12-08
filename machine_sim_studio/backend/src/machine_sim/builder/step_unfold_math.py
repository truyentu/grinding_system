"""Verified sheet-metal unfolding math (`kb/00` & `kb/02`: DIN 6935, Hem BA/BD, Border Trihedron)."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Tuple

import numpy as np


@dataclass(frozen=True)
class BorderTrihedron:
    """Right-handed orthonormal frame at a flange-bend tangent border (`P16_Slyadnev2026`)."""

    origin: np.ndarray  # (3,) mm
    vx: np.ndarray      # (3,) unit along bend axis
    vy: np.ndarray      # (3,) unit inside flange plane pointing INTO flange interior
    vz: np.ndarray      # (3,) vx x vy (unit flange normal)


def din6935_k_iso(inner_radius_mm: float, thickness_mm: float) -> float:
    """DIN 6935 neutral factor clamped smoothly to `K_ISO in [0.25, 0.50]` (`kb/02 §3`)."""
    if thickness_mm <= 0.0:
        raise ValueError(f"thickness_mm must be > 0, got {thickness_mm}")
    ratio = max(0.0, float(inner_radius_mm)) / float(thickness_mm)
    if ratio <= 0.0:
        return 0.25
    k_din = max(0.50, min(1.00, 0.65 + 0.5 * math.log10(ratio)))
    return 0.5 * k_din


def hem_ba_bd(
    thickness_mm: float,
    gap_mm: float = 0.0,
    k_hem: float = 0.38,
) -> Tuple[float, float, float]:
    """Continuous 180-deg hem BA / OSSB / BD without `tan(90 deg)` singularity (`kb/02 §4.2`)."""
    g = max(0.0, float(gap_mm))
    t = float(thickness_mm)
    k = max(0.25, min(0.50, float(k_hem)))
    r_i = 0.5 * g
    r_o = t + r_i
    ba = math.pi * (r_i + k * t)
    bd = 2.0 * r_o - ba
    return ba, r_o, bd


def iso_bend_compensation(
    inner_radius_mm: float,
    thickness_mm: float,
    included_beta_deg: float,
    k_iso: float | None = None,
    hem_gap_mm: float = 0.0,
) -> Tuple[float, float, float, float, float, bool]:
    """Compute `(theta_deg, ba_mm, ossb_mm, bd_mm, k_eff, is_hem)` in canonical ISO units."""
    beta = max(0.0, min(179.9, float(included_beta_deg)))
    theta_deg = 180.0 - beta
    r_i = max(0.0, float(inner_radius_mm))
    t = float(thickness_mm)
    k_eff = din6935_k_iso(r_i, t) if k_iso is None else max(0.20, min(0.50, float(k_iso)))

    if theta_deg > 175.0:
        k_hem = max(0.25, min(0.50, k_eff))
        ba, ossb, bd = hem_ba_bd(t, gap_mm=hem_gap_mm, k_hem=k_hem)
        return theta_deg, ba, ossb, bd, k_hem, True

    theta_rad = math.radians(theta_deg)
    ba = theta_rad * (r_i + k_eff * t)
    ossb = (r_i + t) * math.tan(0.5 * theta_rad)
    bd = 2.0 * ossb - ba
    return theta_deg, ba, ossb, bd, k_eff, False


def k_from_bd(
    inner_radius_mm: float,
    thickness_mm: float,
    bd_mm: float,
    included_beta_deg: float,
) -> float:
    """Invert ISO bend deduction `BD` back to effective `K_ISO` (`kb/02 §3`)."""
    theta_rad = math.radians(180.0 - float(included_beta_deg))
    ossb = (inner_radius_mm + thickness_mm) * math.tan(0.5 * theta_rad)
    ba = 2.0 * ossb - bd_mm
    return (ba / theta_rad - inner_radius_mm) / thickness_mm


def unit_vec(v: np.ndarray, fallback: Tuple[float, float, float] = (1.0, 0.0, 0.0)) -> np.ndarray:
    arr = np.asarray(v, dtype=np.float64)
    n = float(np.linalg.norm(arr))
    if n < 1e-9 or not np.all(np.isfinite(arr)):
        return np.asarray(fallback, dtype=np.float64)
    return arr / n


def compute_border_trihedron(
    flange_normal: np.ndarray,
    bend_axis: np.ndarray,
    border_origin: np.ndarray,
    flange_centroid: np.ndarray,
) -> BorderTrihedron:
    """Build `(Vx, Vy, Vz)` right-handed frame with `Vy` pointing into flange (`kb/00 §3.2`)."""
    vz = unit_vec(flange_normal, (0.0, 0.0, 1.0))
    vx = unit_vec(bend_axis - float(np.dot(bend_axis, vz)) * vz, (1.0, 0.0, 0.0))
    vy = unit_vec(np.cross(vz, vx), (0.0, 1.0, 0.0))
    if float(np.dot(vy, flange_centroid - border_origin)) < 0.0:
        vx = -vx
        vy = -vy
    vz = unit_vec(np.cross(vx, vy), (0.0, 0.0, 1.0))
    return BorderTrihedron(
        origin=np.asarray(border_origin, dtype=np.float64),
        vx=vx,
        vy=vy,
        vz=vz,
    )


def frame_to_world_4x4(origin: np.ndarray, vx: np.ndarray, vy: np.ndarray, vz: np.ndarray) -> np.ndarray:
    mat = np.eye(4, dtype=np.float64)
    mat[:3, 0] = vx
    mat[:3, 1] = vy
    mat[:3, 2] = vz
    mat[:3, 3] = origin
    return mat


def world_to_frame_4x4(origin: np.ndarray, vx: np.ndarray, vy: np.ndarray, vz: np.ndarray) -> np.ndarray:
    rot = np.vstack([vx, vy, vz])
    mat = np.eye(4, dtype=np.float64)
    mat[:3, :3] = rot
    mat[:3, 3] = -(rot @ origin)
    return mat


def align_base_web_to_xy_4x4(
    origin: np.ndarray,
    normal: np.ndarray,
    ref_x_hint: np.ndarray | None = None,
) -> np.ndarray:
    """Rigid transform placing Base Web on `Z = 0` with `+Z` normal."""
    vz = unit_vec(normal, (0.0, 0.0, 1.0))
    if ref_x_hint is None:
        hint = np.array([1.0, 0.0, 0.0]) if abs(vz[0]) < 0.85 else np.array([0.0, 1.0, 0.0])
    else:
        hint = np.asarray(ref_x_hint, dtype=np.float64)
    proj = hint - float(np.dot(hint, vz)) * vz
    if float(np.linalg.norm(proj)) < 1e-6:
        hint = np.array([0.0, 1.0, 0.0]) if abs(vz[1]) < 0.85 else np.array([0.0, 0.0, 1.0])
        proj = hint - float(np.dot(hint, vz)) * vz
    vx = unit_vec(proj, (1.0, 0.0, 0.0))
    vy = unit_vec(np.cross(vz, vx), (0.0, 1.0, 0.0))
    return world_to_frame_4x4(np.asarray(origin, dtype=np.float64), vx, vy, vz)


def compute_unfold_local_4x4(
    tri_parent: BorderTrihedron,
    tri_child: BorderTrihedron,
    ba_mm: float,
) -> np.ndarray:
    """Exact rigid unfolding matrix `T_local = T_BA * R * T_R` (`P16_Slyadnev2026`).

    Maps points on the child flange from 3D world into the parent flange plane:
    - Child border origin maps to `tri_parent.origin - tri_parent.vy * ba_mm`
    - Child `vy` (pointing into child) aligns with `-tri_parent.vy` (outward from parent)
    - Child `vx` aligns with `-tri_parent.vx` if child/parent trihedrons oppose along axis,
      preserving right-handedness and zero reflection (`det(R) = +1`).
    """
    vx_src = tri_parent.vx
    vy_src = tri_child.vy
    vz_src = unit_vec(np.cross(vx_src, vy_src))

    vx_dst = tri_parent.vx
    vy_dst = -tri_parent.vy
    vz_dst = unit_vec(np.cross(vx_dst, vy_dst))
    org_dst = tri_parent.origin - tri_parent.vy * float(ba_mm)

    t_to_src = world_to_frame_4x4(tri_child.origin, vx_src, vy_src, vz_src)
    t_from_dst = frame_to_world_4x4(org_dst, vx_dst, vy_dst, vz_dst)
    return t_from_dst @ t_to_src


def transform_points_3d(pts: np.ndarray, mat_4x4: np.ndarray) -> np.ndarray:
    arr = np.asarray(pts, dtype=np.float64)
    if len(arr) == 0:
        return np.zeros((0, 3), dtype=np.float64)
    return (arr @ mat_4x4[:3, :3].T) + mat_4x4[:3, 3]
