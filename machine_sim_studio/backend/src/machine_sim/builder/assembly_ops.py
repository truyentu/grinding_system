"""Atomic MachineManifest assembly operations & Zero-Jump Pivot-Only compensation (M7).

Operates strictly above `machine_sim.core` without modifying any core files.
Uses exact `Rz(yaw) @ Ry(pitch) @ Rx(roll)` Euler convention matching
`machine_sim.core.kinematic_tree`.
"""

from __future__ import annotations

import copy
import json
import math
import shutil
from pathlib import Path
from typing import Any, Dict, List, Mapping, Optional, Sequence, Set, Tuple

import numpy as np
import trimesh
from pydantic import ValidationError

from machine_sim.builder.cad_importer import (
    CadImportResult,
    compute_cad_bounds,
    deduplicate_id,
    validate_safe_id,
)
from machine_sim.core.geometry_builder import build_link_solid
from machine_sim.core.kinematic_tree import (
    KinematicTreeSolver,
    invert_rigid_transform,
    make_origin_transform,
)
from machine_sim.core.manifest_schema import (
    JointSpec,
    JointType,
    LinkSpec,
    MachineCategory,
    MachineManifest,
    MountSpec,
    ShellVisibilityMode,
    VisibilityGroup,
    WorldUp,
)


PRESSBRAKE_ACTIVE_COLLISION_TRI_BUDGET: int = 25_000

PRESSBRAKE_LINK_MAX_FACES: Dict[str, int] = {
    "E14": 3_000,
    "E16": 3_000,
    "E20": 3_000,
    "E21": 3_000,
    "E09": 4_000,
    "E10": 4_000,
    "E11": 4_000,
    "E12": 4_000,
    "E13": 4_000,
    "E15": 4_000,
    "E17": 4_000,
    "E18": 4_000,
    "E19": 4_000,
    "E27": 4_000,
    "E28": 4_000,
    "E01": 5_000,
    "E02": 5_000,
    "E03": 5_000,
    "E04": 5_000,
    "E05": 5_000,
    "E06": 5_000,
    "E07": 5_000,
    "E08": 5_000,
    "E23": 5_000,
    "E24": 15_000,
    "E25": 15_000,
    "E26": 15_000,
}

_PRESERVED_LINK_METADATA_KEYS: Tuple[str, ...] = (
    "element_code",
    "scene_group",
    "xray_alpha",
    "feature_flag",
)


def recommended_max_faces_for_pressbrake_link(link_id: str) -> int:
    """Return CAD decimation triangle budget for a pressbrake `E01..E28` link."""
    prefix = str(link_id).split("_", 1)[0].upper()
    return PRESSBRAKE_LINK_MAX_FACES.get(prefix, 4_000)


def rpy_deg_to_matrix(rpy_deg: Sequence[float]) -> np.ndarray:
    """Convert `[roll, pitch, yaw]` degrees to 3x3 rotation matrix `Rz(y) @ Ry(p) @ Rx(r)`."""
    roll = math.radians(float(rpy_deg[0]))
    pitch = math.radians(float(rpy_deg[1]))
    yaw = math.radians(float(rpy_deg[2]))

    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)

    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]], dtype=np.float64)
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]], dtype=np.float64)
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    return rz @ ry @ rx


def matrix_to_rpy_deg(rot: np.ndarray) -> Tuple[float, float, float]:
    """Exact inverse of `rpy_deg_to_matrix` for `R = Rz(yaw) @ Ry(pitch) @ Rx(roll)`."""
    r = np.asarray(rot, dtype=np.float64)
    if r.shape != (3, 3):
        raise ValueError(f"Expected 3x3 rotation matrix, got shape {r.shape}")

    sin_p = max(-1.0, min(1.0, -float(r[2, 0])))
    pitch = math.asin(sin_p)
    if abs(abs(sin_p) - 1.0) > 1e-9:
        roll = math.atan2(float(r[2, 1]), float(r[2, 2]))
        yaw = math.atan2(float(r[1, 0]), float(r[0, 0]))
    else:
        # Gimbal lock (|pitch| == 90 deg): absorb angle into yaw with roll = 0
        roll = 0.0
        yaw = math.atan2(-float(r[0, 1]), float(r[1, 1]))

    def _clean(deg: float) -> float:
        return 0.0 if abs(deg) < 1e-12 else float(deg)

    return (_clean(math.degrees(roll)), _clean(math.degrees(pitch)), _clean(math.degrees(yaw)))


def _transform_to_xyz_rpy(mat: np.ndarray) -> Tuple[List[float], List[float]]:
    xyz = [float(mat[0, 3]), float(mat[1, 3]), float(mat[2, 3])]
    rpy = list(matrix_to_rpy_deg(mat[:3, :3]))
    return xyz, rpy


def create_blank_manifest(
    machine_id: str,
    *,
    display_name: Optional[str] = None,
    machine_category: MachineCategory = "generic",
    world_up: WorldUp = "+Z",
) -> MachineManifest:
    """Create a minimal valid starter MachineManifest with a single `base_link`."""
    validate_safe_id(machine_id, "machine_id")
    label = (display_name or "").strip() or machine_id
    payload: Dict[str, Any] = {
        "schema_version": "1.1",
        "machine_id": machine_id,
        "display_name": label,
        "machine_category": machine_category,
        "world_up": world_up,
        "units": {"length": "mm", "angle": "deg"},
        "links": [
            {
                "id": "base_link",
                "geometry": {
                    "type": "box",
                    "size": [600.0, 600.0, 80.0],
                    "color_hex": "#334155",
                },
                "visibility_group": "SHELL_FRAME",
                "default_visibility": "SOLID",
            }
        ],
        "joints": [],
        "axis_mapping": {},
        "mounts": {},
        "virtual_sensors": [],
        "collision_rules": {
            "default": "CRITICAL",
            "ignore_adjacent": True,
            "advisory_threshold_mm": 5.0,
            "watchlist": [],
            "pairs": [],
        },
        "runtime_options": {"default_camera_preset": "ISO_FRONT_RIGHT"},
    }
    return MachineManifest.model_validate(payload)


def clone_machine_package(
    source_dir: Path,
    source_manifest: MachineManifest,
    target_machine_id: str,
    target_dir: Path,
    *,
    display_name: Optional[str] = None,
    machine_category: Optional[MachineCategory] = None,
    world_up: Optional[WorldUp] = None,
    persist: bool = True,
) -> MachineManifest:
    """Clone an existing machine manifest and its mesh/raw/cycle assets into `target_dir`."""
    validate_safe_id(target_machine_id, "machine_id")
    target_dir.mkdir(parents=True, exist_ok=True)

    for folder_name in ("meshes", "cad_raw"):
        src_sub = Path(source_dir) / folder_name
        dst_sub = target_dir / folder_name
        if src_sub.is_dir():
            shutil.copytree(src_sub, dst_sub, dirs_exist_ok=True)

    for aux_file in ("sample_cycle.json", "sample_program.json"):
        src_aux = Path(source_dir) / aux_file
        if src_aux.is_file():
            shutil.copy2(src_aux, target_dir / aux_file)

    data = copy.deepcopy(source_manifest.model_dump())
    data["machine_id"] = target_machine_id
    data["display_name"] = (
        display_name.strip()
        if display_name and display_name.strip()
        else f"{source_manifest.display_name} (Copy)"
    )
    if machine_category is not None:
        data["machine_category"] = machine_category
    if world_up is not None:
        data["world_up"] = world_up

    cloned = MachineManifest.model_validate(data)
    if persist:
        (target_dir / "machine.json").write_text(
            json.dumps(cloned.model_dump(), indent=2, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
    return cloned


def attach_imported_cad_link(
    manifest: MachineManifest,
    import_result: CadImportResult,
    *,
    parent_link_id: Optional[str] = None,
    joint_type: JointType = "fixed",
    joint_id: Optional[str] = None,
    axis_name: Optional[str] = None,
    origin_xyz: Sequence[float] = (0.0, 0.0, 0.0),
    origin_rpy: Sequence[float] = (0.0, 0.0, 0.0),
    axis: Optional[Sequence[float]] = None,
    color_hex: str = "#94a3b8",
    visibility_group: Optional[VisibilityGroup] = None,
    default_visibility: Optional[ShellVisibilityMode] = None,
    replace_existing: bool = False,
) -> Tuple[MachineManifest, str]:
    """Attach (or replace) a CAD mesh link and its connecting joint on a MachineManifest."""
    data = copy.deepcopy(manifest.model_dump())
    links: List[Dict[str, Any]] = data["links"]
    joints: List[Dict[str, Any]] = data["joints"]
    axis_mapping: Dict[str, str] = data["axis_mapping"]

    existing_link = next((l for l in links if l["id"] == import_result.link_id), None)
    prev_rev = 0
    if existing_link is not None:
        if not replace_existing:
            raise ValueError(f"Link '{import_result.link_id}' already exists")
        prev_rev = int(existing_link.get("geometry", {}).get("mesh_revision", 1))
    mesh_revision = prev_rev + 1

    resolved_vis_group: Optional[str] = (
        visibility_group
        if visibility_group is not None
        else (existing_link.get("visibility_group", "ACTUATOR") if existing_link is not None else "ACTUATOR")
    )
    resolved_def_vis: str = (
        default_visibility
        if default_visibility is not None
        else (existing_link.get("default_visibility", "SOLID") if existing_link is not None else "SOLID")
    )

    new_link_dict: Dict[str, Any] = {
        "id": import_result.link_id,
        "geometry": {
            "type": "mesh",
            "uri": import_result.mesh_rel_uri,
            "scale": 1.0,
            "color_hex": color_hex,
            "mesh_revision": mesh_revision,
        },
        "visibility_group": resolved_vis_group,
        "default_visibility": resolved_def_vis,
        "cad_bounds": import_result.bounds.model_dump(),
    }

    if existing_link is not None:
        # Preserve pressbrake/semantic metadata keys on replace_existing=True
        for meta_key in _PRESERVED_LINK_METADATA_KEYS:
            if meta_key in existing_link and existing_link[meta_key] is not None:
                new_link_dict[meta_key] = copy.deepcopy(existing_link[meta_key])
        idx = links.index(existing_link)
        links[idx] = new_link_dict
        existing_joint = next((j for j in joints if j["child"] == import_result.link_id), None)
        resolved_joint_id = existing_joint["id"] if existing_joint is not None else ""
    else:
        links.append(new_link_dict)
        resolved_parent = parent_link_id or manifest.root_link_id
        if not any(l["id"] == resolved_parent for l in links):
            raise ValueError(f"Unknown parent_link_id '{resolved_parent}'")

        existing_jids = {j["id"] for j in joints}
        if joint_id and joint_id.strip():
            resolved_joint_id = validate_safe_id(joint_id.strip(), "joint_id")
            if resolved_joint_id in existing_jids:
                raise ValueError(f"Joint '{resolved_joint_id}' already exists")
        else:
            resolved_joint_id = deduplicate_id(f"J_{import_result.link_id}", existing_jids)

        j_dict: Dict[str, Any] = {
            "id": resolved_joint_id,
            "type": joint_type,
            "parent": resolved_parent,
            "child": import_result.link_id,
            "origin_xyz": [float(v) for v in origin_xyz],
            "origin_rpy": [float(v) for v in origin_rpy],
            "home": 0.0,
        }
        if joint_type in ("prismatic", "revolute"):
            j_dict["axis"] = [float(v) for v in (axis if axis is not None else (0.0, 0.0, 1.0))]
            if joint_type == "prismatic":
                j_dict["limits"] = [-200.0, 200.0]
            else:
                j_dict["continuous"] = True
        joints.append(j_dict)

    if axis_name is not None and axis_name.strip() and resolved_joint_id:
        _assign_axis_mapping(axis_mapping, axis_name.strip(), resolved_joint_id)

    updated = MachineManifest.model_validate(data)
    return updated, resolved_joint_id


def _assign_axis_mapping(
    axis_mapping: Dict[str, str],
    axis_name: Optional[str],
    joint_id: str,
) -> None:
    stale_keys = [k for k, v in axis_mapping.items() if v == joint_id and k != axis_name]
    for k in stale_keys:
        del axis_mapping[k]
    if axis_name is not None and axis_name.strip():
        axis_mapping[axis_name.strip()] = joint_id


def _apply_pneumatic_2pos_patch(
    joint_dict: Dict[str, Any],
    pneumatic_val: Any,
    patch: Mapping[str, Any],
) -> None:
    if pneumatic_val is None or pneumatic_val is False:
        joint_dict["pneumatic_2pos"] = False
        return

    if isinstance(pneumatic_val, bool):
        joint_dict["pneumatic_2pos"] = True
        if joint_dict.get("type") == "fixed":
            joint_dict["type"] = "prismatic"
        if joint_dict.get("axis") is None and "axis" not in patch:
            joint_dict["axis"] = [0.0, 0.0, 1.0]
        if joint_dict.get("limits") is None and "limits" not in patch:
            joint_dict["limits"] = [0.0, 50.0]
        return

    if isinstance(pneumatic_val, Mapping):
        joint_dict["pneumatic_2pos"] = dict(pneumatic_val)
        enabled = bool(pneumatic_val.get("enabled", True))
        if enabled:
            if joint_dict.get("type") == "fixed":
                joint_dict["type"] = "prismatic"
            if joint_dict.get("axis") is None and "axis" not in patch:
                joint_dict["axis"] = [0.0, 0.0, 1.0]
            s0 = pneumatic_val.get("stroke_retracted", pneumatic_val.get("retracted", 0.0))
            s1 = pneumatic_val.get("stroke_extended", pneumatic_val.get("extended", 50.0))
            if "limits" not in patch:
                lo, hi = min(float(s0), float(s1)), max(float(s0), float(s1))
                joint_dict["limits"] = [lo, hi]
            if "home" not in patch:
                joint_dict["home"] = float(s0)
        return

    raise ValueError("pneumatic_2pos must be bool, object, or null")


def _extract_reference_axes(op_payload: Mapping[str, Any]) -> Optional[Dict[str, float]]:
    raw = op_payload.get("reference_axes")
    if not isinstance(raw, Mapping) or not raw:
        return None
    out: Dict[str, float] = {}
    for k, v in raw.items():
        if v is None:
            continue
        fv = float(v)
        if math.isfinite(fv):
            out[str(k)] = fv
    return out or None


def _transform_link_stl_and_bounds(
    link_dict: Dict[str, Any],
    machine_dir: Path,
    delta_t: np.ndarray,
    world_up: WorldUp,
) -> bool:
    """Transform `meshes/<link_id>.stl` (or bake parametric primitive to STL) by `delta_t`."""
    geom = link_dict.get("geometry", {})
    prev_rev = int(geom.get("mesh_revision", 1))
    color_hex = str(geom.get("color_hex", "#8899aa"))

    if geom.get("type") != "mesh":
        # Bake parametric link (box/cylinder/extruded_profile/revolved_profile) to canonical STL
        validated_link = LinkSpec.model_validate(link_dict)
        baked_solid = build_link_solid(validated_link, base_dir=machine_dir)
        tm_out = baked_solid.trimesh.copy()
        tm_out.apply_transform(delta_t)

        canonical_rel = f"meshes/{link_dict['id']}.stl"
        out_path = Path(machine_dir) / canonical_rel
        out_path.parent.mkdir(parents=True, exist_ok=True)
        stl_bytes = tm_out.export(file_type="stl")
        out_path.write_bytes(bytes(stl_bytes) if not isinstance(stl_bytes, bytes) else stl_bytes)

        link_dict["geometry"] = {
            "type": "mesh",
            "uri": canonical_rel,
            "scale": 1.0,
            "color_hex": color_hex,
            "mesh_revision": prev_rev + 1,
        }
        link_dict["cad_bounds"] = compute_cad_bounds(tm_out, world_up=world_up).model_dump()
        return True

    raw_uri = Path(str(geom["uri"]))
    mesh_path = raw_uri if raw_uri.is_absolute() else (Path(machine_dir) / raw_uri)
    if not mesh_path.is_file():
        raise FileNotFoundError(f"Mesh asset not found for Pivot-Only transform: {mesh_path}")

    loaded = trimesh.load(str(mesh_path), force="mesh")
    tm = loaded.dump(concatenate=True) if isinstance(loaded, trimesh.Scene) else loaded
    if not isinstance(tm, trimesh.Trimesh) or len(tm.faces) == 0:
        raise ValueError(f"Invalid mesh asset '{mesh_path}'")

    scale = float(geom.get("scale", 1.0))
    scale_xyz = geom.get("scale_xyz")
    ox_raw = geom.get("origin_xyz")
    or_raw = geom.get("origin_rpy")
    has_urdf_local_offset = (
        (isinstance(scale_xyz, (list, tuple)) and len(scale_xyz) == 3)
        or ox_raw is not None
        or or_raw is not None
    )

    tm_out = tm.copy()
    if has_urdf_local_offset:
        if isinstance(scale_xyz, (list, tuple)) and len(scale_xyz) == 3:
            sx, sy, sz = float(scale_xyz[0]), float(scale_xyz[1]), float(scale_xyz[2])
            tm_out.vertices = np.asarray(tm_out.vertices, dtype=np.float64) * np.array(
                [sx, sy, sz], dtype=np.float64
            )
            if sx * sy * sz < 0.0:
                tm_out.invert()
        elif scale != 1.0 and abs(scale) > 1e-12:
            tm_out.apply_scale(scale)

        if ox_raw is not None or or_raw is not None:
            xyz_off = [float(v) for v in (ox_raw if ox_raw is not None else (0.0, 0.0, 0.0))]
            rpy_off = [float(v) for v in (or_raw if or_raw is not None else (0.0, 0.0, 0.0))]
            tm_out.apply_transform(make_origin_transform(xyz_off, rpy_off))

        tm_out.apply_transform(delta_t)
        scale = 1.0
        geom["scale"] = 1.0
        geom.pop("scale_xyz", None)
        geom.pop("origin_xyz", None)
        geom.pop("origin_rpy", None)
    else:
        local_delta = delta_t.copy()
        if scale != 1.0 and abs(scale) > 1e-12:
            local_delta[:3, 3] = local_delta[:3, 3] / scale
        tm_out.apply_transform(local_delta)

    canonical_rel = f"meshes/{link_dict['id']}.stl"
    out_path = Path(machine_dir) / canonical_rel
    out_path.parent.mkdir(parents=True, exist_ok=True)
    stl_bytes = tm_out.export(file_type="stl")
    out_path.write_bytes(bytes(stl_bytes) if not isinstance(stl_bytes, bytes) else stl_bytes)

    geom["uri"] = canonical_rel
    geom["mesh_revision"] = prev_rev + 1

    tm_bounds = tm_out.copy()
    if scale != 1.0:
        tm_bounds.apply_scale(scale)
    link_dict["cad_bounds"] = compute_cad_bounds(tm_bounds, world_up=world_up).model_dump()
    return True


def _compensate_child_frames_for_delta(
    data: Dict[str, Any],
    link_id: str,
    delta_t: np.ndarray,
) -> None:
    """Apply `T_new = delta_t @ T_old` to direct child joints, mounts, and stretch anchors."""
    for jc in data["joints"]:
        if jc["parent"] == link_id:
            t_old = make_origin_transform(
                jc.get("origin_xyz", [0.0, 0.0, 0.0]),
                jc.get("origin_rpy", [0.0, 0.0, 0.0]),
            )
            xyz, rpy = _transform_to_xyz_rpy(delta_t @ t_old)
            jc["origin_xyz"] = xyz
            jc["origin_rpy"] = rpy

        ls = jc.get("linear_stretch")
        if isinstance(ls, dict):
            if ls.get("anchor_parent_link") == link_id:
                p = np.asarray(ls["anchor_parent_xyz"], dtype=np.float64)
                p_new = delta_t[:3, :3] @ p + delta_t[:3, 3]
                ls["anchor_parent_xyz"] = [float(p_new[0]), float(p_new[1]), float(p_new[2])]
            if ls.get("anchor_target_link") == link_id:
                p = np.asarray(ls["anchor_target_xyz"], dtype=np.float64)
                p_new = delta_t[:3, :3] @ p + delta_t[:3, 3]
                ls["anchor_target_xyz"] = [float(p_new[0]), float(p_new[1]), float(p_new[2])]

    for mount in data.get("mounts", {}).values():
        if mount.get("parent_link") == link_id:
            t_m_old = make_origin_transform(
                mount.get("origin_xyz", [0.0, 0.0, 0.0]),
                mount.get("origin_rpy", [0.0, 0.0, 0.0]),
            )
            xyz, rpy = _transform_to_xyz_rpy(delta_t @ t_m_old)
            mount["origin_xyz"] = xyz
            mount["origin_rpy"] = rpy


def _op_add_primitive_link(
    data: Dict[str, Any],
    machine_dir: Path,
    op_payload: Mapping[str, Any],
) -> Set[str]:
    raw_link_id = str(op_payload.get("link_id", "")).strip()
    link_id = validate_safe_id(raw_link_id, "link_id")
    if any(l["id"] == link_id for l in data["links"]):
        raise ValueError(f"Link '{link_id}' already exists")

    geom = op_payload.get("geometry")
    if not isinstance(geom, Mapping):
        raise ValueError("add_primitive_link requires 'geometry' dict")

    parent_link_id = op_payload.get("parent_link_id")
    if parent_link_id is None:
        child_links = {j["child"] for j in data["joints"]}
        roots = [l["id"] for l in data["links"] if l["id"] not in child_links]
        parent_link_id = roots[0] if roots else data["links"][0]["id"]
    if not any(l["id"] == parent_link_id for l in data["links"]):
        raise ValueError(f"Unknown parent_link_id '{parent_link_id}'")

    link_dict: Dict[str, Any] = {
        "id": link_id,
        "geometry": dict(geom),
        "default_visibility": op_payload.get("default_visibility", "SOLID"),
    }
    if op_payload.get("visibility_group") is not None:
        link_dict["visibility_group"] = op_payload["visibility_group"]
    if op_payload.get("xray_alpha") is not None:
        link_dict["xray_alpha"] = float(op_payload["xray_alpha"])
    data["links"].append(link_dict)

    existing_jids = {j["id"] for j in data["joints"]}
    joint_raw = dict(op_payload.get("joint") or {})
    if "id" in joint_raw and str(joint_raw["id"]).strip():
        jid = validate_safe_id(str(joint_raw["id"]).strip(), "joint.id")
        if jid in existing_jids:
            raise ValueError(f"Joint '{jid}' already exists")
    else:
        jid = deduplicate_id(f"J_{link_id}", existing_jids)

    joint_raw["id"] = jid
    joint_raw.setdefault("type", "fixed")
    joint_raw["parent"] = str(parent_link_id)
    joint_raw["child"] = link_id
    joint_raw.setdefault("origin_xyz", [0.0, 0.0, 0.0])
    joint_raw.setdefault("origin_rpy", [0.0, 0.0, 0.0])
    if "pneumatic_2pos" in joint_raw:
        _apply_pneumatic_2pos_patch(joint_raw, joint_raw["pneumatic_2pos"], joint_raw)
    data["joints"].append(joint_raw)

    axis_name = op_payload.get("axis_name")
    if axis_name is not None and str(axis_name).strip():
        _assign_axis_mapping(data["axis_mapping"], str(axis_name).strip(), jid)

    validated = MachineManifest.model_validate(data)
    build_link_solid(validated.get_link(link_id), base_dir=machine_dir)
    return {link_id}


def _op_remove_link(
    data: Dict[str, Any],
    manifest: MachineManifest,
    op_payload: Mapping[str, Any],
) -> Set[str]:
    link_id = str(op_payload.get("link_id", "")).strip()
    if not link_id or not any(l["id"] == link_id for l in data["links"]):
        raise ValueError(f"Unknown link_id '{link_id}'")
    if link_id == manifest.root_link_id:
        raise ValueError("Cannot remove root link")

    reparent_children = bool(op_payload.get("reparent_children_to_parent", True))
    incoming = next((j for j in data["joints"] if j["child"] == link_id), None)
    if incoming is None:
        raise ValueError(f"Link '{link_id}' has no incoming parent joint")

    removed_links: Set[str]
    removed_joints: Set[str]

    if reparent_children:
        ref_axes = _extract_reference_axes(op_payload)
        solver = KinematicTreeSolver(manifest)
        home_poses = solver.solve(ref_axes, enforce_limits=False).link_poses
        t_parent = home_poses[incoming["parent"]]
        t_removed = home_poses[link_id]
        t_rel = invert_rigid_transform(t_parent) @ t_removed

        for jc in data["joints"]:
            if jc["parent"] == link_id:
                t_jc_old = make_origin_transform(
                    jc.get("origin_xyz", [0.0, 0.0, 0.0]),
                    jc.get("origin_rpy", [0.0, 0.0, 0.0]),
                )
                xyz, rpy = _transform_to_xyz_rpy(t_rel @ t_jc_old)
                jc["parent"] = incoming["parent"]
                jc["origin_xyz"] = xyz
                jc["origin_rpy"] = rpy

        removed_links = {link_id}
        removed_joints = {incoming["id"]}
    else:
        children_by_parent: Dict[str, List[str]] = {}
        for j in data["joints"]:
            children_by_parent.setdefault(j["parent"], []).append(j["child"])
        removed_links = set()
        stack = [link_id]
        while stack:
            curr = stack.pop()
            if curr not in removed_links:
                removed_links.add(curr)
                stack.extend(children_by_parent.get(curr, ()))
        removed_joints = {
            j["id"]
            for j in data["joints"]
            if j["child"] in removed_links or j["parent"] in removed_links
        }

    data["links"] = [l for l in data["links"] if l["id"] not in removed_links]
    remaining_joints: List[Dict[str, Any]] = []
    for j in data["joints"]:
        if j["id"] in removed_joints:
            continue
        if isinstance(j.get("mimic"), dict) and j["mimic"].get("joint") in removed_joints:
            j["mimic"] = None
        remaining_joints.append(j)
    data["joints"] = remaining_joints

    data["axis_mapping"] = {
        ax: jid for ax, jid in data["axis_mapping"].items() if jid not in removed_joints
    }
    data["mounts"] = {
        m_name: m
        for m_name, m in data.get("mounts", {}).items()
        if m.get("parent_link") not in removed_links
    }
    data["virtual_sensors"] = [
        s
        for s in data.get("virtual_sensors", ())
        if s.get("sensor_link") not in removed_links
    ]
    cr = data.get("collision_rules", {})
    if "pairs" in cr:
        cr["pairs"] = [
            p
            for p in cr["pairs"]
            if p.get("a") not in removed_links and p.get("b") not in removed_links
        ]
    if "watchlist" in cr:
        cr["watchlist"] = [
            pair
            for pair in cr["watchlist"]
            if len(pair) == 2 and pair[0] not in removed_links and pair[1] not in removed_links
        ]
    return set()


def _op_reparent_link(
    data: Dict[str, Any],
    manifest: MachineManifest,
    op_payload: Mapping[str, Any],
) -> Set[str]:
    link_id = str(op_payload.get("link_id", "")).strip()
    new_parent = str(op_payload.get("new_parent_link_id", "")).strip()
    keep_world_pose = bool(op_payload.get("keep_world_pose", True))

    if link_id == manifest.root_link_id:
        raise ValueError("Cannot reparent root link")
    if not any(l["id"] == link_id for l in data["links"]):
        raise ValueError(f"Unknown link_id '{link_id}'")
    if not any(l["id"] == new_parent for l in data["links"]):
        raise ValueError(f"Unknown new_parent_link_id '{new_parent}'")
    if link_id == new_parent:
        raise ValueError(f"Cannot reparent link '{link_id}' onto itself")

    incoming = next((j for j in data["joints"] if j["child"] == link_id), None)
    if incoming is None:
        raise ValueError(f"Link '{link_id}' has no incoming joint")

    if keep_world_pose:
        ref_axes = _extract_reference_axes(op_payload)
        solver = KinematicTreeSolver(manifest)
        poses = solver.solve(ref_axes, enforce_limits=False).link_poses
        t_world_child = poses[link_id]
        t_world_new_parent = poses[new_parent]
        # Account for non-zero home displacement/rotation inside incoming joint
        t_old_origin = make_origin_transform(
            incoming.get("origin_xyz", [0.0, 0.0, 0.0]),
            incoming.get("origin_rpy", [0.0, 0.0, 0.0]),
        )
        t_world_old_parent = poses[incoming["parent"]]
        t_motion = invert_rigid_transform(t_world_old_parent @ t_old_origin) @ t_world_child
        t_new_origin = (
            invert_rigid_transform(t_world_new_parent)
            @ t_world_child
            @ invert_rigid_transform(t_motion)
        )
        xyz, rpy = _transform_to_xyz_rpy(t_new_origin)
        incoming["origin_xyz"] = xyz
        incoming["origin_rpy"] = rpy

    incoming["parent"] = new_parent
    return set()


def _op_update_joint(
    data: Dict[str, Any],
    manifest: MachineManifest,
    machine_dir: Path,
    op_payload: Mapping[str, Any],
) -> Set[str]:
    joint_id = str(op_payload.get("joint_id", "")).strip()
    patch = op_payload.get("patch")
    if not isinstance(patch, Mapping):
        raise ValueError("update_joint requires 'patch' object")

    joint_dict = next((j for j in data["joints"] if j["id"] == joint_id), None)
    if joint_dict is None:
        raise ValueError(f"Unknown joint_id '{joint_id}'")

    keep_world_pose = bool(op_payload.get("keep_world_pose", False))
    ref_axes = _extract_reference_axes(op_payload)
    old_poses: Optional[Dict[str, np.ndarray]] = None
    if keep_world_pose:
        old_poses = KinematicTreeSolver(manifest).solve(ref_axes, enforce_limits=False).link_poses

    allowed_fields = {
        "type",
        "origin_xyz",
        "origin_rpy",
        "axis",
        "sign",
        "limits",
        "continuous",
        "home",
        "mimic",
        "dual_gantry",
        "drivetrain_ratio",
        "linear_stretch",
    }
    for key, val in patch.items():
        if key in allowed_fields:
            joint_dict[key] = copy.deepcopy(val)

    if "pneumatic_2pos" in patch:
        _apply_pneumatic_2pos_patch(joint_dict, patch["pneumatic_2pos"], patch)

    if joint_dict.get("type") in ("prismatic", "revolute") and joint_dict.get("axis") is None:
        joint_dict["axis"] = [0.0, 0.0, 1.0]

    if "axis_name" in op_payload:
        raw_axis_name = op_payload["axis_name"]
        _assign_axis_mapping(
            data["axis_mapping"],
            str(raw_axis_name) if raw_axis_name is not None else None,
            joint_id,
        )
    elif "axis_name" in patch:
        raw_axis_name = patch["axis_name"]
        _assign_axis_mapping(
            data["axis_mapping"],
            str(raw_axis_name) if raw_axis_name is not None else None,
            joint_id,
        )

    dirty_links: Set[str] = set()
    if keep_world_pose and old_poses is not None:
        candidate_manifest = MachineManifest.model_validate(data)
        new_poses = KinematicTreeSolver(candidate_manifest).solve(
            ref_axes, enforce_limits=False
        ).link_poses
        child_link_id = str(joint_dict["child"])
        t_old = old_poses[child_link_id]
        t_new = new_poses[child_link_id]
        delta_t = invert_rigid_transform(t_new) @ t_old

        if not np.allclose(delta_t, np.eye(4, dtype=np.float64), atol=1e-9):
            child_link_dict = next(l for l in data["links"] if l["id"] == child_link_id)
            if _transform_link_stl_and_bounds(
                child_link_dict,
                machine_dir=machine_dir,
                delta_t=delta_t,
                world_up=candidate_manifest.world_up,
            ):
                dirty_links.add(child_link_id)
            _compensate_child_frames_for_delta(data, child_link_id, delta_t)

    return dirty_links


def _op_update_link(
    data: Dict[str, Any],
    op_payload: Mapping[str, Any],
) -> Set[str]:
    link_id = str(op_payload.get("link_id", "")).strip()
    patch = op_payload.get("patch")
    if not isinstance(patch, Mapping):
        raise ValueError("update_link requires 'patch' object")
    link_dict = next((l for l in data["links"] if l["id"] == link_id), None)
    if link_dict is None:
        raise ValueError(f"Unknown link_id '{link_id}'")

    dirty: Set[str] = set()
    if "color_hex" in patch and patch["color_hex"] is not None:
        geom = link_dict["geometry"]
        new_color = str(patch["color_hex"])
        if geom.get("color_hex") != new_color:
            geom["color_hex"] = new_color
            if geom.get("type") == "mesh":
                geom["mesh_revision"] = int(geom.get("mesh_revision", 1)) + 1
            dirty.add(link_id)

    for key in ("visibility_group", "default_visibility", "xray_alpha", "feature_flag"):
        if key in patch:
            link_dict[key] = patch[key]

    return dirty


def _op_set_mount(data: Dict[str, Any], op_payload: Mapping[str, Any]) -> Set[str]:
    mount_name = str(op_payload.get("mount_name", "")).strip()
    if not mount_name:
        raise ValueError("set_mount requires non-empty 'mount_name'")
    parent_link = str(op_payload.get("parent_link", "")).strip()
    if not any(l["id"] == parent_link for l in data["links"]):
        raise ValueError(f"Unknown mount parent_link '{parent_link}'")

    mount_spec = MountSpec(
        parent_link=parent_link,
        origin_xyz=tuple(float(v) for v in op_payload.get("origin_xyz", (0.0, 0.0, 0.0))),  # type: ignore[arg-type]
        origin_rpy=tuple(float(v) for v in op_payload.get("origin_rpy", (0.0, 0.0, 0.0))),  # type: ignore[arg-type]
    )
    data.setdefault("mounts", {})[mount_name] = mount_spec.model_dump()
    return set()


def _op_remove_mount(data: Dict[str, Any], op_payload: Mapping[str, Any]) -> Set[str]:
    mount_name = str(op_payload.get("mount_name", "")).strip()
    mounts = data.setdefault("mounts", {})
    if mount_name not in mounts:
        raise ValueError(f"Unknown mount_name '{mount_name}'")
    del mounts[mount_name]
    return set()


def _op_upsert_sensor(data: Dict[str, Any], op_payload: Mapping[str, Any]) -> Set[str]:
    raw_sensor = op_payload.get("sensor")
    if not isinstance(raw_sensor, Mapping):
        raw_sensor = {
            k: v
            for k, v in op_payload.items()
            if k not in ("op", "persist")
        }
    sensor_dict = dict(raw_sensor)
    sensor_id = str(sensor_dict.get("id", "")).strip()
    if not sensor_id:
        raise ValueError("upsert_sensor requires sensor 'id'")

    sensors: List[Dict[str, Any]] = data.setdefault("virtual_sensors", [])
    existing_idx = next((i for i, s in enumerate(sensors) if s.get("id") == sensor_id), None)
    if existing_idx is not None:
        sensors[existing_idx] = sensor_dict
    else:
        sensors.append(sensor_dict)
    return set()


def _op_remove_sensor(data: Dict[str, Any], op_payload: Mapping[str, Any]) -> Set[str]:
    sensor_id = str(op_payload.get("sensor_id") or op_payload.get("id") or "").strip()
    sensors: List[Dict[str, Any]] = data.setdefault("virtual_sensors", [])
    filtered = [s for s in sensors if s.get("id") != sensor_id]
    if len(filtered) == len(sensors):
        raise ValueError(f"Unknown sensor_id '{sensor_id}'")
    data["virtual_sensors"] = filtered
    return set()


def apply_assembly_operation(
    manifest: MachineManifest,
    machine_dir: Path,
    op_payload: Mapping[str, Any],
) -> Tuple[MachineManifest, Set[str]]:
    """Apply an atomic builder operation to `manifest` (+ STL mesh if Pivot-Only).

    Returns `(updated_manifest, dirty_link_ids)` where `dirty_link_ids` identifies links
    whose `.glb` cache entries must be invalidated.
    """
    op = str(op_payload.get("op", "")).strip()
    if not op:
        raise ValueError("Assembly operation requires 'op'")

    data = copy.deepcopy(manifest.model_dump())

    if op == "add_primitive_link":
        dirty = _op_add_primitive_link(data, machine_dir, op_payload)
    elif op == "remove_link":
        dirty = _op_remove_link(data, manifest, op_payload)
    elif op == "reparent_link":
        dirty = _op_reparent_link(data, manifest, op_payload)
    elif op == "update_joint":
        dirty = _op_update_joint(data, manifest, machine_dir, op_payload)
    elif op == "update_link":
        dirty = _op_update_link(data, op_payload)
    elif op == "set_mount":
        dirty = _op_set_mount(data, op_payload)
    elif op == "remove_mount":
        dirty = _op_remove_mount(data, op_payload)
    elif op == "upsert_sensor":
        dirty = _op_upsert_sensor(data, op_payload)
    elif op == "remove_sensor":
        dirty = _op_remove_sensor(data, op_payload)
    else:
        raise ValueError(f"Unsupported assembly operation: '{op}'")

    try:
        updated = MachineManifest.model_validate(data)
    except ValidationError as exc:
        raise ValueError(f"Invalid manifest after '{op}': {exc}") from exc

    return updated, dirty
