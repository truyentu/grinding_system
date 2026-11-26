"""Bidirectional URDF <-> Universal Machine Manifest v1.1 converter.

Pure headless core module (stdlib + `machine_sim.core.manifest_schema` ONLY).

Unit Conversion Invariant:
- MachineManifest v1.1 uses millimeters (`mm`) and degrees (`deg`).
- Standard ROS URDF uses meters (`m`) and radians (`rad`).
- Export (`manifest_to_urdf`): converts lengths `mm -> m` (`* 1e-3`) and angles
  `deg -> rad` (`math.radians`) on joint origins, box sizes, cylinder dimensions,
  joint limits, and mimic offsets, while embedding v1.1 extensions in a clean
  `<machine_sim version="1.1">` block.
- Import (`urdf_to_manifest`): converts standard URDF geometry/joint tags back
  from `m -> mm` and `rad -> deg` so external edits to URDF tags take effect,
  re-hydrating v1.1 extensions when `<machine_sim>` is present and synthesizing
  valid defaults when importing plain third-party ROS URDFs.
"""

from __future__ import annotations

import json
import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple, Union

from machine_sim.core.manifest_schema import (
    BoxGeometrySpec,
    CylinderGeometrySpec,
    ExtrudedProfileGeometrySpec,
    JointSpec,
    LinkSpec,
    MachineManifest,
    MeshGeometrySpec,
    RevolvedProfileGeometrySpec,
)

MM_TO_M = 1e-3
M_TO_MM = 1000.0
_SAFE_ID_SANITIZE_RE = re.compile(r"[^A-Za-z0-9_-]+")


def _fmt_float(value: float) -> str:
    val = float(value)
    if abs(val) < 1e-15:
        val = 0.0
    return f"{val:.15g}"


def _fmt_vec3(vec: Sequence[float]) -> str:
    return f"{_fmt_float(vec[0])} {_fmt_float(vec[1])} {_fmt_float(vec[2])}"


def _parse_floats(raw: Optional[str], expected: int, default: Tuple[float, ...]) -> Tuple[float, ...]:
    if not raw or not raw.strip():
        return default
    parts = raw.strip().split()
    if len(parts) != expected:
        raise ValueError(f"Expected {expected} numeric values in URDF attribute, got '{raw}'")
    vals = tuple(float(p) for p in parts)
    for v in vals:
        if not math.isfinite(v):
            raise ValueError(f"Non-finite number in URDF attribute: '{raw}'")
    return vals


def _hex_to_rgba_str(color_hex: str) -> str:
    raw = color_hex.strip().lstrip("#")
    if len(raw) == 6:
        r = int(raw[0:2], 16) / 255.0
        g = int(raw[2:4], 16) / 255.0
        b = int(raw[4:6], 16) / 255.0
        a = 1.0
    elif len(raw) == 8:
        r = int(raw[0:2], 16) / 255.0
        g = int(raw[2:4], 16) / 255.0
        b = int(raw[4:6], 16) / 255.0
        a = int(raw[6:8], 16) / 255.0
    else:
        r, g, b, a = 136 / 255.0, 153 / 255.0, 170 / 255.0, 1.0
    return f"{r:.6f} {g:.6f} {b:.6f} {a:.6f}"


def _rgba_str_to_hex(rgba_str: str) -> str:
    parts = [float(p) for p in rgba_str.strip().split()]
    if len(parts) < 3:
        return "#8899aa"
    r = max(0, min(255, int(round(parts[0] * 255.0))))
    g = max(0, min(255, int(round(parts[1] * 255.0))))
    b = max(0, min(255, int(round(parts[2] * 255.0))))
    if len(parts) >= 4 and parts[3] < 0.999:
        a = max(0, min(255, int(round(parts[3] * 255.0))))
        return f"#{r:02x}{g:02x}{b:02x}{a:02x}"
    return f"#{r:02x}{g:02x}{b:02x}"


def _sanitize_machine_id(raw: str) -> str:
    cleaned = _SAFE_ID_SANITIZE_RE.sub("_", raw.strip()).strip("_")
    return cleaned or "imported_urdf"


def _emit_optional_geom_origin(visual_el: ET.Element, geom: Any) -> None:
    extra = getattr(geom, "model_extra", None) or {}
    ox_raw = extra.get("origin_xyz")
    or_raw = extra.get("origin_rpy")
    if ox_raw is None and or_raw is None:
        return
    xyz = tuple(float(v) for v in (ox_raw if ox_raw is not None else (0.0, 0.0, 0.0)))
    rpy = tuple(float(v) for v in (or_raw if or_raw is not None else (0.0, 0.0, 0.0)))
    if len(xyz) == 3 and len(rpy) == 3 and (
        any(abs(v) > 1e-12 for v in xyz) or any(abs(v) > 1e-12 for v in rpy)
    ):
        ET.SubElement(
            visual_el,
            "origin",
            xyz=_fmt_vec3((xyz[0] * MM_TO_M, xyz[1] * MM_TO_M, xyz[2] * MM_TO_M)),
            rpy=_fmt_vec3((math.radians(rpy[0]), math.radians(rpy[1]), math.radians(rpy[2]))),
        )


def _add_visual_geometry(link_el: ET.Element, link: LinkSpec) -> None:
    """Emit standard ROS URDF `<visual>` geometry in meters + `<material>` color."""
    visual_el = ET.SubElement(link_el, "visual")
    geom = link.geometry

    if isinstance(geom, BoxGeometrySpec):
        _emit_optional_geom_origin(visual_el, geom)
        geom_el = ET.SubElement(visual_el, "geometry")
        ET.SubElement(
            geom_el,
            "box",
            size=_fmt_vec3((geom.size[0] * MM_TO_M, geom.size[1] * MM_TO_M, geom.size[2] * MM_TO_M)),
        )
    elif isinstance(geom, CylinderGeometrySpec):
        _emit_optional_geom_origin(visual_el, geom)
        geom_el = ET.SubElement(visual_el, "geometry")
        ET.SubElement(
            geom_el,
            "cylinder",
            radius=_fmt_float(geom.radius * MM_TO_M),
            length=_fmt_float(geom.length * MM_TO_M),
        )
    elif isinstance(geom, RevolvedProfileGeometrySpec):
        # Standard URDF visual proxy: bounding cylinder of revolved profile
        rs = [p[0] for p in geom.profile_rz]
        zs = [p[1] for p in geom.profile_rz]
        r_max = max(max(rs), 1e-3)
        z_min, z_max = min(zs), max(zs)
        length_mm = max(z_max - z_min, 1e-3)
        z_mid_mm = 0.5 * (z_min + z_max)
        if abs(z_mid_mm) > 1e-12:
            ET.SubElement(
                visual_el,
                "origin",
                xyz=_fmt_vec3((0.0, 0.0, z_mid_mm * MM_TO_M)),
                rpy="0 0 0",
            )
        geom_el = ET.SubElement(visual_el, "geometry")
        ET.SubElement(
            geom_el,
            "cylinder",
            radius=_fmt_float(r_max * MM_TO_M),
            length=_fmt_float(length_mm * MM_TO_M),
        )
    elif isinstance(geom, ExtrudedProfileGeometrySpec):
        # Standard URDF visual proxy: bounding box of extruded 2D profile
        xs = [p[0] for p in geom.profile_xy]
        ys = [p[1] for p in geom.profile_xy]
        x_min, x_max = min(xs), max(xs)
        y_min, y_max = min(ys), max(ys)
        sx = max(x_max - x_min, 1e-3)
        sy = max(y_max - y_min, 1e-3)
        sz = max(geom.extrude_depth, 1e-3)
        cx, cy = 0.5 * (x_min + x_max), 0.5 * (y_min + y_max)
        if abs(cx) > 1e-12 or abs(cy) > 1e-12:
            ET.SubElement(
                visual_el,
                "origin",
                xyz=_fmt_vec3((cx * MM_TO_M, cy * MM_TO_M, 0.0)),
                rpy="0 0 0",
            )
        geom_el = ET.SubElement(visual_el, "geometry")
        ET.SubElement(
            geom_el,
            "box",
            size=_fmt_vec3((sx * MM_TO_M, sy * MM_TO_M, sz * MM_TO_M)),
        )
    elif isinstance(geom, MeshGeometrySpec):
        _emit_optional_geom_origin(visual_el, geom)
        geom_el = ET.SubElement(visual_el, "geometry")
        extra = geom.model_extra or {}
        scale_xyz = extra.get("scale_xyz")
        if isinstance(scale_xyz, (list, tuple)) and len(scale_xyz) == 3:
            scale_str = _fmt_vec3((float(scale_xyz[0]), float(scale_xyz[1]), float(scale_xyz[2])))
        else:
            s = _fmt_float(geom.scale)
            scale_str = f"{s} {s} {s}"
        ET.SubElement(geom_el, "mesh", filename=geom.uri, scale=scale_str)

    mat_el = ET.SubElement(visual_el, "material", name=f"mat_{link.id}")
    ET.SubElement(mat_el, "color", rgba=_hex_to_rgba_str(geom.color_hex))


def _urdf_joint_type_for(joint: JointSpec) -> str:
    if joint.type == "fixed":
        return "fixed"
    if joint.type == "prismatic":
        return "prismatic"
    if joint.type == "revolute":
        return "continuous" if joint.continuous else "revolute"
    if joint.type == "dual_gantry_coupled":
        return "prismatic"
    if joint.type == "linear_stretch":
        return "fixed"
    return "fixed"


def manifest_to_urdf(manifest: MachineManifest) -> str:
    """Export a validated Universal Machine Manifest v1.1 to standard ROS URDF XML.

    Standard URDF tags (`<link>`, `<joint>`, `<origin>`, `<box>`, `<cylinder>`,
    `<mesh>`, `<axis>`, `<limit>`, `<mimic>`) are strictly emitted in meters (`m`)
    and radians (`rad`). All v1.1 extensions are preserved in `<machine_sim version="1.1">`.
    """
    robot_el = ET.Element("robot", name=manifest.machine_id)

    # 1. Standard URDF <link> elements
    for link in manifest.links:
        link_el = ET.SubElement(robot_el, "link", name=link.id)
        _add_visual_geometry(link_el, link)

    # 2. Standard URDF <joint> elements
    for joint in manifest.joints:
        urdf_type = _urdf_joint_type_for(joint)
        joint_el = ET.SubElement(robot_el, "joint", name=joint.id, type=urdf_type)
        ET.SubElement(joint_el, "parent", link=joint.parent)
        ET.SubElement(joint_el, "child", link=joint.child)

        xyz_m = (
            joint.origin_xyz[0] * MM_TO_M,
            joint.origin_xyz[1] * MM_TO_M,
            joint.origin_xyz[2] * MM_TO_M,
        )
        rpy_rad = (
            math.radians(joint.origin_rpy[0]),
            math.radians(joint.origin_rpy[1]),
            math.radians(joint.origin_rpy[2]),
        )
        ET.SubElement(joint_el, "origin", xyz=_fmt_vec3(xyz_m), rpy=_fmt_vec3(rpy_rad))

        if joint.axis is not None:
            ET.SubElement(joint_el, "axis", xyz=_fmt_vec3(joint.axis))
        elif joint.type == "dual_gantry_coupled" and joint.dual_gantry is not None:
            ET.SubElement(joint_el, "axis", xyz=_fmt_vec3(joint.dual_gantry.translate_axis))

        if joint.limits is not None:
            lo, hi = joint.limits
            if joint.type in ("prismatic", "dual_gantry_coupled"):
                lo_u, hi_u = lo * MM_TO_M, hi * MM_TO_M
            elif joint.type == "revolute":
                lo_u, hi_u = math.radians(lo), math.radians(hi)
            else:
                lo_u, hi_u = lo, hi
            ET.SubElement(
                joint_el,
                "limit",
                lower=_fmt_float(lo_u),
                upper=_fmt_float(hi_u),
                effort="1000.0",
                velocity="10.0",
            )

        if joint.mimic is not None:
            if joint.type == "prismatic":
                offset_u = joint.mimic.offset * MM_TO_M
            elif joint.type == "revolute":
                offset_u = math.radians(joint.mimic.offset)
            else:
                offset_u = joint.mimic.offset
            ET.SubElement(
                joint_el,
                "mimic",
                joint=joint.mimic.joint,
                multiplier=_fmt_float(joint.mimic.multiplier),
                offset=_fmt_float(offset_u),
            )

    # 3. Clean v1.1 `<machine_sim version="1.1">` extension metadata
    ms_el = ET.SubElement(robot_el, "machine_sim", version="1.1")
    ET.SubElement(
        ms_el,
        "metadata",
        schema_version=manifest.schema_version,
        machine_id=manifest.machine_id,
        display_name=manifest.display_name,
        machine_category=manifest.machine_category,
        world_up=manifest.world_up,
    )

    if manifest.model_extra:
        extra_el = ET.SubElement(ms_el, "manifest_extra_json")
        extra_el.text = json.dumps(manifest.model_extra, ensure_ascii=False)

    am_el = ET.SubElement(ms_el, "axis_mapping")
    for axis_name, target_jid in manifest.axis_mapping.items():
        ET.SubElement(am_el, "axis", name=axis_name, joint=target_jid)

    mounts_el = ET.SubElement(ms_el, "mounts")
    for mount_name, mount in manifest.mounts.items():
        ET.SubElement(
            mounts_el,
            "mount",
            name=mount_name,
            parent_link=mount.parent_link,
            origin_xyz=_fmt_vec3(mount.origin_xyz),
            origin_rpy=_fmt_vec3(mount.origin_rpy),
        )

    links_ext_el = ET.SubElement(ms_el, "links")
    for link in manifest.links:
        attrs: Dict[str, str] = {
            "id": link.id,
            "default_visibility": link.default_visibility,
            "xray_alpha": _fmt_float(link.xray_alpha),
            "feature_flag": link.feature_flag,
        }
        if link.visibility_group is not None:
            attrs["visibility_group"] = link.visibility_group
        l_ext = ET.SubElement(links_ext_el, "link", **attrs)
        geom = link.geometry
        if isinstance(geom, (RevolvedProfileGeometrySpec, ExtrudedProfileGeometrySpec)):
            g_el = ET.SubElement(l_ext, "geometry_json")
            g_el.text = json.dumps(geom.model_dump(), ensure_ascii=False)
        else:
            # Store non-URDF geometry metadata (e.g. cylinder sections, exact color_hex, extra)
            geom_meta: Dict[str, Any] = {"color_hex": geom.color_hex}
            if isinstance(geom, CylinderGeometrySpec):
                geom_meta["sections"] = geom.sections
            if geom.model_extra:
                non_urdf_extra = {
                    ek: ev
                    for ek, ev in geom.model_extra.items()
                    if ek not in ("origin_xyz", "origin_rpy", "scale_xyz")
                }
                if non_urdf_extra:
                    geom_meta["extra"] = non_urdf_extra
            gm_el = ET.SubElement(l_ext, "geometry_meta_json")
            gm_el.text = json.dumps(geom_meta, ensure_ascii=False)
        if link.model_extra:
            le_el = ET.SubElement(l_ext, "extra_json")
            le_el.text = json.dumps(link.model_extra, ensure_ascii=False)

    joints_ext_el = ET.SubElement(ms_el, "joints")
    for joint in manifest.joints:
        j_ext = ET.SubElement(
            joints_ext_el,
            "joint",
            id=joint.id,
            type=joint.type,
            sign=str(int(joint.sign)),
            home=_fmt_float(joint.home),
            continuous="true" if joint.continuous else "false",
        )
        if joint.dual_gantry is not None:
            dg_el = ET.SubElement(j_ext, "dual_gantry_json")
            dg_el.text = json.dumps(joint.dual_gantry.model_dump(), ensure_ascii=False)
        if joint.drivetrain_ratio is not None:
            dr_el = ET.SubElement(j_ext, "drivetrain_ratio_json")
            dr_el.text = json.dumps(joint.drivetrain_ratio.model_dump(), ensure_ascii=False)
        if joint.linear_stretch is not None:
            ls_el = ET.SubElement(j_ext, "linear_stretch_json")
            ls_el.text = json.dumps(joint.linear_stretch.model_dump(), ensure_ascii=False)
        if joint.model_extra:
            je_el = ET.SubElement(j_ext, "extra_json")
            je_el.text = json.dumps(joint.model_extra, ensure_ascii=False)

    vs_el = ET.SubElement(ms_el, "virtual_sensors_json")
    vs_el.text = json.dumps(
        [s.model_dump() for s in manifest.virtual_sensors], ensure_ascii=False
    )

    cr_el = ET.SubElement(ms_el, "collision_rules_json")
    cr_el.text = json.dumps(manifest.collision_rules.model_dump(), ensure_ascii=False)

    ro_el = ET.SubElement(ms_el, "runtime_options_json")
    ro_el.text = json.dumps(manifest.runtime_options.model_dump(), ensure_ascii=False)

    ET.indent(robot_el, space="  ")
    body = ET.tostring(robot_el, encoding="unicode")
    return '<?xml version="1.0" encoding="UTF-8"?>\n' + body + "\n"


def _sphere_to_revolved_profile(radius_mm: float, steps: int = 16) -> Dict[str, Any]:
    """Represent a standard URDF `<sphere>` as a watertight revolved semicircle profile."""
    pts: List[List[float]] = []
    for i in range(steps + 1):
        theta = -0.5 * math.pi + math.pi * (i / steps)
        r = max(0.0, radius_mm * math.cos(theta))
        z = radius_mm * math.sin(theta)
        pts.append([r, z])
    return {
        "type": "revolved_profile",
        "profile_rz": pts,
        "sections": 48,
    }


def _parse_standard_link_geometry(
    link_el: ET.Element,
    global_materials: Dict[str, str],
) -> Dict[str, Any]:
    """Extract standard URDF `<visual>` (fallback `<collision>`) geometry converted `m -> mm`."""
    vis_el = link_el.find("visual")
    col_el = link_el.find("collision")
    holder = vis_el if vis_el is not None else col_el

    color_hex = "#8899aa"
    if vis_el is not None:
        mat_el = vis_el.find("material")
        if mat_el is not None:
            color_el = mat_el.find("color")
            if color_el is not None and "rgba" in color_el.attrib:
                color_hex = _rgba_str_to_hex(color_el.attrib["rgba"])
            elif "name" in mat_el.attrib and mat_el.attrib["name"] in global_materials:
                color_hex = global_materials[mat_el.attrib["name"]]

    if holder is None:
        return {"type": "box", "size": [10.0, 10.0, 10.0], "color_hex": color_hex}

    vis_origin_xyz_mm: Optional[List[float]] = None
    vis_origin_rpy_deg: Optional[List[float]] = None
    origin_el = holder.find("origin")
    if origin_el is not None:
        ox, oy, oz = _parse_floats(origin_el.attrib.get("xyz"), 3, (0.0, 0.0, 0.0))
        rr, rp, ry = _parse_floats(origin_el.attrib.get("rpy"), 3, (0.0, 0.0, 0.0))
        if abs(ox) > 1e-12 or abs(oy) > 1e-12 or abs(oz) > 1e-12:
            vis_origin_xyz_mm = [ox * M_TO_MM, oy * M_TO_MM, oz * M_TO_MM]
        if abs(rr) > 1e-12 or abs(rp) > 1e-12 or abs(ry) > 1e-12:
            vis_origin_rpy_deg = [math.degrees(rr), math.degrees(rp), math.degrees(ry)]

    def _with_origin(spec_dict: Dict[str, Any]) -> Dict[str, Any]:
        if vis_origin_xyz_mm is not None:
            spec_dict["origin_xyz"] = vis_origin_xyz_mm
        if vis_origin_rpy_deg is not None:
            spec_dict["origin_rpy"] = vis_origin_rpy_deg
        return spec_dict

    geom_el = holder.find("geometry")
    if geom_el is None:
        return _with_origin({"type": "box", "size": [10.0, 10.0, 10.0], "color_hex": color_hex})

    box_el = geom_el.find("box")
    if box_el is not None:
        sx, sy, sz = _parse_floats(box_el.attrib.get("size"), 3, (0.01, 0.01, 0.01))
        return _with_origin(
            {
                "type": "box",
                "size": [sx * M_TO_MM, sy * M_TO_MM, sz * M_TO_MM],
                "color_hex": color_hex,
            }
        )

    cyl_el = geom_el.find("cylinder")
    if cyl_el is not None:
        r = float(cyl_el.attrib["radius"])
        length = float(cyl_el.attrib["length"])
        return _with_origin(
            {
                "type": "cylinder",
                "radius": r * M_TO_MM,
                "length": length * M_TO_MM,
                "color_hex": color_hex,
            }
        )

    sph_el = geom_el.find("sphere")
    if sph_el is not None:
        r = float(sph_el.attrib["radius"])
        spec = _sphere_to_revolved_profile(r * M_TO_MM)
        spec["color_hex"] = color_hex
        return _with_origin(spec)

    mesh_el = geom_el.find("mesh")
    if mesh_el is not None:
        filename = mesh_el.attrib.get("filename", "").strip()
        if not filename:
            raise ValueError("URDF <mesh> element is missing 'filename' attribute")
        scale_raw = mesh_el.attrib.get("scale")
        scale_val = 1.0
        scale_xyz: Optional[List[float]] = None
        if scale_raw and scale_raw.strip():
            parts = [float(p) for p in scale_raw.strip().split()]
            for pv in parts:
                if not math.isfinite(pv) or abs(pv) <= 1e-12:
                    raise ValueError(f"URDF <mesh> scale values must be finite and non-zero, got '{scale_raw}'")
            if len(parts) == 1:
                s0 = parts[0]
                scale_val = abs(s0)
                if s0 < 0.0:
                    scale_xyz = [s0, s0, s0]
            elif len(parts) == 3:
                sx, sy, sz = parts[0], parts[1], parts[2]
                scale_val = (abs(sx) * abs(sy) * abs(sz)) ** (1.0 / 3.0)
                if (
                    abs(sx - scale_val) > 1e-12
                    or abs(sy - scale_val) > 1e-12
                    or abs(sz - scale_val) > 1e-12
                ):
                    scale_xyz = [sx, sy, sz]
            else:
                raise ValueError(f"Expected 1 or 3 numeric values in URDF <mesh scale>, got '{scale_raw}'")
        mesh_spec: Dict[str, Any] = {
            "type": "mesh",
            "uri": filename,
            "scale": scale_val,
            "color_hex": color_hex,
        }
        if scale_xyz is not None:
            mesh_spec["scale_xyz"] = scale_xyz
        return _with_origin(mesh_spec)

    return _with_origin({"type": "box", "size": [10.0, 10.0, 10.0], "color_hex": color_hex})


def urdf_to_manifest(
    urdf_xml: str,
    *,
    machine_id: Optional[str] = None,
) -> MachineManifest:
    """Import a URDF XML string (v1.1-enriched OR plain standard ROS URDF) into MachineManifest.

    Standard URDF geometry & joint tags (`<origin>`, `<box>`, `<cylinder>`, `<mesh>`,
    `<axis>`, `<limit>`, `<mimic>`) are always parsed and converted (`m -> mm`, `rad -> deg`).
    """
    if not isinstance(urdf_xml, str) or not urdf_xml.strip():
        raise ValueError("Invalid URDF XML: input is empty")
    try:
        root = ET.fromstring(urdf_xml)
    except ET.ParseError as exc:
        raise ValueError(f"Invalid URDF XML: {exc}") from exc

    if root.tag != "robot":
        raise ValueError(f"Expected root <robot> tag in URDF XML, got <{root.tag}>")

    robot_name = root.attrib.get("name", "imported_urdf").strip() or "imported_urdf"

    # Global top-level <material> palette for plain ROS URDFs
    global_materials: Dict[str, str] = {}
    for mat_el in root.findall("material"):
        m_name = mat_el.attrib.get("name")
        color_el = mat_el.find("color")
        if m_name and color_el is not None and "rgba" in color_el.attrib:
            global_materials[m_name] = _rgba_str_to_hex(color_el.attrib["rgba"])

    # Optional <machine_sim version="1.1"> extension block
    ms_el = root.find("machine_sim")
    meta_el = ms_el.find("metadata") if ms_el is not None else None

    link_ext_by_id: Dict[str, ET.Element] = {}
    joint_ext_by_id: Dict[str, ET.Element] = {}
    if ms_el is not None:
        links_ext = ms_el.find("links")
        if links_ext is not None:
            for el in links_ext.findall("link"):
                if "id" in el.attrib:
                    link_ext_by_id[el.attrib["id"]] = el
        joints_ext = ms_el.find("joints")
        if joints_ext is not None:
            for el in joints_ext.findall("joint"):
                if "id" in el.attrib:
                    joint_ext_by_id[el.attrib["id"]] = el

    # 1. Parse links (standard URDF first, overlay v1.1 non-URDF metadata)
    links_data: List[Dict[str, Any]] = []
    for link_el in root.findall("link"):
        lid = link_el.attrib.get("name", "").strip()
        if not lid:
            raise ValueError("URDF <link> element is missing 'name' attribute")

        geom_dict = _parse_standard_link_geometry(link_el, global_materials)
        link_dict: Dict[str, Any] = {"id": lid, "geometry": geom_dict}

        l_ext = link_ext_by_id.get(lid)
        if l_ext is not None:
            if "visibility_group" in l_ext.attrib:
                link_dict["visibility_group"] = l_ext.attrib["visibility_group"]
            if "default_visibility" in l_ext.attrib:
                link_dict["default_visibility"] = l_ext.attrib["default_visibility"]
            if "xray_alpha" in l_ext.attrib:
                link_dict["xray_alpha"] = float(l_ext.attrib["xray_alpha"])
            if "feature_flag" in l_ext.attrib:
                link_dict["feature_flag"] = l_ext.attrib["feature_flag"]

            full_geom_el = l_ext.find("geometry_json")
            if full_geom_el is not None and full_geom_el.text:
                link_dict["geometry"] = json.loads(full_geom_el.text)
            else:
                gm_el = l_ext.find("geometry_meta_json")
                if gm_el is not None and gm_el.text:
                    gm = json.loads(gm_el.text)
                    if "color_hex" in gm:
                        link_dict["geometry"]["color_hex"] = gm["color_hex"]
                    if "sections" in gm and link_dict["geometry"].get("type") == "cylinder":
                        link_dict["geometry"]["sections"] = int(gm["sections"])
                    if "extra" in gm and isinstance(gm["extra"], dict):
                        for ek, ev in gm["extra"].items():
                            if ek in ("origin_xyz", "origin_rpy", "scale_xyz"):
                                continue
                            link_dict["geometry"].setdefault(ek, ev)

            le_el = l_ext.find("extra_json")
            if le_el is not None and le_el.text:
                for ek, ev in json.loads(le_el.text).items():
                    link_dict.setdefault(ek, ev)

        links_data.append(link_dict)

    # 2. Parse joints (standard URDF tags converted m->mm, rad->deg; overlay v1.1 custom fields)
    joints_data: List[Dict[str, Any]] = []
    for joint_el in root.findall("joint"):
        jid = joint_el.attrib.get("name", "").strip()
        if not jid:
            raise ValueError("URDF <joint> element is missing 'name' attribute")

        raw_type = joint_el.attrib.get("type", "fixed").strip().lower()
        parent_el = joint_el.find("parent")
        child_el = joint_el.find("child")
        if parent_el is None or child_el is None:
            raise ValueError(f"URDF joint '{jid}' is missing <parent> or <child>")
        parent_link = parent_el.attrib["link"]
        child_link = child_el.attrib["link"]

        origin_el = joint_el.find("origin")
        if origin_el is not None:
            xyz_m = _parse_floats(origin_el.attrib.get("xyz"), 3, (0.0, 0.0, 0.0))
            rpy_rad = _parse_floats(origin_el.attrib.get("rpy"), 3, (0.0, 0.0, 0.0))
        else:
            xyz_m = (0.0, 0.0, 0.0)
            rpy_rad = (0.0, 0.0, 0.0)

        origin_xyz = [xyz_m[0] * M_TO_MM, xyz_m[1] * M_TO_MM, xyz_m[2] * M_TO_MM]
        origin_rpy = [
            math.degrees(rpy_rad[0]),
            math.degrees(rpy_rad[1]),
            math.degrees(rpy_rad[2]),
        ]

        continuous = raw_type == "continuous"
        if raw_type == "continuous":
            jtype = "revolute"
        elif raw_type in ("fixed", "prismatic", "revolute"):
            jtype = raw_type
        else:
            jtype = "fixed"

        j_ext = joint_ext_by_id.get(jid)
        if j_ext is not None:
            ext_type = j_ext.attrib.get("type", "")
            if ext_type in ("dual_gantry_coupled", "linear_stretch"):
                jtype = ext_type
            if "continuous" in j_ext.attrib and jtype == "revolute":
                continuous = j_ext.attrib["continuous"].lower() == "true"

        axis_el = joint_el.find("axis")
        axis_vec: Optional[List[float]] = None
        if axis_el is not None:
            ax = _parse_floats(axis_el.attrib.get("xyz"), 3, (1.0, 0.0, 0.0))
            axis_vec = [ax[0], ax[1], ax[2]]
        elif jtype in ("prismatic", "revolute"):
            # Standard ROS URDF default joint axis when <axis> is omitted
            axis_vec = [1.0, 0.0, 0.0]

        limits_val: Optional[List[float]] = None
        limit_el = joint_el.find("limit")
        if limit_el is not None and "lower" in limit_el.attrib and "upper" in limit_el.attrib:
            lo_u = float(limit_el.attrib["lower"])
            hi_u = float(limit_el.attrib["upper"])
            if jtype in ("prismatic", "dual_gantry_coupled"):
                limits_val = [lo_u * M_TO_MM, hi_u * M_TO_MM]
            elif jtype == "revolute":
                limits_val = [math.degrees(lo_u), math.degrees(hi_u)]
            else:
                limits_val = [lo_u, hi_u]

        mimic_val: Optional[Dict[str, Any]] = None
        mimic_el = joint_el.find("mimic")
        if mimic_el is not None and "joint" in mimic_el.attrib:
            mult = float(mimic_el.attrib.get("multiplier", "1.0"))
            raw_off = float(mimic_el.attrib.get("offset", "0.0"))
            if jtype == "prismatic":
                off_converted = raw_off * M_TO_MM
            elif jtype == "revolute":
                off_converted = math.degrees(raw_off)
            else:
                off_converted = raw_off
            mimic_val = {
                "joint": mimic_el.attrib["joint"],
                "multiplier": mult,
                "offset": off_converted,
            }

        joint_dict: Dict[str, Any] = {
            "id": jid,
            "type": jtype,
            "parent": parent_link,
            "child": child_link,
            "origin_xyz": origin_xyz,
            "origin_rpy": origin_rpy,
            "continuous": continuous,
        }
        if axis_vec is not None and jtype != "dual_gantry_coupled":
            joint_dict["axis"] = axis_vec
        if limits_val is not None:
            joint_dict["limits"] = limits_val
        if mimic_val is not None:
            joint_dict["mimic"] = mimic_val

        if j_ext is not None:
            if "sign" in j_ext.attrib:
                joint_dict["sign"] = int(j_ext.attrib["sign"])
            if "home" in j_ext.attrib:
                joint_dict["home"] = float(j_ext.attrib["home"])
            dg_el = j_ext.find("dual_gantry_json")
            if dg_el is not None and dg_el.text:
                joint_dict["dual_gantry"] = json.loads(dg_el.text)
            dr_el = j_ext.find("drivetrain_ratio_json")
            if dr_el is not None and dr_el.text:
                joint_dict["drivetrain_ratio"] = json.loads(dr_el.text)
            ls_el = j_ext.find("linear_stretch_json")
            if ls_el is not None and ls_el.text:
                joint_dict["linear_stretch"] = json.loads(ls_el.text)
            je_el = j_ext.find("extra_json")
            if je_el is not None and je_el.text:
                for ek, ev in json.loads(je_el.text).items():
                    joint_dict.setdefault(ek, ev)

        joints_data.append(joint_dict)

    # 3. Top-level metadata, axis_mapping, mounts, virtual_sensors, collision_rules, runtime_options
    schema_version = (
        meta_el.attrib.get("schema_version", "1.1") if meta_el is not None else "1.1"
    )
    resolved_machine_id = (
        machine_id.strip()
        if machine_id is not None and machine_id.strip()
        else (
            meta_el.attrib.get("machine_id", _sanitize_machine_id(robot_name))
            if meta_el is not None
            else _sanitize_machine_id(robot_name)
        )
    )
    display_name = (
        meta_el.attrib.get("display_name", robot_name) if meta_el is not None else robot_name
    )
    machine_category = (
        meta_el.attrib.get("machine_category", "generic") if meta_el is not None else "generic"
    )
    world_up = meta_el.attrib.get("world_up", "+Z") if meta_el is not None else "+Z"

    axis_mapping: Dict[str, str] = {}
    if ms_el is not None and ms_el.find("axis_mapping") is not None:
        am_el = ms_el.find("axis_mapping")
        assert am_el is not None
        for ax_el in am_el.findall("axis"):
            axis_mapping[ax_el.attrib["name"]] = ax_el.attrib["joint"]
    else:
        # Plain ROS URDF: infer axis_mapping for all non-mimic movable joints
        for j in joints_data:
            if (
                j["type"] in ("prismatic", "revolute")
                and "mimic" not in j
                and "drivetrain_ratio" not in j
            ):
                axis_mapping[j["id"]] = j["id"]

    mounts: Dict[str, Any] = {}
    if ms_el is not None and ms_el.find("mounts") is not None:
        mounts_el = ms_el.find("mounts")
        assert mounts_el is not None
        for m_el in mounts_el.findall("mount"):
            m_name = m_el.attrib["name"]
            m_xyz = _parse_floats(m_el.attrib.get("origin_xyz"), 3, (0.0, 0.0, 0.0))
            m_rpy = _parse_floats(m_el.attrib.get("origin_rpy"), 3, (0.0, 0.0, 0.0))
            mounts[m_name] = {
                "parent_link": m_el.attrib["parent_link"],
                "origin_xyz": list(m_xyz),
                "origin_rpy": list(m_rpy),
            }

    virtual_sensors: List[Dict[str, Any]] = []
    if ms_el is not None:
        vs_el = ms_el.find("virtual_sensors_json")
        if vs_el is not None and vs_el.text:
            virtual_sensors = json.loads(vs_el.text)

    collision_rules: Dict[str, Any] = {
        "default": "CRITICAL",
        "ignore_adjacent": True,
        "advisory_threshold_mm": 5.0,
        "watchlist": [],
        "pairs": [],
    }
    if ms_el is not None:
        cr_el = ms_el.find("collision_rules_json")
        if cr_el is not None and cr_el.text:
            collision_rules = json.loads(cr_el.text)

    runtime_options: Dict[str, Any] = {}
    if ms_el is not None:
        ro_el = ms_el.find("runtime_options_json")
        if ro_el is not None and ro_el.text:
            runtime_options = json.loads(ro_el.text)

    manifest_dict: Dict[str, Any] = {
        "schema_version": schema_version,
        "machine_id": resolved_machine_id,
        "display_name": display_name,
        "machine_category": machine_category,
        "world_up": world_up,
        "units": {"length": "mm", "angle": "deg"},
        "links": links_data,
        "joints": joints_data,
        "axis_mapping": axis_mapping,
        "mounts": mounts,
        "virtual_sensors": virtual_sensors,
        "collision_rules": collision_rules,
        "runtime_options": runtime_options,
    }

    if ms_el is not None:
        extra_el = ms_el.find("manifest_extra_json")
        if extra_el is not None and extra_el.text:
            for ek, ev in json.loads(extra_el.text).items():
                manifest_dict.setdefault(ek, ev)

    return MachineManifest.model_validate(manifest_dict)


def export_urdf_file(manifest: MachineManifest, path: Union[str, Path]) -> Path:
    """Export a MachineManifest to a UTF-8 `.urdf` XML file."""
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(manifest_to_urdf(manifest), encoding="utf-8")
    return target


def load_urdf_file(
    path: Union[str, Path],
    *,
    machine_id: Optional[str] = None,
) -> MachineManifest:
    """Load and parse a `.urdf` file into a validated MachineManifest v1.1."""
    raw = Path(path).read_text(encoding="utf-8")
    return urdf_to_manifest(raw, machine_id=machine_id)
