# Phase 2 Research & Milestone M7 Architecture Specification
## Learning from `MachineSimulation.DX` / `MachineEditor` -> CAM-Grade CAD Machine Builder

- **Date:** 2026-11-25
- **Status:** `APPROVED_BY_USER`
- **Scope:** Phase 2 (`M7 → M8 → M9`) evolution of `MachineSim Studio`, retaining 100% of `M0–M6` (`307/307` gates) and keeping `backend/src/machine_sim/core/` (`v1.1`) unmodified.

---

## 1. Verified Reference Findings (`federicocoppa75` Ecosystem)

Direct code-level inspection of:
- `federicocoppa75/MachineSimulation.DX` (C# .NET Framework + `HelixToolkit.Wpf.SharpDX`)
- `federicocoppa75/MachineEditor` (CAD Machine Structure Editor + `IsoParser` + `.mcfgx` archive)
- `federicocoppa75/MachineSimulation.NET` (Modernized `.NET Core` + REST + JSON + `MaterialRemove.Geometry`)

### Five Core Patterns Adopted for Phase 2
1. **Typed Semantic Assembly Tree (`MachineElement` + `LinkToParent`):**
   - Hierarchical parent-child tree linking external CAD meshes (`.stl`, `.stp`) via typed joints (`LinearLink`, `PneumaticLink` 2-position, `RotaryLink`, `Gantry`) alongside semantic functional nodes (`ToolHolderElement`, `PanelHolderElement`, `ColliderElement`, `ProbeViewModel` / `PointsDistance`).
2. **Portable Single-File Machine Archive (`.mcfgx` / `.jenv` -> `.msim`):**
   - Eliminates broken absolute file paths by bundling the normalized machine manifest, relative mesh assets, default cycles, and SHA-256 integrity manifest into one portable archive.
3. **Decoupled Tooling Architecture (`Machine` != `ToolSet` != `Tooling`) — Scheduled for `M8`:**
   - Separates cutter/wheel definitions (`*.jTools`) and holder assignments (`*.jTooling`) from machine kinematics.
4. **Neutral Intermediate Step Pipeline (`ISO/G-code` -> `MachineSteps`) — Scheduled for `M8`:**
   - Attribute-driven dialect converters compile raw G-code (`G0/G1/G2/G3/M3/M5/M6/T/S/F`) into neutral `MachineStep` actions (`LinearPosition`, `ArcInterpolated`, `LoadTool`, `TwoPositionLink`, `GantryOn/Off`).
5. **Interactive PLC/CNC Variable Mapper (`ConfigEditor`) — Scheduled for `M9`:**
   - Declarative UI mapping between live PLC registers/tags and model joint/sensor IDs without code changes.

### Why Retain `MachineSim Studio` Instead of Rebuilding on `MachineSimulation.DX`
- `SharpDX` was archived in 2019 and locks rendering to legacy Windows WPF, whereas WebGL2 (Three.js via ANGLE Direct3D 11) + `manifold3d` (C++20 SIMD) delivers `60 FPS` rendering, `< 0.30 ms` FK, `< 1.15 ms` watertight 3D collision, `< 0.1 µm` probe bisection, cross-platform support, and native `?embed=true` embedding inside `.NET 10 Avalonia`.

---

## 2. Phase 2 Milestone Decomposition (`M7 → M8 → M9`)

- **M7 (Active):** Full STL/STEP/OBJ/GLB CAD Machine Builder, Dual-Mode Assembly (`Keep CAD World Pose` Pivot-Only + `Part Local Gizmo`), 3D Visual Aids (Joint Axis Arrows, Surface/BBox Pivot Snap, 2-Point 3D Distance Ruler, Semantic Mount Markers), and Portable `.msim` Archive Import/Export.
- **M8 (Next):** Multi-Dialect G-Code / ISO -> `MachineSteps` Compiler & Synchronized Step Debugger + Decoupled `ToolSet` / `Tooling` Library (verified directly against `Grinding_control/output/*.nc`).
- **M9 (Final Phase 2):** Interactive PLC/CNC `ConfigEditor` (`SMC606-IEC` Modbus/TCP register-to-joint/IO mapper) + 1-Click Single-Port Production Launcher (`start_studio.ps1`).

---

## 3. Milestone M7 Detailed Technical Design

### 3.1. Non-Destructive Multi-Format CAD Importer (`backend/src/machine_sim/builder/cad_importer.py`)
- **Supported Upload Formats:** `.stl`, `.step` / `.stp` (via `cascadio==0.1.1` + `trimesh`), `.glb` / `.gltf`, `.obj`, `.ply`.
- **Unit Normalization & CAD Scale Safety:**
  - `source_unit` enum: `"auto"` (default), `"mm"`, `"cm"`, `"m"`, `"inch"`.
  - For `.step`/`.stp`: inspects ISO-10303-21 `SI_UNIT` / `CONVERSION_BASED_UNIT` header AND compensates `cascadio`'s glTF meter output (`× 1000.0` to canonical `mm`), guaranteeing a `100 × 50 × 20 mm` STEP solid lands as `100.0 × 50.0 × 20.0 mm` in `MachineSim Studio`.
  - For `.stl`/`.obj`/`.ply`: applies explicit unit multiplier (`mm=1.0`, `cm=10.0`, `m=1000.0`, `inch=25.4`).
  - Returns exact post-import `bbox_min_mm`, `bbox_max_mm`, `bbox_extents_mm`, `centroid_mm`, `vertex_count`, `face_count`, and `is_watertight`.
- **Two-Tier Asset Storage per Machine (`machines/<machine_id>/`):**
  - `cad_raw/<safe_filename>`: immutable original uploaded CAD file (never overwritten destructively).
  - `meshes/<link_id>.stl`: canonical `mm`-scaled triangle mesh (with optional face-count decimation / cleanup when `face_count > max_faces`, default `80,000`) referenced via `LinkSpec(geometry=MeshGeometrySpec(type="mesh", uri="meshes/<link_id>.stl", scale=1.0, color_hex=...))` so unmodified M1 `core/geometry_builder.py` builds watertight `LinkSolid` + `.glb` automatically!

### 3.2. Assembly Operations & Zero-Jump Pivot Compensation (`backend/src/machine_sim/builder/assembly_ops.py`)
- **Create / Clone / Mutate Machine Structure:**
  - Create blank machine (`+Z` or `+Y`, `machine_category`, root `base_link`) or clone an existing machine package.
  - Add Link (from uploaded CAD mesh or parametric primitive `box`/`cylinder`) + attach to parent via Joint (`fixed`, `prismatic`, `revolute`, `dual_gantry_coupled`, `linear_stretch`, plus `"pneumatic_2pos"` helper preset that configures a `prismatic`/`revolute` joint with discrete `[stroke_retracted, stroke_extended]` limits and metadata).
  - Remove leaf/subtree Link safely (reparenting children or rejecting root removal cleanly; never deleting external files without explicit user action) & Reparent Link with cycle detection.
  - Edit Joint axis, limits, home, mimic, `axis_mapping`, link color, `visibility_group`, `default_visibility`, semantic `mounts` (`tool`, `workpiece`), `virtual_sensors`, and `collision_rules`.
- **Zero-Jump `Pivot-Only` Re-Centering Equation (Keep CAD World Assembly Pose):**
  When parts are exported in **CAD Assembly World Coordinates**, each part mesh initially sits at identity joint origin (`origin_xyz = [0,0,0], origin_rpy = [0,0,0]`) and visually aligns 100%. When the user moves joint $J$'s frame from $^P\mathbf{T}_{J,\text{old}}$ to $^P\mathbf{T}_{J,\text{new}}$ (e.g., snapping to a spindle axis or bearing center $\mathbf{P}_{\text{world}}$) with `keep_world_pose = True`:
  $$\Delta \mathbf{T} = \left({}^W\mathbf{T}_{J,\text{new}}\right)^{-1} \, {}^W\mathbf{T}_{J,\text{old}}$$
  1. Transform child link $L$'s working mesh vertices in `meshes/<link_id>.stl` by $\Delta \mathbf{T}$: $\mathbf{v}' = \Delta \mathbf{R}\,\mathbf{v} + \Delta \mathbf{p}$.
  2. For every direct child joint $J_c$ whose `parent == L.id`, update its local origin to $^{L,\text{new}}\mathbf{T}_{J_c} = \Delta \mathbf{T} \, {}^{L,\text{old}}\mathbf{T}_{J_c}$.
  3. **Mathematical Invariant:** Every vertex of every link in the entire machine retains its **exact world position (`< 1e-5 mm` drift)** at `home` pose, while joint $J$ now rotates/translates cleanly around the exact chosen pivot!

### 3.3. Portable `.msim` Archive (`backend/src/machine_sim/builder/package_archive.py`)
- Standard ZIP container with `.msim` extension containing:
  - `msim_package.json` (`format_version: "1.0"`, `machine_id`, `created_utc`, `sha256_manifest` map of every archived entry)
  - `machine.json` (validated v1.1 manifest with normalized relative `meshes/...` URIs — zero absolute paths!)
  - `meshes/*` (all referenced mesh files)
  - Optional `sample_cycle.json` / `sample_program.json`
- **Hard Security Guards on Import:** Rejects `..` / absolute paths / symlinks (Zip-Slip protection), enforces uncompressed size cap (`<= 200 MB`), verifies SHA-256 digests when `msim_package.json` is present, and validates `machine.json` via `MachineManifest` before registering.

### 3.4. Interactive 3D Builder UX (`frontend/src/components/`)
- **New / Clone Machine Modal & Multi-File Drag-and-Drop CAD Uploader** (`STL / STEP / STP / GLB / OBJ`) with live `source_unit` selector (`auto / mm / cm / m / inch`) and immediate `ΔX × ΔY × ΔZ (mm)` bounding-box readout.
- **Full Assembly Tree & Inspector (`MachineBuilderPanel.tsx`):**
  - Add/Remove/Reparent Links, edit Joint type/axis/limits/home/mimic/`axis_mapping`, edit `mounts` (`tool`, `workpiece`) & `virtual_sensors`.
  - Toggle **`Move Part` vs `Pivot-Only (Keep CAD Pose)`** mode!
  - One-click **Pivot Snap buttons**: `BBox Center`, `Bottom Center`, `Top Center`, and **`Pick Surface Point on 3D`**!
- **3D Viewport Authoring Aids (`BuilderViewportAids3D.tsx`):**
  - **3D Joint Axis Arrow** (vivid directional arrow + rotation ring for `revolute` joints at selected joint origin).
  - **Semantic Mount Frames** (`Tool TCP` triad + `Workpiece Datum` triad).
  - **Interactive 3D Surface Picker & 2-Point Distance Ruler (`Point-to-Point Measure`):** Click any 2 points on 3D machine links to render dimension line + `ΔL` and `(ΔX, ΔY, ΔZ) mm` readout.
  - **1-Click `.msim` Export & Import** buttons right in Builder toolbar.
