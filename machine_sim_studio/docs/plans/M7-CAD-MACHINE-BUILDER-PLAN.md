# Milestone M7 Implementation Plan — CAM-Grade CAD Machine Builder (`STL/STEP/GLB`) & Portable `.msim` Archive

> **For agentic workers:** Execute strictly under TDD (`Red -> Green -> Refactor`) within your assigned disjoint file ownership boundary. Zero placeholders, zero modifications to `backend/src/machine_sim/core/` or `docs/contracts/`.

- **Goal:** Enable users to build complete custom industrial machines from scratch (or cloned templates) on the web UI by uploading `.stl`, `.step`/`.stp`, `.glb`/`.gltf`, `.obj`, `.ply` CAD models with unit safety, `Keep CAD World Pose` (`Pivot-Only`) zero-jump joint alignment, full Link/Joint/Mount/Sensor tree editing, 3D joint axis arrows, 3D surface picking, 2-point 3D distance ruler, and single-file `.msim` portable archive export/import.
- **Architecture:** Additive `backend/src/machine_sim/builder/` service package (`cad_importer.py`, `assembly_ops.py`, `package_archive.py`) wired into `server/app.py` via pure binary/JSON FastAPI endpoints (zero `python-multipart` dependency!), paired with `frontend/src/utils/cadBuilderHelpers.ts`, `frontend/src/components/BuilderViewportAids3D.tsx`, and upgraded `MachineBuilderPanel.tsx` / `MachineViewport3D.tsx`.
- **Tech Stack:** Python 3.12, `cascadio==0.1.1` (OpenCascade STEP/IGES -> GLB), `trimesh`, `manifold3d`, `FastAPI`, React 18, TypeScript 5, Three.js / `@react-three/fiber` / `@react-three/drei`.

---

## 1. Non-Negotiable Boundaries & Safety Invariants

1. **ZERO modifications to `backend/src/machine_sim/core/*`** (all 7 files in `core/` must keep exact byte lengths and timestamps).
2. **ZERO modifications to `docs/contracts/*`** (`v1.1.0-frozen`).
3. **ZERO modifications outside `machine_sim_studio/`** (`2,483` files untouched).
4. **Do NOT use `UploadFile` / `Form(...)` in FastAPI** (`python-multipart` is not installed); use raw `await request.body()` (`application/octet-stream`) with query parameters (plus optional JSON base64 fallback) for file uploads!
5. **Security Guards:** Strict `_SAFE_ID_RE` validation on `machine_id`/`link_id`/filenames, Zip-Slip path-traversal rejection (`..`, absolute paths, drive letters) and `<= 200 MB` uncompressed bomb cap on `.msim` archive import.

---

## 2. Locked Backend <-> Frontend REST & DTO Contracts (M7)

### 2.1. Create or Clone Machine — `POST /api/machines/create`
- **Request JSON:**
  ```json
  {
    "machine_id": "my_custom_grinder",
    "display_name": "My Custom 4-Axis Grinder",
    "machine_category": "grinder",
    "world_up": "+Z",
    "clone_from_id": null,
    "persist": true
  }
  ```
  *(When `clone_from_id` is null: creates a clean starter machine directory `machines/<machine_id>/` with a single `base_link` (`SHELL_FRAME` box `600x600x80 mm`) and empty `joints: []`, `mounts: {}`.)*
- **Response JSON (`ManifestMutationResponseDTO`):**
  `{ "machine_id": "...", "persisted": true, "manifest": MachineManifestDTO }`

### 2.2. Upload & Attach CAD Mesh (`STL / STEP / STP / GLB / GLTF / OBJ / PLY`) — `POST /api/machines/{machine_id}/cad-assets`
- **Transport:** `Content-Type: application/octet-stream` (raw file bytes via `await request.body()`) with query params:
  - `filename` (required, e.g. `spindle_head.step` or `table.stl`)
  - `link_id` (optional; auto-sanitized from filename stem if omitted, deduplicated if already present unless `replace_existing=true`)
  - `parent_link_id` (optional; defaults to `manifest.root_link_id` when `attach_to_tree=true`)
  - `joint_type` (`"fixed" | "prismatic" | "revolute"`, default `"fixed"`)
  - `axis_name` (optional, e.g. `"X"`, `"C"`)
  - `source_unit` (`"auto" | "mm" | "cm" | "m" | "inch"`, default `"auto"`)
  - `color_hex` (default `"#94a3b8"`)
  - `visibility_group` (default `"ACTUATOR"`)
  - `default_visibility` (default `"SOLID"`)
  - `attach_to_tree` (`bool`, default `true`)
  - `persist` (`bool`, default `true`)
- **STEP / CAD Unit Normalization Rules (`cad_importer.py`):**
  - Save raw bytes untouched to `machines/<machine_id>/cad_raw/<safe_filename>`.
  - For `.step` / `.stp` / `.iges` / `.igs`:
    - Call `cascadio.to_glb_bytes(raw_bytes, file_type=..., tol_linear=0.05, tol_angular=0.5, merge_primitives=True)` and load with `trimesh.load(io.BytesIO(glb_bytes), file_type="glb", force="mesh")`.
    - Inspect empirical output scale: OpenCascade/glTF 2.0 exports coordinates in **meters**, whereas `MachineSim Studio` uses canonical **millimeters (`mm`)**! Verify empirically with a synthetic STEP solid in unit tests: apply `× 1000.0` when `cascadio` outputs meters (and respect explicit `source_unit` overrides `"mm" | "cm" | "m" | "inch"` consistently so a `100 × 50 × 20 mm` STEP model yields `bbox_extents_mm == [100.0, 50.0, 20.0]` within `0.1 mm`!).
  - For `.stl` / `.obj` / `.ply`: `auto` defaults to `"mm"` (`1.0`), `"cm"` -> `10.0`, `"m"` -> `1000.0`, `"inch"` -> `25.4`.
  - For `.glb` / `.gltf`: `auto` defaults to `"mm"` (`1.0`, matching `export_solid_to_glb`), while `"m"` applies `1000.0`.
  - If `len(tm.faces) > 80_000`, simplify cleanly or weld duplicate vertices; export canonical binary `.stl` to `machines/<machine_id>/meshes/<link_id>.stl`.
  - Store `mesh_revision` integer counter inside `LinkSpec.geometry` (`MeshGeometrySpec` has `extra="allow"`, e.g. `"mesh_revision": 1`) and `cad_bounds` metadata on `LinkSpec` (`extra="allow"`) so the frontend always knows exact local bounds AND busts `useGLTF` cache cleanly (`?rev=${mesh_revision}`)!
- **Response JSON (`CadAssetImportResponseDTO`):**
  ```json
  {
    "machine_id": "my_custom_grinder",
    "persisted": true,
    "link_id": "spindle_head",
    "joint_id": "J_spindle_head",
    "filename": "spindle_head.step",
    "detected_unit": "mm",
    "applied_scale_to_mm": 1000.0,
    "bounds": {
      "bbox_min_mm": [-50.0, -40.0, 0.0],
      "bbox_max_mm": [50.0, 40.0, 120.0],
      "bbox_extents_mm": [100.0, 80.0, 120.0],
      "centroid_mm": [0.0, 0.0, 60.0],
      "bottom_center_mm": [0.0, 0.0, 0.0],
      "top_center_mm": [0.0, 0.0, 120.0],
      "vertex_count": 420,
      "face_count": 836,
      "is_watertight": true
    },
    "manifest": { "...": "..." }
  }
  ```

### 2.3. Atomic Assembly Mutation — `POST /api/machines/{machine_id}/assembly/op`
- **Request JSON:** `{ "op": string, "persist": bool, ...params }`
  Supported `op` values:
  1. `"add_primitive_link"`: `{ "link_id": str, "geometry": dict, "visibility_group"?: str, "default_visibility"?: str, "parent_link_id": str, "joint": dict, "axis_name"?: str }`
  2. `"remove_link"`: `{ "link_id": str, "reparent_children_to_parent": bool = true }` (cannot remove root link; cleans up associated joint, `axis_mapping`, `mounts`, `virtual_sensors`, and `collision_rules.pairs`/`watchlist` referencing `link_id`!)
  3. `"reparent_link"`: `{ "link_id": str, "new_parent_link_id": str, "keep_world_pose": bool = true }` (rejects cycles; when `keep_world_pose=true`, updates the connecting joint's `origin_xyz`/`origin_rpy` so `^W T_child` at `home` is unchanged!)
  4. `"update_joint"`:
     ```json
     {
       "op": "update_joint",
       "joint_id": "J_C",
       "patch": {
         "type": "revolute",
         "origin_xyz": [250.0, 120.0, 340.0],
         "origin_rpy": [0.0, 0.0, 0.0],
         "axis": [0.0, 0.0, 1.0],
         "sign": 1,
         "limits": [-360.0, 360.0],
         "continuous": true,
         "home": 0.0,
         "mimic": null,
         "pneumatic_2pos": false
       },
       "axis_name": "C",
       "keep_world_pose": true,
       "persist": true
     }
     ```
     - **CRITICAL `keep_world_pose: true` (`Pivot-Only` Re-Centering) Behavior:**
       Let $^W\mathbf{T}_{J,\text{old}}$ and $^W\mathbf{T}_{J,\text{new}}$ be the joint's world home poses before and after applying `origin_xyz`/`origin_rpy`. Compute $\Delta \mathbf{T} = ({}^W\mathbf{T}_{J,\text{new}})^{-1} \, {}^W\mathbf{T}_{J,\text{old}}$.
       - If the child link $L$ uses `type == "mesh"`, transform its mesh vertices in `meshes/<L.id>.stl` by $\Delta \mathbf{T}$, increment `L.geometry.mesh_revision`, recompute `L.cad_bounds`, and evict `L.id` from `bundle.glb_cache`!
       - Update every direct child joint $J_c$ (`J_c.parent == L.id`) so $^{L,\text{new}}\mathbf{T}_{J_c} = \Delta \mathbf{T} \, {}^{L,\text{old}}\mathbf{T}_{J_c}$, and update any `mounts` attached to $L$ by $\Delta \mathbf{T}$!
       - Result: **Every mesh vertex in World Space at `home` shifts by `< 1e-4 mm`**, while joint `J_C` now pivots around `[250, 120, 340]`!
  5. `"update_link"`: `{ "link_id": str, "patch": { "color_hex"?: str, "visibility_group"?: str, "default_visibility"?: str, "xray_alpha"?: float } }` (evicts `glb_cache[link_id]` if `color_hex` changed).
  6. `"set_mount"`: `{ "mount_name": str, "parent_link": str, "origin_xyz": [x,y,z], "origin_rpy": [r,p,y] }` (or `"remove_mount": { "mount_name": str }`).
  7. `"upsert_sensor"` / `"remove_sensor"`: manage `virtual_sensors` (`contact_probe`, `capacitive_height`, `aopd_laser_curtain`, `limit_switch`).
- **Response JSON:** `ManifestMutationResponseDTO` (`{ "machine_id", "persisted", "manifest" }`).

### 2.4. Portable `.msim` Package Export & Import
- **`GET /api/machines/{machine_id}/export-package`** -> binary `.msim` ZIP (`msim_package.json` with SHA-256 map + `machine.json` with relative `meshes/...` URIs + `meshes/*` + `sample_cycle.json` / `sample_program.json`).
- **`POST /api/machines/import-package?machine_id_override=...&persist=true`** -> raw binary `.msim` body (`await request.body()`), validates Zip-Slip + size + SHA-256 + `MachineManifest`, extracts into `machines/<target_id>/` (or temp dir when `persist=false`), registers in `MachineAssetStore`, returns `ManifestMutationResponseDTO`.

---

## 3. Parallel Worker Split & Disjoint File Ownership

### Worker A — `M7 Backend CAD Importer, Assembly Ops & .msim Archive Implementer`
**WRITE ownership:**
- `machine_sim_studio/backend/pyproject.toml` (add `"cascadio>=0.1.1"` to `dependencies`)
- `machine_sim_studio/backend/src/machine_sim/builder/__init__.py`
- `machine_sim_studio/backend/src/machine_sim/builder/cad_importer.py`
- `machine_sim_studio/backend/src/machine_sim/builder/assembly_ops.py`
- `machine_sim_studio/backend/src/machine_sim/builder/package_archive.py`
- `machine_sim_studio/backend/src/machine_sim/server/app.py` (wire M7 endpoints & persistable custom machine bundles while keeping `DEFAULT_MACHINE_ID = "mr_ae20_4axis_grinder"` sorted FIRST in `GET /api/machines`)
- `machine_sim_studio/backend/tests/test_m7_cad_builder.py`
- `machine_sim_studio/backend/tests/test_server_api.py` (append M7 REST integration tests)

**READ-ONLY (FORBIDDEN TO EDIT):** `backend/src/machine_sim/core/*`, `docs/contracts/*`, `frontend/*`, anything outside `machine_sim_studio/`.

### Worker B — `M7 Frontend 3D CAD Machine Builder UX Implementer`
**WRITE ownership:**
- `machine_sim_studio/frontend/src/types/sim.ts` (additive M7 DTOs: `CadBoundsDTO`, `CadAssetImportResponseDTO`, `AssemblyOpRequestDTO`, `BuilderPickMode`, `MeasurePoint3D`)
- `machine_sim_studio/frontend/src/utils/cadBuilderHelpers.ts` (pure math helpers: 3D axis arrow quaternion/endpoints, world surface point -> local joint origin / mount origin conversion, BBox/Bottom/Top snap calculators, 2-point 3D distance `ΔL` & `(ΔX, ΔY, ΔZ)` calculator, filename -> safe `link_id` sanitizer)
- `machine_sim_studio/frontend/src/components/BuilderViewportAids3D.tsx` (3D Joint Axis Arrow + Revolute Arc Ring, `Tool` & `Workpiece` Mount Coordinate Triads, 2-Point 3D Distance Ruler Line + Markers)
- `machine_sim_studio/frontend/src/components/MachineViewport3D.tsx` (append `?rev=${meshRevision}` on mesh `.glb` URL for cache-busting after Pivot-Only re-centering, forward 3D pointer click raycast hit `{ pointWorld, normalWorld, bodyId }` when Builder pick/measure mode is active, mount `<BuilderViewportAids3D />`)
- `machine_sim_studio/frontend/src/components/MachineBuilderPanel.tsx` (upgrade into full CAM Machine Builder: New/Clone Machine wizard, multi-file `.stl/.step/.stp/.glb/.obj` drag-drop uploader with `source_unit` & live BBox `ΔX×ΔY×ΔZ mm`, Add Primitive / Remove / Reparent Link, Joint type/axis/limits/home/mimic/`Pneumatic 2-Pos`/`axis_mapping` editor, `Move Part` vs `Pivot-Only (Keep CAD Pose)` toggle, `Snap BBox Center` / `Bottom` / `Top` / `Pick Surface on 3D` buttons, `Tool` & `Workpiece` mount editor, 2-Point 3D Measure tool readout, and `.msim` Export/Import buttons)
- `machine_sim_studio/frontend/src/App.tsx` (connect Builder pick/measure state & refresh machine list on create/import-package)
- `machine_sim_studio/frontend/tests/m7CadBuilderUx.test.ts`

**READ-ONLY (FORBIDDEN TO EDIT):** `backend/*`, `machines/*`, `docs/contracts/*`, anything outside `machine_sim_studio/`.

---

## 4. Hard Exit Gate Criteria (`verify_gate.ps1 -Milestone M7`)

1. All 6 required M7 files exist and are non-empty; `verify_gate.ps1 -Milestone M7` exits `0`.
2. **Zero Core Edits:** All 7 files in `backend/src/machine_sim/core/` and 7 files in `docs/contracts/` remain 100% untouched.
3. **Backend Pytest (`-W error`):**
   - Multi-format CAD import verified on real `.stl`, `.obj`, `.glb`, AND real ISO-10303-21 `.step` (via `cascadio`), confirming exact `mm` bounding-box dimensions (`100 × 50 × 20 mm` STEP solid -> `[100, 50, 20] mm` within `0.1 mm`!).
   - **Zero-Jump `Pivot-Only` Proof:** Assemble multi-part STL machine in CAD World Coordinates, shift a revolute joint's pivot to `(250, 120, 340)` with `keep_world_pose=True`, assert max world-space vertex drift at `home` is `< 1e-4 mm` AND rotating the joint orbits cleanly around `(250, 120, 340)`!
   - Link add/remove/reparent + cycle rejection + `Tool`/`Workpiece` mount & sensor authoring verified.
   - `.msim` portable archive round-trip (`export -> import under new id -> FK & collision solve`) + Zip-Slip path-traversal attack rejection verified.
4. **Frontend Build & Unit Tests:** `npm.cmd test` and `npm.cmd run build` pass with 0 errors and 0 regressions across M2–M7.
