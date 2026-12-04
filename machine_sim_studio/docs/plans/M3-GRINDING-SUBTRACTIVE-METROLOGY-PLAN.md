# Milestone M3 Implementation Plan — Grinding Subtractive Plugin (`manifold3d`) & 2D Edge Metrology

- **Author / Role:** Coordinator / Planner / Gatekeeper (`Carbon High`)
- **Assignee / Role:** Implementer Workers (`Neon XHigh`, 2 parallel workers with disjoint ownership)
- **Target Scope:** `Grinding_control/machine_sim_studio/{backend,frontend}/`
- **Frozen Contract Baseline:** `machine_sim_studio/docs/contracts/` (`v1.1.0-frozen`)
- **Methodology:** Strict TDD (`Red -> Green -> Refactor`)
- **Exit Gate Command:**
  ```powershell
  powershell -NoProfile -ExecutionPolicy Bypass -File ".\machine_sim_studio\scripts\verify_gate.ps1" -Milestone M3
  ```

---

## 1. Strict Scope & Safety Boundaries

1. **Allowed Write Scope:**
   - **Worker A (Backend):** `backend/src/machine_sim/plugins/`, `backend/src/machine_sim/drivers/trajectory_player.py`, `backend/src/machine_sim/server/app.py`, `backend/tests/test_grinding_subtractive.py`, `backend/tests/test_server_api.py`.
   - **Worker B (Frontend):** `frontend/src/` and `frontend/tests/` ONLY.
2. **Forbidden Scope:**
   - Do **NOT** modify `backend/src/machine_sim/core/` (M1 core stays frozen & headless).
   - Do **NOT** modify `docs/contracts/`, `scripts/verify_gate.ps1`, `docs/00..03`, `machines/`, or any file outside `machine_sim_studio/`.
   - Do **NOT** implement M4–M6 artifacts (`urdf_io.py`, `manual_jog.py`, `headless_batch.py`, `smc606_bridge.py`, `pressbrake_*`, `laser_tube`, `welder_3p2r`, `painter_3p2r`).
3. **Host Environment Notes (Windows PowerShell 5.1):**
   - Never use `&&`; use `; if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE };`.
   - Refresh PATH from Registry before calling `uv`/`node`/`npm.cmd`.

---

## 2. Locked M3 Interface & Wire Contracts (Shared Between Worker A & Worker B)

### A. Incremental Binary Workpiece Mesh Stream (`10–20 Hz` on `WS /ws/sim`, `wire-protocol.v1.1.md` §3)
Sent as WebSocket **binary frame** (`ws.send_bytes` / `ArrayBuffer`) whenever `GrindingSubtractivePlugin` modifies `WORKPIECE_STOCK` (throttled to `10–20 Hz`, `min_interval_s = 0.05`..`0.10`, flushed immediately on pause/reset/cycle-end) without blocking the `60 Hz` JSON `SimStateFrame` stream:

- **12-Byte 4-Byte-Aligned Little-Endian Header** (`<B3xII`):
  - Byte `0`: `uint8` = `0x01` (frame type `WORKPIECE_MESH_DELTA`)
  - Bytes `1..3`: `0x00, 0x00, 0x00` (alignment padding so typed arrays start at offset `12`, divisible by `4`)
  - Bytes `4..7`: `uint32` (LE) = `vertexCount` (`V >= 0`)
  - Bytes `8..11`: `uint32` (LE) = `indexCount` (`I >= 0`, multiple of `3`)
- **Vertex Payload** (`V * 24` bytes starting at byte offset `12`):
  - `Float32Array` (LE), length `V * 6`, interleaved `[px, py, pz, nx, ny, nz]` in **Workpiece Local Frame (`mm`)** with unit face/vertex normals so sharp ground relief facets render crisply.
- **Index Payload** (`I * 4` bytes starting at byte offset `12 + V * 24`):
  - `Uint32Array` (LE), length `I`, triangle vertex indices `< V`.
- **Total Exact Frame Byte Length:** `12 + V * 24 + I * 4`.

### B. WebSocket `/ws/sim` M3 Commands & Responses (Additive to v1.1)
1. **Optional additive telemetry fields on `SimStateFrame`** (`additionalProperties: true` in frozen schema):
   - `stock_removed_volume_mm3?: number`
   - `stock_mesh_version?: number`
2. **Client -> Server `inspect_metrology`:**
   ```json
   {
     "cmd": "inspect_metrology",
     "query": {
       "radius_mm": 4.5,
       "flute_angle_deg": 0.0,
       "min_land_width_mm": 0.3,
       "plane_origin": null,
       "plane_normal": null
     }
   }
   ```
   **Server -> Client `metrology_report`:**
   ```json
   {
     "type": "metrology_report",
     "machine_id": "mr_ae20_4axis_grinder",
     "report": {
       "primary_clearance_deg": 6.0,
       "secondary_clearance_deg": 18.0,
       "land_width_mm": 1.2,
       "undercut_detected": false,
       "undercut_reasons": [],
       "removed_volume_mm3": 42.5,
       "remaining_volume_mm3": 8440.1,
       "slice_plane": {
         "origin": [4.5, 0.0, 35.0],
         "normal": [1.0, 0.0, 0.0],
         "u_axis": [0.0, 1.0, 0.0],
         "v_axis": [0.0, 0.0, 1.0]
       },
       "profile_2d": [[0.0, 35.0], [1.2, 34.87], [3.6, 34.09]],
       "facets": [
         {
           "kind": "primary",
           "angle_deg": 6.0,
           "width_mm": 1.2,
           "p_start": [0.0, 35.0],
           "p_end": [1.2, 34.87]
         },
         {
           "kind": "secondary",
           "angle_deg": 18.0,
           "width_mm": 2.4,
           "p_start": [1.2, 34.87],
           "p_end": [3.6, 34.09]
         }
       ]
     }
   }
   ```
3. **Client -> Server `reset_stock`:**
   `{ "cmd": "reset_stock" }` -> re-initializes the unground workpiece blank, emits updated `SimStateFrame` AND binary `0x01` fresh stock mesh frame.
4. **REST Endpoint:**
   `POST /api/machines/{machine_id}/metrology/slice` accepting the same `query` object (optional `run_default_cycle: bool = False`) and returning `{ "machine_id": ..., "report": { ... } }`.

---

## 3. Task Breakdown

### Task M3.1 — `backend/src/machine_sim/plugins/base_plugin.py` (Worker A)
- Define `MeshData(vertices: np.ndarray, normals: np.ndarray, indices: np.ndarray, version: int)` with flat-shaded normal extraction helper `manifold_to_mesh_data(manifold: m3d.Manifold, version: int) -> MeshData` (unshared per-triangle vertices with exact face normals so ground facets stay crisp).
- Implement `encode_workpiece_mesh_binary(mesh: MeshData) -> bytes` and `decode_workpiece_mesh_binary(payload: bytes) -> MeshData` matching the exact locked 12-byte `<B3xII` binary layout.
- Define `ProcessStepOutput(modified, removed_volume_mm3, remaining_volume_mm3, mesh_version, mesh_data, metrics)` and `IProcessPlugin(Protocol)` (`initialize_workpiece`, `step_process`, `inspect_result`).

### Task M3.2 — `backend/src/machine_sim/plugins/grinding_subtractive.py` (Worker A, Strict TDD)
- Implement `GrindingSubtractivePlugin(IProcessPlugin)`:
  1. **Initialization (`initialize_workpiece(stock_params)`):**
     - Supports cylindrical blank (`diameter_mm`, `length_mm`, `stickout_mm`, `sections`) OR pre-built `manifold` / `.stl` path (`stl_path`), plus `wheel_manifold` (or `wheel_spec`).
     - Operates strictly in **Workpiece Local Frame** (`ADR-006`).
  2. **Swept Boolean Subtraction (`step_process(t_work_tool_prev, t_work_tool_curr, process_io)`):**
     - No-op (`modified=False`) when `not process_io.get("spindle_on", False)` or `process_io.get("is_rapid", False)`.
     - Fast local-frame AABB broadphase reject when swept wheel AABB does not intersect stock AABB.
     - Adaptive sub-step interpolation between `t_work_tool_prev` and `t_work_tool_curr` (linear translation + `scipy.spatial.transform.Rotation` SLERP; `max_trans_step_mm <= 0.5`, `max_rot_step_deg <= 2.0`).
     - Construct swept wheel manifold (`batch_boolean(..., m3d.OpType.Add)` across sub-steps, or exact convex hull per sub-segment when `convex_wheel=True`) and subtract `stock = stock - wheel_swept`.
     - Measure exact `removed_volume_mm3 = max(0.0, vol_before - vol_after)`; increment `mesh_version` only when `removed_volume_mm3 > 1e-6`.
  3. **2D Planar Cross-Section & Automatic Edge Metrology (`inspect_result(query)`):**
     - Exact pure-`numpy` triangle-plane intersection of `stock.to_mesh64()` against any slice plane (`plane_origin` + `plane_normal`, OR convenience `radius_mm` + `flute_angle_deg` constructing the circumferential-axial tangent plane at radius `r`, with `+v = +Z` axial tip direction and `+u` trailing tangent behind the cutting edge!).
     - Chain/sort intersected 2D segments into the upper ground end-face silhouette (`profile_2d`), fit contiguous planar facets, and extract:
       - `primary_clearance_deg` (accuracy `<= 0.2°` against analytical ground-truth CAD cuts!)
       - `secondary_clearance_deg` (accuracy `<= 0.2°`!)
       - `land_width_mm` (accuracy `<= 0.05 mm`!)
       - `undercut_detected` + `undercut_reasons`: detects negative/zero relief (`<= 0°` heel drag), wiped-out primary land (`land_width_mm < min_land_width_mm` or secondary gouging cutting edge), excessive axial apex drop (`apex_drop_mm > max_apex_drop_mm`), and geometric overhang / back-gouging (`du < -1e-4` along upper envelope).
- **TDD Tests (`tests/test_grinding_subtractive.py`):**
  1. Analytical ground-truth Boolean fixture #1: cut a known Primary Clearance (`8.0°`, `land_width = 1.50 mm`) + Secondary Clearance (`20.0°`) onto a `Ø12 mm` end-mill blank via `GrindingSubtractivePlugin.step_process(...)` -> assert removed volume matches analytical integral, `|primary - 8.0°| <= 0.2°`, `|secondary - 20.0°| <= 0.2°`, `|land_width - 1.50| <= 0.05 mm`, `undercut_detected is False`.
  2. Analytical ground-truth fixture #2 (different angles: `6.0° / 16.0° / 1.00 mm` land, rotated flute at `C = 90°` using real `^Work T_Tool` transform!) -> assert exact accuracy `<= 0.2°` & `<= 0.05 mm` proving frame-invariance under rotary C indexing!
  3. Faulty path undercut tests:
     - Negative clearance / heel drag (`-2.0°` slope) -> `undercut_detected is True`.
     - Secondary pass over-feeding and wiping out primary land (`land_width < 0.30 mm` / gouging cutting edge) -> `undercut_detected is True`.
  4. Spindle OFF / Rapid move -> zero material removed (`modified is False`, volume unchanged).
  5. Binary `encode_workpiece_mesh_binary` / `decode_workpiece_mesh_binary` round-trip test verifying exact 12-byte header (`0x01`), byte alignment, float32 positions+normals, uint32 indices.
  6. Integration test running `MR-AE20 sample_cycle.json` with `GrindingSubtractivePlugin` -> genuine positive removed volume (`> 1.0 mm^3`) and valid watertight remaining stock!

### Task M3.3 — Wire Incremental `10–20 Hz` Binary Stream & Metrology into `server/app.py` (Worker A)
- Attach `GrindingSubtractivePlugin` to `SimSession` for grinder machines (using the machine's `grinding_wheel` solid and active workpiece blank).
- Reset stock cleanly on `home`, `select_machine`, `reset_stock`, and cycle restart.
- During `jog` / `step_frame` / `play`: feed `(t_work_tool_prev, t_work_tool_curr, io)` to plugin; throttle binary `0x01` WebSocket pushes (`10–20 Hz`, e.g., `0.06s` min interval during `play`, immediate push on `step_frame`/`jog`/`reset_stock`/end-of-cycle) without blocking the `60 Hz` pose loop (run Boolean cut via `asyncio.to_thread` in `run_playback` if needed so event loop stays responsive!).
- Add `inspect_metrology` & `reset_stock` WS commands and `POST /api/machines/{machine_id}/metrology/slice`.
- Extend `tests/test_server_api.py` verifying binary `0x01` frame delivery over `WS /ws/sim` during grinding steps, `inspect_metrology` WS response, `reset_stock`, and `POST /api/machines/{machine_id}/metrology/slice` while keeping 100% of M2 tests green!

### Task M3.4 — Frontend Live Binary Workpiece Mesh + `MetrologyPanel` & `CrossSectionView` (Worker B)
- Update `frontend/src/types/sim.ts`: add `MetrologyFacetDTO`, `MetrologySlicePlaneDTO`, `MetrologyReportDTO`, `MetrologyWsMessage`, `DecodedWorkpieceMesh`, and optional `stock_removed_volume_mm3` / `stock_mesh_version` on `SimStateFrame`, plus `inspect_metrology` & `reset_stock` on `WsSimCommand`.
- Create `frontend/src/utils/workpieceMeshDecoder.ts`: pure zero-copy decoder for the locked 12-byte `<B3xII` binary `0x01` frame (`Float32Array` interleaved `[px, py, pz, nx, ny, nz]` -> split `positions` & `normals` + `Uint32Array` `indices`), with strict bounds & magic validation.
- Update `frontend/src/components/MachineViewport3D.tsx`:
  - Add `DynamicWorkpieceMesh` rendering the live cut `DecodedWorkpieceMesh` using a managed `THREE.BufferGeometry` (updating `position`, `normal`, `index` cleanly + disposing old buffers on unmount/reset) under the same rigid `WORKPIECE_STOCK` matrix & 4-tier collision highlight pipeline! Keep static `.glb` fallback until first binary frame arrives.
- Create `frontend/src/components/CrossSectionView.tsx`:
  - Crisp 2D SVG engineering cross-section viewer rendering `profile_2d`, color-coded `primary` (cyan) & `secondary` (emerald) facets, apex marker, land-width dimension bar, angle annotations, grid ticks (`mm`), and red Undercut alert indicator when `undercut_detected === true`.
- Create `frontend/src/components/MetrologyPanel.tsx`:
  - Sidebar/tabbed inspector panel in Studio mode (`embed=false`) with `Radius (mm)` & `Flute Angle (°)` inputs, `Inspect Slice` & `Reset Stock` buttons, numeric KPI cards (`Primary Clearance`, `Secondary Clearance`, `Land Width`, `Removed Vol`, `Undercut Status`), embedding `<CrossSectionView />`.
- Update `frontend/src/App.tsx`:
  - Set `ws.binaryType = "arraybuffer"` on `/ws/sim`; route `ArrayBuffer` frames to `decodeWorkpieceMeshBinary` (updating live cut stock state without blocking 60 Hz JSON `SimStateFrame` updates), route `metrology_report` JSON messages to metrology state, clear dynamic mesh on machine switch.
  - Keep `?embed=true` strictly chrome-less (still receives live binary cut stock on the 3D canvas!).
- Create `frontend/tests/workpieceMeshDecoder.test.ts` (native `node:test`) testing valid binary frame decoding, exact vertex/normal/index extraction, empty mesh handling, and rejection of bad magic / truncated / misaligned buffers.
- Verify `npm.cmd test` and `npm.cmd run build` (`tsc -b && vite build`) pass with `0 errors`.

---

## 4. Hard Exit Gate (M3)

1. `backend\.venv\Scripts\pytest.exe -v` passes 100% of M1 + M2 + M3 tests (analytical Boolean removed volume, `Primary Clearance` & `Secondary Clearance` within `<= 0.2°`, `Land Width` within `<= 0.05 mm`, undercut detection on faulty paths, binary `0x01` WS stream & metrology REST/WS).
2. `frontend`: `npm.cmd test` passes 100% and `npm.cmd run build` (`tsc -b && vite build`) exits `0` with `0` errors.
3. Independent Coordinator execution of `verify_gate.ps1 -Milestone M3` (plus regression M0, M1, M2) exits `0`, `M4` still fails cleanly, and `2,483` files outside `machine_sim_studio/` remain untouched.
