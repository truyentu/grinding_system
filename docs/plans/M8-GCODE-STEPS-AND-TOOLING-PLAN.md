# Milestone M8 Implementation Plan — Multi-Dialect G-Code / ISO -> `MachineSteps` Engine & Decoupled `ToolSet`/`Tooling` Library

> **For agentic workers:** Execute strictly under TDD (`Red -> Green -> Refactor`) within your assigned disjoint file ownership boundary. Zero modifications to `backend/src/machine_sim/core/`, `docs/contracts/`, or any file outside `machine_sim_studio/` (including `Grinding_control/output/*.nc`, which is READ-ONLY!).

- **Goal:** Adopt the two remaining core CAM pillars from `federicocoppa75/MachineSimulation.DX` & `MachineEditor` — (1) compiling multi-dialect ISO/G-code (`.nc`/`.iso`/`.gcode`, including real `G93` inverse-time & `G94` programs in `Grinding_control/output/*.nc`) into neutral `MachineSteps` with synchronized line-by-line 3D debugging, Single-Block stepping, and Breakpoints; and (2) decoupling Tool Definitions (`ToolSet`) and Pocket/Holder Assignments (`Tooling`) from machine structure so `T<n> M6` or UI selection hot-swaps grinding wheels/cutters live.
- **Architecture:** Additive `backend/src/machine_sim/gcode/` (`machine_steps.py`, `iso_compiler.py`) and `backend/src/machine_sim/tooling/` (`tool_library.py`) wired into `TrajectoryPlayer` & `server/app.py`, paired with `frontend/src/utils/gcodeHelpers.ts`, `frontend/src/components/GcodeDebuggerPanel.tsx`, and `frontend/src/components/ToolingManagerPanel.tsx`.
- **Tech Stack:** Python 3.12, `pydantic`, `numpy`, `manifold3d`, `trimesh`, `FastAPI`, React 18, TypeScript 5.

---

## 1. Real-World G-Code Grounding (Verified on `Grinding_control/output/*.nc`)

Empirical inspection of `endface_grinding_10mm_4flute.nc`, `planner_legacy_mode.nc`, and `planner_research_mode.nc` revealed 4 critical requirements that MUST be handled cleanly:
1. **Resilient Byte Decoding (`decode_gcode_bytes`):** `endface_grinding_10mm_4flute.nc` contains a raw `0xb0` (`°` in Windows-1252) inside a header comment! Decoder order MUST be: UTF-16 if BOM (`\xff\xfe`/`\xfe\xff`), else strict `utf-8-sig`, else fallback `cp1252` / `latin-1` — NEVER crash with `UnicodeDecodeError`!
2. **`G93` Inverse-Time + `G94` Feed/Min + `G95` Feed/Rev:**
   - `G93`: `F` is in `1/min`, so exact block duration is $\Delta t = \frac{60.0}{\max(F, 10^{-6})}\text{ s}$! (Used heavily in `endface_grinding_10mm_4flute.nc` and `planner_research_mode.nc`, e.g. `F1.297`, `F32.926`). To keep playback snappy in interactive UI while honoring relative feed speeds, support a `time_scale` / `max_segment_steps` cap (e.g., `nominal_fps = 60`, clamping steps per block to `[1, max_steps_per_block]` default `45` while recording exact physical `duration_s` on every `MachineStep`!).
   - `G94`: `F` is `mm/min` (or `deg/min` for pure rotary moves), $\Delta t = \frac{60.0 \cdot \Delta s}{\max(F, 10^{-6})}\text{ s}$.
   - `G95`: `F` is `mm/rev`, using modal spindle `S` (`RPM`): $v_{\text{mm/min}} = F \cdot \max(S, 1.0)$.
3. **Dialect Axis Aliasing (`A -> C` on 4-Axis Grinder):**
   - `output/*.nc` writes `A0.000`, `A90.000`, `A270.000` for workhead indexing, while `mr_ae20_4axis_grinder` defines rotary axis `"C"`.
   - In dialect `"grinder_4axis"` (or `"auto"` on `machine_category == "grinder"` when `"A"` is absent from `manifest.axis_mapping` and `"C"` is present), automatically map `A -> C` (unless overridden by explicit `axis_alias_map`), and return `applied_axis_aliases: {"A": "C"}` so UI displays the exact mapping transparently!
4. **Work Coordinate Offsets (`G54..G59`) & Auto-Fit Helper:**
   - `endface_grinding_10mm_4flute.nc` commands `X` up to `253.864 mm`, whereas `mr_ae20_4axis_grinder` has `X` travel `[-160, 160] mm`.
   - Compiler applies active WCS offset (`G54` default `[0,0,0]`, `q_machine = q_prog + wcs_offset`), reports `program_bbox` (`min_axes`, `max_axes`), reports `soft_limit_warnings` (listing exact `line_number`, `axis`, `value`, `limits`), AND provides a pure helper / option `auto_fit_wcs: bool = False` that computes a clean `G54` offset centering the program's bounding box inside the machine's travel limits when requested!

---

## 2. Locked Backend <-> Frontend Contracts (M8)

### 2.1. Neutral `MachineSteps` Model (`backend/src/machine_sim/gcode/machine_steps.py`)
Inspired directly by `MachineSimulation.DX` (`MachineStepsDocument` / `.msteps`):
- **`StepActionType`:**
  - `"linear_rapid"` (`G0`)
  - `"linear_cut"` (`G1`)
  - `"arc_cut"` (`G2` CW / `G3` CCW in `G17` XY, `G18` ZX, `G19` YZ using `I,J,K` center offsets or radius `R`, discretized smoothly into sub-chords `<= 1.0 mm` / `<= 5°`)
  - `"dwell"` (`G4 P<sec_or_ms>`)
  - `"probe_latch"` (`G38.2` / `G31` -> sets `arm_probe=True` so `VirtualSensorEngine` latches `< 0.1 µm` on contact!)
  - `"load_tool"` (`T<n>` / `M6` -> records `pocket_id`, `tool_id`)
  - `"spindle_state"` (`M3` CW, `M4` CCW, `M5` OFF, `rpm`)
  - `"process_io"` (`M7`/`M8`/`M9` coolant, `M62`/`M63` or laser/arc/spray flags: `laser_on`, `DO_ArcStart`, `DO_Fluid_Needle`)
  - `"two_pos_link"` (actuates 2-position pneumatic clamp/hood link between `min` and `max`)
  - `"gantry_sync"` (`G140`/`G141` gantry lock/unlock metadata)
- **`MachineStep`:** `step_id: int`, `source_line: int` (1-based line in `.nc` file), `source_text: str`, `feed_mode: "G93" | "G94" | "G95"`, `feed_value: float`, `duration_s: float`, `spindle_on: bool`, `spindle_rpm: float`, `active_pocket: Optional[str]`, `active_tool_id: Optional[str]`, `actions: List[StepAction]`.
- **`MachineStepsDocument`:** JSON-serializable (`.msteps.json` export/import!), plus compiler to `List[FrameRecord]` where **every `FrameRecord` carries `source_line`, `source_text`, `step_id`, `active_pocket`, `active_tool_id`, `feed_mode`, and `process_io`**.

### 2.2. Decoupled `ToolSet` & `Tooling` (`backend/src/machine_sim/tooling/tool_library.py`)
- **`ToolKind`:** `"grinding_wheel_1a1"`, `"cup_wheel_12v9"`, `"flaring_cup_11v9"`, `"flat_endmill"`, `"ball_endmill"`, `"pointed_chamfer"`, `"disk_cutter"`, `"drill"`.
- **`ToolDefinition`:**
  - `tool_id: str`, `name: str`, `kind: ToolKind`, `diameter_mm: float`, `length_mm: float`, `flute_or_rim_length_mm: float`, `shank_diameter_mm: float`, `bore_or_hub_diameter_mm: float`, `tip_angle_deg: float = 180.0`, `color_hex: str = "#38bdf8"`.
  - `build_tool_link_solid(tool: ToolDefinition) -> LinkSolid`: builds exact watertight `manifold3d.Manifold` (`revolved_profile` with `abrasive_segments` for grinding wheels, stepped shank+flute+ball/cone tip for endmills/drills/chamfers!).
- **Built-in Catalog (8 industrial tools pre-populated in memory / optional `machines/_shared_tools.json`):**
  - `wheel_1a1_d150_w16`, `wheel_12v9_d125_rim10`, `wheel_11v9_d100_rim8`, `endmill_flat_d10_l75`, `endmill_ball_d8_l65`, `chamfer_90deg_d12`, `disk_cutter_d80_w4`, `drill_118deg_d6`.
- **`MachineToolingConfig`:**
  - `machine_id: str`
  - `target_tool_link_id: Optional[str]` (auto-detected from `mounts["tool"].parent_link` or `TOOLING` visibility group link, e.g., `"grinding_wheel"` on `mr_ae20_4axis_grinder` & `custom_5axis_xyzbc_grinder`!)
  - `pockets: Dict[str, str]` (e.g., `{"T1": "wheel_1a1_d150_w16", "T2": "wheel_12v9_d125_rim10", "T3": "endmill_flat_d10_l75"}`)
  - `active_pocket: Optional[str]`
  - Mounting/activating a pocket replaces `bundle.solids[target_tool_link_id]` with `build_tool_link_solid(tool)`, increments `mesh_revision` on that link in the runtime manifest + evicts `glb_cache[target_tool_link_id]`, and updates `CollisionEngine` + `GrindingSubtractivePlugin` wheel solid so **both 3D viewport rendering and Boolean cutting immediately use the newly mounted wheel/cutter**!

### 2.3. REST Endpoints & Additive `SimStateFrame` Fields (`server/app.py`)
1. **`GET /api/gcode/workspace-samples`**
   - Safely scans `Grinding_control/output/` (READ-ONLY!) for `*.nc`, `*.iso`, `*.gcode` and returns:
     `[ { "filename": "endface_grinding_10mm_4flute.nc", "size_bytes": 3763, "line_count": 93 }, ... ]`
2. **`GET /api/gcode/workspace-samples/{filename}`**
   - Safely returns `{ "filename": "...", "gcode_text": "..." }` (strictly validating `filename` has no path separators / `..` and resolves inside `Grinding_control/output/`!).
3. **`POST /api/machines/{machine_id}/gcode/compile`**
   - Request JSON:
     ```json
     {
       "gcode_text": "G21\nG90\n...",
       "program_name": "endface_grinding_10mm_4flute.nc",
       "dialect": "auto",
       "wcs_offsets": { "G54": { "X": 0.0, "Y": 0.0, "Z": 0.0 } },
       "axis_alias_map": {},
       "auto_fit_wcs": false,
       "max_steps_per_block": 30,
       "load_into_player": true
     }
     ```
   - Response JSON (`GcodeCompileResponseDTO`):
     ```json
     {
       "machine_id": "mr_ae20_4axis_grinder",
       "program_name": "endface_grinding_10mm_4flute.nc",
       "resolved_dialect": "grinder_4axis",
       "applied_axis_aliases": { "A": "C" },
       "applied_wcs_offsets": { "G54": { "X": 0.0, "Y": 0.0, "Z": 0.0 } },
       "suggested_auto_fit_g54": { "X": -130.0, "Y": 0.0, "Z": 25.0 },
       "program_bbox": {
         "min_axes": { "X": 0.0, "Y": 0.0, "Z": 48.744, "C": 0.0 },
         "max_axes": { "X": 253.864, "Y": 0.0, "Z": 61.892, "C": 270.0 }
       },
       "total_lines": 93,
       "total_steps": 66,
       "total_frames": 820,
       "estimated_duration_s": 142.5,
       "soft_limit_warnings": [
         { "line_number": 20, "axis": "X", "value": 253.864, "limit_min": -160.0, "limit_max": 160.0, "message": "..." }
       ],
       "lines": [
         { "line_number": 1, "text": "; ===...", "first_frame_index": null, "last_frame_index": null, "is_motion": false },
         { "line_number": 17, "text": "G0 X100.000 Y0.000 Z50.000 A0.000", "first_frame_index": 0, "last_frame_index": 19, "is_motion": true }
       ],
       "msteps_doc": { "...": "..." }
     }
     ```
   - When `load_into_player=true`, updates the active `/ws/sim` session player to the compiled G-code frames (resetting workpiece stock cleanly) and broadcasts frame `0`!
4. **`POST /api/machines/{machine_id}/msteps/load`**
   - Loads an exported `MachineStepsDocument` (`.msteps.json`) directly into the session player!
5. **`GET /api/tools`** & **`POST /api/tools`**
   - List all `ToolDefinition`s in `ToolSet` & create/update a parametric `ToolDefinition`.
6. **`GET /api/machines/{machine_id}/tooling`** & **`PUT /api/machines/{machine_id}/tooling`**
   - Get or update `{ "pockets": { "T1": "...", "T2": "..." }, "active_pocket": "T1", "target_tool_link_id"?: "..." }`, rebuilding & hot-swapping the active tool mesh immediately and returning `{ "machine_id", "tooling": ..., "manifest": MachineManifestDTO }` (with incremented `mesh_revision` on `target_tool_link_id` so Three.js reloads `.glb?rev=...` immediately!).
7. **Additive `SimStateFrame` fields (`wire-protocol.v1.1.schema.json` `additionalProperties: true`):**
   - `gcode_line?: number | null`
   - `gcode_block?: string | null`
   - `active_pocket?: string | null`
   - `active_tool_id?: string | null`
   - `feed_mode?: "G93" | "G94" | "G95" | null`

---

## 3. Parallel Worker Split & Strict Disjoint File Ownership

### Worker A — `M8 Backend G-Code Compiler, MachineSteps & Tooling Implementer`
**WRITE ownership:**
- `machine_sim_studio/backend/src/machine_sim/gcode/__init__.py`
- `machine_sim_studio/backend/src/machine_sim/gcode/machine_steps.py`
- `machine_sim_studio/backend/src/machine_sim/gcode/iso_compiler.py`
- `machine_sim_studio/backend/src/machine_sim/tooling/__init__.py`
- `machine_sim_studio/backend/src/machine_sim/tooling/tool_library.py`
- `machine_sim_studio/backend/src/machine_sim/drivers/trajectory_player.py` (optional additive metadata fields `source_line`, `source_text`, `step_id`, `active_pocket`, `active_tool_id`, `feed_mode`, `process_io` on `FrameRecord` + `from_manifest_and_msteps` factory — preserve 100% backward compatibility with all existing M2–M7 callers!)
- `machine_sim_studio/backend/src/machine_sim/server/app.py` (wire M8 G-code, `.msteps`, and `ToolSet`/`Tooling` endpoints + `SimStateFrame` additive fields + dynamic `T<n> M6` tool swap during playback!)
- `machine_sim_studio/backend/tests/test_m8_gcode_and_tooling.py`
- `machine_sim_studio/backend/tests/test_server_api.py` (append M8 REST + `/ws/sim` integration tests)

**READ-ONLY (FORBIDDEN TO EDIT):** `backend/src/machine_sim/core/*`, `docs/contracts/*`, `frontend/*`, `Grinding_control/output/*` (READ-ONLY in tests!), anything outside `machine_sim_studio/`.

### Worker B — `M8 Frontend G-Code Debugger & Tooling Manager Implementer`
**WRITE ownership:**
- `machine_sim_studio/frontend/src/types/sim.ts` (additive M8 DTOs for G-code compilation, `.msteps`, `ToolDefinitionDTO`, `MachineToolingDTO`, and `SimStateFrame` `gcode_line` / `gcode_block` / `active_pocket` / `active_tool_id` / `feed_mode`)
- `machine_sim_studio/frontend/src/utils/gcodeHelpers.ts` (pure TypeScript helpers: `findActiveLineForFrame`, `findNextMotionLineFrame`, `findPrevMotionLineFrame`, `shouldPauseAtBreakpoint`, `formatFeedBadge`, `summarizeSoftLimitWarnings`)
- `machine_sim_studio/frontend/src/components/GcodeDebuggerPanel.tsx` (collapsible/tabbed CAM G-code panel in Simulation mode: 1-click load workspace `.nc` samples, upload `.nc/.iso/.gcode/.msteps.json`, inline G-code editor, dialect & `G54` offset + `Auto-Fit G54 into Travel` button, `Export .msteps.json`, live auto-scrolling synchronized line table with clickable `●` Breakpoints, click-line-to-scrub, `Prev Block` / `Next Block` single-block stepping, and soft-limit warnings banner)
- `machine_sim_studio/frontend/src/components/ToolingManagerPanel.tsx` (compact CAM `ToolSet & Tooling` manager: inspect/create parametric grinding wheels & endmills, assign `T1..T6` pockets, 1-click `Mount / Swap Active Tool` with live 3D `.glb?rev=...` refresh)
- `machine_sim_studio/frontend/src/App.tsx` (integrate `GcodeDebuggerPanel` & `ToolingManagerPanel` cleanly in Simulation mode + enforce client-side Breakpoint auto-pause when `simState.gcode_line` hits an armed breakpoint!)
- `machine_sim_studio/frontend/tests/m8GcodeAndToolingUx.test.ts`

**READ-ONLY (FORBIDDEN TO EDIT):** `backend/*`, `machines/*`, `docs/contracts/*`, anything outside `machine_sim_studio/`.

---

## 4. Hard Exit Gate Criteria (`verify_gate.ps1 -Milestone M8`)

1. All 8 required M8 files exist and are non-empty; `verify_gate.ps1 -Milestone M8` exits `0`.
2. **Zero Core & Outside Edits:** All 7 files in `backend/src/machine_sim/core/`, 7 files in `docs/contracts/`, and all `2,483` files outside `machine_sim_studio/` (including `output/*.nc`) remain 100% untouched.
3. **Backend Pytest (`-W error`):**
   - Compiles ALL 3 real workspace `.nc` files (`endface_grinding_10mm_4flute.nc` with `0xb0` byte + `G93`, `planner_legacy_mode.nc` with `G94`, `planner_research_mode.nc` with `G93`) without error, verifying `A -> C` alias mapping, `G93` vs `G94` physical durations, soft-limit detection, and `auto_fit_wcs=True` clean execution on `mr_ae20_4axis_grinder`!
   - Verifies `G2`/`G3` circular & helical arc interpolation accuracy (`< 1e-3 mm` radial error), `G20` inch -> `mm`, `G90`/`G91` modal switching, `G38.2` probe latching (`< 0.1 µm`), and `T1 M6 -> T2 M6` dynamic tool swap!
   - Verifies `ToolSet` watertight `LinkSolid` generation across all 8 tool kinds (`1A1`, `12V9`, `11V9`, `flat_endmill`, `ball_endmill`, `pointed_chamfer`, `disk_cutter`, `drill`) and `PUT /api/machines/{id}/tooling` hot-swapping `.glb` geometry.
4. **Frontend Build & Unit Tests:** `npm.cmd test` and `npm.cmd run build` pass with 0 errors and 0 regressions across M2–M8.
