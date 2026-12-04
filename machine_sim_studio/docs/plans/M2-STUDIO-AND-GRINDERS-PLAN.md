# Milestone M2 Implementation Plan — FastAPI + 60 Hz WebSocket + React/Three.js Studio + 2 Grinder Packages

- **Author / Role:** Coordinator / Planner / Gatekeeper (`Carbon High`)
- **Assignee / Role:** Implementer Worker (`Neon XHigh`)
- **Target Scope:** `Grinding_control/machine_sim_studio/{backend,machines,frontend}/`
- **Frozen Contract Baseline:** `machine_sim_studio/docs/contracts/` (`v1.1.0-frozen`)
- **Methodology:** Strict TDD (`Red -> Green -> Refactor`) for Backend/Machines + Clean TypeScript (`tsc -b && vite build`) for Frontend
- **Exit Gate Command:**
  ```powershell
  powershell -NoProfile -ExecutionPolicy Bypass -File ".\machine_sim_studio\scripts\verify_gate.ps1" -Milestone M2
  ```

---

## 1. Strict Scope & Safety Boundaries

1. **Allowed Write Scope:** Strictly inside `Grinding_control/machine_sim_studio/` (`backend/pyproject.toml`, `backend/src/machine_sim/drivers/`, `backend/src/machine_sim/server/`, `backend/tests/`, `machines/mr_ae20_4axis_grinder/`, `machines/custom_5axis_xyzbc_grinder/`, `frontend/`).
2. **Forbidden Scope:**
   - Do **NOT** modify `backend/src/machine_sim/core/` (M1 core is verified and complete; reuse its existing APIs directly!).
   - Do **NOT** modify frozen contracts in `machine_sim_studio/docs/contracts/` or `scripts/verify_gate.ps1` or `docs/00..03`.
   - Do **NOT** touch any file outside `Grinding_control/machine_sim_studio/`.
   - Do **NOT** implement M3–M6 artifacts (`plugins/`, `urdf_io.py`, `smc606_bridge.py`, `pressbrake_*`, `laser_tube`, `welder_3p2r`, `painter_3p2r`).
3. **Host Environment Notes (Windows PowerShell 5.1):**
   - Never use `&&` in PowerShell 5.1; use `; if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE };`.
   - Refresh PATH from Registry before calling `uv`, `node`, `npm`, `git`:
     `$env:Path = [Environment]::GetEnvironmentVariable('Path','Machine') + ';' + [Environment]::GetEnvironmentVariable('Path','User')`
   - Prefer `npm.cmd` (or `powershell -NoProfile -ExecutionPolicy Bypass -Command "npm ..."`) because host default PowerShell execution policy is `Restricted`.

---

## 2. Deliverable File Map (M2 Only)

```text
machine_sim_studio/
├── backend/
│   ├── pyproject.toml                         # Ensure fastapi & uvicorn installed in .venv
│   ├── src/machine_sim/
│   │   ├── drivers/
│   │   │   ├── __init__.py
│   │   │   └── trajectory_player.py           # Timeline interpolation, Stop-on-Critical, Input-Stop Latch
│   │   └── server/
│   │       ├── __init__.py
│   │       └── app.py                         # FastAPI REST + 60 Hz WS /ws/sim (SimStateFrame v1.1)
│   └── tests/
│       ├── test_machines_and_player.py        # 4-axis + 5-axis manifests, sample_cycle probe & crash tests
│       └── test_server_api.py                 # REST, .glb streaming, WS /ws/sim v1.1 contract & 60 Hz tests
├── machines/
│   ├── mr_ae20_4axis_grinder/
│   │   ├── machine.json                       # v1.1 4-axis XY+C / Z grinder + Ø125x10xØ32 wheel + LTC0 setter
│   │   └── sample_cycle.json                  # 10-waypoint Load -> Probe (IN20) -> End-Face Grind -> Retract
│   └── custom_5axis_xyzbc_grinder/
│       └── machine.json                       # v1.1 5-axis XY+B+C / Z grinder (zero core code changes)
└── frontend/
    ├── package.json
    ├── tsconfig.json
    ├── vite.config.ts
    ├── index.html
    └── src/
        ├── main.tsx
        ├── types/
        │   └── sim.ts                         # Exact v1.1 SimStateFrame, CameraPreset, ShellVisibilityMode, EmbedPostMessage
        ├── utils/
        │   └── embedBridge.ts                 # ?embed=true query parser & window.postMessage bridge
        ├── components/
        │   ├── MachineViewport3D.tsx          # world_up (+Z/+Y), 5 camera presets, SOLID/XRAY_GHOST/HIDDEN, 4-tier highlights, link_scales
        │   └── EmbedHud.tsx                   # Minimal floating HUD for ?embed=true&hud=minimal
        └── App.tsx                            # Full Studio UI + ?embed=true chrome-less mode
```

---

## 3. Task Breakdown

### Task M2.0 — Provision FastAPI + Uvicorn in Backend `.venv`
- Update `backend/pyproject.toml` so `fastapi>=0.115.0` and `uvicorn[standard]>=0.32.0` (and `websockets` included in `uvicorn[standard]`) are installed cleanly in `backend/.venv` via `uv pip install -e ".[server,dev]"` (and include `fastapi`/`uvicorn` in `[project].dependencies` or `[dependency-groups].dev` so `uv run pytest` always works).
- Confirm `test_headless_boundary.py` STILL passes (zero FastAPI/Uvicorn imports inside `backend/src/machine_sim/core/`).

### Task M2.1 — 2 Grinder Machine Packages (`machines/`)
1. **`machines/mr_ae20_4axis_grinder/machine.json` (`v1.1`):**
   - `schema_version: "1.1"`, `machine_id: "mr_ae20_4axis_grinder"`, `machine_category: "grinder"`, `world_up: "+Z"`, `units: {"length": "mm", "angle": "deg"}`.
   - Dual-branch MR-AE20 topology per `docs/spec-meiri-mr-ae20.md` and `docs/plans/2026-11-24-machine-sim-studio-subproject1-plan.md`:
     - Workhead branch (`XY + C`): `base -> x_saddle (J_X) -> y_table (J_Y) -> c_workhead -> c_spindle_er32 (J_C)` + `workpiece` mount on `c_spindle_er32`.
     - Grinding head branch (`Z`): `base -> z_column -> z_slide_head (J_Z, -8° fixed tilt) -> grinding_wheel` (`revolved_profile`, `Ø125 × 10 × Ø32 mm`, `abrasive_segments: [[1, 2], [2, 3]]`, `sections: 96`) AND `tool_setter` (`LTC0_TOOL_SETTER`, `plc_input: "IN20"`, `target_group: "workpiece"`, `overtravel_limit_mm: 1.5`) riding on `z_slide_head`.
     - Include a realistic `splash_hood` (or enclosure guard) link with `visibility_group: "SHELL_HOOD"`, `default_visibility: "XRAY_GHOST"`, `xray_alpha: 0.18` positioned outside the working envelope so `SOLID`/`XRAY_GHOST`/`HIDDEN` toggles are visually testable on MR-AE20 without interfering with `sample_cycle.json`.
   - Canonical `v1.1` collision rules: `default: "CRITICAL"`, `ignore_adjacent: true`, `advisory_threshold_mm: 5.0`, `watchlist: [["grinding_wheel", "c_spindle_er32"], ["tool_setter", "c_spindle_er32"]]`, `pairs`: `grinding_wheel <-> WORKPIECE_STOCK` (`PROCESS_WHEN_SPINDLE_ON`), `tool_setter <-> WORKPIECE_STOCK` (`PROCESS_WHEN_PROBE_ARMED`), `x_saddle <-> z_column` (`CRITICAL`).
2. **`machines/mr_ae20_4axis_grinder/sample_cycle.json`:**
   - 10 waypoints covering *Load Pose -> Align Setter -> Probe Touch Tip (`LTC0_TOOL_SETTER`, `arm_probe: true`) -> Retract -> Flute 1 Approach -> Flute 1 End-Face Pass (`spindle_on: true`) -> Safe Retract -> Index C 90° -> Flute 2 End-Face Pass -> Finish & Return Load Pose*, with `workpiece: {diameter_mm: 12.0, length_mm: 75.0, stickout_mm: 35.0}`.
   - **Must verify numerically with real M1 core:**
     - Zero `CRITICAL` crashes across the entire cycle.
     - Waypoint 3 genuinely touches `tool_setter`, triggers `LTC0_TOOL_SETTER` (`IN20`) via `< 0.1 µm` bisection with `overtravel_exceeded == False`, and executes hardware-faithful `Input-Stop` (freezes remaining frames of Waypoint 3 at latched `q(t*)`).
     - Grinding passes (Waypoints 6 & 9) genuinely intersect `grinding_wheel` and `WORKPIECE_STOCK` producing `PROCESS` events (NOT empty air-cuts, NOT `CRITICAL` crashes!).
3. **`machines/custom_5axis_xyzbc_grinder/machine.json` (`v1.1`):**
   - Inserts `J_B` (`b_rotary_table`, `revolute`, `[-120, 120]`) between `y_table` and `c_workhead`, mapping `X, Y, Z, B, C` with `world_up: "+Z"`, `machine_category: "grinder"`, `visibility_group` metadata, and zero changes to `core/`.

### Task M2.2 — `backend/src/machine_sim/drivers/trajectory_player.py` (TDD)
- Uses M1 core APIs directly (`KinematicTreeSolver.solve`, `CollisionEngine.check`, `VirtualSensorEngine.check_step` / `latch_and_freeze_segment`, `build_link_solid`, `build_workpiece_blank_solid`).
- Supports:
  - Waypoint expansion into discrete frames (`FrameRecord`), preserving segment ID/index so `Input-Stop` freezes ONLY the remaining frames of the triggered probe segment and disarms the probe.
  - Reset / re-arm cleanly when rewinding (`reset()` / `home` / seeking before trigger).
  - `evaluate_frame(index)` returning `FrameRecord` with `kin_state`, `collision_report`, and `probe_event`.
  - `run_all(stop_on_crash=True)` stopping on first `CRITICAL` crash (`has_fatal_crash == True`) and returning `RunSummary(total_frames_executed, crashed, crash_frame_index, probe_events, process_contact_frames)`.
- **TDD tests (`tests/test_machines_and_player.py`):**
  - Both 4-axis and 5-axis manifests validate against `MachineManifest` v1.1 and build watertight solids + valid `.glb` streams.
  - `mr_ae20_4axis_grinder/sample_cycle.json` runs cleanly with `crashed is False`, `len(probe_events) == 1` (`plc_input == "IN20"`, `overtravel_exceeded is False`, bisection precision `< 0.1 um`), remaining probe-segment frames frozen at latched `q(t*)`, and `process_contact_frames > 0`.
  - Mutated cycle with `spindle_on=False` during grinding pass halts immediately on first `CRITICAL` crash (`crashed is True`).
  - 5-axis `XYZBC` B-axis rotation updates `work_to_tool` and runs cleanly with zero engine code changes.

### Task M2.3 — `backend/src/machine_sim/server/app.py` (TDD, Contract: `wire-protocol.v1.1.schema.json` & `.md`)
- Implement `create_app(machines_dir=DEFAULT_MACHINES_DIR) -> FastAPI` and module-level `app = create_app()`.
- **REST Endpoints:**
  - `GET /api/machines` -> `[{machine_id, display_name, world_up, machine_category, axes}]`
  - `GET /api/machines/{machine_id}` -> validated manifest dump + `has_workpiece` + `default_cycle_summary` (reject invalid/traversal IDs with `400`/`404`).
  - `GET /api/machines/{machine_id}/meshes/{body_id}.glb` -> `model/gltf-binary` bytes (cached per machine/body for fast serving; supports `WORKPIECE_STOCK`).
- **WebSocket `WS /ws/sim` (`60 Hz`):**
  - Emits exact **`SimStateFrame` v1.1** conforming 100% to `wire-protocol.v1.1.schema.json`:
    `schema_version: "1.1"`, `type: "sim_state"`, `machine_id`, `world_up`, `label`, `axes`, `spindle_on`, `has_fatal_crash`, `events` (each with `a`, `b`, `level`, `severity`, `overlap_volume_mm3`, `point`, `message`), `clearances`, `probe_latch`, `total_frames`, `frame_index`, `link_matrices` (column-major 16-float via `matrix_to_column_major_list`), and `link_scales` when present.
  - Supports client commands: `select_machine`, `jog`, `step_frame`, `home`, `play` (async `~60 Hz` playback task stopping on fatal crash or end of cycle), `pause`, `set_visibility_state` (records display state only; NEVER skips collision checks!).
- **TDD tests (`tests/test_server_api.py`):**
  - Validate REST `/api/machines`, `/api/machines/{id}`, `/api/machines/{id}/meshes/{body_id}.glb` (including `WORKPIECE_STOCK` and 404/traversal protection).
  - Validate WebSocket `/ws/sim` initial snapshot + `jog` + `step_frame` + `select_machine` (switching to `custom_5axis_xyzbc_grinder`) + `home` + `play`/`pause` + `set_visibility_state` (`HIDDEN` still reports `CRITICAL` crash!).
  - **Contract Parity Test:** Validate every emitted `SimStateFrame` dict directly against ALL required fields and enum sets defined in `machine_sim_studio/docs/contracts/wire-protocol.v1.1.schema.json`!

### Task M2.4 — Frontend `React + TypeScript + Three.js` Studio & `?embed=true` (`frontend/`)
- Scaffold `frontend/` (`Vite 6`, `React 18`, `TypeScript 5`, `three`, `@react-three/fiber`, `@react-three/drei`).
- Implement `src/types/sim.ts` strictly matching `wire-protocol.v1.1.schema.json` (`CollisionLevel`, `ShellVisibilityMode`, `CameraPreset`, `SimStateFrame`, `EmbedPostMessage`, `MachineManifestDTO`, `MachineSummary`).
- Implement `src/utils/embedBridge.ts`:
  - Parse URL query parameters per `embed-mode.v1.1.md`: `embed`, `machine`, `camera`, `frameMode`, `hud`.
  - Validate and dispatch inbound/outbound `window.postMessage` (`channel: "machine_sim_studio"`): `sim:set_camera`, `sim:set_visibility`, `sim:select_machine`, `sim:push_telemetry`, `sim:ready`, `sim:collision_alert`, `sim:error`.
- Implement `src/components/MachineViewport3D.tsx`:
  - Dynamic `world_up` (`+Z` vs `+Y`): switches camera up-vector (`[0,0,1]` vs `[0,1,0]`) and floor `<Grid>` orientation.
  - All 5 standardized `CameraPreset` views (`ISO_FRONT_RIGHT`, `FRONT_OPERATOR`, `SIDE_THROAT_CUTAWAY`, `REAR_BACKGAUGE`, `TOP_DRIVETRAIN`).
  - `SOLID` / `XRAY_GHOST` (`opacity: xray_alpha ?? 0.18`, `transparent: true`, `depthWrite: false`) / `HIDDEN` (`visible = false`) material modes on shell/hood links.
  - 4-tier collision emissive highlights (`CRITICAL` red, `ADVISORY` amber, `PROCESS` cyan/green, `GUARD_TRIP` violet/orange) + 3D dashed watchlist clearance lines.
  - Apply `link_matrices` (column-major `THREE.Matrix4.fromArray`) and optional `link_scales` (`[sx, sy, sz]`) cleanly without mutating rigid matrices.
- Implement `src/App.tsx` + `src/components/EmbedHud.tsx`:
  - Full Studio mode (`embed=false`): Machine switcher, 4-tier Status/Events panel, Manual Jog sliders + Spindle ON/OFF + Home, Camera Preset + Shell Visibility (`SOLID`/`XRAY_GHOST`/`HIDDEN`) controls, Watchlist Clearance panel, Probe `HighSpeedLatch` (`IN20`) readout, Timeline `Play/Pause/Scrub` footer.
  - Embedded mode (`?embed=true`): Chrome-less `100vw x 100vh` viewport, optional minimal floating HUD (`hud=minimal`) or zero HUD (`hud=none`), full `postMessage` bridge (`sim:ready`, `sim:collision_alert`, `sim:set_camera`, `sim:set_visibility`, `sim:select_machine`).
- Install & build: `npm.cmd install` and `npm.cmd run build` (`tsc -b && vite build` -> `0 errors`).

---

## 4. Hard Exit Gate (M2)

1. `backend\.venv\Scripts\pytest.exe -v` passes 100% of M1 + M2 unit & integration tests (REST, `.glb`, WS 60 Hz, `SimStateFrame` v1.1 schema parity, `MR-AE20` 10-waypoint cycle zero-crash + `IN20` `< 0.1 um` latch + `PROCESS` contact, 5-axis `XYZBC`, and `HIDDEN` visibility still crashes).
2. `frontend`: `npm.cmd run build` (`tsc -b && vite build`) exits `0` with `0` TypeScript/Vite errors.
3. `?embed=true` URL params and `window.postMessage` bridge verified (both build/code audit and live smoke check).
4. Independent Coordinator execution of `verify_gate.ps1 -Milestone M2` (and regression M0 & M1) exits `0`, with `2,483` files outside `machine_sim_studio/` untouched.
