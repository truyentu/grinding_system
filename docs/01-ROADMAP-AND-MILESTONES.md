# 01 — Roadmap and Milestones (`M0` -> `M6`)

This roadmap covers all 7 milestones for the **Universal Machine Simulation Platform (`machine_sim_studio/`)**, reconciled across all 6 reference specifications:
1. `docs/spec-universal-machine-simulation-platform-architecture-2026-11-24.md`
2. `docs/plans/2026-11-24-machine-sim-studio-subproject1-plan.md`
3. `docs/spec-meiri-mr-ae20.md`
4. `docs/workflow-custom-grinder-smc604-606-2026-11-08.md`
5. `simulation-handoff/01-CONTROL-ARCHITECTURE-FOR-SIMULATION.md`
6. `simulation-handoff/02-ELECTRIC-SERVO-PRESSBRAKE-MECHANICAL-3D-SPEC.md`

---

## Milestone Dependency Graph

```text
M0 (Governance, Contracts v1.1, verify_gate.ps1, Env Audit)
 └── M1 (Headless Core Engine v1.1 — Python 3.12 TDD)
      └── M2 (FastAPI + 60 Hz WS + React/Three.js UI + 2 Grinders + ?embed=true)
           ├── M3 (GrindingSubtractivePlugin + 2D Edge Metrology)
           │    └── M4 (Visual Machine Builder 3D Gizmo/URDF + Live SMC606-IEC Bridge)
           │         └── M6 (Multi-Machine Expansion: Laser Tube + 3P2R Welder/Painter)
           └── M5 (7-Axis Electric Servo Pressbrake E01..E26 + 8-Phase + TelemetryFrame)
```

---

## M0 — Governance, Frozen Contracts v1.1 & Exit Gate Harness

- **Scope:** Establish project governance, freeze the `v1.1` interface contracts unifying Grinding (`+Z` up) and 7-axis Pressbrake (`+Y` up), create the PowerShell 5.1 Exit Gate verifier, and audit host tooling & filesystem baseline without installing software or writing M1–M6 code.
- **Dependencies:** None.
- **Key Artifacts:**
  - `docs/00-AGENT-PROTOCOL.md`
  - `docs/01-ROADMAP-AND-MILESTONES.md`
  - `docs/02-STATUS.md`
  - `docs/03-DECISIONS.md`
  - `docs/contracts/` (7 frozen `v1.1` files: `README.md`, `machine-manifest.v1.1.schema.json`, `kinematics-and-frames.v1.1.md`, `collision-and-safety.v1.1.md`, `wire-protocol.v1.1.schema.json`, `wire-protocol.v1.1.md`, `embed-mode.v1.1.md`)
  - `scripts/verify_gate.ps1`
- **Hard Exit Gate (M0):**
  1. `scripts/verify_gate.ps1 -Milestone M0` exits `0` on Windows PowerShell 5.1.
  2. Non-destructive negative test on a temporary copy missing a required doc or `v1.1` contract field exits `!= 0`.
  3. `scripts/verify_gate.ps1 -Milestone M1` exits `!= 0` (confirms no premature M1 implementation).
  4. Both `*.schema.json` files parse cleanly via `ConvertFrom-Json`.
  5. Zero files outside `machine_sim_studio/` are created, modified, or deleted (baseline `2,483` files intact), and zero tools are auto-installed.

---

## M1 — Headless Core Engine v1.1 (Python 3.12 TDD)

- **Scope:** Implement the pure headless Python 3.12 simulation core strictly following `docs/contracts/` v1.1 under TDD (`Red -> Green -> Refactor`), with zero UI/window library imports.
- **Dependencies:** M0 `PASSED` + user confirmation & installation of `uv` (Python 3.12), `Git`, and `Node.js` (if preparing M2).
- **Key Artifacts:**
  - `backend/pyproject.toml` (`pydantic>=2.9.0`, `numpy>=2.0.0`, `scipy>=1.14.0`, `trimesh>=4.5.0`, `manifold3d>=3.0.0`, `pytest>=8.3.0`)
  - `backend/src/machine_sim/core/manifest_schema.py`: Pydantic v2 validator for `machine-manifest.v1.1.schema.json` (`world_up` `+Z`/`+Y`, `dual_gantry_coupled`, `drivetrain_ratio`, `linear_stretch`, `visibility_group`/`default_visibility`, 4 collision tiers, v1.0 backward compatibility).
  - `backend/src/machine_sim/core/geometry_builder.py`: Parametric geometry (`box`, `cylinder`, `revolved_profile` with `abrasive_segments` & CCW polygon checks, `extruded_profile`) + `.stl`/`.glb` loading with convex-hull fallback + `.glb` binary export.
  - `backend/src/machine_sim/core/kinematic_tree.py`: Topological FK (`< 20 us`), `mimic` joints, `dual_gantry_coupled` (`Y_center` + `Rx(-theta_tilt)`), `drivetrain_ratio` rotary kinematics, post-FK non-rigid `linear_stretch` scale vectors, and relative `^Work T_Tool(q)`.
  - `backend/src/machine_sim/core/collision_engine.py`: AABB broadphase + `manifold3d` exact intersection volume (`> 1e-6 mm^3`) + `scipy.spatial.cKDTree` watchlist clearances (`< 2 ms/frame`), emitting the 4 tiers (`CRITICAL`, `ADVISORY`, `PROCESS`, `GUARD_TRIP`).
  - `backend/src/machine_sim/core/virtual_sensors.py`: Binary bisection (`>= 12` iterations -> `< 0.1 um` trigger precision), hardware-faithful `Input-Stop` latch (`q(t*)`, never post-stop HMI pose), and `overtravel_limit_mm` (`1.5 mm` -> `SETTER_OVERTRAVEL_BROKEN`).
- **Hard Exit Gate (M1):**
  1. `uv run pytest` passes 100% of core unit tests (manifest v1.0/v1.1 validation, manifold volume conservation, dual-branch FK + `^Work T_Tool`, `dual_gantry_coupled` tilt sign, `drivetrain_ratio`, `linear_stretch`, 4-tier collision classification, `< 0.1 um` probe bisection & overtravel fault).
  2. Static import audit confirms zero UI/window libraries imported inside `backend/src/machine_sim/core/`.
  3. `scripts/verify_gate.ps1 -Milestone M1` exits `0`.

---

## M2 — FastAPI + 60 Hz WebSocket + React/Three.js Studio + 2 Grinder Packages

- **Scope:** Expose the Headless Core over `REST + 60 Hz WebSocket`, build the thin `Vite + React + TypeScript + R3F + Drei` 3D Studio UI supporting `world_up` (`+Z`/`+Y`), shell visibility (`SOLID`/`XRAY_GHOST`/`HIDDEN`), 4 collision tiers, and `?embed=true`, and ship both grinder machine packages.
- **Dependencies:** M1 `PASSED` + `Node.js 22 LTS`.
- **Key Artifacts:**
  - `backend/src/machine_sim/drivers/trajectory_player.py`: Timeline interpolation with `Stop on First Critical Crash` and hardware-faithful `Input-Stop after Latch` (freezes remaining probe segment frames and disarms probe).
  - `backend/src/machine_sim/server/app.py`: FastAPI `GET /api/machines`, `GET /api/machines/{id}`, `GET /api/machines/{id}/meshes/{body_id}.glb`, and `WS /ws/sim` (`< 512 B` pose frames with column-major 16-float `link_matrices`, 4-tier `events`, `clearances`, `probe_latch`).
  - `machines/mr_ae20_4axis_grinder/{machine.json, sample_cycle.json}`: 4-axis (`XY+C` workhead + `Z` wheel/setter) topology, `Ø125x10xØ32 mm` `revolved_profile` wheel, `LTC0_TOOL_SETTER` (`IN20`), 10-waypoint probe + end-face grind cycle.
  - `machines/custom_5axis_xyzbc_grinder/machine.json`: 5-axis `XYZBC` variant inserting `J_B` (`b_rotary_table`) with zero engine code changes.
  - `frontend/` (`package.json`, `vite.config.ts`, `src/`): R3F 3D viewport switching `camera.up` by `world_up`, `SOLID`/`XRAY_GHOST` (`0.18`)/`HIDDEN` shell toggles (never disabling collision checks), 4-tier collision highlights, Jog/Timeline/Clearance/IO panels, and `?embed=true` chrome-less mode.
- **Hard Exit Gate (M2):**
  1. `uv run pytest` passes REST, WebSocket 60 Hz, and 4-axis/5-axis `sample_cycle.json` integration tests (zero `CRITICAL` crash, `LTC0_TOOL_SETTER` latches `IN20` within `< 0.1 um`).
  2. `npm run build` (`tsc` + `vite build`) completes with `0` errors.
  3. `?embed=true` renders cleanly without studio sidebars and responds to `window.postMessage` camera/visibility commands.
  4. `scripts/verify_gate.ps1 -Milestone M2` exits `0`.

---

## M3 — Grinding Subtractive Plugin (`manifold3d`) & 2D Edge Metrology

- **Scope:** Implement `IProcessPlugin` and `GrindingSubtractivePlugin` executing swept wheel Boolean removal in Workpiece Local Frame (`^Work T_Tool`), incremental `10-20 Hz` mesh streaming, and 2D planar cross-section metrology (`Primary Clearance`, `Secondary Clearance`, `Land Width`, undercut detection).
- **Dependencies:** M2 `PASSED`.
- **Key Artifacts:**
  - `backend/src/machine_sim/plugins/base_plugin.py` (`IProcessPlugin`: `initialize_workpiece`, `step_process`, `inspect_result`).
  - `backend/src/machine_sim/plugins/grinding_subtractive.py`: `manifold3d` swept Boolean subtraction `Stock = Stock - WheelSwept` in Workpiece Local Frame + 2D planar slice normal extraction.
  - Incremental binary workpiece mesh stream (`Float32Array` vertices+normals + `Uint32Array` indices at `10-20 Hz`) over WebSocket.
  - Frontend `MetrologyPanel` & `CrossSectionView` displaying live cut stock and measured relief angles / land width.
- **Hard Exit Gate (M3):**
  1. `uv run pytest` verifies Boolean removed volume and extracted `Primary Clearance (°)`, `Secondary Clearance (°)`, `Land Width (mm)` against analytical ground-truth CAD fixtures within `<= 0.2°` angular tolerance and `<= 0.05 mm` land tolerance, plus undercut detection on faulty paths.
  2. `npm run build` passes and live cut stock updates without blocking the 60 Hz machine pose loop.
  3. `scripts/verify_gate.ps1 -Milestone M3` exits `0`.

---

## M4 — Visual Machine Builder (3D Gizmo / URDF) & Live `SMC606-IEC` SIL/HIL Bridge

- **Scope:** Deliver interactive machine assembly editing (`3D Gizmo` + bidirectional `URDF` import/export) and live `SMC606-IEC` SIL/HIL digital-twin synchronization (`Modbus TCP 502` + `Raw TCP 5000` @ `50 Hz`) plus `ManualJogDriver` and `100x` `HeadlessBatchRunner`.
- **Dependencies:** M3 `PASSED`.
- **Key Artifacts:**
  - `backend/src/machine_sim/core/urdf_io.py`: Bidirectional `URDF <-> machine.json v1.1` converter.
  - `backend/src/machine_sim/drivers/manual_jog.py`: Joint & TCP pivot jog driver.
  - `backend/src/machine_sim/drivers/headless_batch.py`: `100x` realtime batch verifier outputting structured JSON reports + post-grind `.stl`.
  - `backend/src/machine_sim/drivers/smc606_bridge.py`: `SMC606_LiveBridgeDriver` (`Modbus TCP 502` + `Raw TCP 5000` @ `50 Hz`) feeding virtual `IN20_Probe`, `EL+`, `EL-` back to SoftPLC / hardware bench.
  - Frontend Visual Machine Builder mode (`3D Gizmo` link/joint origin editor, live save/export to `machine.json` / `URDF`).
- **Hard Exit Gate (M4):**
  1. Round-trip `URDF <-> machine.json` tests preserve topology, limits, and frames cleanly.
  2. Mock/SIL `SMC606-IEC` bridge executes full 10-step *Home -> C0 -> Probe -> 4-Flute Grind -> Retract* cycle with `IN20` latch feedback and `<= 2 ms/frame` core step latency.
  3. `HeadlessBatchRunner` logs full violation lists without halting early and exports post-grind `.stl`.
  4. `scripts/verify_gate.ps1 -Milestone M4` exits `0`.

---

## M5 — 7-Axis Electric Servo Pressbrake (`E01..E26`) & `.NET Pressbrake.Core` Telemetry

- **Scope:** Implement the full `6+1` axis All-Electric Servo Pressbrake (`Y1, Y2, X, R, Z1, Z2, CROWN`) machine package and simulation plugins under the frozen `v1.1` contracts, supporting both Standalone 8-Phase Cycle Prediction and Live `TelemetryFrame` ingestion from `.NET 10 Pressbrake.Core`, plus `?embed=true` integration for `Pressbrake.Hmi.Avalonia (1280x800)`.
- **Dependencies:** M2 `PASSED` (can run after M2 or sequentially after M4).
- **Key Artifacts:**
  - `machines/electric_servo_pressbrake_7axis/machine.json`: `world_up: "+Y"`, all 26 scene graph elements `E01..E26` across `GRP_01..GRP_06`, `dual_gantry_coupled` (`Y1/Y2`, `span_mm = 2150.0`, `tilt_sign = -1`, `0.30/1.00/1.50 mm` skew/tilt thresholds), `drivetrain_ratio` (`5:1` / `24:48` / `16 mm`, etc.), `linear_stretch` (`E10` bellows), `E24` top hood (`XRAY_GHOST`, `0.18`), `WithLinearScale` / `WithoutLinearScaleServoOaOb` & `aopdLaserGuardInstalled` visibility bindings.
  - `backend/src/machine_sim/plugins/pressbrake_bending.py`: Standalone 8-phase S-curve cycle predictor (`Preparing -> Positioning -> FastApproach -> MuteTransition -> Bending -> Dwell -> Decompression -> Returning -> Completed`), `E22` articulated sheet-metal flange folding + cylindrical bend hinge $R_i \approx 0.16 \cdot V$, `Y_punch_tip` depth equation, and `E01..E26` collision/guard matrix (`±0.05 mm` punch-tip contact exception, `ADVISORY` backgauge wing retract warning, `AOPD` laser `GUARD_TRIP`).
  - `backend/src/machine_sim/drivers/pressbrake_telemetry.py`: `.NET Pressbrake.Core` `TelemetryFrame` (`25-60 Hz`), `MachineDriveConfigDto`, `MachineCalibrationLimitsDto`, `PartProgramDto`, `PunchDto`, `DieDto` adapters.
  - Frontend Pressbrake UX: 5 camera presets (`ISO_FRONT_RIGHT`, `FRONT_OPERATOR`, `SIDE_THROAT_CUTAWAY`, `REAR_BACKGAUGE`, `TOP_DRIVETRAIN`), `SOLID`/`XRAY_GHOST`/`HIDDEN` toggles, `AOPD` beam field toggle, and `?embed=true` `postMessage` bridge for `Pressbrake.Hmi.Avalonia`.
- **Hard Exit Gate (M5):**
  1. Pressbrake `machine.json` validates against `machine-manifest.v1.1.schema.json`.
  2. `uv run pytest` passes 8-phase S-curve kinematics, `Y1/Y2` skew warning (`> 0.30 mm`) and `SMC606_Y1_Y2_SKEW_FAULT` trip (`> 1.00 mm`), drivetrain pulley/screw ratios, `E10` `linear_stretch`, `E22` articulated folding, `TelemetryFrame` replay, and all mandatory `E01..E26` collision & `AOPD` guard tests.
  3. `npm run build` passes and `?embed=true` renders at `1280x800` with all 5 camera presets and `SOLID`/`XRAY_GHOST`/`HIDDEN` modes.
  4. `scripts/verify_gate.ps1 -Milestone M5` exits `0`.

---

## M6 — Multi-Machine Expansion: Fiber Laser Tube & 5-DOF 3P2R Robots

- **Scope:** Prove platform generality by adding 3 new machine packages and process plugins onto the unmodified Headless Core: Fiber Laser Tube cutter, 5-DOF 3P2R Arc Welding robot, and 5-DOF 3P2R Spray Painting robot.
- **Dependencies:** M4 `PASSED`.
- **Key Artifacts:**
  - `machines/laser_tube/machine.json` (dual synchronized chuck `J_A2` mimicking `J_A1`) + `backend/src/machine_sim/plugins/laser_tube.py` (raycast kerf along torch axis, opposite-wall perforation check, `0.001 mm` capacitive height -> PLC `ENC5`).
  - `machines/welder_3p2r/machine.json` + `backend/src/machine_sim/plugins/arc_welding_3p2r.py` (swept 3D weld bead along `TCP` when `DO_ArcStart = TRUE`, width scaled by `Weave` amplitude / inverse `v_tcp`, torch tilt cone, `R ±270°` cable-twist warning).
  - `machines/painter_3p2r/machine.json` + `backend/src/machine_sim/plugins/spray_painting_3p2r.py` (elliptical cone raycast + per-vertex thickness accumulation `Δh_v (um)` heatmap for under-spray / run-sag detection).
- **Hard Exit Gate (M6):**
  1. All 3 machine packages validate under `v1.1` manifest schema and load with **zero changes** to `backend/src/machine_sim/core/`.
  2. `uv run pytest` verifies Laser kerf & `ENC5` (`0.001 mm`), Weld bead & `R ±270°` twist alert, and Spray thickness heatmap accumulation.
  3. `npm run build` passes and `scripts/verify_gate.ps1 -Milestone M6` exits `0`.

---

## Phase 2 Expansion (Inspired by `MachineSimulation.DX` / `MachineEditor`)

### M7 — CAM-Grade CAD Machine Builder (`STL/STEP/GLB`) & Portable `.msim` Archive
- **Scope:** Enable end-to-end authoring of custom industrial machines from user-uploaded `.stl`, `.step`/`.stp`, `.glb`, and `.obj` CAD assemblies on the unmodified Headless Core `v1.1`, plus single-file `.msim` portable archive import/export.
- **Key Artifacts:**
  - `backend/src/machine_sim/builder/{cad_importer.py, assembly_ops.py, package_archive.py}` + Builder REST endpoints in `server/app.py`.
  - `frontend/src/utils/cadBuilderHelpers.ts`, `frontend/src/components/BuilderViewportAids3D.tsx`, and upgraded `MachineBuilderPanel.tsx` (New/Clone machine, multi-file CAD upload with unit normalization & BBox readout, Link/Joint add/remove/reparent, `Pivot-Only` zero-jump CAD assembly alignment, 3D joint axis arrows, surface point picker, 2-point 3D distance ruler, `ToolHolder`/`WorkpieceHolder` mount authoring, and `.msim` export/import).
- **Hard Exit Gate (M7):** `scripts/verify_gate.ps1 -Milestone M7` exits `0` with `core/` 100% unmodified.

### M8 — Multi-Dialect G-Code / ISO -> `MachineSteps` Engine & Decoupled Tool Library (`ToolSet`/`Tooling`)
- **Scope:** Compile `.nc`/`.iso` G-code into neutral `MachineSteps` (`LinearRapid`, `LinearCut`, `ArcCut`, `ToolChange`, `Spindle`, `Pneumatic2Pos`, `ProbeMove`), synchronized G-code line debugger, and decoupled `ToolSet` / `Tooling` management.

### M9 — Live PLC/CNC Variable Mapper (`ConfigEditor`) & 1-Click Single-Port Launcher
- **Scope:** Declarative UI mapping between `SMC606-IEC` Modbus/TCP registers and machine joint/sensor IDs + single-port FastAPI static bundle launcher (`start_studio.ps1`).

### M10 — Internal Git Baseline (`v1.1.0-hardened`) & Closed-Loop Grinder CAM Certification Gate
- **Scope:** Initialize clean internal Git repository inside `machine_sim_studio/` tagged `v1.1.0-hardened` (`4534a66`), synchronize `resources/tool_library/*.json` (`2/3/4+` equal & unequal `C` flute pitch + `C0` datum) and `resources/wheel_library/*.json` (`1A1`, `12V9`, `11V9` with wear compensation) strictly read-only, and deliver the automated closed-loop pre-release certification gate (`Probe LTC0 / IN20 < 0.1 um & Touch-Off G54 -> Swept 3D Boolean Grinding -> Multi-Flute 2D Slice Metrology -> Collision, Heel-Drag & Overtravel Gate`) before authorizing any `.nc` program for `SMC604/606` (`allow_live_hardware = False`).
- **Key Artifacts:**
  - `backend/src/machine_sim/certification/{workspace_catalog.py, grinder_cert_gate.py, cli.py}` + `scripts/certify_cam.ps1` + FastAPI endpoints (`GET /api/grinder/workspace-library`, `POST /api/machines/{id}/certification/run`, `GET /api/machines/{id}/certification/latest/{json|markdown|stl}`).
  - `frontend/src/utils/certificationHelpers.ts`, `frontend/tests/m10CertificationUx.test.ts`, and quick-run certification UX in `GcodeDebuggerPanel.tsx`, `MetrologyPanel.tsx`, and `App.tsx` (`Flute 1..Z` slice switcher + `.cert.json`/`.cert.md`/`_ground.stl` exports).
- **Hard Exit Gate (M10):** `scripts/verify_gate.ps1 -Milestone All -CheckGitCleanOutsideStudio` exits `0` with `core/` & frozen `v1.1` contracts 100% unmodified and `2,483` workspace files outside `machine_sim_studio/` 100% untouched.

### M11 — Parametric End-Face Grinder CAM Synthesizer & `SMC604/606` Closed-Loop SIL Verification
- **Scope:** Synthesize collision-free, nicking-free multi-pass (`Rough -> Finish -> Spark-Out`) end-face relief CAM programs (`.nc`) and `SMC604/606` motion/probe segment tables (`.smc606.json`, unwrapped `C` deg + `XYZ` mm, exact `T-profile` per-axis velocity/accel/pulse caps, zero mixed `mm/deg` norm, `latch_mode="single_shot_in20"`) across `Ø4–20 mm` `2/3/4+` equal & unequal-pitch end mills and wear-compensated `12V9`/`11V9`/`1A1` wheels on both `mr_ae20_4axis_grinder` (4-axis) and `custom_5axis_xyzbc_grinder` (5-axis), verified automatically through `run_grinder_cam_certification` (`PASS`) and loopback `127.0.0.1` SoftPLC SIL (`allow_live_hardware=False`).
- **Key Artifacts:**
  - `backend/src/machine_sim/cam/{endface_synthesizer.py, smc606_sil_runner.py}` + `POST /api/machines/{id}/cam/synthesize-endface` + `GET /api/machines/{id}/cam/latest/{nc|smc606|json|markdown|stl}`.
  - `frontend/tests/m11CamSynthesizerUx.test.ts` + 1-click **`Synthesize & Certify CAM (PASS)`** UX in `GcodeDebuggerPanel.tsx`, `MetrologyPanel.tsx`, and `App.tsx` (`?embed=true` 100% preserved).
- **Hard Exit Gate (M11):** `scripts/verify_gate.ps1 -Milestone All -CheckGitCleanOutsideStudio` exits `0` with `v1.1.0-hardened` (`4534a66`), `core/`, and `2,483` outside-studio workspace files 100% untouched.

### M12 — `SMC604/606-BAS` Stand-Alone BASIC (`ReviewOnly=1`) Post-Processor, HMI Handshake Simulator & `F01..C01` SIL Bench Qualification Harness
- **Scope:** Compile certified `PASS` `Smc606MotionPlan` programs into stand-alone `SMC604-BAS / SMC606-BAS` (`ReviewOnly=1`) `.bas` source packages and Protocol v1 `.hmi_recipe.json` payloads verified statically against all `1,014` PE SDK export symbols (`docs/evidence/smc600-sdk-exports.json`, read-only), simulate the full `HMI <-> SMC600` Protocol v1 state machine (`REG0/REG1`, removed Command `4`, `IEEE20..36`, `REG200->REG201`, `REG202 0..5`, `REG203 0/1001..1006`, `REG204=1`, `REG208`, `IEEE50..56`, `BIT0`, `1 outstanding request`, reconnect safety) over `127.0.0.1` loopback Modbus TCP, and execute all 9 bench scenarios (`F01..F05`, `L01..L02`, `H01`, `C01` -> `SIL_SIMULATED_PASS`, `hardware_connected: false`) without touching `docs/evidence/smc604-606-bench-status.json`.
- **Key Artifacts:**
  - `backend/src/machine_sim/cam/{smc600_basic_post.py, smc600_bench_sil.py}` + `POST /api/machines/{id}/cam/export-smc600-package` + `GET /api/machines/{id}/cam/latest/{bas|hmi_recipe|bench_sil_json|bench_sil_md}`.
  - `frontend/tests/m12Smc600ExportUx.test.ts` + 1-click `.bas`, `.hmi_recipe.json`, `.bench_sil.md`, `.bench_sil.json` export UX in `MetrologyPanel.tsx` & `GcodeDebuggerPanel.tsx` (`?embed=true` 100% preserved).
- **Hard Exit Gate (M12):** `scripts/verify_gate.ps1 -Milestone All -CheckGitCleanOutsideStudio` exits `0` with `v1.1.0-hardened` (`4534a66`), `core/`, and `2,483` outside-studio workspace files 100% untouched.

### M13 — Parametric Helical Peripheral OD Relief & End-Gash CAM (`XYZ+C`), Transverse Radial 2D Metrology & `SMC604/606` Time-Explicit `PVT` (`ReviewOnly=1`) Post-Processor
- **Scope:** Synthesize collision-free, gouge-free coordinated `XYZ+C` helical peripheral OD primary/secondary relief and end-gash cycles (`ΔC = 360° * ΔZ_tool * tan(helix_angle) / (π * D_eff)`, strictly monotonic unwrapped `C`, optional unified `Complete Regrind Cycle` combining `M11` End-Face) across `Ø4–20 mm`, `helix_angle_deg = 25°..45°`, equal & `[0, 85, 180, 265]+C0` unequal flutes, and worn `1A1`/`11V9`/`12V9` wheels on both `mr_ae20_4axis_grinder` (4-axis) and `custom_5axis_xyzbc_grinder` (5-axis); verify multi-height transverse radial 2D cross-section metrology (`OD`, `core_diameter_mm`, `od_primary_clearance_deg`, `od_secondary_clearance_deg`, `od_land_width_mm`, `undercut/overcut`, watertight 2-manifold STL) and `127.0.0.1` loopback SoftPLC SIL (`allow_live_hardware=False`); and resolve `spec-smc604-606-feed-latch-bench` §2.2 via common-timebase `SMCPvtTableUnit` + `SMCPvtMove` (`ReviewOnly=1`) `.pvt.json` + `.bas` post-processing verified against all `1,014` PE SDK exports with `overshoot == 0.0` and firmware feed-metric invariance.
- **Key Artifacts:**
  - `backend/src/machine_sim/cam/{helical_flute_synthesizer.py, smc600_pvt_post.py}` + `inspect_radial_cross_section` in `grinding_subtractive.py` + radial slice gate in `grinder_cert_gate.py` / `smc606_sil_runner.py` + `POST /api/machines/{id}/cam/synthesize-helical-regrind` + `GET /api/machines/{id}/cam/latest/pvt`.
  - `frontend/tests/m13HelicalPvtAndRadialUx.test.ts` + 1-click `End-Face Slice` <-> `Radial OD Slice` switcher and `.pvt.json` / `.bas` (`ReviewOnly=1`) export UX in `MetrologyPanel.tsx`, `GcodeDebuggerPanel.tsx`, and `App.tsx` (`?embed=true` 100% preserved).
- **Hard Exit Gate (M13):** `scripts/verify_gate.ps1 -Milestone All -CheckGitCleanOutsideStudio` exits `0` with `v1.1.0-hardened` (`4534a66`), `core/`, and `2,483` outside-studio workspace files 100% untouched.

### M14 — Parametric 5-Axis Ball-Nose & Corner-Radius (`Toroidal`) Swept-Envelope CAM (`XYZ+B+C`), Meridional Profile Metrology & `SMC606` Multi-Axis `PVT` Bench SIL (`ReviewOnly=1`)
- **Scope:** Synthesize collision-free, gouge-free simultaneous 5-axis `XYZ+B+C` swept-envelope grinding cycles (`motion_domain="xyz_b_c_swept"`, strictly monotonic unwrapped `C`, `C1` tangent-continuous nose-to-helix transition with `blend gouge = 0`) for **Ball-Nose Primary/Secondary Relief + Ball Gash** (`Ø4–20 mm`, `R_ball = D_eff / 2 = 2..10 mm`) and **Corner-Radius (`Toroidal`) Complete Regrind** (`R_corner = 0.5..4.0 mm`) on `custom_5axis_xyzbc_grinder`, plus safe 4-axis degenerate **`corner_chamfer`** mode and explicit `ValueError` rejection of spherical/toroidal interpolation on machines lacking rotary axis `B` (`mr_ae20_4axis_grinder`), across `2/3/4+` equal & `[0, 85, 180, 265]+C0` unequal flutes, worn `1A1`/`11V9`/`12V9` wheels, multi-pass `Rough -> Finish -> Spark-Out`, and `LTC0/IN20` (`single_shot_in20`) probing; extend `GrindingSubtractivePlugin` (`slice_mode="ball_meridional"`), `grinder_cert_gate.py`, and `smc606_sil_runner.py` (`127.0.0.1`, `allow_live_hardware=False`) to certify `measured_nose_radius_mm`, `nose_profile_max_dev_mm`, `ball_primary_clearance_deg`, `ball_secondary_clearance_deg`, `ball_land_width_mm`, `center_gouge_detected == False`, `blend_gouge_detected == False`, and watertight 2-manifold STL output across all `1..Z` flutes; and extend `smc600_pvt_post.py` (`SMCPvtTableUnit` + `SMCPvtMove` across all 5 axes `X,Y,Z,C,B`, `1,014` PE SDK symbols + BASIC arity audit, `overshoot == 0.0`, firmware feed-metric invariance, `ReviewOnly=1`) and `smc600_bench_sil.py` (`run_smc600_pvt_bench_sil` qualifying 4-axis `XYZ+C` and 5-axis `XYZ+B+C` `PVT` programs over `127.0.0.1` Protocol v1 -> `SIL_SIMULATED_PASS` without touching `docs/evidence/smc604-606-bench-status.json`).
- **Key Artifacts:**
  - `backend/src/machine_sim/cam/{ballnose_5axis_synthesizer.py, smc600_pvt_post.py, smc600_bench_sil.py}` + `inspect_ball_nose_metrology` in `grinding_subtractive.py` + `ball_nose_results` gate in `grinder_cert_gate.py` / `smc606_sil_runner.py` + `POST /api/machines/{id}/cam/synthesize-ballnose-5axis`.
  - `frontend/tests/m14Ballnose5AxisAndMeridionalUx.test.ts` + 1-click `End-Face` <-> `Radial OD` <-> `Ball/Corner Profile` switcher and 5-axis Ball-Nose / Toroidal / Corner-Chamfer synthesis UX in `GcodeDebuggerPanel.tsx`, `MetrologyPanel.tsx`, and `App.tsx` (`?embed=true` 100% preserved).
- **Hard Exit Gate (M14):** `scripts/verify_gate.ps1 -Milestone All -CheckGitCleanOutsideStudio` exits `0` with `v1.1.0-hardened` (`4534a66`), `core/`, and `2,483` outside-studio workspace files 100% untouched.

### M15 — Parametric Fluting-from-Solid & Core-Taper Gullet CAM (`1A1`/`11V9`/`12V9` Rake & Chip-Flute), Radial Rake / Core-Taper Metrology & Multi-Wheel Complete Tool Manufacturing (`ReviewOnly=1`)
- **Scope:** Synthesize collision-free, gouge-free helical chip-flute grinding directly from solid cylindrical blanks (`Fluting-from-Solid`) across `Ø4–20 mm`, `target_radial_rake_deg = -5°..+18°`, axial core-taper schedules (`core_diameter_start_mm -> core_diameter_end_mm` / `core_taper_deg`), right/left-hand helix, `2..5+` equal & `[0, 85, 180, 265]+C0` / `[0, 68, 142, 214, 288]` unequal flutes (strictly monotonic unwrapped `C`), wear-compensated `1A1`/`11V9`/`12V9` wheels, multi-pass `Rough -> Finish -> Spark-Out`, and `LTC0/IN20` (`single_shot_in20`) probing on both `custom_5axis_xyzbc_grinder` (5-axis `XY+B+C / Z`) and `mr_ae20_4axis_grinder` (4-axis `XY+C / Z` via non-destructive in-memory wheelhead swivel setup with WebSocket session persistence/reset, plus explicit coaxial `ValueError` guard); orchestrate unified **Multi-Wheel Complete Tool Manufacturing (`complete_tool_multiwheel`)** (`Blank -> Probe -> T1 Fluting-from-Solid -> M5 Safe Swap Station -> T2 M6 -> T2 Helical OD + Flat End-Face / Corner-Radius / Ball-Nose / Corner-Chamfer`); extend `GrindingSubtractivePlugin` (`slice_mode="flute_gullet"`), `grinder_cert_gate.py`, and `smc606_sil_runner.py` (`127.0.0.1`, `allow_live_hardware=False`) to measure and certify `measured_radial_rake_deg`, `measured_core_diameter_mm`, `core_taper_pass == True`, `gullet_area_mm2`, `total_chip_space_area_mm2`, `web_thickness_ratio`, `open_core_defect == False`, `rake_hook_overcut == False`, `adjacent_flank_gouged == False`, `tool_change_retract_safe == True`, and watertight 2-manifold STL output; and extend `smc600_pvt_post.py` (mandatory `StepKind=5` safe wheel-change station barrier, `1,014` PE SDK symbols + BASIC arity audit, `overshoot == 0.0`, `ReviewOnly=1`), `smc600_bench_sil.py` (`mode_reg0=5` wheel-swap barrier + `SIL_SIMULATED_PASS` on `127.0.0.1` without touching `docs/evidence/smc604-606-bench-status.json`), FastAPI (`POST /api/machines/{id}/cam/synthesize-fluting-from-solid`), and Studio UX (`GcodeDebuggerPanel.tsx`, `MetrologyPanel.tsx`, `App.tsx`).
- **Key Artifacts:**
  - `backend/src/machine_sim/cam/{fluting_from_solid_synthesizer.py, ballnose_5axis_synthesizer.py, smc600_pvt_post.py, smc600_bench_sil.py, smc606_sil_runner.py}` + `slice_mode="flute_gullet"` & Green's-theorem sector gullet metrology in `grinding_subtractive.py` + multi-wheel cumulative certification & axial `core_taper_pass` gate in `grinder_cert_gate.py` + `POST /api/machines/{id}/cam/synthesize-fluting-from-solid`.
  - `frontend/tests/m15FlutingFromSolidAndMultiWheelUx.test.ts` + 1-click `Gullet/Rake` slice switcher (`Radial Rake (°)`, `Core Ø / Taper`, `Gullet Area (mm²)`) and Multi-Wheel Complete Tool synthesis UX (`flat_end`, `ball_nose`, `corner_radius`, `corner_chamfer`) in `GcodeDebuggerPanel.tsx`, `MetrologyPanel.tsx`, and `App.tsx` (`?embed=true` 100% preserved).
- **Hard Exit Gate (M15):** `scripts/verify_gate.ps1 -Milestone All -CheckGitCleanOutsideStudio` exits `0` (`430/430`, `200/200 pytest`, `80/80` FE tests) with `v1.1.0-hardened` (`4534a66`), `core/`, and `2,483` outside-studio workspace files 100% untouched.

### M16 — Verified Real `MR-AE20` Dual-Wheel `Y`-Spindle Digital Twin, Closed-Loop 2-Station `Z`-Mounted Probing (`X0 + 5-Step C0`) & `Gash -> Secondary -> Primary` CAM + `SMC604-BAS` (`ReviewOnly=1`)
- **Scope:** Deliver the hardware-faithful 4-axis branched `XY+C / Z` digital twin (`machines/mr_ae20_dualwheel_grinder/{machine.json, sample_cycle.json}`, preserving `mr_ae20_4axis_grinder` 100% unmodified) carrying a transverse `Y`-spindle **Coaxial Dual-Wheel Pack** (`revolved_profile`: Wheel #1 outer `+Y` sharp `12V9`/`1V1` gashing dish + `4.5 mm` spacer + Wheel #2 inner `-Y` `1A1` straight cylindrical OD wheel) and **Dual-Station `Z`-Mounted Tool Setter** (`LTC0_AXIAL_SETTER` `IN20` + `LTC1_ROTARY_SETTER` `IN21`); implement closed-loop 2-station probing (`mr_ae20_probing.py`) recovering `measured_stickout_mm` (`<= 2 µm`) and `c0_datum_deg` / `flute_c_angles_deg` (`<= 0.05°`, compensating `ΔC_helix = 360° * ΔX_depth * tan(β) / (π * D_eff)` and `arcsin(ΔZ_pad / R_tool)`) across `Ø4–20 mm` `2/3/4` equal & unequal flutes under `±1.5 mm` stickout & random `0°..360°` mounting with mandatory `+Z` lift before `-X` retract; synthesize single-setup `Phase 1 Probe -> Phase 2A End-Face Gash (Wheel #1 +Y) -> Phase 2B Secondary Clearance (Wheel #2 -Y Low-Z) -> Phase 2C Primary Clearance (Wheel #2 -Y Mid-Z)` CAM (`mr_ae20_dualwheel_synthesizer.py`) with exact Secant Midpoint Compensation, `y_inner_edge >= 0` (`+X` plunge vs coordinated `Y`-step on `Ø16–20 mm`), and independent `wheel1_wear_mm` / `wheel2_wear_mm` / `wheel2_width_mm` / `setter_offset_xyz_mm` certified `PASS` via `grinder_cert_gate.py` & `127.0.0.1` SIL; and extend `smc600_basic_post.py` + `smc600_bench_sil.py` (`SMC604-BAS` `ReviewOnly=1` sequential `X + C` latch with independent per-step arm/disarm, zero mixed latch families, compile-time & runtime `+Z` lift guard, dynamic `DatumOffsetX/C`, `1,014` SDK symbols + BASIC arities, `9/9 SIL_SIMULATED_PASS`), FastAPI (`POST /api/machines/{id}/cam/synthesize-mr-ae20-dualwheel`), and Studio UX (`GcodeDebuggerPanel.tsx`, `MetrologyPanel.tsx`, `App.tsx`, `?embed=true` 100% preserved).
- **Key Artifacts:**
  - `machines/mr_ae20_dualwheel_grinder/{machine.json, sample_cycle.json}` + `backend/src/machine_sim/cam/{mr_ae20_probing.py, mr_ae20_dualwheel_synthesizer.py, smc600_basic_post.py, smc600_bench_sil.py}` + `POST /api/machines/{id}/cam/synthesize-mr-ae20-dualwheel`.
  - `frontend/tests/m16MrAe20DualWheelUx.test.ts` + Dual-Wheel mounting (`ΔX / Random C0`) & wear (`Wheel #1 / Wheel #2`) synthesis and `Latched X0 / Recovered C1..CZ` + `Gash + Secondary + Primary` readout UX in `GcodeDebuggerPanel.tsx`, `MetrologyPanel.tsx`, and `App.tsx`.
- **Hard Exit Gate (M16):** `scripts/verify_gate.ps1 -Milestone All -CheckGitCleanOutsideStudio` exits `0` (`448/448`, `229/229 pytest`, `83/83` FE tests) with `v1.1.0-hardened` (`4534a66`), `core/`, `mr_ae20_4axis_grinder/machine.json`, and `2,483` outside-studio workspace files 100% untouched.

### M17 — Complete Single-Setup Real `MR-AE20` Helical Peripheral OD Relief, 4-Axis Corner-Chamfer, All-Flute Runout/Integrity Probing & Unified Dual-Latch `XYZ+C PVT` (`SMC604-BAS`, `ReviewOnly=1`)
- **Scope:** Upgrade `mr_ae20_probing.py` with full `1..Z` all-flute integrity verification (`verify_all_flutes_integrity=True`: `360°` rotary flute-count scan + `12 o'clock` radial apex touch-off measuring `radial_runout_est_mm` and `max_flute_pitch_residual_deg`, safely rejecting wrong mounted flute count or deeply chipped cutting edges before grinding) and post-dressing coaxial dual-wheel calibration (`DualWheelDressingCalibration` + `c_spindle_er32` clearance guard); extend `mr_ae20_dualwheel_synthesizer.py` on `mr_ae20_dualwheel_grinder` with 3 cycle modes (`endface_only`, `helical_od_only`, `complete_single_setup_regrind`: `2-Station Probe X0+C0 -> Wheel #1 End-Face Gash -> Wheel #2 Helical OD Sec+Prim -> Wheel #2 End-Face Sec+Prim -> optional 4-Axis Corner-Chamfer`) across `Ø4–20 mm`, `β = ±(25°..42°)`, `2/3/4` equal & `[0, 85, 180, 265]` unequal flutes, certified `PASS` simultaneously across End-Face 2D Slice Metrology and Multi-Height Transverse Radial 2D Slice Metrology + `127.0.0.1` loopback SIL; and extend `smc600_pvt_post.py` + `smc600_bench_sil.py` (`SMC604-BAS` `ReviewOnly=1` combining sequential `IN20` + `IN21` single-shot latches, `+Z` lift lock, `MaxRotOvertravelDeg`, and `DatumOffsetX/C` with `SMCPvtTableUnit` + `SMCPvtMove`, `overshoot == 0.0`, `1,014` SDK symbols, `11/11 SIL_SIMULATED_PASS`), FastAPI, and Studio UX (`?embed=true` 100% preserved).
- **Key Artifacts:**
  - `docs/plans/M17-REAL-MR-AE20-COMPLETE-REGRIND-HELICAL-OD-AND-PVT-PLAN.md` + `backend/src/machine_sim/cam/{mr_ae20_probing.py, mr_ae20_dualwheel_synthesizer.py, smc600_pvt_post.py, smc600_bench_sil.py}` + `backend/tests/test_m17_real_mr_ae20_complete_regrind_helical_od_and_pvt.py`.
  - `frontend/tests/m17MrAe20CompleteRegrindPvtUx.test.ts` + MR-AE20 3-mode selector (`End-Face Only` / `Helical OD` / `Complete Regrind + Corner-Chamfer`), `End-Face <-> Radial OD` switching, and `.pvt.json` / `.bas` (`ReviewOnly=1`) export UX in `GcodeDebuggerPanel.tsx`, `MetrologyPanel.tsx`, and `App.tsx`.
- **Hard Exit Gate (M17):** `scripts/verify_gate.ps1 -Milestone All -CheckGitCleanOutsideStudio` exits `0` (`465/465`, `258/258 pytest`, `86/86` FE tests) with `v1.1.0-hardened` (`4534a66`), `core/`, `mr_ae20_4axis_grinder/machine.json`, and `2,483` outside-studio workspace files 100% untouched.

### M18 — Configurable Multi-Machine Shop-Floor Operator Touch HMI (`VI/EN` + `PIN` + `HMI Configurator` + `Lite 2D/3D Responsive`), `Modbus/IEEE` Register Map Export & `SMC604/606` Dry-Run Air-Cut / I/O Commissioning Pack (`ReviewOnly=1`)
- **Scope:** Deliver the centralized `OperatorHmiProfile` schema & store (`backend/src/machine_sim/hmi/`, zero edits to `machines/*/machine.json`) with bilingual `{label_vi, label_en}` (default `vi`), quick touch presets (`Ø4..20 mm` on `MR-AE20`), typed parameter groups (`number`/`select`/`boolean`, `min/max/step/unit`, `requires_pin`, non-overlapping `IEEE_FLOAT32`/`INT32`/`COIL` `modbus_register` guarded against reserved `SMC604/606` ranges), touch `jog_config`, SHA-256 `engineer_pin_sha256` (`hmac.compare_digest`), and `7/7` built-in machine profiles (deep `100%` `mr_ae20_dualwheel_grinder` with `Ø4..20 mm` presets, `2/3/4` equal & unequal flutes, 3 regrind modes, and `panme` micrometer Dual-Wheel #1/#2 + `spacer` linked to `DualWheelDressingCalibration`, `c_spindle_er32` clearance audit, and `M17` CAM/PVT synthesis, plus full profiles for `mr_ae20_4axis_grinder`, `custom_5axis_xyzbc_grinder`, `electric_servo_pressbrake_7axis`, `laser_tube`, `welder_3p2r`, `painter_3p2r`); auto-export `1:1` Weintek (`4x_`/`0x_`) & MCGS (`4xxxxx`/`0xxxxx`) Modbus & IEEE-754 Register Maps to `.json`/`.csv`/`.md`; compile 3D-verified **Safe Air-Cut Dry-Run** packages (`compile_air_cut_dry_run`: `air_cut_z_offset_mm >= +15 mm` / `air_cut_x_retract_mm`, `force_spindle_off=True`, disarmed probes, mandatory post-offset soft-limit validation across all axes, `0` collisions with workpiece/collet/setter across 3D, `.nc`, `SMC604/606-BAS`, and `PVT`, `ReviewOnly=1`, `allow_live_hardware=False`) and **Cabinet Wiring & Sensor Polarity Self-Test Packs** (`generate_smc600_commissioning_pack`: stand-alone `SMC604/606-BAS` `.bas` verified against `1,014` SDK symbols + BASIC arities + `127.0.0.1` `SIL_SIMULATED_PASS` checking `IN20`/`IN21` idle/tap/stuck/inverted `NO/NC` polarity + sequential `+1.0 mm` / `+5.0°` axis jog & exact return + `.md`/`.json` checklists without touching `docs/evidence/smc604-606-bench-status.json`); and ship the responsive 4-tab **`Operator HMI`** (`?mode=operator&machine=...`, landscape split & `768×1366` portrait stack, `VI <-> EN`, zero-WebGL `Lite 2D DRO Mode`, `PIN`-gated `HMI Configurator`, `?embed=true` 100% preserved).
- **Key Artifacts:**
  - `docs/plans/M18-CONFIGURABLE-OPERATOR-TOUCH-HMI-AND-SMC600-COMMISSIONING-PLAN.md` + `backend/src/machine_sim/hmi/{pin_auth.py, schema.py, default_profiles.py, register_map_exporter.py, air_cut.py, commissioning_pack.py, api_routes.py}` + `backend/tests/test_m18_operator_hmi_aircut_and_commissioning.py`.
  - `frontend/src/utils/operatorHmiHelpers.ts`, `frontend/src/components/{OperatorDroAndViewport.tsx, OperatorConfiguratorTab.tsx, OperatorHmiView.tsx}`, `frontend/tests/m18OperatorTouchHmiAndConfiguratorUx.test.ts`, and 3-way `Operator HMI | Simulation | Machine Builder` mode bar in `App.tsx`.
- **Hard Exit Gate (M18):** `scripts/verify_gate.ps1 -Milestone All -CheckGitCleanOutsideStudio` exits `0` (`489/489`, `266/266 pytest`, `91/91` FE tests) with `v1.1.0-hardened` (`4534a66`), `core/`, `mr_ae20_4axis_grinder/machine.json`, and `2,483` outside-studio workspace files 100% untouched.

### M19 — Hardware-Faithful `MR-AE20` Motor-Top 2-Station Probe 3D Geometry, 6-Step Real End-Mill Grinding Workflow (`Probe1 -> Z=0 Face-Off -> Re-Probe1 -> Probe2 Flute -> Gash -> Dual-Relief` across `2..6` Flutes) & HMI Probe Home/Speed Calibration (`ReviewOnly=1`)
- **Scope:** Align the 3D mechanical geometry and default operator `(-X, +Y, +Z)` camera of `mr_ae20_dualwheel_grinder` 1:1 with the physical `MR-AE20` machine (`grinding.mp4` reference): compact `z_slide_head` (`z_local_max = +36.0 mm`), compact `y_saddle`/`x_table` (`X_max < +12.0 mm`), `J_Z.limits = [-65.0, +77.5]` (`0` `CRITICAL` cross-slide collisions at `q_Z = -46..-55 mm` across `stickout = 18..58 mm`), and motor-top notched `setter_housing` (`Y < 0`) carrying horizontal carbide blade `ltc1_rotary_setter` (`IN21`, `Y = -39.0 mm`, `z_bottom = +45.0 mm`) and cylindrical button `ltc0_axial_setter` (`IN20`, `Ø9.0 mm`, `Y = -68.0 mm`, `z_center = +45.8 mm`) in left-to-right operator order `Wheel #1 -> Wheel #2 -> ltc1 -> ltc0`; implement the closed-loop 6-step physical workflow (`Step 1 Probe 1 Pass 1 IN20` with rapid premature-contact & max-search guards -> `Step 2 Op 1 Flat End-Face Squaring` on Wheel `#2` at `q_Z = 0.0 mm` + `C+360°` + automatic 2nd `Y` step when `R_tool + 0.5 > W_wheel2` -> `Step 3 M5 Re-Probe 1 IN20` directly on dynamically subtracted stock in `HeadlessBatchRunner` & `smc606_sil_runner.py` -> `Step 4 Probe 2 IN21` continuous unwrapped `+C` 5-step sequence with `c0_error_deg <= 0.05°` at `X0_squared` across `2, 3, 4, 5, 6` equal & unequal flutes -> `Step 5 Op 2 End-Face Gash` on Wheel `#1` at `q_Z > 0` -> `Step 6 Op 3A Secondary -> Op 3B Primary` on Wheel `#2` at `q_Z < 0` certified `PASS` at `reference_tip_z_mm = X0_squared` across `Ø4..20 mm`, with cumulative 2-latch `IN20` `DatumOffsetX` in `SMC604-BAS` BASIC/PVT `ReviewOnly=1` `1,014` SDK symbols & `127.0.0.1` `SIL_SIMULATED_PASS`); and upgrade `OperatorHmiProfile` (`default cycle_mode = "endface_only"`, `faceoff_stock_mm` `IEEE434`, `2..6` equal/unequal `flute_mode`, and PIN-locked Tab 3 `ae20_probe_origin_and_search` `IEEE436..448` wired to CAM synthesis & Weintek/MCGS Register Map exports).
- **Key Artifacts:**
  - `docs/plans/M19-HARDWARE-FAITHFUL-MR-AE20-3D-PROBES-AND-6STEP-WORKFLOW-PLAN.md` + `machines/mr_ae20_dualwheel_grinder/{machine.json, sample_cycle.json}` + `backend/src/machine_sim/cam/{mr_ae20_probing.py, mr_ae20_dualwheel_synthesizer.py, smc600_basic_post.py, smc600_pvt_post.py, smc600_bench_sil.py, smc606_sil_runner.py}` + `backend/src/machine_sim/drivers/headless_batch.py` + `backend/src/machine_sim/certification/grinder_cert_gate.py` + `backend/src/machine_sim/hmi/{default_profiles.py, air_cut.py}` + `backend/tests/test_m19_hardware_faithful_probes_6step_and_hmi.py`.
  - `frontend/src/utils/{viewportHelpers.ts, operatorHmiHelpers.ts}`, `frontend/src/components/MachineViewport3D.tsx`, `frontend/src/types/sim.ts`, and `frontend/tests/m19HardwareFaithful3dProbesAnd6StepHmi.test.ts`.
- **Hard Exit Gate (M19):** `scripts/verify_gate.ps1 -Milestone All -CheckGitCleanOutsideStudio` exits `0` (`513/513`, `286/286 pytest`, `95/95` FE tests) with `v1.1.0-hardened` (`4534a66`), `core/`, `mr_ae20_4axis_grinder/machine.json`, and `2,483` outside-studio workspace files 100% untouched.
