# Milestone M5 Implementation Plan — 7-Axis Electric Servo Pressbrake (`E01..E26`) & `.NET Pressbrake.Core` Telemetry

- **Author / Role:** Coordinator / Planner / Gatekeeper (`Carbon High`)
- **Assignee / Role:** Implementer Workers (`Neon XHigh`, 2 parallel workers with disjoint ownership)
- **Target Scope:** `Grinding_control/machine_sim_studio/{machines/electric_servo_pressbrake_7axis,backend,frontend}/`
- **Frozen Contract Baseline:** `machine_sim_studio/docs/contracts/` (`v1.1.0-frozen`)
- **Reference Specs:**
  - `simulation-handoff/01-CONTROL-ARCHITECTURE-FOR-SIMULATION.md`
  - `simulation-handoff/02-ELECTRIC-SERVO-PRESSBRAKE-MECHANICAL-3D-SPEC.md`
- **Methodology:** Strict TDD (`Red -> Green -> Refactor`)
- **Exit Gate Command:**
  ```powershell
  powershell -NoProfile -ExecutionPolicy Bypass -File ".\machine_sim_studio\scripts\verify_gate.ps1" -Milestone M5
  ```

---

## 1. Strict Scope & Safety Boundaries

1. **Allowed Write Scope:**
   - **Worker A (Backend + Pressbrake Package):** `machines/electric_servo_pressbrake_7axis/{machine.json,sample_program.json}`, `backend/src/machine_sim/plugins/pressbrake_bending.py`, `backend/src/machine_sim/drivers/pressbrake_telemetry.py`, `backend/src/machine_sim/server/app.py`, `backend/tests/test_pressbrake.py`, `backend/tests/test_server_api.py`.
   - **Worker B (Frontend Pressbrake UX):** `frontend/src/` and `frontend/tests/` ONLY.
2. **Forbidden Scope:**
   - Do **NOT** modify `backend/src/machine_sim/core/` (M1 core v1.1 already supports `+Y`, `dual_gantry_coupled`, `drivetrain_ratio`, `linear_stretch`, `extruded_profile`, `feature_flag`, 4-tier collisions!).
   - Do **NOT** modify `grinding_subtractive.py`, grinder machine packages, `docs/contracts/`, `scripts/verify_gate.ps1`, `docs/00..03`, or any file outside `machine_sim_studio/`.
   - Do **NOT** implement M6 artifacts (`laser_tube`, `welder_3p2r`, `painter_3p2r`).

---

## 2. Locked M5 Wire & Data Contracts (`wire-protocol.v1.1.schema.json` + `.md`)

1. **`POST /api/machines/{machine_id}/program`**
   - Accepts `{ "part": PartProgramDto, "punch": PunchDto, "die": DieDto, "drive"?: MachineDriveConfigDto, "calibration"?: MachineCalibrationLimitsDto }`.
   - Validates all DTOs against `Pressbrake.Contracts v1.2.0` camelCase schema, configures `PressbrakeBendingPlugin`, generates the full 8-phase S-curve cycle, and returns `{ "machine_id", "part_id", "total_frames", "phases", "estimated_cycle_s", "max_penetration_mm" }`.
2. **`POST /api/machines/{machine_id}/telemetry`**
   - Accepts a `TelemetryFrame` (`bootCounter`, `sequence`, `sourceMonoMs`, `clockQuality`, `cyclePhase`, `stoppedEvidence`, `pedal`, `safetyStoLatched`, `y1Y2SkewMm`, `activeFaultCodes`, `axes[]`), evaluates FK + `E22` folding + `E01..E26` collision/guard matrix, and returns exact `SimStateFrame` v1.1 (including `cycle_phase`, `pressbrake_state`, `workpiece_deform`, `link_scales`, `events`, `clearances`).
3. **`WS /ws/telemetry`**
   - Accepts streaming `TelemetryFrame` JSON messages (`25–60 Hz`) from `.NET Pressbrake.Core` (optional `machine_id` query param defaulting to `electric_servo_pressbrake_7axis`), updates the shared pressbrake telemetry state, replies with updated `SimStateFrame` v1.1, and broadcasts both `SimStateFrame` and throttled binary `0x01` `E22` mesh updates to active `/ws/sim` subscribers on that machine!
4. **`SimStateFrame` v1.1 Pressbrake Payload Fields (`wire-protocol.v1.1.schema.json`):**
   - `world_up: "+Y"`
   - `link_scales: { "E10_L_bellows": [1, sy_L, 1], "E10_R_bellows": [1, sy_R, 1] }`
   - `cycle_phase`: one of the 14 frozen `CyclePhase` enum values
   - `pressbrake_state`: `{ pedal, safety_sto_latched, y1_y2_skew_mm, aopd_blocked, crowning_mm, active_fault_codes }`
   - `workpiece_deform`: `{ hinge_angles_deg, bend_radius_mm, penetration_depth_mm, punch_tip_y_mm }`

---

## 3. Task Breakdown

### Task M5.1 — 7-Axis Pressbrake Package `machines/electric_servo_pressbrake_7axis/` (Worker A)
1. **`machine.json` (`v1.1`, validated by `MachineManifest` & `machine-manifest.v1.1.schema.json`):**
   - `world_up: "+Y"`, `machine_category: "pressbrake"`, `units: {"length": "mm", "angle": "deg"}`, `runtime_options: {"y_feedback_mode": "WithLinearScale", "aopd_laser_guard_installed": true, "default_camera_preset": "ISO_FRONT_RIGHT"}`.
   - Exact World Origin `O(0, 0, 0)`: `Z = 0` Left Bed End (`Z = 1250` Mid, `Z = 2500` Right Bed End), `X = 0` V-Die Centerline (`<0` Front Operator, `>0` Rear Backgauge `+X`), `Y = 0` Die Shoulder Top (`>0` UP `+R`/`Y1/Y2`, `Y_floor = -940 mm`).
   - **All 26 Scene Graph Elements `E01..E26`** across `GRP_01..GRP_06` with faithful industrial geometry & PBR colors (`02-ELECTRIC-SERVO-PRESSBRAKE-MECHANICAL-3D-SPEC.md` §4):
     - `GRP_01`: `E01_side_frame_L/R` (`extruded_profile` C-frame with `350 mm` throat, `#2C3238`, `SHELL_FRAME`), `E02_lower_bed` (`#262B30`, `SHELL_FRAME`), `E03_top_drive_bridge` (`#DCE2E8`, `SHELL_FRAME`), `E04_vertical_rails_L/R` (`#C2C9D1`), `E05_linear_scale_L/R` (`Z=225/2275`, `feature_flag: "LINEAR_SCALE_ENABLED"`), `E23_front_support_arms` (`TOOLING`), `E24_top_hood` (`SHELL_HOOD`, **`default_visibility: "XRAY_GHOST"`**, **`xray_alpha: 0.18`**), `E25_side_guards` (`SHELL_HOOD`, `XRAY_GHOST`, `0.15`), `E26_hmi_pendant_pedal` (`SHELL_FRAME`).
     - `GRP_02A/B`: `E06_L/R_servo_gearbox` (`X=+240`, `Z=175/2325`), `E07_L/R_driver_pulley_24T` (`drivetrain_ratio`: `5:1`, `24:48`, `16 mm`, `stage: "driver_pulley"`), `E07_L/R_timing_belt` (`stage: "belt_uv"`, `pulley_pitch_radius_mm: 61.1`), `E08_L/R_ballscrew_48T` (`stage: "screw"`, `Ø50 mm`, `16 mm` lead).
     - `GRP_03`: `J_RAM_Y1Y2` (`dual_gantry_coupled`, `primary_axis: "Y1"`, `secondary_axis: "Y2"`, `span_mm: 2150.0`, `pivot_offset_xyz: [0, 0, 1250]`, `translate_axis: [0, 1, 0]`, `tilt_axis: [1, 0, 0]`, **`tilt_sign: -1`**, `skew_warning_mm: 0.30`, `skew_trip_mm: 1.00`, `max_tilt_mm: 1.50`, `reference_mm: 350.0`, `limits: [-50.0, 360.0]`, `home: 83.0`) driving `E09_upper_ram` (`#E6ECF0`), `E11_scale_reader_L/R` (`feature_flag: "LINEAR_SCALE_ENABLED"`), `E12_aopd_laser_guard` (`SAFETY_GUARD`, `feature_flag: "AOPD_ENABLED"`, `#F0B429`), `E13_punch_clamps` (`#22262A`), `E14_upper_punch` (`extruded_profile`, height `120 mm`, tip at `Y_local = 0`, `#8E9CA8`); plus `E10_L_bellows` & `E10_R_bellows` (`linear_stretch` between `E03_top_drive_bridge` and `E09_upper_ram`, `stretch_axis: [0, 1, 0]`).
     - `GRP_04`: `E15_crowning_table` (`prismatic` `+Y`, `CROWN`, `[0.0, 5.0]`, `#2B3036`), `E16_lower_vdie` (`extruded_profile` V-die `V=24 mm`, `86°`, height `60 mm`, die shoulder top at `Y_world = 0.0`, `#7D8B99`).
     - `GRP_05`: `E17_bg_fixed_frame` -> `E18_bg_x_carriage` (`+X`, `[10, 650]`, `home: 100`) -> `E19_bg_r_beam` (`+Y`, `[0, 200]`, `home: 20`) -> `E20_bg_z1_finger` (`+Z`, `[50, 1200]`, `home: 550`) & `E21_bg_z2_finger` (`+Z`, `[1300, 2450]`, `home: 1950`).
     - `GRP_06`: `workpiece` mount at `[0, 0, 1250]` + `E22_sheet_metal` dynamic solid.
   - `axis_mapping`: `Y1`, `Y2`, `X`, `R`, `Z1`, `Z2`, `CROWN` (all 7 axes!).
2. **`sample_program.json`:** Default `TRAY-S235-3MM` (`PartProgramDto`, `PunchDto` `BIU-013`, `DieDto` `OZU-013`, `MachineDriveConfigDto`, `MachineCalibrationLimitsDto`) matching `01-CONTROL-ARCHITECTURE-FOR-SIMULATION.md` §6.1 & §6.3!

### Task M5.2 — `backend/src/machine_sim/plugins/pressbrake_bending.py` (Worker A, Strict TDD)
1. **8-Phase S-Curve Cycle Generator (`generate_8phase_cycle(...)`):**
   - Produces discrete frames covering `Preparing -> Positioning (safe X retract if needed) -> FastApproach (100 mm/s) -> MuteTransition (4.0 mm above sheet) -> Bending (<= 10 mm/s) -> Dwell (I2t <= 1500 ms) -> Decompression (0.60 mm @ 4.0 mm/s with springback) -> Returning (110 mm/s) -> Completed`.
   - Exact kinematic equations (`wire-protocol.v1.1.md` §4):
     - Open: $Y_{\text{punch\_tip}} = t + \text{OpeningMm}$
     - Pinch ($d = 0$): $Y_{\text{punch\_tip}} = +t$
     - Bending ($d > 0$): $Y_{\text{sheet\_outer\_apex}} = -d$, $Y_{\text{punch\_tip}} = -d + t / \max(0.15, \cos\theta_{\text{wing}})$, $\theta_{\text{wing}} = (180^\circ - \alpha(t))/2$, inner radius $R_i \approx 0.16 \cdot V$.
   - Handles `WithoutLinearScaleServoOaOb` elastic compliance deflection $\Delta y_{\text{deflect}} = \min(\text{maxCompensationCapMm}, \text{noScaleComplianceMmPerTon} \cdot F_{\text{ton}})$.
   - Handles pedal interruptions (`Released` -> `StopRequested -> Stopped`; `EmergencyStop` -> `SafetyStoLatched=True -> FaultStopped`).
2. **Articulated `E22` Sheet-Metal Geometry (`PressbrakeBendingPlugin` implementing `IProcessPlugin`):**
   - Builds watertight `manifold3d.Manifold` & `MeshData` (`encode_workpiece_mesh_binary` `0x01`) for articulated multi-flange sheet metal (`front_flange`, cylindrical hinge $R_i \approx 0.16 \cdot V$, `rear_flange`, optional pre-bent prior flanges for box/U-channel collision tests!).
   - Smoothly updates flange fold angles as $d(t)$ progresses; returns `workpiece_deform = { hinge_angles_deg, bend_radius_mm, penetration_depth_mm, punch_tip_y_mm }`.
3. **Mandatory `E01..E26` Collision & Guard Matrix (`evaluate_pressbrake_safety(...)`):**
   - Implements ALL 12 mandatory rules from `collision-and-safety.v1.1.md` §4 (`E22 <-> E13/E09`, `E22 <-> E14` with exact `±0.05 mm` punch-tip `PROCESS` exemption during Bending, `E22 <-> E01` `350 mm` throat, `E22 <-> E15/E02`, `E14 <-> E20/E21`, `E18..E21 <-> E16/E15`, `E20 <-> E21` `< 85 mm` finger spacing, `E22 <-> E22` self-intersection, `E22 <-> E20/E21` rear wing `ADVISORY`, `E23 <-> E22` `ADVISORY`, `E12 AOPD` `GUARD_TRIP` prior to Mute Point, and `Y1/Y2` skew `> 0.30 mm` `ADVISORY` / `> 1.00 mm` `CRITICAL` `SMC606_Y1_Y2_SKEW_FAULT`).

### Task M5.3 — `backend/src/machine_sim/drivers/pressbrake_telemetry.py` & `server/app.py` (Worker A, Strict TDD)
- Complete Pydantic v2 camelCase DTOs matching `wire-protocol.v1.1.schema.json` (`TelemetryFrame`, `TelemetryAxisSample`, `MachineDriveConfigDto`, `MachineCalibrationLimitsDto`, `PartProgramDto`, `PunchDto`, `DieDto`, `CyclePhase`, `PedalState`).
- `PressbrakeTelemetryDriver`: ingests live `TelemetryFrame` (`25–60 Hz`), handles both 9-value `Smc606FakeTransport` baseline and full 14-value `CyclePhase` labels, converts axis coordinates to `KinematicTreeSolver` + `PressbrakeBendingPlugin` + `evaluate_pressbrake_safety`, and emits valid `SimStateFrame` v1.1 + binary `0x01` `E22` mesh!
- Wire `POST /api/machines/{machine_id}/program`, `POST /api/machines/{machine_id}/telemetry`, `WS /ws/telemetry`, and pressbrake default `sample_program.json` playback into `server/app.py`.
- **TDD tests (`tests/test_pressbrake.py` & `tests/test_server_api.py`):**
  1. Pressbrake `machine.json` validates against `MachineManifest` v1.1 AND `machine-manifest.v1.1.schema.json` with all 26 elements `E01..E26` and all 7 axes `Y1, Y2, X, R, Z1, Z2, CROWN`.
  2. 8-phase S-curve cycle hits all 8 phases in order, respects `FastApproach`, `MuteTransition` (`4.0 mm`), `Bending` (`<= 10 mm/s`), `Dwell` (`<= 1500 ms`), `Decompression` (`0.60 mm @ 4.0 mm/s`), `Returning`, and exact `Y_punch_tip` depth equation (`< 1e-4 mm`).
  3. `Y1/Y2` skew `> 0.30 mm` (`ADVISORY`) and `> 1.00 mm` (`CRITICAL` `SMC606_Y1_Y2_SKEW_FAULT`), drivetrain pulley/screw ratios (`5:1`, `24:48`, `16 mm`), and `E10` `linear_stretch` scaling under tilted ram.
  4. `E22` articulated sheet folding geometry (`R_i = 0.16 * V`, watertight manifold, positive volume conservation during folding, valid `0x01` binary encode).
  5. All mandatory `E01..E26` collision & `AOPD` guard matrix cases: punch-tip `±0.05 mm` `PROCESS` exemption vs box-horn `CRITICAL`, `E22 <-> E01` `350 mm` throat `CRITICAL`, `E22 <-> E13/E09` `CRITICAL`, `E14 <-> E20/E21` `CRITICAL`, `Z2 - Z1 < 85 mm` `CRITICAL`, `E22` self-intersection `CRITICAL`, upward rear wing <-> fingers `ADVISORY`, `AOPD` obstruction before Mute -> `GUARD_TRIP` (and muted after Mute / disabled when `aopdLaserGuardInstalled=False`), `E24` `HIDDEN` still enforces collision invariant!
  6. `TelemetryFrame` live replay (both 9-value baseline & 14-value extended `CyclePhase`, `EmergencyStop` -> `SafetyStoLatched`, `WithoutLinearScaleServoOaOb` compliance compensation) + HTTP `POST /program`, `POST /telemetry`, and `WS /ws/telemetry` -> `/ws/sim` broadcast tests!

### Task M5.4 — Frontend Pressbrake UX & `?embed=true` (`1280x800`) Polish (Worker B)
- Create `frontend/src/components/PressbrakeStatusPanel.tsx` (Studio mode for `pressbrake`, hidden in `?embed=true`):
  - 8-phase `CyclePhase` visual stepper (`Preparing -> Positioning -> FastApproach -> MuteTransition -> Bending -> Dwell -> Decompression -> Returning -> Completed`) + `StopRequested`/`Stopped`/`FaultStopped` alerts.
  - Live `PedalState` indicator (`Released` / `ReadyMid` / `DownBend` / `EmergencyStop`), `STO Latched` alarm badge, `Y1/Y2 Skew` gauge (`0.30 mm` amber / `1.00 mm` red), `Crowning (mm)`, `AOPD Beam` status, `Active Fault Codes`, and `E22` Sheet Deform KPIs (`Bend Angle °`, `Penetration d mm`, `Inner Radius Ri mm`, `Punch Tip Y mm`).
- Enhance `frontend/src/components/MachineViewport3D.tsx`:
  - Special translucent laser-curtain material on `E12` (`SAFETY_GUARD` / `E12_aopd_laser_guard`): translucent green `#22c55e` (`opacity: 0.30`) when active & clear, bright red `#ef4444` (`opacity: 0.55`) when `simState?.pressbrake_state?.aopd_blocked` is true, toggled cleanly by `showAopdLaserVolume` (rendering only!).
- Enhance `frontend/src/components/EmbedHud.tsx` & `frontend/src/App.tsx`:
  - In `?embed=true` (`1280x800` `Pressbrake.Hmi.Avalonia`): compactly show `cycle_phase` and `Y1/Y2 skew` badge inside `EmbedHud` (`hud=minimal`), wire `sim:push_telemetry` `postMessage` to also forward to `POST /api/machines/{id}/telemetry` (when REST reachable) so full backend FK + `E22` folding + `E01..E26` collision alerts update cleanly!
  - Render `<PressbrakeStatusPanel />` in Studio Simulation mode when `manifest.machine_category === "pressbrake"`.
- Create `frontend/tests/pressbrakeUx.test.ts` (native Node 22 `node:test`) testing all 5 `+Y` Pressbrake camera presets, `E24` `XRAY_GHOST (0.18)` default visibility, `WithoutLinearScaleServoOaOb` hiding `E05`/`E11`, `aopdLaserGuardInstalled: false` hiding `E12`, `AOPD` laser color state helper, and `?embed=true&machine=electric_servo_pressbrake_7axis` query/postMessage contract!
- Verify `npm.cmd test` (all M2 + M3 + M4 + M5 tests pass) and `npm.cmd run build` (`tsc -b && vite build` -> 0 errors, 0 warnings).

---

## 4. Hard Exit Gate (M5)

1. `machines/electric_servo_pressbrake_7axis/machine.json` validates against `machine-manifest.v1.1.schema.json` & `MachineManifest` with all 26 elements `E01..E26` and 7 axes.
2. `backend\.venv\Scripts\pytest.exe -v` passes 100% of M1–M5 tests (8-phase S-curve, `Y1/Y2` skew warning/trip, drivetrain ratios, `E10` `linear_stretch`, `E22` folding, `TelemetryFrame` replay, all mandatory `E01..E26` collision & `AOPD` guard cases, and REST/WS `/program`, `/telemetry`, `/ws/telemetry`).
3. `frontend`: `npm.cmd test` passes 100% and `npm.cmd run build` exits `0` with `0` errors.
4. Independent Coordinator execution of `verify_gate.ps1 -Milestone M5` (plus regression M0–M4) exits `0`, `M6` still fails cleanly, and `2,483` files outside `machine_sim_studio/` remain untouched.
