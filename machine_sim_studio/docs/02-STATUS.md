# 02 — Project Status & Environment Baseline

- **Last Updated:** 2026-12-02
- **Active Milestone:** `M19` — Hardware-Faithful `MR-AE20` Motor-Top 2-Station Probe 3D Geometry, 6-Step Real End-Mill Grinding Workflow (`Probe1 -> Z=0 Face-Off -> Re-Probe1 -> Probe2 Flute -> Gash -> Dual-Relief` across `2..6` Flutes) & HMI Probe Home/Speed Calibration (`ReviewOnly=1`) (`PASSED` *(Verified & Hardened)*)
- **Current State:** `M19_ALL_GATES_PASSED_MOTOR_TOP_PROBES_6STEP_WORKFLOW_2TO6_FLUTES_AND_HMI_CALIBRATION_VERIFIED`
- **Active Milestone Plan:** *(None — `M0` through `M19` completed & verified)*
- **Completed Milestone Plans:**
  - `docs/plans/M1-CORE-ENGINE-PLAN.md`
  - `docs/plans/M2-STUDIO-AND-GRINDERS-PLAN.md`
  - `docs/plans/M3-GRINDING-SUBTRACTIVE-METROLOGY-PLAN.md`
  - `docs/plans/M4-BUILDER-AND-SMC606-BRIDGE-PLAN.md`
  - `docs/plans/M5-PRESSBRAKE-7AXIS-PLAN.md`
  - `docs/plans/M6-MULTI-MACHINE-EXPANSION-PLAN.md`
  - `docs/plans/M7-CAD-MACHINE-BUILDER-PLAN.md`
  - `docs/plans/M8-GCODE-STEPS-AND-TOOLING-PLAN.md`
  - `docs/plans/M9-PLC-CONFIG-EDITOR-AND-PRODUCTION-PLAN.md`
  - `docs/plans/M10-GIT-BASELINE-AND-CAM-CERTIFICATION-PLAN.md`
  - `docs/plans/M11-PARAMETRIC-ENDFACE-CAM-AND-SMC606-SIL-PLAN.md`
  - `docs/plans/M12-SMC600-BASIC-POST-AND-BENCH-SIL-PLAN.md`
  - `docs/plans/M13-HELICAL-OD-GASH-CAM-AND-PVT-POST-PLAN.md`
  - `docs/plans/M14-BALLNOSE-CORNER-5AXIS-CAM-AND-PVT-BENCH-SIL-PLAN.md`
  - `docs/plans/M15-FLUTING-FROM-SOLID-RAKE-METROLOGY-AND-MULTIWHEEL-CAM-PLAN.md`
  - `docs/plans/M16-REAL-MR-AE20-DUALWHEEL-PROBING-AND-ENDFACE-CAM-PLAN.md`
  - `docs/plans/M17-REAL-MR-AE20-COMPLETE-REGRIND-HELICAL-OD-AND-PVT-PLAN.md`
  - `docs/plans/M18-CONFIGURABLE-OPERATOR-TOUCH-HMI-AND-SMC600-COMMISSIONING-PLAN.md`
  - `docs/plans/M19-HARDWARE-FAITHFUL-MR-AE20-3D-PROBES-AND-6STEP-WORKFLOW-PLAN.md`
- **Next Action:** Synthesize `M20` Shop-Floor Broken/Uneven Flute Salvage (`Per-Flute Adaptive Stock, Axial Trim & TIR Compensation`), Cycle-Time / Wheel-Load Estimator & Persistent Recipe Library / Printable QR Setup Sheet (`ReviewOnly=1`).

---

## Milestone Tracker

| Milestone | Description | Status | Exit Gate Verification |
| :--- | :--- | :--- | :--- |
| **M0** | Governance docs, frozen `v1.1` contracts, `verify_gate.ps1`, env & baseline audit | `PASSED` *(User Approved)* | `verify_gate.ps1 -Milestone M0` (`269/269`, `VICTORY CONFIRMED`) |
| **M1** | Headless Core Engine v1.1 (Python 3.12 TDD) | `PASSED` *(User Approved)* | `verify_gate.ps1 -Milestone M1` (`7/7`, `42/42` core pytest, `0.712 ms` clean / `1.141 ms` overlap collision) |
| **M2** | FastAPI + 60 Hz WS + React/Three.js UI + 2 Grinders | `PASSED` *(User Approved)* | `verify_gate.ps1 -Milestone M2` (`8/8`, `51/51 pytest`, `npm run build` 0 errors, `7/7` frontend tests) |
| **M3** | `GrindingSubtractivePlugin` + 2D Edge Metrology | `PASSED` *(User Approved)* | `verify_gate.ps1 -Milestone M3` (`4/4`, `60/60 pytest`, `0.0000°` / `0.0000 mm` analytical metrology error, `15/15` FE tests, Python->TS binary `0x01` interop verified) |
| **M4** | Visual Machine Builder (3D Gizmo/URDF) + Live `SMC606-IEC` Bridge | `PASSED` *(User Approved)* | `verify_gate.ps1 -Milestone M4` (`6/6`, `79/79 pytest`, `134.9x` batch speedup, `1.01 ms` SMC606 SIL latency, `22/22` FE tests, Python<->TS SE(3) error `7.1e-15 mm`) |
| **M5** | 7-Axis Electric Servo Pressbrake (`E01..E26`) + `.NET TelemetryFrame` | `PASSED` *(User Approved)* | `verify_gate.ps1 -Milestone M5` (`5/5`, `87/87 pytest`, `npm run build` 0 errors, `28/28` FE tests, `E22` 90° binary `0x01` Python->TS interop verified) |
| **M6** | Multi-Machine Expansion (`laser_tube`, `welder_3p2r`, `painter_3p2r`) | `PASSED` *(User Approved)* | `verify_gate.ps1 -Milestone M6` (`8/8`, `105/105 pytest`, `npm run build` 0 errors, `33/33` FE tests, `core/` 100% unmodified, `-Milestone All` `307/307` M0–M6 PASSED) |
| **M7** | CAM-Grade CAD Machine Builder (`STL/STEP/GLB`) & Portable `.msim` Archive | `PASSED` *(User Approved)* | `verify_gate.ps1 -Milestone M7` (`8/8`, `111/111 pytest`, `npm run build` 0 errors, `40/40` FE tests, STEP `1.49e-6 mm` & `Pivot-Only` `1.91e-6 mm` drift) |
| **M8** | Multi-Dialect G-Code / ISO -> `MachineSteps` & `ToolSet`/`Tooling` Library | `PASSED` *(User Approved)* | `verify_gate.ps1 -Milestone M8` (`10/10`, `119/119 pytest`, `npm run build` 0 errors, `48/48` FE tests, 3 real `output/*.nc` compiled + `1A1<->12V9` hot-swap verified) |
| **M9** | Live PLC/CNC Variable Mapper (`ConfigEditor`) & 1-Click Production Launcher | `PASSED` *(User Approved)* | `verify_gate.ps1 -Milestone M9` (`6/6`, `128/128 pytest`, `npm run build` 0 errors, `53/53` FE tests, `start_studio.ps1 -DryRun` exit 0, `-Milestone All` M0–M9 PASSED) |
| **Post-M9** | Adversarial Audit Remediation (`P0 + P1 + P2`) & `ADR-008` Core Helper Hardening | `PASSED` *(Verified)* | `verify_gate.ps1 -Milestone All` (`332/332`, `147/147 pytest`, `54/54` FE tests, `npm run build` 0 errors, `start_studio.ps1 -DryRun` exit 0) |
| **M10** | Internal Git Baseline (`v1.1.0-hardened` = `4534a66`) & Closed-Loop Grinder CAM Certification Gate | `PASSED` *(Verified)* | `verify_gate.ps1 -Milestone All -CheckGitCleanOutsideStudio` (`355/355`, `151/151 pytest`, `59/59` FE tests, `npm run build` 0 errors, 3 real `output/*.nc` audited, `2,483` outside-studio files intact) |
| **M11** | Parametric Multi-Pass End-Face Grinder CAM Synthesizer & `SMC604/606` Closed-Loop SIL Verification | `PASSED` *(Verified)* | `verify_gate.ps1 -Milestone All -CheckGitCleanOutsideStudio` (`369/369`, `157/157 pytest`, `62/62` FE tests, `npm run build` 0 errors, 4-axis/5-axis `Ø4–20 mm` equal & unequal flutes + `127.0.0.1` SIL verified, `2,483` outside-studio files intact) |
| **M12** | `SMC604/606-BAS` Stand-Alone BASIC (`ReviewOnly=1`) Post-Processor, HMI Protocol v1 Simulator & `F01..C01` SIL Bench Qualification | `PASSED` *(Verified)* | `verify_gate.ps1 -Milestone All -CheckGitCleanOutsideStudio` (`386/386`, `164/164 pytest`, `65/65` FE tests, `npm run build` 0 errors, `1,014` PE SDK symbols verified, `9/9` SIL bench cases `SIL_SIMULATED_PASS`, `2,483` outside-studio files intact) |
| **M13** | Parametric Helical Peripheral OD Relief & End-Gash CAM (`XYZ+C`), Transverse Radial 2D Metrology & `SMC604/606` Time-Explicit `PVT` (`ReviewOnly=1`) Post-Processor | `PASSED` *(Verified)* | `verify_gate.ps1 -Milestone All -CheckGitCleanOutsideStudio` (`400/400`, `169/169 pytest`, `71/71` FE tests, `npm run build` 0 errors, 4-axis/5-axis `Ø4–20 mm` `β=25°..45°` + left-hand helix, equal & unequal flutes + `Complete Regrind` + `127.0.0.1` SIL + `SMCPvtTableUnit`/`SMCPvtMove` `overshoot=0` & `1,014` SDK arities verified, `2,483` outside-studio files intact) |
| **M14** | Parametric 5-Axis Ball-Nose & Corner-Radius (`Toroidal`) Swept-Envelope CAM (`XYZ+B+C`), Meridional Profile Metrology & `SMC606` Multi-Axis `PVT` Bench SIL (`ReviewOnly=1`) | `PASSED` *(Verified)* | `verify_gate.ps1 -Milestone All -CheckGitCleanOutsideStudio` (`415/415`, `180/180 pytest`, `76/76` FE tests, `npm run build` 0 errors, 5-axis `XYZ+B+C` `Ø4–20 mm` `R_ball=2..10 mm` & `R_corner=0.5..4.0 mm` + left-hand helix + 4-axis parametric `corner_chamfer`, equal & unequal flutes + `C1` nose-to-helix join + `127.0.0.1` 4/5-axis `PVT` Bench SIL `SIL_SIMULATED_PASS` & `1,014` SDK arities verified, `2,483` outside-studio files intact) |
| **M15** | Parametric Fluting-from-Solid & Core-Taper Gullet CAM (`1A1`/`11V9`/`12V9` Rake & Chip-Flute), Radial Rake / Core-Taper Metrology & Multi-Wheel Complete Tool Manufacturing (`ReviewOnly=1`) | `PASSED` *(Verified & Hardened)* | `verify_gate.ps1 -Milestone All -CheckGitCleanOutsideStudio` (`430/430`, `200/200 pytest`, `80/80` FE tests, `npm run build` 0 errors, 4-axis/5-axis `Ø4–20 mm` `target_radial_rake_deg=-5°..+18°` + axial `core_taper_pass` + right/left-hand helix + `2..5+` equal & unequal flutes + `complete_tool_multiwheel` `T1->T2 M6` across `flat_end`/`ball_nose`/`corner_radius`/`corner_chamfer` + mandatory `StepKind=5` safe swap `PVT` post & `127.0.0.1` SIL/Bench SIL `SIL_SIMULATED_PASS` + `1,014` SDK arities verified, `2,483` outside-studio files intact) |
| **M16** | Verified Real `MR-AE20` Dual-Wheel `Y`-Spindle Digital Twin, Closed-Loop 2-Station `Z`-Mounted Probing (`X0 + 5-Step C0`) & `Gash -> Secondary -> Primary` CAM + `SMC604-BAS` (`ReviewOnly=1`) | `PASSED` *(Verified & Hardened)* | `verify_gate.ps1 -Milestone All -CheckGitCleanOutsideStudio` (`448/448`, `229/229 pytest`, `83/83` FE tests, `npm run build` 0 errors, `mr_ae20_dualwheel_grinder` `XY+C / Z` + `IN20` `<= 2 µm` & `IN21` 5-step `<= 0.05°` adaptive-corridor & chipped-pitch-guarded probing + `Gash -> Secondary -> Primary` Secant Midpoint CAM across `Ø4–20 mm` equal & unequal flutes + independent dual-wheel wear + `SMC604-BAS` `ReviewOnly=1` sequential `X+C` latch with rotary peripheral overtravel guard & `9/9 SIL_SIMULATED_PASS` on `127.0.0.1`, `2,483` outside-studio files intact) |
| **M17** | Complete Single-Setup Real `MR-AE20` Helical Peripheral OD Relief, 4-Axis Corner-Chamfer, All-Flute Runout/Integrity Probing & Unified Dual-Latch `XYZ+C PVT` (`SMC604-BAS`, `ReviewOnly=1`) | `PASSED` *(Verified & Hardened)* | `verify_gate.ps1 -Milestone All -CheckGitCleanOutsideStudio` (`465/465`, `258/258 pytest`, `86/86` FE tests, `npm run build` 0 errors, all-flute `1..Z` TIR/pitch/deep-chip integrity + `DualWheelDressingCalibration` & spacer-clearance guard + 3-mode `endface_only` / `helical_od_only` / `complete_single_setup_regrind` + 4-axis `corner_chamfer` (`30°..60°`) across `Ø4–20 mm` & all workspace library recipes, `β = ±(25°..42°)`, `2/3/4` equal & unequal flutes passing simultaneous End-Face & Multi-Height Radial Slice Metrology + `127.0.0.1` SIL + unified `SMC604-BAS` Dual-Latch `IN20+IN21` + `StepApplyDatum=3` home restoration + `XYZ+C PVT` `11/11 SIL_SIMULATED_PASS` & `1,014` SDK symbols verified, `2,483` outside-studio files intact) |
| **M18** | Configurable Multi-Machine Shop-Floor Operator Touch HMI (`VI/EN` + `PIN` + `HMI Configurator` + `Lite 2D/3D Responsive`), `Modbus/IEEE` Register Map Export & `SMC604/606` Dry-Run Air-Cut / I/O Commissioning Pack (`ReviewOnly=1`) | `PASSED` *(Verified & Hardened)* | `verify_gate.ps1 -Milestone All -CheckGitCleanOutsideStudio` (`489/489`, `266/266 pytest`, `91/91` FE tests, `npm run build` 0 errors, `7/7` built-in `OperatorHmiProfile` schemas + deep `mr_ae20_dualwheel_grinder` `Ø4..20 mm` & `panme` Dual-Wheel/ER32 calibration + 1:1 Weintek/MCGS Modbus/IEEE `.json/.csv/.md` exporter + 3D/NC/BASIC/PVT Safe `Air-Cut` compiler across all `7/7` machines with `SimSession` live sync, `G90/G91` modal safety, mandatory soft-limit & `0`-collision verification + `SMC604/606-BAS` `ReviewOnly=1` sensor polarity & axis jog Commissioning Self-Test `SIL_SIMULATED_PASS` (`Dim` complete) + CDP-verified `768×1366` portrait / `1280×800` landscape `?mode=operator` `Lite 2D DRO` & `HMI Configurator`, `2,483` outside-studio files intact) |
| **M19** | Hardware-Faithful `MR-AE20` Motor-Top 2-Station Probe 3D Geometry, 6-Step Real End-Mill Grinding Workflow (`Probe1 -> Z=0 Face-Off -> Re-Probe1 -> Probe2 Flute -> Gash -> Dual-Relief` across `2..6` Flutes) & HMI Probe Home/Speed Calibration (`ReviewOnly=1`) | `PASSED` *(Verified & Hardened)* | `verify_gate.ps1 -Milestone All -CheckGitCleanOutsideStudio` (`513/513`, `286/286 pytest`, `95/95` FE tests, `npm run build` 0 errors, motor-top `setter_housing` + `ltc1_rotary_setter` `IN21` (`Y=-39`, `z_bottom=+45.0`) + `ltc0_axial_setter` `IN20` (`Ø9`, `Y=-68`, `z_center=+45.8`) with `0` cross-slide crashes across `stickout=18..58 mm` + operator `(-X,+Y,+Z)` default 3D camera + 6-step `Probe1 -> Z=0 Face-Off (C+360°, auto 2nd Y step) -> M5 Re-Probe1 on dynamically cut stock -> Probe2 continuous +C (<= 0.05°) -> Wheel #1 Gash -> Wheel #2 Sec/Prim` certified `PASS` at `X0_squared` (`reference_tip_z_mm`) across `Ø4..20 mm` & `2, 3, 4, 5, 6` equal/unequal flutes + `corner_chamfer` (including explicit `secondary_clearance_deg=20.0` & Studio `targets` across `Ø12..20` `5/6_unequal` `β=35°, 38°, ±42°` & `Air-Cut` `(0, 55 mm)` on `|β|=42°` under `J_Z=[-65, +77.5]`) + cumulative 2-latch `IN20` `DatumOffsetX` in `SMC604-BAS` BASIC/PVT `1,014` SDK symbols & `SIL_SIMULATED_PASS` + Tab 1/Tab 3 `IEEE434..448` HMI calibration + browser-verified 3D camera & `768×1366`/`1280×800` layout, `2,483` outside-studio files intact) |

---

## Host Environment Tool Audit

Updated after user-approved per-user installation (`2026-11-25`):

| Tool | Required From | Status | Observed Version / Install Path |
| :--- | :--- | :--- | :--- |
| **PowerShell** | `M0` | `PRESENT` | `5.1.19041.7844` (Desktop edition; invoke scripts with `-ExecutionPolicy Bypass`) |
| **`uv`** | `M1` | `PRESENT` | `0.13.10` (`%USERPROFILE%\.local\bin\uv.exe`) |
| **`Python 3.12`** | `M1` | `PRESENT` | `CPython 3.12.16` (managed via `uv`; `backend\.venv` provisioned) |
| **`Node.js` (`node`)** | `M2` | `PRESENT` | `v22.23.5` (`%LOCALAPPDATA%\Programs\nodejs\node.exe`, SHA256 verified) |
| **`npm`** | `M2` | `PRESENT` | `10.9.9` (`%LOCALAPPDATA%\Programs\nodejs\npm.cmd`; works via `npm.cmd` or `-ExecutionPolicy Bypass`) |
| **`Git` (`git`)** | `M0+` | `PRESENT` | `2.56.1.windows.1` (`%LOCALAPPDATA%\Programs\Git\cmd\git.exe`, SHA256 verified; no `.git` repo in `Grinding_control`) |
| **`winget`** | *(optional)* | `MISSING` | Not required (official per-user installers used directly) |

---

## Filesystem & Scope Safety Baseline

- **Workspace Root:** `c:\Users\Kamira Industries\Documents\project\Grinding_control`
- **Pre-existing Files Outside `machine_sim_studio/`:** `2,483` files (unmodified, zero deletions).
- **Git Repository Status:** `git.exe` installed; isolated Git repository initialized inside `machine_sim_studio/.git` (`main`, baseline tag `v1.1.0-hardened` at `4534a66`); no `.git` directory exists in outer `Grinding_control`.
- **Frozen Contracts:** `docs/contracts/` (`v1.1.0-frozen`, 7 files) — read-only for M1–M6 workers.
