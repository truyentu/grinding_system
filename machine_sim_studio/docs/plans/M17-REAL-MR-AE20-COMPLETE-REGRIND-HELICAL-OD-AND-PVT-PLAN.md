# Milestone M17 Plan — Complete Single-Setup Real `MR-AE20` Helical Peripheral OD Relief, 4-Axis Corner-Chamfer, All-Flute Runout/Integrity Probing & Unified Dual-Latch `XYZ+C PVT` (`SMC604-BAS`, `ReviewOnly=1`)

- **Status:** COMPLETED, VERIFIED & HARDENED (`PASSED` — `465/465` gate checks, `258/258 pytest`, `86/86` FE tests across `M17.1..M17.4`)
- **Baseline:** Commit `3ab54e2` on `main` (frozen tag `v1.1.0-hardened` = `4534a66`)
- **Scope & Safety Locks:**
  - Read-only `100%` outside `machine_sim_studio/` (`2,483` files untouched, including `examples/smc600/*` and `docs/evidence/*`).
  - Read-only `100%` frozen contracts `docs/contracts/*.v1.1.*`, `backend/src/machine_sim/core/*.py`, and `machines/mr_ae20_4axis_grinder/machine.json`.
  - Preserve all `manifold3d` Boolean stability fixes in `grinding_subtractive.py` and `headless_batch.py`.
  - Hard-lock `allow_live_hardware=False` and `ReviewOnly=1` (`127.0.0.1` loopback only).

---

## 1. `M17.1` — All-Flute Pitch & Runout Integrity Gate & Dual-Wheel Dressing Calibration (`cam/mr_ae20_probing.py`)

1. **All-Flute `1..Z` Integrity & Runout Verification (`verify_all_flutes_integrity=True`):**
   - Full `360°` rotary gullet-to-rake scan on Station 2 (`LTC1_ROTARY_SETTER` / `IN21`) detecting the physical flute count `detected_flute_count` across `2/3/4` equal & `[0, 85, 180, 265]` unequal tools without skipping flutes (`WRONG_FLUTE_COUNT_MOUNTED` early safe rejection before grinding).
   - Per-flute `12 o'clock` top-apex vertical `-Z` touch-off inside the Station 2 pocket (`Y = y_s2_center`, mandatory `+Z` lift before `-X` retract preserved) measuring per-flute cutting-edge radii `flute_radii_mm`, `radial_runout_est_mm = max(R_j) - min(R_j)`, radial chip deficit `max_radial_chip_mm = max(R_nom - R_j)`, and runout-compensated `max_flute_pitch_residual_deg` (`RADIAL_RUNOUT_OR_CHIPPED_FLUTE_EXCEEDED` / `FLUTE_PITCH_MISMATCH_OR_CHIPPED_EDGE` early rejection).
2. **Post-Dressing Coaxial Dual-Wheel Calibration (`DualWheelDressingCalibration`):**
   - Synchronously updates effective diameters/radii of Wheel #1 (`12V9`/`1V1` outer `+Y`) and Wheel #2 (`1A1` inner `-Y`), rim width `W_wheel2`, bevel angle `wheel1_bevel_angle_deg`, and axial `spacer_width_mm`.
   - Explicitly validates 3D collision-free clearance (`min_measured_collet_clearance_mm >= min_collet_clearance_mm`) against `c_spindle_er32` (`DUALWHEEL_COLLET_CLEARANCE_VIOLATION` on unsafe wheel/spacer/stickout envelopes).

## 2. `M17.2` — Single-Setup 3-Mode Real `MR-AE20` CAM (`Helical OD + Corner-Chamfer + End-Face`) (`cam/mr_ae20_dualwheel_synthesizer.py`)

1. **Three Cycle Modes on Transverse `Y`-Spindle Coaxial Dual-Wheel Pack (`mr_ae20_dualwheel_grinder`):**
   - `endface_only`: `100%` backward-compatible with `M16` (`Phase 1: X0+C0 -> Phase 2A: Wheel #1 Gash -> Phase 2B: Wheel #2 End-Face Secondary -> Phase 2C: Wheel #2 End-Face Primary`).
   - `helical_od_only`: Peripheral helical OD `Secondary -> Primary` clearance on Wheel #2 (`1A1`) at the `12 o'clock` crown (`θ_edge = 90° + α`, `m = dZ_w/dX = k * Y_rel`) following `ΔC = 360° * ΔX_stroke * tan(β) / (π * D_eff)` with strictly monotonic `+C` for both right-hand (`+25°..+42°`) and left-hand (`-25°..-42°`) helices, keeping outer `+Y` Wheel #1 laterally outside the tool across the `spacer` (`>= 4.5 mm`) and `c_spindle_er32` collision-free.
   - `complete_single_setup_regrind`: Unified 1-setup cycle:
     `Phase 1: 2-Station Probe X0+C0 -> Phase 2A: Wheel #1 End-Face Gash -> Phase 2B: Wheel #2 Helical OD Secondary + Primary -> Phase 2C: Wheel #2 End-Face Secondary + Primary -> Phase 2D (optional): 4-Axis Corner-Chamfer`.
2. **Simultaneous Dual-Slice Certification & Loopback SIL (`grinder_cert_gate.py`, `smc606_sil_runner.py`):**
   - Certified `verdict == "PASS"` across **End-Face 2D Slice Metrology** and **Multi-Height Transverse Radial 2D Slice Metrology** simultaneously (`Ø4–20 mm`, `β = ±(25°..42°)`, `2/3/4` equal & `[0, 85, 180, 265]` unequal flutes, dual-wheel dressing/wear, random mounting `ΔX / C0`, optional 4-axis corner-chamfer, watertight 2-manifold STL, `0` crashes, `127.0.0.1` loopback SIL).

## 3. `M17.3` — Unified `SMC604-BAS` Dual-Latch `X+C` + `XYZ+C PVT` (`ReviewOnly=1`), Bench SIL & Studio UX

1. **`cam/smc600_pvt_post.py` & `cam/smc600_bench_sil.py`:**
   - Extend `compile_smc600_pvt_package` for `SMC604-BAS` (`axes 0..3` only, `ReviewOnly=1`) to combine sequential **Station 1 `IN20` (`Axis 0`, `StepKind=3`) + Station 2 `IN21` (`Axis 3`, `StepKind=6`)** single-shot latch (`channel_20170308` or `legacy_axis`, zero mixed latch API families), compile-time & runtime `+Z` lift lock before `-X` retract (`RotPocketImmersed`, `UNSAFE_ROTARY_PROBE_RETRACT_BEFORE_Z_LIFT`), `MaxRotOvertravelDeg` guard, and dynamic `DatumOffsetX / DatumOffsetC` compensation into common-timebase `SMCPvtTableUnit` + `SMCPvtMove` (`overshoot == 0.0`, `1,014` SDK PE symbols + BASIC arity audit).
   - Qualify via `run_smc600_pvt_bench_sil` (`11/11` `F01..F05, L01..L02, H01, C01, P01..P02` `SIL_SIMULATED_PASS` on `127.0.0.1`, `docs/evidence/smc604-606-bench-status.json` untouched).
2. **FastAPI & Studio Frontend (`server/app.py`, `GcodeDebuggerPanel.tsx`, `MetrologyPanel.tsx`, `App.tsx`):**
   - Extend `POST /api/machines/{machine_id}/cam/synthesize-mr-ae20-dualwheel` with `cycle_mode`, `include_corner_chamfer`, `chamfer_width_mm`, `chamfer_angle_deg`, `verify_all_flutes_integrity`, `dressing_calibration`, and `include_pvt_package` (caching `.pvt.json` & `.bas` `ReviewOnly=1`).
   - Add clean Studio mode selector (`End-Face Only` / `Helical OD` / `Complete Regrind + Corner-Chamfer`), `End-Face Slice <-> Radial OD` switching, and `.pvt.json` / `.bas` (`ReviewOnly=1`) export while preserving `?embed=true` `100%`.

## 4. `M17.4` — Verification Gate (`scripts/verify_gate.ps1`), Governance Docs & Git Commit

1. Extend `scripts/verify_gate.ps1` (strict Windows PowerShell 5.1 syntax: no `&&`, `?:`, `??`, `-AsHashtable`) with `"M17"` in `[ValidateSet]` and `"All"`.
2. Pass `100%`: `powershell -NoProfile -ExecutionPolicy Bypass -File ".\machine_sim_studio\scripts\verify_gate.ps1" -Milestone All -CheckGitCleanOutsideStudio`.
3. Update `docs/02-STATUS.md` (preserving `uv`, `Node.js`, `Git`, `2,483`) and `docs/01-ROADMAP-AND-MILESTONES.md`, then commit cleanly on `main` (`v1.1.0-hardened` preserved at `4534a66`).
