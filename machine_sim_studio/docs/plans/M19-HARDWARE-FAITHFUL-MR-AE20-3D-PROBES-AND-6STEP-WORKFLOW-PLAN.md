# Milestone M19 Plan — Hardware-Faithful `MR-AE20` Motor-Top 2-Station Probe 3D Geometry, 6-Step Real End-Mill Grinding Workflow & HMI Probe Calibration (`ReviewOnly=1`)

**Baseline:** Commit `ec656e7` on `main` (`v1.1.0-hardened` = `4534a66` frozen)  
**Methodology:** Strict TDD (`Red -> Green -> Refactor`)  
**Safety & Boundary Locks:** `2,483` files outside `machine_sim_studio/` read-only `100%`; `docs/contracts/*.v1.1.*`, `backend/src/machine_sim/core/*.py`, `machines/mr_ae20_4axis_grinder/machine.json`, `manifold3d` patches, `?embed=true`, and `allow_live_hardware=False` / `ReviewOnly=1` `100%` preserved.

---

## 1. M19.1 — Motor-Top 2-Station Probe 3D Geometry & Operator Front Camera
- **Files:** `machines/mr_ae20_dualwheel_grinder/machine.json`, `machines/mr_ae20_dualwheel_grinder/sample_cycle.json`, `frontend/src/utils/viewportHelpers.ts`, `frontend/src/components/MachineViewport3D.tsx`.
- **Canonical Frame Preserved:** `Workpiece +Z -> World +X`, `Wheel spindle -> World +Y`, inner flat Wheel `#2` (`1A1`) in `Y ∈ [0, 10]`, outer bevel Wheel `#1` (`12V9`) in `Y ∈ [14.5, 21.8]`, motor body in `Y < 0`.
- **Cross-Slide & Motor Clearance:** Compact `z_slide_head` (`z_local_max = +36.0 mm`), compact `+X` extent of `y_saddle` & `x_table` (`X_max < +12.0 mm` across probing/grinding strokes), and widen `J_Z.limits` to `[-65.0, +77.5]` so `q_Z ≈ -46..-55 mm` produces `0` `CRITICAL` collisions across `stickout = 18..58 mm` while keeping Safe `Air-Cut` (`+15 mm`) within soft limits.
- **Motor-Top 2-Probe Housing (`Y < 0`):** Mount `setter_housing` on top of `z_slide_head` right next to Wheel `#2` so from the operator front (`+Y`), left-to-right order is:
  `Wheel #1` -> `Wheel #2` -> lower-left recess horizontal carbide blade `ltc1_rotary_setter` (`IN21`, bottom at `z_local = +45.0 mm`, `Y = -39.0 mm`) -> front round alloy button `ltc0_axial_setter` (`IN20`, `Ø9.0 mm` at `Y = -68.0 mm`, center at `z_local = +45.8 mm`).
- **Operator Camera Viewpoint:** Add machine-specific `(-X, +Y, +Z)` camera presets in `getCameraPresetPose(..., machineId)` for `mr_ae20_dualwheel_grinder` (preserving 3-arg calls 100% unchanged) and wire `machineId` in `MachineViewport3D.tsx`.

## 2. M19.2 — 6-Step Closed-Loop End-Mill Workflow, Dynamic Sensor Sync, Dual-`IN20` Latch & `2..6` Flutes
- **Files:** `backend/src/machine_sim/cam/{mr_ae20_probing.py, mr_ae20_dualwheel_synthesizer.py, smc600_basic_post.py, smc600_pvt_post.py, smc600_bench_sil.py, smc606_sil_runner.py}`, `backend/src/machine_sim/drivers/headless_batch.py`, `backend/src/machine_sim/certification/grinder_cert_gate.py`, `backend/src/machine_sim/server/app.py`.
- **Exact 6-Step Sequence (`endface_only` & end-face portion of `complete_single_setup_regrind`):**
  1. **Step 1 (`Probe 1 - Pass 1` `LTC0`/`IN20`):** Spindle `OFF`, `q_Z ≈ -45.8 mm`, rapid `G0` to `approach_clearance_mm` (rejecting premature rapid contact), slow creep within `max_search_distance_mm` (rejecting no-hit timeout) to latch `X0_raw`, retract `-X`.
  2. **Step 2 (`Op 1 - Flat End-Face Squaring` on Wheel `#2`):** Spindle `M3` `ON`, shift `Y` to Wheel `#2`, raise `Z` UP `+45.8 mm` to `q_Z = 0.0 mm` (`Z_wheel == Z_tool`), step `+X` across `faceoff_stock_mm` (default `0.10 mm`) with pure `G1 C+360°` per step (auto 2nd `Y` step when `R_tool + 0.5 > W_wheel2`), retract `-X`.
  3. **Step 3 (`Probe 1 - Pass 2` `LTC0`/`IN20`):** Mandatory `M5` (`spindle_on=False`), lower `Z` to `-45.8 mm`, rapid to `~1.8 mm` before newly squared face, fine-creep latch `X0_squared` directly on dynamically cut stock.
     - Stage `HeadlessBatchRunner.run()` across cut-then-probe boundaries (`collision.set_dynamic_solid` + `sensors.set_dynamic_solid` from `process_plugin.get_link_solid()`) while keeping all `manifold3d` fixes untouched.
     - Accumulate sequential `IN20` latches (`DatumOffsetX = DatumOffsetX + LatchPosX - NominalLatchX`) in `smc600_basic_post.py`, `smc600_pvt_post.py`, and `smc600_bench_sil.py` (`ReviewOnly=1`, `1,014` SDK symbols, `SIL_SIMULATED_PASS` on `127.0.0.1`).
  4. **Step 4 (`Probe 2` `LTC1`/`IN21` across `2..6` Equal & Unequal Flutes):** Unwrap `C` continuously forward after `360°`, execute 5-step safe sequence (`+Z` lift before `-X` retract mandatory), compensate helix twist `ΔC` to `X0_squared` (`c0_error_deg <= 0.05°`), and adapt pad elevation, gullet-seek step, gash quadrant, and relief spans for `2, 3, 4, 5, 6` equal & unequal flutes.
  5. **Step 5 (`Op 2 - End-Face Gash` on Wheel `#1`):** `M3` `ON`, `q_Z > 0`, grind chip gash across `1..N` flutes at `X0_squared`.
  6. **Step 6 (`Op 3A Secondary α2 -> Op 3B Primary α1` on Wheel `#2`):** Grind `α2` then `α1` at `q_Z < 0` across `1..N` flutes wiping out the `0°` flat, return `Home`; wire `reference_tip_z_mm` through `CertificationTargets`, `grinder_cert_gate.py`, `smc606_sil_runner.py`, and `/metrology/slice`.

## 3. M19.3 — `Operator HMI` (`Tab 1` & `Tab 3`) Probe Origin/Speed Calibration & `2..6` Flutes
- **Files:** `backend/src/machine_sim/hmi/default_profiles.py`, `frontend/src/types/sim.ts`, `frontend/src/utils/operatorHmiHelpers.ts`, `frontend/src/utils/certificationHelpers.ts`.
- Default `cycle_mode = "endface_only"`, add `faceoff_stock_mm` (`IEEE434`), expand `flute_mode` (`INT402`) to `2, 3, 4, 5, 6` equal & unequal flutes, and add PIN-locked `Tab 3` group `ae20_probe_origin_and_search` (`setter_offset_x/y/z_mm`, `pocket_x_approach_clearance_mm`, `max_search_distance_mm`, `probe_fast_feed_mm_min`, `probe_latch_feed_mm_min` at non-overlapping `IEEE436..448`), exported 1:1 to Weintek/MCGS `.json/.csv/.md` and wired into Probing/CAM API.

## 4. M19.4 — Visual Browser Verification, `verify_gate.ps1` (`M19`), Governance Docs & Git Commit
- Extend `scripts/verify_gate.ps1` (strict Windows PowerShell 5.1 syntax) with `Test-GateM19` and `"All"`.
- Verify live browser 3D default camera & `768×1366` / `1280×800` zero horizontal overflow, update `docs/02-STATUS.md` & `docs/01-ROADMAP-AND-MILESTONES.md`, pass `verify_gate.ps1 -Milestone All -CheckGitCleanOutsideStudio`, and commit cleanly on `main`.
