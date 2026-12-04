# Milestone M15 Plan — Parametric Fluting-from-Solid & Core-Taper Gullet CAM (`1A1`/`1V1` Rake & Chip-Flute), Radial Rake / Core-Taper Metrology & Multi-Wheel Complete Tool Manufacturing (`ReviewOnly=1`)

- **Status:** `PASSED` *(Verified end-to-end via TDD Red -> Green -> Refactor + Adversarial Hardening: `430/430` gate checks, `200/200 pytest`, `80/80` FE tests)*
- **Baseline Git Tag:** `v1.1.0-hardened` (`4534a66`) inside `machine_sim_studio/.git` (`docs/contracts/*.v1.1.*` & `backend/src/machine_sim/core/*.py` frozen `0` diff)
- **Workspace Scope Boundary:** Strictly inside `machine_sim_studio/` (`2,483` files outside `machine_sim_studio/` — including `docs/evidence/*`, `examples/smc600/*`, `resources/*` — `100%` read-only)
- **Hardware Interlocks:** `allow_live_hardware = False` and `ReviewOnly = 1` hard-locked across all synthesizers, post-processors, SIL runners, and FastAPI endpoints (`127.0.0.1` loopback only)

---

## 1. Architectural Scope & Kinematic Design

### M15.1 — Parametric Fluting-from-Solid & Core-Taper CAM (`fluting_from_solid_synthesizer.py`) + Multi-Wheel Complete Tool Cycle
1. **3D Swept Wheel-Helix Envelope & Rake/Core Law (`Ø4–20 mm`, `γ_r = -5°..+18°`):**
   - Enforces helical pitch coupling `ΔC = 360° * ΔZ_tool * tan(β) / (π * D_eff)` with strictly monotonic unwrapped `C` (`+358°` stays `+358°`, never `-2°`) across `2/3/4+` equal and unequal flute pitches (`[0, 85, 180, 265] + C0`).
   - Axial core-taper schedule `core_diameter(z)` linearly interpolated from `core_diameter_start_mm` (near cutting tip `z_flute_end`) to `core_diameter_end_mm` (near shank exit `z_flute_start`, or derived from `core_taper_deg` via `D_core(z) = D_core_start + 2 * (z_flute_end - z) * tan(core_taper_deg)`), mapping continuously into radial plunge depth `d_root(z)` along the helical stroke.
   - Closed-loop 3D `manifold3d` slab calibration solves `(psi_wheel_deg, y_rake_offset_mm, d_root_bias_mm)` on the wheel's front abrasive corner (`z = z_front`, `1A1` / `11V9` / `12V9` with `current_wear_mm` compensation) so the swept envelope hits `target_radial_rake_deg ∈ [-5°, +18°]` and `core_diameter(z)` while keeping gullet angular span strictly below `min_pitch_deg - land_margin_deg` (`0` adjacent-flute gouging).
   - **5-Axis vs 4-Axis Machine Support:**
     - `custom_5axis_xyzbc_grinder` (`XY+B+C / Z`): commands motorized `B` directly to the fluting setting angle (`±(90° - |β|_eff)`), keeping `q_X` safely clear of `z_column`.
     - `mr_ae20_4axis_grinder` (`XY+C / Z`, no motorized `B`): derives an in-memory manual wheelhead swivel fixture setup on `J_Wheel_Mount` (`allow_4axis_manual_swivel_setup=True`, leaving disk `machine.json` and `LTC0_TOOL_SETTER` `IN20` geometry `100%` untouched) and explicitly rejects physically impossible coaxial `Ø100–150 mm` positive-rake fluting when `allow_4axis_manual_swivel_setup=False`.
2. **Multi-Wheel Complete Tool Manufacturing (`complete_tool_multiwheel`):**
   - Single unified `.nc` + `Smc606MotionPlan` package executing:
     `T1 M6` (Fluting wheel `1A1`/`12V9`/`11V9`) -> `LTC0/IN20` (`single_shot_in20`) Setter Probe -> Multi-Pass (`Rough -> Finish -> Spark-Out`) Fluting-from-Solid across `1..Z` flutes -> `M5` Spindle Stop + Safe Retracted Tool-Change Station -> `T2 M6` (Relief/Finishing wheel `11V9`/`12V9`/`1A1`) -> Peripheral Helical OD Primary/Secondary Relief + End-Face / Corner-Radius / Ball-Nose / 4-Axis Corner-Chamfer finishing.

### M15.2 — Transverse Radial Rake, Core-Taper & Gullet Chip-Space Metrology + Certification Gate & SIL
1. **`GrindingSubtractivePlugin` (`grinding_subtractive.py`):**
   - Extend `inspect_radial_cross_section` (and add `slice_mode="flute_gullet"` dispatch in `inspect_result` while keeping `M3/M10/M13/M14` `100%` backward-compatible) to extract on transverse `Z_work = z_slice` loops:
     - `measured_radial_rake_deg` (exact hook angle relative to inward radial ray at the cutting-edge apex `(u_apex, v_apex)`),
     - `measured_core_diameter_mm` & `web_thickness_ratio` (`core_diameter_mm / nominal_diameter_mm`),
     - `gullet_area_mm2` (per-flute sector chip-space area in `mm²`, exact for both equal and unequal pitches) & `total_chip_space_area_mm2`,
     - `open_core_defect` (breached center web / severed island) and `rake_hook_overcut` (excessive hook undercut, severed wedge land beneath cutting edge, or adjacent-flank gouging).
2. **`grinder_cert_gate.py` & `smc606_sil_runner.py`:**
   - Extend `CertificationTargets`, `RadialFluteSliceResult`, `RadialSliceCertificationSummary`, and `GrinderCertificationReport` for axial `core_taper` schedules, `target_radial_rake_deg`, `min_gullet_area_mm2`, `web_thickness_ratio`, and multi-wheel pocket resolution (`wheel_pockets: Mapping[str, GrinderWheelRecipe]`).
   - Partition multi-wheel frame runs across `M6` transitions without resetting cumulative `GrindingSubtractivePlugin` stock, auditing `spindle_on == False` and collision-free clearance at every wheel change (`tool_change_retract_safe == True`).
   - Support `phase="tool_change"` dynamic wheel hot-swapping in `run_smc606_closed_loop_sil` over `127.0.0.1`.

### M15.3 — Multi-Wheel `SMC604/606` `PVT` Post (`ReviewOnly=1`), Bench SIL, FastAPI & Studio UX
1. **`smc600_pvt_post.py` & `smc600_bench_sil.py`:**
   - Add `StepKind = 5` safe wheel-change stage transition in `.bas` (`SMCCheckDone` + `SMCCheckDoneMulticoor` confirmed stopped at retracted station before advancing to next wheel's `PVT` tables), preserving `1,014` PE SDK symbol & BASIC call-arity verification, `overshoot == 0.0`, `ReviewOnly = 1`, and `allow_live_hardware = False`.
   - Extend `Smc600PvtLoopbackBenchHarness`, `Smc600HmiModbusClient`, and `run_smc600_pvt_bench_sil` to execute multi-wheel stage transitions + `4/5`-axis `PVT` tables over `127.0.0.1` (`SIL_SIMULATED_PASS`) without touching `docs/evidence/smc604-606-bench-status.json`.
2. **FastAPI (`server/app.py`) & Frontend (`GcodeDebuggerPanel.tsx`, `MetrologyPanel.tsx`, `App.tsx`):**
   - Add `POST /api/machines/{machine_id}/cam/synthesize-fluting-from-solid` with multi-wheel pocket registration in `tooling_manager` so session timeline scrubbing swaps 3D wheel solids dynamically.
   - Add compact Fluting-from-Solid / Multi-Wheel Complete Tool controls (`Radial Rake °`, `Core Start/End Ø`, `Secondary Wheel T2`) in `GcodeDebuggerPanel.tsx` and `Radial Rake (°)`, `Core Ø / Web %`, `Gullet Area (mm²)` readouts in `MetrologyPanel.tsx` while keeping `?embed=true` `100%` intact.

### M15.4 — `verify_gate.ps1` (`M15` + `All`), Governance Docs & Clean Git Commit
- Extend `scripts/verify_gate.ps1` in strict Windows PowerShell 5.1 syntax (`M15` + `All`), verify `100%` pass with `-CheckGitCleanOutsideStudio`, update `docs/02-STATUS.md` & `docs/01-ROADMAP-AND-MILESTONES.md`, and commit cleanly on `main`.

---

## 2. Strict TDD Execution Sequence (`Red -> Green -> Refactor`)

1. **Cycle 1 (`M15.2` Metrology & Cert Gate):** Failing analytical tests for `+12° / 0° / -5°` radial rake, axial `core_taper`, `gullet_area_mm2`, `web_thickness_ratio`, `open_core_defect`, `rake_hook_overcut`, and `M3/M10/M13/M14` compatibility -> implement in `grinding_subtractive.py` & `grinder_cert_gate.py`.
2. **Cycle 2 (`M15.1 + M15.2` Fluting-from-Solid & Multi-Wheel Complete Tool Cycle + `127.0.0.1` SIL):** Failing tests across 4-axis & 5-axis, `Ø4–20 mm`, `-5°..+18°` rake, core taper, equal & `[0, 85, 180, 265]+C0` unequal flutes, worn `1A1`/`11V9`/`12V9` wheels, multi-wheel `T1 -> M6 -> T2` complete tool cycle, and unsafe `M6` rejection -> implement `fluting_from_solid_synthesizer.py`, multi-wheel cert gate & `smc606_sil_runner.py`.
3. **Cycle 3 (`M15.3` Multi-Wheel `PVT` Post, Bench SIL, FastAPI & Frontend UX):** Failing tests for multi-wheel `.pvt.json`/`.bas` (`ReviewOnly=1`, `1,014` SDK symbols, `overshoot == 0.0`), `run_smc600_pvt_bench_sil` (`SIL_SIMULATED_PASS`), FastAPI endpoint, and frontend Vitest suite (`?embed=true` intact) -> implement across backend & frontend.
4. **Cycle 4 (`M15.4` Gate, Docs & Git):** Extend `verify_gate.ps1`, run full `-Milestone All -CheckGitCleanOutsideStudio`, update docs, and commit on `main`.
