# M13 — Parametric Helical Peripheral OD Relief & End-Gash CAM (`XYZ+C`), Transverse Radial 2D Metrology & `SMC604/606` Time-Explicit `PVT` (`ReviewOnly=1`) Post-Processor

- **Milestone:** `M13`
- **Status:** `COMPLETED_AND_VERIFIED_GREEN` *(2026-11-26)*
- **Frozen Contracts:** `docs/contracts/*.v1.1.*` (`100%` read-only), `backend/src/machine_sim/core/*.py` (`100%` untouched), `manifold3d` stability fixes in `grinding_subtractive.py` & `headless_batch.py` (`100%` preserved), `allow_live_hardware = False` & `ReviewOnly = 1` hard-locked.
- **Workspace Boundary:** `100%` read-only outside `machine_sim_studio/` (`2,483` files outside `machine_sim_studio/` — including `examples/smc600/*` and `docs/evidence/*` — strictly untouched).

---

## 1. Architecture, Kinematics & Safety Design

### M13.1 — Parametric Helical Peripheral OD Relief & End-Gash CAM Synthesizer (`backend/src/machine_sim/cam/helical_flute_synthesizer.py`)
- **Supported Topologies & Tooling Envelope:**
  - `mr_ae20_4axis_grinder` (4-axis `XY+C / Z`, fixed `-8°` tilted wheelhead) and `custom_5axis_xyzbc_grinder` (5-axis `XY+B+C / Z`).
  - `Ø4–20 mm` end mills, `helix_angle_deg = 25°..45°`, `2 / 3 / 4+` equal or unequal `flute_c_angles_deg` (e.g. `[0, 85, 180, 265]`) + `c0_datum_deg`.
  - Wear-compensated `1A1`, `11V9`, `12V9` wheels (`effective_diameter_mm = diameter_mm - 2 * current_wear_mm`), multi-pass `Rough -> Finish -> Spark-Out`, and single-shot virtual setter touch-off (`LTC0_TOOL_SETTER` -> `IN20`, `single_shot_in20`).
- **Exact `SE(3)` Helical Kinematics & Non-Gouging Guarantee:**
  - Enforces exact helical pitch synchronization `ΔC = 360° * ΔZ_tool * tan(helix_angle) / (π * D_eff)` with strictly monotonic unwrapped `C` (never wrapping `+358°` into `-2°` or folding across `360° -> 0°`).
  - Phase-locks helical flute azimuths at `Z_work = stickout_mm` to the `M11` end-face cutting-edge apexes on both 4-axis and 5-axis kinematics, enabling standalone `helical_od_gash` or unified `complete_regrind` (`End-Face Relief + End Gash + Helical Gullet & OD Primary/Secondary Relief`).
  - Solves supporting-rim contact along the front wheel boundary so `a_wheel · N_helix < 0` across all `β ∈ [25°, 45°]` and `α > 0`, eliminating axial wheel-body overcutting and keeping `> 5 mm` collet clearance while respecting adjacent-flute chord bounds on unequal pitches.

### M13.2 — Transverse Radial 2D Metrology & Expanded CAM Certification + SIL (`grinding_subtractive.py`, `grinder_cert_gate.py`, `smc606_sil_runner.py`)
- **`GrindingSubtractivePlugin.inspect_radial_cross_section` & `inspect_result` (`slice_mode="radial_od"`):**
  - Preserves `100%` backward compatibility with `M3 / M10 / M11` end-face queries while slicing perpendicular to the tool axis at `Z_work = z_slice_mm` across multiple axial heights.
  - Computes exact `measured_outer_diameter_mm` (`OD`), exact point-to-segment `core_diameter_mm`, `od_primary_clearance_deg`, `od_secondary_clearance_deg`, `od_land_width_mm`, and flags peripheral relief `undercut_detected` (negative/zero clearance, polar heel drag beyond cutting circle, narrow land, overhang) and `overcut_detected` (chipped/gouged cutting edge or severed core web).
- **Closed-Loop Gate & Loopback SIL (`127.0.0.1`, `allow_live_hardware=False`):**
  - Extends `CertificationTargets`, `GrinderCertificationReport`, and `run_smc606_closed_loop_sil` with multi-height `radial_slice_results` (`all_radial_slices_in_tolerance`), confirming `verdict == "PASS"` across all `1..Z` flutes and watertight 2-manifold post-grind STL output.

### M13.3 — Time-Explicit `PVT` Post-Processor (`backend/src/machine_sim/cam/smc600_pvt_post.py`) & Studio 1-Click UX
- **Common-Timebase `PVT` Generator & Cubic-Hermite Verifier (`spec-smc604-606-feed-latch-bench` §2.2):**
  - Solves synchronized `XYZ+C` (`xyz_c_helical`) segments into explicit per-axis `(Time, Pos, Vel)` tables (`SMCPvtTableUnit` + `SMCPvtMove`) with `ReviewOnly=1` and `allow_live_hardware=False` hard-locked, verified statically against all `1,014` PE SDK symbols in `docs/evidence/smc600-sdk-exports.json`.
  - Proves firmware feed-metric invariance (`joint_units` vs `xyz_leader` vs `pulse_space`), enforces per-axis velocity/acceleration/deceleration/pulse-rate caps, and analytically verifies cubic-Hermite `overshoot == 0.0` with exact helical ratio lock `C(t) - C_0 == k_helix * ΔZ_tool(t)`.
- **FastAPI & Studio UX (`server/app.py`, `GcodeDebuggerPanel.tsx`, `MetrologyPanel.tsx`, `App.tsx`):**
  - Adds `POST /api/machines/{machine_id}/cam/synthesize-helical-regrind` and caches `.nc`, `.pvt.json`, `.bas` (`ReviewOnly=1`), `.hmi_recipe.json`, `.cert.json`, `_ground.stl` under `/cam/latest/{artifact_kind}` (`pvt` / `bas` / `nc` / `json` / `stl`).
  - Adds compact cycle mode & helix controls in `GcodeDebuggerPanel.tsx` and 1-click `End-Face Slice` <-> `Radial OD Slice` switching in `MetrologyPanel.tsx` while keeping `?embed=true` `100%` unchanged.

### M13.4 — `verify_gate.ps1` (`M13` + `All`), Governance Docs & Git Commit
- Extends `scripts/verify_gate.ps1` in strict Windows PowerShell 5.1 syntax (`"M13"` in `[ValidateSet]` and `"All"`).
- Passes `verify_gate.ps1 -Milestone All -CheckGitCleanOutsideStudio` with `2,483` outside-studio files untouched and `v1.1.0-hardened` intact at `4534a66`, updates `02-STATUS.md` & `01-ROADMAP-AND-MILESTONES.md`, and commits cleanly on `main`.

---

## 2. TDD Execution Checklist (`Red -> Green -> Refactor`)

- `[x]` **Cycle 1 (`M13.2` Radial 2D Metrology):** Write failing unit tests in `backend/tests/test_m13_helical_cam_radial_metrology_and_pvt.py` for `inspect_radial_cross_section` & `inspect_result(slice_mode="radial_od")` against analytical ground-truth 3D helical solids (`OD`, `core_diameter_mm`, `od_primary_clearance_deg`, `od_secondary_clearance_deg`, `od_land_width_mm`, polar heel-drag `undercut`, chipped-edge `overcut`, and `M3/M10` backward compatibility) -> verify `RED` -> implement in `grinding_subtractive.py` -> verify `GREEN`.
- `[x]` **Cycle 2 (`M13.1 + M13.2` Helical OD & End-Gash CAM + Certification + Loopback SIL):** Add failing tests for `synthesize_helical_regrind_cam` (`ΔC` formula, monotonic `C` unwrap without `+358° -> -2°`, `Ø4–20 mm`, `β = 25°..45°`, equal & `[0, 85, 180, 265]+C0` unequal flutes, worn `1A1`/`11V9`/`12V9` wheels, 4-axis & 5-axis `PASS`, Complete Regrind with `M11` End-Face, and `127.0.0.1` SIL) -> verify `RED` -> implement `helical_flute_synthesizer.py` + radial gate/SIL extensions -> verify `GREEN`.
- `[x]` **Cycle 3 (`M13.3` `SMC604/606` `PVT` Post-Processor, FastAPI & Studio UX):** Add failing backend tests for `compile_smc600_pvt_package` & `verify_pvt_table_kinematics` (`SMCPvtTableUnit` + `SMCPvtMove`, `1,014` SDK symbols & exact BASIC call arities, runtime `BasePos` zero-jump PVT anchoring, 5-axis `B` PVT support, `ReviewOnly=1`, `allow_live_hardware=False`, metric invariance, per-axis caps, `overshoot == 0.0`, `compile_smc600_basic_package` helical guard), FastAPI `/cam/synthesize-helical-regrind` + `.pvt.json` artifact endpoints, and frontend tests (`frontend/tests/m13HelicalPvtAndRadialUx.test.ts`, `71/71` FE tests) -> verify `RED` -> implement `smc600_pvt_post.py`, `smc600_basic_post.py`, `app.py`, and Studio UI -> verify `GREEN`.
- `[x]` **Cycle 4 (`M13.4` Full Gate, Docs & Commit):** Extend `scripts/verify_gate.ps1` (`M13` + `All`), pass `verify_gate.ps1 -Milestone All -CheckGitCleanOutsideStudio` (`400/400`, `169/169 pytest`, `71/71` FE tests), update `02-STATUS.md` & `01-ROADMAP-AND-MILESTONES.md`, mark plan `COMPLETED_AND_VERIFIED_GREEN`, and commit cleanly on `main`.
