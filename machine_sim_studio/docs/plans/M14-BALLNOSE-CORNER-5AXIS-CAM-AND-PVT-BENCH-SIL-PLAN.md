# M14 — Parametric 5-Axis Ball-Nose & Corner-Radius (`Toroidal`) Swept-Envelope CAM (`XYZ+B+C`), Meridional Profile Metrology & `SMC606` Multi-Axis `PVT` Bench SIL (`ReviewOnly=1`)

- **Milestone:** `M14`
- **Status:** `COMPLETED_AND_VERIFIED_GREEN` *(2026-11-27)*
- **Frozen Contracts:** `docs/contracts/*.v1.1.*` (`100%` read-only), `backend/src/machine_sim/core/*.py` (`100%` untouched), `manifold3d` stability fixes in `grinding_subtractive.py` & `headless_batch.py` (`100%` preserved), `allow_live_hardware = False` & `ReviewOnly = 1` hard-locked.
- **Workspace Boundary:** `100%` read-only outside `machine_sim_studio/` (`2,483` files outside `machine_sim_studio/` — including `examples/smc600/*` and `docs/evidence/*` — strictly untouched).

---

## 1. Architecture, Kinematics & Safety Design

### M14.1 — Parametric 5-Axis `XYZ+B+C` Ball-Nose & Corner-Radius CAM (`backend/src/machine_sim/cam/ballnose_5axis_synthesizer.py`)
- **Supported Tooling & Machine Topologies:**
  - `custom_5axis_xyzbc_grinder` (simultaneous 5-axis `XYZ+B+C`, `motion_domain="xyz_b_c_swept"`):
    - **Ball-Nose (`ball_nose`):** `Ø4–20 mm` (`R_ball = D_eff / 2 = 2..10 mm`), `2 / 3 / 4+` equal or unequal `flute_c_angles_deg` (e.g. `[0, 85, 180, 265]`) + `c0_datum_deg`, Ball-Nose Primary/Secondary Relief + 5-axis Ball Gash + `C1`-joined Peripheral Helical OD Relief.
    - **Corner-Radius / Toroidal (`corner_radius`):** `Ø4–20 mm` with `R_corner = 0.5..4.0 mm` (`R_corner < D_eff / 2`), Complete Regrind joining Flat End-Face (`r: 0..R_flat`) -> Toroidal Corner Arc (`R_corner`) -> Peripheral Helical OD (`XYZ+C`).
  - `mr_ae20_4axis_grinder` (4-axis without `B` axis):
    - Explicit `ValueError` rejection when full 5-axis `ball_nose` or `corner_radius` spherical/toroidal interpolation is requested on a machine lacking axis `B`.
    - Safe 4-axis degenerate **`corner_chamfer`** mode (`chamfer_width_mm × chamfer_angle_deg` parametric `XYZ+C` bevel chamfer joining flat end-face to helical OD) verified collision-free.
  - Supports radial wear compensation on workspace `1A1`, `11V9`, `12V9` wheels, multi-pass `Rough -> Finish -> Spark-Out`, and `LTC0_TOOL_SETTER` (`IN20`, `single_shot_in20`) probing.
- **Exact `C1`-Continuous 3D Cutting Edge & 5-Axis Contact Law:**
  - Constant-lead unwrapped `C` law `C_k(σ) = C_{k,0} + (360° * tan(β) / (π * D_eff)) * (z(σ) - z_hel_start)` preserves strictly monotonic unwrapped `C` (never wrapping `+358° -> -2°`), matches the cylindrical helix derivative identically at `z = z_center` (`blend gouge = 0`), and remains smooth and bounded as `r -> 0` (flat end-face / ball apex).
  - Solves exact 5-axis `XYZ+B+C` wheel rim contact (`B(γ) ∈ [+3.5°, +35°]` for relief, negative `B` rake envelope for ball/corner gash) keeping `q_X < +35 mm` (`> 15 mm` clear of `z_column`), `> 40 mm` clear of `tool_setter`, and `> 7 mm` clear of `workhead_collet`.

### M14.2 — Meridional & Normal-Plane Ball/Corner Metrology & Gate/SIL Extensions (`grinding_subtractive.py`, `grinder_cert_gate.py`, `smc606_sil_runner.py`)
- **`GrindingSubtractivePlugin.inspect_ball_nose_metrology` & `inspect_result` (`slice_mode="ball_meridional"`):**
  - Preserves `100%` backward compatibility with `M3 / M10` end-face and `M13` `radial_od` contracts.
  - Extracts the 3D cutting-edge space curve (`cutting_edge_3d`), projected meridional profile (`meridional_profile_2d`), and normal-plane cross-sections (`u_axis = e_θ(φ)`, `v_axis = N_surf(γ)`, `normal = -t_merid(γ)`) along the ball/corner arc.
  - Measures `measured_nose_radius_mm`, `nose_profile_max_dev_mm`, `ball_primary_clearance_deg`, `ball_secondary_clearance_deg`, `ball_land_width_mm`, and detects `center_gouge_detected` (chisel/apex gouge) and `blend_gouge_detected` (step/kink at nose-to-helix transition).
- **Certification Gate & Loopback `127.0.0.1` SIL (`allow_live_hardware=False`):**
  - Extends `CertificationTargets`, `GrinderCertificationReport`, and `run_smc606_closed_loop_sil` with `ball_nose_results` (`all_ball_flutes_in_tolerance`), certifying `verdict == "PASS"` across all `1..Z` flutes and watertight 2-manifold STL output.

### M14.3 — 5-Axis `XYZ+B+C` `PVT` Post (`SMC606-BAS`, `ReviewOnly=1`), `PVT` Bench SIL & Studio UX
- **Multi-Knot Monotone Cubic-Hermite (`PCHIP`) 5-Axis `PVT` Post (`smc600_pvt_post.py`):**
  - Coalesces contiguous `xyz_b_c_swept` segments into synchronized 5-axis `PVT` tables (`axes=["X","Y","Z","C","B"]`, `axis_indices=[0,1,2,3,4]`, `SMCPvtTableUnit` + `SMCPvtMove`) parameterized by physical 5-axis contact arc length `mm` with Fritsch–Carlson monotone slopes (`overshoot == 0.0`), verified against all `1,014` PE SDK symbols + BASIC call arity audit, firmware feed-metric invariance, and hard-locked `ReviewOnly=1` / `allow_live_hardware=False`.
  - Guards `compile_smc600_basic_package` to reject `xyz_b_c_swept` with clear guidance to use `compile_smc600_pvt_package`.
- **Loopback `127.0.0.1` Multi-Axis `PVT` Bench SIL (`smc600_bench_sil.py`):**
  - Extends `Smc600LoopbackBenchHarness`, `Smc600HmiModbusClient`, and adds `run_smc600_pvt_bench_sil` to qualify 4-axis (`XYZ+C`, `SMC604-BAS`) and 5-axis (`XYZ+B+C`, `SMC606-BAS`) `PVT` programs over `HMI <-> SMC600 Protocol v1` (`127.0.0.1`, `SIL_SIMULATED_PASS`, `hardware_connected=False`, zero edits to `docs/evidence/smc604-606-bench-status.json`).
- **FastAPI & Studio UX (`server/app.py`, `GcodeDebuggerPanel.tsx`, `MetrologyPanel.tsx`, `App.tsx`):**
  - Adds `POST /api/machines/{machine_id}/cam/synthesize-ballnose-5axis` + artifact caching, compact ball/corner cycle & nose-radius controls in `GcodeDebuggerPanel.tsx`, and 1-click switcher between `End-Face`, `Radial OD`, and `Ball/Corner Profile` in `MetrologyPanel.tsx` (`?embed=true` preserved `100%`).

### M14.4 — `verify_gate.ps1` (`M14` + `All`), Governance Docs & Git Commit
- Extends `scripts/verify_gate.ps1` in strict Windows PowerShell 5.1 syntax (`"M14"` in `[ValidateSet]` and `"All"`), passes `verify_gate.ps1 -Milestone All -CheckGitCleanOutsideStudio`, updates `02-STATUS.md` & `01-ROADMAP-AND-MILESTONES.md`, and commits cleanly on `main`.

---

## 2. TDD Execution Checklist (`Red -> Green -> Refactor`)

- `[x]` **Cycle 1 (`M14.2` Meridional & Normal-Plane Ball/Corner Metrology):** Write failing unit tests in `backend/tests/test_m14_ballnose_5axis_cam_metrology_and_pvt_sil.py` against analytical ground-truth 3D ball-nose & toroidal solids (`measured_nose_radius_mm`, `nose_profile_max_dev_mm`, `ball_primary_clearance_deg`, `ball_secondary_clearance_deg`, `ball_land_width_mm`, `cutting_edge_3d`, `center_gouge_detected`, `blend_gouge_detected`, `M3/M10/M13` backward compatibility) -> verify `RED` -> implement in `grinding_subtractive.py`, `grinder_cert_gate.py`, `smc606_sil_runner.py` -> verify `GREEN`.
- `[x]` **Cycle 2 (`M14.1 + M14.2` 5-Axis `XYZ+B+C` Ball-Nose & Toroidal CAM + Cert Gate + `127.0.0.1` SIL):** Add failing tests for `synthesize_ballnose_5axis_cam` (`C1` nose-to-helix continuity, monotonic unwrapped `C`, `Ø4–20 mm`, `R_ball=2..10 mm`, `R_corner=0.5..4.0 mm`, equal & `[0, 85, 180, 265]+C0` flutes, worn `1A1`/`11V9`/`12V9` wheels, 4-axis explicit rejection vs safe `corner_chamfer`, watertight `PASS` + `127.0.0.1` SIL) -> verify `RED` -> implement `ballnose_5axis_synthesizer.py` -> verify `GREEN`.
- `[x]` **Cycle 3 (`M14.3` 5-Axis `PVT` Post, `PVT` Bench SIL, FastAPI & Studio UX):** Add failing backend & frontend tests (`compile_smc600_pvt_package` on `xyz_b_c_swept`, `1,014` SDK symbols + arity check, `overshoot == 0.0`, metric invariance, `ReviewOnly=1`, 4-axis & 5-axis `PVT` Bench SIL over `127.0.0.1`, FastAPI `/cam/synthesize-ballnose-5axis`, `frontend/tests/m14Ballnose5AxisAndMeridionalUx.test.ts`) -> verify `RED` -> implement -> verify `GREEN`.
- `[x]` **Cycle 4 (`M14.4` Full Gate, Docs & Commit):** Extend `scripts/verify_gate.ps1` (`M14` + `All`), pass `verify_gate.ps1 -Milestone All -CheckGitCleanOutsideStudio`, update `02-STATUS.md` & `01-ROADMAP-AND-MILESTONES.md`, mark plan `COMPLETED_AND_VERIFIED_GREEN`, and commit cleanly on `main`.
