# Milestone M6 Plan — Multi-Machine Expansion: Fiber Laser Tube & 5-DOF 3P2R Robots

- **Status:** `IN_PROGRESS` (Final Milestone — User approved M5 on 2026-11-25)
- **Role Separation:** Coordinator (`Carbon High`) owns planning, frozen contracts, and independent Gatekeeper verification (`verify_gate.ps1 -Milestone M6` & `-Milestone All`). Implementer Workers (`brand-implementer`, pinned to `Neon XHigh`) execute TDD strictly within disjoint file ownership boundaries.
- **Hard Architectural Invariants:**
  1. **ZERO modifications to `backend/src/machine_sim/core/`** (proving true Universal Platform generality across Grinders, Pressbrake, Laser Tube, Arc Welder, and Spray Painter on one unmodified Headless Core!).
  2. **ZERO modifications to `docs/contracts/`** (`v1.1.0-frozen`).
  3. **ZERO modifications outside `machine_sim_studio/`** (2,483 pre-existing files untouched).
  4. All 3 new machine manifests MUST validate against `docs/contracts/machine-manifest.v1.1.schema.json` and `MachineManifest.load_file(...)`, export watertight `.glb` link solids, and run cleanly over REST + 60 Hz `/ws/sim` + binary `0x01` workpiece mesh stream.
  5. **Strict Safety Defaults:** Every process safety trip (`TIP_CRASH_TRIP`, `CHUCK_SYNC_ERROR`, `WELD_CABLE_TWIST_LIMIT_EXCEEDED`, `TOUCH_SENSE_ARC_INTERLOCK`, `BOOTH_FAN_INTERLOCK_TRIP`) emits proper v1.1 `CollisionLevel` events (`CRITICAL` / `ADVISORY` / `PROCESS` / `GUARD_TRIP`).

---

## 1. Mandatory Reference Inputs & Engineering Alignment

1. **Fiber Laser Tube (`laser_tube`):** `docs/spec-smc606-iec-fiber-laser-tube-controller-2026-11-23.md`
   - Dual synchronized rotary chucks: `J_A1` (main chuck, unwrapped continuous deg around `+Y`) and **`J_A2` mimicking `J_A1`** (`mimic: { "joint": "J_A1", "multiplier": 1.0, "offset": 0.0 }`), plus chuck sync monitoring (`|A1 - A2| > 0.3°` → `CRITICAL` `CHUCK_SYNC_ERROR`).
   - Capacitive height sensor on `laser_nozzle` → PLC **`ENC5` at `0.001 mm` (`1 µm`) resolution** (`enc5_counts = round(standoff_mm * 1000)`, `height_measured_mm = enc5_counts * 0.001`), supporting `bFreezeZ` corner-roll freeze gate and `Tip Crash Trip` (`< 0.25 mm`).
   - Raycast kerf along torch axis (`-Z` in nozzle frame → Workpiece Local Frame) using exact vectorized NumPy Möller–Trumbore ray-triangle intersection (zero optional external ray dependencies).
   - **Opposite-wall perforation check:** Detects when the active laser beam pierces through the front tube wall and impacts the opposite inner tube wall above residual-power threshold → emits `OPPOSITE_WALL_PERFORATION` warning (`ADVISORY` or `CRITICAL` when overpower/unshielded) with exact 3D hit coordinates on the far wall.
   - **Zero-Speed Laser Gate:** Cutting mode (`piercing=False`) suppresses active cutting when `v_tcp < 0.5 mm/s` or `gas_ok=False`.
   - Subtractive kerf slot cut on hollow rectangular or round tube `manifold3d.Manifold` (clamped cleanly through front wall thickness so hollow geometry stays watertight) + binary `0x01` mesh export.

2. **5-DOF 3P2R Arc Welding Robot (`welder_3p2r`):** `docs/spec-smc606-iec-5dof-3p2r-welding-robot-controller-2026-11-24.md`
   - Exact right-handed `+Z` up `3P2R` (`X, Y, Z, R, T` + optional 6th axis `P1` workpiece positioner) matching Spec §4.1–4.2 (Karupusamy 2024 corrected):
     - `J_X` (`[1,0,0]`, `[0, 1000]`), `J_Y` (`[0,1,0]`, `[0, 1000]`), `J_Z` (`[0,0,1]`, `[0, 800]`).
     - `J_R` (`[0,0,1]`, `[-270, 270]` deg — yaw around `+Z`), `J_T` (`[0,-1,0]`, `[-145, 145]` deg — tilt from `-Z` toward `+e_r(R)`).
     - Exact link offsets matching Spec §4.5 (`d_x = 0, d_y = 0, d_z = 600, L_r = 0, L_y = 85, L_t = 220 mm`):
       - $\mathbf{u}(\theta_R, \theta_T) = [\cos\theta_R \sin\theta_T,\; \sin\theta_R \sin\theta_T,\; -\cos\theta_T]^T$
       - $P_x = q_x + d_x + (L_r + L_t \sin\theta_T)\cos\theta_R - L_y \sin\theta_R$
       - $P_y = q_y + d_y + (L_r + L_t \sin\theta_T)\sin\theta_R + L_y \cos\theta_R$
       - $P_z = q_z + d_z - L_t \cos\theta_T$
     - Closed-form `fk_3p2r` and `ik_3p2r` verified to `< 1e-12 mm` round-trip accuracy AND exact agreement with `KinematicTreeSolver` FK!
   - **Swept 3D Weld Bead along `TCP` when `DO_ArcStart = TRUE`:**
     - Bead width scales with `weave_amp_mm` (trapezoidal weave `calc_trapezoidal_weave`) and **inversely with `v_tcp`** (`w_bead = base_width(v_tcp) + 2 * weave_amp_mm`, where slower travel deposits wider/taller bead and faster travel narrows it; zero-speed spot dwell forms a finite crater bead).
     - Builds watertight 3D swept bead segments (`manifold3d`) combined onto the workpiece solid and streams via binary `0x01` + structured bead segment overlay.
   - **Torch Tilt Cone & `R ±270°` Cable-Twist Monitoring:**
     - Computes torch tilt angle vs workpiece surface normal and emits torch tilt cone metadata (apex, axis, half-angle, stick-out).
     - `|R| >= 240°` and `|R| <= 270°` → `ADVISORY` (`WELD_CABLE_TWIST_WARNING`, recommend Cable Unwind).
     - `|R| > 270°` → `CRITICAL` (`WELD_CABLE_TWIST_LIMIT_EXCEEDED`).
     - Safety interlock: `DO_ArcStart = TRUE` AND `DO_TouchSenseRelay = TRUE` → `CRITICAL` (`TOUCH_SENSE_ARC_INTERLOCK`).

3. **5-DOF 3P2R Spray Painting Robot (`painter_3p2r`):** `docs/spec-smc606-iec-5dof-3p2r-spray-painting-sensorless-teaching-controller-2026-11-24.md`
   - Overhead purged-plenum `+Z` up `3P2R` truss (`X: [0, 2500]`, `Y: [0, 1200]`, `Z: [0, 1000]`, `R: [-240, 240]`, `T: [-135, 135]`, optional `P1` turntable) with Center-Pivot wrist (`L_r = 0, L_y = 0, L_t = 180 mm`) and translucent `booth_glass_hood` (`SHELL_HOOD`, `default_visibility: "XRAY_GHOST"`, `xray_alpha: 0.18`).
   - **Elliptical Spray Cone Raycast & Per-Vertex Thickness Accumulation `Δh_v (um)`:**
     - Target workpiece panel subdivided into a clean 2D surface grid (e.g., `600 × 400 × 18 mm`, `31 × 21 = 651` front surface vertices) so deposition thickness `Δh_v (um)` is tracked per surface vertex.
     - Active only when `DO_Fluid_Needle = TRUE`, `DO_Atomizing_Air = TRUE`, and `DI_BoothFan_OK = TRUE` (`DO_Fluid_Needle && !DO_Atomizing_Air` → `ADVISORY` `ANTI_SPIT_AIR_NOT_READY`; `!DI_BoothFan_OK` → `CRITICAL` `BOOTH_FAN_INTERLOCK_TRIP`).
     - Elliptical cone (`fan_half_angle_major_deg ≈ 25°`, `fan_half_angle_minor_deg ≈ 6°`, nominal standoff `200 mm`, active range `80 .. 450 mm`) with sub-stepped motion along `t_work_tool_prev -> t_work_tool_curr`, raycast occlusion check, incidence cosine $\cos\phi_i$, inverse-square distance falloff, and 2D elliptical Gaussian deposition profile.
     - **Under-Spray & Run-Sag Defect Classification:**
       - `under_spray`: `0 < h_v < min_target_um` (default `40 um`) or `uncoated` (`h_v == 0`).
       - `nominal`: `min_target_um <= h_v <= run_sag_um` (default `40 .. 120 um`).
       - `run_sag`: `h_v > run_sag_um` (`> 120 um`) → emits `ADVISORY` (`SPRAY_RUN_SAG_DETECTED`).
     - Exposes live `thickness_um` grid values + bounds inside `process_overlay.spray_painting` for real-time 3D vertex-color heatmap rendering, plus pure `smooth_zero_phase_binomial` & `compress_trajectory_rdp_iterative` post-processing utilities from Spec §4.4.

---

## 2. Locked Additive Wire Contract (`SimStateFrame.process_overlay` v1.1)

Conforms strictly to `wire-protocol.v1.1.schema.json` (`SimStateFrame.additionalProperties: true`, zero modifications to frozen contracts).

```json
{
  "process_overlay": {
    "kind": "laser_tube" | "welder_3p2r" | "painter_3p2r",
    "laser_tube": {
      "beam_active": true,
      "beam_origin_world": [0, 0, 120],
      "beam_hit_world": [0, 0, 40],
      "opposite_wall_hit_world": [0, 0, -40],
      "opposite_wall_perforation": false,
      "capacitive_height_mm": 1.000,
      "enc5_counts": 1000,
      "freeze_z": false,
      "tip_crash": false,
      "chuck_sync_error_deg": 0.0,
      "power_pct": 80.0,
      "kerf_width_mm": 0.2,
      "kerf_points_local": [[0, 10, 40]]
    },
    "welder_3p2r": {
      "arc_active": true,
      "torch_tip_world": [400, 300, 120],
      "torch_axis_world": [0, 0, -1],
      "torch_tilt_deg": 15.0,
      "torch_cone_half_angle_deg": 22.0,
      "torch_stickout_mm": 15.0,
      "bead_width_mm": 7.5,
      "bead_height_mm": 2.4,
      "weave_amp_mm": 2.0,
      "v_tcp_mm_s": 10.0,
      "wrist_r_deg": 120.0,
      "cable_twist_level": "NORMAL" | "ADVISORY" | "CRITICAL",
      "bead_segments_local": [
        { "p0": [0,0,0], "p1": [10,0,0], "width_mm": 7.5, "height_mm": 2.4 }
      ]
    },
    "painter_3p2r": {
      "spray_active": true,
      "atomizing_air": true,
      "booth_fan_ok": true,
      "gun_tip_world": [500, 300, 320],
      "gun_axis_world": [0, 0, -1],
      "fan_major_axis_world": [0, 1, 0],
      "fan_minor_axis_world": [1, 0, 0],
      "fan_half_angle_major_deg": 25.0,
      "fan_half_angle_minor_deg": 6.0,
      "standoff_mm": 200.0,
      "min_target_um": 40.0,
      "nominal_target_um": 70.0,
      "run_sag_um": 120.0,
      "min_um": 0.0,
      "mean_um": 58.2,
      "max_um": 102.4,
      "coverage_pct": 86.5,
      "under_spray_count": 42,
      "nominal_count": 560,
      "run_sag_count": 0,
      "heatmap_grid": {
        "rows": 21,
        "cols": 31,
        "origin_local": [-300, -200, 18.0],
        "u_axis_local": [1, 0, 0],
        "v_axis_local": [0, 1, 0],
        "width_mm": 600.0,
        "height_mm": 400.0,
        "thickness_um": [0.0, 12.5, "..."]
      }
    }
  }
}
```

---

## 3. Parallel Worker Split & Strict Disjoint File Ownership

### Worker A — `M6 Backend Plugins & 3 Machines Implementer` (`brand-implementer`, `Model: "inherit"` -> `Neon XHigh`)
**Owned paths (WRITE):**
- `machine_sim_studio/machines/laser_tube/machine.json`
- `machine_sim_studio/machines/laser_tube/sample_cycle.json`
- `machine_sim_studio/machines/welder_3p2r/machine.json`
- `machine_sim_studio/machines/welder_3p2r/sample_cycle.json`
- `machine_sim_studio/machines/painter_3p2r/machine.json`
- `machine_sim_studio/machines/painter_3p2r/sample_cycle.json`
- `machine_sim_studio/backend/src/machine_sim/plugins/laser_tube.py`
- `machine_sim_studio/backend/src/machine_sim/plugins/arc_welding_3p2r.py`
- `machine_sim_studio/backend/src/machine_sim/plugins/spray_painting_3p2r.py`
- `machine_sim_studio/backend/src/machine_sim/server/app.py` (M6 plugin lifecycle, `process_overlay` emission, `reset_stock` support for all 3 M6 machines, `POST /api/machines/{id}/process/inspect` endpoint)
- `machine_sim_studio/backend/tests/test_m6_multi_machine.py`
- `machine_sim_studio/backend/tests/test_server_api.py` (append M6 REST + `/ws/sim` integration tests)

**FORBIDDEN paths (READ-ONLY):**
- `machine_sim_studio/backend/src/machine_sim/core/*` (**STRICT ZERO MODIFICATIONS!**)
- `machine_sim_studio/docs/contracts/*`
- `machine_sim_studio/frontend/*`
- Anything outside `machine_sim_studio/`

### Worker B — `M6 Frontend 3D Process Visuals Implementer` (`brand-implementer`, `Model: "inherit"` -> `Neon XHigh`)
**Owned paths (WRITE):**
- `machine_sim_studio/frontend/src/types/sim.ts` (additive `ProcessOverlayDTO` types)
- `machine_sim_studio/frontend/src/utils/m6ProcessHelpers.ts` (spray heatmap RGBA ramp, cable-twist `±270°` classifier, laser standoff/perforation classifier, M6 camera presets)
- `machine_sim_studio/frontend/src/utils/viewportHelpers.ts` (category-aware camera framing for `laser_tube`, `welder_3p2r`, `painter_3p2r` — keeping Grinder & Pressbrake presets 100% intact!)
- `machine_sim_studio/frontend/src/components/ProcessOverlay3D.tsx` (3D laser beam + far-wall warning + kerf trail; 3D weld arc + torch tilt cone + bead ribbon + wrist `R` twist ring; 3D elliptical spray fan cone + live per-vertex `Δh_v` heatmap mesh)
- `machine_sim_studio/frontend/src/components/M6ProcessPanel.tsx` (compact conditional telemetry panel for `laser_tube` / `welder_3p2r` / `painter_3p2r` with spray thickness legend bar)
- `machine_sim_studio/frontend/src/components/MachineViewport3D.tsx` (mount `<ProcessOverlay3D />`)
- `machine_sim_studio/frontend/src/App.tsx` (mount `<M6ProcessPanel />` when `machine_category` is one of the 3 M6 categories)
- `machine_sim_studio/frontend/tests/m6ProcessUx.test.ts`

**FORBIDDEN paths (READ-ONLY):**
- `machine_sim_studio/backend/*`
- `machine_sim_studio/machines/*`
- `machine_sim_studio/docs/contracts/*`
- Anything outside `machine_sim_studio/`

---

## 4. Hard Exit Gate Criteria (M6 & Full Platform M0–M6)

1. `scripts/verify_gate.ps1 -Milestone M6` exits **`0`** (all 6 required files non-empty, full backend `pytest` PASS with 0 warnings, `npm run build` PASS with 0 errors).
2. **`scripts/verify_gate.ps1 -Milestone All -CheckGitCleanOutsideStudio`** exits **`0`** (proving ALL 7 Milestones **M0, M1, M2, M3, M4, M5, M6** pass end-to-end!).
3. **Zero Core Edits Proof:** All files in `backend/src/machine_sim/core/` retain exact pre-M6 hashes/lengths/timestamps and pass `test_headless_boundary.py`.
4. All 3 M6 manifests validate strictly against frozen `docs/contracts/machine-manifest.v1.1.schema.json`.
5. Backend TDD suite verifies:
   - **Laser Tube:** `J_A2` mimics `J_A1` 1:1 via core `MimicSpec`; `ENC5` capacitive height quantization to `0.001 mm` (`1 µm`) with exact analytical tube height; `bFreezeZ` freeze gate; `Tip Crash Trip (< 0.25 mm)`; kerf subtraction + binary `0x01` export; opposite-wall perforation warning; `|A1 - A2| > 0.3°` chuck sync fault; Zero-Speed Laser Gate.
   - **Arc Welding 3P2R:** `FK(IK(...))` error `< 1e-12 mm` matching `KinematicTreeSolver`; `DO_ArcStart = TRUE` swept 3D weld bead generation & volume/width scaling with `Weave` amplitude and inverse `v_tcp`; torch tilt cone & tilt angle check; `R ±270°` cable-twist `ADVISORY` (`>= 240°`) and `CRITICAL` (`> 270°`); `DO_TouchSenseRelay` + `DO_ArcStart` mutual-exclusion trip.
   - **Spray Painting 3P2R:** Elliptical spray cone raycast + occlusion check; per-vertex thickness `Δh_v (um)` accumulation & inverse-square/cosine physics; under-spray (`< 40 um`), nominal (`40..120 um`), and run-sag (`> 120 um`) detection & `ADVISORY` alert; `DO_Atomizing_Air` anti-spit warning & `DI_BoothFan_OK` `CRITICAL` interlock; zero-phase binomial smoother & iterative stack RDP utility tests.
6. Frontend unit tests (`npm.cmd test`) pass 100% including new `m6ProcessUx.test.ts`, and cross-language Python → TS binary `0x01` interop passes on M6 dynamic meshes.
7. Outside boundary untouched: exact `2,483` files outside `machine_sim_studio/`.
