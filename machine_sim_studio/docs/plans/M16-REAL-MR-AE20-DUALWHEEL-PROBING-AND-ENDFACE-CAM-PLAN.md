# Milestone M16 Plan — Verified Real `MR-AE20` Dual-Wheel `Y`-Spindle Digital Twin, Closed-Loop 2-Station `Z`-Mounted Probing (`X0 + 5-Step C0`) & `Gash -> Secondary -> Primary` CAM + `SMC604-BAS` (`ReviewOnly=1`)

- **Status:** PASSED (`100%` TDD Verified & Hardened across `M16.1..M16.4` — `448/448` gate checks, `229/229 pytest`, `83/83` FE tests)
- **Baseline:** Commit `a276094` on `main` (frozen tag `v1.1.0-hardened` = `4534a66`)
- **Scope & Safety Locks:**
  - Read-only outside `machine_sim_studio/` (`2,483` files untouched, `docs/evidence/*` untouched).
  - Read-only frozen contracts `docs/contracts/*.v1.1.*`, `backend/src/machine_sim/core/*.py`, and `machines/mr_ae20_4axis_grinder/machine.json`.
  - Preserve all `manifold3d` Boolean stability fixes in `grinding_subtractive.py` and `headless_batch.py`.
  - Hard-lock `allow_live_hardware=False` and `ReviewOnly=1` (`127.0.0.1` loopback only).

---

## 1. Mechanical & SE(3) Kinematic Specification (`mr_ae20_dualwheel_grinder`)

1. **Branched 4-Axis Topology (`XY+C / Z`, no `B` axis):**
   - **Cross-Slide Workhead Branch:** `base -> J_Y (y_saddle, Y prismatic) -> J_X (x_table, X prismatic: +X plunge, -X load retract) -> c_workhead (Ry +90°) -> J_C (c_spindle_er32, continuous revolute about world +X pointing out of tool tip, right-hand rule +C)`.
   - **Vertical Column Branch:** `base -> z_column (at +X) -> J_Z (z_slide_head, vertical ±Z prismatic)` carrying:
     - **Coaxial Dual-Wheel Pack (`grinding_wheel`, `revolved_profile`, spindle parallel to `Y` via `Rx -90°`, `sections=256`):**
       - **Wheel #2 inner (`-Y`, motor side, `z_w ∈ [0.0, 10.0] mm`):** straight `1A1` (`Ø125 mm`, `10.0 mm` flat cylindrical OD rim) for upper-quadrant (`~2:15–2:45`, `Z_edge > Z_wheel`) Secondary & Primary clearance controlled purely via `Z`.
       - **Spacer (`z_w ∈ [10.0, 14.5] mm`, `4.5 mm` gap, `r = 24 mm` hub):** coaxial clearance recess between the two wheels.
       - **Wheel #1 outer (`+Y`, `z_w ∈ [14.5, 20.5] mm`):** sharp bevel dish (`12V9`/`1V1`, `Ø120 mm` sharp V-rim) for lower-quadrant (`~4:15–4:30`, `Z_contact < Z_wheel`) End-Face Gash.
     - **Dual-Station `Z`-Mounted Tool Setter (`setter_housing` + 2 `virtual_sensors`):**
       - **Station 1 (`LTC0_AXIAL_SETTER` / `ltc0_axial_setter`, `IN20`):** `-X` flat anvil for `+X` axial stickout touch-off `X0(Z_probe1)`.
       - **Station 2 (`LTC1_ROTARY_SETTER` / `ltc1_rotary_setter`, `IN21`):** horizontal ceiling probe pad inside the rectangular setter pocket for the 5-step rotary flute `C0` latch:
         `(1) +X enter at safe high Z -> (2) -Z plunge into flute gullet -> (3) hold XYZ stationary, +C latch leading rake face -> (4) MANDATORY +Z lift clear of helical flute FIRST -> (5) -X retract`.

## 2. Closed-Loop 2-Station Probing Equations (`cam/mr_ae20_probing.py`)

- **Axial Stickout Recovery (Station 1):** `< 0.1 µm` bisection via `VirtualSensorEngine` (`overtravel < 1.5 mm`), recovering `measured_stickout_mm` within `<= 2 µm` under `±1.5 mm` mounting error and `setter_offset_xyz_mm`.
- **Helical Rake `C0` & Multi-Flute Pitch Recovery (Station 2):**
  - Enforces peripheral sweep arc `R_contact * |ΔC_rad| < 1.5 mm` per probe step and auto gullet-seek retry if a random initial `C0 ∈ [0°, 360°)` parks a tooth land directly beneath the pad during Step (2).
  - Compensates axial probe depth twist and ceiling pad elevation:
    - `ΔC_helix = 360° * ΔX_depth * tan(β) / (π * D_eff)`
    - `ΔC_pad = degrees(arcsin(ΔZ_pad / R_tool))`
  - Recovers `c0_datum_deg` and `flute_c_angles_deg` within `<= 0.05°` across `Ø4–20 mm`, `2/3/4` equal flutes, and `[0, 85, 180, 265] + C0_unknown` unequal 4-flute tools.
  - Hard safety invariant: raises explicit safety fault / `CRITICAL` housing collision if `-X` retract is attempted before `+Z` lifts completely clear of the helical flute.

## 3. Single-Setup Dual-Wheel CAM Synthesis (`cam/mr_ae20_dualwheel_synthesizer.py`)

- **Phase 1:** Station 1 (`X0` on `IN20`) + Station 2 (`5-Step C0` on `IN21`).
- **Phase 2A (`End-Face Gash` on Wheel #1 outer `+Y`):** Lower-quadrant contact opening center chip gash across `1..Z` flutes (monotonic `+C`, safe `-X` retract before index, zero nicking of primary cutting edge or adjacent flutes).
- **Phase 2B (`Secondary Clearance` on Wheel #2 inner `1A1`, `Low-Z`) -> Phase 2C (`Primary Clearance` on Wheel #2 inner `1A1`, `Mid-Z` last):**
  - Exact **Secant Midpoint Compensation**:
    - `Z_wheel,1 = Z_edge - 0.5 * w1 - R_eff2 * sin(α1)`
    - `Z_wheel,2 = Z_edge - 0.5 * (w1 + w2) - R_eff2 * sin(α2)`
  - Enforces `y_inner_edge >= 0` (`+X` pure plunge when `R_tool <= W_wheel2`, and coordinated safe `+Y` traverse when `R_tool > W_wheel2` on `Ø16–20 mm`), multi-pass `Rough -> Finish -> Spark-Out`, and independent `wheel1_wear_mm`, `wheel2_wear_mm`, `wheel2_width_mm`, `setter_offset_xyz_mm`.
  - Certified `verdict == "PASS"` via `grinder_cert_gate.py` & `smc606_sil_runner.py` (`127.0.0.1`, `allow_live_hardware=False`, watertight 2-manifold STL, `0` crashes).

## 4. `SMC604-BAS` (`ReviewOnly=1`) Dual-Latch Post, Bench SIL & Studio UX

- **`smc600_basic_post.py` & `smc600_bench_sil.py`:** Sequential `X` latch (`Axis 0`, `IN20`) + `C` latch (`Axis 3`, `IN21`) with independent per-step arm/disarm (`SMCLtcSetSource` / consistent latch family, never mixed), compile-time & runtime `+Z` lift guard before `-X` retract, dynamic runtime `X0, C0` datum offset application before `Gash -> Secondary -> Primary`, `1,014` SDK symbol + BASIC arity audit, `SIL_SIMULATED_PASS` on `127.0.0.1`.
- **FastAPI & Studio Frontend:** `POST /api/machines/{machine_id}/cam/synthesize-mr-ae20-dualwheel`, `GcodeDebuggerPanel.tsx`, `MetrologyPanel.tsx`, `App.tsx` supporting `mr_ae20_dualwheel_grinder`, mounting offsets `ΔX / Random C0`, independent `Wheel #1 / Wheel #2` wear, `Latched X0 / Recovered C1..CZ` & `Gash + Secondary + Primary` telemetry, preserving `?embed=true`.
- **Verification Gate (`M16.4`):** Extend `scripts/verify_gate.ps1` (strict Windows PowerShell 5.1) with `M16` + `All`, pass `-Milestone All -CheckGitCleanOutsideStudio`, update `02-STATUS.md` & `01-ROADMAP-AND-MILESTONES.md`, commit cleanly on `main`.
