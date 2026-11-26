# M11 — Parametric End-Face Grinder CAM Synthesizer & `SMC604/606` Closed-Loop SIL Verification

- **Milestone:** `M11`
- **Status:** `COMPLETED_AND_VERIFIED_GREEN` *(2026-11-26)*
- **Frozen Contracts:** `docs/contracts/*.v1.1.*` (`100%` read-only), `backend/src/machine_sim/core/*.py` (`100%` untouched), `manifold3d` stability fixes in `grinding_subtractive.py` & `headless_batch.py` (`100%` preserved), `allow_live_hardware = False` hard-locked.
- **Workspace Boundary:** `100%` read-only outside `machine_sim_studio/` (`2,483` files outside `machine_sim_studio/` strictly untouched).

---

## 1. Architecture & Geometric Synthesis Design

### M11.1 — Parametric Multi-Pass End-Face CAM Synthesizer (`backend/src/machine_sim/cam/endface_synthesizer.py`)
- **Inputs:**
  - `MachineManifest`: `mr_ae20_4axis_grinder` (`XY+C / Z`, fixed `-8°` head) or `custom_5axis_xyzbc_grinder` (`XY+B+C / Z`), or any compatible `v1.1` grinder manifest.
  - `GrinderToolRecipe`: `Ø4–20 mm` end mills, `2 / 3 / 4+` equal or unequal `flute_c_angles_deg` (e.g. `[0, 85, 180, 265]`) + manual `c0_datum_deg`.
  - `GrinderWheelRecipe` (optional): `12V9`, `11V9`, `1A1` with radial wear compensation (`effective_diameter_mm = diameter_mm - 2 * current_wear_mm`), or manifest default wheel.
  - `EndfaceCamParams`: `rough_stock_mm`, `rough_passes`, `finish_passes`, `spark_out_passes`, `cut_feed_mm_min`, `plunge_feed_mm_min`, `safe_retract_mm`, `include_setter_probe=True`.
- **Exact `SE(3)` Kinematics & Non-Nicking Guarantee:**
  - Solves collision-free setter touch-off (`LTC0_TOOL_SETTER` -> `IN20` `< 0.1 um`, overtravel `<= 0.70 mm <= 1.5 mm`) verified against `CollisionEngine`.
  - **5-Axis (`XY+B+C / Z`):** Indexes `B = alpha_1` (primary) and `B = alpha_2` (secondary behind `primary_land_width_mm`) with active flute at top `Z_rel = +r_slice`, wheel rim engaged by `min(0.45 mm, 0.30 * r_slice)` so wheel stays strictly above `+85° / 180°` flutes in `Z` and above `-85°` trailing flute in axial `X`.
  - **4-Axis (`XY+C / Z`):** Positions active flute at `+Y` (`phi_wh = 90°`), engages the `+Y` front abrasive rim chord by `min(0.45 mm, 0.30 * r_slice)` (strictly `Y`-disjoint from `+85° / 180°` flutes and `Z`-disjoint from `-85°` flute), and executes coordinated linear `G1 X... Z...` passes (`dX = -dZ * tan(alpha)`) achieving exact primary AND secondary clearance angles plus exact land width without a `B` axis.
  - **Cycle Structure:** `Home -> Safe Approach -> Virtual Setter Probe LTC0 (G38.2) -> Retract -> Per-Flute [Safe Retracted C-Unwrap Index -> Multi-Pass Rough / Finish / Spark-Out per Facet -> Safe Retract] -> Spindle Off & Home`.
- **Dual Output + Closed-Loop Gate:**
  - Standard ISO G-code (`.nc`).
  - `Smc606MotionPlan` (`.smc606.json`): unwrapped `C` (`deg`) + `XYZ` (`mm`), isolated pure-domain `xyz_linear_mm` vs `rotary_deg` segments (zero mixed `mm/deg` norm), exact rest-to-rest `T-profile` `segment_time_s` honoring per-axis velocity, acceleration, deceleration, and pulse-rate caps, plus `latch_mode="single_shot_in20"`.
  - Automatic execution through `run_grinder_cam_certification` verifying `verdict == "PASS"` and `smc604_606_release_authorized == True`.

### M11.2 — Closed-Loop SIL Verification over Loopback SoftPLC (`backend/src/machine_sim/cam/smc606_sil_runner.py`)
- Enforces `host == "127.0.0.1"` (loopback only) and `allow_live_hardware == False` (`PermissionError` otherwise).
- Launches isolated `PlcSandboxManager` (`MockSMC606SoftPLC` on `127.0.0.1:0`) paired with `PlcLiveSyncEngine` -> `SimSession.apply_plc_step` over genuine TCP Modbus (`FC01/FC03/FC15/FC16`).
- Executes synthesized `Smc606MotionPlan` end-to-end:
  - Arms `DWS[0].2` (`arm_probe=True`) on `probe_search_ltc0`, monitors feedback coil `M0` (`IN20_Probe`), performs single-shot `DSTP` input-stop upon latch (`overtravel <= 1.5 mm`), and confirms `IN20_Probe` release upon retract.
  - Streams multi-flute rough/finish/spark-out segments and safe `C`-index retracts with `0` critical collisions, `0` group-stop interlocks, watertight post-grind 3D stock, and kinematic tracking fidelity.

### M11.3 — FastAPI Endpoints & Studio 1-Click UX
- `POST /api/machines/{machine_id}/cam/synthesize-endface` (`403` if `allow_live_hardware=True`): synthesizes `.nc` + `.smc606.json`, runs M10 certification gate, caches `.nc`, `.smc606.json`, `.cert.json`, `.cert.md`, `_ground.stl`, and syncs frames + post-grind `0x01` binary mesh to `/ws/sim` (`sync_to_session=True`).
- Extend `GET /api/machines/{machine_id}/certification/latest/{artifact_kind}` (and alias `/cam/latest/{artifact_kind}`) to serve `nc` and `smc606` alongside `json`, `markdown`, and `stl`.
- `GcodeDebuggerPanel.tsx` & `MetrologyPanel.tsx` (`machineCategory === "grinder"`): compact process tech bar (`Rough Passes`, `Finish Passes`, `Feed mm/min`), **`Synthesize & Certify CAM (PASS)`** 1-click button loading synthesized `.nc` into debugger + updating 3D Viewport & Metrology + `.nc` / `.smc606.json` download buttons. `?embed=true` preserved `100%` unchanged.

### M11.4 — `verify_gate.ps1` (`M11`), Governance Docs & Clean Git Commit
- Extend `scripts/verify_gate.ps1` (strict Windows PowerShell 5.1 syntax) with `"M11"` in `[ValidateSet]` and `"All"`.
- Run `verify_gate.ps1 -Milestone All -CheckGitCleanOutsideStudio` (`0` failures, `2,483` outside-studio files untouched).
- Update `docs/02-STATUS.md` and `docs/01-ROADMAP-AND-MILESTONES.md` and commit cleanly on `main` above `v1.1.0-hardened` (`4534a66`).

---

## 2. TDD Execution Checklist (`Red -> Green -> Refactor`)

- `[x]` **Cycle 1 (`M11.1`):** Write failing unit & certification tests in `backend/tests/test_m11_endface_cam_and_smc606_sil.py` for `synthesize_endface_cam` (`Ø4–20 mm`, `2/3/4` equal & `[0, 85, 180, 265]+C0` unequal flutes, `12V9`/`11V9`/`1A1` worn wheels, 4-axis & 5-axis `PASS`, T-profile caps, no mixed `mm/deg` norm) -> watch fail (`RED`) -> implement `backend/src/machine_sim/cam/endface_synthesizer.py` -> pass (`GREEN`).
- `[x]` **Cycle 2 (`M11.2`):** Add failing loopback SoftPLC SIL closed-loop tests (`127.0.0.1`, `allow_live_hardware=False` guard, `IN20` single-shot latch + input-stop + release, collision-free 3D stock removal) -> watch fail (`RED`) -> implement `backend/src/machine_sim/cam/smc606_sil_runner.py` -> pass (`GREEN`).
- `[x]` **Cycle 3 (`M11.3`):** Add failing FastAPI REST + `/ws/sim` + artifact download tests and Frontend helper/DTO tests (`frontend/tests/m11CamSynthesizerUx.test.ts`) -> watch fail (`RED`) -> implement `app.py` endpoints + `GcodeDebuggerPanel.tsx` / `MetrologyPanel.tsx` / `App.tsx` -> pass (`GREEN`).
- `[x]` **Cycle 4 (`M11.4`):** Extend `scripts/verify_gate.ps1` (`M11` + `All`), verify `verify_gate.ps1 -Milestone All -CheckGitCleanOutsideStudio`, update `02-STATUS.md` & `01-ROADMAP-AND-MILESTONES.md`, and commit cleanly to `machine_sim_studio/.git`.
