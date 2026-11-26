# M10 — Internal Git Baseline (`v1.1.0-hardened`) & Closed-Loop Grinder CAM Certification Gate

- **Milestone:** `M10`
- **Status:** `CHECKPOINT_SAVED_M10_1_TO_M10_3_GREEN` *(2026-11-26)*
- **Frozen Contracts:** `docs/contracts/*.v1.1.*` (`100%` read-only), `backend/src/machine_sim/core/*.py` (`100%` untouched), `allow_live_hardware = False`.
- **Workspace Boundary:** `100%` read-only outside `machine_sim_studio/` (`resources/tool_library/*`, `resources/wheel_library/*`, `output/*.nc` never created, modified, or deleted).

## Scope Summary

1. **M10.1 — Internal Git Repository & `v1.1.0-hardened` Baseline Tag:**
   - Standard `.gitignore` excluding `.venv/`, `node_modules/`, `.pytest_cache/`, `__pycache__/`, `dist/`, `*.tsbuildinfo`, `certifications/`, `debug_output/`.
   - Clean Git repository inside `machine_sim_studio/` with annotated baseline tag `v1.1.0-hardened` on the `332/332 PASSED` state prior to M10 feature commits.
2. **M10.2 — Read-Only Workspace Tool & Wheel Catalog (`certification/workspace_catalog.py`):**
   - Synchronize `resources/tool_library/*.json` (`2/3/4+` flutes, equal and unequal `C` flute pitch angles + manual `C0` datum) and `resources/wheel_library/*.json` (`1A1`, `12V9`, `11V9` with wear compensation) into `ToolLibraryStore` and certification recipes.
3. **M10.3 — Closed-Loop Certification Engine & CLI (`certification/grinder_cert_gate.py`, `cli.py`, `scripts/certify_cam.ps1`):**
   - Automated pipeline: `Probe Datum (LTC0 / IN20 < 0.1 um) & Touch-Off G54 -> Swept 3D Boolean Grinding -> Multi-Flute 2D Slice Metrology -> Collision, Heel-Drag & Overtravel Gate`.
   - Emits `PASS / FAIL` verdict (`smc604_606_release_authorized`) plus `.cert.json`, `.cert.md`, and watertight post-grind `_ground.stl`.
4. **M10.4 — Additive FastAPI REST Endpoints & Live `/ws/sim` Stock Sync:**
   - `GET /api/grinder/workspace-library`
   - `POST /api/machines/{machine_id}/certification/run`
   - `GET /api/machines/{machine_id}/certification/latest/{json|markdown|stl}`
5. **M10.5 — Studio Quick-Run UX (`GcodeDebuggerPanel` & `MetrologyPanel`):**
   - 1-click CAM certification trigger, workspace recipe/wheel & unequal-pitch `C` angle controls, per-flute 2D slice switcher, and `.json` / `.md` / `.stl` export buttons.
6. **M10.6 — Empirical `output/*.nc` Suite & `verify_gate.ps1 -Milestone All -CheckGitCleanOutsideStudio`:**
   - Empirical tests across all 3 `output/*.nc` programs plus certified `PASS` / `FAIL` multi-flute benchmarks (2/3/4 equal & 4-flute unequal pitch).


---

## Checkpoint Status (`2026-11-26` — `M10.1..M10.3` Verified Green)

### Completed & Verified (`3/3` in `test_m10_cam_certification_gate.py`, `14.33s`)
- **`[DONE]` M10.1 — Internal Git Repo & `v1.1.0-hardened` Baseline:**
  - `.gitignore` configured; `machine_sim_studio/.git` initialized on `main`; clean baseline `332/332 PASSED` committed at `4534a66` and tagged `v1.1.0-hardened`.
- **`[DONE]` M10.2 — Read-Only Workspace Tool & Wheel Sync (`backend/src/machine_sim/certification/workspace_catalog.py` + `tooling/tool_library.py`):**
  - Loads `resources/tool_library/*.json` (`2/3/4+` equal & unequal `C` flute pitch + `c0_datum_deg`) and `resources/wheel_library/*.json` (`1A1`, `12V9`, `11V9` with wear compensation) strictly read-only while preserving 100% bit-identical volumes on all 8 `DEFAULT_TOOLS`.
- **`[DONE]` M10.3 — Closed-Loop Certification Engine, CLI & `manifold3d` Stability Fix (`grinder_cert_gate.py`, `cli.py`, `scripts/certify_cam.ps1`):**
  - Full pipeline verified across all 3 real `output/*.nc` files (`FAIL` with exact diagnostics) and `2/3/4` equal + `4` unequal-flute (`[0, 85, 180, 265]` + `C0=12.5°`) reference programs (`PASS` with `0.000° / 0.000 mm` analytical accuracy + watertight `_ground.stl`).
  - **Critical Stability Fix Preserved (DO NOT REVERT):**
    1. `GrindingSubtractivePlugin.step_process`: calls `new_stock.as_original().simplify(1e-5)` to dissolve coplanar radial-wedge face IDs and prevent exponential $2^k$ C++ `manifold3d` memory/runtime blowup.
    2. `_subtract_batches_with_spatial_z_sectioning`: uses `1 um` (`1e-3 mm`) uncut overlap (`-(z_lo + 1e-3)` / `z_hi - 1e-3`) so rejoined Z-slabs weld without internal double-membrane edges, plus `mesh_f32.merge()` in `export_stl_bytes()` for guaranteed `float32` binary STL watertightness.
    3. `HeadlessBatchRunner.run`: coalesces pure-translation collinear sub-frames within the same straight `G1` `segment_index`.

### Remaining Scope to Execute Next (`M10.4` -> `M10.6`)
1. **`[NEXT]` M10.4 — FastAPI Certification REST Endpoints & `/ws/sim` Sync (`backend/src/machine_sim/server/app.py`):**
   - Auto-sync read-only workspace wheels into `tool_library` in `create_app` without mutating `DEFAULT_TOOLS` or default `T1..T4` pockets.
   - `GET /api/grinder/workspace-library` -> returns `{tools, wheels, synced_wheel_tool_ids}`.
   - `POST /api/machines/{machine_id}/certification/run` -> accepts `workspace_sample_filename` or `gcode_text`, `tool_recipe_id` or inline `tool_recipe` (including unequal `flute_c_angles_deg` + `c0_datum_deg`), `wheel_recipe_id`, `targets`, `datum_mode`, `sync_to_session=True` (updates active session compiled frames + cut stock + broadcasts `SimStateFrame` & `0x01` binary mesh over `/ws/sim`), caches latest `.cert.json` / `.cert.md` / `_ground.stl` per machine, and enforces `allow_live_hardware=False` (`403` if `True` requested).
   - `GET /api/machines/{machine_id}/certification/latest/{artifact_kind}` (`json` | `markdown` | `stl`).
   - Add REST + `/ws/sim` TDD tests in `backend/tests/test_m10_cam_certification_gate.py`.
2. **`[NEXT]` M10.5 — Studio Quick-Run UX (`frontend/src/`):**
   - `frontend/src/utils/certificationHelpers.ts` + `frontend/tests/m10CertificationUx.test.ts` (`parseFluteAnglesCsv`, `detectPitchMode`, `buildTargetsFromRecipe`, `formatSignedDelta`).
   - Additive DTOs in `frontend/src/types/sim.ts`.
   - `GcodeDebuggerPanel.tsx` (when `machineCategory === "grinder"`): Workspace Tool Recipe selector, Unequal `C` Angles CSV + `C0` datum inputs, Wheel selector, Target Primary / Secondary / Land inputs, Datum Mode selector, and **`Certify CAM (.nc → 3D + Metrology)`** button.
   - `MetrologyPanel.tsx` & `App.tsx`: Quick **`Certify Active CAM`** button, `PASS / FAIL (SMC604/606)` verdict banner, interactive `Flute 1..Z` selector pills updating `CrossSectionView` & KPIs per flute, rejection reasons list, and 1-click download buttons (`JSON`, `Markdown`, `.STL`). Keep `?embed=true` 100% untouched.
3. **`[NEXT]` M10.6 — `verify_gate.ps1` (`M10`), `02-STATUS.md`, `01-ROADMAP-AND-MILESTONES.md` & Final Git Commit:**
   - Add `"M10"` to `scripts/verify_gate.ps1` (strictly Windows PowerShell 5.1 syntax — NO `?:`, `??`, or `-AsHashtable`), check `v1.1.0-hardened` git tag + M10 artifacts + workspace boundary clean check.
   - Run `scripts/certify_cam.ps1 -AllWorkspaceNc` into gitignored `certifications/m10_workspace_audit` and pass `100%` of `scripts/verify_gate.ps1 -Milestone All -CheckGitCleanOutsideStudio`.
   - Update `docs/02-STATUS.md` & `docs/01-ROADMAP-AND-MILESTONES.md`, commit cleanly inside `machine_sim_studio/` Git repo, and deliver the final report + mandatory Self-Chaining Handoff.
