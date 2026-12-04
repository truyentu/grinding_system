# 03 — Architecture Decision Records (ADRs)

All foundational architectural decisions for `machine_sim_studio/` are recorded below. Breaking changes to frozen `v1.1` contracts require a new ADR and explicit version bump.

---

## ADR-001: Strict Headless Python Core vs. Thin React/Three.js Client (`REST + 60 Hz WebSocket`)

- **Status:** Accepted (M0 Baseline)
- **Context:** The platform must serve both interactive 3D simulation (`React/Three.js` standalone or `?embed=true` inside `Pressbrake.Hmi.Avalonia`) and `100x` headless `pytest` / CI / AI verification, plus `50 Hz` live `SMC606-IEC` SIL/HIL bridging.
- **Decision:** Keep all kinematics, collision detection, virtual sensor latching, and process plugins inside a pure headless Python `3.12` engine (`backend/src/machine_sim/core/`), forbidding any UI/window imports. Expose static `.glb` meshes via `REST` and stream compact `< 512 B` pose/event frames at `60 Hz` over `WebSocket`, with `10-20 Hz` incremental binary workpiece mesh deltas (`Float32Array` + `Uint32Array`) only when stock geometry changes.
- **Consequences:** Enables deterministic headless CI testing (`100x` speed) and zero-duplication embedding into `.NET Avalonia` or `Tauri`.

---

## ADR-002: `manifold3d` + `trimesh` + `scipy.spatial.cKDTree` over `python-fcl`

- **Status:** Accepted (M0 Baseline)
- **Context:** Early architecture notes referenced `python-fcl / coal`, which frequently fails source compilation on Windows without C++ build toolchains (`fcl`, `libccd`, `octomap`). Meanwhile, `GrindingSubtractivePlugin` already requires `manifold3d`.
- **Decision:** Standardize on `manifold3d >= 3.0.0`, `trimesh >= 4.5.0`, and `scipy.spatial.cKDTree` (`scipy >= 1.14.0`), using AABB broadphase -> `manifold3d` intersection volume (`> 1e-6 mm^3`) for exact watertight mesh collision and `cKDTree` for watchlist minimum-clearance calculation (`< 2 ms/frame`). Non-watertight `.stl` inputs fall back to convex hull when needed for collision solids.
- **Consequences:** Clean prebuilt wheel installation on Windows via `uv`, unified geometric kernel between collision checking and Boolean cutting.

---

## ADR-003: Contract Upgrade `v1.0 -> v1.1` with Backward Compatibility

- **Status:** Accepted & Frozen (`v1.1.0-frozen`)
- **Context:** Grinding manifests (`v1.0`) assumed `+Z` up, single-parent rigid joints (`mimic` only), and 3 collision policy strings (`FATAL_CRASH`, `PROCESS_CONTACT_WHEN_SPINDLE_ON`, `PROBE_CONTACT_WHEN_ARMED`). The 7-axis Electric Servo Pressbrake (`simulation-handoff/01`, `02`) requires `+Y` up, dual-screw coupled ram tilting (`Y1/Y2`), drivetrain pulley/gearbox/lead ratios, stretching bellows (`E10`), `SOLID/XRAY_GHOST/HIDDEN` shell modes, 4 collision severity tiers, and `?embed=true`.
- **Decision:** Freeze `docs/contracts/` at `v1.1`, adding `world_up`, `dual_gantry_coupled`, `drivetrain_ratio`, `linear_stretch`, `visibility_group` / `default_visibility` (`SOLID`/`XRAY_GHOST`/`HIDDEN`), 4 canonical `CollisionLevel` values (`CRITICAL`, `ADVISORY`, `PROCESS`, `GUARD_TRIP`), `TelemetryFrame` (`Pressbrake.Contracts v1.2.0` camelCase), and `?embed=true`. Maintain defaults (`schema_version` `"1.0"` -> `world_up: "+Z"`, `"SOLID"`, policy alias mapping `FATAL_CRASH -> CRITICAL`, etc.) so `mr_ae20` manifests remain valid.
- **Consequences:** Single unified platform schema supports Grinders, Pressbrake, Laser Tube, and 3P2R Robots without per-machine core forks.

---

## ADR-004: `world_up` (`+Z` / `+Y`) & `dual_gantry_coupled` Roll Sign (`tilt_sign = -1`)

- **Status:** Accepted & Frozen (`v1.1.0-frozen`)
- **Context:** Grinders operate in Right-Handed `+Z` up, whereas the Pressbrake World Frame defines `X = Rear`, `Y = Up`, `Z = Right` (`\hat{x} \times \hat{y} = \hat{z}`, Right-Handed `+Y` up) with `Y1` at `Z = 175 mm` and `Y2` at `Z = 2325 mm`. By the right-hand rule about `+World X`, $R_x(+\phi)$ rotates $(0, 0, +\Delta z)$ downward to $(0, -\Delta z \sin\phi, \Delta z \cos\phi)$.
- **Decision:**
  1. `KinematicTreeSolver` executes natively in the manifest's declared `world_up` (`"+Z"` or `"+Y"`), while the Frontend adapts `camera.up` (`[0,0,1]` vs `[0,1,0]`) and floor grid orientation without silent axis swaps.
  2. For `dual_gantry_coupled`, compute $Y_{\text{center}} = (Y_1 + Y_2)/2$ and $\theta_{\text{tilt}} = \arctan((Y_2 - Y_1)/D_{\text{screws}})$, and apply $R_x(\text{tilt\_sign} \cdot \theta_{\text{tilt}})$ with default `tilt_sign = -1` so $Y_2 > Y_1$ raises the right side (`+Z`). Keep `reference_mm` / `pinch_y_mm` configurable per punch/die stack.
- **Consequences:** Eliminates inverted ram tilt bugs and axis-permutation mismatches between `.NET Pressbrake.Core` and 3D rendering.

---

## ADR-005: Non-Rigid `drivetrain_ratio` & Post-FK `linear_stretch`

- **Status:** Accepted & Frozen (`v1.1.0-frozen`)
- **Context:** Pressbrake `Y1/Y2` drives use planetary gearboxes, toothed belts (`24T:48T`), and ball screws (`16 mm`), while `E10` accordion bellows stretch vertically between fixed bridge `E03` and tilting ram `E09`. `KinematicTreeSolver.invert_rigid_transform` assumes orthonormal rigid `4x4` matrices.
- **Decision:**
  1. Compute `drivetrain_ratio` rotary angles directly from linear axis displacement $\Delta Y_k$ (`screw`, `driver_pulley`, `motor_rotor`, `belt_uv`) without duplicating manual `mimic` expressions.
  2. Evaluate `linear_stretch` as a **post-FK** step between `anchor_parent_link` and `anchor_target_link`, outputting separate `link_scales` (`[sx, sy, sz]`) alongside rigid `link_matrices` (or affine render matrices on the GPU only) and marking stretch links non-colliding.
- **Consequences:** Preserves strict rigid-body invariants inside `KinematicTreeSolver` and `^Work T_Tool` while accurately animating belts, pulleys, screws, and bellows.

---

## ADR-006: Workpiece Local Frame Boolean & `>= 12`-Step Probe Bisection (`< 0.1 um`)

- **Status:** Accepted (M0 Baseline)
- **Context:** During rotary `C` indexing and grinding passes on `MR-AE20`, performing world-frame Boolean subtractions accumulates floating-point edge drift. Additionally, physical `SMC604/606` probing uses a hardware `Input-Stop` + single-shot `Latch` (`IN20`), where post-stop HMI position differs from the true contact trigger point, and architecture specs cite `8` vs `12` bisection steps (`< 0.1 um`).
- **Decision:**
  1. Execute all `GrindingSubtractivePlugin` `manifold3d` swept Boolean cuts in the **Workpiece Local Frame** using `^Work T_Tool(q) = (^World T_Work(q))^-1 * ^World T_Tool(q)`.
  2. Standardize `VirtualSensorEngine` on **`>= 12` binary bisection iterations** (`1/4096` step fraction -> `< 0.05 um` typical resolution, strictly satisfying `< 0.1 um`), always latching `q(t*)` and freezing remaining probe-segment frames via `Input-Stop` while checking `overtravel_limit_mm` (`1.5 mm`).
- **Consequences:** Sharp, drift-free simulated cutting edges and hardware-faithful probe datum behavior.

---

## ADR-007: Windows PowerShell 5.1 & Non-Git Verification in `verify_gate.ps1`

- **Status:** Accepted (M0 Baseline)
- **Context:** Host audit confirmed `Windows PowerShell 5.1.19041.7844` (no PS 6/7 `ConvertFrom-Json -AsHashtable`, `?:`, or `??`) and absence of both `git.exe` and a `.git` repository in `Grinding_control`.
- **Decision:** Author `scripts/verify_gate.ps1` strictly in Windows PowerShell 5.1 syntax, support `-StudioRoot` for isolated non-destructive negative tests, and keep `-CheckGitCleanOutsideStudio` graceful when `git`/`.git` are unavailable while supporting filesystem-based boundary verification.
- **Consequences:** Gatekeeper verification runs reliably out of the box on the host OS without installing third-party shells or modifying host settings.

---

## ADR-008: Targeted Headless Helper Refinements in `core/urdf_io.py` & `core/geometry_builder.py`

- **Status:** Accepted *(User Approved — Post-M9 Adversarial Hardening, 2026-11-25)*
- **Context:** Independent adversarial verification (`docs/audits/2026-11-25-boost-full-platform-audit.md`) uncovered two high-impact geometric defects in M1/M4 core helper routines:
  1. `DEF-02` (`backend/src/machine_sim/core/urdf_io.py`): `_parse_standard_link_geometry` ignored `<visual><origin xyz="..." rpy="..."/>` / `<collision><origin>` transforms (causing up to `250 mm` / `90°` link geometry offsets on standard ROS/SolidWorks URDFs) and averaged `<mesh scale="sx sy sz"/>` via `sum(parts[:3]) / 3.0`, shrinking mirrored scales such as `0.001 0.001 -0.001` by `3x` and losing mirror reflection.
  2. `DEF-03` (`backend/src/machine_sim/core/geometry_builder.py`): `_build_manifold_from_trimesh_with_hull_fallback` immediately collapsed any non-watertight CAD `.stl/.step` mesh into a solid `convex_hull`, sealing open interior cavities (such as an `Ø80 mm` annulus missing 1 triangle or sheet-metal enclosures) for both collision solids and `.glb` visual exports.
- **Decision:** Authorize surgical helper updates strictly scoped to `backend/src/machine_sim/core/urdf_io.py` and `backend/src/machine_sim/core/geometry_builder.py`:
  1. Parse `<visual><origin>` / `<collision><origin>` (`m -> mm`, `rad -> deg`) and full 3-axis `<mesh scale>` (`scale_xyz`, including negative mirror scales with outward normal inversion) in `urdf_io.py` and apply them cleanly inside `build_link_solid` (`geometry_builder.py`) using existing `GeometrySpec` extensible attributes (`additionalProperties: true` in `machine-manifest.v1.1.schema.json`).
  2. Upgrade `_build_manifold_from_trimesh_with_hull_fallback` in `geometry_builder.py` to attempt local boundary-hole stitching for minor CAD gaps and thin-shell prism extrusion for open sheet-metal guards before falling back to `convex_hull`, while preserving exact non-convex visual surface meshes in `export_solid_to_glb`.
  3. Keep `docs/contracts/*.v1.1.*` 100% frozen, maintain 100% headless purity in `core/` (ADR-001), and leave `manifest_schema.py`, `kinematic_tree.py`, `collision_engine.py`, and `virtual_sensors.py` untouched.
- **Consequences:** Eliminates URDF visual-origin/mirror-scale distortion and false convex-hull collisions on hollow CAD guards without altering frozen `v1.1` schemas or rigid-body FK/collision core contracts.
