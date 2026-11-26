# Milestone M1 Implementation Plan — Headless Core Engine `v1.1`

- **Author / Role:** Coordinator / Planner / Gatekeeper (`Carbon High`)
- **Assignee / Role:** Implementer Worker (`Neon XHigh`)
- **Target Directory:** `Grinding_control/machine_sim_studio/backend/`
- **Frozen Contract Baseline:** `machine_sim_studio/docs/contracts/` (`v1.1.0-frozen`)
- **Methodology:** Strict TDD (`Red -> Green -> Refactor`)
- **Exit Gate Command:**
  ```powershell
  powershell -NoProfile -ExecutionPolicy Bypass -File ".\machine_sim_studio\scripts\verify_gate.ps1" -Milestone M1
  ```

---

## 1. Strict Scope & Safety Boundaries

1. **Allowed Write Scope:** Strictly inside `Grinding_control/machine_sim_studio/backend/`.
2. **Forbidden Scope:**
   - Do **NOT** modify, create, or delete any file outside `Grinding_control/machine_sim_studio/`.
   - Do **NOT** modify any frozen contract in `machine_sim_studio/docs/contracts/`.
   - Do **NOT** implement M2–M6 artifacts (`drivers/`, `server/`, `plugins/`, `machines/`, `frontend/`).
   - Do **NOT** import any UI/window/web libraries (`tkinter`, `PyQt*`, `PySide*`, `pyglet`, `matplotlib`, `open3d`, `fastapi`, `uvicorn`, `starlette`) inside `backend/src/machine_sim/core/`.
3. **Integrity Rule:** All geometry, kinematics, collision volumes, clearance queries, and probe bisection must execute genuine numerical/geometric computation using `numpy`, `scipy`, `trimesh`, and `manifold3d`. Zero hardcoded test answers or stubbed solvers.

---

## 2. Deliverable File Map (M1 Only)

```text
machine_sim_studio/backend/
├── pyproject.toml
├── src/
│   └── machine_sim/
│       ├── __init__.py
│       └── core/
│           ├── __init__.py
│           ├── manifest_schema.py
│           ├── geometry_builder.py
│           ├── kinematic_tree.py
│           ├── collision_engine.py
│           └── virtual_sensors.py
└── tests/
    ├── test_headless_boundary.py
    ├── test_manifest_schema.py
    ├── test_geometry_builder.py
    ├── test_kinematic_tree.py
    ├── test_collision_engine.py
    └── test_virtual_sensors.py
```

---

## 3. Task Breakdown (Strict TDD: Red -> Green -> Refactor)

### Task M1.0 — Backend Package & Python 3.12 `uv` Environment
- Create `backend/pyproject.toml` (`requires-python = ">=3.12"`, core deps: `pydantic>=2.9.0`, `numpy>=2.0.0`, `scipy>=1.14.0`, `trimesh>=4.5.0`, `manifold3d>=3.0.0`; optional `server` deps: `fastapi>=0.115.0`, `uvicorn[standard]>=0.32.0`; `dev` deps: `pytest>=8.3.0`, `httpx>=0.27.0`).
- Create `backend/src/machine_sim/__init__.py` and `backend/src/machine_sim/core/__init__.py`.
- Provision isolated environment inside `machine_sim_studio/backend/`:
  ```powershell
  uv venv --python 3.12
  uv pip install -e ".[dev]"
  ```
- Verify prebuilt Windows wheels import cleanly: `pydantic`, `numpy`, `scipy`, `trimesh`, `manifold3d`, `pytest`.

### Task M1.1 — `manifest_schema.py` (Contract: `machine-manifest.v1.1.schema.json`, ADR-003)
Implement Pydantic v2 schema validator supporting **both** `v1.1` and backward-compatible `v1.0` manifests:
- Top-level fields:
  - `schema_version: Literal["1.0", "1.1"] = "1.1"`
  - `machine_id`, `display_name`, `machine_category` (`grinder | pressbrake | laser_tube | welder_3p2r | painter_3p2r | generic`, default `generic`)
  - `world_up: Literal["+Z", "+Y"] = "+Z"`
  - `units: UnitsSpec` (`length: Literal["mm"] = "mm"`, `angle: Literal["deg"] = "deg"`)
  - `links`, `joints`, `axis_mapping`, `mounts`, `virtual_sensors`, `collision_rules`, `runtime_options`
- Geometry union (`discriminator="type"`):
  - `box` (`size` all `> 0`, `color_hex`)
  - `cylinder` (`radius > 0`, `length > 0`, `color_hex`)
  - `revolved_profile` (`profile_rz` `len >= 3`, all `r >= 0`, `abrasive_segments`, `sections` `16..256` default `64`, `color_hex`)
  - `extruded_profile` (`profile_xy` `len >= 3`, `extrude_depth > 0`, `color_hex`)
  - `mesh` (`uri`, `scale > 0` default `1.0`, `color_hex`)
- Link visibility & feature metadata:
  - `visibility_group` (`SHELL_FRAME | SHELL_HOOD | SAFETY_GUARD | TOOLING | ACTUATOR | WORKPIECE | SENSOR`)
  - `default_visibility` (`SOLID | XRAY_GHOST | HIDDEN`, default `"SOLID"`)
  - `xray_alpha` (`0.0..1.0`, default `0.18`)
  - `feature_flag` (`ALWAYS | LINEAR_SCALE_ENABLED | AOPD_ENABLED | CROWN_MOTORIZED`)
- Joint types & v1.1 specs:
  - `type`: `fixed | prismatic | revolute | dual_gantry_coupled | linear_stretch`
  - `prismatic` / `revolute`: non-zero `axis`, `sign in {-1, 1}`, valid `limits[0] <= limits[1]`
  - `mimic`: valid target joint, no self-mimic, no mimic cycles
  - `dual_gantry` (`DualGantryCoupledSpec`, required when `type == "dual_gantry_coupled"`): `primary_axis="Y1"`, `secondary_axis="Y2"`, `span_mm > 0` (default `2150.0`), `pivot_offset_xyz=(0,0,1250)`, `translate_axis=(0,1,0)` (non-zero), `tilt_axis=(1,0,0)` (non-zero), `tilt_sign in {-1, 1}` (default `-1`), `skew_warning_mm=0.30`, `skew_trip_mm=1.00`, `max_tilt_mm=1.50`, `reference_mm=350.0`, `pinch_y_mm: Optional[float] = None`
  - `drivetrain_ratio` (`DrivetrainRatioSpec`): `master_axis`, `gearbox_num > 0`, `gearbox_denom > 0`, `pulley_teeth_motor > 0`, `pulley_teeth_screw > 0`, `screw_lead_mm > 0`, `pulley_pitch_radius_mm > 0` (optional, required if `stage == "belt_uv"`), `stage in {screw, driver_pulley, motor_rotor, belt_uv}`, `invert_dir=False`
  - `linear_stretch` (`LinearStretchSpec`, required when `type == "linear_stretch"`): `anchor_parent_link`, `anchor_parent_xyz`, `anchor_target_link`, `anchor_target_xyz`, `stretch_axis` (non-zero), `rest_length_mm > 0`, `min_length_mm >= 0`, `max_length_mm > 0` (if both set, `min <= max`). Both anchor links must exist in `links`.
- `CollisionRulesSpec`:
  - `default` (`CRITICAL | ADVISORY | IGNORE | FATAL_CRASH`, default `"CRITICAL"`)
  - `ignore_adjacent: bool = True`, `advisory_threshold_mm: float = 5.0`, `watchlist`, `pairs` (supporting all 10 frozen `policy` enum values including v1.0 legacy aliases, plus `tolerance_mm >= 0.0`).
- Topology validation: unique IDs, single root, connected acyclic tree, valid `axis_mapping` targets, valid `mounts` / `virtual_sensors` link refs, `MachineManifest.load_file(path)`.
- **TDD tests (`test_manifest_schema.py`):** v1.0 default loading (`world_up="+Z"`, `default_visibility="SOLID"`, `xray_alpha=0.18`), v1.1 Pressbrake-style manifest (`+Y`, `dual_gantry_coupled`, `drivetrain_ratio`, `linear_stretch`, `extruded_profile`, all 4 collision tiers), rejection of zero axis, cycles, disconnected links, unknown mimic/anchor targets, invalid limits, invalid `tilt_sign`.

### Task M1.2 — `geometry_builder.py` (Contract: `machine-manifest.v1.1.schema.json`, ADR-002)
- `LinkSolid(manifold, trimesh, surface_points, color_hex, abrasive_segments=...)`
- `build_link_solid(spec, base_dir=None)`:
  - `box`, `cylinder` (`+Z` centered), `revolved_profile` (auto-normalize 2D `(r, z)` polygon to CCW positive signed area before `m3d.CrossSection` + `Manifold.revolve`, preserving `abrasive_segments`), `extruded_profile` (auto-normalize 2D `(x, y)` polygon to CCW before `m3d.Manifold.extrude`), `mesh` (`.stl`/`.glb` loading with convex-hull fallback if non-watertight).
- `build_workpiece_blank_solid(diameter_mm, length_mm, stickout_mm)`
- `export_solid_to_glb(solid) -> bytes` (valid binary `glTF` stream).
- **TDD tests (`test_geometry_builder.py`):** exact volume conservation for `box`, `cylinder`, hollow `1A1` `revolved_profile` (`Ø125x10xØ32`, CW and CCW input order), `extruded_profile` (e.g., C-frame / V-die profile), `.stl`/`.glb` mesh loading + non-watertight convex-hull fallback, and `.glb` export round-trip.

### Task M1.3 — `kinematic_tree.py` (Contract: `kinematics-and-frames.v1.1.md`, ADR-004, ADR-005)
- `KinematicState`:
  - `joint_values: Dict[str, float]`
  - `link_poses: Dict[str, np.ndarray]` (strictly rigid `4x4` `float64`, `det(R) == +1`)
  - `link_scales: Dict[str, Tuple[float, float, float]]` (for `linear_stretch` links only)
  - `belt_uv_travel_mm: Dict[str, float]` (for `drivetrain_ratio` `stage == "belt_uv"`)
  - `mount_poses: Dict[str, np.ndarray]`
  - `work_to_tool: np.ndarray` (`(^World T_Work)^-1 @ ^World T_Tool`)
  - `y1_y2_skew_mm: Optional[float]`
  - `skew_warnings: List[str]` / `skew_faults: List[str]`
  - `limit_violations: List[str]`
- Support native execution in `world_up` (`+Z` or `+Y`) with zero silent axis permutation.
- Support `fixed`, `prismatic`, `revolute`, `mimic` (with topological dependency resolution), `dual_gantry_coupled`, `drivetrain_ratio`, and post-FK `linear_stretch`:
  - **`dual_gantry_coupled`:**
    - $Y_{\text{center}} = (Y_1 + Y_2) / 2$, $\theta_{\text{tilt}} = \arctan((Y_2 - Y_1) / D_{\text{screws}})$.
    - Apply translation along `translate_axis` by $Y_{\text{center}}$ and rotation around `tilt_axis` at `pivot_offset_xyz` by `tilt_sign * theta_tilt` (`tilt_sign = -1` ensures $Y_2 > Y_1$ raises the `+Z` right side in `+Y`-up frame).
    - Check `|Y2 - Y1|` against `skew_warning_mm` (`0.30 mm`), `skew_trip_mm` (`1.00 mm` -> `SMC606_Y1_Y2_SKEW_FAULT`), and `max_tilt_mm` (`1.50 mm`).
  - **`drivetrain_ratio`:**
    - Exact formulas per `kinematics-and-frames.v1.1.md` §5 for `screw`, `driver_pulley`, `motor_rotor`, and `belt_uv` with `invert_dir`.
  - **`linear_stretch` (Post-FK):**
    - Evaluate after rigid FK completes; transform `anchor_parent_xyz` in `anchor_parent_link` and `anchor_target_xyz` in `anchor_target_link` to World, compute $L_{\text{curr}} = |(\mathbf{p}_B - \mathbf{p}_A) \cdot \hat{u}_{\text{stretch}}|$ clamped to `[min_length_mm, max_length_mm]`, emit `link_scales[child] = [sx, sy, sz]` where the stretch axis component equals $L_{\text{curr}} / \text{rest\_length\_mm}$. Keep `link_poses[child]` rigid (`det(R) = +1`).
- **TDD tests (`test_kinematic_tree.py`):**
  - Dual-branch MR-AE20 FK + `^Work T_Tool` analytical verification + `mimic` + `JointLimitError`.
  - Pressbrake `+Y`-up `dual_gantry_coupled`: verify $Y_2 > Y_1$ lifts `+Z` end (`tilt_sign = -1`), verify `Y_center`, verify `0.30 mm` warning & `1.00 mm` `SMC606_Y1_Y2_SKEW_FAULT` trip.
  - `drivetrain_ratio`: verify exact `screw` (`16 mm` lead -> `360°/16 mm`), `driver_pulley` (`24T:48T` -> `2x`), `motor_rotor` (`5:1` -> `10x`), `belt_uv`, and `invert_dir`.
  - `linear_stretch`: verify `E10` bellows stretches cleanly when tilting ram moves while keeping all `link_poses` orthonormal (`R^T R = I`, `det(R) = +1`).

### Task M1.4 — `collision_engine.py` (Contract: `collision-and-safety.v1.1.md`, ADR-002)
- Canonical `CollisionLevel = Literal["CRITICAL", "ADVISORY", "PROCESS", "GUARD_TRIP"]`.
- `ProcessIOState`: `spindle_on: bool = False`, `is_rapid: bool = False`, `is_bending: bool = False`, `aopd_active: bool = False`, `armed_probes: Set[str] = field(default_factory=set)`.
- `CollisionEvent(a, b, level, severity, overlap_volume_mm3, message="")` (`severity` retained for backward readability/wire alignment, `level` strictly canonical 4-tier).
- Broadphase AABB -> exact `manifold3d` intersection volume (`> 1e-6 mm^3`) -> `scipy.spatial.cKDTree` watchlist clearance (`distance_mm`, `point_a`, `point_b`).
- Emit `ADVISORY` when watchlist clearance `0 < d < advisory_threshold_mm`, and emit `ADVISORY` / `CRITICAL` (`SMC606_Y1_Y2_SKEW_FAULT`) from `KinematicState` skew checks.
- **Non-Negotiable Safety Invariant:** Visibility modes (`SOLID`, `XRAY_GHOST`, `HIDDEN`) MUST NEVER suppress collision checks. Only `linear_stretch` non-rigid links or disabled `feature_flag` hardware (`WithoutLinearScaleServoOaOb`, `aopd_laser_guard_installed=False`) may be excluded geometrically.
- **TDD tests (`test_collision_engine.py`):**
  - All 4 collision levels (`CRITICAL`, `ADVISORY`, `PROCESS`, `GUARD_TRIP`) + v1.0 policy aliases (`FATAL_CRASH`, `PROCESS_CONTACT_WHEN_SPINDLE_ON`, `PROBE_CONTACT_WHEN_ARMED`).
  - Spindle ON/OFF & Rapid crash detection on grinder stock; watchlist `min_clearance_mm` + proximity `ADVISORY`.
  - Shell visibility safety invariant: link with `default_visibility="HIDDEN"` or `"XRAY_GHOST"` STILL triggers `CRITICAL` crash when collided!
  - Feature-flag exclusion (`LINEAR_SCALE_ENABLED` disabled when `WithoutLinearScaleServoOaOb`) and `linear_stretch` link skipped safely.
  - `AOPD` `GUARD_TRIP_WHEN_AOPD_ACTIVE` and Pressbrake `Y1/Y2` skew `ADVISORY`/`CRITICAL`.

### Task M1.5 — `virtual_sensors.py` (Contract: `collision-and-safety.v1.1.md`, ADR-006)
- `ProbeTriggerEvent(sensor_id, plc_input, fraction_t, latched_axes, overtravel_mm, overtravel_exceeded, fault_code, level="GUARD_TRIP")`.
- Binary bisection guaranteeing **BOTH** `>= 12` iterations AND `< 0.1 um` (`< 1e-4 mm`) spatial resolution (e.g., adaptive `iters = max(bisection_iters, ceil(log2(step_dist_mm / 5e-5)))` capped cleanly, or `>= 16` iterations on coarse multi-mm probe steps).
- Hardware-faithful `Input-Stop`: latches `q(t*)` (never post-stop overshoot pose), computes `overtravel_mm` between latched pose and commanded end pose, sets `overtravel_exceeded = overtravel_mm > s.overtravel_limit_mm` and `fault_code = "SETTER_OVERTRAVEL_BROKEN"` when exceeded.
- Provide `latch_and_freeze_segment(...)` helper for freezing remaining frames of a probe segment after trigger and disarming the probe.
- **TDD tests (`test_virtual_sensors.py`):**
  - Exact contact latch within **`< 0.1 um`** (`< 0.0001 mm`) even across a coarse `3.3 mm` approach step (`Z: 92.5 -> 89.2`, analytical contact at `90.00000 mm`).
  - Hardware-faithful `Input-Stop` verifies latched `q(t*)` differs from overshoot `axes_curr`, remaining segment frames freeze at `q(t*)`, and probe disarms.
  - Overtravel `> 1.5 mm` sets `overtravel_exceeded=True` and `fault_code == "SETTER_OVERTRAVEL_BROKEN"` with `level == "GUARD_TRIP"`.

### Task M1.6 — Headless Boundary Static Audit (`test_headless_boundary.py`)
- AST-parse every `.py` file under `backend/src/machine_sim/core/` and assert zero forbidden UI/window/web imports.

---

## 4. Hard Exit Gate (M1)

1. `cd machine_sim_studio\backend && uv run pytest -v` — 100% PASS with zero skipped core tests.
2. Static AST audit confirms zero UI/web imports in `backend/src/machine_sim/core/`.
3. Independent Coordinator execution of:
   ```powershell
   powershell -NoProfile -ExecutionPolicy Bypass -File ".\machine_sim_studio\scripts\verify_gate.ps1" -Milestone M1
   ```
   exits `0`, AND `verify_gate.ps1 -Milestone M0` still exits `0`.
4. Zero files outside `Grinding_control/machine_sim_studio/` created, modified, or deleted.
