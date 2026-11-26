# Milestone M4 Implementation Plan — Visual Machine Builder (3D Gizmo / URDF) & Live `SMC606-IEC` SIL/HIL Bridge

- **Author / Role:** Coordinator / Planner / Gatekeeper (`Carbon High`)
- **Assignee / Role:** Implementer Workers (`Neon XHigh`, 2 parallel workers with disjoint ownership)
- **Target Scope:** `Grinding_control/machine_sim_studio/{backend,frontend}/`
- **Frozen Contract Baseline:** `machine_sim_studio/docs/contracts/` (`v1.1.0-frozen`)
- **Hardware Safety Baseline:** `smc606 docs/SMC606_IEC_CAPABILITY_GUIDE.md` + `industrial-domain-safety` (default SIL/loopback; no unauthorized live PLC actuation!)
- **Methodology:** Strict TDD (`Red -> Green -> Refactor`)
- **Exit Gate Command:**
  ```powershell
  powershell -NoProfile -ExecutionPolicy Bypass -File ".\machine_sim_studio\scripts\verify_gate.ps1" -Milestone M4
  ```

---

## 1. Strict Scope & Safety Boundaries

1. **Allowed Write Scope:**
   - **Worker A (Backend):** `backend/src/machine_sim/core/urdf_io.py` (NEW file only — do NOT modify the 5 existing M1 core modules!), `backend/src/machine_sim/drivers/{manual_jog.py,headless_batch.py,smc606_bridge.py}`, `backend/src/machine_sim/server/app.py`, `backend/tests/{test_urdf_io.py,test_drivers_and_batch.py,test_smc606_bridge.py,test_server_api.py}`.
   - **Worker B (Frontend):** `frontend/src/` and `frontend/tests/` ONLY.
2. **Forbidden Scope:**
   - Do **NOT** modify existing M1 core modules (`manifest_schema.py`, `geometry_builder.py`, `kinematic_tree.py`, `collision_engine.py`, `virtual_sensors.py`) or `backend/src/machine_sim/plugins/`.
   - `core/urdf_io.py` MUST import only pure stdlib (`xml.etree.ElementTree`, `math`, `json`, `pathlib`, `typing`) + `machine_sim.core.manifest_schema` so `test_headless_boundary.py` stays 100% green.
   - Do **NOT** modify `docs/contracts/`, `scripts/verify_gate.ps1`, `docs/00..03`, `machines/`, or any file outside `machine_sim_studio/`.
   - Do **NOT** implement M5–M6 artifacts (`pressbrake_*`, `electric_servo_pressbrake_7axis`, `laser_tube`, `welder_3p2r`, `painter_3p2r`).
3. **Industrial Hardware Safety Mandate:**
   - `SMC606_LiveBridgeDriver` MUST default to `allow_live_hardware: bool = False` (rejecting non-loopback IP addresses unless explicitly enabled by caller). All automated tests run strictly on local loopback (`127.0.0.1`, ephemeral port `0`).
   - Hard-limit interlock per `SMC606_IEC_CAPABILITY_GUIDE.md` §3.1 #4: when ANY axis trips `EL+` or `EL-`, assert BOTH per-axis limit flags AND the `group_stop_interlock` flag.

---

## 2. Locked M4 REST & WebSocket Interface Contracts (Shared Between Worker A & Worker B)

### A. Visual Machine Builder REST & WS Endpoints
1. **`PUT /api/machines/{machine_id}/manifest`**
   - Body: `{ "manifest": <MachineManifest v1.1 JSON>, "persist": false }`
   - Validates `manifest` with `MachineManifest.model_validate(...)`, enforces `manifest.machine_id == machine_id` and safe ID (no path traversal), refreshes in-memory `MachineAssetStore` bundle + clears stale `.glb` cache, and persists to `machines/{machine_id}/machine.json` ONLY when `persist === true`.
   - Returns: `{ "machine_id": str, "persisted": bool, "manifest": <manifest dump + has_workpiece + default_cycle_summary> }`.
2. **`GET /api/machines/{machine_id}/urdf`**
   - Exports validated URDF XML (`media_type="application/xml"`) with `mm -> m` and `deg -> rad` conversion plus `<machine_sim>` v1.1 extension metadata.
3. **`POST /api/machines/import-urdf`**
   - Body: `{ "urdf_xml": "<robot ...>...</robot>", "machine_id": optional_str, "persist": false }`
   - Parses URDF via `urdf_to_manifest(...)`, validates `MachineManifest v1.1`, registers in memory (and optionally persists inside `machines/{machine_id}/machine.json` when `persist === true` and `machine_id` is safe), returns `{ "machine_id": str, "persisted": bool, "manifest": <manifest dump + has_workpiece> }`.
4. **`WS /ws/sim` Additive Builder Command (`update_joint_origin`):**
   - Client -> Server:
     ```json
     {
       "cmd": "update_joint_origin",
       "joint_id": "J_Workhead_Mount",
       "origin_xyz": [0.0, 0.0, 82.0],
       "origin_rpy": [0.0, 90.0, 0.0]
     }
     ```
   - Server updates the active session's manifest joint `origin_xyz`/`origin_rpy`, rebuilds `KinematicTreeSolver` cleanly, and immediately responds with updated `SimStateFrame` v1.1 (`label: "Builder: J_Workhead_Mount"`).

### B. `SMC606-IEC` Live Bridge REST Status Endpoints
1. **`GET /api/bridge/smc606/status`**
   - Returns:
     ```json
     {
       "connected": false,
       "protocol": "modbus_tcp",
       "host": "127.0.0.1",
       "port": 502,
       "hz": 50.0,
       "allow_live_hardware": false,
       "machine_id": "mr_ae20_4axis_grinder",
       "cycle_count": 0,
       "last_step_ms": 0.0,
       "virtual_io": {
         "IN20_Probe": false,
         "EL_P": {},
         "EL_N": {},
         "group_stop_interlock": false
       }
     }
     ```
2. **`POST /api/bridge/smc606/connect`**
   - Body: `{ "protocol": "modbus_tcp" | "raw_tcp", "host": "127.0.0.1", "port": int, "hz": 50.0, "allow_live_hardware": false, "machine_id": optional_str }`
   - Rejects non-loopback `host` with HTTP `403` when `allow_live_hardware === false`.
3. **`POST /api/bridge/smc606/disconnect`** -> cleanly stops bridge loop and returns updated status dict.

---

## 3. Task Breakdown

### Task M4.1 — `backend/src/machine_sim/core/urdf_io.py` (Worker A, Strict TDD)
- Implement `manifest_to_urdf(manifest: MachineManifest) -> str` and `urdf_to_manifest(urdf_xml: str, *, machine_id: Optional[str] = None) -> MachineManifest`.
- **Unit conversions (mandatory):**
  - Export (`MachineManifest -> URDF`): lengths `mm -> m` (`* 1e-3`), angles `deg -> rad` (`math.radians`). Map `revolute` with `continuous=True` to URDF `type="continuous"`; `prismatic` / `revolute` limits converted accurately; export `<mimic joint="..." multiplier="..." offset="..."/>` (converting prismatic offset `mm -> m`, revolute offset `deg -> rad`); embed full v1.1 extensions (`world_up`, `machine_category`, `revolved_profile`, `extruded_profile`, `dual_gantry`, `drivetrain_ratio`, `linear_stretch`, `visibility_group`, `default_visibility`, `xray_alpha`, `feature_flag`, `axis_mapping`, `mounts`, `virtual_sensors`, `collision_rules`, `runtime_options`, `home`, `sign`) in a clean `<machine_sim version="1.1">` extension block.
  - Import (`URDF -> MachineManifest`): supports BOTH round-trip `<machine_sim>`-enriched URDFs AND plain standard ROS URDFs (no `<machine_sim>` block: converts `m -> mm` and `rad -> deg`, reads `<box>`, `<cylinder>`, `<mesh>`, `<fixed|prismatic|revolute|continuous>`, `<mimic>`, `<limit>`, `<axis>`, `<origin>`, infers `axis_mapping` and safe default `collision_rules`).
- **TDD tests (`tests/test_urdf_io.py`):**
  - Round-trip `mr_ae20_4axis_grinder/machine.json`, `custom_5axis_xyzbc_grinder/machine.json`, AND a v1.1 Pressbrake manifest (`+Y`, `dual_gantry_coupled`, `drivetrain_ratio`, `linear_stretch`, `extruded_profile`) -> verify topology, origins (`< 1e-6 mm`), limits, `world_up`, mounts, sensors, collision rules, and identical FK transforms before & after round-trip!
  - Import a plain standard ROS URDF (in meters & radians, zero `<machine_sim>` block) -> verify exact `m -> mm` and `rad -> deg` conversion and valid `KinematicTreeSolver.solve()`.

### Task M4.2 — `backend/src/machine_sim/drivers/manual_jog.py` & `headless_batch.py` (Worker A, Strict TDD)
1. **`manual_jog.py` (`ManualJogDriver`):**
   - `home()`, `set_axes(axes, spindle_on=..., is_rapid=...)`, `jog_axis(axis_name, delta)` with optional limit clamping (`enforce_limits`), returning structured `JogStepResult(axes, kin_state, collision_report, process_output)`.
   - **TCP Pivot Jog (`jog_tcp_delta(delta_xyz_mm, delta_rpy_deg=..., frame="world"|"workpiece", damping=1e-3)`):** Computes numerical geometric Jacobian of the active tool (or workpiece) TCP via central finite differences and solves damped least-squares $\Delta q = J^T (J J^T + \lambda^2 I)^{-1} \Delta x$ so rotating a rotary axis (`B` or `C`) compensates linear axes (`X, Y, Z`) to keep TCP pivot stationary!
2. **`headless_batch.py` (`HeadlessBatchRunner`):**
   - Runs full trajectories at **`100x+` realtime** without stopping early on first crash (Architecture Spec §6 #3).
   - Evaluates FK, `CollisionEngine`, `VirtualSensorEngine` (`Input-Stop` probe latch), and optional `GrindingSubtractivePlugin`.
   - Collects complete violation list (`violations[]` across every crashing/advisory/guard frame without halting), global `min_clearance_mm`, `probe_events[]`, `removed_volume_mm3`, optional `metrology_report`, `elapsed_wall_s`, `simulated_duration_s`, `speedup_factor`.
   - Writes structured JSON report (`write_json_report(path)`) AND watertight post-grind `.stl` (`export_workpiece_stl(path)`).
- **TDD tests (`tests/test_drivers_and_batch.py`):**
  - Joint jog + soft-limit enforcement + collision reporting.
  - TCP pivot jog on 5-axis `XYZBC` verifying rotary pivot keeps TCP position drift `< 0.05 mm`.
  - `HeadlessBatchRunner` on a multi-crash trajectory proving it does **NOT** stop on first crash (logs ALL violations across multiple segments!), achieves `>= 100x` realtime speed vs nominal 60 Hz cycle duration, writes valid JSON report, and exports a valid watertight post-grind `.stl` on `MR-AE20 sample_cycle.json`.

### Task M4.3 — `backend/src/machine_sim/drivers/smc606_bridge.py` (Worker A, Strict TDD)
- Pure Python stdlib (`socket`, `struct`, `threading`, `json`) — zero fragile native deps!
- **`SMC606RegisterMap`:** Grounded in `SMC606_IEC_CAPABILITY_GUIDE.md` §3.1 #13:
  - Holding Registers `DR[0..5]` (wire addr `30000..30011`, 2 regs/axis IEEE 754 float32 big-endian) for commanded positions of 6 axes (`X, Y, Z, C, B, U`).
  - Holding Registers `DR[10..15]` (wire addr `30020..30031`) for latched `q(t*)` feedback from virtual `LTC0` (`IN20`).
  - Holding Register `DWS[0]` (wire addr `0`) for PLC status/control bitmask (`bit0=SpindleOn`, `bit1=IsRapid`, `bit2=ProbeArmed`, `bit3=CycleRunning`).
  - Coils `M0..M15` (wire addr `0..15`): `M0 = IN20_Probe` (virtual probe trigger), `M1 = GroupStopInterlock`, `M2 = CriticalCrash`, `M3 = SetterOvertravelBroken`, `M4..M9 = EL+[0..5]`, `M10..M15 = EL-[0..5]`.
- **Transport Implementations:**
  - `ModbusTcpClient` (genuine Modbus TCP MBAP framing: FC03 Read Holding Registers, FC15 Write Multiple Coils, FC16 Write Multiple Registers).
  - `RawTcpClient` (newline-delimited JSON state/IO frames on port `5000`).
- **`SMC606_LiveBridgeDriver`:**
  - Enforces `allow_live_hardware=False` guard (blocks non-loopback hosts with `PermissionError`).
  - `sync_once()` reads 6-axis PLC pose + IO -> runs `KinematicTreeSolver.solve`, `CollisionEngine.check`, `VirtualSensorEngine.check_step` (`< 0.1 um` bisection!) -> computes virtual `IN20_Probe`, `EL+`/`EL-` hard limits, `group_stop_interlock`, `latched_axes` -> writes feedback back to PLC registers/coils and records `last_step_ms`.
  - Background `50 Hz` (`20 ms`) `start()`/`stop()` loop.
- **`MockSMC606SoftPLC` (Loopback SIL Server for both Modbus TCP & Raw TCP):**
  - Real `socket` TCP server binding `127.0.0.1:0` serving genuine Modbus TCP MBAP requests AND Raw TCP frames so tests exercise real network sockets end-to-end!
- **TDD tests (`tests/test_smc606_bridge.py`):**
  - Hardware safety guard blocks non-loopback IP (`192.168.1.3`) when `allow_live_hardware=False`.
  - Full **10-step SIL cycle** (*Home -> C0 -> Align -> Probe `IN20` -> Retract -> 4-Flute Grind at `C = 0°, 90°, 180°, 270°` -> Retract*) over **real localhost Modbus TCP** AND **real localhost Raw TCP**:
    - Verifies `IN20_Probe` coil latches `True` on contact and writes exact latched `q(t*)` (`< 0.1 um`) back into `DR[10..15]`.
    - Verifies `EL+`/`EL-` + `group_stop_interlock` assert back to SoftPLC when an axis exceeds limits.
    - Verifies median/mean core step latency **`<= 2.0 ms/frame`**!

### Task M4.4 — Wire Builder, URDF & Bridge Endpoints in `server/app.py` (Worker A)
- Add `PUT /api/machines/{machine_id}/manifest`, `GET /api/machines/{machine_id}/urdf`, `POST /api/machines/import-urdf`, `WS /ws/sim` `update_joint_origin`, and `/api/bridge/smc606/{status,connect,disconnect}`.
- Extend `tests/test_server_api.py` covering URDF export/import round-trip over HTTP, `PUT manifest`, `WS update_joint_origin`, and `/api/bridge/smc606/*` safety guard (403 on `192.168.1.3` when `allow_live_hardware=False`) + live loopback connect/disconnect!

### Task M4.5 — Frontend Visual Machine Builder (`3D Gizmo` + `URDF` + `SMC606` Panel) (Worker B)
- Create `frontend/src/utils/builderTransforms.ts`:
  - Pure unit-tested SE(3) math helpers (`worldTransformToLocalOrigin`, `rotationMatrixToFixedRpyDeg`, `fixedRpyDegToRotationMatrix`) converting a Three.js dragged world transform (`position`, `quaternion`) back into parent-local `origin_xyz` (`mm`) and fixed-axis `origin_rpy` (`deg`, `Rz@Ry@Rx`) matching `kinematics-and-frames.v1.1.md` §1!
- Create `frontend/src/components/MachineBuilderPanel.tsx`:
  - Assembly Tree (`links` + `joints`), joint selection, Gizmo mode (`Translate` / `Rotate`), numeric `origin_xyz` (`mm`) & `origin_rpy` (`deg`) editor, `Save Manifest`, `Download machine.json`, `Export URDF`, `Import URDF` (file input calling `POST /api/machines/import-urdf`).
- Create `frontend/src/components/Smc606BridgePanel.tsx`:
  - Compact `SMC606-IEC` SIL/HIL bridge control & virtual I/O LED panel (`Modbus TCP 502` / `Raw TCP 5000`, `IN20_Probe`, `EL+`, `EL-`, `GroupStop`, `50 Hz`, `last_step_ms`, safe loopback default).
- Update `frontend/src/components/MachineViewport3D.tsx`:
  - When `builderMode && selectedJointId`: render `<TransformControls>` from `@react-three/drei` anchored at the selected joint's world pose, disable `OrbitControls` while dragging (`dragging-changed`), and invoke `onJointOriginChange(jointId, origin_xyz, origin_rpy)` live!
- Update `frontend/src/types/sim.ts` & `frontend/src/App.tsx`:
  - Add Studio Mode toggle (`Simulation` vs `Machine Builder`) in full Studio mode (`embed=false`).
  - Keep `?embed=true` 100% chrome-less (zero Builder/Bridge chrome rendered in embed mode!).
- Create `frontend/tests/builderTransforms.test.ts` (native Node 22 `node:test`) verifying `fixedRpyDegToRotationMatrix <-> rotationMatrixToFixedRpyDeg` round-trip across general 3D orientations and `worldTransformToLocalOrigin` with rotated parent links.
- Verify `npm.cmd test` (all M2 + M3 + M4 tests pass) and `npm.cmd run build` (`tsc -b && vite build` -> 0 errors, 0 warnings).

---

## 4. Hard Exit Gate (M4)

1. `backend\.venv\Scripts\pytest.exe -v` passes 100% of M1 + M2 + M3 + M4 tests (`URDF` round-trip, `ManualJogDriver` + TCP pivot, `HeadlessBatchRunner` full violation list + `>= 100x` speed + `.stl` export, `SMC606-IEC` 10-step SIL cycle with `IN20` latch & `EL+`/`EL-` feedback & `<= 2 ms/frame` core step latency, plus Builder/URDF/Bridge REST & WS endpoints).
2. `test_headless_boundary.py` confirms zero forbidden UI/web imports in `backend/src/machine_sim/core/` (including new `urdf_io.py`).
3. `frontend`: `npm.cmd test` passes 100% and `npm.cmd run build` exits `0` with `0` errors.
4. Independent Coordinator execution of `verify_gate.ps1 -Milestone M4` (plus regression M0–M3) exits `0`, `M5` still fails cleanly, and `2,483` files outside `machine_sim_studio/` remain untouched.
