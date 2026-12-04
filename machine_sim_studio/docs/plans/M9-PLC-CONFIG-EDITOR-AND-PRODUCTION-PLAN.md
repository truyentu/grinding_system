# Milestone M9 Implementation Plan — Live PLC/CNC Variable Mapper (`ConfigEditor`) & 1-Click Single-Port Production Launcher

> **For agentic workers:** Execute strictly under TDD (`Red -> Green -> Refactor`) within your assigned disjoint file ownership boundary. Zero modifications to `backend/src/machine_sim/core/`, `docs/contracts/`, or any file outside `machine_sim_studio/`.

- **Goal:** Complete Phase 2 by adding (1) a declarative **PLC/CNC Variable Mapper (`ConfigEditor`) & `ConnectionTester` + Local SoftPLC Sandbox** (inspired directly by `CncViewer.ConfigEditor` and `CncViewer.ConnectionTester` in `MachineSimulation.DX`) so engineers map `SMC606-IEC` Modbus TCP registers/coils (`FLOAT32_BE`, `FLOAT32_CDAB`, `INT32_BE`, `INT16`, `COIL`, `BITMASK`) to any machine axis, 2-position pneumatic link, process I/O flag, and feedback latch/encoder (`IN20`, `ENC5`) without writing code; and (2) **Single-Port Production SPA Serving** in FastAPI (`http://127.0.0.1:8000`) + 1-click PowerShell 5.1 launcher `scripts/start_studio.ps1`.
- **Architecture:** Additive `backend/src/machine_sim/drivers/plc_config_mapper.py`, static SPA mount in `server/app.py`, and `scripts/start_studio.ps1`, paired with `frontend/src/utils/plcConfigHelpers.ts` and `frontend/src/components/PlcConfigEditorPanel.tsx`.
- **Safety Invariant:** `allow_live_hardware: bool = False` by default — non-loopback PLC IPs (e.g., `192.168.1.3`) are strictly blocked unless explicitly authorized; the built-in SoftPLC Sandbox binds strictly to `127.0.0.1:0` loopback!

---

## 1. Locked Backend <-> Frontend Contracts (M9)

### 1.1. Declarative PLC Mapping Schema (`PlcMappingConfig`)
- **`PlcDataType`:** `"COIL" | "HOLDING_INT16" | "HOLDING_UINT16" | "HOLDING_INT32_BE" | "HOLDING_FLOAT32_BE" | "HOLDING_FLOAT32_CDAB" | "HOLDING_BITMASK"`
- **`PlcBindingKind`:**
  - `"axis_position"` (`plc_to_sim`: `eng_value = (raw_value * scale) + offset`, applied to `target_id` axis name e.g. `"X"`, `"Z"`, `"A1"`, `"R"`)
  - `"two_pos_link"` (`plc_to_sim`: boolean coil/bit -> maps `false -> pos_when_false`, `true -> pos_when_true` on `target_id` axis/joint)
  - `"process_io"` (`plc_to_sim`: boolean/numeric -> sets `target_id` in `process_io`, e.g. `"spindle_on"`, `"arm_probe"`, `"laser_on"`, `"DO_ArcStart"`, `"DO_Fluid_Needle"`, `"DI_BoothFan_OK"`, `"freeze_z"`)
  - `"sim_feedback"` (`sim_to_plc`: writes simulation state back to PLC coil/register! Supported `target_id` signals: `"IN20_Probe"`, `"GroupStopInterlock"`, `"CriticalCrash"`, `"SetterOvertravel"`, `"ENC5_Counts"`, `"EL_P:<axis>"`, `"EL_N:<axis>"`)
- **`PlcBindingRule`:**
  ```json
  {
    "rule_id": "bind_x_pos",
    "enabled": true,
    "kind": "axis_position",
    "target_id": "X",
    "data_type": "HOLDING_FLOAT32_BE",
    "address": 30000,
    "bit_index": 0,
    "scale": 1.0,
    "offset": 0.0,
    "pos_when_false": 0.0,
    "pos_when_true": 50.0,
    "description": "SMC606 DR[0] (HMI 4x_30001) -> X Axis (mm)"
  }
  ```
- **`PlcMappingConfig`:**
  - `machine_id: str`, `protocol: "modbus_tcp" = "modbus_tcp"`, `unit_id: int = 1`, `poll_hz: float = 50.0`, `rules: List[PlcBindingRule]`.
  - Auto-generates sensible default rules for ANY machine (`DEFAULT_SMC606` template mapping each axis in `manifest.axis_mapping` to `DR[2*i]` = `30000 + 2*i` `HOLDING_FLOAT32_BE`, `DWS[0]` bit `0` -> `spindle_on` / `laser_on` / `DO_ArcStart` / `DO_Fluid_Needle`, bit `2` -> `arm_probe`, plus `IN20_Probe` -> `Coil 0`, `GroupStopInterlock` -> `Coil 1`, `CriticalCrash` -> `Coil 2`, and `ENC5_Counts` -> `HOLDING_INT32_BE` `30040` on `laser_tube`!).
  - Also bundled into `.msim` archive export/import (`plc_mapping.json`) when present!

### 1.2. REST Endpoints (`server/app.py`)
1. **`GET /api/machines/{machine_id}/plc-config`** -> returns active `PlcMappingConfig` (auto-generating default template if none saved yet).
2. **`PUT /api/machines/{machine_id}/plc-config`** (`{ "config": PlcMappingConfig, "persist": bool = false }`) -> validates & stores config.
3. **`POST /api/machines/{machine_id}/plc-config/reset-default`** -> restores clean category-aware `SMC606-IEC` default mapping for `machine_id`.
4. **`POST /api/plc-sandbox/start`** (`{ "machine_id"?: str }`) -> starts an in-process loopback `MockSMC606SoftPLC` on `127.0.0.1:0` (initializing holding registers from the machine's `home` axes!) and returns `{ "running": true, "host": "127.0.0.1", "port": 54321 }`.
5. **`POST /api/plc-sandbox/stop`** & **`GET /api/plc-sandbox/status`** -> `{ "running": bool, "host": "127.0.0.1", "port": int | null }`.
6. **`POST /api/plc-sandbox/write`** (`{ "data_type": PlcDataType, "address": int, "bit_index"?: int, "value": float | bool }`) -> lets the engineer poke simulated PLC registers/coils right from the UI `ConnectionTester` to watch live Digital Twin motion without external Modbus tools!
7. **`POST /api/machines/{machine_id}/plc-config/test-read`** (`{ "host": str, "port": int, "allow_live_hardware": bool = false }`) -> **ConnectionTester**: performs a single safe read/decode cycle against the target Modbus TCP server using the machine's `PlcMappingConfig` (enforcing `is_loopback_host` when `allow_live_hardware=False`!) and returns decoded per-rule values `{ "ok": true, "latency_ms": 0.85, "decoded_axes": {...}, "decoded_io": {...}, "rule_values": { "bind_x_pos": 0.0, ... } }`!
8. **`POST /api/machines/{machine_id}/plc-config/live-sync/start`** (`{ "host": str, "port": int, "hz": float = 30.0, "allow_live_hardware": bool = false }`) & **`POST /api/machines/{machine_id}/plc-config/live-sync/stop`** & **`GET /api/machines/{machine_id}/plc-config/live-sync/status`**:
   - Runs a clean background polling loop applying `plc_to_sim` rules to the active `/ws/sim` session (driving 3D kinematics, collision, sensors, and M3/M5/M6 process plugins live and broadcasting `SimStateFrame` + binary `0x01` mesh to connected `/ws/sim` clients!) AND writing `sim_feedback` rules (`IN20_Probe`, `ENC5_Counts`, `GroupStopInterlock`, `CriticalCrash`) back to the PLC!

### 1.3. Single-Port Production SPA Serving & `scripts/start_studio.ps1`
- In `create_app(..., frontend_dist_dir: Optional[Path] = None)` (`server/app.py`):
  - Default `frontend_dist_dir = Path(__file__).resolve().parents[4] / "frontend" / "dist"`.
  - When `frontend_dist_dir.is_dir()` and `(frontend_dist_dir / "index.html").is_file()`:
    - Mount `/assets` -> `StaticFiles(directory=frontend_dist_dir / "assets")` (if `assets/` exists).
    - Serve `GET /` (including `/?embed=true&...` query strings!) -> `FileResponse(frontend_dist_dir / "index.html")`.
    - Ensure `/api/*`, `/ws/*`, `/docs`, `/redoc`, `/openapi.json` ALWAYS take strict precedence and unknown `/api/*` paths still return proper `404` JSON!
- Create `machine_sim_studio/scripts/start_studio.ps1` (PowerShell 5.1 strict-mode compatible — no `&&`, no `?:`/`??`):
  - Parameters: `[int]$Port = 8000`, `[string]$BindHost = "127.0.0.1"`, `[switch]$RebuildFrontend`, `[switch]$DryRun`.
  - Refreshes `$env:Path` from Machine+User Registry; verifies `backend\.venv\Scripts\uvicorn.exe`; builds `frontend\dist` via `npm.cmd run build` if `dist\index.html` is missing or `-RebuildFrontend` is passed; in `-DryRun` prints the verified launch command & exits `0`; otherwise starts `uvicorn` serving both REST/WS and the built 3D Studio SPA on `http://$BindHost`:`$Port`!

---

## 2. Parallel Worker Split & Strict Disjoint File Ownership

### Worker A — `M9 Backend PLC ConfigMapper, Live Sync, SPA Mount & Launcher Implementer`
**WRITE ownership:**
- `machine_sim_studio/backend/src/machine_sim/drivers/plc_config_mapper.py` (NEW)
- `machine_sim_studio/backend/src/machine_sim/builder/package_archive.py` (include optional `plc_mapping.json` in `.msim` export/import cleanly)
- `machine_sim_studio/backend/src/machine_sim/server/app.py` (wire M9 PLC Config / Sandbox / ConnectionTester / Live-Sync endpoints + static `frontend/dist` SPA serving)
- `machine_sim_studio/scripts/start_studio.ps1` (NEW PowerShell 5.1 1-click launcher with `-DryRun` support)
- `machine_sim_studio/backend/tests/test_m9_plc_mapper_and_spa.py` (NEW)
- `machine_sim_studio/backend/tests/test_server_api.py` (append M9 integration tests)

**READ-ONLY (FORBIDDEN TO EDIT):** `backend/src/machine_sim/core/*`, `docs/contracts/*`, `frontend/*`, anything outside `machine_sim_studio/`.

### Worker B — `M9 Frontend PLC ConfigEditor & ConnectionTester UI Implementer`
**WRITE ownership:**
- `machine_sim_studio/frontend/src/types/sim.ts` (additive M9 DTOs: `PlcDataType`, `PlcBindingKind`, `PlcBindingRuleDTO`, `PlcMappingConfigDTO`, `PlcSandboxStatusDTO`, `PlcTestReadResponseDTO`, `PlcLiveSyncStatusDTO`)
- `machine_sim_studio/frontend/src/utils/plcConfigHelpers.ts` (NEW pure TypeScript helpers: `formatHmiAddressHint` converting 0-based wire addr `30000` -> `HMI 4x_30001 / DR[0]` and coil `0` -> `HMI 0x_1 / M0`, `validatePlcBindingRule`, `detectDuplicateSimTargets`, `computePreviewScaledValue`)
- `machine_sim_studio/frontend/src/components/PlcConfigEditorPanel.tsx` (NEW CAM `PLC ConfigEditor & ConnectionTester` panel: rule table to add/edit/toggle/delete `axis_position`, `two_pos_link`, `process_io`, `sim_feedback` bindings with live `HMI 1-based / SMC606 DR/DWS/M` address hints, `Save Mapping` / `Reset Default`, 1-click `Start Local SoftPLC Sandbox`, `ConnectionTester (Test Read)` showing live decoded values & latency, `Sandbox Register Poker` to write test float/coil values and watch the 3D machine move live, and `Start / Stop Live Sync` with `allow_live_hardware` safety guard!)
- `machine_sim_studio/frontend/src/App.tsx` (integrate `PlcConfigEditorPanel` cleanly alongside `Smc606BridgePanel`)
- `machine_sim_studio/frontend/tests/m9PlcConfigUx.test.ts` (NEW Node unit tests)

**READ-ONLY (FORBIDDEN TO EDIT):** `backend/*`, `machines/*`, `scripts/*`, `docs/contracts/*`, anything outside `machine_sim_studio/`.

---

## 3. Hard Exit Gate Criteria (`verify_gate.ps1 -Milestone M9` & `-Milestone All`)

1. All 4 required M9 files exist and are non-empty; `verify_gate.ps1 -Milestone M9` exits `0`.
2. **`verify_gate.ps1 -Milestone All -CheckGitCleanOutsideStudio`** exits **`0`** across ALL **10 Milestones (`M0 → M9`)**!
3. `powershell -NoProfile -ExecutionPolicy Bypass -File .\machine_sim_studio\scripts\start_studio.ps1 -DryRun` exits `0`.
4. **Backend Pytest (`-W error`):**
   - Verifies codec round-trips for `COIL`, `HOLDING_INT16`, `HOLDING_UINT16`, `HOLDING_INT32_BE`, `HOLDING_FLOAT32_BE`, `HOLDING_FLOAT32_CDAB`, `HOLDING_BITMASK` + `scale`/`offset`/`two_pos_link`.
   - Verifies `allow_live_hardware=False` strictly blocks `192.168.1.3` on both `test-read` and `live-sync/start`.
   - Verifies full loopback Digital Twin loop: start SoftPLC sandbox -> poke `X`/`Z` registers & `spindle_on` coil -> `test-read` & `live-sync` update 3D `SimStateFrame` on `/ws/sim` AND write back `IN20_Probe` / `ENC5_Counts` to SoftPLC registers!
   - Verifies FastAPI single-port SPA serving (`GET /` and `GET /?embed=true&machine=electric_servo_pressbrake_7axis` return HTML 200 when `dist/index.html` is present while `/api/machines` returns JSON 200 and `/api/nonexistent` returns JSON 404).
5. **Frontend Build & Unit Tests:** `npm.cmd test` and `npm.cmd run build` pass with 0 errors and 0 regressions across M2–M9.
