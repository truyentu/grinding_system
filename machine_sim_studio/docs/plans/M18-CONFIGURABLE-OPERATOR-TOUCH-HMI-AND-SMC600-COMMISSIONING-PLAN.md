# Milestone M18 Plan — Configurable Multi-Machine Shop-Floor Operator Touch HMI (`VI/EN` + `PIN` + `HMI Configurator` + `Lite 2D/3D Responsive`), `Modbus/IEEE` Register Map Export & `SMC604/606` Dry-Run Air-Cut / I/O Commissioning Pack (`ReviewOnly=1`)

- **Status:** COMPLETED, VERIFIED & HARDENED (`TDD Red -> Green -> Refactor`)
- **Baseline:** Commit `811aa64` on `main` (frozen tag `v1.1.0-hardened` = `4534a66`; `465/465` gate checks, `258/258 pytest`, `86/86` FE tests)
- **Scope & Safety Locks:**
  - Read-only `100%` outside `machine_sim_studio/` (`2,483` files untouched, including `examples/smc600/*` and `docs/evidence/*`).
  - Read-only `100%` frozen contracts `docs/contracts/*.v1.1.*`, `backend/src/machine_sim/core/*.py`, and `machines/mr_ae20_4axis_grinder/machine.json` (plus zero edits to existing `machines/*/machine.json`).
  - Preserve all `manifold3d` Boolean stability fixes in `grinding_subtractive.py` / `headless_batch.py` and `100%` backward compatibility with `?embed=true` (`embed-mode.v1.1.md`).
  - Hard-lock `allow_live_hardware=False` and `ReviewOnly=1` (`127.0.0.1` loopback only).

---

## 1. `M18.1` — Multi-Machine `OperatorHmiProfile` Engine, `PIN` Security & `Weintek/MCGS` Register Map Exporter (`backend/src/machine_sim/hmi/`)

1. **Strict Schema & Validation (`hmi/schema.py`, `hmi/pin_auth.py`):**
   - `OperatorHmiProfile` stored centrally in `backend/src/machine_sim/hmi/` (optional runtime overrides in `machine_sim_studio/hmi_profiles/` when `persist=True`) so `machines/*/machine.json` remain `100%` untouched.
   - Bilingual `LocalizedLabel` (`{ label_vi, label_en }`, default `vi`), `quick_presets` grid, `parameter_groups` (`number` / `select` / `boolean` with `min_value`, `max_value`, `step`, `unit`, `requires_pin: bool`), `jog_config` (`jog_steps_mm`, `jog_steps_deg`, slow/fast speeds), and SHA-256 `engineer_pin_sha256` (`hmac.compare_digest` verification, default commissioning PIN `"2026"`, configurable `4..8` digits).
   - Non-overlapping `HmiModbusRegisterBinding` (`IEEE_FLOAT32` 2 words, `INT32` 2 words, `COIL` 1 bit) enforcing zero word-range collisions across user parameters and reserved `SMC604/606-BAS` Protocol v1 (`REG0..1`, `IEEE20..56`, `REG200..210`, `BIT0`) + `SMC606-IEC` (`DWS[0]`, `DR[0..15]`, `M0..15`) registers.
2. **Built-In `7/7` Ready-to-Run Profiles (`hmi/default_profiles.py`):**
   - **Deep `100%` `mr_ae20_dualwheel_grinder`:** `Ø4, 6, 8, 10, 12, 14, 16, 18, 20 mm` quick presets, `2/3/4` equal & `0/85/180/265°` unequal flutes, 3 modes (`Mài Mặt Đầu` / `Mài Thân Xoắn` / `Đại Tu Toàn Bộ + Vát Góc`), regrind stock, and micrometer (`panme`) Dual-Wheel #1/#2 + `spacer` calibration wired directly to `DualWheelDressingCalibration`, `c_spindle_er32` clearance audit, and `M17` CAM/PVT synthesis.
   - **Complete Domain Profiles for Remaining 6 Machines:** `mr_ae20_4axis_grinder`, `custom_5axis_xyzbc_grinder` (5-axis ball-nose / corner-radius / fluting-from-solid), `electric_servo_pressbrake_7axis` (sheet thickness, bend angle, V-die, crowning/AOPD), `laser_tube`, `welder_3p2r`, and `painter_3p2r`.
3. **External HMI Register Map Exporter (`hmi/register_map_exporter.py`):**
   - Exports `1:1` `SMC604/606-BAS` & `SMC606-IEC` Weintek (`4x_`/`0x_`) and MCGS (`4xxxxx`/`0xxxxx`) Modbus & IEEE-754 Float32 register maps to `.json`, `.csv`, and `.md`.

## 2. `M18.2` — Safe `Air-Cut Dry-Run` Compiler & `SMC604/606` Cabinet Wiring / Polarity Self-Test Pack (`ReviewOnly=1`) (`hmi/air_cut.py`, `hmi/commissioning_pack.py`)

1. **Air-Cut Safe Offset Transform (`compile_air_cut_dry_run`, `compile_non_grinder_air_cut_dry_run`):**
   - Transforms 3D simulation frames, `.nc` (`G90/G91` modal-safe decimal formatting), `SMC604/606-BAS` (`Smc606MotionPlan` + `.bas`), and `XYZ+C(+B) PVT` (`.pvt.json` + `.bas`) across all `7/7` machines (3 grinders + 7-axis pressbrake `+Y1/+Y2` lift + laser/welder/painter `+Z` lift & process-off) with live `/ws/sim` `SimSession` synchronization (`sync_air_cut_to_session=True`), configurable `air_cut_z_offset_mm >= +15.0 mm` and/or `air_cut_x_retract_mm`, optional `force_spindle_off=True` (`M5` spindle lock), disarmed probes, **mandatory post-offset soft-limit validation on every axis** (`SoftLimitViolationError` on excursion), and 3D `CollisionEngine` verification (`0` collisions with workpiece stock, `c_spindle_er32` collet, and setter housing; `ReviewOnly=1`, `allow_live_hardware=False`).
2. **Cabinet Wiring & Sensor Polarity Self-Test Pack (`generate_smc600_commissioning_pack`):**
   - Emits stand-alone `SMC604/606-BAS` (`ReviewOnly=1`) `.bas` verified statically against all `1,014` PE SDK symbols (`SMCReadInBit`, `SMCSetProfileUnit`, `SMCPmoveUnit`, etc.) + exact BASIC call arities, and qualified via `127.0.0.1` loopback SIL (`SIL_SIMULATED_PASS`, `docs/evidence/smc604-606-bench-status.json` `100%` untouched):
     - **(a)** Sequential sensor (`IN20`, `IN21`...) idle-level check + manual tap + release verification detecting stuck inputs or inverted `NO/NC` polarity prior to motion;
     - **(b)** Sequential safe positive axis jog on axes `0..3` (`+1.0 mm` / `+5.0°` then exact return to origin);
     - **(c)** Structured commissioning & wiring inspection checklist in `.md` and `.json`.

## 3. `M18.3` — FastAPI Endpoints, Responsive `Operator HMI` (`?mode=operator`), `Lite 2D DRO` & `HMI Configurator`

1. **FastAPI (`server/app.py`):**
   - `GET/PUT /api/machines/{machine_id}/operator-hmi`, `POST /api/machines/{machine_id}/operator-hmi/verify-pin`, `POST /api/machines/{machine_id}/operator-hmi/reset-default`, `POST /api/machines/{machine_id}/operator-hmi/calibrate-wheels`, `GET /api/machines/{machine_id}/operator-hmi/register-map/{json|csv|markdown}`, `POST /api/machines/{machine_id}/commissioning/generate`, and `GET /api/machines/{machine_id}/commissioning/latest/{artifact_kind}`.
2. **Touch Operator HMI & Kiosk Mode (`frontend/src/`):**
   - Top 3-way Studio switcher (`Operator HMI | Simulation | Machine Builder`) + direct kiosk URL `?mode=operator&machine=...` (`?embed=true` `100%` preserved).
   - **Responsive Split:** Landscape Left (Touch Tabs) – Right (3D + 2D Slice + Big DRO); Portrait (`768×1366`) Top (3D/2D + Big DRO) – Bottom (Touch Tabs) with zero horizontal clipping at `100%` zoom.
   - Instant **`VI <-> EN`** switcher + **`Lite 2D DRO Mode`** toggle (unmounts WebGL 3D canvas, keeping giant DRO + sensor LEDs + 2D SVG slice for low-spec Mini-PCs).
   - **4 Shop-Floor Tabs:** `(1) Vận Hành / Recipe` (preset buttons, Cycle & Air-Cut), `(2) Jog & Đối Dao` (`0.001/0.01/0.1/1.0`, Home), `(3) Bù Đá & Hiệu Chuẩn` (micrometer Wheel #1/#2 + `spacer` + `PIN`), `(4) Nghiệm Thu & Cấu Hình HMI` (`PIN`-gated `HMI Configurator` + `.bas`/register-map downloads).

## 4. `M18.4` — Verification Gate (`scripts/verify_gate.ps1`), Governance Docs & Git Commit

1. Extend `scripts/verify_gate.ps1` (strict Windows PowerShell 5.1 syntax: no `&&`, `?:`, `??`, `-AsHashtable`) adding `"M18"` to `[ValidateSet]` and `"All"`.
2. Pass `100%`: `powershell -NoProfile -ExecutionPolicy Bypass -File ".\machine_sim_studio\scripts\verify_gate.ps1" -Milestone All -CheckGitCleanOutsideStudio`.
3. Update `docs/02-STATUS.md` (preserving `uv`, `Node.js`, `Git`, `2,483`) and `docs/01-ROADMAP-AND-MILESTONES.md`, then commit cleanly on `main` (`v1.1.0-hardened` preserved at `4534a66`).
