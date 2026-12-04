# M12 — `SMC604/606-BAS` Stand-Alone BASIC (`ReviewOnly=1`) Post-Processor, HMI Handshake Simulator & `F01..C01` SIL Bench Qualification Harness

- **Milestone:** `M12`
- **Status:** `COMPLETED_AND_VERIFIED_GREEN` *(2026-11-26)*
- **Frozen Contracts:** `docs/contracts/*.v1.1.*` (`100%` read-only), `backend/src/machine_sim/core/*.py` (`100%` untouched), `manifold3d` stability fixes in `grinding_subtractive.py` & `headless_batch.py` (`100%` preserved), `allow_live_hardware = False` & `ReviewOnly = 1` hard-locked.
- **Workspace Boundary:** `100%` read-only outside `machine_sim_studio/` (`2,483` files outside `machine_sim_studio/` — including `examples/smc600/*` and `docs/evidence/*` — strictly untouched).

---

## 1. Architecture & Safety Design

### M12.1 — Safe `SMC604/606-BAS` Post-Processor & Static Verifier (`backend/src/machine_sim/cam/smc600_basic_post.py`)
- **Authorization & Hardware Lock:**
  - Rejects `allow_live_hardware=True` (or `plan.allow_live_hardware=True`) with `PermissionError`.
  - Rejects uncertified / failed programs (`certification.verdict != "PASS"` or `not certification.smc604_606_release_authorized`) or mismatched `machine_id` with `ValueError`.
- **Outputs (`compile_smc600_basic_package`):**
  1. **Stand-Alone BASIC Source (`.bas`):**
     - Hard-locks `ReviewOnly = 1` at program entry (`Print "REVIEW ONLY: execution disabled"` + `End` prior to any `SMC*` call).
     - Zero forbidden calls: never enables servos (`SMCWriteSevonPin`), never disables/bypasses `ALM` (`SMCSetALMMode`), never writes scale/pulse-equiv (`SMCSetEquiv`), never homes or zeroes position counters (`SMCHomeMove`, `SMCSetPositionUnit`, `SMCSetEncoderUnit`, `SMCDefaultSet`, `Command=4`), never uses legacy context-sensitive motion (`VACC`, `VDEC`, `MPOS`, `IDLE`, `AXISSTOP`, `RAPIDSTOP`, `BASE`), and never calls `SMCSetVectorSprofile` in lookahead mode `1`.
     - Uses explicit `Tacc/Tdec` time-profile APIs (`SMCSetVectorProfileUnit`, `SMCSetVectorDecStopTime`, `SMCLineUnit` with `posi_mode=0` relative displacement for pure linear `XYZ` moves; `SMCSetProfileUnit`, `SMCSetDecStopTime`, `SMCPmoveUnit` with `posi_mode=0` relative displacement for pure rotary `C`/`B` index moves; `SMC604-BAS` restricted strictly to axes `0..3`).
     - Emits single-shot `IN20/LTC0` latch + `DSTP` input-stop probing sequence (`SMCLtcSetMode`, `SMCLtcSetSource`, `SMCLtcReset`, `SMCSetAxisIOMap`, `SMCSetIoDstpMode`, `SMCLtcGetNumber`, `SMCLtcGetValueUnit`, `SMCGetStopReason`) for `probe_search_ltc0`, separating latched coordinate from stopped coordinate and disarming `DSTP` before retract.
     - Initializes `HMI <-> SMC600` Protocol v1 handshake registers (`LastSeq = modbus_reg(200)`, `modbus_reg(201) = LastSeq`, `modbus_reg(204) = 1`).
  2. **HMI Register Recipe Package (`.hmi_recipe.json` / `Smc600HmiRecipePackage`):**
     - Encodes Protocol v1 register contract (`REG0`, `REG1` `1..3` only, `IEEE20/22/24/26` relative displacements, `IEEE30/32/34/36` `feed/Tacc/Tdec/timeout`, `REG200` commit-last -> `REG201` ack, `REG202` `0..5`, `REG203` `0/1001..1006`, `REG204=1`, `REG207..210`, `IEEE50..56`, `BIT0`) and ordered relative-displacement step table matching `Smc606MotionPlan`.
- **Static Source Verifier (`verify_smc600_basic_source`):**
  - Reads `docs/evidence/smc600-sdk-exports.json` strictly read-only, parses the `1,014` PE export symbols directly as raw file bytes (verifying DLL SHA-256 without loading/executing any DLL), and validates every `SMC*` identifier in active BASIC source against the normalized `1,014`-symbol export set.
  - Verifies BASIC block balance (`If/ElseIf/Else/EndIf`, `While/Wend`, `For/Next`, `Sub/End Sub`, `Goto` label resolution), `ReviewOnly = 1` entry guard integrity before any `SMC*` call, axis index bounds (`0..3` for `SMC604-BAS`), and absence of all forbidden APIs/tokens.

### M12.2 — `HMI <-> SMC600` Handshake State Machine & `F01..C01` SIL Bench Harness (`backend/src/machine_sim/cam/smc600_bench_sil.py`)
- **Loopback HMI <-> SMC600 Protocol v1 Simulator:**
  - Enforces `host == "127.0.0.1"` and `allow_live_hardware == False` (`PermissionError` otherwise).
  - Runs over genuine loopback Modbus TCP (`MockSMC606SoftPLC` on `127.0.0.1:0` + `ModbusTcpClient` `FC01/FC03/FC15/FC16`):
    - `REG0` (`0=XY`, `1=XYZ`, `2=XYZ+C`), `REG1` (`1=start`, `2=decel stop`, `3=immediate stop`; command `4` rejected with `1004` without altering `IEEE50..56`).
    - `IEEE20/22/24/26` relative displacement snapshot, `IEEE30/32/34/36` (`feed`, `Tacc`, `Tdec`, `timeout`), `REG200` written last -> `REG201` ack, `REG202` (`0..5` state), `REG203` (`0, 1001..1006`), `REG204=1`, `REG207`, `REG208` (accepted start seq preserved across stop acks), `REG209`, `REG210`, `IEEE50..56` commanded positions, `BIT0` (`CheckDone`).
    - Enforces `1 outstanding request` guard and safe boot/HMI reconnect synchronization without re-executing stale `start` requests.
- **9-Case SIL Qualification Runner (`run_smc600_bench_sil_qualification`):**
  - Reads `docs/evidence/smc604-606-bench-status.json` strictly read-only to load all 9 authoritative bench cases (`F01`, `F02`, `F03`, `F04`, `F05`, `L01`, `L02`, `H01`, `C01`) and verifies the outer evidence file remains `NOT_RUN` / `hardware_connected: false`.
  - Executes deterministic loopback SIL verification across all 9 cases and emits `.bench_sil.json` & `.bench_sil.md` with honest status `SIL_SIMULATED_PASS` (`hardware_connected: false`, `allow_live_hardware: false`).

### M12.3 — FastAPI Endpoints & Studio 1-Click Export UX
- Extend `POST /api/machines/{machine_id}/cam/synthesize-endface` and add `POST /api/machines/{machine_id}/cam/export-smc600-package` (`403` when `allow_live_hardware=True`, `400` when certification `verdict != "PASS"`), caching `.bas`, `.hmi_recipe.json`, `.bench_sil.json`, and `.bench_sil.md` inside `CertificationArtifactCache` and serving them via `GET /api/machines/{machine_id}/cam/latest/{bas|hmi_recipe|bench_sil_json|bench_sil_md}` (and `/certification/latest/...`).
- Update `MetrologyPanel.tsx`, `GcodeDebuggerPanel.tsx`, and `App.tsx` (strictly when `machineCategory === "grinder"` and `verdict === "PASS"`): display badge `SMC600 BASIC (ReviewOnly=1) + 9/9 SIL Bench Cases` and 1-click download buttons for `.bas`, `.hmi_recipe.json`, `.bench_sil.md` (and `.bench_sil.json`), keeping `?embed=true` 100% unchanged.

### M12.4 — `verify_gate.ps1` (`M12`), Governance Docs & Clean Git Commit
- Extend `scripts/verify_gate.ps1` (strict Windows PowerShell 5.1 syntax — zero `&&`, `?:`, `??`, `-AsHashtable`) with `"M12"` in `[ValidateSet]` and `"All"`.
- Run `verify_gate.ps1 -Milestone All -CheckGitCleanOutsideStudio` (`0` failures, `2,483` outside-studio files intact, `v1.1.0-hardened` intact at `4534a66`).
- Update `docs/02-STATUS.md` (retaining `uv`, `Node.js`, `Git`, `2,483`) and `docs/01-ROADMAP-AND-MILESTONES.md`, then commit cleanly on `main` in `machine_sim_studio/.git`.

---

## 2. TDD Execution Checklist (`Red -> Green -> Refactor`)

- `[x]` **Cycle 1 (`M12.1`):** Write failing tests in `backend/tests/test_m12_smc600_basic_and_bench_sil.py` for `compile_smc600_basic_package` & `verify_smc600_basic_source` (`PASS`-only gate, `allow_live_hardware=False` lock, `ReviewOnly=1`, `1,014` PE SDK symbol check, BASIC block balance, forbidden API rejection, relative displacements, `IN20+DSTP` single-shot probe, and existing `examples/smc600/*.bas` audit) -> verify `RED` -> implement `smc600_basic_post.py` -> verify `GREEN`.
- `[x]` **Cycle 2 (`M12.2`):** Add failing tests for `HMI <-> SMC600` Protocol v1 loopback state machine (`REG0/REG1`, removed Command `4`, `IEEE20..36`, `REG200->REG201`, `REG202 0..5`, `REG203 0/1001..1006`, `REG204=1`, `REG208`, `IEEE50..56`, `BIT0`, `1 outstanding request`, reconnect no-replay) and `run_smc600_bench_sil_qualification` (`F01..F05, L01..L02, H01, C01` -> `9/9 SIL_SIMULATED_PASS`, `hardware_connected=False`, outer `smc604-606-bench-status.json` untouched) -> verify `RED` -> implement `smc600_bench_sil.py` -> verify `GREEN`.
- `[x]` **Cycle 3 (`M12.3`):** Add failing FastAPI tests (`synthesize-endface` + `export-smc600-package` + `403` guard + `.bas`/`.hmi_recipe.json`/`.bench_sil.json`/`.bench_sil.md` downloads) and Frontend helper/DTO tests (`frontend/tests/m12Smc600ExportUx.test.ts`) -> verify `RED` -> implement `app.py` + `types/sim.ts` + `certificationHelpers.ts` + `MetrologyPanel.tsx` + `GcodeDebuggerPanel.tsx` + `App.tsx` -> verify `GREEN`.
- `[x]` **Cycle 4 (`M12.4`):** Extend `scripts/verify_gate.ps1` (`M12` + `All`), pass `verify_gate.ps1 -Milestone All -CheckGitCleanOutsideStudio`, update `02-STATUS.md` & `01-ROADMAP-AND-MILESTONES.md`, mark plan `COMPLETED_AND_VERIFIED_GREEN`, and commit cleanly on `main`.
