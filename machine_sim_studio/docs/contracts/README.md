# Interface Contracts — `v1.1.0-frozen`

- **Status:** `FROZEN` (`v1.1.0-frozen`)
- **Effective From:** Milestone `M0`
- **Scope:** Canonical interface contracts for `machine_sim_studio/` spanning Grinding (`MR-AE20`, `5-Axis XYZBC`), Electric Servo Pressbrake (`6+1` axis `E01..E26`), Fiber Laser Tube, and 5-DOF 3P2R Robots.

---

## Contract Index

| # | File | Format | Purpose |
| :--- | :--- | :--- | :--- |
| 1 | `README.md` | Markdown | Contract index, `v1.1.0-frozen` governance, v1.0 compatibility rules |
| 2 | `machine-manifest.v1.1.schema.json` | JSON Schema (Draft 2020-12) | Machine package manifest (`world_up`, `dual_gantry_coupled`, `drivetrain_ratio`, `linear_stretch`, `ShellVisibilityMode`, `CollisionLevel`) |
| 3 | `kinematics-and-frames.v1.1.md` | Normative Spec | `+Z`/`+Y` right-handed frames, `Rx(-theta_tilt)` dual gantry math, drivetrain & `linear_stretch` equations, `^Work T_Tool` |
| 4 | `collision-and-safety.v1.1.md` | Normative Spec | 4 collision tiers (`CRITICAL`, `ADVISORY`, `PROCESS`, `GUARD_TRIP`), Pressbrake `E01..E26` matrix, virtual probe bisection (`< 0.1 um`), shell visibility invariant |
| 5 | `wire-protocol.v1.1.schema.json` | JSON Schema (Draft 2020-12) | REST/WS DTOs (`SimStateFrame`, `TelemetryFrame` `Pressbrake.Contracts v1.2.0`, `MachineDriveConfigDto`, `MachineCalibrationLimitsDto`, `PartProgramDto`, `PunchDto`, `DieDto`, `CyclePhase`, `PedalState`, `EmbedPostMessage`) |
| 6 | `wire-protocol.v1.1.md` | Normative Spec | REST endpoints, `60 Hz` `/ws/sim` & `/ws/telemetry`, `10-20 Hz` workpiece mesh delta stream, `E22` sheet folding equations |
| 7 | `embed-mode.v1.1.md` | Normative Spec | `?embed=true` URL contract, `1280x800` `Pressbrake.Hmi.Avalonia` hosting, 5 camera presets, `SOLID/XRAY_GHOST/HIDDEN` flags, `window.postMessage` bridge |

---

## Backward Compatibility (`v1.0 -> v1.1`)

- Manifests declaring `"schema_version": "1.0"` remain valid under `v1.1` loaders via deterministic defaults:
  - Missing `world_up` defaults to `"+Z"`.
  - Missing `default_visibility` defaults to `"SOLID"`; `xray_alpha` defaults to `0.18`.
  - Missing `drivetrain_ratio` defaults to `null` (1:1 unused); joint `sign` defaults to `1`.
  - Legacy collision policies map cleanly: `"FATAL_CRASH" -> "CRITICAL"`, `"PROCESS_CONTACT_WHEN_SPINDLE_ON" -> "PROCESS"`, `"PROBE_CONTACT_WHEN_ARMED" -> "GUARD_TRIP"` / `"PROCESS"` per `collision-and-safety.v1.1.md`.
- `CyclePhase` supports both the 9-value `Smc606FakeTransport` baseline (`Idle`, `Preparing`, `Positioning`, `Bending`, `Returning`, `Completed`, `StopRequested`, `Stopped`, `FaultStopped`) and the extended 8-phase labels (`FastApproach`, `MuteTransition`, `Dwell`, `Decompression`, `Homing`).

## Change Control

These files are **FROZEN** at `M0` exit. No Implementer Worker (`M1`–`M6`) may alter field names, enum values, coordinate sign conventions, or wire contracts without a formal ADR in `docs/03-DECISIONS.md` and a versioned contract bump approved by the Coordinator and User.
