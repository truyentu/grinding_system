# Wire Protocol Specification (`v1.1.0-frozen`)

---

## 1. REST API Endpoints

- `GET /api/machines` — List available machine packages (`machine_id`, `display_name`, `world_up`, `machine_category`).
- `GET /api/machines/{machine_id}` — Return validated `machine.json` manifest v1.1 + default cycle summary.
- `GET /api/machines/{machine_id}/meshes/{body_id}.glb` — Stream static binary glTF (`.glb`) for a link or `WORKPIECE_STOCK` once at machine load (cached on GPU).
- `POST /api/machines/{machine_id}/program` — Submit Pressbrake `PartProgramDto` + `PunchDto` + `DieDto` (+ optional `MachineDriveConfigDto`, `MachineCalibrationLimitsDto`) or Grinder trajectory cycle.
- `POST /api/machines/{machine_id}/telemetry` — HTTP fallback endpoint accepting a `TelemetryFrame` (`Pressbrake.Contracts v1.2.0` camelCase).

---

## 2. WebSocket Streams (`60 Hz`)

### `/ws/sim` (Client <-> Studio Backend)
- **Client Commands:** `select_machine`, `jog`, `step_frame`, `home`, `play`, `pause`, `set_visibility_state`.
- **Server Frames (`SimStateFrame` v1.1, `< 512 B` nominal):**
  - Never re-sends static machine `.glb` meshes.
  - Streams `link_matrices` as **column-major 16-float arrays** (`mat.T.reshape(-1)`) compatible directly with `THREE.Matrix4.fromArray(...)`.
  - Streams 4-tier `events[]` (`CRITICAL | ADVISORY | PROCESS | GUARD_TRIP`), `clearances[]`, `probe_latch`, optional `link_scales` (`linear_stretch`), `cycle_phase`, `pressbrake_state`, and `workpiece_deform`.

### `/ws/telemetry` (`.NET Pressbrake.Core` / `SMC606-IEC` -> Backend)
- Ingests `TelemetryFrame` at `25-60 Hz` (`bootCounter`, `sequence`, `sourceMonoMs`, `clockQuality`, `cyclePhase`, `stoppedEvidence`, `pedal`, `safetyStoLatched`, `y1Y2SkewMm`, `activeFaultCodes`, `axes[]`), drives FK + collision checks, and broadcasts updated `SimStateFrame` on `/ws/sim`.

---

## 3. Incremental Binary Workpiece Mesh Stream (`10-20 Hz`, M3)

When `GrindingSubtractivePlugin` modifies `WORKPIECE_STOCK`, Backend streams a compact binary frame (`0x01` header + `uint32 vertexCount`, `uint32 indexCount`) containing `Float32Array` interleaved `[px, py, pz, nx, ny, nz]` + `Uint32Array` triangle indices at `10-20 Hz` without stalling the `60 Hz` pose stream.

---

## 4. Articulated Sheet-Metal Folding Equations (`E22`, M5)

For sheet thickness $t$, V-die opening $V$, instantaneous penetration $d = \text{CurrentPenetrationMm} \ge 0$, and inside bend angle $\alpha(t) \in (0^\circ, 180^\circ]$:
- Wing bend angle: $\theta_{\text{wing}}(t) = \frac{180^\circ - \alpha(t)}{2}$
- Open (no contact): $Y_{\text{punch\_tip}} = t + \text{OpeningMm}$
- Pinch Point ($d = 0$): $Y_{\text{punch\_tip}} = +t$
- Active Bending ($d > 0$):
  $$Y_{\text{sheet\_outer\_apex}} = -d, \qquad Y_{\text{punch\_tip}} = -d + \frac{t}{\max(0.15,\, \cos\theta_{\text{wing}})}$$
- Air-bending inner hinge radius: $R_i \approx 0.16 \cdot V$.
