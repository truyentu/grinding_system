# Collision Matrix, Virtual Sensors & Safety (`v1.1.0-frozen`)

---

## 1. Canonical 4-Tier Collision Severity (`CollisionLevel`)

| Level | Semantics | Runtime / UI Behavior |
| :--- | :--- | :--- |
| **`CRITICAL`** | Hard geometric interference or fatal kinematic/skew limit violation | `TrajectoryPlayer` stops (`has_fatal_crash = true`), highlights colliding faces red; `HeadlessBatchRunner` logs full violation list. |
| **`ADVISORY`** | Proximity watchlist breach (`distance < advisory_threshold_mm`), wing-to-backgauge retract alert, or `\|Y1-Y2\| > 0.30 mm` skew warning | Non-blocking amber/yellow warning marker + advisory message; simulation continues. |
| **`PROCESS`** | Valid controlled material interaction (grinding wheel cutting `WORKPIECE_STOCK` with `spindle_on && !is_rapid`, punch tip touching sheet `±0.05 mm`, laser/weld/spray active) | Logged as active process contact; drives `IProcessPlugin`, never triggers crash stop. |
| **`GUARD_TRIP`** | Safety device / probe boundary event (`LTC0_TOOL_SETTER` armed contact, `SETTER_OVERTRAVEL_BROKEN > 1.5 mm`, `AOPD` laser curtain obstruction before Mute, `E-Stop` / `EL+` / `EL-` / `|Y1-Y2| > 1.00 mm`) | Triggers `Input-Stop` / `SafetyStoLatched` / `FaultStopped` as defined by sensor/machine state machine. |

### Backward Compatibility (`v1.0 -> v1.1`)
- `"FATAL_CRASH"` -> `CRITICAL`
- `"PROCESS_CONTACT_WHEN_SPINDLE_ON"` -> `PROCESS` (when `spindle_on && !is_rapid`), else `CRITICAL`
- `"PROBE_CONTACT_WHEN_ARMED"` -> `GUARD_TRIP` (when probe armed; latches `q(t*)`), else `CRITICAL`

---

## 2. Shell Visibility Modes (`ShellVisibilityMode`) & Safety Invariant

- Allowed link/group display modes: **`SOLID`**, **`XRAY_GHOST`** (default **`alpha = 0.18`**, e.g. `E24` Top Hood), **`HIDDEN`**.
- **Safety Invariant (Non-Negotiable):** Visibility toggles (`frameDisplayMode`, `SOLID`/`XRAY_GHOST`/`HIDDEN`, `showAopdLaserVolume`) affect **rendering only**. `CollisionEngine` **MUST NEVER** skip collision checks on hidden or X-rayed links (`E01`, `E02`, `E24`, dust covers, guards).
- Feature-flagged hardware links (`E05`/`E11` linear scales when `WithoutLinearScaleServoOaOb`, `E12` AOPD when `aopdLaserGuardInstalled == false`) are excluded geometrically only when the corresponding hardware option is disabled in machine configuration.

---

## 3. Grinding Collision & Virtual Probe Bisection Contract

- **Broadphase + Exact Check:** AABB broadphase followed by `manifold3d` intersection volume (`> 1e-6 mm^3`) and `scipy.spatial.cKDTree` minimum clearance (`< 2 ms/frame`).
- **Virtual Probe Bisection (`VirtualSensorEngine`):**
  - On transition `d(t_{k-1}) > 0` to `d(t_k) <= 0` while armed: perform **`>= 12` binary sub-step bisection iterations** (`<= 1/4096` step fraction, achieving **`< 0.1 um`** precision) to latch **`q(t*)`**.
  - **Hardware-Faithful `Input-Stop`:** Immediately after latch, remaining frames of the current probe motion segment are frozen at the latched stop pose and the probe is disarmed; downstream datum calculation MUST use latched `q(t*)` and NEVER post-stop overshoot pose.
  - **Overtravel Check:** If stop deceleration overshoot exceeds `overtravel_limit_mm` (`1.5 mm`), emit `GUARD_TRIP` fault **`SETTER_OVERTRAVEL_BROKEN`**.

---

## 4. Mandatory Pressbrake 3D Collision & Guard Matrix (`E01..E26`)

| Pair | Level | Condition / Exception |
| :--- | :--- | :--- |
| `E22 (Sheet)` <-> `E13 (Clamps)` / `E09 (Ram)` | `CRITICAL` | Upward bent flange hits punch clamp or upper beam |
| `E22 (Sheet)` <-> `E14 (Punch Body/Horns)` | `CRITICAL` | Box/U-channel interference; **exempts valid punch-tip contact `±0.05 mm` during Bending** (`PROCESS`) |
| `E22 (Sheet)` <-> `E01 (C-Frame Throat)` | `CRITICAL` | Long sheet or deep flange hits `350 mm` C-throat |
| `E22 (Sheet)` <-> `E15 (Crowning)` / `E02 (Bed)` | `CRITICAL` | Downward flange hits front of bed/crowning table |
| `E14 (Punch)` <-> `E20, E21 (Backgauge Fingers)` | `CRITICAL` | Backgauge `X` inside V-die zone struck by descending punch |
| `E18..E21 (Backgauge)` <-> `E16 (Die)` / `E15 (Table)` | `CRITICAL` | Low `R` + close `X` crashes backgauge into rear of die |
| `E20 (Z1)` <-> `E21 (Z2)` | `CRITICAL` | `Z2 - Z1 < MinFingerCenterDistMm` (`~85 mm`) |
| `E22 (Sheet)` <-> `E22 (Self)` | `CRITICAL` | Closed-profile sheet self-intersection |
| `E22 (Upward Wing)` <-> `E20, E21 (Fingers)` | `ADVISORY` | Advises enabling *Backgauge Retract at Pinch Point* |
| `E23 (Front Support)` <-> `E22` / Operator Zone | `ADVISORY` | Front sheet support clearance advisory |
| `E12 (AOPD Laser Volume)` <-> Obstruction | `GUARD_TRIP` | Beam blocked prior to `Mute Point` (`DefaultMuteOffsetMm = 4.0 mm`) |
| `Y1, Y2` Skew (`\|Y1 - Y2\| > 0.30 mm` / `> 1.00 mm`) | `ADVISORY` / `CRITICAL` | `> 0.30 mm` warning; `> 1.00 mm` trips `SMC606_Y1_Y2_SKEW_FAULT` |
