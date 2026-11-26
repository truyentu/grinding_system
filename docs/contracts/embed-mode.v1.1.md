# Embedded Viewport Mode (`?embed=true`, `v1.1.0-frozen`)

---

## 1. Purpose

Allows the `React + Three.js` 3D viewport to be embedded cleanly inside external industrial HMIs — specifically **`Pressbrake.Hmi.Avalonia` (`1280x800` touch screen)** — via WebView2/CEF without rendering standalone studio sidebars, file menus, or jog sliders.

---

## 2. URL Query Parameters Contract

| Parameter | Values | Default | Behavior |
| :--- | :--- | :--- | :--- |
| `embed` | `true` \| `false` | `false` | When `embed=true`, hides all studio sidebars, top bar, machine builder chrome, and jog drawers; viewport fills `100vw x 100vh` with minimal floating camera/visibility HUD or fully external control. |
| `machine` | `<machine_id>` | *(server default)* | Automatically selects and loads the specified machine package on startup. |
| `camera` | `CameraPreset` | `ISO_FRONT_RIGHT` | Initial camera preset (`ISO_FRONT_RIGHT`, `FRONT_OPERATOR`, `SIDE_THROAT_CUTAWAY`, `REAR_BACKGAUGE`, `TOP_DRIVETRAIN`). |
| `frameMode` | `SOLID` \| `XRAY_GHOST` \| `HIDDEN` | `XRAY_GHOST` (Pressbrake) / `SOLID` (Grinder) | Initial shell/hood visibility mode (`XRAY_GHOST` uses `alpha = 0.18`). |
| `hud` | `minimal` \| `none` | `minimal` | `none` suppresses even floating camera/visibility buttons so the host HMI owns 100% of chrome. |

---

## 3. 5 Standardized `CameraPreset` Views

1. **`ISO_FRONT_RIGHT`** *(Default)*: 3/4 front-right overview showing full frame, top drivetrain, and workzone.
2. **`FRONT_OPERATOR`**: Straight-on operator view along `World -X -> +X` (verifying `Z1, Z2` finger spacing and sheet alignment).
3. **`SIDE_THROAT_CUTAWAY`**: Orthographic/narrow-FOV side profile perpendicular to `World Z` looking across the `350 mm` C-throat and punch-sheet-die gap.
4. **`REAR_BACKGAUGE`**: Rear 3/4 view inspecting `X, R, Z1, Z2` finger stops against sheet edges.
5. **`TOP_DRIVETRAIN`**: Overhead close-up of `Y1, Y2` servos, gearboxes, `24T/48T` pulleys, belts, ball screws, and linear scales.

---

## 4. `window.postMessage` Host-Embed Bridge (`channel: "machine_sim_studio"`)

All messages conform to `EmbedPostMessage` in `wire-protocol.v1.1.schema.json`:

| Direction | `type` | `payload` |
| :--- | :--- | :--- |
| Host -> Embed | `sim:set_camera` | `{ "preset": "SIDE_THROAT_CUTAWAY" }` |
| Host -> Embed | `sim:set_visibility` | `{ "frameDisplayMode": "SOLID" \| "XRAY_GHOST" \| "HIDDEN", "showAopdLaserVolume": boolean, "showCollisionHighlights": boolean }` |
| Host -> Embed | `sim:select_machine` | `{ "machine_id": string }` |
| Host -> Embed | `sim:push_telemetry` | `TelemetryFrame` (forwarded to `/ws/sim` or applied locally for zero-hop preview) |
| Embed -> Host | `sim:ready` | `{ "machine_id": string, "world_up": "+Z" \| "+Y" }` |
| Embed -> Host | `sim:collision_alert` | `{ "has_fatal_crash": boolean, "events": CollisionEventDto[] }` |
| Embed -> Host | `sim:error` | `{ "code": string, "message": string }` |

**Invariant:** Switching `frameDisplayMode` to `XRAY_GHOST` or `HIDDEN` via URL or `postMessage` MUST NEVER suppress collision detection or `sim:collision_alert` reporting.
