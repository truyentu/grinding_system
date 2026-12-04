# Kinematics and Coordinate Frames (`v1.1.0-frozen`)

---

## 1. Units & Right-Handed Frame Invariant

- **Coordinate System:** Strictly Right-Handed Cartesian (`det(R) = +1`).
- **Units:** Length in **`mm`**, joint angle in **`deg`** (converted to `rad` only inside internal trig functions), time in **`s` / `ms`**.
- **Euler Convention (`origin_rpy`):** Fixed-axis roll-pitch-yaw `[roll, pitch, yaw]` in `deg`:
  `R_origin = Rz(yaw) @ Ry(pitch) @ Rx(roll)`.

---

## 2. `world_up` (`+Z` vs `+Y`)

Every `machine.json` v1.1 declares `"world_up": "+Z" | "+Y"` (default `"+Z"` for v1.0 compatibility).

| Machine Family | `world_up` | World Frame Definition |
| :--- | :---: | :--- |
| **Grinders (`MR-AE20`, `5-Axis XYZBC`), Laser Tube, 3P2R Robots** | `"+Z"` | Right-Handed `+Z` up (`camera.up = [0, 0, 1]`, floor plane `Z = floor`, grid rotated `[+pi/2, 0, 0]`). |
| **7-Axis Electric Servo Pressbrake (`DualScrewY1Y2`)** | `"+Y"` | Right-Handed `+Y` up (`camera.up = [0, 1, 0]`, floor plane `Y_floor ≈ -940 mm`):<br>• `Origin O(0, 0, 0)`: Left Bed End (`Z=0`), V-Die Centerline (`X=0`), Die Shoulder Top (`Y=0`).<br>• `World X`: `<0` Front (operator), `0` Bend Plane, `>0` Rear (`+CNC X`).<br>• `World Y`: `>0` UP (`+CNC R`, `Y1/Y2` opening).<br>• `World Z`: `0` Left Bed End, `1250` Mid, `2500` Right Bed End (`+CNC Z1, Z2`). |

**Rule:** `KinematicTreeSolver` executes natively in the manifest's `world_up` frame without silent axis permutation. Any external mesh/URDF conversion across frames MUST apply a proper right-handed `Rx(±90°)` rotation (`det = +1`).

---

## 3. Standard Rigid Joint Kinematics (`fixed`, `prismatic`, `revolute`)

For every rigid joint `k` in topological order from root (`base` / `WORLD_ROOT`):

$$^{\text{World}}\mathbf{T}_{k}(\mathbf{q}) = \,^{\text{World}}\mathbf{T}_{\text{parent}(k)}(\mathbf{q}) \cdot \mathbf{T}_{\text{origin},k} \cdot \mathbf{T}_{\text{motion},k}(q_k \cdot \text{sign}_k)$$

Relative Workpiece-to-Tool transform (used by `GrindingSubtractivePlugin` in Workpiece Local Frame):

$$^{\text{Work}}\mathbf{T}_{\text{Tool}}(\mathbf{q}) = \left(^{\text{World}}\mathbf{T}_{\text{Work}}(\mathbf{q})\right)^{-1} \,^{\text{World}}\mathbf{T}_{\text{Tool}}(\mathbf{q})$$

For `MR-AE20` dual-branch topology (`q = (X, Y, Z, C)`):
- `^M T_T = T_workhead(X, Y) · T_C_mount · R_about_tool_axis(C) · T_tool_mount`
- `^M T_W = T_Z_head(Z) · T_spindle_mount · T_wheel_mount`
- `^M T_P = T_Z_head(Z) · T_setter_mount` (tool setter rides on `Z` head; never assumed fixed on bed).

---

## 4. `dual_gantry_coupled` (`Y1` / `Y2` Ram Coupling)

Used by `GRP_03_MOVING_RAM` (`E09`) driven jointly by `Y1` (at `Z = 175 mm`) and `Y2` (at `Z = 2325 mm`, `span_mm = D_screws = 2150.0 mm`, `pivot_offset_xyz = [0, 0, 1250.0]`):

1. **Ram Center & Tilt Angle:**
   $$Y_{\text{center}} = \frac{Y_1 + Y_2}{2}, \qquad \theta_{\text{tilt}} = \arctan\!\left(\frac{Y_2 - Y_1}{D_{\text{screws}}}\right)$$
2. **Right-Hand Rule Tilt Sign (`tilt_sign = -1`):**
   - Around `+World X`, $R_x(+\phi)$ maps $(0, 0, +\Delta z)$ to $(0, -\Delta z \sin\phi, \Delta z \cos\phi)$.
   - Therefore, when $Y_2 > Y_1$ (right side higher than left side), the rotation around `World X` at `pivot_offset_xyz` MUST be **$R_x(-\theta_{\text{tilt}})$** (`tilt_sign = -1`).
3. **Configurable Datum:** `reference_mm` (`350.0`) and `pinch_y_mm` remain configurable per tooling stack (`PunchDto` + `DieDto`) rather than hardcoded.
4. **Skew Limits:**
   - `|Y1 - Y2| > skew_warning_mm` (`0.30 mm`) -> `ADVISORY` warning highlight.
   - `|Y1 - Y2| > skew_trip_mm` (`1.00 mm`) -> `CRITICAL` fault (`SMC606_Y1_Y2_SKEW_FAULT`).
   - Hard differential limit `max_tilt_mm`: `1.50 mm`.

---

## 5. `drivetrain_ratio` (Pulley, Timing Belt, Gearbox & Ballscrew)

For any rotary visual link (`E07_L/R`, `E08_L/R`, motor rotors) coupled to linear displacement $\Delta Y_k$ (`mm`, from `master_axis`, `k in {Y1, Y2, X, R, Z1, Z2, CROWN}`):

- Let $p_{\text{screw}}$ = `screw_lead_mm`, $i_{\text{belt}} = \text{pulley\_teeth\_screw} / \text{pulley\_teeth\_motor}$, $i_{\text{gear}} = \text{gearbox\_num} / \text{gearbox\_denom}$:
  1. `stage = "screw"` (Ballscrew + Driven Pulley): $\theta_{\text{screw}} = 2\pi \cdot \frac{\Delta Y_k}{p_{\text{screw}}}$ (`rad`)
  2. `stage = "driver_pulley"` (Driver Pulley + Gearbox Out): $\theta_{\text{driver\_pulley}} = \theta_{\text{screw}} \cdot i_{\text{belt}}$ (`rad`)
  3. `stage = "motor_rotor"` (AC Servo Rotor): $\theta_{\text{motor}} = \theta_{\text{driver\_pulley}} \cdot i_{\text{gear}}$ (`rad`)
  4. `stage = "belt_uv"` (Timing Belt Linear Travel): $s_{\text{belt}} = \theta_{\text{screw}} \cdot R_{\text{pulley\_screw}}$ (`mm`)
- Multiply output sign by `-1` if `invert_dir == true`. Convert `rad -> deg` at manifest/wire boundaries (`axes` / `q`).

---

## 6. `linear_stretch` (Non-Rigid Post-FK Axial Scaling)

Used by `E10` Accordion Bellows spanning between `anchor_parent_link` (`E03` fixed bridge) and `anchor_target_link` (`E09` tilting moving ram):

1. Compute world anchor positions $\mathbf{p}_A$ and $\mathbf{p}_B$ **after** primary rigid FK completes.
2. Measure instantaneous vector $\mathbf{v} = \mathbf{p}_B - \mathbf{p}_A$ and axial distance $L_{\text{curr}} = |\mathbf{v} \cdot \hat{u}_{\text{stretch}}|$ (clamped to `[min_length_mm, max_length_mm]`).
3. Compute stretch scale $s = L_{\text{curr}} / \text{rest\_length\_mm}$ along `stretch_axis`.
4. Emit `link_scales[link_id] = [sx, sy, sz]` in `SimStateFrame` alongside rigid `link_matrices`. Links driven by `linear_stretch` MUST NOT be passed to rigid `invert_rigid_transform` or treated as rigid collision solids.
