# Báo cáo Kiểm định Độc lập Toàn diện & Đối kháng (`M0 → M9`) — `MachineSim Studio v1.1`

- **Ngày kiểm định:** `2026-11-25`
- **Phạm vi kiểm định:** Toàn bộ `Grinding_control/machine_sim_studio/` (từ Milestone `M0` đến `M9`), đối chiếu nghiêm ngặt với:
  1. **(A) Quản trị, Hợp đồng đóng băng `v1.1.0-frozen` & Đặc tả nghiệp vụ gốc:**
     - Quản trị & Hợp đồng: `docs/01-ROADMAP-AND-MILESTONES.md`, `docs/02-STATUS.md`, `docs/03-DECISIONS.md`, `docs/contracts/*.v1.1.*` (`7` files), `docs/specs/*`, `docs/plans/M1..M9*.md`.
     - Đặc tả miền máy gốc: `docs/spec-universal-machine-simulation-platform-architecture-2026-11-24.md`, `docs/spec-meiri-mr-ae20.md`, `docs/workflow-custom-grinder-smc604-606-2026-11-08.md`, `simulation-handoff/01-CONTROL-ARCHITECTURE-FOR-SIMULATION.md`, `simulation-handoff/02-ELECTRIC-SERVO-PRESSBRAKE-MECHANICAL-3D-SPEC.md`, `docs/spec-smc606-iec-fiber-laser-tube-controller-2026-11-23.md`, `docs/spec-smc606-iec-5dof-3p2r-welding-robot-controller-2026-11-24.md`, `docs/spec-smc606-iec-5dof-3p2r-spray-painting-sensorless-teaching-controller-2026-11-24.md`.
     - Chương trình G-code thực tế (chỉ đọc): `output/endface_grinding_10mm_4flute.nc`, `output/planner_legacy_mode.nc`, `output/planner_research_mode.nc`.
  2. **(B) Hệ sinh thái mã nguồn mở C# tham chiếu trên GitHub của `federicocoppa75`:**
     - `federicocoppa75/MachineSimulation.DX` (`419` source files / `545` git tree nodes)
     - `federicocoppa75/MachineEditor` (`1,007` source files / `1,207` git tree nodes, kèm cấu trúc gói mẫu `Examples/Simple3AxesCnc.jenv`)
     - `federicocoppa75/MachineSimulation.NET` (`794` source files / `944` git tree nodes)

> [!IMPORTANT]
> **Xác nhận tuân thủ bất biến an toàn (Safety & Boundary Invariants):**
> - Ngoài `machine_sim_studio/`: **`2,483 / 2,483` files nguyên vẹn `100%`** (`0` tạo mới, `0` chỉnh sửa, `0` xóa).
> - Hợp đồng `machine_sim_studio/docs/contracts/*.v1.1.*`, nhân `backend/src/machine_sim/core/*.py` và 6 thư mục `machines/*`: **nguyên vẹn `100%`** (chưa chạm vào bất kỳ dòng code ứng dụng nào).
> - Ràng buộc phần cứng thật: toàn bộ kiểm thử Modbus TCP / Raw TCP thực thi nội bộ trên loopback `127.0.0.1` với `allow_live_hardware=False`; đã kiểm chứng thực nghiệm gọi IP ngoài loopback trả về `HTTP 403 Forbidden`.
> - Trạng thái cổng mạng sau kiểm định: `Port 8000 listeners remaining = 0`.

---

## 1. Tổng quan Kết quả Kiểm định

- **Baseline bộ kiểm thử sẵn có:**
  - `scripts/verify_gate.ps1 -Milestone All -CheckGitCleanOutsideStudio`: **`331 Passed / 0 Failed`** (`128/128` backend `pytest` trong `43.80s`, `npm run build` `0` lỗi).
  - `npm test` (Frontend unit tests chạy độc lập): **`53 / 53 Passed`**.
- **Kết quả Kiểm định Đối kháng Thực nghiệm (Adversarial QA):**
  Bộ kiểm thử sẵn có bao phủ tốt các luồng chuẩn (happy-path), nhưng các phép thử đối kháng chuyên sâu trên toán học động học, Boolean CSG 3D, ca biên G-code, đa luồng PLC/WebSocket và trình duyệt Chrome thật đã phát hiện:
  - **`4` `CRITICAL BUG` (`CRIT-01 .. CRIT-04`):** Gây sập kết nối `/ws/sim` (`WebSocket 1006`), làm hỏng bất biến thể tích phôi khi tua ngược/nhảy frame, làm lệch/đâm xuyên ruột gà `E10` `133.50 mm`, và làm nhảy khâu tham số `80.156 mm` khi dùng `Pivot-Only`.
  - **`16` `HIGH / MEDIUM DEFECT` (`DEF-01 .. DEF-16`):** Gồm **`9` `HIGH`** và **`7` `MEDIUM`** trên đường ống đẩy mesh nhị phân `0x01`, điều tiết băng thông PLC, import URDF/CAD hở mặt, hiệu năng Boolean đá mài, va chạm bước nhảy lớn, dò độ cao `ENC5` qua lỗ thủng và ca biên cung tròn `G2/G3`.
  - **`4` `UX POLISH` (`UX-01 .. UX-04`):** Căn chuẩn mũi dao–phôi `Touch-Off G54`, chu trình mẫu máy 5 trục, đồng bộ mặc định `Persist to Disk`, và lọc log đóng socket Windows.
  - **`5` `GAP vs MachineSimulation.DX` (`GAP-01 .. GAP-05`):** Các khoảng trống kiến trúc dài hạn so với hệ sinh thái C# của `federicocoppa75`.

---

## 2. Ma trận Đối chiếu Kiến trúc với Hệ sinh thái `federicocoppa75` (Hạng mục 1)

| Trụ cột | Tham chiếu C# (`MachineSimulation.DX` / `MachineEditor` / `MachineSimulation.NET`) | Hiện trạng `MachineSim Studio v1.1` | Đánh giá | Bằng chứng & Phân tích Đối kháng |
| :--- | :--- | :--- | :---: | :--- |
| **(a) CAD Machine Builder `.stl/.step` & Semantic Nodes** | `MachineElement.cs`, `LinkType.cs` (`Static`, `LinearPosition`, `LinearPneumatic`, `RotaryPosition`, `RotaryPneumatic`), `ToolHolderType` (`Static`, `AutoSource` hốc đài dao, `AutoSink` trục chính ATC), `PanelHolder`, `ColliderGeometry` (`Point..EightPoints`), `ColliderType` (`Detect`, `Presser`, `Gripper`), `Inserter`/`Injector`. | Hỗ trợ import `.stl/.step/.stp/.glb/.obj/.ply` (`cad_importer.py`), tự nhận diện đơn vị Inch/`mm`, `Pivot-Only`, `Snap`, `Measure 3D` 2 điểm, `mounts` (`tool`/`active_tool`, `workpiece`), `pneumatic_2pos`, `virtual_sensors`, URDF import/export (`urdf_io.py`). **Tuy nhiên:** dính lỗi `Pivot-Only` trên khâu tham số (`CRIT-04`), biến mesh `!is_watertight` thành `convex_hull` (`DEF-03`), rơi `<visual><origin>` & sai `scale` âm trong URDF (`DEF-02`); thiếu `RotaryPneumatic`, `AutoSource/AutoSink` ATC vật lý, `Multi-Point Presser/Gripper` và `Inserter`. | **`PARTIAL / BUG`** | Mesh `.step/.stl` đa cấp đạt Hausdorff `<= 15.1 nm`, nhưng khâu tham số nhảy `80.156 mm`, URDF chuẩn ROS lệch `250.0 mm` và vỏ hở mặt báo va chạm giả `765.4 mm³`. |
| **(b) Gói di động `.msim` vs `.mcfgx` / `.jenv`** | `ZipArchiveHelper.cs`: `.mcfgx` = `machine.xml` + `.stl`; `.env`/`.jenv` (`Simple3AxesCnc.jenv`) đóng gói trọn bộ môi trường làm việc: `machine.json` + `.stl` + `toos.jTools` (`ToolSet`) + `tooling.jTooling` (`Tooling`). | `package_archive.py` xuất `.msim` gồm `machine.json` + `meshes/*` + `sample_cycle.json` + `plc_mapping.json` + `msim_package.json` kèm kiểm tra toàn vẹn **SHA-256**, chống Zip-Slip và giới hạn giải nén **`200 MB`**. Vượt `.mcfgx` về bảo mật & PLC mapping, nhưng **chưa bằng `.jenv`** vì chưa đóng gói `MachineToolingConfig` (`T1..Tn`), custom `ToolDefinition` (`ToolSet`) và `.msteps` đang nạp; rò rỉ `%TEMP%\msim_*` khi `persist=False` (`DEF-15`). | **`PARTIAL`** | Mang gói `.msim` sang máy trạm khác sẽ mất bảng gán hốc dao `T1..Tn` và các mẫu đá mài tùy chỉnh người dùng vừa tạo. |
| **(c) Tách rời `ToolSet` & `Tooling` + Hot-Swap** | `ToolSet` (`.tsetx`/`.jTools`) tách khỏi `Tooling` (`.toffx`/`.jTooling`), hỗ trợ `SimpleTool`, `PointedTool`, `DiskTool`, `CountersinkTool`, bầu kẹp `.stl` (`ConeModelFile`), đầu truyền động góc đa trục (`AngularTransmission` / `BodyModelFile`), hoạt ảnh `LoadToolAction`/`UnloadToolAction`. | `tool_library.py` & `MachineToolingManager` tách rõ `ToolLibraryStore` (`8` mẫu dao/đá) và `MachineToolingConfig` (`pockets`), hỗ trợ hot-swap qua `PUT /api/machines/{id}/tooling` và đổi dao `T<n> M6`. **Tuy nhiên:** `T<n> M6` đầu chương trình khi `prev.toolId === null` không tải lại `.glb` (`DEF-10`), sửa trực tiếp `bundle` dùng chung toàn server; thiếu `ConeModelFile`, `AngularTransmission` và hoạt ảnh rút/cắm từ đài dao. | **`PARTIAL / BUG`** | Hot-swap REST cập nhật ngay `grinding_wheel.glb?rev=3` (`HTTP 200`), nhưng `T<n> M6` ở đầu chương trình và môi trường nhiều tab trình duyệt bị rò rỉ trạng thái. |
| **(d) Đường ống `ISO/G-code -> MachineSteps (.msteps)` đa hệ** | `MachineSteps.Plugins.IsoParser` + `IsoInterpreter`: biến nội suy `VL`/`SetVariable`, macro tham số `EDK`/`ETK`, đồng bộ đa kênh `ChannelWaiterAction`, `GantryOn/Off`, `AddPanel`/`RemovePanel` -> danh sách `MachineStep` trung lập phần cứng. | `iso_compiler.py` & `machine_steps.py` hỗ trợ 3 dialect (`grinder_4axis`, `iso_standard`, `smc606_iec`), decode CP1252 `0xb0`, `G0..G4`, `G17..G21`, `G53..G59`, `G90/G91`, `G93..G95`, `G38.2`, `T<n> M6`, xuất/nạp `.msteps.json`. **Tuy nhiên:** chạy G-code vượt giới hạn chưa Auto-Fit làm nổ `JointLimitError` đứt `/ws/sim` (`CRIT-01`), recompile làm rơi gói mesh nhị phân `0x01` (`DEF-01`), dính 3 lỗi cung tròn `G2/G3` (`DEF-08`), và chưa có biến/macro/đa kênh. | **`PARTIAL / BUG`** | Biên dịch thành công cả 3 file `output/*.nc`, nhưng nhấn `Play` trực tiếp hoặc biên dịch lại lần 2 trên cùng phiên `/ws/sim` đều kích hoạt lỗi. |
| **(e) `PLC ConfigEditor` + `ConnectionTester` + `SoftPLC Sandbox`** | `CncViewer.ConfigEditor` & `CncViewer.Connection`: `ChannelType` (`Simulator`/`Network`), `LinearLink`, `RotaryLink`, `TwoPosLink`, `PulseTwoPos`, `WriteTwoPos`, `BitSetVariable`, `AxVariable`, `ConnectionTester`. | `plc_config_mapper.py` & `PlcConfigEditorPanel.tsx` hỗ trợ 7 kiểu dữ liệu Modbus/SMC606 (`COIL`, `INT16`, `UINT16`, `INT32_BE`, `FLOAT32_BE`, `FLOAT32_CDAB`, `BITMASK`), 4 chiều binding (`axis_position`, `two_pos_link`, `process_io`, `sim_feedback`), `SoftPLC Sandbox`, `ConnectionTester`, `Live Sync` hai chiều, Register Poker, khóa cứng `allow_live_hardware=False`. Dính lỗi ngược cờ `throttle_mesh` (`DEF-09`), `M4` bridge không phát `/ws/sim` (`DEF-14`), rò rỉ socket SoftPLC (`DEF-15`), thiếu `PulseTwoPos`/`WriteTwoPos`. | **`PARTIAL / PASS`** *(sau khi vá `DEF-09, 15`)* | Thiết kế `M9` an toàn phần cứng tuyệt đối và chịu tải tốt ở `60 Hz`, chỉ cần sửa cờ điều tiết mesh `10–20 Hz` và dọn danh sách socket đã đóng. |
| **(f) Hiệu năng cắt gọt vật liệu trên chương trình dài** | `IRemovalParameters.cs` (`SectionsX100mm`, `NumCells`, `CubeSize`, `FilterMargin`, `ParallelComputing`) + `LazyPanelSectionViewModel`: chia phôi thành lưới phân đoạn không gian cục bộ, chỉ tính Boolean trên ô bị dao quét. | `grinding_subtractive.py` trừ Boolean `manifold3d` trên **toàn bộ khối `self._stock` nguyên chiếc** ở mỗi bước; đá có lỗ gá trục/lòng chén khiến `_is_convex_wheel = False`, làm 1 bước cắt thẳng `8 mm` tốn **`3,890.71 ms`** và 1 bước xoắn `ΔC = 25°` tốn **`818.06 ms`** (`DEF-05`). | **`GAP / BUG`** | Thiếu phân vùng phôi cục bộ (`Spatial Sectioning`) như `MachineSimulation.NET` và chưa tách riêng dải hạt mài lồi (`abrasive_segments`). |

---

## 3. Phân loại Chi tiết Các Phát hiện Kiểm định

### 3.1. `CRITICAL BUG` (`4` lỗi nghiêm trọng)

#### `CRIT-01` — Unhandled `JointLimitError` trong `TrajectoryPlayer.evaluate_frame()` làm sập kết nối `/ws/sim` (`WebSocket 1006`) khi chạy G-code chưa `Auto-Fit G54`
- **Vị trí mã nguồn:**
  - `backend/src/machine_sim/drivers/trajectory_player.py:485`: gọi `kin_state = self.solver.solve(rec.axes)` với mặc định `enforce_limits=True` (trong khi `SimSession.jog_with_flag` và `apply_plc_step` đều truyền `enforce_limits=False`).
  - `backend/src/machine_sim/server/app.py:3571-3573` & `3638-3640`: `run_playback` và `step_frame` không bọc ngoại lệ `JointLimitError`.
  - `frontend/src/components/GcodeDebuggerPanel.tsx:307-312`: nút **`Load Sample`** nạp `endface_grinding_10mm_4flute.nc` với `autoFit: false`.
- **Bằng chứng thực nghiệm:**
  - `compile_gcode_to_frames` cho phép nạp chương trình vượt hành trình mềm kèm cảnh báo (`65` `soft_limit_warnings` trên `endface_grinding_10mm_4flute.nc`; `57` cảnh báo trên `planner_research_mode.nc` với `X = 253.864 mm > 140.0 mm`).
  - Khi người dùng nhấn **`Play`** hoặc kéo thanh trượt tới `frame_index = 60` (`J_X = 161.4160 mm` ngoài `[-140.0, +140.0]`), `TrajectoryPlayer` ném unhandled `JointLimitError`, đóng cưỡng bức kết nối `/ws/sim` với mã lỗi **`code = 1006`**.

#### `CRIT-02` — Tua ngược (`Backward Scrub`) hoặc Nhảy cóc (`Jump Scrub`) trên Timeline làm hỏng bất biến thể tích phôi của cả Plugin Cắt gọt lẫn Plugin Đắp vật liệu
- **Vị trí mã nguồn:** `backend/src/machine_sim/drivers/trajectory_player.py:495-525` & `backend/src/machine_sim/server/app.py:1836-1889`.
- **Nguyên nhân gốc:** `evaluate_frame(index)` chỉ thực thi `step_process(t_prev, t_curr)` tiến thêm 1 bước trên `self._stock` hiện hành mà không có cơ chế snapshot/checkpoint để khôi phục và replay khi `index != self._last_plugin_frame_index + 1`.
- **Bằng chứng thực nghiệm (chương trình đổi dao `T1 M6 -> T2 M6` trên `mr_ae20_4axis_grinder`):**
  - Chạy tuần tự `0 -> 30` (`T1 = wheel_12v9_d125_rim10`, `wheel_vol = 85,328.8 mm³`): `removed_vol = 536.784838 mm³`.
  - Đổi dao `T2 M6` (`wheel_1a1_d150_w16`, `wheel_vol = 269,682.7 mm³`), chạy `31 -> 51`: `removed_vol = 2,422.381731 mm³` (chạy tiến đồng bộ đúng khối cắt `T2`).
  - **Tua lùi `51 -> 0`:** Dao quay về `T1`, **nhưng `removed_vol` vẫn kẹt ở `2,422.381731 mm³`** (trên `sample_cycle.json` kẹt ở `1.751506 mm³` tại frame `0` thay vì `0.0 mm³`).
  - **Tua lùi `51 -> 30` (cuối pha `T1`):** Vết cắt tương lai của đá lớn `T2` vẫn nằm chết trên phôi (`2,422.381731 mm³` thay vì `536.784838 mm³`).
  - **Nhảy cóc `0 -> 51` sau `home()`:** Chỉ cắt `2,129.279447 mm³` (bỏ sót `293.10 mm³` của toàn bộ rãnh đầu tiên).
  - Trên `welder_3p2r` và `painter_3p2r`: kéo thanh trượt qua lại vùng đang hàn/phun sơn làm cộng dồn trùng lặp vệt mối hàn và độ dày màng sơn khô DFT.

#### `CRIT-03` — Khai báo `box` đối xứng tâm cho ruột gà `E10_L_bellows` & `E10_R_bellows` làm `linear_stretch` tách rời dầm `E03` / đâm xuyên ram `E09` tới `133.50 mm`
- **Vị trí mã nguồn:** `machines/electric_servo_pressbrake_7axis/machine.json:391-413` & `869-903` (kết hợp quy tắc scale hậu FK tại `backend/src/machine_sim/core/kinematic_tree.py:471-494`).
- **Nguyên nhân gốc & Đối chiếu hợp đồng `v1.1`:**
  - Hợp đồng đóng băng `docs/contracts/kinematics-and-frames.v1.1.md:74-81`, `ADR-005` (`03-DECISIONS.md:51`) và đặc tả cơ khí `02-ELECTRIC-SERVO-PRESSBRAKE-MECHANICAL-3D-SPEC.md:195` quy định rõ các khâu `linear_stretch` chỉ biến dạng hiển thị hậu FK và **không** đưa vào `CollisionEngine` cứng (`Xét Va Chạm? = Không`).
  - Tuy nhiên trong `machine.json`, `E10_L_bellows` và `E10_R_bellows` đang khai báo là `box` đối xứng tâm (`y_local ∈ [-197.5, +197.5]`) đặt tại `origin_xyz.y = -307.5` (`Y_world = 1122.5 mm`). Khi `KinematicTreeSolver` nhân tỷ lệ `sy` quanh gốc khâu `-307.5`, cả hai đầu trên/dưới đều trượt khỏi hai mỏ neo cơ khí mỗi khi `sy != 1.0`:

| Tư thế Máy chấn | `Y1, Y2` (mm) | `E09_top` (mm) | `sy` | Miền `Y` thực tế của `E10` (mm) | Sai lệch đầu trên vs `E03_bot (1320.0)` | Sai lệch đầu dưới vs `E09_top` |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **Home** | `83.0` | `925.0` | `1.0000` | `[925.00, 1320.00]` | `0.00 mm` | `0.00 mm` |
| **Top Stroke** | `350.0` | `1192.0` | `0.3241` | `[1058.50, 1186.50]` | **`-133.50 mm` (hở lơ lửng!)** | **`-133.50 mm` (đâm xuyên `E09`!)** |
| **Bottom Bend** | `2.0` | `844.0` | `1.2051` | `[884.50, 1360.50]` | **`+40.50 mm` (đâm xuyên `E03`!)** | **`+40.50 mm` (hở khỏi `E09`!)** |

- **Kiểm chứng giải pháp sạch `0` dòng sửa `core/`:** Chuyển `E10_L_bellows` & `E10_R_bellows` trong `machine.json` sang `extruded_profile` neo đỉnh `y_local ∈ [-395.0, 0.0]` đặt tại đúng mỏ neo `origin_xyz.y = -110.0` (`Y_world = 1320.0 mm`) cho miền `Y` bằng **`[1192.00, 1320.00]` @ `Y=350`** và **`[844.00, 1320.00]` @ `Y=2`** (**sai số `0.00 mm` toàn hành trình**, tuân thủ 100% hợp đồng `v1.1`).

#### `CRIT-04` — Chế độ `Pivot-Only` (`keep_world_pose=True`) làm nhảy khâu cha `80.156 mm` & xé rời cụm lắp trên mọi khâu hình học tham số (`box`, `cylinder`, `extruded_profile`, `revolved_profile`)
- **Vị trí mã nguồn:** `backend/src/machine_sim/builder/assembly_ops.py:327` & `674-683`.
- **Bằng chứng thực nghiệm:**
  - Với khâu `type == "mesh"` (`.step/.stl` 3 tầng có `RPY != 0`, gimbal lock `pitch=90°`), `Pivot-Only` biến đổi ngược đỉnh STL chuẩn xác tuyệt đối (`Hausdorff <= 15.1 nm`).
  - Với khâu tham số (`type != "mesh"` — toàn bộ các khâu gốc trên 6 máy mẫu và các khâu tạo bằng `Add Primitive Link`), `_transform_link_stl_and_bounds()` trả về `False` nhưng dòng `681` vẫn cập nhật `origin_xyz` của khớp và dịch bù ngược toàn bộ khâu con! Thử nghiệm dời tâm `Pivot-Only` khớp `J_Z` trên `mr_ae20_4axis_grinder`: `z_slide_head` nhảy văng từ `[66.65, 0.0, 289.416]` tới `[126.65, 40.0, 324.416]` (**`80.156 mm`**) trong khi đá mài con `grinding_wheel` đứng yên (`drift = 0.000 mm`) và API vẫn báo giả `"CAD world pose preserved"`.

---

### 3.2. `HIGH / MEDIUM DEFECT` (`16` khiếm khuyết kỹ thuật)

1. **`DEF-01` [HIGH] — Biến đóng (`closure`) `last_pushed_mesh_version` bị cũ trong `ws_sim` làm rơi gói nhị phân `0x01` (không cập nhật phôi 3D đã cắt) sau khi biên dịch lại G-code hoặc nạp `.msteps`:**
   - **File:** `backend/src/machine_sim/server/app.py:3192-3212, 3510, 3529-3536, 3578, 3643`.
   - **Thực nghiệm:** Sau khi cắt gọt lần 1 (`last_pushed_mesh_version = 1`), gọi REST `POST /gcode/compile` hoặc `/msteps/load` reset `plugin._mesh_version = 0` nhưng không reset `last_pushed_mesh_version` trong `ws_sim`. Ở lần cắt tiếp theo làm `mesh_version` tăng từ `0 -> 1`, `get_mesh_binary_if_stale(check_ver=1)` thấy `1 == 1` nên trả về `None`: backend đã cắt **`33.5356 mm³`**, nhưng `/ws/sim` không gửi gói nhị phân `0x01` (`binary_mesh_sent = False`), khiến Viewport 3D đứng hình ở phôi đặc chưa cắt.

2. **`DEF-02` [HIGH] — `M4` `urdf_to_manifest` bỏ sót `<visual><origin>` / `<collision><origin>` và làm teo nhỏ `3 lần` `<mesh scale>` đối xứng gương:**
   - **File:** `backend/src/machine_sim/core/urdf_io.py:374-447`.
   - **Thực nghiệm:** `_parse_standard_link_geometry` không đọc thẻ `<origin xyz="..." rpy="..."/>` bên trong `<visual>`/`<collision>`, làm khâu URDF chuẩn ROS/SolidWorks lệch **`250.0 mm`** (`[0, 0, 100]` thay vì `[0, 0, 350]`) và mất góc xoay `90°`. Đồng thời công thức `sum(parts[:3]) / 3.0` biến `<mesh scale="0.001 0.001 -0.001"/>` thành `+0.00033333` (chi tiết bị thu nhỏ `3 lần` và mất phép lật gương).

3. **`DEF-03` [HIGH] — Import CAD `.step/.stl` hở mặt (`!is_watertight`) âm thầm biến cả khối va chạm lẫn mesh hiển thị `.glb` thành bao lồi `convex_hull`:**
   - **File:** `backend/src/machine_sim/core/geometry_builder.py:195-212` & `backend/src/machine_sim/builder/cad_importer.py:440-445`.
   - **Thực nghiệm:** Vành khuyên rỗng `r_min=40 mm, r_max=60 mm` bị khuyết 1 tam giác (`255` faces, điển hình của vỏ che kim loại tấm CAD) bị `tm.convex_hull` bịt kín hoàn toàn lỗ rỗng `Ø80 mm` (`187,286.7 -> 337,116.1 mm³`), báo va chạm giả **`765.4 mm³`** với chốt `Ø10 mm` đặt ở tâm rỗng và biến cả `.glb` hiển thị thành khối đặc.

4. **`DEF-04` [HIGH] — Lọt va chạm bước nhảy lớn (*Discrete-Frame Collision Tunneling*) do kiểm tra tĩnh rời rạc & kẹp cứng `max_steps_per_block = 30`:**
   - **File:** `backend/src/machine_sim/core/collision_engine.py:495-565` & `backend/src/machine_sim/gcode/machine_steps.py:450`.
   - **Thực nghiệm:** Trên hành trình `painter_3p2r` (`2,500 mm`) và `welder_3p2r` (`1,000 mm`), kẹp cứng `max_steps_per_block=30` làm lệnh `G0` nhảy **`83.3 mm/frame`** và **`33.3 mm/frame`** — lớn hơn đường kính mỏ hàn (`Ø19 mm`) / súng sơn (`Ø36 mm`) / vách đồ gá mỏng, cho phép xuyên qua vật cản giữa 2 frame mà không phát `CRITICAL`.

5. **`DEF-05` [HIGH] — Nghẽn hiệu năng Boolean CSG trên đá mài có lỗ trục / lòng chén & Cảnh báo bẫy cắt lẹm đá chén `12V9`:**
   - **File:** `backend/src/machine_sim/plugins/grinding_subtractive.py:636, 792-940`.
   - **Thực nghiệm định lượng & Phân tích bẫy kỹ thuật:**
     - Do lỗ gá trục `16 mm` và/hoặc lòng lõm đá chén làm `_is_convex_wheel = False`, bước cắt thẳng `1.0 / 4.0 / 8.0 mm` trên `MR-AE20` tốn **`56.24 / 721.80 / 3,890.71 ms`** (so với `6.40 / 4.63 / 4.25 ms` trên vành lồi thuần túy); bước mài xoắn ốc `ΔC = 25°` tốn **`818.06 ms`** (`400` bước vượt `> 120s`).
     - **Cảnh báo quan trọng (CẤM bật `convex_wheel=True` hoặc `batch_hull` toàn bộ đá):** Thực nghiệm chứng minh nếu bật `convex_wheel=True` cho đá chén `wheel_12v9_d125_rim10`, `Manifold.batch_hull` sẽ lấp đặc toàn bộ hốc lõm lòng chén, **cắt bay `499.4312 mm³` (`100%`) chốt phôi nằm an toàn trong lòng chén** (`static_overlap = 0.0 mm³`), đồng thời ở bước xoay `ΔC = 25°` (`rot_deg > 1e-6`) còn làm chậm hơn **`+23%`** (`1,007.24 ms` vs `818.06 ms`)! Giải pháp đúng bắt buộc phải **tách riêng các dải `abrasive_segments` thành các vành/cung quạt nón cụt lồi** kết hợp chia đoạn phôi dọc trục `Z` (`Spatial Z-Sectioning`).

6. **`DEF-06` [HIGH] — `CollisionEngine` không cập nhật khối phôi đã cắt từ `GrindingSubtractivePlugin._stock`:**
   - **File:** `backend/src/machine_sim/drivers/trajectory_player.py:491-525` & `backend/src/machine_sim/server/app.py:1135-1140`.
   - **Thực nghiệm:** Sau khi mài bay `73.23 mm³` vật liệu trên `mr_ae20_4axis_grinder`, dừng trục chính (`spindle_on=False`) ngay bên trong rãnh vừa mài trống vẫn bị `CollisionEngine` kiểm tra với khối trụ đặc ban đầu và báo lỗi giả **`has_fatal_crash=True` (`grinding_wheel <-> WORKPIECE_STOCK CRITICAL`)**.

7. **`DEF-07` [HIGH] — `LaserTubePlugin` bắn tia cảm biến điện dung `ENC5` vào lưới ống gốc (`_ref_tris`) thay vì ống đã cắt (`_stock`):**
   - **File:** `backend/src/machine_sim/plugins/laser_tube.py:380, 484`.
   - **Thực nghiệm:** Cắt rãnh rộng `4.0 mm` xuyên thủng thành trên ống hộp (`0.000000 mm³` vật liệu còn lại dưới tâm mỏ cắt). Khi mỏ cắt đi ngang lại qua lỗ thủng với `freeze_z=False`, `_raycast_standoff_and_perforation` vẫn bắn tia vào `self._ref_tris` chưa cắt và trả về **`ENC5 = 1000 counts` (`1.000 mm`)**, làm mất khả năng mô phỏng kiểm chứng cờ khóa trục `bFreezeZ` khi cắt qua mạch cũ.

8. **`DEF-08` [HIGH] — Ba lỗi ca biên trình biên dịch cung tròn ISO `G2/G3`:**
   - **File:** `backend/src/machine_sim/gcode/iso_compiler.py:599-636` & `backend/src/machine_sim/gcode/machine_steps.py:169-173, 508`.
   - **Thực nghiệm:**
     1. **Bỏ sót vòng tròn `360°` modal:** Sau `G2 X10 Y0 I5 J0 F300`, dòng kế tiếp chỉ ghi `I-10 J0` bị bỏ qua hoàn toàn (`is_motion: False`) vì `has_motion_coords` quên xét `bool(ijk_words)`.
     2. **Sập dòng cài đặt modal `G2 F200`:** Dòng chỉ đặt chế độ modal `G2 F200` nổ `ValueError: I/J/K arc has zero radius`.
     3. **Biến cung lệch tâm thành xoắn ốc Archimedes:** Lệnh lỗi hình học `G2 X50 Y0 I5 J0` (`r_start = 5.0 mm` nhưng `r_end = 45.0 mm`) không báo lỗi biên dịch mà nội suy bán kính tuyến tính từ `5.0 mm` lên `45.0 mm`.

9. **`DEF-09` [HIGH] — Ngược dấu cờ `throttle_mesh` trong `PlcLiveSyncEngine.sync_once()` phá vỡ nhịp điều tiết `10–20 Hz` VÀ nhân bản phép trừ Boolean CSG theo số tab trình duyệt:**
   - **File:** `backend/src/machine_sim/drivers/plc_config_mapper.py:850` & `backend/src/machine_sim/server/app.py:2579-2596`.
   - **Thực nghiệm:** Dòng `850` truyền `mesh_bytes is None` vào tham số `throttle_mesh: bool`: khi có mesh mới (`mesh_bytes is not None`), `throttle_mesh` nhận giá trị **`False`**, ép gửi toàn bộ lưới nhị phân ở tốc độ `60 Hz` thay vì điều tiết `BINARY_MESH_MIN_INTERVAL_S` theo `wire-protocol.v1.1.md`. Đồng thời vòng lặp `for extra_sess in sessions[1:]: extra_sess.apply_plc_step(...)` làm `N` tab trình duyệt mở cùng lúc phải chạy lặp `N` lần Boolean CSG trên mỗi chu kỳ PLC.

10. **`DEF-10` [MEDIUM] — Đổi dao `T<n> M6` ở đầu chương trình (`prev.toolId === null`) không tải lại `.glb` trên 3D Viewport & đột biến `MachineAssetBundle` dùng chung:**
    - **File:** `frontend/src/App.tsx:479-485` & `backend/src/machine_sim/server/app.py:829-848`.
    - **Phân tích:** Điều kiện `prev.toolId !== null` chặn lần đổi dao đầu tiên khi mới mở máy, khiến Viewport vẫn vẽ đá cũ trong khi backend cắt bằng đá mới; `_apply_tool_to_bundle_unlocked` ghi đè trực tiếp `bundle.solids` dùng chung giữa các session.

11. **`DEF-11` [MEDIUM] — Endpoint REST `POST /metrology/slice` & `POST /process/inspect` tạo `SimSession` thiếu `program_manager` và `tooling_manager`:**
    - **File:** `backend/src/machine_sim/server/app.py:3093, 3124`.
    - **Phân tích:** Luôn chạy và đo trên `sample_cycle.json` mặc định thay vì chương trình G-code và bộ dao `Tooling` người dùng vừa nạp. *(Lưu ý: giữ nguyên khả năng đo khi `removed_volume_mm3 == 0.0` để không làm hỏng tính năng nạp `.stl` dao mài sẵn qua `stl_path`, chỉ bổ sung cờ `is_unmodified_blank: bool`).*

12. **`DEF-12` [MEDIUM] — Pick 3D Pivot / Kéo Gizmo `Pivot-Only` khi các trục đang Jog khác `home` bị lệch hệ quy chiếu `q_current - q_home`:**
    - **File:** `frontend/src/components/MachineBuilderPanel.tsx:537-545` & `backend/src/machine_sim/builder/assembly_ops.py:661`.

13. **`DEF-13` [MEDIUM] — Lệch thể tích tấm chấn `E22` `+0.1190%` (`+741.73 mm³`) ở ca biên gờ ngắn `6 mm` + `box_ears`, ghi đè `_last_work_to_tool` khi Jog song song PLC, và `elif` nuốt cảnh báo `ANTI_SPIT_AIR_NOT_READY`:**
    - **File:** `backend/src/machine_sim/plugins/pressbrake_bending.py:1013-1014, 1109-1123`, `backend/src/machine_sim/server/app.py:1700-1703`, `backend/src/machine_sim/plugins/spray_painting_3p2r.py:623`.

14. **`DEF-14` [MEDIUM] — `M4` `SMC606BridgeManager` (`POST /api/bridge/smc606/connect`) không nối `on_step_callback` ra `/ws/sim`:**
    - **File:** `backend/src/machine_sim/server/app.py:2207-2234` — `cycle_count` tăng nhưng mô hình 3D trên trình duyệt đứng yên.

15. **`DEF-15` [MEDIUM] — Rò rỉ socket/thread đã đóng trong `MockSMC606SoftPLC` & rò rỉ thư mục tạm `%TEMP%\msim_*`:**
    - **File:** `backend/src/machine_sim/drivers/smc606_bridge.py:339-340, 408-445`, `backend/src/machine_sim/builder/package_archive.py:287-325`, `backend/src/machine_sim/server/app.py:636-638`.
    - **Thực nghiệm:** Sau `15` lần bấm `ConnectionTester`, `_client_socks` và `_client_threads` tích tụ **`15` dead sockets & `15` dead threads** (thao tác append `_client_threads` không giữ lock); nạp `.msim` lỗi hoặc ghi đè `persist=False` để lại **`8` thư mục `%TEMP%\msim_*`** mồ côi.

16. **`DEF-16` [MEDIUM] — `scripts/verify_gate.ps1` bỏ quên không thực thi `npm test` (`53` Frontend Unit Tests):**
    - **File:** `scripts/verify_gate.ps1:483-510` — `Invoke-FrontendBuild` chỉ chạy `npm run build`, khiến cổng kiểm định tự động không phát hiện được hồi quy logic trong `53` bài test frontend.

---

### 3.3. `UX POLISH` (`4` mục hoàn thiện trải nghiệm)

1. **`UX-01` — Thiếu nút `"Touch-Off G54 to Workpiece Tip"` trong `GcodeDebuggerPanel`:** `Auto-Fit G54` hiện chỉ căn giữa giới hạn khớp (`limit_mid - prog_mid`). Với 3 file thực tế `output/*.nc` (`Z ∈ [48.74, 61.89] mm` nằm sẵn trong `[-120, +120]`), `Auto-Fit G54` giữ `G54.Z = 0`, khiến đá mài chạy cắt gió cách đầu phôi `~50 mm` (`removed_vol = 0.0 mm³`).
2. **`UX-02` — Máy `custom_5axis_xyzbc_grinder` chưa có `sample_cycle.json` mặc định:** Khi mới chuyển sang máy mài 5 trục, `total_frames = 0` nên nút `Play` bị khóa cho đến khi tự nạp G-code.
3. **`UX-03` — Mặc định checkbox `Persist to Disk` không đồng nhất:** Thanh công cụ `MachineBuilderPanel` để `false` (`:288`) nhưng hộp thoại `+ New / Clone Machine` để `true` (`:316`).
4. **`UX-04` — Log nhiễu `ConnectionResetError: [WinError 10054]`** trên console `uvicorn` Windows (`ProactorEventLoop`) khi trình duyệt đóng tab nhanh.

---

### 3.4. `GAP vs MachineSimulation.DX` (`5` khoảng trống kiến trúc dài hạn)

1. **`GAP-01` — Phân vùng không gian phôi (`Spatial Sectioning` / `LazyPanelSection`) & Boolean đa luồng (`IRemovalParameters.cs`):** Hiện cắt trực tiếp trên 1 khối `Manifold` toàn cục thay vì chia phôi thành các ô/đoạn không gian độc lập.
2. **`GAP-02` — Đóng gói trọn bộ môi trường kiểu `.jenv`:** Gói `.msim` chưa bao gồm `tooling.json` (`Tooling`), custom `tools.json` (`ToolSet`) và `.msteps.json` đang mở.
3. **`GAP-03` — Đài dao ATC vật lý (`AutoSource <-> AutoSink`), Bầu kẹp `.stl` (`ConeModelFile`) & Đầu truyền động góc đa trục (`AngularTransmission` / `BodyModelFile`):** Hiện mới đổi mesh trực tiếp trên trục chính.
4. **`GAP-04` — Phần tử chuyên dụng máy gia công tấm/gỗ:** Thiếu `RotaryPneumatic`, `PulseTwoPos` / `WriteTwoPos` (xi-lanh 2 cảm biến hành trình), `Multi-Point Presser/Gripper` (`ColliderGeometry.EightPoints`), và `Inserter`.
5. **`GAP-05` — Ngôn ngữ ISO tham số & Đồng bộ đa kênh:** Thiếu biến nội suy `VL`, macro `EDK`/`ETK`, `ChannelWaiterAction` và bật/tắt `GantryOn/Off` động trong G-code.

---

## 4. Bằng chứng Số liệu Thực nghiệm Chi tiết trên 7 Hạng mục Bắt buộc

### Hạng mục 1 — Đối chiếu Mã nguồn `federicocoppa75`
- Đã kiểm tra trực tiếp cây mã nguồn `MachineSimulation.DX` (`419` files), `MachineEditor` (`1,007` files), `MachineSimulation.NET` (`794` files) và giải nén cấu trúc `Simple3AxesCnc.jenv` (`machine.json`, `.stl`, `toos.jTools`, `tooling.jTooling`); kết quả tổng hợp tại Mục 2.

### Hạng mục 2 — Toán học Động học & `Pivot-Only` Đa cấp
- **Nhận diện đơn vị `.step` & Lắp 3 tầng `.step + .stl` (`RPY != 0`, gimbal lock `pitch = 90°`) + `Pivot-Only`:**
  - Tự động nhận diện file `.step` hệ Inch (`4 × 2 × 1.5 in` -> `101.6 × 50.8 × 38.1 mm`) và hệ `mm`.
  - Dời tâm `Pivot-Only` liên tiếp qua 3 tầng con: khoảng cách **Hausdorff đỉnh ở `home` = `4.2 nm – 15.1 nm`** (nhiễu lượng tử float32 STL), độ trôi `TCP = 1.28e-13 mm`, sai số bán kính quỹ đạo quay `TCP` `0..360°` = **`5.68e-14 mm`**.
  - Phát hiện `CRIT-04` trên khâu tham số (`z_slide_head` nhảy `80.156 mm`) và `DEF-02` trên `urdf_io.py` (lệch `250.0 mm`).
- **Các quy luật khớp đặc thù:**
  - `dual_gantry_coupled` (`electric_servo_pressbrake_7axis`): `Y1 = 83.0 mm, Y2 = 84.2 mm` (`span = 2150 mm`) -> `skew = 1.200 mm`, góc nghiêng `Rx = -0.03198°` khớp công thức `atan2(-(Y2 - Y1), 2150)`.
  - `drivetrain_ratio`: `driver = 3735.0°`, `screw = 1867.5°`, `belt_uv = 1991.49 mm` — khớp chính xác tỷ số truyền.
  - `linear_stretch` (`E10`): tái hiện lệch `-133.50 mm` / `+40.50 mm` (`CRIT-03`) và chứng minh thực nghiệm cấu hình `extruded_profile` neo đỉnh đạt sai số `0.00 mm`.
  - `mimic` (`laser_tube`): mâm cặp sau `J_A2` bám `J_A1 = 137.5000°` với sai số `0.0000°`.
  - `FK(IK)` `3P2R` (`welder_3p2r` & `painter_3p2r`): kiểm chứng đối kháng cả hai nhánh nghiệm `Case A / Case B` và điểm kỳ dị `T = 0°`, đối chiếu chéo với `KinematicTreeSolver`: **`pos_err = 0.000 mm`, `ang_err <= 8.54e-7 deg`, `Tree - FK = [0, 0, 0]`**.

### Hạng mục 3 — Cắt gọt Boolean, Đổi dao `T<n> M6` & Tua ngược Timeline
- **Đổi dao giữa chương trình (`T1 M6 -> T2 M6`):** Chạy tiến đồng bộ đúng khối cắt Boolean (`536.7848 mm³` với `T1` -> `2,422.3817 mm³` với `T2`); tái hiện lỗi tua ngược/nhảy frame (`CRIT-02`), lỗi rơi gói nhị phân `0x01` sau recompile (`DEF-01`), và lỗi không reload `.glb` khi `prev.toolId === null` (`DEF-10`).
- **Lát cắt 2D Primary / Secondary Metrology:**
  - Trên chu trình mài thực tế 2 góc sát `8°` + `18°`: thuật toán lát cắt 2D đo chính xác **`primary_clearance_deg = 8.00°`, `secondary_clearance_deg = 18.00°`, `land_width_mm = 0.92201 mm`**.
  - Trên 3 file `output/*.nc` khi chưa Touch-Off mũi phôi: cắt gió `0.0000 mm³` (`UX-01`), phát hiện REST metrology thiếu `program_manager` (`DEF-11`).
- **Bảo toàn thể tích chấn tôn `E22` (`PressbrakeBendingPlugin`):**
  - Tấm chuẩn `100 × 150 × 2 mm` uốn từ `180° -> 45°`: thể tích `600,000.00 -> 599,917.65 mm³` (sai số xấp xỉ đa giác cung tròn chỉ **`-0.0137%` — ĐẠT**).
  - Ca biên gờ ngắn `6 mm` + `box_ears` dày `4 mm` ở `90°`: thể tích lệch `+0.1190%` (`623,040.00 -> 623,781.73 mm³`, `DEF-13`).

### Hạng mục 4 — Ca biên G-code / ISO
- **Đạt (`PASS`):** Phân biệt cung nhỏ/lớn `R+10` vs `R-10`, chặn vòng tròn `360°` dùng `R`, nội suy xoắn ốc `G17 / G18 / G19`, chuyển đổi `G53 -> G91` & `G54..G59 -> G91`, quy đổi `G20` (inch, `F` inch/phút -> thời gian bước `6.000 s` chính xác), chế độ tiến dao `G93 / G94 / G95`, đọc ký tự độ `0xb0` (`CP1252`) trên cả 3 file `output/*.nc`, và dò chạm **`G38.2` chốt vị trí với sai số `0.0024 µm < 0.1 µm`**.
- **Lỗi phát hiện (`BUG`):** Đứt `/ws/sim` (`1006`) khi vượt giới hạn cứng (`CRIT-01`) và 3 lỗi cung tròn `G2/G3` (`DEF-08`).

### Hạng mục 5 — An toàn Va chạm & Interlocks 6 Dòng máy
- **Bất biến hiển thị vs va chạm:** Chuyển vỏ máy / khâu sang `HIDDEN` hoặc `XRAY_GHOST` vẫn giữ nguyên `has_fatal_crash = True` (**ĐẠT `100%`**). Phát hiện lỗi tunneling bước nhảy lớn `83.3 mm/frame` (`DEF-04`) và va chạm giả trên rãnh phôi đã cắt (`DEF-06`).
- **Máy chấn 7 trục (`E01..E26` & `AOPD`):** Kiểm chứng đầy đủ bộ luật: chắn tia `AOPD` trước điểm Mute ở `FastApproach` (`Y1 = 15 mm`) -> **`GUARD_TRIP`**; sau điểm Mute ở `Bending` (`Y1 = -2.42 mm`) -> tắt `GUARD_TRIP`, chỉ phát `PROCESS` trong dung sai mũi chày `±0.05 mm`; lệch `Y1/Y2 = 0.45 mm` -> **`ADVISORY`**, `1.20 mm` -> **`CRITICAL`**; khoảng cách hai mỏ cữ `Z2 - Z1 < 85 mm` -> **`CRITICAL`**.
- **Laser ống 5 trục (`laser_tube`):** Độ phân giải `ENC5` đạt `1 count = 1 µm`; chạm bép `< 0.25 mm` (`0.15 mm`) -> **`CRITICAL`**; bắn xuyên thành ống đối diện ở `95%` công suất -> **`CRITICAL`**; phát hiện lỗi `_ref_tris` không cập nhật lỗ đã cắt thủng (`DEF-07`).
- **Robot hàn `3P2R` (`welder_3p2r`):** Xoắn cáp cổ trục `R = -250°` -> **`ADVISORY`**, vượt `±270°` (`R = +275°`) -> **`CRITICAL`**; đóng đồng thời `DO_TouchSenseRelay && DO_ArcStart` -> **`CRITICAL`**.
- **Robot phun sơn `3P2R` (`painter_3p2r`):** Mất quạt hút `!DI_BoothFan_OK` -> **`CRITICAL`** (`BOOTH_FAN_INTERLOCK_TRIP`); thiếu khí xé tơi trước mở kim sơn (`ANTI_SPIT_AIR_NOT_READY`) và màng sơn đọng chảy `run-sag > 120 µm` (`SPRAY_RUN_SAG_DETECTED`) -> phát cảnh báo chất lượng **`ADVISORY`** kèm bản đồ nhiệt DFT (phát hiện nhánh `elif` che khuất lỗi kép tại `DEF-13`).

### Hạng mục 6 — Chịu tải Đa luồng & Tài nguyên
- Chạy đồng thời trên `uvicorn` thật (`http://127.0.0.1:8000`):
  - `PlcLiveSyncEngine @ 60 Hz`: `110` chu kỳ liên tục (`last_step_ms = 10.489 ms`) + `120` lệnh ghi thanh ghi Modbus.
  - `/ws/sim`: `100` lệnh jog song song (`p50 = 21.00 ms`, `p95 = 63.16 ms`, `max = 176.93 ms`).
  - `/ws/telemetry`: `120` khung dữ liệu máy chấn (`p50 = 3.79 ms`, `p95 = 9.33 ms`, `max = 76.30 ms`).
- **Kết quả:** **`0` race-condition exception** giữa `threading` và `asyncio` (`send_lock` bảo vệ frame tuần tự); phát hiện lỗi ngược cờ `throttle_mesh` & nhân bản CSG đa tab (`DEF-09`) cùng rò rỉ `15` dead sockets/threads trong `MockSMC606SoftPLC` + `8` thư mục `%TEMP%\msim_*` (`DEF-15`).

### Hạng mục 7 — Kiểm tra Trực quan E2E trên Trình duyệt Chrome Thật (`start_studio.ps1` Cổng `8000` & `?embed=true`)
- Khởi chạy server 1-cổng `http://127.0.0.1:8000/` bằng `start_studio.ps1 -Port 8000`, mở kiểm tra trên **Google Chrome thật (`1280×800`, WebGL 2.0 `ANGLE Intel UHD Graphics 605 Direct3D11`)**:
  - **Duyệt cả 6 máy** (`mr_ae20_4axis_grinder`, `custom_5axis_xyzbc_grinder`, `electric_servo_pressbrake_7axis`, `laser_tube`, `painter_3p2r`, `welder_3p2r`): toàn bộ **`169` request `.glb` trả về `HTTP 200 OK`**, trạng thái `60Hz LIVE`.
  - **`Builder` (`persist=false`):** Tạo máy tạm, upload thực tế `.step` + `.stl`, bật `Pivot-Only` + `Snap Centroid`, đo khoảng cách `Measure 3D`, xuất gói `.msim` (`2,686 bytes`).
  - **`G-code Debugger`:** Nạp `endface_grinding_10mm_4flute.nc`, kiểm chứng cảnh báo Soft-Limit, chạy `Auto-Fit G54`, đặt Breakpoint dòng `16`, chạy `Next Block` & `Play`.
  - **`Tooling` hot-swap:** Đổi sang `T2` (`wheel_1a1_d150_w16`), trình duyệt tự động tải `grinding_wheel.glb?rev=3` (`HTTP 200`).
  - **`PLC ConfigEditor` + `SoftPLC Sandbox`:** Khởi động Sandbox -> `ConnectionTester` đọc xanh -> bật `Live Sync` -> ngắt kết nối và tắt sạch Sandbox.
  - **Chế độ nhúng `?embed=true&machine=electric_servo_pressbrake_7axis` @ `1280×800`:** Canvas phủ kín `[1280, 800]`, ẩn toàn bộ Sidebar/Builder; bơm `window.postMessage` `TelemetryFrame` (`y1Y2SkewMm: 1.25`, `FastApproach`) hiển thị tức thời badge **`CRITICAL (6) FastApproach Y1/Y2 1.25mm`** trên `EmbedHud`; kiểm tra `&hud=none` xác nhận `buttons = 0`, canvas `[1280, 800]`.
  - **Console & Mạng:** **`0` Console Errors, `0` Console Warnings, `0` Uncaught JS Exceptions, `0` WebGL Warnings, `0` HTTP 4xx/5xx**.

---

## 5. Đề xuất Danh sách Sửa đổi Ưu tiên (Chờ Phê duyệt Trước Khi Chạm Vào Code)

> [!NOTE]
> Toàn bộ phương án dưới đây được thiết kế **tôn trọng tuyệt đối hợp đồng đóng băng `docs/contracts/*.v1.1.*`** và ưu tiên **không sửa đổi `backend/src/machine_sim/core/*`** (trừ mục P1 #9 nếu người dùng chọn mở ADR mới).

### Nhóm P0 — Khắc phục `CRITICAL BUG` & Đồng bộ Trạng thái `/ws/sim` (`0` dòng sửa `core/`)
1. **[Sửa `CRIT-01`]** Trong `TrajectoryPlayer.evaluate_frame()` (`trajectory_player.py:485`), gọi `self.solver.solve(rec.axes, enforce_limits=False)` và phát sự kiện `CRITICAL` (`AXIS_HARD_LIMIT_EXCEEDED`) vào `CollisionReport` để dừng an toàn tại frame vượt cữ mà không làm đứt `/ws/sim`; bọc thêm `try/except Exception` phòng thủ trong `ws_sim` (`app.py:3571-3645`).
2. **[Sửa `CRIT-02` & `DEF-01`]** Gắn `program_revision` vào trạng thái đẩy mesh của `SimSession`/`ws_sim` để gói nhị phân `0x01` không bao giờ bị rơi sau khi recompile G-code; đồng thời lưu checkpoint trạng thái plugin (`_stock`, `active_tool_id`, đường hàn/màng sơn) định kỳ mỗi `25` frame và tại mọi mốc `M6` để khôi phục & replay chính xác khi tua ngược hoặc nhảy cóc trên timeline.
3. **[Sửa `CRIT-03` — Zero-Core-Edit]** Cập nhật `E10_L_bellows` & `E10_R_bellows` trong `machines/electric_servo_pressbrake_7axis/machine.json` từ `box` đối xứng tâm sang `extruded_profile` neo đỉnh `y_local ∈ [-395.0, 0.0]` tại `origin_xyz.y = -110.0` (triệt tiêu sai số về `0.00 mm` trên toàn hành trình mà giữ nguyên `100%` `core/`).
4. **[Sửa `CRIT-04` & `DEF-12`]** Trong `assembly_ops.py`, tự động bake khâu hình học tham số (`type != "mesh"`) ra file `.stl` trong `meshes/` khi thực hiện `Pivot-Only` (`keep_world_pose=True`), và truyền `reference_axes` hiện tại từ frontend để `Pick 3D Pivot` khớp chính xác cả khi các trục đang Jog khác `home`.

### Nhóm P1 — Hiệu năng Boolean An toàn Đá Chén `12V9`, G-code Ca biên, Cảm biến Động & Đa luồng PLC
5. **[Sửa `DEF-05` — An toàn Đá Chén `12V9/11V9`]** Trong `grinding_subtractive.py`: **không `batch_hull` toàn bộ đá**; tách riêng từng dải hạt mài `abrasive_segments` thành các vành/cung quạt nón cụt lồi (bảo toàn 100% lòng lõm đá chén `12V9`), chỉ dựng cung quạt đá trong vùng giao cắt AABB của phôi thay vì đủ `360°`, và chia đoạn phôi dọc trục `Z` (`Spatial Z-Sectioning`).
6. **[Sửa `DEF-08`]** Chuẩn hóa biên dịch cung tròn `G2/G3` trong `iso_compiler.py` & `machine_steps.py`: nhận diện dòng modal chỉ có `I/J/K` (`360°`), cho phép dòng cài đặt modal `G2 F200`, và ném lỗi biên dịch rõ ràng khi sai lệch bán kính tâm `|r_end - r_start| > 0.02 mm`.
7. **[Sửa `DEF-04`, `DEF-06`, `DEF-07`]** Chia bước nội suy tự động theo chiều dài dây cung (`max_chord_mm <= 5.0 mm`) thay vì kẹp cứng `30` bước cho lệnh hành trình dài; đồng bộ `plugin._stock` sang khối `WORKPIECE_STOCK` của `CollisionEngine` khi tắt trục chính / chạy `G0`; bắn tia `ENC5` của `LaserTubePlugin` trực tiếp trên lưới trích từ `self._stock` hiện hành.
8. **[Sửa `DEF-09`, `DEF-14`, `DEF-15`]** Đảo lại cờ đúng `throttle_mesh = (mesh_bytes is not None)` tại `plc_config_mapper.py:850` và gộp tính toán bước PLC `1 lần/chu kỳ/máy`; nối `SMC606BridgeManager` ra `sim_subscribers.broadcast`; dọn `_client_socks`/`_client_threads` trong khối `finally` của `MockSMC606SoftPLC._handle_client` và xóa thư mục tạm `%TEMP%\msim_*` khi lỗi hoặc nạp đè `persist=False`.
9. **[Sửa `DEF-02` & `DEF-03` — Tùy chọn ranh giới `core/`]** Xử lý ở tầng `builder/` (`cad_importer.py` vá lỗ cục bộ + giữ nguyên `.glb` hiển thị + trả cờ cảnh báo `!is_watertight`; tiền xử lý `<visual><origin>` & lật gương STL trước khi gọi `urdf_to_manifest`), **hoặc** mở ADR mới để vá trực tiếp `core/urdf_io.py` và `core/geometry_builder.py`.

### Nhóm P2 — Cổng Kiểm định Tự động, `MEDIUM DEFECT`, `UX POLISH` & Hoàn thiện Gói `.msim`
10. **[Sửa `DEF-16`]** Bổ sung chạy bắt buộc `npm test` (`53` bài test frontend) vào `Invoke-FrontendBuild` trong `scripts/verify_gate.ps1`.
11. **[Sửa `DEF-10`, `DEF-11`, `DEF-13`, `UX-01..04` & `GAP-02`]** Bỏ chặn `prev.toolId !== null` trong `App.tsx:482` và cô lập `solids` theo session; truyền `program_manager` + `tooling_manager` vào REST metrology (thêm cờ `is_unmodified_blank`); sửa nhánh `elif` tại `spray_painting_3p2r.py:623` và kẹp gờ ngắn `pressbrake_bending.py`; thêm nút **`Touch-Off G54 to Workpiece Tip`**, bổ sung `sample_cycle.json` cho `custom_5axis_xyzbc_grinder`, và đóng gói thêm `tooling.json` + custom `tools.json` vào `.msim`.
