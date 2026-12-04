# Đặc Tả Kiến Trúc Tổng Quát: Nền Tảng Mô Phỏng Động Học & Gia Công Máy Công Nghiệp Đa Năng (`Universal Machine Simulation Platform`)

- **Ngày lập:** 2026-11-24
- **Trạng thái:** Bản thiết kế kiến trúc tổng quát (`Architecture Design Spec v1.0` — Chờ phê duyệt trước khi lập Implementation Plan cho Sub-Project 1)
- **Tài liệu dự án liên kết:**
  - Máy mục tiêu số 1 (Pilot #1 — Máy mài dao 4/5 trục): [spec-meiri-mr-ae20.md](./spec-meiri-mr-ae20.md) & [workflow-custom-grinder-smc604-606-2026-11-08.md](./workflow-custom-grinder-smc604-606-2026-11-08.md)
  - Nền tảng điều khiển phần cứng đồng hành (`SIL / HIL Digital Twin`): [SMC606_IEC_CAPABILITY_GUIDE.md](../smc606%20docs/SMC606_IEC_CAPABILITY_GUIDE.md)
  - Các hệ máy mở rộng tiếp theo trên cùng nền tảng:
    - Máy cắt ống Fiber Laser: [spec-smc606-iec-fiber-laser-tube-controller-2026-11-23.md](./spec-smc606-iec-fiber-laser-tube-controller-2026-11-23.md)
    - Robot hàn giàn `5-DOF 3P2R`: [spec-smc606-iec-5dof-3p2r-welding-robot-controller-2026-11-24.md](./spec-smc606-iec-5dof-3p2r-welding-robot-controller-2026-11-24.md)
    - Robot phun sơn Kéo thả `5-DOF 3P2R`: [spec-smc606-iec-5dof-3p2r-spray-painting-sensorless-teaching-controller-2026-11-24.md](./spec-smc606-iec-5dof-3p2r-spray-painting-sensorless-teaching-controller-2026-11-24.md)
    - Máy chấn tôn điện Servo: [spec-smc606-iec-electric-servo-press-brake-controller-2026-11-23.md](./spec-smc606-iec-electric-servo-press-brake-controller-2026-11-23.md)

---

## 1. Mục Tiêu Hệ Thống & Nguyên Lý Thiết Kế Cốt Lõi

### 1.1. Bài toán cần giải quyết
Khi phát triển các máy CNC và robot chuyên dụng (đặc biệt là **Máy mài dao CNC 4–5 trục** nơi khoảng hở giữa đá kim cương, bầu kẹp `ER32` và `Tool Setter` chỉ vài milimet), việc nạp thẳng thuật toán quỹ đạo hoặc chương trình PLC lên cơ khí thật tiềm ẩn rủi ro đâm vỡ đá, gãy cảm biến và tốn rất nhiều phôi hợp kim thử nghiệm. Đồng thời, nếu mỗi dòng máy mới (Mài, Laser ống, Hàn `3P2R`, Phun sơn, Chấn tôn) lại viết riêng một giao diện 3D thì chi phí bảo trì phần mềm sẽ phình to gấp bội.

Nền tảng **`Universal Machine Simulation Platform` (tên mã đề xuất: `MachineSim Studio`)** được thiết kế làm một **Side-Project độc lập, tái sử dụng chung** với 4 mục tiêu kỹ thuật rõ ràng:
1. **Dựng máy bằng dữ liệu, không sửa code (`Data-Driven Machine Builder`):** Bất kỳ máy CNC đa nhánh hoặc robot nào cũng được lắp ghép từ bộ lưới `.STL / .GLB` (hoặc khối tham số sinh tự động) + một file cấu hình `machine.json` (tương thích nhập/xuất `URDF`).
2. **Kiểm chứng Va chạm & Khoảng hở thời gian thực (`Collision & Clearance Verification`):** Phát hiện tức thì va chạm giữa mọi cụm máy – đồ gá – dao cụ – cảm biến với độ trễ `< 2 ms/khung hình` và vẽ đồ thị khoảng hở nhỏ nhất (`mm`).
3. **Mô phỏng Kết quả Công nghệ thật qua Kiến trúc Plugin (`Pluggable Process Physics`):** Tách rời `80%` lõi động học dùng chung với `20%` plugin công nghệ riêng biệt (trừ khối Boolean 3D cho **Mài dao**, bản đồ độ dày sơn cho **Phun sơn**, đắp mối hàn cho **Robot hàn**, phóng tia cắt cho **Laser ống**).
4. **Hỗ trợ cả Chạy Kiểm thử Ngầm (`Headless CI/AI`) lẫn Kết nối Sống với Bộ điều khiển (`SMC606-IEC SIL/HIL Digital Twin`):** Có thể chạy không giao diện với tốc độ gấp `100 lần` thời gian thực để kiểm tra tự động hàng loạt recipe, hoặc nối trực tiếp `Modbus TCP / Raw TCP` vào `SMC606-IEC` để đóng vai trò "cỗ máy vật lý ảo" phản hồi cả tín hiệu chạm cảm biến `Probe` ngược về PLC.

### 1.2. Các nguyên tắc kiến trúc bất biến
- **Hệ tọa độ & Đơn vị chuẩn hóa duy nhất:** Hệ tọa độ Đề-các bàn tay phải (`Right-Handed Coordinate System`); mọi kích thước dài tính bằng **`mm`**, góc khớp hiển thị/cấu hình bằng **`deg`** (chỉ đổi sang `rad` bên trong hàm lượng giác lõi), thời gian bằng **`s` / `ms`**.
- **Tách tuyệt đối Lõi tính toán (`Headless Core`) khỏi Giao diện hiển thị (`3D Studio UI`):** Lõi Python/C++ không được import bất kỳ thư viện cửa sổ/UI nào. Giao diện 3D chỉ là một client kết nối qua `REST + WebSocket`.
- **Cô lập lỗi và biên giới mô-đun rõ ràng:** Thay đổi thuật toán Boolean cắt gọt của plugin Mài dao không được ảnh hưởng tới bộ giải động học, bộ kiểm tra va chạm hay giao diện Timeline.

---

## 2. Phân Rã Tổng Thể 5 Phân Hệ Độc Lập (`System Decomposition`)

Để dự án lớn vẫn gọn, dễ phát triển từng phần và kiểm thử độc lập, nền tảng được phân rã thành **5 phân hệ có hợp đồng giao tiếp (`Interface Contract`) cố định**:

```mermaid
flowchart TB
    subgraph L1["Phân hệ 1: Gói Hồ Sơ Máy - Machine Package Standard"]
        MANIFEST["machine.json v1.0: Cây Khớp Đa Nhánh + Khớp Mimic + Ma trận Va chạm + Cảm biến Ảo"]
        MESH_GEN["Bộ Nạp STEP/STL/GLB & Bộ Sinh Khối Tham Số Parametric Primitives"]
    end

    subgraph L2["Phân hệ 2: Lõi Động Học, Va Chạm & Cảm Biến Ảo - Headless Core (Python + C++17)"]
        KIN_TREE["Multi-Body Kinematic Tree: Tính Ma trận 4x4 Toàn cục & Tương đối Đá-Phôi"]
        BVH_COL["BVH Collision & Clearance Engine (python-fcl / coal): 3 chế độ Ignore / Crash / Cut"]
        VIRT_SENS["Virtual Sensor Engine: Nội suy nhị phân thời điểm chạm Probe chính xác < 0.1 um"]
    end

    subgraph L3["Phân hệ 3: Plugin Công Nghệ Gia Công - IProcessPlugin"]
        P_GRIND["Plugin 1 - Mài Dao (manifold3d Swept Boolean + Cắt Lát Đo Góc Thoát)"]
        P_LASER["Plugin 2 - Cắt Ống Laser (Giao tuyến Tia-Ống + Mô phỏng Cảm biến Điện dung)"]
        P_WELD["Plugin 3 - Hàn 3P2R (Đắp Vệt Mối Hàn 3D + Lắc Mỏ Weave + Cảnh báo Xoắn Cáp)"]
        P_PAINT["Plugin 4 - Phun Sơn 3P2R (Quét Nón Phun + Bản Đồ Nhiệt Độ Dày Màng Sơn)"]
    end

    subgraph L4["Phân hệ 4: Bộ Nguồn Chuyển Động & Cầu Nối PLC - IMotionDriver"]
        D_JOG["Driver 1: Manual Joint Jog & TCP Pivot Jog"]
        D_PLAY["Driver 2: Trajectory / G-code Timeline Player (Scrub, Step, Break-on-Crash)"]
        D_PLC["Driver 3: SMC606-IEC Live SIL/HIL Bridge (Modbus TCP 502 + Raw TCP 5000)"]
        D_BATCH["Driver 4: Headless CLI / AI Batch Verifier (Xuất báo cáo JSON + File STL sau mài)"]
    end

    subgraph L5["Phân hệ 5: Giao Diện 3D Studio - React + TypeScript + Three.js (Web / Tauri)"]
        UI_BUILD["Chế độ 1: Visual Machine Builder (Cây Lắp Ghép + 3D Gizmo Căn Chỉnh Khớp)"]
        UI_SIM["Chế độ 2: Simulation Player (Cảnh Báo Đỏ Va Chạm + Đồ Thị Khoảng Hở + Bảng LED I/O)"]
        UI_INSP["Chế độ 3: Metrology Inspector (Mặt Cắt 2D Đo Góc Primary/Secondary & Land Width)"]
    end

    L1 --> L2
    L3 <--> L2
    L4 <--> L2
    L2 <== "REST API + Binary WebSocket 60 Hz" ==> L5
```

---

## 3. Thiết Kế Chi Tiết Từng Phân Hệ & Hợp Đồng Dữ Liệu

### 3.1. Phân hệ 1 — Chuẩn Gói Hồ Sơ Máy (`Machine Package Standard v1.0`)
Chuẩn `URDF` truyền thống của ngành robot chỉ hỗ trợ tốt chuỗi nối tiếp đơn lẻ và thiếu khái niệm "nhánh phôi vs nhánh dao", "khớp mâm cặp đồng bộ" hay "cho phép đá chạm phôi khi mài nhưng cấm chạm bầu kẹp". Do đó, nền tảng định nghĩa cấu trúc thư mục chuẩn cho mỗi máy (kèm công cụ import/export `URDF` hai chiều):

```text
machines/
└── mr_ae20_4axis_grinder/
    ├── machine.json          # Khai báo cây động học, giới hạn, va chạm, cảm biến, điểm gá
    ├── presets/              # Các biến thể cấu hình (vd: đá 12V9 góc nghiêng 15 deg, thêm trục B...)
    └── meshes/               # Chứa .glb / .stl (hoặc tự sinh từ mục parametric_geometry)
```

**Cấu trúc cốt lõi của `machine.json` (Ví dụ thực tế cho chính Máy mài `MR-AE20`):**
```json
{
  "schema_version": "1.0",
  "machine_id": "mr_ae20_custom_4axis",
  "display_name": "Custom 4-Axis End-Mill Grinder (MR-AE20 Topology)",
  "units": { "length": "mm", "angle": "deg" },
  "links": [
    { "id": "base", "geometry": { "type": "mesh", "uri": "meshes/base.glb" } },
    { "id": "x_saddle", "geometry": { "type": "box", "size": [320, 220, 45] } },
    { "id": "y_table", "geometry": { "type": "box", "size": [260, 220, 40] } },
    { "id": "c_workhead", "geometry": { "type": "mesh", "uri": "meshes/workhead.glb" } },
    { "id": "c_spindle_er32", "geometry": { "type": "cylinder", "radius": 25.0, "length": 55.0 } },
    { "id": "z_column", "geometry": { "type": "box", "size": [140, 160, 480] } },
    { "id": "z_slide_head", "geometry": { "type": "mesh", "uri": "meshes/spindle_head.glb" } },
    {
      "id": "grinding_wheel",
      "geometry": {
        "type": "revolved_profile",
        "profile_rz": [[16.0, 0.0], [62.5, 0.0], [62.5, 3.0], [55.0, 10.0], [16.0, 10.0]],
        "abrasive_segments": [[1, 2], [2, 3]]
      }
    },
    { "id": "tool_setter", "geometry": { "type": "cylinder", "radius": 4.0, "length": 20.0 } }
  ],
  "joints": [
    { "id": "J_X", "type": "prismatic", "parent": "base", "child": "x_saddle",
      "origin_xyz": [0, 0, 80], "origin_rpy": [0, 0, 0], "axis": [1, 0, 0], "limits": [-150, 150], "home": 0 },
    { "id": "J_Y", "type": "prismatic", "parent": "x_saddle", "child": "y_table",
      "origin_xyz": [0, 0, 45], "origin_rpy": [0, 0, 0], "axis": [0, 1, 0], "limits": [-100, 100], "home": 0 },
    { "id": "J_Workhead_Fixed", "type": "fixed", "parent": "y_table", "child": "c_workhead",
      "origin_xyz": [0, 0, 95], "origin_rpy": [0, 90, 0] },
    { "id": "J_C", "type": "revolute", "parent": "c_workhead", "child": "c_spindle_er32",
      "origin_xyz": [0, 0, 60], "origin_rpy": [0, 0, 0], "axis": [0, 0, 1], "continuous": true, "home": 0 },
    { "id": "J_Col_Fixed", "type": "fixed", "parent": "base", "child": "z_column",
      "origin_xyz": [220, 0, 0], "origin_rpy": [0, 0, 0] },
    { "id": "J_Z", "type": "prismatic", "parent": "z_column", "child": "z_slide_head",
      "origin_xyz": [-50, 0, 280], "origin_rpy": [0, -15, 0], "axis": [0, 0, 1], "limits": [-120, 120], "home": 80 },
    { "id": "J_Wheel_Mount", "type": "fixed", "parent": "z_slide_head", "child": "grinding_wheel",
      "origin_xyz": [-65, 0, -40], "origin_rpy": [0, 90, 0] },
    { "id": "J_Setter_Mount", "type": "fixed", "parent": "z_slide_head", "child": "tool_setter",
      "origin_xyz": [-40, -85, -55], "origin_rpy": [0, 0, 0] }
  ],
  "axis_mapping": { "X": "J_X", "Y": "J_Y", "Z": "J_Z", "C": "J_C" },
  "mounts": {
    "workpiece": { "parent_link": "c_spindle_er32", "origin_xyz": [0, 0, 27.5], "origin_rpy": [0, 0, 0] },
    "active_tool": { "parent_link": "grinding_wheel", "origin_xyz": [0, 0, 0], "origin_rpy": [0, 0, 0] }
  },
  "virtual_sensors": [
    { "id": "LTC0_TOOL_SETTER", "type": "contact_probe", "sensor_link": "tool_setter",
      "target_group": "workpiece", "plc_input": "IN20", "overtravel_limit_mm": 1.5 }
  ],
  "collision_rules": {
    "default": "FATAL_CRASH",
    "ignore_adjacent": true,
    "pairs": [
      { "a": "grinding_wheel", "b": "WORKPIECE_STOCK", "policy": "PROCESS_CONTACT_WHEN_SPINDLE_ON" },
      { "a": "tool_setter", "b": "WORKPIECE_STOCK", "policy": "PROBE_CONTACT_WHEN_ARMED" }
    ]
  }
}
```
> [!TIP]
> Nhìn vào file `machine.json` trên: muốn thử phương án **nâng máy mài từ 4 trục lên 5 trục (`X-Y-Z-B-C`)**, bạn chỉ cần chèn thêm đúng **1 phần tử `J_B` (`type: "revolute"`)** vào giữa `y_table` và `c_workhead` — không phải viết lại 1 dòng code nào của phần mềm! Tương tự, với máy cắt ống 2 mâm cặp, chỉ cần khai báo `"mimic": { "joint": "J_A1", "multiplier": 1.0, "offset": 0.0 }` cho khớp `J_A2`.

---

### 3.2. Phân hệ 2 — Lõi Động Học Đa Nhánh, Va Chạm `BVH` & Cảm Biến Ảo (`Headless Core`)

1. **Bộ giải Cây Động Học Tổng Quát (`KinematicTreeSolver`):**
   - Duyệt cây theo thứ tự tô-pô (`Topological Sort` từ `base` ra các lá) trong `< 20 µs`:
     $$^{\text{World}}\mathbf{T}_{k}(\mathbf{q}) = \,^{\text{World}}\mathbf{T}_{\text{parent}(k)}(\mathbf{q}) \cdot \mathbf{T}_{\text{origin},k} \cdot \mathbf{T}_{\text{motion},k}(q_k)$$
   - Cung cấp hàm truy vấn chuẩn hóa cho mọi plugin gia công — **Ma trận vị trí công cụ trong hệ quy chiếu gắn chặt với phôi**:
     $$^{\text{Work}}\mathbf{T}_{\text{Tool}}(\mathbf{q}) = \left(^{\text{World}}\mathbf{T}_{\text{Work}}(\mathbf{q})\right)^{-1} \,^{\text{World}}\mathbf{T}_{\text{Tool}}(\mathbf{q})$$
   - *(Nhờ biến đổi về $^{\text{Work}}\mathbf{T}_{\text{Tool}}$, dù trên máy thật phôi quay `C` + chạy `XY` còn đá chạy `Z`, thì trong không gian phôi nó quy về bài toán duy nhất: **phôi đứng yên tại gốc `(0,0,0)` còn viên đá bay xoắn ốc xung quanh đầu dao để cắt gọt**!).*

2. **Bộ Kiểm tra Va chạm & Khoảng hở (`CollisionEngine` trên nền `python-fcl` / `coal`):**
   - Tạo sẵn cây bao hình `OBB` cho mọi lưới `.STL` lúc nạp máy.
   - Mỗi bước thời gian, chỉ cập nhật ma trận quay-tịnh tiến 4×4 và kiểm tra theo `collision_rules`:
     - Nếu cặp `FATAL_CRASH` giao nhau (vd: `grinding_wheel` quệt vào `c_spindle_er32`, hoặc `grinding_wheel` đâm vào `WORKPIECE_STOCK` khi `spindle_on == FALSE` hoặc `is_rapid == TRUE`): lập tức phát cờ `CRASH_DETECTED`, ghi lại tọa độ điểm va chạm và tên 2 chi tiết.
     - Tính **khoảng cách ngắn nhất (`Signed / Minimum Distance`, mm)** cho danh sách cặp giám sát nhạy cảm (`Watchlist`: *Đá mài ↔ Đai ốc ER32*, *Đầu dao ↔ Setter*) để vẽ đồ thị an toàn trên Timeline.

3. **Bộ Giả lập Cảm biến Chạm Chính xác Micromet (`VirtualSensorEngine`):**
   - Nếu ở bước $t_{k-1}$ khoảng cách $d(t_{k-1}) > 0$ và ở bước $t_k$ phát hiện $d(t_k) \le 0$ (chạm `tool_setter`): Engine tự động thực hiện **8 vòng chia đôi nhị phân (`Binary Sub-step Bisection`)** trên đoạn $[\mathbf{q}(t_{k-1}), \mathbf{q}(t_k)]$ để tìm chính xác thời điểm chạm $t^*$ và **tọa độ chốt `Latch Position` $\mathbf{q}(t^*)$ với sai số `< 0.1 µm`**!
   - Đồng thời kiểm tra nếu hành trình trượt dừng vượt quá `overtravel_limit_mm` (`1.5 mm`) của cảm biến $\to$ báo lỗi **`SETTER_OVERTRAVEL_BROKEN`** giống hệt ngoài đời thực!

---

### 3.3. Phân hệ 3 — Hợp Đồng Plugin Công Nghệ Gia Công (`IProcessPlugin`)
Mỗi công nghệ là một class Python độc lập kế thừa giao diện tối giản `IProcessPlugin`:

```python
class IProcessPlugin(Protocol):
    def initialize_workpiece(self, stock_params: dict) -> MeshData: ...
    def step_process(
        self,
        t_work_tool_prev: np.ndarray,   # 4x4 float64
        t_work_tool_curr: np.ndarray,   # 4x4 float64
        process_io: dict                # vd: {"spindle_on": True, "is_rapid": False}
    ) -> Optional[ProcessStepOutput]: ...
    def inspect_result(self, query: dict) -> dict: ...
```

| Plugin Công nghệ | Thư viện lõi sử dụng | Chức năng mô phỏng & Đo kiểm chuyên sâu |
|---|---|---|
| **`GrindingSubtractivePlugin`** *(Ưu tiên làm đầu tiên)* | **`manifold3d`** (`elalish/manifold`) + `numpy` | Khởi tạo phôi trụ hợp kim (hoặc phôi dao đã có rãnh xoắn `.stl`). Khi đá đang ăn dao, chia nhỏ cung quét thành các bước vi phân, dựng khối bao hình đá mài và trừ Boolean 3D `Stock = Stock - WheelSwept`. Cung cấp hàm **Cắt tiết diện phẳng & Đo pháp tuyến tự động** trả về góc `Primary Clearance (°)`, `Secondary Clearance (°)`, `Land Width (mm)` và kiểm tra cắt lẹm! |
| **`LaserTubePlugin`** | `trimesh` / `embree` raycast | Chiếu tia Laser dọc trục mỏ cắt lên lưới ống tròn/ống hộp đang xoay `A1`, vẽ đường mạch cắt *kerf*, kiểm tra xuyên thủng thành ống đối diện và xuất giá trị chiều cao điện dung giả lập (`0.001 mm`) gửi về kênh `ENC5` của PLC |
| **`ArcWelding3P2RPlugin`** | Swept tube mesh generator | Sinh lưới con lươn mối hàn 3D dọc đường đi `TCP` khi `DO_ArcStart = TRUE` (bề rộng mối hàn tỉ lệ với biên độ lắc `Weave` và nghịch đảo tốc độ `v_tcp`), hiển thị nón góc nghiêng mỏ và cảnh báo xoắn cáp trục `R` (`±270°`) |
| **`SprayPainting3P2RPlugin`** | Elliptical cone raycast + Vertex accumulation | Tích lũy chiều dày màng sơn $\Delta h_v$ (µm) lên từng đỉnh lưới sản phẩm theo khoảng cách bép súng, góc tới và tốc độ lướt tay; trả mảng màu Heatmap để phát hiện vùng thiếu sơn hoặc chảy sơn |

---

### 3.4. Phân hệ 4 — Bộ Nguồn Chuyển Động & Cầu Nối `SMC606-IEC` (`IMotionDriver`)
Đảm bảo máy ảo chạy được ở **cả 3 giai đoạn phát triển của một dự án máy**:
1. **Khi mới thiết kế cơ khí (chưa có code CAM lẫn PLC):** Dùng `ManualJogDriver` kéo thanh trượt từng trục trên giao diện để kiểm tra hành trình, góc nhìn, vị trí gá `Tool Setter` và sửa trực tiếp `machine.json`.
2. **Khi phát triển thuật toán sinh quỹ đạo (Python/C++ CAM):** Dùng `TrajectoryPlayerDriver` nạp trực tiếp danh sách điểm từ `GrindPlanner` (hoặc chạy `HeadlessBatchRunner` trong `pytest` để kiểm chứng tự động thuật toán mài mặt đầu!).
3. **Khi viết và nghiệm thu chương trình PLC + HMI (`SMC606-IEC`):** Dùng `SMC606_LiveBridgeDriver`:
   - Đọc tọa độ xung/vị trí thực 6 trục từ `SMC606-IEC` (chạy trên **SMC IEC Studio SoftPLC Simulation** hoặc **bo thật trên bàn bench**) qua `Modbus TCP` / `Raw TCP` ở tốc độ `50 Hz`.
   - Gửi ngược trạng thái `VirtualSensorEngine` (`IN20_Probe`, `EL+`, `EL-`) về vùng nhớ test của PLC để chạy trọn vẹn chu trình 10 bước *Home → Căn C0 → Probe Setter → Mài 4 lưỡi → Retract* như máy thật!

---

### 3.5. Phân hệ 5 — Giao Diện 3D Studio & Giao Thức Đồng Bộ `60 Hz`
- **Công nghệ Frontend:** `Vite + React + TypeScript + @react-three/fiber + @react-three/drei + three-mesh-bvh + Zustand` (gọn nhẹ, mở tức thì trên trình duyệt Chrome/Edge hoặc đóng gói file `.exe` ~15 MB qua `Tauri v2`).
- **Giao thức `REST + WebSocket` tối ưu hiệu năng:**
  - **Lúc mở máy (`REST GET /api/machines/{id}`):** Tải `machine.json` và tải 1 lần duy nhất các file `.glb` tĩnh vào bộ nhớ GPU của `Three.js`.
  - **Trong khi chạy (`WebSocket 60 Hz`):** Backend **KHÔNG gửi lại lưới 3D của máy**, mà chỉ gửi gói trạng thái cực nhẹ (`< 512 bytes/frame`) gồm: giá trị các khớp `q[0..N]`, danh sách cặp đang va chạm, khoảng cách `min_clearance_mm`, trạng thái I/O (`Spindle`, `Probe`, `Laser/Arc`). `Three.js` cập nhật trực tiếp cây Scene Graph trên GPU đạt cứng `60–120 FPS`!
  - **Cập nhật phôi cắt gọt (`Incremental Workpiece Mesh Stream`):** Chỉ khi `GrindingSubtractivePlugin` có cắt vào phôi dao, Backend mới đẩy mảng nhị phân `Float32Array (vertices + normals)` + `Uint32Array (indices)` của riêng con dao phay sang `Three.js` (`10–20 Hz`) để cập nhật hình dáng đầu dao đang được mài sắc dần theo thời gian thực!

---

## 4. Lộ Trình Chia Nhỏ Thành Các Sub-Projects Độc Lập (`Phased Roadmap`)

Theo nguyên tắc thiết kế tinh gọn (*YAGNI* — không xây dựng cùng lúc tất cả plugin khi chưa hoàn chỉnh máy đầu tiên), nền tảng được chia làm **4 Sub-Project nối tiếp nhau**, mỗi Sub-Project đều tạo ra sản phẩm chạy được ngay:

| Sub-Project | Tên gọi & Phạm vi đóng gói | Đầu ra nghiệm thu cụ thể (`Deliverables & Success Criteria`) |
|---|---|---|
| **Sub-Project 1 *(Làm ngay đầu tiên)*** | **`Core Platform + Máy Mài Ảo MR-AE20 (4 trục & 5 trục)`** | • Chuẩn `machine.json v1.0` + Bộ sinh hình khối/đá mài tham số (`1A1`, `12V9`, `11V9`) & nạp `.STL/.GLB`<br>• Lõi Python Headless (`KinematicTree` + `python-fcl Collision/Clearance` + `Virtual Probe Bisection`)<br>• Giao diện `React + Three.js` xem máy 3D, kéo Jog, chạy Timeline chu trình mài + báo đỏ va chạm + đo khoảng hở `Đá ↔ Collet ER32` |
| **Sub-Project 2** | **`Plugin Cắt Gọt Mài Dao 3D & Đo Kiểm Hình Học Lưỡi Cắt`** | • Tích hợp `manifold3d` trừ khối Boolean phôi dao hợp kim theo đường chạy thực<br>• Công cụ cắt mặt phẳng 2D & đo tự động góc `Primary Clearance`, `Secondary Clearance`, `Land Width` để xác thực toán học cho repo `Grinding_control` |
| **Sub-Project 3** | **`Visual Machine Builder & Cầu Nối Live SMC606-IEC (SIL/HIL)`** | • Thêm chế độ kéo `3D Gizmo` lắp/chỉnh máy trực quan lưu ra `machine.json` + nhập/xuất `URDF`<br>• Tích hợp `SMC606_LiveBridgeDriver` đồng bộ thời gian thực với SMC IEC Studio / bo `SMC606-IEC` |
| **Sub-Project 4** | **`Gói Mở Rộng Đa Máy (Laser Ống, Hàn 3P2R & Phun Sơn 3P2R)`** | • Dựng gói máy `laser_tube`, `welder_3p2r`, `painter_3p2r` trên cùng nền tảng + bổ sung các plugin tia cắt, đắp mối hàn và bản đồ nhiệt độ dày màng sơn |

---

## 5. Tổ Chức Thư Mục Đề Xuất Cho Dự Án Độc Lập

Dự án được đặt tại thư mục tách biệt `Grinding_control/machine_sim_studio/` ngay trong workspace hiện hành (dễ dàng chia sẻ dữ liệu kiểm thử với `Grinding_control` và sẵn sàng tách thành repository độc lập bất kỳ lúc nào), mỗi file chỉ đảm nhận một trách nhiệm duy nhất:

```text
Grinding_control/machine_sim_studio/
├── machines/                         # Thư viện các cỗ máy (dữ liệu thuần, không chứa code!)
│   ├── mr_ae20_4axis_grinder/        # Pilot #1a: Máy mài 4 trục MR-AE20 (XY+C / Z)
│   └── custom_5axis_xyzbc_grinder/   # Pilot #1b: Bản 5 trục thêm bàn xoay B trên SMC606-IEC
├── backend/                          # Lõi Python / C++17 Headless Engine
│   ├── core/
│   │   ├── manifest_schema.py        # Pydantic validator cho machine.json v1.0 & URDF importer
│   │   ├── geometry_builder.py       # Nạp STL/GLB & sinh khối hộp/trụ/đá xoay tròn (revolved profile)
│   │   ├── kinematic_tree.py         # Giải FK đa nhánh, khớp mimic & ma trận tương đối Work-Tool
│   │   ├── collision_engine.py       # Cây BVH python-fcl, ma trận luật va chạm & đo khoảng hở min
│   │   └── virtual_sensors.py        # Cảm biến chạm ảo có chia đôi nhị phân < 0.1 um & kiểm tra quá hành trình
│   ├── plugins/
│   │   ├── base_plugin.py            # Giao diện chuẩn IProcessPlugin
│   │   └── grinding_subtractive.py   # Cắt Boolean manifold3d & đo góc mặt thoát dao phay
│   ├── drivers/
│   │   ├── manual_jog.py
│   │   ├── trajectory_player.py
│   │   └── smc606_bridge.py          # Đồng bộ Modbus TCP / Raw TCP với SMC606-IEC
│   └── server/
│       └── app.py                    # FastAPI REST + 60 Hz Binary/JSON WebSocket
├── frontend/                         # Giao diện 3D Studio (Vite + React + TypeScript + Three.js)
│   └── src/
│       ├── components/viewport/      # SceneGraphRenderer, CollisionHighlighter, AxisTriads, CrossSectionView
│       ├── components/panels/        # JogPanel, ClearanceChart, VirtualIOPanel, MetrologyPanel
│       └── store/                    # Zustand state nhận luồng WebSocket 60 Hz
└── tests/                            # Kiểm thử tự động Headless (FK, Va chạm, Probe Latch, Boolean Mài)
```

---

## 6. Ba Quyết Định Thiết Kế Đã Chốt Rõ Tránh Nhập Nhằng (`Design Decisions`)

1. **Định dạng lưới chuẩn truyền sang Frontend là `.GLB` (glTF nhị phân) kết hợp `.STL` đầu vào:**
   - Người dùng có thể bỏ thẳng file `.STL` xuất từ SolidWorks/FreeCAD vào thư mục `meshes/`, Backend tự đọc `.STL` cho `python-fcl` kiểm tra va chạm và xuất luồng nhị phân đồng nhất sang `Three.js` để tránh lệch đơn vị `inch/m/mm` hay lật pháp tuyến mặt.
2. **Xử lý biến đổi cắt phôi trong Hệ quy chiếu Phôi (`Workpiece Local Frame`):**
   - Mọi phép cắt Boolean trong `GrindingSubtractivePlugin` đều thực hiện trong hệ tọa độ gắn chặt với cổ kẹp `workpiece` (nơi con dao đứng yên tuyệt đối, còn viên đá di chuyển theo $^{\text{Work}}\mathbf{T}_{\text{Wheel}}$) để tránh tích lũy sai số làm mờ cạnh cắt khi trục `C` xoay nhiều vòng.
3. **Chính sách Dừng khi Va chạm (`Crash Policy`):**
   - Ở chế độ `TrajectoryPlayer`, mặc định bật **`Stop on First Fatal Crash`** để đóng băng ngay khung hình va chạm cho kỹ sư xoay camera soi điểm chạm; ở chế độ `HeadlessBatchRunner`, ghi nhận toàn bộ danh sách các đoạn vi phạm để báo cáo đầy đủ trong 1 lần chạy.
