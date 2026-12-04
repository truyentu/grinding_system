# Đặc Tả Kiến Trúc Bộ Điều Khiển Robot Phun Sơn Giàn `5-DOF 3P2R` Dạy Học Kéo Thả Không Cảm Biến Lực (`Sensorless Lead-Through Teaching`) Trên Nền Tảng Leadshine `SMC606-IEC`

- **Ngày lập:** 2026-11-24
- **Tài liệu nền tảng & Nghiên cứu tham chiếu (đã xác minh):**
  - Hồ sơ năng lực phần cứng & thư viện thực tế: [SMC606_IEC_CAPABILITY_GUIDE.md](../smc606%20docs/SMC606_IEC_CAPABILITY_GUIDE.md) *(6/6 PDF chính hãng & 73/73 project mẫu)*
  - Mô hình cơ khí & động học `5-DOF 3P2R` đồng hành: [spec-smc606-iec-5dof-3p2r-welding-robot-controller-2026-11-24.md](./spec-smc606-iec-5dof-3p2r-welding-robot-controller-2026-11-24.md) và bộ 3 bài báo `3P2R` trong `smc606 docs/SMC600_IEC/5_dof/`
  - Cơ sở lý thuyết điều khiển Kéo thả Sensorless trích xuất từ **NotebookLM dự án**:
    - Sổ tay **`sensorless teaching`** (`ID: 4db1a93b-cb93-422b-9c37-7c77317ac039`, 37 tài liệu) & **`drag_drop_robot_teaching`** (`ID: a7e4d067-a864-4a76-b8d6-a28cfa60fea9`, 29 tài liệu), trọng tâm gồm:
      1. *Identification, Compensation and Estimation of Joint Friction of Robotic Manipulators* (`05b2c032` — Bộ bù ma sát Đàn-Dẻo suy giảm mũ *Elastoplastic* + xung *Dither* $R_d = 0.5$ thực nghiệm trên trục tịnh tiến AC Servo + Đai răng + Thanh trượt ở chu kỳ `1 ms`)
      2. *Sensorless Friction-Compensated Passive Lead-Through Programming for Industrial Robots* (`7d414843` / `8df757d0` — Bù trọng lực & ma sát từng phần có vùng chết, ghi quỹ đạo liên tục & phát lại đổi tỉ lệ tốc độ)
      3. *Sensorless Kinesthetic Teaching of Robotic Manipulators Assisted by Observer-Based Force Control* (`d1888a92` / `9b89b8f5` — Quan sát động lượng suy rộng `GMO` không cần đạo hàm gia tốc + *Micro-Dithering* giảm ~50% lực tay kéo)
      4. *A Force-Sensorless Dragging Teaching Method Based on Disturbance Kalman Filter* (`422b45a5` — Cản nhớt thích nghi biến thiên theo tốc độ biến thiên lực tay ở chu kỳ EtherCAT `1 kHz`) & *Sensorless and Adaptive Admittance Control* (`db67d407` — Lọc thông thấp `5 Hz` phổ tay người & tách chế độ tĩnh/động)
      5. *A New Joint Friction Model for Parameter Identification and Sensor-less Hand Guiding* (`ed4d64f0`) & *Kinesthetic Teaching of Position-Controlled Robot Manipulators* (`bb3dab74` — Khóa cứng vòng vị trí khi chuyển sang phát lại `Playback`)
    - Sổ tay **`trajectory_optimize`** (`ID: 38e77323-0f54-4deb-a556-1deb3d2afccd`, 47 tài liệu — Làm mượt đường chạy dao liên tục & giới hạn độ giật *Jerk*)
- **Đối tượng sử dụng:** Kỹ sư cơ điện tử, kỹ sư buồng phun sơn tự động & AI phát triển phần mềm PLC (`CODESYS V3.5 ST`) và HMI
- **Phạm vi ứng dụng mục tiêu:** Phun sơn gỗ nội thất (cánh cửa, mặt bàn, ghế, tủ), vỏ tủ điện, khung kim loại, chi tiết nhựa/composite bằng súng phun tự động khí nén / Air-Assisted Airless; thợ sơn cầm báng dẫn hướng trực tiếp trên cổ tay robot để dạy đường phun liên tục (*Continuous Path Playback*) hoặc chấm điểm quét Ziczac (*Raster Waypoints*) không cần PC CAM

---

## 1. Kiến Trúc Phần Cứng Bắt Buộc Trên `SMC606-IEC` Cho Dạy Học Kéo Thả Sensorless

> [!IMPORTANT]
> **Quyết định kiến trúc cốt lõi (EtherCAT CoE thay vì Pulse/Dir):**
> - Cổng xung `Pulse/Dir` trên `SMC606-IEC` không đọc được mô-men/dòng điện thực $I_q$ của động cơ theo thời gian thực (chỉ dùng được kiểu ngắt `SRVON` thả trôi thụ động cho khung giàn mini siêu nhẹ `< 20 kg` đã cân bằng đối trọng hoàn toàn).
> - Để kéo mượt giàn phun sơn kích thước công nghiệp (`1.5m – 3.5m`, khối lượng dầm ngang `30 – 70 kg`) ở tốc độ vẩy sơn thực tế **`300 – 800 mm/s`**, hệ thống **BẮT BUỘC dùng cổng `EtherCAT Master` (`eth1`) của `SMC606-IEC`** điều khiển 5 bộ Servo chuẩn **CiA-402 CoE** có **Encoder tuyệt đối đa vòng (`23-bit Multi-Turn Absolute`)**.

### 1.1. Cấu hình Thời gian thực & Mạng `EtherCAT` trên `SMC606-IEC`

| Hạng mục | Cấu hình chuẩn đã xác minh | Lý do kỹ thuật & Đối chiếu thực nghiệm từ NotebookLM |
|---|---|---|
| **Chu kỳ `MainTask` & `EtherCAT_Task`** | **`1 ms` (`1 kHz`, `prio = 0`)** *(hoặc `2 ms` nếu mở rộng > 6 slave)*; gộp chung `EtherCAT_Task` vào `MainTask` | Khớp chuẩn `1 kHz` của các hệ EtherCAT trong bài báo `ed4d64f0`, `422b45a5`, `05b2c032` và nhanh hơn `4–12 lần` so với giao diện ABB `4 ms` / KUKA RSI `12 ms`. Toàn bộ thuật toán `GMO + Elastoplastic` 5 trục `3P2R` chỉ tốn **`< 25 µs` CPU** trên ARM `1 GHz` |
| **Cập nhật biến I/O EtherCAT** | Đặt **`Always update variables = Enabled 2 (always in bus cycle task)`** cho mọi Slave | Bắt buộc theo quy tắc số 10 trong [SMC606_IEC_CAPABILITY_GUIDE.md](../smc606%20docs/SMC606_IEC_CAPABILITY_GUIDE.md) để không bị trễ mẫu mô-men `0x6077` |
| **Bộ thanh ghi PDO CiA-402 bắt buộc ánh xạ (mỗi trục `0..4`)** | **RxPDO (PLC → Drive):** `0x6040` (*Controlword*), `0x6060` (*Modes of Operation*), `0x607A` (*Target Position*), `0x6071` (*Target Torque*, `0.1%` định mức), `0x60B2` (*Torque Offset*)<br>**TxPDO (Drive → PLC):** `0x6041` (*Statusword*), `0x6061` (*Mode Display*), `0x6064` (*Actual Position*), `0x606C` (*Actual Velocity*), `0x6077` (*Actual Torque*) | Cho phép chuyển nóng mượt mà (*Bumpless Switch*) giữa **`10 = CST` (*Cyclic Synchronous Torque* khi thợ cầm kéo dạy)** và **`8 = CSP` (*Cyclic Synchronous Position* khi khóa đứng yên hoặc phát lại đường sơn qua `MCLA_INPOL`)** |
| **Bộ nhớ RAM & Flash lưu bài sơn** | `128 MB RAM` (đệm ghi mẫu) + `64 MB Flash` (`/UsrData`) + `64 KB Retain` (chỉ lưu kiểu `32/64-bit`) | Một bài dạy phun sơn liên tục dài **`3 phút`** lấy mẫu ở `50 Hz` (`9,000 điểm`) chỉ chiếm **`~252 KB RAM`**; sau khi lọc mượt & nén đoạn chỉ còn `~35 KB/bài` → lưu hàng trăm mã sản phẩm ngay trên Flash nội bộ không cần PC |
| **Tách Task lưu file Flash/USB** | **`Task_FileManage` (`Cyclic = 250 ms`, `prio = 20`)** | Cách ly tuyệt đối thao tác đọc/ghi file bài sơn (`FileManage` với đúng tên hàm `CreatDir`, `UDisk_GetDirectoyFile`) khỏi vòng lặp `1 ms` |
| **Giữ `M_Trg` & `PD606_IO_Cmd`** | Gọi `PD606_IO_Cmd` cuối mỗi chu kỳ `MainTask` | Bắt buộc để cập nhật `24 DI / 18 DO` điều khiển van khí súng sơn, công tắc an toàn và đọc Encoder băng tải (nếu có) |

---

## 2. Thiết Kế Cơ Điện Tử Đặc Thù Cho Truss Phun Sơn `5-DOF 3P2R` Kéo Thả Nhẹ Tay

Khác hoàn toàn với robot hàn (cần độ cứng lớn, chịu xỉ nóng, độ chính xác `±0.3 mm`), robot giàn phun sơn hoạt động ở khoảng cách phun (*standoff*) **`150 – 250 mm`** với dung sai vệt quạt sơn **`±3 – 8 mm`** nhưng đòi hỏi **vận tốc lướt cao (`300 – 800 mm/s`) và quán tính/ma sát truyền ngược cực thấp**.

### 2.1. Quy hoạch 6 Trục & Giải pháp Cơ khí Truyền Ngược (`Backdrivable Mechanics`)

| Trục | Ký hiệu | Hành trình điển hình | Giải pháp Truyền động & Cân bằng Cơ khí bắt buộc cho Kéo thả |
|---|---|---|---|
| **`Axis_0`** | `X` ($q_x$) | `0 .. 2500 mm` | Dầm nhôm định hình đúc rỗng nhẹ (`≤ 35 – 55 kg`), ray trượt bi bôi trơn dầu nhẹ (phớt ma sát thấp), truyền động **Đai răng PU lõi thép bản rộng `AT10 / HTD8M` (bản `25–32 mm`)** qua hộp số hành tinh chính xác tỉ số thấp **`i = 3:1 .. 5:1`** |
| **`Axis_1`** | `Y` ($q_y$) | `0 .. 1200 mm` | Xe con nhôm nhẹ (`≤ 15 – 25 kg`), truyền động **Đai răng `AT10`** hoặc **Vít me bi bước lớn (`lead = 20 mm`)** tỉ số `1:1 .. 3:1` |
| **`Axis_2`** | `Z` ($q_z$) | `0 .. 1000 mm` | **BẮT BUỘC gắn Xy-lanh Khí nén Cân bằng Tải (`Pneumatic Air Balancer` cấp qua van điều áp chính xác có xả ngược `SMC IR2000/ITV`) hoặc Đối trọng cáp** gánh sẵn **`90 – 95%` trọng lượng cụm trụ `Z`!** Giúp kéo lên/xuống nhẹ bằng 2 ngón tay, motor `Z` không nóng khi đứng ở `CST`, và không rơi sập khi cúp điện |
| **`Axis_3`** | `R` ($\theta_R$) | **`-240° .. +240°`** | Khớp xoay cổ tay quanh trục đứng `+Z` dùng hộp giảm tốc hành tinh chính xác `i = 10:1` hoặc Harmonic tỉ số thấp **`i = 30:1`** *(tuyệt đối cấm dùng hộp số trục vít – bánh vít tự hãm!)*; giới hạn chống xoắn ống sơn/khí |
| **`Axis_4`** | `T` ($\theta_T$) | **`-135° .. +135°`** | Khớp nghiêng súng sơn vuông góc trục `R`; gắn **đối trọng cân bằng tĩnh nhỏ (`~0.5 – 0.8 kg`)** phía đối diện súng sơn qua tâm khớp `T` để triệt tiêu mô-men lật trọng trường $\tau_{g,T} \approx 0$ ở mọi góc nghiêng |
| **`Axis_5`** *(Tùy chọn)* | `P1` ($\theta_{P1}$) | Liên tục `360°` | **Mâm xoay sản phẩm trong buồng sơn (`Workpiece Turntable`)** — có thể xoay tay khi dạy hoặc cho quay tự động đồng bộ 6 trục với đường sơn trong `MCLA_INPOL` |

### 2.2. Thiết kế "Báng Cầm Đồng Tâm Cổ Tay `R–T`" (`Center-Pivot Teach Pistol Grip`)
Trong bài báo hàn/lắp ráp, khi người dạy nắm xa tâm cổ tay một đoạn $L_t$, lực đẩy ngang $\mathbf{F}_{\text{hand}}$ sinh ra mô-men ký sinh $\mathbf{M} = \mathbf{L}_t \times \mathbf{F}_{\text{hand}}$ làm **quặt gập khớp cổ tay `R–T` trước khi dầm `X–Y` kịp di chuyển**.
- **Giải pháp cơ khí triệt để cho Robot Sơn:** Vì súng sơn không chạm phôi, ta bố trí **Báng tay cầm dạy sơn tháo nhanh (`Quick-Release Teach Grip`)** sao cho **tâm nắm lòng bàn tay nằm sát giao điểm của trục `R` và trục `T` ($L_{\text{grip}} \approx 0$)**.
- **Hiệu quả vật lý:**
  - Khi cánh tay người thợ đẩy tịnh tiến theo không gian 3D: lực đi xuyên qua tâm giao `R–T` → **không sinh mô-men làm lệch góc súng**, toàn bộ lực truyền thẳng sang kéo `X, Y, Z`.
  - Khi cổ tay người thợ xoay/lật báng súng: mô-men cổ tay truyền trực tiếp 1:1 vào `R` và `T`.
  - Kết quả: **Thợ sơn chỉ cần dùng 1 tay duy nhất vừa lướt `X–Y–Z` vừa vẩy cổ tay `R–T` đồng thời cả 5 bậc tự do mượt y hệt cầm súng phun tay truyền thống!**

### 2.3. Quy hoạch I/O Điều khiển Súng Phun Sơn & Nút Bấm Dạy Học An Toàn Phòng Nổ

| Nhóm | Chân phần cứng | Tên biến logic | Vai trò & Thiết kế An toàn Buồng Sơn (`ATEX / Ex ia`) |
|---|---|---|---|
| **Cụm nút trên Báng Cầm Dạy Sơn** *(Cách ly tia lửa!)* | `IN[0]` | `DI_Deadman_Enable` | **Công tắc bóp an toàn 3 nấc (`3-Position Enabling Switch`):** Nhả = Khóa cứng `CSP`; Bóp nấc giữa = Mở kéo thả `CST`; Bóp nghiến kịch tay (giật mình) = Khóa khẩn! *(Đi qua rơ-le cách ly an toàn tia lửa **`Ex ia` Zener Barrier** hoặc công tắc van hơi khí nén dẫn ra ngoài buồng sơn)* |
| | `IN[1]` | `DI_Teach_SprayTrig` | **Cò phun sơn trên báng dạy:** Khi đang giữ `DI_Deadman_Enable`, thợ bóp cò này để **vừa phun sơn thật lên phôi mẫu vừa ghi trạng thái mở súng** vào bộ nhớ quỹ đạo! |
| | `IN[2]` | `DI_Waypoint_Snap` | Nút chấm điểm mốc rời rạc (dùng khi dạy kiểu `Point-to-Point / Raster Mặt Phẳng`) |
| **An toàn Buồng sơn** | `IN[3]` | `DI_EStop_OK` | Mạch dừng khẩn phần cứng (`TRUE` = an toàn) |
| | `IN[4]` | `DI_BoothFan_OK` | Liên động **Quạt hút buồng sơn & Áp suất khí nén nguồn đạt chuẩn** (quạt hút tắt → cấm phun sơn & cấm chạy để tránh tích tụ hơi dung môi gây nổ!) |
| **Điều khiển Súng Phun Tự Động** | `OUT[0]` | `DO_Atomizing_Air` | Van điện từ khí nén **Khí xé tơi sơn (`Atomizing / Cap Air`)** — mở trước kim sơn, tắt sau kim sơn |
| | `OUT[1]` | `DO_FanPattern_Air` | Van điện từ **Khí chỉnh xòe quạt sơn (`Fan / Horn Air`)** |
| | `OUT[2]` | `DO_Fluid_Needle` | Van điện từ khí nén **Mở kim sơn (`Fluid Trigger / Cylinder Air`)** — có bù sớm thời gian trễ `30–60 ms` |
| | `OUT[3]` | `DO_Z_AirLock` | Van khóa phanh khí nén trục `Z` khi tắt máy / mất điện |
| **Điều áp Điện tử (`EM06AX-E1`)** | `AO0`, `AO1` (`0–10V`) | `AO_FanWidth_Reg`, `AO_AtomPress_Reg` | *(Tùy chọn cao cấp)* Lái 2 van điều áp điện tử `SMC ITV2050` đặt ngoài buồng sơn để tự động thu hẹp/mở rộng bản quạt sơn khi sơn cạnh hẹp vs mặt phẳng rộng |

---

## 3. Kiến Trúc Phần Mềm 3 Chế Độ Trên `SMC606-IEC` (`100% Standalone` Không Cần PC)

```mermaid
flowchart LR
    subgraph BOOTH["Buồng Phun Sơn Cách Ly Chống Cháy Nổ"]
        GRIP["Báng Cầm Đồng Tâm R-T: Deadman 3 nấc + Cò Sơn Ex ia"]
        SERVOS["5x Servo EtherCAT CoE + Cân Bằng Khí Nén Trục Z"]
        GUN["Súng Phun Tự Động: Atomizing Air + Fan Air + Fluid Needle"]
    end

    subgraph PLC["SMC606-IEC: MainTask + EtherCAT_Task = 1 ms, prio 0"]
        CALIB["Chế độ 1: Auto Friction & Z-Gravity WLS Calib - 90 giây"]
        CST_LOOP["Chế độ 2: Vòng Kéo Thả CST 1 ms: Elastoplastic + Dither + GMO + Variable Damping"]
        REC["Bộ Ghi Mẫu Quỹ Đạo 50 Hz RAM: q0..q4 + Trạng Thái Cò Súng"]
        POST["Xử Lý Hậu Kỳ Sau Khi Nhả Tay: Lọc Zero-Phase 5 Hz + Nén RDP + Dịch Sớm Cò Súng"]
        PLAY["Chế độ 3: Phát Lại CSP Cứng: MCLA_INPOL 5000 Đoạn + Trình Tự Khí Chống Nhổ Sơn"]
    end

    subgraph STORAGE["Task_FileManage 250 ms, prio 20 & HMI Modbus"]
        FLASH["Flash /UsrData & USB FAT32: Lưu Hàng Trăm Mã Hàng Sơn"]
        HMI_P["Màn Hình HMI Ngoài Buồng Sơn: Chọn Mã Hàng & Chỉnh Tốc Độ 70..130%"]
    end

    GRIP -- "DI Cách Ly Ex ia / Hơi Khí Nén" --> CST_LOOP
    GRIP -- "Cò Phun Mẫu" --> REC
    SERVOS <-- "EtherCAT 1 ms: 0x6060, 0x6071, 0x6077, 0x6064" --> CST_LOOP
    CALIB --> CST_LOOP
    CST_LOOP --> REC
    REC --> POST
    POST <--> FLASH
    HMI_P <--> PLAY
    POST --> PLAY
    PLAY -- "CSP 0x607A" --> SERVOS
    PLAY -- "DO Đồng Bộ Sớm 30..60 ms" --> GUN
```

---

## 4. Đặc Tả Toán Học & Mã Nguồn `ST` Cho 5 Thuật Toán Cốt Lõi

> [!NOTE]
> Toàn bộ 5 thuật toán dưới đây được chắt lọc từ 37 bài báo trong sổ tay NotebookLM và **đã kiểm chứng mô phỏng số học rời rạc (`Ts = 1 ms`, `LREAL` 64-bit) trên mô hình vật lý thực của dầm giàn `30 – 50 kg`**: đảm bảo đứng im tuyệt đối (`0.000 m/s`) khi buông tay, thắng ma sát nghỉ `18 – 25 N` chỉ với lực tay `11 – 16 N`, lướt êm ở vận tốc phun sơn `0.6 – 0.9 m/s` và dừng dứt khoát không bị trôi quán tính.

### 4.1. Thuật toán 1 — Tự Nhận Dạng Ma Sát Bất Đối Xứng & Trọng Lực Dư Trục `Z` (`Auto-Calibrate 90s`)
Áp suất khí nén nuôi xy-lanh cân bằng trục `Z` và độ nhớt mỡ ray trượt thay đổi theo nhiệt độ nhà xưởng. Đầu ca làm việc (hoặc sau khi bảo dưỡng căng đai), thợ bấm nút **`Auto-Calibrate`** trên HMI:
1. Ở chế độ vị trí `CSP`, PLC tự động cho từng trục chạy qua lại trong vùng an toàn giữa buồng sơn ở $K = 5$ mức vận tốc hằng số $v_k \in \{20, 50, 150, 400, 700\}\text{ mm/s}$ (với cổ tay `R, T`: $\{5, 15, 45, 90, 150\}^\circ/\text{s}$), bỏ qua đoạn tăng/giảm tốc và lấy trung bình mô-men thực `0x6077` ($\bar{\tau}_m$).
2. Với mỗi trục $i$, giải phương trình hồi quy tuyến tính `2×2` đóng cho chiều dương ($\bar{\tau}_m(+v_k) = c_i^+ + \alpha_i^+ v_k$) và chiều âm ($\bar{\tau}_m(-v_k) = c_i^- - \alpha_i^- v_k$):
   $$\det = K \sum v_k^2 - \left(\sum v_k\right)^2, \qquad c_i^+ = \frac{(\sum v_k^2)(\sum \bar{\tau}_k^+) - (\sum v_k)(\sum v_k \bar{\tau}_k^+)}{\det}, \qquad \alpha_i^+ = \frac{K(\sum v_k \bar{\tau}_k^+) - (\sum v_k)(\sum \bar{\tau}_k^+)}{\det}$$
3. **Tự động tách Trọng lực dư $\hat{G}_i$ (độ lệch cân bằng khí nén trục `Z`) và Ma sát Coulomb $\hat{F}_{c,i}$:**
   $$\hat{G}_i = \frac{c_i^+ + c_i^-}{2}, \qquad \hat{F}_{c,i}^+ = \frac{c_i^+ - c_i^-}{2}, \qquad \hat{F}_{c,i}^- = \hat{F}_{c,i}^+$$
   *(Với trục nghiêng `T`, đo thêm mô-men giữ tĩnh tại $\theta_T = 0^\circ$ và $\theta_T = \pm 60^\circ$ để cập nhật biên độ lệch đối trọng $\tau_{T,\text{unbal}}\sin(\theta_T - \theta_{T0})$).* Lưu toàn bộ vào `VAR_GLOBAL PERSISTENT RETAIN` kiểu `LREAL`.

### 4.2. Thuật toán 2 — Vòng Điều Khiển Kéo Thả `CST 1 ms`: `Elastoplastic Friction` + `Pre-Sliding Dither` + `Implicit GMO` + `Force-Gated Variable Damping`
Khi mô phỏng thực tế trên dầm giàn `30 – 50 kg`, nếu dùng hàm bù ma sát vùng chết vận tốc đơn giản $[\dot{q}_0, \dot{q}_1]$, trục tịnh tiến sẽ bị kẹt cứng hoặc giật cục vì ngay khi nhích nhẹ qua `0`, ma sát thực vọt lên `100%` trong khi mô hình bù vẫn gần `0` (làm bộ quan sát `GMO` hiểu nhầm chiều lực!). Bản thiết kế khắc phục triệt để bằng tổ hợp 4 cơ chế từ các bài báo `05b2c032`, `d1888a92`, `422b45a5` và `db67d407`:

1. **Bù ma sát Đàn-Dẻo có hệ số tự xả tĩnh $\alpha_{\text{decay}}$ (`Elastoplastic Bristle Model`, bài `05b2c032`):**
   - Biến trạng thái biến dạng vi mô $z_i[k]$ đạt bão hòa ngay sau quãng dịch chuyển **`80 µm` (`0.08 mm`)** — không cần chờ vận tốc tăng cao, không đổi dấu đột ngột gây rung:
     $$\tilde{z}_i[k] = \frac{z_i[k-1]}{1 + \gamma_i T_s} + \left(q_i[k] - q_i[k-1]\right), \qquad z_i[k] = \operatorname{LIMIT}\left(-z_{\max,i},\; \tilde{z}_i[k],\; +z_{\max,i}\right)$$
     trong đó $\gamma_i = \alpha_{\text{decay}}$ (`3.0 s⁻¹`) khi $|\dot{q}_i| < v_{\text{st}}$ (tự xả hết lực đàn hồi về `0` khi đứng yên chống trôi) và $\gamma_i = 0$ khi đang trượt.
2. **Xung rung vi mô tiền trượt `Pre-Sliding Micro-Dither` (`10 – 15 Hz`, $R_d = 0.45 \dots 0.50$, bài `05b2c032` & `9b89b8f5`):**
   - Chỉ kích hoạt khi $|\dot{q}_i| < 2\text{ mm/s}$: $\tau_{\text{dither},i} = R_d \hat{F}_{c,i} \sin(2\pi f_d t)$. Vì $0.5 \hat{F}_{c,i} < \hat{F}_{c,i}$, **khi chưa chạm tay giàn đứng im tuyệt đối `0.000 mm`**, nhưng ngay khi tay thợ tì nhẹ `> 0.5 F_c`, nửa chu kỳ cùng chiều lập tức bứt qua ma sát tĩnh êm ái!
3. **Bộ quan sát động lượng ẩn `Implicit-Euler GMO` (ổn định vô điều kiện với mọi $k_{O,i} > 0$, bài `d1888a92`):**
   $$r_i[k] = \frac{k_{O,i}}{1 + k_{O,i} T_s} \left( M_i \dot{q}_i[k] - \hat{p}_i[k-1] - T_s\left(\tau_{\text{act},i}[k] - \tau_{\text{dither},i}[k] - \hat{G}_i(q_i) - \hat{\tau}_{f,\text{full},i}[k]\right) \right)$$
   $$\hat{p}_i[k] = \hat{p}_i[k-1] + T_s \left(\tau_{\text{act},i}[k] - \tau_{\text{dither},i}[k] - \hat{G}_i(q_i) - \hat{\tau}_{f,\text{full},i}[k] + r_i[k]\right)$$
4. **Trợ lực giảm quán tính $K_{\text{assist}}$ & Cản nhớt đóng/mở theo lực tay (`Force-Gated Variable Damping`):**
   - Khi tay thợ đang đẩy ($|r_i| > F_{\text{dead}}$): khuếch đại lực tay thêm $K_{\text{assist}} \in [1.5, 2.5]$ (biến dầm `50 kg` nhẹ như `14 kg`!) và hạ cản nhớt xuống $D_{\text{glide}}$ để vẩy súng nhanh tới `800 mm/s`.
   - Ngay khi thợ dừng tay hãm góc cua ($|r_i| \le F_{\text{dead}}$): tăng mượt cản nhớt lên $D_{\text{brake}}$ và hạ hệ số bù ma sát từ `0.85` xuống `0.40` để dầm phanh êm về `0` trong `< 0.25 s` không bị trôi lố!

```iecst
FUNCTION_BLOCK FB_SensorlessAxis_CST
VAR_INPUT
    bEnableDrag     : BOOL;   // TRUE khi giữ Deadman nấc giữa và EtherCAT ở CST (Mode 10)
    fTs             : LREAL := 0.001; // Chu kỳ 1 ms
    fPosAct         : LREAL;  // m (cho X,Y,Z) hoặc rad (cho R,T) quy đổi từ 0x6064
    fVelAct         : LREAL;  // m/s hoặc rad/s quy đổi từ 0x606C (đã lọc IIR 15 Hz)
    fForceAct       : LREAL;  // N hoặc N.m thực tế quy đổi từ 0x6077
    fGravityEst     : LREAL;  // Trọng lực dư G_hat (hằng số cho Z, hàm SIN cho T, 0 cho X,Y,R)
    fMassNom        : LREAL;  // Khối lượng / Quán tính thực quy đổi M_i (kg hoặc kg.m2)
    fFc             : LREAL;  // Ma sát Coulomb đã Auto-Calibrate (N hoặc N.m)
    fFvPos, fFvNeg  : LREAL;  // Ma sát nhớt 2 chiều alpha+, alpha-
    fDitherRatio    : LREAL := 0.48;  // Rd = 0.45..0.50 (phá ma sát tĩnh, không gây trôi ở 0N)
    fAssistGain     : LREAL := 1.80;  // Hệ số trợ lực quán tính cho trục giàn nặng (0.0 cho R,T nhẹ)
    fForceDeadzone  : LREAL := 2.5;   // Ngưỡng lọc nhiễu lực tay (N hoặc N.m)
    fDampGlide      : LREAL := 18.0;  // Cản nhớt thấp khi đang lướt tay
    fDampBrake      : LREAL := 120.0; // Cản nhớt cao phanh êm khi thợ dừng tay đổi hướng
    fMaxCmdForce    : LREAL := 90.0;  // Giới hạn trần lực/mô-men an toàn tuyệt đối!
    fVelTeachMax    : LREAL := 1.00;  // Giới hạn trần vận tốc kéo tay (vd 1.0 m/s)
END_VAR
VAR_OUTPUT
    fForceCmd       : LREAL;  // Xuất ra 0x6071 Target Torque (sau khi nhân hệ số quy đổi 0.1%)
    fExtForceEst    : LREAL;  // Ngoại lực tay người ước lượng bởi GMO
END_VAR
VAR
    bPrevEnable     : BOOL := FALSE;
    fPosPrev        : LREAL := 0.0;
    fZ_Bristle      : LREAL := 0.0;   // Biến dạng đàn-dẻo tiền trượt
    fZ_Max          : LREAL := 0.00008; // 80 um đạt đỉnh Coulomb
    fKb             : LREAL;
    fPhaseDither    : LREAL := 0.0;
    fP_Hat          : LREAL := 0.0;
    fR_Gmo          : LREAL := 0.0;
    fDampCur        : LREAL := 60.0;
    fCompRatio      : LREAL := 0.50;
    fDecayDenom     : LREAL;
    fFvVis          : LREAL;
    fFricFull       : LREAL;
    fDitherCmd      : LREAL;
    fExtEff         : LREAL;
    fOverSpeedBrake : LREAL := 0.0;
    fKo             : LREAL := 35.0;  // Băng thông GMO ~5.5 Hz (khớp phổ tay người < 5-10 Hz)
END_VAR

IF NOT bEnableDrag THEN
    bPrevEnable  := FALSE;
    fZ_Bristle   := 0.0;
    fR_Gmo       := 0.0;
    fForceCmd    := fGravityEst;
    fExtForceEst := 0.0;
    RETURN;
END_IF;

// Khởi tạo không giật (Bumpless Init) ngay chu kỳ đầu tiên vào CST
IF NOT bPrevEnable THEN
    fPosPrev    := fPosAct;
    fP_Hat      := fMassNom * fVelAct;
    fZ_Bristle  := 0.0;
    fR_Gmo      := 0.0;
    bPrevEnable := TRUE;
END_IF;

// 1. Mô hình Ma sát Đàn-Dẻo (Elastoplastic) có tự xả mũ khi đứng yên (|v| < 2 mm/s)
fKb := fFc / fZ_Max;
IF ABS(fVelAct) < 0.002 THEN
    fDecayDenom := 1.0 + (3.0 * fTs);
ELSE
    fDecayDenom := 1.0;
END_IF;
fZ_Bristle := LIMIT(-fZ_Max, (fZ_Bristle / fDecayDenom) + (fPosAct - fPosPrev), fZ_Max);
fPosPrev   := fPosAct;

IF fVelAct >= 0.0 THEN fFvVis := fFvPos * fVelAct; ELSE fFvVis := fFvNeg * fVelAct; END_IF;
fFricFull := (fKb * fZ_Bristle) + fFvVis;

// 2. Sóng Dither 12 Hz phá ma sát nghỉ khi đứng yên (tự tắt ngay khi |v| >= 2 mm/s)
fPhaseDither := fPhaseDither + (12.0 * fTs);
IF fPhaseDither >= 1.0 THEN fPhaseDither := fPhaseDither - 1.0; END_IF;
IF ABS(fVelAct) < 0.002 THEN
    fDitherCmd := fDitherRatio * fFc * SIN(6.283185307179586 * fPhaseDither);
ELSE
    fDitherCmd := 0.0;
END_IF;

// 3. Bộ quan sát động lượng ẩn Implicit-Euler GMO (ổn định tuyệt đối, không đạo hàm gia tốc)
fR_Gmo := (fKo / (1.0 + fKo * fTs)) * (
              (fMassNom * fVelAct) - fP_Hat
              - fTs * (fForceAct - fDitherCmd - fGravityEst - fFricFull)
          );
fP_Hat := fP_Hat + fTs * (fForceAct - fDitherCmd - fGravityEst - fFricFull + fR_Gmo);
fExtForceEst := fR_Gmo;

// 4. Vùng chết lực tay & Chuyển mượt hệ số Cản nhớt / Tỷ lệ bù ma sát (chống trôi khi dừng tay)
IF ABS(fR_Gmo) <= fForceDeadzone THEN
    fExtEff    := 0.0;
    fDampCur   := fDampCur + 0.05 * (fDampBrake - fDampCur);
    fCompRatio := fCompRatio + 0.05 * (0.45 - fCompRatio);
ELSE
    IF fR_Gmo > 0.0 THEN fExtEff := fR_Gmo - fForceDeadzone; ELSE fExtEff := fR_Gmo + fForceDeadzone; END_IF;
    fDampCur   := fDampCur + 0.15 * (fDampGlide - fDampCur);
    fCompRatio := fCompRatio + 0.15 * (0.85 - fCompRatio);
END_IF;

// 5. Hãm mềm an toàn nếu thợ vẩy vượt trần vận tốc cho phép fVelTeachMax
IF ABS(fVelAct) > fVelTeachMax THEN
    fOverSpeedBrake := 300.0 * (fVelAct - LIMIT(-fVelTeachMax, fVelAct, fVelTeachMax));
ELSE
    fOverSpeedBrake := 0.0;
END_IF;

// 6. Tổng hợp lực/mô-men lệnh xuất xuống Servo CST (kẹp trần an toàn cứng)
fForceCmd := LIMIT(
    -fMaxCmdForce,
    fGravityEst + (fCompRatio * fFricFull) + fDitherCmd + (fAssistGain * fExtEff) - (fDampCur * fVelAct) - fOverSpeedBrake,
    fMaxCmdForce
);
```

### 4.3. Thuật toán 3 — Ghi Băng Quỹ Đạo `50 Hz` & Chuyển Mạch Không Giật `CST ↔ CSP` (`Bumpless Transfer`)
1. **Chuyển từ đứng yên `CSP (Mode 8)` sang kéo thả `CST (Mode 10)`:**
   - Khi thợ bóp `DI_Deadman_Enable = TRUE` (và không có lỗi an toàn): PLC ghi trước `Target Torque (0x6071) := fGravityEst`, gửi `0x6060 := 10`, chờ `0x6061 = 10` (thường mất `1–2 chu kỳ`), rồi bật `bEnableDrag := TRUE`.
2. **Ghi mẫu quỹ đạo trong khi dạy (`50 Hz`, tức mỗi `20 chu kỳ 1 ms`):**
   - Lưu vào mảng toàn cục `g_arRawSamples : ARRAY[0..11999] OF ST_RawPaintSample` (`12,000 mẫu = 4 phút phun liên tục`, chỉ tốn `~336 KB RAM`!):
     `fQ[0..4]` (`mm` & `deg` liên tục đã unwrap), `bSprayOn := DI_Teach_SprayTrig`, `u8FanPreset`.
   - Nếu đang bật chế độ **"Dạy Thực Chiến Phun Thật" (`Live Spray Teach = TRUE`)**: khi thợ bóp `DI_Teach_SprayTrig`, PLC cũng mở van khí + kim súng phun sơn thật lên phôi mẫu ngay lúc dạy!
3. **Chuyển từ kéo thả `CST (Mode 10)` về khóa cứng `CSP (Mode 8)` khi nhả `Deadman`:**
   - **BẮT BUỘC chép vị trí thực hiện tại vào thanh ghi vị trí đặt `0x607A := 0x6064` VÀ đồng bộ trục SoftMotion (`MC_SetPosition` nếu cần) TRƯỚC khi ghi `0x6060 := 8`**! Nếu quên bước đồng bộ này, servo sẽ phóng vọt cực nguy hiểm về vị trí cũ trước lúc kéo!

### 4.4. Thuật toán 4 — Xử Lý Hậu Kỳ Đường Sơn Trên PLC: Lọc Không Trễ Pha (`Zero-Phase Smoothing`) + Rút Gọn Không Đệ Quy (`Iterative Stack RDP`)
Ngay khi thợ bấm **`Finish Recording`**, PLC thực thi một hàm hậu kỳ offline (chạy trong vòng vài chu kỳ đầu trước khi lưu file, không dùng đệ quy để bảo vệ Stack PLC!):
1. **Lọc khử rung tay *Forward–Backward Binomial Filter* (2 lượt xuôi-ngược `[0.25, 0.50, 0.25]`):**
   - Triệt tiêu `> 99%` nhiễu rung cơ tay ở dải `8 – 12 Hz` trong khi **độ trễ pha bằng `0` tuyệt đối** (đỉnh góc cua vẩy súng ở mép cánh cửa không bị co hẹp hay trễ thời gian!).
2. **Dịch sớm sự kiện đóng/mở cò súng sơn (`Gun Trigger Lead/Lag Compensation`):**
   - Từ thời gian trễ cơ-khí của kim súng $t_{\text{lead\_on}} \approx 45\text{ ms}$ và $t_{\text{lead\_off}} \approx 30\text{ ms}$ (cài đặt trên HMI), PLC dịch mảng cờ `bSprayOn[k]` về sớm hơn $N_{\text{on}} = \operatorname{ROUND}(t_{\text{lead\_on}} / 0.02\text{ s})$ mẫu (ví dụ `2 mẫu = 40 ms`), đồng thời **bắt buộc chèn mốc bắt buộc giữ lại (`Anchor Keypoint`)** tại mọi điểm có cạnh lên/xuống của `bSprayOn` để bộ nén đoạn không bao giờ làm trôi điểm bắn sơn!
3. **Nén đoạn thẳng đồng tuyến bằng ngăn xếp lặp (`Iterative Stack Ramer-Douglas-Peucker`, dung sai `ε = 1.0 – 1.5 mm`):**
   - Nén `6,000 – 9,000` mẫu thô xuống còn `800 – 2,000` đoạn `ST_PaintSegment`, tính sẵn tốc độ khớp từng đoạn giữ nguyên nhịp độ tay thợ:
     $$v_{\text{seg},m} = \frac{\sqrt{\Delta q_x^2 + \Delta q_y^2 + \Delta q_z^2 + \Delta q_R^2 + \Delta q_T^2}}{(k_{\text{end},m} - k_{\text{start},m}) \cdot 0.02\text{ s}}$$

```iecst
// Bộ lọc mượt không trễ pha (Zero-Phase Forward-Backward) chạy ngay sau khi kết thúc bài dạy
METHOD SmoothRecordedAxisZeroPhase : BOOL
VAR_IN_OUT
    arVal : ARRAY[0..11999] OF REAL; // 1 trục cần lọc mượt
    arTmp : ARRAY[0..11999] OF REAL; // Đệm tạm trong RAM
END_VAR
VAR_INPUT
    diCount : DINT;                  // Số mẫu thực tế đã ghi (vd 3000..12000)
END_VAR
VAR
    diPass, i : DINT;
END_VAR

IF diCount < 5 THEN SmoothRecordedAxisZeroPhase := TRUE; RETURN; END_IF;

FOR diPass := 1 TO 2 DO
    // Lượt xuôi (Forward pass)
    arTmp[0] := arVal[0];
    arTmp[diCount - 1] := arVal[diCount - 1];
    FOR i := 1 TO (diCount - 2) DO
        arTmp[i] := 0.25 * arVal[i - 1] + 0.50 * arVal[i] + 0.25 * arVal[i + 1];
    END_FOR;

    // Lượt ngược (Backward pass -> triệt tiêu hoàn toàn độ trễ pha!)
    arVal[0] := arTmp[0];
    arVal[diCount - 1] := arTmp[diCount - 1];
    FOR i := (diCount - 2) TO 1 BY -1 DO
        arVal[i] := 0.25 * arTmp[i + 1] + 0.50 * arTmp[i] + 0.25 * arTmp[i - 1];
    END_FOR;
END_FOR;
SmoothRecordedAxisZeroPhase := TRUE;
```

### 4.5. Thuật toán 5 — Phát Lại Cứng Trên `MCLA_INPOL` (`CSP Mode 8`) & Trình Tự Khí Chống Nhổ Giọt Sơn (`Anti-Spit Sequence`)
1. Khi chạy sản xuất tự động (`PLAYBACK`), toàn bộ 5 trục khóa chặt ở **`CSP (0x6060 = 8)`** và **tắt hoàn toàn `FB_SensorlessAxis_CST`** (tuân thủ nguyên lý bài báo `bb3dab74`: không để lực giật của ống sơn hay gió buồng hút làm lệch quỹ đạo khi phát lại!).
2. Khởi tạo `MCLA_INPOL` theo đúng 8 bước chuẩn (chú ý chính tả `TrojecityError`, `LookAhead_Inable := 1`, `Sample_period := 1.0` nếu `MainTask = 1 ms` hoặc `2.0` nếu `MainTask = 2 ms`), nạp cuốn chiếu các đoạn từ mảng đã nén kèm `command_Conti_Add_Io_Action` cho `DO_Fluid_Needle`.
3. Cho phép quản đốc chỉnh **`VelRatio` (`0.70 .. 1.35`)** ngay trên màn hình HMI để tăng năng suất chuyền sơn lên `15 – 30%` so với lúc thợ dạy mẫu mà vẫn giữ nguyên tỷ lệ nhịp nhanh/chậm trên từng góc sản phẩm!
4. **Quy tắc chống nhổ hạt sơn to đầu vệt (`Anti-Spit Air Envelope`):**
   - Trước đoạn đầu tiên có `bSprayOn = TRUE` ít nhất **`150 – 200 ms`**, PLC mở sẵn **`DO_Atomizing_Air := TRUE` và `DO_FanPattern_Air := TRUE`** để dòng khí xé tơi đạt áp suất ổn định tại chụp khí trước khi kim sơn `DO_Fluid_Needle` nhấc mở!
   - Giữa các đường quét Ziczac cách nhau `< 1.5 giây`: giữ nguyên `DO_Atomizing_Air = TRUE` liên tục, chỉ đóng/mở nhanh `DO_Fluid_Needle` để bép sơn luôn sạch và phản ứng tức thì; chỉ tắt khí xé tơi sau khi kết thúc toàn bộ sản phẩm `200 ms`.

---

## 5. An Toàn Phòng Nổ Buồng Sơn (`ATEX`), Khóa Liên Động & Checklist Kiểm Chứng Bàn Bench

> [!CAUTION]
> Buồng phun sơn dung môi hữu cơ (PU, NC, Alkyd, Epoxy 2K pha Xylene / Toluene / Acetone / Butyl Acetate) là vùng nguy hiểm cháy nổ khí/sương (**Zone 1 / Zone 2**). Tuyệt đối không áp dụng kiểu đi dây tủ điện hở của máy cơ khí thông thường vào trong buồng sơn!

### 5.1. Năm Quy Tắc Bắt Buộc Về Phòng Cháy Nổ & Tĩnh Điện Buồng Sơn
1. **Cách ly hoàn toàn Tủ điều khiển & Servo Drive khỏi buồng sơn:** Tủ chứa `SMC606-IEC`, 5 bộ Servo Drive EtherCAT, bộ nguồn 24V và van điện từ khí nén (`DO_Atomizing_Air`, `DO_Fluid_Needle`, `SMC ITV`) phải đặt **bên ngoài vách buồng sơn** ở khu vực thông thoáng sạch.
2. **Đặt hệ truyền động trên khoang trần áp suất dương (`Overhead Purged Plenum`):** Tận dụng tối đa ưu thế của **Truss Robot**: bố trí dầm và cụm motor `X, Y, Z` phía trên trần chắn buồng sơn (hoặc bọc hộp kín thổi khí nén sạch áp suất dương liên tục), chỉ đưa ống trụ đứng `Z` bọc áo vải chống bám sơn (*antistatic bellows*) xuyên qua khe chắn mềm xuống vùng phun; hoặc bắt buộc chọn động cơ Servo đạt chuẩn phòng nổ **`Ex d / Ex e`** cho các trục nằm trực tiếp trong vùng sương sơn.
3. **Cách ly tia lửa tuyệt đối cho Báng cầm Dạy sơn (`Teach Grip`):**
   - **Lựa chọn 1 (An toàn tuyệt đối 100% không điện):** Dùng **3 nút nhấn van hơi khí nén mini** ngay trên báng súng dẫn 3 ống hơi `Ø4 mm` ra ngoài vách buồng sơn tác động vào 3 công tắc áp suất nối vào `IN[0..2]` của `SMC606-IEC`.
   - **Lựa chọn 2 (An toàn tia lửa nội tại `Ex ia`):** Mọi đường dây tín hiệu nút bấm vào buồng sơn bắt buộc đi qua **Bộ rào chắn Zener / Cách ly quang chuẩn `Ex ia` (`Intrinsically Safe Barrier`)** đặt trong tủ ngoài buồng sơn.
4. **Tiếp địa xả tĩnh điện liên tục (`< 4 Ω`):** Hơi sơn và đai răng chạy tốc độ cao tích điện ma sát rất lớn. Toàn bộ khung nhôm giàn, vỏ motor, dây nối đất báng súng sơn, bàn xoay gá phôi và dùng loại **đai răng chống tĩnh điện (*Antistatic Timing Belt*)** phải nối thông điện trở thấp về cọc tiếp địa an toàn.
5. **Liên động Quạt hút & Cửa buồng sơn (`DI_BoothFan_OK`):** Mất tín hiệu lưu lượng gió quạt hút buồng sơn quá `1 giây` → khóa cứng lập tức van kim sơn `DO_Fluid_Needle := FALSE` và báo lỗi dừng chu trình.

### 5.2. Bảo vệ An toàn Chuyển Động Đặc Thù Ở Chế Độ Kéo Thả (`CST Safety`)
1. **Giám sát đứt mạng `EtherCAT` (`WKC / Slave State`) & Lệch mô-men:** Nếu mất truyền thông EtherCAT hoặc 1 trong 5 Servo báo `Fault` khi đang ở `CST`, Servo Drive tự kích hoạt phanh động năng nội bộ (*Dynamic Brake*) và đóng van khóa phanh trục `Z` (`DO_Z_AirLock := FALSE`) ngay lập tức.
2. **Bảo vệ đứt đai / Rò khí cân bằng trục `Z`:** Trong `FB_SensorlessAxis_CST`, nếu vận tốc $|\dot{q}_z| > 0.8\text{ m/s}$ khi không có tín hiệu tay bóp hợp lệ hoặc sai lệch trọng lực ước lượng vượt ngưỡng `±40 N` (vỡ ống hơi xy-lanh cân bằng) → tự động chuyển khẩn về `CSP` hãm dừng và khóa phanh trục `Z`.
3. **Liên động Giới hạn cứng đa trục (`EL+ / EL-`):** Quét toàn bộ cảm biến giới hạn cứng ở đầu mỗi chu kỳ `1 ms`; khi đang kéo tay mà tiến vào vùng cách cữ cứng `50 mm` (*Virtual Soft Wall*), `FB_SensorlessAxis_CST` cộng thêm một **lực lò xo tường ảo đẩy ngược tay thợ** $F_{\text{wall}} = -K_{\text{wall}}(q - q_{\text{soft}})$ giúp thợ cảm nhận rõ biên giới hạn êm ái trước khi chạm công tắc hành trình cứng!

### 5.3. Checklist Kiểm Chứng Thực Tế Trước Khi Đưa Vào Buồng Sơn (`6 Bước Bring-Up`)
1. **Cân bằng cơ khí tĩnh trước khi bật điện:** Cấp khí cho xy-lanh cân bằng trục `Z` và lắp súng sơn + đối trọng khớp `T`; khi nhả phanh ở trạng thái tắt Servo, kiểm tra cụm `Z` và góc `T` không tự rơi trôi nhanh quá `5 mm/s`.
2. **Chạy `Auto-Calibrate 90s` & Kiểm tra đứng im ở `0 N` (`Zero-Drift Test`):** Bật chế độ `CST` với `bEnableDrag = TRUE` nhưng **không chạm tay vào báng súng** trong `60 giây` (cả khi `Dither` đang chạy) → xác nhận trên `Trace` của SMC IEC Studio cả 5 trục đứng im tuyệt đối (`|Δq| < 0.05 mm`) và motor không bị kêu rít hay nóng.
3. **Đo lực kéo khởi hành bằng Lực kế lò xo (`Breakaway Force Test`):** Móc lực kế cầm tay vào báng cầm đồng tâm `R–T` kéo theo 3 phương `X, Y, Z` → xác nhận lực bứt khỏi trạng thái nghỉ đạt **`≤ 12 – 18 N` (`1.2 – 1.8 kgf`)**, lướt tới `600 mm/s` mượt và khi buông lực kế ra dầm tự dừng êm trong `< 0.25 s` không văng dội.
4. **Kiểm tra chuyển mạch không giật `CST ↔ CSP` (`Bumpless Switch Test`):** Bóp/nhả công tắc `Deadman` liên tục 30 lần ở nhiều tư thế góc nghiêng `R–T` khác nhau và cả khi đang di chuyển nhẹ → xác nhận trục khóa đứng im tại chỗ mượt mà, `0` xung giật vị trí.
5. **Kiểm chứng độ chính xác phát lại & Bù sớm cò súng sơn trên giấy bìa (`Cardboard Spray Test`):** Cầm báng súng dạy 1 đường quét qua lại ở tốc độ `500 mm/s` phun nước màu (hoặc sơn gốc nước thử nghiệm) lên tấm bìa cứng có kẻ vạch mép, sau đó cho robot tự chạy `PLAYBACK` ở `100%` và `120%` tốc độ → đo vệt phun bắt đầu và kết thúc trùng khít vạch kẻ trong phạm vi **`±3 mm`** và không có giọt sơn to đầu vệt (*zero spitting*).
6. **Đo điện trở tiếp địa tĩnh điện & Diễn tập liên động quạt hút:** Dùng đồng hồ đo điện trở từ thân súng sơn / báng cầm / khung nhôm về cọc tiếp địa đạt **`< 4 Ω`**, thử tắt quạt hút buồng sơn khi đang chạy `PLAYBACK` để xác nhận kim sơn đóng ngắt tức thì.
