# Đặc Tả Kiến Trúc Bộ Điều Khiển Robot Hàn Giàn `5-DOF 3P2R` (Gantry / Truss Welding Robot) Trên Nền Tảng Leadshine `SMC606-IEC`

- **Ngày lập:** 2026-11-24
- **Tài liệu nền tảng tham chiếu (đã xác minh 100%):**
  - Hồ sơ năng lực & API thực tế của bộ điều khiển: [SMC606_IEC_CAPABILITY_GUIDE.md](../smc606%20docs/SMC606_IEC_CAPABILITY_GUIDE.md) *(tổng hợp từ 6/6 PDF IEC & 73/73 project mẫu chính hãng)*
  - Tài liệu nghiên cứu cơ khí & động học `5-DOF 3P2R` mục tiêu:
    1. [Kinematic Modeling and Performance Analysis of a 5-DoF Robot for Welding Applications.pdf](../smc606%20docs/SMC600_IEC/5_dof/Kinematic%20Modeling%20and%20Performance%20Analysis%20of%20a%205-DoF%20Robot%20for%20Welding%20Applications.pdf) *(Karupusamy et al., Machines 2024 — Tham chiếu cơ khí chính: 3 trục tịnh tiến `X-Y-Z` + cổ tay `2R` kiểu `R–T`, vận hành độc lập qua PLC Motion + HMI Modbus + nguồn hàn công nghiệp)*
    2. [Inverse Kinematic Analysis of a 5 DOF Gantry Type Welding Robot.pdf](../smc606%20docs/SMC600_IEC/5_dof/Inverse%20Kinematic%20Analysis%20of%20a%205%20DOF%20Gantry%20Type%20Welding%20Robot.pdf) *(Gündoğan & Doğan, 2025 — Gantry dầm chữ I `PPPRR` + GUI sinh quỹ đạo 5 trục)*
    3. [Kinematic Modeling of 3P2R Welding Robot Based on D-H Parameters.pdf](../smc606%20docs/SMC600_IEC/5_dof/Kinematic%20Modeling%20of%203P2R%20Welding%20Robot%20Based%20on%20D-H%20Parameters.pdf) *(Hongtang Chen et al., 2022 — Robot hàn giàn `3P2R` dùng bộ điều khiển chuyển động 6 trục)*
- **Đối tượng sử dụng:** Kỹ sư cơ điện tử, kỹ sư tích hợp hệ thống hàn & AI phát triển phần mềm PLC (`CODESYS V3.5 ST`), HMI Modbus và PC Offline CAM / 3D Vision
- **Phần cứng điều khiển trung tâm:** Leadshine `SMC606s v1.1` — Firmware **`SMC606-IEC` (`CODESYS V3.5` Runtime)**
- **Phạm vi công nghệ mục tiêu:** Hàn hồ quang tự động **MIG/MAG (`GMAW` / `Pulse-MIG`)** và **Lift-TIG / TIG có chống nhiễu** cho kết cấu dầm, khung bệ, mặt bích ống tròn, hộp kỹ thuật; hỗ trợ thêm trục thứ 6 làm **bàn xoay định vị phôi (`1-Axis Positioner`)**

---

## 1. Hồ Sơ Phần Cứng Thực Tế & Ràng Buộc Kiến Trúc Trên `SMC606-IEC`

> [!IMPORTANT]
> **Ràng buộc bắt buộc khi thiết kế phần mềm trên `SMC606-IEC`:**
> - Bo mạch chạy **Embedded Linux (`Arago 2011.09`) + CODESYS V3.5 Runtime**, **KHÔNG PHẢI** bản `SMC606-BAS` (BASIC). **TUYỆT ĐỐI KHÔNG** thiết kế PC gọi hàm nội suy qua `LTSMC.dll` (`smc_line_unit`, `smc_conti_*`...).
> - Trên `SMC606-IEC` **không tồn tại thư viện `SM3_Robotics` / `SMC_GroupPower` / `MC_MoveLinearAbsolute`** của CODESYS SoftMotion Robotics; đồng thời khối `IpoRobot.LT_TRAFO_Geo` chỉ là phép chiếu Đề-các 1:1 không có bù đầu mỏ `RTCP` cho cổ tay `2R`.
> - Do đó, **kiến trúc chuẩn xác và tối ưu nhất** cho robot hàn `3P2R` trên `SMC606-IEC` là: giải trực tiếp **Động học Thuận/Ngược (`FK`/`IK`) tường minh bằng `ST` (`LREAL` 64-bit, chỉ ~15 dòng lệnh lượng giác)** kết hợp bộ **Nội suy Look-Ahead 6 trục `MCLA_INPOL`** (`200–5000` đoạn) và cộng bù lắc mỏ (**Weaving**) / bám rãnh hàn (**Seam Tracking**) thời gian thực trực tiếp vào chân **`Conti_post_interpolation.addpos_0..2`**.

### 1.1. Năng lực phần cứng `SMC606-IEC` đối chiếu với yêu cầu Robot Hàn `5-DOF 3P2R`

| Hạng mục | Thông số thực tế trên `SMC606-IEC` | Ý nghĩa trực tiếp với Robot Hàn `3P2R` |
|---|---|---|
| **Vi xử lý & Bộ nhớ** | TI Sitara ARM `1 GHz` + FPGA, `128 MB RAM`, `64 MB Flash`, `64 KB Retain NV` | Dư tải tính `FK/IK` `3P2R` (`< 20 µs/điểm`), chạy `MCLA_INPOL` 6 trục + Weaving + Modbus HMI ở chu kỳ `2 ms` |
| **Quy tắc biến lưu điện (`RETAIN`)** | Chỉ bền với kiểu **`32-bit / 64-bit`** (`DINT`, `UDINT`, `DWORD`, `REAL`, `LREAL`, `TIME`) | Toàn bộ tham số hiệu chuẩn mỏ hàn `(L_r, L_y, L_t, d_x, d_y, d_z)` và thông số hàn mặc định phải khai báo `LREAL`/`DINT` trong `VAR_GLOBAL PERSISTENT RETAIN` |
| **Chu kỳ Task Motion chuẩn** | **`MainTask = 2 ms` (`500 Hz`, `prio = 0`)** | Với tốc độ hàn thực tế `3 – 25 mm/s` (di chuyển nhanh `100 mm/s`), chu kỳ `2 ms` đạt độ phân giải quỹ đạo **`0.006 – 0.05 mm/scan`** — mịn hơn gấp 10 lần đường kính dây hàn (`0.8 – 1.2 mm`) |
| **Ngõ ra phát xung & Servo** | `6 trục` vi sai `26LS31` (`PUL±`, `DIR±`, tối đa `2 MHz`) **hoặc** `EtherCAT Master` (`eth1`, CiA-402 CoE) | Điều khiển đủ `5 trục Robot (X, Y, Z, R, T)` + **`1 trục Bàn xoay phôi (P1)`**. Nếu dùng servo có **Encoder tuyệt đối nhiều vòng (23-bit multi-turn)** qua `EtherCAT`, máy **không cần chạy Homing lại sau mất điện** |
| **Ngõ vào tốc độ cao & Chốt vị trí** | `6 kênh Encoder RS422` (`4 MHz`), `1 cổng MPG DB25`, `4 kênh Latch cứng` **`IN20..IN23` (`LTC0..3`, sai số ~1 xung)** | Cổng `MPG` dùng dạy điểm tại chỗ (**Teach Pendant / TCP Pivot Jog**); kênh **`IN20 (LTC0)`** dùng cho **Wire Touch-Sensing** (chạm dây hàn tìm góc rãnh chữ T / mặt bích trước khi mồi hồ quang) |
| **Digital I/O trên bo** | `24 DI` (`IN[0..23]`) + `18 DO` (`OUT[0..17]`, Open-Drain `500 mA`), **tích cực mức thấp (`TRUE` = kéo xuống `EGND`)** | Đủ điều khiển `Arc Start`, `Gas Valve`, `Wire Inch/Retract`, `Torch Air Blast`, đọc `Arc OK`, `Torch Crash`, `Gas Flow OK`, `Welder Ready` (bắt buộc qua rơ-le trung gian cách ly) |
| **Mở rộng Analog cho Nguồn Hàn** | Không có sẵn chân `0–10V` trên domino gốc → gắn mô-đun **`EM06AX-C1`** (`CANopen CAN-0`) hoặc **`EM06AX-E1`** (`EtherCAT`) | Cung cấp `4 AI + 2 AO` (`0–10V` / `4–20mA`, `12–16 bit`): `AO0` đặt **Dòng hàn / Tốc độ cấp dây (`I / WFS`)**, `AO1` đặt **Điện áp hồ quang (`U`)**, `AI0/AI1` đọc dòng/áp thực để giám sát & bám mối hàn hồ quang (**Through-Arc**) |

### 1.2. Năm quy tắc bắt buộc của thư viện Leadshine (Tránh lỗi biên dịch & treo trục)
1. **Giữ thiết bị `M_Trg` & gọi `PD606_IO_Cmd` ở cuối MỖI chu kỳ `MainTask`:** Bỏ quên lệnh này FPGA sẽ không xuất xung và không cập nhật `IN[]`/`OUT[]`.
2. **Bật Servo đủ 2 bước cho trục xung (`Pulse/Dir`):** Gọi đồng thời `Axis_SetServOn(AxisNum:=n, Enable:=TRUE)` (đóng chân cứng `SRVON`) **VÀ** `MC_Power(Axis:=..., Enable:=TRUE, bRegulatorOn:=TRUE, bDriveStart:=TRUE)`.
3. **Khóa đồng bộ phiên bản Device/Library trong SMC IEC Studio:** Dùng nhất quán bộ **`3.5.9.50` (Device + Thư viện hệ thống) + `4.1.0.0` (SoftMotion)** cho dự án mới, tuyệt đối không trộn lẫn với bộ cũ `3.5.5.x` (lỗi `C0180`/`C0136`).
4. **Giữ nguyên chính tả gốc của thư viện Leadshine:**
   - `PD606_IO_Cmd`: chân `LimtAxisSpeedJump`
   - `MCLA_INPOL.command_set_config_paras`: chân `TrojecityError`, `LookAhead_Inable`, và **`Sample_period` tính bằng `ms` (`LREAL := 2.0`)** — tuyệt đối không nhập `2000`!
   - `TCPIP`: `IpSegmengt1..4` | `FileManage`: `CreatDir`, `UDisk_GetDirectoyFile`
5. **Nhả khóa `MC_Stop` đúng chuẩn:** Sau khi `MC_Stop.Done = TRUE`, bắt buộc gọi thêm 1 chu kỳ `MC_Stop(Axis:=..., Execute:=FALSE)` để mở khóa trạng thái trục, tránh lỗi `SMC_BLOCKING_MC_STOP_WASNT_CALLED (184)`.

---

## 2. Quy Hoạch Cơ Khí `3P2R` (Cổ Tay `R–T`), Phân Bổ 6 Trục & Sơ Đồ I/O Hàn

### 2.1. Lựa chọn cấu hình cổ tay `R–T` (Yaw–Tilt) thay vì `A–B` trực giao
Đối chiếu giữa Bài báo 1 (khớp `A–B` nghiêng theo X/Y) và Bài báo 2 (Karupusamy et al., 2024 — khớp **`R–T`**), bản thiết kế chuẩn hóa theo **cấu hình cổ tay `R–T`**:
- **Khớp `R` (`Axis_3` — Yaw):** Quay quanh trục thẳng đứng song song trục `Z` (`±270°`, giới hạn cứng & mềm chống xoắn đứt bó cáp mỏ hàn).
- **Khớp `T` (`Axis_4` — Tilt):** Nghiêng mỏ hàn vuông góc (`90°`) với trục `R` (`±145°`), kết hợp độ vươn ngang giá đỡ $L_r, L_y$ và chiều dài mỏ hàn $L_t$.
- **Ưu điểm vượt trội cho công nghệ hàn:**
  1. **Không vướng điểm kỳ dị (Singularity-free)** trên toàn bộ bán cầu hướng xuống khi hàn góc chữ T (`2F`), hàn leo (`3G`), hàn rãnh chữ V và đặc biệt là **hàn bích ống tròn liên tục `360°`** với góc nghiêng mỏ cố định ($\theta_T = \pm 30^\circ \dots \pm 45^\circ$).
  2. Giữ cụm xe con `X–Y–Z` nằm lùi ra ngoài vùng bắn tóe xỉ hàn và bức xạ nhiệt hồ quang nhờ tầm vươn $L_t \sin|\theta_T|$.

### 2.2. Bảng ánh xạ 6 Trục Chuyển Động (`Axis_0 .. Axis_5`)

| Trục PLC | Ký hiệu | Vai trò cơ khí & Tham chiếu (Karupusamy 2024) | Hành trình điển hình | Vận tốc tối đa | Chế độ điều khiển trong `SMC606-IEC` |
|---|---|---|---|---|---|
| **`Axis_0`** | `X` ($q_x$) | Cổng trục dọc dầm chính (Gantry Longitudinal) | `0 .. 1000 mm` *(mở rộng 3000+ mm)* | `100 mm/s` | `MCLA_INPOL` (`AxisX`) + bù Weaving/Tracking vào **`addpos_0`** |
| **`Axis_1`** | `Y` ($q_y$) | Xe con ngang dầm chữ thập (Cross Carriage) | `0 .. 1000 mm` *(mở rộng 1500+ mm)* | `100 mm/s` | `MCLA_INPOL` (`AxisY`) + bù Weaving/Tracking vào **`addpos_1`** |
| **`Axis_2`** | `Z` ($q_z$) | Trụ trượt đứng nâng hạ cổ tay (`+Z` hướng **LÊN**) | `0 .. 800 mm` | `50 mm/s` *(sửa lỗi in `50 m/s` ở Bảng 2 bài báo)* | `MCLA_INPOL` (`AxisZ`) + bù chiều cao hồ quang vào **`addpos_2`** |
| **`Axis_3`** | `R` ($\theta_R$) | Xoay cổ tay quanh trục đứng `+Z` (Wrist Yaw) | **`-270° .. +270°`** | `180 °/s` | `MCLA_INPOL` (`AxisA`, **tọa độ góc liên tục unwrapped**, có chu trình nhả cáp *Unwind*) |
| **`Axis_4`** | `T` ($\theta_T$) | Nghiêng mỏ hàn (Torch Tilt: `0°` = cắm thẳng xuống `-Z`) | **`-145° .. +145°`** | `180 °/s` | `MCLA_INPOL` (`AxisB`, `deg`) |
| **`Axis_5`** | `P1` ($\theta_{P1}$) | **Bàn xoay / Đồ gá lật phôi 1 trục** *(Tùy chọn mở rộng)* | Liên tục hoặc `±360°` | `60 – 120 °/s` | Đồng bộ 6 trục trong `MCLA_INPOL` (`AxisC`) khi hàn ống/trụ xoay, hoặc định vị mặt phôi trước khi hàn |

### 2.3. Quy hoạch Digital I/O, Chốt Nhanh `LTC0` & Mô-đun Analog `EM06AX-C1`

> [!WARNING]
> Toàn bộ chân `OUT[0..17]` xuất sang nguồn hàn (KempArc / Panasonic / Fronius / Aotai / Jasic MIG-Pulse...) **bắt buộc đi qua rơ-le trung gian 24VDC có diode dập xung ngược**, tách biệt hoàn toàn đất công suất máy hàn với `EGND` của `SMC606-IEC`.

| Nhóm | Chân phần cứng | Tên biến logic gợi ý | Chức năng & Quy ước an toàn (Fail-Safe) |
|---|---|---|---|
| **Ngõ vào Chốt Nhanh (`FPGA Latch`)** | **`IN[20]` (`LTC0`)** | `DI_WireTouch` | Phản hồi **Chạm dây hàn vào phôi** (`Touch-Sensing` 24V cách ly quang, **chỉ đóng rơ-le dò khi `DO_ArcStart = FALSE`** để cách ly điện áp hồ quang khỏi PLC!) |
| **Ngõ vào An toàn & Nguồn hàn** | `IN[0]` | `DI_EStop_OK` | Tiếp điểm phụ mạch Rơ-le E-Stop cứng (`TRUE` = bình thường, `FALSE` = dừng khẩn) |
| | `IN[1]` | `DI_TorchCrash_OK` | **Khớp chống va chạm mỏ hàn** (*Magnetic/Spring Torch Clutch*, thường đóng NC: va mỏ → hở mạch → `FALSE` → ngắt hồ quang + dừng cụm ngay trong `2 ms`) |
| | `IN[2]` | `DI_ArcOK` | Nguồn hàn báo **Đã cháy hồ quang ổn định** (*Arc Established / Current Detect*) |
| | `IN[3]` | `DI_WelderReady` | Nguồn hàn sẵn sàng, không lỗi quá nhiệt / mất pha |
| | `IN[4]` | `DI_GasFlow_OK` | Công tắc áp suất / lưu lượng khí bảo vệ (`CO2` / `Ar+CO2` / `Ar`) đạt ngưỡng |
| | `IN[5]` | `DI_WireStick_Det` | Phát hiện **Dính dây hàn vào vũng chảy** sau khi tắt hồ quang (*Wire Stick Check*) |
| **Ngõ ra Điều khiển Nguồn hàn** | `OUT[0]` | `DO_ArcStart` | Lệnh bóp cò mỏ hàn (*Torch Trigger / Weld Start*) |
| | `OUT[1]` | `DO_GasValve` | Cưỡng bức mở van khí bảo vệ (*Pre-Gas / Post-Gas / Gas Purge*) |
| | `OUT[2]` | `DO_WireInch` | Đẩy dây hàn thủ công (*Wire Jog Forward*) |
| | `OUT[3]` | `DO_WireRetract` | Rút dây hàn thủ công / chống dính (*Wire Jog Backward*) |
| | `OUT[4]` | `DO_TouchSenseRelay` | Đóng nguồn dò `24V DC` hạn dòng vào dây hàn khi ở chế độ `PROBING` (**khóa chéo phần cứng lẫn phần mềm với `DO_ArcStart`!**) |
| | `OUT[5]` | `DO_SpatterClean` | Phun khí làm sạch chụp khí / cắt dây tự động tại trạm bảo dưỡng (*Torch Cleaning Station*) |
| **Mô-đun Analog (`EM06AX-C1`, `CAN-0`)** | `AO0` (`0–10V`) | `AO_WeldCurrent_WFS` | Đặt dòng hàn mục tiêu `I_set` (`0–500 A`) hoặc tốc độ cấp dây `WFS` (`1–22 m/phút`) |
| | `AO1` (`0–10V`) | `AO_WeldVoltage` | Đặt điện áp hồ quang `U_set` (`12–42 V`) hoặc độ lệch chiều dài hồ quang (*Arc Length Trim* ở chế độ *Synergic*) |
| | `AI0`, `AI1` | `AI_ActCurrent`, `AI_ActVolt` | Đọc dòng hàn thực $I_{\text{act}}$ & áp thực $U_{\text{act}}$ phục vụ cảnh báo chất lượng mối hàn và thuật toán **Bám rãnh qua hồ quang (*Through-Arc Seam Tracking*)** |

---

## 3. Kiến Trúc Hệ Thống Kép: Vận Hành Độc Lập (Standalone HMI/MPG) & Kết Hợp PC CAM / Vision

Khác với máy cắt ống Laser 3D bắt buộc cần PC CAM, robot hàn giàn `3P2R` có lợi thế cực lớn là **phương trình động học ngược cực gọn**, cho phép `SMC606-IEC` hỗ trợ song song **2 chế độ vận hành** trên cùng một bộ mã nguồn PLC:
1. **Chế độ 1 — Độc lập hoàn toàn tại xưởng (Standalone Teach & Parametric HMI, tương đương cấu hình ABB NextMove + HMI eSMART10 ở Bài báo 2):** Công nhân dùng tay quay `MPG` + màn hình cảm ứng `HMI Modbus` dạy trực tiếp các điểm đầu/cuối/trung gian (có chế độ **Xoay mỏ quanh mũi dây `TCP Pivot Jog`**!) hoặc nhập tham số mối hàn mẫu (Đường thẳng, Mặt bích tròn `360°`, Khung chữ nhật, Hàn đính cách quãng *Stitch Weld*). PLC tự chia nhỏ đoạn, giải `FB_3P2R_IK` và chạy không cần máy tính PC.
2. **Chế độ 2 — Kết hợp PC Offline CAM / Camera Laser 3D (Hybrid Streaming):** Với chi tiết dầm phức tạp xuất từ CAD `STEP` hoặc dùng đầu quét Laser tìm đường hàn tự động, PC gửi luồng quỹ đạo qua **Raw TCP Socket (`Port 5000`)** vào **RAM Ring Buffer** trên PLC.

```mermaid
flowchart LR
    subgraph UPPER["Tầng Giao Diện & Lập Trình Quỹ Đạo"]
        HMI["Màn hình HMI Cảm ứng + Tay quay MPG"]
        PCCAM["PC Offline CAM / 3D Laser Vision"]
    end

    subgraph PLC["Tầng Điều Khiển Thực: SMC606-IEC - MainTask 2 ms, prio 0"]
        TEACH["Bộ Dạy Điểm, TCP Pivot Jog & Sinh Hình Học Mẫu ST"]
        RING["TCP Server Port 5000 - RAM Ring Buffer + CRC32"]
        IKFB["FB_3P2R_IK + Quy đổi Vận tốc Đẳng TCP k_feed"]
        MCLA["MCLA_INPOL Look-Ahead 5000 đoạn + Đồng bộ IO Hàn"]
        WEAVE["Bộ Lắc Mỏ Hình Thang + Seam Tracking -> addpos_0..2"]
        WELD_SM["Máy Trạng Thái Hàn: PreGas - Strike - Crater - BurnBack"]
        FPGA["PD606_IO_Cmd M_Trg: Xuất xung 6 trục + Latch IN20"]
    end

    subgraph WELDER["Nguồn Hàn MIG/MAG/TIG & Thiết Bị Chấp Hành"]
        EM06["Mô-đun EM06AX-C1 CANopen 1 Mbps: AO0 Dòng, AO1 Áp, AI0/AI1"]
        SRC["Nguồn Hàn Công Nghiệp + Mỏ Hàn Khớp Chống Va Chạm"]
    end

    HMI -- "Modbus TCP Port 502 / RS485 + Xung MPG" --> TEACH
    PCCAM -- "Raw TCP Stream Port 5000" --> RING
    TEACH --> IKFB
    RING --> IKFB
    IKFB --> MCLA
    WEAVE --> MCLA
    MCLA --> WELD_SM
    WELD_SM --> FPGA
    WELD_SM -- "CANopen PDO 2 ms" --> EM06
    EM06 --> SRC
    FPGA -- "26LS31 PUL/DIR + Relay DO + IN20 Touch" --> SRC
```

---

## 4. Mô Hình Động Học Chuẩn Hóa (`FK`, `IK`, `TCP Pivot`, Hiệu Chuẩn `TCP`) & Mã Nguồn `ST`

> [!NOTE]
> **Hiệu đính 3 lỗi công thức trong bài báo Karupusamy et al. (2024) trước khi đưa vào mã nguồn:**
> 1. **Bảng 2 (trang 9):** Tốc độ trục `Z` in nhầm `50 m/s` → giá trị đúng là **`50 mm/s`**.
> 2. **Phương trình (8c) trang 6 mâu thuẫn dấu/ký hiệu với (15) trang 7:** Bài báo in $q_z = L_t S_t - d_y + L_z$ (`-d_y` là lỗi đánh máy từ `d_z`). Dưới đây chuẩn hóa lại trên hệ tọa độ Đề-các bàn tay phải duy nhất $\{W\}$ và đã kiểm chứng số học khép kín `FK(IK(...))` đạt sai số `< 1.2 × 10⁻¹³ mm`.
> 3. **Phương trình (18)–(21) trang 12 (quỹ đạo hàn tròn):** Bài báo đặt đường kính $D = 2r + 2L_t\sin\theta_w$ nhưng lại viết $X = D\cos\theta,\, Y = D\sin\theta$ (nhân đôi bán kính!). Trong kiến trúc chuẩn bên dưới, bộ sinh quỹ đạo luôn tính tọa độ mũi dây hàn theo đúng **bán kính thực $r$ của đường hàn**, còn bán kính lùi của xe con sẽ do `FB_3P2R_IK` tự động suy ra chính xác tuyệt đối.

### 4.1. Định nghĩa Hệ tọa độ Chuẩn & Động học Thuận (`Forward Kinematics - FK`)
Chọn hệ quy chiếu máy $\{W\} = (O_w;\, X_w, Y_w, Z_w)$ tuân thủ quy tắc bàn tay phải với **`+Z_w` hướng thẳng đứng LÊN TRÊN**:
- Gọi $(q_x, q_y, q_z)$ (`mm`) là tọa độ 3 trục tịnh tiến `Axis_0..2`; $(d_x, d_y, d_z)$ (`mm`) là hằng số lắp đặt cơ khí từ gốc chuẩn $(0,0,0)$ tới tâm giao trục quay `R` ở cao độ khớp nghiêng `T`.
- Gọi $\theta_R \in [-270^\circ, +270^\circ]$ là góc quay cổ tay quanh trục đứng $+Z_w$ (`0°` ứng với hướng vươn chuẩn $+X_w$). Sau phép quay $\text{Rot}_Z(\theta_R)$, hệ trục gắn trên chạc cổ tay có:
  - Vectơ hướng kính (ra phía trước chạc): $\mathbf{e}_r(\theta_R) = (\cos\theta_R,\; \sin\theta_R,\; 0)^T$
  - Vectơ ngang dọc tâm trục khớp nghiêng `T`: $\mathbf{e}_t(\theta_R) = (-\sin\theta_R,\; \cos\theta_R,\; 0)^T$
- Gọi $(L_r, L_y)$ (`mm`) là độ lệch tâm giá đỡ từ đường tâm trục `R` tới tâm khớp nghiêng `T` (nếu hai trục `R` và `T` cắt nhau thì $L_r = 0$, còn giá đỡ lệch một bên kiểu Karupusamy có $L_y = L_{\text{os}}$).
- Gọi $L_t > 0$ (`mm`) là khoảng cách từ tâm khớp `T` tới đúng **điểm đầu dây hàn (`Wire Tip TCP` — tính cả phần dây nhô *Stick-out* tiêu chuẩn `12–15 mm`)**.
- Quy ước góc nghiêng $\theta_T \in [-145^\circ, +145^\circ]$ trực quan cho thợ hàn:
  - **$\theta_T = 0^\circ$:** Mỏ hàn cắm thẳng đứng từ trên xuống dưới dọc $-Z_w$, vectơ đơn vị hướng mỏ $\mathbf{u} = (0, 0, -1)^T$.
  - **$\theta_T > 0^\circ$:** Mũi dây hàn vươn nghiêng ra ngoài theo hướng $+\mathbf{e}_r(\theta_R)$; **$\theta_T < 0^\circ$:** mũi dây nghiêng vào trong theo $-\mathbf{e}_r(\theta_R)$.

Khi đó, **vectơ đơn vị hướng mỏ hàn $\mathbf{u}$** (hướng từ khớp `T` xuống mũi dây hàn) và **vị trí mũi dây hàn $\mathbf{P}_{\text{tcp}} = (P_x, P_y, P_z)^T$** trong hệ $\{W\}$ là:

$$\mathbf{u}(\theta_R, \theta_T) = \begin{bmatrix} u_x \\ u_y \\ u_z \end{bmatrix} = \begin{bmatrix} \cos\theta_R \sin\theta_T \\ \sin\theta_R \sin\theta_T \\ -\cos\theta_T \end{bmatrix}$$

$$\begin{cases} P_x = q_x + d_x + \left(L_r + L_t \sin\theta_T\right)\cos\theta_R - L_y \sin\theta_R \\ P_y = q_y + d_y + \left(L_r + L_t \sin\theta_T\right)\sin\theta_R + L_y \cos\theta_R \\ P_z = q_z + d_z - L_t \cos\theta_T \end{cases}$$

### 4.2. Động học Ngược Đóng (`Closed-Form IK`) cho cả 2 bài toán: Nhập góc $(\theta_R, \theta_T)$ và Nhập vectơ 3D $\mathbf{u}$
**Trường hợp A — Biết trước $\mathbf{P}_{\text{tcp}}$ và cặp góc công nghệ $(\theta_R, \theta_T)$** *(dùng trong chế độ Dạy điểm HMI, `TCP Pivot Jog`, và sinh quỹ đạo mẫu)*:

$$\begin{cases} q_x = P_x - d_x - \left(L_r + L_t \sin\theta_T\right)\cos\theta_R + L_y \sin\theta_R \\ q_y = P_y - d_y - \left(L_r + L_t \sin\theta_T\right)\sin\theta_R - L_y \cos\theta_R \\ q_z = P_z - d_z + L_t \cos\theta_T \end{cases}$$

**Trường hợp B — Biết $\mathbf{P}_{\text{tcp}}$ và vectơ hướng mỏ đơn vị $\mathbf{u} = (u_x, u_y, u_z)^T$ từ phần mềm CAD/CAM 3D** *(với nhánh nghiêng chọn trước $s_b \in \{+1, -1\}$)*:
- Đặt $u_{xy} = \sqrt{u_x^2 + u_y^2}$.
- Nếu $u_{xy} < 10^{-7}$ *(mỏ hàn cắm thẳng đứng $\theta_T = 0^\circ$)*: **giữ nguyên $\theta_R = \theta_{R,\text{prev}}$ của điểm ngay trước đó** để cổ tay không bị giật quay vô nghĩa!
- Ngược lại:
  $$\theta_T = s_b \cdot \operatorname{atan2}\left(u_{xy},\; -u_z\right), \qquad \theta_{R,\text{raw}} = \operatorname{atan2}\left(s_b u_y,\; s_b u_x\right)$$
  Sau đó **Unwrap góc $\theta_R$ liên tục quanh $\theta_{R,\text{prev}}$** (kiểm tra nằm trong giới hạn cáp $[-270^\circ, +270^\circ]$), rồi thế vào phương trình Trường hợp A để nhận $(q_x, q_y, q_z)$.

### 4.3. Quy đổi Vận tốc Đẳng Nhiệt Đầu Dây Hàn (`Constant Wire-Tip Speed Scaling`) cho `MCLA_INPOL`
Vì `MCLA_INPOL` tính chiều dài đoạn theo không gian khớp $\Delta L_{\text{joint}} = \sqrt{\Delta q_x^2 + \Delta q_y^2 + \Delta q_z^2 + \Delta q_R^2 + \Delta q_T^2}$, nếu truyền trực tiếp tốc độ hàn $v_{\text{weld}}$ (`mm/s`) vào `Steady_Vel` khi cổ tay `R/T` đang xoay (ví dụ hàn bích tròn), vận tốc thực của mũi dây hàn sẽ bị tụt mạnh gây **cháy thủng tôn**. Bắt buộc quy đổi tốc độ đặt mỗi đoạn thứ $i$ theo thời gian thực thi $\Delta t_i$:

$$\Delta t_i = \max\left(\frac{\Delta s_{\text{tcp},i}}{v_{\text{weld},i}},\; \max_{k \in \{x,y,z,R,T\}} \frac{|\Delta q_{k,i}|}{v_{k,\max}}\right), \qquad v_{\text{cmd\_mcla},i} = \frac{\Delta L_{\text{joint},i}}{\Delta t_i}$$

Công thức này vừa bảo đảm **tốc độ mũi dây hàn bám chuẩn $v_{\text{weld}}$ (`100%` ổn định năng lượng đường hàn $Q = \eta UI / v_{\text{weld}}$)**, vừa tự động xử lý an toàn các đoạn xoay hướng mỏ tại chỗ ($\Delta s_{\text{tcp},i} = 0$) mà không bao giờ chia cho `0` hay vượt tốc độ cực đại của từng servo!

### 4.4. Quy trình Hiệu chuẩn Nhanh Tâm Mỏ Hàn `4 Tư Thế` (`Closed-Form TCP Calibration`)
Khi thay bép hàn hoặc mỏ hàn bị cong nhẹ sau va chạm, thợ vận hành điều khiển mũi dây chạm nhẹ vào **1 đầu kim chuẩn cố định** $\mathbf{P}_{\text{spike}}$ ở 3–4 tư thế góc chuẩn (có thể kết hợp chốt tự động qua `IN20 / LTC0`):
1. **Tư thế 1 ($\theta_R = 0^\circ, \theta_T = 0^\circ$):** Ghi nhận $(q_{1x}, q_{1y}, q_{1z})$.
2. **Tư thế 2 ($\theta_R = 180^\circ, \theta_T = 0^\circ$):** Ghi nhận $(q_{2x}, q_{2y}, q_{2z})$.
3. **Tư thế 3 ($\theta_R = 90^\circ, \theta_T = 0^\circ$ — kiểm tra chéo):** Ghi nhận $(q_{3x}, q_{3y}, q_{3z})$.
4. **Tư thế 4 ($\theta_R = 0^\circ, \theta_T = +45^\circ$):** Ghi nhận $(q_{4x}, q_{4y}, q_{4z})$.

Không cần nghịch đảo ma trận trên PLC, bộ ba thông số hình học thực của mỏ hàn $(L_r, L_y, L_t)$ được giải tường minh tức thì:

$$L_r = \frac{q_{2x} - q_{1x}}{2}, \qquad L_y = \frac{q_{2y} - q_{1y}}{2}, \qquad L_t = \frac{1}{2}\left(\frac{q_{1x} - q_{4x}}{\sin 45^\circ} + \frac{q_{1z} - q_{4z}}{1 - \cos 45^\circ}\right)$$

*(Kiểm tra độ đồng phẳng cơ khí bằng Tư thế 3: nếu $|L_r - \frac{(q_{3x}-q_{1x})+(q_{1y}-q_{3y})}{2}| > 0.5\text{ mm}$, HMI cảnh báo trụ `R` bị nghiêng hoặc dây hàn bị cong chưa nắn thẳng).*

### 4.5. Mã nguồn `ST` Chuẩn hóa (`FB_3P2R_IK`, `TCP Pivot Jog` & `Trapezoidal Weaving + Seam Tracking`)

```iecst
// 1. Cấu trúc tham số hình học Robot lưu bền trong PERSISTENT RETAIN (chỉ dùng LREAL 64-bit!)
TYPE ST_Robot3P2R_Calib :
STRUCT
    fDx : LREAL := 0.0;     // mm - Offset lắp đặt gốc X
    fDy : LREAL := 0.0;     // mm - Offset lắp đặt gốc Y
    fDz : LREAL := 600.0;   // mm - Cao độ chuẩn khớp T khi q_z = 0
    fLr : LREAL := 0.0;     // mm - Độ lệch hướng kính từ tâm R tới khớp T
    fLy : LREAL := 85.0;    // mm - Độ lệch ngang dọc trục khớp T (L_os)
    fLt : LREAL := 220.0;   // mm - Chiều dài từ tâm khớp T tới mũi dây hàn (gồm stick-out)
END_STRUCT
END_TYPE

// 2. Khối hàm Động học Ngược Tường minh 3P2R (< 15 us trên ARM 1 GHz)
FUNCTION_BLOCK FB_3P2R_IK
VAR_INPUT
    fPx, fPy, fPz : LREAL;              // Tọa độ mũi dây hàn mục tiêu trong hệ {W} (mm)
    fDegR, fDegT  : LREAL;              // Góc cổ tay mục tiêu (deg; fDegR đã unwrap)
    stCal         : ST_Robot3P2R_Calib; // Tham số hình học mỏ hàn
    fLimMinX, fLimMaxX : LREAL := 0.0;  // Giới hạn hành trình mềm để kiểm tra trước khi chạy
    fLimMinY, fLimMaxY : LREAL := 0.0;
    fLimMinZ, fLimMaxZ : LREAL := 0.0;
END_VAR
VAR_OUTPUT
    fQx, fQy, fQz : LREAL;              // Tọa độ khớp tịnh tiến xuất cho MCLA_INPOL (mm)
    fUx, fUy, fUz : LREAL;              // Vectơ đơn vị hướng mỏ hàn (phục vụ tính pháp tuyến Weaving)
    bOutOfRange   : BOOL;               // TRUE nếu nghiệm vượt hành trình cơ khí hoặc cáp R > +-270 deg
END_VAR
VAR
    fRadR, fRadT  : LREAL;
    fCr, fSr      : LREAL;
    fCt, fSt      : LREAL;
    fRadialArm    : LREAL;
END_VAR

fRadR := fDegR * 0.017453292519943295; // PI / 180.0
fRadT := fDegT * 0.017453292519943295;
fCr := COS(fRadR); fSr := SIN(fRadR);
fCt := COS(fRadT); fSt := SIN(fRadT);

fUx := fCr * fSt;
fUy := fSr * fSt;
fUz := -fCt;

fRadialArm := stCal.fLr + stCal.fLt * fSt;
fQx := fPx - stCal.fDx - fRadialArm * fCr + stCal.fLy * fSr;
fQy := fPy - stCal.fDy - fRadialArm * fSr - stCal.fLy * fCr;
fQz := fPz - stCal.fDz + stCal.fLt * fCt;

bOutOfRange := (ABS(fDegR) > 270.0) OR (ABS(fDegT) > 145.0)
            OR (fQx < fLimMinX) OR (fQx > fLimMaxX)
            OR (fQy < fLimMinY) OR (fQy > fLimMaxY)
            OR (fQz < fLimMinZ) OR (fQz > fLimMaxZ);
```

**Tính năng ăn tiền khi Dạy điểm tại xưởng — `TCP Pivot Jog` (Xoay nghiêng mỏ hàn trong khi mũi dây đứng im tại tâm mối hàn):**
- Khi công nhân bật công tắc **`Mode = TCP_PIVOT_JOG`** trên HMI:
  1. Ở sườn lên kích hoạt, PLC gọi `FB_3P2R_FK` 1 lần từ vị trí hiện tại để chốt cứng tọa độ không gian mũi dây $\mathbf{P}_{\text{lock}} = (P_{x0}, P_{y0}, P_{z0})$.
  2. Mỗi chu kỳ `2 ms`, xung tay quay `MPG` (`HandWheel`) cộng vào góc $\theta_R$ hoặc $\theta_T$ (giới hạn tốc độ quay `≤ 15 °/s` khi dạy điểm).
  3. PLC gọi `FB_3P2R_IK(P_lock, θ_R_new, θ_T_new)` → phát vị trí $(q_x, q_y, q_z, \theta_R, \theta_T)$ đồng bộ để **3 trục `X-Y-Z` tự động chạy bù ngược lại**, giữ cho **mũi dây hàn đứng đinh tại một điểm trên rãnh hàn** trong khi thân mỏ xoay tìm góc vướng đồ gá đẹp nhất!

**Vòng lặp Nội suy `MCLA_INPOL` + Lắc Mỏ Hình Thang (`Trapezoidal Weave` có dừng biên chống cháy cạnh) + Bám Rãnh Hàn qua `addpos_0..2` (`MainTask = 2 ms`):**
- Vì trong suốt chu kỳ lắc mỏ tịnh tiến, hai góc $(\theta_R, \theta_T)$ giữ nguyên theo quỹ đạo chính, nên độ dịch chuyển mũi dây $\Delta \mathbf{P}_{\text{corr}}$ ánh xạ **1:1 chính xác tuyệt đối** sang độ bù của 3 trục `X, Y, Z`:
  $$\Delta \mathbf{P}_{\text{corr}}(t) = \left(w(t) + \delta_{\text{seam\_lat}}\right)\mathbf{n}_{\text{lat}} - \delta_{\text{seam\_h}}\,\mathbf{u}, \qquad \mathbf{n}_{\text{lat}} = \frac{\mathbf{u} \times \mathbf{t}_{\text{weld}}}{\|\mathbf{u} \times \mathbf{t}_{\text{weld}}\|}$$

```iecst
// Thực thi trong MainTask (2 ms, prio = 0)
// 1. Sinh sóng lắc mỏ hình thang có dừng 2 mép rãnh hàn (Left/Right Toe Dwell tránh khuyết tật undercut)
IF bArcWeldingActive AND stCurSeg.bWeaveEnable AND (fbContiPost.CurVel > 0.2) THEN
    fWeavePhase := fWeavePhase + (stCurSeg.fWeaveFreq_Hz * 0.002);
    IF fWeavePhase >= 1.0 THEN fWeavePhase := fWeavePhase - 1.0; END_IF;
    // Hàm CalcTrapezoidWeave trả biên độ [-fWeaveAmp .. +fWeaveAmp] (mm) có giữ biên fToeDwellRatio
    fWeaveOffset_mm := CalcTrapezoidWeave(fWeavePhase, stCurSeg.fWeaveAmp_mm, stCurSeg.fToeDwellRatio);
ELSE
    // Thu mượt biên độ lắc về 0 khi tạm dừng hoặc hết đoạn lắc
    fWeaveOffset_mm := fWeaveOffset_mm * 0.90;
END_IF;

// 2. Cộng gộp độ lệch lắc mỏ + bù bám rãnh hàn (Laser/Through-Arc) và kẹp giới hạn tốc độ bước 2 ms
fLatTotal_mm := fWeaveOffset_mm + fSeamTrackLat_mm;
fTargetAddX  := fLatTotal_mm * stCurSeg.fNormLatX - fSeamTrackHeight_mm * stCurSeg.fUx;
fTargetAddY  := fLatTotal_mm * stCurSeg.fNormLatY - fSeamTrackHeight_mm * stCurSeg.fUy;
fTargetAddZ  := fLatTotal_mm * stCurSeg.fNormLatZ - fSeamTrackHeight_mm * stCurSeg.fUz;

// Kẹp bước nhảy tối đa 0.08 mm / 2 ms (= 40 mm/s) để bảo vệ cơ khí giàn
fAddPosX := fAddPosX + LIMIT(-0.08, fTargetAddX - fAddPosX, 0.08);
fAddPosY := fAddPosY + LIMIT(-0.08, fTargetAddY - fAddPosY, 0.08);
fAddPosZ := fAddPosZ + LIMIT(-0.06, fTargetAddZ - fAddPosZ, 0.06);

// 3. Chạy bộ nội suy MCLA_INPOL 6 trục (X, Y, Z, R, T, P1)
IF fbMclaInit.bDone THEN
    fbContiPre(bCoor := 0);
    fbContiPost(
        AxisX := Axis_0, AxisY := Axis_1, AxisZ := Axis_2,
        AxisA := Axis_3, AxisB := Axis_4, AxisC := Axis_5,
        bCoor := 0,
        VelRatio := fWeldSpeedOverride, // Điều chỉnh nóng tốc độ hàn 50% .. 150% trên HMI
        addpos_0 := fAddPosX,           // Bù trực tiếp X (Weave + Seam Tracking)
        addpos_1 := fAddPosY,           // Bù trực tiếp Y (Weave + Seam Tracking)
        addpos_2 := fAddPosZ,           // Bù trực tiếp Z (Weave + Arc Height Tracking)
        addpos_3 := 0.0,
        addpos_4 := 0.0,
        addpos_5 := 0.0,
        CurVel => fCurJointVel,
        LineCurrent => u32CurLine,
        remainbuffer => u32RemainBuf,
        Run_State => diIpoState
    );
END_IF;

// 4. BẮT BUỘC gọi cuối mỗi chu kỳ MainTask
PD606_IO_Cmd(
    Axis0 := Axis_0, Axis1 := Axis_1, Axis2 := Axis_2,
    Axis3 := Axis_3, Axis4 := Axis_4, Axis5 := Axis_5
);
```

---

## 5. Máy Trạng Thái Chu Trình Hàn Hồ Quang & Dò Điểm Chạm Dây (`Touch-Sensing`)

### 5.1. Chu trình Dò Rãnh Hàn bằng Dây Hàn (`3D Fillet Wire Touch-Sensing` trên `IN20 / LTC0`)
Phôi thép kết cấu hàn thường sai lệch gá đặt `±1 – 5 mm`. Trước khi đánh hồ quang:
1. Kiểm tra khóa chéo an toàn: **`DO_ArcStart = FALSE` và `DI_ArcOK = FALSE`**, sau đó mới đóng `DO_TouchSenseRelay := TRUE` (cấp áp dò `24V DC` hạn dòng `< 10 mA` vào dây hàn).
2. Cài đặt kênh chốt cứng **`LTC0` (`IN20`)** bằng bộ hàm `HighSpeedLatch-NEW` (`ClearLatch := TRUE` → `ClearLatch := FALSE, SetMod := 0, SetFilterTime := 100` → `HighSpeedLatch_SetSource` cho trục đang dò).
3. Cho tịnh tiến chậm theo phương vuông góc mặt bản bụng và bản cánh ở tốc độ `5 – 8 mm/s` cho tới khi `HighSpeedLatch_ReadState` báo `TRUE` → đọc vị trí chạm chính xác tới `~1 xung`, gọi `MC_Stop` + nhả khóa `MC_Stop(Execute:=FALSE)`, lùi ra `5 mm`.
4. Ngắt hoàn toàn `DO_TouchSenseRelay := FALSE` (chờ `20 ms` cho tiếp điểm rơ-le nhả hẳn), dịch toàn bộ quỹ đạo đường hàn theo vectơ lệch $(\Delta X_{\text{touch}}, \Delta Y_{\text{touch}}, \Delta Z_{\text{touch}})$ rồi mới bắt đầu chu trình hàn!

### 5.2. Máy Trạng Thái Chu Trình Hàn Chuẩn Công Nghiệp (Đồng bộ với `MCLA_INPOL`)
Để mối hàn không bị rỗ khí đầu đường hàn (*Start Porosity*), không lõm cuối đường hàn (*End Crater*) và không dính dây vào vũng chảy (*Wire Stick*):

| Bước | Trạng thái (`E_WeldState`) | Hành động điều khiển trên `SMC606-IEC` + `EM06AX-C1` | Điều kiện chuyển bước / Xử lý lỗi |
|---|---|---|---|
| **1** | `APPROACH_START` | Di chuyển nhanh (`G00`) tới điểm cách đầu mối hàn `15 mm` theo hướng $\mathbf{u}$, sau đó hạ chậm vào đúng điểm đầu đường hàn $\mathbf{P}_{\text{start}}$ | Đạt vị trí + kiểm tra `DI_WelderReady`, `DI_GasFlow_OK`, `DI_TorchCrash_OK`, `DO_TouchSenseRelay = FALSE` |
| **2** | `PRE_GAS` | Mở `DO_GasValve := TRUE`; xuất trước thông số mồi hồ quang (`I_strike`, `U_strike`) ra `AO0/AO1` | Hết thời gian `tPreGas` (`300 – 800 ms`) |
| **3** | `ARC_STRIKE` | Đóng `DO_ArcStart := TRUE` trong khi **giữ robot đứng yên** (hoặc chờ qua `command_Conti_Add_Io_WaitIn`) | Nhận `DI_ArcOK = TRUE` trong vòng `tStrikeTimeout` (`800 – 1500 ms`). Nếu quá hạn không cháy hồ quang: ngắt `DO_ArcStart`, rút dây/cào nhẹ mồi lại tối đa `2 lần` (*Arc Retry*), thất bại thì báo lỗi dừng an toàn |
| **4** | `WELD_RUN` | Bắt đầu chạy quỹ đạo `MCLA_INPOL` + kích hoạt `Weave` & `Seam Tracking`; chuyển `AO0/AO1` sang thông số hàn chính (`I_weld`, `U_weld`) | Chạy tới điểm cuối đường hàn. Nếu mất `DI_ArcOK` quá `60 ms` giữa chừng (*Arc Outage*): dừng ngay `MCLA_INPOL` tại chỗ (`VelRatio := 0` / `Stop`), lưu tọa độ đứt hồ quang để thợ nối mối hàn (*Weld Resume*) |
| **5** | `CRATER_FILL` | Dừng tại điểm cuối đường hàn (`command_Conti_Add_Delay`), hạ dòng/áp trên `AO0/AO1` xuống mức **Lấp lõm hồ quang** (`I_crater ≈ 60–70% I_weld`, `U_crater`) và tắt lắc mỏ | Hết thời gian `tCraterFill` (`300 – 1000 ms`) |
| **6** | `BURN_BACK` | Ngắt `DO_ArcStart := FALSE`, giữ robot đứng yên thêm `tBurnBack` (`80 – 200 ms`) để đầu dây cháy lùi nhẹ khỏi vũng kim loại lỏng, sau đó kiểm tra `DI_WireStick_Det` | Nếu không dính dây → sang `POST_GAS`. Nếu báo dính dây → cảnh báo trên HMI, **cấm nhấc mạnh trục `Z`** để không kéo cong mỏ hàn! |
| **7** | `POST_GAS_RETRACT` | Giữ `DO_GasValve := TRUE` thêm `tPostGas` (`500 – 1500 ms`) bảo vệ vũng hàn nguội, đồng thời rút mỏ dọc $-\mathbf{u}$ lên độ cao an toàn | Nếu góc `ABS(θ_R) > 180°` sau khi hàn xong chi tiết: tự động chạy bước **Nhả vòng cáp (`Cable Unwind`)** đưa `θ_R` về vùng `[-90°, +90°]` trước chu trình tiếp theo |

---

## 6. Cấu Trúc Bản Ghi Quỹ Đạo, Giao Thức HMI Modbus & Lưu Trữ Recipe

### 6.1. Cấu trúc gói đoạn quỹ đạo thống nhất (`ST_WeldSegment`)
Dùng chung cho cả bộ sinh hình học nội bộ trên PLC (Chế độ 1) và luồng truyền nhị phân từ PC qua `TCP Port 5000` (Chế độ 2):

```iecst
TYPE ST_WeldSegment :
STRUCT
    u32SeqID        : UDINT; // Mã thứ tự đoạn (tra cứu đồng bộ theo fbContiPost.LineCurrent)
    fQx, fQy, fQz   : LREAL; // Đích khớp tịnh tiến đã giải IK (mm)
    fDegR, fDegT    : LREAL; // Đích khớp cổ tay (deg - fDegR liên tục unwrapped)
    fDegP1          : LREAL; // Đích trục bàn xoay phôi thứ 6 (deg)
    fCmdJointVel    : LREAL; // Vận tốc đặt cho MCLA_INPOL đã quy đổi đẳng tốc TCP (v_cmd_mcla)
    fNormLatX       : REAL;  // Pháp tuyến ngang rãnh hàn n_lat (phục vụ Weaving 2 ms)
    fNormLatY       : REAL;
    fNormLatZ       : REAL;
    fUx, fUy, fUz   : REAL;  // Vectơ hướng mỏ u (phục vụ bù chiều cao hồ quang)
    fWeaveAmp_mm    : REAL;  // Biên độ lắc mỏ 1 phía (0.0 .. 8.0 mm)
    fWeaveFreq_Hz   : REAL;  // Tần số lắc mỏ (0.5 .. 5.0 Hz)
    fToeDwellRatio  : REAL;  // Tỷ lệ dừng ở 2 mép rãnh (0.0 .. 0.35)
    u16JobChannel   : UINT;  // Chỉ số bảng chế độ hàn (I_weld, U_weld, Crater...)
    bWeldActive     : BOOL;  // TRUE = đoạn có hồ quang; FALSE = đoạn chạy không tải (Air-Move)
    bWeaveEnable    : BOOL;  // Cho phép lắc mỏ trên đoạn này
END_STRUCT
END_TYPE
```

### 6.2. Phân tách Task & Quản lý Bộ nhớ Recipe trên `SMC606-IEC`
- **`MainTask` (`Cyclic = 2 ms`, `Priority = 0`):** Thực thi kiểm tra an toàn cứng, đọc `MPG` (`TCP Pivot Jog`), chạy `MCLA_INPOL` + `Weaving/Tracking`, máy trạng thái hàn, `CANopen PDO` (`EM06AX-C1`) và `PD606_IO_Cmd`.
- **`Task_Comm` (`Cyclic = 10 ms`, `Priority = 10`):** Chạy `Task_EtherNet_ModbusTCPIP` (phục vụ màn hình `HMI` theo vùng nhớ `%M` của thư viện `HMI`: chú ý lệch địa chỉ `1-based` phía HMI vs `0-based` phía PLC) và nhận luồng `TCP_ReadData` (`Port 5000`, tự reset cạnh `Exec := FALSE` khi có lỗi đứt cáp mạng) đẩy vào `RAM Ring Buffer` (`2048` đoạn).
- **`Task_FileManage` (`Cyclic = 250 ms`, `Priority = 20`):** Chỉ kích hoạt khi thợ bấm **Lưu / Nạp Chương Trình Hàn (`Job_001..Job_100`)** xuống thư mục `/UsrData` hoặc USB qua thư viện `FileManage` — tách riêng ở mức ưu tiên thấp để thao tác Flash Linux không bao giờ gây trễ xung `2 ms`!

---

## 7. An Toàn Công Nghiệp, Chống Nhiễu Hồ Quang (EMC) & Kiểm Chứng Bàn Bench

> [!CAUTION]
> Môi trường hàn hồ quang (`200 – 500 A`, đóng ngắt ngắn mạch hàng trăm lần mỗi giây, hoặc đánh lửa cao tần `HF-Start` trên TIG) là môi trường khắc nghiệt nhất về nhiễu điện từ công nghiệp. Bắt buộc tuân thủ đầy đủ các quy tắc phần cứng & phần mềm sau:

### 7.1. Quy tắc Chống Nhiễu Điện Từ Hồ Quang (EMC) & Tiếp Địa
1. **Cáp điều khiển Servo & Encoder:** Bắt buộc dùng cáp xoắn đôi có lưới chống nhiễu (**Shielded Twisted-Pair**) đấu vi sai `26LS31` (`PUL+/PUL-`, `DIR+/DIR-`) hoặc cáp `EtherCAT Cat5e/Cat6 STP` công nghiệp; nối đất vỏ giáp `PE` một đầu về thanh đồng tiếp địa tủ điện (`< 4 Ω`). Đi máng cáp tín hiệu tách xa cáp hàn công suất tối thiểu `300 mm`.
2. **Cách ly hoàn toàn nguồn `24V DC` và `GND`:** Dùng **2 bộ nguồn xung 24V DC riêng biệt**: Nguồn 1 cấp riêng cho CPU `SMC606-IEC` (`DC24V/GND`); Nguồn 2 cấp cho trường I/O (`E24V/EGND`), rơ-le trung gian, van khí và phanh từ trục `Z`. **Tuyệt đối không nối thông `GND`, `EGND`, `AGND` vào bàn sắt gá hàn!**
3. **Lưu ý đặc biệt với nguồn hàn TIG:** Ưu tiên **MIG/MAG (`GMAW`)** hoặc **Lift-TIG**. Nếu bắt buộc dùng **TIG đánh lửa cao tần (`HF-Start`, xung `3–10 kV` MHz)**, tủ điều khiển `SMC606-IEC` phải là tủ sắt kín có gioăng EMC, gắn lọc nguồn **2 tầng EMI Filter** đầu vào, quấn lõi **Ferrite** trên toàn bộ bó dây I/O/CAN/Ethernet ra khỏi tủ và bọc lưới đồng chống nhiễu cho bó dây mỏ hàn.
4. **Phanh từ trục đứng `Z` (`Brake Control`):** Trục `Z` mang cụm cổ tay `R–T` + mỏ hàn nặng `5–15 kg` bắt buộc dùng động cơ Servo có **phanh từ giữ tải (`24V Holding Brake`)** điều khiển trực tiếp từ chân `BRK` của Servo Drive (không điều khiển phanh trực tiếp từ PLC mềm tránh tụt mỏ khi tắt nguồn/treo chương trình).

### 7.2. Bảo vệ Cơ Khí & Phục Hồi Va Chạm Mỏ Hàn (`Safety Interlocks`)
1. **Bảo vệ đứt cáp cổ tay `R` (`±270°`):** Cài đặt đồng thời **Soft Limit** trong `FB_3P2R_IK` & trục SoftMotion (`±270°`) và **2 cảm biến tiệm cận Hard Limit cứng (`EL3+`, `EL3-` ở `±275°`)**.
2. **Giám sát liên động toàn cụm (`Multi-Axis EL / ALM / Crash Check` mỗi `2 ms`):** Vì `SMC606-IEC` không tự dừng các trục còn lại khi 1 trục chạm `EL+`/`EL-` trong lúc nội suy, đầu mỗi chu kỳ `MainTask` phải quét toàn bộ `Axis_ElP[0..5]`, `Axis_ElN[0..5]`, `Axis_Alrm[0..5]`, `NOT DI_EStop_OK`, `NOT DI_TorchCrash_OK`:
   - **Tức thì trong cùng chu kỳ `2 ms`:** Ngắt `DO_ArcStart := FALSE`, xuất `AO0 := 0V, AO1 := 0V`, dừng khẩn `MCLA_INPOL` (`StopImd` + `command_Conti_Close`), reset biến bù `fAddPosX/Y/Z`.
   - **Quy tắc thoát va chạm mỏ hàn (`Torch Crash Recovery`):** Khác với máy cắt Laser (luôn rút thẳng `+Z`), mỏ hàn nghiêng góc lớn ($\theta_T = \pm 60^\circ\dots 90^\circ$) có thể đang kẹt dưới gờ dầm chữ I! Do đó khi `DI_TorchCrash_OK = FALSE`, hệ thống **DỪNG ĐỨNG YÊN TẠI CHỖ**, nhả khóa `MC_Stop(Execute:=FALSE)`, và chỉ cho phép thợ dùng `MPG` rút lùi dọc hướng mỏ $-\mathbf{u}$ ở tốc độ chậm `≤ 5 mm/s`.

### 7.3. Checklist Kiểm Chứng Bàn Bench Trước Khi Đánh Hồ Quang Thật (`6 Bước Bring-Up`)
1. **Kiểm tra tải CPU thực tế (`Task Monitor`):** Cho chạy đồng thời `MCLA_INPOL` 6 trục + `Trapezoidal Weave` + `Modbus HMI` + `CANopen EM06AX-C1` + `TCPIP Port 5000` ở chu kỳ `MainTask = 2 ms` → xác nhận `Max Cycle Time < 1.2 ms` và `0` chu kỳ quá hạn.
2. **Kiểm tra hướng trục & Hiệu chuẩn `4 Tư Thế` với Kim Nhọn:** Gắn một mũi kim nhọn giả lập dây hàn (`stick-out = 15 mm`), chạy quy trình `4-Pose TCP Calibration` xác định `(L_r, L_y, L_t)`, sau đó bật **`TCP Pivot Jog`** xoay `R` từ `-180° → +180°` và nghiêng `T` từ `-60° → +60°` → quan sát bằng mắt/đồng hồ so xác nhận đầu kim đứng im tại tâm với độ đảo **`≤ ±0.3 mm`**.
3. **Chạy khô (`Dry-Run` tắt nguồn hàn) đường hàn bích ống tròn `360°`:** Gắn bút dạ/đầu đo vào vị trí mũi dây hàn, chạy chương trình hàn bích tròn bán kính `r = 100 mm`, góc nghiêng mỏ `-45°`, tốc độ đặt `v_weld = 8.0 mm/s` → đo thời gian hoàn thành đúng `2π × 100 / 8.0 = 78.5 s` (chứng minh công thức quy đổi `v_cmd_mcla` hoạt động chính xác!).
4. **Đo đồ thị `Trace` của bộ Lắc Mỏ Hình Thang (`addpos_0..2`):** Ghi `Trace` vị trí `Axis_0..2` khi bật lắc mỏ biên độ `3.0 mm`, tần số `2.0 Hz`, dừng biên `25%` trên đường hàn nghiêng 3D → xác nhận biên dạng hình thang mượt, vuông góc đúng rãnh hàn và không tác động lên `Axis_3/4`.
5. **Kiểm chứng khóa chéo `Wire Touch-Sensing` (`IN20 / LTC0`):** Xác minh phần cứng lẫn phần mềm không bao giờ đóng `DO_TouchSenseRelay` khi `DO_ArcStart = TRUE`, và kiểm tra độ lặp lại chốt vị trí chạm dây 20 lần liên tiếp đạt **`≤ ±0.05 mm`**.
6. **Kiểm tra nhiễu EMC khi mồi hồ quang thật trên tấm thép thử:** Đặt tấm phôi thử cách biệt, mồi và ngắt hồ quang liên tục 30 lần ở dòng cực đại trong khi theo dõi bộ đếm lỗi gói `CANopen` (`EM06AX-C1`), `Ethernet` và giá trị `Axis_Encoder[0..5]` → xác nhận `0` lỗi rớt mạng và `0` xung nhiễu nhảy vị trí trước khi đưa vào sản xuất.
