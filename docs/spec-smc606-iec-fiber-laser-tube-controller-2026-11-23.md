# Đặc Tả Kiến Trúc Bộ Điều Khiển Máy Cắt Ống Fiber Laser (Tròn & Vuông) Trên Nền Tảng Leadshine `SMC606-IEC` (V2)

- **Ngày lập:** 2026-11-23 | **Cập nhật V2:** 2026-11-24 *(đã đối chiếu và chuẩn hóa 100% theo 6/6 PDF IEC & 73/73 project mẫu trong [SMC606_IEC_CAPABILITY_GUIDE.md](../smc606%20docs/SMC606_IEC_CAPABILITY_GUIDE.md))*
- **Tài liệu phần cứng đồng hành:** [spec-diy-bcl-amp-stm32g4-height-sensor-bridge-2026-11-23.md](./spec-diy-bcl-amp-stm32g4-height-sensor-bridge-2026-11-23.md)
- **Đối tượng sử dụng:** Kỹ sư hệ thống & AI phát triển phần mềm điều khiển máy cắt ống Fiber Laser (PC CAM/HMI + PLC Motion Kernel)
- **Phần cứng điều khiển trung tâm đã xác minh thực tế:** Leadshine `SMC606s v1.1` — Phiên bản firmware **`SMC606-IEC` (`CODESYS V3.5` Runtime)**
- **Phạm vi công suất & Động học mục tiêu:** Nguồn Fiber Laser `<= 3 kW`, cắt ống tròn & ống hộp vuông/chữ nhật, tốc độ quay mâm cặp tối ưu `35 – 60 rpm`

---

## 1. Hồ Sơ Phần Cứng Thực Tế & Ràng Buộc Bắt Buộc Của `SMC606-IEC`

> [!IMPORTANT]
> **Ràng buộc bắt buộc cho AI viết phần mềm:** Bo mạch thực tế là bản **`SMC606-IEC` chạy Embedded Linux + CODESYS V3.5 SoftMotion Runtime**, **KHÔNG PHẢI** bản `SMC606-BAS` (BASIC).
> - **TUYỆT ĐỐI KHÔNG** thiết kế phần mềm PC điều khiển chuyển động qua `LTSMC.dll` (`smc_pmove_unit`, `smc_line_unit`, `smc_conti_*`...) — trên `SMC606-IEC`, `LTSMC.dll` không có API chuyển động (chỉ hỗ trợ đọc/ghi thanh ghi Modbus `0x/4x` nếu PLC gọi `Task_EtherNet_API`, còn mặc định sẽ trả lỗi kết nối `8`).
> - Toàn bộ điều khiển thời gian thực phải viết bằng **IEC 61131-3 (`Structured Text - ST`)** trong **SMC IEC Studio** nạp qua cổng `TCP 11740`, dùng bộ thư viện chính hãng Leadshine (`SMC606`, `MCLA_INPOL`, `SM3_Basic`, `TCPIP`, `#IpoLibModule`, `SMC_Communication`, `HMI`).
> - Giao tiếp PC ↔ PLC dùng **Raw TCP Socket (`TCPIP`, port `5000`)** để stream quỹ đạo trực tiếp vào RAM Ring Buffer và **Modbus TCP (`HMI`/`SMC_Communication`, port `502`)** cho điều khiển/giám sát. *(Không dùng `FTP` + `FileManage` làm luồng stream chính khi đang cắt để tránh blocking `250 ms` và mòn Flash).*

### 1.1. Thông số định danh mạng & Hệ điều hành trên bo
| Hạng mục | Giá trị thực tế đã xác minh | Ghi chú triển khai |
|---|---|---|
| **Model phần cứng / Firmware** | `SMC606s v1.1` / **`SMC606-IEC`** (`Target 3.5.7.0`, ID `109D 0002`) | Kiến trúc SoC TI Sitara ARM `1 GHz` + FPGA |
| **Hệ điều hành nhúng & Bộ nhớ** | `Leadshine-MC-Controller` (`Arago 2011.09` Linux), `128 MB RAM`, `64 MB Flash`, `64 KB Retain NV` | **Biến `PERSISTENT RETAIN` chỉ bền với kiểu `32-bit/64-bit`** (`DINT`, `UDINT`, `DWORD`, `REAL`, `LREAL`, `TIME`); tránh lưu `BOOL`/`INT`/`BYTE` |
| **Chu kỳ Task Motion chuẩn** | **`2 ms` (`500 Hz`, `prio = 0`)** *(khớp `LookAhead0.project` dùng `MCLA_INPOL`)* | **Không mặc định ép `500 µs – 1 ms`** (500 µs là mốc firmware bản BASIC); chỉ cân nhắc hạ `1 ms` sau khi đo `Max Cycle Time` thực tế trên bo còn dư ≥ 40% tải CPU |
| **Địa chỉ MAC / IP mặc định** | MAC `FA-30-A2-D8-1A-98` / IP mặc định `192.168.1.3` (`255.255.255.0`) | Đổi sang IP tĩnh riêng (vd `192.168.1.202`) bằng `TCP_SetIpAddress` (FW ≥ V1.05 lưu ngay) để tránh trùng IP LAN (lỗi `8`/`258`) |
| **Các cổng TCP trên bo** | `11740` (CODESYS V3), `502` (Modbus TCP), `5000` (Raw TCP stream do PLC mở), `21` (FTP dự phòng lưu recipe) | Cổng `Ethernet` là lỗ RJ45 **trên cùng** sát khe USB |

### 1.2. Tài nguyên điều khiển & I/O phần cứng của `SMC606-IEC`
- **Trục phát xung nội suy (`Pulse/Dir`):** `6 trục` (`Axis_0..Axis_5` qua `SM_Drive_Virtual`), tần số xung `0.1 Hz – 2 MHz` (`±0.1 Hz`), thanh ghi vị trí `32-bit` có dấu.
- **Ngõ vào Encoder tốc độ cao:** `6 kênh` vi sai RS422 (`EA+/EA-, EB+/EB-, EZ+/EZ-`, tối đa `4 MHz`, đọc qua `Axis_Encoder[0..5]`) + `1 cổng tay quay MPG` (không cách ly; FW ≥ V3.0 hỗ trợ dùng làm encoder thứ 7 qua `HandWheel_AsEncoder_GetVal`).
- **Trường truyền thông công nghiệp:**
  - `Ethernet LAN` (`100 Mbps`): CODESYS / Raw TCP (`TCPIP`, tối đa 50 client) / Modbus TCP (`HMI`).
  - `CAN-0` (`1 Mbps`): **`CANopen Master`** nối bo cầu nối `STM32G4` (`Node_ID = 10`).
  - `EtherCAT` (`eth1`, RJ45 dưới cùng): **`EtherCAT Master`** (`250 µs – 4 ms`, CiA-402 CoE / Remote I/O). *(Nếu dùng EtherCAT, `EtherCAT_Task` phải nằm chung `MainTask` `prio = 0` và bật `Always update variables = Enabled 2`).*
  - `RS232` & `RS485`: Modbus RTU / Free Protocol (`2400 – 115200 bps`).
- **Digital I/O cách ly quang:** `24 Inputs` (`IN[0..23]`, `24V DC`, `2.5 mA`), `18 Outputs` transistor (`OUT[0..17]`, `500 mA`, `24V DC`, Open-Drain) — **TOÀN BỘ TÍCH CỰC MỨC THẤP (`TRUE` = kéo xuống `EGND`, `FALSE` = hở/cao)**.
- **Tài nguyên FPGA chuyên dụng & Giới hạn thực tế cần nắm rõ:**
  - **PWM phần cứng (`PWM0`, `PWM1`):** `2 kênh` độc lập, `1 Hz – 500 kHz`, duty `0 – 100%`, **biên độ `5V` cách ly** (`PWM_SetVal`). *(Lưu ý: nếu nguồn Laser yêu cầu PWM mức `24V` hoặc `PWM_SetVal` bị bước nhảy 1% / glitch khi đổi liên tục mỗi `2 ms`, chuyển mạch đệm 24V hoặc chuyển phát PWM 16-bit sang `STM32G4` qua CANopen).*
  - **Hardware Position Compare (`CMP0`→`OUT16`, `CMP1`→`OUT17`):** Độ trễ `1 µs`, opto ≤ `200 kHz`, FIFO `128/256` điểm, Linear `128` điểm — **chỉ là bộ so sánh 1D gắn vào 1 trục đơn lẻ** (dùng cho *Fly-cutting* thẳng 1 trục; không dùng cho quỹ đạo 3D đổi chiều).
  - **High-Speed Position Latch (`LTC0..LTC3` ↔ `IN20..IN23`):** Sai số chốt vị trí **`~1 xung`**, hỗ trợ lọc nhiễu `≥ 1 µs` & FIFO 256 mẫu qua **API mới** (`HighSpeedLatch_SetWorkMode` / `SetSource` / `ReadState` / `ReadVal`). **Không dùng `MC_TouchProbe` cho trục xung `SM_Drive_Virtual`.**
  - **Thiếu sót trên domino gốc:** Không có sẵn chân `Analog 0–10V` → giải quyết bằng **Bo cầu nối DIY `STM32G4 Laser Smart-Bridge`** qua `CAN-0`.

### 1.3. Quy ước bắt buộc của thư viện Leadshine (Tránh lỗi biên dịch & vận hành)
1. **Giữ thiết bị `M_Trg` & gọi `PD606_IO_Cmd` ở cuối MỖI chu kỳ `MainTask`:** Không gọi = không xuất xung và không cập nhật I/O FPGA.
2. **Bật Servo 2 bước:** `Axis_SetServOn(AxisNum:=n, Enable:=TRUE)` (chân cứng `SRVON`) **VÀ** `MC_Power(Axis:=..., Enable:=TRUE, bRegulatorOn:=TRUE, bDriveStart:=TRUE)` (trục ảo SoftMotion).
3. **Khóa đồng bộ phiên bản Device/Library:** Dùng nhất quán cặp **`3.5.9.50` (Device + Thư viện chung) + `4.1.0.0` (SoftMotion)** cho dự án mới, hoặc giữ nguyên **`3.5.5.20 / 3.5.5.0 / 3.5.5.0`** nếu tái sử dụng project mẫu cũ (trộn phiên bản sẽ gây lỗi `C0180`/`C0136`).
4. **Giữ nguyên các lỗi chính tả gốc trong thư viện Leadshine (viết đúng tiếng Anh sẽ lỗi biên dịch):**
   - `PD606_IO_Cmd`: `LimtAxisSpeedJump`
   - `MCLA_INPOL.command_set_config_paras`: `TrojecityError`, `LookAhead_Inable`, và **`Sample_period` tính bằng `ms` (`LREAL`, vd `2.0`)** — KHÔNG phải `µs`!
   - `TCPIP`: `IpSegmengt1..4`
5. **Nhả khóa `MC_Stop`:** Sau khi `MC_Stop.Done = TRUE`, bắt buộc gọi thêm `MC_Stop(Axis:=..., Execute:=FALSE)` để tránh lỗi `SMC_BLOCKING_MC_STOP_WASNT_CALLED (184)`.

---

## 2. Quy Hoạch Phân Bổ Trục, I/O & Phạm Vi Vận Hành (`<= 3 kW`)

### 2.1. Phạm vi công nghệ tối ưu (Design Envelope)
- **Nguồn cắt:** Fiber Laser `1.0 kW – 3.0 kW` (Raycus / Maxphotonics / IPG), chiều dày thành ống điển hình `0.8 – 6.0 mm` (thép đen `O2`, inox/kẽm `N2`/khí nén).
- **Tốc độ quay mâm cặp thiết kế:** **`35 – 60 rpm`** (giảm tải gia tốc ly tâm/lật góc $\propto \omega^2$ đi ~`7 lần` so với mức `120 rpm`, vừa khít tốc độ cắt vật lý tại góc bo `R` của nguồn `<= 3 kW` là `25 – 60 mm/s` và chu kỳ điều khiển chuẩn **`2 ms`** của `SMC606-IEC`, tương ứng độ phân giải không gian `0.05 – 0.12 mm/scan`).

### 2.2. Sơ đồ ánh xạ 6 trục & tài nguyên tốc độ cao trên `SMC606-IEC`

| Tài nguyên | Tên trục / Kênh | Vai trò trên máy cắt ống | Chế độ điều khiển chuẩn trong CODESYS (`SMC606-IEC`) |
|---|---|---|---|
| **Axis 0** | `X` (`Axis_0`) | Dịch ngang đầu cắt Laser vuông góc tâm ống | Nội suy Look-Ahead **`MCLA_INPOL`** (`AxisX`, `mm`) |
| **Axis 1** | `Y` (`Axis_1`) | Trục cấp/đẩy phôi ống dọc thân máy | Nội suy Look-Ahead **`MCLA_INPOL`** (`AxisY`, `mm`) |
| **Axis 2** | `Z` (`Axis_2`) | Trục nâng hạ mỏ cắt Laser | **Hybrid không xung đột trục:** `Z_cam` nội suy trong **`MCLA_INPOL`** (`AxisZ`) **+** bù chiều cao tức thời trực tiếp vào chân **`Conti_post_interpolation.addpos_2`**! |
| **Axis 3** | `A1` (`Axis_3`) | Mâm cặp chính (xoay phôi ống) | Nội suy **`MCLA_INPOL`** (`AxisA`, tọa độ **góc liên tục đã unwrap**, **KHÔNG đặt Modulo `360°`**) |
| **Axis 4** | `A2` (`Axis_4`) | Mâm cặp phụ (nếu máy 2 mâm cặp kẹp ống dài) | **Ưu tiên 1:** Đưa vào **`MCLA_INPOL`** (`AxisB`) cùng mục tiêu với `A1` (**trễ pha = 0**). **Lựa chọn 2:** Khóa **`MC_GearIn` (`1:1`)** theo `A1` (kiểm tra trễ 1 chu kỳ) |
| **Axis 5** | `U_Support` (`Axis_5`) | Bàn đỡ ống tự động bù võng (tùy chọn) | Đưa vào `AxisC` của `MCLA_INPOL` hoặc điều khiển độc lập theo góc `A1` (open-loop / EtherCAT nếu `ENC 5` cấp cho `H_Sensor`) |
| **ENC 5** *(hoặc MPG ENC)* | `H_Sensor` | **Đọc chiều cao bép cắt tức thời (`1 xung = 1 µm`)** | `Encoder_SetWorkMode(EncoderNum:=5, SetWorkMode:=0)` → đọc `Axis_Encoder[5]` từ bo DIY `STM32G4` (RS422 AB). *(Nếu `U_Support` cần `ENC 5`, chuyển `H_Sensor` sang cổng Handwheel `ENC` DB25 qua `HandWheel_AsEncoder_GetVal`, FW ≥ V3.0)* |
| **PWM 0** *(hoặc STM32G4)* | `LASER_PWM` | Điều biến công suất tia Laser theo vận tốc $P(v)$ | `PWM_SetVal(PWMNum:=0, Frequency:=5000..20000, Ratio:=...)` (5V cách ly; kiểm tra tầng đệm `24V` & độ mượt thực tế, dự phòng đẩy sang PWM 16-bit trên `STM32G4`) |
| **DO / `CMP0`** | `LASER_GATE` | Đóng/mở cổng tia Laser | **Cắt 3D ống hộp:** đồng bộ qua **`MCLA_INPOL.command_Conti_Add_Io_Action`** (kèm khóa vận tốc `Zero-Speed`). **Fly-cutting 1 trục thẳng:** dùng phần cứng **`CMP0` (`OUT16`, `1 µs`)** |
| **IN20 (`LTC0`)** | `TIP_TOUCH` | Báo chạm bép cắt / Cắt khẩn va chạm | **Đấu cứng vào `IN20..IN23` (`LTC0..3`)** → chốt vị trí dò tâm bằng **`HighSpeedLatch-NEW`** (`~1 xung`) & ngắt khẩn khi đang cắt |

---

## 3. Kiến Trúc Phần Mềm 2 Tầng: "PC Tính Nặng – PLC Chạy Cứng"

Để CPU ARM `1 GHz` (`Arago 2011.09`) của `SMC606-IEC` chạy ổn định không bị *Task Overrun / Jitter* khi cắt giao tuyến 3D dày đặc, hệ thống phân chia ranh giới như sau:

```mermaid
flowchart LR
    subgraph PC["Tầng 1: Phần Mềm PC (Python / C++ CAM & HMI)"]
        CAD["Đọc file ống 3D / DXF<br/>& Tham số ống (W, H, R, t)"] --> PROBE_CALC["Giải bài toán Lệch tâm<br/>(ex, ez, twist) từ điểm chạm"]
        PROBE_CALC --> IK["Động học ngược Ống Hộp<br/>Unwrap góc A & Giới hạn góc R"]
        IK --> ZCAM["Sinh luồng gói ST_TrajSegment:<br/>X, Y, Z_cam, A_unwrapped, Feed, Power, LaserOn, FreezeZ"]
    end

    subgraph PLC["Tầng 2: SMC606-IEC (CODESYS V3.5 - MainTask 2 ms, prio 0)"]
        TCPBUF["TCP_SetServer (Port 5000)<br/>RAM Ring Buffer + CRC32"] --> MCLA["MCLA_INPOL (Look-Ahead 5000 đoạn)<br/>Pre/Post Interpolation X-Y-Z-A1(-A2)"]
        ZLOOP["Bộ cộng bù chiều cao (2 ms):<br/>addpos_2 = fDeltaZ_Cmd (clamp v,a)"] --> MCLA
        MCLA -- "CurVel + Add_Io_Action" --> PLOOP["Điều biến P(v) & Zero-Speed Gate:<br/>PWM_SetVal / CANopen PDO"]
        SAFE["An toàn cứng: E-Stop, EL/ALM đa trục,<br/>Tip Crash Trip, Chuck Sync, Gas OK"] --> MCLA
        MCLA --> FPGA["PD606_IO_Cmd (M_Trg FPGA)<br/>Xuất xung 2 MHz + Đọc IN/ENC"]
    end

    subgraph BRIDGE["Bo DIY STM32G4 Smart-Bridge"]
        BCL["Đọc BCL-AMP (0.5 ms)<br/>Lọc nhiễu Plasma + LUT 50 điểm"]
        DAC["2x DAC 0-10V (Watchdog 6-10 ms):<br/>Laser Peak Power & Gas Valve"]
    end

    ZCAM -- "Raw TCP Stream (Port 5000)<br/>Gói nhị phân + CRC32" --> TCPBUF
    PC <-- "Modbus TCP (Port 502 / HMI lib)<br/>Lệnh vận hành & Telemetry 20-50 Hz" --> PLC
    BCL -- "RS422 AB (ENC5)<br/>1 pulse = 1 um (0 us delay)" --> ZLOOP
    BCL -- "Fast Opto TIP_TOUCH -> IN20 (LTC0)" --> SAFE
    PLC <-- "CANopen 1 Mbps (CAN-0)<br/>RPDO1/TPDO1 mỗi 2 ms" --> DAC
```

---

## 4. Đặc Tả 4 Thuật Toán Cốt Lõi Cho AI Viết Phần Mềm

### 4.1. Thuật toán Dò Tâm & Góc Nghiêng Ống Hộp (`4-Face Touch Centering` dùng `HighSpeedLatch-NEW`)
Ống thép hộp ngoài thực tế luôn bị cong và lệch tâm kẹp $(e_x, e_z)$ trên mâm cặp. Trước khi cắt mỗi cây ống:
1. Xoay `A1` về `0°`, dịch `X = 0`, trang bị chốt cứng trên kênh **`LTC0` (`IN20`)** theo đúng quy trình `HighSpeedLatch-NEW.project`:
   - Chu kỳ 1: `HighSpeedLatch_SetWorkMode(LatchChannel:=0, ClearLatch:=TRUE, ...)` (xóa cờ cũ).
   - Chu kỳ 2: `HighSpeedLatch_SetWorkMode(LatchChannel:=0, ClearLatch:=FALSE, SetMod:=0, SelFollow:=1, SetFilterTime:=50)` (chốt đơn điểm, lọc `50 µs`).
   - Chu kỳ 3: `HighSpeedLatch_SetSource(LatchChannel:=0, AxisNum:=2, SetSource:=0)` (chốt vị trí lệnh trục `Z = Axis_2`, hoặc `SetSource:=1` nếu trục `Z` có encoder phản hồi).
2. Hạ chậm trục `Z` (`5–10 mm/s`, `MC_MoveVelocity`) cho tới khi `HighSpeedLatch_ReadState(LatchChannel:=0)` trả `LatchState = TRUE` → đọc `Z_0` qua `HighSpeedLatch_ReadVal(LatchChannel:=0, AxisNum:=2)` (sai số ~1 xung).
3. Dừng trục `Z` bằng `MC_Stop` → **chờ `MC_Stop.Done = TRUE` rồi bắt buộc gọi `MC_Stop(Axis:=Axis_2, Execute:=FALSE)`** để nhả khóa trục trước khi rút `Z` lên vị trí an toàn.
4. Lặp lại ở `A1 = 90°, 180°, 270°` (và quét thêm 2 điểm `X1, X2` trên mặt `0°` để đo góc nghiêng $\theta_0$).
5. Tính độ lệch tâm thực tế trên mặt cắt ngang ống:
   $$e_z = \frac{Z_{0^\circ} - Z_{180^\circ}}{2}, \qquad e_x = \frac{Z_{90^\circ} - Z_{270^\circ}}{2}$$
6. Gửi `(e_x, e_z, θ_0)` về PC qua Modbus TCP / Raw TCP để PC dịch tâm quay và tái tính `Z_cam` trước khi stream quỹ đạo cắt.

### 4.2. Động học Ngược Ống Vuông, Unwrap Góc `A` & Quy hoạch Vận tốc qua Góc Bo `R` (Chạy trên PC CAM)
Với ống chữ nhật kích thước $W \times H$, bán kính góc bo ngoài $R$ (thường $R \in [1.5t, 2.5t]$):
- **Mặt phẳng:** Chủ yếu dịch chuyển `X` và `Y` (`A` đứng yên).
- **Góc bo `R`:** Mâm cặp `A` xoay góc $\Delta A = 90^\circ$ đồng thời `X` và `Z_cam` phối hợp giữ tia laser vuông góc (hoặc nghiêng góc cắt định trước) so với tiếp tuyến góc bo.
- **Bắt buộc Unwrap góc quay `A`:** Vì `MCLA_INPOL` nội suy tuyến tính không hỗ trợ modulo `360°`, PC CAM **phải xuất tọa độ `fA` liên tục (unwrapped)** và quy đổi hệ số `axis_equ[3]` nhất quán với tốc độ tiến dao.
- **Giới hạn vận tốc dài bề mặt ($v_{\text{surface}}$):**
  $$v_{\text{surface}} = \sqrt{\dot{X}^2 + \dot{Y}^2 + \left(R_{\text{local}}(A)\cdot \dot{A}\right)^2} \le v_{\text{corner\_max}}$$
  Với nguồn `<= 3 kW`, đặt $v_{\text{corner\_max}} \in [25, 60]\text{ mm/s}$ và giới hạn tốc độ góc $|\dot{A}| \le 360^\circ/\text{s}$ (`60 rpm`).

### 4.3. Nội suy `MCLA_INPOL` & Điều khiển Chiều cao Lai qua `addpos_2` (`MainTask = 2 ms`)
Đây là kiến trúc đã xác minh trên thư viện thật `MCLA_INPOL` (`LookAhead0.project`) giúp **không bao giờ xung đột quyền điều khiển trục `Z` và không đâm gãy bép khi lật góc bo `R` hay đi qua lỗ rỗng**:

**1) Cấu trúc bản ghi quỹ đạo truyền từ PC (`ST_TrajSegment`, kích thước cố định, kèm CRC32 theo block):**
```iecst
TYPE ST_TrajSegment :
STRUCT
    u32SeqID    : UDINT;  // Số thứ tự đoạn (đồng bộ với LineCurrent để đọc bFreezeZ / fPowerNom)
    fX          : LREAL;  // mm (đích tuyệt đối)
    fY          : LREAL;  // mm
    fZ_Cam      : LREAL;  // mm - Chiều cao bề mặt ống lý thuyết đã bù lệch tâm (ex, ez)
    fA          : LREAL;  // deg - Góc liên tục đã unwrap (KHÔNG modulo 360)
    fFeedrate   : LREAL;  // mm/s - Vận tốc mục tiêu đoạn
    fPowerNom   : REAL;   // % (0..100) - Công suất danh định đoạn
    fCornerBoost: REAL;   // Hệ số tăng công suất góc (1.00 .. 1.20)
    bLaserOn    : BOOL;   // Cho phép mở tia (nạp kèm command_Conti_Add_Io_Action)
    bFreezeZ    : BOOL;   // TRUE khi ở vùng góc bo R hoặc cắt đè qua khe/lỗ rỗng!
END_STRUCT
END_TYPE
```

**2) Chu trình khởi tạo 8 bước bắt buộc của `MCLA_INPOL` (1 lần trước khi chạy job):**
1. `command_MCLA_Init_Module(bExec:=1, In:=ADR(IN[0]), Out:=ADR(OUT[0]))` → chờ `bDone = TRUE`.
2. `Command_Conti_Open_List(m_iliner:=0, bExec:=1, axis_num:=4, ...)` *(hoặc `5` nếu gộp `A2`)* → **chờ `bDone = TRUE` (mất 2 chu kỳ quét)**.
3. `command_set_config_paras(m_iliner:=0, bExec:=1, LookaheadSegments:=200..5000, TrojecityError:=..., MaxAcc:=..., Motion_acc:=..., Plan_Mode:=1, StopTime:=..., Smooth_Time:=..., Sample_period:=2.0, LookAhead_Inable:=1, ArcLimitEnable:=1, axis_equ:=ADR(axis_equ[0]), line_opti:=1)`. *(Chú ý đúng chính tả `TrojecityError`, `LookAhead_Inable` và đơn vị `Sample_period` là `ms`)*.
4. `command_set_speed_paras(m_iliner:=0, bExec:=1, Acc_Time, Dec_Time, Start_Vel, Steady_Vel, End_Vel)`.
5. Nạp cuốn chiếu các đoạn từ RAM Ring Buffer bằng `command_Conti_Add_Line` / `command_Conti_Add_ArcHelix` + đồng bộ cổng tia bằng `command_Conti_Add_Io_Action` (nạp thêm mỗi khi `fbContiPost.remainbuffer > 50`).
6. `command_Conti_Start(m_iliner:=0, bExec:=1)`.
7. Hết job → gọi `command_Conti_Segment_End` để giảm tốc êm về điểm cuối.
8. Hoàn tất / dừng → gọi `command_Conti_Close(m_iliner:=0, bExec:=1)`.

**3) Vòng lặp thực thi trong `MainTask` (`2 ms`, `prio = 0`):**
```iecst
// 1. Đọc chiều cao bép cắt từ cổng Encoder 5 (STM32G4 phát sang: 1 xung = 1 um, độ trễ ~0 us)
fHeightMeasured_mm := DINT_TO_LREAL(Axis_Encoder[5]) * 0.001;

// 2. Tra thuộc tính công nghệ của đoạn đang chạy theo chỉ số LineCurrent
stCurSeg := GetSegmentMetaByLine(fbContiPost.LineCurrent);

// 3. Tính bù chiều cao cảm biến có khóa góc Freeze Gate & giới hạn tốc độ bước (tránh sốc cơ khí)
IF bFollowEnable AND (NOT stCurSeg.bFreezeZ) THEN
    fHeightErr_mm := fHeightMeasured_mm - fTargetStandoff_mm; // vd: 1.0 mm
    // Giới hạn lượng đổi tối đa mỗi chu kỳ 2 ms (vd: 0.10 mm/2ms = 50 mm/s)
    fStepZ_mm := LIMIT(-0.10, -(fKp_Z * fHeightErr_mm * 0.002), 0.10);
    fDeltaZ_Cmd := LIMIT(-1.5, fDeltaZ_Cmd + fStepZ_mm, 1.5);
END_IF;
// Khi stCurSeg.bFreezeZ = TRUE: fDeltaZ_Cmd giữ nguyên mượt giá trị ngay trước khi vào góc bo R!

// 4. Tiền xử lý & Phát xung nội suy MCLA_INPOL (chỉ gọi sau khi conti_mcla_init.bDone = TRUE)
IF fbMclaInit.bDone THEN
    fbContiPre(bCoor := 0);
    fbContiPost(
        AxisX := Axis_0, AxisY := Axis_1, AxisZ := Axis_2,
        AxisA := Axis_3, AxisB := Axis_4, AxisC := Axis_5,
        bCoor := 0,
        VelRatio := fFeedrateOverride,   // 0.01 .. 2.00
        addpos_0 := 0.0,
        addpos_1 := 0.0,
        addpos_2 := fDeltaZ_Cmd,         // Cộng trực tiếp độ bù chiều cao vào trục Z không xung đột!
        addpos_3 := 0.0,
        addpos_4 := 0.0,
        addpos_5 := 0.0,
        CurVel => fActualVel_mm_s,
        LineCurrent => u32CurLine,
        remainbuffer => u32RemainBuf,
        Run_State => diIpoState
    );
END_IF;

// 5. BẮT BUỘC gọi cuối mỗi chu kỳ quét để đồng bộ xung & I/O phần cứng với FPGA (M_Trg)
PD606_IO_Cmd(
    Axis0 := Axis_0, Axis1 := Axis_1, Axis2 := Axis_2,
    Axis3 := Axis_3, Axis4 := Axis_4, Axis5 := Axis_5
);
```

### 4.4. Điều biến Công Suất Tia Laser theo Vận tốc Thực $P(v)$ & Chu trình Mồi lỗ (`Piercing`)
Ở góc ống hộp, vách thép dày hơn mặt phẳng `15–30%` nhưng đầu cắt lại giảm tốc. Trong `MainTask` (`2 ms`), dùng trực tiếp vận tốc thực `fActualVel_mm_s := fbContiPost.CurVel`:
1. **Tính tỷ lệ vận tốc tức thời:**
   $$k_v = \text{LIMIT}\left(k_{\min},\; \frac{fActualVel\_mm\_s}{stCurSeg.fFeedrate},\; 1.0\right)$$
   (với $k_{\min} \approx 0.20 - 0.30$ để duy trì đứt mạch cắt ở điểm uốn vận tốc thấp).
2. **Tính `PWM Duty Cycle` tức thời:**
   $$\text{Duty}_{\text{PWM}} = \text{LIMIT}\left(0.0,\; stCurSeg.fPowerNom \cdot k_v \cdot stCurSeg.fCornerBoost,\; 100.0\right)$$
   - Xuất ra `PWM_SetVal(PWMNum:=0, Enable:=bLaserGateOut, Frequency:=u32PwmFreq_Hz, Ratio:=...)` *(hoặc truyền setpoint xuống `STM32G4` qua CANopen nếu dùng PWM 16-bit trên STM32G4)*, kết hợp điều khiển áp đỉnh `AO1 (0–10V)` và van khí `AO2 (0–10V)` qua `RPDO1` (`0x20A`).
3. **Khóa an toàn cứng (`Zero-Speed Laser Gate`):**
   - Trong chế độ cắt chạy (`Cut Mode`), nếu `fActualVel_mm_s < 0.5 mm/s` → **cưỡng bức ngắt `LASER_GATE = FALSE` ngay trong chu kỳ `2 ms`** để không đốt chảy bép cắt khi kẹt trục.
   - Chỉ duy nhất trong trạng thái **Mồi lỗ (`State = PIERCING`)** mới cho phép mở tia khi `fActualVel_mm_s = 0` theo chuỗi định thời `TON_PierceStage1 / Stage2` (nâng/hạ `Z` mồi bậc thang `3.0 mm → 1.0 mm`, đổi `AO1` & `AO2`).

---

## 5. Giao Thức Kết Nối Giữa Phần Mềm PC & `SMC606-IEC`

1. **Kênh nạp luồng quỹ đạo chính — Raw TCP Socket (`TCPIP` + `#IpoLibModule`, Port `5000`):**
   - PLC mở `TCP_SetServer` (port `5000`) + `TCP_ReadData` / `TCP_WriteData` *(khi `.Error = TRUE`, bắt buộc hạ `Exec := FALSE` 1 chu kỳ rồi bật lại để reconnect sạch theo mẫu `TCPIP-Server.project`)*.
   - PC gửi từng khung block chứa `N` bản ghi `ST_TrajSegment` kèm header độ dài + `CRC32` trực tiếp vào **RAM Ring Buffer** trên PLC (`2048–4096` đoạn).
   - PLC tự bơm từ RAM Ring Buffer vào `MCLA_INPOL` (5000 đoạn look-ahead) theo cơ chế flow-control `remainbuffer` và trả ACK số đoạn trống về PC → **chạy liên tục vô hạn số dòng, độ trễ thấp, không ghi mòn 64 MB Flash**.
   - *(Lưu ý: `FTP` / `FileManage` trên `/UsrData` chỉ dùng cho mục đích lưu trữ recipe chạy độc lập không có PC, và nếu dùng bắt buộc tách sang Task phụ **`Task_FileManage = 250 ms, prio = 20`**).*
2. **Kênh điều khiển & Giám sát — Modbus TCP (`SMC_Communication.Task_EtherNet_ModbusTCPIP` + `HMI` lib, Port `502`):**
   - Dùng trực tiếp bản đồ `%M` chuẩn của thư viện `HMI` (chú ý lệch địa chỉ `1-based` phía HMI/PC vs `0-based` phía PLC: `M0 ↔ 0x_1`, `DWS[0] ↔ 4x_1`, `DDS[0] ↔ 4x_10001` stride 2, `DR[0] ↔ 4x_30001` stride 2).
   - **PC → PLC:** `Cmd_Start`, `Cmd_FeedHold`, `Cmd_Stop`, `Cmd_ProbeTube`, `Cmd_DryRun`, `FeedrateOverride_%`, `LaserPowerOverride_%`, `TargetStandoff_um`, `GasPressure_mbar`.
   - **PLC → PC (`20–50 Hz`):** Tọa độ thực `Axis_Pos[0..5]`, chiều cao điện dung thực `fHeightMeasured_mm`, vận tốc `CurVel`, sai lệch mâm cặp `|Pos_A1 - Pos_A2|`, `remainbuffer`, trạng thái nguồn Laser, mã lỗi (`GVL_mPLC_M606_ErrID`, `SMC_ERROR`, `ERR_CODE_DMC1`).
3. **Đồng bộ tham số Watchdog với bo `STM32G4` (`CAN-0`, `1 Mbps`):**
   - Ở chu kỳ `MainTask = 2 ms`, PLC phát `RPDO1 (0x20A)` mỗi `2 ms`. Đặt ngưỡng Watchdog ngắt `DAC1 = 0V` trên `STM32G4` trong khoảng **`6 – 10 ms`** (tương ứng 3–5 chu kỳ bỏ lỡ) để đảm bảo cắt nhanh khi đứt bus nhưng không bị cắt nhầm do jitter.

---

## 6. Danh Mục Khóa Liên Động An Toàn Bắt Buộc (`Safety Interlocks`)

> [!CAUTION]
> Mọi mã nguồn PLC & PC điều khiển Laser `3 kW` bắt buộc tuân thủ các khóa cứng & quy tắc an toàn đặc thù của `SMC606-IEC` sau:

1. **Mạch cứng `E-Stop` & `Laser Safety Shutter` (Fail-Safe tích cực mức thấp):**
   - Đi dây rơ-le an toàn phần cứng cắt trực tiếp chân `Interlock / Enable` của nguồn Fiber Laser độc lập hoàn toàn với PLC/PC.
   - Mọi tín hiệu cảm biến an toàn đưa vào `IN[0..23]` và ngõ ra `LASER_GATE` trên `OUT[0..17]` phải thiết kế theo cực tính **low-level active (`TRUE` = kéo xuống `EGND`)** sao cho đứt dây, mất nguồn 24V hoặc PLC dừng đều lập tức đưa hệ về trạng thái **NGẮT TIA**.
2. **Bảo vệ Hard Limit (`EL+`/`EL-`) & Báo động Servo (`ALM`) toàn cụm nội suy:**
   - **Bẫy phần cứng `SMC606-IEC`:** Khi 1 trục chạm giới hạn cứng trong lúc nội suy đa trục, các trục còn lại **KHÔNG tự dừng**.
   - Bắt buộc cài `Axis_SetHardLimit[0..5] := 1` và kiểm tra **toàn bộ `Axis_ElP[0..5]`, `Axis_ElN[0..5]`, `Axis_Alrm[0..5]`** ở đầu mỗi chu kỳ `MainTask` → chỉ cần 1 trục tác động là **ngắt `LASER_GATE` + dừng khẩn toàn cụm `MCLA_INPOL`** ngay lập tức.
3. **Bảo vệ đâm mỏ cắt (`Tip Crash Trip`) — Đúng trình tự nhả quyền trục `Z`:**
   - Khi đang cắt tự động mà chân cứng `TIP_TOUCH` (`IN20/LTC0`) tác động **HOẶC** `fHeightMeasured_mm < 0.25 mm` quá `2 chu kỳ (4 ms)` **HOẶC** mất `u8HeartbeatCnt` từ `STM32G4` quá `10 ms`:
     1. **Bước 1 (Tức thì, cùng scan):** Cưỡng bức ngắt `LASER_GATE = FALSE`, `PWM = 0`, gửi `u16LaserPeakPower = 0` qua `RPDO1`.
     2. **Bước 2:** Dừng khẩn toàn bộ cụm nội suy `MCLA_INPOL` (`StopImd` + `command_Conti_Close`) và dừng an toàn các trục phụ (nhớ gọi `MC_Stop(Execute:=FALSE)` sau khi `.Done` để nhả khóa trục, tránh lỗi `184`).
     3. **Bước 3:** **Chỉ sau khi `Axis_2 (Z)` đã thoát trạng thái nội suy (`StandStill`)**, phát lệnh rút nhanh trục `Z` lên `+15 mm`!
4. **Bảo vệ vặn xoắn 2 mâm cặp (`Chuck Sync Error`):**
   - Giám sát liên tục `|ActualPos(A1) - ActualPos(A2)| > 0.3°` → ngắt `LASER_GATE` + dừng khẩn toàn cụm tránh xoắn gãy cơ khí khi trượt ngàm kẹp.
5. **Giám sát áp suất khí cắt (`Gas Pressure OK`):**
   - Thiếu khí bảo vệ (`N2`/`O2`/Air dưới ngưỡng công tắc/cảm biến áp suất) → cấm tuyệt đối mở `LASER_GATE` để bảo vệ kính bảo vệ dưới mỏ cắt khỏi cháy nổ.

---

## 7. Danh Mục Kiểm Chứng Bàn Bench Trước Khi Bắn Tia Thật (Dry-Run Bring-Up)

1. **Đo tải CPU ở `MainTask = 2 ms`:** Chạy đủ cụm `PD606_IO_Cmd` + `MCLA_INPOL` (4–5 trục) + `TCPIP` stream + `Modbus TCP` + `CANopen 1 Mbps` và đọc `Task Monitor` trong SMC IEC Studio đảm bảo `Max Cycle Time < 1.2 ms` (dư ≥ 40% tải) và `0` overrun.
2. **Đo đồ thị `Trace` phản ứng `addpos_2`:** Cho chạy mô phỏng quỹ đạo ống hộp (`DryRun`, khóa Laser) đồng thời tạo bậc nhảy chiều cao giả lập trên `ENC 5` → xác minh trên **Trace** của SMC IEC Studio rằng `Axis_Z` bám mượt không giật, và đóng băng hoàn toàn khi `bFreezeZ = TRUE`.
3. **Kiểm chứng độ lặp lại `HighSpeedLatch-NEW` trên `IN20`:** Chạy dò chạm mặt ống 20 lần liên tiếp ở `5–10 mm/s`, xác minh sai lệch lặp lại `≤ ±2 xung` và xác nhận `MC_Stop(Execute:=FALSE)` nhả khóa sạch không phát sinh mã lỗi `184`.
4. **Đo sóng `PWM0` trên máy hiện sóng (Oscilloscope):** Kiểm tra mức áp ra (5V vs yêu cầu nguồn Laser) và thử thay đổi `Ratio` mỗi `2 ms` để xác nhận không bị glitch mất xung; nếu không đạt → chuyển phát PWM 16-bit sang `STM32G4`.
5. **Diễn tập toàn bộ Interlock khi tắt nguồn Laser:** Thử từng tình huống `E-Stop`, chạm `EL+`/`EL-` 1 trục khi đang nội suy 4 trục, kích `TIP_TOUCH` khi đang chạy, rút dây `CAN-0` (xác minh `DAC1 → 0V` trong `< 10 ms`) và xác minh trục `Z` chỉ rút lên `+15 mm` sau khi giải phóng `MCLA_INPOL` sạch sẽ.
