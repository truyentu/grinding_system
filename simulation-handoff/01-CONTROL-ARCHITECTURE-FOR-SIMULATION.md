# ĐẶC TẢ KIẾN TRÚC ĐIỀU KHIỂN TỔNG QUÁT & GIAO THỨC DIGITAL TWIN MÁY CHẤN ĐIỆN SERVO
*(Tài liệu Handoff số 01/02 — Dành cho AI thiết kế & lập trình Project 3D Machine Simulation)*

- **Hệ thống mục tiêu:** Máy chấn tôn CNC thuần điện (**All-Electric Servo Press Brake**) dùng chuỗi truyền động `AC Servo -> Hộp số hành tinh -> Puly & Timing Belt -> Vitme bi tải nặng`.
- **Cấu hình trục chuẩn công nghiệp (`6+1` trục):**
  - **2 trục dầm chấn chính đồng bộ song song:** `Y1` (Vitme trái) + `Y2` (Vitme phải).
  - **4 trục cữ sau CNC tiêu chuẩn:** `X` (Tiến/Lùi sâu), `R` (Nâng/Hạ cao độ), `Z1` (Ngón cữ trái), `Z2` (Ngón cữ phải).
  - **1 trục bù võng bàn dưới (trục thứ 7):** `CROWN` (Bàn nêm bù võng cơ điện CNC).
- **Bộ điều khiển phần cứng thực tế:** **Leadshine `SMC606-IEC`** (ARM 1 GHz + Linux + FPGA + CODESYS V3.5 SoftMotion chuẩn `IEC 61131-3`) kết hợp phần mềm điều phối trung tâm **`Pressbrake.Core` (.NET 10)** và giao diện **`Pressbrake.Hmi.Avalonia` (`1280×800`)**.
- **Tài liệu đi kèm:** Xem file số 02 (`02-ELECTRIC-SERVO-PRESSBRAKE-MECHANICAL-3D-SPEC.md`) để lấy chi tiết cấu tạo cơ khí, hệ tọa độ không gian 3D và danh mục đầy đủ các phần tử 3D (`Scene Graph Elements`).

---

## 1. Vai trò của Project 3D Simulation trong Kiến trúc Tổng thể

Project **3D Machine Simulation** cần được thiết kế theo kiến trúc **Digital Twin 2 Chế Độ (`Dual-Mode Simulation Engine`)** để vừa chạy độc lập khi lập trình/kiểm thử chương trình chấn, vừa nhúng trực tiếp vào phần mềm điều khiển máy:

1. **Chế độ 1 — Mô phỏng Chu trình Nội bộ Độc lập (`Standalone / Offline Cycle Predictor`):**
   - Nhận đầu vào là **Cấu hình Máy (`MachineSettings`)** + **Bộ Khuôn (`Punch`, `Die`)** + **Chương trình Chi tiết (`PartProgram` gồm danh sách các bước chấn `BendStep`)**.
   - Tự nội suy quỹ đạo chuyển động của cả `7` trục (`Y1, Y2, X, R, Z1, Z2, CROWN`) và biến dạng gập tấm tôn theo **đúng Máy Trạng Thái 8 Pha của PLC** được quy định tại Mục 4 dưới đây (tính vận tốc, gia tốc S-curve, điểm đổi tốc `Mute Point`, giữ đáy `Dwell`, xả nén `Decompression`, kiểm tra va chạm 3D).
2. **Chế độ 2 — Hiển thị Digital Twin Thời gian thực theo Telemetry (`Live Telemetry Follower`):**
   - Nhận luồng **`TelemetryFrame` (`25–60 Hz`)** phát lên từ `Pressbrake.Core` (lấy từ bộ giả lập `Smc606FakeTransport` hoặc từ board `SMC606-IEC` thật).
   - Áp trực tiếp vị trí thực tế (`EncoderMm`) và vị trí lệnh (`CommandMm`) của từng trục lên cây động học 3D (`Scene Graph`), tái hiện tức thời trạng thái máy thật trên màn hình (bao gồm cả nghiêng dầm `Y1 != Y2`, trạng thái bàn đạp chân, chùm tia Laser bảo vệ `AOPD`, và cảnh báo lỗi).

---

## 2. Nguyên lý Kiến trúc Điều khiển Phân quyền ("Split-Brain Architecture")

### 2.1 Tại sao Máy Chấn KHÔNG dùng G-code mà dùng `IEC 61131-3 ST + PLCopen`?
Khác với máy phay CNC hay cắt Laser chạy theo quỹ đạo đường chạy dao liên tục (`Continuous Path G-code`), máy chấn tôn là **máy chu trình điều khiển theo sự kiện an toàn thời gian thực (`Event-Driven Safety State Machine` chuẩn `EN ISO 12622`)**:
- **Không dùng G-code** vì:
  1. Khi chạy nội suy G-code đa trục trên phần cứng `SMC606-IEC`, nếu 1 trục chạm giới hạn cứng (`EL+`/`EL-`) thì các trục còn lại trong bộ đệm look-ahead vẫn tiếp tục chạy $\rightarrow$ gây **vặn xoắn gãy khung và cong vitme (`Gantry Racking`)** giữa `Y1` và `Y2`.
  2. G-code không đáp ứng được cơ chế **Bàn đạp chân giữ liên tục (`Hold-to-Run`)**: nhả bàn đạp ở bất kỳ mili-giây nào trong pha đi xuống thì dầm phải dừng ngay lập tức; đạp kịch nấc 3 (`Anti-Panic`) phải khóa dừng khẩn cấp; chắn tia Laser `AOPD` trước điểm `Mute Point` phải ngắt chuyển động ngay.
  3. G-code không đóng được vòng giám sát chéo chu kỳ `2 ms` giữa 2 thước quang (`|Y1 - Y2|`) và độ trượt dây đai răng (`|Pos_Motor - Pos_LinearScale|`).
- **Giải pháp chuẩn công nghiệp áp dụng cho dự án:**
  - **Trên PC (`Pressbrake.Core`):** Giải toán học công nghệ chấn (từ góc mục tiêu $\alpha_{\text{target}}$, chiều dày tôn $t$, cối $V$, vật liệu $\rightarrow$ tính độ sâu ép $d$, tọa độ đích `Y1_Target, Y2_Target`, điểm đổi tốc `Mute_Y`, độ vồng `CrowningMm`, lực chấn ước tính `ForceTon`), sau đó đóng gói thành **Bảng Tham Số Bước Chấn (`Structured Bend Step Recipe`)** có gắn `SequenceId` và `CRC32` gửi xuống PLC.
  - **Trên PLC (`SMC606-IEC`):** Lập trình bằng **`Structured Text (ST)` + khối hàm `PLCopen Motion` (`SM3_Basic` + `SingleAxisLib`)** kết hợp **POU Khóa Liên Động An Toàn (`LD / ST`)** chạy ở chu kỳ cứng **`2 ms` (`Priority = 0`)**. PLC tự chủ hoàn toàn chu trình chấn theo tín hiệu vật lý tại máy, không phụ thuộc độ trễ mạng LAN hay hệ điều hành PC.

### 2.2 Sơ đồ Phân tầng Hệ thống (4 Tầng)

```mermaid
flowchart TB
    subgraph L4["TẦNG 4: GIAO DIỆN & DIGITAL TWIN 3D"]
        UI["Pressbrake.Hmi.Avalonia (1280x800 Touch HMI)"]
        SIM["3D Machine Simulation Engine (Project của bạn)"]
    end

    subgraph L3["TẦNG 3: BỘ TÍNH TOÁN & ĐIỀU PHỐI (Pressbrake.Core - C# .NET 10)"]
        SOLVER["Bộ tính Góc -> Độ sâu Y1/Y2 + Bù đàn hồi + Bù lún khung"]
        STAGE["Quản lý Cấu hình Máy (MachineSettings DINT[109] + CRC32)"]
        TRANS["Giao diện ITransport (FakeTransport offline | Smc606ModbusTransport online)"]
    end

    subgraph L2["TẦNG 2: ĐIỀU KHIỂN THỜI GIAN THỰC (Leadshine SMC606-IEC - CODESYS V3.5)"]
        COMM["CommTask (10ms): Modbus TCP Server (Port 502) + RS485 Torque Limit"]
        MAIN["MainTask (2ms Cứng, Prio 0): SafetyGuard -> ScaleRead -> Backgauge -> RamCycle(8 pha) -> PD606_IO_Cmd"]
        RET["StorageTask (250ms): Lưu PERSISTENT RETAIN 32-bit + CRC32"]
    end

    subgraph L1["TẦNG 1: AN TOÀN CỨNG ĐỘC LẬP & CƠ ĐIỆN (EN ISO 12622)"]
        HW_SAFE["Safety Relay cứng: E-Stop + Laser AOPD OSSD + Bàn đạp nấc 3 -> Cắt thẳng chân STO"]
        SERVO["7 Bộ AC Servo Drive (Pulse/Dir DB25 + EtherCAT/RS485): Điều khiển Phanh từ 24V (BRK-OFF)"]
        MECH["Cơ khí: Hộp số -> Puly Đai răng -> 2 Vitme Y1/Y2 + 2 Thước quang Givi + Cữ sau X,R,Z1,Z2 + Crowning"]
    end

    UI <-->|"IPC Named Pipe / Unix Socket"| SOLVER
    SIM <-->|"Nhận MachineSettings + PartProgram + TelemetryFrame (25-60Hz)"| SOLVER
    SOLVER --> STAGE --> TRANS
    TRANS <-->|"Ethernet Modbus TCP (Recipe xuống / Telemetry lên)"| COMM
    COMM <-->|"Handshake chỉ nhận khi STOPPED"| MAIN
    MAIN <--> RET
    MAIN ==>|"Xung vi sai 2MHz PUL±/DIR±"| SERVO
    MECH ==>|"Xung RS-422 ABZ 4MHz"| MAIN
    HW_SAFE ==>|"Ngắt STO cứng + Đóng phanh giữ dầm"| SERVO
    HW_SAFE -->|"Báo DI về PLC"| MAIN
```

---

## 3. Quy hoạch Chi tiết `6+1` Trục Chuẩn Công Nghiệp & Thông số Động học Mặc định

Project Simulation phải khởi tạo mặc định cấu hình **`DualScrewY1Y2`** với đúng **7 mã định danh trục chuẩn (`AxisId`)** và các thông số cơ–điện mặc định dưới đây (khớp 1:1 với `MachineSettingsDefaults` của hệ thống chính):

| Thứ tự | `AxisId` | Vai trò cơ khí | Kênh phần cứng `SMC606-IEC` | Hộp số ($N_g : D_g$) | Răng Puly ($Z_{\text{motor}} : Z_{\text{screw}}$) | Bước Vitme / Đai ($p_{\text{screw}}$) | Bước hiệu dụng ($\text{Lead}_{\text{eff}}$) | Tọa độ Gốc `Ref` (`mm`) | Giới hạn mềm `[Min, Max]` (`mm`) | Ý nghĩa chiều dương (`+`) |
| :---: | :--- | :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| 1 | **`Y1`** | Dầm chấn Trái (Vitme trái) | `DB25 Axis_0` | `5 : 1` | `24 : 48` (`1:2`) | `16.0 mm` | `1.600 mm/vòng` | `350.0` *(mở trên)* | `[5.0, 355.0]` | **Đi LÊN** (khoảng mở mũi chày so với đỉnh cối; ép xuống là giảm `Y1`) |
| 2 | **`Y2`** | Dầm chấn Phải (Vitme phải) | `DB25 Axis_1` | `5 : 1` | `24 : 48` (`1:2`) | `16.0 mm` | `1.600 mm/vòng` | `350.0` *(mở trên)* | `[5.0, 355.0]` | **Đi LÊN** (đồng bộ song song với `Y1`; cho phép lệch vi sai có kiểm soát `±1.50 mm`) |
| 3 | **`X`** | Cữ sau — Chiều sâu Trước/Sau | `DB25 Axis_2` | `1 : 1` | `20 : 40` (`1:2`) | `10.0 mm` | `5.000 mm/vòng` | `600.0` | `[10.0, 650.0]` | **Lùi ra SAU** tính từ đường tâm rãnh cối V ($X = 0$) |
| 4 | **`R`** | Cữ sau — Chiều cao Lên/Xuống | `DB25 Axis_3` | `5 : 1` | `20 : 20` (`1:1`) | `5.0 mm` | `1.000 mm/vòng` | `150.0` | `[0.0, 200.0]` | **Nâng LÊN** tính từ mặt phẳng đỉnh vai cối ($Y_{\text{world}} = 0$) |
| 5 | **`Z1`** | Cữ sau — Ngón cữ Trái | `DB25 Axis_4` | `1 : 1` | `20 : 30` (`1:1.5`) | `20.0 mm` | `13.333 mm/vòng` | `200.0` | `[50.0, 1200.0]` | Dịch sang **PHẢI** tính từ mép trái bàn chấn ($Z_{\text{world}} = 0$) |
| 6 | **`Z2`** | Cữ sau — Ngón cữ Phải | `DB25 Axis_5` | `1 : 1` | `20 : 30` (`1:1.5`) | `20.0 mm` | `13.333 mm/vòng` | `2300.0` | `[1300.0, 2450.0]` | Dịch sang **PHẢI** tính từ mép trái bàn chấn (`Z2 > Z1 + MinFingerSpacing`) |
| 7 | **`CROWN`** | Bàn nêm bù võng dưới | `EtherCAT EM02DP` *(hoặc CAN/RS485)* | `10 : 1` | `20 : 20` (`1:1`) | `4.0 mm` | `0.400 mm/vòng` | `0.0` | `[0.0, 5.0]` *(hoặc độ vồng đỉnh `0..0.50 mm`)* | **Tăng độ vồng dương** ở chính giữa bàn cối để bù võng dưới tải ép |

> **CỰC KỲ LƯU Ý VỀ QUY ƯỚC TỌA ĐỘ TRỤC `Y1 / Y2` TRONG HỆ THỐNG:**
> Trên máy chấn CNC công nghiệp, giá trị hiển thị trục `Y1, Y2` là **khoảng mở hướng lên trên**, nhưng khi giải bài toán hình học ăn sâu vào rãnh cối V tại mặt cắt chấn, người ta thường dùng biến **`PenetrationDepthMm` ($d \ge 0$)** và **`OpeningMm`**. Xem công thức chuyển đổi chính xác tuyệt đối tại **Mục 5.1** để không bị ngược chiều dầm!

---

## 4. Máy Trạng Thái Chu Trình Chấn 8 Pha & Quy Tắc An Toàn Thời Gian Thực

Khi Project Simulation tự chạy mô phỏng chu trình (**Chế độ 1**), bộ sinh quỹ đạo (`Virtual PLC Motion Kernel`) phải tuần thủ đúng các pha chuyển động và thông số vận tốc mặc định sau:

### 4.1 Sơ đồ Chuyển Trạng Thái Chu Trình (`Cycle State Machine`)

```mermaid
stateDiagram-v2
    [*] --> Idle
    Idle --> Preparing : StartCycle (Đã Homed, Không lỗi STO)
    Preparing --> Positioning : Nạp đích X, R, Z1, Z2, CROWN (20 ms)
    Positioning --> FastApproach : Cữ sau In-Position VÀ Bàn đạp = DownBend
    FastApproach --> MuteTransition : Chạm điểm Mute (Cách mặt tôn DefaultMuteOffsetMm = 4.0 mm)
    MuteTransition --> Bending : AOPD Laser OK -> Đổi tốc mượt xuống WorkingSpeed <= 10 mm/s
    Bending --> Dwell : Chạm đáy chấn BDC (Y1_Target, Y2_Target trong cửa sổ ±0.005 mm)
    Dwell --> Decompression : Hết thời gian giữ đáy DwellMs (Giám sát giới hạn nhiệt I2t <= 1.5s)
    Decompression --> Returning : Nhấc chậm 0.60 mm ở tốc độ 4.0 mm/s để xả căng đai & khung C
    Returning --> Completed : Rút nhanh (110 mm/s) về cao độ mở OpeningMm
    Completed --> Idle : Chuyển sang bước chấn kế tiếp (BendIndex + 1)

    FastApproach --> StopRequested : Nhả bàn đạp (Pedal = Released) hoặc bấm STOP
    MuteTransition --> StopRequested : Nhả bàn đạp hoặc Chắn tia Laser AOPD
    Bending --> StopRequested : Nhả bàn đạp hoặc bấm STOP
    StopRequested --> Stopped : Giảm tốc dừng êm (MC_Halt, RamDec = 800 mm/s2)
    Stopped --> FastApproach : Đạp lại DownBend để tiếp tục

    FastApproach --> FaultStopped : E-Stop / Đạp nấc 3 Anti-Panic / Lệch |Y1-Y2| > 1.0mm / Trượt đai > 1.5mm
    Bending --> FaultStopped : E-Stop / Đạp nấc 3 Anti-Panic / Lệch |Y1-Y2| > 1.0mm / Quá tải lực
    FaultStopped --> Idle : Nguồn lỗi hết + Bàn đạp Released + Lệnh ResetFaults
```

### 4.2 Bảng Thông số Động lực học Chu trình Mặc định (Dùng cho Bộ Nội suy S-Curve trong Simulation)

| Tham số chu trình | Giá trị chuẩn mặc định | Giải thích vật lý cần tái hiện trong Simulation |
| :--- | :---: | :--- |
| **`FastApproachSpeedMmS`** | `100.0 mm/s` | Tốc độ dầm trên lao nhanh không tải từ điểm mở xuống điểm `Mute Point`. |
| **`DefaultMuteOffsetMm`** | `4.0 mm` | Khoảng cách an toàn phía trên mặt trên tấm tôn phẳng ($Y_{\text{mute}} = t + 4.0\text{ mm}$) nơi dầm bắt buộc hãm về tốc độ ép chậm. |
| **`MaxWorkingSpeedMmS`** | `10.0 mm/s` *(khóa cứng theo `EN ISO 12622` khi tắt AOPD; tối đa `20 mm/s` khi bật AOPD)* | Tốc độ ép làm việc từ điểm `Mute` xuyên qua điểm kẹp tôn (`Pinch Point` $Y = t$) xuống tận điểm chết dưới (`BDC`). **Đổi tốc trực tuyến mượt (`Continuous Velocity Blending`), không dừng khựng hẳn tại Mute nếu AOPD thông suốt!** |
| **`DwellMs`** | `100 – 500 ms` *(trần an toàn nhiệt `$I^2t$` `1500 ms` ở tải `> 130%`)* | Dầm đứng yên tại đáy `BDC` giữ lực căng để khử đàn hồi tấm tôn. Trên UI Simulation có thể hiển thị thanh nhiệt độ / `% tải` tăng nhẹ trong lúc giữ đáy. |
| **`DecompressionDistanceMm` & `Speed`** | `0.60 mm` @ `4.0 mm/s` | Pha nhả tải êm ngay sau `Dwell`: trong lúc tấm tôn đàn hồi mở góc ra (`Springback` từ $\alpha_{\text{loaded}} \rightarrow \alpha_{\text{unloaded}}$), dầm rút chậm `0.6 mm` trước khi vọt tốc độ cao. |
| **`FastReturnSpeedMmS`** | `110.0 mm/s` | Tốc độ rút dầm nhanh lên cao độ mở `Return/Opening` để người vận hành xoay/lật phôi sang bước chấn tiếp theo. |
| **`RamAccMmS2` / `RamDecMmS2` / `EStopDecMmS2`** | `800` / `800` / `2000 mm/s²` (`SCurveJerkMs = 60 ms`) | Gia tốc làm việc mượt theo đường cong chữ S (`S-Curve`) và gia tốc hãm khẩn cấp. |
| **Quy tắc chống va cữ sau (`Safe Backgauge Sequencing`)** | Tự động rút `X` an toàn | Giữa 2 bước chấn, nếu trục `R` phải đổi cao độ lớn đi ngang qua vùng mặt cối hoặc `Z1/Z2` dịch ngang có nguy cơ quẹt cối/phôi, hệ điều khiển ưu tiên lùi `X` ra vùng an toàn trước, chạy `R, Z1, Z2`, rồi mới tiến `X` vào tọa độ đích. |

### 4.3 Bốn Trạng Thái Bàn Đạp Chân (`PedalState`) & Khóa Liên Động An Toàn
1. `Released` (`1`): Nhả chân — nếu dầm đang đi xuống (`FastApproach` / `Bending`), lập tức phanh dừng giữ vị trí (`StopRequested` $\rightarrow$ `Stopped`); nếu đang rút lên (`Returning`) tùy cấu hình có thể hoàn tất hành trình về điểm mở.
2. `ReadyMid` (`2`): Đạp nhẹ nấc chuẩn bị giữa — cho phép giữ sẵn trạng thái sẵn sàng nhưng chưa hạ dầm.
3. `DownBend` (`3`): Đạp nấc làm việc (nấc 2) — cho phép dầm đi xuống thực hiện nhát chấn (`Hold-to-Run`).
4. `EmergencyStop` (`4`): Đạp mạnh kịch sàn qua nấc 3 (`Anti-Panic` khi người vận hành giật mình gặp sự cố) — lập tức chốt lỗi `SafetyStoLatched = true`, cắt `STO`, đóng phanh từ giữ dầm và chuyển sang `FaultStopped`!

### 4.4 Ánh xạ Nhãn `CyclePhase` khi ghép nối `TelemetryFrame` hiện hữu
- Trong bộ giả lập rút gọn hiện tại (`Smc606FakeTransport`), trường `TelemetryFrame.CyclePhase` phát ra các chuỗi cơ sở: `"Idle"`, `"Preparing"`, `"Positioning"`, `"Bending"`, `"Returning"`, `"Completed"`, `"StopRequested"`, `"Stopped"`, `"FaultStopped"`.
- Khi nâng cấp lên PLC thật / Simulation chi tiết, tập nhãn mở rộng tương thích ngược gồm thêm: `"FastApproach"`, `"MuteTransition"`, `"Dwell"`, `"Decompression"`, `"Homing"`. Project 3D Simulation nên hỗ trợ nhận diện cả nhóm nhãn rút gọn lẫn nhóm nhãn chi tiết 8 pha này.

---

## 5. Phương trình Động học Chính xác cho Bộ Dựng Cảnh 3D (`CNC-to-3D Kinematics`)

Đây là phần quan trọng nhất để chuyển đổi từ dữ liệu điều khiển sang chuyển động khớp cơ khí 3D không sai lệch:

### 5.1 Quan hệ giữa Tọa độ Đỉnh Cối, Mũi Chày, Độ Sâu Ép $d$, và 2 Trục `Y1, Y2`
Đặt mặt phẳng đỉnh vai cối dưới (`Die Top Shoulder Plane`) tại cao độ không gian thế giới **$Y_{\text{world}} = 0$** và đường tâm rãnh cối V tại **$X_{\text{world}} = 0$**:
- Khi dầm mở phía trên tấm tôn chưa chạm phôi ($d = 0$):
  $$Y_{\text{punch\_tip}}(z) = t + \text{OpeningMm}$$
- Khi mũi chày bắt đầu chạm mặt trên tấm tôn phẳng (**Pinch / Clamping Point**):
  $$Y_{\text{punch\_tip}} = +t \quad (\text{ứng với độ sâu ép } d = 0)$$
- Khi mũi chày ép sâu xuống rãnh cối một lượng **$d = \text{CurrentPenetrationMm} > 0$** làm tấm tôn dày $t$ gập thành góc kẹp trong tức thời $\alpha(t) \in (0^\circ, 180^\circ]$ (nửa góc gập mỗi cánh $\theta_{\text{wing}} = \frac{180^\circ - \alpha(t)}{2}$):
  - Đáy mặt ngoài tấm tôn tại tâm chấn hạ xuống cao độ: $Y_{\text{sheet\_outer\_apex}} = -d$.
  - Đỉnh mặt trong tấm tôn (nơi mũi chày tiếp xúc) nằm tại cao độ:
    $$Y_{\text{punch\_tip}} = -d + \frac{t}{\max(0.15,\, \cos\theta_{\text{wing}})}$$
- **Khi nhận trực tiếp 2 tọa độ độc lập `Y1` (bên trái tại $Z_{Y1}$) và `Y2` (bên phải tại $Z_{Y2}$, cách nhau $D_{\text{screws}} = \text{ScrewCenterDistanceMm}$):**
  - Cao độ tâm dầm trên và góc nghiêng dầm (`Roll / Tilt` quanh trục $X_{\text{world}}$ đi qua tâm máy $Z_c = L_{\text{bed}} / 2$):
    $$Y_{\text{center}} = \frac{Y_1 + Y_2}{2}, \qquad \theta_{\text{tilt}} = \arctan\!\left(\frac{Y_2 - Y_1}{D_{\text{screws}}}\right)$$
  - *Bảo vệ cơ khí trên 3D:* Nếu $|Y_1 - Y_2| > \text{DynamicSkewWarningMm}$ (`0.30 mm`) $\rightarrow$ tô màu vàng cảnh báo lệch dầm; nếu $|Y_1 - Y_2| > \text{CriticalSkewTripMm}$ (`1.00 mm`) $\rightarrow$ tô đỏ báo lỗi khóa cứng `SMC606_Y1_Y2_SKEW_FAULT`!

### 5.2 Góc Quay Thực của Cụm Truyền Động (`Motor -> Hộp số -> Puly Đai Răng -> Vitme`)
Để hoạt ảnh quay của puly và trục vitme trên 3D khớp vật lý thật với quãng đường tịnh tiến $\Delta Y_k$ (`mm`, với $k \in \{Y_1, Y_2, X, R, Z_1, Z_2\}$) của từng trục:
- Gọi $p_{\text{screw}}$ (`mm`) là bước vitme (`ScrewLeadUm / 1000.0`), $i_{\text{belt}} = \frac{Z_{\text{screw}}}{Z_{\text{motor}}}$, $i_{\text{gear}} = \frac{N_g}{D_g}$:
  1. **Góc quay trục Vitme & Puly bị dẫn lớn (`rad`):**
     $$\theta_{\text{screw}}(\Delta Y_k) = 2\pi \cdot \frac{\Delta Y_k}{p_{\text{screw}}}$$
  2. **Góc quay Puly chủ động nhỏ & Trục ra Hộp số (`rad`):**
     $$\theta_{\text{driver\_pulley}}(\Delta Y_k) = \theta_{\text{screw}} \cdot i_{\text{belt}} = 2\pi \cdot \frac{\Delta Y_k}{p_{\text{screw}}} \cdot \frac{Z_{\text{screw}}}{Z_{\text{motor}}}$$
  3. **Quãng đường chạy tuyến tính của Dây đai răng (`mm`, dùng để dịch UV texture răng đai):**
     $$s_{\text{belt}}(\Delta Y_k) = \theta_{\text{screw}} \cdot R_{\text{pulley\_screw}}$$
  4. **Góc quay trục Rotor Động cơ AC Servo bên trong (`rad`):**
     $$\theta_{\text{motor}}(\Delta Y_k) = \theta_{\text{driver\_pulley}} \cdot i_{\text{gear}}$$

### 5.3 Khác biệt giữa 2 Chế độ Phản hồi (`WithLinearScale` vs `WithoutLinearScaleServoOaOb`)
- **Khi `YFeedbackMode == "WithLinearScale"`:**
  - Hiển thị đầy đủ 2 cụm Thước quang học & Giá đỡ chữ C tham chiếu độc lập hai bên.
  - Mũi chày đi xuống đúng tọa độ mục tiêu bất chấp độ giãn dây đai và độ banh họng khung C (nhờ vòng bù ngoài thước quang).
- **Khi `YFeedbackMode == "WithoutLinearScaleServoOaOb"`:**
  - **Ẩn** 2 cụm thước quang trên mô hình 3D.
  - Dưới lực chấn $F_{\text{ton}}$, cơ hệ bị giãn đai + banh khung một lượng $\Delta y_{\text{deflect}} = \text{NoScaleComplianceMmPerTon} \times F_{\text{ton}}$ (mặc định `0.014 mm/Tấn`, ví dụ ở `30 Tấn` lún đàn hồi `0.42 mm`). Bộ tính `Pressbrake.Core` tự động cộng bù lượng ép sâu thêm `min(MaxCompensationCapMm, Δy_deflect)` vào hành trình motor để góc chấn thực tế vẫn đạt yêu cầu!

---

## 6. Hợp đồng Dữ liệu JSON Chuẩn (`Canonical Wire Contracts`) để Ghép Nối Code

Hãy sử dụng đúng tên trường (`camelCase` khi serialize JSON theo chuẩn `Pressbrake.Contracts v1.2.0`) dưới đây để module 3D Simulation tích hợp thẳng vào hệ thống mà không cần viết bộ chuyển đổi phức tạp:

### 6.1 Gói Cấu hình Cơ khí & Truyền động Máy (`MachineDriveConfigDto` + `MachineCalibrationLimitsDto`)
```json
{
  "drive": {
    "schemaId": "MACHINE_DRIVE/1",
    "revision": 1,
    "ramTopology": "DualScrewY1Y2",
    "bendingLengthMm": 2500.0,
    "screwCenterDistanceMm": 2150.0,
    "scaleCenterDistanceMm": 2050.0,
    "maxDaylightMm": 420.0,
    "maxStrokeMm": 200.0,
    "yFeedbackMode": "WithLinearScale",
    "yScaleResolutionUm": 1.0,
    "aopdLaserGuardInstalled": true,
    "forceTier": "Tier2Rs485Modbus",
    "servoRatedRpm": 2000,
    "servoMaxRpm": 3000,
    "servoRatedTorqueNm": 19.1,
    "servoMaxPeakTorquePercent": 250,
    "axes": [
      { "axisId": "Y1", "enabled": true, "channel": "Db25Axis0", "motorPulsesPerRev": 10000, "gearboxNum": 5, "gearboxDenom": 1, "pulleyTeethMotor": 24, "pulleyTeethScrew": 48, "screwLeadUm": 16000, "invertPulseDir": false },
      { "axisId": "Y2", "enabled": true, "channel": "Db25Axis1", "motorPulsesPerRev": 10000, "gearboxNum": 5, "gearboxDenom": 1, "pulleyTeethMotor": 24, "pulleyTeethScrew": 48, "screwLeadUm": 16000, "invertPulseDir": false },
      { "axisId": "X",  "enabled": true, "channel": "Db25Axis2", "motorPulsesPerRev": 10000, "gearboxNum": 1, "gearboxDenom": 1, "pulleyTeethMotor": 20, "pulleyTeethScrew": 40, "screwLeadUm": 10000, "invertPulseDir": false },
      { "axisId": "R",  "enabled": true, "channel": "Db25Axis3", "motorPulsesPerRev": 10000, "gearboxNum": 5, "gearboxDenom": 1, "pulleyTeethMotor": 20, "pulleyTeethScrew": 20, "screwLeadUm": 5000,  "invertPulseDir": false },
      { "axisId": "Z1", "enabled": true, "channel": "Db25Axis4", "motorPulsesPerRev": 10000, "gearboxNum": 1, "gearboxDenom": 1, "pulleyTeethMotor": 20, "pulleyTeethScrew": 30, "screwLeadUm": 20000, "invertPulseDir": false },
      { "axisId": "Z2", "enabled": true, "channel": "Db25Axis5", "motorPulsesPerRev": 10000, "gearboxNum": 1, "gearboxDenom": 1, "pulleyTeethMotor": 20, "pulleyTeethScrew": 30, "screwLeadUm": 20000, "invertPulseDir": true  },
      { "axisId": "CROWN", "enabled": true, "channel": "EtherCatEm02DpCh0", "motorPulsesPerRev": 4000, "gearboxNum": 10, "gearboxDenom": 1, "pulleyTeethMotor": 20, "pulleyTeethScrew": 20, "screwLeadUm": 4000, "invertPulseDir": false }
    ]
  },
  "calibration": {
    "schemaId": "MACHINE_CALIB/1",
    "revision": 1,
    "noScaleComplianceMmPerTon": 0.014,
    "maxCompensationCapMm": 2.0,
    "maxMotorToScaleSlipMm": 1.5,
    "fastApproachSpeedMmS": 100.0,
    "defaultMuteOffsetMm": 4.0,
    "maxWorkingSpeedMmS": 10.0,
    "decompressionDistanceMm": 0.6,
    "decompressionSpeedMmS": 4.0,
    "fastReturnSpeedMmS": 110.0,
    "ramAccMmS2": 800.0,
    "ramDecMmS2": 800.0,
    "eStopDecMmS2": 2000.0,
    "sCurveJerkMs": 60,
    "maxMachineTonnageTon": 32.0,
    "maxAllowedTiltMm": 1.5,
    "dynamicSkewWarningMm": 0.3,
    "criticalSkewTripMm": 1.0
  }
}
```

### 6.2 Gói Telemetry Thời gian thực từ Bộ điều khiển (`TelemetryFrame` + `ControllerState`)
```json
{
  "bootCounter": 1,
  "sequence": 1042,
  "sourceMonoMs": 41680,
  "clockQuality": "VALID_SIM",
  "cyclePhase": "Bending",
  "stoppedEvidence": false,
  "pedal": "DownBend",
  "safetyStoLatched": false,
  "y1Y2SkewMm": 0.004,
  "activeFaultCodes": [],
  "axes": [
    { "axisId": "Y1",    "commandMm": 148.250, "encoderMm": 148.252, "quality": "VALID_SIM" },
    { "axisId": "Y2",    "commandMm": 148.250, "encoderMm": 148.248, "quality": "VALID_SIM" },
    { "axisId": "X",     "commandMm": 100.000, "encoderMm": 100.000, "quality": "VALID_SIM" },
    { "axisId": "R",     "commandMm": 20.000,  "encoderMm": 20.000,  "quality": "VALID_SIM" },
    { "axisId": "Z1",    "commandMm": 450.000, "encoderMm": 450.000, "quality": "VALID_SIM" },
    { "axisId": "Z2",    "commandMm": 2050.000,"encoderMm": 2050.000,"quality": "VALID_SIM" },
    { "axisId": "CROWN", "commandMm": 0.120,   "encoderMm": 0.120,   "quality": "VALID_SIM" }
  ]
}
```

### 6.3 Gói Chương trình Bước Chấn & Khuôn (`PartProgramDto` + `PunchDto` + `DieDto`)
```json
{
  "part": {
    "partId": "P-BOX-01",
    "name": "TRAY-S235-3MM",
    "materialId": "MAT-S235",
    "thicknessMm": 3.0,
    "punchId": "BIU-013",
    "dieId": "OZU-013",
    "bends": [
      {
        "bendIndex": 1,
        "targetAngleDeg": 90.0,
        "bendLengthMm": 1600.0,
        "backgaugeXMm": 100.0,
        "backgaugeRMm": 20.0,
        "fingerZ1Mm": 550.0,
        "fingerZ2Mm": 1950.0,
        "openingMm": 80.0,
        "speedMmPerSec": 10.0,
        "dwellMs": 250,
        "y1IndepCorrMm": 0.0,
        "y2IndepCorrMm": 0.0,
        "calculation": {
          "status": "CalculatedSim",
          "unloadedAngleDeg": 90.0,
          "penetrationDepthMm": 5.42,
          "targetYLeftMm": 144.58,
          "targetYRightMm": 144.58,
          "crowningMm": 0.12
        }
      }
    ]
  },
  "punch": { "punchId": "BIU-013", "heightMm": 120.0, "radiusMm": 1.0, "angleDeg": 86.0, "maxLoadTonPerMeter": 100.0 },
  "die":   { "dieId": "OZU-013",   "vOpeningMm": 24.0, "heightMm": 60.0, "radiusMm": 2.5, "angleDeg": 86.0, "maxLoadTonPerMeter": 100.0 }
}
```
