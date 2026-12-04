# Đặc Tả Kiến Trúc Bộ Điều Khiển Máy Chấn Servo Thuần Điện Vít Me (`All-Electric Ballscrew Press Brake`) Trên Nền Tảng `SMC606-IEC` & UI Linux/Ubuntu

- **Ngày lập:** 2026-11-23
- **Đối tượng sử dụng:** Kỹ sư hệ thống & AI phát triển phần mềm điều khiển máy chấn tôn CNC (Ubuntu Touch HMI/CAM + `CODESYS V3.5` Real-Time Motion Kernel)
- **Phần cứng điều khiển trung tâm đã xác minh thực tế:** Leadshine `SMC606s v1.1` — Phiên bản firmware **`SMC606-IEC` (`CODESYS V3.5` Runtime trên Embedded Linux + FPGA)**
- **Cấu hình cơ-điện tử mục tiêu:** Máy chấn thuần điện kéo **2 trục vít me tải nặng (`Y1, Y2`) bằng AC Servo chế độ Xung/Chiều (`Pulse/Dir`)**, phản hồi vòng kín toàn phần bằng **2 thước quang thẳng `RS422` (`1 µm`)** gắn trên khung chữ C độc lập, kết hợp cữ sau đa trục (`X, R, Z1/Z2`) + bàn bù võng cơ khí (`V`), vận hành từ **PC công nghiệp cảm ứng chạy Linux / Ubuntu**.

---

## 1. Hồ Sơ Phần Cứng Thực Tế & Ràng Buộc Kiến Trúc Bắt Buộc (`Hardware Ground Truth`)

> [!IMPORTANT]
> **Ràng buộc bắt buộc cho AI phát triển phần mềm:**
> 1. Bo mạch thực tế là bản **`SMC606-IEC` chạy `CODESYS V3 Runtime`**, **KHÔNG PHẢI** bản `SMC606-BAS` (BASIC).
> 2. **TUYỆT ĐỐI KHÔNG** viết code gọi thư viện `LTSMC.dll` / `libLTSMC.so` (`smc_board_init`, `smc_pmove_unit`...) vì firmware `-IEC` không mở dịch vụ BASIC (`smc_board_init` luôn trả mã lỗi `8`).
> 3. **Kiến trúc chuẩn bắt buộc:**
>    - **Tầng Thượng vị (`Linux / Ubuntu HMI & Bend-CAM`):** Viết bằng `Python (PySide6 / Qt6)`, `C++ Qt6`, hoặc `Rust/Flutter`, giao tiếp với `SMC606-IEC` qua **`Modbus TCP` (`Port 502`)** hoặc **`Raw TCP Socket`** trên mạng LAN riêng của máy — **100% native trên Linux**, không cần bất kỳ driver độc quyền nào của hãng.
>    - **Tầng Hạ vị (`SMC606-IEC` Real-Time Motion Kernel):** Viết bằng **IEC 61131-3 `Structured Text (ST)` + `PLCopen Motion`** trên `SMC IEC Studio` / `LeadSys Studio` (`CODESYS V3.5`, chỉ cần máy Windows lúc biên dịch & nạp firmware xuống bo qua `TCP 11740`; khi máy chấn xuất xưởng hoàn toàn không cần Windows).

### 1.1. Định danh mạng & Hệ điều hành nhúng trên `SMC606-IEC`
| Hạng mục | Giá trị thực tế đã đo kiểm | Quy hoạch trong tủ điện máy chấn |
|---|---|---|
| **Model phần cứng / Firmware** | `SMC606s v1.1` / **`SMC606-IEC`** | SoC TI Sitara ARM `1 GHz` + FPGA phát xung/đếm encoder |
| **Hệ điều hành trên bo** | `Leadshine-MC-Controller` (`Arago 2011.09` Linux) | Chu kỳ tác vụ Motion thời gian thực: **`500 µs – 1 ms`** |
| **Địa chỉ MAC thực tế** | `FA-30-A2-D8-1A-98` | Đã xác minh Layer-2 ARP |
| **IP mặc định nhà máy** | `192.168.1.3` (`255.255.255.0`) | Đổi sang subnet nội bộ máy (vd: Ubuntu IPC `192.168.10.1`, `SMC606-IEC` `192.168.10.2`) |
| **Các cổng dịch vụ trên bo** | `11740` (CODESYS), `21` (FTP), `23` (Telnet), `502` (Modbus TCP Slave cấu hình trong CODESYS) | Cổng `Ethernet` là lỗ RJ45 **phía trên** (sát cổng USB); lỗ RJ45 dưới là `EtherCAT` |
| **Bộ nhớ lưu trữ trên bo** | `256 MB` RAM, `128 MB` Flash, **`64 KB` `RETAIN` (chống mất điện)** | Dùng `RETAIN` lưu bộ đếm nhát chấn, tọa độ cữ, chu kỳ bơm mỡ vít me |

### 1.2. Tài nguyên I/O phần cứng khai thác cho máy chấn Servo Xung/Chiều
- **6 kênh phát xung `Pulse/Dir` vi sai (`Axis 0..5`):** Dải tần `0.1 Hz – 2 MHz` (`±0.1 Hz`), thanh ghi `32-bit`, quy hoạch đường cong tốc độ `S-Curve` chu kỳ `500 µs`.
- **6 kênh đếm Encoder vi sai `RS422` (`ENC 0..5`):** Tần số đếm tối đa `4 MHz`, tích hợp **High-Speed Origin / Z-Index Latch (sai số `~1 xung`)** trên FPGA — dùng đọc trực tiếp 2 thước quang thẳng `1 µm` (`Y1, Y2`) và chốt vạch gốc song song tuyệt đối.
- **24 ngõ vào cách ly quang (`24V DC DI`) & 18 ngõ ra Transistor (`24V DC DO`, `500 mA`):** Đọc bàn đạp chân, rèm an toàn `AOPD`, tín hiệu chạm trần mô-men `TLC` từ Driver Servo; xuất lệnh chuyển cấp giới hạn mô-men tức thời, bơm mỡ tự động, đèn báo.
- **`RS485` (`Modbus RTU`, tới `115200 bps`) & `CAN-0` (`CANopen Master`, `1 Mbps`):** Kết nối thẳng tới các bộ Driver AC Servo `Y1, Y2` để **ghi giới hạn lực chấn (`Max Torque Limit %`) và đọc `% tải thực tế`** — bù đắp triệt để việc không dùng mạng EtherCAT!

---

## 2. Quy Hoạch Cơ-Điện Tử, Phân Bổ 6 Trục & Đấu Nối Cáp Chẻ Đôi `DB25`

### 2.1. Đồng bộ đơn vị đo lường Cơ – Điện (`1 xung = 1 µm`)
Để triệt tiêu hoàn toàn sai số làm tròn dấu phẩy động giữa xung phát ra cho Servo và xung đếm về từ thước quang thẳng:
- Chọn 2 cây thước quang thẳng (`Linear Glass Scale` hoặc `Magnetic Scale` cấp chính xác `±3 µm/m`) gắn trên **giá chữ C đo lường độc lập (`C-Frame Reference`)** không chịu biến dạng uốn của vai máy, độ phân giải sau nhân 4 (`4x Quadrature`) là **`1 count = 1 µm` (`0.001 mm`)**, ngõ ra vi sai `RS422 (5V)`.
- Trên 2 bộ Driver AC Servo kéo vít me `Y1` và `Y2` (giả sử bước vít me tải nặng $p_{\text{lead}} = 10\text{ mm}$ hoặc $16\text{ mm}$, tỷ số truyền đai răng/hộp số hành tinh $i$), cài đặt phân số **Hộp số điện tử (`Electronic Gear Ratio`)** sao cho:
  $$P_{\text{rev}} = \frac{p_{\text{lead}}\text{ [mm]} \times 1000}{i} \quad \Longrightarrow \quad \mathbf{1\text{ xung lệnh (Pulse)} = 1\text{ \mu m hành trình vít me}}$$
- **Kiểm tra băng thông xung:** Ở tốc độ lao xuống nhanh cực đại $v_{\max} = 150\text{ mm/s}$, tần số xung lệnh chỉ là:
  $$f_{\text{pulse}} = 150\text{ mm/s} \times 1000\text{ pulse/mm} = 150\text{ kHz} \ll 2000\text{ kHz (giới hạn FPGA)}$$
  Tức mới dùng **7.5% băng thông phần cứng**, dư địa chống nhiễu vi sai cực kỳ an toàn!

### 2.2. Bảng phân bổ 6 trục trên `SMC606-IEC`
| Cổng trên bo | Tên trục | Cơ cấu chấp hành | Phản hồi về `SMC606-IEC` | Ghi chú điều khiển |
|---|---|---|---|---|
| **`Axis 0`** | **`Y1`** | AC Servo + Vít me dầm chấn **Trái** | **Thước quang thẳng Trái** (`1 µm`, `RS422`) vào `ENC0` | Vòng kép: Pulse/Dir + Bù thước quang độc lập |
| **`Axis 1`** | **`Y2`** | AC Servo + Vít me dầm chấn **Phải** | **Thước quang thẳng Phải** (`1 µm`, `RS422`) vào `ENC1` | Đồng bộ song song `Y1–Y2` + Bù lệch tải |
| **`Axis 2`** | **`X`** | AC Servo cữ sau tiến/lùi (`Backgauge X`) | Encoder motor (hoặc bỏ trống nếu đóng vòng tại Driver) | Định vị nhanh S-Curve + rút né phôi (`Retract`) |
| **`Axis 3`** | **`R`** | AC Servo nâng/hạ chiều cao cữ (`Backgauge R`) | Encoder motor | Tránh va chạm cối khi đổi bậc cữ |
| **`Axis 4`** | **`V`** *(hoặc `Z1`)* | Servo/Step vòng kín nêm **Bù võng bàn dưới (`Crowning`)** | Encoder / Cảm biến gốc `Home` | Chạy định vị trước nhát chấn theo lực tính toán |
| **`Axis 5`** | **`Z1 / Z2`** | Ngón chặn lùa trái/phải | Encoder / Cảm biến gốc `Home` | *Mở rộng:* Nếu máy có đủ cả `Z1, Z2` lẫn `V`, chuyển trục `V` sang chạy qua `RS485 Modbus` / `CANopen` |

### 2.3. Sơ đồ chẻ nhánh đầu giắc `DB25` (`Axis 0` & `Axis 1`) cho `Y1, Y2`
Trên `SMC606`, mỗi cổng trục `Axis 0..5` là 1 giắc `DB25` tích hợp chung cả **Xung/Chiều đi tới Driver Servo** lẫn **Ngõ vào Encoder đọc Thước quang thẳng** (nên dùng bo cầu đấu chuyển đổi `ACC25_EX` để tách dây sạch sẽ):

> [!CAUTION]
> **Cảnh báo điện áp sống còn (`5V` vs `24V`):**
> - Chân `Pin 7 (+5V)` trên giắc `DB25` là nguồn nội **`+5V DC`** cấp nuôi đầu đọc thước quang `RS422`. **TUYỆT ĐỐI KHÔNG** đấu nhầm dây `+24V` (`Pin 14 E24V`) vào chân nguồn của thước quang hoặc chân `A+/A-/B+/B-/Z+/Z-` — sẽ cháy tức thì đầu đọc thước quang và chip thu `RS422` trên `SMC606-IEC`!

| Chân `DB25` (`Axis 0 / 1`) | Tín hiệu | Đấu đi đâu (Nhánh chẻ đôi) | Chức năng trong máy chấn |
|---|---|---|---|
| `Pin 23` / `Pin 11` | `PUL+` / `PUL-` | $\rightarrow$ **Driver Servo `Y1 / Y2`** | Phát xung vị trí vi sai `5V` (`1 xung = 1 µm`) |
| `Pin 9` / `Pin 22` | `DIR+` / `DIR-` | $\rightarrow$ **Driver Servo `Y1 / Y2`** | Tín hiệu chiều quay vi sai `5V` |
| `Pin 3` / `Pin 15` | `SRVON` / `RESET` | $\rightarrow$ **Driver Servo `Y1 / Y2`** | Bật Servo (`Servo Enable`) & Xóa lỗi (`Alarm Reset`) |
| `Pin 2` | `ALM` | $\leftarrow$ **Driver Servo `Y1 / Y2`** | Báo lỗi từ Driver Servo cắt khẩn cấp chu trình |
| `Pin 14` / `Pin 1` | `E24V` / `EGND` | Nguồn I/O cách ly `24V DC` | Cấp nguồn mạch opto `SRVON / ALM / RESET` |
| `Pin 17` / `Pin 4` | `A+` / `A-` | $\leftarrow$ **Thước quang thẳng `Y1 / Y2`** | Xung pha A vi sai `RS422` (`1 µm`) gắn trên khung chữ C |
| `Pin 18` / `Pin 5` | `B+` / `B-` | $\leftarrow$ **Thước quang thẳng `Y1 / Y2`** | Xung pha B vi sai `RS422` (`1 µm`) |
| `Pin 19` / `Pin 6` | `Z+` / `Z-` | $\leftarrow$ **Thước quang thẳng `Y1 / Y2`** | **Vạch gốc tham chiếu (`Reference Mark`)** căn song song đầu ngày |
| `Pin 7` / `Pin 20` | `+5V` / `DGND` | $\rightarrow$ **Thước quang thẳng `Y1 / Y2`** | Nguồn nuôi `+5V DC` và Mass số cho thước quang (bọc giáp chống nhiễu nối đất 1 đầu) |

### 2.4. Quy hoạch các chân `24V DI / DO` đặc thù máy chấn Vít me
| Nhóm | Tên tín hiệu logic | Thiết bị ngoại vi | Ý nghĩa điều khiển |
|---|---|---|---|
| **DI nhanh** | `DI_Y1_TLC`, `DI_Y2_TLC` | Ngõ ra `Torque Limit Reached` của 2 Driver Servo | Báo chạm trần lực cài đặt (chống đâm cối lúc lao nhanh & chống quá tấn lúc chấn) |
| **DI an toàn** | `DI_SafetyRelay_OK` | Tiếp điểm phụ `Safety Relay` (E-Stop + Cửa sau + `STO` feedback) | Báo mạch cứng an toàn đã đóng; mất tín hiệu này lập tức hủy chu trình PLC |
| **DI quang học** | `DI_AOPD_Clear`, `DI_AOPD_MutePerm` | Bộ bảo vệ ngón tay Laser (`Lazersafe / Fiessler AKAS`) | `Clear = FALSE` khi vướng tay ở tốc độ nhanh; xác nhận trạng thái `Muting` dưới điểm `Mute` |
| **DI vận hành** | `DI_Pedal_Down`, `DI_Pedal_Up` | Bàn đạp chân công nghiệp 3 nấc *(nấc 3 kịch sàn đi thẳng vào Safety Relay)* | Lệnh đạp chày đi xuống / đạp rút chày lên |
| **DO nhanh** | `DO_TorqueLimit_Low` | Chân `DI (Internal Torque Limit Switch)` của cả 2 Driver `Y1, Y2` | **`TRUE`:** Khóa mô-men thấp (`~40%`) khi chạy nhanh chống nổ vít me khi đâm cối; **`FALSE`:** Mở sang mô-men chấn làm việc khi đã qua `Mute Point` |
| **DO cơ điện** | `DO_AutoLube_Pump` | Bơm mỡ bôi trơn tự động cho 2 đai ốc vít me `Y1, Y2` | Bật theo chu kỳ đếm nhát chấn lưu trong `RETAIN` |

---

## 3. Kiến Trúc Phần Mềm 2 Tầng & Bảng Giao Thức `Modbus TCP` (`Ubuntu` $\leftrightarrow$ `SMC606-IEC`)

### 3.1. Sơ đồ phân tầng trách nhiệm phần mềm
```mermaid
flowchart TB
    subgraph UBUNTU["Tầng 1: Mini-PC Cảm Ứng Linux / Ubuntu (Python Qt6 / C++ Qt6)"]
        CAD["Trình vẽ biên dạng 2D/3D<br/>& Thư viện Chày / Cối / Vật liệu"] --> CAM["Giải trình tự chấn (Bend Sequence)<br/>Trải phẳng tôn (K-factor) & Bù đàn hồi"]
        CAM --> CALC["Tính tọa độ từng bước chấn:<br/>BDC Y1/Y2, Mute, Tonnage %, X, R, V"]
        DASH["Màn hình vận hành thời gian thực:<br/>Đồ thị Y1/Y2, Góc chấn, Lực %, Cảnh báo"]
    end

    subgraph PLC["Tầng 2: SMC606-IEC (CODESYS V3.5 — Tác vụ cứng 1 ms)"]
        MB["Modbus TCP Server (Port 502)<br/>Bảng Lệnh & Telemetry 50 Hz"]
        SM["Máy trạng thái 7 pha máy chấn<br/>& Quy hoạch S-Curve 500 µs"]
        SYNC["Vòng ngoài Thước quang 1 ms:<br/>Bù banh khung chữ C độc lập Y1/Y2 + Chống vặn dầm"]
        RS485_M["Modbus RTU Master (10 ms):<br/>Ghi Working Torque % & Đọc tải thực Servo"]
    end

    subgraph HW["Tầng 3: Chấp Hành & An Toàn Độc Lập"]
        DRV["2x Driver AC Servo Y1, Y2<br/>(Pulse/Dir 1µm + Điện trở xả + Phanh từ 24V)"]
        SCALE["2x Thước quang thẳng RS422 (1 µm)<br/>Gắn trên khung chữ C độc lập"]
        SAFE["Mạch cứng Safety Cat.4 / PL e:<br/>AOPD Laser Safe + Bàn đạp nấc 3 + E-Stop -> Cắt thẳng STO"]
    end

    CALC -- "Modbus TCP (Port 502)<br/>Ghi Recipe bước chấn" --> MB
    MB -- "Polling 20-50 ms" --> DASH
    MB <--> SM
    SM <--> SYNC
    SYNC -- "PUL/DIR (150 kHz max)<br/>+ DO_TorqueLimit_Low" --> DRV
    SCALE -- "RS422 ENC0, ENC1 + Z-Latch" --> SYNC
    RS485_M <-- "RS485 Modbus RTU" --> DRV
    SAFE -- "Ngắt phần cứng trực tiếp" --> DRV
    SAFE -- "Trạng thái giám sát DI" --> SM
```

### 3.2. Đặc tả Bảng Thanh Ghi `Modbus TCP` chuẩn hóa cho AI viết UI Ubuntu
Sử dụng quy ước số nguyên có dấu `INT32` (ghép từ 2 thanh ghi `16-bit` liên tiếp theo thứ tự `Little-Endian Word` của CODESYS ARM) với **đơn vị chuẩn hóa là micromet (`µm`, `1 mm = 1000 µm`) và phần mười phần trăm (`0.1%`)** để tránh hoàn toàn lỗi giải mã `IEEE-754 Float` giữa các nền tảng:

#### A. Vùng Ghi từ Ubuntu xuống `SMC606-IEC` (`Holding Registers 40001..40060` — Recipe bước chấn hiện tại)
| Địa chỉ Word (`0-based`) | Kiểu dữ liệu | Tên biến | Đơn vị | Mô tả chức năng |
|---|---|---|---|---|
| `0` | `UINT16` | `u16CmdWord` | Bitmask | `Bit0`: Enable System, `Bit1`: Start Reference Homing, `Bit2`: Step Ready/Valid, `Bit3`: Clear Fault, `Bit4`: Manual Jog Mode, `Bit5`: Force Lube Wipe |
| `1` | `UINT16` | `u16StepID` | Số thứ tự | ID bước chấn hiện tại (`1..N`); tăng số này báo PLC nạp bước mới |
| `2..3` | `INT32` | `i32TopOpen_Y_um` | `µm` | Điểm mở miệng chày sau khi rút lên (`Top Mute`, tiết kiệm hành trình thừa) |
| `4..5` | `INT32` | `i32MutePoint_Y_um` | `µm` | Tọa độ chuyển tốc độ nhanh $\rightarrow$ tốc độ ép chậm (`cách mặt tôn 4000..6000 µm`) |
| `6..7` | `INT32` | `i32PinchPoint_Y_um` | `µm` | Tọa độ mũi chày chạm mặt trên tấm tôn |
| `8..9` | `INT32` | `i32Target_Y1_um` | `µm` | **Điểm chết dưới (`BDC`) mục tiêu bên Trái** (theo thước quang `ENC0`) |
| `10..11` | `INT32` | `i32Target_Y2_um` | `µm` | **Điểm chết dưới (`BDC`) mục tiêu bên Phải** (cho phép đặt khác `Y1` khi chấn côn *Conical Bending*) |
| `12` | `UINT16` | `u16ApproachVel_mm_s` | `0.1 mm/s` | Tốc độ lao nhanh trên không (vd: `1200` = `120.0 mm/s`) |
| `13` | `UINT16` | `u16PressVel_mm_s` | `0.1 mm/s` | Tốc độ ép chấn an toàn dưới điểm `Mute` (**bắt buộc `<= 100` tức `<= 10.0 mm/s`** nếu không có AOPD động) |
| `14` | `UINT16` | `u16ReturnVel_mm_s` | `0.1 mm/s` | Tốc độ rút chày nhanh đi lên (vd: `1300` = `130.0 mm/s`) |
| `15` | `UINT16` | `u16DwellTime_ms` | `ms` | Thời gian ngâm giữ tại điểm chết dưới triệt đàn hồi (`100..2000 ms`) |
| `16` | `UINT16` | `u16DecompDist_um` | `µm` | Quãng đường xả tải đàn hồi chậm trước khi rút nhanh (`1500..2500 µm`) |
| `17` | `UINT16` | `u16WorkTorque_Y1_permil` | `0.1 %` | Trần mô-men chấn cho phép của `Y1` (vd: `1450` = `145.0%` rated torque) |
| `18` | `UINT16` | `u16WorkTorque_Y2_permil` | `0.1 %` | Trần mô-men chấn cho phép của `Y2` (hỗ trợ phân bổ lệch tâm) |
| `20..21` | `INT32` | `i32Target_X_um` | `µm` | Tọa độ cữ sau `X` của bước chấn |
| `22..23` | `INT32` | `i32Retract_X_um` | `µm` | Khoảng lùi né cữ `X` ngay khi mũi chày kẹp tôn tại `Pinch Point` |
| `24..25` | `INT32` | `i32Target_R_um` | `µm` | Tọa độ chiều cao cữ `R` |
| `26..27` | `INT32` | `i32Target_V_Crown_um` | `µm` | Vị trí nêm bù võng bàn dưới `V` |

#### B. Vùng Đọc từ `SMC606-IEC` lên Ubuntu (`Input Registers 30001..30040` — Telemetry `20–50 Hz`)
| Địa chỉ Word (`0-based`) | Kiểu dữ liệu | Tên biến | Đơn vị | Mô tả hiển thị trên Ubuntu UI |
|---|---|---|---|---|
| `0` | `UINT16` | `u16BendState` | Enum `0..9` | Pha hiện tại của máy trạng thái chấn (`0:Idle .. 7:Return, 8:Homing, 9:Fault`) |
| `1` | `UINT16` | `u16StatusFlags` | Bitmask | `Bit0`: Referenced (đã về gốc Z thước quang), `Bit1`: Backgauge InPos, `Bit2`: SafetyOK, `Bit3`: StepCompleted, `Bit4`: LubeWarning |
| `2` | `UINT16` | `u16FaultCode` | Mã lỗi | `0`: OK, `1`: Skew Exceeded (`Y1-Y2`), `2`: Crash Torque Trip during Fast Approach, `3`: Over-Tonnage Trip, `4`: Servo Alarm, `5`: AOPD Beam Blocked, `6`: Scale Wire Break |
| `4..5` | `INT32` | `i32Actual_Y1_Scale_um` | `µm` | Tọa độ thực thước quang Trái `ENC0` |
| `6..7` | `INT32` | `i32Actual_Y2_Scale_um` | `µm` | Tọa độ thực thước quang Phải `ENC1` |
| `8..9` | `INT32` | `i32Skew_Y1_Y2_um` | `µm` | Độ lệch song song tức thời `ENC0 - ENC1` |
| `10..11` | `INT32` | `i32Deflection_Y1_um` | `µm` | **Độ banh khung chữ C thực tế bên Trái** (`MotorCmd_Y1 - Scale_Y1`) — cực hữu ích để tự học bù đàn hồi! |
| `12..13` | `INT32` | `i32Deflection_Y2_um` | `µm` | **Độ banh khung chữ C thực tế bên Phải** (`MotorCmd_Y2 - Scale_Y2`) |
| `14` | `INT16` | `i16ActualTorque_Y1_permil`| `0.1 %` | Mô-men thực đọc từ Servo `Y1` qua `RS485` |
| `15` | `INT16` | `i16ActualTorque_Y2_permil`| `0.1 %` | Mô-men thực đọc từ Servo `Y2` qua `RS485` |
| `16..17` | `INT32` | `i32Actual_X_um` | `µm` | Vị trí thực cữ sau `X` |
| `18..19` | `INT32` | `i32Actual_R_um` | `µm` | Vị trí thực chiều cao cữ `R` |
| `20..21` | `UINT32` | `u32TotalStrokes_Retain` | Nhát | Tổng số nhát chấn tích lũy lưu trong `RETAIN` |

---

## 4. Công Thức Toán Học Tầng Thượng Vị (`Ubuntu Bend-CAM Engine`)

AI phát triển phần mềm trên Ubuntu cần cài đặt sẵn 3 mô-đun tính toán công nghệ sau để xuất ra bảng Recipe ở Mục `3.2.A`:

### 4.1. Tính chiều sâu chấn không chạm đáy (`Air Bending Penetration Depth`)
Cho bề dày tấm tôn $t$, khẩu độ khe cối chữ V hiệu dụng $V_e$, bán kính vai cối $R_d$, bán kính mũi chày $R_p$, góc mở cối $\alpha_d$, và góc chấn mục tiêu sau khi hồi đàn hồi $\alpha_{\text{target}}$ (tính góc lọt lòng sau chấn, ví dụ $90^\circ$):

1. **Góc chấn dưới tải có bù đàn hồi (`Overbend Angle`):**
   $$\alpha_{\text{loaded}} = \alpha_{\text{target}} - \Delta\alpha_{\text{springback}}(t, V_e, \sigma_b, R_i)$$
   *(Mặc định khởi tạo bảng tra $\Delta\alpha_{\text{springback}} \approx 1.5^\circ \sim 3.0^\circ$ cho thép CT3/SS400, $3.0^\circ \sim 6.0^\circ$ cho Inox 304, đồng thời cho phép thợ nhập góc đo thực tế nhát đầu để phần mềm tự nội suy hệ số bù vật liệu $\delta Y$ chỉ sau 1 lần thử).*
2. **Độ lún mũi chày tính từ mặt trên tấm tôn ($Y_{\text{pen}}$):**
   Với bán kính uốn trong tự nhiên khi chấn tự do $R_i \approx 0.16 \cdot V_e$ (thép cacbon thấp; $0.20 \cdot V_e$ với Inox):
   $$Y_{\text{pen}} = \frac{V_e}{2 \tan\left(\frac{\alpha_{\text{loaded}}}{2}\right)} - \left(R_p + t + R_d\right)\cdot\left[\frac{1}{\sin\left(\frac{\alpha_{\text{loaded}}}{2}\right)} - 1\right] + t$$
3. **Suy ra tọa độ Điểm chết dưới (`BDC`):**
   Nếu hệ tọa độ máy lấy mặt trên của cối $V$ làm mốc $Y = 0$ (chiều dương hướng lên trên):
   $$\text{PinchPoint\_Y} = t, \qquad \text{MutePoint\_Y} = t + d_{\text{mute}}\text{ (thường } 5\text{ mm)}, \qquad \text{Target\_Y}_{\text{BDC}} = t - Y_{\text{pen}}$$

### 4.2. Tính Lực chấn (`Bending Tonnage`) & Trần Mô-men Bảo vệ Vít me
Lực chấn tự do $F_{\text{bend}}$ (đơn vị `kN`, với $10\text{ kN} \approx 1\text{ tấn}$) tính theo chiều dài đường chấn $L\text{ [mm]}$, chiều dày tôn $t\text{ [mm]}$, khe cối $V\text{ [mm]}$ và giới hạn bền kéo vật liệu $\sigma_b\text{ [MPa]}$ ($\sigma_b \approx 420\text{ MPa}$ cho thép đen, $620\text{ MPa}$ cho Inox 304):

$$F_{\text{bend}}\text{ [kN]} = \frac{1.42 \cdot \sigma_b \cdot L \cdot t^2}{1000 \cdot V}$$

- **Kiểm tra an toàn chày/cối ngay trên UI Ubuntu:** Nếu $F_{\text{bend}} / (L/1000) > F_{\text{max\_tool}}\text{ [kN/m]}$ (giới hạn chịu tải trên mỗi mét dài của chày cổ ngỗng mảnh) **HOẶC** $F_{\text{bend}} > F_{\text{machine\_max}}$ $\rightarrow$ **Cấm xuất lệnh xuống PLC và cảnh báo đỏ trên màn hình!**
- **Quy đổi sang Trần Mô-men Servo (`u16WorkTorque_Y1/Y2`) có tính tới vị trí đặt phôi lệch tâm:**
  Gọi $W_{\text{machine}}$ là khoảng cách tâm-đến-tâm giữa hai vít me `Y1` và `Y2`, và $x_{\text{part}} \in [0, W_{\text{machine}}]$ là vị trí trọng tâm tấm tôn tính từ vít me `Y1` (mặc định giữa bàn máy $x_{\text{part}} = W_{\text{machine}}/2$):
  $$F_{Y1} = F_{\text{bend}} \cdot \left(1 - \frac{x_{\text{part}}}{W_{\text{machine}}}\right), \qquad F_{Y2} = F_{\text{bend}} \cdot \left(\frac{x_{\text{part}}}{W_{\text{machine}}}\right)$$
  Mô-men cần thiết trên mỗi trục động cơ Servo (với hiệu suất cơ khí vít me + đai $\eta \approx 0.88$):
  $$T_{\text{motor}, k}\text{ [N}\cdot\text{m]} = \frac{F_{Yk}\text{ [N]} \cdot p_{\text{lead}}\text{ [m]}}{2\pi \cdot i \cdot \eta}$$
  Cài đặt giới hạn mô-men gửi xuống Driver `Y1, Y2` bằng **`125%` giá trị $T_{\text{motor}, k}$** (nhưng luôn kẹp trần không vượt quá giới hạn chịu tải an toàn của đai ốc vít me!).

---

## 5. Đặc Tả 5 Thuật Toán Điều Khiển Cốt Lõi Dưới `SMC606-IEC` (`CODESYS ST`)

### 5.1. Quy trình Căn gốc Song song `Z-Index` đầu ngày (`Dual-Scale Reference Homing`)
Vì thước quang `RS422` là tương đối (`Incremental`), khi mới cấp nguồn máy **CẤM CHẤN** (`bReferenced = FALSE`) cho tới khi chạy xong pha căn gốc:
1. Khóa giới hạn mô-men thấp (`DO_TorqueLimit_Low := TRUE`).
2. Kiểm tra chênh lệch cảm biến hành trình trên của `Y1` và `Y2`. Kéo đồng thời `Y1, Y2` đi chậm (`10 mm/s`) về phía công tắc gốc trên, sau đó đảo chiều nhích chậm (`2 mm/s`) qua vạch tham chiếu **`Z-Index` (`Pin 19/6`)** của 2 cây thước quang.
3. Kích hoạt khối **High-Speed Latch (`MC_TouchProbe`)** của `SMC606-IEC` trên `ENC0` và `ENC1`: phần cứng FPGA tự động chốt tọa độ tại đúng sườn xung `Z` với sai số `1 µm`.
4. Gán tọa độ chuẩn nhà máy `Y1_RefOffset` và `Y2_RefOffset` (đã hiệu chuẩn bằng căn mẫu song song 2 đầu bàn chấn lúc lắp máy) $\rightarrow$ đưa cả 2 trục về `TopOpen_Y` song song tuyệt đối `ENC0 = ENC1` rồi bật cờ `bReferenced := TRUE`.

### 5.2. Vòng lặp Bù Thước quang Độc lập `Y1 / Y2` & Bảo vệ Chống vặn dầm (`Anti-Rack Skew Guard`)
Chạy trong tác vụ ưu tiên cao nhất (**chu kỳ cứng `1 ms`**):
- **Giám sát độ vặn dầm liên tục mọi lúc (kể cả khi Jog tay lẫn Auto):**
  $$\Delta Y_{\text{skew}} = \text{ENC0}_{\text{um}} - \text{ENC1}_{\text{um}}$$
  - Ngưỡng cảnh báo mềm $|\Delta Y_{\text{skew}}| > 400\text{ \mu m}$ *(khi không ở chế độ chấn côn)*: giảm hệ số vận tốc trục đang lao nhanh hơn để trục kia bắt kịp.
  - **Ngưỡng cắt khẩn cấp cứng $|\Delta Y_{\text{skew}}| > 1200\text{ \mu m}$ (`1.2 mm`):** Ngắt lệnh `MC_Stop` tốc độ khẩn cấp cả `Y1` và `Y2` ngay trong `1 ms`, nhả `SRVON` nếu vượt `2.0 mm`, bật mã lỗi `FaultCode = 1 (Skew Exceeded)` để bảo vệ ray dẫn hướng và đai ốc vít me không bị bẻ gãy!
- **Bù độ banh khung chữ C độc lập hai bên ở pha ép tinh (`Phase 4`):**
  Khi chấn lệch tâm một bên bàn máy, khung chữ C bên chịu tải nặng có thể banh ra `450 µm` trong khi bên kia chỉ banh `50 µm`. Do đó ở pha ép cuối hành trình, **không phát chung số xung cho 2 motor**, mà tính sai số độc lập từng bên trực tiếp từ 2 thước quang:
  $$e_{Y1} = \text{i32Target\_Y1\_um} - \text{ENC0}_{\text{um}}, \qquad e_{Y2} = \text{i32Target\_Y2\_um} - \text{ENC1}_{\text{um}}$$
  Sử dụng vận tốc bù tỉ lệ có bão hòa (Clamped P-Velocity / `MC_MoveSuperimposed` mỗi chu kỳ) cho từng vít me:
  $$v_{\text{comp}, k} = \text{LIMIT}\left(-v_{\text{fine\_max}}, \; K_p \cdot e_{Yk}, \; +v_{\text{fine\_max}}\right)$$
  (với $v_{\text{fine\_max}} \approx 3.0\text{ mm/s}$, dải chết hội tụ `|e_{Yk}| <= 5 µm` là khóa đứng vị trí!). Nhờ vậy bên nào khung máy bị banh nhiều hơn thì vít me bên đó tự động xoay bù thêm đúng số micromet bị banh, giữ cạnh dưới của chày song song tuyệt đối với mặt cối!

### 5.3. Máy Trạng Thái 7 Pha Chuẩn Máy Chấn Vít Me (`CODESYS ST` Reference Skeleton)

```iecst
(* Tác vụ PLC_PRG_FastMotion — Chu kỳ cứng T_s = 1 ms trên SMC606-IEC *)
i32Skew_Y1_Y2_um := i32Actual_Y1_Scale_um - i32Actual_Y2_Scale_um;

(* 1. Lớp bảo vệ cứng kiểm tra mỗi 1 ms trước mọi trạng thái *)
IF NOT DI_SafetyRelay_OK OR AxisY1.bError OR AxisY2.bError THEN
    eBendState := BEND_FAULT;
    u16FaultCode := 4;
ELSIF ABS(i32Skew_Y1_Y2_um - (i32Target_Y1_um - i32Target_Y2_um)) > 1200 THEN
    (* Lệch song song vượt 1.2 mm -> Cắt khẩn chống kẹt gãy vít me *)
    eBendState := BEND_FAULT;
    u16FaultCode := 1;
END_IF

CASE eBendState OF

    BEND_0_SETUP_BACKGAUGE:
        (* Khóa trần mô-men thấp 40% khi không ép tôn; định vị X, R, V *)
        DO_TorqueLimit_Low := TRUE;
        MoveBackgaugeAxes(i32Target_X_um, i32Target_R_um, i32Target_V_Crown_um);
        (* Tác vụ nền RS485 đã ghi sẵn u16WorkTorque_Y1/Y2 xuống 2 Driver *)
        IF bBackgaugeInPos AND bTorqueRecipeWritten AND DI_Pedal_Down AND DI_AOPD_Clear THEN
            eBendState := BEND_1_FAST_APPROACH;
        END_IF

    BEND_1_FAST_APPROACH:
        (* Lao nhanh xuống điểm Mute với trần mô-men khóa thấp chống đâm cối *)
        DO_TorqueLimit_Low := TRUE;
        IF NOT DI_Pedal_Down THEN
            StopSmoothBothY(); (* Nhả bàn đạp giữa chừng -> đứng yên an toàn *)
        ELSIF NOT DI_AOPD_Clear THEN
            StopEmergencyBothY();
            u16FaultCode := 5; (* Vướng ngón tay vào tia Laser bảo vệ *)
            eBendState := BEND_FAULT;
        ELSIF DI_Y1_TLC OR DI_Y2_TLC THEN
            StopEmergencyBothY();
            u16FaultCode := 2; (* Chạm vật cản trên không -> Cứu sống vít me! *)
            eBendState := BEND_FAULT;
        ELSE
            CommandSyncMoveTo(i32MutePoint_Y_um, u16ApproachVel_mm_s);
            IF (i32Actual_Y1_Scale_um <= i32MutePoint_Y_um + 200) AND
               (i32Actual_Y2_Scale_um <= i32MutePoint_Y_um + 200) THEN
                eBendState := BEND_2_MUTE_TRANSITION;
            END_IF
        END_IF

    BEND_2_MUTE_TRANSITION:
        (* Đã hạ tốc độ <= 10 mm/s tại Mute Point; xác nhận AOPD Mute rồi mở Working Torque *)
        IF DI_AOPD_MutePerm THEN
            DO_TorqueLimit_Low := FALSE; (* Chuyển sang trần lực chấn làm việc *)
            eBendState := BEND_3_COARSE_PRESSING;
        END_IF

    BEND_3_COARSE_PRESSING:
        (* Ép tấm tôn xuống sát điểm chết dưới; rút né cữ X khi chạm Pinch Point *)
        IF DI_Y1_TLC OR DI_Y2_TLC THEN
            StopEmergencyBothY();
            u16FaultCode := 3; (* Quá tải lực chấn cho phép của chày/cối! *)
            eBendState := BEND_FAULT;
        END_IF
        IF (i32Actual_Y1_Scale_um <= i32PinchPoint_Y_um) AND (i32Retract_X_um > 0) THEN
            RetractBackgaugeX(i32Target_X_um + i32Retract_X_um);
        END_IF
        CommandSyncPressing(i32Target_Y1_um + 150, i32Target_Y2_um + 150, u16PressVel_mm_s);
        IF (i32Actual_Y1_Scale_um <= i32Target_Y1_um + 200) AND
           (i32Actual_Y2_Scale_um <= i32Target_Y2_um + 200) THEN
            eBendState := BEND_4_FINE_SCALE_BDC_LOCK;
        END_IF

    BEND_4_FINE_SCALE_BDC_LOCK:
        (* Đóng vòng kín độc lập từng bên theo thước quang ENC0, ENC1 để bù banh khung chữ C *)
        RunIndependentScaleLoop_Y1(i32Target_Y1_um);
        RunIndependentScaleLoop_Y2(i32Target_Y2_um);
        IF (ABS(i32Target_Y1_um - i32Actual_Y1_Scale_um) <= 5) AND
           (ABS(i32Target_Y2_um - i32Actual_Y2_Scale_um) <= 5) THEN
            tonDwell(IN := TRUE, PT := UINT_TO_TIME(u16DwellTime_ms));
            eBendState := BEND_5_BDC_DWELL;
        END_IF

    BEND_5_BDC_DWELL:
        (* Giữ tĩnh tại BDC cho tôn ổn định ứng suất dẻo, ghi nhận độ banh khung thực tế *)
        RunIndependentScaleLoop_Y1(i32Target_Y1_um);
        RunIndependentScaleLoop_Y2(i32Target_Y2_um);
        tonDwell(IN := TRUE);
        IF tonDwell.Q THEN
            tonDwell(IN := FALSE);
            eBendState := BEND_6_S_CURVE_DECOMPRESSION;
        END_IF

    BEND_6_S_CURVE_DECOMPRESSION:
        (* RẤT QUAN TRỌNG: Nhích lên chậm 1.5 - 2.0 mm theo S-Curve để xả êm lực căng đàn hồi
           của khung chữ C và vít me, chống nổ cơ khí "ĐÙNG" và chống quá áp DC Bus *)
        CommandSmoothUnloading(
            i32Target_Y1_um + UINT_TO_DINT(u16DecompDist_um),
            i32Target_Y2_um + UINT_TO_DINT(u16DecompDist_um),
            Vel_01mms := 100 (* 10.0 mm/s êm *)
        );
        IF (i32Actual_Y1_Scale_um >= i32Target_Y1_um + UINT_TO_DINT(u16DecompDist_um) - 50) THEN
            DO_TorqueLimit_Low := TRUE; (* Khóa lại mô-men bảo vệ thấp *)
            u32TotalStrokes_Retain := u32TotalStrokes_Retain + 1;
            eBendState := BEND_7_FAST_RETURN;
        END_IF

    BEND_7_FAST_RETURN:
        (* Rút nhanh về độ cao mở miệng TopOpen_Y & báo Ubuntu UI chuyển bước chấn k+1 *)
        CommandSyncMoveTo(i32TopOpen_Y_um, u16ReturnVel_mm_s);
        IF (i32Actual_Y1_Scale_um >= i32TopOpen_Y_um - 100) THEN
            bStepCompletedFlag := TRUE;
            eBendState := BEND_0_SETUP_BACKGAUGE;
        END_IF

END_CASE
```

### 5.4. Cơ chế Bảo vệ Mô-men 2 Cấp (`Hardware Fast Switch` + `RS485 Modbus RTU`)
Để khắc phục 100% nhược điểm của Xung/Chiều (không có PDO mô-men từng mili-giây như EtherCAT):
1. Cấu hình tham số trên 2 bộ Driver AC Servo `Y1, Y2` (ví dụ dòng Inovance `SV660P`, Delta `ASDA-B3`, Leadshine `L7`):
   - `Torque Limit Source`: Chọn chế độ **chuyển đổi giữa `Internal Torque Limit 1` và `Internal Torque Limit 2` bằng 1 chân `DI`** trên Driver (nối với `DO_TorqueLimit_Low` của `SMC606-IEC`, thời gian đáp ứng `< 0.5 ms`).
   - `Internal Torque Limit 1` (khi `DO_TorqueLimit_Low = TRUE`): Cài cố định **`40%`** (chỉ đủ kéo dầm chấn chạy không tải).
   - `Internal Torque Limit 2` (khi `DO_TorqueLimit_Low = FALSE`): Được tác vụ `RS485 Modbus RTU` (`10 ms`) trên `SMC606-IEC` ghi đè trước mỗi bước chấn bằng giá trị `u16WorkTorque_Y1 / Y2` (lưu vào RAM của Driver Servo, **lưu ý ghi vào thanh ghi RAM không ghi vào EEPROM** của Driver để không làm mòn chu kỳ ghi Flash của Servo!).
2. Cấu hình 1 chân `DO` của mỗi Driver Servo làm ngõ ra **`TLC` (`Torque Limit Reached`)** nối về `DI_Y1_TLC` và `DI_Y2_TLC` của `SMC606-IEC`.

### 5.5. Chu trình Đảo mỡ Chống mòn cục bộ Vít me (`Short-Stroke Anti-Starvation`)
Trên máy chấn vít me, 90% tải trọng ép diễn ra lặp đi lặp lại trong đúng `5 – 10 mm` cuối hành trình làm mỡ bôi trơn bị ép văng khỏi rãnh bi khu vực đó:
- Sử dụng biến `u32TotalStrokes_Retain` và `u32StrokesSinceLastWipe_Retain` trong vùng nhớ `RETAIN` (`64 KB`) của `SMC606-IEC`.
- Mỗi khi `u32StrokesSinceLastWipe_Retain >= 300` (và máy đang ở trạng thái chờ giữa 2 phôi): PLC bật cờ `LubeWarning` lên màn hình Ubuntu (hoặc tự động kích hoạt khi nhấn nút kết thúc lô hàng) $\rightarrow$ bật `DO_AutoLube_Pump` trong `3 s` đồng thời chạy `Y1, Y2` không tải **hết toàn bộ hành trình vít me từ đáy an toàn lên đỉnh cao nhất 2 lần** để đai ốc bi tráng đều lại màng mỡ mới.

---

## 6. Ràng Buộc An Toàn Phần Cứng Bắt Buộc (`ISO 12622 / EN 12622`)

> [!WARNING]
> **Quy tắc bất khả xâm phạm cho nhóm thiết kế tủ điện & AI viết phần mềm:**
> Máy chấn tôn có nguy cơ gây tai nạn dập/cắt ngón tay và sập dầm do trọng lực. **Phần mềm trên Ubuntu hoặc chương trình `CODESYS` trên `SMC606-IEC` KHÔNG BAO GIỜ được phép là lớp bảo vệ duy nhất!**

Bắt buộc thực thi 4 lớp bảo vệ phần cứng độc lập sau trong tủ điện:
1. **Phanh từ giữ tải mất điện đóng (`Spring-Applied 24V Holding Brake`) trên cả 2 motor `Y1` và `Y2`:**
   - Vít me bi có hiệu suất cơ khí ngược rất cao (`> 90%`), khi mất điện hoặc ngắt `Servo Enable`, trọng lượng dầm chấn nặng hàng trăm kg sẽ **tự xoay ngược vít me rơi sập xuống bàn cối** nếu không có phanh từ giữ trục!
2. **Cắt mô-men an toàn phần cứng (`STO - Safe Torque Off` đạt chuẩn `SIL 3 / PL e`):**
   - Nút dừng khẩn cấp `E-Stop`, cửa bảo vệ phía sau máy, công tắc bàn đạp chân **nấc thứ 3 (đạp hoảng loạn kịch sàn — `Panic Position`)**, và ngõ ra `OSSD1/OSSD2` của bộ bảo vệ ngón tay bằng tia Laser (`AOPD` gắn dưới mũi chày) phải đấu vào **Safety Relay / Safety Controller chuyên dụng** để **ngắt trực tiếp mạch cứng `STO` và đóng phanh từ của 2 Driver `Y1, Y2`**, đồng thời gửi 1 tiếp điểm phụ báo trạng thái về `SMC606-IEC`.
3. **Giới hạn tốc độ an toàn (`Safe Slow Speed <= 10 mm/s`):**
   - Nếu máy không trang bị bộ `AOPD` Laser chuyên dụng hoặc đang chuyển sang chế độ gá lắp khuôn (`Tool Setup / Mute Mode`), tốc độ đi xuống của chày chấn phải bị khóa cứng **`<= 10.0 mm/s`** ở cả phía UI Ubuntu lẫn hằng số kẹp trần `MIN(u16PressVel_mm_s, 100)` ngay bên trong code `CODESYS`!
4. **Điện trở xả hãm tái sinh (`External Braking Resistor`) công suất lớn cho cả 2 Driver `Y1, Y2`:**
   - Bắt buộc lắp điện trở xả ngoài cho cả 2 biến tần/driver Servo `Y1, Y2` để tiêu tán năng lượng khi hãm khẩn dầm chấn đang lao xuống `150 mm/s` và khi xả lực đàn hồi khung chữ C ở `Phase 6`.

---

## 7. Lộ Trình Triển Khai & Kiểm Thử Từng Bước (`Commissioning Roadmap`)

AI phát triển phần mềm và kỹ sư hiện trường cần bám sát thứ tự 5 bước kích hoạt an toàn sau (không đốt cháy giai đoạn):

1. **Bước 1 — Bench Test `Ubuntu <-> SMC606-IEC` không gắn motor vào vít me:**
   - Đổi IP tĩnh của `SMC606-IEC` sang mạng riêng nội bộ máy (`192.168.10.2`), chạy `Modbus TCP` `50 Hz` với app Ubuntu (`PySide6 / Qt6`), kiểm tra đọc/ghi chính xác toàn bộ bảng thanh ghi `INT32` ở Mục `3.2`.
2. **Bước 2 — Kiểm tra chiều đếm Thước quang `ENC0, ENC1` & Chốt vạch `Z-Index`:**
   - Kéo tay (hoặc nhích chậm) kiểm tra chiều dương của `ENC0` và `ENC1` khớp 100% với chiều dương phát xung `PUL0, PUL1` (`đi lên = dương`, `đi xuống = âm`), kiểm tra `1 mm` dịch chuyển thực nhảy đúng `1000 counts` trên cả `ENC0` và `ENC1`.
3. **Bước 3 — Test Bảo vệ Chống vặn dầm (`Skew Trip`) & Trần Mô-men 2 Cấp (`TLC`):**
   - Tháo khớp nối cơ khí (hoặc test trên bàn gỗ kê mềm dưới chày ở tốc độ chậm `5 mm/s` với trần mô-men cài siêu thấp `15%`): xác nhận khi chày vừa chạm miếng gỗ mềm, chân `DI_Y1_TLC` bật sáng và máy trạng thái `CODESYS` ngắt dừng tức thì trong `1 ms` (`FaultCode = 2`).
4. **Bước 4 — Căn chuẩn song song `Y1 - Y2` & Đo đường cong Banh khung chữ C (`Deflection Mapping`):**
   - Dùng đồng hồ so `0.001 mm` hoặc căn mẫu chuẩn hai đầu bàn máy để tinh chỉnh `Y1_RefOffset` và `Y2_RefOffset` sau khi bắt `Z-Index`.
   - Chấn thử tôn mỏng $\rightarrow$ dày dần từ `1 mm` lên tải định mức, ghi lại log `i32Deflection_Y1_um` và `i32Deflection_Y2_um` trên Ubuntu UI để kiểm chứng vòng kín `Phase 4` giữ `ENC0` và `ENC1` hội tụ trong phạm vi `±5 µm`.
5. **Bước 5 — Hiệu chuẩn Bảng bù Đàn hồi (`Springback Table`) & Bù võng giữa bàn (`Crowning V`):**
   - Chấn 1 tấm tôn dài toàn khổ bàn máy, đo góc ở đầu trái (`Y1`), chính giữa (`V`), và đầu phải (`Y2`) bằng thước đo góc điện tử `±0.1°` để hiệu chỉnh hệ số nêm bù võng `V` theo lực chấn $F_{\text{bend}}$.
