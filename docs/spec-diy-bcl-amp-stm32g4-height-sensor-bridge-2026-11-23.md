# Đặc Tả Thiết Kế Bo Mạch DIY "STM32G4 Laser Smart-Bridge" Thu Tín Hiệu Điện Dung `BCL-AMP` Zin & Xuất Analog Cho `SMC606-IEC` (V2)

- **Ngày lập:** 2026-11-23 | **Cập nhật V2:** 2026-11-24 *(đồng bộ chu kỳ `2 ms`, Watchdog `6–10 ms`, ngõ vào `IN20/LTC0` tích cực mức thấp & tùy chọn `PWM` dự phòng với [spec-smc606-iec-fiber-laser-tube-controller-2026-11-23.md](./spec-smc606-iec-fiber-laser-tube-controller-2026-11-23.md))*
- **Mục tiêu thiết kế:** Thay thế các bộ điều khiển chiều cao đắt tiền (như Raytools `QC300` / `BCS100`) **VÀ** thay thế luôn module mở rộng PLC Analog bằng **1 bo mạch nhúng tự làm (chi phí linh kiện < 1 triệu VNĐ)** đạt độ phân giải chiều cao `1 µm`, chu kỳ cập nhật `0.5 ms` (`2 kHz`), cách ly điện áp `3000 Vrms`.
- **Đối tượng sử dụng:** Kỹ sư phần cứng/firmware nhúng `STM32` & AI viết phần mềm điều khiển Laser trên `SMC606-IEC`.

---

## 1. Triết Lý Thiết Kế: Tận Dụng `BCL-AMP` Zin – Số Hóa Tốc Độ Cao Trong Tủ Điện

> [!TIP]
> **Tuyệt đối giữ nguyên cục `Preamp` zin gắn trên đầu cắt** (ví dụ **Bochu `BCL-AMP`**, **Raytools `TRA`**, hoặc `BTS26`). Cục này giá lẻ rất rẻ, đã đóng gói hoàn chỉnh mạch dao động LC cao tần siêu nhạy (`picofarad`), bù nhiệt và bọc kim chống nhiễu ngay sát vòng sứ mỏ cắt. Chúng ta **chỉ thiết kế bo giải mã trong tủ điện** nhận tín hiệu từ giắc 4 chân của `BCL-AMP`.

### 1.1. Đặc tính vật lý & Sơ đồ chân chuẩn của `BCL-AMP` (Giắc tròn `GX16-4`)

> [!WARNING]
> **Cảnh báo điện áp sống còn:** Chuẩn `BCL-AMP` phổ thông dùng nguồn nuôi **`+5V DC`**. Tuyệt đối **KHÔNG cấp `24V DC`** vào chân nguồn của `BCL-AMP` (sẽ nổ IC dao động ngay lập tức). Nếu đầu cắt dùng mã Preamp hãng khác, bắt buộc kiểm tra nhãn áp nuôi (`5V` hay `12V/24V`) trước khi cấp điện.

| Chân `GX16-4` | Tên tín hiệu | Mức điện áp / Dạng sóng thực tế | Mô tả vật lý |
|---|---|---|---|
| **Pin 1** | `VCC` | **`+5.0V DC` ổn áp siêu sạch** (`< 50 mA`) | Nguồn nuôi mạch dao động cao tần bên trong hộp Preamp |
| **Pin 2** | `SIG_OUT` | **Xung vuông `~5V TTL`, biến thiên tần số** | Xa phôi (`>15 mm`): **`~1.4 – 2.3 MHz`**<br>Tiến sát mặt thép (`2.5 mm → 0.1 mm`): tụt dần về **`~400 kHz`**<br>Chạm trực tiếp mặt thép (`Tip Touch`): mất dao động / sập tần số đột ngột |
| **Pin 3** | `GND` | `0V DC` (Mass nguồn cách ly) | Nối về mass nguồn cách ly riêng của tầng cảm biến |
| **Pin 4** | `SHIELD` | Vỏ chống nhiễu cáp | Nối vỏ kim loại và tiếp địa khung máy chuẩn `< 4 Ω` |

---

## 2. Sơ Đồ Khối Phần Cứng Tổng Thể ("3 Trong 1")

Một bo mạch nhỏ dùng vi điều khiển **`STM32G431CBT6` (`170 MHz` Cortex-M4F + Hardware FPU + CAN-FD + 2x DAC 12-bit)** giải quyết đồng thời 3 nhiệm vụ (cộng thêm 1 tùy chọn dự phòng) cho `SMC606-IEC`:
1. **Đo tần số `BCL-AMP` độ phân giải cao (`0.5 ms`)** → xuất chiều cao `1 µm` sang cổng **`ENC5` (RS422)** của `SMC606-IEC` *(hoặc cổng Handwheel `ENC` DB25 nếu `U_Support` dùng `ENC5` và FW ≥ V3.0)* với **độ trễ truyền thông `0 µs`**.
2. **Xuất ngắt cứng `TIP_TOUCH / CRASH` (`< 0.3 ms`, NPN tích cực mức thấp kéo xuống `EGND`)** → đưa thẳng vào chân **`IN20` (`LTC0`)** (thuộc nhóm `IN20..IN23` High-Speed Latch) của `SMC606-IEC` để chốt vị trí qua **`HighSpeedLatch-NEW`**.
3. **Nhận lệnh qua `CANopen 1 Mbps` (`CAN-0`, đồng bộ chu kỳ `2 ms`)** → xuất **2 kênh `Analog 0–10V`** điều khiển **Công suất nguồn Fiber Laser `3 kW`** và **Van tỷ lệ khí cắt (`O2`/`N2`)**.
4. *(Tùy chọn dự phòng `PWM` 16-bit)* Nếu kiểm thử bench thấy `PWM0` của `SMC606-IEC` (`5V` cách ly, `PWM_SetVal`) bị bước nhảy thô `1%`, glitch khi đổi liên tục hoặc nguồn Laser cần mức `24V`, `STM32G4` có thể phát luôn kênh **`LASER_PWM` 16-bit cách ly (`5–20 kHz`)** nhận setpoint qua `RPDO2`.

```mermaid
flowchart LR
    subgraph HEAD["Cụm Đầu Súng Cắt Laser"]
        NOZ["Bép đồng + Vòng sứ"] -- "Cáp RF Coax" --> AMP["Hộp BCL-AMP Zin"]
    end

    subgraph ISO["Tầng Cách Ly 3000V Trên Bo DIY"]
        PWR["B2405S-1W + Lọc LC<br/>+ LDO siêu sạch LP5907 (+5V)"] --> AMP
        AMP -- "Pin 2: Xung 0.4~2.3 MHz" --> SCH["74LVC1G14 Schmitt<br/>+ R kẹp bảo vệ"]
        SCH --> D_ISO["IC Cách ly số 100Mbps<br/>ISO7721 / ADuM1201"]
    end

    subgraph MCU["Vi Điều Khiển STM32G431CBT6 (170 MHz)"]
        TIM["TIM2 32-bit Capture<br/>Reciprocal Counter (0.5 ms)"]
        DSP["Lọc Median 5 mẫu<br/>+ Bảng chuẩn hóa LUT 50 điểm"]
        QENC["Bộ phát xung pha A/B<br/>(1 xung = 1 µm)"]
        CAN["CANopen Slave Node<br/>(FDCAN1 @ 1 Mbps)"]
        DAC12["2x Internal 12-bit DAC<br/>(Laser Power & Gas Valve)"]
        D_ISO --> TIM --> DSP --> QENC
        DSP --> CAN
        CAN --> DAC12
    end

    subgraph OUT["Giao Tiếp Sang Tủ SMC606-IEC & Nguồn Laser"]
        QENC --> RS422["IC Lái vi sai AM26C31"] -- "EA5±, EB5±" --> SMC_ENC["SMC606-IEC: Cổng ENC5"]
        DSP --> OPTO["Opto nhanh TLP2361 (NPN Low-Active)"] -- "TIP_TOUCH (<0.3ms)" --> SMC_DI["SMC606-IEC: IN20 (LTC0 Latch)"]
        CAN <--> CAN_ISO["IC Cách ly CAN ISO1050"] <--> SMC_CAN["SMC606-IEC: Cổng CAN-0 (2 ms)"]
        DAC12 --> OPAMP["Op-Amp OPA2171 / LM358<br/>Khuếch đại 0-3.3V -> 0-10V"] --> LASER["AO1: Nguồn Laser 3kW (0-10V)<br/>AO2: Van tỷ lệ khí cắt (0-10V)"]
    end
```

---

## 3. Thiết Kế Chi Tiết Từng Khối Phần Cứng & Linh Kiện Chủ Chốt (BOM)

| Khối chức năng | Mã linh kiện khuyên dùng | Vai trò & Lưu ý thiết kế mạch in (PCB) |
|---|---|---|
| **1. Nguồn `+5V` cách ly siêu sạch cho `BCL-AMP`** | `Mornsun B2405S-2WR3` (24V→5.5V cách ly) + Hạt Ferrite + **LDO `TI LP5907-5.0` hoặc `LT1763-5`** (`< 10–20 µVrms`) | **Cực kỳ quan trọng:** Tuyệt đối không lấy thẳng 5V đầu ra của module `B2405S` cấp cho `BCL-AMP` vì gợn sóng nguồn xung làm trôi tần số LC! Phải hạ qua LDO nhiễu cực thấp. |
| **2. Bảo vệ & Cách ly xung `2.3 MHz`** | Diode kẹp xung `BAT54S` + Schmitt Trigger `74LVC1G14` + **`TI ISO7721`** (`100 Mbps`, cách ly `3000 Vrms`) | Giữ khe cách ly trên PCB rộng `>= 4 mm` (không phủ đồng xuyên qua rãnh cách ly) để chặn xung cao áp plasma từ mỏ cắt truyền ngược về PLC. |
| **3. MCU trung tâm** | **`STM32G431CBT6`** (LQFP48, thạch anh ngoài **`HSE 24 MHz` ±10 ppm**, không dùng xung RC nội `HSI`!) | Phải dùng thạch anh ngoài độ ổn định nhiệt cao (`TCXO` hoặc Crystal `±10 ppm`) vì độ chính xác đo khoảng cách phụ thuộc trực tiếp vào độ đứng của xung nhịp Timer! |
| **4. Phát xung giả lập Encoder** | **`TI AM26C31`** (hoặc `DS26C31`) | Biến 2 chân GPIO/Timer `A, B` của `STM32` thành tín hiệu vi sai chuẩn công nghiệp `RS422` (`EA+, EA-, EB+, EB-`) nối thẳng cáp xoắn đôi về cổng `ENC5` của `SMC606-IEC`. |
| **5. Ngõ ra chạm bép / Va chạm** | **`Toshiba TLP2361`** hoặc `6N137` + Transistor `NPN Open-Collector` (`24V`) | Đáp ứng `< 1 µs`, xuất chuẩn **NPN kéo xuống `EGND` (tích cực mức THẤP)** khớp chính xác ngõ vào cách ly **`IN20` (`LTC0`)** của `SMC606-IEC` (`2.5 mA`). Thiết kế Fail-Safe để mất nguồn bo DIY cũng báo lỗi dừng cắt. |
| **6. Giao tiếp `CANopen` cách ly** | **`TI ISO1050DUBR`** (hoặc `ADM3053`) | Có điện trở đầu cuối `120 Ω` (jumper chọn) nối với cổng `CAN-0` của `SMC606-IEC`. *(Tùy chọn nâng cấp: có thể thay/thêm module SPI **`AX58100`/`LAN9252`** nếu muốn cắm vào cổng `EtherCAT`).* |
| **7. Hai kênh `Analog 0–10V`** | DAC nội `12-bit` (`0–4095`) + Op-Amp **`OPA2171`** (hoặc `LM358` nuôi nguồn `15V/24V`), hệ số khuếch đại $G = 1 + \frac{R_f}{R_g} = 3.03$ | Thêm mạch lọc thông thấp RC (`1 kΩ + 100 nF`, $f_c \approx 1.6\text{ kHz}$) và Diode bảo vệ đầu ra trước khi đưa vào nguồn Laser `3 kW` và Van khí tỷ lệ. |

---

## 4. Thuật Toán Firmware Trên `STM32G4` (Độ Phân Giải `1 µm` @ `2 kHz`)

### 4.1. Thuật toán Đếm Tần Số Nghịch Đảo (`Reciprocal Frequency Measurement`)
Không đếm thô số xung trong cửa sổ thời gian cố định (vì sai số lượng tử $\pm 1$ xung quá lớn). Thay vào đó, cấu hình phần cứng `STM32G4` như sau:
1. Đưa xung `SIG_OUT` (`0.4 – 2.3 MHz`) vào bộ chia cứng `ETR` hoặc `TIM3` đếm đúng **$N_{\text{pulses}}$ chu kỳ cảm biến** (chọn động $N_{\text{pulses}} = 256$ hoặc $512$ sao cho thời gian đo luôn nằm quanh `0.25 – 0.40 ms`).
2. Dùng **`TIM2` (bộ đếm `32-bit` chạy ở tần số tối đa $f_{\text{clk}} = 170\text{ MHz}$, chu kỳ `5.88 ns`)** chốt chính xác số xung nhịp hệ thống $\Delta C_{\text{clk}}$ trôi qua trong đúng $N_{\text{pulses}}$ chu kỳ của `BCL-AMP` (hoàn toàn bằng phần cứng Input Capture + DMA, không tốn gián đoạn CPU!).
3. Tần số chính xác tuyệt đối được tính mỗi `0.5 ms` (`2 kHz`):
   $$f_{\text{sensor}} = \frac{N_{\text{pulses}} \cdot 170\,000\,000}{\Delta C_{\text{clk}}} \quad (\text{Hz})$$
   - **Kiểm chứng độ phân giải:** Trong `0.35 ms`, $\Delta C_{\text{clk}} \approx 59\,500$ nhịp clock → độ phân giải tần số đạt **`1 / 59.500` (`~16.8 ppm`)**, tương đương **`< 0.5 µm`** ở vùng làm việc `0.5 – 2.5 mm`!

### 4.2. Lọc nhiễu Plasma & Phát hiện Chạm Mỏ Cắt (`Tip Touch / Cable Fault`)
Trong mỗi chu kỳ `0.5 ms` (`2 kHz`):
1. **Kiểm tra lỗi cáp / Chạm cứng mặt thép (`< 0.3 ms`):**
   - Nếu `TIM2` quá `0.25 ms` không thấy xung (`Timeout` → đứt cáp đồng trục hoặc chạm chập bép cắt làm tắt dao động), **HOẶC** $f_{\text{sensor}} < f_{\text{touch\_threshold}}$ (ví dụ `< 350 kHz`), **HOẶC** tốc độ tụt tần số $\frac{df}{dt}$ vượt ngưỡng va chạm:
   - → Kéo chân cứng **`TIP_TOUCH = ACTIVE` ngay lập tức**, gán `h_um = 0`!
2. **Lọc gai nhiễu xỉ bắn khi đục lỗ (`Piercing Spatter Filter`):**
   - Đưa 5 mẫu tần số liên tiếp (`2.5 ms` cửa sổ trượt) qua **Bộ lọc Trung vị 5 điểm (`5-Tap Median Filter`)** tiếp nối bởi bộ lọc thông thấp bậc 1 (`IIR α = 0.5`). Bộ lọc trung vị loại bỏ 100% các tia lửa/hạt xỉ bay vọt qua đầu bép trong `0.5 – 1.0 ms` mà không làm trễ pha như lọc trung bình cộng.

### 4.3. Quy trình Tự động Hiệu Chuẩn (`50-Point Auto-Calibration LUT`) & Bù Trôi Nhiệt
Vì quan hệ điện dung – khoảng cách của bép hình nón là phi tuyến mạnh ($C(h) \approx C_0 + k \ln(1 + R/h) + k_2/h$):
1. **Quy trình `Calibrate` (chạy khi thay bép cắt mới — phối hợp với `SMC606-IEC`):**
   - `SMC606-IEC` hạ chậm trục `Z` tới khi `TIP_TOUCH = 1` → xác định mốc chuẩn $Z = 0.000\text{ mm}$, lưu $f_{\text{touch\_ref}}$.
   - `SMC606-IEC` nhấc trục `Z` lên theo 50 mốc tọa độ thực (tập trung dày ở vùng cắt: bước `0.05 mm` từ `0.1 → 1.5 mm`, bước `0.2 mm` từ `1.5 → 5.0 mm`, bước `0.5 mm` từ `5.0 → 10.0 mm`), gửi lệnh chốt từng điểm qua `CANopen` xuống `STM32G4` lưu mảng `(f_table[i], h_um_table[i])` vào Flash.
2. **Bù trôi nhiệt đầu bép tự động (`Zero-Point Thermal Shift`):**
   - Khi cắt liên tục ở `2–3 kW`, vòng sứ và bép đồng nóng lên làm đường cong tần số tịnh tiến một lượng $\Delta f_{\text{thermal}}$.
   - Đầu mỗi cây ống mới (khi máy chạm mỏ cắt dò 4 mặt ống), `STM32G4` đo lại tần số ngay sát điểm chạm để cập nhật độ lệch $\Delta f_{\text{thermal}}$ và dịch toàn bộ bảng tra:
     $$f_{\text{compensated}} = f_{\text{filtered}} - \Delta f_{\text{thermal}}$$
   - Sau đó nội suy tuyến tính từng đoạn (*Piecewise Linear / Monotone Cubic Hermite*) trên mảng 50 điểm để ra chính xác `h_target_um` (`0 .. 10000 µm`).

### 4.4. Bộ phát xung Vi sai Giả lập Encoder (`Virtual Quadrature Generator`) sang `ENC5`
Để `SMC606-IEC` đọc được `h_target_um` với **độ trễ bằng 0**:
- `STM32G4` duy trì biến trạng thái `int32_t h_emitted_um` (khởi tạo bằng `0` khi chạm phôi hoặc khi đồng bộ lệnh Reset).
- Mỗi chu kỳ `0.5 ms`, tính số xung cần phát bù:
  $$\Delta P = h_{\text{target\_um}} - h_{\text{emitted\_um}}$$
- Một Timer phần cứng phát chuỗi xung vuông pha `A/B` ở tốc độ `1.0 MHz` (`4 MHz` quadrature states → phát tối đa `500 µm / 0.5 ms`, tương đương tốc độ bám `1000 mm/s`!) cho tới khi `h_emitted_um == h_target_um`.
- Trên `SMC606-IEC`, thanh ghi phần cứng của `ENC5` luôn bằng chính xác `h_target_um` tính bằng micromet!

---

## 5. Bảng Thanh Ghi Giao Tiếp `CANopen` (`1 Mbps`) Cho AI Lập Trình `SMC606-IEC`

- **Node ID mặc định của Bo DIY `STM32G4`:** `Node_ID = 10` (`0x0A`), tốc độ `CAN-0` = `1000 kbps`.

### 5.1. Khung truyền định kỳ từ `STM32G4` → `SMC606-IEC` (`TPDO1`, `COB-ID = 0x18A`, chu kỳ chuẩn `2 ms` đồng bộ `MainTask`)
*(Dùng để giám sát chéo với `Axis_Encoder[5]`, kiểm tra tần số thô trên HMI và báo lỗi cảm biến; có thể hạ về `1 ms` nếu `SMC606-IEC` vượt qua bài test tải CPU ở `1 ms`)*

| Byte | Tên biến trong CODESYS | Kiểu dữ liệu | Đơn vị / Ý nghĩa |
|---|---|---|---|
| `0..1` | `u16Height_um` | `UINT` | Chiều cao đã hiệu chuẩn (`0 .. 10000 µm` = `0.000 .. 10.000 mm`) |
| `2..5` | `u32RawFreq_Hz` | `UDINT` | Tần số thực tế của `BCL-AMP` (`Hz`, vd: `1450230` Hz) |
| `6` | `u8StatusFlags` | `BYTE` | `Bit 0`: `TipTouch` \| `Bit 1`: `CableOpen_Fault` \| `Bit 2`: `CalibValid` \| `Bit 3`: `CalibBusy` |
| `7` | `u8HeartbeatCnt` | `USINT` | Bộ đếm sống vòng lặp `0..255` tăng mỗi chu kỳ `TPDO1` (`2 ms`; PLC ngắt khẩn nếu đứng yên `> 10 ms`) |

### 5.2. Khung truyền lệnh từ `SMC606-IEC` → `STM32G4` (`RPDO1`, `COB-ID = 0x20A`, chu kỳ `2 ms` / Event)

| Byte | Tên biến trong CODESYS | Kiểu dữ liệu | Đơn vị / Ý nghĩa |
|---|---|---|---|
| `0..1` | `u16LaserPeakPower_permille` | `UINT` | `0 .. 1000` (`0.0% .. 100.0%`) → Xuất `DAC1` `0.00V .. 10.00V` vào nguồn Laser `3 kW` |
| `2..3` | `u16GasPressure_permille` | `UINT` | `0 .. 1000` (`0.0% .. 100.0%`) → Xuất `DAC2` `0.00V .. 10.00V` vào Van tỷ lệ khí cắt |
| `4` | `u8ControlCmd` | `BYTE` | `0x00`: Normal \| `0x01`: Sync `ENC5 = u16Height_um` \| `0x02`: Capture Zero-Touch Thermal Offset \| `0x10`: Record LUT Point |
| `5..6` | `u16CalibRefZ_um` | `UINT` | Tọa độ `Z` chuẩn (`µm`) do `SMC606-IEC` gửi xuống khi ghi điểm bảng `LUT` (`Cmd = 0x10`) |
| `7` | `u8CalibPointIdx` | `USINT` | Chỉ số điểm hiệu chuẩn `0 .. 49` |

### 5.3. *(Tùy chọn dự phòng)* Khung truyền lệnh `LASER_PWM` 16-bit (`RPDO2`, `COB-ID = 0x30A`, chu kỳ `2 ms` / Event)
*(Chỉ kích hoạt nếu bài test máy hiện sóng cho thấy `PWM0` trên `SMC606-IEC` cần thay bằng PWM 16-bit `24V` cách ly phát trực tiếp từ `STM32G4`)*

| Byte | Tên biến trong CODESYS | Kiểu dữ liệu | Đơn vị / Ý nghĩa |
|---|---|---|---|
| `0..1` | `u16PwmDuty_permille` | `UINT` | `0 .. 1000` (`0.0% .. 100.0%`, độ mịn `0.1%`, cập nhật shadow register `CCR` không glitch) |
| `2..3` | `u16PwmFreq_Hz` | `UINT` | `1000 .. 50000` Hz (thường `5000 .. 20000` Hz) |
| `4` | `u8PwmGateEnable` | `BYTE` | `0x00`: Khóa tia (`0%`) \| `0x01`: Cho phép xuất PWM (vẫn chịu khóa Watchdog `6–10 ms`) |
| `5..7` | `u8Reserved[0..2]` | `BYTE` | Dự phòng (`0x00`) |

---

## 6. Quy Trình Kiểm Thử Bàn Bench (Bench Bring-Up Checklist)

1. **Kiểm tra nguồn LDO trước khi cắm `BCL-AMP`:** Đo chân `Pin 1` và `Pin 3` trên giắc `GX16-4` đạt đúng **`5.00V ± 0.05V`**, nhiễu AC ripple `< 2 mVpp`.
2. **Kiểm tra sóng `BCL-AMP` để hở trong không khí:** Cắm `BCL-AMP` nối với mỏ cắt, đọc `u32RawFreq_Hz` thấy ổn định quanh `1.4 – 2.3 MHz`, dao động tự do `< ±150 Hz`. Đưa tấm thép lại gần bép cắt từ `10 mm → 0.5 mm` thấy tần số giảm mượt và đơn điệu; chạm nhẹ tấm thép vào bép thấy chân `TIP_TOUCH` kéo mức thấp xuống `EGND` vào **`IN20` (`LTC0`)** và `HighSpeedLatch_ReadState` bắt ngay tức thì.
3. **Kiểm tra đồng bộ `ENC5` với `TPDO1`:** Chạy lệnh `u8ControlCmd = 0x01`, nhấc/hạ mỏ cắt liên tục 100 lần và kiểm tra trên CODESYS xem `Axis_Encoder[5]` luôn khớp khít với `u16Height_um` (sai lệch `= 0 xung`).
4. **Kiểm tra khóa an toàn mất áp `0–10V` khi đứt truyền thông:** Rút thử dây `CAN-0` khi `DAC1` đang xuất `5.0V` → Watchdog trên `STM32G4` sau **`8 ms`** *(dải `6 – 10 ms`, tương ứng `3 – 5` chu kỳ `MainTask = 2 ms` của `SMC606-IEC`)* không nhận được `RPDO1`/Heartbeat phải **tự động kéo `DAC1 (Laser Power) = 0.0V`** (và khóa `LASER_PWM = 0%` nếu dùng `RPDO2`) để đảm bảo an toàn tuyệt đối.

---

## 7. Sơ Đồ Phân Chân `STM32G431` (Datasheet `DS12589`) & Kiến Trúc Tác Vụ Firmware

### 7.1. Bảng gán chân chuẩn không xung đột ngoại vi (`LQFP-48`)
- **`PA0` (Pin 10):** `TIM2_ETR / TIM2_CH1` — Nhận xung cách ly `0.4 – 2.3 MHz` từ `ISO7721` (tách khỏi `PA5` để giữ trọn 2 kênh DAC!).
- **`PA4` (Pin 16) & `PA5` (Pin 17):** `DAC1_OUT1` & `DAC1_OUT2` — Lái `OPA2171` xuất `AO1 (0–10V Laser Power)` & `AO2 (0–10V Gas Valve)`.
- **`PB6` (Pin 42) & `PB7` (Pin 43):** Phát cặp xung vuông pha `A, B` vào `AM26C31` (`RS422` → cổng `ENC5` của `SMC606-IEC`).
- **`PA8` (Pin 29):** GPIO Push-Pull tốc độ cao lái Opto `TLP2361` + NPN Open-Collector xuất chân `TIP_TOUCH / CRASH` (`< 0.3 ms`, tích cực mức thấp) vào `IN20` (`LTC0`) của `SMC606-IEC`.
- **`PA6` (`TIM16_CH1` / `TIM3_CH1`) hoặc `PA9` (`TIM1_CH2`) — Dự phòng `LASER_PWM`:** Dành sẵn 1 kênh Timer PWM phần cứng qua Opto tốc độ cao `TLP2361` (ra mức `5V/24V` chọn jumper) cho phương án `RPDO2` *(xác minh lại trên STM32CubeMX theo `DS12589` trước khi layout PCB)*.
- **`PB8` (Pin 45) & `PB9` (Pin 46):** `FDCAN1_RX` & `FDCAN1_TX` (`AF9`) nối `ISO1050` (nhường `PA11/PA12` cho cổng `USB-C` xuất đồ thị hiệu chuẩn trực tiếp lên PC).
- **`PB12..PB15` (Pin 25..28):** Dành sẵn `SPI2` (kèm `PB0..PB2` cho `SYNC0/SYNC1/IRQ`) nếu gắn module `AX58100` nâng cấp lên `EtherCAT Slave`.

### 7.2. Cấu trúc lập lịch Firmware Bare-Metal (`C11` trên `STM32CubeIDE`, ~800–1.200 dòng code)
- **Tự viết mới 100% phần lõi (~90% code):** Dùng `STM32 LL` cho `TIM2` đếm nghịch đảo liên tục (*Continuous Reciprocal Counting* không xóa bộ đếm giữa kỳ), lọc *5-Tap Median + IIR*, nội suy nhị phân `LUT 50 điểm`, lưu `Flash` kèm `CRC32` và phát xung `A/B`.
- **Tầng mạng (`10%` còn lại):** Khuyến nghị nhúng `CANopenSTM32` + file `.EDS` chuẩn để ánh xạ trực tiếp `TPDO1`/`RPDO1` vào biến CODESYS giống mẫu `CanopenAD.project` trên `SMC606-IEC`; hoặc chạy khung `Raw CAN` 8-byte trực tiếp qua `HAL_FDCAN` (đọc bên `SMC606-IEC` qua `CAN API` / `CAA Can Low Level`).
- **Phân quyền ngắt cứng (`NVIC`):**
  1. `Priority 0` (`500 µs` / `2 kHz` cứng, thời gian thực thi `< 15 µs`): Tính tần số nghịch đảo → Kiểm tra chạm/đứt cáp (`PA8`) → Lọc nhiễu & tra `LUT` → Nạp bộ phát xung `ENC5`.
  2. `Priority 1` (`2 ms` đồng bộ `MainTask` của `SMC606-IEC`, hỗ trợ cấu hình `1 ms`): Truyền/nhận khung `0x18A` / `0x20A` (và `0x30A` nếu bật PWM dự phòng), cập nhật `DAC1/DAC2`, kiểm tra Watchdog **`8 ms`** (`6–10 ms`, quá hạn lập tức ghi `DAC1 = 0` và khóa `PWM = 0`).
  3. `Background main()`: Ghi `Flash` khi kết thúc hiệu chuẩn, stream dữ liệu hiệu chuẩn qua `USB-C` lên phần mềm `Teleplot`/`SerialPlot` và cập nhật 4 đèn LED trạng thái.
