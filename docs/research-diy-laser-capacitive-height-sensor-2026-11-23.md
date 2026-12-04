# Tổng Hợp Nghiên Cứu Tham Khảo Cho Dự Án DIY Bộ Thu Tín Hiệu Điện Dung Mỏ Cắt Laser (`BCL-AMP` → `SMC606-IEC`)

- **Ngày lập:** 2026-11-23
- **Mục đích:** Tập hợp các dự án mã nguồn mở GitHub, thiết kế tham chiếu chính hãng (Reference Schematics & Application Notes từ TI, ST) và bài báo khoa học / bằng sáng chế nền tảng để đối chiếu, học hỏi kinh nghiệm thực tế trước khi chốt thiết kế mạch cứng (PCB) và firmware.

---

## 1. Các Dự Án Mã Nguồn Mở Trên GitHub Đáng Học Hỏi Nhất

### 1.1. Nhóm đo tần số nghịch đảo (`Reciprocal Frequency Counter`) trên `STM32`
Đầu ra của `BCL-AMP` là sóng vuông `0.4 – 2.3 MHz`. Hai repo dưới đây minh họa cách nối tầng phần cứng Timer của `STM32` để đo tần số độ phân giải cao mà không gây nghẽn ngắt CPU:
1. **kongr45gpen/stm32h7-freqcounter** — https://github.com/kongr45gpen/stm32h7-freqcounter
   - **Điểm học hỏi:** Cách ghép nối chuỗi 2 Timer nội (`Master/Slave Timer` + `External Clock Mode`) để chốt số chu kỳ xung nhịp chuẩn xác theo sườn xung đầu vào (Reciprocal Counting). Dễ dàng chuyển đổi sang `TIM2` (`32-bit`, `170 MHz`) trên `STM32G431`.
2. **dword1511/stm32-freqmeter** — https://github.com/dword1511/stm32-freqmeter
   - **Điểm học hỏi:** Cách cấu hình chân `ETR` (External Trigger Input) có bộ chia cứng `Prescaler` trên `STM32` để xử lý mượt các tín hiệu cao tần hàng `MHz`.

### 1.2. Nhóm giao tiếp `EtherCAT Slave` & `CANopen` từ `STM32` về `SMC606-IEC` (`CODESYS`)
Trước khi chốt dùng **`RS422 ENC5 + CANopen`** hay **`EtherCAT Slave`**, bạn nên xem trực tiếp các repo đã chạy thực tế này:
1. **murdemon/ax58100_codesys** — https://github.com/murdemon/ax58100_codesys
   - **Điểm đắt giá nhất:** Dự án mẫu ghép **`STM32 + chip AX58100 (EtherCAT Slave)` chạy trực tiếp với `CODESYS` Master**, có sẵn cấu hình đồng bộ xung nhịp thời gian thực (*Distributed Clocks - `DC`*) và file mô tả thiết bị XML (`ESI`). Nếu bạn muốn đi phương án **1 sợi cáp mạng duy nhất** cắm vào cổng `EtherCAT` của `SMC606-IEC`, đây chính là bộ khung code chuẩn nhất!
2. **MetalMusings/MyOwnEtherCATDevice** — https://github.com/MetalMusings/MyOwnEtherCATDevice
   - **Điểm học hỏi:** Một kỹ sư CNC tự thiết kế node `STM32` giao tiếp EtherCAT chuyên làm nhiệm vụ đọc cảm biến chiều cao mỏ cắt (THC) và tín hiệu cách ly cho máy cắt CNC. Rất đáng đọc cách họ phân vùng cách ly nguồn/đất trên mạch.
3. **DieBieEngineering/DieBieSlave** — https://github.com/DieBieEngineering/DieBieSlave & **OpenEtherCATsociety/SOES** — https://github.com/OpenEtherCATsociety/SOES
   - **Điểm học hỏi:** Toàn bộ schematic phần cứng mở (KiCad/Altium) và thư viện `SOES` gọn nhẹ cho `STM32 + LAN9252`.
4. **CANopenNode/CANopenSTM32** — https://github.com/CANopenNode/CANopenSTM32 & **cooleo2/CanOpenSTM32G4** — https://github.com/cooleo2/CanOpenSTM32G4
   - **Điểm học hỏi:** Driver chuẩn công nghiệp đưa stack `CANopenNode` lên ngoại vi **`FDCAN` của dòng `STM32G4`** (hỗ trợ sẵn `TPDO` / `RPDO` `1 Mbps` và Heartbeat).

### 1.3. Nhóm thuật toán điều khiển chiều cao mỏ cắt & Cộng đồng giải mã `BCL-AMP`
1. **LinuxCNC Official (`thc.comp` & `plasmac.comp`)** — https://github.com/LinuxCNC/linuxcnc
   - **Điểm học hỏi (trong `src/hal/components/`):** Mã nguồn mở chuẩn mực về logic **Corner Velocity Lock (`VAD` - Velocity Anti-Dive)**: tự động khóa bù trục `Z` ngay khi vận tốc thực giảm xuống dưới `X%` vận tốc đặt lúc vào góc cua, kết hợp chống nhiễu khi mồi lỗ.
2. **Thực nghiệm Reverse-Engineering `BCL-AMP` của cộng đồng LinuxCNC:**
   - Chủ đề *"Integrating a BCL-AMP capacitive sensor to LinuxCNC"* trên diễn đàn `forum.linuxcnc.org` (mục *Plasma & Laser*, thread `#51568`): Ghi lại kết quả đo thực nghiệm sơ đồ chân `GX16-4` của `BCL-AMP` (`Pin 1: +5V`, `Pin 2: ~2.3 MHz -> 400 kHz square wave`, `Pin 3: GND`, `Pin 4: Shield`) và bài học về chia tần / đếm xung cao tần.

---

## 2. Schematic Tham Chiếu & Application Notes Chính Hãng (TI & ST)

Đây là các tài liệu thiết kế gốc từ hãng bán dẫn có kèm **sơ đồ nguyên lý (PDF Schematic), PCB Layout chống nhiễu công nghiệp và công thức tính** để học theo khi vẽ mạch:

| Mã tài liệu / Hãng | Tên thiết kế & Link chính thức | Phần mạch bạn lấy ra áp dụng trực tiếp |
|---|---|---|
| **TI `TIDA-01535`** | *Ultra-Compact Power-Isolated Analog Output Module*<br>https://www.ti.com/tool/TIDA-01535 | **Schematic tầng cách ly số (`ISO7721`/`ISO7741`) + Xuất áp `0–10V` chuẩn công nghiệp** (điều khiển công suất nguồn Laser `3 kW` và van tỷ lệ khí cắt mà không bị vòng lặp mass *Ground Loop*). |
| **TI `TIDA-00118`** | *16-Bit 4-Channel PLC Analog Output Module*<br>https://www.ti.com/tool/TIDA-00118 | **Schematic bảo vệ EMC / chống xung sét `IEC 61000-4`** (cách đặt TVS Diode, Ferrite Bead, tụ lọc RC ở các chân đầu ra đi trong tủ điện máy cắt Laser). |
| **TI `TIDA-00466`**<br>(`TIDUAF9`) | *Noise-Immune Capacitive Proximity Sensor System Reference Design* (`FDC2214`)<br>https://www.ti.com/tool/TIDA-00466 | Giải thích bản chất vật lý **tại sao mạch dao động cộng hưởng LC dải hẹp** (như bên trong `BCL-AMP` và chip `FDC2214`) lại triệt tiêu được nhiễu điện từ trường băng rộng tốt hơn hẳn mạch đo điện dung thông thường. |
| **ST `AN4776` & `AN4013`** | *General-purpose timer cookbook for STM32 microcontrollers* (`STMicroelectronics`) | Công thức và sơ đồ thanh ghi chính hãng ST cho chế độ **Timer Input Capture + External Trigger (`ETR`) + DMA** đo tần số chính xác không tốn chu kỳ CPU. |

> [!NOTE]
> **Câu hỏi thiết kế hay gặp: Có nên bỏ luôn `BCL-AMP` để tự gắn chip `TI FDC2214` (`28-bit I2C`) không?**
> - **Không nên cho máy Laser `3 kW`!** Dù `FDC2214` rất hay để học nguyên lý cộng hưởng LC, nhưng tốc độ lấy mẫu hiệu dụng độ phân giải cao của `FDC2214` khá chậm (`< 100–400 Sps` khi bật lọc nhiễu) và chân đầu vào của nó chỉ chịu áp rất thấp — nếu tia plasma `3 kW` tạt vào bép cắt sẽ dễ đánh thủng chip hoặc treo bus `I2C`.
> - Trong khi đó, hộp **`BCL-AMP` zin** được đổ keo chống ẩm/nhiệt, có mạch bảo vệ cao áp/RF ở đầu cáp đồng trục và xuất xung nhanh tới `2.3 MHz` → **Giữ `BCL-AMP` zin trên đầu cắt + giải mã bằng `STM32G4` cách ly `ISO7721` là lựa chọn vượt trội hoàn toàn!**

---

## 3. Các Bài Báo Khoa Học (Papers) & Bằng Sáng Chế Nền Tảng Đáng Đọc

1. **Bài báo nền tảng về Cảm biến điện dung cho đầu cắt Laser (SPIE):**
   - **Tác giả:** Ahmet Topkaya, Karl-Heinz Schmall, Ralf Majoli (*1989*)
   - **Tên bài:** *"Noncontact Capacitive Clearance Control System For Laser Cutting Machines"* — *Proceedings of SPIE Vol. 1024, Beam Diagnostics and Beam Handling Systems*, pp. 103–112.
   - **Giá trị cốt lõi:** Phân tích phương trình điện dung của **bép cắt hình nón** đối diện tấm kim loại, sự thay đổi hằng số điện môi do luồng khí cắt áp suất cao (`O2`/`N2`) và đám mây ion hóa (plasma) trong rãnh cắt, cùng lý do phải dùng tần số dao động vùng `MHz` để vượt ra ngoài phổ nhiễu tần số thấp của plasma.

2. **Bằng sáng chế cấu trúc đầu đo điện dung mỏ cắt của TRUMPF (Đức):**
   - **Mã số:** `DE102010027029A1` — https://patents.google.com/patent/DE102010027029A1/en (*Trumpf Laser- und Systemtechnik GmbH*)
   - **Giá trị cốt lõi:** Sơ đồ mặt cắt chi tiết cách bố trí điện cực bép cắt, vòng sứ cách điện (`Ceramic Ring`), lớp bọc chắn đồng trục (*Guard / Shielding*) triệt tiêu điện dung ký sinh của thân đầu cắt và mạch dao động cao tần.

3. **Nhóm nghiên cứu Mô hình trường điện tản (*Fringing Field*) ở mép/góc phôi & Quy hoạch quỹ đạo đa trục:**
   - **Bài báo quy hoạch làm mượt góc cua 5 trục:** *Wang, X., Liu, B., Mei, X., & Sun, Z. (2021)*, *"Global smoothing for five-axis linear paths based on an adaptive NURBS interpolation algorithm"*, *International Journal of Advanced Manufacturing Technology*.
   - **Kết quả mô phỏng FEM điện trường mỏ cắt (từ các nghiên cứu của ĐH Giao thông Thượng Hải `SJTU` — nơi xuất phát của nhóm sáng lập Bochu `BCS100` — và ĐH KH&KT Hoa Trung `HUST`):**
     - Chỉ ra định luật vật lý cực kỳ quan trọng khi cắt ống vuông: khi bép cắt hình nón tiến sát ra **mép góc bo `R` của ống vuông** hoặc đi ngang qua **rãnh cắt hở**, diện tích mặt phẳng kim loại hứng đường sức điện trường tản (*Fringing Field*) giảm đi `30–50%` dù khoảng cách thực $h$ không đổi!
     - Hệ quả: Mọi cảm biến điện dung (dù là `QC300`, `BCS100` hay DIY) đều sẽ đọc lầm là *"mỏ cắt đang bị nhấc cao lên"* và nếu để vòng kín tự động chạy 100% sẽ **ấn mỏ cắt đâm sập vào góc ống**!
     - **Bài học chốt phương án:** Đây chính là bằng chứng khoa học khẳng định **bắt buộc phải kết hợp quỹ đạo hình học `Z_cam(A)` + cờ đóng băng `bFreezeZ` tại góc `R`** như trong đặc tả phần mềm chúng ta đã xây dựng.

---

## 4. Bảng So Sánh Để Bạn Chốt Phương Án Cuối Cùng Trước Khi Bắt Tay Làm

Sau khi tham khảo các dự án mở ở trên (đặc biệt là `ax58100_codesys` vs `CANopenSTM32`), bạn chỉ cần chốt **1 quyết định kiến trúc cuối cùng** cho bo DIY `STM32G4`:

| Tiêu chí | Phương án DIY 1: `RS422 Giả lập Encoder (ENC5) + CANopen` *(Đã viết trong Spec)* | Phương án DIY 2: `STM32 + AX58100 (EtherCAT Slave)` *(Theo repo `ax58100_codesys`)* |
|---|---|---|
| **Độ khó làm mạch & code** | **Dễ & Nhanh nhất** — Không cần chip mạng chuyên dụng, chỉ dùng IC `AM26C31` + `ISO1050` cực kỳ phổ thông, hàn/test trong 1–2 ngày | **Trung bình** — Cần gắn thêm module/chip `AX58100` (SPI), nạp EEPROM file cấu hình XML `ESI` vào chip `AX58100` và import vào `CODESYS` |
| **Độ trễ truyền chiều cao** | **`0 µs`** (FPGA của `SMC606-IEC` đếm cứng trực tiếp trên `ENC5`) | **`500 µs – 1 ms`** (theo chu kỳ khung truyền EtherCAT) — vẫn hoàn toàn đủ nhanh cho `35–60 rpm` |
| **Độ gọn dây dẫn tủ điện** | Đi 2 cáp nhỏ về `SMC606-IEC` (1 cáp `ENC5` + 1 cáp `CAN-0` + 1 dây `Fast DI`) | **Gọn chuẩn công nghiệp nhất** — Chỉ **1 sợi cáp mạng RJ45 duy nhất** cắm vào cổng `EtherCAT` của `SMC606-IEC` (+ 1 dây `Fast DI` dự phòng) |
| **Khả năng mở rộng tương lai** | Chiếm mất cổng `ENC5` | Giải phóng toàn bộ 6 cổng Encoder, nối tiếp (Daisy-chain) thêm bao nhiêu Servo/IO EtherCAT tùy thích |

---

## 5. Cấu Trúc 7 Khối Phần Cứng Trên Tấm Bo "STM32G4 Laser Smart-Bridge"

Toàn bộ bo mạch gói gọn trên một tấm PCB khoảng `70 x 90 mm`, chia thành **7 khối thành phần độc lập** (có rãnh cách ly điện áp cao rộng `>= 4 mm` giữa phía mỏ cắt Laser và phía tủ điện PLC):

1. **Khối 1 — Nguồn tủ điện `24V DC` & Hạ áp đa tầng (`GND_SYS`):**
   - Nhận nguồn `24V DC` tủ điện (qua cầu chì tự phục hồi, chống ngược cực, dập xung sét TVS).
   - Tạo 3 mức áp nội bộ phía hệ thống: **`+15V`** (nuôi Op-Amp để xuất tròn trịa mức đỉnh `10.00V` không bị bão hòa áp), **`+5V_SYS`** (nuôi IC lái vi sai RS422) và **`+3.3V_MCU`** (nuôi vi điều khiển & tham chiếu `VDDA`).
2. **Khối 2 — Tầng cách ly `3000 Vrms` nuôi & đọc `BCL-AMP` (`GND_ISO` — tách rời hoàn toàn khỏi `GND_SYS`):**
   - Dùng bộ biến đổi DC-DC cách ly `24V → 9V` kết hợp IC ổn áp tuyến tính nhiễu cực thấp (**Ultra-Low-Noise LDO**) hạ từ `9V` xuống đúng **`+5.00V`** cấp cho `BCL-AMP` (giữ khoảng dự trữ áp *headroom* `4V` giúp LDO đạt hệ số nén gợn sóng `PSRR > 75 dB`, triệt sạch nhiễu nguồn xung làm trôi tần số LC).
   - Xung `0.4 – 2.3 MHz` từ `BCL-AMP` đi qua mạch kẹp bảo vệ điện dung thấp, cổng sửa sườn xung Schmitt Trigger rồi xuyên qua hàng rào cách ly bằng IC cách ly số `100 Mbps` sang phía `3.3V_MCU`.
3. **Khối 3 — Trung tâm xử lý `STM32G431` (`170 MHz`):**
   - Chạy bộ đếm chu kỳ nghịch đảo bằng phần cứng Timer `32-bit` (`0.5 ms`), lọc trung vị 5 mẫu cắt nhiễu xỉ bắn và nội suy bảng `LUT 50 điểm` ra chiều cao đơn vị micromet (`1 µm`).
4. **Khối 4 — Khối phát xung vi sai `RS422` (Giả lập Encoder độ trễ `0 µs`):**
   - Biến hai chân xung vuông pha `A/B` của MCU thành tín hiệu vi sai chuẩn công nghiệp `EA5+, EA5-, EB5+, EB5-` đưa thẳng vào cổng `ENC5` của `SMC606-IEC`.
5. **Khối 5 — Ngõ ra Opto tốc độ cao `TIP_TOUCH / CRASH` (`< 0.3 ms`):**
   - Xuất tín hiệu `24V NPN` tốc độ cao về ngõ vào `Fast DI / High-Speed Latch` của `SMC606-IEC` để vừa dò cạnh ống vuông chính xác `1 xung`, vừa ngắt khẩn khi đâm mỏ cắt.
6. **Khối 6 — Giao tiếp trường `CANopen 1 Mbps` cách ly** *(kèm rào chân chờ sẵn cho module `AX58100 EtherCAT`)*:
   - Trao đổi lệnh hiệu chuẩn, giám sát tần số thô và nhận giá trị đặt áp Analog từ cổng `CAN-0` của `SMC606-IEC`.
7. **Khối 7 — Khối Khuếch đại 2 kênh `Analog 0–10V` chuẩn công nghiệp:**
   - Khuếch đại chính xác 2 kênh DAC `12-bit` nội của MCU (`0 – 3.30V` → **`0 – 10.00V`**) để điều khiển **Công suất đỉnh nguồn Fiber Laser `<= 3 kW`** và **Van tỷ lệ khí cắt (`O2`/`N2`)**.

---

## 6. Danh Sách Toàn Bộ Chip & Linh Kiện Chi Tiết (Complete Hardware BOM)

### 6.1. Bảng các IC & Module bán dẫn chính

| Khối | Linh kiện / Mã Chip cụ thể | SL | Kiểu chân | Nhiệm vụ & Lý do chọn mã |
|---|---|:---:|---|---|
| **3. MCU** | **`STM32G431CBT6`** *(hoặc kít **WeAct STM32G431CBU6 CoreBoard**)* | 1 | `LQFP-48` | MCU `170 MHz` Cortex-M4F, có sẵn `TIM2` 32-bit, `FDCAN1`, USB-C và `2x DAC 12-bit` |
| **3. Clock** | Thạch anh **`24.000 MHz` (`±10 ppm`)** *(hoặc `TCXO 24 MHz`)* | 1 | `SMD 3225` | Giữ chuẩn thời gian đếm tần số không bị trôi theo nhiệt độ tủ điện |
| **2. Nguồn cách ly** | **`Mornsun B2409S-1WR3`** *(24V ra 9V cách ly `3000VDC`)* | 1 | `SIP-4` | Tạo nguồn cách ly `+9V` phía đầu cắt (dư áp đầu vào để tầng LDO sau lọc sạch hoàn toàn) |
| **2. LDO 5V sạch** | **`TI LP5907MFX-5.0`** *(hoặc **`LT1763CS8-5`**)* | 1 | `SOT23-5` / `SOIC-8` | Hạ `9V → +5.00V` siêu sạch (`< 10 µVrms`) nuôi mạch dao động của hộp `BCL-AMP` |
| **2. Sửa xung** | **`SN74LVC1G14DBVR`** | 1 | `SOT23-5` | Cổng Schmitt-Trigger chỉnh vuông sườn xung `0.4 – 2.3 MHz` trước khi qua cách ly |
| **2. Cách ly số** | **`TI ISO7721DR`** *(hoặc `ISO7710DR` / `ADuM1201ARZ`)* | 1 | `SOIC-8` | Cách ly số `100 Mbps` (`3000 Vrms`), dịch mức logic từ `5V_ISO` sang `3.3V_MCU` |
| **4. Lái RS422** | **`TI AM26C31IDR`** *(hoặc `AM26LS31CDR`)* | 1 | `SOIC-16` | Phát cặp xung vi sai `EA5±, EB5±` chống nhiễu đường dài sang cổng `ENC5` |
| **5. Opto nhanh** | **`Toshiba TLP2361`** *(hoặc **`6N137S`**)* + MOSFET **`2N7002`** | 1 bộ | `SO-6` + `SOT-23` | Cách ly quang đáp ứng `< 0.1 µs` (thay cho `PC817` quá chậm) xuất chân `TIP_TOUCH` |
| **6. CAN cách ly** | **`TI ISO1050DUBR`** + nguồn **`B0505S-1WR3`** *(hoặc `SN65HVD230DR`)* | 1 bộ | `SOP-8` + `SIP-4` | Giao tiếp `CANopen 1 Mbps` cách ly hoàn toàn với cổng `CAN-0` của `SMC606-IEC` |
| **6b. Tùy chọn ECAT**| Module **`AX58100` SPI Breakout** *(tùy chọn nếu đi hướng 2)* | *(0/1)* | Module cắm | Chỉ lắp khi muốn chạy `EtherCAT Slave` 1 sợi dây mạng theo repo `ax58100_codesys` |
| **7. Xuất 0–10V** | **`TI OPA2171AIDR`** *(hoặc `LM358DR` chính hãng TI/ST)* | 1 | `SOIC-8` | Op-Amp đôi nuôi nguồn đơn `+15V`, khuếch đại tuyến tính 2 kênh DAC lên `0 – 10.00V` |
| **1. Nguồn tủ** | **`LM2596S-5.0`** (hoặc `TPS54202`), **`L7815CV`**, **`LP5907-3.3`** | 3 IC | Thông dụng | Hạ áp `24V` ra `+5V_SYS`, `+15V` (cho Op-Amp) và `+3.3V` sạch (cho MCU/`VDDA`) |

### 6.2. Linh kiện bảo vệ EMC, Thụ động chính xác & Cơ khí kết nối
- **Khối bảo vệ chống nhiễu / chống sốc điện:**
  - Đầu vào `24V`: `1x` Cầu chì tự phục hồi `PPTC 500mA` + `1x` Diode Schottky chống ngược cực `SS24` + `1x` TVS `SMBJ24CA`.
  - Đầu vào xung `BCL-AMP`: Điện trở hạn dòng `100 Ω` + `1x` Diode đôi Schottky kẹp áp nhanh `BAT54S` + `1x` ESD dung kháng thấp `PESD5V0L1BA` (`< 15 pF` để không làm méo xung `2.3 MHz`).
  - Các ngõ giao tiếp: `1x` TVS `PESD1CAN` (bảo vệ đường `CANH/CANL`), `1x` TVS `SM712` (bảo vệ vi sai `RS422`), `2x` TVS `SMBJ12A` (chống áp dội ngược vào 2 ngõ `0–10V`).
- **Linh kiện thụ động quyết định độ chính xác:**
  - `3x` Hạt lọc cao tần `Ferrite Bead 600Ω @ 100MHz` (lọc nguồn `+5V_ISO`, nguồn `VDDA` của MCU và đường cấp nguồn `CAN`).
  - Mạng trở khuếch đại `0–10V` (cho 2 kênh): `2x` trở màng kim loại `10.0 kΩ (0.1%)`, `2x` trở `19.6 kΩ (0.1%)` nối tiếp `2x` biến trở tinh chỉnh đa vòng `Bourns 3296W - 1 kΩ` (để vặn hiệu chuẩn đúng `10.00V` khi `DAC = 4095`), kèm mạch lọc đầu ra `100 Ω + 100 nF`.
  - Trở đầu cuối mạng CAN `120 Ω` (có Jumper chọn), tụ lọc nguồn `100 nF`, `10 µF` (X7R) và tụ hóa `100 µF / 35V`.
- **Giắc kết nối & Đèn báo trạng thái trực quan:**
  - `1x` Ổ cắm hàng không **`GX16-4` cái** bắt vỏ hộp (nối dây lên cục `BCL-AMP` đầu cắt).
  - Bộ Domino rời cắm rút (`Pluggable Terminal Block 3.81mm`): cụm nguồn `24V/0V`, cụm `EA5± / EB5± / Touch_Out`, cụm `CANH / CANL`, cụm `AO1_Laser / AO2_Gas / AGND`.
  - `1x` Header `4-pin SWD` nạp/debug + **4 đèn LED chẩn đoán trên mặt tủ**: `PWR` (Xanh lá), `BCL_ALIVE` (Xanh dương — sáng khi có sóng `>200 kHz` từ đầu súng), `TIP_TOUCH` (Đỏ — sáng tức thì khi bép chạm thép), `BUS_RUN` (Vàng).

---

## 7. Bảng Phân Chân `STM32G431` Chuẩn (Không Đụng Ngoại Vi) & Chiến Lược Làm Mẫu V1

Theo đúng Datasheet **`DS12589`** của STMicroelectronics, chân `PA5` vừa là `DAC1_OUT2` vừa là `TIM2_ETR`, còn `PA11/PA12` dùng chung giữa `USB` và `FDCAN1`. Bảng phân chân dưới đây đã **tách hoàn toàn xung đột** để tất cả tính năng (kể cả cổng USB-C vẽ đồ thị hiệu chuẩn trên PC và cổng chờ `SPI2` cho `AX58100 EtherCAT`) cùng hoạt động đồng thời:

| Chân `STM32G431` (LQFP48) | Chức năng cấu hình | Kết nối tới khối phần cứng | Ghi chú kỹ thuật |
|---|---|---|---|
| **`PA0`** (Pin 10) | `TIM2_ETR` / `TIM2_CH1` | Ngõ ra xung cách ly từ `ISO7721` (`BCL-AMP`) | Đưa thẳng vào bộ đếm `32-bit` `170 MHz` không đụng chân DAC! |
| **`PA4`** (Pin 16) | `DAC1_OUT1` (Analog) | Ngõ vào Kênh 1 `OPA2171` → **`AO1 (0–10V Laser)`** | Bật Buffer nội của DAC1 |
| **`PA5`** (Pin 17) | `DAC1_OUT2` (Analog) | Ngõ vào Kênh 2 `OPA2171` → **`AO2 (0–10V Gas)`** | Tách biệt hoàn toàn với `TIM2` và `SPI2` |
| **`PB6` & `PB7`** (Pin 42, 43)| Timer/GPIO Quadrature `A, B` | Ngõ vào `1A, 2A` của IC RS422 `AM26C31` | Phát cặp xung vi sai `1 xung = 1 µm` sang `ENC5` |
| **`PA8`** (Pin 29) | GPIO Push-Pull Fast Out | Điều khiển Opto nhanh `TLP2361` (`TIP_TOUCH`) | Xuất ngắt chạm phôi / chống đâm mỏ cắt `< 0.3 ms` |
| **`PB8` & `PB9`** (Pin 45, 46)| `FDCAN1_RX` & `FDCAN1_TX` (`AF9`) | Ngõ `RXD / TXD` của IC `ISO1050` (`CANopen`) | Chuyển CAN sang `PB8/PB9` để giải phóng cổng USB trên `PA11/PA12`! |
| **`PA11` & `PA12`** (Pin 33, 34)| `USB_DM` & `USB_DP` | Cổng `USB Type-C` lên máy tính (Virtual COM) | Vừa cắm CAN vào PLC, vừa cắm USB xem đồ thị tần số `BCL-AMP` trực tiếp trên PC |
| **`PB12..PB15`** (Pin 25..28) | `SPI2` (`NSS, SCK, MISO, MOSI`) | Rào chân chờ sẵn cho module **`AX58100` (EtherCAT)** | Dành sẵn kèm `PB0 (SYNC0)`, `PB1 (SYNC1)`, `PB2 (IRQ)` nếu nâng cấp lên Phương án 2 |

> [!TIP]
> **Mẹo triển khai bản Prototype V1 nhanh nhất trong 1–2 ngày:**
> Thay vì đặt gia công PCB dán chip `LQFP-48` ngay từ đầu, bạn chỉ cần mua 1 kít **`WeAct STM32G431CBU6 CoreBoard`** (giá ~`95.000 VNĐ`, đã hàn sẵn chip chính hãng, thạch anh `HSE` chuẩn và cổng `USB-C`), cắm lên 2 hàng rào cái trên tấm bo đế tự hàn chứa 5 IC chân to (`B2409S` + `LP5907-5.0` + `ISO7721` + `AM26C31` + `OPA2171`/`LM358`) là có thể đo kiểm thực tế ngay với mỏ cắt Laser và `SMC606-IEC`!

---

## 8. Kiến Trúc Firmware `STM32G431` & Chiến Lược Triển Khai (Tự Viết Mới vs Thư Viện)

### 8.1. Toolchain & Triết lý không dùng RTOS
- **Môi trường phát triển:** `STM32CubeIDE` (hoặc `VS Code + STM32CubeMX + CMake`), ngôn ngữ **C chuẩn (`C11`)**, quy mô gọn sạch khoảng **`800 – 1.200 dòng code`**.
- **Thư viện ngoại vi:** Dùng **`STM32G4xx LL` (Low-Layer)** thao tác thanh ghi trực tiếp cho các bộ Timer tốc độ cao (`TIM2`, bộ phát xung `A/B`) và `HAL` cho `FDCAN1`, `USB CDC`, `Flash`.
- **Kiến trúc Bare-Metal tất định (Deterministic — Không dùng FreeRTOS):** Vì đây là node cảm biến thời gian thực cứng (`500 µs`), phân tầng bằng ưu tiên ngắt cứng `NVIC` giúp độ trễ phản ứng dưới `1 µs`, không tốn chi phí chuyển ngữ cảnh (*Context Switch*).

### 8.2. Phân tầng 4 mức ưu tiên trong Firmware

```mermaid
flowchart TD
    L0["Tầng 0: Ngoại Vi Phần Cứng Tự Chạy (0% CPU)<br/>• TIM2 (32-bit, 170 MHz) + ETR liên tục đếm sườn xung BCL-AMP<br/>• DAC1_OUT1 & DAC1_OUT2 giữ áp tĩnh cho Laser 3kW & Van khí"]
    L1["Tầng 1: Ngắt Cứng 500 µs (2 kHz - NVIC Priority 0, chạy < 15 µs)<br/>1. Đếm nghịch đảo liên tục: f = (ΔN * 170,000,000) / ΔT_clk<br/>2. Kiểm tra mất dao động / chạm bép -> Kéo PA8 (TIP_TOUCH) < 1 µs<br/>3. Lọc trung vị 5 mẫu + IIR + Trừ bù trôi nhiệt Δf_zero<br/>4. Tìm kiếm nhị phân trên LUT 50 điểm -> h_um (1 µm)<br/>5. Nạp chênh lệch xung ΔP cho bộ phát Quadrature A/B -> ENC5"]
    L2["Tầng 2: Ngắt Mạng 1 ms (NVIC Priority 1) & Watchdog 5 ms<br/>• Gửi gói 0x18A (Chiều cao, Tần số thô, Cờ lỗi, Heartbeat)<br/>• Nhận gói 0x20A -> Cập nhật 2 kênh DAC 0-10V<br/>• Mất kết nối > 5 ms -> Cưỡng bức kéo DAC Laser = 0.00V tức thì!"]
    L3["Tầng 3: Vòng Lặp Nền main() (Background Superloop)<br/>• Ghi bảng hiệu chuẩn LUT 50 điểm + CRC32 vào Flash nội<br/>• Xuất chuỗi đồ thị (Freq, Height) qua USB-C lên Teleplot/SerialPlot<br/>• Điều khiển 4 đèn LED chẩn đoán & Reset bộ IWDG"]
    L0 --> L1 --> L2 --> L3
```

### 8.3. Ba kỹ thuật cốt lõi trong Firmware
1. **Đếm nghịch đảo liên tục (*Continuous Reciprocal Counting*):**
   - Không xóa bộ đếm giữa các chu kỳ (tránh rơi mất xung ở biên cửa sổ). Mỗi đúng `500 µs`, đọc độ tăng số xung cảm biến $\Delta N = N[k] - N[k-1]$ và khoảng thời gian chính xác $\Delta T = T_{\text{cap}}[k] - T_{\text{cap}}[k-1]$ trên đồng hồ `170 MHz`. Tốc độ lấy mẫu khóa cứng ở `2.000 Hz` trên toàn dải `0.4 – 2.3 MHz` với độ phân giải `< 0.5 µm`.
2. **Khóa an toàn kép (`Flash CRC32` + `Hardware/Bus Watchdog`):**
   - Khi mới cấp nguồn, nếu kiểm tra `CRC32` của bảng `LUT` trong Flash không hợp lệ → khóa cứng `CalibValid = 0` báo về `SMC606-IEC` chặn chế độ cắt tự động.
   - Kết hợp `IWDG` phần cứng và bộ đếm mất gói `5 ms`: đảm bảo mọi sự cố treo chip hoặc tuột dây mạng đều đưa áp điều khiển nguồn Laser về `0.00V`.
3. **Biến cổng `USB-C` thành máy hiện sóng hiệu chuẩn miễn phí:**
   - Nhờ tách CAN sang `PB8/PB9`, cổng `USB-C` (`PA11/PA12`) truyền trực tiếp sóng `(RawFreq_Hz, Height_um, Touch)` lên phần mềm **Teleplot / SerialPlot** trên PC để quan sát nhiễu nền và đường cong điện dung thực tế ngay lúc lắp máy.

### 8.4. Chiến lược viết code: Cái gì tự viết 100%, cái gì dùng thư viện sẵn?
- **Phần lõi đo lường & điều khiển (~90% khối lượng — ~600–800 dòng C): Tự viết mới 100% từ đầu!**
  - Gồm `TIM2 Reciprocal Counter`, lọc *5-Tap Median + IIR*, nội suy nhị phân `LUT 50 điểm`, bù trôi nhiệt, phát xung `Quadrature A/B`, `DAC 0–10V`, `Flash CRC32` và `USB CDC`. Viết mới hoàn toàn giúp code sạch tuyệt đối, khớp đúng sơ đồ chân và làm chủ từng thanh ghi.
- **Phần giao tiếp với `SMC606-IEC` (~10% còn lại) tùy theo nhánh phần cứng chọn:**
  - **Nhánh 1A (`RS422 ENC5` + `Raw CAN` trên `CAN-0`):** **Tự viết mới 100% không cần thư viện ngoài!** Chỉ cần ~60 dòng lệnh `HAL_FDCAN` gửi/nhận trực tiếp 2 khung 8-byte (`0x18A` & `0x20A`), bên `CODESYS` đọc qua thư viện `CAA Can Low Level`. Đây là con đường gọn nhẹ, ít lỗi vặt nhất.
  - **Nhánh 1B (`RS422 ENC5` + `CANopen chuẩn .EDS`):** Nhúng thư viện mở [CANopenNode/CANopenSTM32](https://github.com/CANopenNode/CANopenSTM32) để có sẵn máy trạng thái NMT/SDO chuẩn công nghiệp.
  - **Nhánh 2 (`STM32 + AX58100 EtherCAT Slave`):** Kế thừa khung giao tiếp SPI-ESC từ repo [murdemon/ax58100_codesys](https://github.com/murdemon/ax58100_codesys) (`SOES`), sau đó nhúng phần lõi cảm biến/DAC tự viết vào hàm chu kỳ đồng bộ.

### 8.5. Lộ trình 3 bước viết & nạp thử trên bàn (Bench Bring-up)
1. **Bước 1 — Đo sóng `BCL-AMP` lên màn hình PC:** Nạp module `TIM2 + USB-C` lên kít `WeAct STM32G431` (qua tầng cách ly `5V` sạch), đưa tấm thép lại gần mỏ cắt để kiểm chứng đường cong tần số `2.3 MHz → 400 kHz` và độ nhạy `1 µm`.
2. **Bước 2 — Bắn xung `RS422` sang cổng `ENC5` của `SMC606-IEC`:** Nạp thêm module `LUT + Quadrature A/B + TIP_TOUCH`, kiểm tra nhấc/hạ mỏ cắt thực tế khớp từng micromet với thanh ghi `ENC5` trong `CODESYS`.
3. **Bước 3 — Ghép `FDCAN` + Xuất `0–10V` + Lưu `Flash`:** Hoàn thiện truyền nhận hai chiều với `SMC606-IEC`, đo kiểm áp `0–10.00V` bằng VOM và rút thử cáp CAN để nghiệm thu cơ chế tự ngắt `0.00V` sau `5 ms`.
