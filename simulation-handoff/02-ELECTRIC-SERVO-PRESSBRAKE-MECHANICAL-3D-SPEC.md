# ĐẶC TẢ CẤU TẠO CƠ KHÍ TIÊU CHUẨN & DANH MỤC ELEMENT 3D MÁY CHẤN ĐIỆN SERVO (`DUAL Y1–Y2`)
*(Tài liệu Handoff số 02/02 — Dành cho AI thiết kế mô hình cơ khí 3D, Scene Graph & Collision Engine)*

- **Kiểu máy chốt chuẩn:** Máy chấn điện thuần servo **2 Vitme Hai Bên (`Dual Gantry Y1 + Y2`)**, truyền động `AC Servo -> Hộp số hành tinh -> Puly + Dây đai răng (Timing Belt) -> Vitme bi tải nặng`.
- **Cấu hình các trục phụ chuẩn công nghiệp (đủ trục):**
  - **Cữ sau CNC 4 trục tiêu chuẩn:** `X` (Chiều sâu), `R` (Chiều cao), `Z1` (Ngón cữ trái), `Z2` (Ngón cữ phải).
  - **Bàn bù võng CNC (trục thứ 7):** `CROWN` (Bàn nêm bù võng cơ điện dưới cối).
  - **Hệ phản hồi & An toàn:** Hỗ trợ bật/ẩn động **2 Thước quang khung C độc lập (`Givi Misure Linear Scales`)** và **Laser bảo vệ ngón tay `AOPD` (`Lazersafe TX/RX`)**.
- **Tài liệu đi kèm:** Xem file số 01 (`01-CONTROL-ARCHITECTURE-FOR-SIMULATION.md`) để lấy kiến trúc điều khiển, máy trạng thái chu trình 8 pha, công thức động học quay puly/vitme và hợp đồng JSON.

---

## 1. Thông số Kích thước Tham chiếu Chuẩn (`Standard Reference Envelope`)

Mô hình 3D phải được xây dựng **Tham số hóa (`Parametric`)** theo `MachineSettings`, lấy bộ kích thước công nghiệp tiêu chuẩn khổ **`2.5 mét / 32–50 Tấn`** dưới đây làm hình học mặc định khi khởi tạo:

| Tham số hình học cơ sở | Tên biến trong `MachineSettings` | Giá trị chuẩn (`mm`) | Ý nghĩa cơ khí khi dựng mô hình 3D |
| :--- | :--- | :---: | :--- |
| **Chiều dài bàn chấn** | `bendingLengthMm` ($L_{\text{bed}}$) | `2500.0` | Chiều dài lòng làm việc của bàn dưới, dầm trên và dải kẹp khuôn ($Z \in [0, 2500]$). |
| **Khoảng cách tâm 2 Vitme `Y1–Y2`** | `screwCenterDistanceMm` ($D_{\text{screws}}$) | `2150.0` | Tâm trục vitme `Y1` tại $Z = 175\text{ mm}$; tâm trục vitme `Y2` tại $Z = 2325\text{ mm}$. |
| **Khoảng cách tâm 2 Thước quang** | `scaleCenterDistanceMm` ($D_{\text{scales}}$) | `2050.0` | Tâm thước quang trái tại $Z = 225\text{ mm}$; tâm thước quang phải tại $Z = 2275\text{ mm}$. |
| **Khoảng sáng mở tối đa (Daylight)** | `maxDaylightMm` | `420.0` | Khoảng hở tối đa từ mặt bàn bù võng / bàn dưới tới mặt đáy dầm trên khi rút hết lên đỉnh (`TDC`, chưa gắn chày/cối). |
| **Hành trình dầm trên (Stroke)** | `maxStrokeMm` | `200.0` | Tổng hành trình dịch chuyển thẳng đứng của `Upper Ram`. |
| **Chiều sâu họng chữ C (Throat Depth)** | `throatDepthMm` *(mặc định)* | `350.0` | Độ khoét sâu từ đường tâm chấn ($X = 0$) lùi về phía sau ($X = +350\text{ mm}$) trên 2 vách hông chữ C. |
| **Chiều cao mặt bàn thao tác** | `workingTableHeightMm` *(visual)* | `880.0` | Độ cao từ mặt sàn nhà xưởng ($Y_{\text{floor}} \approx -940\text{ mm}$) lên tới đỉnh cối ($Y = 0$). |
| **Bề dày vách thép khung C** | `sideFrameThicknessMm` *(visual)* | `65.0` | Vách trái đặt ngoài biên bàn ($Z \in [-140, -75]$), vách phải đặt tại ($Z \in [2575, 2640]$) để chừa khoảng luồn họng và lắp ray trượt. |

---

## 2. Hệ Tọa Độ Không Gian 3D Thống Nhất (`World Coordinate System`)

> **QUY TẮC BẮT BUỘC ĐỂ KHÔNG LỆCH TRỤC KHI TÍCH HỢP:**
> Trong máy chấn CNC, tên gọi trục công nghệ (`X, R, Z1, Z2, Y1, Y2`) **KHÁC** với tên trục đồ họa 3D thông thường (`X, Y, Z`). Bộ dựng 3D phải tuân thủ đúng hệ trục không gian thế giới (`World Frame`) đã chuẩn hóa của hệ thống chính dưới đây:

- **Gốc tọa độ Thế giới `World Origin O(0, 0, 0)`:**
  - Đặt tại **Đầu bên TRÁI của lòng bàn chấn ($Z_{\text{world}} = 0$)**, ngay giao tuyến giữa **Đường Tâm Rãnh Cối V ($X_{\text{world}} = 0$)** và **Mặt Phẳng Đỉnh Vai Cối ($Y_{\text{world}} = 0$)**.
- **Ba trục không gian `World (X, Y, Z)` (đơn vị: `milimét`):**
  1. **`World X` (Phương Sâu: Trước $\rightarrow$ Sau):**
     - `World X < 0`: Phía **TRƯỚC máy** (nơi người vận hành đứng, tay đỡ phôi trước, cánh phôi trước `FrontFlange`).
     - `World X = 0`: **Mặt phẳng Tâm Chấn (`Bend Plane`)** chứa mũi chày, tâm rãnh cối V, và tâm 2 trục vitme `Y1, Y2`.
     - `World X > 0`: Phía **SAU máy** (lòng họng chữ C và khoang cữ sau). **Tọa độ trục CNC `X` = `+World X`**!
  2. **`World Y` (Phương Đứng: Dưới $\rightarrow$ Trên):**
     - `World Y = 0`: **Mặt phẳng Đỉnh Cối (`Die Shoulder Top`)** — nơi tấm tôn nằm ngang trước khi chấn.
     - `World Y > 0`: Hướng thẳng đứng **LÊN TRỜI** (dầm trên, kẹp chày, cầu truyền động đỉnh; **tọa độ trục CNC `R` của cữ sau dịch chuyển dọc `World Y`**!).
     - `World Y < 0`: Hướng xuống thân cối, bàn bù võng, bàn dưới và sàn xưởng ($Y_{\text{floor}} \approx -940\text{ mm}$).
  3. **`World Z` (Phương Ngang Bàn Máy: Trái $\rightarrow$ Phải khi đứng trước máy nhìn vào):**
     - `World Z = 0`: Mép trái bàn chấn (`Left Bed End`).
     - `World Z = 1250.0` ($L_{\text{bed}} / 2$): Mặt phẳng đối xứng giữa máy.
     - `World Z = 2500.0` ($L_{\text{bed}}$): Mép phải bàn chấn (`Right Bed End`). **Tọa độ 2 ngón cữ CNC `Z1, Z2` chạy trực tiếp trên trục `World Z`**!

---

## 3. Giải Phẫu Chi Tiết 8 Phân Hệ Cơ Khí Máy Chấn Điện Servo `Y1–Y2`

Khác hoàn toàn máy chấn thủy lực (có 2 xi lanh dầu to tròn ở hai đầu vai trên và thùng dầu sau lưng), **máy chấn điện servo vitme kép** có diện mạo cơ khí sạch gọn, hiện đại với **8 phân hệ chuẩn** sau:

### Phân hệ 1 — Khung Thân Chữ C Kép & Dầm Cầu Đỉnh (`C-Frame & Top Thrust Bridge`)
1. **Hai vách hông chữ C (`Left & Right C-Frame Side Housings`):** Hai tấm thép nguyên khối dày `65 mm`, cao `~2250 mm`, sâu `~1150 mm`. Phía mặt trước ngang tầm $Y \in [-100, +350]$ khoét rãnh **Họng chữ C (`C-Throat`)** sâu vào tới $X = +350\text{ mm}$ (bo góc lượn bán kính lớn `R80` ở đáy họng để khử ứng suất tập trung).
2. **Dầm Bàn Dưới Tĩnh (`Lower Stationary Bed`):** Tấm thép đứng dày `110 mm`, cao `~750 mm` nối cứng giữa 2 vách chữ C ngay dưới mặt phẳng $Y = -\text{DieHeight} - \text{CrowningHeight}$, dưới chân có 2 đế chân máy rộng (`Base Plates`) kèm 4 bulông cân chỉnh chống rung.
3. **Thanh Giằng Hộp Ngang Phía Sau (`Rear Structural Tie-Beams`):** 2 dầm thép hộp chữ nhật nối khóa cứng lưng 2 vách chữ C (chừa khoảng không gian ở giữa cho cụm cữ sau chạy ra/vào).
4. **Dầm Cầu Đỡ Truyền Động Đỉnh Máy (`Top Drive Crown Bridge`):** Một dầm hộp thép chịu uốn cực khỏe bắc ngang trên đỉnh hai vách chữ C (quanh cao độ $Y \approx +1100 \dots +1350\text{ mm}$). Dầm này đóng vai trò bệ phản lực giữ cứng **2 ổ bi đỡ chặn góc tải nặng** của 2 cây vitme `Y1` và `Y2`!

### Phân hệ 2 — Cụm Dầm Trên Động, Ray Con Lăn & Khớp Tự Lựa (`Moving Ram & Guideways`)
1. **Dầm Trên Động (`Upper Beam / Moving Ram`):** Tấm dầm thép mài phẳng dày `90 mm`, cao `~620 mm`, dài `2500 mm`.
2. **Hệ Dẫn Hướng Thanh Trượt Con Lăn Tải Nặng (`Heavy-Duty Linear Roller Guideways` — chuẩn `HIWIN RGH45`):**
   - Do vitme bi tuyệt đối cấm chịu lực bẻ ngang, mặt trước trong của hai vách khung lắp đứng **2 thanh ray trượt con lăn cỡ lớn (`Guide Rails`)**.
   - Mặt sau hai bên lưng `Upper Ram` bắt **4 ổ trượt con lăn (`4 Roller Carriages`: 2 chiếc trên-dưới bên trái + 2 chiếc trên-dưới bên phải)** ôm khít thanh ray.
3. **Hai Cụm Đai Ốc Vitme + Gối Cầu Tự Lựa (`Ball Nuts + Spherical Gimbal Thrust Pads`):**
   - Vì máy `Dual Y1+Y2` cho phép nghiêng dầm (`Y1 != Y2` tối đa `±1.5 mm`) để bù góc trái/phải hoặc chấn côn, đai ốc vitme **không bắt cứng chết** vào dầm mà truyền lực qua **gối cầu/chốt bản lề tự lựa** đặt trên vai trên của `Upper Ram` tại $Z = 175\text{ mm}$ và $Z = 2325\text{ mm}$.
4. **Ống Ruột Gà Xếp Nếp Chắn Bụi (`Telescopic Accordion Bellows`):** Bọc tròn quanh thân trục vitme phía trên và phía dưới đai ốc, co giãn đàn hồi theo vị trí dầm trên.

### Phân hệ 3 — Hai Cụm Truyền Động Đỉnh Đối Xứng `Y1` (Trái) & `Y2` (Phải)
Trên mặt **Dầm Cầu Đỉnh (`Top Drive Bridge`)**, bố trí đối xứng 2 cụm cơ cấu truyền động giống hệt nhau cho `Y1` và `Y2`:
1. **Động cơ AC Servo 3.0 kW mặt bích `130×130 mm` (`AC Servo Motor + 24V Holding Brake`)**: Thân đen nhám có gân tản nhiệt, đuôi tích hợp hộp phanh từ và giắc cáp nguồn + cáp encoder góc vuông. Lắp trục đứng hướng xuống dưới.
2. **Hộp số hành tinh đồng trục chính xác (`Inline Planetary Gearbox`, tỷ số `5:1`):** Vỏ trụ bậc inox/bạc nối trực tiếp dưới mặt bích Servo, bắt trên **bệ trượt tăng đưa căng đai (`Belt Tensioner Plate`)** đặt lệch về phía sau trục vitme khoảng `240 mm` ($X \approx +240\text{ mm}$).
3. **Puly chủ động nhỏ (`Driver Timing Pulley`, `24` răng, đường kính vòng chia `~Ø61 mm`)** gắn đầu ra hộp số.
4. **Puly bị dẫn lớn (`Driven Timing Pulley`, `48` răng, đường kính vòng chia `~Ø122 mm`)** gắn đồng tâm trên cổ trên của trục vitme tại $X = 0$.
5. **Dây đai răng bản rộng lõi thép (`Heavy-Duty Timing Belt HTD-8M`, bản rộng `50–65 mm`)** ôm vòng qua puly nhỏ và puly lớn + **1 con lăn tỳ căng lưng đai (`Idler Tensioner Roller`)**.
6. **Ổ Bi Đỡ Chặn Góc Chịu Lực Đẩy Lớn (`Axial Thrust Bearing Housing` — dạng bích tròn dày `NSK BSBD`)**: Bắt chặt trên mặt dầm cầu, giữ cổ trục vitme quay tại chỗ không rơ dọc trục.
7. **Trục Vitme Bi Tải Nặng (`Precision Ground Ball Screw`, đường kính `Ø50 mm`, bước `16 mm`)**: Có rãnh xoắn ốc bề mặt kim loại sáng bóng, quay quanh trục đứng đúng góc $\theta_s = 2\pi \frac{\Delta Y}{16.0}$ mỗi khi dầm di chuyển!

### Phân hệ 4 — Hai Thước Quang Khung C Độc Lập (`Deflection-Decoupled Optical Linear Scales`)
- **Điều kiện hiển thị:** Bật khi `yFeedbackMode == "WithLinearScale"`, tự động ẩn khi `"WithoutLinearScaleServoOaOb"`.
- **Cấu tạo cơ khí chuẩn (kiểu `Givi Misure GVS`):**
  1. **Thanh Giá Đỡ Chữ C Tham Chiếu Phụ (`Auxiliary Reference C-Arm`, 2 chiếc tại $Z = 225$ và $Z = 2275\text{ mm}$):** Chân dưới bắt bulông cố định vào sườn bàn dưới ngang cao độ đế cối, thân uốn vòng chữ C ôm song song bên cạnh họng khung máy nhưng **đầu trên hoàn toàn để tự do không chạm vào vách khung C chịu lực** (nhờ đó khi khung chính banh ra dưới tải 32 tấn, thước quang không hề bị kéo giãn!).
  2. **Thân Thước Nhôm Chắn Bụi Kín (`Sealed Scale Extrusion`):** Gắn thẳng đứng trên mặt giá chữ C tham chiếu.
  3. **Đầu Đọc Trượt + Thanh Kéo Khớp Cầu Tự Lựa (`Sliding Reader Head + Ball-Joint Link Arm`):** Gắn vào hông `Upper Ram`, chạy lên xuống dọc khe cao su chắn bụi của thân thước.

### Phân hệ 5 — Hệ Kẹp Khuôn, Chày Phân Đoạn, Cối V & Bàn Bù Võng `CROWN`
1. **Dãy Kẹp Chày Trung Gian Kiểu Âu (`Promecam / European Intermediate Clamps`):**
   - Lắp sát nhau dọc đáy `Upper Ram` (chia từng block rộng `150 mm`, cao `120 mm`, dày `75 mm`), mặt trước có tấm kẹp và **tay gạt khóa nhanh màu đỏ/đen** hoặc rãnh nêm chỉnh tinh, phía dưới xẻ khe chuẩn `13.5 mm` ngậm chuôi chày `13 mm`.
2. **Chày Chấn Phân Đoạn (`Segmented Upper Punches`):**
   - Dựng biên dạng cắt ngang chính xác theo `PunchDto` (`HeightMm`, `AngleDeg`, `RadiusMm`), hỗ trợ cả **Chày thẳng tiêu chuẩn (`Standard Straight`)** và **Chày cổ ngỗng khoét bụng (`Gooseneck Punch` — cho phép chấn chữ U sâu không vướng cánh)**.
   - Hỗ trợ chia đoạn (`Segmentation`) dọc trục $Z$ (ví dụ lắp 1 trạm dài `835 mm` ở giữa hoặc ghép nhiều đoạn ngắn có sừng `Left/Right Ear Horn` hai đầu để chấn hộp 4 cạnh).
3. **Bàn Bù Võng Nêm Cơ Điện (`Motorized Wedge Crowning Table` — Trục thứ 7 `CROWN`):**
   - Nằm dọc suốt chiều dài `2500 mm` trên đỉnh `Lower Bed` (cao `90 mm`, rộng `90 mm`), bên trên có rãnh giữ cối chuẩn `60 mm` / `13 mm`.
   - Ở đầu bên phải bàn bù võng ($Z \approx 2550\text{ mm}$) gắn **Cụm Động cơ + Hộp giảm tốc trục `CROWN`** kéo thanh nêm trượt dọc bên trong làm mặt đế giữa bàn nâng vồng parabol cực mịn `0.00 – 0.50 mm` *(nếu `CROWN.enabled == false`, thay hộp motor bằng tay quay cơ khí tròn + đồng hồ báo số)*.
4. **Cối Chấn Dưới (`Lower V-Die`):**
   - Dựng chính xác rãnh chữ V (`VOpeningMm`, góc rãnh `AngleDeg`, bán kính vai cối `RadiusMm` để tấm tôn trượt êm trên 2 vai cối, tổng chiều cao `HeightMm`). Đỉnh hai vai cối nằm đúng tại $Y_{\text{world}} = 0$.

### Phân hệ 6 — Cụm Cữ Sau CNC Chuẩn Công Nghiệp 4 Trục (`X, R, Z1, Z2`)
Đặt ở khoang phía sau đường tâm cối ($X_{\text{world}} > 0$), liên kết thành **chuỗi động học cha–con 4 bậc tự do**:
1. **Khung Đỡ Tĩnh & Truyền Động Trục `X` (`BG Fixed Side Frames & X Ball-Screw Drive`):**
   - Hai vai đỡ thép bắt cố định vào mặt sau bàn dưới/vách máy, mang **2 thanh trượt tuyến tính song song dọc phương `World X`** + **1 trục vitme bi `X` + cụm Motor Servo `X`**.
2. **Xe Trượt Cầu Ngang Trục `X` (`BG X-Carriage`):**
   - Tịnh tiến dọc phương sâu tới vị trí `World X = backgaugeXMm` (`10 .. 650 mm`).
3. **Hai Trụ Nâng Hạ & Truyền Động Trục `R` (`BG R-Vertical Elevators & R Servo`):**
   - Đặt trên `X-Carriage`, gồm 2 cột dẫn hướng đứng + vitme bi/trục đồng bộ kéo bởi **Motor Servo `R`**, nâng/hạ toàn bộ dầm ngang theo phương `World Y` tới cao độ đón tôn tương ứng `backgaugeRMm` (`0 .. 200 mm`).
4. **Dầm Ngang Đỡ Ngón Cữ (`BG Transverse Z-Tie Beam`):**
   - Thanh dầm hộp nhôm định hình đùn dày cứng vững (`~100×120 mm`) bắc ngang suốt chiều dài `2500 mm`, mặt trước lắp **thanh trượt tuyến tính `HIWIN`** và **2 dải dây đai răng / thanh răng kéo ngang**.
5. **Hai Cụm Xe Trượt & Mỏ Cữ Đa Bậc `Z1` (Trái) & `Z2` (Phải) (`BG Z1 & Z2 Carriages + Multi-Step Flip Fingers`):**
   - Chạy độc lập dọc dầm ngang tới tọa độ `World Z = fingerZ1Mm` và `World Z = fingerZ2Mm` (mỗi xe có cụm truyền động Servo `Z1`, `Z2`).
   - Tay mỏ cữ (`Finger Stop Arm`) vươn dài về phía trước (về phía tâm cối $X = 0$) sao cho **mặt vách tỳ phôi đầu tiên nằm đúng tại tọa độ `World X = backgaugeXMm` và mặt đỡ dưới nằm đúng tại `World Y = backgaugeRMm`**!
   - Đầu mỏ cữ thiết kế chuẩn công nghiệp gồm **2 bậc tỳ tôn + lưỡi đỡ dưới + bản lề lật lên (`Flip-Up Hinge`)**.

### Phân hệ 7 — Phôi Tấm Kim Loại Động Học Đa Bước (`Articulated Sheet Metal Workpiece`)
- Mô hình tấm tôn 3D có bề dày vật lý `thicknessMm` (2 mặt trên/dưới + các cạnh dày bên hông), chia thành **Cây Khuôn Mặt Phẳng (`Planar Flange Tree`)** nối qua các **Khớp Bản Lề Uốn Trụ (`Cylindrical Bend Hinges`, bán kính trong $R_i \approx 0.16 \cdot V$ cho chấn không chạm đáy `Air Bending`)**.
- Trong mỗi nhát chấn:
  - Mép sau của tấm phôi áp sát vào mặt bậc tỳ của 2 ngón cữ `Z1, Z2` tại $X = \text{backgaugeXMm}$.
  - Khi mũi chày ép xuống độ sâu $d(t)$, hai phần tấm phôi hai bên đường chấn $X = 0$ đồng thời quay vểnh lên một góc $\theta_{\text{wing}}(t) = \frac{180^\circ - \alpha(t)}{2}$ quanh tâm uốn tức thời (đồng thời trượt nhẹ trên hai bán kính vai cối V).

### Phân hệ 8 — Thiết Bị An Toàn `EN ISO 12622` & Ngoại Vi Vận Hành
1. **Cụm Laser Bảo Vệ Ngón Tay `AOPD` (`Lazersafe IRIS / LZS Arms & Laser Field`):**
   - Bật/ẩn theo `aopdLaserGuardInstalled`. Gồm **2 tay treo trượt gắn vào mép trái và mép phải của `Upper Ram`** (đi xuống đồng bộ cùng dầm trên!), đầu dưới mang hộp phát `TX` và hộp thu `RX` màu vàng công nghiệp, nối giữa hai hộp là **vùng chùm tia bảo vệ bán trong suốt** nằm ngay dưới mũi chày `2–4 mm` (hiển thị màu xanh lá mờ khi an toàn, đổi sang đỏ chớp khi bị vật cản cắt tia).
2. **Hệ Tay Đỡ Tôn Phía Trước (`Front Sheet Support Arms`):**
   - 1 thanh ray trượt tuyến tính bắt dọc mặt trước `Lower Bed` ($X < -60\text{ mm}$) + **2 tay đỡ phôi có bàn chải/bi cầu trượt** chạy dọc trục $Z$ đỡ cánh phôi phía người vận hành.
3. **Vỏ Che Nóc Truyền Động Hỗ Trợ X-Ray (`Top Sheet-Metal Hood`):**
   - Tấm vỏ tôn chấn sơn tĩnh điện che cụm truyền động đỉnh máy, **bắt buộc hỗ trợ 3 chế độ hiển thị trên UI**: `Opaque (Đóng kín)` / `X-Ray Ghost (Bán trong suốt Alpha = 0.18 — Mặc định khuyên dùng để nhìn rõ Servo, Puly, Đai răng và Vitme quay bên trong!)` / `Hidden (Ẩn hẳn)`.
4. **Cửa Lưới Bảo Vệ 2 Hông, Rào Sau, Cần Xoay Màn Hình `HMI Pendant` (`1280×800`) & Bàn Đạp Chân 3 Nấc (`Foot Switch Station`)**: Tăng độ chân thực không gian nhà xưởng và trực quan hóa trạng thái nhấn bàn đạp (`Released / ReadyMid / DownBend / EmergencyStop`).

---

## 4. Sơ Đồ Cây Phân Cấp `Scene Graph` & Danh Mục Đầy Đủ 26 Element 3D

Tổ chức đúng cây cha–con dưới đây giúp phép biến đổi ma trận `4×4` tự động kéo toàn bộ các khâu con đi theo mà không phải tính tay từng chi tiết:

```mermaid
flowchart TD
    WORLD["WORLD_ROOT (0, 0, 0 tại Mép trái bàn, Tâm cối V, Đỉnh cối)"]

    WORLD --> GRP_STATIC["GRP_01_STATIC_FRAME (Tĩnh)"]
    GRP_STATIC --> E01["E01: SideFrames_Left_Right (2 Vách chữ C khoét họng 350mm)"]
    GRP_STATIC --> E02["E02: LowerBed_BaseFeet_RearBraces (Bàn dưới + Đế + Giằng sau)"]
    GRP_STATIC --> E03["E03: TopDriveBridge (Dầm cầu đỉnh chịu lực 2 vitme)"]
    GRP_STATIC --> E04["E04: VerticalLinearRails_L_R (2 Ray trượt con lăn đứng)"]
    GRP_STATIC --> E05["E05: ScaleRefCBrackets_And_Bodies_L_R (2 Giá C & Thước quang - ẩn khi tắt Scale)"]
    GRP_STATIC --> E23_26["E23..E26: FrontSupportArms, TopHood(X-Ray), SideGuards, PendantHMI & FootPedal"]

    WORLD --> GRP_DRV_Y1["GRP_02A_DRIVETRAIN_LEFT_Y1 (Z = 175 mm)"]
    GRP_DRV_Y1 --> E06L["E06_L: ServoMotor_Brake_Gearbox_Y1 (Tĩnh trên dầm cầu)"]
    GRP_DRV_Y1 --> E07L["E07_L: DriverPulley_24T_Y1 (Quay θ_p1) + TimingBelt_Y1 + Idler"]
    GRP_DRV_Y1 --> E08L["E08_L: ThrustBearing_Y1 + DrivenPulley_48T_Y1 + BallScrew_Y1 (Quay θ_s1)"]

    WORLD --> GRP_DRV_Y2["GRP_02B_DRIVETRAIN_RIGHT_Y2 (Z = 2325 mm)"]
    GRP_DRV_Y2 --> E06R["E06_R: ServoMotor_Brake_Gearbox_Y2 (Tĩnh trên dầm cầu)"]
    GRP_DRV_Y2 --> E07R["E07_R: DriverPulley_24T_Y2 (Quay θ_p2) + TimingBelt_Y2 + Idler"]
    GRP_DRV_Y2 --> E08R["E08_R: ThrustBearing_Y2 + DrivenPulley_48T_Y2 + BallScrew_Y2 (Quay θ_s2)"]

    WORLD --> GRP_RAM["GRP_03_MOVING_RAM (Translate Y_center + Roll θ_tilt quanh tâm)"]
    GRP_RAM --> E09["E09: UpperBeam_Ram + 4x_RollerCarriages + 2x_GimbalBallNuts"]
    GRP_RAM --> E10["E10: AccordionBellows_Y1_Y2 (Co giãn chiều cao dọc vitme)"]
    GRP_RAM --> E11["E11: ScaleReaderHeads_L_R (2 Đầu đọc thước quang - ẩn khi tắt Scale)"]
    GRP_RAM --> E12["E12: AopdLaserArms_TX_RX + LaserFieldVolume (ẩn khi tắt AOPD)"]
    GRP_RAM --> E13["E13: PromecamPunchClamps_Array (Dãy kẹp chày trung gian 150mm)"]
    E13 --> E14["E14: SegmentedUpperPunches (Các đoạn chày chấn lắp trên dầm)"]

    WORLD --> GRP_BED_TOOL["GRP_04_LOWER_CROWNING_AND_DIE"]
    GRP_BED_TOOL --> E15["E15: CrowningWedgeTable + Axis7_CrownServoMotor (Bàn bù võng + Motor hông phải)"]
    E15 --> E16["E16: LowerVDies_Segmented (Cối V định vị đỉnh tại Y = 0)"]

    WORLD --> GRP_BG["GRP_05_BACKGAUGE_4AXIS_CHAIN"]
    GRP_BG --> E17["E17: BG_FixedSideRails + X_BallScrew + X_ServoMotor"]
    E17 --> E18["E18: BG_X_Carriage (Translate World_X = +backgaugeXMm)"]
    E18 --> E19["E19: BG_R_VerticalElevators + R_Servo + Z_TransverseBeam (Translate World_Y = +backgaugeRMm)"]
    E19 --> E20["E20: BG_Z1_Carriage + Z1_Servo + FingerStop_Left (Translate World_Z = fingerZ1Mm)"]
    E19 --> E21["E21: BG_Z2_Carriage + Z2_Servo + FingerStop_Right (Translate World_Z = fingerZ2Mm)"]

    WORLD --> GRP_WORKPIECE["GRP_06_SHEET_METAL"]
    GRP_WORKPIECE --> E22["E22: ArticulatedSheetMetal_Mesh (Cây mặt phẳng + khớp uốn dẻo α(t))"]
```

### Bảng Tổng Hợp 26 Element 3D, Vật Liệu Gợi Ý (`PBR Palette`) & Vai Trò Va Chạm

| Mã | Tên Phần tử 3D | Bậc tự do / Biến đổi | Xét Va Chạm? | Gợi ý Màu / Vật liệu Công nghiệp (`Industrial Aesthetic`) |
| :--- | :--- | :--- | :---: | :--- |
| **`E01`** | Vách khung chữ C Trái & Phải | Tĩnh | **CÓ (CRITICAL)** | Thép sơn tĩnh điện xám đậm (`#2C3238`, Roughness `0.55`). |
| **`E02`** | Bàn dưới tĩnh, Đế chân & Giằng sau | Tĩnh | **CÓ (CRITICAL)** | Xám than công nghiệp (`#262B30`) + mặt bàn phay thép sáng (`#9BA4AE`). |
| **`E03`** | Dầm cầu đỉnh đỡ 2 vitme | Tĩnh | Không | Trắng xám công nghiệp (`#DCE2E8`) hoặc xanh Teal thương hiệu (`#386E7A`). |
| **`E04`** | 2 Thanh ray trượt con lăn đứng | Tĩnh | Không | Thép hợp kim mài bóng (`#C2C9D1`, Metallic `0.85`). |
| **`E05`** | 2 Giá chữ C tham chiếu & Thân thước quang | Tĩnh *(ẩn nếu tắt Scale)* | Không | Nhôm anod bạc (`#CBD2D9`) + dải cao su đen. |
| **`E06_L/R`** | 2 Cụm AC Servo + Phanh 24V + Hộp số `Y1, Y2` | Tĩnh trên `E03` | Không | Thân motor đen mờ (`#1E2226`), vỏ hộp số bạc inox (`#B8C0C8`). |
| **`E07_L/R`** | 2 Puly chủ động `24T` + Đai răng + Con lăn căng | Puly quay $\theta_{\text{p1}}, \theta_{\text{p2}}$ | Không | Puly thép đen/xám, dây đai PU lõi thép đen xám có vân răng. |
| **`E08_L/R`** | 2 Ổ chặn `BSBD` + Puly lớn `48T` + Trục Vitme `Ø50` | Puly & Vitme quay $\theta_{\text{s1}}, \theta_{\text{s2}}$ | Không | Ổ chặn thép đen, trục vitme mài sáng bóng có rãnh xoắn (`#D8DFE6`). |
| **`E09`** | Dầm trên `Upper Ram` + 4 Con trượt + 2 Đai ốc cầu | Tịnh tiến $Y_c$ + Nghiêng $\theta_{\text{tilt}}$ | **CÓ (CRITICAL)** | Thân dầm trắng xám sáng (`#E6ECF0`) + dải nhấn xanh Teal (`#2F6F7E`). |
| **`E10`** | 4 Ống ruột gà xếp nếp bọc vitme `Y1, Y2` | Scale dọc $Y$ theo khoảng hở | Không | Vải nhựa PVC xếp nếp đen mờ (`#1A1D20`). |
| **`E11`** | 2 Đầu đọc thước quang + Tay khớp cầu | Đi theo `E09` *(ẩn nếu tắt Scale)* | Không | Hợp kim đúc xanh dương đậm / đen + cáp bọc kim. |
| **`E12`** | 2 Tay treo Laser `AOPD` + Vùng tia bảo vệ | Đi theo `E09` *(ẩn nếu tắt AOPD)* | **CẢNH BÁO TIA** | Hộp Lazersafe vàng an toàn (`#F0B429`) + vùng tia xanh lá/đỏ (`Alpha 0.3`). |
| **`E13`** | Dãy Kẹp chày trung gian `Promecam` | Gắn đáy `E09` | **CÓ (CRITICAL)** | Thép tôi đen (`#22262A`) + tay khóa đỏ (`#D63636`). |
| **`E14`** | Các đoạn Chày chấn trên (`Segmented Punches`) | Gắn vào `E13` | **CÓ (CRITICAL)** | Thép dụng cụ mài chuẩn có vạch khắc laser (`#8E9CA8`, Metallic `0.8`). |
| **`E15`** | Bàn bù võng nêm + Motor trục 7 `CROWN` | Mặt trên vồng theo `crowningMm` | **CÓ (CRITICAL)** | Thân thép đen bóng (`#2B3036`) + nắp thước đo nhôm. |
| **`E16`** | Cối chấn dưới (`Lower V-Die`) | Gắn trên `E15` ($Y_{\text{top}} = 0$) | **CÓ (CRITICAL)** | Thép dụng cụ tôi cao tần (`#7D8B99`, Metallic `0.8`). |
| **`E17`** | Khung ray tĩnh + Vitme & Servo trục `X` | Tĩnh sau bàn | Không | Khung thép xám đậm + ray mài sáng. |
| **`E18`** | Xe trượt cầu trục `X` (`BG X-Carriage`) | Tịnh tiến $+X$ | **CÓ (CRITICAL)** | Thép sơn xám chì (`#3D454D`). |
| **`E19`** | Trụ nâng hạ `R` + Servo `R` + Dầm ngang `Z` | Con của `E18`; tịnh tiến $+Y$ | **CÓ (CRITICAL)** | Dầm nhôm định hình anod bạc (`#C8D0D8`). |
| **`E20`** | Xe trượt + Servo + Mỏ cữ bậc Trái `Z1` | Con của `E19`; tịnh tiến $Z_1$ | **CÓ (CRITICAL)** | Cụm trượt đen + đầu mỏ cữ mạ crom/vàng đồng chống mài mòn. |
| **`E21`** | Xe trượt + Servo + Mỏ cữ bậc Phải `Z2` | Con của `E19`; tịnh tiến $Z_2$ | **CÓ (CRITICAL)** | Giống `E20` (đối xứng phải). |
| **`E22`** | Phôi tấm kim loại biến dạng (`Sheet Metal`) | Định vị cữ + Gập góc $\alpha(t)$ | **CÓ (CRITICAL)** | Kim loại tấm vàng kim / thép cán nguội sáng (`#EBC448` hoặc `#B0BCC8`), đổi sang **Đỏ tươi** tại vùng xảy ra va chạm! |
| **`E23`** | Ray trượt trước + 2 Tay đỡ phôi trước | Trượt dọc $Z$ *(Lớp tùy chọn)* | **CÓ (ADVISORY)** | Nhôm bạc + thanh bàn chải đen. |
| **`E24`** | Vỏ tôn che nóc truyền động (`Top Hood`) | Tĩnh — **Mặc định bật X-Ray mờ** | Không | Trắng công nghiệp (`#EFF3F6`, `Alpha = 0.18` ở chế độ X-Ray). |
| **`E25`** | Cửa bảo vệ 2 hông & Rào chắn sau | Đóng/Mở Interlock *(Lớp tùy chọn)* | Không | Khung vàng an toàn + kính Polycarbonate trong suốt (`Alpha = 0.15`). |
| **`E26`** | Cần treo xoay màn hình `HMI` & Bàn đạp chân 3 nấc | Hiển thị trạng thái đạp bàn đạp | Không | Cần xám bạc, vỏ HMI xanh Teal, bàn đạp vàng/đen + nút nấm đỏ E-Stop. |

---

## 5. Ma Trận Kiểm Tra Va Chạm 3D Bắt Buộc (`Mandatory 3D Collision Matrix`)

Bộ Simulation 3D phải kiểm tra liên tục các cặp va chạm hình học sau đây ở mỗi bước thời gian $\Delta t$ của nhát chấn và trả về danh sách `CollisionMarkers`:

| Cặp Vật Thể Kiểm Tra | Mức Độ | Tình huống lỗi thực tế ngoài xưởng cần bắt được |
| :--- | :---: | :--- |
| **`E22 (Phôi)` $\leftrightarrow$ `E13 (Kẹp chày)` / `E09 (Dầm trên)`** | **`COLLISION_CRITICAL`** | Cánh tôn đã chấn ở bước trước gập vểnh lên đâm vào kẹp chày hoặc bụng dầm trên (cần đổi sang chày cao/cổ ngỗng hoặc đảo trình tự chấn!). |
| **`E22 (Phôi)` $\leftrightarrow$ `E14 (Thân/Sừng Chày)`** | **`COLLISION_CRITICAL`** | Chấn hộp 4 cạnh (`Box Bending`) mà chiều dài đoạn chày lớn hơn lòng hộp làm 2 vách bên của hộp đâm xuyên vào hai đầu chày, hoặc bụng chữ U quẹt thân chày thẳng. *(Lưu ý: trừ vùng tiếp xúc hợp lệ quanh bán kính mũi chày `±0.05 mm`).* |
| **`E22 (Phôi)` $\leftrightarrow$ `E01 (Họng & Vách khung C)`** | **`COLLISION_CRITICAL`** | Phôi quá dài nhô ra ngoài `2500 mm` nhưng chiều sâu cánh sau lớn hơn độ sâu họng chữ C (`350 mm`) $\rightarrow$ đâm thẳng vào lưng họng khung C! |
| **`E22 (Phôi)` $\leftrightarrow$ `E15 (Bàn bù võng)` / `E02 (Bàn dưới)`** | **`COLLISION_CRITICAL`** | Cánh phôi gập xuống dưới quẹt vào mặt trước bàn dưới hoặc đế giữ cối. |
| **`E14 (Chày)` $\leftrightarrow$ `E20, E21 (Ngón cữ Z1, Z2)`** | **`COLLISION_CRITICAL`** | Đặt `backgaugeXMm` quá nhỏ làm mỏ cữ thò vào lòng rãnh cối V bị chày đi xuống đâm gãy mỏ cữ! |
| **`E18, E19, E20, E21 (Cữ sau)` $\leftrightarrow$ `E16 (Cối)` / `E15 (Bàn)`** | **`COLLISION_CRITICAL`** | Hạ `backgaugeRMm` thấp trong khi `backgaugeXMm` tiến quá sát mặt sau cối làm mỏ cữ hoặc dầm cữ đâm vào lưng cối. |
| **`E20 (Ngón Z1)` $\leftrightarrow$ `E21 (Ngón Z2)`** | **`COLLISION_CRITICAL`** | Lập trình khoảng cách `fingerZ2Mm - fingerZ1Mm < MinFingerCenterDistMm` (`~85 mm`) làm 2 cụm xe trượt ngón cữ húc nhau trên dầm `Z`. |
| **`E22 (Phôi)` $\leftrightarrow$ `E22 (Chính các cánh khác của Phôi)`** | **`COLLISION_CRITICAL`** | Phôi tự đâm xuyên vào chính nó (`Self-Intersection`) khi chấn biên dạng khép kín / hộp sâu. |
| **`E22 (Cánh gập lên)` $\leftrightarrow$ `E20, E21 (Mỏ cữ sau)`** | **`COLLISION_ADVISORY`** | Khi dầm ép xuống, cánh tôn phía sau vểnh lên hất vào đầu mỏ cữ (cảnh báo cần kích hoạt lùi cữ `Backgauge Retract at Pinch Point`!). |

---

## 6. Yêu Cầu Điều Khiển Camera & Lớp Hiển Thị (`Viewport UX Contract`)

Để sẵn sàng nhúng vào màn hình cảm ứng công nghiệp `1280×800` của `Pressbrake.Hmi.Avalonia`, Viewport 3D nên cung cấp sẵn API điều khiển:
1. **5 Góc đặt Camera chuẩn (`Camera Presets`):**
   - `ISO_FRONT_RIGHT` *(Mặc định)*: Phối cảnh 3/4 trước-phải thấy trọn máy, 2 cụm Servo–Đai–Vitme trên đỉnh và vùng chấn.
   - `FRONT_OPERATOR`: Trực diện người đứng máy (kiểm tra vị trí đặt phôi theo `Z1, Z2`).
   - `SIDE_THROAT_CUTAWAY`: Chiếu ngang vuông góc trục $Z$ xuyên qua họng chữ C (quan sát cực rõ khe hở Chày – Phôi – Cối – Mỏ cữ và độ sâu họng `350 mm`).
   - `REAR_BACKGAUGE`: Nhìn từ sau lưng máy kiểm tra 2 mỏ cữ `Z1, Z2` tỳ vào mép phôi phức tạp.
   - `TOP_DRIVETRAIN`: Nhìn cận cảnh cụm truyền động `Y1 – Y2` (Servo, Hộp số, Puly, Đai răng, Vitme, Thước quang).
2. **Các cờ Bật/Tắt Lớp Hiển thị (`Visibility Flags` — chỉ tác động hiển thị, không tắt xét va chạm):**
   - `frameDisplayMode`: `"SOLID"` | `"XRAY_GHOST"` *(làm mờ khung & vỏ che `Alpha = 0.18`)* | `"HIDDEN"` *(chỉ hiện Chày, Cối, Cữ sau và Phôi)*.
   - `showAopdLaserVolume`: `true / false`.
   - `showCollisionHighlights`: `true / false` (tô đỏ mặt lưới va chạm + vẽ tâm cảnh báo 3D).
