# Cấu hình máy đích: MEIRI/MRCM MR-AE20

Ngày cập nhật: 2026-11-08. Người dùng đã xác nhận MR-AE20 là model hướng tới. Tài liệu này là mô tả cơ khí và vận hành tham chiếu cho project, chưa phải hồ sơ hiệu chuẩn hoặc manual điều khiển máy.

**Làm rõ mục tiêu:** người dùng tự chế máy theo kết cấu này. Thông số và HMI MR-AE20 dưới đây thuộc máy tham chiếu, chưa tự trở thành cấu hình hoặc chỉ tiêu đã đạt của máy tự chế. Xem [đề xuất workflow và probe riêng cho project](proposal-custom-grinder-workflow-probing-2026-11-08.md).

## 1. Nguồn và mức xác nhận

| ID | Nguồn | Cách sử dụng |
|---|---|---|
| U1 | Ảnh kết cấu có nhãn Trung Quốc do người dùng gửi trong cuộc hội thoại | Xác định bộ phận mang chuyển động X/Y/Z/C, vị trí tương đối của đá và dụng cụ đối dao. |
| U2 | Ảnh ghép bốn màn hình phần mềm do người dùng gửi | Đọc các trang monitor, manual, recipe, login và nhãn tọa độ. |
| U3 | Ảnh HMI thật có chữ MCGS trên viền do người dùng gửi | Xác nhận nhãn hiệu HMI nhìn thấy và màn hình tọa độ X/Y/Z/C. |
| U4 | Ảnh bảng `产品参数` (thông số sản phẩm) do người dùng gửi bổ sung | Ghi nguyên giá trị danh nghĩa, phạm vi dao, collet và điều kiện ví dụ về năng suất/tuổi thọ. |
| U5 | Ảnh bảng `选配功能` (chức năng tùy chọn) do người dùng gửi bổ sung | Phân biệt chương trình và phụ kiện mua thêm với cấu hình tiêu chuẩn. |
| V1 | [Trang sản phẩm MR-AE20 của MRCM/MEIRI](https://www.zjmrjx.com/products/xdymj/1026.html), kiểm tra 2026-11-08 | Thông số công bố của hãng; chưa đo kiểm độc lập. |
| V2 | [Tin chính hãng về AE20, 2025-08-20](https://www.zjmrjx.com/news/home/1030.html), kiểm tra 2026-11-08 | Bổ sung mô tả motion controller và đá diamond; thông tin quảng bá, chưa phải manual. |
| R1 | Source code hiện có trong repo | Đối chiếu giả định phần mềm cũ; không dùng làm bằng chứng cấu hình MR-AE20. |

U1–U5 hiện là ảnh đính kèm hội thoại, chưa có bản ảnh local được lưu trong repo. Các ID trên là định danh bằng chứng, không phải đường dẫn file. Chưa xác minh revision phần cứng/firmware của máy thương mại so với từng ảnh.

## 2. Kết cấu cơ khí

Máy có hai nhánh cơ khí cùng bắt trên đế: **nhánh đầu đá chạy Z** và **nhánh đầu kẹp dao chạy XY, quay C**. Dao và đá tiến đến nhau nhờ chuyển động tương đối giữa hai nhánh. Không mô tả toàn bộ XYZ là các trục mang đá.

```text
Đế máy
├── Trụ đứng và slide Z
│   └── Cụm đầu đá / grinding head
│       ├── Motor-spindle quay đá
│       ├── Đá mài
│       └── Dụng cụ đối dao ở gần cụm đầu đá (*)
└── Bàn chéo X/Y
    └── Workhead C
        └── Cụm kẹp dao → dao phay

(*) Ảnh gợi ý gá trên cụm đầu đá; cần kiểm tra điểm bắt thực tế.
```

Sơ đồ chỉ mô tả quan hệ mang chuyển động. Thứ tự slide X/Y trong chuỗi lắp ráp, tâm quay, khoảng cách và chiều dương chưa được xác định bằng bản vẽ kích thước.

### 2.1 Vai trò từng trục

| Trục/cơ cấu | Bộ phận chuyển động | Vai trò | Bằng chứng và giới hạn |
|---|---|---|---|
| X | Cụm workhead/dao trên bàn chéo | Một phương tịnh tiến trong mặt bàn | Nhãn `X轴` ở cụm bàn; chưa chốt chiều dương, hướng dọc/ngang dao hoặc hành trình. |
| Y | Cụm workhead/dao trên bàn chéo | Phương tịnh tiến còn lại trong mặt bàn | Nhãn `Y轴`; chưa chốt thứ tự lắp slide so với X. |
| Z | Cụm đầu đá trên trụ đứng | Nâng/hạ đá so với dao | Nhãn `Z轴` và mũi tên đứng trên trụ. Dao không được mô tả có slide Z riêng. |
| C | Dao trong workhead | Quay dao quanh đường tâm dao, phục vụ đặt góc/index lưỡi | Nhãn `C轴` trên workhead; chưa xác minh liên động C khi đang cắt, hành trình quay hoặc encoder. |
| Grinding spindle | Đá mài | Chuyển động cắt tốc độ cao | Nhãn `主电机`; tách khỏi bốn tọa độ định vị X/Y/Z/C. |

**C là tên trục của máy/HMI trong ảnh.** Tên này không đủ để kết luận đường tâm dao trùng machine Z theo quy ước đặt tên trục CNC. Code cũ dùng A; đổi tên A thành C chưa giải quyết được frame, pivot, dấu và offsets.

### 2.2 Các chi tiết nhìn thấy

| Nhãn trong U1 | Diễn giải | Ý nghĩa đối với project |
|---|---|---|
| `底板` | Đế/tấm nền | Mốc chung để định nghĩa machine frame. |
| `丝杆` | Vít me | Cơ cấu truyền động tịnh tiến nhìn thấy; ảnh không xác nhận bước vít, cấp chính xác hoặc preload. |
| `直线导轨` | Ray dẫn hướng tuyến tính | Dẫn hướng các slide; chưa có thông số độ thẳng, backlash hoặc hành trình. |
| `防尘罩` | Che bụi | Bảo vệ cơ cấu bàn trượt; cần đưa hình bao che vào mô hình va chạm khi có kích thước. |
| `主电机` | Motor chính/cụm spindle đá | Bắt cùng cụm đầu đá Z theo hình. |
| `砂轮` | Đá mài | Thấy một đá tại đầu spindle; chưa đủ để kết luận toàn bộ máy chỉ có một đá hoặc không có đá thay thế. |
| `对刀仪` | Dụng cụ đối dao/tool setter | Nằm trên/gần đầu đá; chưa xác nhận loại cảm biến, nguyên lý hoặc điểm gá. |

U1 không cho thấy một trục CNC nghiêng đầu đá hoặc nghiêng workhead riêng. Vì vậy mô hình ban đầu giữ **hướng lắp đầu đá cố định trong mỗi setup**, đồng thời để khả năng chỉnh tay và giá trị góc lắp ở trạng thái chưa xác minh.

### 2.3 Thông số sản phẩm trong ảnh U4

Đây là thông số công bố trong bảng người dùng cung cấp, chưa phải kết quả nghiệm thu máy hoặc giới hạn motion đã hiệu chuẩn.

| Hạng mục | Giá trị trong bảng | Diễn giải/giới hạn |
|---|---|---|
| Model | MR-AE20 | Model mục tiêu của project. |
| Phạm vi dao | Dao phay 2/3/4 lưỡi, Ø4–20 mm | Không suy rộng thành mọi loại dao trong dải đường kính này. |
| Chiều dài dao | 60–140 mm | Bảng còn nêu tùy chọn phiên bản xuyên lỗ; chưa có kích thước lỗ hoặc dải chiều dài của phiên bản đó. |
| Công suất motor đá | 750 W | Không phải thông số tổng công suất điện của toàn máy. |
| Tốc độ đá | 2700 rpm | Tốc độ danh nghĩa; bảng không nêu dải điều chỉnh hoặc loại drive spindle. |
| Điện áp vào | 220 V | Chưa nêu số pha hoặc tần số. |
| Hệ điều khiển | Hệ sửa dao bốn trục tự phát triển, sử dụng motion control | Dòng `伺服系统` không nêu model controller, motor hoặc drives. |
| Thao tác | Màn hình cảm ứng | Kết hợp U3 mới xác định được nhãn MCGS trên HMI nhìn thấy. |
| Hiệu suất mài | Ví dụ dao phay Ø4 mm: 1–2 phút/dao | Dao lớn hơn mất nhiều thời gian hơn; bảng không nêu lượng sửa, tình trạng dao hoặc đầy đủ các bước tính trong chu kỳ. |
| Năng suất theo ca | 200–300 dao/ca | `班产能` là năng suất theo ca; bảng không cho thời lượng ca. |
| Kích thước đá | Ø125 × 10 × lỗ Ø32 mm | Không xác định shape, abrasive, bond hoặc mặt làm việc. |
| Tuổi thọ đá | Ví dụ mài dao phay Ø6 mm: 800–1000 dao | Điều kiện công nghệ/vật liệu chưa đầy đủ; không coi là số dao bảo đảm cho mọi trường hợp. |
| Kích thước đóng gói | 750 × 550 × 860 mm | `包装尺寸` là kích thước đóng gói, không phải kích thước bao máy, hành trình hoặc working envelope. |
| Khối lượng thiết bị | 106 kg | Bảng ghi `设备重量`; không tự quy thành khối lượng cả bao bì. |
| Collet tiêu chuẩn | ER32, 9 chiếc: 4/6/8/10/12/14/16/18/20 mm | Khớp các đường kính trên trang recipe U2; không phải danh sách toàn bộ collet có thể mua thêm. |

### 2.4 Chương trình và phụ kiện tùy chọn

Các hàng dưới lấy từ U5, riêng phiên bản xuyên lỗ được nêu ở U4. Chúng là **tùy chọn sản phẩm**, chưa xác nhận đã được mua/kích hoạt trên một máy cụ thể hoặc đã được project triển khai.

| Tùy chọn | Phạm vi trong ảnh | Diễn giải |
|---|---|---|
| Dao phay bo góc / corner-radius (`圆鼻铣刀`) | R0.5, R1, R1.5 | Yêu cầu đặc biệt thương lượng riêng; phân biệt với ball nose. |
| Mũi khoan mài ba mặt (`三斜面钻头`) | Ø4–20 mm, mặc định 135° | Ba mặt mài không đồng nghĩa mũi khoan ba lưỡi; chưa có bản vẽ point geometry. |
| Dao phay cầu / ball nose (`球头铣刀`) | R2, R3, R4, R5; bảng đồng thời ghi Ø4–20 mm | Yêu cầu đặc biệt thương lượng riêng. Giữ cả hai danh sách như ảnh, chưa suy ra mọi tổ hợp R/đường kính đều được hỗ trợ. |
| Dao vát mép (`倒角刀`) | Ø4–20 mm | Bảng ghi không thể tạo rãnh (`不能开槽`). |
| Dao bốn lưỡi chia góc không đều (`四刃不等分`) | Ø4–20 mm | Unequal pitch; chưa công bố các góc chia cụ thể hoặc cách nhập/đo chúng. |
| Mũi khoan NACHI / `不二越钻头` | Ø4–20 mm | Tên theo bảng; chưa đủ dữ liệu xác định chính xác hình học hoặc kiểu mũi khoan. |
| Collet ER32 bổ sung | 5/7/9/11/13/15/17/19 mm | Là tùy chọn collet; không chứng minh từng đường kính đã có nút recipe riêng trong U2. |
| Máy hút bụi (`吸尘器`) | Phụ kiện tùy chọn | Chưa nêu công suất/lưu lượng; không suy ra hệ coolant. |
| Phiên bản xuyên lỗ (`通孔版`, U4) | Tùy chọn; chưa có kích thước riêng | Chưa đủ để xác định chiều dài dao tối đa của phiên bản này. |

**Hàm ý cho project:** phạm vi Phase 1 vẫn là flat end mill/end-face cho 2/3/4 flute. Các chương trình bo góc, cầu, khoan và vát mép là khả năng mở rộng được hãng liệt kê, không tự chuyển thành scope đã triển khai. Khi hỗ trợ bốn lưỡi chia không đều, phải dùng danh sách góc từng lưỡi từ setup/đo, thay cho quy tắc mặc định `C_i = C_0 + i × 360/N`. Tùy chọn unequal pitch không chứng minh máy có thêm trục nghiêng đá hay có variable helix.

## 3. Đá mài: điều đã biết và phần cần đo

U4 ghi đá **Ø125 × 10 × lỗ Ø32 mm**, motor **750 W**, tốc độ **2700 rpm**, trùng các giá trị đã đọc ở V1. Đây là thông số danh nghĩa của hãng, không phải lệnh tốc độ hay thông số công nghệ đã kiểm chứng cho một job.

Ảnh U1 cho thấy đá lắp trên đầu spindle, nhưng góc nhìn không đủ xác định tiết diện và lớp abrasive. Chưa chốt:

- Mã shape: 1A1, 12V9 hay profile chuyên dụng khác.
- V2 gọi đá là diamond; loại đá lắp thực tế, bond, grit, chiều dày/vị trí lớp abrasive và bán kính mép vẫn cần xác nhận.
- Mặt làm việc là vành ngoài, mặt bên, mặt côn hay tổ hợp các vùng.
- Số đá tiêu chuẩn/thay thế và khả năng dùng một setup cho nhiều facet.

Do đó **không lấy cấu hình `1A1 + 12V9` trong repo làm cấu hình mặc định MR-AE20**. Muốn dựng contact geometry phải có bản vẽ profile hoặc ảnh chính diện + ảnh cạnh đủ rõ, kích thước lớp abrasive và datum lắp. Các đá conical trong paper flute/taper cũng không được chuyển trực tiếp sang đây chỉ từ đường kính đá.

## 4. Đối dao và mô hình tọa độ

### 4.1 Vị trí dụng cụ đối dao

U1 đặt nhãn `对刀仪` trên/gần đầu đá, khác giả định cũ “probe cố định trên bệ”. Nếu điểm gá thực sự nằm trên carriage Z, datum của nó trong machine frame sẽ thay đổi theo Z. Cần kiểm tra cơ khí trước khi chốt biến đổi; ảnh chưa chứng minh máy đo đủ chiều dài, đường kính và vị trí mọi flute.

Chu trình đo phải xuất phát từ chuyển động tương đối giữa dao trên XY/C và setter. Không dùng ví dụ “dao hạ Z xuống probe” cho kết cấu này. Nhãn `对刀` trên HMI chỉ xác nhận có chức năng đối dao; chưa xác nhận rotary probing, hardware latch hoặc một lệnh G31/G38.2 cụ thể.

### 4.2 Mô hình hình học ở mức cấu trúc

Quy ước `^M T_T` biến tọa độ tool frame sang machine frame; `^M T_W` biến wheel frame sang machine frame. Khi đó:

```text
q = (X, Y, Z, C)

^M T_T = T_workhead(X, Y) · T_C_mount · R_about_tool_axis(C) · T_tool_mount
^M T_W = T_Z_head(Z) · T_spindle_mount · T_wheel_mount

^T T_W = inverse(^M T_T) · ^M T_W
```

Đây là mô hình phụ thuộc biến, chưa phải ma trận hiệu chuẩn số. Các phép biến đổi bao gồm orientation, offsets và pivot thực tế. `R_about_tool_axis(C)` có thể viết thành `Rz(C)` trong **frame local có z trùng đường tâm dao** sau khi định nghĩa phép đổi frame; không mặc định đó là phép quay quanh machine Z.

Nếu setter gá theo Z, bổ sung nhánh `^M T_P = T_Z_head(Z) · T_setter_mount`; nếu điểm gá khác, thay bằng chuỗi cơ khí đo được. Không lưu duy nhất một `probe_position` toàn cục rồi coi nó bất biến trong mọi setup.

Ba tịnh tiến và một quay dao không cung cấp thêm bậc tự do nghiêng đá độc lập. Chưa đủ dữ liệu để suy ra mọi clearance angle đều tạo được bằng bù Y. Trước khi tạo path phải xác định vùng tiếp xúc của profile đá, normal facet, datum lưỡi và kiểm tra swept volume.

## 5. HMI và cách vận hành theo ảnh

### 5.1 Các trang nhìn thấy trong U2/U3

| Trang/chức năng | Nội dung quan sát được | Chưa được ảnh chứng minh |
|---|---|---|
| Monitor | X/Y/Z hiển thị mm; C hiển thị độ; loại dao hiện tại, thời gian, trạng thái và vùng log | Độ phân giải encoder, accuracy, tốc độ refresh hoặc closed-loop feedback. |
| Manual | Các mũi tên jog, nút điều khiển đá, về gốc trục và đối dao | Dấu/ánh xạ từng mũi tên, tốc độ jog, thứ tự home, nội dung chính xác của các nhãn nhỏ bị mờ. |
| Chọn công nghệ/recipe | Các nút dao phay 4, 6, 8, 10, 12, 14, 16, 18, 20 mm | Miền đường kính nội suy, thuật toán bên trong, hay quyền sửa mọi góc clearance. |
| Tham số, I/O, người dùng | Các mục menu tương ứng; cửa sổ login được mở trong một ảnh | Cấu trúc register, schema recipe, phân quyền chi tiết hoặc model PLC. |
| HMI thật | Chữ **MCGS** trên viền và tọa độ X/Y/Z/C | Mã panel, PLC/motion controller, fieldbus, firmware hoặc SDK. |

Các số 0 có ba chữ số thập phân chỉ là định dạng hiển thị. Không lấy chúng làm độ chính xác 0.001 mm/0.001° của cơ cấu.

### 5.2 Luồng vận hành tham chiếu cho phần mềm project

Ảnh xác nhận giao diện chọn mẫu và thao tác theo chu trình. Luồng dưới đây là **cách tổ chức đề xuất cho project**, chưa phải bản sao đầy đủ routine OEM:

1. Gá dao vào workhead C, chọn loại dao/recipe phù hợp.
2. Kiểm tra hoặc nhập các tham số mà recipe cho phép; xác nhận setup đá và gá dao.
3. Đối dao bằng chức năng đã hiệu chuẩn; lưu datum/kết quả đo thực sự được hỗ trợ.
4. Xem trạng thái sẵn sàng; chạy chu trình mài với các bước tiếp cận, đặt góc lưỡi, mài và rút đã được xác minh.
5. Hiển thị tọa độ, thời gian, trạng thái/cảnh báo và kết quả job.

Nên phân biệt **tool template** (họ dao + trường được phép), **recipe** (bộ giá trị lưu) và **cycle** (logic thực thi). Ảnh cho thấy danh sách recipe đường kính; không lộ form đầy đủ cho primary/secondary clearance, land width, lượng ăn, feed hoặc spark-out. Các trường này trong GUI repo là thiết kế project, chưa được xác nhận là trường nhập của MR-AE20.

### 5.3 Backend điều khiển

V1 ghi hệ motion control bốn trục riêng và touchscreen; U3 bổ sung nhãn MCGS. Từ đó mô tả được các lớp chức năng:

```text
HMI chọn recipe/tham số
        ↓
Logic chu trình và tính chuyển động
        ↓
Motion controller → drives → X/Y/Z/C
        ↑
Tín hiệu đối dao và trạng thái máy
```

Sơ đồ là phân lớp chức năng, chưa phải sơ đồ điện. Chưa xác định các lớp chạy trên PLC, bộ điều khiển tích hợp hay CNC kernel. **Không có căn cứ chốt “máy không dùng G-code” hoặc “máy dùng Mach3”.** Giao diện operator không hiển thị mã vẫn có thể chạy NC nội bộ hoặc motion instructions trực tiếp.

MCGS xác định HMI nhìn thấy, không xác định controller phía sau. Các nguồn Samkoon, ZMotion, Weihong và TXMC trong báo cáo nghiên cứu chỉ là đối chứng kiến trúc; chưa có bằng chứng chúng là linh kiện/backend của MR-AE20.

Nguồn V2 bổ sung mô tả motion controller nhưng chưa định danh backend. Xem [nghiên cứu hoạt động, điều khiển và thuật toán](research-mr-ae20-operation-control-algorithms-2026-11-08.md), gồm giới hạn bằng chứng và khác biệt giữa các công bố hãng.

## 6. Áp dụng vào repo

| Hạng mục | Trạng thái sau cập nhật tài liệu |
|---|---|
| Model và tên trục | Target MR-AE20, X/Y/Z/C theo ảnh; code còn A là legacy. |
| Topology | XY mang dao/C; Z mang đầu đá; source cần audit riêng trước khi dùng transform. |
| Phạm vi kích thước | U4 công bố Ø4–20 mm, dài 60–140 mm; chưa lấy các số này làm hành trình trục. |
| Chương trình tùy chọn | Có danh mục ở §2.4; chưa xác nhận đã kích hoạt hoặc có implementation trong project. |
| Profile đá | Kích thước danh nghĩa đã có; shape và abrasive chưa xác nhận. |
| `create_default_2wheel_config()` | Vẫn là assumption của prototype, không phải cấu hình đã xác thực của MR-AE20. |
| Mach3/Mach4 và xuất NC | Backend thử nghiệm cũ; chưa có tích hợp controller MR-AE20. |
| Probe | Vị trí/khả năng đo cần xác nhận; không mặc định probe cố định trên bệ hoặc rotary G38.2. |
| Phạm vi Phase 1 | Giữ flat end mill, end-face primary/secondary clearance cho 2/3/4 flute; đây là phạm vi project. |

Đợt cập nhật này chỉ sửa Markdown. Không rename trục trong source, thay profile đá, gửi lệnh motion hoặc xác nhận thuật toán đã chạy đúng trên máy.

## 7. Dữ liệu còn thiếu để tính path và tích hợp controller

- Bản vẽ/đo thực tế: hướng trục, chiều dương, thứ tự slide, C-axis line/pivot, offsets spindle/workhead/setter và hành trình.
- Profile đá và vùng abrasive làm việc; góc lắp spindle, khả năng chỉnh tay, datum sau thay/dressing.
- Ảnh nhãn/tài liệu tủ điện: model HMI, motion controller, drives; firmware, giao thức và manual/SDK nếu có.
- Nội dung trang tham số/recipe; trình tự đối dao, kiểu cảm biến, latch, timeout và hành vi khi dừng/lỗi.

Các thiếu hụt này giới hạn việc tạo quỹ đạo và triển khai điều khiển; không còn là thiếu nhận dạng model mục tiêu.
