# Máy mài dao Trung Quốc: nhập thông số, recipe và cách điều khiển

Ngày nghiên cứu: 2026-11-08.

Mục tiêu: xác định nhóm máy gần với Grinding_control, kiểm tra nhận định người vận hành không viết G-code, tìm bằng chứng về template/recipe và làm rõ các kiến trúc điều khiển bên dưới HMI.

**Cập nhật sau xác nhận model:** Người dùng đã xác định **MEIRI/MRCM MR-AE20** là máy mục tiêu và cung cấp ba ảnh cơ khí/HMI. Topology tham chiếu là XY mang workhead/dao C, Z mang đầu đá; HMI nhìn thấy mang nhãn MCGS. Mã controller và cách thực thi nội bộ chưa xác định. Xem [specification hiện hành và sổ bằng chứng ảnh](spec-meiri-mr-ae20.md).

Đây là nghiên cứu tài liệu công khai, ảnh người dùng và kiểm tra source local. Các nguồn Samkoon/TXMC/NASEIKO/Weihong/ZMotion bên dưới là đối chứng, không phải thành phần đã xác nhận của MR-AE20.

## 1. Kết quả chính

Nhận định **người vận hành chọn mẫu dao, nhập thông số rồi chạy chu trình dựng sẵn** có bằng chứng trực tiếp từ hãng điều khiển và hãng máy Trung Quốc. Nhóm phù hợp để tìm là:

- `数控铣刀修磨机` / `数控铣刀研磨机`: máy CNC mài lại dao phay.
- `全自动刀具修磨机`: máy tự động mài lại dụng cụ.
- `四轴数控工具磨床`: máy mài dụng cụ CNC bốn trục; phải kiểm tra cấu hình thực tế.
- `参数化编程`, `填空式编程`, `工艺配方`: lập trình tham số, điền ô và recipe công nghệ.

**Giao diện không yêu cầu viết G-code không chứng minh bên trong không có G-code.** Có thể dùng recipe để chạy chương trình PLC/motion trực tiếp, hoặc sinh chương trình NC ở phía sau giao diện. Hai cách này cùng tạo được trải nghiệm vận hành bằng form.

Có nhiều hãng và sản phẩm liên quan trên thị trường Trung Quốc; nghiên cứu này không có số liệu thị phần để định lượng mức độ phổ biến.

## 2. Các nguồn sơ cấp và mức độ phù hợp

| Nguồn | Điều xác nhận được | Giới hạn khi áp dụng |
|---|---|---|
| [MEIRI/MRCM MR-AE20](https://www.zjmrjx.com/products/xdymj/1026.html) | Hãng công bố hệ sửa dao 4 trục riêng, motion control và touchscreen; dao 2/3/4 flute, Ø4-20 mm; đá Ø125 × 10 × lỗ32 mm. | Gần nhóm máy sửa dao nhỏ của project. Trang hãng không công bố mapping trục hoặc controller OEM; ảnh người dùng bổ sung X/Y/Z/C, chưa bổ sung cơ chế chương trình nội bộ. Kích thước đá không xác định được shape 12V9. |
| [Samkoon: giải pháp điều khiển máy sửa dao](https://samkoon.com.cn/solveDetails?id=30), 2026-04-07 | Người dùng chọn loại dao/đường kính, hệ thống gọi recipe. Cấu hình nêu FAT-32MT-DC PLC, SK-070QC HMI, S8 servo. | Bằng chứng trực tiếp cho recipe-driven resharpening; bài nêu ba servo, không chứng minh cấu hình XYZA và không chỉ ra parser G-code. |
| [MEIRI MR-S30](https://www.zjmrjc.com/products/skwngjmc/283.html) | Hãng ghi PLC + touchscreen, có sẵn thông số mài drill/end mill và chỉnh bằng handwheel. | Là model 6 trục; dùng để xác nhận phương thức vận hành, không dùng thay cấu trúc máy 4 trục. |
| [NASEIKO NZ-04S](https://www.naseiko.com/Products-1840868.html) | Hãng ghi SYNTEC, ba trục XYZ tịnh tiến và A quay phôi; nhiều vị trí/nhóm đá. | Xác nhận máy XYZA thương mại tồn tại; tập trung sản xuất dao, khác máy sửa mặt đầu nhỏ. Trang không cung cấp manual template chi tiết. |
| [Weihong: hệ mài dao/kéo](https://www.weihong.com.cn/news/detail/194), 2021-01-29 | Công bố cả xử lý DXF và G-code; đồng thời có nhập hình học/tham số, điền ô và preview. | Ví dụ trực tiếp cho giao diện tham số cùng tồn tại với G-code; ứng dụng dao/kéo, không phải xác nhận cho MR-AE20 hoặc project. |
| [Weihong: giải pháp grinding](https://www.weihong.com.cn/news/detail/256) | Điền thông số theo bản vẽ để sinh machining file; hỗ trợ secondary development. | Là giải pháp grinding rộng hơn, chưa xác định loại file của từng model máy. |
| [ZMotion: kiến trúc và phương thức lập trình](https://www.zmotionglobal.com/support_info_68.html) | Có Basic/PLC/HMI và PC API; interpolation được thực hiện trong motion controller. | Nguồn kỹ thuật về một backend khả thi; chưa có bằng chứng máy MEIRI/Samkoon dùng ZMotion. |
| [ZMotion: motion commands](https://www.zmotionglobal.com/support_info_98.html) | Tài liệu mô tả motion instructions trực tiếp cho point motion, homing và interpolation. | Chứng minh không bắt buộc dùng text G-code để điều khiển chuyển động; không phải bộ chu trình mài dao hoàn chỉnh. |

Các thông số thương mại trong bảng là tuyên bố của nhà sản xuất, chưa được đo kiểm độc lập.

## 3. Nhận dạng nhóm máy gần project

### 3.1 Máy sửa dao tự động nhỏ, vận hành theo recipe

MR-AE20 đã được người dùng chọn làm model mục tiêu: nạp dao bằng tay, sửa dao phay đã dùng, tự đổi lưỡi trong chu trình và giao diện cảm ứng. Việc một máy có chương trình cho ball nose, corner radius hay unequal pitch không có nghĩa các chức năng đó đều là tiêu chuẩn hoặc đều thực hiện được với mọi setup đá.

Ảnh mới xác nhận giao diện chọn recipe đường kính và tên trục X/Y/Z/C cho cấu hình tham chiếu. Chưa thể suy ra số spindle toàn máy hoặc khả năng nhận chương trình CAM ngoài từ giao diện.

### 3.2 Máy mài dụng cụ XYZA có nhiều nhóm đá

NZ-04S là đối chứng về topology: XYZ + A là cấu hình có thật ở máy Trung Quốc. Hãng còn mô tả điều chỉnh góc tại cụm cột Z và bố trí spindle cho nhiều công đoạn. Không coi cơ cấu điều chỉnh góc được nhắc đến là trục CNC thứ năm liên động nếu chưa có manual xác nhận.

Hai nhóm trên có thể cùng dùng HMI tham số, nhưng khác đáng kể về độ linh hoạt, công suất, gá đặt và phạm vi nguyên công.

### 3.3 Những nhóm không nên trộn lẫn

- Máy mài dao phay mini thủ công dùng collet holder và các lỗ gá/index cơ khí: không thể suy ra có XYZA từ câu quảng cáo “không cần lập trình”.
- Máy mài dao dài, dao cắt giấy, lưỡi cưa hoặc PCD bằng phóng điện: có thể dùng PLC + HMI tương tự nhưng hình học gia công khác.
- Máy 5/6-axis sản xuất dụng cụ: giao diện cũng có template, song không chứng minh máy 4-axis đầu đá cố định tạo được cùng hình học.

## 4. Ba cách điều khiển bên dưới một giao diện nhập thông số

Đây là phân loại kỹ thuật tổng hợp từ các nguồn; không gán đồng loạt cho mọi máy Trung Quốc.

| Kiến trúc | Dòng dữ liệu | G-code nằm ở đâu? |
|---|---|---|
| HMI + PLC/motion program | Chọn recipe → nạp biến công nghệ → chạy state machine/cycle → motion instructions → drives | Có thể không cần sinh file G-code trong chu trình ứng dụng. Việc một PLC cụ thể có parser hay không phải đọc manual/program. |
| HMI + hệ CNC | Form → geometric/cycle generator → NC program hoặc canned cycle → CNC kernel + PLC → drives | Có thể được sinh/chạy nội bộ; operator không phải nhìn hoặc sửa mã. |
| HMI/PC + motion SDK | Form → tính hình học → buffer trajectory/cycle tới controller → interpolation → drives | API/motion program có thể thay cho file G-code. PC vẫn cần giao thức và controller phù hợp. |

```mermaid
flowchart TD
    OP[Người vận hành chọn mẫu dao và nhập thông số]
    OP --> RECIPE[Recipe công nghệ]
    RECIPE --> GEO[Mô hình hình học và chu trình mài]
    GEO --> DIRECT[PLC / motion program / SDK]
    GEO --> NC[Chương trình NC / canned cycle]
    DIRECT --> MOTION[Controller nội suy và điều phối chuyển động]
    NC --> MOTION
    MOTION --> DRIVE[Servo drives và cơ cấu máy]
    SENSOR[Probe và tín hiệu trạng thái] --> MOTION
```

Hình trên là kiến trúc tổng quát, không phải sơ đồ điện của một hãng.

**Step/Dir hoặc EtherCAT là giao tiếp điều khiển drive; G-code là một cách biểu diễn chương trình.** Chúng nằm ở các lớp khác nhau. Bỏ G-code không tự làm mất nhu cầu kinematics, interpolation, lập lịch chuyển động, giới hạn trục hay phản hồi trạng thái.

HMI nhận và hiển thị dữ liệu; việc phát quỹ đạo theo thời gian cần do thành phần motion có cơ chế thời gian phù hợp đảm nhiệm. Không thể thay bộ nội suy bằng một vòng lặp gửi tọa độ tùy ý từ GUI.

## 5. “Template sẵn” thực chất gồm những gì?

Cần phân biệt ba lớp:

1. **Tool template:** định nghĩa họ dao và các tham số hợp lệ, ví dụ flat end mill 4 flute, center cutting hoặc non-center cutting nếu máy có hỗ trợ.
2. **Recipe:** bộ giá trị đã lưu cho một trường hợp cụ thể, bao gồm thông số hình học và công nghệ.
3. **Grinding cycle:** logic thực thi: tiếp cận, đo, index, mài, rút, lặp pass/lưỡi và kết thúc.

Một recipe không thay thế mô hình hình học. Nếu đổi đường kính, góc hoặc đá, hệ thống vẫn phải tính lại chuyển động từ một mô hình phù hợp, hoặc từ một miền tham số đã được nhà chế tạo xác thực.

Nguồn công khai xác nhận rõ chọn loại dao, số lưỡi và đường kính. Các trường nâng cao dưới đây là **khung tham số đề xuất để phân tích project**, không phải bản chép màn hình MR-AE20 hay một recipe đã chạy được:

| Nhóm | Trường tham số cần xét | Ai quản lý? |
|---|---|---|
| Nhận dạng | Tên recipe, loại dao, số flute, đường kính | Operator trong phạm vi máy hỗ trợ |
| Hình học đầu dao | Primary/secondary clearance, land width; dish/gash/center geometry nếu có nguyên công tương ứng | Recipe và giới hạn của tool template |
| Công nghệ | Tổng lượng sửa, lượng ăn mỗi pass, rough/finish feed, spark-out, coolant | Recipe công nghệ |
| Gá dao và đo | Chiều dài nhô, vị trí các lưỡi đã đo, datum, vùng đo cho phép | Kết quả setup/probing, không chỉ nhập tay |
| Đá | Profile thật, vùng abrasive làm việc, kích thước sau dressing, wheel datum | Setup/calibration của máy |
| Máy | Đường tâm quay C, frame/pivot, offsets đầu đá/workhead/setter, giới hạn hành trình và động học | Cấu hình kỹ thuật đã hiệu chuẩn |

Ví dụ minh họa cách trình bày recipe cho project: `Flat end mill / 4 flute / Ø10 / primary 8° / secondary 20° / land 1 mm`. Đây là dữ liệu mẫu hiện có trong repo, không phải bộ thông số khuyến nghị cho mọi dao Ø10.

## 6. Tại sao máy nhập vài thông số mà vẫn chạy được?

**Phân tích kỹ thuật:** người chế tạo có thể giới hạn rõ họ dao, profile đá, cách gá và miền thông số. Khi đó các biến cơ khí cố định được lưu trong cấu hình máy, còn operator chỉ thay một số biến của recipe. Cycle generator giải bài toán trong miền đã định nghĩa đó.

Điều này khác với yêu cầu tái tạo một bề mặt flute bất kỳ bằng một profile đá bất kỳ. Không có căn cứ cho rằng mỗi lần người vận hành nhấn Start, các máy này đều chạy PSO/GA hoặc thuật toán từ các paper local. Đường chạy có thể đến từ mô hình giải tích, bảng hiệu chỉnh, routine công nghệ hoặc phương pháp tối ưu; nguồn công khai đang đọc chưa tiết lộ thuật toán độc quyền.

Với Phase 1 chỉ mài mặt đầu và index từng lưỡi, không nên mặc định phải dùng toàn bộ pipeline tối ưu flute/taper 5-axis. Cần kiểm chứng hình học của từng facet trước rồi mới xác định phương pháp tính phù hợp.

## 7. Đối chiếu với repo hiện tại

### Những gì đã thấy trong source

- Bản design v1.0 từng chọn Mach3/Mach4 và XYZA. Bản v1.1 đã cập nhật target MR-AE20 và X/Y/Z/C; các ví dụ NC/schema cũ được ghi rõ là legacy. Source chưa được migration theo cập nhật tài liệu này.
- `src/app/gui/tool_setup_widget.py`: có form đường kính, số flute, helix, primary/secondary clearance, land width và thông số đá.
- `resources/tool_library/`: có ba profile JSON, gồm mẫu dao Ø10, 4 flute. Đây là dữ liệu khởi đầu cho recipe, chưa phải bộ công nghệ thương mại đã kiểm chứng.
- `src/app/managers/machine_config.py`: cấu hình mặc định hai wheel station, gán 1A1 cho `END_FACE`, 12V9 cho hai clearance, `wheel_change_method="manual"`.
- `src/app/gui/main_window.py:231`: có luồng xuất file NC.
- `src/app/gui/main_window.py:273`: kết nối máy còn TODO; `:386` bắt đầu mài còn TODO gửi G-code.
- `src/app/gcode/mach_post.py:131`: `MachConnection` tự ghi là placeholder; `connect()` trả về False.

Do đó, repo hiện thể hiện **prototype giao diện nhập tham số + tính đường chạy/xuất NC**. Chưa có bằng chứng đã triển khai điều khiển trực tiếp một PLC/motion controller thương mại hoặc đã điều khiển máy thật. Việc GUI đổi nhãn trạng thái không phải phản hồi chuyển động từ controller.

### Hàm ý kiến trúc cho project

**Đề xuất ở mức thiết kế, chưa sửa implementation:** lấy tool template, recipe và grinding cycle làm phần cốt lõi; tách chúng khỏi phương thức thực thi. Cùng một cycle đã xác minh có thể phục vụ backend NC hoặc backend motion API, tùy controller thật.

Trải nghiệm điền thông số không đòi hỏi phải bỏ G-code. Với target MR-AE20 đã được xác nhận, không tiếp tục coi Mach3 là controller mặc định khi chưa có bằng chứng phần cứng. Quyết định này cần dựa vào mã controller, giao tiếp và khả năng interpolation/latch thực tế.

Các dữ kiện cần để chốt backend: model controller/firmware; sơ đồ trục và encoder; giao tiếp drive; manual lập trình/SDK; khả năng probe latch; định dạng recipe có thể xuất; và cách gọi cycle. Đây là khoảng trống về backend và calibration; model mục tiêu đã biết. Các khả năng giao tiếp/latch chưa phải tính năng đã xác nhận trên MR-AE20.

## 8. Những điều chưa thể kết luận

| Câu hỏi | Kết quả hiện tại |
|---|---|
| Model mục tiêu là gì? | Người dùng xác nhận MEIRI/MRCM MR-AE20; xem specification và ảnh U1–U3. |
| Bên trong máy người dùng có G-code không? | Chưa đủ dữ liệu. Đã chứng minh có nhiều kiến trúc khả thi. |
| Mapping trục của target? | Ảnh ghi X/Y/Z/C: XY mang dao/workhead, Z mang đầu đá, C quay dao; liên động và frame số chưa xác minh. Các máy 4-axis khác vẫn cần kiểm tra riêng. |
| Đá Ø125 × 10 × 32 của MR-AE20 chắc là 12V9? | Không; kích thước không đủ để xác định profile. |
| Hệ Samkoon đang dùng cho MEIRI? | Không có bằng chứng; không liên kết hai nguồn như một sản phẩm. |
| Có thể lấy một file HMI hoặc recipe là điều khiển được máy? | Chưa thể; còn phụ thuộc logic cycle, calibration, controller program và cơ khí. |
| Có thể dùng trực tiếp thuật toán của paper bằng cách đổi backend? | Không được chứng minh; sự phù hợp của wheel/tool geometry và bậc tự do vẫn phải được xác minh. |

## 9. Chất lượng nguồn và phương pháp

- Tra cứu nhiều vòng bằng thuật ngữ Trung/Anh, ưu tiên trang chính hãng máy và nhà cung cấp controller; đối chiếu source local.
- Không có NotebookLM, Tavily hay dịch vụ Deep Research chuyên dụng được cấu hình trong toolset phiên này; nghiên cứu thực hiện bằng web search/open và đọc file local.
- Người dùng định danh model; ảnh bổ sung topology và HMI. Samkoon mạnh về workflow/recipe, NASEIKO về topology của model đối chứng, ZMotion về khả năng controller nói chung; không nguồn nào xác nhận controller MR-AE20.
- Một trang LIYOU tiêu đề CTG 4-axis lại chứa bảng XYZCA/5 servo và mã CTG-520/526. Không dùng bảng đó làm bằng chứng cấu trúc 4-axis vì nội dung không nhất quán.
- Không dựa vào câu quảng cáo “no programming” ở máy mài thủ công để suy ra controller CNC.
- Chưa có manual service/program độc quyền của MR-AE20, project HMI hay ladder/motion program OEM để xác nhận nội bộ. Không tái tạo credentials hoặc kết nối dịch vụ cũ.
- Đợt cập nhật MR-AE20 sửa các Markdown, gồm design; không sửa source/config hoặc gửi lệnh thiết bị. Chưa kiểm nghiệm năng lực máy thực.

## 10. Bổ sung sau khi người dùng xác định kênh Taobao/1688

Ở bước nghiên cứu trước khi có model, người dùng làm rõ đang nói đến máy nội địa Trung Quốc thường bán qua Taobao/1688. Vì vậy, nhóm đối chiếu chính được thu hẹp về **máy sửa dao tự động nhỏ theo recipe**, còn NZ-04S là đối chứng topology, không phải model đã nhận dạng của người dùng.

### Nguồn mới sát nhóm máy hơn

| Model/nhóm | Kết quả kiểm chứng | Điều chưa xác nhận |
|---|---|---|
| [TXMC TX-ZD20](https://www.zjtxzz.com/product/zh/180.aspx) | Trang chính hãng ghi PLC; dao phay 2/3/4 flute Ø4-20 mm; hai đá tiêu chuẩn được mô tả là `钎焊SDC`. | Mã PLC, số/mapping trục, template màn hình, profile hai đá và định dạng chương trình nội bộ. |
| [TX-ZD20 PLUS](https://www.zjtxzz.com/product/zh/181.aspx) | Bản water-grinding, trang hãng tiếp tục liệt kê hai đá SDC tiêu chuẩn. | Không tự chuyển mọi chi tiết controller của bản thường sang PLUS nếu chưa có manual của phiên bản. |
| MEIRI MR-AE20 | Sau bước đối chiếu, đã được người dùng xác nhận là target; ảnh bổ sung topology và MCGS HMI. | Không xác nhận có cùng bộ điều khiển với TX-ZD20. |
| [TWA TW-SK20](https://www.gdtwa.com/) | Nội dung được search index của website hãng ghi Ø3-20 mm và ba đá tiêu chuẩn. | Trang trực tiếp timeout trong lần tra cứu; không dùng để suy ra controller hoặc mapping trục. |
| Nhãn ZD-X20 trên nhiều trang bán hàng | Là đầu mối tìm sản phẩm để đối chiếu. | Tên tương tự hoặc vỏ máy tương tự chưa chứng minh cùng OEM, cơ khí, firmware hoặc chương trình HMI. Không đồng nhất ZD-X20 với TX-ZD20. |

### Hàm ý cho các giả định của project

1. Có bằng chứng trực tiếp về máy cùng nhóm dùng PLC; không nên coi Mach3/Mach4 là mặc định của nhóm máy này.
2. Hai đá trên máy thương mại không tự tương ứng với hai profile `1A1 + 12V9` của source. Thông tin về SDC/bond và hình dạng đá phải được xác định riêng; không lấy resin bond trong repo gán sang TX-ZD20.
3. HMI chọn mẫu và recipe vẫn cần đi cùng routine công nghệ của hãng. Chưa có bằng chứng các máy này nhận G-code ngoài, có SDK mở hoặc cho phép nạp routine tùy ý.
4. Chưa có listing cụ thể của người dùng. Gian hàng `zjmrjx.1688.com` không mở được bằng công cụ web trong phiên này; không coi các đoạn tổng hợp thương mại là xác nhận trực tiếp nội dung listing hoặc giá bán.

Từ khóa để tiếp tục nhận dạng sản phẩm trên kênh nội địa: `全自动铣刀修磨机`, `四轴数控磨刀机`, `触摸屏参数设置`, `免编程磨刀机`, cùng các mã model ở trên. Từ khóa là công cụ tìm kiếm, không phải bảo đảm khả năng máy.

## 11. Bổ sung từ ảnh MR-AE20 do người dùng cung cấp

| Bằng chứng mới | Cập nhật cho project |
|---|---|
| U1: bàn chéo XY mang workhead C; đầu đá trên trụ Z | Sửa mô tả v1.0 coi toàn bộ XYZ mang đá. C là quay dao, spindle đá là chuyển động cắt riêng. |
| U1: setter có nhãn `对刀仪` trên/gần đầu đá | Bỏ mặc định probe cố định trên bệ; cần xác nhận điểm gá và phép biến đổi theo Z. |
| U1: thấy một đá lắp spindle | Chưa xác nhận shape 1A1/12V9, abrasive hoặc tổng số đá toàn máy; không lấy hai station trong source làm thông số MR-AE20. |
| U2: tọa độ X/Y/Z/C và nút recipe đường kính | Có template/recipe để chọn; chưa lộ form tham số đầy đủ hoặc thuật toán sinh path. |
| U3: nhãn MCGS trên HMI thật | Xác nhận nhãn HMI nhìn thấy; chưa xác định PLC, motion controller, protocol hoặc G-code parser. |

Bản [specification MR-AE20](spec-meiri-mr-ae20.md) là mô tả hiện hành, thay thế các suy đoán chưa định danh ở giai đoạn đầu nghiên cứu. Phân loại backend ở §4 vẫn có giá trị như các khả năng kỹ thuật, chưa phải kết luận máy đích dùng một nhánh cụ thể.

## 12. Nghiên cứu tiếp về chu trình và thuật toán

[Báo cáo vận hành/điều khiển MR-AE20](research-mr-ae20-operation-control-algorithms-2026-11-08.md) đối chiếu phần điều khiển và thuật toán trong năm PDF, bổ sung nguồn hãng cùng paper/patent end-face, và ghi rõ các giới hạn chuyển giao. Báo cáo này không định danh backend OEM bằng suy đoán từ MCGS hoặc từ ví dụ của hãng controller khác.
