# Kiểm tra SMC600-BAS, HMI và code example cho máy mài tự chế

Ngày: 2026-11-08. Phạm vi: đọc các chương liên quan trong sáu PDF và static review các example đại diện trong `smc606 docs`. Chưa chạy executable/DLL của hãng, kết nối controller, nạp chương trình hoặc thực hiện chuyển động. Người dùng dự định dùng SMC600 series + HMI; chưa chọn chính xác model, firmware và drives.

**Cập nhật sau review:** người dùng chọn phạm vi **SMC604-BAS hoặc SMC606-BAS** và giao xử lý tiếp feed/latch/demo. [Spec và kết quả offline](spec-smc604-606-feed-latch-bench-2026-11-08.md) bổ sung công cụ tính, PE export evidence, hai BASIC review copies và bench matrix. Các ghi chú chưa chọn model ở phần review gốc dưới đây phản ánh thời điểm đọc tài liệu; firmware và kết quả phần cứng vẫn chưa xác minh.

**Kết luận:** tài liệu có cơ sở cho kiến trúc **HMI nhập recipe → BASIC chạy chu trình trên SMC600-BAS → nội suy và điều phối I/O**. Có example HMI chạy bốn trục, continuous interpolation, lookahead, hardware latch và dừng theo input. Đây là nền tảng motion để tự xây máy theo MR-AE20; chưa có thuật toán mài end mill hoặc cycle đối dao hoàn chỉnh cho cơ khí của project.

## 1. Nguồn và phạm vi xác nhận

Số trang dưới đây là **trang PDF, bắt đầu từ 1**. Hardware manual có số in lệch 5 trang: PDF 9 là trang in 4. BASIC/API thường trùng số in và số PDF. Không suy rộng đặc tính của manual cũ sang mọi phiên bản được bán hiện nay.

| ID | Nguồn local | Phiên bản và phần đã đối chiếu |
|---|---|---|
| H1 | [Hardware manual](<../smc606 docs/SMC600 Series (BASIC Version) User Manual V1.0(Hardware Bible).pdf>) | V1.0, 2015-10-27; PDF 9-12 thông số/lập trình, 13-28 giao tiếp điện, 30-36 truyền thông, 58-59 latch. Bảng/sơ đồ liên quan đã xem bản render. |
| B1 | [BASIC instruction manual](<../smc606 docs/Motion Controller BASIC Instruction Programming Manual V1.5(BASIC Script & G-code_stanalone).pdf>) | V1.5, 2017-04-07; tr.15-18 units/map, 28-33 home, 46-60 nội suy, 91-94 latch, 114-116 tasks/persistence, 187-211 trạng thái/motion, 230-232 latch, 246/249-250 input stop/map, 254-258 Modbus, 330-331 lệnh legacy. |
| A1 | [Host API manual](<../smc606 docs/Motion Controller API Function Programming Manual V1.5(Host Computer API).pdf>) | V1.5, 2017-05-09; tr.43-44 continuous interpolation, 87 equiv, 104-108 PVT/vector profile, 113-118 buffer, 142-143 latch, 160 DSTP. |
| I1 | [SMCBasicStudio manual](<../smc606 docs/SMCBasicStudio Manual(IDE Manual).pdf>) | V1.0, 2016-12-28; tr.79-81 latch test, 125 BASIC file/project, 153-157 download/run, 168-172 variable/register monitor. |
| T1 | [Universal teaching system](<../smc606 docs/Basic Universal Teaching System User Manual_Ver1.0(Turnkey Teaching System).pdf>) | V1.0; tr.6-12 controller/HMI và modes, 30-32 teaching → G-code → chạy file. |
| C1 | [Selection guide](<../smc606 docs/Comprehensive Selection Guide.pdf>) | Catalog 2017-2018, scan dạng ảnh; đã rà thumbnail toàn bộ 40 trang PDF và đọc PDF 38, trang in 71: phân biệt BASIC/IEC và controller pulse/bus. Không phải manual SMC608. |
| S1 | [SDK C header](<../smc606 docs/SMC608-BAS_DLL/LTSMC_头文件_20210514/VC/LTSMC.h>) | Folder ghi 20210514. Header có cả họ latch cũ và họ mới; phần mới có comment `新规划20170308`. Hai DLL 32/64 bit đi kèm đều có FileVersion **2.0.1.2**, kiểm tra bằng metadata, chưa load DLL. |

Text PDF dùng để tra cứu đã được đối chiếu với các trang render quan trọng. Cache dưới `tmp/smc600` là dữ liệu phụ trợ; không thay thế PDF gốc, đặc biệt với bảng/sơ đồ và font lỗi. Chưa đọc từng trang của toàn bộ sáu manual. Chưa có manual phần cứng riêng cho SMC608 trong bộ này.

## 2. Đây là loại controller gì?

Theo H1, SMC600-BAS là standalone programmable motion controller. Phần cứng tạo pulse cho drives và có encoder input, home/limit/ALM/enable, I/O và các cổng giao tiếp. Có ba đường lập trình:

| Cách dùng | Chương trình nằm ở đâu? | Vai trò trong project |
|---|---|---|
| BASIC standalone | Trên controller; phát triển/download bằng SMCBasicStudio | Phù hợp cycle cố định có tham số, homing, probe, index C, grinding passes và báo trạng thái. |
| PC API qua LTSMC | Ứng dụng PC gửi cấu hình/lệnh/dữ liệu tới controller | Hữu ích cho tính hình học, preview, truyền job, logging và commissioning. Không dùng timer GUI thay trajectory planner. |
| G-code standalone hoặc BASIC gọi G-code | File chương trình trên controller | Một lựa chọn biểu diễn path. Operator vẫn có thể chỉ nhập recipe. Chưa xác nhận dialect/feed quay phù hợp project. |

**SMC600 là tên family; hậu tố/runtime phải được xác minh.** Catalog C1 phân biệt BASIC và IEC. Bộ example đang đọc là BASIC/LTSMC, không phải bằng chứng rằng một model SMC600-IEC chạy trực tiếp các file `.bas` này.

H1 bảng 1.1 ghi:

| Đặc tính | Theo đúng H1 V1.0 |
|---|---|
| Model được liệt kê | SMC604, SMC604A: 4 trục; SMC606: 6 trục. |
| Pulse output | Tới 2 MHz; pulse/direction hoặc CW/CCW; H1 §2.3 mô tả differential output, cũng có cách đấu single-ended. |
| Encoder input | 4/4/6 kênh tương ứng model; tối đa 4 MHz theo bảng. |
| Planner | T/S profile; bảng ghi chu kỳ 500 µs. Không coi đây là chu kỳ thực thi mọi BASIC task. |
| Nội suy | Line 2-6 trục trong family, giới hạn thực tế theo số trục model; planar/space arc và helix. |
| Buffer | 5.000 lệnh continuous interpolation theo mô tả; chi tiết phụ thuộc mode ở §3 dưới đây. |
| I/O SMC606 | 24 isolated general inputs, 18 isolated outputs; cần phân bổ thêm home/limit/drive/probe/spindle theo sơ đồ thật. |
| Giao tiếp | Ethernet 100 Mbps, RS232, RS485, CAN, USB dùng file. H1 mô tả CAN riêng; không mặc định CAN đó là bus servo tương thích mọi drive. |
| Nguồn | Bảng ghi main DC18-36 V; phần đấu nối mô tả dùng DC24 V và I/O DC24 V. |

B1 tr.20 lại ghi tối đa pulse 4 MHz cho SMC300/600. Đây là khác biệt nguồn/đời tài liệu, **không nâng giới hạn SMC606 lên 4 MHz chỉ vì manual BASIC tổng quát ghi như vậy**. H1 bảng tổng hợp CAN và phần mô tả bố trí cổng cũng chưa hoàn toàn nhất quán. Chốt theo manual đúng mã hàng/firmware trước khi thiết kế điện.

T1 tr.6 có nhãn EtherCAT trên hình controller, và API tổng quát có bus functions. Hai dữ kiện này chưa đủ chứng minh model pulse SMC606 hoặc model SMC608 dự kiến có thể làm EtherCAT master cho bộ drives sẽ chọn. Phương án pulse/dir là phương án đã có mô tả phần cứng cụ thể trong H1.

Encoder input dùng được cho đọc/latch không tự chứng minh SMC đóng vòng điều khiển vị trí ngoài. Với cấu hình pulse thông thường, vòng điều khiển motor do drive thực hiện theo thiết kế của drive; cần kiểm tra encoder output/scale/fault của drive riêng.

## 3. Nội suy XYZ+C và feed

### 3.1 Có cơ sở cho bốn trục phối hợp

[HMI example 5](<../smc606 docs/SMC600_CodeExample/Basic例程（HMI)/例5_直线插补/例5_直线插补.bas>) dòng 42-44 có nhánh `XYZU`, chọn `base(0,1,2,3)` rồi gọi `move(...)` với bốn giá trị. A1 tr.114-117 định nghĩa axis list và continuous line từ 2 đến số trục tối đa. B1 tr.330-331 ghi `BASE/MOVE/MOVEABS` là họ lệnh legacy được tương thích, khuyến nghị dùng lệnh mới.

Vì vậy có thể **quy ước phần mềm** axis 0/1/2/3 là X/Y/Z/C. Tên U của example không cản dùng axis đó làm rotary C. Nhưng controller nhận tọa độ trục; nó chưa biết C quay dao, XY mang dao hay Z mang đá. Transforms, pivot, dấu trục, wheel contact và đường tránh va chạm vẫn do project giải.

Không chạy bốn point moves độc lập rồi coi đó là nội suy bốn trục. Path cần một axis list thống nhất và cơ chế nội suy/synchronization được xác nhận. Giữ C cố định khi mài một facet chỉ hợp lệ nếu contact geometry cho phép; không suy ra điều này từ khả năng controller.

### 3.2 Scale và feed là hai bài toán khác nhau

`SMCSetEquiv` / `smc_set_equiv` có đơn vị **pulse/unit**. Có thể định nghĩa unit tuyến tính là mm và unit C là độ, với scale được tính từ truyền động thực. Ví dụ công thức cấu hình, chưa phải giá trị máy:

- Trục vít me: pulse/mm = số command pulses cho một vòng motor × số vòng motor cho một vòng vít / bước vít tính bằng mm.
- C: pulse/degree = số command pulses cho một vòng motor × số vòng motor cho một vòng workhead / 360.

Command pulses đã phải tính electronic gearing của drive; encoder counts là scale riêng cần kiểm tra. Không mặc định chúng giống nhau.

A1 tr.106-108 mô tả vector speed bằng `unit/s`, acceleration bằng `unit/s²`; các phần đã đọc **chưa giải thích đủ metric feed khi line gồm mm và độ**. Chưa xác nhận G93, rotary radius compensation hoặc RTCP/IK cho topology này. Không tự gọi vector feed là tốc độ tiếp xúc dao-đá hoặc lấy mm và độ cộng vào cùng norm mà không nêu quy ước.

Khi bench test cần đo thời gian/velocity của XYZ-only, C-only và XYZ+C, kiểm tra axis speed/acceleration limits có tác dụng thế nào trong interpolation. Sau đó mới chọn quy ước time/feed, scaling hoặc PVT. A1 tr.104-106 có bảng PVT và lệnh khởi động nhiều trục, nhưng vẫn cần xác minh synchronization, sai số, stop và giới hạn trước khi chọn làm backend chính.

### 3.3 Continuous interpolation, lookahead và điểm dừng

Theo B1 tr.58-60 và A1 tr.43:

| Mode | Đặc tính được mô tả |
|---|---|
| 0, không lookahead | Bảng ghi 4 interpolation systems; T/S profile và Blend; không hỗ trợ small-line path theo bảng. |
| 1, lookahead | 2 systems; small-line path và arc speed limit; **chỉ T profile**, acceleration/deceleration đối xứng; không dùng chức năng Blend riêng của mode 0. |
| 2, không lookahead | 2 systems; T/S; arc limit có thể chọn; không small-line/Blend theo bảng. |

Phần văn xuôi ngay sau bảng nói hai coordinate systems, trong khi bảng ghi mode 0 có bốn. Không cần dựa vào bốn systems cho project: dự kiến một group XYZ+C, cần thử trên firmware thật.

`SMCContiSetLookAheadMode` phải gọi trước `SMCContiOpenList`. B1 tr.207 ghi lookahead segment count 2-5.000; `PathError` bằng unit và `LookaheadAcc` bằng unit/s². Giá trị `PathError=50`, `LookaheadAcc=1000000` trong demo **không phải tolerance/feed mài dao**.

[Small-line example](<../smc606 docs/SMC600_CodeExample/Basic用例（功能）/小线段连续插补.bas>) mở list, đặt profile, start rồi nạp các đoạn và close. Trình tự mẫu khác phần diễn giải nạp đoạn trước start trong manual. Khi triển khai cần xác nhận prefill/start/close, full/empty buffer và hành vi thiếu dữ liệu; không sao chép thứ tự một cách máy móc. Không mặc định `CloseList` là chờ chuyển động xong.

Các API quan trọng đã tìm thấy:

| Nhu cầu | BASIC | PC API tương ứng |
|---|---|---|
| Mở/nạp/chạy list | `SMCContiOpenList`, `SMCLineUnit`, `SMCContiStartList` | `smc_conti_open_list`, `smc_conti_line_unit`, `smc_conti_start_list` |
| Buffer và tiến độ | `SMCContiRemainSpace`, `SMCContiReadCurrentMark` | `smc_conti_remain_space`, `smc_conti_read_current_mark` |
| Trạng thái list | `SMCContiGetRunState` | `smc_conti_get_run_state` |
| Pause/resume | `SMCContiPauseList`, rồi `SMCContiStartList` | `smc_conti_pause_list`, rồi `smc_conti_start_list` |
| Abort list | `SMCContiStopList` | `smc_conti_stop_list` |

B1 tr.211: list state 0 running, 1 paused, 2 normal stop, 3 not started, 4 idle. B1 tr.188: axis `SMCCheckDone=1` chỉ nói trục đã dừng. Cần kiểm tra thêm stop reason, target/progress và drive status trước khi công bố pass hoàn tất.

Pause list giảm tốc và có thể resume phần path chưa xong (B1 tr.210). Abort list cho các trục thoát continuous mode; không mặc định còn path để resume. Pause BASIC task và pause motion list là hai thao tác cần phân biệt. Không blend qua điểm phải dừng xác nhận như probe, chuyển facet quan trọng hoặc retract/index khi chưa chứng minh khoảng hở.

## 4. HMI và mẫu nhập thông số

### 4.1 Có template vận hành, chưa có template grinding

Folder [BASIC HMI examples](<../smc606 docs/SMC600_CodeExample/Basic例程（HMI)>) có các cặp `.bas` + `.mtp`: point move, continuous move, home, I/O, line/arc/helix, PWM, MPG, USB và G-file.

T1 tr.6 nêu HMI Weintek/Weinview TK6070iH, TK8070iH, MT6071IP, MT8071IP. Tài liệu chính hãng [EasyBuilder8000 §3.2](https://dl.weintek.com/public/MT8000/eng/UserManual/UserManual_all_in_one/EB8000_Manual_All_In_One.pdf) xác nhận project `.mtp` và file compile `.xob`. Vì vậy EasyBuilder8000 là đầu mối phù hợp để mở/kiểm tra các `.mtp`; chưa mở project bằng editor, chưa xác nhận model đích và compatibility của từng file. Không gọi chúng là project MCGS chỉ vì ảnh OEM MEIRI dùng MCGS.

T1 là hệ teaching tổng quát: manual/jog/home, ghi điểm/line/arc, lưu thành G-code và chạy file (tr.7-12, 30-31). Nó không chứa giao diện nhập đường kính, clearance angle, land, wheel geometry hay auto flute probing cho máy mài của chúng ta. Có thể tham khảo cách bố trí màn hình, không xem là phần mềm mài turnkey.

### 4.2 Cách BASIC trao đổi với HMI

[HMI example 1](<../smc606 docs/SMC600_CodeExample/Basic例程（HMI)/例1_定长运动/例1_定长运动.bas>) và example 5 dùng shared Modbus registers. Với example 5:

| Địa chỉ theo BASIC example | Nội dung |
|---|---|
| `MODBUS_REG(0)` | Chọn XY, XYZ hoặc XYZU. |
| `MODBUS_REG(1)` | Command: 1 start, 2 decelerated stop, 3 immediate stop, 4 zero counters. |
| `MODBUS_REG(2)` | Coordinate system. |
| `MODBUS_IEEE(20/22/24/26)` | Bốn target/displacement values. `MOVE` ở đây là relative move theo bảng legacy. |
| `MODBUS_IEEE(30)` | Vector speed. |
| `MODBUS_IEEE(32/34)` | Hai giá trị accel/decel; có sự lệch comment/lệnh cần sửa ở §6. |
| `MODBUS_IEEE(50/52/54/56)` | Bốn giá trị `MPOS` hiển thị; không mặc định là encoder feedback. |
| `MODBUS_BIT(0)` | Giá trị `IDLE`; task refresh có `DELAY(100)`. |

Đây là **register map của demo**, chưa phải hợp đồng giao tiếp của project. Float `MODBUS_IEEE` chiếm hai word liên tiếp (B1 tr.257); địa chỉ nhảy 2 vì vậy. Manual mô tả khoảng 8 significant digits, không có nghĩa tám chữ số thập phân hoặc double precision. Phải xác nhận address base của HMI driver, word/byte order, signed values và snapshot nhất quán; chưa tìm được quy ước word order đủ chắc trong các phần đã đọc.

B1 tr.254-256 còn có system register areas: position ở REG10000 dạng pulse/int32, REG10100 dạng unit/float, encoder ở REG10400/10500. User region ở REG00000-09999/BIT00000-09999. Không coi system position và encoder position là cùng nguồn; HMI nên hiển thị rõ khi cần chẩn đoán.

H1 tr.31/33/35 mô tả controller là Modbus slave, station 8; Ethernet IP mặc định 192.168.5.11. Đây là default trong manual cũ, cần đọc lại cấu hình máy thật. Ethernet hoặc serial đều có đường HMI trong manual; phải xác minh driver/protocol và các setting trên đúng panel/controller, không kết luận chỉ cần cùng đầu RJ45 là tương thích.

Hướng áp dụng: HMI nhập recipe và gửi yêu cầu; BASIC kiểm tra/copy dữ liệu thành job ổn định rồi mới nhận chạy. Hợp đồng production cần command sequence/ack, accepted/busy/done/error, setup/calibration ID và phản ứng mất giao tiếp. Clear command register trong demo chưa phải xác nhận chu trình đã hoàn tất. Không cho việc sửa giá trị HMI giữa pass làm thay đổi job đang chạy một cách ngầm định.

## 5. Probe: có primitives cần thiết, phải tự viết measurement cycle

### 5.1 Bằng chứng hardware latch

H1 PDF 58 mô tả latch bắt commanded position hoặc encoder position tại input edge:

| Kênh theo H1 V1.0 | Input | Trục liên quan |
|---|---|---|
| LTC0 | IN20 | Axis 0 |
| LTC1 | IN21 | Axis 1 |
| LTC2 | IN22 | Axis 2 |
| LTC3 | IN23 | Axis 3-5 |

Không suy ra từ bảng này rằng mọi input đều latch mọi trục hoặc một input lấy snapshot XYZ+C đồng bộ. Đặc biệt cần hỏi rõ ý nghĩa Axis 3-5 dùng LTC3 và behavior trên đúng model. Nếu chỉ một trục đang dò, các trục khác đứng yên, yêu cầu lấy mẫu đơn giản hơn.

### 5.2 Có hai họ API và khác mode values

| Họ | Nguồn | Cách gọi/đặc điểm |
|---|---|---|
| Axis-based cũ | B1 tr.230-232, A1 tr.142-143 | `SMCSetLtcMode` + `SMCSetLatchMode`, reset flag, đọc flag/value; continuous mode **2**; trigger channel reserved 0. |
| Channel-based mới trong example/header | [高速锁存.bas](<../smc606 docs/SMC600_CodeExample/Basic用例（功能）/高速锁存.bas>), S1 dòng 508-518 | `SMCLtcSetMode`, `SMCLtcSetSource`, `SMCLtcReset`, `SMCLtcGetNumber`, `SMCLtcGetValueUnit`; comment continuous mode **1**, edge 0/1/2; chọn latch channel và axis riêng. |

S1 giữ cả hai họ; không khẳng định mọi firmware có thể dùng cả hai chỉ vì có declaration trong header. PC API có `ConnectNo` và các output pointers, không chép nguyên chữ ký BASIC sang FFI.

Khác biệt thêm: H1 nói khoảng cách continuous latch phải >10 ms; B1 tr.91 và A1 tr.57 nói >1 ms. Với MVP point probing, ưu tiên single-shot đã xác minh; chưa dựa vào con số nhanh hơn để thiết kế rotary scan. Một số filter còn ghi reserved: không xem tham số tồn tại là đã có debounce tùy ý.

### 5.3 Latch và dừng là hai chức năng

[IO减速停止.bas](<../smc606 docs/SMC600_CodeExample/Basic用例（功能）/IO减速停止.bas>) có `SMCSetAxisIOMap` + `SMCSetIoDstpMode` + `SMCSetDecStopTime`. B1 tr.246 và A1 tr.160 xác nhận input-triggered deceleration stop. B1 phần IO map tr.250 vẫn ghi DSTP reserved, còn example sử dụng map chức năng số 4: cần kiểm tra khả năng map và input thực tế trên firmware đã chọn.

Phải xác nhận tín hiệu setter có thể tới đúng latch và đúng stop function, edge/level logic nhất quán, response/overtravel phù hợp cảm biến. Chưa có bằng chứng example latch tự ra lệnh dừng. Một cấu hình dừng một trục cũng chưa chứng minh dừng cả interpolation group đúng cách; MVP probe nên tách khỏi grinding list và chỉ cho trục đo chuyển động.

Chu trình cần tự xây theo workflow đã có: kiểm tra input nhả → arm/reset single latch → dò có travel/time limit → trigger/latch và dừng → kiểm tra record/stop reason → retract và input nhả → chạm tinh → kiểm tra độ lặp → chuyển trigger position thành datum. Feed/travel cụ thể phải lấy từ cảm biến, cơ khí và thử nghiệm.

Không đọc vị trí qua HMI sau khi dừng để thay latch position. Latch commanded position chưa loại sai số drive/cơ khí; latch encoder chỉ có ý nghĩa khi feedback và scale đúng. Không gọi home mode để thay toàn bộ probe cycle: một số home mode tự quay về latch position và thay machine origin, khác mục tiêu đo tool datum.

Với cơ khí project: trục đo đầu dao phải phù hợp tool axis và setter, không mặc định Z. Nếu setter đi cùng đầu đá Z, transform theo Z phải tham gia tính datum. C-home vẫn khác góc flute khi gá dao. Hardware latch chưa giải được mô hình tiếp xúc để tự tìm góc C.

## 6. Static review code examples: những chỗ không chép nguyên

| Finding | Bằng chứng cụ thể | Hệ quả |
|---|---|---|
| Comment thời gian nhưng dùng lệnh acceleration | HMI example 5 dòng 15-16 ghi accel/decel time; dòng 33-34 gán `VACC/VDEC`. B1 tr.331 phân biệt `VACC/VDEC` là acceleration/deceleration, `VTACC/VTDEC` là time. | Chốt semantics/units khi viết lại; không đổi label HMI rồi giữ lệnh như cũ. |
| Command được clear trước khi thực thi | HMI example 5 dòng 24-26. | Có thể mất/ghi đè command hoặc đọc payload đang thay đổi nếu dùng làm production mailbox mà không có handshake/snapshot. |
| Một status `IDLE` không đủ trạng thái job | HMI example 5 dòng 64-71; task status không chỉ rõ context `BASE/COOR` của chính task đó. | Không mặc định nó mô tả mọi trục/group hoặc phân biệt done/fault. Cần explicit axes/group và state contract. |
| Tắt ALM, bật servo, reset counter trong demo | Small-line BASIC có `SMCSetALMMode(...,0,...)` và `SMCWriteSevonPin`; [C# interpolation Form1.cs](<../smc606 docs/SMC600_CodeExample/C%23用例/例4_插补运动/轨迹运动/轨迹运动/Form1.cs>) dòng 136-143 cũng làm tương tự. | Chỉ dùng làm ví dụ API. Không chạy nguyên trên máy đã gá dao. |
| Nhiều return codes chỉ gán vào biến hoặc bỏ qua | Small-line BASIC và C# interpolation. | Lệnh bị reject không được tiếp tục coi là đã nạp/chạy thành công. |
| `PathError` và speed chỉ là số demo | Small-line BASIC: equiv=10, speed=300, PathError=50. | Không có liên hệ đã kiểm chứng với tolerance mài micromet. |
| Đọc/ghi BASIC variable dùng representation khác float Modbus | [C# BASIC variable example](<../smc606 docs/SMC600_CodeExample/C%23用例/例9_Basic变量读写/Basic变量读写/Form1.cs>) dòng 48-54, 70-73, 85-94 nhân/chia 2^32 khi dùng `smc_read_var/modify_var`; S1 dòng 593-600 còn có `_ex` dùng double. | Không cast float/IEEE/variable payload tùy ý. Chọn đúng API và binding theo DLL/firmware. |
| Download có thể thực thi ngay | I1 tr.157 ghi chú chương trình sau download sẽ trực tiếp chạy; BASIC có entry `auto:`. | Khi commissioning phải kiểm soát startup state và motion enable; không coi thao tác download chỉ là lưu file. |

Một số file còn có nhánh chưa cài đặt hoặc khai báo lặp. Đợt này không compile toàn bộ các project VB/VC/C#/LabVIEW/Delphi; các finding trên là static review mẫu, chưa phải kết quả runtime test.

## 7. Áp dụng vào máy mài của chúng ta

Đề xuất điều chỉnh kiến trúc theo định hướng người dùng:

```text
HMI panel
  recipe, setup, manual/jog, yêu cầu probe/start, hiển thị status
       |
       | Modbus + hợp đồng command/status đã định nghĩa
       v
SMC600-BAS
  kiểm tra job, state machine, homing, probe/latch/stop
  cycle theo flute/pass, nội suy buffered XYZ+C, spindle/I/O
       |
       v
drives + cơ khí XY mang dao/C, Z mang đá

PC engineering/offline (khi cần)
  contact geometry, tạo/kiểm tra template hoặc job, preview, dữ liệu đo
  trao đổi file/API với controller; không bắt buộc là HMI vận hành thường trực
```

BASIC có tasks, phép toán và gọi motion primitives; với một họ dao/đá đã kiểm chứng có thể đưa parameterized cycle lên controller để máy chạy độc lập. B1 tr.114 ghi tối đa sáu tasks cho phạm vi manual đó. Nên có một nơi sở hữu lệnh motion; tasks khác trao đổi requests/status, tránh cùng sửa motion context/axes.

Chưa cần ép operator sử dụng G-code. Cũng chưa cần bỏ phần mềm PC đã có: dùng nó trước cho giải hình học, mô phỏng và kiểm tra template. Quyết định tính toàn bộ path trong BASIC hay tính offline phụ thuộc độ phức tạp solver, precision và khả năng truyền/lưu job được kiểm chứng.

MVP vẫn theo [đề xuất workflow/probe](proposal-custom-grinder-workflow-probing-2026-11-08.md): một họ flat end mill bốn lưỡi chia đều, datum đầu dao tự động sau khi kiểm chứng, C datum manual trước. SMC cung cấp motion primitives; các quan hệ diameter/angle/land → path và auto C datum vẫn là công việc của project.

## 8. Những điểm cần chốt với đúng controller, theo thứ tự

1. **Identity:** mã hàng đầy đủ/hậu tố BAS hay IEC, firmware, boot behavior, manual phần cứng, SDK/bindings đi kèm. Folder SMC608 không thay được manual đúng SMC608.
2. **Electrical/drive:** pulse mode, mức điện, electronic gearing, encoder feedback, home/limits/ALM/INP, spindle interface và I/O allocation. Đọc bảng pin đúng revision trước khi đấu.
3. **HMI communication:** mở `.mtp` bằng editor phù hợp, xem device driver/settings, xác minh address base và float word order; kiểm tra parameter snapshot/ack với các giá trị biết trước, không cần motion để thử bước này.
4. **Motion bench:** units/dấu trục, coordinated XYZ+C, vector feed/axis limits, start/prefill/full/empty buffer, kết thúc, pause/resume/abort. Kiểm tra mode 1 chỉ T profile có đáp ứng công nghệ không.
5. **Probe bench:** pin LTC, nguồn commanded/encoder, single-shot/read/reset, DSTP map, cùng sự kiện latch/stop, overtravel, stuck/missing trigger và input release. Đo lặp trên chuẩn trước dao thật.
6. **Grinding cycle:** sau khi contact model và datum đúng, kiểm tra dry run → một facet/lưỡi → đo ngoài → đủ chu trình. Chưa chọn feed/tolerance thực từ demo hãng.

Các mục này là việc còn phải làm, không phải kiểm chứng đã hoàn thành. Kết quả hiện tại đủ để tiếp tục thiết kế theo hướng **SMC600-BAS + HMI**, chưa đủ chốt cấu hình mua hoặc nạp chương trình chạy máy.
