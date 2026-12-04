# SMC604/606-BAS: feed XYZ+C, latch và phép thử nghiệm thu

Ngày: 2026-11-08. Người dùng xác nhận chọn **SMC604-BAS (4 axis) hoặc SMC606-BAS (6 axis)**. Hai model đều dành axis 0/1/2/3 cho XYZ+C theo quy ước project; axis 4/5 chỉ có ở 606, không được gọi từ chương trình chung cho 604. Model cuối, hardware revision và firmware chưa được đọc từ máy.

Đã xử lý phần nghiên cứu/offline của ba mục: quy ước feed và công cụ tính; phân biệt API latch; sửa demo trên bản copy. **Kết quả hardware/IDE/HMI bench còn NOT_RUN.** [Sổ trạng thái bench](evidence/smc604-606-bench-status.json) giữ riêng phần này, không tự đổi thành PASS từ unit test.

## 1. Nguồn trực tiếp và bằng chứng SDK

- [B1: BASIC V1.5, 2017-04-07](<../smc606 docs/Motion Controller BASIC Instruction Programming Manual V1.5(BASIC Script & G-code_stanalone).pdf>): PDF 111/182 TICKS; 188-189 status/position; 202-205 time profile/line; 230-232 latch; 246-250 stop/map; 330-331 legacy acceleration/time.
- [A1: API V1.5, 2017-05-09](<../smc606 docs/Motion Controller API Function Programming Manual V1.5(Host Computer API).pdf>): PDF 104-108 PVT/vector profile, 114-118 interpolation, 142-143 legacy latch, 160 DSTP.
- [H1: hardware V1.0, 2015-10-27](<../smc606 docs/SMC600 Series (BASIC Version) User Manual V1.0(Hardware Bible).pdf>): PDF 9-10 model/pulse, 58 LTC pin/axis mapping.
- [Header S1](<../smc606 docs/SMC608-BAS_DLL/LTSMC_头文件_20210514/VC/LTSMC.h>): cả hai họ latch; không đổi thứ tự tham số vì tên gần giống nhau.
- [PE export evidence và SHA-256](evidence/smc600-sdk-exports.json): đọc hai DLL như file bytes, không load. Cả x86 và x64 có 1.014 named exports, tìm thấy đủ 21 symbol đã chọn cho vector/line/PVT/latch/DSTP. Đây là bằng chứng thư viện host, chưa phải firmware hỗ trợ. Folder tên SMC608 không tự chứng nhận tương thích SMC604/606.

Các lần tra cứu web chưa đem lại mô tả primary đủ rõ về metric XYZ+C trên đúng firmware; không dùng blog/distributor để lấp khoảng trống này. Báo cáo dùng các manual local của hãng và source đi kèm.

## 2. Quy ước feed được chốt ở mức project

### 2.1 Ba đại lượng cần phân biệt

1. **Tọa độ:** `q = [X_mm, Y_mm, Z_mm, C_degree]`; C là góc đã unwrap theo path được duyệt. Không tự đổi +358° thành -2°.
2. **Thời gian đoạn:** mục tiêu `T` do planner công nghệ/hình học quyết định, rồi kiểm tra giới hạn từng trục.
3. **Vector feed gửi SMC:** số có đơn vị theo metric mà controller thực sự dùng. `SMCSetVectorProfileUnit` nhận tốc độ `unit/s`, Tacc/Tdec bằng giây. Con số này không tự bằng tốc độ tại điểm tiếp xúc.

Tốc độ quay bề mặt abrasive do spindle và tốc độ tiến công nghệ của dao cũng là các đại lượng khác nhau. Nếu cần feed theo một reference point/contact trajectory, phải giải nó từ topology/pivot và hình học tiếp xúc. Công cụ offline dưới đây không thay solver contact geometry.

### 2.2 Chọn cách thực thi

| Cách | Quyết định hiện tại |
|---|---|
| C index riêng, XYZ thực hiện facet | Dùng cho MVP khi contact model chứng minh C giữ cố định phù hợp. C index có deg/s riêng và chỉ chạy sau retract đã xác nhận. |
| XYZ+C line/continuous interpolation | Hướng dùng cho path cần liên động C. Phải xác định metric bằng phép thử bên dưới trước khi chuyển desired time thành vector feed. |
| PVT có common timebase | Phương án thay thế khi cần timing tường minh. Manual có table và multi-axis start; còn phải kiểm tra interpolation/overshoot/synchronization, không coi là backend đã nghiệm thu. |

Giữ scale C là pulse/degree ở cấu hình chính. Không liên tục đổi `equiv` theo đường kính dao để giả lập contact radius. Nếu sau này dùng tọa độ C đã scale, toàn bộ targets, limits, probe, home, telemetry và persistence phải qua cùng phép đổi đơn vị.

### 2.3 Công cụ tính offline

[validation.mjs](../tools/smc600/validation.mjs) so sánh ba **giả thuyết**, chưa khẳng định giả thuyết nào là firmware behavior:

- `joint_units`: norm số của cả bốn thành phần q; đây là metric điều khiển hỗn hợp, không phải chiều dài vật lý mm.
- `xyz_leader`: norm XYZ; chưa định nghĩa cách xử lý C-only, do đó công cụ reject việc suy feed C-only từ metric có chiều dài 0.
- `pulse_space`: norm của số pulse sau nhân equiv; dùng để phát hiện giả thuyết scaling khác, không khẳng định `_unit` API hoạt động như vậy.

Với isolated rest-to-rest T profile, cấu hình tốc độ V, thời gian tăng/giảm tới V là Ta/Td:

```text
Dcrit = V*(Ta+Td)/2
L >= Dcrit: T = L/V + (Ta+Td)/2
L < Dcrit:  Vpeak = sqrt(2*L*V/(Ta+Td))
            T = Vpeak*(Ta+Td)/V
```

Không lấy `T=L/V` khi có tăng/giảm tốc. Hàm `vectorFeedForDuration` giải ngược cả trapezoidal và triangular cases. Với `dq_i/dl = delta_i/L`, `limitVectorFeed` chặn V theo:

```text
V <= vmax_i / abs(dq_i/dl)
V <= amax_i*Ta / abs(dq_i/dl)
V <= dmax_i*Td / abs(dq_i/dl)
V <= pulseHz_i / (equiv_i*abs(dq_i/dl))
```

Đầu vào giới hạn trục dùng mm/s, degree/s và đơn vị gia tốc tương ứng. Trục không chuyển động không tham gia phép chia. Sau khi giảm V phải tính lại T. Các công thức này áp dụng line/T riêng lẻ; không chứng minh giới hạn jerk/corner hay timing của continuous lookahead.

### 2.4 Phép thử phân biệt metric

Bảng sau là **known-answer toán học**, không phải tọa độ/feed được phép chạy trên máy đã lắp. Các số V=1, Ta=Td=0,1 s chỉ dùng minh họa, S profile tắt, không blending/lookahead, không spindle/probe. Chọn biên độ thực tế phù hợp bench và tính lại bằng tool.

| Case | Delta [mm, mm, mm, degree] | T nếu joint metric | T nếu XYZ leader |
|---|---|---:|---:|
| F01 | [3,4,0,0] | 5,1 s | 5,1 s |
| F02 | [3,4,0,12] | 13,1 s | 5,1 s |
| F03 | [0,0,0,12] | 12,1 s | Chưa xác định; không suy ra thời gian 0. |

F01 đơn độc không phân biệt được hai cách. F02 là case phân biệt chính. Phải ghi commanded/encoder velocity, TICKS quanh lệnh và quanh phát hiện group done; ghi polling period và start/stop latency. TICKS là timestamp quan sát, không phải timestamp phần cứng của pulse đầu/cuối.

F04 kiểm tra sensitivity với **cùng chuyển động vật lý**: trên bench độc lập, đổi C-unit từ degree sang revolution, đồng thời `delta_C_rev=delta_C_deg/360` và `equiv_rev=360*equiv_deg`. Không chỉ đổi equiv rồi giữ nguyên target vì như vậy đã đổi chuyển động vật lý. Với delta F02, norm joint mới là 5,00011110987657, thời gian lý tưởng 5,10011110987657 s; norm pulse không đổi. Khôi phục/cross-check cấu hình trước test khác, không đổi scale trong job đang hoạt động.

Thực hiện các lượt lặp để đo sai số thời gian/độ lặp, so sánh cả bộ case cùng uncertainty. Chỉ nhận metric khi một giả thuyết phù hợp toàn bộ dữ liệu trong error band và các giả thuyết khác bị loại. Nếu nhiều mô hình cùng phù hợp hoặc có axis clamp/chưa biết trạng thái planner, kết quả vẫn UNRESOLVED. Chạy cùng phép thử cho single-line và continuous mode 1; không suy rộng mode này sang mode khác.

F05 kiểm tra từng giới hạn axis và pulse trên bench ở miền đã biết, đọc lại effective settings; chưa mặc định controller dùng single-axis profile limit để chặn interpolated axis. Kết quả offline chỉ chặn input theo mô hình của project.

## 3. Chọn API latch đúng, dùng single-shot trước

### 3.1 Profile không được suy từ SMC604 hay SMC606

Cả hai model cần xác minh firmware/runtime riêng. SDK exports xác nhận tên hàm trên host, không xác nhận BASIC parser hoặc FPGA đang hỗ trợ nó.

| Thuộc tính | `legacy_axis` | `channel_20170308` |
|---|---|---|
| Chọn capture | Theo axis | Chọn latch channel và axis riêng. |
| Single-shot | 0 | 0 |
| Continuous | **2** | **1** |
| Edge | 0 falling, 1 rising | 0 falling, 1 rising, 2 both theo source/header. |
| Position source | 0 commanded, 1 encoder | 0 commanded, 1 encoder. |
| Filter | Reserved: dùng 0 | Source ghi reserved; dùng 0 cho đến khi có xác nhận riêng. |

Đề xuất ban đầu: **single-shot**, một trục tuyến tính đo, các trục còn lại đứng yên. Ưu tiên họ mới nếu BASIC/firmware đúng model đã compile, readback và thử thành công vì hàm đọc có return code tách khỏi output. Nếu không hỗ trợ, dùng profile cũ được xác minh; không tự chuyển profile khi đang dò.

`latchProfile` trong tool chỉ dịch enum và trả `runtimeVerified:false`. Nó reject family `auto` hoặc tên model, không có suy luận ngầm 604→cũ/606→mới.

### 3.2 Đối chiếu lời gọi BASIC

Các dòng dưới là **mapping tham số để review**, không phải chương trình probe có thể nạp chạy. Tên họ mới lấy từ example, không tự sáng tác tên hàm readback BASIC chưa có bằng chứng.

| Bước | Legacy BASIC theo B1 | New BASIC theo example |
|---|---|---|
| Chọn edge/mode | `SMCSetLtcMode(axis,edge,0,0)`; rồi `SMCSetLatchMode(axis,0,source,0)` | `SMCLtcSetMode(channel,0,edge,0)`; rồi `SMCLtcSetSource(channel,axis,source)` |
| Reset/arm | Kiểm tra rc của `SMCResetLatchFlag(axis)` | Kiểm tra rc của `SMCLtcReset(channel)` |
| Kiểm tra sự kiện | `count=SMCGetLatchFlag(axis)` | `rc=SMCLtcGetNumber(channel,axis,count)` |
| Đọc coordinate | `value=SMCGetLatchValueUnit(axis)` | `rc=SMCLtcGetValueUnit(channel,axis,value)` |

**Quan trọng:** legacy BASIC trả value trực tiếp, không có rc riêng tại lần đọc value. Không mặc định một số 0 là đọc thành công. A1 PC API cũ `smc_get_latch_value_unit(ConnectNo,axis,&value)` có status riêng; không bê chữ ký PC đó vào BASIC. Count trong single-shot chỉ được chấp nhận theo trạng thái đã đo 0→1 của cycle đang arm, không nhận dữ liệu cũ hoặc coi mọi số dương là success.

Đối với readback: B1 có legacy `SMCGetLtcMode/SMCGetLatchMode`; header/exports có `smc_ltc_get_mode/get_source` ở PC API mới. Phải kiểm tra function help/parser trước khi dùng tên readback BASIC tương ứng. Không kết nối hoặc gọi API trong đợt này.

### 3.3 Pin và dừng theo input

H1 PDF 58: IN20/LTC0→axis0, IN21/LTC1→axis1, IN22/LTC2→axis2, IN23/LTC3→axis3-5. Với 604 chỉ dùng trục 0-3; ý nghĩa chia sẻ LTC3 và mapping mới còn cần thử. Không đưa bảng family này thành pinout đúng mọi hardware revision.

Nguồn có `SMCSetIoDstpMode` và example map `SMCSetAxisIOMap(axis,4,6,input,filter)`. B1 tr.250 còn đánh dấu map function 4 reserved, nên cần xác nhận readback và stimulus thực tế. Chọn cùng sự kiện setter cho latch và DSTP chỉ sau khi đường tín hiệu/mức điện được xác minh. Có thể cần mapping nội bộ hoặc wiring phù hợp; không đoán pin/điện áp từ tên hàm.

B1 tr.248 có stop reason 3 mang tên LTC external trigger stop. Tên enum này chưa mô tả cấu hình để bật hành vi đó; **không suy ra mọi latch tự dừng**. H1 nói continuous latch interval >10 ms trong khi B1/A1 ghi >1 ms: single-shot tránh phụ thuộc tốc độ scan chưa được kiểm chứng.

### 3.4 Protocol nghiệm thu một lần đo

1. Xác định probe axis/direction/frame, input nhả, mọi axis không đo đứng yên, reference/calibration/setup đúng. Setter đi cùng Z phải có transform tương ứng.
2. Xác minh source/edge/profile và reset; count phải về trạng thái chưa trigger. Gắn cycle ID mới, bỏ record cũ.
3. Arm latch và stop path đã thử; dò trong travel/time bounds theo cảm biến/cơ khí. Chưa gán feed/travel từ demo.
4. Nhận đúng một trigger của cycle này; đọc rc/count/value theo profile; kiểm tra source, input state và stop reason phù hợp phép thử đã xác nhận. `value=0` hợp lệ nếu toàn bộ record hợp lệ.
5. Chờ trạng thái dừng được xác nhận; tách trigger coordinate và final stop coordinate. Đo overtravel/deflection thực tế so với giới hạn cảm biến; commanded delta không tự là overtravel cơ khí thật.
6. Retract theo đường đã xác nhận, kiểm tra input nhả, chạm tinh và kiểm tra repeatability; chỉ lúc đó xuất datum valid.

Record cần: model/hardware/firmware/SDK/profile, cycle/setup/calibration IDs, axis/channel/input/source/edge, scale, count trước/sau, read return status nếu API có, trigger value, final stop value, TICKS quan sát, stop reason, input release và độ lặp/overtravel đo được. Không tự lưu timestamp quan sát polling thành timestamp trigger phần cứng.

Các lỗi phải thử riêng: missing trigger, stuck input, stale count, sai edge/source, đọc lỗi, chạm rồi không dừng đúng, input không nhả, mất reference. Lỗi không được đổi thành datum 0. Chưa triển khai auto C scan vì latch chưa giải được contact observability của flute.

## 4. Demo đã sửa và ranh giới sử dụng

Đọc [README của hai bản review](../examples/smc600/README.md) trước khi xem source. Vendor originals được giữ nguyên và có hash trong evidence.

- [hmi_line_review.bas](../examples/smc600/hmi_line_review.bas): explicit `SMCSetVectorProfileUnit(...,Tacc,Tdec,...)`, các trục/group tường minh, snapshot payload với sequence/ack, reject start khi bận, states RUNNING/STOPPING/STOPPED/FAULT riêng, đọc stop reasons, timeout, bỏ command zero counters. `.mtp` gốc **chưa sửa**, không tương thích protocol mới.
- [conti_lookahead_review.bas](../examples/smc600/conti_lookahead_review.bas): bỏ tự bật servo/tắt ALM/ghi equiv; mode 1 không gọi S-profile; prefill trước start, kiểm tra return code/space/state/stop reason, timeout; close không được xem là done. Feed/geometry config mặc định 0 để yêu cầu cấu hình bench rõ ràng.

Cả hai có `ReviewOnly=1`, kết thúc trước thao tác máy. Đây không phải safety controller và không thay E-stop/drive protection. Chưa được compile trong SMCBasicStudio, chưa có runtime test trên firmware. Trạng thái normal stop trong demo không chứng minh accuracy, encoder following hay facet đạt chất lượng; HMI read-only position vẫn là commanded position.

## 5. Xác minh đã thực hiện và phần còn lại

Đã chạy 16 tests tính toán/enum và 4 static checks của BASIC reference copies. Static checks chỉ tìm các invariant đã nêu; không phải BASIC interpreter, không mô phỏng firmware. Cả bộ 20 kiểm tra đạt ở lần chạy trước khi chốt tài liệu; lệnh chạy lại:

```powershell
& 'C:\Program Files\nodejs\node.exe' --test tools/smc600/validation.test.mjs tools/smc600/review-samples.test.mjs
& 'C:\Program Files\nodejs\node.exe' tools/smc600/validation.mjs
```

Chưa thay backend application Python/C++ legacy, chưa nạp DLL, chưa mở HMI editor hoặc kết nối controller. Runtime Python không có trong môi trường này; Node validation không được mô tả như kết quả pytest/build của application.

Việc cần phần cứng/IDE tiếp theo: đọc identity đúng một model → compile kiểm tra function support trong trạng thái đã khóa motion → xác minh HMI word order/ack không motion → motor bench xác định feed → latch/DSTP stimulus và overtravel trên chuẩn → mới tích hợp cycle vào application. Không chọn metric/profile bằng suy đoán để bỏ qua các bước đó.
