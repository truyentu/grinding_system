# SMC604-BAS / SMC606-BAS reference copies

Hai file BASIC ở đây là bản đã sửa để **review/commissioning chuẩn bị**, chưa compile bằng IDE hãng. Chúng không phải firmware máy mài hoàn chỉnh. Nguồn và phép thử nằm trong [spec feed/latch/bench](../../docs/spec-smc604-606-feed-latch-bench-2026-11-08.md).

Cả hai mặc định `ReviewOnly=1`: in thông báo và `End` trước các lời gọi SMC. Không có thao tác enable servo, disable ALM, ghi scale, home hoặc reset position. Chỉ sửa guard sau khi code, configuration, pinout, giới hạn và bench procedure đã được xác minh trên đúng firmware. Guard source này không phải chức năng bảo vệ phần cứng.

## HMI line reference

[hmi_line_review.bas](hmi_line_review.bas) thay `VACC/VDEC` bằng API có `Tacc/Tdec` tường minh, bỏ motion context legacy, thêm command/ack và phân biệt normal stop/requested stop/fault. Target vẫn là **relative displacement**, không phải absolute position.

Không dùng trực tiếp `.mtp` của hãng: nó chưa có handshake và timeout field mới. Khi sửa HMI editor, dùng protocol này:

| Vùng | Chiều | Ý nghĩa |
|---|---|---|
| REG0 | HMI→SMC | Mode 0=XY, 1=XYZ, 2=XYZ+C. |
| REG1 | HMI→SMC | Command 1=start, 2=decel stop, 3=immediate stop. Command 4 zero counters bị loại. |
| IEEE20/22/24/26 | HMI→SMC | Snapshot relative displacement X/Y/Z/C; mm/degree chỉ sau khi equiv đã được commissioning. |
| IEEE30 | HMI→SMC | Vector feed theo metric đã xác nhận, không tự là mm/s contact feed. |
| IEEE32/34 | HMI→SMC | Tacc/Tdec bằng giây. |
| IEEE36 | HMI→SMC | Job timeout bằng giây, bắt buộc >0, tối đa 3.600 s trong example. |
| REG200 | HMI→SMC | Request sequence, uint16; ghi **sau cùng** khi command/payload đã gửi xong. |
| REG201 | SMC→HMI | Processed sequence/ack; không phải motion done. |
| REG202 | SMC→HMI | 0 idle, 1 running, 2 motion stopped normally, 3 requested stop completed, 4 fault, 5 stopping. |
| REG203 | SMC→HMI | Application result: 0 accepted, 1001 busy, 1002 invalid/unstable payload, 1003 SDK error, 1004 unsupported/inactive command, 1005 timeout/tick wrap, 1006 execution fault. |
| REG204 | SMC→HMI | Protocol version 1. |
| REG207 | SMC→HMI | Native result/error, hiển thị signed 16-bit khi cần. |
| REG208 | SMC→HMI | Sequence của job start được chấp nhận; stop command ack không đổi job ID này. |
| REG209 | SMC→HMI | Stop reason bất thường gần nhất, giữ để chẩn đoán; có thể thuộc job trước. |
| REG210 | SMC→HMI | Return code của abort request gần nhất; 0 không chứng minh axes đã dừng. |
| IEEE50/52/54/56 | SMC→HMI | Commanded position của axis 0-3, không phải encoder/latch measurement. |
| BIT0 | SMC→HMI | Cả bốn axis `CheckDone=1`; không phải physical-stop sensor hoặc job success. |

HMI chỉ cho một request outstanding: gửi command/payload, commit sequence, chờ ack tương ứng rồi đọc application result. Không sửa payload một start đang outstanding; operator editing nên ở vùng local HMI, copy thành request khi bấm start. Start mới khi RUNNING/STOPPING bị reject; stop được gửi bằng request mới. Trước mỗi job mới chờ trạng thái/result của job hiện tại và khớp REG208.

Controller snapshot payload rồi kiểm tra lại sequence; cơ chế này phụ thuộc HMI tuân thủ một outstanding request, không tự chống một writer khác sửa float giữa hai word. Địa chỉ base, float word order, multi-register reads và reconnect/boot behavior vẫn phải kiểm chứng. Startup lấy sequence đang có làm ack để không chạy lại start cũ; HMI reconnect phải đọc lại protocol/state và chỉ gửi request mới sau thao tác operator.

Source chỉ kiểm tra miền số rộng, không có calibrated axis travel/velocity/collision limits. JobState=2 chỉ là kết quả demo motion theo status/reason; không chứng minh đã đạt target tolerance, INP/feedback hoặc chất lượng mài. Chưa có watchdog mất HMI, probe cycle, spindle sequencing hoặc phục hồi máy; các chức năng đó thuộc thiết kế production tiếp theo.

## Continuous lookahead reference

[conti_lookahead_review.bas](conti_lookahead_review.bas) giữ bài XY line/arc/line của demo để kiểm tra API, không giả lập mài dao. Feed/Tacc/PathError/LookaheadAcc/geometry/timeout mặc định 0, nên vẫn thoát nếu chưa cấu hình dù guard đã được thay. Không dùng số vendor demo làm thông số máy thật.

Nó prefill trước start theo diễn giải manual, không gọi S-profile trong mode 1, kiểm tra remaining space và return codes. Sau close vẫn chờ normal list state, group/axes stopped và stop reason 0. Nếu close/state behavior khác trên firmware, phép thử thất bại và cần nghiên cứu lại, không bỏ check để ép PASS. Error label gửi abort request và in rc; chưa xác nhận dừng cơ khí từ dòng in đó.

## Verification

```powershell
& 'C:\Program Files\nodejs\node.exe' --test tools/smc600/validation.test.mjs tools/smc600/review-samples.test.mjs
```

Đây là 16 tests toán học/enum và 4 static checks cho source, không chạy code BASIC. Vendor originals trong `smc606 docs` được giữ nguyên; [evidence](../../docs/evidence/smc600-sdk-exports.json) lưu hash để kiểm tra lại.
