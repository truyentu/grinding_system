# SMC604/606-BAS feed, latch và demo validation

Ngày: 2026-11-08. Người dùng chọn phạm vi SMC604-BAS hoặc SMC606-BAS và giao tiếp tục các mục 2/3/4 của review: feed mm/độ, API latch, sửa demo. Thực hiện trực tiếp trong phiên, không phân công agent.

**Goal:** giải quyết phần nghiên cứu và chuẩn bị kiểm chứng bằng artefacts chạy offline; sửa các lỗi demo đã có bằng chứng. Chưa thể chứng nhận behavior firmware khi không có controller kết nối.

**Architecture:** XYZ mm, C degree ở biên project. Công cụ offline so sánh các giả thuyết metric/time và giới hạn động học; không kết nối SDK/network. Hai họ latch là profile được chọn tường minh sau kiểm chứng firmware, không tự suy ra từ số trục. Demo BASIC được sửa trên bản copy và mặc định kết thúc trước phần thao tác máy.

**Tech stack:** Node.js built-in test/assert/fs (runtime hiện có), JSON evidence, BASIC reference copies; application Python/C++ legacy chưa thay backend. Node được dùng cho validation vì Python không có trong môi trường hiện tại.

## Trình tự và acceptance

- [x] Đối chiếu B1/A1 về units, profile T/time, các lệnh latch/stop; không lấy API nền tảng khác.
- [x] Đọc PE export tables của hai DLL bằng file bytes, không load DLL: kiểm tra symbol của hai họ latch và PVT có thực sự được export; lưu SHA-256/architecture/symbol evidence vào `docs/evidence/smc600-sdk-exports.json`.
- [x] Viết `tools/smc600/validation.test.mjs` trước công cụ: known-answer feed 3-4-12, triangular profile, negative motion, scale sensitivity, axis speed/accel/pulse caps; latch single=0 ở hai họ, continuous=2/1, unsupported edge/family phải reject.
- [x] Chạy test để thấy thất bại vì chưa có implementation; bổ sung tối thiểu `tools/smc600/validation.mjs`. Công cụ chỉ tính predictions; không tự chọn firmware metric hoặc gửi lệnh.
- [x] Tạo `examples/smc600/hmi_line_review.bas` từ example 5: khóa startup mặc định; thay VACC/VDEC bằng `SMCSetVectorProfileUnit` có Tacc/Tdec tường minh; chụp payload, sequence/ack và reject start khi group bận; dùng explicit axis/group API cho stop/status; không reset position bằng command HMI. `.mtp` gốc không tương thích handshake mới, phải sửa trong HMI editor khi commissioning.
- [x] Tạo `examples/smc600/conti_lookahead_review.bas` từ small-line demo: khóa startup; bỏ bypass ALM/enable/ghi scale, bỏ S-profile trong lookahead mode 1; kiểm tra return code, prefill trước start; kiểm tra state và stop reason thay vì coi close là done. Đây là source review, chưa compile bằng IDE hãng.
- [x] Lập `docs/spec-smc604-606-feed-latch-bench-2026-11-08.md`: lựa chọn feed, profile API, phép thử discriminating metric, acceptance/record bắt buộc, thay đổi demo và giới hạn kiểm chứng. Vendor originals được hash trước/sau để kiểm tra không đổi.
- [x] Chạy tests, static review BASIC, kiểm tra links/UTF-8; cập nhật status/research/proposal/README theo model đích và kết quả thật.

Xác minh cuối phần offline: **20/20 tests**, 108 local links/anchors trong 12 Markdown không lỗi; hash hai DLL và bốn vendor BASIC originals không đổi; hai BASIC copies cân bằng block IF/FOR/WHILE và mọi tên SMC function dùng trong source đều tìm thấy trong B1. Kiểm tra tên/block không chứng minh biên dịch hoặc firmware behavior. Các mục hardware/IDE/HMI dưới đây vẫn chưa thực hiện.

## Các lựa chọn kỹ thuật

1. C chỉ index, XYZ mài: phù hợp giai đoạn đầu khi contact model chứng minh C giữ cố định tạo được facet. Không dùng để né một path bắt buộc liên động C.
2. XYZ+C line/continuous interpolation: hướng dùng sau khi metric được xác định. Chuyển desired segment time thành vector feed theo metric đã đo và giới hạn từng trục. T-profile endpoints rest được tính chính xác ở công cụ offline; continuous lookahead phải đo riêng.
3. PVT với common timebase: phương án thay thế nếu cần timing tường minh; phải kiểm tra nội suy/overshoot/synchronization và không xem là backend đã nghiệm thu.

Node tool không thực hiện contact kinematics, không tự wrap C về đường ngắn nhất và không gán một radius cố định thành wheel contact speed. Các giá trị trong test là known-answer toán học, không phải thông số chạy máy.

## Lệnh xác minh

```powershell
& 'C:\Program Files\nodejs\node.exe' --test tools/smc600/validation.test.mjs
& 'C:\Program Files\nodejs\node.exe' tools/smc600/validation.mjs
```

Hardware acceptance còn `NOT_RUN`: firmware/version, mixed-axis metric, pulse/encoder scale, latch pin/source, input stop/overtravel, compilation BASIC và HMI `.mtp` tương ứng. Không đánh dấu các mục này đạt từ static/offline tests.
