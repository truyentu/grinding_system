# Project status

Cập nhật: 2026-11-08.

## Công việc hiện tại

Người dùng yêu cầu tiếp tục **mô tả workflow thực tế các chu trình mài** cho máy tự chế theo MR-AE20, dùng **SMC604-BAS (4 axis) hoặc SMC606-BAS (6 axis) + HMI**. Đã lưu [workflow vận hành chi tiết](workflow-custom-grinder-smc604-606-2026-11-08.md): thao tác operator, căn C manual, probe đầu dao, tạo job, facet/pass/flute, retract/index và phục hồi. Đây là mô tả đề xuất; chưa triển khai chương trình mài/probe hoặc nghiệm thu phần cứng. Phần feed/latch/demo offline trước đó đã có [spec và phép thử bench](spec-smc604-606-feed-latch-bench-2026-11-08.md). Model cuối/firmware còn cần xác minh; chưa đổi backend application hoặc thực hiện motion.

## Kết quả và quyết định hiện hành

- [Specification MR-AE20](spec-meiri-mr-ae20.md) là tài liệu tham chiếu cơ khí, HMI và sổ bằng chứng U1–U5/V1–V2.
- Topology theo ảnh: XY mang workhead/dao C; Z mang cụm đầu đá. C quay quanh đường tâm dao; không tự đồng nhất với phép quay quanh machine Z.
- Ảnh HMI thật cho thấy nhãn MCGS; chưa biết model motion controller, drives, protocol hoặc khả năng G-code.
- Setter nằm trên/gần đầu đá trong hình; điểm gá và việc đi theo Z cần xác minh. Không tiếp tục mặc định probe cố định trên bệ.
- Profile đá/vùng abrasive chưa rõ. Hai station 1A1/12V9, trục A và Mach trong source vẫn là assumption legacy.
- Giữ phạm vi project Phase 1: flat end mill 2/3/4 flute, end-face primary/secondary clearance. Chưa xác thực hình học hoặc công nghệ trên MR-AE20.
- Đã bổ sung đầy đủ thông số tiêu chuẩn và tùy chọn từ hai bảng U4/U5: Ø4–20 mm, dài 60–140 mm, ER32, điện áp/spindle, năng suất theo ca, tuổi thọ ví dụ, khối lượng và kích thước đóng gói. Các chương trình mở rộng vẫn là tùy chọn hãng, chưa phải tính năng project đã triển khai.
- Tùy chọn bốn lưỡi chia góc không đều cần danh sách góc C riêng từng lưỡi; không mặc định chia đều 90°. Chưa xác nhận giao diện nhập/đo các góc này.
- Đã lập bản đồ nội dung năm PDF theo trang/chương trong báo cáo vận hành/điều khiển: có hình học mài, IK, smoothing và post, chưa có bộ điều khiển OEM MR-AE20 hoàn chỉnh.
- Tìm được Fan et al. 2024 về end-edge repair bằng irregular wheel: mới xác nhận metadata/highlights/abstract qua search index và trang tác giả; chưa có full text local. Patent Soochow CN113043082B có mô tả triển khai motion nhưng topology khác target; chưa coi là máy hoặc firmware MEIRI.
- Phạm vi được người dùng xác nhận: máy tự chế theo cơ khí tham chiếu, không yêu cầu tái tạo firmware MEIRI. Thông số sản phẩm hãng là tham chiếu, chưa phải kết quả nghiệm thu máy tự chế.
- [Đề xuất workflow/probe](proposal-custom-grinder-workflow-probing-2026-11-08.md) đã điều chỉnh theo hướng người dùng: HMI nhập recipe, SMC600-BAS thực thi cycle/nội suy/probe, PC phục vụ engineering/hình học/preview khi cần. Có cơ sở tài liệu cho standalone BASIC; chưa chốt model/firmware hoặc phê duyệt implementation.
- Đối dao được tách thành datum đầu dao và góc từng lưỡi C; đề xuất phát triển tuyến tính trước, tự tìm C sau khi kiểm chứng mô hình tiếp xúc. Source probe hiện tại còn giả định legacy và chưa có hợp đồng đo hợp lệ để chạy máy.
- Workflow bản đầu được mô tả cụ thể: reference → recipe/gá → căn C manual → probe đầu dao → kiểm tra job → mài từng lưỡi → retract đủ khoảng hở rồi index → kiểm tra/tháo. Mặt đầu đích dùng chung cho các cạnh cắt; thứ tự facet và việc giữ/liên động C phụ thuộc contact model. Dao mới phải lấy lại datum dù dùng cùng recipe.
- Bộ local gồm hardware V1.0 (2015), BASIC/API V1.5 (2017), SMCBasicStudio, teaching system, catalog và SDK folder SMC608/20210514. DLL 32/64 bit có FileVersion 2.0.1.2, chỉ kiểm tra metadata. Hardware manual liệt kê SMC604/604A/606; chưa có hardware manual riêng SMC608.
- Đã xác nhận trên tài liệu/example: bốn trục XYZU có thể làm cơ sở ánh xạ XYZ+C; continuous buffer/lookahead; latch commanded/encoder; DSTP input stop; shared Modbus registers với HMI. Feed phối hợp mm/độ, latch/stop wiring và behavior theo firmware còn phải thử.
- Không trộn hai họ latch: BASIC/API cũ dùng continuous mode 2; example `SMCLtc*`/header mới ghi mode 1. Hardware/API cũng khác nhau về khoảng thời gian continuous latch. Lookahead mode 1 theo manual chỉ T profile; không mặc định có S profile cùng mode.
- HMI examples có `.mtp`; teaching manual nêu Weintek/Weinview, không phải bằng chứng project MCGS. Bộ teaching là generic motion/G-code UI, chưa có template mài dao. Static review thấy một số demo tắt ALM, bật servo/reset position trực tiếp và comment accel-time không khớp VACC/VDEC.
- Quy ước mới: XYZ mm, C degree đã unwrap; desired segment time và controller vector feed tách riêng. [Tool offline](../tools/smc600/validation.mjs) có T-profile forward/inverse, caps velocity/accel/decel/pulse theo trục và enum latch. Không tự chọn feed metric khi chưa bench; không dùng norm q hỗn hợp như chiều dài vật lý mm.
- [PE export evidence](evidence/smc600-sdk-exports.json): đọc tĩnh DLL x86/x64, mỗi file có 1.014 named exports, đủ 21 symbol đã kiểm tra; giữ hash bốn vendor BASIC originals. Chưa load SDK hoặc chứng nhận runtime của controller từ exports.
- [Hai BASIC review copies](../examples/smc600/README.md) mặc định `ReviewOnly=1`. Bản HMI dùng explicit time-profile API, sequence/ack và stopped/fault states; bản lookahead bỏ bypass ALM/enable/scale và S-profile ở mode 1, prefill/kiểm tra lỗi. `.mtp` gốc chưa sửa, không tương thích protocol HMI mới.
- Đã chạy 16 tests toán học/enum và 4 static source checks, tất cả đạt. BASIC chưa compile bằng SMCBasicStudio; đây không phải kết quả runtime hoặc test suite application Python/C++.
- Lần xác minh feed/latch/demo: 108 local links/anchors trong 12 Markdown không lỗi; hai DLL và bốn vendor BASIC originals giữ nguyên SHA-256; hai BASIC review copies không có lỗi balance block trong kiểm tra tĩnh, mọi tên SMC function dùng được đối chiếu B1.
- Xác minh tài liệu workflow: 4 Markdown được cập nhật có 47 local links/anchors hợp lệ, đọc UTF-8 nghiêm ngặt và code fences cân bằng. Chỉ thay tài liệu; không compile BASIC, chạy application hoặc thử phần cứng trong lượt này.
- [Sổ bench](evidence/smc604-606-bench-status.json) giữ `feed_metric=UNVERIFIED`, `latch_family=UNVERIFIED`, các case F01-F05/L01-L02/H01/C01 là `NOT_RUN`. Single-shot được chọn làm hướng probing đầu tiên; không tự fallback API giữa phép đo.

## Tài liệu liên quan

- [Plan hiện hành v1.1](plans/2026-02-01-grinding-control-system-design.md)
- [Nghiên cứu recipe/HMI/controller](research-chinese-parametric-tool-grinders-2026-11-08.md)
- [Review paper và giới hạn áp dụng](research-paper-machine-fit-2026-11-08.md)
- [Vận hành, điều khiển và thuật toán MR-AE20](research-mr-ae20-operation-control-algorithms-2026-11-08.md)
- [Đề xuất điều khiển/workflow/probe cho máy tự chế](proposal-custom-grinder-workflow-probing-2026-11-08.md)
- [Workflow vận hành chi tiết cho SMC604/606 + HMI](workflow-custom-grinder-smc604-606-2026-11-08.md)
- [SMC600 motion, HMI và code examples](research-smc600-motion-hmi-2026-11-08.md)
- [SMC604/606 feed, latch và bench specification](spec-smc604-606-feed-latch-bench-2026-11-08.md)
- [Plan xử lý feed/latch/demo](plans/2026-11-08-smc600-feed-latch-demo-validation.md)
- [README](../README.md)

## Việc còn thiếu trước triển khai

Profile và mặt abrasive của đá; góc lắp; sơ đồ/dấu trục, pivot C và offsets đã hiệu chuẩn; điểm gá và nguyên lý setter; mã SMC600-BAS/firmware/drives/HMI cụ thể và manual tương ứng; nội dung recipe/tham số đầy đủ. Chưa audit/migration source để đáp ứng những dữ liệu này.

Ưu tiên tiếp theo: xác minh mã SMC/firmware và bộ HMI/drive, register/float mapping, nội suy XYZ+C và feed, single-shot latch kết hợp DSTP trên bench; đồng thời giải contact end-face, bố trí/hiệu chuẩn setter và khả năng quan sát góc C. Nhận dạng controller OEM MEIRI không còn là điều kiện bắt buộc. Nguồn V2 có thông số khác U4/V1; chưa trộn các phiên bản thành một cấu hình.

Không có NotebookLM notebook ID hoặc kết nối NotebookLM/Tavily/Deep Research chuyên dụng được cấu hình trong phiên nghiên cứu. Nguồn đã dùng: PDF local, trang chính hãng và ảnh người dùng. Không khôi phục kết nối/credentials cũ.
