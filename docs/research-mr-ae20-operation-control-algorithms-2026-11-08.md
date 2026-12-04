# MR-AE20: nguyên lý hoạt động, điều khiển và mức bao phủ của paper

Ngày nghiên cứu: 2026-11-08. Phạm vi: đối chiếu năm PDF local, Markdown hiện hành, ảnh U1–U5 và nguồn sơ cấp bổ sung. Đây là nghiên cứu tài liệu; chưa có manual/service program hoặc xác minh chu trình trên máy.

## 1. Trả lời trực tiếp

**Có tài liệu về thuật toán mài và xử lý quỹ đạo. Chưa có tài liệu đủ để tái tạo toàn bộ bộ điều khiển MR-AE20.**

Trong workspace, năm PDF gốc nằm ở `Research_grinding_doc/`; `docs/` chứa design và các báo cáo Markdown. Hai PDF mang tên Kinematics Research/Post-Processor Development là báo cáo tổng hợp, chưa xác định được DOI/xuất bản riêng. Ba PDF còn lại là bài nghiên cứu hoặc preprint.

Các nội dung hiện có tập trung vào hình học tạo bề mặt, tìm vị trí/hướng đá, kinematics và post-processing. Không có specification OEM về MCGS register map, protocol, state machine, probe latch, homing hoặc servo tuning cho MR-AE20.

## 2. Từng PDF nói gì và dùng được đến đâu?

Số trang tính từ đầu file PDF, gồm bìa preprint. Đã đối chiếu text trích xuất theo trang và review trước; công thức/font đồ họa còn thiếu ký hiệu, chưa phải audit toán học toàn bộ PDF.

| ID / tài liệu local | Phần thuật toán/điều khiển tìm thấy | Vị trí để đọc | Khả năng dùng cho MR-AE20 |
|---|---|---|---|
| [S1: 4-Axis CNC Grinder Kinematics Research](<../Research_grinding_doc/4-Axis CNC Grinder Kinematics Research.pdf>) | Envelope, slicing, tìm offsets bằng tối ưu, IK, spline và xuất NC/G93; có pseudocode Python/C++. | PDF tr. 3–7: mô hình/tối ưu; tr. 8–9: IK; tr. 10–13: post và pseudocode. | Checklist nghiên cứu CAM/quỹ đạo. Mapping trục giả định khác ảnh máy; chưa chứng minh bù Y thay được trục nghiêng hoặc đạt dung sai đã nêu. Không phải source controller hoàn chỉnh. |
| [S2: 4-Axis CNC Post-Processor Development](<../Research_grinding_doc/4-Axis CNC Post-Processor Development.pdf>) | Akima/NURBS, adaptive resampling/chord error, effective radius, G93, bù sai số hình học và pipeline xử lý điểm đường chạy. | PDF tr. 3–8: smoothing/resampling; tr. 8–11: feed/post; tr. 11–13: calibration/workflow. | Gần phần trajectory planning hơn điều khiển máy OEM. Không cung cấp cycle mài mặt đầu hoặc HMI/PLC program cho MR-AE20. |
| [S3: Yang et al. 2020 — conical flank](<../Research_grinding_doc/A novel approach to wheel path generation for 4-axis CNC flank grinding of conical end-mills.pdf>) | Mô hình flank dao côn, chia tiết diện, giải wheel pose và ràng buộc tránh cắt lẹm/interference. | PDF tr. 6–9: kinematics/giải hình học; tr. 12–14: procedure, simulation, kết luận. | “4-axis” ở đây gồm hai tịnh tiến + hai quay tương đối, có góc nghiêng đá thay đổi. Khác ba tịnh tiến + quay dao của target; nguyên công cũng khác end-face Phase 1. |
| [S4: Wang et al. — taper/adaptive cross-section preprint](<../Research_grinding_doc/A novel wheel path generation approach for grinding taper end-mills subject to adaptive crosssection.pdf>) | Flute dao côn, discretization, PSO, sensitivity enhancement và cubic regression smoothing. | PDF tr. 7: kinematics; tr. 10–19: thuật toán; tr. 25–26: thử nghiệm WALTER. | Mô hình 5-axis; không phải chương trình điều khiển MR-AE20. Có thử nghiệm nhưng trên WALTER HELITRONIC POWER, không chuyển trực tiếp thông số/path sang target. |
| [S5: Fang et al. 2020 — CNC flute grinding](<../Research_grinding_doc/An Accurate and Efficient Approach to Calculating the Wheel Location and Orientation for CNC Flute-Grinding.pdf>) | Chiếu đá conical và phôi sang ellipse/circle; giới hạn tìm kiếm và cải tiến GA/PSO để giải vị trí/hướng đá. | PDF tr. 3–4: wheel/kinematics; tr. 6–8: projection/optimization; tr. 9–12: simulation/kết luận. | Nền tảng tốt cho inverse flute geometry. Không giải trực tiếp primary/secondary end-face với profile đá MR-AE20 chưa xác định; kết luận để dynamics, post và grinding speed cho thực nghiệm sau. |

Chi tiết DOI, chất lượng bằng chứng và các điểm sai/quá mức đã ghi ở [review paper](research-paper-machine-fit-2026-11-08.md). S3/S5 chủ yếu kiểm chứng bằng simulation; không dùng từ “CNC control” trong bài làm bằng chứng đã có tích hợp PLC/servo thực tế.

### 2.1 Những điều không nên lấy nguyên từ S1/S2

- S1 chưa chứng minh mọi hình học thiếu trục nghiêng đều có thể được sửa bằng một offset Y. Cần giải lại theo profile đá và chuỗi cơ khí thật.
- Akima tiêu chuẩn là C1, không tự bảo đảm C2, gia tốc/jerk liên tục theo thời gian hoặc hết rung. Xác nhận lại bằng [SciPy documentation](https://docs.scipy.org/doc/scipy/reference/generated/scipy.interpolate.Akima1DInterpolator.html).
- G93 là một cách biểu diễn thời gian block ở backend NC thích hợp; chưa có bằng chứng MR-AE20 sử dụng nó. Không suy ra G93 tự giữ material removal rate hoặc bắt buộc cho mọi chu trình bốn trục.
- Đường hình học mượt vẫn phải được gán thời gian, xét giới hạn từng trục và kiểm tra swept volume. Đổi post-processor không sửa được một contact model không phù hợp.

## 3. Nguồn mới sát bài toán end-face và motion hơn

### 3.1 Công bố chính hãng MEIRI về AE20

[Tin hãng ngày 2025-08-20](https://www.zjmrjx.com/news/home/1030.html) mô tả motion controller có thuật toán làm mượt, đồng thời so sánh với giải pháp PLC phổ biến. Không nêu model, thuật toán, bus, SDK hoặc parser NC.

Tin gọi đá là diamond; profile/bond/grit vẫn thiếu. Tin giới hạn dao 2/3 lưỡi đến Ø14, trong khi U4/V1 ghi 2/3/4 lưỡi Ø4–20 mm. Giữ khác biệt riêng, chưa sửa bảng chuẩn. Đây là thông tin sản phẩm, chưa phải manual/benchmark.

Hệ quả: có thêm bằng chứng hãng đặt chức năng lập chuyển động trong motion controller. Chưa thể kết luận controller thuộc hãng nào, dùng PLC hay CNC kernel ở lớp nào, hoặc bên trong có G-code. Những nhãn như PSO, Akima, NURBS, S-curve chưa được xác nhận cho firmware MEIRI.

### 3.2 Paper mới cần ưu tiên: Fan et al. 2024

**A new end edge repairing method for flat end mills on a four-axis machine tool using an irregular grinding wheel.** Journal of Manufacturing Processes 112, 313–328. DOI: [10.1016/j.jmapro.2024.01.022](https://doi.org/10.1016/j.jmapro.2024.01.022).

Metadata/highlights/abstract của [publisher](https://www.sciencedirect.com/science/article/pii/S152661252400032X) nêu đá composite và tính path cho flank, rake face, chip groove ở đầu dao. [Trang tác giả Soochow University](https://web.suda.edu.cn/chfan/) xác nhận bài này.

**Đánh giá:** sát nguyên công Phase 1 hơn các paper flute/taper local. Cần có full text để kiểm tra topology, profile đá và phương trình. Chưa có PDF local của bài; mở publisher bị 403, chưa xác minh toàn văn hoặc liên hệ với MEIRI. “Irregular wheel” không đủ để gán shape đó cho đá MR-AE20.

### 3.3 Patent về mài mặt đầu: có mô tả triển khai điều khiển

[CN113043082B — 数控铣刀端面修磨装置及修磨方法](https://patents.google.com/patent/CN113043082B/zh), Soochow University, mô tả VB + ZDevelop + motion card, đo chiều dài/góc dao và đá có ba vùng làm việc. Xem mô tả điều khiển, bộ đo và nguyên lý chuyển động ở phần Description; Claim 1 mô tả các vùng đá.

Cấu hình có hai tịnh tiến và hai quay, khác MR-AE20 theo ảnh. Đây là đối chứng kết nối đo–chu trình–motion, chưa phải bản vẽ hoặc firmware MEIRI; cũng chưa chứng minh là setup của paper 2024.

Một patent cùng hãng MEIRI, [CN113857940A](https://patents.google.com/patent/CN113857940A/zh), có cơ cấu xoay/lật workhead khác ảnh U1. Không dùng tên chủ sở hữu để đồng nhất topology hoặc controller của patent với MR-AE20.

### 3.4 Ví dụ kỹ thuật về backend không phụ thuộc file NC

[ZMotion: phương thức lập trình](https://www.zmotionglobal.com/support_info_68.html) và [motion instructions](https://www.zmotionglobal.com/support_info_98.html) mô tả Basic/PLC/API, homing, nội suy và buffer chuyển động. Đây là ví dụ về cách hiện thực backend motion trực tiếp, chưa phải linh kiện được xác nhận của MR-AE20. Không gửi các ví dụ lệnh của nguồn này tới máy đích chưa định danh controller.

## 4. Hiểu cách máy hoạt động theo các lớp chức năng

Đây là phân tích kỹ thuật để tổ chức nghiên cứu, kết hợp topology đã biết và chức năng HMI. Chưa phải trình tự OEM đã quan sát hết.

| Lớp | Bài toán phải giải | Nguồn hiện có |
|---|---|---|
| HMI / recipe | Chọn loại dao, giá trị công nghệ, quyền chỉnh, hiển thị trạng thái | U2/U3 xác nhận trang chọn recipe và manual; chưa thấy toàn bộ form. |
| Logic chu trình | Setup, home, đối dao, đặt góc lưỡi, tiếp cận, pass, rút, đổi lưỡi và kết thúc/lỗi | Ảnh xác nhận các chức năng rời; chưa có routine hoặc log đầy đủ. Patent đối chứng có mô tả một số bước. |
| Hình học / CAM | Từ hình dao, facet, đá và datum suy ra quan hệ tiếp xúc rồi cấu hình X/Y/Z/C | S1/S3/S4/S5 là tài liệu nền; chưa có lời giải end-face đúng target. Paper 2024 là đầu mối sát hơn. |
| Trajectory / motion | Gán thời gian cho quỹ đạo, giới hạn tốc độ/gia tốc, nội suy, buffer, phối hợp I/O và dừng | S2 có ý tưởng post; tài liệu controller mẫu có cơ chế thực thi. Manual motion controller thật còn thiếu. |
| Drives và cảm biến | Theo dõi vị trí, tín hiệu đo, lỗi drive và hiệu chuẩn thực tế | Chưa có nhãn drives, wiring hoặc cấu hình OEM. Bộ PDF không thay thế tài liệu này. |

```mermaid
flowchart TD
    H[HMI và recipe] --> C[Logic chu trình]
    C --> G[Contact geometry và kinematics]
    G --> Q[Quỹ đạo hình học X Y Z C]
    Q --> T[Gán thời gian và nội suy trong motion backend]
    T --> D[Drives và cơ cấu máy]
    S[Setter và trạng thái máy] --> C
    S --> T
```

Luồng tiếp cận, mài, rút và index cần logic tuần tự; hình dạng facet cần mô hình hình học; chạy mượt cần trajectory theo thời gian. Một file recipe không tự chứa đủ cả ba phần. Tương tự, có công thức wheel pose không có nghĩa đã biết cách bắt tín hiệu setter hoặc trao đổi dữ liệu với HMI MCGS.

### 4.1 Diễn giải theo cơ khí MR-AE20

Theo [specification](spec-meiri-mr-ae20.md), XY mang dao/workhead C; Z mang đầu đá. Vì vậy đường mài là chuyển động **tương đối** của hai nhánh, không phải ba tọa độ wheel-center có thể xuất thẳng sang X/Y/Z.

Về mô hình, quỹ đạo hình học là `q(s) = [X(s), Y(s), Z(s), C(s)]`; motion cần chọn tiến triển `s(t)` để có `q(t)` trong giới hạn từng trục. Đây là ký hiệu phân tích, không khẳng định firmware OEM có đúng cấu trúc dữ liệu này.

Có hai cách dùng C cần phân biệt: đặt góc lưỡi trước lượt mài, và liên động C trong lúc tạo bề mặt. Hiện chỉ biết máy có quay dao/tự đổi lưỡi; chưa xác minh mọi đoạn mài giữ hay liên động C. Với tùy chọn unequal pitch, cần danh sách góc lưỡi theo datum thay cho mặc định `360/N`.

### 4.2 Các facet cần nghiên cứu riêng

- Primary/secondary end relief và land width: xác định mặt abrasive nào tiếp xúc, normal facet, dish và vùng còn lại sau sweep.
- Rake face/gash/chip groove: là nguyên công khác relief; không tự bổ sung vào scope chỉ vì patent hoặc paper mới hỗ trợ.
- Corner radius/ball nose/drill: có trong danh mục tùy chọn hãng, nhưng cần contact model và cycle riêng; chưa có chứng minh dùng chung đường chạy của flat end mill.

## 5. Thứ tự nghiên cứu tiếp theo cho project

Đây là ưu tiên nghiên cứu, chưa phải quyết định implementation hoặc backend mới.

1. **Contact geometry end-face:** lấy full text hợp lệ của Fan 2024 nếu có; đối chiếu profile đá thật, khả năng chỉnh góc và topology. Mục tiêu là xác định cách tạo đúng primary/secondary facet, không khởi đầu bằng PSO cho flute dao côn.
2. **Chu trình thực tế:** cần một lượt quan sát đầy đủ từ setup đến kết thúc, kèm trang tham số và trạng thái đối dao. Ghi biến nào operator nhập, biến nào được đo, đoạn nào C liên động và thứ tự rút/index.
3. **Controller backend:** xác định model/firmware, interface, kiểu drive, nội suy, buffer, homing, latch và dừng. Sau đó mới chọn motion API hay NC post.
4. **Calibration và kiểm chứng:** dựng frame/pivot/offsets, setter datum, profile đá; mô phỏng contact/swept volume trước khi xác minh cycle trên phần cứng.

Tài liệu cần tìm cho việc (2)–(3) là operation/service manual, controller programming manual, wiring hoặc chương trình mẫu đúng máy. Paper tối ưu hình học không thay thế các nguồn đó.

## 6. Phạm vi đã kiểm tra và giới hạn

- Kiểm kê đủ năm PDF local; đọc lại các trang/chương liên quan từ text cache, đối chiếu [review trước](research-paper-machine-fit-2026-11-08.md). Chưa kiểm tra lại toàn bộ phương trình bằng render hoặc tái tạo số.
- Tra cứu bằng thuật ngữ Trung/Anh về MR-AE20, vận hành, controller, end-edge repair và patent; dùng nguồn hãng, publisher, tác giả/đại học và patent gốc. Không dùng các trang bán hàng tổng hợp để nhận dạng controller.
- Đã mở trang [video của hãng](https://www.zjmrjx.com/tech/video/); chưa có manual/video MR-AE20 đủ nội dung để xác lập toàn bộ trình tự. Chưa xem một chu kỳ thực tế đầy đủ.
- Bài Fan 2024 mới xác nhận metadata và phần nội dung được search index công khai; chưa tải/đọc full text. Không tuyên bố đã xác thực thuật toán của bài trên MR-AE20.
- Không có NotebookLM/Tavily/Deep Research chuyên dụng được cấu hình; dùng web và file local. Không sửa source/config hoặc gửi lệnh motion trong đợt nghiên cứu này.
