# Đề xuất điều khiển, workflow và probe cho máy mài tự chế

Ngày: 2026-11-08. **Người dùng xác nhận tự chế máy theo kết cấu MR-AE20.** Đây là đề xuất kỹ thuật để thảo luận, chưa phải thiết kế triển khai đã phê duyệt, chương trình OEM hoặc thông số chạy máy.

## 1. Hướng đề xuất

**Cập nhật theo định hướng người dùng:** dùng SMC600 series + HMI cho máy tự chế. Kết quả [review manual và example SMC600](research-smc600-motion-hmi-2026-11-08.md) hỗ trợ hướng HMI nhập recipe, BASIC trên SMC600-BAS thực thi cycle/nội suy/probe; PC phục vụ tính hình học, dựng/kiểm tra job và preview khi cần. Chưa chọn mã hàng/firmware cụ thể hoặc chốt toàn bộ solver chạy trên BASIC.

**Phạm vi controller đã thu hẹp:** SMC604-BAS (4 axis) hoặc SMC606-BAS (6 axis); cùng dùng axis 0-3 cho XYZ+C. [Spec feed/latch và bench](spec-smc604-606-feed-latch-bench-2026-11-08.md) chốt quy ước XYZ mm/C degree, tách desired time và vector feed, profile latch tường minh và single-shot ban đầu. Công cụ offline/demo review đã có; firmware/metric/latch bench còn `NOT_RUN`.

MR-AE20 là máy tham chiếu về cơ khí và trải nghiệm vận hành. Không cần xác định controller OEM của MEIRI mới thiết kế được máy tự chế.

Nền tảng paper hỗ trợ xây dựng hình học, nhưng lời giải end-face với profile đá thực và topology XY mang dao/C, Z mang đá vẫn cần kiểm chứng. Workflow/probe giải bài toán setup và datum; không tự xác nhận thuật toán tạo facet đã đúng.

### 1.1 Các phương án và hướng đang nghiên cứu

| Phương án | Điểm mạnh | Chi phí kỹ thuật/giới hạn |
|---|---|---|
| **HMI + SMC600-BAS — hướng người dùng dự định** | HMI nhập tham số; BASIC trên controller tổ chức cycle, probe, buffer và nội suy. Có thể chạy standalone khi template/hình học đủ khả năng tính hoặc đã được chuẩn bị offline. | Cần tự xây grinding recipe/cycle và hợp đồng HMI; xác minh model/firmware, feed mm/độ, latch/DSTP. Generic teaching UI chưa có thuật toán mài dao. |
| PC + SMC600 qua API, hoặc PC engineering/offline hỗ trợ BASIC | Giữ phần mềm hiện có cho solver/preview, truyền job và chẩn đoán. | Xác minh SDK/binding đúng version và phân chia quyền điều khiển; PC không nhất thiết phải thường trực khi sản xuất. |
| PC + nền tảng CNC như LinuxCNC | Dùng trajectory planner và cơ chế máy của nền tảng CNC; vẫn có thể làm giao diện recipe ở trên. | Phải tích hợp realtime I/O, probing, machine configuration và post/cycle thích hợp. NC là cách biểu diễn phía dưới; không quyết định trải nghiệm operator. |

[LinuxCNC](https://linuxcnc.org/docs/stable/html/user/user-concepts.html) và [ZMotion](https://www.zmotionglobal.com/support_info_68.html) được giữ làm đối chiếu kiến trúc từ nghiên cứu trước. API và behavior của chúng không được chuyển sang SMC600. Nguồn trực tiếp cho hướng hiện tại nằm trong báo cáo SMC600.

### 1.2 Ranh giới giữa các thành phần

| Thành phần | Trách nhiệm |
|---|---|
| HMI panel | Nhập recipe, hướng dẫn setup, gửi yêu cầu vận hành và hiển thị dữ liệu/trạng thái từ controller. |
| PC engineering / phần tính hình học | Giải contact geometry, dựng/kiểm tra template hoặc job, preview và quản lý phiên bản; vị trí thực thi cuối cùng phụ thuộc độ phức tạp solver và khả năng BASIC đã kiểm chứng. |
| Motion controller | Thực thi cycle đã nạp; homing/jog/probe, buffer/nội suy, xác nhận chuyển động hoàn tất, giới hạn trục, phản ứng với input và lỗi truyền thông. |
| Drives | Điều khiển motor theo cấu hình phản hồi đã chọn; cung cấp trạng thái/fault theo giao tiếp đã xác minh. |
| Mạch dừng/bảo vệ phần cứng | Thực hiện chức năng bảo vệ theo thiết kế máy, không phụ thuộc event loop GUI. |

PC/HMI không gửi từng tọa độ theo nhịp timer GUI để thay nội suy. Sau probing, phần tính hình học dùng datum hợp lệ để tạo/đặt path; controller kiểm tra job phù hợp setup/calibration hiện tại trước khi chạy. Với solver trên PC, máy chờ kết quả ở trạng thái đã xác định; với cycle standalone, BASIC sử dụng template/parameter snapshot đã xác nhận. Không tự tiếp tục một job cũ khi setup đã thay đổi.

## 2. Phân biệt ba nhóm dữ liệu

| Nhóm | Nội dung | Khi cập nhật |
|---|---|---|
| Calibration máy/đá/setter | Đường tâm C, frame/dấu/offsets, vị trí và mặt làm việc của đá, hình học setter, bù trigger theo điều kiện đo. | Khi lắp/hiệu chuẩn máy; sau thay đá/dressing hoặc thay đổi cơ khí liên quan. |
| Recipe | Loại dao, số lưỡi, đường kính nhập/đo, góc facet, land, lượng sửa, passes và feed trong miền đã kiểm chứng. | Theo loại dao và job; không ghi đè calibration máy. |
| Setup của dao đang gá | Vị trí đầu dao theo đường tâm dao; góc từng lưỡi quanh C; dữ liệu đo gốc, chất lượng đo và trạng thái hợp lệ. | Mỗi lần gá lại dao hoặc mất datum liên quan. |

**Home C không phải góc lưỡi dao.** Home xác lập tọa độ cơ cấu; góc lưỡi còn phụ thuộc cách dao được xoay khi kẹp trong collet. Tương tự, chiều dài dao là đại lượng theo tool axis, không mặc định bằng tọa độ machine Z.

Vị trí đầu dao chỉ là datum gia công, không nhất thiết phải quy thành chiều dài tổng thể nếu chưa biết datum phía cán. Nếu dao mẻ hoặc các lưỡi không đồng phẳng, cần kết quả theo lưỡi hoặc kiểm tra ngoài trước khi chọn lượng sửa.

Lượng sửa là quyết định công nghệ từ kiểm tra dao và recipe trong miền đã xác thực. Chỉ biết vị trí đầu dao và góc lưỡi chưa đủ để tự suy ra lượng mòn hoặc lượng vật liệu phải loại bỏ.

## 3. Workflow của một job

Đây là workflow tự thiết kế cho project, chưa phải chu trình được sao chép từ MR-AE20.

| Trạng thái | Điều kiện/chức năng | Kết quả cần có |
|---|---|---|
| Khởi tạo / reference | Kiểm tra trạng thái drives/input và reference của máy; home theo trình tự đã kiểm tra khi cần. | Tọa độ máy có ý nghĩa, chưa mặc định có tool datum. |
| Setup | Chọn recipe, xác nhận gá dao, profile đá/calibration và vùng làm việc. | Setup ID, thông số dự kiến và giới hạn dò phù hợp. |
| Đối dao | Xác định đầu dao và góc lưỡi bằng chế độ manual/automatic đã được cho phép. | Datum cùng dữ liệu đo và trạng thái valid. |
| Tạo job | Giải hình học, kiểm tra facet/land, hành trình và va chạm; preview approach/retract/index. | Path gắn với đúng recipe, setup và calibration. |
| Sẵn sàng | Controller xác nhận job hợp lệ và trạng thái spindle/cơ cấu phù hợp. | Cho phép bắt đầu chu trình. |
| Mài | Thực thi đoạn approach, passes, facet và retract đã kiểm chứng. | Tiến độ flute/pass và kết quả đoạn chạy. |
| Đổi lưỡi | Chỉ index C sau khi tới cấu hình rút đủ khoảng hở đã xác nhận. | Lưỡi kế tiếp được đặt đúng datum. |
| Kết thúc / kiểm tra | Rút về vị trí kết thúc; đo hoặc kiểm tra ngoài theo khả năng hiện có. | Báo cáo kết quả, không tự coi mọi góc/land đạt chỉ từ probe chiều dài. |
| Fault / phục hồi | Dừng theo loại lỗi; giữ hoặc vô hiệu datum tương ứng; phục hồi có điều kiện. | Không tự tiếp tục pass từ một vị trí hoặc setup không còn được biết chắc. |

Luồng bản đầu tiên: **setup → căn C bằng tay → probe đầu dao → tính/preview → approach → mài → retract → index → kiểm tra**. Căn góc sơ bộ trước giúp chạm đúng vùng trong phép đo đầu dao cuối. Khi phát triển tự tìm C, có thể cần phép chạm sơ bộ và xác nhận lại datum; thứ tự đo tự động phải được giải theo hình học setter đã chọn. Xem [workflow vận hành chi tiết](workflow-custom-grinder-smc604-606-2026-11-08.md) về thao tác operator, chuyển động, điều kiện chuyển bước và phục hồi.

### 3.1 Tổ chức chu trình mài ban đầu

Khởi đầu với một họ flat end mill bốn lưỡi chia đều và một setup đá đã xác định. Lập cycle theo mỗi lưỡi: đặt góc C, tiếp cận, thực hiện primary/secondary facet và các pass, rồi rút. Thứ tự hai facet và cách chia lượng sửa là biến công nghệ phải kiểm chứng, không lấy mặc định từ một sơ đồ minh họa.

Giữ C cố định trong đoạn mài chỉ được dùng khi contact model chứng minh tạo được facet mục tiêu. Nếu cần liên động C, bổ sung nó vào path và mô phỏng trước. Safe pose là cấu hình/đường rút của cả hai nhánh dao–đá, không mặc định chỉ nâng Z là đủ.

## 4. Xác định vị trí đầu dao

### 4.1 Mục tiêu và bố trí

Cần xác định vị trí đầu dao hiện tại tương đối với datum đã hiệu chuẩn của máy/đá. Chọn mặt đo và hướng tiếp cận phù hợp tool axis. Bố trí setter trên cụm đầu đá là một phương án sát ảnh tham chiếu; với máy tự chế vẫn cần kiểm tra khoảng hở, bảo vệ và khả năng tiếp cận.

Nếu setter đi cùng Z, phép biến đổi setter theo Z phải tham gia tính kết quả. Không lưu một tọa độ probe toàn cục bất biến rồi dùng trong mọi cấu hình. Đầu dao phải chạm đúng vùng/lưỡi dự kiến; gash, mẻ và mặt nghiêng có thể làm kết quả khác datum cần tìm.

### 4.2 Chu trình đo cơ bản được đề xuất

1. Kiểm tra input chưa bị kẹt kích hoạt; đặt các trục vào tư thế tiếp cận đã xác nhận và giữ các trục không cần đo đứng yên.
2. Dò tìm tiếp xúc trong quãng đường và thời gian giới hạn, với tốc độ đã chọn qua thử nghiệm hệ đo.
3. Controller bắt vị trí tại trigger, điều khiển dừng với khoảng vượt hành trình phù hợp cảm biến và cơ khí.
4. Rút theo đường đã xác nhận, kiểm tra input trở lại trạng thái ban đầu.
5. Tiếp cận tinh để đo lại; dùng điều kiện hiệu chuẩn tương ứng và kiểm tra độ lặp.
6. Chuyển dữ liệu trigger sang datum đầu dao; chỉ đánh dấu valid khi các kiểm tra đều đạt.

Không tự điền feed/travel hoặc giả định càng chậm càng chính xác. [Renishaw OTS, phần calibration và fault-finding](https://www.renishaw.com/media/pdf/en/b2bdf0882fd145f0a0eed66215c6f31a.pdf) phân biệt vị trí trigger hiệu dụng với mặt stylus vật lý; nêu ảnh hưởng của điều kiện đo và tốc độ calibration/probing. Đây là nguyên tắc hệ đo, chưa phải lựa chọn mua OTS.

### 4.3 Bắt vị trí tại trigger

Đề xuất dùng input latch của motion controller hoặc drive tương thích. [Tài liệu ZMotion](https://www.zmotionglobal.com/support_info_100.html) cho thấy nguồn tọa độ latch phụ thuộc có/không có encoder và kiểu trục; cấu hình nhiều trục cũng phải kiểm tra riêng. Vì vậy không coi một biến position đọc trên GUI sau khi dừng là vị trí tiếp xúc.

Với SMC600, đã tìm thấy hardware latch và input deceleration stop trong manual/example; hai chức năng cần cấu hình và xác minh kết hợp. Có hai họ latch API với mode values khác nhau. Xem [review SMC600, phần probe](research-smc600-motion-hmi-2026-11-08.md#5-probe-có-primitives-cần-thiết-phải-tự-viết-measurement-cycle) trước khi chọn API; nguồn ZMotion ở trên chỉ là đối chiếu, không phải hướng dẫn gọi SMC.

Với phép đo chỉ một trục chuyển động, latch trục đó và ghi các trục đang đứng yên là một cấu hình cần đánh giá. Với nhiều trục cùng chuyển động, cần cơ chế lấy tọa độ đồng bộ theo cùng sự kiện. Dữ liệu phải ghi rõ nguồn vị trí là commanded hay encoder feedback; có latch không đồng nghĩa đã loại hết sai số cơ khí.

## 5. Tìm góc lưỡi quanh C

### 5.1 Bài toán phải giải

Cần biết lưỡi dao nằm ở đâu so với C-home và đường mài. Một lần chạm không mặc định cho biết chính xác góc cutting edge; điểm chạm phụ thuộc đường kính, chiều cao đo, mặt phẳng setter và hình lưỡi/helix tại tiết diện đang đo.

[Patent Soochow CN113043082B](https://patents.google.com/patent/CN113043082B/zh) là đối chứng có thao tác chạm, xoay và chạm lại để xác lập góc; cơ khí khác target. Không sao chép góc gá hoặc tọa độ của patent sang máy tự chế.

### 5.2 Cách triển khai theo mức độ trưởng thành

| Mức | Phương pháp | Điều kiện sử dụng |
|---|---|---|
| Đầu tiên | Căn lưỡi bằng đồ gá/hướng dẫn và jog, operator xác nhận C datum. | Họ dao hạn chế, có kiểm tra độc lập; nguồn datum ghi rõ là manual. |
| Tiếp theo — hướng ưu tiên nghiên cứu | Ở mỗi góc C rời rạc trong cửa sổ cho phép, giữ C đứng yên rồi chạm tuyến tính; rút rõ khoảng hở trước khi đổi C. Giải góc từ mô hình tiếp xúc và xác nhận lại. | Phải chứng minh mô hình quan sát được góc lưỡi với nghiệm phân biệt trong cửa sổ tìm, có đúng mặt được chạm. Chưa có công thức đủ dữ liệu ở hiện tại. |
| Sau khi kiểm chứng phần cứng | Rotary probing/scan liên tục hoặc sensing khác. | Cần cảm biến, lực tiếp xúc, cơ cấu, latch và đường thoát phù hợp; không mặc định đầu dò tĩnh chịu được quét qua cạnh sắc. |

Mốc phát triển đầu tiên là tìm được **C datum lặp lại** trên một họ dao xác định; không bắt đầu bằng bài toán mọi loại flute. Với dao chia đều, một datum có thể kết hợp pitch đã xác nhận; đo riêng từng lưỡi là cách kiểm tra thêm. Với unequal pitch, cần danh sách góc từng lưỡi đã nhập/đo, không suy ra bằng 360/N.

## 6. Dữ liệu đo và lỗi cần giữ được

Một measurement record cần có: loại phép đo, setup/recipe/calibration ID, vùng/góc đo, hướng và tốc độ chạm, tọa độ tại trigger, nguồn vị trí, kết quả lặp, datum suy ra, trạng thái valid và lý do thất bại. Tool setup lưu cả cách xác định datum manual hay measured.

Các trường hợp phải được xử lý trong cycle: không chạm trong vùng dò, chạm bất ngờ, input không nhả khi rút, dữ liệu không lặp, số/góc lưỡi không khớp, mất reference hoặc thay đổi gá. Kết quả thất bại không được đổi thành tọa độ 0 và tiếp tục mài.

Khi thay dao hoặc kẹp lại, vô hiệu tool datum cũ. Khi thay đá/dressing, cập nhật wheel calibration rồi kiểm tra lại job liên quan. Mất reference máy cần xác lập lại phần reference bị ảnh hưởng; bấm reset lỗi không tự khôi phục độ tin cậy datum.

## 7. Phạm vi bản đầu tiên

Đề xuất để giảm số biến cần giải đồng thời:

- Một họ flat end mill bốn lưỡi chia đều; primary/secondary end-face trong một setup đá được xác định.
- Đường kính và thông tin dao nhập từ đo ngoài; chưa tự động hóa đo đường kính ngay.
- Tự động xác định đầu dao sau khi đã căn/gá sơ bộ đúng; C datum ban đầu có thể manual được xác nhận.
- Tự động tìm C được phát triển và kiểm chứng thành một chu trình riêng, sau khi probe tuyến tính và contact model ổn định.
- Kiểm tra góc facet/land bằng phương tiện đo phù hợp bên ngoài; probe đầu dao chỉ cung cấp dữ liệu hình học mà nó thực sự đo được.

Các mốc kiểm chứng: mô phỏng cycle và input lỗi → đo lặp trên chuẩn/gá mẫu → đo lặp dao mẫu → dry run → thử một facet/lưỡi và đo kết quả → chu trình đủ bốn lưỡi → mở rộng tự tìm C và nhiều họ dao. Mỗi mốc dùng kết quả đo để quyết định bước tiếp theo; chưa coi là thử nghiệm đã thực hiện.

## 8. Khả năng cần chốt khi chọn motion controller

Cần có tài liệu và xác minh trên đúng model/firmware về: nội suy bốn trục, quy đổi mm/độ và feed phối hợp, buffer và xác nhận hoàn tất, chương trình cycle, input latch phù hợp loại drive/encoder, home/limits, dừng/hold, lỗi mạng và khởi động lại. Giao tiếp Step/Dir hay EtherCAT phải khớp drives được chọn; chưa chốt model chỉ từ nhãn “4-axis”.

Người dùng hiện dự định dùng HMI panel cùng SMC600. Bộ local có BASIC/HMI examples và teaching manual cho Weintek/Weinview; chưa xác nhận panel cụ thể. MCGS trên MR-AE20 là tham chiếu sản phẩm; project tự chế không bắt buộc dùng cùng nhãn. Lựa chọn BASIC cycle, NC hay motion API nằm sau ranh giới recipe/cycle; operator có thể vận hành bằng tham số.

## 9. Đối chiếu nhanh implementation hiện tại

[probe_manager.py](../src/app/managers/probe_manager.py) đang giả định probe ở vị trí cố định, dò Z, dùng A và cửa sổ flute chia đều. Các hàm đo không kiểm tra đầy đủ kết quả gửi lệnh/latch trước khi trả success; vị trí mặc định có thể là tuple 0 khi chưa có reader. Chưa đủ để dùng như workflow của máy tự chế.

Khi triển khai theo thiết kế được chốt sau này, cần thay hợp đồng đo/hoàn tất và transforms theo cơ khí thực, không chỉ sửa tên A thành C. Đợt tư vấn này không sửa source, config, PLC/motion program hoặc chạy máy.

Liên quan: [specification máy tham chiếu](spec-meiri-mr-ae20.md), [nghiên cứu vận hành và paper](research-mr-ae20-operation-control-algorithms-2026-11-08.md), [design hiện hành](plans/2026-02-01-grinding-control-system-design.md).
