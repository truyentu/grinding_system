# Workflow vận hành máy mài tự chế: MR-AE20 topology + SMC604/606-BAS

Ngày: 2026-11-08. Đây là **mô tả chu trình đề xuất cho project**, triển khai chi tiết từ [đề xuất điều khiển và probe](proposal-custom-grinder-workflow-probing-2026-11-08.md). Chưa phải hướng dẫn chạy máy đã nghiệm thu hoặc routine OEM MEIRI; phần mềm hiện tại chưa thực hiện đầy đủ workflow này.

## 1. Một dao đi qua máy như thế nào?

Luồng bản đầu tiên:

```text
Khởi động / xác lập reference máy
    → Chọn recipe
    → Gá dao và xác nhận kẹp
    → Căn lưỡi đầu bằng tay, lưu C0
    → Probe đầu dao, xác nhận datum
    → Tạo và kiểm tra job
    → Chuẩn bị spindle / cho phép chạy
    → Đặt lưỡi → tiếp cận → mài facet/pass → rút đủ khoảng hở
                         ↑                              ↓
                         └──────── index lưỡi tiếp ─────┘
    → Rút kết thúc → dừng spindle → kiểm tra → tháo dao
```

Vòng lặp chỉ quay lại khi còn lưỡi. Khi hết lưỡi, chuyển sang rút kết thúc. Operator chọn recipe và xác lập setup; BASIC trên SMC tổ chức chu trình và gọi motion primitives đã kiểm chứng. Operator không phải viết G-code. PC có thể chuẩn bị hình học/template/preview offline, tùy nơi thực thi solver cuối cùng.

Phạm vi thử đầu tiên là **một họ flat end mill bốn lưỡi chia đều**, sửa primary/secondary end-face clearance trong một setup đá xác định. Gash, tái tạo vùng cắt tâm, mài rãnh xoắn, ball nose, corner radius và dao mẻ vượt khả năng template cần chu trình khác. Danh mục hãng không tự trở thành tính năng của project.

## 2. Những việc không làm lại cho mỗi dao

| Nhóm | Khi thực hiện | Dữ liệu cần giữ |
|---|---|---|
| Hiệu chuẩn cơ khí | Khi lắp máy hoặc thay đổi cơ khí liên quan | Dấu/hướng trục, scales, C-axis line/pivot, offsets, hành trình và đường đi đã kiểm tra. |
| Hiệu chuẩn đá | Khi lắp/thay đá, dressing hoặc thay đổi hình học liên quan | Profile và mặt abrasive thực, góc lắp, datum đá và kích thước hiện hành. |
| Hiệu chuẩn setter | Khi lắp/thay đổi setter hoặc điều kiện đo ảnh hưởng | Frame gá, mặt tiếp xúc hiệu dụng, hướng chạm, điều kiện calibration và sai số đo đã đánh giá. |
| Reference máy | Khi khởi động hoặc mất reference theo cấu hình đã xác minh | Tọa độ máy đáng tin cậy; chưa có nghĩa đã biết vị trí đầu dao hoặc góc lưỡi. |
| Setup dao | Mỗi lần gá/kẹp lại dao | C0/góc từng lưỡi, datum đầu dao và trạng thái hợp lệ. |

Không thay đổi calibration bằng thao tác “zero đầu dao”. Không reset machine counters để ghi nhận C0 hoặc đầu dao; lưu chúng thành tool offsets/setup riêng.

Theo [topology đã ghi nhận](spec-meiri-mr-ae20.md), XY mang dao/workhead, C quay quanh tool axis, Z mang đầu đá. Spindle quay đá là cơ cấu riêng. Hướng rút, hướng dò và thứ tự home phải được chọn theo cơ khí thực; không mặc định Z là chiều dài dao hoặc nâng Z luôn tạo được khoảng hở.

## 3. Chu trình mỗi dao: operator làm gì, máy làm gì?

### 3.1 Khởi động và đưa về tư thế gá

HMI hiển thị trạng thái reference, drives, inputs liên quan và calibration đang dùng. Khi cần home, controller thực hiện trình tự đã kiểm tra từ tư thế khởi đầu cho phép. Không tự di chuyển về home từ một cấu hình có thể mắc dao vào đá hoặc setter.

Sau khi reference hợp lệ, máy đi theo đường đã kiểm tra tới **load pose**: vùng có khoảng trống cho việc gá/tháo dao, đá và setter không cản thao tác. HMI cho phép bước gá khi chuyển động đã dừng và trạng thái spindle phù hợp.

### 3.2 Chọn recipe và kiểm tra dao

Operator chọn họ dao và recipe, ví dụ “flat end mill, bốn lưỡi chia đều”. Các giá trị cần xác định gồm:

- Đường kính thực lấy từ đo ngoài, số lưỡi và loại chia góc.
- Vật liệu dao/nhóm công nghệ tương thích với setup đá đã xác nhận.
- Lượng sửa theo phương đường tâm dao, primary/secondary clearance và land nếu template hỗ trợ.
- Pass schedule, feed và lượt không tăng lượng ăn nếu công nghệ đã kiểm chứng yêu cầu.

Không cần mở toàn bộ thông số cho operator. Template có thể khóa các thông số kỹ thuật và chỉ cho sửa trong miền đã xác thực. HMI phải hiển thị đơn vị và nghĩa của “lượng sửa”; không dùng một ô depth rồi ngầm hiểu là ăn theo machine Z.

Operator kiểm tra mẻ, vùng tâm và tình trạng lưỡi. Dao không phù hợp chu trình được đưa sang xử lý riêng. Probe đầu dao không tự xác định lượng mòn hoặc quyết định phải mài bỏ bao nhiêu.

### 3.3 Gá dao

Operator chọn collet phù hợp, vệ sinh bề mặt kẹp, gá dao trong miền nhô dao cho phép và xác nhận đã kẹp. Với gá thủ công, nút “đã kẹp” chỉ là xác nhận của người vận hành; không được hiển thị như phản hồi cảm biến lực kẹp.

Mỗi lần khai báo thay dao/kẹp lại, tool datum và job trước đó mất hiệu lực. Chỉ giữ lại recipe; dữ liệu đầu dao và C0 phải xác lập lại. Tên recipe hoặc đường kính giống nhau không chứng minh hai lần gá có cùng datum.

### 3.4 Căn lưỡi đầu và lưu C0

Bản đầu tiên dùng đồ gá/chuẩn căn hoặc quan sát phù hợp kết hợp jog C. Operator đưa một lưỡi được chọn tới hướng chuẩn đã định nghĩa rồi bấm **“Xác nhận lưỡi 1”**. Controller ghi tọa độ C hiện tại thành datum manual và giữ nguyên reference cơ cấu.

Với bốn lưỡi chia đều đã xác nhận, danh sách hướng lưỡi trong hệ quy ước của job là:

| Lưỡi | Hướng tương đối với lưỡi đầu |
|---|---|
| 1 | 0° |
| 2 | 90° |
| 3 | 180° |
| 4 | 270° |

Đây là các hướng logic, chưa phải tọa độ máy để gửi thẳng. Planner áp dụng C0, chiều quay, giới hạn và quy tắc unwrap. Không tự lấy đường quay ngắn nhất hoặc wrap tọa độ qua 0° khi chưa kiểm tra cơ khí. Dao unequal pitch cần danh sách góc riêng.

**Home C không căn lưỡi. Góc C cũng không trực tiếp bằng clearance angle.** Template phải chuyển datum lưỡi thành cấu hình tiếp xúc dao–đá; nếu đoạn mài cần C liên động thì C không chỉ đứng tại góc index. Vùng/tiết diện dùng để căn C phải được định nghĩa cùng contact model.

### 3.5 Probe đầu dao

Sau căn C sơ bộ, máy đưa đúng vùng đầu dao tới setter theo đường đã kiểm tra. Việc căn trước giúp phép chạm cuối diễn ra trên vùng đã biết. Trình tự này áp dụng cho bản đầu tiên; một chu trình tự tìm C sau này có thể cần chạm sơ bộ rồi xác nhận lại cả hai datum.

Phép đo đề xuất dùng một trục tuyến tính chuyển động, các trục còn lại đứng yên. Chưa ấn định đó là X, Y hay Z khi chưa chốt bố trí setter. Nếu setter đi cùng Z, tọa độ Z tại đo phải tham gia transform kết quả.

| Bước | Hành động controller | Điều kiện tiếp tục |
|---|---|---|
| Kiểm tra trước đo | Xác nhận reference/setup/calibration, input đang nhả, tư thế đo và vùng chạm đúng. | Không có input kẹt hoặc dữ liệu setup cũ. |
| Chuẩn bị sự kiện | Reset/arm latch single-shot và đường dừng theo input đã kiểm chứng. | Cờ/count về trạng thái chưa trigger của lần đo mới. |
| Chạm tìm kiếm | Đi trong quãng đường/thời gian giới hạn. | Nhận đúng sự kiện của lần đo này. |
| Ghi nhận và dừng | Đọc vị trí latch, xác nhận dừng và stop reason. | Dữ liệu hợp lệ; dừng trong khả năng cơ khí của setter. |
| Rút | Đi theo đường rút đã xác định. | Đã dừng tại vị trí rút; input nhả. |
| Chạm tinh | Arm lại và chạm theo điều kiện đo tinh đã hiệu chuẩn; lặp nếu protocol yêu cầu. | Kết quả lặp trong ngưỡng đã xác lập cho hệ đo. |
| Lập datum | Biến đổi từ trigger record sang datum đầu dao. | Ghi record và đánh dấu datum valid. |

Latch bắt vị trí tại sự kiện; input stop làm nhiệm vụ dừng. Không coi hai chức năng tự gắn với nhau. Vị trí sau khi dừng khác vị trí tại trigger; không dùng số đọc trên HMI sau dừng thay dữ liệu latch. Probe lỗi không được trả datum 0 rồi cho mài.

Phải chạm đúng vùng đã định nghĩa trong mô hình. Chạm vào gash, chỗ mẻ hoặc mặt khác không tự cho cùng datum. Với dao có các đầu lưỡi không đồng phẳng, cần kiểm tra riêng/đo ngoài hoặc một chu trình đo từng lưỡi đã phát triển; đo lặp một vùng chỉ chứng minh tính lặp tại vùng đó.

Các chi tiết source/edge/latch family, overtravel và fault cases nằm trong [bench spec](spec-smc604-606-feed-latch-bench-2026-11-08.md). Chưa có feed/travel hoặc threshold đo được nghiệm thu cho máy thực.

### 3.6 Tạo job và xác nhận trước chạy

Hình học/template nhận recipe, calibration và tool setup hợp lệ để tạo path. Job cần gắn với snapshot các dữ liệu này; sửa recipe, thay dao, thay calibration hoặc mất reference liên quan sẽ yêu cầu kiểm tra/tạo lại job.

Đối với lượng sửa đầu dao, planner xác lập **một mặt phẳng đầu dao mục tiêu chung cho các cạnh cắt** trong tool frame. Các facet được dựng tương ứng phía sau cạnh. Không lấy mỗi vị trí chạm riêng làm zero rồi giảm cùng một lượng độc lập nếu cách đó khiến các lưỡi kết thúc ở các mặt phẳng khác nhau.

Trước chạy cần kiểm tra toàn bộ đường approach, grinding, retract, index và finish; không chỉ các điểm cuối. Bao gồm giới hạn trục, contact/swept volume và khoảng hở của dao, collet/workhead, đá, setter và kết cấu liên quan. Preview mô tả path; nó không thay kết quả đo chất lượng facet.

HMI hiển thị recipe, dao/setup, nguồn C0 manual, datum đầu dao, lượng sửa, số lưỡi và trạng thái job. Lệnh Start chỉ được chấp nhận khi job khớp setup hiện hành và controller sẵn sàng. Nhấn Start lặp không được tạo hai lần chạy.

### 3.7 Chuẩn bị spindle

Controller chuẩn bị spindle và các cơ cấu phụ trợ thực sự có trên máy. Chỉ tiếp cận vùng cắt khi điều kiện sẵn sàng đã đạt theo phần cứng đã xác minh.

Nếu có phản hồi tốc độ/ready, dùng đúng tín hiệu đó. Nếu chỉ có lệnh bật và thời gian ổn định đã thử, HMI phải phản ánh đúng mức xác nhận; không ghi “đã đạt RPM” khi chưa đo. Không dùng tốc độ danh nghĩa của MR-AE20 làm setpoint đã nghiệm thu của máy tự chế.

### 3.8 Mài một lưỡi

Với lưỡi đang chọn, controller thực hiện các pha sau:

1. **Đặt hướng lưỡi:** index C trong vùng đã có khoảng hở. Nếu cần di chuyển nhiều trục để vào vùng index, thực hiện đường đi đã kiểm tra trước.
2. **Pre-approach:** đi tới tư thế chờ gần vùng mài nhưng còn khoảng hở xác định.
3. **Approach:** tiếp cận điểm bắt đầu theo path và tốc độ của template; không chạy nhanh xuyên qua vùng tiếp xúc.
4. **Facet/pass:** chạy các đường tạo facet, chia lượng sửa và lượt hoàn thiện đã định nghĩa trong job. Ghi nhận lưỡi/facet/pass đang chạy và đã hoàn tất.
5. **Chuyển facet:** đi qua đường chuyển đã kiểm tra; rút cục bộ nếu hình học yêu cầu. Không ghép hai facet bằng một đường nối tùy ý.
6. **Retract:** rút khỏi tiếp xúc tới cấu hình có khoảng hở đủ cho toàn bộ chuyển động index tiếp theo.
7. **Xác nhận:** chờ hoàn tất và kiểm tra trạng thái/dừng bất thường trước khi cho phép đổi lưỡi.

Có thể minh họa một lưỡi bằng “facet A → các pass → facet B → các pass → rút”. **Thứ tự primary/secondary chưa cố định**; bản đầu chạy theo mỗi lưỡi nhưng thứ tự facet và chia lượng ăn phải được kiểm chứng bằng công nghệ và contact model. Cố định C khi đang mài chỉ được dùng nếu mô hình chứng minh tạo đúng facet.

Lượng ăn là tham số hình học/công nghệ theo datum và contact, không đơn giản là giảm Z một số cố định. XYZ phối hợp vì chúng thay đổi vị trí tương đối dao–đá; C có thể index hoặc tham gia path tùy template.

### 3.9 Đổi lưỡi và kết thúc

Chỉ khi retract hoàn tất và toàn bộ sweep index có khoảng hở, controller chuyển C sang hướng lưỡi tiếp theo. Với bốn lưỡi đều, lặp cùng template tại các hướng logic 0/90/180/270° và cùng mặt đầu đích. Không bắt buộc quay thêm về lưỡi 1 sau lưỡi cuối.

Sau lưỡi cuối, máy đi theo đường finish đã kiểm tra, rời tiếp xúc rồi dừng spindle theo trình tự phù hợp. Chỉ chuyển sang thao tác kiểm tra/tháo khi trạng thái dừng cho phép. Thời gian chờ theo cấu hình không được hiển thị như xác nhận “zero speed” từ cảm biến nếu máy không có phản hồi đó.

HMI báo **“chu trình hoàn tất — cần kiểm tra”**. Operator kiểm tra cạnh, mặt đầu, facet/land và vùng tâm bằng phương tiện phù hợp. Hoàn tất motion không đồng nghĩa dao đạt chất lượng. Đo lại đầu dao có thể kiểm tra một datum/chiều dài phù hợp phép đo, nhưng không chứng minh clearance angle, land width hoặc sắc cạnh.

Nếu cần mài bổ sung, tạo một job bổ sung có lượng sửa, datum và lịch sử rõ ràng; không bấm chạy lại job cũ rồi tự coi đó là một pass thêm. Dao tiếp theo có thể dùng lại recipe nhưng phải xác lập setup/datum mới.

## 4. HMI nên dẫn người vận hành qua các trang nào?

| Trang đề xuất | Nội dung operator thấy/làm |
|---|---|
| Trạng thái máy | Reference, trạng thái máy/spindle, cảnh báo; yêu cầu home khi được phép. |
| Chọn dao / recipe | Chọn mẫu, nhập tham số được phép; nhìn thấy đơn vị, miền hợp lệ và lượng sửa. |
| Gá và căn lưỡi | Hướng dẫn gá, jog có điều kiện, xác nhận kẹp và lưỡi 1. |
| Đối dao | Start probe, trạng thái input/đang dò/đang rút, kết quả và lý do chưa hợp lệ. |
| Kiểm tra job | Recipe/setup đang dùng, trạng thái datum, phạm vi chu trình và cho phép Start. |
| Mài | Lưỡi x/4, facet/pass, pha đang chạy, thời gian và yêu cầu dừng thích hợp. |
| Kết quả / phục hồi | Chu trình đã hoàn tất hoặc bị gián đoạn ở đâu; bước kiểm tra/phục hồi cần làm. |

Calibration máy/đá/setter nằm trong chức năng kỹ thuật, không phải chuỗi nhập lại cho mỗi dao. Tên trang/nút trên là thiết kế đề xuất; ảnh MCGS của MR-AE20 chưa xác nhận các trang này và project HMI chưa được dựng.

## 5. Khi muốn dừng hoặc có lỗi thì sao?

| Tình huống | Hành vi thiết kế | Điều kiện chạy tiếp |
|---|---|---|
| Yêu cầu nghỉ ở cuối lưỡi | Nếu trạng thái cho phép, hoàn tất phần đã định nghĩa rồi retract tới điểm nghỉ; HMI hiển thị yêu cầu đang chờ. Không dùng cho tình huống cần dừng ngay. | Chưa thay dao/setup, reference và job còn hợp lệ; tiếp tục từ marker đã ghi nhận. |
| Hold trong khi đang mài | Chỉ cung cấp khi motion backend đã được kiểm chứng về dừng/giữ/tiếp tục. Không tự hứa sẽ rút ngay khỏi đá. | Giữ được trạng thái path và vị trí; chính sách tiếp tục đã xác minh. Nếu chưa hỗ trợ thì không mở chức năng Resume. |
| Stop / Abort | Dừng theo loại lệnh; đánh dấu job gián đoạn và giữ lịch sử phần đã hoàn tất. | Xác định lại tư thế, vùng tiếp xúc và lượng vật liệu đã sửa; lập recovery/job mới khi cần. Không tự phát lại toàn bộ pass. |
| Probe lỗi | Không xuất datum valid; kết thúc phép đo với lý do lỗi. | Sửa nguyên nhân, rút theo đường cho phép rồi thực hiện phép đo mới. |
| Drive fault, mất reference, E-stop hoặc trạng thái không chắc chắn | Phản ứng theo mạch bảo vệ và backend đã thiết kế; không tự retract bằng một vị trí không còn tin cậy. | Kiểm tra cơ khí, phục hồi reference và đánh giá lại datum/job liên quan. Reset lỗi không tự khôi phục chúng. |
| Mất liên lạc HMI | Controller xử lý theo policy đã thử cho từng pha; HMI không được là vòng điều khiển motion thời gian thực. | Đồng bộ lại trạng thái thực của controller; kết nối lại không tự gửi Start/Resume. |

Hành vi mất HMI phải được chốt và thử trước khi cho máy chạy; bảng này chưa chọn ngầm “tiếp tục” hay “dừng”. Tương tự, dừng đúng vị trí không bảo đảm bề mặt tiếp xúc không bị ảnh hưởng; kiểm tra chất lượng vẫn cần trong recovery.

## 6. Tiến trình kiểm chứng để đưa workflow vào máy

1. Chốt profile đá, góc lắp, frames/pivot, bố trí setter, các tư thế load/probe/index/finish và đường chuyển giữa chúng.
2. Kiểm chứng motion/latch/stop trên đúng SMC604-BAS hoặc SMC606-BAS và firmware; chương trình chung chỉ dùng bốn trục XYZ+C đã ánh xạ.
3. Mô phỏng state transitions, lỗi input và dữ liệu setup cũ; đo lặp trên chuẩn rồi trên dao mẫu.
4. Dry run đường đi với khoảng hở đã xác nhận; kiểm tra riêng sweep khi index.
5. Thử một facet/lưỡi, đo hình học và chất lượng; sau đó thử hai facet và đủ bốn lưỡi. Chỉ mở miền recipe có bằng chứng đạt.
6. Phát triển auto C datum thành một chu trình riêng khi mô hình tiếp xúc và khả năng phân biệt góc lưỡi đã chứng minh; sau đó mới mở rộng họ dao.

Các bước trên là việc cần làm, **chưa phải kết quả đã chạy**. Sổ bench vẫn giữ các case phần cứng `NOT_RUN`. Hai BASIC review copies hiện có là demo motion để review, không phải chương trình mài hoặc probe hoàn chỉnh.

## 7. Tài liệu nền

- [Đề xuất điều khiển, workflow và probe](proposal-custom-grinder-workflow-probing-2026-11-08.md).
- [Kết cấu và thông số tham chiếu MR-AE20](spec-meiri-mr-ae20.md).
- [Review SMC600 motion/HMI/examples](research-smc600-motion-hmi-2026-11-08.md).
- [Feed, latch và protocol bench SMC604/606](spec-smc604-606-feed-latch-bench-2026-11-08.md).
- [Trạng thái bench](evidence/smc604-606-bench-status.json).
- [BASIC review copies và giới hạn kiểm chứng](../examples/smc600/README.md).
- [Project status](PROJECT_STATUS.md).
