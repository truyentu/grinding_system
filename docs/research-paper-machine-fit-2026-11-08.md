# Đối chiếu paper với cấu hình máy Grinding Control

Ngày kiểm tra: 2026-11-08.

Phạm vi review ban đầu: 5 PDF trong `Research_grinding_doc/` và bản design v1.0, trạng thái Draft, tại `docs/plans/2026-02-01-grinding-control-system-design.md`. Số trang dưới đây tính từ đầu file PDF, gồm cả bìa preprint. Đây là review tài liệu và khả năng áp dụng; chưa xác nhận cấu hình máy thật hoặc kiểm nghiệm đường chạy.

## 0. Cập nhật sau xác nhận MR-AE20

Người dùng đã xác nhận **MEIRI/MRCM MR-AE20** là target. Ảnh cơ khí cho thấy **XY mang workhead/dao C, Z mang đầu đá**; HMI hiển thị X/Y/Z/C, nhãn MCGS. Xem [specification và sổ bằng chứng](spec-meiri-mr-ae20.md). Bản design đã được sửa thành v1.1; source còn A/Mach và hai profile đá là prototype chưa migration.

Các phân tích paper bên dưới vẫn có giá trị: target có ba tịnh tiến và một quay dao, chưa thấy trục CNC nghiêng đá độc lập. Việc đổi tên A→C không bổ sung bậc tự do; profile đá thực và contact end-face vẫn cần xác định. Những bảng ghi v1.0 là ảnh chụp trạng thái thiết kế trước khi có model, không phải mô tả máy đích hiện hành.

## 1. Kết luận chính

Target hiện tại là **MR-AE20, X/Y/Z/C: ba tịnh tiến và một quay dao**, với cách phân bố chuyển động ở §0. Phase 1 project vẫn là **mài mặt đầu flat end mill**, gồm primary/secondary clearance cho dao 2/3/4 flute. Chưa có bằng chứng trục CNC điều chỉnh góc nghiêng đầu đá độc lập.

Các tài liệu hữu ích cho nghiên cứu mài dao, nhưng **chưa cung cấp một thuật toán end-face grinding đã được xác thực cho đúng cấu hình của project**. Điểm cần phân biệt nhất là paper “4-axis” [S3] có chuyển động thay đổi góc nghiêng đá; không thể đồng nhất với ba tịnh tiến + quay dao chỉ dựa vào số trục. Paper taper [S4] sử dụng 5-axis. Hai báo cáo [S1, S2] có các khẳng định vượt quá bằng chứng mà paper gốc cung cấp.

## 2. Danh mục tài liệu

| ID | File trong `Research_grinding_doc/` | Trang | Phân loại và vai trò |
|---|---|---:|---|
| S1 | `4-Axis CNC Grinder Kinematics Research.pdf` | 16 | Báo cáo tổng hợp về fixed wheel tilt, slicing, optimization và post-processing; chưa thấy thông tin xuất bản khoa học/DOI riêng trong file. |
| S2 | `4-Axis CNC Post-Processor Development.pdf` | 18 | Báo cáo tổng hợp về smoothing, resampling, G93 và bù sai số; chưa thấy thông tin xuất bản khoa học/DOI riêng trong file. |
| S3 | `A novel approach to wheel path generation for 4-axis CNC flank grinding of conical end-mills.pdf` | 14 | Yang, Wang, Fang, Li, IJAMT 109, 565-578 (2020). [Publisher/DOI](https://link.springer.com/article/10.1007/s00170-020-05693-0). |
| S4 | `A novel wheel path generation approach for grinding taper end-mills subject to adaptive crosssection.pdf` | 30 | Bản preprint v1 đăng ngày 2023-01-20, DOI [10.21203/rs.3.rs-2485917/v1](https://doi.org/10.21203/rs.3.rs-2485917/v1). |
| S5 | `An Accurate and Efficient Approach to Calculating the Wheel Location and Orientation for CNC Flute-Grinding.pdf` | 15 | Fang, Wang, Yang, Li, Applied Sciences 10(12), 4223 (2020). [Publisher/DOI](https://www.mdpi.com/2076-3417/10/12/4223). |

Bản journal tương ứng với [S4] có tên **“A novel wheel path generation approach for grinding taper end-mills subjected to variable cross-section”**, IJAMT 129, 1395-1411, công bố 2023-09-30, DOI [10.1007/s00170-023-12315-y](https://link.springer.com/article/10.1007/s00170-023-12315-y). Không coi PDF local là bản journal cuối cùng; chưa đối chiếu từng phương trình giữa hai phiên bản.

## 3. Máy và nguyên công trong bản design v1.0 — đối chiếu lịch sử

Bảng này ghi nội dung trước cập nhật MR-AE20. Mapping XYZ/A, Mach và probe trong bảng không còn là specification máy đích; xem §0 và specification hiện hành.

| Hạng mục | Nội dung được ghi trong design | Vị trí |
|---|---|---|
| Loại máy | CNC tool grinder/regrinder, cấu hình XYZA | §1.1, §4.2 |
| X/Y/Z | Chuyển động đá trái/phải, vào/ra, lên/xuống | §4.2 |
| A | Quay phôi/index flute, 0-360° theo bảng cấu hình | §4.2 |
| Spindle | Grinding wheel spindle, điều khiển riêng | §4.3 |
| Điều khiển | Mach3 hoặc Mach4, BOB parallel port, servo Step/Dir | §4.3 |
| Đo | Touch probe; đo chiều dài, đường kính, vị trí flute | §9 |
| Phase 1 | Flat end mill; end-face primary 6-12°, secondary 15-25° | §2.2 |
| Mở rộng | Flute regrinding/peripheral clearance ở Phase 2 | §2.3 |

**Spindle quay đá không phải một trục định hướng CNC bổ sung.** Góc lắp spindle/đầu đá có thể là thông số setup, nhưng chưa xác định cơ cấu chỉnh tay/góc lắp của target; ảnh chưa cho thấy trục CNC nghiêng đá riêng.

Các giá trị hành trình, resolution, tốc độ và mục tiêu Ra trong design là thông số/đích thiết kế; chưa có hồ sơ đo để xác nhận độ chính xác hoặc chất lượng máy thật.

## 4. Khả năng áp dụng của từng paper gốc

### S3: Conical flank grinding, 4-axis

- Nguyên công: mài flank/relief dọc thân dao côn; khác mặt sau lưỡi cắt ở đầu dao của Phase 1.
- **PDF trang 6, §2.2, Eq. (5)-(6)** mô tả bốn chuyển động: tịnh tiến theo `Y_T`, tịnh tiến theo `Z_T`, quay quanh `Z_T`, và quay thay đổi góc `Δβ_t` quanh `X_T`.
- **Trang 7, Eq. (9)** và **trang 9, Eq. (19)** giải vị trí cùng góc `β_i` cho từng lát cắt. Trang 13 tiếp tục nêu `β_i` thay đổi phi tuyến theo tiết diện. Đây là mô hình có **hai chuyển động tịnh tiến + hai chuyển động quay tương đối**.
- Kiểm chứng: MATLAB và CATIA simulation; kết luận trang 13-14 để thực nghiệm mài thật cho nghiên cứu tiếp theo.
- Có thể kế thừa: envelope theory, discretization theo tiết diện, ràng buộc interference và cách đánh giá relief/flank phase angle.
- **Không thể lấy trực tiếp đường chạy để post sang máy ba tịnh tiến + quay dao với đầu đá cố định.** Muốn dùng phải chứng minh máy tạo được chuyển động tương đối tương đương, hoặc xây dựng lại bài toán có ràng buộc góc đá cố định và định lượng sai số.

Nguồn nhận dạng bài và abstract: [Springer](https://link.springer.com/article/10.1007/s00170-020-05693-0); chi tiết chuyển động lấy từ PDF local trang 6-7.

### S4: Taper flute grinding, 5-axis

- Nguyên công: mài flute dao côn, điều khiển rake angle, flute angle và core radius theo tiết diện.
- Bìa và §2 ghi rõ **5-axis CNC grinding**. **PDF trang 7, Eq. (5)-(6)** dùng ba tịnh tiến, góc định hướng đá `β_t` và chuyển động quay xoắn.
- Dùng slicing, PSO, sensitivity-based enhancement; **§3.4, trang 18-19 dùng cubic polynomial regression**, không phải minh chứng trực tiếp cho lựa chọn Akima của báo cáo S2.
- **§5.3, trang 25-26, Fig. 15** nêu thực nghiệm trên **WALTER HELITRONIC POWER**, cung cấp chuyển động tương đối 5-axis. Bản journal cũng xác nhận có simulation và experiments trong [abstract của publisher](https://link.springer.com/article/10.1007/s00170-023-12315-y).
- Có ích cho Phase 2 hoặc nghiên cứu nâng cấu hình; chưa tương thích trực tiếp với topology X/Y/Z/C của MR-AE20.
- Preprint trang 25 ghi `Feed rate: 15 m/s`. Đây là trị số/đơn vị cần đối chiếu lại bản journal và điều kiện thực nghiệm; không dùng làm thông số công nghệ cho máy project.

### S5: Tối ưu vị trí và định hướng đá cho flute

- Nguyên công: flute grinding; dùng đá conical, projection ellipse/circle để giới hạn tìm kiếm cho GA/PSO và tránh interference/overcut/undercut.
- **PDF trang 4, §2.2** phân biệt setup `[dx, dy, dz, β]` với chuyển động xoắn; nomenclature trang 13 gọi mô hình là 5-axis grinding.
- Với dao trụ có tiết diện đều, một nghiệm setup có `β` cố định trong một lượt mài có thể hữu ích cho máy ba tịnh tiến + quay dao **nếu máy đặt được đúng góc đó**. Đây là khả năng chuyển giao cần xác nhận theo cơ khí, không phải kết luận đã được paper kiểm nghiệm cho máy project.
- **§5, trang 12** xác nhận kiểm chứng bằng simulation; động lực học, vật liệu và post-processing còn cần thực nghiệm.
- Hữu ích cho thuật toán flute về sau; không trực tiếp chứng minh hình học end-face primary/secondary clearance ở Phase 1.

Nguồn: [Applied Sciences / MDPI](https://www.mdpi.com/2076-3417/10/12/4223).

## 5. Chất lượng và giới hạn của hai báo cáo tổng hợp

### S1: Kinematics Research

Ý tưởng tối ưu dưới ràng buộc fixed tilt đáng giữ làm hướng nghiên cứu. Tuy nhiên:

1. Báo cáo dùng [S3] để hỗ trợ hướng fixed wheel tilt, trong khi paper đó tối ưu góc `β_i` thay đổi. Dịch chuyển Y không tạo thêm một bậc tự do quay độc lập; khả năng bù hình học phải được chứng minh cho từng hình dao và profile đá.
2. Không đủ căn cứ để kết luận mọi dao côn/variable helix đều không thể tạo chính xác trên mọi máy 4-axis, hoặc đều có thể đạt dung sai chỉ bằng bù Y. Kết quả phụ thuộc hình học, profile đá, setup và định nghĩa sai số.
3. Các công thức IK chứa `L1`, `Lw2` và shift angle được dẫn từ nguồn máy 5-axis; phải dựng lại từ chuỗi cơ khí thật. Pseudocode trang 13 còn thiếu quy ước degree/radian cho tổng `360*z/lead + a_opt + theta_shift`.
4. Khẳng định G93 bắt buộc cho mọi trường hợp 4-axis không được các nguồn này chứng minh. Chiến lược Phase 1 là index từng lưỡi; với target dùng tên C. Chưa xác nhận trình tự giữ/liên động C của OEM.

### S2: Post-Processor Development

Smoothing, adaptive resampling và time planning là các chủ đề liên quan khi có chuyển động đồng thời. Cần chỉnh cách diễn giải:

1. **Akima thông thường là C1**, theo [SciPy documentation](https://docs.scipy.org/doc/scipy/reference/generated/scipy.interpolate.Akima1DInterpolator.html). Nó không tự bảo đảm C2, gia tốc liên tục theo thời gian hay hết rung. Interpolation qua các điểm cũng không bảo đảm không gouge giữa các điểm.
2. Fit spline rồi xuất lại G1 vẫn cần xét chord error, sai lệch mặt gia công, look-ahead và giới hạn velocity/acceleration của trục. Không thể suy ra hết rung chỉ từ hình học đường cong.
3. **G93 quy định thời gian block**, không tự bảo đảm feed tại tiếp xúc, material removal rate hoặc chất lượng bề mặt. Công thức ghép độ dài tịnh tiến với `R*ΔA` cần kiểm tra theo kinematics và chuyển động tương đối thật.
4. Hai báo cáo không nhất quán quy ước trục: S1 giả định A quanh Z; S2 có đoạn giả định A quanh X. Không dùng chung công thức trước khi map các frame.

## 6. Những điểm phát hiện trong design v1.0

Bảng dưới là lịch sử review. Cập nhật v1.1 đã sửa mô tả carriage/probe và thay mô hình transform/contact ở §8–9 bằng yêu cầu đúng topology; ví dụ Mach/schema còn lại được ghi là legacy. Việc sửa tài liệu chưa xác thực IK, chu trình đo hay source implementation.

| Mức độ | Vị trí | Phát hiện | Việc cần làm |
|---|---|---|---|
| Cao | §4.1, §8.1-8.2 | Hình máy đặt trục dao nằm ngang gần hướng X; mô hình lại dùng `Rz(A)` và mô tả TCS quay quanh `Zm`. | Xác định đường tâm quay thật, chiều dương A, pivot và transform giữa machine/tool/wheel. Dùng `Rz` trong frame local có thể hợp lệ nếu có transform setup; không đổi máy móc sang `Rx`. |
| Cao | §4.2 và §9.1 | Bảng nói XYZ dịch chuyển đá, nhưng probe cố định và chu trình lại nói XYZ đưa dao đến probe. | Xác định bộ phận nào mang XYZ/A/probe. Nếu chỉ đá dịch chuyển thì chưa giải thích được chuyển động tương đối giữa dao và probe cố định. |
| Cao | §8.4 | `calculate_wheel_position()` chỉ có D, Dw, clearance, flute position, depth; chưa có hướng spindle/profile làm việc của đá, frame setup hoặc pivot. | Xem là mô hình minh họa. Chưa đủ chứng minh tiếp xúc và facet primary/secondary đúng trong 3D; phải định nghĩa mặt làm việc, normal và sweep theo cơ khí thật. |
| Cao | §8.4-8.5 | Hàm nói trả tọa độ trong tool frame nhưng output dùng trực tiếp cho machine; flute angle xuất hiện cả trong XY và A. | Tách frame của kết quả, transform và indexing; kiểm tra không tính hai lần góc flute. |
| Cao | §9.2.3, §10.3 | Flute detection yêu cầu quay A và latch vị trí probe; việc đổi chuỗi `G38.2` thành `G31` chưa chứng minh controller hỗ trợ phép đo đó. | Kiểm tra khả năng rotary probing/latch của controller + motion plugin cụ thể. [Mach3 manual §10.7.12](https://www.machsupport.com/ftp/Docs/Mach3Mill_1.84.pdf) yêu cầu rotary coordinates không thay đổi trong G31 được mô tả ở manual này. |
| Vừa | §9.2.2 | `Diameter = X2 - X1` chưa nói tọa độ đã bù stylus radius và pretravel hay chưa. | Định nghĩa đúng đại lượng đo và calibration theo cách gá thực tế. |
| Vừa | §10.1-10.3 | Init chưa ghi rõ feed mode; `G0 X0 Y0 A0` được chú thích “Return home”. | Chọn rõ modal state và work offset; zero của work coordinates không đồng nghĩa machine home. Tách đặc tính Mach3/Mach4 và plugin thay vì chỉ thay tên G-code. |
| Vừa | §2.4, §14 | Mục tiêu góc, cycle và Ra chưa được paper end-face hoặc thực nghiệm của project hỗ trợ. | Giữ là mục tiêu cần đo, chưa ghi là năng lực đã đạt. |

Mach3/Mach4 có tài liệu riêng cho G31 và feed modes; xem [Mach3 manual](https://www.machsupport.com/ftp/Docs/Mach3Mill_1.84.pdf) và [Mach4 Mill G-code manual](https://www.machsupport.com/wp-content/uploads/2014/05/Mach4%20Mill%20GCode%20Manual.pdf). Hành vi thực tế còn phải phù hợp phiên bản và motion hardware/plugin đang dùng.

## 7. Hướng sử dụng tài liệu cho project

1. **Giữ mục tiêu Phase 1 end-face regrinding** làm bài toán riêng. Bổ sung nguồn chuyên về end-tooth relief/primary-secondary clearance, land width, dish angle và tiếp cận đá phù hợp kiểu máy.
2. **Hoàn thiện calibration trước khi chọn công thức:** topology XY mang dao/C, Z mang đá đã có ảnh; còn cần đường tâm/pivot C, chiều dương, offsets spindle/setter, góc lắp đầu đá và profile/mặt làm việc của đá. Từ đó mới kết luận những facet nào tạo được.
3. Dùng S5 làm tài liệu nền cho inverse flute geometry/optimization; dùng S3 cho conical flank khi đã xét đúng bậc tự do; dùng S4 cho hướng taper/5-axis, sensitivity và smoothing.
4. Dùng S1/S2 như checklist ý tưởng nghiên cứu, không dùng như specification đã xác thực hoặc nguồn duy nhất cho IK/feed calculation.

## 8. Phạm vi xác minh

- Đã kiểm kê cả 5 PDF, trích xuất văn bản theo page tree và đối chiếu các phần kinematics, optimization, validation/conclusion liên quan. Có một số công thức ở dạng đồ họa hoặc font đặc biệt; review này không thay thế kiểm chứng toán học từng phương trình.
- Đã đọc các mục scope, hardware, geometry, path, probing, G-code và references của bản design; thư mục `docs/plans` hiện có một file Markdown. Chưa có status/decisions riêng ở thời điểm review ban đầu; status được bổ sung trong đợt cập nhật MR-AE20.
- Đã xác nhận thông tin xuất bản qua nguồn publisher và kiểm tra các nhận định về Akima/G-code qua tài liệu chính thức.
- Không có NotebookLM/Tavily/Deep Research được cấu hình trong bộ công cụ hiện tại; đã dùng PDF local và web primary sources.
- Review paper ban đầu chưa xem implementation. Các bước nghiên cứu sau đã đối chiếu một phần source về wheel config, form và backend Mach/TODO; chưa audit toàn bộ core. Đợt MR-AE20 đã sửa Markdown/design và thêm specification, không sửa source. Chưa chạy build/tests, mô phỏng vật liệu hoặc kiểm nghiệm accuracy/Ra/cycle của máy thực.

## 9. Bổ sung nghiên cứu vận hành và điều khiển

Xem [bản đồ nội dung điều khiển/thuật toán theo từng PDF và nguồn bổ sung](research-mr-ae20-operation-control-algorithms-2026-11-08.md). Đợt tiếp theo tìm được một paper end-edge repair năm 2024 và patent về mài mặt đầu; chúng là nguồn ngoài bộ năm PDF local, chưa xác nhận tương thích MR-AE20 hoặc đã đọc đủ toàn văn paper mới.
