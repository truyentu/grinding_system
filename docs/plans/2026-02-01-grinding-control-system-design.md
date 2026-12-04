# Grinding Control System - Design Document

**Version:** 1.1
**Date:** 2026-02-01; revised 2026-11-08
**Author:** Development Team
**Status:** Draft — target MR-AE20 confirmed; SMC600 + HMI under review; model/firmware/calibration pending

**Project target clarified:** Tự chế máy theo cơ khí tham chiếu MR-AE20; tự chọn motion controller và xây workflow/probe. Xem [đề xuất đang thảo luận](../proposal-custom-grinder-workflow-probing-2026-11-08.md). Thông tin controller OEM còn thiếu không ngăn việc thiết kế bộ điều khiển riêng; code chưa được migration theo đề xuất này.

**Controller direction, 2026-11-08:** Người dùng dự định dùng **SMC600 series + HMI**. [Review manual/code example](../research-smc600-motion-hmi-2026-11-08.md) hỗ trợ hướng BASIC standalone cho cycle/nội suy/probe, HMI nhập recipe và PC engineering/offline khi cần. Chưa chốt mã BAS/firmware/drives/HMI; các phần kiến trúc/source legacy bên dưới chưa được migration.

**Model scope confirmed:** **SMC604-BAS hoặc SMC606-BAS**. Xem [feed/latch/bench spec](../spec-smc604-606-feed-latch-bench-2026-11-08.md) và [BASIC review examples](../../examples/smc600/README.md). Công cụ offline và source review không phải controller backend đã nghiệm thu; firmware/drive/HMI cụ thể vẫn cần xác minh.

---

> **Cập nhật cấu hình đích 2026-11-08:** Người dùng xác nhận **MEIRI/MRCM MR-AE20** và cung cấp ảnh cơ khí/HMI. X/Y mang workhead C và dao; Z mang đầu đá; HMI hiển thị **X/Y/Z/C**, nhãn **MCGS**. Xem [mô tả máy và sổ bằng chứng](../spec-meiri-mr-ae20.md). Code còn A, Mach3 và hai profile đá là prototype legacy; chưa phải cấu hình đã xác nhận của MR-AE20. Các ví dụ legacy ở §10, §12 và §14.1–14.2 được giữ để đối chiếu, không dùng trực tiếp cho máy đích.

## Table of Contents

1. [Executive Summary](#1-executive-summary)
2. [Project Goals & Scope](#2-project-goals--scope)
3. [System Architecture](#3-system-architecture)
4. [Hardware Configuration](#4-hardware-configuration)
5. [Software Architecture](#5-software-architecture)
6. [End Mill Geometry](#6-end-mill-geometry)
7. [Grinding Operations](#7-grinding-operations)
8. [Kinematics & Path Calculation](#8-kinematics--path-calculation)
9. [Touch Probe Integration](#9-touch-probe-integration)
10. [G-code Generation — legacy backend](#10-g-code-generation)
11. [User Interface Design](#11-user-interface-design)
12. [Data Structures](#12-data-structures)
13. [Implementation Phases](#13-implementation-phases)
14. [Testing Strategy](#14-testing-strategy)
15. [References](#15-references)

---

## 1. Executive Summary

### 1.1 Purpose

Grinding Control System hướng tới máy mài lại dao phay theo kết cấu MEIRI/MRCM MR-AE20: ba trục tịnh tiến X/Y/Z và một trục quay dao C. Phần mềm tổ chức tool template, recipe và chu trình, tính chuyển động tương đối dao–đá, preview và đối dao. Backend thực thi cần xác định theo controller thật; Mach3/Mach4 là hướng prototype trước đây, chưa được xác nhận trên MR-AE20.

### 1.2 Key Features

- Mài lại end face của flat end mill (2, 3, 4 flute)
- Đối dao và lưu datum; khả năng đo trước/sau cần xác nhận theo cảm biến/controller
- Tính toán primary và secondary clearance angles
- 3D visualization để preview toolpath
- Vận hành theo recipe; backend NC hoặc motion API được chọn sau khi xác minh controller

### 1.3 Target Users

- Xưởng cơ khí cần mài lại dao phay
- Kỹ thuật viên vận hành máy CNC
- Nhà sản xuất dụng cụ cắt quy mô nhỏ

---

## 2. Project Goals & Scope

### 2.1 Goals

| ID | Goal | Priority |
|----|------|----------|
| G1 | Mài lại end face của flat end mill (2-3-4 flute) | P0 |
| G2 | Tự động đo dao trước và sau khi mài | P0 |
| G3 | Tính toán wheel path chính xác cho primary/secondary clearance | P0 |
| G4 | Recipe/cycle độc lập backend; tích hợp controller đã xác minh | P0 |
| G5 | 3D Visualization để preview và verify toolpath | P1 |
| G6 | Database lưu trữ tool profiles | P2 |

### 2.2 Phase 1 Scope (In Scope)

- **Tool Types:** Flat End Mill only (2, 3, 4 flutes)
- **Operations:** End Face Grinding
  - Primary clearance angle (6-12°)
  - Secondary clearance angle (15-25°)
- **Measurement:** Đối dao; đo chiều dài/đường kính/flute là yêu cầu cần xác minh phần cứng, không phải năng lực đã xác nhận.
- **Output:** Cycle/path đã kiểm tra theo topology X/Y/Z/C; chưa chốt giao thức chạy MR-AE20. NC/Mach chỉ là backend tùy chọn.

Phạm vi danh nghĩa của máy theo bảng U4 là dao Ø4–20 mm, dài 60–140 mm. Danh mục chương trình tùy chọn của hãng gồm bo góc, ball nose, khoan, vát mép và bốn lưỡi chia góc không đều; các mục đó chưa tự trở thành scope Phase 1 của project. Xem [thông số và tùy chọn đã chép từ ảnh](../spec-meiri-mr-ae20.md#23-thông-số-sản-phẩm-trong-ảnh-u4).

### 2.3 Out of Scope (Future Phases)

| Phase | Features |
|-------|----------|
| Phase 2 | Flute regrinding, Peripheral clearance |
| Phase 3 | Ball End Mill support |
| Phase 4 | Drill point grinding |
| Future | Vision-based measurement, OD grinding |

### 2.4 Success Criteria

Các giá trị dưới đây là mục tiêu project, chưa phải kết quả đo hoặc năng lực MR-AE20 đã được xác thực.

1. Có thể mài lại end mill 4-flute với sai số góc < 0.5°
2. Thời gian cycle đo + mài < 5 phút/dao
3. Surface finish đạt Ra < 0.8 μm
4. Recipe/cycle chạy đúng trên backend được lựa chọn sau khi xác minh controller, frame và calibration; nếu dùng NC thì kiểm tra post riêng.

---

## 3. System Architecture

### 3.1 High-Level Architecture

```text
GUI / chọn tool template và recipe
              ↓
Workflow: setup → đối dao → tính path → preview → chu trình
              ↓
Geometry + kinematics theo kết cấu XY mang dao/C, Z mang đá
              ↓
Cycle/path representation độc lập backend
              ↓
Backend được xác minh: motion program/API hoặc NC post
              ↓
Controller nội suy + I/O → drives → X/Y/Z/C
              ↑
     Setter và trạng thái máy
```

Đây là kiến trúc chức năng dự kiến của project. Ảnh MR-AE20 xác nhận HMI MCGS; chưa xác nhận controller, bus/Step-Dir, API hoặc định dạng chương trình bên dưới. Qt/OpenCASCADE và backend Mach trong repo là thành phần prototype PC, không được gán thành phần mềm OEM.

### 3.2 Component Responsibilities

| Component | Responsibility |
|-----------|----------------|
| GUI / Recipe | Chọn họ dao, nạp tham số hợp lệ, hiển thị trạng thái |
| Workflow Manager | Điều phối setup, đối dao, tính toán, preview và chu trình |
| Visualization | Preview dao, đá, workhead và chuyển động tương đối |
| Tool Manager | Lưu template/recipe và kết quả setup |
| Probe Manager | Xử lý datum của setter và phép đo thực sự được phần cứng hỗ trợ |
| Grinding Planner | Lập trình tự facet/pass/flute theo setup đá đã xác định |
| Geometry Engine | Contact geometry và kiểm tra hình học |
| Kinematics Solver | Giải cấu hình X/Y/Z/C với frame, pivot và offsets đã hiệu chuẩn |
| Backend Adapter | Thực thi cycle qua giao thức controller đã xác minh; NC là một lựa chọn |

---

## 4. Hardware Configuration

### 4.1 Machine Target and Mechanical Structure

**Máy đích: MEIRI/MRCM MR-AE20**, theo xác nhận của người dùng. [Specification hiện hành](../spec-meiri-mr-ae20.md) ghi nguồn U1–U3 là ảnh cơ khí/HMI, U4–U5 là hai bảng thông số/tùy chọn người dùng bổ sung, V1 là trang hãng; mọi chi tiết chưa xác minh được đánh dấu tại đó.

```text
Đế → trụ/slide Z → grinding head → spindle + đá
                            └── setter trên/gần đầu đá (*)
Đế → bàn chéo X/Y → workhead C → kẹp dao → dao phay

(*) Điểm gá setter và việc có đi theo Z cần kiểm tra thực tế.
```

X/Y di chuyển dao và tâm C trong mặt bàn; Z nâng/hạ đầu đá. C quay dao quanh đường tâm dao. Chuyển động cắt của spindle đá tách khỏi bốn tọa độ định vị. Chưa có bằng chứng một trục CNC nghiêng đầu đá độc lập; khả năng chỉnh tay góc lắp chưa rõ.

### 4.2 Axis Configuration

| Axis | Type | Moving assembly | Chưa xác minh |
|------|------|-----------------|---------------|
| X | Linear | Bàn chéo mang workhead/dao | Dấu, hướng so với dao, hành trình, resolution |
| Y | Linear | Bàn chéo mang workhead/dao | Thứ tự lắp với X, dấu, hành trình, resolution |
| Z | Linear | Cụm đầu đá trên trụ | Dấu, hành trình, home offset, resolution |
| C | Rotary | Dao quay trong workhead | Đường tâm/pivot, chiều dương, phạm vi và liên động/latch |

Nhãn C lấy theo ảnh/HMI, không đủ để suy ra quay quanh machine Z. Các giá trị ±150/±100 mm và 0.001 mm/0.001° của v1.0 là số giả định, không phải thông số MR-AE20. Số thập phân trên HMI cũng không chứng minh accuracy.

### 4.3 Hardware Evidence

| Component | Mô tả hiện tại |
|-----------|----------------|
| HMI | Nhìn thấy nhãn **MCGS**, tọa độ X/Y/Z/C; chưa rõ mã panel |
| Controller | Chưa biết model, firmware hoặc parser NC; hãng mô tả motion control bốn trục riêng |
| Motors/drives | Chưa rõ model và giao tiếp; không mặc định AC servo Step/Dir |
| Setter | Nhãn `对刀仪` ở gần đầu đá; chưa xác nhận cảm biến, điểm gá và các phép đo |
| Grinding spindle/wheel | Thấy cụm spindle và một đá; profile/vùng abrasive chưa rõ, xem §7.2–7.3 |
| Cơ cấu | Nhìn thấy vít me, ray tuyến tính, che bụi và đế; thiếu kích thước/calibration |

### 4.4 Electrical Interface Status

Chưa có sơ đồ điện hoặc nhãn controller/drives. Pinout parallel-port trong v1.0 là ví dụ cho phương án Mach cũ, không phải pinout MR-AE20; không tiếp tục dùng làm cấu hình máy đích. Chọn bus, I/O mapping, homing và probe latch sau khi đọc manual đúng phần cứng.

### 4.5 Published Specifications and Options

| Hạng mục | Thông số theo bảng U4 |
|---|---|
| Dao | 2/3/4 lưỡi, Ø4–20 mm; chiều dài 60–140 mm |
| Spindle đá | Motor 750 W; tốc độ danh nghĩa 2700 rpm |
| Điện áp | 220 V; chưa rõ pha/tần số |
| Đá | Ø125 × 10 × lỗ Ø32 mm; chưa xác định shape/vùng abrasive |
| Kẹp dao | ER32; tiêu chuẩn 9 collet cỡ chẵn 4–20 mm |
| Khối lượng | 106 kg thiết bị |
| Đóng gói | 750 × 550 × 860 mm; không dùng làm kích thước bao máy |

Thời gian, năng suất theo ca, tuổi thọ đá và toàn bộ [danh mục tùy chọn](../spec-meiri-mr-ae20.md#24-chương-trình-và-phụ-kiện-tùy-chọn) được ghi kèm điều kiện ở specification. Các số công bố chưa phải kết quả nghiệm thu của project. Riêng chương trình bốn lưỡi chia góc không đều yêu cầu danh sách góc C từng lưỡi khi triển khai; không thể mặc định mọi khoảng chia là 90°.

---

## 5. Software Architecture

### 5.1 Technology Stack

Stack phần mềm PC của project; chưa có bằng chứng đây là stack OEM MR-AE20. Tên file như `xyza_kinematics` trong sơ đồ source là tên legacy, không xác nhận mapping trục vật lý.

| Layer | Technology | Purpose |
|-------|------------|---------|
| Language (High) | Python 3.10+ | UI, workflow, scripting |
| Language (Core) | C++17 | Performance-critical algorithms |
| Binding | pybind11 | Python-C++ interface |
| GUI Framework | PyQt6 / PySide6 | Cross-platform UI |
| 3D Rendering | OpenGL 3.3+ | Hardware-accelerated graphics |
| Geometry | OpenCASCADE 7.7+ | CAD kernel, BREP operations |
| Math | Eigen 3.4+ | Linear algebra, matrices |
| Math (Python) | NumPy, SciPy | Numerical computations |
| Build | CMake 3.20+ | Cross-platform build |
| Package | Poetry / pip | Python dependency management |

### 5.2 Directory Structure

```
Grinding_control/
├── docs/
│   ├── plans/                    # Design documents
│   ├── api/                      # API documentation
│   └── user_manual/              # User documentation
├── src/
│   ├── core/                     # C++ core library
│   │   ├── geometry/             # Geometry calculations
│   │   │   ├── endmill.cpp/.h
│   │   │   ├── grinding_wheel.cpp/.h
│   │   │   └── intersection.cpp/.h
│   │   ├── kinematics/           # Machine kinematics
│   │   │   ├── xyza_kinematics.cpp/.h
│   │   │   └── transforms.cpp/.h
│   │   ├── path/                 # Path calculation
│   │   │   ├── endface_path.cpp/.h
│   │   │   └── path_optimizer.cpp/.h
│   │   └── bindings/             # pybind11 bindings
│   │       └── py_grinding.cpp
│   ├── app/                      # Python application
│   │   ├── __init__.py
│   │   ├── main.py               # Entry point
│   │   ├── gui/                  # Qt GUI
│   │   │   ├── main_window.py
│   │   │   ├── tool_setup_widget.py
│   │   │   ├── grind_control_widget.py
│   │   │   └── viewport_3d.py
│   │   ├── managers/             # Business logic
│   │   │   ├── tool_manager.py
│   │   │   ├── probe_manager.py
│   │   │   └── grind_planner.py
│   │   ├── gcode/                # G-code generation
│   │   │   ├── generator.py
│   │   │   └── mach_post.py
│   │   └── utils/                # Utilities
│   │       ├── config.py
│   │       └── logger.py
├── tests/
│   ├── cpp/                      # C++ unit tests
│   └── python/                   # Python tests
├── resources/
│   ├── icons/                    # UI icons
│   ├── shaders/                  # OpenGL shaders
│   └── tool_library/             # Predefined tool profiles
├── CMakeLists.txt
├── pyproject.toml
└── README.md
```

### 5.3 Module Dependencies

```
┌─────────────────────────────────────────────────────────────┐
│                        main.py                               │
└───────────────────────────┬─────────────────────────────────┘
                            │
        ┌───────────────────┼───────────────────┐
        ▼                   ▼                   ▼
┌───────────────┐   ┌───────────────┐   ┌───────────────┐
│  main_window  │   │  viewport_3d  │   │    config     │
└───────┬───────┘   └───────┬───────┘   └───────────────┘
        │                   │
        ▼                   ▼
┌───────────────┐   ┌───────────────┐
│   managers/   │   │  py_grinding  │◄── C++ bindings
│  - tool_mgr   │   │   (pybind11)  │
│  - probe_mgr  │   └───────┬───────┘
│  - grind_plan │           │
└───────┬───────┘           ▼
        │           ┌───────────────┐
        │           │   C++ Core    │
        │           │  - geometry   │
        │           │  - kinematics │
        │           │  - path       │
        ▼           └───────────────┘
┌───────────────┐
│    gcode/     │
│  - generator  │
│  - mach_post  │
└───────────────┘
```

---

## 6. End Mill Geometry

### 6.1 End Mill Parameters

```
                    ◄─── Diameter (D) ───►

        ┌───────────────────────────────────┐
        │           ╱           ╲           │
        │         ╱   Primary     ╲         │
        │       ╱    Clearance     ╲        │ ▲
        │     ╱       (α1)          ╲       │ │
        │   ╱                        ╲      │ │ End Face
        │ ╱   Secondary Clearance     ╲     │ │ Height
        │╱          (α2)               ╲    │ ▼
        ├───────────────────────────────────┤
        │░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░│
        │░░░░░░░░░░ Flute ░░░░░░░░░░░░░░░░░│
        │░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░│ ▲
        │░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░│ │
        │░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░│ │ Flute
        │░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░│ │ Length
        │░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░│ │
        │░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░│ ▼
        │                                   │
        │            Shank                  │
        │                                   │
        └───────────────────────────────────┘
```

### 6.2 Parameter Definitions

| Parameter | Symbol | Typical Range | Unit | Description |
|-----------|--------|---------------|------|-------------|
| Diameter | D | 3 - 25 | mm | Cutting diameter |
| Number of Flutes | N | 2, 3, 4 | - | Number of cutting edges |
| Helix Angle | β | 30 - 45 | ° | Angle of flute helix |
| Primary Clearance | α1 | 6 - 12 | ° | First relief angle |
| Secondary Clearance | α2 | 15 - 25 | ° | Second relief angle |
| Primary Land Width | w1 | 0.5 - 2.0 | mm | Width of primary facet |
| Core Diameter | Dc | 0.5D - 0.7D | mm | Web thickness |
| Flute Length | Lf | 2D - 4D | mm | Cutting length |
| Overall Length | L | 50 - 150 | mm | Total tool length |

### 6.3 End Face Geometry (Top View)

```
                4-Flute End Mill (Top View)

                         Flute 1
                           │
                           │  α1 (Primary)
                       ╲   │   ╱
                        ╲  │  ╱  α2 (Secondary)
                         ╲ │ ╱
                          ╲│╱
           Flute 2 ────────●──────── Flute 4
                          ╱│╲
                         ╱ │ ╲
                        ╱  │  ╲
                       ╱   │   ╲
                           │
                        Flute 3

        Rotation direction: Counter-clockwise (when viewed from top)
        Flute spacing: 360° / N = 90° for 4-flute
```

### 6.4 Data Structure

```python
@dataclass
class EndMillParams:
    # Basic dimensions
    diameter: float              # mm
    num_flutes: int             # 2, 3, or 4
    flute_length: float         # mm
    overall_length: float       # mm
    shank_diameter: float       # mm

    # Angles
    helix_angle: float          # degrees
    primary_clearance: float    # degrees (target)
    secondary_clearance: float  # degrees (target)

    # Land widths
    primary_land_width: float   # mm

    # Measured values (from probe)
    actual_diameter: float = None
    actual_length: float = None
    flute_positions: List[float] = None  # Angular positions
    wear_amount: float = None            # mm worn from end
```

---

## 7. Grinding Operations

### 7.1 End Face Grinding Process

Phạm vi project vẫn là flat end mill 2/3/4 flute, primary/secondary end-face clearance. Đây là luồng dự kiến, chưa xác nhận trình tự riêng của firmware MR-AE20:

1. Gá dao trong workhead C, chọn recipe và setup đá đã xác định.
2. Đối dao; dùng kết quả đo chỉ khi phép đo/cảm biến đã được xác minh.
3. Tính chuyển động tương đối và kiểm tra contact/sweep/va chạm.
4. Tiếp cận theo vùng an toàn đã hiệu chuẩn; đặt góc lưỡi C theo datum.
5. Mài các facet/pass trong phạm vi hình học đã kiểm chứng; rút trước khi đổi lưỡi.
6. Lặp các lưỡi, kết thúc và kiểm tra kết quả nếu có phương tiện đo phù hợp.

Index từng lưỡi là chiến lược Phase 1; chưa kết luận MR-AE20 giữ C đứng yên hay liên động C trong mọi đoạn mài. Không mặc định tăng Z luôn rút an toàn vì Z mang cả cụm đầu đá.

### 7.2 Grinding Wheel Setup

Ảnh cơ khí cho thấy đá trên spindle của đầu đá Z; chưa đủ để chốt shape hoặc mặt abrasive làm việc. Xem [phân biệt đá thực với assumption trong source](../spec-meiri-mr-ae20.md#3-đá-mài-điều-đã-biết-và-phần-cần-đo).

`create_default_2wheel_config()` vẫn giả định 1A1 cho END_FACE, 12V9 cho clearance và thay đá thủ công. Đây là cấu hình prototype; không lấy nó làm bằng chứng máy đích có hai đá hoặc bắt buộc dùng 12V9. Chưa xác nhận số đá toàn máy, cơ cấu đổi đá hoặc profile chuyên dụng.

### 7.3 Wheel Parameters

Kích thước và thông số spindle danh nghĩa của hãng được ghi kèm nguồn tại specification. Những dữ liệu còn thiếu để tính path gồm: tiết diện đá, vùng abrasive, bán kính mép, góc lắp, datum và kích thước sau dressing. Grit, bond, tốc độ/feed/lượng ăn cho job phải xác minh riêng; không dùng các khoảng “typical” của v1.0 làm thông số MR-AE20.

---

## 8. Kinematics & Path Calculation

### 8.1 Coordinate Systems

- M: machine frame gắn với đế, hướng/dấu cần đo.
- T: tool frame gắn với dao; có thể chọn local z theo đường tâm dao.
- W: wheel frame gắn với đầu đá/profile đã hiệu chuẩn.
- P: setter frame; quan hệ với carriage Z cần kiểm tra điểm gá.

Tên tọa độ HMI là X/Y/Z/C. Không đồng nhất tool z, machine Z và tên C. Tâm quay C dịch theo X/Y; wheel frame dịch theo Z.

### 8.2 Transformation Model

Quy ước `^M T_T` đưa tọa độ tool sang machine; `^M T_W` đưa wheel sang machine:

```text
^M T_T(X,Y,C) = T_workhead(X,Y) · T_C_mount · R_about_tool_axis(C) · T_tool_mount
^M T_W(Z)     = T_Z_head(Z) · T_spindle_mount · T_wheel_mount
^T T_W        = inverse(^M T_T) · ^M T_W
```

Đây là cấu trúc phụ thuộc biến, chưa phải ma trận số. Cần hướng, pivot, dấu và offsets thực. `Rz(C)` chỉ hợp lệ trong frame local có z trùng đường tâm quay và có transform gá tương ứng; không đổi máy móc `Rz(A)` của v1.0 thành `Rz(C)` trong machine frame.

### 8.3 End Face Contact Geometry

Mỗi facet phải được định nghĩa trong tool frame với normal, vùng land và cạnh lưỡi. Điều kiện tiếp xúc phụ thuộc profile/vùng làm việc của đá, góc gá và chuyển động tương đối. Chưa chứng minh dịch Y có thể thay một bậc tự do nghiêng đá độc lập hoặc tạo mọi clearance angle.

Các paper flute/taper không phải thuật toán end-face đã kiểm chứng cho MR-AE20; xem [review paper](../research-paper-machine-fit-2026-11-08.md).

### 8.4 Wheel Position Calculation Status

Công thức v1.0 chỉ dùng đường kính dao/đá, góc clearance, flute angle và z-depth chưa đủ mô tả contact 3D. Không dùng công thức đó làm IK của máy đích. Đầu vào còn cần profile đá, mặt abrasive, frame gá, C-axis line/pivot và datum đo.

Bài toán cần giải là cấu hình `q = (X,Y,Z,C)` tạo quan hệ `^T T_W` phù hợp với facet, rồi kiểm tra sweep và va chạm. Kết quả vị trí trong tool frame không được xuất trực tiếp thành machine coordinates; góc index lưỡi cũng không được tính hai lần trong hình học và C.

### 8.5 Path Generation Contract

Chuỗi tính toán dự kiến:

```text
Template/recipe hợp lệ + profile đá + calibration + datum lưỡi
    → định nghĩa facet và tiếp xúc trong tool frame
    → giải q=(X,Y,Z,C) với giới hạn máy
    → kiểm tra swept volume, land và va chạm
    → sắp xếp approach/grind/retract/index theo cycle
    → preview và backend đã được xác minh
```

Chưa có path đã được kiểm nghiệm trên MR-AE20. Safe position là một cấu hình/đường rút đã kiểm tra cả dao, đá, setter và workhead; không mặc định chỉ một `safe_z` chung là đủ.

---

## 9. Touch Probe Integration

### 9.1 Setter Placement

Ảnh U1 đặt `对刀仪` trên/gần cụm đầu đá. Giả định probe cố định trên bệ của v1.0 được thay bằng **vị trí cần xác minh theo điểm gá**. Nếu setter bắt trên carriage Z:
```text
^M T_P(Z) = T_Z_head(Z) · T_setter_mount
^T T_P    = inverse(^M T_T(X,Y,C)) · ^M T_P(Z)
```

Nếu gá khác, dùng chuỗi cơ khí thực tế. X/Y mang dao; Z mang đầu đá và có thể cả setter. Không diễn giải chu trình là dao hạ theo Z xuống một probe cố định.

### 9.2 Measurement Capabilities to Verify

| Chức năng | Trạng thái |
|---|---|
| Đối dao | Có nhãn setter và nút `对刀`; chưa biết trình tự/cảm biến |
| Đo chiều dài | Yêu cầu project; chưa xác nhận hướng tiếp cận và datum |
| Đo đường kính | Chưa chứng minh tiếp cận được hai phía hoặc bù stylus/pretravel |
| Dò góc flute | Chưa xác nhận rotary probe/latch và khả năng đọc C tại trigger |

Không giữ các ví dụ `G38.2 Z-50`/`G38.2 A50` như chu trình MR-AE20. Việc thay chuỗi G38.2 thành G31 không xác nhận controller hỗ trợ đo quay. Kết quả đo phải được tính từ transforms, hình học sensor, datum và calibration, thay cho công thức chênh tọa độ chưa bù.

### 9.3 Integration Requirements

Trước khi triển khai cần biết loại input, polarity, latch, timeout/travel bound, hướng tiếp cận/rút và hành vi khi lỗi. Probe manager nhận dữ liệu đúng backend đã xác minh và lưu frame của kết quả; không hard-code một `probe_position` trong machine frame khi setter đi theo Z.

---

## 10. G-code Generation

**Legacy / optional backend:** Toàn bộ ví dụ §10 giữ theo prototype Mach/XYZA của v1.0, chưa áp dụng cho MR-AE20 và không phải chương trình để chạy máy. Tọa độ, RPM, safe Z, trục A, pin probe và cú pháp macro là giả định minh họa. Chưa xác nhận MR-AE20 nhận NC ngoài hoặc có G-code parser. Tích hợp thật cần controller manual, mapping C và hiệu chuẩn theo §8–9; không chỉ đổi ký tự A thành C.

`G0 X0 Y0 A0` bên dưới chỉ về zero của hệ tọa độ đang dùng, không xác nhận machine home. Các lệnh probe phải kiểm tra theo controller/plugin cụ thể, không dùng thay chuỗi G38.2→G31 như một bảo đảm tương thích.

### 10.1 G-code Structure

```gcode
; ================================================
; GRINDING CONTROL SYSTEM - Generated G-code
; Tool: 4-Flute End Mill, D=10mm
; Operation: End Face Grinding
; Date: 2026-02-01
; ================================================

; --- INITIALIZATION ---
G21                     ; Metric units (mm)
G90                     ; Absolute positioning
G17                     ; XY plane
M3 S3500               ; Spindle ON at 3500 RPM

; --- SAFETY MOVE ---
G0 Z50                  ; Rapid to safe Z

; --- FLUTE 1 (Position: 0°) ---
G0 A0                   ; Index to flute 1
G0 X15.5 Y0            ; Position wheel for primary clearance
G0 Z5                   ; Approach
G1 Z0.1 F100           ; Plunge to grinding depth
G1 X16.5 F200          ; Grind primary clearance
G1 X17.5 Z-0.5 F200    ; Grind secondary clearance
G0 Z50                  ; Retract

; --- FLUTE 2 (Position: 90°) ---
G0 A90                  ; Index to flute 2
; ... (similar pattern)

; --- FLUTE 3 (Position: 180°) ---
G0 A180
; ...

; --- FLUTE 4 (Position: 270°) ---
G0 A270
; ...

; --- FINISH ---
G0 Z50                  ; Safe retract
M5                      ; Spindle OFF
G0 X0 Y0 A0            ; Legacy work-coordinate zero, not machine homing
M30                     ; Program end
```

### 10.2 G-code Generator Class

```python
class GCodeGenerator:
    def __init__(self, config: MachineConfig):
        self.config = config
        self.lines = []
        self.line_number = 10

    def add_comment(self, comment: str):
        self.lines.append(f"; {comment}")

    def add_line(self, code: str, comment: str = None):
        line = f"N{self.line_number} {code}"
        if comment:
            line += f"  ; {comment}"
        self.lines.append(line)
        self.line_number += 10

    def rapid(self, x=None, y=None, z=None, a=None):
        coords = self._format_coords(x, y, z, a)
        self.add_line(f"G0 {coords}")

    def feed(self, x=None, y=None, z=None, a=None, f=None):
        coords = self._format_coords(x, y, z, a)
        feed_str = f" F{f}" if f else ""
        self.add_line(f"G1 {coords}{feed_str}")

    def _format_coords(self, x, y, z, a) -> str:
        parts = []
        if x is not None: parts.append(f"X{x:.3f}")
        if y is not None: parts.append(f"Y{y:.3f}")
        if z is not None: parts.append(f"Z{z:.3f}")
        if a is not None: parts.append(f"A{a:.3f}")
        return " ".join(parts)

    def generate_header(self, tool: EndMillParams, operation: str):
        self.add_comment("=" * 50)
        self.add_comment("GRINDING CONTROL SYSTEM - Generated G-code")
        self.add_comment(f"Tool: {tool.num_flutes}-Flute End Mill, D={tool.diameter}mm")
        self.add_comment(f"Operation: {operation}")
        self.add_comment(f"Date: {datetime.now().strftime('%Y-%m-%d %H:%M')}")
        self.add_comment("=" * 50)
        self.lines.append("")

    def generate_init(self):
        self.add_line("G21", "Metric units")
        self.add_line("G90", "Absolute positioning")
        self.add_line("G17", "XY plane")
        self.add_line(f"M3 S{self.config.spindle_speed}", "Spindle ON")
        self.lines.append("")

    def generate_footer(self):
        self.lines.append("")
        self.add_comment("--- FINISH ---")
        self.add_line(f"G0 Z{self.config.safe_z}", "Safe retract")
        self.add_line("M5", "Spindle OFF")
        self.add_line("G0 X0 Y0 A0", "Legacy work-coordinate zero, not machine homing")
        self.add_line("M30", "Program end")

    def save(self, filepath: str):
        with open(filepath, 'w') as f:
            f.write('\n'.join(self.lines))
```

### 10.3 Mach3/4 Post-Processor

```python
class MachPostProcessor:
    """Post-processor specific to Mach3/Mach4"""

    # Mach-specific settings
    PROBE_CODE = "G31"          # Mach uses G31 for probing
    PROBE_INPUT_PIN = 10        # Parallel port pin for probe

    def __init__(self):
        self.use_line_numbers = True
        self.decimal_places = 3

    def process(self, gcode_lines: List[str]) -> List[str]:
        """Convert generic G-code to Mach-specific format"""
        processed = []

        for line in gcode_lines:
            # Convert probe commands
            if "G38.2" in line:
                line = line.replace("G38.2", self.PROBE_CODE)

            # Add any Mach-specific modifications
            line = self._format_numbers(line)

            processed.append(line)

        return processed

    def add_probe_macro(self) -> List[str]:
        """Generate Mach probing macro"""
        return [
            "; --- PROBING MACRO ---",
            f"#1000 = 0  ; Probe result X",
            f"#1001 = 0  ; Probe result Y",
            f"#1002 = 0  ; Probe result Z",
            f"#1003 = 0  ; Probe result A",
        ]
```

---

## 11. User Interface Design

### 11.1 Target HMI Observations and Project UI

Ảnh người dùng cho thấy HMI **MCGS** với các trang/chức năng:

| Nhóm | Nội dung đã thấy |
|---|---|
| Monitor | X/Y/Z (mm), C (độ), loại dao, thời gian, trạng thái, log |
| Manual | Jog, điều khiển spindle đá, về gốc, đối dao |
| Recipe | Các nút đường kính 4/6/8/10/12/14/16/18/20 mm |
| Configuration | Menu tham số, I/O và người dùng/login |

Chưa nhìn thấy nội dung đầy đủ trang tham số. Không coi các trường clearance/land/feed trong GUI repo là bản sao HMI MR-AE20 hoặc suy ra các đường kính trung gian bị cấm. Nhãn MCGS chưa xác định PLC/motion controller phía sau.

UI project tổ chức quanh tool template → recipe → setup/đối dao → preview → cycle/status. Tọa độ trình bày theo máy đích là C; source còn A cần audit riêng khi triển khai. Những class Qt/OpenGL bên dưới là ví dụ prototype PC, không phải source HMI OEM.

### 11.2 Widget Classes

```python
# main_window.py
class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Grinding Control System")
        self.resize(1280, 800)

        # Central widget with splitter
        splitter = QSplitter(Qt.Horizontal)

        # Left panel - Parameters
        left_panel = QWidget()
        left_layout = QVBoxLayout(left_panel)
        left_layout.addWidget(ToolParametersWidget())
        left_layout.addWidget(WheelParametersWidget())
        left_layout.addWidget(MeasuredValuesWidget())
        left_layout.addWidget(QPushButton("Measure Tool"))

        # Right panel - 3D View + Log
        right_panel = QWidget()
        right_layout = QVBoxLayout(right_panel)
        right_layout.addWidget(Viewport3DWidget(), stretch=3)
        right_layout.addWidget(OperationLogWidget(), stretch=1)

        splitter.addWidget(left_panel)
        splitter.addWidget(right_panel)
        splitter.setSizes([300, 980])

        self.setCentralWidget(splitter)

        # Toolbar
        self._create_toolbar()

        # Status bar
        self.statusBar().showMessage("Ready")
```

### 11.3 3D Viewport (OpenGL)

```python
# viewport_3d.py
class Viewport3DWidget(QOpenGLWidget):
    def __init__(self):
        super().__init__()
        self.rotation = [0, 0, 0]
        self.zoom = 1.0
        self.pan = [0, 0]

        # Display objects
        self.endmill_mesh = None
        self.wheel_mesh = None
        self.toolpath_lines = None

        # Display flags
        self.show_tool = True
        self.show_wheel = True
        self.show_path = True

    def initializeGL(self):
        glClearColor(0.2, 0.2, 0.2, 1.0)
        glEnable(GL_DEPTH_TEST)
        glEnable(GL_LIGHTING)
        glEnable(GL_LIGHT0)

    def paintGL(self):
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT)

        # Setup camera
        self._setup_camera()

        # Draw objects
        if self.show_tool and self.endmill_mesh:
            self._draw_endmill()

        if self.show_wheel and self.wheel_mesh:
            self._draw_wheel()

        if self.show_path and self.toolpath_lines:
            self._draw_toolpath()

    def set_endmill(self, params: EndMillParams):
        """Generate and set end mill mesh from parameters"""
        self.endmill_mesh = self._generate_endmill_mesh(params)
        self.update()

    def set_toolpath(self, path: List[PathPoint]):
        """Set toolpath for visualization"""
        self.toolpath_lines = [(p.x, p.y, p.z) for p in path]
        self.update()
```

---

## 12. Data Structures

### 12.1 Core Data Classes

**Legacy schema:** Các dataclass/YAML §12.1–12.2 phản ánh thiết kế PC v1.0: `a`, `mach3`, probe cố định, wheel width/RPM và giới hạn giả định. Chúng chưa phải cấu hình MR-AE20; không nạp nguyên ví dụ để chạy máy. Schema triển khai cần thể hiện X/Y mang workhead, Z mang đầu đá, C-axis line/pivot, frame gá setter, profile abrasive và controller chưa xác định. Đợt này chỉ cập nhật Markdown, chưa migration source/config.

```python
# data_types.py
from dataclasses import dataclass, field
from typing import List, Optional
from enum import Enum

class ToolType(Enum):
    FLAT_ENDMILL = "flat_endmill"
    BALL_ENDMILL = "ball_endmill"
    DRILL = "drill"

class OperationType(Enum):
    END_FACE = "end_face"
    FLUTE = "flute"
    PERIPHERAL = "peripheral"
    OD = "od"

@dataclass
class Point3D:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0

@dataclass
class PathPoint:
    x: float
    y: float
    z: float
    a: float
    feed_rate: Optional[float] = None
    is_rapid: bool = False
    comment: str = ""

@dataclass
class EndMillParams:
    # Identity
    name: str = ""
    tool_type: ToolType = ToolType.FLAT_ENDMILL

    # Dimensions
    diameter: float = 10.0          # mm
    num_flutes: int = 4
    flute_length: float = 25.0      # mm
    overall_length: float = 75.0    # mm
    shank_diameter: float = 10.0    # mm

    # Angles
    helix_angle: float = 30.0       # degrees
    primary_clearance: float = 8.0  # degrees
    secondary_clearance: float = 20.0  # degrees

    # Lands
    primary_land_width: float = 1.0  # mm

    # Measured values
    measured_diameter: Optional[float] = None
    measured_length: Optional[float] = None
    flute_positions: List[float] = field(default_factory=list)
    wear_amount: Optional[float] = None

@dataclass
class WheelParams:
    diameter: float = 125.0         # mm
    width: float = 15.0             # mm
    spindle_speed: int = 3500       # RPM
    grit: int = 120

@dataclass
class GrindingParams:
    depth_of_cut: float = 0.05      # mm per pass
    feed_rate: float = 200.0        # mm/min
    plunge_rate: float = 50.0       # mm/min
    spark_out_passes: int = 2
    coolant_on: bool = True

@dataclass
class MachineConfig:
    # Axis limits
    x_min: float = -150.0
    x_max: float = 150.0
    y_min: float = -100.0
    y_max: float = 100.0
    z_min: float = -100.0
    z_max: float = 100.0
    a_min: float = 0.0
    a_max: float = 360.0

    # Safe positions
    safe_z: float = 50.0

    # Speeds
    rapid_rate: float = 5000.0      # mm/min
    spindle_speed: int = 3500       # RPM

    # Probe
    probe_position: Point3D = field(default_factory=lambda: Point3D(100, 0, 50))
    probe_feed: float = 100.0       # mm/min

@dataclass
class GrindingJob:
    """Complete grinding job specification"""
    tool: EndMillParams
    wheel: WheelParams
    grinding: GrindingParams
    machine: MachineConfig
    operations: List[OperationType] = field(default_factory=list)

    # Generated data
    toolpath: List[PathPoint] = field(default_factory=list)
    gcode: str = ""

    # Results
    pre_measure: Optional[dict] = None
    post_measure: Optional[dict] = None
    status: str = "pending"
```

### 12.2 Configuration File Format

```yaml
# config.yaml
machine:
  name: "4-Axis Tool Grinder"
  controller: "mach3"

  axes:
    x: { min: -150, max: 150, home: 0 }
    y: { min: -100, max: 100, home: 0 }
    z: { min: -100, max: 100, home: 50 }
    a: { min: 0, max: 360, home: 0 }

  safe_z: 50
  rapid_rate: 5000

probe:
  type: "touch"
  position: { x: 100, y: 0, z: 50 }
  diameter: 4.0
  feed_rate: 100

wheel:
  default_diameter: 125
  default_width: 15
  default_speed: 3500

grinding:
  default_doc: 0.05
  default_feed: 200
  spark_out_passes: 2

paths:
  gcode_output: "./output"
  tool_library: "./resources/tool_library"
```

---

## 13. Implementation Phases

Các bảng là roadmap thiết kế, không xác nhận tiến độ implementation hoặc tích hợp máy thật. Trước các bước motion cần chốt controller, profile đá và calibration MR-AE20.

### Phase 1: Foundation

| Task | Description | Priority |
|------|-------------|----------|
| 1.1 | Project setup (CMake, Python env) | P0 |
| 1.2 | Basic Qt application structure | P0 |
| 1.3 | End mill parameter input UI | P0 |
| 1.4 | Basic OpenGL viewport (static view) | P1 |
| 1.5 | Configuration file loading | P1 |

### Phase 2: Core Geometry

| Task | Description | Priority |
|------|-------------|----------|
| 2.1 | C++ geometry classes (EndMill, Wheel) | P0 |
| 2.2 | Wheel position calculation algorithm | P0 |
| 2.3 | pybind11 bindings | P0 |
| 2.4 | Unit tests for geometry | P1 |

### Phase 3: Path Generation

| Task | Description | Priority |
|------|-------------|----------|
| 3.1 | End face grinding path algorithm | P0 |
| 3.2 | Path optimization | P1 |
| 3.3 | Collision detection (basic) | P1 |
| 3.4 | Path visualization in viewport | P0 |

### Phase 4: Execution Backend

| Task | Description | Priority |
|------|-------------|----------|
| 4.1 | Cycle/path representation độc lập backend | P0 |
| 4.2 | Xác minh và tích hợp backend controller thực tế | P0 |
| 4.3 | NC post/preview nếu backend được chọn có hỗ trợ | P1 |
| 4.4 | Export recipe/job và dữ liệu backend phù hợp | P1 |

### Phase 5: Probing

| Task | Description | Priority |
|------|-------------|----------|
| 5.1 | Probe manager class | P0 |
| 5.2 | Tool length probing cycle | P0 |
| 5.3 | Diameter probing cycle | P0 |
| 5.4 | Flute detection | P1 |
| 5.5 | Integration with UI | P0 |

### Phase 6: Integration & Testing

| Task | Description | Priority |
|------|-------------|----------|
| 6.1 | End-to-end workflow | P0 |
| 6.2 | Machine simulation testing | P1 |
| 6.3 | Real machine testing | P0 |
| 6.4 | Bug fixes and refinement | P0 |

---

## 14. Testing Strategy

### 14.1 Unit Tests

Ví dụ §14.1–14.2 là test sketch legacy, chưa chứng minh công thức/path đúng cho MR-AE20. Khi triển khai phải thay kỳ vọng từ mô hình tiếp xúc/frame đã kiểm chứng; không chỉ kiểm tra công thức bằng chính công thức đó.

```python
# tests/python/test_geometry.py
import pytest
from grinding_core import EndMill, Wheel, calculate_wheel_position

class TestWheelPosition:
    def test_primary_clearance_position(self):
        """Test wheel position for 8° primary clearance"""
        tool = EndMill(diameter=10.0, num_flutes=4)
        wheel = Wheel(diameter=125.0)

        x, y, z, a = calculate_wheel_position(
            tool_diameter=10.0,
            wheel_diameter=125.0,
            clearance_angle=8.0,
            flute_position=0.0,
            z_depth=0.0
        )

        # Verify position is geometrically correct
        assert x > 0  # Wheel should be offset
        assert abs(a) < 0.001  # A should be at flute position

    def test_all_flutes_coverage(self):
        """Ensure all flutes get valid positions"""
        tool = EndMill(diameter=10.0, num_flutes=4)

        for flute in range(4):
            flute_angle = flute * 90.0
            x, y, z, a = calculate_wheel_position(
                tool_diameter=10.0,
                wheel_diameter=125.0,
                clearance_angle=8.0,
                flute_position=flute_angle,
                z_depth=0.0
            )
            assert abs(a - flute_angle) < 0.001
```

### 14.2 Integration Tests

```python
# tests/python/test_workflow.py
class TestGrindingWorkflow:
    def test_complete_workflow(self):
        """Test complete measure → calculate → generate workflow"""
        # Setup
        tool = EndMillParams(diameter=10.0, num_flutes=4)
        wheel = WheelParams(diameter=125.0)
        config = MachineConfig()

        # Simulate measurement
        tool.measured_diameter = 9.98
        tool.measured_length = 75.2
        tool.flute_positions = [0.0, 90.1, 180.0, 270.2]

        # Generate path
        planner = GrindingPlanner(tool, wheel, config)
        path = planner.generate_endface_path()

        assert len(path) > 0
        assert all(isinstance(p, PathPoint) for p in path)

        # Generate G-code
        generator = GCodeGenerator(config)
        gcode = generator.generate(path)

        assert "G0" in gcode  # Has rapid moves
        assert "G1" in gcode  # Has feed moves
        assert "M30" in gcode  # Has program end
```

### 14.3 Simulation Testing

- Kiểm tra relative transforms: X/Y dịch dao/C, Z dịch đầu đá, C quay quanh tool-axis line đã hiệu chuẩn.
- Mô phỏng contact/swept volume với profile abrasive thật và các facet/land cần tạo.
- Kiểm tra dao, workhead, đá, setter và vùng rút/index; NC viewer thông thường chưa đủ xác nhận grinding geometry bốn trục.
- Kiểm tra backend bằng chế độ offline/simulation đúng controller khi có manual và tích hợp; Mach simulation chỉ dành cho backend Mach tùy chọn.

### 14.4 Machine Testing Checklist

Checklist dưới đây là kế hoạch cho lần triển khai riêng, chưa được thực hiện trong đợt sửa tài liệu:

- [ ] Xác minh frame, dấu, giới hạn, home, C-axis line và các offsets
- [ ] Kiểm tra dừng/override và trạng thái input của setter
- [ ] Hiệu chuẩn và thử chức năng đối dao/đo thực sự được hỗ trợ
- [ ] Dry run theo đường rút đã kiểm tra, giới hạn tốc độ và single-step
- [ ] Thử một lưỡi, đo facet/land rồi mới thử toàn bộ dao
- [ ] Đo chất lượng, sai số và cycle time so với mục tiêu

---

## 15. References

### 15.1 Research Papers

Xem [review 5 PDF và giới hạn chuyển giao sang MR-AE20](../research-paper-machine-fit-2026-11-08.md). Số trục giống nhau không chứng minh topology/nguyên công tương thích.

1. Yang J P, Wang L M, et al. "A novel approach to wheel path generation for 4-axis CNC flank grinding of conical end-mills" - Int J Adv Manuf Technol, 2020

2. Li G C, Zhou H G, et al. "An intelligent wheel position searching algorithm for cutting tool grooves" - Int J Machine Tools and Manufacture, 2017

3. Wasif M, Iqbal S A, et al. "Optimization of simplified grinding wheel geometry for accurate generation of end-mill cutters" - Int J Adv Manuf Technol, 2019

4. Xiao S L, Wang L M, et al. "A new and accurate mathematical model for CNC programming of 4Y1 wheels in flute grinding" - J Manufacturing Science and Engineering, 2013

### 15.2 Technical Resources

- [Specification MR-AE20 và bằng chứng ảnh](../spec-meiri-mr-ae20.md)
- [Nghiên cứu recipe/HMI/controller](../research-chinese-parametric-tool-grinders-2026-11-08.md)
- [MR-AE20: vận hành, điều khiển và thuật toán trong paper](../research-mr-ae20-operation-control-algorithms-2026-11-08.md)
- [Trang sản phẩm chính hãng MR-AE20](https://www.zjmrjx.com/products/xdymj/1026.html)

- OpenCASCADE Documentation: https://dev.opencascade.org/doc/
- Mach3/Mach4 G-code Reference
- Touch Probe Integration Guide (Mach Support)

### 15.3 Standards

- ISO 6983: G-code standard
- ISO 1641: End mills terminology and dimensions

---

## Appendix A: G-code Reference

Phụ lục này là danh mục của phương án NC legacy, chưa phải lệnh được MR-AE20 hỗ trợ. Hành vi cụ thể phụ thuộc manual/controller/backend được chọn.

### Legacy G-code Examples

| Code | Description |
|------|-------------|
| G0 | Rapid positioning |
| G1 | Linear interpolation |
| G2/G3 | Circular interpolation |
| G17 | XY plane selection |
| G21 | Metric units |
| G28 | Return to controller-defined reference; verify modal state and manual |
| G31 | Probe (Mach) |
| G38.2 | Probe toward workpiece |
| G90 | Absolute positioning |
| G91 | Incremental positioning |

### Legacy M-code Examples

| Code | Description |
|------|-------------|
| M3 | Spindle ON (CW) |
| M5 | Spindle OFF |
| M8 | Coolant ON |
| M9 | Coolant OFF |
| M30 | Program end |

---

## Appendix B: Glossary

| Term | Definition |
|------|------------|
| Clearance Angle | Góc sau - angle between cutting face and workpiece |
| Flute | Rãnh xoắn - helical groove on cutting tool |
| Helix Angle | Góc xoắn - angle of flute helix |
| Land | Mặt sau - surface behind cutting edge |
| Rake Angle | Góc trước - angle of cutting face |
| Wheel Path | Đường đi đá mài - trajectory of grinding wheel |

---

*End of Document*
