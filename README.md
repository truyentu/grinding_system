# Grinding Control System

Phần mềm cho máy mài lại dao phay **tự chế theo kết cấu MEIRI/MRCM MR-AE20**: bàn XY mang workhead/dao quay C, trục Z mang đầu đá. Ảnh máy tham chiếu cho thấy HMI MCGS và các recipe đường kính.

Xem [mô tả máy tham chiếu và bằng chứng ảnh](docs/spec-meiri-mr-ae20.md) và [đề xuất workflow/probe](docs/proposal-custom-grinder-workflow-probing-2026-11-08.md). Controller đích là **SMC604-BAS hoặc SMC606-BAS + HMI**. Application hiện là prototype còn dùng A/Mach3 và cấu hình hai profile đá; chưa tích hợp backend SMC. Đã có [tool offline và BASIC review copies](examples/smc600/README.md), chưa compile/nạp chạy controller.

## Prototype and project scope

- End face grinding for flat end mills (2, 3, 4 flute)
- Tool setting/measurement workflow; actual sensor capabilities remain to be verified
- 3D visualization of toolpath
- Legacy G-code generation for Mach3/Mach4; SMC604/606-BAS runtime integration is pending

## Requirements

### Target hardware

- MR-AE20 reference topology: X/Y move the workhead/tool, Z moves the grinding head, C rotates the tool
- Controller candidates: SMC604-BAS (4 axes) or SMC606-BAS (6 axes), using axes 0-3 for XYZ+C; firmware, drives and HMI model remain to be verified
- MCGS-branded HMI belongs to the reference machine; the custom machine may use another compatible panel
- Wheel profile, setter mounting and machine calibration must be identified before hardware integration

Mach3/Mach4, parallel-port BOB and Step/Dir drives belong to the earlier design option; they are not confirmed MR-AE20 requirements.

### Software
- Python 3.10+
- CMake 3.20+
- C++17 compiler (MSVC, GCC, or Clang)
- OpenCASCADE 7.7+
- Qt6

## Installation

### 1. Clone repository
```bash
git clone <repository-url>
cd Grinding_control
```

### 2. Build C++ core
```bash
mkdir build && cd build
cmake ..
cmake --build . --config Release
```

### 3. Install Python package
```bash
pip install -e .
```

### 4. Run application
```bash
grinding-control
```

## Project Structure

```
Grinding_control/
├── docs/                   # Documentation
│   ├── plans/             # Design documents
│   ├── api/               # API documentation
│   └── user_manual/       # User manual
├── src/
│   ├── core/              # C++ core library
│   │   ├── geometry/      # Geometry calculations
│   │   ├── kinematics/    # Machine kinematics
│   │   ├── path/          # Path calculation
│   │   └── bindings/      # pybind11 bindings
│   └── app/               # Python application
│       ├── gui/           # Qt GUI
│       ├── managers/      # Business logic
│       ├── gcode/         # G-code generation
│       └── utils/         # Utilities
├── tests/                 # Tests
├── resources/             # Resources (icons, shaders, etc.)
├── CMakeLists.txt        # CMake build config
└── pyproject.toml        # Python package config
```

## Documentation

- [MR-AE20 machine specification](docs/spec-meiri-mr-ae20.md)
- [Operator and grinding-cycle workflow for SMC604/606 + HMI](docs/workflow-custom-grinder-smc604-606-2026-11-08.md)
- [Design document, revised for MR-AE20](docs/plans/2026-02-01-grinding-control-system-design.md)
- [Recipe, HMI and controller research](docs/research-chinese-parametric-tool-grinders-2026-11-08.md)
- [SMC600 motion/HMI review](docs/research-smc600-motion-hmi-2026-11-08.md)
- [SMC604/606 feed, latch and bench specification](docs/spec-smc604-606-feed-latch-bench-2026-11-08.md)
- [Paper applicability review](docs/research-paper-machine-fit-2026-11-08.md)
- [Project status](docs/PROJECT_STATUS.md)

## License

MIT License
