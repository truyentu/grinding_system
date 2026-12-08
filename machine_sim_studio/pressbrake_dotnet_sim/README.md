# Pressbrake Machine Simulation Suite (`pressbrake-machine-sim`)

Standalone, hardware-safe (`hardware_authorized=false`) 3D pressbrake sheet-metal bending simulation platform combining:

1. **`sidecar-python/`** — Headless FastAPI + WebSocket 3D machine simulation & ISO-10303-21 `.STEP` B-Rep/AAG unfolder (`machine_sim`, Python 3.12+, `cascadio`/OpenCascade `LGPL-2.1` isolated over loopback `127.0.0.1:8000`), complete with 7-axis pressbrake manifest and 23 deterministic golden `.STEP` benchmark fixtures (`L1..L4`).
2. **`dotnet-sim/`** — Pure `.NET 10` simulation geometry, air-bending mechanics, 4-level BVH swept-angle collision engine, Amada-Promecam / Wila 28-tool catalog + 2D→3D STL/DXF extruder, and a standalone **60+ fps OpenGL 3D Viewer** (`Pressbrake.SimViewer.Avalonia`).

> **Hardware Safety:** `hardware_authorized=false` is enforced across both Python and `.NET` layers. Zero PLC/Modbus hardware drivers or production HMI controller code are included in this repository.

---

## Architecture

```text
pressbrake-machine-sim/
├── sidecar-python/                  # Python 3.12+ Sidecar (LGPL-2.1 isolated over loopback HTTP/WS)
│   ├── backend/
│   │   ├── pyproject.toml
│   │   ├── src/machine_sim/         # Core kinematics, collision, STEP B-Rep/AAG unfolder, V2 router
│   │   └── tests/                   # Sidecar isolation + G2 STEP + 23 golden .STEP benchmarks
│   ├── machines/                    # 7-axis electric servo pressbrake manifest + sample program
│   └── sync_manifest.json
├── dotnet-sim/                      # Pure .NET 10 Simulation Engine + OpenGL 3D Viewer (0% LGPL)
│   ├── Pressbrake.MachineSim.slnx
│   ├── src/
│   │   ├── Pressbrake.Contracts/           # Versioned DTO & simulation contract models
│   │   ├── Pressbrake.Domain/              # Domain aggregates + embedded 28-tool Amada/Wila seed
│   │   ├── Pressbrake.Calculation/         # Air-bending physics, De Vin crowning, springback, Jacobian
│   │   ├── Pressbrake.Simulation.Geometry/ # 4-level BVH, swept collision, multi-station/setup, DXF/STL extruder
│   │   └── Pressbrake.SimViewer.Avalonia/  # Standalone 60+ fps OpenGL 3D Viewer (LowLatencyDxgiSwapChain)
│   └── tests/
│       ├── Pressbrake.Calculation.Tests/   # 36 xUnit physics & oracle tests
│       └── Pressbrake.Simulation.Tests/    # 41 xUnit STEP, collision, tooling & multi-setup tests
└── docs/
    └── calculation-reference-cases.json    # Deterministic reference oracle dataset
```

---

## Quick Start

### 1. Run Python Simulation Sidecar & Tests
```bash
cd sidecar-python/backend
python -m venv .venv
# Windows: .venv\Scripts\activate   |   Linux/macOS: source .venv/bin/activate
pip install -e ".[dev]"

# Run full pytest suite (sidecar isolation, binary mesh parity, G2 STEP & 23 golden parts)
pytest

# Start loopback-only FastAPI + WebSocket simulation server (127.0.0.1:8000)
uvicorn machine_sim.pressbrake_sidecar_app:app --host 127.0.0.1 --port 8000
```

### 2. Build, Test & Launch `.NET 10` Simulation + 60+ FPS OpenGL 3D Viewer
```bash
cd dotnet-sim

# Build & run all 77 xUnit physics + geometry + collision + tooling tests
dotnet test Pressbrake.MachineSim.slnx -c Release

# Launch standalone 60+ fps OpenGL 3D Simulation Viewer (auto-loads L4_05 golden STEP part)
dotnet run --project src/Pressbrake.SimViewer.Avalonia/Pressbrake.SimViewer.Avalonia.csproj -c Release

# Or open a specific .STEP file directly:
dotnet run --project src/Pressbrake.SimViewer.Avalonia/Pressbrake.SimViewer.Avalonia.csproj -c Release -- \
  --step-file=../sidecar-python/backend/tests/golden_step/parts/L2_01_Open_Box_4Walls_90deg_2mm.step
```

### Viewer Controls
- **Left-click drag:** Orbit 3D camera around active tooling station
- **Mouse wheel:** Zoom in / out (camera span stays strictly locked during folding)
- **`Play 1→N` / `Stop`:** Run continuous 6-phase bending cycle (`Fast → Mute → Pinch/X → Bend/Dwell → Decomp → TDC`) across all planned bends with automatic V-die re-indexing
- **`Ghost Punch` / `Tooling Focus`:** Toggle single-layer depth-prepass translucent upper punch and close-up die view
- **Golden Part Picker / `Open .STEP...`:** Load any ISO-10303-21 `.STEP` sheet-metal file and auto-solve collision-free bend sequence + multi-station tooling

---

## License & IP Boundaries

See [LICENSE-BOUNDARIES.md](LICENSE-BOUNDARIES.md) for the strict separation between the `LGPL-2.1` Python sidecar (`sidecar-python/`) and the pure `.NET 10` simulation engine (`dotnet-sim/`).
