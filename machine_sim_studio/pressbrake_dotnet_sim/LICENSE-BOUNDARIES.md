# License & Architectural Boundaries

This repository cleanly isolates two independent layers with zero cross-linking:

1. **`sidecar-python/` (Separate OS Process — Loopback `127.0.0.1:8000` Only)**
   - Uses `cascadio` / OpenCascade (`LGPL-2.1`) for optional CAD B-Rep / `.STEP` mesh extraction and headless FastAPI/WebSocket machine streaming.
   - Communicates exclusively over local loopback HTTP / WebSocket (`hardware_authorized=false`; non-loopback peers are rejected with HTTP 403 `HARDWARE_TRANSPORT_FORBIDDEN`).

2. **`dotnet-sim/` (Pure `.NET 10` — Zero GPL / LGPL Dependencies)**
   - `Pressbrake.Contracts`, `Pressbrake.Domain`, `Pressbrake.Calculation`, `Pressbrake.Simulation.Geometry`, and `Pressbrake.SimViewer.Avalonia` contain **zero** GPL/LGPL packages.
   - All 2D `.DXF` parsing, 2D→3D contour extrusion, Binary `.STL` export, 4-level BVH swept-angle collision detection, air-bending physics, and 60+ fps OpenGL 3D rendering are implemented in pure `.NET 10` (MIT/Apache-2.0 transitive dependencies only: Avalonia, Silk.NET.OpenGL, SkiaSharp).
   - Contains **zero** PLC/Modbus fieldbus drivers, **zero** production HMI controller screens, and enforces `hardware_authorized=false`.
