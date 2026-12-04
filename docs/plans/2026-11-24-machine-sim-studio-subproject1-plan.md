# MachineSim Studio (Sub-Project 1: Core Platform & Virtual Tool Grinders) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use brand-dev-kit:subagent-driven-development (recommended) or brand-dev-kit:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Xây dựng hoàn chỉnh **Sub-Project 1** của nền tảng mô phỏng máy đa năng tại `Grinding_control/machine_sim_studio/`, bao gồm lõi Python Headless (đọc cấu hình `machine.json v1.0`, dựng lưới `.GLB/.STL` & đá mài xoay tròn, giải động học cây đa nhánh, kiểm tra va chạm + đo khoảng hở bằng `manifold3d`/`scipy`, giả lập cảm biến chạm `Probe` chia đôi nhị phân `< 0.1 µm`), 2 gói máy mài mẫu (`MR-AE20 4 trục` & `Bản nâng cấp 5 trục XYZBC`), server `FastAPI + WebSocket` và giao diện `React + TypeScript + Three.js` 60 FPS.

**Architecture:** Kiến trúc tách rời 2 tầng theo [spec-universal-machine-simulation-platform-architecture-2026-11-24.md](../spec-universal-machine-simulation-platform-architecture-2026-11-24.md): tầng `backend` thuần Python 3.12 không phụ thuộc giao diện (chạy được cả kiểm thử tự động `pytest` tốc độ cao lẫn phát luồng trạng thái 60 Hz qua WebSocket), kết hợp tầng `frontend` (`Vite + React + Three.js`) nhận lưới nhị phân `.glb` một lần và cập nhật ma trận đồng nhất $4 \times 4$ theo thời gian thực.

**Tech Stack:** Python 3.12 (`uv` quản lý môi trường độc lập), `pydantic>=2.9`, `numpy>=2.0`, `scipy>=1.14`, `trimesh>=4.5`, `manifold3d>=3.0`, `fastapi>=0.115`, `uvicorn[standard]`, `pytest`, `httpx`; Frontend: Node.js 22 LTS, `Vite 6`, `React 18`, `TypeScript 5`, `three`, `@react-three/fiber`, `@react-three/drei`.

---

## Bản Đồ Cấu Trúc File Của Sub-Project 1 (`File Structure Map`)

Toàn bộ mã nguồn tạo mới nằm gọn trong `c:\Users\Kamira Industries\Documents\project\Grinding_control\machine_sim_studio\` (không sửa hay xóa bất kỳ file hiện có nào của `Grinding_control/src/`):

- `machine_sim_studio/backend/pyproject.toml` — Khai báo package Python `machine-sim-backend` và dependencies có sẵn prebuilt wheel trên Windows.
- `machine_sim_studio/backend/src/machine_sim/__init__.py` — Khởi tạo package.
- `machine_sim_studio/backend/src/machine_sim/core/manifest_schema.py` — Mô hình `Pydantic v2` kiểm tra tính hợp lệ của `machine.json v1.0` (links, joints, mimic, mounts, virtual_sensors, collision_rules).
- `machine_sim_studio/backend/src/machine_sim/core/geometry_builder.py` — Sinh lưới kín (`trimesh` + `manifold3d.Manifold`) cho khối hộp, trụ, biên dạng đá mài xoay tròn (`revolved_profile`), đọc `.stl/.glb` ngoài và xuất nhị phân `.glb`.
- `machine_sim_studio/backend/src/machine_sim/core/kinematic_tree.py` — Sắp xếp tô-pô cây đa nhánh, giải khớp `mimic`, kiểm tra giới hạn hành trình, tính ma trận $4 \times 4$ toàn cục từng khâu và ma trận tương đối $^{\text{Work}}\mathbf{T}_{\text{Tool}}$.
- `machine_sim_studio/backend/src/machine_sim/core/collision_engine.py` — Kiểm tra va chạm thể tích chính xác bằng `manifold3d` kết hợp hộp bao `AABB` và tính khoảng cách hở nhỏ nhất (`min_clearance_mm` + cặp điểm gần nhất) bằng `scipy.spatial.cKDTree` theo luật 3 trạng thái.
- `machine_sim_studio/backend/src/machine_sim/core/virtual_sensors.py` — Giả lập cảm biến chạm `contact_probe` với thuật toán chia đôi nhị phân 12 bước (`< 0.05 µm` độ phân giải chốt `Latch`) và phát hiện lỗi đâm lố hành trình (`overtravel_limit_mm`).
- `machine_sim_studio/backend/src/machine_sim/drivers/trajectory_player.py` — Bộ phát chu trình rời rạc theo thời gian (`Play / Pause / Step / Scrub`), tự động đóng băng ngay tại bước phát sinh `FATAL_CRASH` hoặc chốt `Latch` khi `probe_armed`.
- `machine_sim_studio/backend/src/machine_sim/server/app.py` — Máy chủ `FastAPI` cung cấp REST API tải danh sách máy, `machine.json`, lưới `.glb` từng khâu/phôi và kênh `WebSocket /ws/sim` điều khiển tương tác 60 Hz.
- `machine_sim_studio/machines/mr_ae20_4axis_grinder/machine.json` — Hồ sơ máy mài đích 4 trục `MR-AE20` (`XY+C / Z` + đá mài đĩa nghiêng + `Tool Setter` trên đầu đá).
- `machine_sim_studio/machines/mr_ae20_4axis_grinder/sample_cycle.json` — Chu trình kiểm thử chuẩn: *Ra Load Pose → Đưa lưỡi 1 chạm Tool Setter → Rút lùi → Mài mặt đầu 4 lưỡi → Về vị trí an toàn*.
- `machine_sim_studio/machines/custom_5axis_xyzbc_grinder/machine.json` — Hồ sơ máy mài nâng cấp 5 trục (`XY+B+C / Z`) dùng kiểm chứng tính tổng quát đa máy không đổi code.
- `machine_sim_studio/backend/tests/` — Bộ 6 file unit & integration test `pytest` tương ứng từng mô-đun.
- `machine_sim_studio/frontend/` — Ứng dụng giao diện 3D Studio (`package.json`, `vite.config.ts`, `src/types/sim.ts`, `src/components/MachineViewport3D.tsx`, `src/App.tsx`).

---

### Task 0: Cài Đặt Công Cụ Môi Trường (`uv` + `Node.js`) & Khởi Tạo Khung Dự Án

> **Lưu ý môi trường thực tế trên máy Windows hiện tại:** Kiểm tra trước đã ghi nhận `uv`/`python` và `node` chưa nằm sẵn trong `PATH` hệ thống. Bước 1 sẽ kiểm tra và cài đặt `astral-sh.uv` + `OpenJS.NodeJS.LTS` qua `winget` chính thức của Windows (xin phép người dùng nếu hệ thống nhắc quyền), sau đó dựng môi trường ảo Python `3.12` cô lập hoàn toàn trong `machine_sim_studio/backend/.venv`.

**Files:**
- Create: `machine_sim_studio/backend/pyproject.toml`
- Create: `machine_sim_studio/backend/src/machine_sim/__init__.py`

- [ ] **Step 1: Kiểm tra / Cài đặt `uv` và `Node.js LTS` trên máy**

Chạy trong PowerShell:
```powershell
$env:PATH = "$env:USERPROFILE\.local\bin;$env:ProgramFiles\nodejs;" + $env:PATH
if (-not (Get-Command uv -ErrorAction SilentlyContinue)) {
    winget install --id=Astral-sh.Uv -e --accept-source-agreements --accept-package-agreements
}
if (-not (Get-Command node -ErrorAction SilentlyContinue)) {
    winget install --id=OpenJS.NodeJS.LTS -e --accept-source-agreements --accept-package-agreements
}
$env:PATH = [Environment]::GetEnvironmentVariable("Path","Machine") + ";" + [Environment]::GetEnvironmentVariable("Path","User") + ";$env:USERPROFILE\.local\bin;$env:ProgramFiles\nodejs"
uv --version
node --version
npm --version
```
Expected: In ra phiên bản hợp lệ của `uv`, `node` (`v20+` hoặc `v22+`) và `npm`.

- [ ] **Step 2: Tạo `pyproject.toml` và package rỗng cho Backend**

Tạo file `machine_sim_studio/backend/pyproject.toml`:
```toml
[build-system]
requires = ["hatchling"]
build-backend = "hatchling.build"

[project]
name = "machine-sim-backend"
version = "0.1.0"
description = "Headless multi-branch kinematic, collision, virtual sensor, and process simulation engine"
requires-python = ">=3.11"
dependencies = [
    "pydantic>=2.9.0",
    "numpy>=2.0.0",
    "scipy>=1.14.0",
    "trimesh>=4.5.0",
    "manifold3d>=3.0.0",
    "fastapi>=0.115.0",
    "uvicorn[standard]>=0.32.0",
]

[project.optional-dependencies]
dev = [
    "pytest>=8.3.0",
    "httpx>=0.27.0",
]

[tool.hatch.build.targets.wheel]
packages = ["src/machine_sim"]

[tool.pytest.ini_options]
testpaths = ["tests"]
pythonpath = ["src"]
```

Tạo file `machine_sim_studio/backend/src/machine_sim/__init__.py`:
```python
"""Universal Machine Simulation Platform - Headless Core."""

__version__ = "0.1.0"
```

- [ ] **Step 3: Khởi tạo môi trường ảo Python 3.12 và xác nhận cài đặt toàn bộ prebuilt wheels**

Chạy trong PowerShell tại `c:\Users\Kamira Industries\Documents\project\Grinding_control\machine_sim_studio\backend`:
```powershell
cd "c:\Users\Kamira Industries\Documents\project\Grinding_control\machine_sim_studio\backend"
uv venv --python 3.12
uv pip install -e ".[dev]"
.\.venv\Scripts\python.exe -c "import pydantic, numpy, scipy, trimesh, manifold3d, fastapi; print('ALL_WHEELS_OK')"
```
Expected: `ALL_WHEELS_OK`

---

### Task 1: Bộ Kiểm Định Cấu Hình Máy `MachineManifest v1.0` (`manifest_schema.py`)

**Files:**
- Create: `machine_sim_studio/backend/src/machine_sim/core/__init__.py`
- Create: `machine_sim_studio/backend/src/machine_sim/core/manifest_schema.py`
- Test: `machine_sim_studio/backend/tests/test_manifest_schema.py`

- [ ] **Step 1: Viết bộ unit test kiểm định `MachineManifest` (bao gồm cả bắt lỗi chu trình cây & trục khớp bằng 0)**

Tạo file `machine_sim_studio/backend/tests/test_manifest_schema.py`:
```python
import pytest
from pydantic import ValidationError
from machine_sim.core.manifest_schema import MachineManifest


def _minimal_valid_dict() -> dict:
    return {
        "schema_version": "1.0",
        "machine_id": "test_2axis",
        "display_name": "Test 2-Axis Machine",
        "links": [
            {"id": "base", "geometry": {"type": "box", "size": [100.0, 100.0, 20.0]}},
            {"id": "x_slide", "geometry": {"type": "box", "size": [50.0, 50.0, 20.0]}},
            {"id": "c_spindle", "geometry": {"type": "cylinder", "radius": 20.0, "length": 40.0}},
        ],
        "joints": [
            {
                "id": "J_X",
                "type": "prismatic",
                "parent": "base",
                "child": "x_slide",
                "origin_xyz": [0.0, 0.0, 20.0],
                "origin_rpy": [0.0, 0.0, 0.0],
                "axis": [1.0, 0.0, 0.0],
                "limits": [-100.0, 100.0],
                "home": 0.0,
            },
            {
                "id": "J_C",
                "type": "revolute",
                "parent": "x_slide",
                "child": "c_spindle",
                "origin_xyz": [0.0, 0.0, 20.0],
                "origin_rpy": [0.0, 0.0, 0.0],
                "axis": [0.0, 0.0, 1.0],
                "continuous": True,
                "home": 0.0,
            },
        ],
        "axis_mapping": {"X": "J_X", "C": "J_C"},
        "mounts": {
            "workpiece": {"parent_link": "c_spindle", "origin_xyz": [0.0, 0.0, 20.0], "origin_rpy": [0.0, 0.0, 0.0]},
            "active_tool": {"parent_link": "base", "origin_xyz": [50.0, 0.0, 60.0], "origin_rpy": [0.0, 0.0, 0.0]},
        },
    }


def test_valid_manifest_parses_and_identifies_root():
    manifest = MachineManifest.model_validate(_minimal_valid_dict())
    assert manifest.root_link_id == "base"
    assert manifest.axis_mapping["X"] == "J_X"


def test_rejects_zero_axis_vector():
    data = _minimal_valid_dict()
    data["joints"][0]["axis"] = [0.0, 0.0, 0.0]
    with pytest.raises(ValidationError, match="non-zero"):
        MachineManifest.model_validate(data)


def test_rejects_kinematic_cycle():
    data = _minimal_valid_dict()
    data["joints"].append(
        {
            "id": "J_LOOP",
            "type": "fixed",
            "parent": "c_spindle",
            "child": "base",
            "origin_xyz": [0.0, 0.0, 0.0],
            "origin_rpy": [0.0, 0.0, 0.0],
        }
    )
    with pytest.raises(ValidationError, match="root|cycle|multiple parents"):
        MachineManifest.model_validate(data)


def test_rejects_unknown_mimic_target():
    data = _minimal_valid_dict()
    data["joints"][1]["mimic"] = {"joint": "J_NON_EXISTENT", "multiplier": 1.0, "offset": 0.0}
    with pytest.raises(ValidationError, match="mimic"):
        MachineManifest.model_validate(data)
```

- [ ] **Step 2: Chạy `pytest` để xác nhận test đang FAIL vì chưa viết module**

Chạy:
```powershell
.\.venv\Scripts\pytest.exe tests/test_manifest_schema.py -v
```
Expected: `FAIL` (`ModuleNotFoundError: No module named 'machine_sim.core'`)

- [ ] **Step 3: Cài đặt đầy đủ `manifest_schema.py`**

Tạo file rỗng `machine_sim_studio/backend/src/machine_sim/core/__init__.py` và tạo file `machine_sim_studio/backend/src/machine_sim/core/manifest_schema.py`:
```python
from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Annotated, Dict, List, Literal, Optional, Tuple, Union

from pydantic import BaseModel, Field, model_validator

Vec3 = Tuple[float, float, float]


class UnitsSpec(BaseModel):
    length: Literal["mm"] = "mm"
    angle: Literal["deg"] = "deg"


class BoxGeometry(BaseModel):
    type: Literal["box"]
    size: Tuple[float, float, float]
    color_hex: str = "#64748b"


class CylinderGeometry(BaseModel):
    type: Literal["cylinder"]
    radius: float = Field(gt=0.0)
    length: float = Field(gt=0.0)
    color_hex: str = "#94a3b8"


class RevolvedProfileGeometry(BaseModel):
    type: Literal["revolved_profile"]
    profile_rz: List[Tuple[float, float]] = Field(min_length=3)
    abrasive_segments: List[Tuple[int, int]] = Field(default_factory=list)
    sections: int = Field(default=64, ge=16, le=256)
    color_hex: str = "#0ea5e9"


class MeshFileGeometry(BaseModel):
    type: Literal["mesh"]
    uri: str
    scale: float = Field(default=1.0, gt=0.0)
    color_hex: str = "#cbd5e1"


GeometrySpec = Annotated[
    Union[BoxGeometry, CylinderGeometry, RevolvedProfileGeometry, MeshFileGeometry],
    Field(discriminator="type"),
]


class LinkSpec(BaseModel):
    id: str = Field(min_length=1)
    geometry: GeometrySpec


class MimicSpec(BaseModel):
    joint: str
    multiplier: float = 1.0
    offset: float = 0.0


class JointSpec(BaseModel):
    id: str = Field(min_length=1)
    type: Literal["fixed", "prismatic", "revolute"]
    parent: str
    child: str
    origin_xyz: Vec3 = (0.0, 0.0, 0.0)
    origin_rpy: Vec3 = (0.0, 0.0, 0.0)
    axis: Vec3 = (0.0, 0.0, 1.0)
    sign: Literal[-1, 1] = 1
    limits: Optional[Tuple[float, float]] = None
    continuous: bool = False
    home: float = 0.0
    mimic: Optional[MimicSpec] = None

    @model_validator(mode="after")
    def _validate_joint(self) -> "JointSpec":
        if self.type in ("prismatic", "revolute"):
            norm = math.sqrt(sum(c * c for c in self.axis))
            if norm < 1e-9:
                raise ValueError(f"Joint '{self.id}' must have a non-zero axis vector")
            if not self.continuous and self.limits is not None:
                if self.limits[0] > self.limits[1]:
                    raise ValueError(f"Joint '{self.id}' min limit exceeds max limit")
        return self


class MountSpec(BaseModel):
    parent_link: str
    origin_xyz: Vec3 = (0.0, 0.0, 0.0)
    origin_rpy: Vec3 = (0.0, 0.0, 0.0)


class VirtualSensorSpec(BaseModel):
    id: str
    type: Literal["contact_probe"] = "contact_probe"
    sensor_link: str
    target_group: str = "workpiece"
    plc_input: str = "IN20"
    overtravel_limit_mm: float = Field(default=1.5, gt=0.0)


CollisionPolicy = Literal[
    "IGNORE",
    "FATAL_CRASH",
    "PROCESS_CONTACT_WHEN_SPINDLE_ON",
    "PROBE_CONTACT_WHEN_ARMED",
]


class CollisionPairRule(BaseModel):
    a: str
    b: str
    policy: CollisionPolicy


class CollisionRulesSpec(BaseModel):
    default: Literal["FATAL_CRASH", "IGNORE"] = "FATAL_CRASH"
    ignore_adjacent: bool = True
    watchlist: List[Tuple[str, str]] = Field(default_factory=list)
    pairs: List[CollisionPairRule] = Field(default_factory=list)


class MachineManifest(BaseModel):
    schema_version: Literal["1.0"] = "1.0"
    machine_id: str
    display_name: str
    units: UnitsSpec = Field(default_factory=UnitsSpec)
    links: List[LinkSpec] = Field(min_length=1)
    joints: List[JointSpec] = Field(default_factory=list)
    axis_mapping: Dict[str, str] = Field(default_factory=dict)
    mounts: Dict[str, MountSpec] = Field(default_factory=dict)
    virtual_sensors: List[VirtualSensorSpec] = Field(default_factory=list)
    collision_rules: CollisionRulesSpec = Field(default_factory=CollisionRulesSpec)

    @property
    def root_link_id(self) -> str:
        child_ids = {j.child for j in self.joints}
        roots = [lnk.id for lnk in self.links if lnk.id not in child_ids]
        return roots[0]

    @model_validator(mode="after")
    def _validate_topology(self) -> "MachineManifest":
        link_ids = [lnk.id for lnk in self.links]
        if len(link_ids) != len(set(link_ids)):
            raise ValueError("Duplicate link IDs in manifest")
        link_set = set(link_ids)

        joint_ids = [j.id for j in self.joints]
        if len(joint_ids) != len(set(joint_ids)):
            raise ValueError("Duplicate joint IDs in manifest")
        joint_map = {j.id: j for j in self.joints}

        child_seen: set[str] = set()
        children_of: Dict[str, List[str]] = {lid: [] for lid in link_ids}
        for j in self.joints:
            if j.parent not in link_set or j.child not in link_set:
                raise ValueError(f"Joint '{j.id}' references unknown parent/child link")
            if j.child in child_seen:
                raise ValueError(f"Link '{j.child}' has multiple parents (closed loop/cycle)")
            child_seen.add(j.child)
            children_of[j.parent].append(j.child)
            if j.mimic is not None:
                if j.mimic.joint not in joint_map or j.mimic.joint == j.id:
                    raise ValueError(f"Joint '{j.id}' has invalid mimic target '{j.mimic.joint}'")

        roots = [lid for lid in link_ids if lid not in child_seen]
        if len(roots) != 1:
            raise ValueError(f"Kinematic tree must have exactly 1 root link, got {roots}")

        visited: set[str] = set()
        stack = [roots[0]]
        while stack:
            curr = stack.pop()
            if curr in visited:
                raise ValueError("Cycle detected in kinematic tree")
            visited.add(curr)
            stack.extend(children_of[curr])

        if len(visited) != len(link_set):
            raise ValueError("Disconnected links found in kinematic tree")

        for axis_name, jid in self.axis_mapping.items():
            if jid not in joint_map:
                raise ValueError(f"Axis '{axis_name}' maps to unknown joint '{jid}'")

        for mname, mspec in self.mounts.items():
            if mspec.parent_link not in link_set:
                raise ValueError(f"Mount '{mname}' references unknown link '{mspec.parent_link}'")

        for s in self.virtual_sensors:
            if s.sensor_link not in link_set:
                raise ValueError(f"Sensor '{s.id}' references unknown link '{s.sensor_link}'")

        return self

    @classmethod
    def load_file(cls, path: Path | str) -> "MachineManifest":
        raw = json.loads(Path(path).read_text(encoding="utf-8"))
        return cls.model_validate(raw)
```

- [ ] **Step 4: Chạy lại `pytest` xác nhận toàn bộ test của Task 1 đạt PASS**

Chạy:
```powershell
.\.venv\Scripts\pytest.exe tests/test_manifest_schema.py -v
```
Expected: `4 passed`

---

### Task 2: Bộ Sinh Lưới 3D Kín & Đá Mài Xoay Tròn + Xuất `.GLB` (`geometry_builder.py`)

**Files:**
- Create: `machine_sim_studio/backend/src/machine_sim/core/geometry_builder.py`
- Test: `machine_sim_studio/backend/tests/test_geometry_builder.py`

- [ ] **Step 1: Viết unit test kiểm chứng thể tích hình học, tính kín `Manifold` và xuất `.glb`**

Tạo file `machine_sim_studio/backend/tests/test_geometry_builder.py`:
```python
import math
import manifold3d as m3d
import trimesh
from machine_sim.core.manifest_schema import (
    BoxGeometry,
    CylinderGeometry,
    RevolvedProfileGeometry,
)
from machine_sim.core.geometry_builder import build_link_solid, export_solid_to_glb


def test_box_solid_volume_and_manifold():
    spec = BoxGeometry(type="box", size=(100.0, 50.0, 20.0))
    solid = build_link_solid(spec)
    assert solid.manifold.status() == m3d.Error.NoError
    assert abs(solid.manifold.volume() - (100.0 * 50.0 * 20.0)) < 1e-3


def test_cylinder_solid_volume():
    spec = CylinderGeometry(type="cylinder", radius=10.0, length=50.0)
    solid = build_link_solid(spec)
    expected = math.pi * (10.0 ** 2) * 50.0
    assert solid.manifold.status() == m3d.Error.NoError
    assert abs(solid.manifold.volume() - expected) / expected < 0.01


def test_revolved_1a1_wheel_hollow_volume_and_glb_export():
    # Đá phẳng 1A1: lỗ trong R_in = 16 mm (Ø32), ngoài R_out = 62.5 mm (Ø125), dày 10 mm
    spec = RevolvedProfileGeometry(
        type="revolved_profile",
        profile_rz=[(16.0, 0.0), (62.5, 0.0), (62.5, 10.0), (16.0, 10.0)],
        sections=128,
    )
    solid = build_link_solid(spec)
    expected = math.pi * (62.5**2 - 16.0**2) * 10.0
    assert solid.manifold.status() == m3d.Error.NoError
    assert abs(solid.manifold.volume() - expected) / expected < 0.005

    glb_bytes = export_solid_to_glb(solid)
    assert glb_bytes[:4] == b"glTF"
    loaded = trimesh.load(trimesh.util.wrap_as_stream(glb_bytes), file_type="glb")
    assert isinstance(loaded, (trimesh.Scene, trimesh.Trimesh))
```

- [ ] **Step 2: Chạy `pytest` xác nhận FAIL trước khi viết code**

Chạy:
```powershell
.\.venv\Scripts\pytest.exe tests/test_geometry_builder.py -v
```
Expected: `FAIL` (`ModuleNotFoundError: No module named 'machine_sim.core.geometry_builder'`)

- [ ] **Step 3: Cài đặt `geometry_builder.py`**

Tạo file `machine_sim_studio/backend/src/machine_sim/core/geometry_builder.py`:
```python
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Optional

import manifold3d as m3d
import numpy as np
import trimesh

from .manifest_schema import (
    BoxGeometry,
    CylinderGeometry,
    GeometrySpec,
    MeshFileGeometry,
    RevolvedProfileGeometry,
)


@dataclass
class LinkSolid:
    manifold: m3d.Manifold
    trimesh: trimesh.Trimesh
    surface_points: np.ndarray  # (N, 3) float64 sampled points for fast clearance queries
    color_hex: str


def _hex_to_rgba(hex_str: str) -> list[int]:
    h = hex_str.lstrip("#")
    if len(h) == 6:
        return [int(h[0:2], 16), int(h[2:4], 16), int(h[4:6], 16), 255]
    return [180, 190, 200, 255]


def _manifold_to_trimesh(man: m3d.Manifold, color_hex: str) -> trimesh.Trimesh:
    mesh_data = man.to_mesh()
    verts = np.asarray(mesh_data.vert_properties[:, :3], dtype=np.float64)
    faces = np.asarray(mesh_data.tri_verts, dtype=np.int32)
    tm = trimesh.Trimesh(vertices=verts, faces=faces, process=False)
    rgba = _hex_to_rgba(color_hex)
    tm.visual.face_colors = np.tile(rgba, (len(faces), 1))
    return tm


def _sample_surface(tm: trimesh.Trimesh, max_samples: int = 800) -> np.ndarray:
    if len(tm.faces) == 0:
        return np.zeros((1, 3), dtype=np.float64)
    pts, _ = trimesh.sample.sample_surface_even(tm, count=max_samples)
    combined = np.vstack([tm.vertices, pts])
    if len(combined) > max_samples + 400:
        idx = np.linspace(0, len(combined) - 1, max_samples + 400, dtype=int)
        combined = combined[idx]
    return np.asarray(combined, dtype=np.float64)


def build_link_solid(spec: GeometrySpec, base_dir: Optional[Path] = None) -> LinkSolid:
    if isinstance(spec, BoxGeometry):
        sx, sy, sz = spec.size
        # Tâm tại (0, 0, sz/2) cho đế/bàn trượt hoặc tâm hình học chuẩn (center=True)
        man = m3d.Manifold.cube([sx, sy, sz], center=True)
        tm = _manifold_to_trimesh(man, spec.color_hex)
        return LinkSolid(man, tm, _sample_surface(tm), spec.color_hex)

    if isinstance(spec, CylinderGeometry):
        # Dọc trục +Z, tâm tại gốc (-L/2 .. +L/2)
        man = m3d.Manifold.cylinder(
            height=spec.length,
            radius_low=spec.radius,
            radius_high=spec.radius,
            circular_segments=64,
            center=True,
        )
        tm = _manifold_to_trimesh(man, spec.color_hex)
        return LinkSolid(man, tm, _sample_surface(tm), spec.color_hex)

    if isinstance(spec, RevolvedProfileGeometry):
        poly = [(float(r), float(z)) for r, z in spec.profile_rz]
        # Đảm bảo đa giác 2D ngược chiều kim đồng hồ (positive signed area) cho CrossSection
        area2 = 0.0
        for i in range(len(poly)):
            x1, y1 = poly[i]
            x2, y2 = poly[(i + 1) % len(poly)]
            area2 += (x1 * y2) - (x2 * y1)
        if area2 < 0.0:
            poly = list(reversed(poly))
        cs = m3d.CrossSection([poly])
        man = m3d.Manifold.revolve(cs, circular_segments=spec.sections)
        tm = _manifold_to_trimesh(man, spec.color_hex)
        return LinkSolid(man, tm, _sample_surface(tm, max_samples=1200), spec.color_hex)

    if isinstance(spec, MeshFileGeometry):
        mesh_path = Path(spec.uri)
        if base_dir is not None and not mesh_path.is_absolute():
            mesh_path = (base_dir / mesh_path).resolve()
        loaded = trimesh.load(mesh_path, force="mesh")
        if spec.scale != 1.0:
            loaded.apply_scale(spec.scale)
        verts = np.asarray(loaded.vertices, dtype=np.float32)
        faces = np.asarray(loaded.faces, dtype=np.uint32)
        mesh_in = m3d.Mesh(vert_properties=verts, tri_verts=faces)
        man = m3d.Manifold(mesh_in)
        if man.status() != m3d.Error.NoError or man.num_tri() == 0:
            # Fallback convex hull cho lưới STL hở không kín từ CAD bên ngoài
            hull = loaded.convex_hull
            man = m3d.Manifold(
                m3d.Mesh(
                    vert_properties=np.asarray(hull.vertices, dtype=np.float32),
                    tri_verts=np.asarray(hull.faces, dtype=np.uint32),
                )
            )
        rgba = _hex_to_rgba(spec.color_hex)
        loaded.visual.face_colors = np.tile(rgba, (len(loaded.faces), 1))
        return LinkSolid(man, loaded, _sample_surface(loaded), spec.color_hex)

    raise TypeError(f"Unsupported geometry spec: {type(spec)}")


def build_workpiece_blank_solid(diameter_mm: float, length_mm: float, stickout_mm: float) -> LinkSolid:
    """Sinh phôi trụ hợp kim dọc trục +Z với mặt đáy cán tại z = -(length - stickout) và đỉnh dao tại z = +stickout."""
    man = m3d.Manifold.cylinder(
        height=length_mm,
        radius_low=diameter_mm * 0.5,
        radius_high=diameter_mm * 0.5,
        circular_segments=72,
        center=False,
    ).translate([0.0, 0.0, stickout_mm - length_mm])
    tm = _manifold_to_trimesh(man, "#f59e0b")
    return LinkSolid(man, tm, _sample_surface(tm, max_samples=1000), "#f59e0b")


def export_solid_to_glb(solid: LinkSolid) -> bytes:
    data = solid.trimesh.export(file_type="glb")
    return bytes(data)
```

- [ ] **Step 4: Chạy lại `pytest` xác nhận Task 2 đạt PASS**

Chạy:
```powershell
.\.venv\Scripts\pytest.exe tests/test_geometry_builder.py -v
```
Expected: `3 passed`

---

### Task 3: Bộ Giải Động Học Cây Đa Nhánh & Phép Biến Đổi Tương Đối Đá–Phôi (`kinematic_tree.py`)

**Files:**
- Create: `machine_sim_studio/backend/src/machine_sim/core/kinematic_tree.py`
- Test: `machine_sim_studio/backend/tests/test_kinematic_tree.py`

- [ ] **Step 1: Viết unit test kiểm chứng FK 2 nhánh kiểu `MR-AE20`, khớp `mimic` và giới hạn trục**

Tạo file `machine_sim_studio/backend/tests/test_kinematic_tree.py`:
```python
import numpy as np
import pytest
from machine_sim.core.manifest_schema import MachineManifest
from machine_sim.core.kinematic_tree import JointLimitError, KinematicTreeSolver


def _make_dual_branch_manifest() -> MachineManifest:
    return MachineManifest.model_validate(
        {
            "schema_version": "1.0",
            "machine_id": "dual_test",
            "display_name": "Dual Branch Grinder Test",
            "links": [
                {"id": "base", "geometry": {"type": "box", "size": [100, 100, 10]}},
                {"id": "x_table", "geometry": {"type": "box", "size": [50, 50, 10]}},
                {"id": "c_spindle", "geometry": {"type": "cylinder", "radius": 10, "length": 20}},
                {"id": "z_head", "geometry": {"type": "box", "size": [30, 30, 30]}},
                {"id": "z_guard_mimic", "geometry": {"type": "box", "size": [10, 10, 10]}},
            ],
            "joints": [
                {
                    "id": "J_X",
                    "type": "prismatic",
                    "parent": "base",
                    "child": "x_table",
                    "origin_xyz": [0, 0, 0],
                    "axis": [1, 0, 0],
                    "limits": [-150, 150],
                },
                {
                    "id": "J_C",
                    "type": "revolute",
                    "parent": "x_table",
                    "child": "c_spindle",
                    "origin_xyz": [0, 0, 50],
                    "axis": [0, 0, 1],
                    "continuous": True,
                },
                {
                    "id": "J_Z",
                    "type": "prismatic",
                    "parent": "base",
                    "child": "z_head",
                    "origin_xyz": [200, 0, 100],
                    "axis": [0, 0, 1],
                    "limits": [-80, 80],
                },
                {
                    "id": "J_GUARD",
                    "type": "prismatic",
                    "parent": "base",
                    "child": "z_guard_mimic",
                    "origin_xyz": [200, 0, 50],
                    "axis": [0, 0, 1],
                    "mimic": {"joint": "J_Z", "multiplier": 0.5, "offset": 0.0},
                },
            ],
            "axis_mapping": {"X": "J_X", "Z": "J_Z", "C": "J_C"},
            "mounts": {
                "workpiece": {"parent_link": "c_spindle", "origin_xyz": [0, 0, 0]},
                "active_tool": {"parent_link": "z_head", "origin_xyz": [0, 0, 0]},
            },
        }
    )


def test_dual_branch_relative_work_to_tool_transform():
    solver = KinematicTreeSolver(_make_dual_branch_manifest())
    # X = +50 mm, Z = -20 mm (world tool @ [200, 0, 80], world work @ [50, 0, 50], C = 90 deg around +Z)
    state = solver.solve_axes({"X": 50.0, "Z": -20.0, "C": 90.0})
    # Vector world (tool - work) = [150, 0, 30]. Khi hệ work quay +90 deg quanh Z (+X_work = +Y_world, +Y_work = -X_world):
    # Trong hệ work, tọa độ của tool phải là [0, -150, 30]!
    t_wt = state.work_to_tool
    assert np.allclose(t_wt[:3, 3], [0.0, -150.0, 30.0], atol=1e-9)
    # Kiểm tra khớp mimic chạy đúng 0.5 * Z = -10 -> z = 50 - 10 = 40
    assert np.isclose(state.link_poses["z_guard_mimic"][2, 3], 40.0)


def test_joint_limit_violation_raises_when_enforced():
    solver = KinematicTreeSolver(_make_dual_branch_manifest())
    with pytest.raises(JointLimitError, match="J_X"):
        solver.solve_axes({"X": 180.0, "Z": 0.0, "C": 0.0}, enforce_limits=True)
```

- [ ] **Step 2: Chạy `pytest` xác nhận FAIL trước khi viết code**

Chạy:
```powershell
.\.venv\Scripts\pytest.exe tests/test_kinematic_tree.py -v
```
Expected: `FAIL` (`ModuleNotFoundError: No module named 'machine_sim.core.kinematic_tree'`)

- [ ] **Step 3: Cài đặt `kinematic_tree.py`**

Tạo file `machine_sim_studio/backend/src/machine_sim/core/kinematic_tree.py`:
```python
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, List

import numpy as np

from .manifest_schema import JointSpec, MachineManifest


class JointLimitError(ValueError):
    """Raised when a commanded axis/joint exceeds configured mechanical limits."""


@dataclass
class KinematicState:
    joint_values: Dict[str, float]
    link_poses: Dict[str, np.ndarray]        # link_id -> 4x4 float64 in World frame
    mount_poses: Dict[str, np.ndarray]       # mount_name -> 4x4 float64 in World frame
    work_to_tool: np.ndarray                 # 4x4 float64: ^Work T_Tool
    limit_violations: List[str]


def make_origin_matrix(xyz: tuple[float, float, float], rpy_deg: tuple[float, float, float]) -> np.ndarray:
    """URDF standard fixed-axis Roll(X)-Pitch(Y)-Yaw(Z) = Rz(yaw) @ Ry(pitch) @ Rx(roll)."""
    rx, ry, rz = (math.radians(v) for v in rpy_deg)
    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(ry), math.sin(ry)
    cz, sz = math.cos(rz), math.sin(rz)

    rot = np.array(
        [
            [cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx],
            [sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx],
            [-sy, cy * sx, cy * cx],
        ],
        dtype=np.float64,
    )
    mat = np.eye(4, dtype=np.float64)
    mat[:3, :3] = rot
    mat[:3, 3] = xyz
    return mat


def _rodrigues(axis_unit: np.ndarray, angle_rad: float) -> np.ndarray:
    ux, uy, uz = axis_unit
    c = math.cos(angle_rad)
    s = math.sin(angle_rad)
    omc = 1.0 - c
    return np.array(
        [
            [c + ux * ux * omc, ux * uy * omc - uz * s, ux * uz * omc + uy * s],
            [uy * ux * omc + uz * s, c + uy * uy * omc, uy * uz * omc - ux * s],
            [uz * ux * omc - uy * s, uz * uy * omc + ux * s, c + uz * uz * omc],
        ],
        dtype=np.float64,
    )


def invert_rigid_transform(mat: np.ndarray) -> np.ndarray:
    inv = np.eye(4, dtype=np.float64)
    r_t = mat[:3, :3].T
    inv[:3, :3] = r_t
    inv[:3, 3] = -r_t @ mat[:3, 3]
    return inv


class KinematicTreeSolver:
    def __init__(self, manifest: MachineManifest) -> None:
        self.manifest = manifest
        self._joint_by_child: Dict[str, JointSpec] = {j.child: j for j in manifest.joints}
        self._joint_by_id: Dict[str, JointSpec] = {j.id: j for j in manifest.joints}
        self._origin_cache: Dict[str, np.ndarray] = {
            j.id: make_origin_matrix(j.origin_xyz, j.origin_rpy) for j in manifest.joints
        }
        self._mount_origin_cache: Dict[str, np.ndarray] = {
            name: make_origin_matrix(m.origin_xyz, m.origin_rpy)
            for name, m in manifest.mounts.items()
        }
        self._ordered_links: List[str] = self._topological_order()

    def _topological_order(self) -> List[str]:
        children_map: Dict[str, List[str]] = {lnk.id: [] for lnk in self.manifest.links}
        for j in self.manifest.joints:
            children_map[j.parent].append(j.child)
        order: List[str] = []
        queue = [self.manifest.root_link_id]
        while queue:
            curr = queue.pop(0)
            order.append(curr)
            queue.extend(children_map[curr])
        return order

    def home_axes(self) -> Dict[str, float]:
        return {
            axis_name: self._joint_by_id[jid].home
            for axis_name, jid in self.manifest.axis_mapping.items()
        }

    def solve_axes(
        self, axis_values: Dict[str, float], enforce_limits: bool = False
    ) -> KinematicState:
        joint_vals: Dict[str, float] = {
            j.id: j.home for j in self.manifest.joints if j.type != "fixed"
        }
        for axis_name, val in axis_values.items():
            if axis_name in self.manifest.axis_mapping:
                jid = self.manifest.axis_mapping[axis_name]
                joint_vals[jid] = float(val)
            elif axis_name in joint_vals:
                joint_vals[axis_name] = float(val)

        # Giải khớp phụ thuộc mimic
        for j in self.manifest.joints:
            if j.mimic is not None and j.type != "fixed":
                master_val = joint_vals.get(j.mimic.joint, 0.0)
                joint_vals[j.id] = j.mimic.multiplier * master_val + j.mimic.offset

        violations: List[str] = []
        for j in self.manifest.joints:
            if j.type != "fixed" and not j.continuous and j.limits is not None:
                v = joint_vals[j.id]
                if v < j.limits[0] - 1e-7 or v > j.limits[1] + 1e-7:
                    violations.append(
                        f"Joint {j.id}={v:.4f} outside limits [{j.limits[0]}, {j.limits[1]}]"
                    )
        if enforce_limits and violations:
            raise JointLimitError("; ".join(violations))

        link_poses: Dict[str, np.ndarray] = {
            self.manifest.root_link_id: np.eye(4, dtype=np.float64)
        }
        for lid in self._ordered_links[1:]:
            j = self._joint_by_child[lid]
            t_parent = link_poses[j.parent]
            t_orig = self._origin_cache[j.id]
            t_mot = np.eye(4, dtype=np.float64)

            if j.type == "prismatic":
                ax = np.asarray(j.axis, dtype=np.float64)
                ax /= np.linalg.norm(ax)
                q = j.sign * joint_vals[j.id]
                t_mot[:3, 3] = ax * q
            elif j.type == "revolute":
                ax = np.asarray(j.axis, dtype=np.float64)
                ax /= np.linalg.norm(ax)
                q_rad = math.radians(j.sign * joint_vals[j.id])
                t_mot[:3, :3] = _rodrigues(ax, q_rad)

            link_poses[lid] = t_parent @ t_orig @ t_mot

        mount_poses: Dict[str, np.ndarray] = {}
        for mname, mspec in self.manifest.mounts.items():
            mount_poses[mname] = link_poses[mspec.parent_link] @ self._mount_origin_cache[mname]

        if "workpiece" in mount_poses and "active_tool" in mount_poses:
            work_to_tool = invert_rigid_transform(mount_poses["workpiece"]) @ mount_poses["active_tool"]
        else:
            work_to_tool = np.eye(4, dtype=np.float64)

        return KinematicState(
            joint_values=joint_vals,
            link_poses=link_poses,
            mount_poses=mount_poses,
            work_to_tool=work_to_tool,
            limit_violations=violations,
        )
```

- [ ] **Step 4: Chạy lại `pytest` xác nhận Task 3 đạt PASS**

Chạy:
```powershell
.\.venv\Scripts\pytest.exe tests/test_kinematic_tree.py -v
```
Expected: `2 passed`

---

### Task 4: Engine Kiểm Tra Va Chạm Thể Tích & Đo Khoảng Hở Nhỏ Nhất (`collision_engine.py`)

**Files:**
- Create: `machine_sim_studio/backend/src/machine_sim/core/collision_engine.py`
- Test: `machine_sim_studio/backend/tests/test_collision_engine.py`

- [ ] **Step 1: Viết unit test kiểm chứng luật 3 trạng thái (`FATAL_CRASH` vs `PROCESS_CONTACT`) và đo `min_clearance_mm`**

Tạo file `machine_sim_studio/backend/tests/test_collision_engine.py`:
```python
from machine_sim.core.manifest_schema import MachineManifest
from machine_sim.core.geometry_builder import build_link_solid, build_workpiece_blank_solid
from machine_sim.core.kinematic_tree import KinematicTreeSolver
from machine_sim.core.collision_engine import CollisionEngine, ProcessIOState


def _setup_grinder_collision_scene():
    manifest = MachineManifest.model_validate(
        {
            "schema_version": "1.0",
            "machine_id": "col_test",
            "display_name": "Collision Test",
            "links": [
                {"id": "base", "geometry": {"type": "box", "size": [400, 400, 20]}},
                {"id": "collet", "geometry": {"type": "cylinder", "radius": 20, "length": 40}},
                {"id": "wheel", "geometry": {"type": "cylinder", "radius": 50, "length": 10}},
            ],
            "joints": [
                {"id": "J_C", "type": "revolute", "parent": "base", "child": "collet", "origin_xyz": [0, 0, 50], "axis": [0, 0, 1], "continuous": True},
                {"id": "J_X", "type": "prismatic", "parent": "base", "child": "wheel", "origin_xyz": [0, 0, 95], "axis": [1, 0, 0], "limits": [-200, 200]},
            ],
            "axis_mapping": {"X": "J_X", "C": "J_C"},
            "mounts": {
                "workpiece": {"parent_link": "collet", "origin_xyz": [0, 0, 20]},
                "active_tool": {"parent_link": "wheel", "origin_xyz": [0, 0, 0]},
            },
            "collision_rules": {
                "default": "FATAL_CRASH",
                "ignore_adjacent": True,
                "watchlist": [["wheel", "collet"]],
                "pairs": [
                    {"a": "wheel", "b": "WORKPIECE_STOCK", "policy": "PROCESS_CONTACT_WHEN_SPINDLE_ON"}
                ],
            },
        }
    )
    solids = {lnk.id: build_link_solid(lnk.geometry) for lnk in manifest.links}
    solver = KinematicTreeSolver(manifest)
    engine = CollisionEngine(manifest, solids)
    # Gắn phôi dao Ø10, nhô ra +35 mm từ mặt collet (z = 70..105 -> giao với wheel ở z = 90..100 khi X = 50!)
    engine.set_workpiece_solid(build_workpiece_blank_solid(diameter_mm=10.0, length_mm=60.0, stickout_mm=35.0))
    return solver, engine


def test_wheel_workpiece_crashes_when_spindle_off_but_cuts_when_spindle_on():
    solver, engine = _setup_grinder_collision_scene()
    # Wheel R=50, Phôi R=5 -> tại X = 52.0 mm (52 < 55) hai khối giao nhau 3 mm!
    state = solver.solve_axes({"X": 52.0, "C": 0.0})

    rep_off = engine.evaluate(state, ProcessIOState(spindle_on=False, is_rapid=False))
    assert rep_off.has_fatal_crash is True
    assert ("wheel", "WORKPIECE_STOCK") in [(e.a, e.b) for e in rep_off.events if e.severity == "FATAL_CRASH"]

    rep_on = engine.evaluate(state, ProcessIOState(spindle_on=True, is_rapid=False))
    assert rep_on.has_fatal_crash is False
    assert any(e.severity == "PROCESS_CONTACT" for e in rep_on.events)


def test_wheel_hitting_collet_always_fatal_crash_and_watchlist_clearance():
    solver, engine = _setup_grinder_collision_scene()
    # Ở X = 100 mm: Wheel (z=90..100, R=50) cách Collet (z=30..70, R=20) một khoảng rõ ràng > 20 mm
    state_safe = solver.solve_axes({"X": 100.0, "C": 0.0})
    rep_safe = engine.evaluate(state_safe, ProcessIOState(spindle_on=True, is_rapid=False))
    assert rep_safe.has_fatal_crash is False
    assert len(rep_safe.clearances) == 1
    assert rep_safe.clearances[0].distance_mm > 30.0
```

- [ ] **Step 2: Chạy `pytest` xác nhận FAIL trước khi viết code**

Chạy:
```powershell
.\.venv\Scripts\pytest.exe tests/test_collision_engine.py -v
```
Expected: `FAIL` (`ModuleNotFoundError: No module named 'machine_sim.core.collision_engine'`)

- [ ] **Step 3: Cài đặt `collision_engine.py`**

Tạo file `machine_sim_studio/backend/src/machine_sim/core/collision_engine.py`:
```python
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Set, Tuple

import manifold3d as m3d
import numpy as np
from scipy.spatial import cKDTree

from .geometry_builder import LinkSolid
from .kinematic_tree import KinematicState
from .manifest_schema import CollisionPolicy, MachineManifest

WORKPIECE_ID = "WORKPIECE_STOCK"


@dataclass
class ProcessIOState:
    spindle_on: bool = False
    is_rapid: bool = False
    armed_probes: Set[str] = field(default_factory=set)


@dataclass
class CollisionEvent:
    a: str
    b: str
    severity: str  # "FATAL_CRASH" | "PROCESS_CONTACT" | "PROBE_CONTACT"
    overlap_volume_mm3: float


@dataclass
class ClearanceItem:
    a: str
    b: str
    distance_mm: float
    point_a: Tuple[float, float, float]
    point_b: Tuple[float, float, float]


@dataclass
class CollisionReport:
    has_fatal_crash: bool
    events: List[CollisionEvent]
    clearances: List[ClearanceItem]


def _transform_manifold(man: m3d.Manifold, mat4: np.ndarray) -> m3d.Manifold:
    return man.transform(mat4[:3, :].tolist())


def _transform_points(pts: np.ndarray, mat4: np.ndarray) -> np.ndarray:
    return (pts @ mat4[:3, :3].T) + mat4[:3, 3]


def _aabb_overlaps(pts_a: np.ndarray, pts_b: np.ndarray, margin: float = 1.0) -> bool:
    min_a = pts_a.min(axis=0) - margin
    max_a = pts_a.max(axis=0) + margin
    min_b = pts_b.min(axis=0) - margin
    max_b = pts_b.max(axis=0) + margin
    return bool(np.all(max_a >= min_b) and np.all(max_b >= min_a))


class CollisionEngine:
    def __init__(self, manifest: MachineManifest, link_solids: Dict[str, LinkSolid]) -> None:
        self.manifest = manifest
        self.solids: Dict[str, LinkSolid] = dict(link_solids)
        self._workpiece_solid: Optional[LinkSolid] = None
        self._adjacent_pairs: Set[Tuple[str, str]] = set()
        if manifest.collision_rules.ignore_adjacent:
            for j in manifest.joints:
                self._adjacent_pairs.add(self._norm_pair(j.parent, j.child))
            if "workpiece" in manifest.mounts:
                wp_parent = manifest.mounts["workpiece"].parent_link
                self._adjacent_pairs.add(self._norm_pair(wp_parent, WORKPIECE_ID))

        self._pair_policies: Dict[Tuple[str, str], CollisionPolicy] = {}
        for r in manifest.collision_rules.pairs:
            self._pair_policies[self._norm_pair(r.a, r.b)] = r.policy

        self._probe_links: Set[str] = {s.sensor_link for s in manifest.virtual_sensors}

    @staticmethod
    def _norm_pair(a: str, b: str) -> Tuple[str, str]:
        return (a, b) if a <= b else (b, a)

    def set_workpiece_solid(self, solid: Optional[LinkSolid]) -> None:
        self._workpiece_solid = solid

    def _collect_world_bodies(
        self, state: KinematicState
    ) -> Tuple[Dict[str, m3d.Manifold], Dict[str, np.ndarray]]:
        world_mans: Dict[str, m3d.Manifold] = {}
        world_pts: Dict[str, np.ndarray] = {}
        for lid, solid in self.solids.items():
            mat = state.link_poses[lid]
            world_mans[lid] = _transform_manifold(solid.manifold, mat)
            world_pts[lid] = _transform_points(solid.surface_points, mat)

        if self._workpiece_solid is not None and "workpiece" in state.mount_poses:
            w_mat = state.mount_poses["workpiece"]
            world_mans[WORKPIECE_ID] = _transform_manifold(self._workpiece_solid.manifold, w_mat)
            world_pts[WORKPIECE_ID] = _transform_points(self._workpiece_solid.surface_points, w_mat)
        return world_mans, world_pts

    def check_pair_intersects(
        self, state: KinematicState, body_a: str, body_b: str
    ) -> bool:
        world_mans, world_pts = self._collect_world_bodies(state)
        if body_a not in world_mans or body_b not in world_mans:
            return False
        if not _aabb_overlaps(world_pts[body_a], world_pts[body_b], margin=0.5):
            return False
        inter = world_mans[body_a] ^ world_mans[body_b]
        return inter.num_tri() > 0 and inter.volume() > 1e-6

    def evaluate(self, state: KinematicState, io: ProcessIOState) -> CollisionReport:
        world_mans, world_pts = self._collect_world_bodies(state)
        body_ids = list(world_mans.keys())
        events: List[CollisionEvent] = []
        has_fatal = False

        for i in range(len(body_ids)):
            for k in range(i + 1, len(body_ids)):
                id_a, id_b = body_ids[i], body_ids[k]
                key = self._norm_pair(id_a, id_b)
                if key in self._adjacent_pairs:
                    continue
                policy: CollisionPolicy = self._pair_policies.get(
                    key, self.manifest.collision_rules.default
                )
                if policy == "IGNORE":
                    continue
                if not _aabb_overlaps(world_pts[id_a], world_pts[id_b], margin=0.5):
                    continue

                inter = world_mans[id_a] ^ world_mans[id_b]
                vol = inter.volume() if inter.num_tri() > 0 else 0.0
                if vol <= 1e-6:
                    continue

                severity = "FATAL_CRASH"
                if policy == "PROCESS_CONTACT_WHEN_SPINDLE_ON":
                    if io.spindle_on and not io.is_rapid:
                        severity = "PROCESS_CONTACT"
                elif policy == "PROBE_CONTACT_WHEN_ARMED":
                    if len(io.armed_probes) > 0:
                        severity = "PROBE_CONTACT"

                if severity == "FATAL_CRASH":
                    has_fatal = True
                events.append(CollisionEvent(a=id_a, b=id_b, severity=severity, overlap_volume_mm3=vol))

        clearances: List[ClearanceItem] = []
        for wa, wb in self.manifest.collision_rules.watchlist:
            if wa in world_pts and wb in world_pts:
                pa, pb = world_pts[wa], world_pts[wb]
                tree_b = cKDTree(pb)
                dists, idxs = tree_b.query(pa, k=1)
                min_i = int(np.argmin(dists))
                d_min = float(dists[min_i])
                # Nếu thực sự đang chồng lấn thể tích thì khoảng hở = 0.0
                if (world_mans[wa] ^ world_mans[wb]).num_tri() > 0:
                    d_min = 0.0
                pt_a = tuple(float(x) for x in pa[min_i])
                pt_b = tuple(float(x) for x in pb[int(idxs[min_i])])
                clearances.append(ClearanceItem(a=wa, b=wb, distance_mm=d_min, point_a=pt_a, point_b=pt_b))

        return CollisionReport(has_fatal_crash=has_fatal, events=events, clearances=clearances)
```

- [ ] **Step 4: Chạy lại `pytest` xác nhận Task 4 đạt PASS**

Chạy:
```powershell
.\.venv\Scripts\pytest.exe tests/test_collision_engine.py -v
```
Expected: `2 passed`

---

### Task 5: Cảm Biến Chạm Ảo Chia Đôi Nhị Phân Cấp Micromet (`virtual_sensors.py`)

**Files:**
- Create: `machine_sim_studio/backend/src/machine_sim/core/virtual_sensors.py`
- Test: `machine_sim_studio/backend/tests/test_virtual_sensors.py`

- [ ] **Step 1: Viết unit test kiểm chứng độ chính xác chốt `Latch < 0.002 mm` và phát hiện đâm gãy Setter (`overtravel`)**

Tạo file `machine_sim_studio/backend/tests/test_virtual_sensors.py`:
```python
from machine_sim.core.manifest_schema import MachineManifest
from machine_sim.core.geometry_builder import build_link_solid, build_workpiece_blank_solid
from machine_sim.core.kinematic_tree import KinematicTreeSolver
from machine_sim.core.collision_engine import CollisionEngine
from machine_sim.core.virtual_sensors import VirtualSensorEngine


def _build_probe_rig():
    # Tool setter mặt trên tại z = 50 + 10 = 60.0 mm; Workpiece mặt đầu tại z_head + (-30) -> chạm đúng khi Z = 90.0 mm!
    manifest = MachineManifest.model_validate(
        {
            "schema_version": "1.0",
            "machine_id": "probe_rig",
            "display_name": "Probe Test Rig",
            "links": [
                {"id": "base", "geometry": {"type": "box", "size": [200, 200, 10]}},
                {"id": "setter", "geometry": {"type": "cylinder", "radius": 4.0, "length": 20.0}},
                {"id": "carrier", "geometry": {"type": "box", "size": [30, 30, 20]}},
            ],
            "joints": [
                {"id": "J_SET", "type": "fixed", "parent": "base", "child": "setter", "origin_xyz": [0, 0, 50]},
                {"id": "J_Z", "type": "prismatic", "parent": "base", "child": "carrier", "origin_xyz": [0, 0, 0], "axis": [0, 0, 1], "limits": [0, 200]},
            ],
            "axis_mapping": {"Z": "J_Z"},
            "mounts": {
                "workpiece": {"parent_link": "carrier", "origin_xyz": [0, 0, 0], "origin_rpy": [180, 0, 0]},
                "active_tool": {"parent_link": "setter", "origin_xyz": [0, 0, 10]},
            },
            "virtual_sensors": [
                {"id": "LTC0", "sensor_link": "setter", "plc_input": "IN20", "overtravel_limit_mm": 1.5}
            ],
            "collision_rules": {
                "pairs": [{"a": "setter", "b": "WORKPIECE_STOCK", "policy": "PROBE_CONTACT_WHEN_ARMED"}]
            },
        }
    )
    solids = {lnk.id: build_link_solid(lnk.geometry) for lnk in manifest.links}
    solver = KinematicTreeSolver(manifest)
    col = CollisionEngine(manifest, solids)
    # Với origin_rpy=[180,0,0], trục +Z của phôi cắm thẳng xuống -Z_world! stickout=30 mm -> mũi dao tại Z_carrier - 30.0 mm.
    # Mặt trên của setter tại z = 50 + 10 = 60.0 mm -> Mũi dao chạm mặt setter đúng tại Z_carrier = 90.000 mm!
    col.set_workpiece_solid(build_workpiece_blank_solid(diameter_mm=10.0, length_mm=50.0, stickout_mm=30.0))
    return VirtualSensorEngine(manifest, solver, col)


def test_binary_bisection_latches_exact_contact_and_flags_overtravel():
    vs = _build_probe_rig()
    # Bước thô đi từ Z = 92.5 -> Z = 89.2 (chạm mặt Setter tại đúng 90.000 mm, trượt lố 0.8 mm <= 1.5 mm)
    events_ok = vs.step_transition_check({"Z": 92.5}, {"Z": 89.2}, armed_ids={"LTC0"})
    assert len(events_ok) == 1
    ev = events_ok[0]
    assert abs(ev.latched_axes["Z"] - 90.0) < 0.002
    assert ev.overtravel_exceeded is False

    # Trường hợp trượt lố 2.5 mm (> 1.5 mm overtravel limit!) -> báo gãy cảm biến!
    events_broken = vs.step_transition_check({"Z": 92.5}, {"Z": 87.5}, armed_ids={"LTC0"})
    assert events_broken[0].overtravel_exceeded is True
```

- [ ] **Step 2: Chạy `pytest` xác nhận FAIL trước khi viết code**

Chạy:
```powershell
.\.venv\Scripts\pytest.exe tests/test_virtual_sensors.py -v
```
Expected: `FAIL` (`ModuleNotFoundError: No module named 'machine_sim.core.virtual_sensors'`)

- [ ] **Step 3: Cài đặt `virtual_sensors.py`**

Tạo file `machine_sim_studio/backend/src/machine_sim/core/virtual_sensors.py`:
```python
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, List, Set

import numpy as np

from .collision_engine import WORKPIECE_ID, CollisionEngine
from .kinematic_tree import KinematicTreeSolver
from .manifest_schema import MachineManifest


@dataclass
class ProbeTriggerEvent:
    sensor_id: str
    plc_input: str
    fraction_t: float
    latched_axes: Dict[str, float]
    overtravel_mm: float
    overtravel_exceeded: bool


def _lerp_axes(a0: Dict[str, float], a1: Dict[str, float], t: float) -> Dict[str, float]:
    keys = set(a0.keys()) | set(a1.keys())
    return {k: a0.get(k, 0.0) + t * (a1.get(k, 0.0) - a0.get(k, 0.0)) for k in keys}


class VirtualSensorEngine:
    def __init__(
        self,
        manifest: MachineManifest,
        solver: KinematicTreeSolver,
        collision: CollisionEngine,
        bisection_iters: int = 12,
    ) -> None:
        self.manifest = manifest
        self.solver = solver
        self.collision = collision
        self.bisection_iters = bisection_iters

    def is_sensor_touching(self, axes: Dict[str, float], sensor_link: str) -> bool:
        st = self.solver.solve_axes(axes)
        return self.collision.check_pair_intersects(st, sensor_link, WORKPIECE_ID)

    def step_transition_check(
        self,
        axes_prev: Dict[str, float],
        axes_curr: Dict[str, float],
        armed_ids: Set[str],
    ) -> List[ProbeTriggerEvent]:
        events: List[ProbeTriggerEvent] = []
        for s in self.manifest.virtual_sensors:
            if s.id not in armed_ids:
                continue
            prev_touch = self.is_sensor_touching(axes_prev, s.sensor_link)
            curr_touch = self.is_sensor_touching(axes_curr, s.sensor_link)
            if not prev_touch and curr_touch:
                lo, hi = 0.0, 1.0
                for _ in range(self.bisection_iters):
                    mid = 0.5 * (lo + hi)
                    if self.is_sensor_touching(_lerp_axes(axes_prev, axes_curr, mid), s.sensor_link):
                        hi = mid
                    else:
                        lo = mid
                latched = _lerp_axes(axes_prev, axes_curr, hi)
                st_latch = self.solver.solve_axes(latched)
                st_end = self.solver.solve_axes(axes_curr)
                p_latch = st_latch.mount_poses["workpiece"][:3, 3]
                p_end = st_end.mount_poses["workpiece"][:3, 3]
                overtravel = float(np.linalg.norm(p_end - p_latch))
                events.append(
                    ProbeTriggerEvent(
                        sensor_id=s.id,
                        plc_input=s.plc_input,
                        fraction_t=hi,
                        latched_axes=latched,
                        overtravel_mm=overtravel,
                        overtravel_exceeded=overtravel > s.overtravel_limit_mm,
                    )
                )
        return events
```

- [ ] **Step 4: Chạy lại `pytest` xác nhận Task 5 đạt PASS**

Chạy:
```powershell
.\.venv\Scripts\pytest.exe tests/test_virtual_sensors.py -v
```
Expected: `1 passed`

---

### Task 6: Hai Gói Hồ Sơ Máy Mài (`MR-AE20 4 Trục` & `5 Trục XYZBC`) + Bộ Phát Chu Trình (`trajectory_player.py`)

**Files:**
- Create: `machine_sim_studio/machines/mr_ae20_4axis_grinder/machine.json`
- Create: `machine_sim_studio/machines/mr_ae20_4axis_grinder/sample_cycle.json`
- Create: `machine_sim_studio/machines/custom_5axis_xyzbc_grinder/machine.json`
- Create: `machine_sim_studio/backend/src/machine_sim/drivers/__init__.py`
- Create: `machine_sim_studio/backend/src/machine_sim/drivers/trajectory_player.py`
- Test: `machine_sim_studio/backend/tests/test_machines_and_player.py`

- [ ] **Step 1: Tạo 2 gói hồ sơ máy `machine.json` và file chu trình mẫu `sample_cycle.json`**

Tạo file `machine_sim_studio/machines/mr_ae20_4axis_grinder/machine.json`:
```json
{
  "schema_version": "1.0",
  "machine_id": "mr_ae20_4axis_grinder",
  "display_name": "MR-AE20 Custom 4-Axis End-Mill Grinder (XY+C / Z)",
  "units": { "length": "mm", "angle": "deg" },
  "links": [
    { "id": "base", "geometry": { "type": "box", "size": [520.0, 440.0, 50.0], "color_hex": "#334155" } },
    { "id": "x_saddle", "geometry": { "type": "box", "size": [300.0, 220.0, 36.0], "color_hex": "#475569" } },
    { "id": "y_table", "geometry": { "type": "box", "size": [240.0, 200.0, 34.0], "color_hex": "#64748b" } },
    { "id": "c_workhead", "geometry": { "type": "box", "size": [110.0, 120.0, 130.0], "color_hex": "#1e293b" } },
    { "id": "c_spindle_er32", "geometry": { "type": "cylinder", "radius": 25.0, "length": 55.0, "color_hex": "#94a3b8" } },
    { "id": "z_column", "geometry": { "type": "box", "size": [150.0, 160.0, 460.0], "color_hex": "#334155" } },
    { "id": "z_slide_head", "geometry": { "type": "box", "size": [160.0, 140.0, 130.0], "color_hex": "#0f172a" } },
    {
      "id": "grinding_wheel",
      "geometry": {
        "type": "revolved_profile",
        "profile_rz": [[16.0, 0.0], [62.5, 0.0], [62.5, 3.5], [54.0, 10.0], [16.0, 10.0]],
        "abrasive_segments": [[1, 2], [2, 3]],
        "sections": 96,
        "color_hex": "#06b6d4"
      }
    },
    { "id": "tool_setter", "geometry": { "type": "cylinder", "radius": 5.0, "length": 24.0, "color_hex": "#ef4444" } }
  ],
  "joints": [
    { "id": "J_X", "type": "prismatic", "parent": "base", "child": "x_saddle",
      "origin_xyz": [-90.0, 0.0, 43.0], "origin_rpy": [0.0, 0.0, 0.0], "axis": [1.0, 0.0, 0.0], "limits": [-140.0, 140.0], "home": -120.0 },
    { "id": "J_Y", "type": "prismatic", "parent": "x_saddle", "child": "y_table",
      "origin_xyz": [0.0, 0.0, 35.0], "origin_rpy": [0.0, 0.0, 0.0], "axis": [0.0, 1.0, 0.0], "limits": [-100.0, 100.0], "home": 0.0 },
    { "id": "J_Workhead_Mount", "type": "fixed", "parent": "y_table", "child": "c_workhead",
      "origin_xyz": [0.0, 0.0, 82.0], "origin_rpy": [0.0, 90.0, 0.0] },
    { "id": "J_C", "type": "revolute", "parent": "c_workhead", "child": "c_spindle_er32",
      "origin_xyz": [0.0, 0.0, 82.5], "origin_rpy": [0.0, 0.0, 0.0], "axis": [0.0, 0.0, 1.0], "continuous": true, "home": 0.0 },
    { "id": "J_Column_Mount", "type": "fixed", "parent": "base", "child": "z_column",
      "origin_xyz": [185.0, 0.0, 255.0], "origin_rpy": [0.0, 0.0, 0.0] },
    { "id": "J_Z", "type": "prismatic", "parent": "z_column", "child": "z_slide_head",
      "origin_xyz": [-110.0, 0.0, -25.0], "origin_rpy": [0.0, -8.0, 0.0], "axis": [0.0, 0.0, 1.0], "limits": [-120.0, 120.0], "home": 60.0 },
    { "id": "J_Wheel_Mount", "type": "fixed", "parent": "z_slide_head", "child": "grinding_wheel",
      "origin_xyz": [-95.0, 0.0, -10.0], "origin_rpy": [0.0, -90.0, 0.0] },
    { "id": "J_Setter_Mount", "type": "fixed", "parent": "z_slide_head", "child": "tool_setter",
      "origin_xyz": [-75.0, -90.0, -20.0], "origin_rpy": [0.0, -90.0, 0.0] }
  ],
  "axis_mapping": { "X": "J_X", "Y": "J_Y", "Z": "J_Z", "C": "J_C" },
  "mounts": {
    "workpiece": { "parent_link": "c_spindle_er32", "origin_xyz": [0.0, 0.0, 27.5], "origin_rpy": [0.0, 0.0, 0.0] },
    "active_tool": { "parent_link": "grinding_wheel", "origin_xyz": [0.0, 0.0, 0.0], "origin_rpy": [0.0, 0.0, 0.0] }
  },
  "virtual_sensors": [
    { "id": "LTC0_TOOL_SETTER", "type": "contact_probe", "sensor_link": "tool_setter",
      "target_group": "workpiece", "plc_input": "IN20", "overtravel_limit_mm": 1.5 }
  ],
  "collision_rules": {
    "default": "FATAL_CRASH",
    "ignore_adjacent": true,
    "watchlist": [["grinding_wheel", "c_spindle_er32"], ["tool_setter", "c_spindle_er32"]],
    "pairs": [
      { "a": "grinding_wheel", "b": "WORKPIECE_STOCK", "policy": "PROCESS_CONTACT_WHEN_SPINDLE_ON" },
      { "a": "tool_setter", "b": "WORKPIECE_STOCK", "policy": "PROBE_CONTACT_WHEN_ARMED" },
      { "a": "x_saddle", "b": "z_column", "policy": "FATAL_CRASH" }
    ]
  }
}
```

Tạo file `machine_sim_studio/machines/mr_ae20_4axis_grinder/sample_cycle.json`:
```json
{
  "cycle_name": "4-Flute Ø12 End-Mill Probe & End-Face Grinding Demo",
  "workpiece": { "diameter_mm": 12.0, "length_mm": 75.0, "stickout_mm": 35.0 },
  "waypoints": [
    { "label": "1. Load Pose", "axes": { "X": -120.0, "Y": 0.0, "Z": 60.0, "C": 0.0 }, "spindle_on": false, "is_rapid": true, "arm_probe": false, "steps": 10 },
    { "label": "2. Align Setter Y/Z", "axes": { "X": -75.0, "Y": -90.0, "Z": -40.0, "C": 0.0 }, "spindle_on": false, "is_rapid": true, "arm_probe": false, "steps": 15 },
    { "label": "3. Probe Touch Tip (LTC0)", "axes": { "X": -62.5, "Y": -90.0, "Z": -40.0, "C": 0.0 }, "spindle_on": false, "is_rapid": false, "arm_probe": true, "steps": 25 },
    { "label": "4. Retract After Probe", "axes": { "X": -100.0, "Y": 0.0, "Z": 20.0, "C": 0.0 }, "spindle_on": false, "is_rapid": true, "arm_probe": false, "steps": 15 },
    { "label": "5. Flute 1 Approach", "axes": { "X": -88.0, "Y": -20.0, "Z": 0.0, "C": 0.0 }, "spindle_on": true, "is_rapid": false, "arm_probe": false, "steps": 12 },
    { "label": "6. Flute 1 End-Face Pass", "axes": { "X": -82.0, "Y": 20.0, "Z": 0.0, "C": 0.0 }, "spindle_on": true, "is_rapid": false, "arm_probe": false, "steps": 20 },
    { "label": "7. Safe Retract Before Index", "axes": { "X": -98.0, "Y": 0.0, "Z": 10.0, "C": 0.0 }, "spindle_on": true, "is_rapid": true, "arm_probe": false, "steps": 10 },
    { "label": "8. Index C -> 90 deg (Flute 2)", "axes": { "X": -98.0, "Y": 0.0, "Z": 10.0, "C": 90.0 }, "spindle_on": true, "is_rapid": true, "arm_probe": false, "steps": 10 },
    { "label": "9. Flute 2 End-Face Pass", "axes": { "X": -82.0, "Y": 20.0, "Z": 0.0, "C": 90.0 }, "spindle_on": true, "is_rapid": false, "arm_probe": false, "steps": 20 },
    { "label": "10. Finish & Return Load Pose", "axes": { "X": -120.0, "Y": 0.0, "Z": 60.0, "C": 90.0 }, "spindle_on": false, "is_rapid": true, "arm_probe": false, "steps": 15 }
  ]
}
```

Tạo file `machine_sim_studio/machines/custom_5axis_xyzbc_grinder/machine.json` (chèn thêm bàn xoay đứng `J_B` dưới ụ `C`):
```json
{
  "schema_version": "1.0",
  "machine_id": "custom_5axis_xyzbc_grinder",
  "display_name": "SMC606-IEC 5-Axis CNC Tool Grinder (XY+B+C / Z)",
  "units": { "length": "mm", "angle": "deg" },
  "links": [
    { "id": "base", "geometry": { "type": "box", "size": [560.0, 480.0, 55.0], "color_hex": "#334155" } },
    { "id": "x_saddle", "geometry": { "type": "box", "size": [320.0, 240.0, 36.0], "color_hex": "#475569" } },
    { "id": "y_table", "geometry": { "type": "box", "size": [260.0, 220.0, 34.0], "color_hex": "#64748b" } },
    { "id": "b_rotary_table", "geometry": { "type": "cylinder", "radius": 75.0, "length": 30.0, "color_hex": "#0284c7" } },
    { "id": "c_workhead", "geometry": { "type": "box", "size": [110.0, 120.0, 130.0], "color_hex": "#1e293b" } },
    { "id": "c_spindle_er32", "geometry": { "type": "cylinder", "radius": 25.0, "length": 55.0, "color_hex": "#94a3b8" } },
    { "id": "z_column", "geometry": { "type": "box", "size": [150.0, 160.0, 480.0], "color_hex": "#334155" } },
    { "id": "z_slide_head", "geometry": { "type": "box", "size": [160.0, 140.0, 130.0], "color_hex": "#0f172a" } },
    {
      "id": "grinding_wheel",
      "geometry": {
        "type": "revolved_profile",
        "profile_rz": [[16.0, 0.0], [62.5, 0.0], [62.5, 4.0], [52.0, 12.0], [16.0, 12.0]],
        "abrasive_segments": [[1, 2], [2, 3]],
        "sections": 96,
        "color_hex": "#06b6d4"
      }
    },
    { "id": "tool_setter", "geometry": { "type": "cylinder", "radius": 5.0, "length": 24.0, "color_hex": "#ef4444" } }
  ],
  "joints": [
    { "id": "J_X", "type": "prismatic", "parent": "base", "child": "x_saddle",
      "origin_xyz": [-90.0, 0.0, 45.5], "axis": [1.0, 0.0, 0.0], "limits": [-160.0, 160.0], "home": -60.0 },
    { "id": "J_Y", "type": "prismatic", "parent": "x_saddle", "child": "y_table",
      "origin_xyz": [0.0, 0.0, 35.0], "axis": [0.0, 1.0, 0.0], "limits": [-120.0, 120.0], "home": 0.0 },
    { "id": "J_B", "type": "revolute", "parent": "y_table", "child": "b_rotary_table",
      "origin_xyz": [0.0, 0.0, 32.0], "axis": [0.0, 0.0, 1.0], "limits": [-120.0, 120.0], "home": 0.0 },
    { "id": "J_Workhead_Mount", "type": "fixed", "parent": "b_rotary_table", "child": "c_workhead",
      "origin_xyz": [-60.0, 0.0, 80.0], "origin_rpy": [0.0, 90.0, 0.0] },
    { "id": "J_C", "type": "revolute", "parent": "c_workhead", "child": "c_spindle_er32",
      "origin_xyz": [0.0, 0.0, 82.5], "axis": [0.0, 0.0, 1.0], "continuous": true, "home": 0.0 },
    { "id": "J_Column_Mount", "type": "fixed", "parent": "base", "child": "z_column",
      "origin_xyz": [195.0, 0.0, 267.5] },
    { "id": "J_Z", "type": "prismatic", "parent": "z_column", "child": "z_slide_head",
      "origin_xyz": [-110.0, 0.0, -10.0], "axis": [0.0, 0.0, 1.0], "limits": [-130.0, 130.0], "home": 60.0 },
    { "id": "J_Wheel_Mount", "type": "fixed", "parent": "z_slide_head", "child": "grinding_wheel",
      "origin_xyz": [-95.0, 0.0, -10.0], "origin_rpy": [0.0, -90.0, 0.0] },
    { "id": "J_Setter_Mount", "type": "fixed", "parent": "z_slide_head", "child": "tool_setter",
      "origin_xyz": [-75.0, -90.0, -20.0], "origin_rpy": [0.0, -90.0, 0.0] }
  ],
  "axis_mapping": { "X": "J_X", "Y": "J_Y", "Z": "J_Z", "B": "J_B", "C": "J_C" },
  "mounts": {
    "workpiece": { "parent_link": "c_spindle_er32", "origin_xyz": [0.0, 0.0, 27.5] },
    "active_tool": { "parent_link": "grinding_wheel", "origin_xyz": [0.0, 0.0, 0.0] }
  },
  "virtual_sensors": [
    { "id": "LTC0_TOOL_SETTER", "type": "contact_probe", "sensor_link": "tool_setter",
      "target_group": "workpiece", "plc_input": "IN20", "overtravel_limit_mm": 1.5 }
  ],
  "collision_rules": {
    "default": "FATAL_CRASH",
    "ignore_adjacent": true,
    "watchlist": [["grinding_wheel", "c_spindle_er32"]],
    "pairs": [
      { "a": "grinding_wheel", "b": "WORKPIECE_STOCK", "policy": "PROCESS_CONTACT_WHEN_SPINDLE_ON" },
      { "a": "tool_setter", "b": "WORKPIECE_STOCK", "policy": "PROBE_CONTACT_WHEN_ARMED" }
    ]
  }
}
```

- [ ] **Step 2: Viết integration test cho cả 2 gói máy và bộ phát chu trình `TrajectoryPlayer`**

Tạo file `machine_sim_studio/backend/tests/test_machines_and_player.py`:
```python
import json
from pathlib import Path
from machine_sim.core.manifest_schema import MachineManifest
from machine_sim.core.geometry_builder import build_link_solid
from machine_sim.drivers.trajectory_player import TrajectoryPlayer

MACHINES_ROOT = Path(__file__).resolve().parents[2] / "machines"


def test_both_4axis_and_5axis_manifests_build_clean_solids():
    for folder in ("mr_ae20_4axis_grinder", "custom_5axis_xyzbc_grinder"):
        manifest = MachineManifest.load_file(MACHINES_ROOT / folder / "machine.json")
        solids = {lnk.id: build_link_solid(lnk.geometry, MACHINES_ROOT / folder) for lnk in manifest.links}
        assert len(solids) == len(manifest.links)


def test_mr_ae20_sample_cycle_latches_probe_and_completes_without_fatal_crash():
    m_dir = MACHINES_ROOT / "mr_ae20_4axis_grinder"
    manifest = MachineManifest.load_file(m_dir / "machine.json")
    cycle_data = json.loads((m_dir / "sample_cycle.json").read_text(encoding="utf-8"))

    player = TrajectoryPlayer.from_manifest_and_cycle(manifest, m_dir, cycle_data)
    summary = player.run_all(stop_on_crash=True)

    assert summary.crashed is False
    assert len(summary.probe_events) == 1
    # Lệnh probe sẽ tự động dừng sớm đoạn 3 ngay khi chạm Setter (tránh đâm lố gãy cảm biến!)
    assert summary.probe_events[0].overtravel_exceeded is False
```

- [ ] **Step 3: Chạy `pytest` xác nhận FAIL trước khi viết `trajectory_player.py`**

Chạy:
```powershell
.\.venv\Scripts\pytest.exe tests/test_machines_and_player.py -v
```
Expected: `FAIL` (`ModuleNotFoundError: No module named 'machine_sim.drivers'`)

- [ ] **Step 4: Cài đặt `trajectory_player.py` (tích hợp cơ chế `Input Stop` ngay khi chạm Probe giống hệt phần cứng `SMC606-IEC`!)**

Tạo file rỗng `machine_sim_studio/backend/src/machine_sim/drivers/__init__.py` và tạo file `machine_sim_studio/backend/src/machine_sim/drivers/trajectory_player.py`:
```python
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional

from ..core.collision_engine import CollisionEngine, CollisionReport, ProcessIOState
from ..core.geometry_builder import build_link_solid, build_workpiece_blank_solid
from ..core.kinematic_tree import KinematicState, KinematicTreeSolver
from ..core.manifest_schema import MachineManifest
from ..core.virtual_sensors import ProbeTriggerEvent, VirtualSensorEngine, _lerp_axes


@dataclass
class FrameRecord:
    frame_index: int
    label: str
    axes: Dict[str, float]
    spindle_on: bool
    is_rapid: bool
    arm_probe: bool
    kin_state: Optional[KinematicState] = None
    collision_report: Optional[CollisionReport] = None
    probe_event: Optional[ProbeTriggerEvent] = None


@dataclass
class RunSummary:
    total_frames_executed: int
    crashed: bool
    crash_frame_index: Optional[int]
    probe_events: List[ProbeTriggerEvent] = field(default_factory=list)


class TrajectoryPlayer:
    def __init__(
        self,
        manifest: MachineManifest,
        solver: KinematicTreeSolver,
        collision: CollisionEngine,
        sensors: VirtualSensorEngine,
        frames: List[FrameRecord],
    ) -> None:
        self.manifest = manifest
        self.solver = solver
        self.collision = collision
        self.sensors = sensors
        self.frames = frames
        self.cursor: int = 0
        self.last_latch: Optional[ProbeTriggerEvent] = None

    @classmethod
    def from_manifest_and_cycle(
        cls, manifest: MachineManifest, base_dir: Path, cycle_data: dict
    ) -> "TrajectoryPlayer":
        solids = {lnk.id: build_link_solid(lnk.geometry, base_dir) for lnk in manifest.links}
        solver = KinematicTreeSolver(manifest)
        col = CollisionEngine(manifest, solids)
        wp = cycle_data.get("workpiece")
        if wp:
            col.set_workpiece_solid(
                build_workpiece_blank_solid(
                    diameter_mm=float(wp["diameter_mm"]),
                    length_mm=float(wp["length_mm"]),
                    stickout_mm=float(wp["stickout_mm"]),
                )
            )
        sensors = VirtualSensorEngine(manifest, solver, col)
        frames = cls._expand_waypoints(solver.home_axes(), cycle_data.get("waypoints", []), manifest)
        return cls(manifest, solver, col, sensors, frames)

    @staticmethod
    def _expand_waypoints(
        start_axes: Dict[str, float], waypoints: List[dict], manifest: MachineManifest
    ) -> List[FrameRecord]:
        records: List[FrameRecord] = []
        prev_axes = dict(start_axes)
        idx = 0
        for wp_idx, wp in enumerate(waypoints):
            target = {k: float(v) for k, v in wp["axes"].items()}
            steps = max(1, int(wp.get("steps", 10)))
            label = str(wp.get("label", f"Seg {wp_idx + 1}"))
            spindle_on = bool(wp.get("spindle_on", False))
            is_rapid = bool(wp.get("is_rapid", False))
            arm_probe = bool(wp.get("arm_probe", False))
            for s in range(1, steps + 1):
                axes_s = _lerp_axes(prev_axes, target, s / steps)
                records.append(
                    FrameRecord(
                        frame_index=idx,
                        label=label,
                        axes=axes_s,
                        spindle_on=spindle_on,
                        is_rapid=is_rapid,
                        arm_probe=arm_probe,
                    )
                )
                idx += 1
            prev_axes = target
        return records

    def evaluate_frame(self, index: int) -> FrameRecord:
        rec = self.frames[index]
        armed = {s.id for s in self.manifest.virtual_sensors} if rec.arm_probe else set()
        if index > 0 and rec.arm_probe:
            prev_axes = self.frames[index - 1].axes
            evs = self.sensors.step_transition_check(prev_axes, rec.axes, armed_ids=armed)
            if evs:
                rec.probe_event = evs[0]
                self.last_latch = evs[0]
                # Giống hệt Input-Stop sau Latch trên SMC606-IEC: dừng phần còn lại của đoạn tìm kiếm Probe!
                stop_axes = dict(evs[0].latched_axes)
                rec.axes = stop_axes
                k = index + 1
                while k < len(self.frames) and self.frames[k].label == rec.label:
                    self.frames[k].axes = dict(stop_axes)
                    self.frames[k].arm_probe = False
                    k += 1

        st = self.solver.solve_axes(rec.axes)
        io = ProcessIOState(spindle_on=rec.spindle_on, is_rapid=rec.is_rapid, armed_probes=armed)
        rep = self.collision.evaluate(st, io)
        rec.kin_state = st
        rec.collision_report = rep
        return rec

    def run_all(self, stop_on_crash: bool = True) -> RunSummary:
        probes: List[ProbeTriggerEvent] = []
        for i in range(len(self.frames)):
            self.cursor = i
            rec = self.evaluate_frame(i)
            if rec.probe_event is not None:
                probes.append(rec.probe_event)
            if rec.collision_report and rec.collision_report.has_fatal_crash and stop_on_crash:
                return RunSummary(
                    total_frames_executed=i + 1,
                    crashed=True,
                    crash_frame_index=i,
                    probe_events=probes,
                )
        return RunSummary(
            total_frames_executed=len(self.frames),
            crashed=False,
            crash_frame_index=None,
            probe_events=probes,
        )
```

- [ ] **Step 5: Chạy lại `pytest` xác nhận Task 6 đạt PASS**

Chạy:
```powershell
.\.venv\Scripts\pytest.exe tests/test_machines_and_player.py -v
```
Expected: `2 passed`

---

### Task 7: Máy Chủ `FastAPI REST + WebSocket 60 Hz` (`server/app.py`)

**Files:**
- Create: `machine_sim_studio/backend/src/machine_sim/server/__init__.py`
- Create: `machine_sim_studio/backend/src/machine_sim/server/app.py`
- Test: `machine_sim_studio/backend/tests/test_server_api.py`

- [ ] **Step 1: Viết API & WebSocket integration test bằng `fastapi.testclient.TestClient`**

Tạo file `machine_sim_studio/backend/tests/test_server_api.py`:
```python
from fastapi.testclient import TestClient
from machine_sim.server.app import create_app


def test_rest_list_machines_and_fetch_glb_and_websocket_jog():
    app = create_app()
    client = TestClient(app)

    r_list = client.get("/api/machines")
    assert r_list.status_code == 200
    ids = [m["machine_id"] for m in r_list.json()]
    assert "mr_ae20_4axis_grinder" in ids
    assert "custom_5axis_xyzbc_grinder" in ids

    r_glb = client.get("/api/machines/mr_ae20_4axis_grinder/meshes/grinding_wheel.glb")
    assert r_glb.status_code == 200
    assert r_glb.content[:4] == b"glTF"

    with client.websocket_connect("/ws/sim") as ws:
        init_msg = ws.receive_json()
        assert init_msg["type"] == "sim_state"
        assert init_msg["machine_id"] == "mr_ae20_4axis_grinder"

        ws.send_json({"cmd": "jog", "axes": {"X": -20.0, "Y": 10.0, "Z": 30.0, "C": 45.0}})
        upd = ws.receive_json()
        assert upd["axes"]["C"] == 45.0
        assert "grinding_wheel" in upd["link_matrices"]
```

- [ ] **Step 2: Chạy `pytest` xác nhận FAIL trước khi viết server**

Chạy:
```powershell
.\.venv\Scripts\pytest.exe tests/test_server_api.py -v
```
Expected: `FAIL` (`ModuleNotFoundError: No module named 'machine_sim.server'`)

- [ ] **Step 3: Cài đặt `server/app.py`**

Tạo file rỗng `machine_sim_studio/backend/src/machine_sim/server/__init__.py` và tạo file `machine_sim_studio/backend/src/machine_sim/server/app.py`:
```python
from __future__ import annotations

import json
from pathlib import Path
from typing import Dict, Optional

from fastapi import FastAPI, HTTPException, Response, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware

from ..core.collision_engine import WORKPIECE_ID, CollisionEngine, ProcessIOState
from ..core.geometry_builder import (
    LinkSolid,
    build_link_solid,
    build_workpiece_blank_solid,
    export_solid_to_glb,
)
from ..core.kinematic_tree import KinematicTreeSolver
from ..core.manifest_schema import MachineManifest
from ..drivers.trajectory_player import TrajectoryPlayer

DEFAULT_MACHINES_DIR = Path(__file__).resolve().parents[4] / "machines"


class ActiveMachineSession:
    def __init__(self, machines_dir: Path) -> None:
        self.machines_dir = machines_dir
        self.machine_id: str = ""
        self.manifest: Optional[MachineManifest] = None
        self.solids: Dict[str, LinkSolid] = {}
        self.workpiece_solid: Optional[LinkSolid] = None
        self.solver: Optional[KinematicTreeSolver] = None
        self.collision: Optional[CollisionEngine] = None
        self.player: Optional[TrajectoryPlayer] = None
        self.axes: Dict[str, float] = {}
        self.spindle_on: bool = False
        self.is_rapid: bool = False
        self.load_machine("mr_ae20_4axis_grinder")

    def load_machine(self, machine_id: str) -> None:
        m_dir = self.machines_dir / machine_id
        manifest_path = m_dir / "machine.json"
        if not manifest_path.exists():
            raise FileNotFoundError(f"Machine '{machine_id}' not found")
        manifest = MachineManifest.load_file(manifest_path)
        self.machine_id = machine_id
        self.manifest = manifest
        self.solids = {lnk.id: build_link_solid(lnk.geometry, m_dir) for lnk in manifest.links}
        self.workpiece_solid = build_workpiece_blank_solid(12.0, 75.0, 35.0)
        self.solver = KinematicTreeSolver(manifest)
        self.collision = CollisionEngine(manifest, self.solids)
        self.collision.set_workpiece_solid(self.workpiece_solid)
        self.axes = self.solver.home_axes()
        self.spindle_on = False
        self.is_rapid = False

        cycle_file = m_dir / "sample_cycle.json"
        if cycle_file.exists():
            cycle_data = json.loads(cycle_file.read_text(encoding="utf-8"))
            self.player = TrajectoryPlayer.from_manifest_and_cycle(manifest, m_dir, cycle_data)
        else:
            self.player = None

    def snapshot(self, label: str = "Manual Jog", probe_latch: Optional[dict] = None) -> dict:
        assert self.solver is not None and self.collision is not None
        st = self.solver.solve_axes(self.axes)
        rep = self.collision.evaluate(st, ProcessIOState(spindle_on=self.spindle_on, is_rapid=self.is_rapid))
        # Ma trận theo cột (column-major 16 floats) chuẩn trực tiếp của Three.js Matrix4.fromArray!
        mats = {lid: mat.T.reshape(-1).tolist() for lid, mat in st.link_poses.items()}
        if "workpiece" in st.mount_poses and self.workpiece_solid is not None:
            mats[WORKPIECE_ID] = st.mount_poses["workpiece"].T.reshape(-1).tolist()

        return {
            "type": "sim_state",
            "machine_id": self.machine_id,
            "label": label,
            "axes": self.axes,
            "spindle_on": self.spindle_on,
            "has_fatal_crash": rep.has_fatal_crash,
            "events": [
                {"a": e.a, "b": e.b, "severity": e.severity, "vol": round(e.overlap_volume_mm3, 3)}
                for e in rep.events
            ],
            "clearances": [
                {
                    "a": c.a,
                    "b": c.b,
                    "distance_mm": round(c.distance_mm, 3),
                    "point_a": c.point_a,
                    "point_b": c.point_b,
                }
                for c in rep.clearances
            ],
            "probe_latch": probe_latch,
            "total_frames": len(self.player.frames) if self.player else 0,
            "frame_index": self.player.cursor if self.player else 0,
            "link_matrices": mats,
        }


def create_app(machines_dir: Path = DEFAULT_MACHINES_DIR) -> FastAPI:
    app = FastAPI(title="MachineSim Studio Engine", version="0.1.0")
    app.add_middleware(
        CORSMiddleware,
        allow_origins=["*"],
        allow_methods=["*"],
        allow_headers=["*"],
    )
    session = ActiveMachineSession(machines_dir)

    @app.get("/api/machines")
    def list_machines() -> list[dict]:
        out = []
        for d in sorted(machines_dir.iterdir()):
            mf = d / "machine.json"
            if d.is_dir() and mf.exists():
                m = MachineManifest.load_file(mf)
                out.append({"machine_id": m.machine_id, "display_name": m.display_name, "axes": list(m.axis_mapping.keys())})
        return out

    @app.get("/api/machines/{machine_id}")
    def get_machine(machine_id: str) -> dict:
        mf = machines_dir / machine_id / "machine.json"
        if not mf.exists():
            raise HTTPException(status_code=404, detail="Machine not found")
        if session.machine_id != machine_id:
            session.load_machine(machine_id)
        assert session.manifest is not None
        data = session.manifest.model_dump()
        data["has_workpiece"] = session.workpiece_solid is not None
        return data

    @app.get("/api/machines/{machine_id}/meshes/{body_id}.glb")
    def get_body_glb(machine_id: str, body_id: str) -> Response:
        if session.machine_id != machine_id:
            session.load_machine(machine_id)
        if body_id == WORKPIECE_ID and session.workpiece_solid is not None:
            return Response(content=export_solid_to_glb(session.workpiece_solid), media_type="model/gltf-binary")
        if body_id not in session.solids:
            raise HTTPException(status_code=404, detail=f"Body '{body_id}' not found")
        return Response(content=export_solid_to_glb(session.solids[body_id]), media_type="model/gltf-binary")

    @app.websocket("/ws/sim")
    async def ws_sim(ws: WebSocket) -> None:
        await ws.accept()
        await ws.send_json(session.snapshot())
        try:
            while True:
                msg = await ws.receive_json()
                cmd = msg.get("cmd")
                if cmd == "select_machine":
                    session.load_machine(str(msg["machine_id"]))
                    await ws.send_json(session.snapshot("Machine Loaded"))
                elif cmd == "jog":
                    for k, v in msg.get("axes", {}).items():
                        session.axes[k] = float(v)
                    if "spindle_on" in msg:
                        session.spindle_on = bool(msg["spindle_on"])
                    await ws.send_json(session.snapshot("Manual Jog"))
                elif cmd == "step_frame" and session.player is not None:
                    idx = max(0, min(len(session.player.frames) - 1, int(msg.get("frame_index", 0))))
                    session.player.cursor = idx
                    rec = session.player.evaluate_frame(idx)
                    session.axes = dict(rec.axes)
                    session.spindle_on = rec.spindle_on
                    session.is_rapid = rec.is_rapid
                    latch_dict = None
                    if session.player.last_latch is not None:
                        lt = session.player.last_latch
                        latch_dict = {
                            "sensor_id": lt.sensor_id,
                            "plc_input": lt.plc_input,
                            "latched_axes": {k: round(v, 4) for k, v in lt.latched_axes.items()},
                            "overtravel_mm": round(lt.overtravel_mm, 4),
                            "overtravel_exceeded": lt.overtravel_exceeded,
                        }
                    await ws.send_json(session.snapshot(rec.label, latch_dict))
                elif cmd == "home" and session.solver is not None:
                    session.axes = session.solver.home_axes()
                    if session.player is not None:
                        session.player.last_latch = None
                        session.player.cursor = 0
                    await ws.send_json(session.snapshot("Homed"))
        except WebSocketDisconnect:
            return

    return app


app = create_app()
```

- [ ] **Step 4: Chạy lại toàn bộ test suite Backend xác nhận đạt 100% PASS**

Chạy:
```powershell
.\.venv\Scripts\pytest.exe -v
```
Expected: `12 passed`

---

### Task 8: Giao Diện 3D Studio `React + TypeScript + Three.js` (`frontend/`)

**Files:**
- Create: `machine_sim_studio/frontend/package.json`
- Create: `machine_sim_studio/frontend/tsconfig.json`
- Create: `machine_sim_studio/frontend/vite.config.ts`
- Create: `machine_sim_studio/frontend/index.html`
- Create: `machine_sim_studio/frontend/src/types/sim.ts`
- Create: `machine_sim_studio/frontend/src/components/MachineViewport3D.tsx`
- Create: `machine_sim_studio/frontend/src/App.tsx`
- Create: `machine_sim_studio/frontend/src/main.tsx`

- [ ] **Step 1: Tạo `package.json`, `tsconfig.json`, `vite.config.ts` và `index.html`**

Tạo file `machine_sim_studio/frontend/package.json`:
```json
{
  "name": "machine-sim-studio-ui",
  "private": true,
  "version": "0.1.0",
  "type": "module",
  "scripts": {
    "dev": "vite --port 5173",
    "build": "tsc -b && vite build",
    "preview": "vite preview"
  },
  "dependencies": {
    "@react-three/drei": "^9.120.0",
    "@react-three/fiber": "^8.17.10",
    "react": "^18.3.1",
    "react-dom": "^18.3.1",
    "three": "^0.170.0"
  },
  "devDependencies": {
    "@types/react": "^18.3.12",
    "@types/react-dom": "^18.3.1",
    "@types/three": "^0.170.0",
    "@vitejs/plugin-react": "^4.3.4",
    "typescript": "~5.6.2",
    "vite": "^6.0.1"
  }
}
```

Tạo file `machine_sim_studio/frontend/tsconfig.json`:
```json
{
  "compilerOptions": {
    "target": "ES2022",
    "lib": ["ES2022", "DOM", "DOM.Iterable"],
    "module": "ESNext",
    "skipLibCheck": true,
    "moduleResolution": "bundler",
    "allowImportingTsExtensions": true,
    "isolatedModules": true,
    "noEmit": true,
    "jsx": "react-jsx",
    "strict": true
  },
  "include": ["src"]
}
```

Tạo file `machine_sim_studio/frontend/vite.config.ts`:
```ts
import { defineConfig } from "vite";
import react from "@vitejs/plugin-react";

export default defineConfig({
  plugins: [react()],
  server: {
    port: 5173,
    proxy: {
      "/api": "http://127.0.0.1:8000",
      "/ws": {
        target: "ws://127.0.0.1:8000",
        ws: true,
      },
    },
  },
});
```

Tạo file `machine_sim_studio/frontend/index.html`:
```html
<!doctype html>
<html lang="vi">
  <head>
    <meta charset="UTF-8" />
    <meta name="viewport" content="width=device-width, initial-scale=1.0" />
    <title>MachineSim Studio — Virtual CNC & Robot Digital Twin</title>
  </head>
  <body style="margin:0; background:#0b1120; color:#e2e8f0; font-family: system-ui, sans-serif;">
    <div id="root"></div>
    <script type="module" src="/src/main.tsx"></script>
  </body>
</html>
```

- [ ] **Step 2: Viết các component TypeScript + Three.js (`sim.ts`, `MachineViewport3D.tsx`, `App.tsx`, `main.tsx`)**

Tạo file `machine_sim_studio/frontend/src/types/sim.ts`:
```ts
export interface MachineSummary {
  machine_id: string;
  display_name: string;
  axes: string[];
}

export interface JointInfo {
  id: string;
  type: "fixed" | "prismatic" | "revolute";
  limits: [number, number] | null;
  continuous: boolean;
  home: number;
}

export interface MachineManifestDTO {
  machine_id: string;
  display_name: string;
  links: { id: string }[];
  joints: JointInfo[];
  axis_mapping: Record<string, string>;
  has_workpiece: boolean;
}

export interface ClearanceDTO {
  a: string;
  b: string;
  distance_mm: number;
  point_a: [number, number, number];
  point_b: [number, number, number];
}

export interface SimStateFrame {
  type: "sim_state";
  machine_id: string;
  label: string;
  axes: Record<string, number>;
  spindle_on: boolean;
  has_fatal_crash: boolean;
  events: { a: string; b: string; severity: string; vol: number }[];
  clearances: ClearanceDTO[];
  probe_latch: {
    sensor_id: string;
    plc_input: string;
    latched_axes: Record<string, number>;
    overtravel_mm: number;
    overtravel_exceeded: boolean;
  } | null;
  total_frames: number;
  frame_index: number;
  link_matrices: Record<string, number[]>;
}
```

Tạo file `machine_sim_studio/frontend/src/components/MachineViewport3D.tsx`:
```tsx
import React, { useEffect, useMemo, useRef } from "react";
import { Canvas } from "@react-three/fiber";
import { Grid, Line, OrbitControls, useGLTF } from "@react-three/drei";
import * as THREE from "three";
import { SimStateFrame } from "../types/sim";

interface BodyMeshProps {
  machineId: string;
  bodyId: string;
  matrixArray: number[] | undefined;
  isCrashing: boolean;
}

const BodyMesh: React.FC<BodyMeshProps> = ({ machineId, bodyId, matrixArray, isCrashing }) => {
  const url = `/api/machines/${machineId}/meshes/${bodyId}.glb`;
  const gltf = useGLTF(url);
  const groupRef = useRef<THREE.Group>(null);

  const clonedScene = useMemo(() => {
    const clone = gltf.scene.clone(true);
    clone.traverse((obj) => {
      if ((obj as THREE.Mesh).isMesh) {
        const mesh = obj as THREE.Mesh;
        mesh.material = (mesh.material as THREE.Material).clone();
        if (mesh.material instanceof THREE.MeshStandardMaterial) {
          mesh.material.emissive = new THREE.Color(isCrashing ? "#dc2626" : "#000000");
          mesh.material.emissiveIntensity = isCrashing ? 0.75 : 0.0;
        }
      }
    });
    return clone;
  }, [gltf.scene, isCrashing]);

  useEffect(() => {
    if (groupRef.current && matrixArray && matrixArray.length === 16) {
      const m = new THREE.Matrix4().fromArray(matrixArray);
      groupRef.current.matrixAutoUpdate = false;
      groupRef.current.matrix.copy(m);
      groupRef.current.updateMatrixWorld(true);
    }
  }, [matrixArray]);

  return (
    <group ref={groupRef}>
      <primitive object={clonedScene} />
    </group>
  );
};

interface ViewportProps {
  machineId: string;
  bodyIds: string[];
  simState: SimStateFrame | null;
}

export const MachineViewport3D: React.FC<ViewportProps> = ({ machineId, bodyIds, simState }) => {
  const crashingSet = useMemo(() => {
    const s = new Set<string>();
    simState?.events.forEach((ev) => {
      if (ev.severity === "FATAL_CRASH") {
        s.add(ev.a);
        s.add(ev.b);
      }
    });
    return s;
  }, [simState]);

  return (
    <Canvas
      camera={{ position: [420, -480, 380], up: [0, 0, 1], fov: 42, near: 1, far: 5000 }}
      style={{ width: "100%", height: "100%" }}
    >
      <color attach="background" args={["#0b1120"]} />
      <ambientLight intensity={0.65} />
      <directionalLight position={[400, -300, 600]} intensity={1.2} />
      <directionalLight position={[-300, 400, 300]} intensity={0.6} />

      <Grid
        rotation={[Math.PI / 2, 0, 0]}
        args={[1200, 1200]}
        cellSize={20}
        sectionSize={100}
        cellColor="#1e293b"
        sectionColor="#334155"
      />
      <axesHelper args={[100]} />

      <React.Suspense fallback={null}>
        {bodyIds.map((bid) => (
          <BodyMesh
            key={`${machineId}-${bid}`}
            machineId={machineId}
            bodyId={bid}
            matrixArray={simState?.link_matrices[bid]}
            isCrashing={crashingSet.has(bid)}
          />
        ))}
      </React.Suspense>

      {simState?.clearances.map((c, idx) => (
        <Line
          key={idx}
          points={[c.point_a, c.point_b]}
          color={c.distance_mm < 5.0 ? "#ef4444" : "#facc15"}
          lineWidth={2}
          dashed
          dashSize={4}
          gapSize={3}
        />
      ))}

      <OrbitControls makeDefault target={[0, 0, 110]} />
    </Canvas>
  );
};
```

Tạo file `machine_sim_studio/frontend/src/App.tsx`:
```tsx
import React, { useEffect, useMemo, useRef, useState } from "react";
import { MachineViewport3D } from "./components/MachineViewport3D";
import { MachineManifestDTO, MachineSummary, SimStateFrame } from "./types/sim";

export const App: React.FC = () => {
  const [machines, setMachines] = useState<MachineSummary[]>([]);
  const [manifest, setManifest] = useState<MachineManifestDTO | null>(null);
  const [simState, setSimState] = useState<SimStateFrame | null>(null);
  const [playing, setPlaying] = useState(false);
  const wsRef = useRef<WebSocket | null>(null);

  useEffect(() => {
    fetch("/api/machines")
      .then((r) => r.json())
      .then((list: MachineSummary[]) => {
        setMachines(list);
        if (list.length > 0) {
          fetch(`/api/machines/${list[0].machine_id}`)
            .then((r) => r.json())
            .then(setManifest);
        }
      });

    const proto = window.location.protocol === "https:" ? "wss" : "ws";
    const ws = new WebSocket(`${proto}://${window.location.host}/ws/sim`);
    ws.onmessage = (ev) => {
      const data: SimStateFrame = JSON.parse(ev.data);
      setSimState(data);
    };
    wsRef.current = ws;
    return () => ws.close();
  }, []);

  useEffect(() => {
    if (!playing || !simState || simState.total_frames === 0) return;
    if (simState.has_fatal_crash || simState.frame_index >= simState.total_frames - 1) {
      setPlaying(false);
      return;
    }
    const timer = window.setTimeout(() => {
      wsRef.current?.send(
        JSON.stringify({ cmd: "step_frame", frame_index: simState.frame_index + 1 })
      );
    }, 45);
    return () => window.clearTimeout(timer);
  }, [playing, simState]);

  const bodyIds = useMemo(() => {
    if (!manifest) return [];
    const ids = manifest.links.map((l) => l.id);
    if (manifest.has_workpiece) ids.push("WORKPIECE_STOCK");
    return ids;
  }, [manifest]);

  const handleSelectMachine = async (id: string) => {
    setPlaying(false);
    const m = await fetch(`/api/machines/${id}`).then((r) => r.json());
    setManifest(m);
    wsRef.current?.send(JSON.stringify({ cmd: "select_machine", machine_id: id }));
  };

  const handleJog = (axis: string, val: number) => {
    if (!simState) return;
    const nextAxes = { ...simState.axes, [axis]: val };
    wsRef.current?.send(JSON.stringify({ cmd: "jog", axes: nextAxes }));
  };

  return (
    <div style={{ display: "grid", gridTemplateColumns: "340px 1fr", height: "100vh" }}>
      <aside style={{ padding: 16, background: "#0f172a", borderRight: "1px solid #1e293b", overflowY: "auto" }}>
        <h2 style={{ margin: "0 0 12px", fontSize: 18, color: "#38bdf8" }}>MachineSim Studio v0.1</h2>

        <label style={{ fontSize: 12, color: "#94a3b8" }}>Chọn cấu hình máy (Machine Package)</label>
        <select
          value={manifest?.machine_id ?? ""}
          onChange={(e) => handleSelectMachine(e.target.value)}
          style={{ width: "100%", padding: 8, marginTop: 4, marginBottom: 16, background: "#1e293b", color: "#f8fafc", border: "1px solid #334155", borderRadius: 6 }}
        >
          {machines.map((m) => (
            <option key={m.machine_id} value={m.machine_id}>{m.display_name}</option>
          ))}
        </select>

        <div style={{ padding: 10, borderRadius: 6, marginBottom: 16, background: simState?.has_fatal_crash ? "#7f1d1d" : "#064e3b" }}>
          <div style={{ fontWeight: 700, fontSize: 13 }}>
            {simState?.has_fatal_crash ? "CRASH DETECTED (DỪNG KHẨN!)" : "TRẠNG THÁI AN TOÀN (NO CRASH)"}
          </div>
          <div style={{ fontSize: 12, opacity: 0.9, marginTop: 4 }}>Pha: {simState?.label ?? "-"}</div>
        </div>

        <h3 style={{ fontSize: 13, color: "#94a3b8", marginBottom: 8 }}>Điều khiển Trục (Manual Jog)</h3>
        {manifest &&
          Object.entries(manifest.axis_mapping).map(([axisName, jointId]) => {
            const j = manifest.joints.find((item) => item.id === jointId);
            const min = j?.limits ? j.limits[0] : -180;
            const max = j?.limits ? j.limits[1] : 180;
            const val = simState?.axes[axisName] ?? 0;
            return (
              <div key={axisName} style={{ marginBottom: 10 }}>
                <div style={{ display: "flex", justifyContent: "space-between", fontSize: 12 }}>
                  <strong>Trục {axisName}</strong>
                  <span>{val.toFixed(2)} {j?.type === "revolute" ? "deg" : "mm"}</span>
                </div>
                <input
                  type="range"
                  min={min}
                  max={max}
                  step={0.5}
                  value={val}
                  onChange={(e) => handleJog(axisName, parseFloat(e.target.value))}
                  style={{ width: "100%" }}
                />
              </div>
            );
          })}

        <div style={{ display: "flex", gap: 8, marginTop: 8, marginBottom: 16 }}>
          <button
            onClick={() => wsRef.current?.send(JSON.stringify({ cmd: "jog", axes: simState?.axes ?? {}, spindle_on: !simState?.spindle_on }))}
            style={{ flex: 1, padding: 8, background: simState?.spindle_on ? "#0284c7" : "#334155", color: "#fff", border: "none", borderRadius: 6, cursor: "pointer" }}
          >
            Spindle: {simState?.spindle_on ? "ON" : "OFF"}
          </button>
          <button
            onClick={() => { setPlaying(false); wsRef.current?.send(JSON.stringify({ cmd: "home" })); }}
            style={{ padding: "8px 12px", background: "#475569", color: "#fff", border: "none", borderRadius: 6, cursor: "pointer" }}
          >
            Home
          </button>
        </div>

        <h3 style={{ fontSize: 13, color: "#94a3b8", marginBottom: 6 }}>Khoảng hở an toàn (Clearance Watchlist)</h3>
        {simState?.clearances.map((c, i) => (
          <div key={i} style={{ fontSize: 12, padding: "6px 8px", background: "#1e293b", borderRadius: 4, marginBottom: 6 }}>
            {c.a} ↔ {c.b}: <strong style={{ color: c.distance_mm < 5 ? "#f87171" : "#fde047" }}>{c.distance_mm.toFixed(2)} mm</strong>
          </div>
        ))}

        <h3 style={{ fontSize: 13, color: "#94a3b8", marginTop: 14, marginBottom: 6 }}>Chốt Cảm Biến Probe (HighSpeedLatch)</h3>
        <div style={{ fontSize: 12, padding: 8, background: "#1e293b", borderRadius: 4 }}>
          {simState?.probe_latch ? (
            <>
              <div style={{ color: "#4ade80", fontWeight: 600 }}>{simState.probe_latch.plc_input} TRIGGERED!</div>
              <div>Latch: {JSON.stringify(simState.probe_latch.latched_axes)}</div>
              <div>Overtravel: {simState.probe_latch.overtravel_mm} mm</div>
            </>
          ) : (
            <span style={{ color: "#64748b" }}>Chưa kích hoạt chốt vị trí</span>
          )}
        </div>
      </aside>

      <main style={{ display: "grid", gridTemplateRows: "1fr 64px", height: "100vh" }}>
        {manifest && (
          <MachineViewport3D machineId={manifest.machine_id} bodyIds={bodyIds} simState={simState} />
        )}
        <footer style={{ display: "flex", alignItems: "center", gap: 12, padding: "0 16px", background: "#0f172a", borderTop: "1px solid #1e293b" }}>
          <button
            disabled={!simState || simState.total_frames === 0}
            onClick={() => setPlaying((p) => !p)}
            style={{ padding: "8px 16px", background: "#0ea5e9", color: "#fff", border: "none", borderRadius: 6, cursor: "pointer", fontWeight: 600 }}
          >
            {playing ? "Pause" : "Play Cycle"}
          </button>
          <input
            type="range"
            min={0}
            max={Math.max(0, (simState?.total_frames ?? 1) - 1)}
            value={simState?.frame_index ?? 0}
            onChange={(e) => {
              setPlaying(false);
              wsRef.current?.send(JSON.stringify({ cmd: "step_frame", frame_index: parseInt(e.target.value, 10) }));
            }}
            style={{ flex: 1 }}
          />
          <span style={{ fontSize: 12, minWidth: 90, textAlign: "right" }}>
            Frame {simState?.frame_index ?? 0} / {Math.max(0, (simState?.total_frames ?? 1) - 1)}
          </span>
        </footer>
      </main>
    </div>
  );
};
```

Tạo file `machine_sim_studio/frontend/src/main.tsx`:
```tsx
import React from "react";
import ReactDOM from "react-dom/client";
import { App } from "./App";

ReactDOM.createRoot(document.getElementById("root")!).render(
  <React.StrictMode>
    <App />
  </React.StrictMode>
);
```

- [ ] **Step 3: Cài đặt dependencies Frontend và chạy kiểm tra biên dịch `npm run build` (`tsc + vite build`)**

Chạy trong PowerShell:
```powershell
cd "c:\Users\Kamira Industries\Documents\project\Grinding_control\machine_sim_studio\frontend"
npm install
npm run build
```
Expected: Biên dịch TypeScript và đóng gói bundle thành công `0 errors` (`dist/index.html` được tạo).

- [ ] **Step 4: Nghiệm thu chạy thực tế End-to-End (Backend + Frontend)**

Mở Backend (`port 8000`) và Frontend (`port 5173`), kiểm tra:
1. Máy `MR-AE20 4-Axis` hiển thị đầy đủ Đế, Bàn chữ thập `XY`, Ụ `Workhead C`, Bầu kẹp `ER32`, Phôi dao vàng `Ø12`, Trụ `Z`, Đá kim cương `Ø125` và cảm biến `Tool Setter` đỏ, kèm vạch kẻ đứt báo khoảng hở `grinding_wheel ↔ c_spindle_er32`.
2. Nhấn **`Play Cycle`**: máy chạy qua 10 bước, chạm `Tool Setter` tự chốt tọa độ `IN20 TRIGGERED!`, lùi an toàn, bật Spindle mài mặt đầu 2 lưỡi không báo đỏ va chạm.
3. Thử tắt `Spindle: OFF` và kéo thanh trượt `Trục X` cho phôi chạm vào đá mài $\to$ màn hình đổi sang **`CRASH DETECTED`** và tô đỏ viên đá + phôi dao ngay lập tức.
4. Đổi dropdown sang **`SMC606-IEC 5-Axis CNC Tool Grinder (XY+B+C / Z)`** $\to$ tự động xuất hiện thêm thanh trượt `Trục B` xoay nghiêng toàn bộ cụm ụ dao `C` mượt mà ở `60 FPS`!
