# OpenFlowSim

> 面向自动驾驶闭环测试的轻量级 3D 交互式交通流仿真与联合仿真桥接引擎（C++20 + OpenGL 4.5 Core + ASAM OpenX）。

## 项目定位

- **无头确定性内核（Headless Deterministic Core）**：`OFS_Core` / `OFS_RoadNet` / `OFS_Simu` 零 GUI 依赖，可独立跑在 Linux/Windows 云仿真集群与 CI 压测中。
- **高门槛现代图形管线**：渲染层基于现代 OpenGL 4.5 DSA + GLSL（GPU Instancing + GPU Picking + HDR Bloom）与 `GLFW + Dear ImGui (Docking) + ImPlot`。
- **紧贴自动驾驶工业标准**：基于 ASAM OpenDRIVE (`.xodr`) 静态路网、ASAM OpenSCENARIO (`.xosc`) 动态场景导出，并提供 `ISimBridge` 抽象对接 `esmini` / `CARLA`。

## 五层单向依赖架构

```mermaid
flowchart TD
    L4E["L4 OFS_Editor (GLFW + Dear ImGui Docking + ImPlot)"]
    L4R["L4 OFS_Render (OpenGL 4.5 DSA + Instancing)"]
    L3["L3 OFS_Bridge (OpenSCENARIO .xosc / esmini / CARLA)"]
    L2["L2 OFS_Simu (多线程定步长引擎 + SoA + IDM/MOBIL)"]
    L1["L1 OFS_RoadNet (OpenDRIVE .xodr + 2D SpatialHashGrid)"]
    L0I["L0 OFS_Interfaces (IDriverModel / ISimBridge)"]
    L0C["L0 OFS_Core (DoubleBuffer / CommandQueue / SimuTypes)"]

    L4E --> L4R
    L4E --> L2
    L4E --> L3
    L4R --> L0I
    L3 --> L0I
    L2 --> L1
    L2 --> L0I
    L1 --> L0C
    L0I --> L0C
```

## 文档导航（面向 Review 与架构演进）

- 编码与命名规范：[docs/CODING_STYLE.md](docs/CODING_STYLE.md)
- 视觉美学规格卡（LOCKED）：[docs/VISUAL_STYLE_SPEC.md](docs/VISUAL_STYLE_SPEC.md)
- 自动化验收机制：[docs/VERIFICATION_GATE.md](docs/VERIFICATION_GATE.md)
- 开发路线图与开源复用边界：[docs/DEV_ROADMAP.md](docs/DEV_ROADMAP.md)
- 架构决策记录（ADR）：
  - [ADR-001：为什么用无锁双缓冲快照替代全局互斥锁](docs/adr/001-double-buffer-sync.md)
  - [ADR-002：为什么用 SoA 布局存储车辆状态](docs/adr/002-soa-vehicle-storage.md)
  - [ADR-003：为什么选 Dear ImGui + 原生 OpenGL 4.5 而非 Qt](docs/adr/003-opengl-imgui-over-qt.md)
  - [ADR-004：为什么用 CommandQueue 保障确定性回放](docs/adr/004-command-queue-determinism.md)

## 快速构建与测试（Windows + VS2022）

```powershell
cmake --preset windows-headless-release
cmake --build --preset build-headless-release
ctest --test-dir build/headless-release -C Release --output-on-failure
```
