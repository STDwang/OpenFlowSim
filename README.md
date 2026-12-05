# OpenFlowSim

> 面向自动驾驶闭环测试的轻量级 3D 交互式交通流仿真与联合仿真桥接引擎（C++20 + OpenGL 4.5 Core + ASAM OpenX）。

## 当前已实现能力（M0 + M1）

- **无头确定性内核（Headless Core）**：`OFS_Core` / `OFS_RoadNet` / `OFS_Simu` 零 GUI 依赖，可在 Windows/Linux 无头运行与 CI 回归测试；包含 SoA 车辆状态池、IDM 跟驰模型、按车道纵向排序的前车拓扑查询、2D `SpatialHashGrid` 空间索引、`CommandQueue` 帧边界命令消费、以及无锁三缓冲快照（`DoubleBuffer` 最新胜出三缓冲实现，避免读者被写者套圈产生数据竞争）。
- **OpenGL 4.5 Core DSA 渲染管线**：基于 `GLFW + GLAD (GL 4.5 Core) + GLM + Dear ImGui (Docking) + ImPlot`，支持单 Draw Call GPU Instancing 渲染千级立体车辆、4x MSAA 离屏 FBO、屏幕空间导数 `fwidth` 无限抗锯齿网格、程序化车道标线、解析接触阴影、Ego 自车高亮与刹车尾灯高亮。
- **物理 + 视觉自动化验收闭环**：内置 `--capture <dir>` 无交互确定性离屏抓帧模式，配合 `OFS_SmokeTests`（含 200 m 静止前车防穿模与确定性回放回归）、`scripts/measure_frame.py`（量化门禁，含 Alpha 通道完整性断言）和 `scripts/ab_sheet.py`（盲测 A/B 对比）。

## 开发路线图（计划中）

- **M2（真实路网与 3D 交互编辑）**：集成 `libOpenDRIVE` 解析真实 `.xodr` 弯道/多车道路网与 Frenet 坐标映射；实现 MOBIL 换道；接入 `ImGuizmo` 3D 拖拽设 Cut-in 加塞事件与 GPU Color-ID Picking 拾取选中车辆查看 `ImPlot` 实时速度/加速度曲线；引入 OpenMP / 线程池并行化 Jacobi 双状态步进。
- **M3（渲染进阶与智驾闭环桥接）**：`RGBA16F` 线性工作流 + 尾灯/Ego HDR Bloom 后处理；基于 `pugixml` 导出 ASAM OpenSCENARIO (`.xosc`)；实现 `ISimBridge` 对接 `esmini`（及可选 CARLA Co-Sim）；5,000 / 10,000 车性能压测。

## 五层单向依赖架构

```mermaid
flowchart TD
    L4E["L4 OFS_Editor (GLFW + Dear ImGui Docking + ImPlot)"]
    L4R["L4 OFS_Render (OpenGL 4.5 DSA + Instancing + 4x MSAA)"]
    L3["L3 OFS_Bridge (预留：OpenSCENARIO .xosc / esmini / CARLA)"]
    L2["L2 OFS_Simu (定步长引擎 + SoA + IDM)"]
    L1["L1 OFS_RoadNet (2D SpatialHashGrid + 车道序列查询)"]
    L0I["L0 OFS_Interfaces (IDriverModel / ISimBridge)"]
    L0C["L0 OFS_Core (TripleBuffer / CommandQueue / SimuTypes)"]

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
  - [ADR-001：为什么双缓冲不够，改用无锁三缓冲快照](docs/adr/001-double-buffer-sync.md)
  - [ADR-002：为什么用 SoA 布局存储车辆状态](docs/adr/002-soa-vehicle-storage.md)
  - [ADR-003：为什么选 Dear ImGui + 原生 OpenGL 4.5 而非 Qt](docs/adr/003-opengl-imgui-over-qt.md)
  - [ADR-004：为什么用 CommandQueue 保障确定性回放](docs/adr/004-command-queue-determinism.md)

## 快速构建与测试（Windows + VS2022）

```powershell
cmake --preset windows-headless-release
cmake --build --preset build-headless-release
ctest --test-dir build/headless-release -C Release --output-on-failure
```
