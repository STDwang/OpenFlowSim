# OpenFlowSim

> 面向自动驾驶闭环测试的轻量级 3D 交互式交通流仿真与联合仿真桥接引擎（C++20 + OpenGL 4.5 Core + ASAM OpenX）。

## 当前已实现能力（M0 + M1 + M2 + M3）

- **无头确定性内核（Headless Core）**：`OFS_Core` / `OFS_RoadNet` / `OFS_Simu` 零 GUI 依赖，可在 Windows/Linux 无头运行与 CI 回归测试；包含 SoA 车辆状态池、IDM 跟驰 + MOBIL 多车道自动换道、按车道纵向排序的不限距前车拓扑查询、Jacobi 双状态步进、2D `SpatialHashGrid` 空间索引、`CommandQueue`（含 Cut-in 加塞命令）与无锁三缓冲快照（`TripleBuffer`）。
- **ASAM OpenDRIVE (`.xodr`) 路网层**：集成 Apache-2.0 开源库 `pageldev/libOpenDRIVE 0.5.0`，支持解析标准 `.xodr` 直线/圆弧/缓和曲线路网、Frenet `(roadId, laneId, s, t)` ↔ 3D `(x, y, z, headingRad)` 精确映射与 3D 路面/标线三角网格提取，内置 4 车道 S 弯样例路网 [assets/maps/curved_highway.xodr](assets/maps/curved_highway.xodr)。
- **ASAM OpenSCENARIO (`.xosc`) 导出与联合仿真桥接（`OFS_Bridge`）**：基于 MIT 协议 `pugixml` 将当前帧 Ego 自车、周边背景车流与 Cut-in 加塞 Storyboard 导出为标准 `.xosc` 文件；实现 `EsminiBridge`（继承 `ISimBridge`），支持 `xosc://` 场景导出与 `jsonl://` 闭环帧同步流。
- **OpenGL 4.5 Core DSA 渲染与交互编辑器**：基于 `GLFW + GLAD (GL 4.5 Core) + GLM + Dear ImGui (Docking) + ImPlot`，支持动态 OpenDRIVE 弯道路面与标线渲染、单 Draw Call GPU Instancing 渲染立体车辆、4x MSAA 离屏 FBO、屏幕空间导数 `fwidth` 无限抗锯齿网格、解析柔和接触阴影、**GPU Color-ID (`GL_R32UI`) 鼠标拾取选中车辆**、选中车辆 `ImPlot` 实时车速波形、一键触发 Cut-in 加塞与一键导出 `.xosc`。
- **物理 + 视觉自动化验收闭环**：内置 `--capture <dir>` 无交互确定性离屏抓帧模式，配合 `OFS_SmokeTests`（7 项全量回归 + 1k/5k/10k 车压测）、`scripts/measure_frame.py`（量化门禁，含 Alpha=255 断言）和 `scripts/ab_sheet.py`（盲测 A/B 对比）。

## 无头物理内核性能基准（Windows / MSVC Release / 单线程）

| 在网车辆规模 | 平均单步耗时 (50 Hz 预算 = 20.0 ms) | 等效仿真频率 | 预算占比 |
| :--- | :--- | :--- | :--- |
| **1,000 辆** | `0.123 ms` | ~8,130 Hz | 0.6% |
| **5,000 辆** | `0.684 ms` | ~1,462 Hz | 3.4% |
| **10,000 辆** | `1.548 ms` | ~646 Hz | 7.7% |

## 后续演进方向

- `RGBA16F` 线性工作流 + 尾灯/Ego HDR Bloom 后处理；
- OpenMP / 线程池并行化 Jacobi 双状态步进与 50 Hz → 60 Hz 渲染插值；
- 对接 `esmini` 实时 UDP / OSI 通道与 CARLA Co-Simulation。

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
