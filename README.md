# OpenFlowSim

> 面向自动驾驶闭环测试的轻量级 3D 交互式交通流仿真与联合仿真桥接引擎（C++20 + OpenGL 4.5 Core + ASAM OpenX）。

## 当前已实现能力（M0 + M1 + M2 + M3 + Headless Validation + Batch Experiments）

- **无头确定性内核（Headless Core）**：`OFS_Core` / `OFS_RoadNet` / `OFS_Simu` 零 GUI 依赖，可在 Windows/Linux 无头运行与 CI 回归测试；包含 SoA 车辆状态池、IDM 跟驰 + MOBIL 多车道自动换道、按车道纵向排序的不限距前车拓扑查询、Jacobi 双状态步进、2D `SpatialHashGrid` 空间索引、`CommandQueue`（含 Cut-in 加塞命令）与无锁三缓冲快照（`TripleBuffer`）。
- **ASAM OpenDRIVE (`.xodr`) 路网层**：集成 Apache-2.0 开源库 `pageldev/libOpenDRIVE 0.5.0`，支持解析标准 `.xodr` 直线/圆弧/缓和曲线路网、Frenet `(roadId, laneId, s, t)` ↔ 3D `(x, y, z, headingRad)` 精确映射与 3D 路面/标线三角网格提取，内置 4 车道 S 弯样例路网 [assets/maps/curved_highway.xodr](assets/maps/curved_highway.xodr)。
- **ASAM OpenSCENARIO (`.xosc`) 与联合仿真桥接（`OFS_Bridge`）**：基于 MIT 协议 `pugixml` 导出标准 `.xosc`；`EsminiBridge` 支持 `xosc://` 场景导出与 `jsonl://` 状态流，`TcpSimBridge` 提供有界 TCP JSON-Lines 闭环，并在超时、断连或协议错误时锁存故障、暂停仿真，禁止静默切回 IDM。
- **无头场景回归与批量实验管理**：`OFS_ScenarioRunner` 固定步长运行现有 OpenSCENARIO 支持子集，批次编排器按版本化 JSON 清单串行执行多组配置，输出逐次运行产物和 CSV/JSON 汇总；安全结论仅在显式 criteria 下评估，区分 `PASS` / `FAIL` / `INCONCLUSIVE` / `UNASSESSED`。
- **OpenGL 4.5 Core DSA 渲染与交互编辑器**：基于 `GLFW + GLAD (GL 4.5 Core) + GLM + Dear ImGui (Docking) + ImPlot`，支持动态 OpenDRIVE 弯道路面与标线渲染、单 Draw Call GPU Instancing 渲染立体车辆、4x MSAA 离屏 FBO、屏幕空间导数 `fwidth` 无限抗锯齿网格、解析柔和接触阴影、**GPU Color-ID (`GL_R32UI`) 鼠标拾取选中车辆**、选中车辆 `ImPlot` 实时车速波形、一键触发 Cut-in 加塞与一键导出 `.xosc`；默认 3D 视口占 DockSpace 宽度 72%，场景、检查器与遥测改为侧栏标签页，窄栏遥测图表自动改为纵向排布并简化刻度。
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
    L3["L3 OFS_Bridge (OpenSCENARIO .xosc / JSONL / TCP Co-Sim)"]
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

## 无头场景回归验证

无头构建会生成独立的 `OFS_ScenarioRunner`，可在无 OpenGL 窗口环境下运行现有 OpenSCENARIO 场景，并导出版本化运行清单和逐步 Ego 轨迹：

```powershell
.\build\headless-release\bin\Release\OFS_ScenarioRunner.exe `
  --scenario assets\scenarios\e6_cut_in.xosc `
  --out build\runs\e6_cut_in `
  --max-collisions 0 `
  --min-ttc-sec 2.0
```

输出目录包含：

- `run.json`：运行状态、场景和路网路径及 `fnv1a64` 内容指纹、仿真配置、安全指标、所用判定阈值和性能统计。`fnv1a64` 是用于识别输入变化的非加密指纹，不是防篡改证明。
- `ego_trace.csv`：每个固定仿真步的 Ego 位姿、速度、加速度、前车净距、TTC 和碰撞状态；墙钟性能不写入轨迹，便于确定性逐行比较。`collision_count` 统计碰撞接触新发生的次数，不把持续接触的每个仿真帧重复计为新碰撞。

不传入任何安全阈值时，运行结论为 `UNASSESSED`，表示仿真完成但没有作安全判定。`--max-collisions`、`--min-ttc-sec`、`--max-decel-mps2` 和 `--max-jerk-mps3` 可组合成显式 criteria；满足全部可评估条件为 `PASS`，违反条件为 `FAIL`，缺少 Ego 或必需指标不可用为 `INCONCLUSIVE`。配置条件后，`FAIL` 和 `INCONCLUSIVE` 会以非零退出码返回，供 CI 阻断。

当前 runner 消费项目现有 OpenSCENARIO 加载器所支持的场景子集，不代表完整 ASAM OpenSCENARIO 语义覆盖。相对 OpenDRIVE 路网路径先按场景文件目录解析，再按当前工作目录解析。

## 批量实验管理

批次编排器复用 `OFS_ScenarioRunner` 的单次运行与安全判定逻辑，不另造一套仿真语义。将以下内容保存为 `experiments\e6-step-size-sweep.json`；场景相对路径按清单文件所在目录解析：

```json
{
  "schema_version": 1,
  "name": "e6-step-size-sweep",
  "runs": [
    {
      "id": "dt-020ms",
      "scenario": "..\\assets\\scenarios\\e6_cut_in.xosc",
      "step_dt_sec": 0.02,
      "max_collisions": 0,
      "min_ttc_sec": 0
    },
    {
      "id": "dt-010ms",
      "scenario": "..\\assets\\scenarios\\e6_cut_in.xosc",
      "step_dt_sec": 0.01,
      "max_collisions": 0,
      "min_ttc_sec": 0
    }
  ]
}
```

运行批次（输出目录必须不存在或为空，避免覆盖已有实验）：

```powershell
python scripts\run_experiment_batch.py `
  --runner build\headless-release\bin\Release\OFS_ScenarioRunner.exe `
  --manifest experiments\e6-step-size-sweep.json `
  --out exports\experiments\e6-step-size-sweep
```

批次按清单顺序串行运行；单次失败不会跳过后续实验。每个 run 子目录保留原始 `run.json`、`ego_trace.csv` 和运行器日志；顶层 `experiment_manifest.json` 保存原始清单，`experiment_summary.json` 记录清单 SHA-256、逐次配置和总体结论，`experiment_summary.csv` 便于表格分析。总体仅在所有 run 均 `PASS` 时为 `PASS`；任一失败、不可判定或未评估都会如实反映。退出码为 `0`（全部通过或未评估）、`2`（批次输入无效）、`3`（运行器/产物错误）、`4`（安全条件失败）或 `5`（安全结论不可判定）。`exports/` 已在 `.gitignore` 中忽略。

## 实时 TCP 联合仿真

在编辑器的“外部规控闭环”面板中连接 IPv4 `host:port`，再启动项目附带的示例规控进程：

```powershell
python scripts\mock_ad_agent.py --host 127.0.0.1 --port 5555
```

每个 JSONL 感知请求对应一行 `{"step": 42, "time": 0.84, "ego": {...}, "lead_gap": 20.0, "ttc": 5.0, "collision": false}`；规控端应回一行 `{"step": 42, "accel": -3.2}`。为兼容旧客户端，响应中的 `step` 可省略；如果提供，必须匹配当前请求。控制回复只接受有限数值 `accel`，并限制在 `-9.0` 到 `4.5 m/s²`。

TCP 连接超时上限为 2 秒；单个同步步的发送与回复共享 100 毫秒截止时间，控制行最大为 8 KiB。超时、断连、畸形回复或步号不匹配都会关闭连接并暂停仿真。故障不会自动恢复：请手动重连，或明确选择“切回内置 IDM”；仿真运行期间禁止修改桥接连接。
