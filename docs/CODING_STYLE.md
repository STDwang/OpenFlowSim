# OpenFlowSim 编码与命名规范

本规范在保持现代 C++20 工程洁癖（零全局可变状态、单向模块依赖、Allman 大括号）的前提下，沿用工程仿真领域熟悉的模块前缀与成员变量前缀风格，确保高可读性与低 Review 成本。

## 1. 模块目录命名

- 业务核心模块统一采用 **`OFS_模块名`**（对应五层架构）：
  - `OFS_Core`、`OFS_Interfaces`、`OFS_RoadNet`、`OFS_Simu`、`OFS_Bridge`、`OFS_Render`、`OFS_Editor`
- 工程辅助目录采用小写复数：`docs/`、`tests/`、`benchmarks/`、`assets/`、`shaders/`。

## 2. 文件命名

- 类头文件与实现文件统一采用 **PascalCase**，且与主类名完全一致（如 `SimuEngine.h` / `SimuEngine.cpp`、`SpatialHashGrid.h`）。
- 纯抽象接口文件以 **`I`** 开头（如 `IDriverModel.h`、`ISimBridge.h`）。
- 头文件保护统一使用 `#pragma once`，文件顶部保留 `/******* 中文模块说明 *******/` 块注释。

## 3. 类型、接口与命名空间

- 全部代码包裹在 `namespace ofs { ... }` 内。
- 类与结构体：**PascalCase**（如 `SimuEngine`、`VehicleStateSoA`、`SimuRunInfo`）。
- 纯抽象接口：**`I` + PascalCase**（如 `IDriverModel`、`ISimBridge`）。
- 枚举类：`enum class` + **PascalCase**（如 `SimuCommandType::SpawnVehicle`）。

## 4. 成员变量与结构体字段

| 类别 | 命名规则 | 示例 |
| :--- | :--- | :--- |
| 类私有/保护通用成员 | `m` + PascalCase | `mStepDt`, `mSimuTimeSec`, `mSpatialGrid` |
| 类私有/保护布尔成员 | `mb` + PascalCase | `mbRunning`, `mbPaused` |
| 类私有/保护指针成员（含智能指针） | `mp` + PascalCase | `mpDriverModel`, `mpSimBridge` |
| 类私有/保护顺序容器 (`vector`/`list`) | `ml` + PascalCase | `mlPendingCommands`, `mlFrameCommands` |
| 类私有/保护哈希映射 (`unordered_map`) | `mh` + PascalCase | `mhCellBuckets`, `mhRoadMap` |
| POD / DTO 结构体公开字段 | camelCase（无前缀） | `vehiCountRunning`, `simuTimeSec`, `posX` |
| 编译期常量 | `k` + PascalCase | `kDefaultStepDt`, `kBenchSteps` |

## 5. 函数、参数与局部变量

- 成员函数与自由函数：**camelCase**，动宾明确（如 `stepOnce()`、`enqueueCommand()`、`getLatestSnapshot()`）。
- 指针形参带 `p` 前缀（如 `IDriverModel* pDriverModel`、`ISimBridge* pBridge`）；普通值与引用形参用 **camelCase**（如 `stepDt`、`outIndices`）。
- 回调成员以 `on` + PascalCase 命名（如 `onStepCompleted`）。
- 局部变量统一 **camelCase**。

## 6. 明确禁止的工程反模式

1. **禁止 `extern g...` 全局可变状态**：所有状态归属于显式实例化对象，确保支持多实例并行仿真与隔离单元测试。
2. **禁止渲染线程直接写仿真状态**：跨线程交互只能走 `CommandQueue`（写）与 `DoubleBuffer`（读）。
3. **禁止底层模块反向 include 上层头文件**：例如 `OFS_Simu` 严禁依赖 OpenGL/GLFW/ImGui。
