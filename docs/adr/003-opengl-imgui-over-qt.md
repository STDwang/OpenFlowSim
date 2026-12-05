# ADR-003：选择原生 OpenGL 4.5 + Dear ImGui 而非 Qt Widgets / QML

- **状态**：已采纳（2026-12-05）

## 背景
本项目目标是面向自动驾驶仿真工具链的高颜值 3D 交互编辑器与高性能开源作品集。

## 最终决策与代价
- **图形层选择现代 OpenGL 4.5 Core (DSA)**：直接掌控 GPU 显存、Instanced Rendering、GPU Picking 与自定义 GLSL Shader，具备真实底层图形学门槛；并抽象渲染层接口以便未来演进 Vulkan。
- **UI 层选择 `GLFW + Dear ImGui (Docking) + ImPlot`**：相比 Qt Widgets/QML，Immediate Mode UI 与每帧刷新的 3D 仿真循环天然契合，无 `.ui` 文件与 `moc` 编译黑盒，工程体积小、人类 Review 成本极低。
- **代价**：不具备 Qt 复杂的原生操作系统桌面表单能力，但对 3D 视口 + 参数面板 + 实时曲线图场景恰是最优解。
