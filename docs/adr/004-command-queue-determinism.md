# ADR-004：使用线程安全 CommandQueue 保障确定性回放

- **状态**：已采纳（2026-12-05）

## 背景
自动驾驶回归测试要求“给定相同初始路网、随机种子与外部事件流，每次仿真必须产出逐 bit 一致的结果”。如果 UI 线程在任意时刻直接修改仿真内存，会破坏确定性并引发数据竞争。

## 最终决策与代价
- **所有外部写操作（刷车、拖拽加塞、修改车流参数）必须封装为 `SimuCommand` 投入 `CommandQueue`**，仅在 `SimuEngine::stepOnce()` 帧边界一次性 `drainCommands()` 原子执行。
- **收益**：天然支持将 `mlFrameCommands` 序列化落盘，实现完整的确定性录制与回放（Deterministic Replay）。
