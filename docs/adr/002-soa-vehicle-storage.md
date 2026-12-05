# ADR-002：采用 SoA（Structure of Arrays）布局存储车辆状态

- **状态**：已采纳（2026-12-05）

## 背景
传统面向对象仿真习惯使用 `std::vector<Vehicle*>` 或 `std::vector<Vehicle>`（AoS），当仿真循环只读取坐标 `(posX, posY)` 重建空间索引、或只遍历 `(speed, accel)` 做运动学积分时，大量冷字段会挤占 CPU Cache Line。

## 最终决策与代价
- **选择 SoA（`VehicleStateSoA`）**：将 `posX`、`posY`、`speed`、`accel` 等高频热字段按连续数组存放。
- **收益**：空间索引重建、运动学积分与后续上传 OpenGL InstanceBuffer 时局部性极佳，也为后续引入 SIMD / 多线程分片铺平道路。
- **代价**：单车增删不如 AoS 直观，通过集中封装在 `SimuEngine` 内部（配合交换尾部删除策略）控制复杂度。
