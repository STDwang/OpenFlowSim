/***********************************************************************
 * 2D 空间哈希网格索引 (SpatialHashGrid)
 * 将邻车搜索时间复杂度由 O(N^2) 降至均摊 O(1)，
 * 支撑万级车辆在 50Hz 定步长下的实时跟驰与换道感知查询
 ***********************************************************************/

#pragma once

#include <cstdint>
#include <unordered_map>
#include <vector>

namespace ofs
{

class SpatialHashGrid
{
public:
    explicit SpatialHashGrid(float cellSizeMeters = 20.0f);

    // 清空上一帧网格桶
    void clear();

    // 按当前帧世界坐标重建网格索引
    void rebuild(const std::vector<float>& posX, const std::vector<float>& posY);

    // 查询指定世界坐标周边 3x3 网格内的候选车辆下标
    void queryNeighbors(float x, float y, std::vector<std::size_t>& outIndices) const;

    // 获取当前活跃非空网格数量（用于性能监控）
    std::size_t getBucketCount() const;

private:
    // 将二维网格坐标编码为 64 位哈希键
    std::int64_t encodeCellKey(int cellX, int cellY) const;

    // 网格单元边长 (米)
    float mCellSize;
    // 网格边长倒数，避免循环中重复浮点除法
    float mInvCellSize;
    // 网格桶映射：cellKey -> 落入该网格的车辆数组下标列表
    std::unordered_map<std::int64_t, std::vector<std::size_t>> mhCellBuckets;
};

} // namespace ofs
