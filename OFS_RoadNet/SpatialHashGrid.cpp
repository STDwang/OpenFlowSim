#include "SpatialHashGrid.h"
#include <cmath>

namespace ofs
{

SpatialHashGrid::SpatialHashGrid(float cellSizeMeters)
    : mCellSize(cellSizeMeters > 1.0f ? cellSizeMeters : 1.0f)
    , mInvCellSize(1.0f / mCellSize)
{
}

void SpatialHashGrid::clear()
{
    for (auto& kv : mhCellBuckets)
    {
        kv.second.clear();
    }
}

void SpatialHashGrid::rebuild(const std::vector<float>& posX, const std::vector<float>& posY)
{
    clear();
    const std::size_t count = posX.size();
    for (std::size_t i = 0; i < count; ++i)
    {
        const int cx = static_cast<int>(std::floor(posX[i] * mInvCellSize));
        const int cy = static_cast<int>(std::floor(posY[i] * mInvCellSize));
        mhCellBuckets[encodeCellKey(cx, cy)].push_back(i);
    }
}

void SpatialHashGrid::queryNeighbors(float x, float y, std::vector<std::size_t>& outIndices) const
{
    outIndices.clear();
    const int centerX = static_cast<int>(std::floor(x * mInvCellSize));
    const int centerY = static_cast<int>(std::floor(y * mInvCellSize));

    for (int dx = -1; dx <= 1; ++dx)
    {
        for (int dy = -1; dy <= 1; ++dy)
        {
            auto it = mhCellBuckets.find(encodeCellKey(centerX + dx, centerY + dy));
            if (it != mhCellBuckets.end())
            {
                const auto& bucket = it->second;
                outIndices.insert(outIndices.end(), bucket.begin(), bucket.end());
            }
        }
    }
}

std::size_t SpatialHashGrid::getBucketCount() const
{
    return mhCellBuckets.size();
}

std::int64_t SpatialHashGrid::encodeCellKey(int cellX, int cellY) const
{
    const auto ux = static_cast<std::uint64_t>(static_cast<std::uint32_t>(cellX));
    const auto uy = static_cast<std::uint64_t>(static_cast<std::uint32_t>(cellY));
    return static_cast<std::int64_t>((ux << 32) | uy);
}

} // namespace ofs
