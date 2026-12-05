/***********************************************************************
 * 无锁三缓冲快照容器 (TripleBuffer / 兼容别名 DoubleBuffer)
 * 用于严格解耦“仿真计算线程(单写)”与“3D 渲染线程(单读)”
 *
 * 设计要点（详见 docs/adr/001-double-buffer-sync.md）：
 * 传统双缓冲在读者帧耗时超过写者步长（如窗口拖动、vsync 抖动或高负载）时，
 * 写者发布两次后会覆盖读者仍在引用的槽位，导致数据竞争甚至 vector 重分配 UAF。
 * 本容器采用经典 Latest-Wins 无锁三缓冲：
 * - 写者独占 mWriteIndex，发布时仅与中转槽位原子 exchange 并置 dirty 位；
 * - 读者独占 mReadIndex，仅在 dirty 位置位时与中转槽位原子 exchange；
 * - 无论读者多慢，写者永远不会触碰读者当前持有的槽位。
 ***********************************************************************/

#pragma once

#include <array>
#include <atomic>
#include <cstdint>

namespace ofs
{

template <typename T>
class TripleBuffer
{
public:
    TripleBuffer() = default;

    // 仿真线程（单写）：获取当前独占可写的后台缓冲区
    T& getWriteBuffer()
    {
        return mBuffers[mWriteIndex];
    }

    // 仿真线程（单写）：单步计算完成后原子发布新快照到中转槽位
    void publish()
    {
        const std::uint8_t packed = static_cast<std::uint8_t>(mWriteIndex) | kDirtyBit;
        const std::uint8_t prev = mSharedState.exchange(packed, std::memory_order_acq_rel);
        mWriteIndex = static_cast<int>(prev & kIndexMask);
        mVersion.fetch_add(1, std::memory_order_release);
    }

    // 渲染线程（单读）：无锁获取最新已发布快照（若无新帧则继续返回当前独占槽位）
    const T& getReadBuffer() const
    {
        const std::uint8_t cur = mSharedState.load(std::memory_order_acquire);
        if ((cur & kDirtyBit) != 0)
        {
            const std::uint8_t prev =
                mSharedState.exchange(static_cast<std::uint8_t>(mReadIndex), std::memory_order_acq_rel);
            mReadIndex = static_cast<int>(prev & kIndexMask);
        }
        return mBuffers[mReadIndex];
    }

    // 获取当前快照递增版本号，用于判断是否需要刷新 GPU InstanceBuffer
    std::uint64_t getVersion() const
    {
        return mVersion.load(std::memory_order_acquire);
    }

private:
    static constexpr std::uint8_t kIndexMask = 0x03;
    static constexpr std::uint8_t kDirtyBit = 0x04;

    // 三块独立快照槽位：写者、中转、读者三者严格分离
    std::array<T, 3> mBuffers{};
    // 写者独占槽位下标（仅写者线程访问）
    int mWriteIndex = 0;
    // 读者独占槽位下标（仅读者线程访问）
    mutable int mReadIndex = 2;
    // 中转槽位下标 (bit0..1) + 新鲜标志位 (bit2)，初始中转槽位为 1
    mutable std::atomic<std::uint8_t> mSharedState{1};
    // 快照发布版本号
    std::atomic<std::uint64_t> mVersion{0};
};

// 保留 DoubleBuffer 别名以兼容已有引用
template <typename T>
using DoubleBuffer = TripleBuffer<T>;

} // namespace ofs
