/***********************************************************************
 * 双缓冲快照容器 (DoubleBuffer)
 * 用于解耦“仿真计算线程(单写)”与“3D 渲染/推流线程(单读)”
 * 避免使用全局互斥锁阻塞高频仿真步进或造成 3D 渲染帧率抖动
 ***********************************************************************/

#pragma once

#include <atomic>
#include <array>

namespace ofs
{

template <typename T>
class DoubleBuffer
{
public:
    DoubleBuffer() = default;

    // 仿真线程：获取当前可写的后台缓冲区
    T& getWriteBuffer()
    {
        int writeIndex = 1 - mFrontIndex.load(std::memory_order_relaxed);
        return mBuffers[writeIndex];
    }

    // 仿真线程：单步计算完成后原子发布新快照
    void publish()
    {
        int nextFront = 1 - mFrontIndex.load(std::memory_order_relaxed);
        mFrontIndex.store(nextFront, std::memory_order_release);
        mVersion.fetch_add(1, std::memory_order_relaxed);
    }

    // 渲染/外部线程：无锁读取最新发布的只读快照
    const T& getReadBuffer() const
    {
        int frontIndex = mFrontIndex.load(std::memory_order_acquire);
        return mBuffers[frontIndex];
    }

    // 获取当前快照递增版本号，用于判断是否需要刷新 GPU InstanceBuffer
    std::uint64_t getVersion() const
    {
        return mVersion.load(std::memory_order_relaxed);
    }

private:
    // 前后台双缓冲区实体
    std::array<T, 2> mBuffers{};
    // 当前可供读取的前台缓冲区下标 (0 或 1)
    std::atomic<int> mFrontIndex{0};
    // 快照发布版本号
    std::atomic<std::uint64_t> mVersion{0};
};

} // namespace ofs
