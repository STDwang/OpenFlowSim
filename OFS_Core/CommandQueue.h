/***********************************************************************
 * 线程安全命令队列 (CommandQueue)
 * 所有来自 3D 编辑器 UI 或自动驾驶桥接层的写操作（刷车、触发加塞、改参数）
 * 统一封装为命令对象，在仿真线程每个定步长帧边界原子消费，保障确定性回放
 ***********************************************************************/

#pragma once

#include <mutex>
#include <vector>

namespace ofs
{

template <typename TCommand>
class CommandQueue
{
public:
    // 生产者线程（UI / Bridge）：入队一条控制命令
    void enqueueCommand(const TCommand& cmd)
    {
        std::lock_guard<std::mutex> lock(mMutex);
        mlPendingCommands.push_back(cmd);
    }

    // 仿真线程：在单步开始前一次性取出全部待处理命令，最小化锁持有时间
    void drainCommands(std::vector<TCommand>& outCommands)
    {
        outCommands.clear();
        std::lock_guard<std::mutex> lock(mMutex);
        outCommands.swap(mlPendingCommands);
    }

    // 查询当前排队命令数
    std::size_t getPendingCount() const
    {
        std::lock_guard<std::mutex> lock(mMutex);
        return mlPendingCommands.size();
    }

private:
    // 队列同步锁
    mutable std::mutex mMutex;
    // 待消费命令列表
    std::vector<TCommand> mlPendingCommands;
};

} // namespace ofs
