#include "SimuEngine.h"
#include "IdmDriverModel.h"
#include <algorithm>
#include <chrono>
#include <cmath>

namespace ofs
{

SimuEngine::SimuEngine(double stepDt)
    : mStepDt(stepDt > 1e-4 ? stepDt : kDefaultStepDt)
    , mSpatialGrid(20.0f)
    , mpDriverModel(std::make_unique<IdmDriverModel>())
{
    mVehicles.reserve(1024);
}

SimuEngine::~SimuEngine()
{
    stopSimu();
}

void SimuEngine::setDriverModel(std::unique_ptr<IDriverModel> pDriverModel)
{
    if (pDriverModel)
    {
        mpDriverModel = std::move(pDriverModel);
    }
}

void SimuEngine::setSimBridge(ISimBridge* pBridge)
{
    mpSimBridge = pBridge;
}

void SimuEngine::startSimu()
{
    if (mbRunning.exchange(true))
    {
        return;
    }
    mSimuThread = std::thread(&SimuEngine::runLoop, this);
}

void SimuEngine::stopSimu()
{
    if (!mbRunning.exchange(false))
    {
        return;
    }
    if (mSimuThread.joinable())
    {
        mSimuThread.join();
    }
}

void SimuEngine::enqueueCommand(const SimuCommand& cmd)
{
    mCommandQueue.enqueueCommand(cmd);
}

const SimuSnapshot& SimuEngine::getLatestSnapshot() const
{
    return mSnapshotBuffer.getReadBuffer();
}

bool SimuEngine::isRunning() const
{
    return mbRunning.load(std::memory_order_acquire);
}

void SimuEngine::runLoop()
{
    using Clock = std::chrono::steady_clock;
    const auto stepDuration = std::chrono::duration<double>(mStepDt);

    while (mbRunning.load(std::memory_order_acquire))
    {
        const auto frameStart = Clock::now();
        stepOnce();
        const auto elapsed = Clock::now() - frameStart;
        if (elapsed < stepDuration)
        {
            std::this_thread::sleep_for(stepDuration - elapsed);
        }
    }
}

void SimuEngine::stepOnce()
{
    using Clock = std::chrono::steady_clock;
    const auto t0 = Clock::now();

    // 1. 帧边界原子消费外部命令
    processPendingCommands();

    // 2. 重建 2D 空间哈希索引（供横向换道/碰撞/拾取使用）与按车道纵向排序序列（供不限距跟驰使用）
    const std::size_t count = mVehicles.getCount();
    mSpatialGrid.rebuild(mVehicles.posX, mVehicles.posY);

    for (auto& kv : mhLaneVehicleOrder)
    {
        kv.second.clear();
    }
    for (std::size_t i = 0; i < count; ++i)
    {
        const auto roadPart = static_cast<std::uint64_t>(static_cast<std::uint32_t>(mVehicles.roadIds[i]));
        const auto lanePart = static_cast<std::uint64_t>(static_cast<std::uint32_t>(mVehicles.laneIds[i]));
        const auto key = static_cast<std::int64_t>((roadPart << 32) | lanePart);
        mhLaneVehicleOrder[key].push_back(i);
    }
    for (auto& kv : mhLaneVehicleOrder)
    {
        auto& order = kv.second;
        if (order.size() > 1)
        {
            std::sort(order.begin(), order.end(), [this](std::size_t a, std::size_t b)
            {
                if (mVehicles.laneS[a] != mVehicles.laneS[b])
                {
                    return mVehicles.laneS[a] < mVehicles.laneS[b];
                }
                return mVehicles.vehiIds[a] < mVehicles.vehiIds[b];
            });
        }
    }

    // 3. Jacobi 双状态步进：统一读取上一帧状态计算，写入临时缓冲后再整体提交，消除计算顺序依赖
    mlNextPosX.resize(count);
    mlNextSpeed.resize(count);
    mlNextAccel.resize(count);
    mlNextFlags.resize(count);
    const float dt = static_cast<float>(mStepDt);

    for (const auto& kv : mhLaneVehicleOrder)
    {
        const auto& order = kv.second;
        const std::size_t laneCount = order.size();
        for (std::size_t k = 0; k < laneCount; ++k)
        {
            const std::size_t i = order[k];
            DriverPerception perception{};
            perception.egoSpeed = mVehicles.speed[i];
            perception.desiredSpeed = 16.67f; // 默认 60 km/h

            // O(1) 不限距离获取同车道直接前车（彻底修复空间哈希截断导致的追尾穿模）
            if (k + 1 < laneCount)
            {
                const std::size_t leadIdx = order[k + 1];
                const float dx = mVehicles.laneS[leadIdx] - mVehicles.laneS[i];
                const float netGap = dx - 0.5f * (mVehicles.length[i] + mVehicles.length[leadIdx]);
                perception.leadGap = std::max(0.1f, netGap);
                perception.leadSpeed = mVehicles.speed[leadIdx];
            }

            const DriverAction action = mpDriverModel->computeAction(perception);
            const float nextSpeed = std::max(0.0f, mVehicles.speed[i] + action.targetAccel * dt);
            mlNextAccel[i] = action.targetAccel;
            mlNextSpeed[i] = nextSpeed;
            mlNextPosX[i] = mVehicles.posX[i] + 0.5f * (mVehicles.speed[i] + nextSpeed) * dt;

            // 减速度超过阈值时点亮刹车灯标志位 (bit0)
            std::uint8_t flags = mVehicles.signalFlags[i];
            if (action.targetAccel < -0.8f)
            {
                flags |= 0x01;
            }
            else
            {
                flags &= static_cast<std::uint8_t>(~0x01);
            }
            mlNextFlags[i] = flags;
        }
    }

    for (std::size_t i = 0; i < count; ++i)
    {
        mVehicles.accel[i] = mlNextAccel[i];
        mVehicles.speed[i] = mlNextSpeed[i];
        mVehicles.posX[i] = mlNextPosX[i];
        mVehicles.laneS[i] = mlNextPosX[i];
        mVehicles.signalFlags[i] = mlNextFlags[i];
    }

    ++mStepIndex;
    mSimuTimeSec += mStepDt;

    const double costMs = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
    publishSnapshot(costMs);
}

void SimuEngine::processPendingCommands()
{
    mCommandQueue.drainCommands(mlFrameCommands);
    for (const auto& cmd : mlFrameCommands)
    {
        if (cmd.type == SimuCommandType::ClearAll)
        {
            mVehicles.clear();
            mStepIndex = 0;
            mSimuTimeSec = 0.0;
        }
        else if (cmd.type == SimuCommandType::SpawnVehicle)
        {
            mVehicles.vehiIds.push_back(mNextVehicleId++);
            mVehicles.roadIds.push_back(cmd.roadId);
            mVehicles.laneIds.push_back(cmd.laneId);
            mVehicles.posX.push_back(cmd.posX);
            mVehicles.posY.push_back(cmd.posY);
            mVehicles.posZ.push_back(0.0f);
            mVehicles.headingRad.push_back(0.0f);
            mVehicles.laneS.push_back(cmd.posX);
            mVehicles.laneT.push_back(0.0f);
            mVehicles.speed.push_back(cmd.speed);
            mVehicles.accel.push_back(0.0f);
            mVehicles.length.push_back(4.5f);
            mVehicles.width.push_back(1.9f);
            mVehicles.height.push_back(1.5f);
            mVehicles.signalFlags.push_back(cmd.isEgo ? static_cast<std::uint8_t>(0x08) : static_cast<std::uint8_t>(0));
        }
    }
}

void SimuEngine::publishSnapshot(double lastStepCostMs)
{
    SimuSnapshot& dst = mSnapshotBuffer.getWriteBuffer();
    dst.runInfo.stepIndex = mStepIndex;
    dst.runInfo.simuTimeSec = mSimuTimeSec;
    dst.runInfo.vehiCountRunning = mVehicles.getCount();
    dst.runInfo.lastStepCostMs = lastStepCostMs;
    dst.runInfo.threadCount = 1;
    dst.vehicles = mVehicles;

    // 若挂载了外部智驾桥接器，在发布前于写者线程独占态完成同步，严格维护三缓冲单写单读契约
    if (mpSimBridge != nullptr)
    {
        EgoVehicleState egoState{};
        mpSimBridge->syncStep(dst, egoState);
    }

    mSnapshotBuffer.publish();
}

} // namespace ofs
