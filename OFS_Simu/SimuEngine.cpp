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

    // 2. 重建空间哈希索引
    const std::size_t count = mVehicles.getCount();
    mSpatialGrid.rebuild(mVehicles.posX, mVehicles.posY);

    // 3. 按 SoA 连续内存推进每辆车的感知与运动学积分
    std::vector<std::size_t> neighbors;
    neighbors.reserve(32);
    const float dt = static_cast<float>(mStepDt);

    for (std::size_t i = 0; i < count; ++i)
    {
        DriverPerception perception{};
        perception.egoSpeed = mVehicles.speed[i];
        perception.desiredSpeed = 16.67f; // 默认 60 km/h

        // 基于空间哈希检索同车道最近前车
        mSpatialGrid.queryNeighbors(mVehicles.posX[i], mVehicles.posY[i], neighbors);
        for (std::size_t j : neighbors)
        {
            if (j == i || mVehicles.laneIds[j] != mVehicles.laneIds[i])
            {
                continue;
            }
            const float dx = mVehicles.posX[j] - mVehicles.posX[i];
            if (dx > 0.0f)
            {
                const float netGap = dx - 0.5f * (mVehicles.length[i] + mVehicles.length[j]);
                if (netGap < perception.leadGap)
                {
                    perception.leadGap = std::max(0.1f, netGap);
                    perception.leadSpeed = mVehicles.speed[j];
                }
            }
        }

        const DriverAction action = mpDriverModel->computeAction(perception);
        mVehicles.accel[i] = action.targetAccel;

        // 半隐式欧拉积分更新速度与位移
        const float nextSpeed = std::max(0.0f, mVehicles.speed[i] + action.targetAccel * dt);
        mVehicles.posX[i] += 0.5f * (mVehicles.speed[i] + nextSpeed) * dt;
        mVehicles.laneS[i] = mVehicles.posX[i];
        mVehicles.speed[i] = nextSpeed;

        // 减速度超过阈值时点亮刹车灯标志位 (bit0)
        if (action.targetAccel < -0.8f)
        {
            mVehicles.signalFlags[i] |= 0x01;
        }
        else
        {
            mVehicles.signalFlags[i] &= static_cast<std::uint8_t>(~0x01);
        }
    }

    ++mStepIndex;
    mSimuTimeSec += mStepDt;

    const double costMs = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
    publishSnapshot(costMs);

    // 4. 若挂载了外部智驾桥接器，执行同步步进
    if (mpSimBridge != nullptr)
    {
        EgoVehicleState egoState{};
        mpSimBridge->syncStep(mSnapshotBuffer.getReadBuffer(), egoState);
    }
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
    mSnapshotBuffer.publish();
}

} // namespace ofs
