#include "SimuEngine.h"
#include "VehicleGeometry.h"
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

bool SimuEngine::setSimBridge(ISimBridge* pBridge)
{
    {
        std::lock_guard<std::mutex> lock(mBridgeMutex);
        if (mbRunning.load(std::memory_order_acquire))
        {
            return false;
        }
        mpSimBridge = pBridge;
        mbHasExternalEgoAccel = false;
        mExternalEgoAccel = 0.0f;
        mbBridgeFaulted.store(false, std::memory_order_release);
    }
    publishSnapshot(0.0);
    return true;
}

bool SimuEngine::loadRoadNetwork(const std::string& xodrPath, std::string& outError)
{
    return mRoadNetwork.loadFromXodr(xodrPath, outError);
}

void SimuEngine::resetSafetyMetrics()
{
    mSafetyMetrics = SafetyMetrics{};
    mbEgoWasColliding = false;
    mPrevEgoAccel = 0.0f;
    mbHasPrevEgoAccel = false;
    mbHasExternalEgoAccel = false;
    mExternalEgoAccel = 0.0f;
}

void SimuEngine::loadScenario(const ScenarioDefinition& scenario)
{
    // 清空现有状态与命令队列，确保场景从第 0 秒确定性起跑
    mCommandQueue.drainCommands(mlFrameCommands);
    mVehicles.clear();
    mhActorToVehiId.clear();
    mlScenarioEvents = scenario.events;
    mhActiveSpeedTargets.clear();
    mStepIndex = 0;
    mSimuTimeSec = 0.0;
    mNextVehicleId = 1;
    resetSafetyMetrics();

    for (const auto& entity : scenario.entities)
    {
        RoadPose pose{};
        if (!mRoadNetwork.evalLanePose(entity.roadId, entity.laneId, entity.initS, entity.initOffset, pose))
        {
            pose.posX = entity.initS;
            pose.posY = static_cast<float>(entity.laneId) * 3.5f + entity.initOffset;
            pose.posZ = 0.0f;
            pose.headingRad = 0.0f;
        }

        const std::uint64_t id = mNextVehicleId++;
        mhActorToVehiId[entity.name] = id;

        mVehicles.vehiIds.push_back(id);
        mVehicles.roadIds.push_back(entity.roadId);
        mVehicles.laneIds.push_back(entity.laneId);
        mVehicles.posX.push_back(pose.posX);
        mVehicles.posY.push_back(pose.posY);
        mVehicles.posZ.push_back(pose.posZ);
        mVehicles.headingRad.push_back(pose.headingRad);
        mVehicles.laneS.push_back(entity.initS);
        mVehicles.laneT.push_back(entity.initOffset);
        mVehicles.speed.push_back(entity.initSpeed);
        mVehicles.accel.push_back(0.0f);
        mVehicles.length.push_back(entity.length > 0.5f ? entity.length : 4.5f);
        mVehicles.width.push_back(entity.width > 0.5f ? entity.width : 1.9f);
        mVehicles.height.push_back(entity.height > 0.5f ? entity.height : 1.5f);
        mVehicles.signalFlags.push_back(entity.isEgo ? static_cast<std::uint8_t>(0x08) : static_cast<std::uint8_t>(0));
    }

    updateSafetyMetrics(static_cast<float>(mStepDt));
    publishSnapshot(0.0);
}

const RoadNetwork& SimuEngine::getRoadNetwork() const
{
    return mRoadNetwork;
}

void SimuEngine::setLaneChangeEnabled(bool enabled)
{
    mbLaneChangeEnabled = enabled;
}

void SimuEngine::setTimeScale(double timeScale)
{
    mTimeScale.store(timeScale, std::memory_order_release);
}

double SimuEngine::getTimeScale() const
{
    return mTimeScale.load(std::memory_order_acquire);
}

void SimuEngine::startSimu()
{
    if (mSimuThread.joinable())
    {
        if (mbRunning.load(std::memory_order_acquire))
        {
            return;
        }
        mSimuThread.join();
    }

    {
        std::lock_guard<std::mutex> lock(mBridgeMutex);
        if (mbBridgeFaulted.load(std::memory_order_acquire) || mbRunning.exchange(true))
        {
            return;
        }
    }
    mSimuThread = std::thread(&SimuEngine::runLoop, this);
}

void SimuEngine::stopSimu()
{
    mbRunning.store(false, std::memory_order_release);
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

bool SimuEngine::isBridgeFaulted() const
{
    return mbBridgeFaulted.load(std::memory_order_acquire);
}

void SimuEngine::runLoop()
{
    using Clock = std::chrono::steady_clock;

    while (mbRunning.load(std::memory_order_acquire))
    {
        const auto frameStart = Clock::now();
        stepOnce();
        if (mbBridgeFaulted.load(std::memory_order_acquire))
        {
            mbRunning.store(false, std::memory_order_release);
            break;
        }
        const double scale = mTimeScale.load(std::memory_order_acquire);
        if (scale > 0.0)
        {
            const auto stepDuration = std::chrono::duration<double>(mStepDt / scale);
            const auto elapsed = Clock::now() - frameStart;
            if (elapsed < stepDuration)
            {
                std::this_thread::sleep_for(stepDuration - elapsed);
            }
        }
    }
}

void SimuEngine::stepOnce()
{
    if (mbBridgeFaulted.load(std::memory_order_acquire))
    {
        return;
    }

    using Clock = std::chrono::steady_clock;
    const auto t0 = Clock::now();

    // 1. 帧边界原子消费外部命令与 OpenSCENARIO 定时事件
    processPendingCommands();
    processScenarioEvents(static_cast<float>(mStepDt));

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

    // 3. Jacobi 双状态步进：统一读取上一帧状态计算 IDM 跟驰与 MOBIL 换道，再整体提交
    mlNextLaneId.resize(count);
    mlNextLaneS.resize(count);
    mlNextLaneT.resize(count);
    mlNextSpeed.resize(count);
    mlNextAccel.resize(count);
    mlNextFlags.resize(count);
    const float dt = static_cast<float>(mStepDt);

    auto makeLaneKey = [](std::int32_t roadId, std::int32_t laneId) -> std::int64_t
    {
        const auto roadPart = static_cast<std::uint64_t>(static_cast<std::uint32_t>(roadId));
        const auto lanePart = static_cast<std::uint64_t>(static_cast<std::uint32_t>(laneId));
        return static_cast<std::int64_t>((roadPart << 32) | lanePart);
    };

    // 辅助函数：评估将车辆 i 放入目标车道 targetLaneId 时的 MOBIL 安全与加速度增益
    auto evalMobilLaneChange = [&](std::size_t i,
                                   std::int32_t targetLaneId,
                                   float currSelfAccel,
                                   float& outIncentive) -> bool
    {
        const std::int32_t roadId = mVehicles.roadIds[i];
        const float selfS = mVehicles.laneS[i];
        if (!mRoadNetwork.hasDrivingLane(roadId, targetLaneId, selfS))
        {
            return false;
        }

        const auto it = mhLaneVehicleOrder.find(makeLaneKey(roadId, targetLaneId));
        float newLeadGap = 1e6f;
        float newLeadSpeed = 0.0f;
        bool hasNewBack = false;
        std::size_t newBackIdx = 0;
        float newBackGap = 1e6f;

        if (it != mhLaneVehicleOrder.end() && !it->second.empty())
        {
            const auto& targetOrder = it->second;
            auto upperIt = std::upper_bound(targetOrder.begin(), targetOrder.end(), selfS,
                [this](float sVal, std::size_t idx) { return sVal < mVehicles.laneS[idx]; });

            if (upperIt != targetOrder.end())
            {
                const std::size_t leadIdx = *upperIt;
                const float gap = (mVehicles.laneS[leadIdx] - selfS) - 0.5f * (mVehicles.length[i] + mVehicles.length[leadIdx]);
                if (gap < 6.0f)
                {
                    return false; // 与目标车道前车净距不足，拒绝换道
                }
                newLeadGap = gap;
                newLeadSpeed = mVehicles.speed[leadIdx];
            }

            if (upperIt != targetOrder.begin())
            {
                const std::size_t backIdx = *std::prev(upperIt);
                const float gap = (selfS - mVehicles.laneS[backIdx]) - 0.5f * (mVehicles.length[i] + mVehicles.length[backIdx]);
                if (gap < 6.0f)
                {
                    return false; // 与目标车道后车净距不足，拒绝换道
                }
                hasNewBack = true;
                newBackIdx = backIdx;
                newBackGap = gap;
            }
        }

        // 计算本车切入目标车道后的预期加速度
        DriverPerception newSelfPerc{};
        newSelfPerc.egoSpeed = mVehicles.speed[i];
        newSelfPerc.desiredSpeed = 16.67f;
        newSelfPerc.leadGap = newLeadGap;
        newSelfPerc.leadSpeed = newLeadSpeed;
        const float newSelfAccel = mpDriverModel->computeAction(newSelfPerc).targetAccel;

        // MOBIL 安全判据：不得迫使目标车道新后车紧急制动 (a_new_back >= -3.0 m/s^2)
        float backDelta = 0.0f;
        if (hasNewBack)
        {
            DriverPerception backNewPerc{};
            backNewPerc.egoSpeed = mVehicles.speed[newBackIdx];
            backNewPerc.desiredSpeed = 16.67f;
            backNewPerc.leadGap = newBackGap;
            backNewPerc.leadSpeed = mVehicles.speed[i];
            const float backNewAccel = mpDriverModel->computeAction(backNewPerc).targetAccel;
            if (backNewAccel < -3.0f)
            {
                return false;
            }
            backDelta = backNewAccel - mVehicles.accel[newBackIdx];
        }

        // MOBIL 激励判据：礼貌系数 p = 0.25，换道阈值 = 0.45 m/s^2
        constexpr float kPoliteness = 0.25f;
        constexpr float kAccelThreshold = 0.45f;
        outIncentive = (newSelfAccel - currSelfAccel) + kPoliteness * backDelta;
        return outIncentive > kAccelThreshold;
    };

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

            // O(1) 不限距离获取同车道直接前车
            if (k + 1 < laneCount)
            {
                const std::size_t leadIdx = order[k + 1];
                const float dx = mVehicles.laneS[leadIdx] - mVehicles.laneS[i];
                const float netGap = dx - 0.5f * (mVehicles.length[i] + mVehicles.length[leadIdx]);
                perception.leadGap = std::max(0.1f, netGap);
                perception.leadSpeed = mVehicles.speed[leadIdx];
            }

            DriverAction action = mpDriverModel->computeAction(perception);
            const bool isEgo = (mVehicles.signalFlags[i] & 0x08) != 0;

            // 若外部联合仿真桥接器下发了 Ego 加速度指令，优先由外部规控算法闭环接管 Ego
            if (isEgo && mbHasExternalEgoAccel)
            {
                action.targetAccel = std::clamp(mExternalEgoAccel, -9.0f, 4.5f);
            }
            else
            {
                // 若该车辆正处于 OpenSCENARIO SpeedAction 强制变速阶段（如前车 AEB 急刹），按设定减速度收敛
                const auto spIt = mhActiveSpeedTargets.find(mVehicles.vehiIds[i]);
                if (spIt != mhActiveSpeedTargets.end())
                {
                    const float targetV = spIt->second.targetSpeed;
                    const float diffV = targetV - mVehicles.speed[i];
                    if (std::abs(diffV) <= 0.15f)
                    {
                        action.targetAccel = 0.0f;
                    }
                    else
                    {
                        const float desiredAcc = std::clamp(diffV / std::max(dt, 1e-3f),
                                                            -spIt->second.decelRate,
                                                            spIt->second.decelRate);
                        action.targetAccel = std::min(action.targetAccel, desiredAcc);
                    }
                }
            }

            const float nextSpeed = std::max(0.0f, mVehicles.speed[i] + action.targetAccel * dt);
            const float ds = 0.5f * (mVehicles.speed[i] + nextSpeed) * dt;

            std::int32_t nextLaneId = mVehicles.laneIds[i];
            float nextLaneT = mVehicles.laneT[i];

            // 仅在车辆已回正车道中心、且非 Ego 自车被强制锁定、且受到前车阻挡时评估 MOBIL 换道
            if (mbLaneChangeEnabled && !isEgo && std::abs(nextLaneT) < 0.15f && perception.leadGap < 40.0f)
            {
                float leftInc = -1e6f;
                float rightInc = -1e6f;
                const bool canLeft = evalMobilLaneChange(i, nextLaneId + 1, action.targetAccel, leftInc);
                const bool canRight = evalMobilLaneChange(i, nextLaneId - 1, action.targetAccel, rightInc);

                if (canLeft && (!canRight || leftInc >= rightInc))
                {
                    // 向左换道 (laneId + 1，位于左侧 t 更正)：切入新车道后初始横向偏移为 -3.5m，再平滑归零
                    nextLaneId += 1;
                    nextLaneT = -3.5f;
                }
                else if (canRight)
                {
                    // 向右换道 (laneId - 1，位于右侧 t 更负)：切入新车道后初始横向偏移为 +3.5m，再平滑归零
                    nextLaneId -= 1;
                    nextLaneT = 3.5f;
                }
            }

            // 平滑横向收敛 (1.8 m/s，约 1.9 秒完成一次标准车道变换)
            float latVel = 0.0f;
            if (std::abs(nextLaneT) > 1e-3f)
            {
                const float maxStepT = 1.8f * dt;
                if (std::abs(nextLaneT) <= maxStepT)
                {
                    latVel = -nextLaneT / dt;
                    nextLaneT = 0.0f;
                }
                else
                {
                    const float dir = (nextLaneT > 0.0f) ? -1.0f : 1.0f;
                    latVel = dir * 1.8f;
                    nextLaneT += dir * maxStepT;
                }
            }

            mlNextLaneId[i] = nextLaneId;
            mlNextLaneS[i] = mVehicles.laneS[i] + ds;
            mlNextLaneT[i] = nextLaneT;
            mlNextAccel[i] = action.targetAccel;
            mlNextSpeed[i] = nextSpeed;

            // 灯光标志位更新：bit0 刹车灯, bit1 左转向灯, bit2 右转向灯
            std::uint8_t flags = static_cast<std::uint8_t>(mVehicles.signalFlags[i] & ~0x07);
            if (action.targetAccel < -0.8f)
            {
                flags |= 0x01;
            }
            if (latVel > 0.2f)
            {
                flags |= 0x02; // 向左变道转向灯
            }
            else if (latVel < -0.2f)
            {
                flags |= 0x04; // 向右变道转向灯
            }
            mlNextFlags[i] = flags;
        }
    }

    // 4. 提交新状态并映射 Frenet (roadId, laneId, laneS, laneT) -> 3D 世界坐标与弯道航向
    for (std::size_t i = 0; i < count; ++i)
    {
        const float prevLaneT = mVehicles.laneT[i];
        mVehicles.laneIds[i] = mlNextLaneId[i];
        mVehicles.laneS[i] = mlNextLaneS[i];
        mVehicles.laneT[i] = mlNextLaneT[i];
        mVehicles.accel[i] = mlNextAccel[i];
        mVehicles.speed[i] = mlNextSpeed[i];
        mVehicles.signalFlags[i] = mlNextFlags[i];

        RoadPose pose{};
        if (mRoadNetwork.evalLanePose(mVehicles.roadIds[i], mVehicles.laneIds[i], mVehicles.laneS[i], mVehicles.laneT[i], pose))
        {
            mVehicles.posX[i] = pose.posX;
            mVehicles.posY[i] = pose.posY;
            mVehicles.posZ[i] = pose.posZ;
            // 换道过程中叠加微小切向横摆角，提升 3D 视觉真实感
            const float deltaT = mVehicles.laneT[i] - prevLaneT;
            float slipYaw = 0.0f;
            if (std::abs(deltaT) < 1.0f) // 过滤刚切换 laneId 时的 3.5m 坐标系跳变
            {
                const float latV = deltaT / dt;
                slipYaw = std::clamp(std::atan2(latV, std::max(mVehicles.speed[i], 4.0f)), -0.22f, 0.22f);
            }
            mVehicles.headingRad[i] = pose.headingRad + slipYaw;
        }
    }

    ++mStepIndex;
    mSimuTimeSec += mStepDt;
    updateSafetyMetrics(dt);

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
            mhActorToVehiId.clear();
            mlScenarioEvents.clear();
            mhActiveSpeedTargets.clear();
            mStepIndex = 0;
            mSimuTimeSec = 0.0;
            resetSafetyMetrics();
        }
        else if (cmd.type == SimuCommandType::SpawnVehicle)
        {
            RoadPose pose{};
            const float initS = cmd.posX;
            if (!mRoadNetwork.evalLanePose(cmd.roadId, cmd.laneId, initS, 0.0f, pose))
            {
                pose.posX = cmd.posX;
                pose.posY = cmd.posY;
                pose.posZ = 0.0f;
                pose.headingRad = 0.0f;
            }

            mVehicles.vehiIds.push_back(mNextVehicleId++);
            mVehicles.roadIds.push_back(cmd.roadId);
            mVehicles.laneIds.push_back(cmd.laneId);
            mVehicles.posX.push_back(pose.posX);
            mVehicles.posY.push_back(pose.posY);
            mVehicles.posZ.push_back(pose.posZ);
            mVehicles.headingRad.push_back(pose.headingRad);
            mVehicles.laneS.push_back(initS);
            mVehicles.laneT.push_back(0.0f);
            mVehicles.speed.push_back(cmd.speed);
            mVehicles.accel.push_back(0.0f);
            mVehicles.length.push_back(4.5f);
            mVehicles.width.push_back(1.9f);
            mVehicles.height.push_back(1.5f);
            mVehicles.signalFlags.push_back(cmd.isEgo ? static_cast<std::uint8_t>(0x08) : static_cast<std::uint8_t>(0));
        }
        else if (cmd.type == SimuCommandType::TriggerCutIn)
        {
            // 查找 Ego 车辆作为切入目标车道参考
            std::size_t egoIdx = mVehicles.getCount();
            for (std::size_t i = 0; i < mVehicles.getCount(); ++i)
            {
                if ((mVehicles.signalFlags[i] & 0x08) != 0)
                {
                    egoIdx = i;
                    break;
                }
            }
            if (egoIdx < mVehicles.getCount())
            {
                const std::int32_t targetLane = mVehicles.laneIds[egoIdx];
                const float egoS = mVehicles.laneS[egoIdx];
                std::size_t bestIdx = mVehicles.getCount();
                float bestDist = 1e6f;

                for (std::size_t i = 0; i < mVehicles.getCount(); ++i)
                {
                    if (i == egoIdx || mVehicles.roadIds[i] != mVehicles.roadIds[egoIdx])
                    {
                        continue;
                    }
                    if (cmd.targetVehicleId != 0 && mVehicles.vehiIds[i] != cmd.targetVehicleId)
                    {
                        continue;
                    }
                    const std::int32_t laneDiff = mVehicles.laneIds[i] - targetLane;
                    if (std::abs(laneDiff) != 1)
                    {
                        continue;
                    }
                    const float ds = mVehicles.laneS[i] - egoS;
                    if (ds > 6.0f && ds < 35.0f && ds < bestDist)
                    {
                        bestDist = ds;
                        bestIdx = i;
                    }
                }

                if (bestIdx < mVehicles.getCount())
                {
                    const std::int32_t oldLane = mVehicles.laneIds[bestIdx];
                    mVehicles.laneIds[bestIdx] = targetLane;
                    // 从右侧切入 (+1) 初始偏移 -3.5m；从左侧切入 (-1) 初始偏移 +3.5m
                    mVehicles.laneT[bestIdx] = (targetLane > oldLane) ? -3.5f : 3.5f;
                    mVehicles.speed[bestIdx] = std::min(mVehicles.speed[bestIdx], std::max(6.0f, mVehicles.speed[egoIdx] * 0.65f));
                }
            }
        }
    }
}

void SimuEngine::processScenarioEvents(float /*dt*/)
{
    if (mlScenarioEvents.empty())
    {
        return;
    }

    for (auto& ev : mlScenarioEvents)
    {
        if (ev.triggered || mSimuTimeSec < ev.triggerTimeSec)
        {
            continue;
        }
        ev.triggered = true;

        const auto idIt = mhActorToVehiId.find(ev.actorName);
        if (idIt == mhActorToVehiId.end())
        {
            continue;
        }
        const std::uint64_t targetId = idIt->second;

        // 查找该实体在 SoA 中的索引
        std::size_t idx = mVehicles.getCount();
        for (std::size_t i = 0; i < mVehicles.getCount(); ++i)
        {
            if (mVehicles.vehiIds[i] == targetId)
            {
                idx = i;
                break;
            }
        }
        if (idx >= mVehicles.getCount())
        {
            continue;
        }

        if (ev.actionType == ScenarioActionType::LaneChange)
        {
            const std::int32_t oldLane = mVehicles.laneIds[idx];
            if (ev.targetLaneId != oldLane)
            {
                mVehicles.laneIds[idx] = ev.targetLaneId;
                // 目标车道在左侧 (laneId 增大) 初始横向偏移 -3.5m；右侧则 +3.5m
                mVehicles.laneT[idx] = (ev.targetLaneId > oldLane) ? -3.5f : 3.5f;
            }
        }
        else if (ev.actionType == ScenarioActionType::SetSpeed)
        {
            const float curSpeed = mVehicles.speed[idx];
            const float dur = std::max(ev.durationSec, 0.2f);
            const float rate = std::clamp(std::abs(curSpeed - ev.targetSpeed) / dur, 2.0f, 9.0f);
            mhActiveSpeedTargets[targetId] = ActiveSpeedTarget{ev.targetSpeed, rate};
        }
    }
}

void SimuEngine::updateSafetyMetrics(float dt)
{
    const std::size_t count = mVehicles.getCount();
    std::size_t egoIdx = count;
    for (std::size_t i = 0; i < count; ++i)
    {
        if ((mVehicles.signalFlags[i] & 0x08) != 0)
        {
            egoIdx = i;
            break;
        }
    }

    if (egoIdx >= count)
    {
        mSafetyMetrics.hasEgo = false;
        mSafetyMetrics.currentStatus = CurrentSafetyStatus::NoEgo;
        mSafetyMetrics.currentTtcSec = kSafetyTtcUnavailableSec;
        mSafetyMetrics.currentLeadGapM = kSafetyGapUnavailableM;
        mSafetyMetrics.currentRequiredGapM = kSafetyStandstillGapM;
        mbEgoWasColliding = false;
        return;
    }

    mSafetyMetrics.hasEgo = true;
    const float egoX = mVehicles.posX[egoIdx];
    const float egoY = mVehicles.posY[egoIdx];
    const float egoS = mVehicles.laneS[egoIdx];
    const float egoSpeed = mVehicles.speed[egoIdx];
    const float egoAccel = mVehicles.accel[egoIdx];
    const std::int32_t egoRoad = mVehicles.roadIds[egoIdx];
    const std::int32_t egoLane = mVehicles.laneIds[egoIdx];
    const float egoHalfL = 0.5f * mVehicles.length[egoIdx];
    const float egoHalfW = 0.5f * mVehicles.width[egoIdx];
    mSafetyMetrics.currentRequiredGapM =
        kSafetyStandstillGapM + std::max(0.0f, egoSpeed) * kSafetyTimeHeadwaySec;

    // 舒适度与急刹统计
    if (egoAccel < 0.0f)
    {
        mSafetyMetrics.maxDecelMps2 = std::max(mSafetyMetrics.maxDecelMps2, -egoAccel);
    }
    if (mbHasPrevEgoAccel && dt > 1e-4f)
    {
        const float jerk = std::abs(egoAccel - mPrevEgoAccel) / dt;
        mSafetyMetrics.maxJerkMps3 = std::max(mSafetyMetrics.maxJerkMps3, jerk);
    }
    mPrevEgoAccel = egoAccel;
    mbHasPrevEgoAccel = true;

    // 计算当前最近同车道前车净距、实时 TTC 与空间碰撞判定
    float bestLeadGap = 999.0f;
    float bestTtc = 99.9f;
    bool hitThisFrame = false;

    const float cosH = std::cos(mVehicles.headingRad[egoIdx]);
    const float sinH = std::sin(mVehicles.headingRad[egoIdx]);
    const OrientedBox2D egoBox{egoX, egoY, mVehicles.headingRad[egoIdx], egoHalfL, egoHalfW};

    for (std::size_t i = 0; i < count; ++i)
    {
        if (i == egoIdx)
        {
            continue;
        }

        const OrientedBox2D otherBox{
            mVehicles.posX[i],
            mVehicles.posY[i],
            mVehicles.headingRad[i],
            0.5f * mVehicles.length[i],
            0.5f * mVehicles.width[i]};
        const float otherCosH = std::cos(otherBox.headingRad);
        const float otherSinH = std::sin(otherBox.headingRad);

        // SAT tests both vehicles' local axes, so arbitrary yaw angles are handled correctly.
        if (orientedBoxesOverlap(egoBox, otherBox, cosH, sinH, otherCosH, otherSinH))
        {
            hitThisFrame = true;
        }

        const float dx = mVehicles.posX[i] - egoX;
        const float dy = mVehicles.posY[i] - egoY;
        const float localLong = dx * cosH + dy * sinH;
        const float localLat = -dx * sinH + dy * cosH;
        const float sumHalfL =
            egoHalfL + projectedHalfExtent(otherBox, cosH, sinH, otherCosH, otherSinH);
        const float sumHalfW =
            egoHalfW + projectedHalfExtent(otherBox, -sinH, cosH, otherCosH, otherSinH);

        // 同车道或横向侵入 Ego 车道的前方车辆均计入 TTC
        const bool sameLane = (mVehicles.roadIds[i] == egoRoad && mVehicles.laneIds[i] == egoLane);
        const bool intrudingFront = (localLong > 0.0f && std::abs(localLat) < sumHalfW + 0.35f);
        if ((sameLane && mVehicles.laneS[i] > egoS) || intrudingFront)
        {
            const float gap = sameLane
                                  ? std::max(0.0f, (mVehicles.laneS[i] - egoS) - sumHalfL)
                                  : std::max(0.0f, localLong - sumHalfL);
            if (gap < bestLeadGap)
            {
                bestLeadGap = gap;
            }
            const float otherLongitudinalSpeed =
                projectedSpeed(mVehicles.speed[i], otherCosH, otherSinH, cosH, sinH);
            const float closingSpeed = egoSpeed - otherLongitudinalSpeed;
            if (closingSpeed > 0.1f)
            {
                const float ttc = std::clamp(gap / closingSpeed, 0.0f, 99.9f);
                if (ttc < bestTtc)
                {
                    bestTtc = ttc;
                }
            }
        }
    }

    mSafetyMetrics.currentLeadGapM = bestLeadGap;
    mSafetyMetrics.minLeadGapM = std::min(mSafetyMetrics.minLeadGapM, bestLeadGap);
    mSafetyMetrics.currentTtcSec = bestTtc;
    mSafetyMetrics.minTtcSec = std::min(mSafetyMetrics.minTtcSec, bestTtc);
    if (hitThisFrame)
    {
        mSafetyMetrics.currentStatus = CurrentSafetyStatus::Collision;
    }
    else if (bestTtc < kSafetyWarningTtcSec)
    {
        mSafetyMetrics.currentStatus = CurrentSafetyStatus::Warning;
    }
    else if (bestLeadGap <= mSafetyMetrics.currentRequiredGapM)
    {
        mSafetyMetrics.currentStatus = CurrentSafetyStatus::CloseGap;
    }
    else
    {
        mSafetyMetrics.currentStatus = CurrentSafetyStatus::Pass;
    }

    if (hitThisFrame)
    {
        if (!mSafetyMetrics.collisionDetected)
        {
            mSafetyMetrics.collisionDetected = true;
        }
        if (!mbEgoWasColliding)
        {
            ++mSafetyMetrics.collisionCount;
        }
    }
    mbEgoWasColliding = hitThisFrame;
}

void SimuEngine::publishSnapshot(double lastStepCostMs)
{
    SimuSnapshot& dst = mSnapshotBuffer.getWriteBuffer();
    dst.runInfo.stepIndex = mStepIndex;
    dst.runInfo.simuTimeSec = mSimuTimeSec;
    dst.runInfo.vehiCountRunning = mVehicles.getCount();
    dst.runInfo.lastStepCostMs = lastStepCostMs;
    dst.runInfo.threadCount = 1;
    dst.safety = mSafetyMetrics;
    dst.bridge = SimBridgeStatus{};
    dst.vehicles = mVehicles;

    // 桥接同步失败后不再调用外部控制器，避免静默回退到内置驾驶模型。
    std::lock_guard<std::mutex> bridgeLock(mBridgeMutex);
    if (mpSimBridge != nullptr && !mbBridgeFaulted.load(std::memory_order_acquire))
    {
        EgoVehicleState egoState{};
        const bool synced = mpSimBridge->syncStep(dst, egoState);
        dst.bridge.syncedFrameCount = mpSimBridge->getSyncedFrameCount();
        if (!synced)
        {
            mbHasExternalEgoAccel = false;
            mbBridgeFaulted.store(true, std::memory_order_release);
            dst.bridge.state = SimBridgeState::Faulted;
            dst.bridge.lastError = mpSimBridge->getLastError();
            if (dst.bridge.lastError.empty())
            {
                dst.bridge.lastError = "外部联合仿真同步失败";
            }
        }
        else if (egoState.isValid && egoState.overrideAccel)
        {
            mbHasExternalEgoAccel = true;
            mExternalEgoAccel = egoState.targetAccel;
            dst.bridge.state = SimBridgeState::Connected;
        }
        else
        {
            mbHasExternalEgoAccel = false;
            dst.bridge.state = SimBridgeState::Connected;
        }
    }
    else if (mbBridgeFaulted.load(std::memory_order_acquire))
    {
        mbHasExternalEgoAccel = false;
        dst.bridge.state = SimBridgeState::Faulted;
        if (mpSimBridge != nullptr)
        {
            dst.bridge.syncedFrameCount = mpSimBridge->getSyncedFrameCount();
            dst.bridge.lastError = mpSimBridge->getLastError();
        }
    }
    else
    {
        mbHasExternalEgoAccel = false;
        dst.bridge.state = SimBridgeState::Disconnected;
    }

    mSnapshotBuffer.publish();
}

} // namespace ofs
