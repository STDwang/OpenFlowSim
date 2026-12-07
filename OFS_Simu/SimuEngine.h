/***********************************************************************
 * 确定性多线程仿真引擎 (SimuEngine)
 * 核心职责：
 * 1. 管理独立定步长仿真线程与启停/单步状态机
 * 2. 在每帧边界原子消费 CommandQueue，保证确定性回放
 * 3. 通过 DoubleBuffer 发布只读快照供 OpenGL 渲染线程与智驾桥接层消费
 ***********************************************************************/

#pragma once

#include "CommandQueue.h"
#include "DoubleBuffer.h"
#include "IDriverModel.h"
#include "ISimBridge.h"
#include "RoadNetwork.h"
#include "SimuTypes.h"
#include "SpatialHashGrid.h"
#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

namespace ofs
{

// 仿真控制命令类型
enum class SimuCommandType : std::uint8_t
{
    SpawnVehicle = 0,
    ClearAll = 1,
    TriggerCutIn = 2
};

// 线程间传递的控制命令对象
struct SimuCommand
{
    SimuCommandType type = SimuCommandType::SpawnVehicle;
    std::int32_t roadId = 0;
    std::int32_t laneId = 0;
    float posX = 0.0f;
    float posY = 0.0f;
    float speed = 10.0f;
    bool isEgo = false;
    std::uint64_t targetVehicleId = 0;
};

class SimuEngine
{
public:
    explicit SimuEngine(double stepDt = kDefaultStepDt);
    ~SimuEngine();

    // 禁止拷贝，避免线程句柄与状态归属歧义
    SimuEngine(const SimuEngine&) = delete;
    SimuEngine& operator=(const SimuEngine&) = delete;

    // 注入驾驶行为模型（转移所有权，支持运行时前切换）
    void setDriverModel(std::unique_ptr<IDriverModel> pDriverModel);

    // 绑定自动驾驶联合仿真桥接器（非拥有指针，由外部生命周期管理）
    bool setSimBridge(ISimBridge* pBridge);

    // 加载 ASAM OpenDRIVE (.xodr) 真实路网（需在仿真未运行或重置前调用）
    bool loadRoadNetwork(const std::string& xodrPath, std::string& outError);

    // 加载标准 OpenSCENARIO (.xosc) 解析结果（重置车辆、注册动态触发事件与安全评测器）
    void loadScenario(const ScenarioDefinition& scenario);

    // 重置安全评测统计指标
    void resetSafetyMetrics();

    // 获取当前加载的路网只读引用（供渲染层提取 3D 路面与标线网格）
    const RoadNetwork& getRoadNetwork() const;

    // 开关 MOBIL 自动换道模型（默认开启）
    void setLaneChangeEnabled(bool enabled);

    // 设置仿真加速倍数（例如 0.5 / 1.0 / 2.0 / 5.0 / 10.0；<= 0 表示不限速全速运行）
    void setTimeScale(double timeScale);
    double getTimeScale() const;

    // 启动后台定步长仿真线程
    void startSimu();

    // 安全停止并回收仿真线程
    void stopSimu();

    // 同步推进一个固定仿真步长（供无头单测、压测与确定性回放直接调用）
    void stepOnce();

    // 线程安全：投递外部控制命令（刷车 / 触发加塞 / 重置）
    void enqueueCommand(const SimuCommand& cmd);

    // 无锁读取最新仿真快照（供 3D 渲染线程每帧消费）
    const SimuSnapshot& getLatestSnapshot() const;

    // 查询仿真线程是否运行中
    bool isRunning() const;
    bool isBridgeFaulted() const;

private:
    // 后台仿真主循环
    void runLoop();

    // 消费本帧到达的控制命令
    void processPendingCommands();

    // 检查并触发到期的 OpenSCENARIO 动态事件
    void processScenarioEvents(float dt);

    // 计算并更新本帧 Ego 智驾安全评测指标 (TTC / 碰撞 / 最大减速度 / 急动度)
    void updateSafetyMetrics(float dt);

    // 发布当前内部状态到双缓冲快照
    void publishSnapshot(double lastStepCostMs);

    // 固定仿真步长 (秒)
    double mStepDt;
    // 累计步数与逻辑时间
    std::uint64_t mStepIndex = 0;
    double mSimuTimeSec = 0.0;
    // 递增车辆 ID 分配器
    std::uint64_t mNextVehicleId = 1;

    // 仿真线程运行标志与加速倍数（原子变量支持运行期无锁调节）
    std::atomic<bool> mbRunning{false};
    std::atomic<bool> mbBridgeFaulted{false};
    std::atomic<double> mTimeScale{1.0};
    // 独立仿真工作线程
    std::thread mSimuThread;

    // 当前活跃车辆的 SoA 内部状态（仅仿真线程独占写）
    VehicleStateSoA mVehicles;
    // ASAM OpenDRIVE 静态路网与 Frenet 坐标映射
    RoadNetwork mRoadNetwork;
    // OpenSCENARIO 实体名 -> 车辆 ID 映射与动态事件表
    std::unordered_map<std::string, std::uint64_t> mhActorToVehiId;
    std::vector<ScenarioEventDesc> mlScenarioEvents;
    struct ActiveSpeedTarget
    {
        float targetSpeed = 0.0f;
        float decelRate = 4.0f;
    };
    std::unordered_map<std::uint64_t, ActiveSpeedTarget> mhActiveSpeedTargets;
    // 实时安全评测状态
    SafetyMetrics mSafetyMetrics;
    bool mbEgoWasColliding = false;
    float mPrevEgoAccel = 0.0f;
    bool mbHasPrevEgoAccel = false;
    // 外部联合仿真桥接回传的 Ego 加速度覆盖指令（用于下一帧闭环控制）
    bool mbHasExternalEgoAccel = false;
    float mExternalEgoAccel = 0.0f;
    // 是否启用 MOBIL 自动换道
    bool mbLaneChangeEnabled = true;
    // 2D 空间哈希索引
    SpatialHashGrid mSpatialGrid;
    // 当前激活的驾驶行为模型
    std::unique_ptr<IDriverModel> mpDriverModel;
    // 可选外部智驾桥接器
    std::mutex mBridgeMutex;
    ISimBridge* mpSimBridge = nullptr;

    // 外部控制命令队列与本帧消费缓冲
    CommandQueue<SimuCommand> mCommandQueue;
    std::vector<SimuCommand> mlFrameCommands;
    // 按 (roadId, laneId) 分组并按纵向 s 排序的车道车辆序列（O(1) 不限距离找前车）
    std::unordered_map<std::int64_t, std::vector<std::size_t>> mhLaneVehicleOrder;
    // Jacobi 步进临时缓冲（读旧写新，消除计算顺序依赖）
    std::vector<std::int32_t> mlNextLaneId;
    std::vector<float> mlNextLaneS;
    std::vector<float> mlNextLaneT;
    std::vector<float> mlNextSpeed;
    std::vector<float> mlNextAccel;
    std::vector<std::uint8_t> mlNextFlags;
    // 跨线程只读快照无锁三缓冲
    TripleBuffer<SimuSnapshot> mSnapshotBuffer;
};

} // namespace ofs
