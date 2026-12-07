/***********************************************************************
 * 基础数据类型与仿真运行指标 (SimuTypes)
 * 结构体字段采用 camelCase（对齐 TESSNG RunInfo / StepResult 风格）
 ***********************************************************************/

#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace ofs
{

// 默认仿真固定步长：50Hz (0.02 秒)
constexpr double kDefaultStepDt = 0.02;

// 车辆基础静态与动态状态（SoA 布局，用于仿真内核高性能迭代与缓存友好访问）
struct VehicleStateSoA
{
    // 车辆全局唯一 ID
    std::vector<std::uint64_t> vehiIds;
    // 所在道路 ID 与车道号
    std::vector<std::int32_t> roadIds;
    std::vector<std::int32_t> laneIds;
    // 世界坐标 (米) 与航向角 (弧度)
    std::vector<float> posX;
    std::vector<float> posY;
    std::vector<float> posZ;
    std::vector<float> headingRad;
    // 沿车道参考线的纵向坐标 s 与横向偏移 t (米)
    std::vector<float> laneS;
    std::vector<float> laneT;
    // 当前速度 (m/s) 与纵向加速度 (m/s^2)
    std::vector<float> speed;
    std::vector<float> accel;
    // 车辆几何尺寸：长、宽、高 (米)
    std::vector<float> length;
    std::vector<float> width;
    std::vector<float> height;
    // 灯光与交互标志位 (bit0: 刹车灯, bit1: 左转向灯, bit2: 右转向灯, bit3: Ego 自车)
    std::vector<std::uint8_t> signalFlags;

    // 预分配容量，避免仿真运行期频繁堆分配
    void reserve(std::size_t capacity)
    {
        vehiIds.reserve(capacity);
        roadIds.reserve(capacity);
        laneIds.reserve(capacity);
        posX.reserve(capacity);
        posY.reserve(capacity);
        posZ.reserve(capacity);
        headingRad.reserve(capacity);
        laneS.reserve(capacity);
        laneT.reserve(capacity);
        speed.reserve(capacity);
        accel.reserve(capacity);
        length.reserve(capacity);
        width.reserve(capacity);
        height.reserve(capacity);
        signalFlags.reserve(capacity);
    }

    // 清空当前帧状态
    void clear()
    {
        vehiIds.clear();
        roadIds.clear();
        laneIds.clear();
        posX.clear();
        posY.clear();
        posZ.clear();
        headingRad.clear();
        laneS.clear();
        laneT.clear();
        speed.clear();
        accel.clear();
        length.clear();
        width.clear();
        height.clear();
        signalFlags.clear();
    }

    // 获取当前活跃车辆总数
    std::size_t getCount() const
    {
        return vehiIds.size();
    }
};

// 仿真运行实时指标（用于编辑器右下角状态栏与 ImPlot 实时性能曲线）
struct SimuRunInfo
{
    // 累计步数
    std::uint64_t stepIndex = 0;
    // 当前仿真逻辑时间 (秒)
    double simuTimeSec = 0.0;
    // 当前在网车辆数
    std::size_t vehiCountRunning = 0;
    // 最近一步物理计算耗时 (毫秒)
    double lastStepCostMs = 0.0;
    // 工作线程数
    int threadCount = 1;
};

// 智驾闭环实时安全评测指标（TTC / 碰撞 / 舒适度）
constexpr float kSafetyTtcUnavailableSec = 99.9f;
constexpr float kSafetyGapUnavailableM = 999.0f;
constexpr float kSafetyWarningTtcSec = 2.0f;
constexpr float kSafetyStandstillGapM = 3.0f;
constexpr float kSafetyTimeHeadwaySec = 1.4f;

enum class CurrentSafetyStatus : std::uint8_t
{
    NoEgo = 0,
    Pass = 1,
    CloseGap = 2,
    Warning = 3,
    Collision = 4
};

inline const char* toString(CurrentSafetyStatus status)
{
    switch (status)
    {
    case CurrentSafetyStatus::NoEgo:
        return "NO_EGO";
    case CurrentSafetyStatus::Pass:
        return "PASS";
    case CurrentSafetyStatus::CloseGap:
        return "CLOSE_GAP";
    case CurrentSafetyStatus::Warning:
        return "WARNING";
    case CurrentSafetyStatus::Collision:
        return "COLLISION";
    }
    return "NO_EGO";
}

struct SafetyMetrics
{
    bool hasEgo = false;
    bool collisionDetected = false;
    std::uint32_t collisionCount = 0;
    CurrentSafetyStatus currentStatus = CurrentSafetyStatus::NoEgo;
    float currentTtcSec = kSafetyTtcUnavailableSec;
    float minTtcSec = kSafetyTtcUnavailableSec;
    float currentLeadGapM = kSafetyGapUnavailableM;
    float currentRequiredGapM = kSafetyStandstillGapM;
    float minLeadGapM = kSafetyGapUnavailableM;
    float maxDecelMps2 = 0.0f;
    float maxJerkMps3 = 0.0f;
};

enum class SimBridgeState : std::uint8_t
{
    Disconnected = 0,
    Connected = 1,
    Faulted = 2
};

struct SimBridgeStatus
{
    SimBridgeState state = SimBridgeState::Disconnected;
    std::uint64_t syncedFrameCount = 0;
    std::string lastError;
};

// 标准 OpenSCENARIO (.xosc) 解析后的实体初始定义
struct ScenarioEntityDesc
{
    std::string name;
    bool isEgo = false;
    std::int32_t roadId = 0;
    std::int32_t laneId = -1;
    float initS = 0.0f;
    float initOffset = 0.0f;
    float initSpeed = 15.0f;
    float length = 4.5f;
    float width = 1.9f;
    float height = 1.5f;
};

// 标准 OpenSCENARIO (.xosc) 触发事件动作类型
enum class ScenarioActionType : std::uint8_t
{
    LaneChange = 0,
    SetSpeed = 1
};

// 标准 OpenSCENARIO (.xosc) 事件触发定义
struct ScenarioEventDesc
{
    std::string eventName;
    std::string actorName;
    double triggerTimeSec = 0.0;
    ScenarioActionType actionType = ScenarioActionType::LaneChange;
    std::int32_t targetLaneId = -1;
    float targetSpeed = 10.0f;
    float durationSec = 2.0f;
    bool triggered = false;
};

// 完整 OpenSCENARIO (.xosc) 场景描述（由 OFS_Bridge 解析，交由 OFS_Simu 执行）
struct ScenarioDefinition
{
    std::string scenarioName;
    std::string xodrFilePath;
    double stopDurationSec = 20.0;
    std::vector<ScenarioEntityDesc> entities;
    std::vector<ScenarioEventDesc> events;
};

// 供 3D 渲染线程与桥接层只读消费的完整单帧快照
struct SimuSnapshot
{
    SimuRunInfo runInfo;
    SafetyMetrics safety;
    SimBridgeStatus bridge;
    VehicleStateSoA vehicles;
};

// 路网 3D 三角化渲染顶点（支持任意 OpenDRIVE 弯道与标线，彻底解除直道硬编码）
struct RoadMeshVertex
{
    float posX = 0.0f;
    float posY = 0.0f;
    float posZ = 0.0f;
    float normX = 0.0f;
    float normY = 0.0f;
    float normZ = 1.0f;
    float sCoord = 0.0f;
    float tCoord = 0.0f;
};

// 从 OpenDRIVE 路网提取的路面与标线 3D 渲染网格数据
struct RoadMeshData
{
    std::vector<RoadMeshVertex> surfaceVerts;
    std::vector<std::uint32_t> surfaceIndices;
    std::vector<RoadMeshVertex> markingVerts;
    std::vector<std::uint32_t> markingIndices;

    bool isEmpty() const
    {
        return surfaceIndices.empty();
    }
};

} // namespace ofs
