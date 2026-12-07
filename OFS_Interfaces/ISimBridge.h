/***********************************************************************
 * 自动驾驶联合仿真桥接抽象接口 (ISimBridge)
 * 解耦内部车流仿真引擎与外部智驾测试工具（esmini / CARLA / ROS2 / OpenSCENARIO）
 ***********************************************************************/

#pragma once

#include "SimuTypes.h"
#include <string>

namespace ofs
{

// 外部智驾自车 (Ego) 回传状态与控制指令
struct EgoVehicleState
{
    bool isValid = false;
    bool overrideAccel = false;
    float targetAccel = 0.0f;
    float posX = 0.0f;
    float posY = 0.0f;
    float posZ = 0.0f;
    float headingRad = 0.0f;
    float speed = 0.0f;
};

class ISimBridge
{
public:
    virtual ~ISimBridge() = default;

    // 获取桥接器名称（例如 "EsminiBridge" / "CarlaBridge" / "OpenScenarioExporter"）
    virtual const char* getBridgeName() const = 0;

    // 建立连接或初始化外部仿真会话
    virtual bool connect(const std::string& endpoint) = 0;

    // 断开连接并释放资源
    virtual void disconnect() = 0;

    // 同步单步状态：将本引擎背景车流推送给外部，同时拉取外部自车 (Ego) 最新状态
    virtual bool syncStep(const SimuSnapshot& snapshot, EgoVehicleState& outEgoState) = 0;
};

} // namespace ofs
