/***********************************************************************
 * 驾驶行为模型抽象接口 (IDriverModel)
 * 支持无侵入替换不同跟驰/换道算法（如 IDM+MOBIL、ONNX 策略网络、RL Agent）
 ***********************************************************************/

#pragma once

#include "SimuTypes.h"

namespace ofs
{

// 单车局部感知上下文（由空间索引在步进前组装）
struct DriverPerception
{
    // 当前车速 (m/s) 与期望巡航速度 (m/s)
    float egoSpeed = 0.0f;
    float desiredSpeed = 15.0f;
    // 与前车净距 (米，无前车时为极大值)
    float leadGap = 1e6f;
    // 前车速度 (m/s)
    float leadSpeed = 0.0f;
    // 是否存在左/右相邻可行车道
    bool hasLeftLane = false;
    bool hasRightLane = false;
};

// 驾驶行为决策输出
struct DriverAction
{
    // 目标纵向加速度 (m/s^2)
    float targetAccel = 0.0f;
    // 目标换道意图 (-1: 向右, 0: 保持, +1: 向左)
    int laneChangeIntent = 0;
};

class IDriverModel
{
public:
    virtual ~IDriverModel() = default;

    // 获取模型名称（用于编辑器下拉切换与日志输出）
    virtual const char* getModelName() const = 0;

    // 根据单车局部感知信息计算本步驾驶决策
    virtual DriverAction computeAction(const DriverPerception& perception) const = 0;
};

} // namespace ofs
