/***********************************************************************
 * 经典开源 IDM (Intelligent Driver Model) 跟驰模型实现
 * 算法来源：Treiber, Hennecke & Helbing (2000) 公开学术模型
 ***********************************************************************/

#pragma once

#include "IDriverModel.h"

namespace ofs
{

struct IdmParams
{
    // 舒适最大加速度 (m/s^2)
    float maxAccel = 1.8f;
    // 舒适减速度 (m/s^2)
    float comfortDecel = 2.5f;
    // 最小安全车头间距 (米)
    float minGap = 2.0f;
    // 期望安全车头时距 (秒)
    float timeHeadway = 1.4f;
    // 加速指数 delta
    float delta = 4.0f;
};

class IdmDriverModel final : public IDriverModel
{
public:
    explicit IdmDriverModel(const IdmParams& params = IdmParams{});

    const char* getModelName() const override;
    DriverAction computeAction(const DriverPerception& perception) const override;

private:
    // IDM 模型参数
    IdmParams mParams;
};

} // namespace ofs
