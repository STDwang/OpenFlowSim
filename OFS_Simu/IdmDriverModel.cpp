#include "IdmDriverModel.h"
#include <algorithm>
#include <cmath>

namespace ofs
{

IdmDriverModel::IdmDriverModel(const IdmParams& params)
    : mParams(params)
{
}

const char* IdmDriverModel::getModelName() const
{
    return "IDM-2000";
}

DriverAction IdmDriverModel::computeAction(const DriverPerception& perception) const
{
    DriverAction action{};
    const float v = std::max(0.0f, perception.egoSpeed);
    const float v0 = std::max(0.1f, perception.desiredSpeed);
    const float deltaV = v - perception.leadSpeed;

    // 计算期望安全间距 s*
    const float brakeTerm = (v * deltaV) / (2.0f * std::sqrt(mParams.maxAccel * mParams.comfortDecel));
    const float sStar = mParams.minGap + std::max(0.0f, v * mParams.timeHeadway + brakeTerm);

    // 自由流项与跟驰交互项
    const float freeTerm = std::pow(v / v0, mParams.delta);
    const float safeGap = std::max(0.1f, perception.leadGap);
    const float interactionTerm = (perception.leadGap < 1e5f) ? std::pow(sStar / safeGap, 2.0f) : 0.0f;

    float accel = mParams.maxAccel * (1.0f - freeTerm - interactionTerm);
    // 物理减速度限幅，防止数值发散
    action.targetAccel = std::clamp(accel, -8.0f, mParams.maxAccel);
    return action;
}

} // namespace ofs
