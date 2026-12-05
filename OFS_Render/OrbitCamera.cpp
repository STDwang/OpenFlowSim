#include "OrbitCamera.h"
#include <algorithm>
#include <cmath>
#include <glm/gtc/matrix_transform.hpp>

namespace ofs
{

OrbitCamera::OrbitCamera()
{
    applyPreset(CameraPreset::HeroChase, glm::vec3(120.0f, -8.75f, 0.5f));
}

void OrbitCamera::applyPreset(CameraPreset preset, const glm::vec3& focusTarget)
{
    mTarget = focusTarget;
    if (preset == CameraPreset::TopDown)
    {
        mDistance = 135.0f;
        mYawRad = -1.5708f; // 面向 +Y，使道路 (+X) 水平横贯画面
        mPitchRad = 1.48f;  // 接近垂直俯视
    }
    else if (preset == CameraPreset::HeroChase)
    {
        mDistance = 52.0f;
        mYawRad = -2.55f;   // 从后斜侧 45 度俯瞰车流前进方向 (+X)
        mPitchRad = 0.46f;
    }
    else
    {
        // StreetDetail: 低角度近景，重点展示车辆立体感、接地阴影与急刹红尾灯
        mDistance = 24.0f;
        mYawRad = -2.75f;
        mPitchRad = 0.22f;
    }
}

void OrbitCamera::rotate(float deltaYawRad, float deltaPitchRad)
{
    mYawRad += deltaYawRad;
    mPitchRad = std::clamp(mPitchRad + deltaPitchRad, 0.08f, 1.52f);
}

void OrbitCamera::pan(float deltaRight, float deltaForward)
{
    const glm::vec3 forwardXY(std::cos(mYawRad), std::sin(mYawRad), 0.0f);
    const glm::vec3 rightXY(std::sin(mYawRad), -std::cos(mYawRad), 0.0f);
    const float scale = mDistance * 0.0018f;
    mTarget += (rightXY * deltaRight + forwardXY * deltaForward) * scale;
}

void OrbitCamera::zoom(float deltaFactor)
{
    mDistance = std::clamp(mDistance * deltaFactor, 8.0f, 600.0f);
}

void OrbitCamera::setTarget(const glm::vec3& target)
{
    mTarget = target;
}

const glm::vec3& OrbitCamera::getTarget() const
{
    return mTarget;
}

glm::vec3 OrbitCamera::getPosition() const
{
    const float cosPitch = std::cos(mPitchRad);
    const glm::vec3 offset(
        mDistance * cosPitch * std::cos(mYawRad),
        mDistance * cosPitch * std::sin(mYawRad),
        mDistance * std::sin(mPitchRad)
    );
    return mTarget + offset;
}

glm::mat4 OrbitCamera::getViewMatrix() const
{
    return glm::lookAt(getPosition(), mTarget, glm::vec3(0.0f, 0.0f, 1.0f));
}

glm::mat4 OrbitCamera::getProjectionMatrix(float aspectRatio) const
{
    const float safeAspect = aspectRatio > 0.01f ? aspectRatio : 1.7778f;
    return glm::perspective(glm::radians(mFovDeg), safeAspect, mNearPlane, mFarPlane);
}

} // namespace ofs
