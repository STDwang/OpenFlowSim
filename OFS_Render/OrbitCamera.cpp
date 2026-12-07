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
    mbOrtho2D = false;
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

void OrbitCamera::setOrtho2D(bool enabled)
{
    mbOrtho2D = enabled;
}

bool OrbitCamera::isOrtho2D() const
{
    return mbOrtho2D;
}

float OrbitCamera::getOrthoHalfHeight() const
{
    return mOrthoHalfHeight;
}

float OrbitCamera::getDistance() const
{
    return mDistance;
}

void OrbitCamera::fitBounds2D(const glm::vec3& center, float spanX, float spanY, float aspectRatio)
{
    mbOrtho2D = true;
    mTarget = glm::vec3(center.x, center.y, 0.0f);
    const float safeAspect = aspectRatio > 0.01f ? aspectRatio : 1.7778f;
    const float neededHalfHFromY = std::max(25.0f, spanY * 0.55f);
    const float neededHalfHFromX = std::max(25.0f, (spanX * 0.55f) / safeAspect);
    mOrthoHalfHeight = std::clamp(std::max(neededHalfHFromY, neededHalfHFromX), 25.0f, 2200.0f);
}

void OrbitCamera::rotate(float deltaYawRad, float deltaPitchRad)
{
    if (mbOrtho2D)
    {
        return; // 2D 全局俯视模式锁定垂直向下，防止误操作歪斜
    }
    mYawRad += deltaYawRad;
    mPitchRad = std::clamp(mPitchRad + deltaPitchRad, 0.08f, 1.52f);
}

void OrbitCamera::pan(float deltaRight, float deltaForward)
{
    if (mbOrtho2D)
    {
        const float scale = mOrthoHalfHeight * 0.0028f;
        mTarget.x += deltaRight * scale;
        mTarget.y += deltaForward * scale;
        return;
    }
    const glm::vec3 forwardXY(std::cos(mYawRad), std::sin(mYawRad), 0.0f);
    const glm::vec3 rightXY(std::sin(mYawRad), -std::cos(mYawRad), 0.0f);
    const float scale = mDistance * 0.0018f;
    mTarget += (rightXY * deltaRight + forwardXY * deltaForward) * scale;
}

void OrbitCamera::zoom(float deltaFactor)
{
    if (mbOrtho2D)
    {
        mOrthoHalfHeight = std::clamp(mOrthoHalfHeight * deltaFactor, 12.0f, 2500.0f);
        return;
    }
    mDistance = std::clamp(mDistance * deltaFactor, 8.0f, 1200.0f);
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
    if (mbOrtho2D)
    {
        return glm::vec3(mTarget.x, mTarget.y, 600.0f);
    }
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
    if (mbOrtho2D)
    {
        return glm::lookAt(getPosition(), mTarget, glm::vec3(0.0f, 1.0f, 0.0f));
    }
    return glm::lookAt(getPosition(), mTarget, glm::vec3(0.0f, 0.0f, 1.0f));
}

glm::mat4 OrbitCamera::getProjectionMatrix(float aspectRatio) const
{
    const float safeAspect = aspectRatio > 0.01f ? aspectRatio : 1.7778f;
    if (mbOrtho2D)
    {
        const float halfH = mOrthoHalfHeight;
        const float halfW = halfH * safeAspect;
        return glm::ortho(-halfW, halfW, -halfH, halfH, -1000.0f, 3000.0f);
    }
    return glm::perspective(glm::radians(mFovDeg), safeAspect, mNearPlane, mFarPlane);
}

} // namespace ofs
