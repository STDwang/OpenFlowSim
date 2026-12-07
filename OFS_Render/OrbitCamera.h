/***********************************************************************
 * Z-Up 轨道相机 (OrbitCamera)
 * 采用自动驾驶/OpenDRIVE/ROS 标准 Z-Up 右手坐标系 (XY 为地面, +Z 向上)
 * 支持鼠标旋转/平移/缩放，并内置 3 个确定性视觉验收机位预设
 ***********************************************************************/

#pragma once

#include <glm/glm.hpp>

namespace ofs
{

// 确定性视觉验收标准机位（对齐 docs/VERIFICATION_GATE.md）
enum class CameraPreset
{
    TopDown = 0,     // 全局俯视路网与车流密度
    HeroChase = 1,   // 45 度英雄跟随视角
    StreetDetail = 2 // 低角度近景细节（检验车道线、阴影与尾灯）
};

class OrbitCamera
{
public:
    OrbitCamera();

    // 应用标准预设机位，并围绕指定焦点坐标对齐（自动切回 3D 透视模式）
    void applyPreset(CameraPreset preset, const glm::vec3& focusTarget);

    // 切换 2D 正交俯视模式 / 3D 透视模式
    void setOrtho2D(bool enabled);
    bool isOrtho2D() const;
    float getOrthoHalfHeight() const;
    float getDistance() const;

    // 一键切到 2D 正交俯视模式，并自动居中适配整个路网包围盒
    void fitBounds2D(const glm::vec3& center, float spanX, float spanY, float aspectRatio);

    // 交互控制：偏航/俯仰旋转、平面平移、滚轮缩放
    void rotate(float deltaYawRad, float deltaPitchRad);
    void pan(float deltaRight, float deltaForward);
    void zoom(float deltaFactor);

    // 设置焦点目标
    void setTarget(const glm::vec3& target);
    const glm::vec3& getTarget() const;

    // 计算当前相机世界位置、视图矩阵与投影矩阵
    glm::vec3 getPosition() const;
    glm::mat4 getViewMatrix() const;
    glm::mat4 getProjectionMatrix(float aspectRatio) const;

private:
    // 相机注视目标点 (米)
    glm::vec3 mTarget{120.0f, -8.75f, 0.5f};
    // 相机距目标点的球面距离 (米)
    float mDistance = 58.0f;
    // 水平偏航角与俯仰角 (弧度)
    float mYawRad = -2.35f;
    float mPitchRad = 0.52f;
    // 垂直视场角 (度) 与近远裁剪面
    float mFovDeg = 45.0f;
    float mNearPlane = 0.5f;
    float mFarPlane = 4000.0f;
    // 2D 正交俯视全局路网模式开关与半高视野 (米)
    bool mbOrtho2D = false;
    float mOrthoHalfHeight = 180.0f;
};

} // namespace ofs
