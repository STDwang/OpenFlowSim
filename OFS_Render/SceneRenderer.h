/***********************************************************************
 * 现代 OpenGL 4.5 核心 3D 场景渲染器 (SceneRenderer)
 * 严格遵循 docs/VISUAL_STYLE_SPEC.md (Tesla FSD / Foxglove 暗黑工业风)：
 * 1. 无限程序化抗锯齿网格地面 + 远景雾效淡出
 * 2. 4 车道沥青路面与柔白虚实标线
 * 3. GPU Instanced Rendering 单次 Draw Call 渲染千级立体车辆 + 接触阴影
 * 4. Ego 自车冰青色高亮 + 急刹尾灯红橙自发光
 * 5. 离屏 FBO 渲染支持 ImGui::Image 零拷贝嵌入与 --capture 确定性 PNG 抓帧
 ***********************************************************************/

#pragma once

#include "GlShaderProgram.h"
#include "OrbitCamera.h"
#include "SimuTypes.h"
#include <glad/gl.h>
#include <string>
#include <vector>

namespace ofs
{

// 供 GPU Instancing 上传的紧凑单车实例结构 (32 字节对齐)
struct VehicleInstanceGpu
{
    float posX;
    float posY;
    float posZ;
    float headingRad;
    float length;
    float width;
    float height;
    float flagsEncoded; // 按位编码: bit0 刹车灯, bit3 Ego 自车
};

class SceneRenderer
{
public:
    SceneRenderer() = default;
    ~SceneRenderer();

    SceneRenderer(const SceneRenderer&) = delete;
    SceneRenderer& operator=(const SceneRenderer&) = delete;

    // 初始化所有 GPU 资源、Shader 与离屏 FBO (需在有效 OpenGL 4.5 上下文中调用)
    bool init(int width, int height, std::string& outError);

    // 释放所有 GPU 资源
    void shutdown();

    // 调整离屏 FBO 分辨率
    void resize(int width, int height);

    // 上传 OpenDRIVE 三角化路面与标线网格（传入后自动替代默认直道渲染）
    void uploadRoadMesh(const RoadMeshData& meshData);

    // 将当前仿真快照渲染至离屏 FBO (selectedVehicleId != 0 时高亮选中车辆)
    void renderSnapshot(const SimuSnapshot& snapshot,
                        const OrbitCamera& camera,
                        std::uint64_t selectedVehicleId = 0);

    // GPU Color-ID 离屏拾取：按视口像素坐标 (左上角原点) 返回命中的车辆 ID，未命中返回 0
    std::uint64_t pickVehicleAtPixel(const SimuSnapshot& snapshot,
                                     const OrbitCamera& camera,
                                     int pixelX,
                                     int pixelY);

    // 将当前离屏 FBO 内容导出为无损 PNG (用于 Gate B --capture 确定性验收)
    bool captureToPng(const std::string& filePath) const;

    // 获取离屏颜色纹理 ID，供 Dear ImGui 视口直接展示
    GLuint getColorTextureId() const;
    int getWidth() const;
    int getHeight() const;
    std::size_t getLastDrawVehicleCount() const;

private:
    bool initShaders(std::string& outError);
    void initGridAndRoadMeshes();
    void initVehicleMesh();
    void initShadowMesh();
    void recreateFramebuffer(int width, int height);

    // 4x MSAA 离屏渲染 FBO 与单采样 Resolve FBO (用于 ImGui 展示与抓帧)
    GLuint mMsaaFbo = 0;
    GLuint mMsaaColorRbo = 0;
    GLuint mMsaaDepthRbo = 0;
    GLuint mFbo = 0;
    GLuint mColorTex = 0;
    // GPU Color-ID 拾取离屏 FBO (GL_R32UI 整型缓冲)
    GLuint mPickFbo = 0;
    GLuint mPickIdTex = 0;
    GLuint mPickDepthRbo = 0;
    int mMsaaSamples = 4;
    int mWidth = 1280;
    int mHeight = 720;

    // 核心着色器程序
    GlShaderProgram mGridShader;
    GlShaderProgram mRoadShader;
    GlShaderProgram mOdrRoadShader;
    GlShaderProgram mShadowShader;
    GlShaderProgram mVehicleShader;
    GlShaderProgram mPickShader;

    // 地面网格与默认直道 VAO/VBO
    GLuint mGridVao = 0;
    GLuint mGridVbo = 0;
    GLuint mRoadVao = 0;
    GLuint mRoadVbo = 0;

    // OpenDRIVE 动态三角化路面与标线 VAO/VBO/EBO
    GLuint mOdrSurfaceVao = 0;
    GLuint mOdrSurfaceVbo = 0;
    GLuint mOdrSurfaceEbo = 0;
    GLsizei mOdrSurfaceIndexCount = 0;
    GLuint mOdrMarkVao = 0;
    GLuint mOdrMarkVbo = 0;
    GLuint mOdrMarkEbo = 0;
    GLsizei mOdrMarkIndexCount = 0;

    // 接触阴影解析 Quad VAO/VBO (复用 mInstanceVbo)
    GLuint mShadowVao = 0;
    GLuint mShadowVbo = 0;

    // 立体车辆基础几何与实例缓冲 (Instanced Rendering)
    GLuint mVehicleVao = 0;
    GLuint mVehicleVbo = 0;
    GLuint mVehicleEbo = 0;
    GLuint mInstanceVbo = 0;
    GLsizei mVehicleIndexCount = 0;
    std::size_t mInstanceCapacity = 0;
    std::size_t mLastDrawVehicleCount = 0;

    // CPU 侧复用实例拼装缓冲，避免每帧重复分配
    std::vector<VehicleInstanceGpu> mlInstanceUpload;
};

} // namespace ofs
