#include "SceneRenderer.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <glm/gtc/matrix_transform.hpp>

#ifdef _MSC_VER
#pragma warning(push, 0)
#endif
#define STB_IMAGE_WRITE_IMPLEMENTATION
#include "stb_image_write.h"
#ifdef _MSC_VER
#pragma warning(pop)
#endif

namespace ofs
{

namespace
{

// ── 1. 无限抗锯齿网格地面着色器 ──
const char* kGridVertexSrc = R"GLSL(
#version 450 core
layout(location = 0) in vec3 aPos;
uniform mat4 uViewProj;
uniform vec3 uCameraPos;
out vec3 vWorldPos;
void main()
{
    vec3 worldPos = vec3(aPos.x + floor(uCameraPos.x / 10.0) * 10.0,
                         aPos.y + floor(uCameraPos.y / 10.0) * 10.0,
                         -0.03);
    vWorldPos = worldPos;
    gl_Position = uViewProj * vec4(worldPos, 1.0);
}
)GLSL";

const char* kGridFragmentSrc = R"GLSL(
#version 450 core
in vec3 vWorldPos;
uniform vec3 uCameraPos;
uniform float uIsOrtho2D;
out vec4 FragColor;

float gridLine(vec2 coord, float scale)
{
    vec2 p = coord / scale;
    vec2 grid = abs(fract(p - 0.5) - 0.5) / max(fwidth(p), vec2(1e-4));
    float line = min(grid.x, grid.y);
    return 1.0 - min(line, 1.0);
}

void main()
{
    if (uIsOrtho2D > 0.5)
    {
        // 2D 高精地图模式：无距离雾效，采用深海蓝灰底图 + 50m/250m 大尺度工程网格
        vec3 bg2d = vec3(0.068, 0.095, 0.145);
        vec3 grid2d = vec3(0.185, 0.245, 0.340);
        float subG = gridLine(vWorldPos.xy, 50.0) * 0.28;
        float mainG = gridLine(vWorldPos.xy, 250.0) * 0.65;
        vec3 color2d = mix(bg2d, grid2d, max(subG, mainG));
        FragColor = vec4(color2d, 1.0);
        return;
    }

    vec3 bgDeep = vec3(0.051, 0.067, 0.090);     // #0D1117
    vec3 gridCol = vec3(0.165, 0.204, 0.255);    // #2A3441

    float fineGrid = gridLine(vWorldPos.xy, 2.0) * 0.28;
    float majorGrid = gridLine(vWorldPos.xy, 10.0) * 0.72;
    float g = max(fineGrid, majorGrid);

    float dist = length(vWorldPos.xy - uCameraPos.xy);
    float fade = exp(-dist * 0.0026);

    vec3 color = mix(bgDeep, gridCol, g * fade);
    FragColor = vec4(color, 1.0);
}
)GLSL";

// ── 2. 4 车道沥青路面与程序化抗锯齿标线着色器 ──
const char* kRoadVertexSrc = R"GLSL(
#version 450 core
layout(location = 0) in vec3 aPos;
uniform mat4 uViewProj;
out vec3 vWorldPos;
void main()
{
    vWorldPos = aPos;
    gl_Position = uViewProj * vec4(aPos, 1.0);
}
)GLSL";

const char* kRoadFragmentSrc = R"GLSL(
#version 450 core
in vec3 vWorldPos;
uniform vec3 uCameraPos;
uniform float uIsOrtho2D;
out vec4 FragColor;

void main()
{
    vec3 bgDeep = vec3(0.051, 0.067, 0.090);      // #0D1117
    vec3 roadCol = (uIsOrtho2D > 0.5) ? vec3(0.205, 0.265, 0.355) : vec3(0.106, 0.133, 0.173);
    vec3 markCol = (uIsOrtho2D > 0.5) ? vec3(0.945, 0.965, 0.990) : vec3(0.863, 0.890, 0.925);

    // 4 车道布局: lane -1..-4 中心位于 y = -3.5, -7.0, -10.5, -14.0
    // 路面边界: y = -1.75 (北边实线) 与 y = -15.75 (南边实线)
    float y = vWorldPos.y;
    float x = vWorldPos.x;

    // 道路横向微弱明暗渐变，增强路面层次感
    float laneLocal = fract((y + 15.75) / 3.5);
    float wheelWear = 1.0 - 0.08 * exp(-pow((laneLocal - 0.5) * 3.5, 2.0));
    vec3 surface = roadCol * wheelWear;

    // 双侧边缘实线
    float edgeSolid = max(
        1.0 - smoothstep(0.06, 0.14, abs(y - (-1.92))),
        1.0 - smoothstep(0.06, 0.14, abs(y - (-15.58)))
    );

    // 三条车道分隔虚线 (y = -5.25, -8.75, -12.25)
    float d1 = abs(y - (-5.25));
    float d2 = abs(y - (-8.75));
    float d3 = abs(y - (-12.25));
    float dashDist = min(d1, min(d2, d3));
    float dashLine = (1.0 - smoothstep(0.04, 0.11, dashDist));
    float dashPattern = step(0.45, fract(x / 10.0)); // 5.5m 实 / 4.5m 空

    float markAlpha = max(edgeSolid * 0.82, dashLine * dashPattern * 0.56);
    vec3 color = mix(surface, markCol, markAlpha);

    if (uIsOrtho2D < 0.5)
    {
        float dist = length(vWorldPos.xy - uCameraPos.xy);
        float fog = clamp(1.0 - exp(-dist * 0.0026), 0.0, 1.0);
        color = mix(color, bgDeep, fog);
    }

    FragColor = vec4(color, 1.0);
}
)GLSL";

// ── 2.2 ASAM OpenDRIVE 动态三角化路面与标线着色器 ──
const char* kOdrRoadVertexSrc = R"GLSL(
#version 450 core
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in vec2 aSt;

uniform mat4 uViewProj;
out vec3 vWorldPos;
out vec3 vNormal;
out vec2 vSt;

void main()
{
    vWorldPos = aPos;
    vNormal = aNormal;
    vSt = aSt;
    gl_Position = uViewProj * vec4(aPos, 1.0);
}
)GLSL";

const char* kOdrRoadFragmentSrc = R"GLSL(
#version 450 core
in vec3 vWorldPos;
in vec3 vNormal;
in vec2 vSt;

uniform vec3 uCameraPos;
uniform float uIsMarking;
uniform float uIsOrtho2D;
out vec4 FragColor;

void main()
{
    vec3 bgDeep = vec3(0.051, 0.067, 0.090);      // #0D1117
    vec3 roadCol = (uIsOrtho2D > 0.5) ? vec3(0.215, 0.278, 0.372) : vec3(0.106, 0.133, 0.173);
    vec3 markCol = (uIsOrtho2D > 0.5) ? vec3(0.950, 0.972, 1.000) : vec3(0.863, 0.890, 0.925);

    vec3 color;
    if (uIsMarking > 0.5)
    {
        color = mix(roadCol, markCol, (uIsOrtho2D > 0.5) ? 0.95 : 0.78);
    }
    else
    {
        float laneLocal = fract(abs(vSt.y) / 3.5);
        float wheelWear = 1.0 - 0.08 * exp(-pow((laneLocal - 0.5) * 3.5, 2.0));
        color = roadCol * wheelWear;
    }

    if (uIsOrtho2D < 0.5)
    {
        float dist = length(vWorldPos.xy - uCameraPos.xy);
        float fog = clamp(1.0 - exp(-dist * 0.0026), 0.0, 1.0);
        color = mix(color, bgDeep, fog);
    }

    FragColor = vec4(color, 1.0);
}
)GLSL";

// ── 2.3 GPU Color-ID 拾取着色器 (输出 gl_InstanceID + 1 到 GL_R32UI) ──
const char* kPickVertexSrc = R"GLSL(
#version 450 core
layout(location = 0) in vec3 aLocalPos;
layout(location = 3) in vec4 iPosHeading;
layout(location = 4) in vec4 iSizeFlags;

uniform mat4 uViewProj;
flat out uint vInstanceIdPlusOne;

void main()
{
    vec3 scaled = aLocalPos * iSizeFlags.xyz;
    float c = cos(iPosHeading.w);
    float s = sin(iPosHeading.w);
    mat2 rot = mat2(c, s, -s, c);

    vec2 worldXY = rot * scaled.xy + iPosHeading.xy;
    vec3 worldPos = vec3(worldXY, scaled.z + iPosHeading.z);
    vInstanceIdPlusOne = uint(gl_InstanceID + 1);
    gl_Position = uViewProj * vec4(worldPos, 1.0);
}
)GLSL";

const char* kPickFragmentSrc = R"GLSL(
#version 450 core
flat in uint vInstanceIdPlusOne;
layout(location = 0) out uint oPickedId;
void main()
{
    oPickedId = vInstanceIdPlusOne;
}
)GLSL";

// ── 2.5 解析柔和接触阴影着色器 (GPU Instanced Quad, 不写深度) ──
const char* kShadowVertexSrc = R"GLSL(
#version 450 core
layout(location = 0) in vec2 aLocalQuad; // [-1, 1] x [-1, 1]

layout(location = 3) in vec4 iPosHeading; // xyz = worldPos, w = headingRad
layout(location = 4) in vec4 iSizeFlags;  // xyz = length/width/height, w = flags

uniform mat4 uViewProj;

out vec2 vLocalUV;
out vec3 vWorldPos;

void main()
{
    // 阴影略宽于车身轮廓以形成柔和外晕
    vec2 halfExt = vec2(iSizeFlags.x * 0.60, iSizeFlags.y * 0.64);
    vec2 scaled = aLocalQuad * halfExt;

    float c = cos(iPosHeading.w);
    float s = sin(iPosHeading.w);
    mat2 rot = mat2(c, s, -s, c);

    vec2 worldXY = rot * scaled + iPosHeading.xy;
    vec3 worldPos = vec3(worldXY, iPosHeading.z + 0.015);
    vLocalUV = aLocalQuad;
    vWorldPos = worldPos;
    gl_Position = uViewProj * vec4(worldPos, 1.0);
}
)GLSL";

const char* kShadowFragmentSrc = R"GLSL(
#version 450 core
in vec2 vLocalUV;
in vec3 vWorldPos;
uniform vec3 uCameraPos;
out vec4 FragColor;

void main()
{
    // 圆角矩形/椭圆柔和接触阴影衰减，彻底消除硬边方盒底座感
    vec2 q = abs(vLocalUV) - vec2(0.42, 0.36);
    float sd = length(max(q, vec2(0.0))) / 0.58;
    float alpha = 0.78 * (1.0 - smoothstep(0.05, 1.0, sd));

    float dist = length(vWorldPos.xy - uCameraPos.xy);
    float fog = clamp(1.0 - exp(-dist * 0.0026), 0.0, 1.0);
    alpha *= (1.0 - fog);

    if (alpha < 0.01)
    {
        discard;
    }
    FragColor = vec4(0.015, 0.022, 0.032, alpha);
}
)GLSL";

// ── 3. GPU Instanced 立体车模 + Ego 冰青高亮 + 刹车尾灯着色器 ──
const char* kVehicleVertexSrc = R"GLSL(
#version 450 core
layout(location = 0) in vec3 aLocalPos;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in float aPartId;

// Per-instance attributes (divisor = 1)
layout(location = 3) in vec4 iPosHeading; // xyz = worldPos, w = headingRad
layout(location = 4) in vec4 iSizeFlags;  // xyz = length/width/height, w = flags

uniform mat4 uViewProj;

out vec3 vWorldPos;
out vec3 vNormal;
out float vPartId;
out float vFlags;

void main()
{
    vec3 scaled = aLocalPos * iSizeFlags.xyz;
    float c = cos(iPosHeading.w);
    float s = sin(iPosHeading.w);
    mat2 rot = mat2(c, s, -s, c);

    vec2 worldXY = rot * scaled.xy + iPosHeading.xy;
    float worldZ = scaled.z + iPosHeading.z;
    vec3 worldPos = vec3(worldXY, worldZ);

    vec2 normXY = rot * aNormal.xy;
    vNormal = normalize(vec3(normXY, aNormal.z));
    vWorldPos = worldPos;
    vPartId = aPartId;
    vFlags = iSizeFlags.w;

    gl_Position = uViewProj * vec4(worldPos, 1.0);
}
)GLSL";

const char* kVehicleFragmentSrc = R"GLSL(
#version 450 core
in vec3 vWorldPos;
in vec3 vNormal;
in float vPartId;
in float vFlags;

uniform vec3 uCameraPos;
uniform float uIsOrtho2D;
out vec4 FragColor;

void main()
{
    vec3 bgDeep = vec3(0.051, 0.067, 0.090);    // #0D1117
    vec3 npcBase = vec3(0.580, 0.639, 0.722);   // #94A3B8
    vec3 egoBase = vec3(0.000, 0.824, 1.000);   // #00D2FF
    vec3 brakeCol = vec3(1.000, 0.302, 0.310);  // #FF4D4F

    int flags = int(vFlags + 0.5);
    bool isBraking = (flags & 1) != 0;
    bool isEgo = (flags & 8) != 0;
    bool isSelected = (flags & 16) != 0;

    if (uIsOrtho2D > 0.5)
    {
        // 2D 全局高精地图模式：无雾效、高对比度色块，确保 1.5km 鸟瞰下车流与急刹状态一目了然
        vec3 col2d = isEgo ? vec3(0.05, 0.92, 1.00)
                           : (isSelected ? vec3(0.98, 0.70, 0.12)
                                         : (isBraking ? vec3(1.00, 0.34, 0.32) : vec3(0.80, 0.86, 0.94)));
        if (vPartId >= 1.5 && vPartId < 2.5)
        {
            col2d *= 0.62; // 车顶座舱微暗，保留车头方向识别度
        }
        FragColor = vec4(col2d, 1.0);
        return;
    }

    vec3 N = normalize(vNormal);
    vec3 V = normalize(uCameraPos - vWorldPos);
    vec3 L = normalize(vec3(0.45, 0.35, 0.82));
    vec3 H = normalize(L + V);

    float ndotl = max(dot(N, L), 0.0);
    float spec = pow(max(dot(N, H), 0.0), 32.0);
    float fresnel = pow(1.0 - max(dot(N, V), 0.0), 3.0);

    vec3 color = npcBase;
    if (vPartId < 1.5)
    {
        // Part 1: 车身金属主体（NPC 适度压暗 15%，保持清晰金属立体边缘同时确保 Ego 冰青为视觉焦点）
        vec3 baseCol = isEgo ? egoBase : (npcBase * 0.85);
        vec3 hemiAmbient = mix(vec3(0.14, 0.17, 0.22), vec3(0.28, 0.33, 0.40), N.z * 0.5 + 0.5);
        float diffWeight = isEgo ? 0.72 : 0.68;
        float specWeight = isEgo ? 0.28 : 0.20;
        color = baseCol * (hemiAmbient + ndotl * diffWeight) + vec3(specWeight) * spec;
        if (isEgo)
        {
            // Ego 自车增加冰青菲涅尔轮廓高亮
            color += egoBase * (0.28 + 0.55 * fresnel);
        }
        else if (isSelected)
        {
            // GPU 拾取选中车辆：叠加琥珀金轮廓高亮
            vec3 selCol = vec3(0.96, 0.62, 0.04);
            color += selCol * (0.22 + 0.65 * fresnel);
        }
    }
    else if (vPartId < 2.5)
    {
        // Part 2: 座舱深色玻璃
        vec3 glassCol = isEgo ? vec3(0.06, 0.22, 0.32) : vec3(0.10, 0.13, 0.19);
        color = glassCol * (0.5 + 0.5 * ndotl) + vec3(0.32) * spec + vec3(0.12, 0.18, 0.25) * fresnel;
    }
    else if (vPartId < 3.5)
    {
        // Part 3: 尾灯自发光条 (急刹时高亮红橙 #FF4D4F)
        color = isBraking ? (brakeCol * 1.35) : vec3(0.32, 0.09, 0.10);
    }
    else
    {
        // Part 4: 前大灯条
        color = isEgo ? vec3(0.75, 0.96, 1.0) : vec3(0.78, 0.84, 0.92);
    }

    float dist = length(vWorldPos.xy - uCameraPos.xy);
    float fog = clamp(1.0 - exp(-dist * 0.0026), 0.0, 1.0);
    color = mix(color, bgDeep, fog);

    FragColor = vec4(color, 1.0);
}
)GLSL";

struct MeshVertex
{
    float px, py, pz;
    float nx, ny, nz;
    float partId;
};

// 辅助函数：向网格数组追加一个带法线和部件标记的轴对齐长方体
void appendBox(std::vector<MeshVertex>& verts,
               std::vector<std::uint32_t>& indices,
               float x0, float x1,
               float y0, float y1,
               float z0, float z1,
               float partId)
{
    auto addFace = [&](glm::vec3 a, glm::vec3 b, glm::vec3 c, glm::vec3 d, glm::vec3 n)
    {
        const auto base = static_cast<std::uint32_t>(verts.size());
        verts.push_back({a.x, a.y, a.z, n.x, n.y, n.z, partId});
        verts.push_back({b.x, b.y, b.z, n.x, n.y, n.z, partId});
        verts.push_back({c.x, c.y, c.z, n.x, n.y, n.z, partId});
        verts.push_back({d.x, d.y, d.z, n.x, n.y, n.z, partId});
        indices.push_back(base + 0);
        indices.push_back(base + 1);
        indices.push_back(base + 2);
        indices.push_back(base + 0);
        indices.push_back(base + 2);
        indices.push_back(base + 3);
    };

    // +Z 顶面, -Z 底面
    addFace({x0, y0, z1}, {x1, y0, z1}, {x1, y1, z1}, {x0, y1, z1}, {0, 0, 1});
    addFace({x0, y1, z0}, {x1, y1, z0}, {x1, y0, z0}, {x0, y0, z0}, {0, 0, -1});
    // +X 车头, -X 车尾
    addFace({x1, y0, z0}, {x1, y1, z0}, {x1, y1, z1}, {x1, y0, z1}, {1, 0, 0});
    addFace({x0, y1, z0}, {x0, y0, z0}, {x0, y0, z1}, {x0, y1, z1}, {-1, 0, 0});
    // +Y 左侧, -Y 右侧
    addFace({x0, y1, z0}, {x1, y1, z0}, {x1, y1, z1}, {x0, y1, z1}, {0, 1, 0});
    addFace({x1, y0, z0}, {x0, y0, z0}, {x0, y0, z1}, {x1, y0, z1}, {0, -1, 0});
}

} // namespace

SceneRenderer::~SceneRenderer()
{
    shutdown();
}

bool SceneRenderer::init(int width, int height, std::string& outError)
{
    GLint maxSamples = 1;
    glGetIntegerv(GL_MAX_SAMPLES, &maxSamples);
    mMsaaSamples = std::clamp(static_cast<int>(maxSamples), 1, 4);

    if (!initShaders(outError))
    {
        return false;
    }
    initGridAndRoadMeshes();
    initVehicleMesh();
    initShadowMesh();
    recreateFramebuffer(width, height);
    mlInstanceUpload.reserve(2048);
    return true;
}

void SceneRenderer::shutdown()
{
    mGridShader.destroy();
    mRoadShader.destroy();
    mOdrRoadShader.destroy();
    mShadowShader.destroy();
    mVehicleShader.destroy();
    mPickShader.destroy();

    if (mGridVbo) glDeleteBuffers(1, &mGridVbo);
    if (mGridVao) glDeleteVertexArrays(1, &mGridVao);
    if (mRoadVbo) glDeleteBuffers(1, &mRoadVbo);
    if (mRoadVao) glDeleteVertexArrays(1, &mRoadVao);
    if (mOdrSurfaceEbo) glDeleteBuffers(1, &mOdrSurfaceEbo);
    if (mOdrSurfaceVbo) glDeleteBuffers(1, &mOdrSurfaceVbo);
    if (mOdrSurfaceVao) glDeleteVertexArrays(1, &mOdrSurfaceVao);
    if (mOdrMarkEbo) glDeleteBuffers(1, &mOdrMarkEbo);
    if (mOdrMarkVbo) glDeleteBuffers(1, &mOdrMarkVbo);
    if (mOdrMarkVao) glDeleteVertexArrays(1, &mOdrMarkVao);
    if (mShadowVbo) glDeleteBuffers(1, &mShadowVbo);
    if (mShadowVao) glDeleteVertexArrays(1, &mShadowVao);
    if (mInstanceVbo) glDeleteBuffers(1, &mInstanceVbo);
    if (mVehicleEbo) glDeleteBuffers(1, &mVehicleEbo);
    if (mVehicleVbo) glDeleteBuffers(1, &mVehicleVbo);
    if (mVehicleVao) glDeleteVertexArrays(1, &mVehicleVao);
    if (mMsaaDepthRbo) glDeleteRenderbuffers(1, &mMsaaDepthRbo);
    if (mMsaaColorRbo) glDeleteRenderbuffers(1, &mMsaaColorRbo);
    if (mMsaaFbo) glDeleteFramebuffers(1, &mMsaaFbo);
    if (mColorTex) glDeleteTextures(1, &mColorTex);
    if (mFbo) glDeleteFramebuffers(1, &mFbo);
    if (mPickDepthRbo) glDeleteRenderbuffers(1, &mPickDepthRbo);
    if (mPickIdTex) glDeleteTextures(1, &mPickIdTex);
    if (mPickFbo) glDeleteFramebuffers(1, &mPickFbo);

    mGridVbo = mGridVao = mRoadVbo = mRoadVao = 0;
    mOdrSurfaceEbo = mOdrSurfaceVbo = mOdrSurfaceVao = 0;
    mOdrMarkEbo = mOdrMarkVbo = mOdrMarkVao = 0;
    mOdrSurfaceIndexCount = mOdrMarkIndexCount = 0;
    mShadowVbo = mShadowVao = 0;
    mInstanceVbo = mVehicleEbo = mVehicleVbo = mVehicleVao = 0;
    mMsaaDepthRbo = mMsaaColorRbo = mMsaaFbo = 0;
    mColorTex = mFbo = 0;
    mPickDepthRbo = mPickIdTex = mPickFbo = 0;
}

bool SceneRenderer::initShaders(std::string& outError)
{
    if (!mGridShader.compileFromSource(kGridVertexSrc, kGridFragmentSrc, outError))
    {
        outError = "GridShader: " + outError;
        return false;
    }
    if (!mRoadShader.compileFromSource(kRoadVertexSrc, kRoadFragmentSrc, outError))
    {
        outError = "RoadShader: " + outError;
        return false;
    }
    if (!mOdrRoadShader.compileFromSource(kOdrRoadVertexSrc, kOdrRoadFragmentSrc, outError))
    {
        outError = "OdrRoadShader: " + outError;
        return false;
    }
    if (!mShadowShader.compileFromSource(kShadowVertexSrc, kShadowFragmentSrc, outError))
    {
        outError = "ShadowShader: " + outError;
        return false;
    }
    if (!mVehicleShader.compileFromSource(kVehicleVertexSrc, kVehicleFragmentSrc, outError))
    {
        outError = "VehicleShader: " + outError;
        return false;
    }
    if (!mPickShader.compileFromSource(kPickVertexSrc, kPickFragmentSrc, outError))
    {
        outError = "PickShader: " + outError;
        return false;
    }
    return true;
}

void SceneRenderer::initGridAndRoadMeshes()
{
    // 无限网格随相机平移的巨型承载面（覆盖 2D 全局 4.5km 视野）
    const float gridVerts[] = {
        -4500.0f, -4500.0f, 0.0f,
         4500.0f, -4500.0f, 0.0f,
         4500.0f,  4500.0f, 0.0f,
        -4500.0f, -4500.0f, 0.0f,
         4500.0f,  4500.0f, 0.0f,
        -4500.0f,  4500.0f, 0.0f
    };
    glCreateVertexArrays(1, &mGridVao);
    glCreateBuffers(1, &mGridVbo);
    glNamedBufferStorage(mGridVbo, sizeof(gridVerts), gridVerts, 0);
    glVertexArrayVertexBuffer(mGridVao, 0, mGridVbo, 0, 3 * sizeof(float));
    glEnableVertexArrayAttrib(mGridVao, 0);
    glVertexArrayAttribFormat(mGridVao, 0, 3, GL_FLOAT, GL_FALSE, 0);
    glVertexArrayAttribBinding(mGridVao, 0, 0);

    // 4 车道直道主干段 (x in [-200, 9200], y in [-15.75, -1.75]，覆盖平衡间距 1,000 车全段)
    const float roadVerts[] = {
        -200.0f, -15.75f, 0.0f,
        9200.0f, -15.75f, 0.0f,
        9200.0f,  -1.75f, 0.0f,
        -200.0f, -15.75f, 0.0f,
        9200.0f,  -1.75f, 0.0f,
        -200.0f,  -1.75f, 0.0f
    };
    glCreateVertexArrays(1, &mRoadVao);
    glCreateBuffers(1, &mRoadVbo);
    glNamedBufferStorage(mRoadVbo, sizeof(roadVerts), roadVerts, 0);
    glVertexArrayVertexBuffer(mRoadVao, 0, mRoadVbo, 0, 3 * sizeof(float));
    glEnableVertexArrayAttrib(mRoadVao, 0);
    glVertexArrayAttribFormat(mRoadVao, 0, 3, GL_FLOAT, GL_FALSE, 0);
    glVertexArrayAttribBinding(mRoadVao, 0, 0);
}

void SceneRenderer::initVehicleMesh()
{
    std::vector<MeshVertex> verts;
    std::vector<std::uint32_t> indices;

    // Part 1: 下层金属底盘主体
    appendBox(verts, indices, -0.50f, 0.50f, -0.48f, 0.48f, 0.14f, 0.58f, 1.0f);
    // Part 2: 上层收窄座舱玻璃
    appendBox(verts, indices, -0.28f, 0.22f, -0.40f, 0.40f, 0.58f, 0.98f, 2.0f);
    // Part 3: 尾部贯穿式刹车灯条 (-X 端)
    appendBox(verts, indices, -0.515f, -0.485f, -0.42f, 0.42f, 0.36f, 0.50f, 3.0f);
    // Part 4: 车头贯穿式日行灯条 (+X 端)
    appendBox(verts, indices, 0.485f, 0.515f, -0.40f, 0.40f, 0.36f, 0.48f, 4.0f);

    mVehicleIndexCount = static_cast<GLsizei>(indices.size());

    glCreateVertexArrays(1, &mVehicleVao);
    glCreateBuffers(1, &mVehicleVbo);
    glCreateBuffers(1, &mVehicleEbo);
    glCreateBuffers(1, &mInstanceVbo);

    glNamedBufferStorage(mVehicleVbo, static_cast<GLsizeiptr>(verts.size() * sizeof(MeshVertex)), verts.data(), 0);
    glNamedBufferStorage(mVehicleEbo, static_cast<GLsizeiptr>(indices.size() * sizeof(std::uint32_t)), indices.data(), 0);

    // 预分配 4,096 辆车的实例缓冲
    mInstanceCapacity = 4096;
    glNamedBufferData(mInstanceVbo,
                      static_cast<GLsizeiptr>(mInstanceCapacity * sizeof(VehicleInstanceGpu)),
                      nullptr,
                      GL_DYNAMIC_DRAW);

    // 绑定几何 VBO 到 binding 0，实例 VBO 到 binding 1
    glVertexArrayVertexBuffer(mVehicleVao, 0, mVehicleVbo, 0, sizeof(MeshVertex));
    glVertexArrayVertexBuffer(mVehicleVao, 1, mInstanceVbo, 0, sizeof(VehicleInstanceGpu));
    glVertexArrayElementBuffer(mVehicleVao, mVehicleEbo);
    glVertexArrayBindingDivisor(mVehicleVao, 1, 1);

    // 几何属性 (location 0, 1, 2)
    glEnableVertexArrayAttrib(mVehicleVao, 0);
    glVertexArrayAttribFormat(mVehicleVao, 0, 3, GL_FLOAT, GL_FALSE, offsetof(MeshVertex, px));
    glVertexArrayAttribBinding(mVehicleVao, 0, 0);

    glEnableVertexArrayAttrib(mVehicleVao, 1);
    glVertexArrayAttribFormat(mVehicleVao, 1, 3, GL_FLOAT, GL_FALSE, offsetof(MeshVertex, nx));
    glVertexArrayAttribBinding(mVehicleVao, 1, 0);

    glEnableVertexArrayAttrib(mVehicleVao, 2);
    glVertexArrayAttribFormat(mVehicleVao, 2, 1, GL_FLOAT, GL_FALSE, offsetof(MeshVertex, partId));
    glVertexArrayAttribBinding(mVehicleVao, 2, 0);

    // 实例属性 (location 3, 4)
    glEnableVertexArrayAttrib(mVehicleVao, 3);
    glVertexArrayAttribFormat(mVehicleVao, 3, 4, GL_FLOAT, GL_FALSE, offsetof(VehicleInstanceGpu, posX));
    glVertexArrayAttribBinding(mVehicleVao, 3, 1);

    glEnableVertexArrayAttrib(mVehicleVao, 4);
    glVertexArrayAttribFormat(mVehicleVao, 4, 4, GL_FLOAT, GL_FALSE, offsetof(VehicleInstanceGpu, length));
    glVertexArrayAttribBinding(mVehicleVao, 4, 1);
}

void SceneRenderer::initShadowMesh()
{
    // 单位 Quad [-1, 1] x [-1, 1]，与车辆共享 mInstanceVbo
    const float quadVerts[] = {
        -1.0f, -1.0f,
         1.0f, -1.0f,
         1.0f,  1.0f,
        -1.0f, -1.0f,
         1.0f,  1.0f,
        -1.0f,  1.0f
    };

    glCreateVertexArrays(1, &mShadowVao);
    glCreateBuffers(1, &mShadowVbo);
    glNamedBufferStorage(mShadowVbo, sizeof(quadVerts), quadVerts, 0);

    glVertexArrayVertexBuffer(mShadowVao, 0, mShadowVbo, 0, 2 * sizeof(float));
    glVertexArrayVertexBuffer(mShadowVao, 1, mInstanceVbo, 0, sizeof(VehicleInstanceGpu));
    glVertexArrayBindingDivisor(mShadowVao, 1, 1);

    glEnableVertexArrayAttrib(mShadowVao, 0);
    glVertexArrayAttribFormat(mShadowVao, 0, 2, GL_FLOAT, GL_FALSE, 0);
    glVertexArrayAttribBinding(mShadowVao, 0, 0);

    glEnableVertexArrayAttrib(mShadowVao, 3);
    glVertexArrayAttribFormat(mShadowVao, 3, 4, GL_FLOAT, GL_FALSE, offsetof(VehicleInstanceGpu, posX));
    glVertexArrayAttribBinding(mShadowVao, 3, 1);

    glEnableVertexArrayAttrib(mShadowVao, 4);
    glVertexArrayAttribFormat(mShadowVao, 4, 4, GL_FLOAT, GL_FALSE, offsetof(VehicleInstanceGpu, length));
    glVertexArrayAttribBinding(mShadowVao, 4, 1);
}

void SceneRenderer::uploadRoadMesh(const RoadMeshData& meshData)
{
    auto uploadSubMesh = [](const std::vector<RoadMeshVertex>& verts,
                            const std::vector<std::uint32_t>& indices,
                            GLuint& vao,
                            GLuint& vbo,
                            GLuint& ebo,
                            GLsizei& outIndexCount)
    {
        if (ebo) glDeleteBuffers(1, &ebo);
        if (vbo) glDeleteBuffers(1, &vbo);
        if (vao) glDeleteVertexArrays(1, &vao);
        vao = vbo = ebo = 0;
        outIndexCount = 0;

        if (verts.empty() || indices.empty())
        {
            return;
        }

        glCreateVertexArrays(1, &vao);
        glCreateBuffers(1, &vbo);
        glCreateBuffers(1, &ebo);

        glNamedBufferStorage(vbo, static_cast<GLsizeiptr>(verts.size() * sizeof(RoadMeshVertex)), verts.data(), 0);
        glNamedBufferStorage(ebo, static_cast<GLsizeiptr>(indices.size() * sizeof(std::uint32_t)), indices.data(), 0);

        glVertexArrayVertexBuffer(vao, 0, vbo, 0, sizeof(RoadMeshVertex));
        glVertexArrayElementBuffer(vao, ebo);

        glEnableVertexArrayAttrib(vao, 0);
        glVertexArrayAttribFormat(vao, 0, 3, GL_FLOAT, GL_FALSE, offsetof(RoadMeshVertex, posX));
        glVertexArrayAttribBinding(vao, 0, 0);

        glEnableVertexArrayAttrib(vao, 1);
        glVertexArrayAttribFormat(vao, 1, 3, GL_FLOAT, GL_FALSE, offsetof(RoadMeshVertex, normX));
        glVertexArrayAttribBinding(vao, 1, 0);

        glEnableVertexArrayAttrib(vao, 2);
        glVertexArrayAttribFormat(vao, 2, 2, GL_FLOAT, GL_FALSE, offsetof(RoadMeshVertex, sCoord));
        glVertexArrayAttribBinding(vao, 2, 0);

        outIndexCount = static_cast<GLsizei>(indices.size());
    };

    uploadSubMesh(meshData.surfaceVerts, meshData.surfaceIndices,
                  mOdrSurfaceVao, mOdrSurfaceVbo, mOdrSurfaceEbo, mOdrSurfaceIndexCount);
    uploadSubMesh(meshData.markingVerts, meshData.markingIndices,
                  mOdrMarkVao, mOdrMarkVbo, mOdrMarkEbo, mOdrMarkIndexCount);
}

void SceneRenderer::recreateFramebuffer(int width, int height)
{
    mWidth = std::max(width, 64);
    mHeight = std::max(height, 64);

    if (mMsaaDepthRbo) glDeleteRenderbuffers(1, &mMsaaDepthRbo);
    if (mMsaaColorRbo) glDeleteRenderbuffers(1, &mMsaaColorRbo);
    if (mMsaaFbo) glDeleteFramebuffers(1, &mMsaaFbo);
    if (mColorTex) glDeleteTextures(1, &mColorTex);
    if (mFbo) glDeleteFramebuffers(1, &mFbo);
    if (mPickDepthRbo) glDeleteRenderbuffers(1, &mPickDepthRbo);
    if (mPickIdTex) glDeleteTextures(1, &mPickIdTex);
    if (mPickFbo) glDeleteFramebuffers(1, &mPickFbo);

    // 1. 多重采样离屏渲染 FBO (4x MSAA)
    glCreateFramebuffers(1, &mMsaaFbo);

    glCreateRenderbuffers(1, &mMsaaColorRbo);
    glNamedRenderbufferStorageMultisample(mMsaaColorRbo, mMsaaSamples, GL_RGBA8, mWidth, mHeight);

    glCreateRenderbuffers(1, &mMsaaDepthRbo);
    glNamedRenderbufferStorageMultisample(mMsaaDepthRbo, mMsaaSamples, GL_DEPTH24_STENCIL8, mWidth, mHeight);

    glNamedFramebufferRenderbuffer(mMsaaFbo, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, mMsaaColorRbo);
    glNamedFramebufferRenderbuffer(mMsaaFbo, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER, mMsaaDepthRbo);

    // 2. 单采样 Resolve FBO (提供纹理给 ImGui::Image 与 captureToPng)
    glCreateFramebuffers(1, &mFbo);

    glCreateTextures(GL_TEXTURE_2D, 1, &mColorTex);
    glTextureStorage2D(mColorTex, 1, GL_RGBA8, mWidth, mHeight);
    glTextureParameteri(mColorTex, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTextureParameteri(mColorTex, GL_TEXTURE_MAG_FILTER, GL_LINEAR);

    glNamedFramebufferTexture(mFbo, GL_COLOR_ATTACHMENT0, mColorTex, 0);

    // 3. GPU Color-ID 离屏拾取 FBO (GL_R32UI 32 位整型纹理)
    glCreateFramebuffers(1, &mPickFbo);

    glCreateTextures(GL_TEXTURE_2D, 1, &mPickIdTex);
    glTextureStorage2D(mPickIdTex, 1, GL_R32UI, mWidth, mHeight);
    glTextureParameteri(mPickIdTex, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTextureParameteri(mPickIdTex, GL_TEXTURE_MAG_FILTER, GL_NEAREST);

    glCreateRenderbuffers(1, &mPickDepthRbo);
    glNamedRenderbufferStorage(mPickDepthRbo, GL_DEPTH_COMPONENT24, mWidth, mHeight);

    glNamedFramebufferTexture(mPickFbo, GL_COLOR_ATTACHMENT0, mPickIdTex, 0);
    glNamedFramebufferRenderbuffer(mPickFbo, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, mPickDepthRbo);
}

void SceneRenderer::resize(int width, int height)
{
    if (width != mWidth || height != mHeight)
    {
        recreateFramebuffer(width, height);
    }
}

void SceneRenderer::renderSnapshot(const SimuSnapshot& snapshot,
                                   const OrbitCamera& camera,
                                   std::uint64_t selectedVehicleId)
{
    glBindFramebuffer(GL_FRAMEBUFFER, mMsaaFbo);
    glViewport(0, 0, mWidth, mHeight);

    glEnable(GL_MULTISAMPLE);
    glEnable(GL_DEPTH_TEST);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);

    const bool isOrtho2D = camera.isOrtho2D();
    const float orthoFlag = isOrtho2D ? 1.0f : 0.0f;

    // 3D 模式锁定深空炭灰 #0D1117；2D 高精地图模式使用清晰深海蓝灰
    if (isOrtho2D)
    {
        glClearColor(0.068f, 0.095f, 0.145f, 1.0f);
    }
    else
    {
        glClearColor(0.051f, 0.067f, 0.090f, 1.0f);
    }
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    const float aspect = static_cast<float>(mWidth) / static_cast<float>(mHeight);
    const glm::mat4 viewProj = camera.getProjectionMatrix(aspect) * camera.getViewMatrix();
    const glm::vec3 camPos = camera.getPosition();

    // 1. 绘制无限抗锯齿网格地面（关闭深度写入，防止带下坡/负高程的真实 OpenDRIVE 路网如 e6mini.xodr 被网格遮挡）
    glDepthMask(GL_FALSE);
    mGridShader.bind();
    mGridShader.setMat4("uViewProj", viewProj);
    mGridShader.setVec3("uCameraPos", camPos);
    mGridShader.setFloat("uIsOrtho2D", orthoFlag);
    glBindVertexArray(mGridVao);
    glDrawArrays(GL_TRIANGLES, 0, 6);
    glDepthMask(GL_TRUE);

    // 2. 绘制沥青路面与标线：若已加载 OpenDRIVE 路网则渲染动态弯道网格，否则回退默认直道
    if (mOdrSurfaceIndexCount > 0)
    {
        mOdrRoadShader.bind();
        mOdrRoadShader.setMat4("uViewProj", viewProj);
        mOdrRoadShader.setVec3("uCameraPos", camPos);
        mOdrRoadShader.setFloat("uIsOrtho2D", orthoFlag);

        mOdrRoadShader.setFloat("uIsMarking", 0.0f);
        glBindVertexArray(mOdrSurfaceVao);
        glDrawElements(GL_TRIANGLES, mOdrSurfaceIndexCount, GL_UNSIGNED_INT, nullptr);

        if (mOdrMarkIndexCount > 0)
        {
            mOdrRoadShader.setFloat("uIsMarking", 1.0f);
            glBindVertexArray(mOdrMarkVao);
            glDrawElements(GL_TRIANGLES, mOdrMarkIndexCount, GL_UNSIGNED_INT, nullptr);
        }
    }
    else
    {
        mRoadShader.bind();
        mRoadShader.setMat4("uViewProj", viewProj);
        mRoadShader.setVec3("uCameraPos", camPos);
        mRoadShader.setFloat("uIsOrtho2D", orthoFlag);
        glBindVertexArray(mRoadVao);
        glDrawArrays(GL_TRIANGLES, 0, 6);
    }

    // 3. 拼装并上传本帧车辆实例数据 (单次上传同时供接触阴影与立体车模共享)
    const auto& v = snapshot.vehicles;
    const std::size_t count = v.getCount();
    mLastDrawVehicleCount = count;

    if (count > 0)
    {
        mlInstanceUpload.resize(count);
        for (std::size_t i = 0; i < count; ++i)
        {
            std::uint8_t flags = v.signalFlags[i];
            if (selectedVehicleId != 0 && v.vehiIds[i] == selectedVehicleId)
            {
                flags |= 0x10; // bit4: GPU 拾取选中高亮
            }
            mlInstanceUpload[i] = VehicleInstanceGpu{
                v.posX[i],
                v.posY[i],
                v.posZ[i],
                v.headingRad[i],
                v.length[i],
                v.width[i],
                v.height[i],
                static_cast<float>(flags)
            };
        }

        if (count > mInstanceCapacity)
        {
            mInstanceCapacity = std::max(count, mInstanceCapacity * 2);
            glNamedBufferData(mInstanceVbo,
                              static_cast<GLsizeiptr>(mInstanceCapacity * sizeof(VehicleInstanceGpu)),
                              nullptr,
                              GL_DYNAMIC_DRAW);
        }
        glNamedBufferSubData(mInstanceVbo,
                             0,
                             static_cast<GLsizeiptr>(count * sizeof(VehicleInstanceGpu)),
                             mlInstanceUpload.data());

        // 3a. 解析柔和接触阴影 Pass (分离 Alpha 混合保持目标 Alpha=1.0，不写深度)
        glEnable(GL_BLEND);
        glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
        glDepthMask(GL_FALSE);

        mShadowShader.bind();
        mShadowShader.setMat4("uViewProj", viewProj);
        mShadowShader.setVec3("uCameraPos", camPos);
        glBindVertexArray(mShadowVao);
        glDrawArraysInstanced(GL_TRIANGLES, 0, 6, static_cast<GLsizei>(count));

        // 3b. 不透明立体车模 Pass (单次 Draw Call 渲染千车)
        glDepthMask(GL_TRUE);
        glDisable(GL_BLEND);

        mVehicleShader.bind();
        mVehicleShader.setMat4("uViewProj", viewProj);
        mVehicleShader.setVec3("uCameraPos", camPos);
        mVehicleShader.setFloat("uIsOrtho2D", orthoFlag);
        glBindVertexArray(mVehicleVao);
        glDrawElementsInstanced(GL_TRIANGLES,
                                mVehicleIndexCount,
                                GL_UNSIGNED_INT,
                                nullptr,
                                static_cast<GLsizei>(count));
    }

    // 4. 将 4x MSAA 缓冲解析到单采样 FBO
    glBlitNamedFramebuffer(mMsaaFbo, mFbo,
                           0, 0, mWidth, mHeight,
                           0, 0, mWidth, mHeight,
                           GL_COLOR_BUFFER_BIT, GL_NEAREST);

    glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

std::uint64_t SceneRenderer::pickVehicleAtPixel(const SimuSnapshot& snapshot,
                                                const OrbitCamera& camera,
                                                int pixelX,
                                                int pixelY)
{
    const std::size_t count = snapshot.vehicles.getCount();
    if (count == 0 || pixelX < 0 || pixelY < 0 || pixelX >= mWidth || pixelY >= mHeight)
    {
        return 0;
    }

    glBindFramebuffer(GL_FRAMEBUFFER, mPickFbo);
    glViewport(0, 0, mWidth, mHeight);
    glDisable(GL_MULTISAMPLE);
    glDisable(GL_BLEND);
    glEnable(GL_DEPTH_TEST);
    glDepthMask(GL_TRUE);

    const GLuint clearId = 0;
    glClearBufferuiv(GL_COLOR, 0, &clearId);
    const float clearDepth = 1.0f;
    glClearBufferfv(GL_DEPTH, 0, &clearDepth);

    const float aspect = static_cast<float>(mWidth) / static_cast<float>(mHeight);
    const glm::mat4 viewProj = camera.getProjectionMatrix(aspect) * camera.getViewMatrix();

    mPickShader.bind();
    mPickShader.setMat4("uViewProj", viewProj);
    glBindVertexArray(mVehicleVao);
    glDrawElementsInstanced(GL_TRIANGLES,
                            mVehicleIndexCount,
                            GL_UNSIGNED_INT,
                            nullptr,
                            static_cast<GLsizei>(count));

    GLuint pickedIdPlusOne = 0;
    const int glY = mHeight - 1 - pixelY;
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadPixels(pixelX, glY, 1, 1, GL_RED_INTEGER, GL_UNSIGNED_INT, &pickedIdPlusOne);

    glBindFramebuffer(GL_FRAMEBUFFER, 0);

    if (pickedIdPlusOne == 0 || pickedIdPlusOne > count)
    {
        return 0;
    }
    return snapshot.vehicles.vehiIds[pickedIdPlusOne - 1];
}

bool SceneRenderer::captureToPng(const std::string& filePath) const
{
    std::vector<std::uint8_t> pixels(static_cast<std::size_t>(mWidth) * static_cast<std::size_t>(mHeight) * 4);
    glBindFramebuffer(GL_FRAMEBUFFER, mFbo);
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadPixels(0, 0, mWidth, mHeight, GL_RGBA, GL_UNSIGNED_BYTE, pixels.data());
    glBindFramebuffer(GL_FRAMEBUFFER, 0);

    stbi_flip_vertically_on_write(1);
    return stbi_write_png(filePath.c_str(), mWidth, mHeight, 4, pixels.data(), mWidth * 4) != 0;
}

GLuint SceneRenderer::getColorTextureId() const
{
    return mColorTex;
}

int SceneRenderer::getWidth() const
{
    return mWidth;
}

int SceneRenderer::getHeight() const
{
    return mHeight;
}

std::size_t SceneRenderer::getLastDrawVehicleCount() const
{
    return mLastDrawVehicleCount;
}

} // namespace ofs
