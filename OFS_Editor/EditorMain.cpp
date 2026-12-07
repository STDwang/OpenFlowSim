/***********************************************************************
 * OpenFlowSim 3D 交互编辑器主入口 (OFS_Editor)
 * 支持两种运行模式：
 * 1. 交互模式：GLFW + OpenGL 4.5 + Dear ImGui Docking + ImPlot 实时监控
 * 2. 确定性抓帧模式 (--capture <dir>)：隐藏窗口无交互推进固定场景，
 *    自动输出 3 个标准验收机位 PNG 供 scripts/measure_frame.py 校验
 ***********************************************************************/

#include "EditorI18n.h"
#include "OpenScenarioExporter.h"
#include "OpenScenarioLoader.h"
#include "OrbitCamera.h"
#include "SceneRenderer.h"
#include "SimuEngine.h"
#include "TcpSimBridge.h"

#include <glad/gl.h>
#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_internal.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>
#include <implot.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <commdlg.h>
#endif

namespace
{

// 通用资产路径解析器（兼容任意工作目录与 build/*/bin/Release 直接启动）
std::string resolveAssetPath(const char* argv0, const std::string& relativePath)
{
    if (relativePath.empty())
    {
        return {};
    }
    if (std::filesystem::exists(relativePath))
    {
        return relativePath;
    }

    std::vector<std::filesystem::path> searchRoots;
    searchRoots.push_back(std::filesystem::current_path());
    if (argv0 != nullptr && argv0[0] != '\0')
    {
        std::error_code ec;
        const auto exePath = std::filesystem::weakly_canonical(std::filesystem::path(argv0), ec);
        if (!ec && exePath.has_parent_path())
        {
            searchRoots.push_back(exePath.parent_path());
        }
    }

    for (const auto& root : searchRoots)
    {
        std::filesystem::path cur = root;
        for (int depth = 0; depth < 6; ++depth)
        {
            const auto candidate = cur / relativePath;
            if (std::filesystem::exists(candidate))
            {
                return candidate.string();
            }
            if (!cur.has_parent_path() || cur.parent_path() == cur)
            {
                break;
            }
            cur = cur.parent_path();
        }
    }
    return {};
}

// 查找默认 OpenDRIVE S 弯样例路网路径
std::string resolveDefaultXodrPath(const char* argv0)
{
    return resolveAssetPath(argv0, "assets/maps/curved_highway.xodr");
}

// 系统原生文件打开对话框（Windows 下使用 OFN_NOCHANGEDIR 防止修改进程当前工作目录）
std::string openNativeFileDialog(const char* filter, const char* title)
{
#ifdef _WIN32
    char fileBuf[MAX_PATH] = {};
    OPENFILENAMEA ofn{};
    ofn.lStructSize = sizeof(ofn);
    ofn.lpstrFilter = filter;
    ofn.lpstrFile = fileBuf;
    ofn.nMaxFile = MAX_PATH;
    ofn.lpstrTitle = title;
    ofn.Flags = OFN_PATHMUSTEXIST | OFN_FILEMUSTEXIST | OFN_NOCHANGEDIR;
    if (GetOpenFileNameA(&ofn))
    {
        return std::string(fileBuf);
    }
#else
    (void)filter;
    (void)title;
#endif
    return {};
}

// 将 3D 世界坐标投影到 ImGui 视口屏幕像素坐标（处于视口前方返回 true）
bool projectWorldToViewport(const glm::vec3& worldPos,
                            const glm::mat4& viewProj,
                            const ImVec2& vpOrigin,
                            const ImVec2& vpSize,
                            ImVec2& outScreenPos)
{
    const glm::vec4 clip = viewProj * glm::vec4(worldPos, 1.0f);
    if (clip.w <= 1e-4f)
    {
        return false;
    }
    const glm::vec3 ndc = glm::vec3(clip) / clip.w;
    if (ndc.x < -1.05f || ndc.x > 1.05f || ndc.y < -1.05f || ndc.y > 1.05f || ndc.z < -1.0f || ndc.z > 1.0f)
    {
        return false;
    }
    outScreenPos.x = vpOrigin.x + (ndc.x * 0.5f + 0.5f) * vpSize.x;
    outScreenPos.y = vpOrigin.y + (1.0f - (ndc.y * 0.5f + 0.5f)) * vpSize.y;
    return true;
}

// 在 3D 视口上叠加克制的车顶悬浮标签（仅 Ego 自车、选中车辆、高危近距前车）
void drawVehicleCalloutLabels(const ofs::SimuSnapshot& snap,
                              const ofs::OrbitCamera& camera,
                              const ImVec2& vpOrigin,
                              const ImVec2& vpSize,
                              std::uint64_t selectedVehicleId,
                              bool bCoSimConnected)
{
    const auto& v = snap.vehicles;
    const std::size_t count = v.getCount();
    if (count == 0 || vpSize.x < 64.0f || vpSize.y < 64.0f)
    {
        return;
    }

    const float aspect = vpSize.x / vpSize.y;
    const glm::mat4 viewProj = camera.getProjectionMatrix(aspect) * camera.getViewMatrix();
    ImDrawList* drawList = ImGui::GetWindowDrawList();
    drawList->PushClipRect(vpOrigin, ImVec2(vpOrigin.x + vpSize.x, vpOrigin.y + vpSize.y), true);

    std::size_t egoIdx = count;
    std::size_t selIdx = count;
    for (std::size_t i = 0; i < count; ++i)
    {
        if ((v.signalFlags[i] & 0x08) != 0)
        {
            egoIdx = i;
        }
        if (selectedVehicleId != 0 && v.vehiIds[i] == selectedVehicleId)
        {
            selIdx = i;
        }
    }

    // 查找 Ego 同车道/侵入前方的高危最近前车
    std::size_t hazardIdx = count;
    float hazardGap = 999.0f;
    if (egoIdx < count)
    {
        const float cosH = std::cos(v.headingRad[egoIdx]);
        const float sinH = std::sin(v.headingRad[egoIdx]);
        const float egoHalfL = 0.5f * v.length[egoIdx];
        const float egoHalfW = 0.5f * v.width[egoIdx];
        for (std::size_t i = 0; i < count; ++i)
        {
            if (i == egoIdx) continue;
            const float dx = v.posX[i] - v.posX[egoIdx];
            const float dy = v.posY[i] - v.posY[egoIdx];
            const float localLong = dx * cosH + dy * sinH;
            const float localLat = -dx * sinH + dy * cosH;
            const float sumHalfL = egoHalfL + 0.5f * v.length[i];
            const float sumHalfW = egoHalfW + 0.5f * v.width[i];
            if (localLong > 0.0f && std::abs(localLat) < sumHalfW + 0.5f)
            {
                const float gap = std::max(0.0f, localLong - sumHalfL);
                if (gap < 28.0f && gap < hazardGap)
                {
                    hazardGap = gap;
                    hazardIdx = i;
                }
            }
        }
    }

    auto drawTag = [&](std::size_t idx, const char* text, ImU32 borderCol, ImU32 accentTextCol, float liftOffsetPx)
    {
        ImVec2 anchor{};
        const glm::vec3 roofPos(v.posX[idx], v.posY[idx], v.posZ[idx] + v.height[idx] + 0.35f);
        if (!projectWorldToViewport(roofPos, viewProj, vpOrigin, vpSize, anchor))
        {
            return;
        }

        const ImVec2 textSize = ImGui::CalcTextSize(text);
        const float padX = 8.0f;
        const float padY = 4.0f;
        const float boxW = textSize.x + padX * 2.0f;
        const float boxH = textSize.y + padY * 2.0f;
        const ImVec2 boxMin(anchor.x - boxW * 0.5f, anchor.y - liftOffsetPx - boxH);
        const ImVec2 boxMax(boxMin.x + boxW, boxMin.y + boxH);

        // 竖直引导线 + 车顶锚点圆点
        drawList->AddLine(ImVec2(anchor.x, boxMax.y), anchor, borderCol, 1.2f);
        drawList->AddCircleFilled(anchor, 2.8f, borderCol);
        // 暗黑半透明圆角卡片
        drawList->AddRectFilled(boxMin, boxMax, IM_COL32(13, 17, 23, 220), 4.0f);
        drawList->AddRect(boxMin, boxMax, borderCol, 4.0f, 0, 1.3f);
        drawList->AddText(ImVec2(boxMin.x + padX, boxMin.y + padY), accentTextCol, text);
    };

    char buf[128];
    if (egoIdx < count)
    {
        const bool urgent = snap.safety.collisionDetected || snap.safety.currentTtcSec < 2.0f;
        std::snprintf(buf, sizeof(buf), "EGO%s | %.1f m/s | a=%.1f",
                      bCoSimConnected ? " [Co-Sim]" : "",
                      v.speed[egoIdx],
                      v.accel[egoIdx]);
        drawTag(egoIdx,
                buf,
                urgent ? IM_COL32(255, 85, 85, 240) : IM_COL32(56, 217, 245, 235),
                IM_COL32(235, 244, 255, 255),
                26.0f);
    }

    if (hazardIdx < count && hazardIdx != selIdx)
    {
        const bool critical = (snap.safety.currentTtcSec < 2.0f || hazardGap < 10.0f);
        if (snap.safety.currentTtcSec < 20.0f)
        {
            std::snprintf(buf, sizeof(buf), "! 前车 %.1fm | TTC %.1fs", hazardGap, snap.safety.currentTtcSec);
        }
        else
        {
            std::snprintf(buf, sizeof(buf), "前车 %.1fm | %.1f m/s", hazardGap, v.speed[hazardIdx]);
        }
        drawTag(hazardIdx,
                buf,
                critical ? IM_COL32(255, 100, 75, 240) : IM_COL32(245, 196, 66, 235),
                critical ? IM_COL32(255, 175, 160, 255) : IM_COL32(255, 235, 175, 255),
                22.0f);
    }

    if (selIdx < count && selIdx != egoIdx)
    {
        std::snprintf(buf, sizeof(buf), "#%llu | %.1f m/s | a=%.1f",
                      static_cast<unsigned long long>(v.vehiIds[selIdx]),
                      v.speed[selIdx],
                      v.accel[selIdx]);
        drawTag(selIdx, buf, IM_COL32(120, 178, 255, 235), IM_COL32(226, 238, 255, 255), 24.0f);
    }

    drawList->PopClipRect();
}

// 在 3D/2D 视口叠加 Ego 未来预测轨迹带、左上角 HUD（FPS + 2D 实时比例尺）与右下角操作提示
void drawViewportHudAndTrajectory(const ofs::SimuSnapshot& snap,
                                  const ofs::RoadNetwork& roadNet,
                                  const ofs::OrbitCamera& camera,
                                  const ImVec2& vpOrigin,
                                  const ImVec2& vpSize,
                                  float fps)
{
    if (vpSize.x < 120.0f || vpSize.y < 120.0f)
    {
        return;
    }

    const float aspect = vpSize.x / vpSize.y;
    const glm::mat4 viewProj = camera.getProjectionMatrix(aspect) * camera.getViewMatrix();
    ImDrawList* drawList = ImGui::GetWindowDrawList();
    drawList->PushClipRect(vpOrigin, ImVec2(vpOrigin.x + vpSize.x, vpOrigin.y + vpSize.y), true);

    // 1. 沿 Ego 当前车道绘制未来 2.5s 动态预测轨迹引导带（高危时自动变红橙预警）
    const auto& v = snap.vehicles;
    std::size_t egoIdx = v.getCount();
    for (std::size_t i = 0; i < v.getCount(); ++i)
    {
        if ((v.signalFlags[i] & 0x08) != 0)
        {
            egoIdx = i;
            break;
        }
    }
    if (egoIdx < v.getCount())
    {
        const float egoSpeed = v.speed[egoIdx];
        float horizonDist = std::clamp(egoSpeed * 2.5f, 8.0f, 65.0f);
        // 若前方存在近距前车，预测轨迹带自动截断在前车车尾（绝不穿透前车）
        const bool clampedByLead = (snap.safety.currentLeadGapM < horizonDist + 2.2f);
        if (clampedByLead)
        {
            horizonDist = std::max(0.5f, snap.safety.currentLeadGapM - 0.6f);
        }
        const bool isHazard = snap.safety.collisionDetected || snap.safety.currentTtcSec < 2.0f;
        const ImU32 trajCol = isHazard ? IM_COL32(255, 88, 76, 210)
                                       : (clampedByLead ? IM_COL32(245, 196, 66, 205) : IM_COL32(0, 218, 255, 195));
        const ImU32 trajGlow = isHazard ? IM_COL32(255, 88, 76, 65)
                                        : (clampedByLead ? IM_COL32(245, 196, 66, 55) : IM_COL32(0, 218, 255, 55));

        constexpr int kSegments = 16;
        ImVec2 prevPt{};
        bool hasPrev = false;
        for (int k = 0; k <= kSegments; ++k)
        {
            const float ds = 2.2f + horizonDist * (static_cast<float>(k) / static_cast<float>(kSegments));
            ofs::RoadPose pose{};
            glm::vec3 worldPt{};
            if (roadNet.evalLanePose(v.roadIds[egoIdx], v.laneIds[egoIdx], v.laneS[egoIdx] + ds, v.laneT[egoIdx], pose))
            {
                worldPt = glm::vec3(pose.posX, pose.posY, pose.posZ + 0.15f);
            }
            else
            {
                const float c = std::cos(v.headingRad[egoIdx]);
                const float s = std::sin(v.headingRad[egoIdx]);
                worldPt = glm::vec3(v.posX[egoIdx] + c * ds, v.posY[egoIdx] + s * ds, v.posZ[egoIdx] + 0.15f);
            }
            ImVec2 curPt{};
            if (projectWorldToViewport(worldPt, viewProj, vpOrigin, vpSize, curPt))
            {
                if (hasPrev)
                {
                    drawList->AddLine(prevPt, curPt, trajGlow, camera.isOrtho2D() ? 7.0f : 9.0f);
                    drawList->AddLine(prevPt, curPt, trajCol, camera.isOrtho2D() ? 2.5f : 3.0f);
                }
                prevPt = curPt;
                hasPrev = true;
            }
            else
            {
                hasPrev = false;
            }
        }
        if (hasPrev)
        {
            drawList->AddCircleFilled(prevPt, 4.0f, trajCol);
        }
    }

    // 2. 左上角迷你 HUD（视角模式 + FPS + 2D 动态工程比例尺）
    const ImVec2 hudPos(vpOrigin.x + 12.0f, vpOrigin.y + 10.0f);
    char hudText[96];
    std::snprintf(hudText, sizeof(hudText), "%s  |  %.0f FPS",
                  camera.isOrtho2D() ? "2D 高精全局地图" : "3D 透视视口",
                  fps);
    const ImVec2 txtSz = ImGui::CalcTextSize(hudText);
    const float hudH = camera.isOrtho2D() ? (txtSz.y + 30.0f) : (txtSz.y + 12.0f);
    const float hudW = std::max(txtSz.x + 20.0f, 178.0f);
    drawList->AddRectFilled(hudPos, ImVec2(hudPos.x + hudW, hudPos.y + hudH), IM_COL32(12, 17, 25, 205), 5.0f);
    drawList->AddRect(hudPos, ImVec2(hudPos.x + hudW, hudPos.y + hudH), IM_COL32(58, 78, 104, 180), 5.0f);
    drawList->AddText(ImVec2(hudPos.x + 10.0f, hudPos.y + 6.0f), IM_COL32(215, 232, 248, 255), hudText);

    if (camera.isOrtho2D())
    {
        const float worldHeightM = camera.getOrthoHalfHeight() * 2.0f;
        const float pxPerMeter = vpSize.y / std::max(worldHeightM, 1.0f);
        // 选取最接近 90px 的规整比例尺长度
        const float candidates[] = {10.0f, 20.0f, 50.0f, 100.0f, 200.0f, 500.0f, 1000.0f};
        float chosenM = 100.0f;
        float bestDiff = 1e9f;
        for (float m : candidates)
        {
            const float diff = std::abs(m * pxPerMeter - 90.0f);
            if (diff < bestDiff)
            {
                bestDiff = diff;
                chosenM = m;
            }
        }
        const float barPx = std::clamp(chosenM * pxPerMeter, 28.0f, 140.0f);
        const float barY = hudPos.y + txtSz.y + 18.0f;
        const float barX0 = hudPos.x + 10.0f;
        const float barX1 = barX0 + barPx;
        const ImU32 scaleCol = IM_COL32(130, 210, 255, 235);
        drawList->AddLine(ImVec2(barX0, barY), ImVec2(barX1, barY), scaleCol, 2.0f);
        drawList->AddLine(ImVec2(barX0, barY - 4.0f), ImVec2(barX0, barY + 2.0f), scaleCol, 1.5f);
        drawList->AddLine(ImVec2(barX1, barY - 4.0f), ImVec2(barX1, barY + 2.0f), scaleCol, 1.5f);
        char scaleLabel[32];
        std::snprintf(scaleLabel, sizeof(scaleLabel), "%.0f m", chosenM);
        drawList->AddText(ImVec2(barX1 + 8.0f, barY - 8.0f), IM_COL32(180, 215, 240, 240), scaleLabel);
    }

    // 3. 右下角轻量操作快捷键提示
    const char* hint = "左键: 拾取/旋转  |  右键: 平移  |  滚轮: 缩放  |  F2: 2D/3D  |  Space: 启停  |  F5: 停止复位";
    const ImVec2 hintSz = ImGui::CalcTextSize(hint);
    if (vpSize.x > hintSz.x + 40.0f)
    {
        const ImVec2 hMin(vpOrigin.x + vpSize.x - hintSz.x - 22.0f, vpOrigin.y + vpSize.y - hintSz.y - 16.0f);
        const ImVec2 hMax(vpOrigin.x + vpSize.x - 8.0f, vpOrigin.y + vpSize.y - 6.0f);
        drawList->AddRectFilled(hMin, hMax, IM_COL32(12, 17, 25, 175), 4.0f);
        drawList->AddText(ImVec2(hMin.x + 7.0f, hMin.y + 3.0f), IM_COL32(165, 182, 202, 220), hint);
    }

    drawList->PopClipRect();
}

void drawSafetyStatusBadge(const char* label, const ImVec4& backgroundColor)
{
    constexpr float kBadgeHeight = 30.0f;
    ImGui::PushStyleColor(ImGuiCol_ChildBg, backgroundColor);
    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.98f, 0.99f, 1.0f, 1.0f));
    ImGui::BeginChild("##SafetyStatusBadge",
                      ImVec2(0.0f, kBadgeHeight),
                      ImGuiChildFlags_None,
                      ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
    const ImVec2 textSize = ImGui::CalcTextSize(label);
    ImGui::SetCursorPosX(std::max(0.0f, (ImGui::GetWindowWidth() - textSize.x) * 0.5f));
    ImGui::SetCursorPosY((kBadgeHeight - textSize.y) * 0.5f);
    ImGui::TextUnformatted(label);
    ImGui::EndChild();
    ImGui::PopStyleColor(2);
}

// 构建确定性平衡车流（自动适配 OpenDRIVE 弯道长度，在弯道核心段放置 Ego 与慢速瓶颈触发真实急刹波）
void seedDeterministicTraffic(ofs::SimuEngine& engine, int vehicleCount = 400)
{
    engine.enqueueCommand(ofs::SimuCommand{ofs::SimuCommandType::ClearAll, 0, 0, 0.0f, 0.0f, 0.0f, false, 0});

    // IDM 默认参数下，v=13.5 m/s 的平衡车心间距约 32.2m；取 33.5m 基准间距保证 t=0 全网零误刹
    constexpr float kBaseSpacing = 33.5f;
    constexpr float kCruiseSpeed = 13.5f;
    const float roadLen = engine.getRoadNetwork().getRoadLength(1);
    const int maxRows = std::max(16, static_cast<int>((roadLen - 60.0f) / kBaseSpacing));
    const int actualCount = std::min(vehicleCount, maxRows * 4);

    // Ego 放在 row=10 (s ~ 345m，正好位于 S 弯第一个大半径左弯正中)，瓶颈车在 row=11
    constexpr int kEgoRow = 10;
    constexpr int kBottleneckRow = 11;

    for (int i = 0; i < actualCount; ++i)
    {
        const int row = i / 4;
        const int laneIdx = i % 4;
        const int laneId = -(laneIdx + 1);
        const float y = static_cast<float>(laneId) * 3.5f;

        // 确定性伪随机纵向扰动 + 各车道自然错位，避免四车并排“阅兵感”
        const int hashVal = ((i * 2654435761u) >> 16) & 0xFF;
        const float jitterX = (static_cast<float>(hashVal) / 255.0f - 0.5f) * 4.0f;
        const float laneStagger = static_cast<float>((laneIdx * 2 + (row % 2)) % 4) * 7.5f;
        const float s = 12.0f + static_cast<float>(row) * kBaseSpacing + laneStagger + jitterX;

        const bool isEgo = (row == kEgoRow && laneIdx == 1);
        float initSpeed = kCruiseSpeed;
        if (row == kBottleneckRow)
        {
            initSpeed = 1.8f;
        }
        else if (row == kEgoRow)
        {
            initSpeed = 15.8f;
        }
        engine.enqueueCommand(ofs::SimuCommand{
            ofs::SimuCommandType::SpawnVehicle,
            1,
            laneId,
            s,
            y,
            initSpeed,
            isEgo,
            0
        });
    }
}

// 应用 Tesla FSD / Foxglove 暗黑工业风 ImGui 主题
void applyDarkIndustrialTheme()
{
    ImGui::StyleColorsDark();
    ImGuiStyle& style = ImGui::GetStyle();
    style.WindowRounding = 6.0f;
    style.FrameRounding = 4.0f;
    style.GrabRounding = 4.0f;
    style.WindowBorderSize = 1.0f;
    style.Colors[ImGuiCol_WindowBg] = ImVec4(0.051f, 0.067f, 0.090f, 0.92f);
    style.Colors[ImGuiCol_TitleBg] = ImVec4(0.082f, 0.106f, 0.141f, 1.00f);
    style.Colors[ImGuiCol_TitleBgActive] = ImVec4(0.106f, 0.133f, 0.173f, 1.00f);
    style.Colors[ImGuiCol_FrameBg] = ImVec4(0.106f, 0.133f, 0.173f, 0.85f);
    style.Colors[ImGuiCol_Button] = ImVec4(0.140f, 0.185f, 0.245f, 1.00f);
    style.Colors[ImGuiCol_ButtonHovered] = ImVec4(0.000f, 0.650f, 0.820f, 1.00f);
    style.Colors[ImGuiCol_ButtonActive] = ImVec4(0.000f, 0.824f, 1.000f, 1.00f);
    style.Colors[ImGuiCol_Header] = ImVec4(0.140f, 0.185f, 0.245f, 0.80f);
    style.Colors[ImGuiCol_MenuBarBg] = ImVec4(0.075f, 0.098f, 0.130f, 1.00f);
}

// 加载系统高清中文字体（微软雅黑优先），确保中英文切换清晰锐利无方块乱码
void loadUiFonts(ImGuiIO& io)
{
    const std::array<const char*, 4> fontCandidates = {
        "C:/Windows/Fonts/msyh.ttc",
        "C:/Windows/Fonts/msyh.ttf",
        "C:/Windows/Fonts/simhei.ttf",
        "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
    };
    for (const char* path : fontCandidates)
    {
        if (std::filesystem::exists(path))
        {
            ImFont* pFont = io.Fonts->AddFontFromFileTTF(path, 16.5f, nullptr, io.Fonts->GetGlyphRangesChineseFull());
            if (pFont != nullptr)
            {
                io.FontDefault = pFont;
                return;
            }
        }
    }
    io.Fonts->AddFontDefault();
}

// 查找 Ego 自车坐标，用于居中对齐 3D 验收机位
glm::vec3 findEgoFocus(const ofs::SimuSnapshot& snap)
{
    const auto& v = snap.vehicles;
    for (std::size_t i = 0; i < v.getCount(); ++i)
    {
        if ((v.signalFlags[i] & 0x08) != 0)
        {
            return glm::vec3(v.posX[i], v.posY[i], 0.6f);
        }
    }
    return glm::vec3(140.0f, -8.75f, 0.6f);
}

} // namespace

int main(int argc, char** argv)
{
    std::string captureDir;
    std::string xodrPath;
    for (int i = 1; i + 1 < argc; ++i)
    {
        const std::string arg = argv[i];
        if (arg == "--capture")
        {
            captureDir = argv[i + 1];
        }
        else if (arg == "--xodr")
        {
            xodrPath = argv[i + 1];
        }
    }
    if (xodrPath.empty())
    {
        xodrPath = resolveDefaultXodrPath(argc > 0 ? argv[0] : nullptr);
    }
    const bool isCaptureMode = !captureDir.empty();

    if (!glfwInit())
    {
        std::cerr << "[ERROR] GLFW 初始化失败\n";
        return 1;
    }

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 4);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 5);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    if (isCaptureMode)
    {
        // 确定性抓帧模式下隐藏窗口，不抢占用户桌面焦点
        glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
    }

    GLFWwindow* pWindow = glfwCreateWindow(1440, 860, "OpenFlowSim - 3D Traffic Flow Simulator (OpenGL 4.5)", nullptr, nullptr);
    if (pWindow == nullptr)
    {
        std::cerr << "[ERROR] 创建 OpenGL 4.5 上下文窗口失败\n";
        glfwTerminate();
        return 1;
    }

    glfwMakeContextCurrent(pWindow);
    glfwSwapInterval(1);

    if (gladLoadGL(reinterpret_cast<GLADloadfunc>(glfwGetProcAddress)) == 0)
    {
        std::cerr << "[ERROR] GLAD OpenGL 4.5 函数加载失败\n";
        glfwDestroyWindow(pWindow);
        glfwTerminate();
        return 1;
    }

    ofs::SceneRenderer renderer;
    std::string initErr;
    if (!renderer.init(1280, 720, initErr))
    {
        std::cerr << "[ERROR] SceneRenderer 初始化失败: " << initErr << "\n";
        glfwDestroyWindow(pWindow);
        glfwTerminate();
        return 1;
    }

    ofs::SimuEngine simuEngine(ofs::kDefaultStepDt);
    if (!xodrPath.empty())
    {
        std::string mapErr;
        if (simuEngine.loadRoadNetwork(xodrPath, mapErr))
        {
            renderer.uploadRoadMesh(simuEngine.getRoadNetwork().buildRenderMesh(0.25));
            std::cout << "[OpenDRIVE OK] 已加载路网: " << xodrPath << "\n";
        }
        else
        {
            std::cerr << "[OpenDRIVE WARN] " << mapErr << "，已回退默认直道\n";
        }
    }
    seedDeterministicTraffic(simuEngine, 400);
    ofs::OrbitCamera camera;

    // ── 分支 1：Gate B 确定性离屏抓帧模式 ──
    if (isCaptureMode)
    {
        std::filesystem::create_directories(captureDir);
        // 固定推进 50 步（1.0 秒，对齐 VERIFICATION_GATE.md 契约），让瓶颈上游形成清晰急刹冲击波
        for (int step = 0; step < 50; ++step)
        {
            simuEngine.stepOnce();
        }
        const ofs::SimuSnapshot& snap = simuEngine.getLatestSnapshot();
        const glm::vec3 egoFocus = findEgoFocus(snap);

        struct ShotSpec
        {
            ofs::CameraPreset preset;
            const char* pFileName;
        };
        const std::array<ShotSpec, 3> shots = {{
            {ofs::CameraPreset::TopDown, "01_top_down.png"},
            {ofs::CameraPreset::HeroChase, "02_hero_chase.png"},
            {ofs::CameraPreset::StreetDetail, "03_street_detail.png"}
        }};

        bool allOk = true;
        for (const auto& shot : shots)
        {
            camera.applyPreset(shot.preset, egoFocus);
            renderer.renderSnapshot(snap, camera);
            const std::string outPath = (std::filesystem::path(captureDir) / shot.pFileName).string();
            const bool saved = renderer.captureToPng(outPath);
            std::cout << (saved ? "[CAPTURE OK] " : "[CAPTURE FAIL] ") << outPath
                      << " (vehicles=" << renderer.getLastDrawVehicleCount() << ")\n";
            allOk = allOk && saved;
        }

        renderer.shutdown();
        glfwDestroyWindow(pWindow);
        glfwTerminate();
        return allOk ? 0 : 1;
    }

    // ── 分支 2：交互式 3D 编辑器模式 ──
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImPlot::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;
    // 强制仅允许拖拽标题栏移动窗口，彻底杜绝在 3D 视口旋转相机时误拽飞窗口
    io.ConfigWindowsMoveFromTitleBarOnly = true;
    applyDarkIndustrialTheme();
    loadUiFonts(io);

    ImGui_ImplGlfw_InitForOpenGL(pWindow, true);
    ImGui_ImplOpenGL3_Init("#version 450");


    simuEngine.stepOnce();
    camera.applyPreset(ofs::CameraPreset::HeroChase, findEgoFocus(simuEngine.getLatestSnapshot()));

    // ── 编辑器核心状态 ──
    enum class ActiveSceneKind
    {
        Traffic400 = 0,
        Traffic1000 = 1,
        XoscFile = 2,
        XodrOnly = 3
    };

    ActiveSceneKind activeSceneKind = ActiveSceneKind::Traffic400;
    std::string activeScenePath = xodrPath;
    std::string activeScenarioLabel = "弯道 400 车 (curved_highway.xodr)";
    int quickScenarioIdx = 0; // 0: 弯道400车, 1: E6 Cut-in, 2: E6 AEB, 3: Fabriksgatan路口
    int timeScaleIdx = 1;     // 0: 0.5x, 1: 1x, 2: 2x, 3: 5x, 4: 10x, 5: Max
    constexpr std::array<double, 6> kTimeScales = {0.5, 1.0, 2.0, 5.0, 10.0, 0.0};
    constexpr std::array<const char*, 6> kTimeScaleLabels = {"0.5x", "1x", "2x", "5x", "10x", "Max"};

    std::vector<float> timeHistory;
    timeHistory.reserve(240);
    std::vector<float> stepCostHistory;
    stepCostHistory.reserve(240);
    std::vector<float> selectedSpeedHistory;
    selectedSpeedHistory.reserve(240);
    std::uint64_t lastSampledStep = static_cast<std::uint64_t>(-1);
    bool bPrevCollisionLogged = false;

    std::vector<std::string> eventLogs;
    auto pushLog = [&](double simTime, const std::string& msg)
    {
        char prefix[32];
        std::snprintf(prefix, sizeof(prefix), "[t=%6.2fs] ", simTime);
        eventLogs.push_back(std::string(prefix) + msg);
        if (eventLogs.size() > 200)
        {
            eventLogs.erase(eventLogs.begin());
        }
    };
    pushLog(0.0, "OpenFlowSim 启动完成，默认加载 400 车 OpenDRIVE 弯道场景");

    bool bFollowEgo = true;
    bool bShowLabels = true;
    bool bOnlyBrakingFilter = false;
    bool bLaneChangeEnabled = true;
    // 场景初始化会预推进帧；此标志只记录用户触发过运行或单步。
    bool bHasSimulationRun = false;
    bool bShowScenarioPanel = true;
    bool bShowViewportPanel = true;
    bool bShowInspectorPanel = true;
    bool bShowTelemetryPanel = true;
    bool bRequestResetLayout = true;
    bool bOpenAboutModal = false;
    ofs::UiLanguage uiLang = ofs::UiLanguage::ZhCN;
    std::uint64_t selectedVehicleId = 0;
    std::string exportStatusMsg;

    ofs::TcpSimBridge tcpBridge;
    char tcpEndpointBuf[64] = "127.0.0.1:5555";
    std::string bridgeStatusMsg;
    std::string loggedBridgeFault;

    auto canStopAndReset = [&]()
    {
        return bHasSimulationRun || simuEngine.isRunning();
    };

    auto doStartSimulation = [&]()
    {
        if (!simuEngine.isBridgeFaulted())
        {
            simuEngine.startSimu();
            bHasSimulationRun = true;
        }
    };

    auto doSingleSimulationStep = [&]()
    {
        if (!simuEngine.isRunning() && !simuEngine.isBridgeFaulted())
        {
            simuEngine.stepOnce();
            bHasSimulationRun = true;
        }
    };

    auto clearPlotHistory = [&]()
    {
        timeHistory.clear();
        stepCostHistory.clear();
        selectedSpeedHistory.clear();
        lastSampledStep = static_cast<std::uint64_t>(-1);
        bPrevCollisionLogged = false;
    };

    auto doSwitch2DFullMap = [&]()
    {
        float minX = 0.0f, maxX = 400.0f, minY = -20.0f, maxY = 20.0f;
        simuEngine.getRoadNetwork().getNetworkBounds(minX, maxX, minY, maxY);
        const float aspect = renderer.getHeight() > 0
                                 ? static_cast<float>(renderer.getWidth()) / static_cast<float>(renderer.getHeight())
                                 : 1.7778f;
        bFollowEgo = false;
        camera.fitBounds2D(glm::vec3(0.5f * (minX + maxX), 0.5f * (minY + maxY), 0.0f),
                           std::max(40.0f, maxX - minX),
                           std::max(40.0f, maxY - minY),
                           aspect);
    };

    auto doLoadDefaultTraffic = [&](int count)
    {
        simuEngine.stopSimu();
        bHasSimulationRun = false;
        const std::string defXodr = resolveDefaultXodrPath(argv[0]);
        std::string err;
        if (!defXodr.empty() && simuEngine.loadRoadNetwork(defXodr, err))
        {
            xodrPath = defXodr;
            renderer.uploadRoadMesh(simuEngine.getRoadNetwork().buildRenderMesh(0.25));
        }
        seedDeterministicTraffic(simuEngine, count);
        simuEngine.stepOnce();
        selectedVehicleId = 0;
        clearPlotHistory();
        activeSceneKind = (count >= 1000) ? ActiveSceneKind::Traffic1000 : ActiveSceneKind::Traffic400;
        activeScenePath = xodrPath;
        activeScenarioLabel = (count >= 1000) ? "弯道 1,000 车压测" : "弯道 400 车 (curved_highway.xodr)";
        quickScenarioIdx = 0;
        bFollowEgo = true;
        camera.applyPreset(ofs::CameraPreset::HeroChase, findEgoFocus(simuEngine.getLatestSnapshot()));
        pushLog(0.0, "已加载场景: " + activeScenarioLabel);
    };

    auto doLoadXoscScenario = [&](const std::string& xoscFile, const std::string& displayName, int comboIdx)
    {
        simuEngine.stopSimu();
        const std::string fullXosc = resolveAssetPath(argv[0], xoscFile);
        if (fullXosc.empty())
        {
            exportStatusMsg = "未找到场景文件: " + xoscFile;
            pushLog(0.0, exportStatusMsg);
            return;
        }
        ofs::ScenarioDefinition scenario{};
        std::string err;
        if (!ofs::OpenScenarioLoader::loadFromXosc(fullXosc, scenario, err))
        {
            exportStatusMsg = err;
            pushLog(0.0, err);
            return;
        }
        if (!scenario.xodrFilePath.empty())
        {
            const std::string fullXodr = resolveAssetPath(argv[0], scenario.xodrFilePath);
            if (!fullXodr.empty() && simuEngine.loadRoadNetwork(fullXodr, err))
            {
                xodrPath = fullXodr;
                renderer.uploadRoadMesh(simuEngine.getRoadNetwork().buildRenderMesh(0.25));
            }
        }
        simuEngine.loadScenario(scenario);
        bHasSimulationRun = false;
        selectedVehicleId = 0;
        clearPlotHistory();
        activeSceneKind = ActiveSceneKind::XoscFile;
        activeScenePath = fullXosc;
        activeScenarioLabel = displayName;
        if (comboIdx >= 0) quickScenarioIdx = comboIdx;
        bFollowEgo = true;
        camera.applyPreset(ofs::CameraPreset::HeroChase, findEgoFocus(simuEngine.getLatestSnapshot()));
        exportStatusMsg = "已加载标准场景: " + displayName;
        pushLog(0.0, exportStatusMsg);
    };

    auto doLoadXodrMapOnly = [&](const std::string& xodrFile, const std::string& displayName, int comboIdx)
    {
        simuEngine.stopSimu();
        const std::string fullXodr = resolveAssetPath(argv[0], xodrFile);
        std::string err;
        if (fullXodr.empty() || !simuEngine.loadRoadNetwork(fullXodr, err))
        {
            exportStatusMsg = err.empty() ? ("未找到路网: " + xodrFile) : err;
            pushLog(0.0, exportStatusMsg);
            return;
        }
        bHasSimulationRun = false;
        xodrPath = fullXodr;
        renderer.uploadRoadMesh(simuEngine.getRoadNetwork().buildRenderMesh(0.25));
        simuEngine.enqueueCommand(ofs::SimuCommand{ofs::SimuCommandType::ClearAll, 0, 0, 0.0f, 0.0f, 0.0f, false, 0});

        // 在当前 .xodr 路网的所有可行车道上自动生成车流与 Ego 自车（不再是空路网）
        const auto lanes = simuEngine.getRoadNetwork().listDrivingLanes();
        bool egoSpawned = false;
        int spawnedCount = 0;
        for (const auto& span : lanes)
        {
            const float spacing = 26.0f;
            const int nVeh = std::max(1, static_cast<int>((span.length - 16.0f) / spacing));
            for (int k = 0; k < nVeh && spawnedCount < 240; ++k)
            {
                const float sPos = 8.0f + static_cast<float>(k) * spacing;
                const bool makeEgo = (!egoSpawned && span.length >= 40.0f && k == 0);
                if (makeEgo) egoSpawned = true;
                const float initV = makeEgo ? 11.5f : (9.5f + static_cast<float>((spawnedCount * 7) % 5));
                simuEngine.enqueueCommand(ofs::SimuCommand{
                    ofs::SimuCommandType::SpawnVehicle, span.roadId, span.laneId, sPos, 0.0f, initV, makeEgo, 0
                });
                ++spawnedCount;
            }
        }
        simuEngine.stepOnce();
        selectedVehicleId = 0;
        clearPlotHistory();
        activeSceneKind = ActiveSceneKind::XodrOnly;
        activeScenePath = fullXodr;
        activeScenarioLabel = displayName;
        if (comboIdx >= 0) quickScenarioIdx = comboIdx;
        doSwitch2DFullMap();
        exportStatusMsg = "已打开路网并生成 " + std::to_string(spawnedCount) + " 辆背景车: " + displayName;
        pushLog(0.0, exportStatusMsg);
    };

    // 停止仿真并复位当前场景到 t = 0 初始态（对齐 TESSNG 停止/复位语义）
    auto doStopAndReset = [&]()
    {
        simuEngine.stopSimu();
        if (activeSceneKind == ActiveSceneKind::XoscFile)
        {
            doLoadXoscScenario(activeScenePath, activeScenarioLabel, -1);
        }
        else if (activeSceneKind == ActiveSceneKind::XodrOnly)
        {
            doLoadXodrMapOnly(activeScenePath, activeScenarioLabel, -1);
        }
        else if (activeSceneKind == ActiveSceneKind::Traffic1000)
        {
            doLoadDefaultTraffic(1000);
        }
        else
        {
            doLoadDefaultTraffic(400);
        }
        pushLog(0.0, "仿真已停止并复位至 t=0.00s");
    };

    auto doExportXosc = [&](const ofs::SimuSnapshot& snap)
    {
        ofs::OpenScenarioExportOptions opts{};
        opts.xodrFilePath = simuEngine.getRoadNetwork().isLoaded()
                                ? simuEngine.getRoadNetwork().getLoadedPath()
                                : "assets/maps/curved_highway.xodr";
        std::string err;
        const std::string outXosc = "exports/openflowsim_scene.xosc";
        if (ofs::OpenScenarioExporter::exportSnapshotToXosc(snap, outXosc, opts, err))
        {
            exportStatusMsg = std::string(ofs::tr(uiLang, ofs::i18n::kExportOk)) + outXosc;
        }
        else
        {
            exportStatusMsg = std::string(ofs::tr(uiLang, ofs::i18n::kExportFail)) + err;
        }
        pushLog(snap.runInfo.simuTimeSec, exportStatusMsg);
    };

    while (!glfwWindowShouldClose(pWindow))
    {
        glfwPollEvents();

        const ofs::SimuSnapshot& snap = simuEngine.getLatestSnapshot();
        if (bFollowEgo && !camera.isOrtho2D())
        {
            camera.setTarget(findEgoFocus(snap));
        }

        // 查找当前选中车辆（若未手动拾取则默认跟踪 Ego）
        std::size_t trackedIdx = snap.vehicles.getCount();
        for (std::size_t i = 0; i < snap.vehicles.getCount(); ++i)
        {
            if (selectedVehicleId != 0 && snap.vehicles.vehiIds[i] == selectedVehicleId)
            {
                trackedIdx = i;
                break;
            }
            if (selectedVehicleId == 0 && (snap.vehicles.signalFlags[i] & 0x08) != 0)
            {
                trackedIdx = i;
            }
        }

        // 仅在仿真步号推进时采样，确保图表 X 轴与真实仿真时间严格联动且暂停时不重复灌点
        if (snap.runInfo.stepIndex != lastSampledStep || timeHistory.empty())
        {
            lastSampledStep = snap.runInfo.stepIndex;
            timeHistory.push_back(static_cast<float>(snap.runInfo.simuTimeSec));
            stepCostHistory.push_back(static_cast<float>(snap.runInfo.lastStepCostMs));
            const float spd = (trackedIdx < snap.vehicles.getCount()) ? snap.vehicles.speed[trackedIdx] : 0.0f;
            selectedSpeedHistory.push_back(spd);
            if (timeHistory.size() > 240)
            {
                timeHistory.erase(timeHistory.begin());
                stepCostHistory.erase(stepCostHistory.begin());
                selectedSpeedHistory.erase(selectedSpeedHistory.begin());
            }
            if (snap.safety.collisionDetected && !bPrevCollisionLogged)
            {
                bPrevCollisionLogged = true;
                pushLog(snap.runInfo.simuTimeSec, "警告：检测到 Ego 自车发生碰撞 (COLLISION)！");
            }
        }

        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        // 快捷键：Space 运行/暂停，F2 切换 2D/3D，F5 停止并复位
        if (!io.WantTextInput && ImGui::IsKeyPressed(ImGuiKey_Space, false))
        {
            if (simuEngine.isRunning()) simuEngine.stopSimu();
            else doStartSimulation();
        }
        if (!io.WantTextInput && ImGui::IsKeyPressed(ImGuiKey_F2, false))
        {
            if (camera.isOrtho2D())
            {
                bFollowEgo = true;
                camera.applyPreset(ofs::CameraPreset::HeroChase, findEgoFocus(snap));
            }
            else
            {
                doSwitch2DFullMap();
            }
        }
        if (!io.WantTextInput && ImGui::IsKeyPressed(ImGuiKey_F5, false))
        {
            if (canStopAndReset()) doStopAndReset();
        }

        // ── 1. 顶部主菜单栏（完整命令集与低频配置） ──
        float menuBarHeight = 0.0f;
        if (ImGui::BeginMainMenuBar())
        {
            menuBarHeight = ImGui::GetWindowHeight();

            if (ImGui::BeginMenu(ofs::tr(uiLang, ofs::i18n::kMenuFile)))
            {
                if (ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kOpenXosc)))
                {
                    const std::string path = openNativeFileDialog("OpenSCENARIO (*.xosc)\0*.xosc\0All Files (*.*)\0*.*\0",
                                                                  "打开 OpenSCENARIO 场景");
                    if (!path.empty())
                    {
                        doLoadXoscScenario(path, std::filesystem::path(path).filename().string(), -1);
                    }
                }
                if (ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kOpenXodr)))
                {
                    const std::string path = openNativeFileDialog("OpenDRIVE (*.xodr)\0*.xodr\0All Files (*.*)\0*.*\0",
                                                                  "打开 OpenDRIVE 路网");
                    if (!path.empty())
                    {
                        doLoadXodrMapOnly(path, std::filesystem::path(path).filename().string(), -1);
                    }
                }
                if (ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kReloadMap)))
                {
                    doStopAndReset();
                }
                ImGui::Separator();
                if (ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kExportXosc), "Ctrl+E"))
                {
                    doExportXosc(snap);
                }
                ImGui::Separator();
                if (ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kExitApp), "Alt+F4"))
                {
                    glfwSetWindowShouldClose(pWindow, GLFW_TRUE);
                }
                ImGui::EndMenu();
            }

            if (ImGui::BeginMenu(ofs::tr(uiLang, ofs::i18n::kMenuSimu)))
            {
                if (!simuEngine.isRunning())
                {
                    if (ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kStartSimu), "Space",
                                         false, !simuEngine.isBridgeFaulted()))
                    {
                        doStartSimulation();
                    }
                    if (ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kStepOnce),
                                         nullptr, false, !simuEngine.isBridgeFaulted()))
                    {
                        doSingleSimulationStep();
                    }
                }
                else
                {
                    if (ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kPauseSimu), "Space")) simuEngine.stopSimu();
                }
                if (ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kStopSimu),
                                     "F5",
                                     false,
                                     canStopAndReset()))
                {
                    doStopAndReset();
                }
                ImGui::Separator();
                if (ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kTriggerCutIn)))
                {
                    simuEngine.enqueueCommand(ofs::SimuCommand{ofs::SimuCommandType::TriggerCutIn, 1, 0, 0.0f, 0.0f, 0.0f, false, 0});
                    pushLog(snap.runInfo.simuTimeSec, "手动触发 Ego 前方加塞 (Cut-in)");
                }
                if (ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kMobilToggle), nullptr, &bLaneChangeEnabled))
                {
                    simuEngine.setLaneChangeEnabled(bLaneChangeEnabled);
                }
                ImGui::Separator();
                if (ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kReset400))) doLoadDefaultTraffic(400);
                if (ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kReset1000))) doLoadDefaultTraffic(1000);
                ImGui::EndMenu();
            }

            if (ImGui::BeginMenu(ofs::tr(uiLang, ofs::i18n::kMenuView)))
            {
                ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kShowScenario), nullptr, &bShowScenarioPanel);
                ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kShowViewport), nullptr, &bShowViewportPanel);
                ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kShowInspector), nullptr, &bShowInspectorPanel);
                ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kShowTelemetry), nullptr, &bShowTelemetryPanel);
                ImGui::Separator();
                ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kShowLabels), nullptr, &bShowLabels);
                ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kFollowEgo), nullptr, &bFollowEgo);
                if (ImGui::MenuItem("2D 全局路网", "F2", camera.isOrtho2D()))
                {
                    if (camera.isOrtho2D())
                    {
                        bFollowEgo = true;
                        camera.applyPreset(ofs::CameraPreset::HeroChase, findEgoFocus(snap));
                    }
                    else
                    {
                        doSwitch2DFullMap();
                    }
                }
                if (ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kCamTopDown))) camera.applyPreset(ofs::CameraPreset::TopDown, findEgoFocus(snap));
                if (ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kCamHero))) camera.applyPreset(ofs::CameraPreset::HeroChase, findEgoFocus(snap));
                if (ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kCamStreet))) camera.applyPreset(ofs::CameraPreset::StreetDetail, findEgoFocus(snap));
                ImGui::Separator();
                if (ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kResetLayout)))
                {
                    bShowScenarioPanel = true;
                    bShowViewportPanel = true;
                    bShowInspectorPanel = true;
                    bShowTelemetryPanel = true;
                    bRequestResetLayout = true;
                }
                ImGui::EndMenu();
            }

            if (ImGui::BeginMenu(ofs::tr(uiLang, ofs::i18n::kMenuSettings)))
            {
                if (ImGui::BeginMenu(ofs::tr(uiLang, ofs::i18n::kMenuLanguage)))
                {
                    if (ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kLangZh), nullptr, uiLang == ofs::UiLanguage::ZhCN))
                        uiLang = ofs::UiLanguage::ZhCN;
                    if (ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kLangEn), nullptr, uiLang == ofs::UiLanguage::EnUS))
                        uiLang = ofs::UiLanguage::EnUS;
                    ImGui::EndMenu();
                }
                ImGui::EndMenu();
            }

            if (ImGui::BeginMenu(ofs::tr(uiLang, ofs::i18n::kMenuHelp)))
            {
                if (ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kAboutMenu))) bOpenAboutModal = true;
                ImGui::EndMenu();
            }
            ImGui::EndMainMenuBar();
        }

        // ── 2. 顶部精简工具栏（仅 3 组高频操作：播放+倍速 | 场景快选 | 视角+标签） ──
        const ImGuiViewport* mainVp = ImGui::GetMainViewport();
        constexpr float kToolbarHeight = 36.0f;
        constexpr float kStatusBarHeight = 26.0f;
        {
            ImGui::SetNextWindowPos(ImVec2(mainVp->Pos.x, mainVp->Pos.y + menuBarHeight));
            ImGui::SetNextWindowSize(ImVec2(mainVp->Size.x, kToolbarHeight));
            ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(10.0f, 6.0f));
            const ImGuiWindowFlags tbFlags = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                                             ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoScrollbar |
                                             ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoDocking;
            ImGui::Begin("##MainToolbar", nullptr, tbFlags);

            // (1) 播放状态机：运行/暂停 | 停止复位 | 单步 | 加速倍数
            if (!simuEngine.isRunning())
            {
                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.14f, 0.48f, 0.30f, 1.0f));
                ImGui::BeginDisabled(simuEngine.isBridgeFaulted());
                if (ImGui::Button(ofs::tr(uiLang, ofs::i18n::kToolbarPlay))) doStartSimulation();
                ImGui::EndDisabled();
                ImGui::PopStyleColor();
            }
            else
            {
                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.65f, 0.44f, 0.12f, 1.0f));
                if (ImGui::Button(ofs::tr(uiLang, ofs::i18n::kToolbarPause))) simuEngine.stopSimu();
                ImGui::PopStyleColor();
            }
            ImGui::SameLine();
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.50f, 0.18f, 0.18f, 1.0f));
            ImGui::BeginDisabled(!canStopAndReset());
            if (ImGui::Button(ofs::tr(uiLang, ofs::i18n::kToolbarStop)))
            {
                doStopAndReset();
            }
            ImGui::EndDisabled();
            ImGui::PopStyleColor();
            ImGui::SameLine();
            ImGui::BeginDisabled(simuEngine.isRunning() || simuEngine.isBridgeFaulted());
            if (ImGui::Button(ofs::tr(uiLang, ofs::i18n::kToolbarStep))) doSingleSimulationStep();
            ImGui::EndDisabled();

            ImGui::SameLine();
            ImGui::SetNextItemWidth(68.0f);
            if (ImGui::Combo("##SpeedScale", &timeScaleIdx, kTimeScaleLabels.data(), static_cast<int>(kTimeScaleLabels.size())))
            {
                simuEngine.setTimeScale(kTimeScales[static_cast<std::size_t>(timeScaleIdx)]);
                pushLog(snap.runInfo.simuTimeSec, std::string("切换仿真倍速: ") + kTimeScaleLabels[static_cast<std::size_t>(timeScaleIdx)]);
            }

            // (2) 场景快选下拉框
            ImGui::SameLine();
            ImGui::TextDisabled("|");
            ImGui::SameLine();
            const char* kQuickScenes[] = {
                "弯道 400 车 (.xodr)",
                "E6 Cut-in 加塞 (.xosc)",
                "E6 AEB 急刹 (.xosc)",
                "Fabriksgatan 路口 (.xodr)"
            };
            ImGui::SetNextItemWidth(195.0f);
            if (ImGui::Combo("##QuickScene", &quickScenarioIdx, kQuickScenes, 4))
            {
                if (quickScenarioIdx == 0) doLoadDefaultTraffic(400);
                else if (quickScenarioIdx == 1) doLoadXoscScenario("assets/scenarios/e6_cut_in.xosc", "e6_cut_in.xosc", 1);
                else if (quickScenarioIdx == 2) doLoadXoscScenario("assets/scenarios/e6_aeb_hard_brake.xosc", "e6_aeb_hard_brake.xosc", 2);
                else if (quickScenarioIdx == 3) doLoadXodrMapOnly("assets/maps/fabriksgatan.xodr", "fabriksgatan.xodr", 3);
            }

            // (3) 视角与 3D 悬浮标签开关
            ImGui::SameLine();
            ImGui::TextDisabled("|");
            ImGui::SameLine();
            if (ImGui::Button(camera.isOrtho2D() ? "2D 全局 [开]" : "2D 全局 (F2)"))
            {
                if (camera.isOrtho2D())
                {
                    bFollowEgo = true;
                    camera.applyPreset(ofs::CameraPreset::HeroChase, findEgoFocus(snap));
                }
                else
                {
                    doSwitch2DFullMap();
                }
            }
            ImGui::SameLine();
            if (ImGui::Button(ofs::tr(uiLang, ofs::i18n::kCamShortTop))) camera.applyPreset(ofs::CameraPreset::TopDown, findEgoFocus(snap));
            ImGui::SameLine();
            if (ImGui::Button(ofs::tr(uiLang, ofs::i18n::kCamShortHero))) camera.applyPreset(ofs::CameraPreset::HeroChase, findEgoFocus(snap));
            ImGui::SameLine();
            if (ImGui::Button(ofs::tr(uiLang, ofs::i18n::kCamShortStreet))) camera.applyPreset(ofs::CameraPreset::StreetDetail, findEgoFocus(snap));
            ImGui::SameLine();
            ImGui::Checkbox(ofs::tr(uiLang, ofs::i18n::kToolbarLabels), &bShowLabels);
            ImGui::SameLine();
            ImGui::Checkbox(ofs::tr(uiLang, ofs::i18n::kFollowEgo), &bFollowEgo);

            // 右侧快捷语言切换
            const float rightBtnWidth = 88.0f;
            ImGui::SameLine(std::max(ImGui::GetCursorPosX() + 12.0f, mainVp->Size.x - rightBtnWidth - 10.0f));
            if (ImGui::Button(uiLang == ofs::UiLanguage::ZhCN ? "中文 / EN" : "EN / 中文", ImVec2(rightBtnWidth, 0.0f)))
            {
                uiLang = (uiLang == ofs::UiLanguage::ZhCN) ? ofs::UiLanguage::EnUS : ofs::UiLanguage::ZhCN;
            }
            ImGui::End();
            ImGui::PopStyleVar(2);
        }

        // ── 3. 视口优先 DockSpace：左侧上下文面板标签页 + 右侧主视口 ──
        const float workTop = mainVp->Pos.y + menuBarHeight + kToolbarHeight;
        const float workHeight = std::max(160.0f, mainVp->Size.y - menuBarHeight - kToolbarHeight - kStatusBarHeight);
        const ImVec2 dockHostSize(mainVp->Size.x, workHeight);

        {
            ImGui::SetNextWindowPos(ImVec2(mainVp->Pos.x, workTop));
            ImGui::SetNextWindowSize(dockHostSize);
            ImGui::SetNextWindowViewport(mainVp->ID);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
            const ImGuiWindowFlags hostFlags = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoCollapse |
                                               ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
                                               ImGuiWindowFlags_NoBringToFrontOnFocus | ImGuiWindowFlags_NoNavFocus |
                                               ImGuiWindowFlags_NoDocking;
            ImGui::Begin("##MainDockHost", nullptr, hostFlags);
            ImGui::PopStyleVar(3);

            const ImGuiID dockspaceId = ImGui::GetID("OpenFlowSimIdeDockSpaceV2");
            ImGui::DockSpace(dockspaceId, ImVec2(0.0f, 0.0f), ImGuiDockNodeFlags_None);

            if (bRequestResetLayout || ImGui::DockBuilderGetNode(dockspaceId) == nullptr)
            {
                ImGui::DockBuilderRemoveNode(dockspaceId);
                ImGui::DockBuilderAddNode(dockspaceId, ImGuiDockNodeFlags_DockSpace);
                ImGui::DockBuilderSetNodeSize(dockspaceId, dockHostSize);

                ImGuiID dockContextId = 0;
                ImGuiID dockViewportId = 0;
                // 主视口保留 72% 宽度，高于视觉规格卡要求的 70% 最低占比。
                ImGui::DockBuilderSplitNode(dockspaceId, ImGuiDir_Left, 0.28f,
                                            &dockContextId, &dockViewportId);

                ImGui::DockBuilderDockWindow(ofs::tr(uiLang, ofs::i18n::kPanelTelemetry), dockContextId);
                ImGui::DockBuilderDockWindow(ofs::tr(uiLang, ofs::i18n::kPanelInspector), dockContextId);
                ImGui::DockBuilderDockWindow(ofs::tr(uiLang, ofs::i18n::kPanelScenario), dockContextId);
                ImGui::DockBuilderDockWindow(ofs::tr(uiLang, ofs::i18n::kPanelViewport), dockViewportId);
                ImGui::DockBuilderFinish(dockspaceId);
                bRequestResetLayout = false;
            }
            ImGui::End();
        }

        // ── 面板 A（左）：场景与联合仿真（专管输入、事件触发与外部规控连接） ──
        if (bShowScenarioPanel)
        {
            ImGui::Begin(ofs::tr(uiLang, ofs::i18n::kPanelScenario), &bShowScenarioPanel);

            ImGui::TextDisabled("当前活动场景");
            ImGui::TextWrapped("%s", activeScenarioLabel.c_str());
            ImGui::Text("%s: %zu | %s: %.2f s",
                        ofs::tr(uiLang, ofs::i18n::kVehiclesLabel),
                        snap.runInfo.vehiCountRunning,
                        ofs::tr(uiLang, ofs::i18n::kSimuTimeLabel),
                        snap.runInfo.simuTimeSec);

            ImGui::Separator();
            ImGui::TextDisabled("交互式交通事件");
            if (ImGui::Button(ofs::tr(uiLang, ofs::i18n::kTriggerCutIn), ImVec2(-1.0f, 26.0f)))
            {
                simuEngine.enqueueCommand(ofs::SimuCommand{ofs::SimuCommandType::TriggerCutIn, 1, 0, 0.0f, 0.0f, 0.0f, false, 0});
                pushLog(snap.runInfo.simuTimeSec, "手动触发 Ego 前方加塞 (Cut-in)");
            }
            if (ImGui::Checkbox(ofs::tr(uiLang, ofs::i18n::kMobilToggle), &bLaneChangeEnabled))
            {
                simuEngine.setLaneChangeEnabled(bLaneChangeEnabled);
            }

            ImGui::Separator();
            ImGui::TextDisabled("外部规控闭环 (TCP Co-Sim)");
            ImGui::SetNextItemWidth(-1.0f);
            ImGui::BeginDisabled(simuEngine.isRunning());
            ImGui::InputText("##TcpEndpoint", tcpEndpointBuf, sizeof(tcpEndpointBuf));
            ImGui::EndDisabled();
            if (simuEngine.isBridgeFaulted())
            {
                const std::string bridgeError = tcpBridge.getLastError();
                bridgeStatusMsg = !bridgeError.empty()
                                      ? bridgeError
                                      : (snap.bridge.lastError.empty()
                                             ? "外部联合仿真失效，仿真已暂停。请重连或明确切回 IDM。"
                                             : snap.bridge.lastError);
                if (loggedBridgeFault != bridgeStatusMsg)
                {
                    loggedBridgeFault = bridgeStatusMsg;
                    pushLog(snap.runInfo.simuTimeSec, "Co-Sim 故障： " + bridgeStatusMsg);
                }
                ImGui::TextColored(ImVec4(1.0f, 0.30f, 0.22f, 1.0f), "Co-Sim 故障，仿真已暂停");
                ImGui::TextWrapped("%s", bridgeStatusMsg.c_str());
                ImGui::BeginDisabled(simuEngine.isRunning());
                if (ImGui::Button("重新连接外部规控", ImVec2(-1.0f, 26.0f)))
                {
                    if (tcpBridge.connect(tcpEndpointBuf))
                    {
                        if (simuEngine.setSimBridge(&tcpBridge))
                        {
                            bridgeStatusMsg = std::string("已重新接管 Ego 闭环: ") + tcpEndpointBuf;
                            loggedBridgeFault.clear();
                            pushLog(snap.runInfo.simuTimeSec, bridgeStatusMsg);
                        }
                        else
                        {
                            tcpBridge.disconnect();
                            bridgeStatusMsg = "仿真线程尚未停止，无法更改桥接连接";
                        }
                    }
                    else
                    {
                        bridgeStatusMsg = tcpBridge.getLastError();
                        pushLog(snap.runInfo.simuTimeSec, bridgeStatusMsg);
                    }
                }
                if (ImGui::Button("明确切回内置 IDM", ImVec2(-1.0f, 26.0f)))
                {
                    if (simuEngine.setSimBridge(nullptr))
                    {
                        tcpBridge.disconnect();
                        bridgeStatusMsg = "已明确切回内置 IDM 模型";
                        loggedBridgeFault.clear();
                        pushLog(snap.runInfo.simuTimeSec, bridgeStatusMsg);
                    }
                }
                ImGui::EndDisabled();
            }
            else if (!tcpBridge.isConnected())
            {
                ImGui::BeginDisabled(simuEngine.isRunning());
                if (ImGui::Button("连接外部规控 (mock_ad_agent.py)", ImVec2(-1.0f, 26.0f)))
                {
                    if (tcpBridge.connect(tcpEndpointBuf))
                    {
                        if (simuEngine.setSimBridge(&tcpBridge))
                        {
                            bridgeStatusMsg = std::string("已接管 Ego 闭环: ") + tcpEndpointBuf;
                            pushLog(snap.runInfo.simuTimeSec, bridgeStatusMsg);
                        }
                        else
                        {
                            tcpBridge.disconnect();
                            bridgeStatusMsg = "仿真线程尚未停止，无法更改桥接连接";
                        }
                    }
                    else
                    {
                        bridgeStatusMsg = tcpBridge.getLastError();
                        pushLog(snap.runInfo.simuTimeSec, bridgeStatusMsg);
                    }
                }
                ImGui::EndDisabled();
            }
            else
            {
                ImGui::BeginDisabled(simuEngine.isRunning());
                if (ImGui::Button("断开外部规控桥接", ImVec2(-1.0f, 26.0f)))
                {
                    if (simuEngine.setSimBridge(nullptr))
                    {
                        tcpBridge.disconnect();
                        bridgeStatusMsg = "已切回内置 IDM 模型";
                        pushLog(snap.runInfo.simuTimeSec, bridgeStatusMsg);
                    }
                }
                ImGui::EndDisabled();
                ImGui::TextColored(ImVec4(0.25f, 0.92f, 0.55f, 1.0f),
                                   "已同步帧数: %llu",
                                   static_cast<unsigned long long>(tcpBridge.getSyncedFrameCount()));
            }
            if (!bridgeStatusMsg.empty() && !simuEngine.isBridgeFaulted())
            {
                ImGui::TextWrapped("%s", bridgeStatusMsg.c_str());
            }

            ImGui::Separator();
            if (ImGui::Button(ofs::tr(uiLang, ofs::i18n::kExportXosc), ImVec2(-1.0f, 24.0f)))
            {
                doExportXosc(snap);
            }
            if (!exportStatusMsg.empty())
            {
                ImGui::TextWrapped("%s", exportStatusMsg.c_str());
            }

            ImGui::Separator();
            if (ImGui::CollapsingHeader("在网车辆追踪列表 (Vehicle Explorer)", ImGuiTreeNodeFlags_DefaultOpen))
            {
                ImGui::Checkbox("仅显示急刹车车辆", &bOnlyBrakingFilter);
                ImGui::BeginChild("##VehicleListBox", ImVec2(0.0f, 150.0f), true);
                const auto& vv = snap.vehicles;
                int shown = 0;
                for (std::size_t i = 0; i < vv.getCount() && shown < 80; ++i)
                {
                    const bool isEgoRow = (vv.signalFlags[i] & 0x08) != 0;
                    const bool isBrakeRow = (vv.signalFlags[i] & 0x01) != 0;
                    if (bOnlyBrakingFilter && !isBrakeRow && !isEgoRow)
                    {
                        continue;
                    }
                    char rowLabel[96];
                    std::snprintf(rowLabel, sizeof(rowLabel), "#%llu %s| L%d | %.1f m/s%s",
                                  static_cast<unsigned long long>(vv.vehiIds[i]),
                                  isEgoRow ? "[EGO] " : "",
                                  vv.laneIds[i],
                                  vv.speed[i],
                                  isBrakeRow ? " [刹]" : "");
                    const bool isSel = (selectedVehicleId == vv.vehiIds[i]) || (selectedVehicleId == 0 && isEgoRow);
                    if (ImGui::Selectable(rowLabel, isSel))
                    {
                        selectedVehicleId = vv.vehiIds[i];
                        clearPlotHistory();
                        bFollowEgo = isEgoRow;
                        camera.setTarget(glm::vec3(vv.posX[i], vv.posY[i], vv.posZ[i] + 0.5f));
                    }
                    ++shown;
                }
                ImGui::EndChild();
            }
            ImGui::End();
        }

        // ── 面板 B（中）：3D 视口 + 车顶悬浮标签 ──
        if (bShowViewportPanel)
        {
            ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
            ImGui::Begin(ofs::tr(uiLang, ofs::i18n::kPanelViewport), &bShowViewportPanel);
            const ImVec2 avail = ImGui::GetContentRegionAvail();
            if (avail.x > 64.0f && avail.y > 64.0f)
            {
                const ImVec2 imageOrigin = ImGui::GetCursorScreenPos();
                renderer.resize(static_cast<int>(avail.x), static_cast<int>(avail.y));
                renderer.renderSnapshot(snap, camera, selectedVehicleId);

                if (ImGui::IsWindowHovered())
                {
                    if (ImGui::IsMouseClicked(ImGuiMouseButton_Left))
                    {
                        const ImVec2 mousePos = ImGui::GetMousePos();
                        const int px = static_cast<int>(mousePos.x - imageOrigin.x);
                        const int py = static_cast<int>(mousePos.y - imageOrigin.y);
                        const std::uint64_t picked = renderer.pickVehicleAtPixel(snap, camera, px, py);
                        if (picked != 0)
                        {
                            selectedVehicleId = picked;
                            clearPlotHistory();
                        }
                    }
                    if (ImGui::IsMouseDragging(ImGuiMouseButton_Left, 4.0f))
                    {
                        const ImVec2 delta = ImGui::GetIO().MouseDelta;
                        if (camera.isOrtho2D()) camera.pan(-delta.x, delta.y);
                        else camera.rotate(-delta.x * 0.006f, delta.y * 0.006f);
                    }
                    if (ImGui::IsMouseDragging(ImGuiMouseButton_Right))
                    {
                        bFollowEgo = false;
                        const ImVec2 delta = ImGui::GetIO().MouseDelta;
                        camera.pan(-delta.x, delta.y);
                    }
                    if (io.MouseWheel != 0.0f)
                    {
                        camera.zoom(io.MouseWheel > 0.0f ? 0.88f : 1.12f);
                    }
                }

                ImGui::Image(static_cast<ImTextureID>(static_cast<std::uintptr_t>(renderer.getColorTextureId())),
                             avail,
                             ImVec2(0.0f, 1.0f),
                             ImVec2(1.0f, 0.0f));

                drawViewportHudAndTrajectory(snap, simuEngine.getRoadNetwork(), camera, imageOrigin, avail, io.Framerate);

                if (bShowLabels)
                {
                    drawVehicleCalloutLabels(snap, camera, imageOrigin, avail, selectedVehicleId, tcpBridge.isConnected());
                }
            }
            ImGui::End();
            ImGui::PopStyleVar();
        }

        // ── 面板 C（右）：安全评测与车辆检查器（专管输出指标与单车属性） ──
        if (bShowInspectorPanel)
        {
            ImGui::Begin(ofs::tr(uiLang, ofs::i18n::kPanelInspector), &bShowInspectorPanel);

            ImGui::TextDisabled("智驾安全评测 (Safety Gate)");
            const auto& sf = snap.safety;
            if (!sf.hasEgo)
            {
                ImGui::TextDisabled("当前场景无 Ego 自车");
            }
            else
            {
                switch (sf.currentStatus)
                {
                case ofs::CurrentSafetyStatus::Collision:
                    drawSafetyStatusBadge(ofs::tr(uiLang, ofs::i18n::kSafetyCollisionNow),
                                          ImVec4(0.75f, 0.15f, 0.15f, 1.0f));
                    break;
                case ofs::CurrentSafetyStatus::Warning:
                    drawSafetyStatusBadge(ofs::tr(uiLang, ofs::i18n::kSafetyTtcWarning),
                                          ImVec4(0.72f, 0.48f, 0.10f, 1.0f));
                    break;
                case ofs::CurrentSafetyStatus::CloseGap:
                    drawSafetyStatusBadge(ofs::tr(uiLang, ofs::i18n::kSafetyCloseGap),
                                          ImVec4(0.58f, 0.40f, 0.13f, 1.0f));
                    break;
                case ofs::CurrentSafetyStatus::Pass:
                    drawSafetyStatusBadge(ofs::tr(uiLang, ofs::i18n::kSafetyTtcPass),
                                          ImVec4(0.14f, 0.52f, 0.32f, 1.0f));
                    break;
                case ofs::CurrentSafetyStatus::NoEgo:
                    ImGui::TextDisabled("当前场景无 Ego 自车");
                    break;
                }

                if (sf.collisionDetected)
                {
                    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 0.45f, 0.42f, 1.0f));
                    ImGui::TextUnformatted(ofs::tr(uiLang, ofs::i18n::kRunCollision));
                    ImGui::PopStyleColor();
                }

                char currentTtcText[48];
                if (sf.currentTtcSec < ofs::kSafetyTtcUnavailableSec)
                {
                    std::snprintf(currentTtcText, sizeof(currentTtcText), "%.2f s", sf.currentTtcSec);
                }
                else
                {
                    std::snprintf(currentTtcText,
                                  sizeof(currentTtcText),
                                  "%s",
                                  ofs::tr(uiLang, ofs::i18n::kTtcUnavailable));
                }

                char historicalTtcText[96];
                if (sf.minTtcSec < ofs::kSafetyTtcUnavailableSec)
                {
                    std::snprintf(historicalTtcText,
                                  sizeof(historicalTtcText),
                                  "%.2f s%s",
                                  sf.minTtcSec,
                                  sf.minTtcSec < ofs::kSafetyWarningTtcSec
                                      ? ofs::tr(uiLang, ofs::i18n::kHistoricalTtcWarning)
                                      : "");
                }
                else
                {
                    std::snprintf(historicalTtcText,
                                  sizeof(historicalTtcText),
                                  "%s",
                                  ofs::tr(uiLang, ofs::i18n::kTtcUnavailable));
                }

                ImGui::Spacing();
                ImGui::Text("实时 TTC     : %s", currentTtcText);
                ImGui::Text("历史最小 TTC : %s", historicalTtcText);
                ImGui::Text("当前前车净距 : %.1f m", sf.currentLeadGapM);
                ImGui::Text("参考安全净距 : %.1f m", sf.currentRequiredGapM);
                ImGui::Text("历史最小净距 : %.1f m", sf.minLeadGapM);
                ImGui::Text("本次碰撞次数 : %u", sf.collisionCount);
                ImGui::Text("最大减速度   : %.2f m/s2", sf.maxDecelMps2);
                ImGui::Text("最大急动度   : %.1f m/s3", sf.maxJerkMps3);

                ImGui::Spacing();
                if (ImGui::Button("导出安全评测报告 (.json)", ImVec2(-1.0f, 24.0f)))
                {
                    std::filesystem::create_directories("exports");
                    const std::string reportPath = "exports/safety_report.json";
                    std::ofstream ofsReport(reportPath);
                    if (ofsReport.is_open())
                    {
                        const char* verdict = sf.collisionDetected ? "COLLISION"
                                                                   : (sf.minTtcSec < ofs::kSafetyWarningTtcSec ? "WARNING" : "PASS");
                        ofsReport << "{\n"
                                  << "  \"scenario\": \"" << activeScenarioLabel << "\",\n"
                                  << "  \"simu_time_sec\": " << snap.runInfo.simuTimeSec << ",\n"
                                  << "  \"step_count\": " << snap.runInfo.stepIndex << ",\n"
                                  << "  \"vehicles\": " << snap.runInfo.vehiCountRunning << ",\n"
                                  << "  \"co_sim_enabled\": " << (tcpBridge.isConnected() ? "true" : "false") << ",\n"
                                  << "  \"verdict\": \"" << verdict << "\",\n"
                                  << "  \"current_status\": \"" << ofs::toString(sf.currentStatus) << "\",\n"
                                  << "  \"collision_detected\": " << (sf.collisionDetected ? "true" : "false") << ",\n"
                                  << "  \"collision_count\": " << sf.collisionCount << ",\n"
                                  << "  \"current_required_gap_m\": " << sf.currentRequiredGapM << ",\n"
                                  << "  \"current_lead_gap_m\": ";
                        if (sf.currentLeadGapM < ofs::kSafetyGapUnavailableM)
                        {
                            ofsReport << sf.currentLeadGapM;
                        }
                        else
                        {
                            ofsReport << "null";
                        }
                        ofsReport << ",\n"
                                  << "  \"current_ttc_sec\": ";
                        if (sf.currentTtcSec < ofs::kSafetyTtcUnavailableSec)
                        {
                            ofsReport << sf.currentTtcSec;
                        }
                        else
                        {
                            ofsReport << "null";
                        }
                        ofsReport << ",\n"
                                  << "  \"min_ttc_sec\": ";
                        if (sf.minTtcSec < ofs::kSafetyTtcUnavailableSec)
                        {
                            ofsReport << sf.minTtcSec;
                        }
                        else
                        {
                            ofsReport << "null";
                        }
                        ofsReport << ",\n"
                                  << "  \"min_lead_gap_m\": ";
                        if (sf.minLeadGapM < ofs::kSafetyGapUnavailableM)
                        {
                            ofsReport << sf.minLeadGapM;
                        }
                        else
                        {
                            ofsReport << "null";
                        }
                        ofsReport << ",\n"
                                  << "  \"max_decel_mps2\": " << sf.maxDecelMps2 << ",\n"
                                  << "  \"max_jerk_mps3\": " << sf.maxJerkMps3 << "\n"
                                  << "}\n";
                        pushLog(snap.runInfo.simuTimeSec, "已导出安全评测报告: " + reportPath + " [" + verdict + "]");
                    }
                }
            }

            ImGui::Separator();
            ImGui::TextDisabled("选中车辆检查器 (Inspector)");
            if (trackedIdx < snap.vehicles.getCount())
            {
                const std::uint8_t flags = snap.vehicles.signalFlags[trackedIdx];
                ImGui::Text("车辆 ID : #%llu %s",
                            static_cast<unsigned long long>(snap.vehicles.vehiIds[trackedIdx]),
                            (flags & 0x08) ? "[EGO]" : "");
                ImGui::Text("道路/车道: Road %d / Lane %d",
                            snap.vehicles.roadIds[trackedIdx],
                            snap.vehicles.laneIds[trackedIdx]);
                ImGui::Text("纵向 s  : %.1f m (横向 t=%.2f m)",
                            snap.vehicles.laneS[trackedIdx],
                            snap.vehicles.laneT[trackedIdx]);
                ImGui::Text("当前速度: %.2f m/s (%.1f km/h)",
                            snap.vehicles.speed[trackedIdx],
                            snap.vehicles.speed[trackedIdx] * 3.6f);
                ImGui::Text("加速度  : %.2f m/s2", snap.vehicles.accel[trackedIdx]);
                ImGui::Text("灯光状态: %s%s%s",
                            (flags & 0x01) ? "[刹车] " : "",
                            (flags & 0x02) ? "[左转] " : "",
                            (flags & 0x04) ? "[右转] " : ((flags & 0x03) == 0 ? "正常" : ""));
            }
            else
            {
                ImGui::TextWrapped("%s", ofs::tr(uiLang, ofs::i18n::kClickHint));
            }
            ImGui::End();
        }

        // ── 面板 D：按可用空间自适应排布遥测波形与运行事件日志 ──
        if (bShowTelemetryPanel)
        {
            ImGui::Begin(ofs::tr(uiLang, ofs::i18n::kPanelTelemetry), &bShowTelemetryPanel);
            if (ImGui::BeginTabBar("##TelemetryTabs"))
            {
                if (ImGui::BeginTabItem("实时遥测波形 (ImPlot)"))
                {
                    const ImVec2 avail = ImGui::GetContentRegionAvail();
                    const ImVec2 spacing = ImGui::GetStyle().ItemSpacing;
                    const bool plotsSideBySide = avail.x >= 640.0f;
                    const float plotW = plotsSideBySide
                                            ? (avail.x - spacing.x) * 0.5f
                                            : avail.x;
                    const float plotH = plotsSideBySide
                                            ? avail.y - 2.0f
                                            : (avail.y - spacing.y) * 0.5f;
                    const ImVec2 plotSize(plotW, std::max(110.0f, plotH));
                    const ImPlotFlags plotFlags = ImPlotFlags_NoLegend | ImPlotFlags_NoMenus;
                    const int sampleCount = static_cast<int>(timeHistory.size());
                    const double xMin = sampleCount > 0 ? static_cast<double>(timeHistory.front()) : 0.0;
                    const double xMax = sampleCount > 0 ? std::max(xMin + 1.0, static_cast<double>(timeHistory.back())) : 5.0;

                    if (ImPlot::BeginPlot(ofs::tr(uiLang, ofs::i18n::kPlotSpeedTitle), plotSize, plotFlags))
                    {
                        ImPlot::SetupAxes("t (s)", "m/s", 0, ImPlotAxisFlags_AutoFit);
                        ImPlot::SetupAxisFormat(ImAxis_X1, "%.1f");
                        ImPlot::SetupAxisFormat(ImAxis_Y1, "%.1f");
                        ImPlot::SetupAxisLimits(ImAxis_X1, xMin, xMax, ImGuiCond_Always);
                        if (sampleCount > 0)
                        {
                            const auto speedBounds = std::minmax_element(selectedSpeedHistory.begin(),
                                                                         selectedSpeedHistory.end());
                            // Keep near-constant traces from magnifying sub-m/s jitter.
                            if (*speedBounds.second - *speedBounds.first < 1.0f)
                            {
                                const double center = 0.5 * (*speedBounds.first + *speedBounds.second);
                                ImPlot::SetupAxisLimits(ImAxis_Y1, center - 0.5, center + 0.5,
                                                        ImGuiCond_Always);
                            }
                            ImPlot::PlotLine("v", timeHistory.data(), selectedSpeedHistory.data(), sampleCount);
                        }
                        ImPlot::EndPlot();
                    }
                    if (plotsSideBySide)
                    {
                        ImGui::SameLine();
                    }
                    if (ImPlot::BeginPlot(ofs::tr(uiLang, ofs::i18n::kPlotCostTitle), plotSize, plotFlags))
                    {
                        ImPlot::SetupAxes("t (s)", "ms", 0, ImPlotAxisFlags_AutoFit);
                        ImPlot::SetupAxisFormat(ImAxis_X1, "%.1f");
                        ImPlot::SetupAxisFormat(ImAxis_Y1, "%.1f");
                        ImPlot::SetupAxisLimits(ImAxis_X1, xMin, xMax, ImGuiCond_Always);
                        if (sampleCount > 0)
                        {
                            ImPlot::PlotLine("ms", timeHistory.data(), stepCostHistory.data(), sampleCount);
                        }
                        ImPlot::EndPlot();
                    }
                    ImGui::EndTabItem();
                }

                if (ImGui::BeginTabItem("运行事件日志"))
                {
                    if (ImGui::SmallButton("清空日志"))
                    {
                        eventLogs.clear();
                    }
                    ImGui::Separator();
                    ImGui::BeginChild("##EventLogScroll", ImVec2(0, 0), false);
                    for (const auto& line : eventLogs)
                    {
                        ImGui::TextUnformatted(line.c_str());
                    }
                    if (ImGui::GetScrollY() >= ImGui::GetScrollMaxY() - 10.0f)
                    {
                        ImGui::SetScrollHereY(1.0f);
                    }
                    ImGui::EndChild();
                    ImGui::EndTabItem();
                }
                ImGui::EndTabBar();
            }
            ImGui::End();
        }

        // ── 4. 底部工业状态栏 ──
        {
            ImGui::SetNextWindowPos(ImVec2(mainVp->Pos.x, mainVp->Pos.y + mainVp->Size.y - kStatusBarHeight));
            ImGui::SetNextWindowSize(ImVec2(mainVp->Size.x, kStatusBarHeight));
            ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(10.0f, 3.0f));
            const ImGuiWindowFlags statusFlags = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                                                 ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoScrollbar |
                                                 ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoDocking;
            ImGui::Begin("##StatusBar", nullptr, statusFlags);
            ImGui::Text("OpenFlowSim  |  %s  |  %s: %zu  |  %.2f s (%s)  |  %.3f ms/step  |  %s  |  %s",
                        simuEngine.isRunning() ? "RUNNING" : "PAUSED",
                        ofs::tr(uiLang, ofs::i18n::kVehiclesLabel),
                        snap.runInfo.vehiCountRunning,
                        snap.runInfo.simuTimeSec,
                        kTimeScaleLabels[static_cast<std::size_t>(timeScaleIdx)],
                        snap.runInfo.lastStepCostMs,
                        simuEngine.isBridgeFaulted() ? "Co-Sim FAULT / PAUSED" :
                            (tcpBridge.isConnected() ? "TCP Co-Sim ON" : "Built-in IDM"),
                        camera.isOrtho2D() ? "2D Ortho" : "3D Persp");
            ImGui::End();
            ImGui::PopStyleVar(2);
        }

        // ── 5. 关于弹窗 ──
        if (bOpenAboutModal)
        {
            ImGui::OpenPopup(ofs::tr(uiLang, ofs::i18n::kAboutTitle));
            bOpenAboutModal = false;
        }
        if (ImGui::BeginPopupModal(ofs::tr(uiLang, ofs::i18n::kAboutTitle), nullptr, ImGuiWindowFlags_AlwaysAutoResize))
        {
            ImGui::TextWrapped("%s", ofs::tr(uiLang, ofs::i18n::kAboutBody));
            ImGui::Separator();
            if (ImGui::Button(ofs::tr(uiLang, ofs::i18n::kCloseBtn), ImVec2(120.0f, 0.0f)))
            {
                ImGui::CloseCurrentPopup();
            }
            ImGui::EndPopup();
        }

        ImGui::Render();
        int displayW = 0;
        int displayH = 0;
        glfwGetFramebufferSize(pWindow, &displayW, &displayH);
        glViewport(0, 0, displayW, displayH);
        glClearColor(0.051f, 0.067f, 0.090f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

        glfwSwapBuffers(pWindow);
    }

    simuEngine.stopSimu();
    simuEngine.setSimBridge(nullptr);
    tcpBridge.disconnect();
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImPlot::DestroyContext();
    ImGui::DestroyContext();
    renderer.shutdown();
    glfwDestroyWindow(pWindow);
    glfwTerminate();
    return 0;
}
