/***********************************************************************
 * OpenFlowSim 3D 交互编辑器主入口 (OFS_Editor)
 * 支持两种运行模式：
 * 1. 交互模式：GLFW + OpenGL 4.5 + Dear ImGui Docking + ImPlot 实时监控
 * 2. 确定性抓帧模式 (--capture <dir>)：隐藏窗口无交互推进固定场景，
 *    自动输出 3 个标准验收机位 PNG 供 scripts/measure_frame.py 校验
 ***********************************************************************/

#include "OrbitCamera.h"
#include "SceneRenderer.h"
#include "SimuEngine.h"

#include <glad/gl.h>
#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>
#include <implot.h>

#include <algorithm>
#include <array>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

namespace
{

// 构建确定性 1,000 车测试场景（含 1 辆冰青 Ego 自车 + 前方低速缓行车制造真实急刹波）
void seedDeterministicTraffic(ofs::SimuEngine& engine, int vehicleCount = 1000)
{
    engine.enqueueCommand(ofs::SimuCommand{ofs::SimuCommandType::ClearAll, 0, 0, 0.0f, 0.0f, 0.0f, false});

    // 4 车道沿 +X 分布，在 x=145m 处放慢速瓶颈车以自然触发 IDM 急刹红尾灯波
    for (int i = 0; i < vehicleCount; ++i)
    {
        const int laneIdx = i % 4;
        const int laneId = -(laneIdx + 1);
        const float y = static_cast<float>(laneId) * 3.5f;
        const float x = static_cast<float>((i / 4) * 14) + static_cast<float>(laneIdx * 3.0f);

        bool isEgo = (i == 37); // 位于 x~130m 附近，居中显眼
        float initSpeed = 15.5f;
        if (i >= 40 && i < 44)
        {
            // 前方慢车障碍，促使后方车辆减速亮起刹车灯 (#FF4D4F)
            initSpeed = 4.0f;
        }
        engine.enqueueCommand(ofs::SimuCommand{
            ofs::SimuCommandType::SpawnVehicle,
            1,
            laneId,
            x,
            y,
            initSpeed,
            isEgo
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
    for (int i = 1; i + 1 < argc; ++i)
    {
        if (std::string(argv[i]) == "--capture")
        {
            captureDir = argv[i + 1];
        }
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
    seedDeterministicTraffic(simuEngine, 1000);
    ofs::OrbitCamera camera;

    // ── 分支 1：Gate B 确定性离屏抓帧模式 ──
    if (isCaptureMode)
    {
        std::filesystem::create_directories(captureDir);
        // 固定推进 45 步（0.9 秒），让后车自然逼近慢车并点亮红尾灯
        for (int step = 0; step < 45; ++step)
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
    applyDarkIndustrialTheme();

    ImGui_ImplGlfw_InitForOpenGL(pWindow, true);
    ImGui_ImplOpenGL3_Init("#version 450");

    simuEngine.stepOnce();
    camera.applyPreset(ofs::CameraPreset::HeroChase, findEgoFocus(simuEngine.getLatestSnapshot()));

    std::vector<float> stepCostHistory;
    stepCostHistory.reserve(240);
    bool bFollowEgo = true;

    while (!glfwWindowShouldClose(pWindow))
    {
        glfwPollEvents();

        const ofs::SimuSnapshot& snap = simuEngine.getLatestSnapshot();
        if (bFollowEgo)
        {
            camera.setTarget(findEgoFocus(snap));
        }

        stepCostHistory.push_back(static_cast<float>(snap.runInfo.lastStepCostMs));
        if (stepCostHistory.size() > 240)
        {
            stepCostHistory.erase(stepCostHistory.begin());
        }

        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        // 全屏 DockSpace
        ImGui::DockSpaceOverViewport(0, ImGui::GetMainViewport());

        // 左侧控制面板
        ImGui::Begin("Simulation Control");
        ImGui::Text("Vehicles: %zu", snap.runInfo.vehiCountRunning);
        ImGui::Text("Simu Time: %.2f s (Step %llu)", snap.runInfo.simuTimeSec, static_cast<unsigned long long>(snap.runInfo.stepIndex));
        ImGui::Text("Step Cost: %.3f ms (50Hz Budget: 20.0 ms)", snap.runInfo.lastStepCostMs);
        ImGui::Separator();

        if (!simuEngine.isRunning())
        {
            if (ImGui::Button("Start 50Hz Simu", ImVec2(-1.0f, 30.0f)))
            {
                simuEngine.startSimu();
            }
            if (ImGui::Button("Step Once (+0.02s)", ImVec2(-1.0f, 26.0f)))
            {
                simuEngine.stepOnce();
            }
        }
        else
        {
            if (ImGui::Button("Pause Simu", ImVec2(-1.0f, 30.0f)))
            {
                simuEngine.stopSimu();
            }
        }

        if (ImGui::Button("Reset 1,000 Vehicles", ImVec2(-1.0f, 26.0f)))
        {
            seedDeterministicTraffic(simuEngine, 1000);
            if (!simuEngine.isRunning())
            {
                simuEngine.stepOnce();
            }
        }

        ImGui::Separator();
        ImGui::Checkbox("Follow Ego Vehicle", &bFollowEgo);
        if (ImGui::Button("Cam: TopDown")) camera.applyPreset(ofs::CameraPreset::TopDown, findEgoFocus(snap));
        ImGui::SameLine();
        if (ImGui::Button("Cam: Hero")) camera.applyPreset(ofs::CameraPreset::HeroChase, findEgoFocus(snap));
        ImGui::SameLine();
        if (ImGui::Button("Cam: Street")) camera.applyPreset(ofs::CameraPreset::StreetDetail, findEgoFocus(snap));

        ImGui::Separator();
        if (ImPlot::BeginPlot("Simu Step Cost (ms)", ImVec2(-1.0f, 160.0f)))
        {
            ImPlot::SetupAxes("Frame", "ms", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
            ImPlot::PlotLine("Step ms", stepCostHistory.data(), static_cast<int>(stepCostHistory.size()));
            ImPlot::EndPlot();
        }
        ImGui::End();

        // 主 3D 视口 (占比 >= 70%)
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
        ImGui::Begin("3D Viewport (OpenGL 4.5 Core)");
        const ImVec2 avail = ImGui::GetContentRegionAvail();
        if (avail.x > 64.0f && avail.y > 64.0f)
        {
            renderer.resize(static_cast<int>(avail.x), static_cast<int>(avail.y));
            renderer.renderSnapshot(snap, camera);

            // 鼠标在 3D 视口内交互控制相机
            if (ImGui::IsWindowHovered())
            {
                if (ImGui::IsMouseDragging(ImGuiMouseButton_Left))
                {
                    const ImVec2 delta = ImGui::GetIO().MouseDelta;
                    camera.rotate(-delta.x * 0.006f, delta.y * 0.006f);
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

            // OpenGL 纹理 V 轴翻转贴到 ImGui::Image
            ImGui::Image(static_cast<ImTextureID>(static_cast<std::uintptr_t>(renderer.getColorTextureId())),
                         avail,
                         ImVec2(0.0f, 1.0f),
                         ImVec2(1.0f, 0.0f));
        }
        ImGui::End();
        ImGui::PopStyleVar();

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
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImPlot::DestroyContext();
    ImGui::DestroyContext();
    renderer.shutdown();
    glfwDestroyWindow(pWindow);
    glfwTerminate();
    return 0;
}
