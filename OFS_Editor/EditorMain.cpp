/***********************************************************************
 * OpenFlowSim 3D 交互编辑器主入口 (OFS_Editor)
 * 支持两种运行模式：
 * 1. 交互模式：GLFW + OpenGL 4.5 + Dear ImGui Docking + ImPlot 实时监控
 * 2. 确定性抓帧模式 (--capture <dir>)：隐藏窗口无交互推进固定场景，
 *    自动输出 3 个标准验收机位 PNG 供 scripts/measure_frame.py 校验
 ***********************************************************************/

#include "EditorI18n.h"
#include "OpenScenarioExporter.h"
#include "OrbitCamera.h"
#include "SceneRenderer.h"
#include "SimuEngine.h"

#include <glad/gl.h>
#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_internal.h>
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

// 查找默认 OpenDRIVE S 弯样例路网路径（兼容任意工作目录与双击 build/editor-release/bin/Release/OFS_Editor.exe）
std::string resolveDefaultXodrPath(const char* argv0)
{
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
            const auto candidate = cur / "assets" / "maps" / "curved_highway.xodr";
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

    std::vector<float> stepCostHistory;
    stepCostHistory.reserve(240);
    std::vector<float> selectedSpeedHistory;
    selectedSpeedHistory.reserve(240);
    bool bFollowEgo = true;
    bool bLaneChangeEnabled = true;
    bool bShowControlPanel = true;
    bool bShowViewportPanel = true;
    bool bRequestResetLayout = true;
    bool bOpenAboutModal = false;
    ofs::UiLanguage uiLang = ofs::UiLanguage::ZhCN; // 默认简体中文，可在「设置 -> 界面语言」随时切换英文
    std::uint64_t selectedVehicleId = 0;
    std::string exportStatusMsg;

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
    };

    auto doResetTraffic = [&](int count)
    {
        seedDeterministicTraffic(simuEngine, count);
        selectedVehicleId = 0;
        selectedSpeedHistory.clear();
        if (!simuEngine.isRunning())
        {
            simuEngine.stepOnce();
        }
    };

    while (!glfwWindowShouldClose(pWindow))
    {
        glfwPollEvents();

        const ofs::SimuSnapshot& snap = simuEngine.getLatestSnapshot();
        if (bFollowEgo)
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

        stepCostHistory.push_back(static_cast<float>(snap.runInfo.lastStepCostMs));
        if (stepCostHistory.size() > 240)
        {
            stepCostHistory.erase(stepCostHistory.begin());
        }
        if (trackedIdx < snap.vehicles.getCount())
        {
            selectedSpeedHistory.push_back(snap.vehicles.speed[trackedIdx]);
            if (selectedSpeedHistory.size() > 240)
            {
                selectedSpeedHistory.erase(selectedSpeedHistory.begin());
            }
        }

        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        // 快捷键：空格键启停仿真
        if (!io.WantTextInput && ImGui::IsKeyPressed(ImGuiKey_Space, false))
        {
            if (simuEngine.isRunning()) simuEngine.stopSimu();
            else simuEngine.startSimu();
        }

        // ── 1. 顶部主菜单栏 (文件 / 仿真 / 视图 / 设置[中英文切换] / 帮助) ──
        float menuBarHeight = 0.0f;
        if (ImGui::BeginMainMenuBar())
        {
            menuBarHeight = ImGui::GetWindowHeight();

            if (ImGui::BeginMenu(ofs::tr(uiLang, ofs::i18n::kMenuFile)))
            {
                if (ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kReloadMap), nullptr, false, !xodrPath.empty()))
                {
                    simuEngine.stopSimu();
                    std::string mapErr;
                    if (simuEngine.loadRoadNetwork(xodrPath, mapErr))
                    {
                        renderer.uploadRoadMesh(simuEngine.getRoadNetwork().buildRenderMesh(0.25));
                        doResetTraffic(400);
                    }
                }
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
                    if (ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kStartSimu), "Space"))
                    {
                        simuEngine.startSimu();
                    }
                    if (ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kStepOnce)))
                    {
                        simuEngine.stepOnce();
                    }
                }
                else
                {
                    if (ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kPauseSimu), "Space"))
                    {
                        simuEngine.stopSimu();
                    }
                }
                ImGui::Separator();
                if (ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kTriggerCutIn)))
                {
                    simuEngine.enqueueCommand(ofs::SimuCommand{
                        ofs::SimuCommandType::TriggerCutIn, 1, 0, 0.0f, 0.0f, 0.0f, false, 0
                    });
                }
                if (ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kMobilToggle), nullptr, &bLaneChangeEnabled))
                {
                    simuEngine.setLaneChangeEnabled(bLaneChangeEnabled);
                }
                ImGui::Separator();
                if (ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kReset400)))
                {
                    doResetTraffic(400);
                }
                if (ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kReset1000)))
                {
                    doResetTraffic(1000);
                }
                ImGui::EndMenu();
            }

            if (ImGui::BeginMenu(ofs::tr(uiLang, ofs::i18n::kMenuView)))
            {
                ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kShowControl), nullptr, &bShowControlPanel);
                ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kShowViewport), nullptr, &bShowViewportPanel);
                ImGui::Separator();
                ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kFollowEgo), nullptr, &bFollowEgo);
                if (ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kCamTopDown)))
                {
                    camera.applyPreset(ofs::CameraPreset::TopDown, findEgoFocus(snap));
                }
                if (ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kCamHero)))
                {
                    camera.applyPreset(ofs::CameraPreset::HeroChase, findEgoFocus(snap));
                }
                if (ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kCamStreet)))
                {
                    camera.applyPreset(ofs::CameraPreset::StreetDetail, findEgoFocus(snap));
                }
                ImGui::Separator();
                if (ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kResetLayout)))
                {
                    bShowControlPanel = true;
                    bShowViewportPanel = true;
                    bRequestResetLayout = true;
                }
                ImGui::EndMenu();
            }

            if (ImGui::BeginMenu(ofs::tr(uiLang, ofs::i18n::kMenuSettings)))
            {
                if (ImGui::BeginMenu(ofs::tr(uiLang, ofs::i18n::kMenuLanguage)))
                {
                    if (ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kLangZh), nullptr, uiLang == ofs::UiLanguage::ZhCN))
                    {
                        uiLang = ofs::UiLanguage::ZhCN;
                    }
                    if (ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kLangEn), nullptr, uiLang == ofs::UiLanguage::EnUS))
                    {
                        uiLang = ofs::UiLanguage::EnUS;
                    }
                    ImGui::EndMenu();
                }
                ImGui::EndMenu();
            }

            if (ImGui::BeginMenu(ofs::tr(uiLang, ofs::i18n::kMenuHelp)))
            {
                if (ImGui::MenuItem(ofs::tr(uiLang, ofs::i18n::kAboutMenu)))
                {
                    bOpenAboutModal = true;
                }
                ImGui::EndMenu();
            }

            ImGui::EndMainMenuBar();
        }

        const ImGuiViewport* mainVp = ImGui::GetMainViewport();
        constexpr float kToolbarHeight = 36.0f;
        constexpr float kStatusBarHeight = 24.0f;

        // ── 2. 顶部快捷工具栏 ──
        {
            ImGui::SetNextWindowPos(ImVec2(mainVp->Pos.x, mainVp->Pos.y + menuBarHeight));
            ImGui::SetNextWindowSize(ImVec2(mainVp->Size.x, kToolbarHeight));
            ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(8.0f, 5.0f));
            const ImGuiWindowFlags barFlags = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                                              ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoScrollbar |
                                              ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoDocking;
            ImGui::Begin("##MainToolbar", nullptr, barFlags);
            if (!simuEngine.isRunning())
            {
                if (ImGui::Button(ofs::tr(uiLang, ofs::i18n::kToolbarPlay))) simuEngine.startSimu();
                ImGui::SameLine();
                if (ImGui::Button(ofs::tr(uiLang, ofs::i18n::kToolbarStep))) simuEngine.stepOnce();
            }
            else
            {
                if (ImGui::Button(ofs::tr(uiLang, ofs::i18n::kToolbarPause))) simuEngine.stopSimu();
            }
            ImGui::SameLine();
            ImGui::TextDisabled("|");
            ImGui::SameLine();
            if (ImGui::Button(ofs::tr(uiLang, ofs::i18n::kToolbarCutIn)))
            {
                simuEngine.enqueueCommand(ofs::SimuCommand{
                    ofs::SimuCommandType::TriggerCutIn, 1, 0, 0.0f, 0.0f, 0.0f, false, 0
                });
            }
            ImGui::SameLine();
            if (ImGui::Button(ofs::tr(uiLang, ofs::i18n::kToolbarExport)))
            {
                doExportXosc(snap);
            }
            ImGui::SameLine();
            ImGui::TextDisabled("|");
            ImGui::SameLine();
            if (ImGui::Button(ofs::tr(uiLang, ofs::i18n::kCamShortTop)))
                camera.applyPreset(ofs::CameraPreset::TopDown, findEgoFocus(snap));
            ImGui::SameLine();
            if (ImGui::Button(ofs::tr(uiLang, ofs::i18n::kCamShortHero)))
                camera.applyPreset(ofs::CameraPreset::HeroChase, findEgoFocus(snap));
            ImGui::SameLine();
            if (ImGui::Button(ofs::tr(uiLang, ofs::i18n::kCamShortStreet)))
                camera.applyPreset(ofs::CameraPreset::StreetDetail, findEgoFocus(snap));

            // 右侧快捷语言切换按钮
            const float rightBtnWidth = 96.0f;
            ImGui::SameLine(std::max(ImGui::GetCursorPosX() + 12.0f, mainVp->Size.x - rightBtnWidth - 10.0f));
            if (ImGui::Button(uiLang == ofs::UiLanguage::ZhCN ? "中文 / EN" : "EN / 中文", ImVec2(rightBtnWidth, 0.0f)))
            {
                uiLang = (uiLang == ofs::UiLanguage::ZhCN) ? ofs::UiLanguage::EnUS : ofs::UiLanguage::ZhCN;
            }
            ImGui::End();
            ImGui::PopStyleVar(2);
        }

        // ── 3. 中间正式 DockSpace 工作区（扣掉顶部菜单/工具栏与底部状态栏，支持分割线调节与标题栏自由停靠） ──
        const float workTop = mainVp->Pos.y + menuBarHeight + kToolbarHeight;
        const float workHeight = std::max(120.0f, mainVp->Size.y - menuBarHeight - kToolbarHeight - kStatusBarHeight);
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

            const ImGuiID dockspaceId = ImGui::GetID("OpenFlowSimMainDockSpace");
            ImGui::DockSpace(dockspaceId, ImVec2(0.0f, 0.0f), ImGuiDockNodeFlags_None);

            // 首次启动或用户点击「重置默认窗口布局」时，通过 DockBuilder 自动左右停靠分屏
            if (bRequestResetLayout || ImGui::DockBuilderGetNode(dockspaceId) == nullptr)
            {
                ImGui::DockBuilderRemoveNode(dockspaceId);
                ImGui::DockBuilderAddNode(dockspaceId, ImGuiDockNodeFlags_DockSpace);
                ImGui::DockBuilderSetNodeSize(dockspaceId, dockHostSize);

                ImGuiID dockLeftId = 0;
                ImGuiID dockRightId = 0;
                ImGui::DockBuilderSplitNode(dockspaceId, ImGuiDir_Left, 0.235f, &dockLeftId, &dockRightId);

                ImGui::DockBuilderDockWindow(ofs::tr(uiLang, ofs::i18n::kPanelControl), dockLeftId);
                ImGui::DockBuilderDockWindow(ofs::tr(uiLang, ofs::i18n::kPanelViewport), dockRightId);
                ImGui::DockBuilderFinish(dockspaceId);
                bRequestResetLayout = false;
            }
            ImGui::End();
        }

        if (bShowControlPanel)
        {
            ImGui::Begin(ofs::tr(uiLang, ofs::i18n::kPanelControl), &bShowControlPanel);
            ImGui::Text("%s: %s",
                        ofs::tr(uiLang, ofs::i18n::kMapLabel),
                        simuEngine.getRoadNetwork().isLoaded() ? ofs::tr(uiLang, ofs::i18n::kMapOdr)
                                                               : ofs::tr(uiLang, ofs::i18n::kMapStraight));
            ImGui::Text("%s: %zu", ofs::tr(uiLang, ofs::i18n::kVehiclesLabel), snap.runInfo.vehiCountRunning);
            ImGui::Text("%s: %.2f s (%s %llu)",
                        ofs::tr(uiLang, ofs::i18n::kSimuTimeLabel),
                        snap.runInfo.simuTimeSec,
                        ofs::tr(uiLang, ofs::i18n::kStepLabel),
                        static_cast<unsigned long long>(snap.runInfo.stepIndex));
            ImGui::Text("%s: %.3f ms (%s)",
                        ofs::tr(uiLang, ofs::i18n::kStepCostLabel),
                        snap.runInfo.lastStepCostMs,
                        ofs::tr(uiLang, ofs::i18n::kBudgetLabel));
            ImGui::Separator();

            if (!simuEngine.isRunning())
            {
                if (ImGui::Button(ofs::tr(uiLang, ofs::i18n::kStartSimu), ImVec2(-1.0f, 30.0f)))
                {
                    simuEngine.startSimu();
                }
                if (ImGui::Button(ofs::tr(uiLang, ofs::i18n::kStepOnce), ImVec2(-1.0f, 26.0f)))
                {
                    simuEngine.stepOnce();
                }
            }
            else
            {
                if (ImGui::Button(ofs::tr(uiLang, ofs::i18n::kPauseSimu), ImVec2(-1.0f, 30.0f)))
                {
                    simuEngine.stopSimu();
                }
            }

            if (ImGui::Button(ofs::tr(uiLang, ofs::i18n::kTriggerCutIn), ImVec2(-1.0f, 26.0f)))
            {
                simuEngine.enqueueCommand(ofs::SimuCommand{
                    ofs::SimuCommandType::TriggerCutIn, 1, 0, 0.0f, 0.0f, 0.0f, false, 0
                });
            }

            if (ImGui::Button(ofs::tr(uiLang, ofs::i18n::kExportXosc), ImVec2(-1.0f, 26.0f)))
            {
                doExportXosc(snap);
            }
            if (!exportStatusMsg.empty())
            {
                ImGui::TextWrapped("%s", exportStatusMsg.c_str());
            }

            if (ImGui::Button(ofs::tr(uiLang, ofs::i18n::kReset400), ImVec2(-1.0f, 26.0f)))
            {
                doResetTraffic(400);
            }

            if (ImGui::Checkbox(ofs::tr(uiLang, ofs::i18n::kMobilToggle), &bLaneChangeEnabled))
            {
                simuEngine.setLaneChangeEnabled(bLaneChangeEnabled);
            }

            ImGui::Separator();
            ImGui::Checkbox(ofs::tr(uiLang, ofs::i18n::kFollowEgo), &bFollowEgo);

            ImGui::Separator();
            if (trackedIdx < snap.vehicles.getCount())
            {
                ImGui::Text("%s #%llu (%s %d)",
                            ofs::tr(uiLang, ofs::i18n::kInspectedVeh),
                            static_cast<unsigned long long>(snap.vehicles.vehiIds[trackedIdx]),
                            ofs::tr(uiLang, ofs::i18n::kLaneLabel),
                            snap.vehicles.laneIds[trackedIdx]);
                ImGui::Text("s=%.1f m | v=%.2f m/s | a=%.2f m/s2",
                            snap.vehicles.laneS[trackedIdx],
                            snap.vehicles.speed[trackedIdx],
                            snap.vehicles.accel[trackedIdx]);
            }
            else
            {
                ImGui::TextWrapped("%s", ofs::tr(uiLang, ofs::i18n::kClickHint));
            }

            // 智能自适应图表布局：
            // 1. 当面板足够宽 (>= 560px，例如拖到底部宽屏停靠) 时自动左右并排展示；
            // 2. 否则竖向均分面板全部剩余高度（带 [155px, 320px] 舒适区间），不再写死扁平高度；
            // 3. 隐藏冗余图例与 X 轴标题，把垂直空间最大化留给曲线本身。
            const ImVec2 plotAvail = ImGui::GetContentRegionAvail();
            const float itemSpacingX = ImGui::GetStyle().ItemSpacing.x;
            const float itemSpacingY = ImGui::GetStyle().ItemSpacing.y;
            const bool sideBySide = (plotAvail.x >= 560.0f);
            const float plotW = sideBySide ? std::max(220.0f, (plotAvail.x - itemSpacingX) * 0.5f) : -1.0f;
            const float plotH = sideBySide
                                    ? std::clamp(plotAvail.y - 4.0f, 165.0f, 360.0f)
                                    : std::clamp((plotAvail.y - itemSpacingY - 4.0f) * 0.5f, 155.0f, 320.0f);

            const ImPlotFlags plotFlags = ImPlotFlags_NoLegend | ImPlotFlags_NoMenus;
            if (ImPlot::BeginPlot(ofs::tr(uiLang, ofs::i18n::kPlotSpeedTitle), ImVec2(plotW, plotH), plotFlags))
            {
                ImPlot::SetupAxes(nullptr, "m/s", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                ImPlot::PlotLine("v", selectedSpeedHistory.data(), static_cast<int>(selectedSpeedHistory.size()));
                ImPlot::EndPlot();
            }

            if (sideBySide)
            {
                ImGui::SameLine();
            }

            if (ImPlot::BeginPlot(ofs::tr(uiLang, ofs::i18n::kPlotCostTitle), ImVec2(plotW, plotH), plotFlags))
            {
                ImPlot::SetupAxes(nullptr, "ms", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                ImPlot::PlotLine("ms", stepCostHistory.data(), static_cast<int>(stepCostHistory.size()));
                ImPlot::EndPlot();
            }
            ImGui::End();
        }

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

                // 鼠标在 3D 视口内交互控制相机与 GPU Color-ID 拾取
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
                            selectedSpeedHistory.clear();
                        }
                    }
                    if (ImGui::IsMouseDragging(ImGuiMouseButton_Left, 4.0f))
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
            ImGui::Text("OpenFlowSim  |  %s: %s  |  %s: %zu  |  %.2f s  |  %.3f ms/step  |  OpenGL 4.5 Core (4x MSAA)  |  %s",
                        ofs::tr(uiLang, ofs::i18n::kMapLabel),
                        simuEngine.getRoadNetwork().isLoaded() ? "OpenDRIVE" : "Straight",
                        ofs::tr(uiLang, ofs::i18n::kVehiclesLabel),
                        snap.runInfo.vehiCountRunning,
                        snap.runInfo.simuTimeSec,
                        snap.runInfo.lastStepCostMs,
                        uiLang == ofs::UiLanguage::ZhCN ? "简体中文" : "English");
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
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImPlot::DestroyContext();
    ImGui::DestroyContext();
    renderer.shutdown();
    glfwDestroyWindow(pWindow);
    glfwTerminate();
    return 0;
}
