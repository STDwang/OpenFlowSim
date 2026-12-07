/***********************************************************************
 * 编辑器中英双语国际化词典 (EditorI18n)
 * 支持运行期在「设置 -> 语言」中实时无缝切换简体中文 / English，
 * 配合 ImGui "###FixedId" 语法确保切换语言不丢失窗口布局与停靠状态。
 ***********************************************************************/

#pragma once

#include <cstdint>

namespace ofs
{

enum class UiLanguage : std::uint8_t
{
    ZhCN = 0,
    EnUS = 1
};

struct UiText
{
    const char* zh;
    const char* en;
};

inline const char* tr(UiLanguage lang, const UiText& t)
{
    return (lang == UiLanguage::ZhCN) ? t.zh : t.en;
}

namespace i18n
{
// 顶部主菜单栏
constexpr UiText kMenuFile        = {"文件", "File"};
constexpr UiText kMenuSimu        = {"仿真", "Simulation"};
constexpr UiText kMenuView        = {"视图", "View"};
constexpr UiText kMenuSettings    = {"设置", "Settings"};
constexpr UiText kMenuHelp        = {"帮助", "Help"};

// 文件菜单项
constexpr UiText kOpenXodr        = {"打开 OpenDRIVE 路网 (.xodr)...", "Open OpenDRIVE Map (.xodr)..."};
constexpr UiText kOpenXosc        = {"打开 OpenSCENARIO 场景 (.xosc)...", "Open OpenSCENARIO (.xosc)..."};
constexpr UiText kReloadMap       = {"重新加载当前场景", "Reload Current Scene"};
constexpr UiText kExportXosc      = {"导出 OpenSCENARIO (.xosc)", "Export OpenSCENARIO (.xosc)"};
constexpr UiText kExitApp         = {"退出", "Exit"};

// 仿真菜单项与按钮
constexpr UiText kStartSimu       = {"运行仿真", "Run"};
constexpr UiText kPauseSimu       = {"暂停仿真", "Pause"};
constexpr UiText kStopSimu        = {"停止并复位 (t=0)", "Stop & Reset (t=0)"};
constexpr UiText kStepOnce        = {"单步推进 (+0.02s)", "Step (+0.02s)"};
constexpr UiText kTriggerCutIn    = {"触发 Ego 前方加塞 (Cut-in)", "Trigger Cut-in Ahead of Ego"};
constexpr UiText kReset400        = {"加载 400 车弯道车流", "Load 400-Veh Highway"};
constexpr UiText kReset1000       = {"加载 1,000 车压测车流", "Load 1,000-Veh Stress"};
constexpr UiText kMobilToggle     = {"启用 MOBIL 自动换道", "MOBIL Auto Lane-Change"};

// 视图菜单项
constexpr UiText kShowScenario    = {"显示场景与联合仿真面板", "Show Scenario & Co-Sim"};
constexpr UiText kShowViewport    = {"显示 3D 视口", "Show 3D Viewport"};
constexpr UiText kShowInspector   = {"显示安全评测与检查器", "Show Safety & Inspector"};
constexpr UiText kShowTelemetry   = {"显示底部遥测与日志", "Show Telemetry & Logs"};
constexpr UiText kShowLabels      = {"显示 3D 车顶悬浮标签", "Show 3D Vehicle Labels"};
constexpr UiText kFollowEgo       = {"相机跟随 Ego 自车", "Follow Ego Vehicle"};
constexpr UiText kCamTopDown      = {"机位：全局俯视", "Cam: TopDown"};
constexpr UiText kCamHero         = {"机位：45° 英雄跟随", "Cam: Hero Chase"};
constexpr UiText kCamStreet       = {"机位：低角度街景", "Cam: Street Detail"};
constexpr UiText kResetLayout     = {"重置默认窗口布局", "Reset Default Layout"};

// 设置菜单项
constexpr UiText kMenuLanguage    = {"界面语言 / Language", "Language / 界面语言"};
constexpr UiText kLangZh          = {"简体中文", "Simplified Chinese (简体中文)"};
constexpr UiText kLangEn          = {"English", "English"};

// 帮助菜单项
constexpr UiText kAboutMenu       = {"关于 OpenFlowSim", "About OpenFlowSim"};
constexpr UiText kAboutTitle      = {"关于 OpenFlowSim###AboutModal", "About OpenFlowSim###AboutModal"};
constexpr UiText kAboutBody       = {
    "OpenFlowSim - 自动驾驶 3D 交通流仿真与联合仿真桥接引擎\n\n"
    "核心技术栈：C++20 + OpenGL 4.5 Core (DSA / Instancing / 4x MSAA / GL_R32UI 拾取)\n"
    "工业标准：ASAM OpenDRIVE (.xodr) + ASAM OpenSCENARIO (.xosc) + ISimBridge\n\n"
    "视口操作：\n"
    "  左键单击：GPU 拾取任意车辆查看实时车速曲线\n"
    "  左键拖拽：旋转 3D 轨道相机\n"
    "  右键拖拽：平移相机（自动解除跟随）\n"
    "  鼠标滚轮：缩放视距\n"
    "  空格键  ：启动 / 暂停仿真",
    "OpenFlowSim - Autonomous Driving 3D Traffic Flow Simulator & Co-Sim Engine\n\n"
    "Tech Stack: C++20 + OpenGL 4.5 Core (DSA / Instancing / 4x MSAA / GL_R32UI Picking)\n"
    "Standards: ASAM OpenDRIVE (.xodr) + ASAM OpenSCENARIO (.xosc) + ISimBridge\n\n"
    "Viewport Controls:\n"
    "  Left Click : GPU Pick any vehicle to inspect speed telemetry\n"
    "  Left Drag  : Orbit 3D camera\n"
    "  Right Drag : Pan camera (auto-unfollow Ego)\n"
    "  Mouse Wheel: Zoom camera\n"
    "  Spacebar   : Start / Pause simulation"
};
constexpr UiText kCloseBtn        = {"关闭", "Close"};

// 面板标题（固定 ###ID 防止切换语言时窗口状态丢失）
constexpr UiText kPanelScenario   = {"场景与联合仿真###PanelScenario", "Scenario & Co-Sim###PanelScenario"};
constexpr UiText kPanelViewport   = {"3D 视口 (OpenGL 4.5 Core)###Viewport3D", "3D Viewport (OpenGL 4.5 Core)###Viewport3D"};
constexpr UiText kPanelInspector  = {"安全评测与检查器###PanelInspector", "Safety & Inspector###PanelInspector"};
constexpr UiText kPanelTelemetry  = {"遥测波形与运行日志###PanelTelemetry", "Telemetry & Event Log###PanelTelemetry"};

// 面板内容文案
constexpr UiText kMapLabel        = {"当前路网", "Map"};
constexpr UiText kMapOdr          = {"OpenDRIVE 弯道 (.xodr)", "OpenDRIVE Curved (.xodr)"};
constexpr UiText kMapStraight     = {"默认直道", "Default Straight"};
constexpr UiText kVehiclesLabel   = {"在网车辆", "Vehicles"};
constexpr UiText kSimuTimeLabel   = {"仿真时间", "Simu Time"};
constexpr UiText kStepLabel       = {"步数", "Step"};
constexpr UiText kStepCostLabel   = {"单步耗时", "Step Cost"};
constexpr UiText kBudgetLabel     = {"50Hz 预算: 20.0 ms", "50Hz Budget: 20.0 ms"};
constexpr UiText kInspectedVeh    = {"当前选中车辆", "Inspected Vehicle"};
constexpr UiText kLaneLabel       = {"车道", "Lane"};
constexpr UiText kClickHint       = {"在 3D 视口左键单击任意车辆查看实时遥测", "Click any vehicle in 3D Viewport to inspect"};
constexpr UiText kSafetyCollisionNow = {"COLLISION - 当前发生碰撞", "COLLISION - Current collision"};
constexpr UiText kSafetyTtcWarning = {"WARNING - 当前高危近距", "WARNING - Current short TTC"};
constexpr UiText kSafetyCloseGap  = {"CAUTION - 前车净距偏小", "CAUTION - Close lead gap"};
constexpr UiText kSafetyTtcPass    = {"PASS - 当前无高风险", "PASS - No current high risk"};
constexpr UiText kRunCollision     = {"本次运行发生过碰撞", "Collision occurred this run"};
constexpr UiText kHistoricalTtcWarning = {"（本次运行曾进入高危区）", "(high-risk TTC occurred this run)"};
constexpr UiText kTtcUnavailable  = {"无闭合速度", "No closing speed"};
constexpr UiText kPlotSpeedTitle  = {"选中车辆速度 (m/s)###PlotSpeed", "Vehicle Speed (m/s)###PlotSpeed"};
constexpr UiText kPlotCostTitle   = {"仿真单步耗时 (ms)###PlotCost", "Simu Step Cost (ms)###PlotCost"};
constexpr UiText kExportOk        = {"已导出 OpenSCENARIO：", "Exported OpenSCENARIO: "};
constexpr UiText kExportFail      = {"导出失败：", "Export failed: "};
constexpr UiText kToolbarPlay     = {"运行", "Run"};
constexpr UiText kToolbarPause    = {"暂停", "Pause"};
constexpr UiText kToolbarStop     = {"停止", "Stop"};
constexpr UiText kToolbarStep     = {"单步", "Step"};
constexpr UiText kToolbarCutIn    = {"加塞 Cut-in", "Cut-in"};
constexpr UiText kToolbarExport   = {"导出 .xosc", "Export .xosc"};
constexpr UiText kToolbarLabels   = {"车顶标签", "Labels"};
constexpr UiText kCamShortTop     = {"俯视", "Top"};
constexpr UiText kCamShortHero    = {"跟随", "Hero"};
constexpr UiText kCamShortStreet  = {"街景", "Street"};
} // namespace i18n

} // namespace ofs
