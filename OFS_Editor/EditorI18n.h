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
constexpr UiText kReloadMap       = {"重新加载弯道路网 (.xodr)", "Reload Curved Highway (.xodr)"};
constexpr UiText kExportXosc      = {"导出 OpenSCENARIO (.xosc)", "Export OpenSCENARIO (.xosc)"};
constexpr UiText kExitApp         = {"退出", "Exit"};

// 仿真菜单项与按钮
constexpr UiText kStartSimu       = {"启动 50Hz 仿真", "Start 50Hz Simu"};
constexpr UiText kPauseSimu       = {"暂停仿真", "Pause Simu"};
constexpr UiText kStepOnce        = {"单步推进 (+0.02s)", "Step Once (+0.02s)"};
constexpr UiText kTriggerCutIn    = {"触发 Ego 前方加塞 (Cut-in)", "Trigger Cut-in Ahead of Ego"};
constexpr UiText kReset400        = {"重置 400 车弯道场景", "Reset 400-Vehicle Scene"};
constexpr UiText kReset1000       = {"重置 1,000 车压测场景", "Reset 1,000-Vehicle Stress"};
constexpr UiText kMobilToggle     = {"启用 MOBIL 自动换道", "MOBIL Auto Lane-Change"};

// 视图菜单项
constexpr UiText kShowControl     = {"显示仿真控制面板", "Show Control Panel"};
constexpr UiText kShowViewport    = {"显示 3D 视口", "Show 3D Viewport"};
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
constexpr UiText kPanelControl    = {"仿真控制台###SimuControl", "Simulation Control###SimuControl"};
constexpr UiText kPanelViewport   = {"3D 视口 (OpenGL 4.5 Core)###Viewport3D", "3D Viewport (OpenGL 4.5 Core)###Viewport3D"};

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
constexpr UiText kPlotSpeedTitle  = {"选中车辆速度 (m/s)###PlotSpeed", "Vehicle Speed (m/s)###PlotSpeed"};
constexpr UiText kPlotCostTitle   = {"仿真单步耗时 (ms)###PlotCost", "Simu Step Cost (ms)###PlotCost"};
constexpr UiText kExportOk        = {"已导出 OpenSCENARIO：", "Exported OpenSCENARIO: "};
constexpr UiText kExportFail      = {"导出失败：", "Export failed: "};
constexpr UiText kToolbarPlay     = {"启动", "Play"};
constexpr UiText kToolbarPause    = {"暂停", "Pause"};
constexpr UiText kToolbarStep     = {"单步", "Step"};
constexpr UiText kToolbarCutIn    = {"加塞 Cut-in", "Cut-in"};
constexpr UiText kToolbarExport   = {"导出 .xosc", "Export .xosc"};
constexpr UiText kCamShortTop     = {"俯视", "Top"};
constexpr UiText kCamShortHero    = {"跟随", "Hero"};
constexpr UiText kCamShortStreet  = {"街景", "Street"};
} // namespace i18n

} // namespace ofs
