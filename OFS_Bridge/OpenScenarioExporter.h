/***********************************************************************
 * ASAM OpenSCENARIO 1.0 (.xosc) 动态场景导出器 (OpenScenarioExporter)
 * 基于 MIT 协议 pugixml：
 * 将当前 SimuSnapshot 中的 Ego 自车、周边背景车流与交互式 Cut-in 加塞事件
 * 导出为标准 .xosc XML，可直接被 esmini / CARLA ScenarioRunner 加载复现。
 ***********************************************************************/

#pragma once

#include "SimuTypes.h"
#include <cstddef>
#include <string>

namespace ofs
{

struct OpenScenarioExportOptions
{
    // 关联的 OpenDRIVE 路网路径 (写入 LogicFile filepath)
    std::string xodrFilePath = "assets/maps/curved_highway.xodr";
    // 最多导出的背景 NPC 车辆数 (按距 Ego 纵向距离优先选取)
    std::size_t maxNpcCount = 24;
    // 是否自动附加标准 Cut-in 加塞 Storyboard 触发事件
    bool includeCutInEvent = true;
    // 场景默认仿真终止时长 (秒)
    double stopDurationSec = 20.0;
};

class OpenScenarioExporter
{
public:
    // 将指定仿真快照导出为标准 ASAM OpenSCENARIO 1.0 (.xosc) 文件
    static bool exportSnapshotToXosc(const SimuSnapshot& snapshot,
                                     const std::string& outXoscPath,
                                     const OpenScenarioExportOptions& options,
                                     std::string& outError);
};

} // namespace ofs
