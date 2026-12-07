/***********************************************************************
 * ASAM OpenSCENARIO 1.0 (.xosc) 生产级动态场景加载器 (OpenScenarioLoader)
 * 基于 MIT 协议 pugixml：
 * 解析标准 .xosc 中的 RoadNetwork、Entities、Init 初始状态与 Storyboard 事件，
 * 输出纯数据结构 ScenarioDefinition 供 OFS_Simu 确定性内核直接执行。
 ***********************************************************************/

#pragma once

#include "SimuTypes.h"
#include <string>

namespace ofs
{

class OpenScenarioLoader
{
public:
    // 从 ASAM OpenSCENARIO 1.0 (.xosc) 文件加载场景定义
    static bool loadFromXosc(const std::string& xoscPath,
                             ScenarioDefinition& outScenario,
                             std::string& outError);
};

} // namespace ofs
