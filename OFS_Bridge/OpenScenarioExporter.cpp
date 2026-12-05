#include "OpenScenarioExporter.h"

#include <pugixml/pugixml.hpp>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <sstream>
#include <vector>

namespace ofs
{

namespace
{

std::string formatFloat(double val)
{
    std::ostringstream oss;
    oss.precision(3);
    oss << std::fixed << val;
    return oss.str();
}

void appendVehicleEntity(pugi::xml_node entitiesNode,
                         const std::string& entityName,
                         const std::string& category,
                         float length,
                         float width,
                         float height)
{
    pugi::xml_node obj = entitiesNode.append_child("ScenarioObject");
    obj.append_attribute("name") = entityName.c_str();

    pugi::xml_node veh = obj.append_child("Vehicle");
    veh.append_attribute("name") = entityName.c_str();
    veh.append_attribute("vehicleCategory") = category.c_str();

    pugi::xml_node bbox = veh.append_child("BoundingBox");
    pugi::xml_node center = bbox.append_child("Center");
    center.append_attribute("x") = formatFloat(length * 0.30).c_str();
    center.append_attribute("y") = "0.000";
    center.append_attribute("z") = formatFloat(height * 0.50).c_str();

    pugi::xml_node dims = bbox.append_child("Dimensions");
    dims.append_attribute("width") = formatFloat(width).c_str();
    dims.append_attribute("length") = formatFloat(length).c_str();
    dims.append_attribute("height") = formatFloat(height).c_str();

    pugi::xml_node perf = veh.append_child("Performance");
    perf.append_attribute("maxSpeed") = "55.000";
    perf.append_attribute("maxAcceleration") = "4.000";
    perf.append_attribute("maxDeceleration") = "8.000";

    pugi::xml_node axles = veh.append_child("Axles");
    pugi::xml_node frontAxle = axles.append_child("FrontAxle");
    frontAxle.append_attribute("maxSteering") = "0.520";
    frontAxle.append_attribute("wheelDiameter") = "0.680";
    frontAxle.append_attribute("trackWidth") = formatFloat(width * 0.85).c_str();
    frontAxle.append_attribute("positionX") = formatFloat(length * 0.62).c_str();
    frontAxle.append_attribute("positionZ") = "0.340";

    pugi::xml_node rearAxle = axles.append_child("RearAxle");
    rearAxle.append_attribute("maxSteering") = "0.000";
    rearAxle.append_attribute("wheelDiameter") = "0.680";
    rearAxle.append_attribute("trackWidth") = formatFloat(width * 0.85).c_str();
    rearAxle.append_attribute("positionX") = "0.000";
    rearAxle.append_attribute("positionZ") = "0.340";
}

} // namespace

bool OpenScenarioExporter::exportSnapshotToXosc(const SimuSnapshot& snapshot,
                                                const std::string& outXoscPath,
                                                const OpenScenarioExportOptions& options,
                                                std::string& outError)
{
    const auto& v = snapshot.vehicles;
    const std::size_t count = v.getCount();
    if (count == 0)
    {
        outError = "当前仿真快照不含任何车辆，无法导出 OpenSCENARIO";
        return false;
    }

    // 1. 定位 Ego 车辆（若无明确标记则取第 0 辆）
    std::size_t egoIdx = 0;
    for (std::size_t i = 0; i < count; ++i)
    {
        if ((v.signalFlags[i] & 0x08) != 0)
        {
            egoIdx = i;
            break;
        }
    }

    // 2. 按距 Ego 的纵向距离挑选周边背景车，避免把几千辆远距车塞进单场景 XML
    struct Candidate
    {
        std::size_t idx;
        float dist;
    };
    std::vector<Candidate> npcs;
    npcs.reserve(count);
    for (std::size_t i = 0; i < count; ++i)
    {
        if (i == egoIdx)
        {
            continue;
        }
        npcs.push_back({i, std::abs(v.laneS[i] - v.laneS[egoIdx])});
    }
    std::sort(npcs.begin(), npcs.end(), [](const Candidate& a, const Candidate& b) { return a.dist < b.dist; });
    if (npcs.size() > options.maxNpcCount)
    {
        npcs.resize(options.maxNpcCount);
    }

    // 3. 构造标准 ASAM OpenSCENARIO 1.0 XML DOM
    pugi::xml_document doc;
    pugi::xml_node decl = doc.prepend_child(pugi::node_declaration);
    decl.append_attribute("version") = "1.0";
    decl.append_attribute("encoding") = "UTF-8";

    pugi::xml_node root = doc.append_child("OpenSCENARIO");

    pugi::xml_node header = root.append_child("FileHeader");
    header.append_attribute("revMajor") = "1";
    header.append_attribute("revMinor") = "0";
    header.append_attribute("date") = "2026-12-05T12:00:00";
    header.append_attribute("description") = "Exported from OpenFlowSim 3D Traffic Simulator";
    header.append_attribute("author") = "OpenFlowSim";

    root.append_child("ParameterDeclarations");
    root.append_child("CatalogLocations");

    pugi::xml_node roadNet = root.append_child("RoadNetwork");
    roadNet.append_child("LogicFile").append_attribute("filepath") = options.xodrFilePath.c_str();

    // Entities
    pugi::xml_node entities = root.append_child("Entities");
    appendVehicleEntity(entities, "Ego", "car", v.length[egoIdx], v.width[egoIdx], v.height[egoIdx]);

    std::string cutInActorName;
    for (std::size_t k = 0; k < npcs.size(); ++k)
    {
        const std::size_t idx = npcs[k].idx;
        const std::string npcName = "NPC_" + std::to_string(k + 1);
        appendVehicleEntity(entities, npcName, "car", v.length[idx], v.width[idx], v.height[idx]);

        // 优先挑选在 Ego 侧前方相邻车道的车辆作为 Cut-in 执行者
        if (cutInActorName.empty() &&
            std::abs(v.laneIds[idx] - v.laneIds[egoIdx]) == 1 &&
            v.laneS[idx] > v.laneS[egoIdx] + 5.0f)
        {
            cutInActorName = npcName;
        }
    }

    // Storyboard -> Init
    pugi::xml_node storyboard = root.append_child("Storyboard");
    pugi::xml_node initActions = storyboard.append_child("Init").append_child("Actions");

    auto appendInitPrivate = [&](const std::string& entityRef, std::size_t idx)
    {
        pugi::xml_node priv = initActions.append_child("Private");
        priv.append_attribute("entityRef") = entityRef.c_str();

        // 初始速度
        pugi::xml_node speedAction = priv.append_child("PrivateAction")
                                         .append_child("LongitudinalAction")
                                         .append_child("SpeedAction");
        pugi::xml_node dyn = speedAction.append_child("SpeedActionDynamics");
        dyn.append_attribute("dynamicsShape") = "step";
        dyn.append_attribute("value") = "0.000";
        dyn.append_attribute("dynamicsDimension") = "time";
        speedAction.append_child("SpeedActionTarget")
            .append_child("AbsoluteTargetSpeed")
            .append_attribute("value") = formatFloat(v.speed[idx]).c_str();

        // 初始 Frenet 车道位姿
        pugi::xml_node lanePos = priv.append_child("PrivateAction")
                                     .append_child("TeleportAction")
                                     .append_child("Position")
                                     .append_child("LanePosition");
        lanePos.append_attribute("roadId") = std::to_string(v.roadIds[idx]).c_str();
        lanePos.append_attribute("laneId") = std::to_string(v.laneIds[idx]).c_str();
        lanePos.append_attribute("offset") = formatFloat(v.laneT[idx]).c_str();
        lanePos.append_attribute("s") = formatFloat(v.laneS[idx]).c_str();
    };

    appendInitPrivate("Ego", egoIdx);
    for (std::size_t k = 0; k < npcs.size(); ++k)
    {
        appendInitPrivate("NPC_" + std::to_string(k + 1), npcs[k].idx);
    }

    // Storyboard -> Story (可选 Cut-in 加塞事件)
    pugi::xml_node story = storyboard.append_child("Story");
    story.append_attribute("name") = "OpenFlowSim_Story";
    pugi::xml_node act = story.append_child("Act");
    act.append_attribute("name") = "TrafficFlowAct";

    if (options.includeCutInEvent && !cutInActorName.empty())
    {
        pugi::xml_node mg = act.append_child("ManeuverGroup");
        mg.append_attribute("maximumExecutionCount") = "1";
        mg.append_attribute("name") = "CutInGroup";
        pugi::xml_node actors = mg.append_child("Actors");
        actors.append_attribute("selectTriggeringEntities") = "false";
        actors.append_child("EntityRef").append_attribute("entityRef") = cutInActorName.c_str();

        pugi::xml_node maneuver = mg.append_child("Maneuver");
        maneuver.append_attribute("name") = "CutInManeuver";
        pugi::xml_node event = maneuver.append_child("Event");
        event.append_attribute("name") = "CutInEvent";
        event.append_attribute("priority") = "overwrite";

        pugi::xml_node action = event.append_child("Action");
        action.append_attribute("name") = "CutInLaneChange";
        pugi::xml_node lc = action.append_child("PrivateAction")
                                .append_child("LateralAction")
                                .append_child("LaneChangeAction");
        pugi::xml_node lcDyn = lc.append_child("LaneChangeActionDynamics");
        lcDyn.append_attribute("dynamicsShape") = "sinusoidal";
        lcDyn.append_attribute("value") = "2.200";
        lcDyn.append_attribute("dynamicsDimension") = "time";
        pugi::xml_node lcTarget = lc.append_child("LaneChangeTarget").append_child("AbsoluteTargetLane");
        lcTarget.append_attribute("value") = std::to_string(v.laneIds[egoIdx]).c_str();

        pugi::xml_node cond = event.append_child("StartTrigger")
                                  .append_child("ConditionGroup")
                                  .append_child("Condition");
        cond.append_attribute("name") = "CutInStartCondition";
        cond.append_attribute("delay") = "0.000";
        cond.append_attribute("conditionEdge") = "rising";
        pugi::xml_node simTimeCond = cond.append_child("ByValueCondition").append_child("SimulationTimeCondition");
        simTimeCond.append_attribute("value") = "1.500";
        simTimeCond.append_attribute("rule") = "greaterThan";
    }

    pugi::xml_node actStart = act.append_child("StartTrigger")
                                  .append_child("ConditionGroup")
                                  .append_child("Condition");
    actStart.append_attribute("name") = "ActStart";
    actStart.append_attribute("delay") = "0.000";
    actStart.append_attribute("conditionEdge") = "none";
    pugi::xml_node actTime = actStart.append_child("ByValueCondition").append_child("SimulationTimeCondition");
    actTime.append_attribute("value") = "0.000";
    actTime.append_attribute("rule") = "greaterOrEqual";

    // StopTrigger
    pugi::xml_node stopCond = storyboard.append_child("StopTrigger")
                                  .append_child("ConditionGroup")
                                  .append_child("Condition");
    stopCond.append_attribute("name") = "EndOfScenario";
    stopCond.append_attribute("delay") = "0.000";
    stopCond.append_attribute("conditionEdge") = "rising";
    pugi::xml_node stopTime = stopCond.append_child("ByValueCondition").append_child("SimulationTimeCondition");
    stopTime.append_attribute("value") = formatFloat(options.stopDurationSec).c_str();
    stopTime.append_attribute("rule") = "greaterThan";

    const std::filesystem::path outPath(outXoscPath);
    if (outPath.has_parent_path())
    {
        std::error_code ec;
        std::filesystem::create_directories(outPath.parent_path(), ec);
    }

    if (!doc.save_file(outXoscPath.c_str(), "    "))
    {
        outError = "写入 OpenSCENARIO 文件失败: " + outXoscPath;
        return false;
    }
    return true;
}

} // namespace ofs
