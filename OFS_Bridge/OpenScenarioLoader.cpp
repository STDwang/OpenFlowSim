#include "OpenScenarioLoader.h"

#include <pugixml/pugixml.hpp>
#include <algorithm>
#include <cctype>
#include <unordered_map>

namespace ofs
{

namespace
{

std::string toLowerCopy(const std::string& text)
{
    std::string out = text;
    std::transform(out.begin(), out.end(), out.begin(), [](unsigned char ch)
    {
        return static_cast<char>(std::tolower(ch));
    });
    return out;
}

} // namespace

bool OpenScenarioLoader::loadFromXosc(const std::string& xoscPath,
                                      ScenarioDefinition& outScenario,
                                      std::string& outError)
{
    outScenario = ScenarioDefinition{};

    pugi::xml_document doc;
    const pugi::xml_parse_result parseResult = doc.load_file(xoscPath.c_str());
    if (!parseResult)
    {
        outError = std::string("解析 OpenSCENARIO XML 失败: ") + parseResult.description() + " (" + xoscPath + ")";
        return false;
    }

    const pugi::xml_node root = doc.child("OpenSCENARIO");
    if (!root)
    {
        outError = "无效的 OpenSCENARIO 文件：缺少 <OpenSCENARIO> 根节点";
        return false;
    }

    const pugi::xml_node header = root.child("FileHeader");
    if (header)
    {
        outScenario.scenarioName = header.attribute("description").as_string("OpenSCENARIO");
    }

    // 1. 解析关联的 OpenDRIVE 路网路径
    const pugi::xml_node logicFile = root.child("RoadNetwork").child("LogicFile");
    if (logicFile)
    {
        outScenario.xodrFilePath = logicFile.attribute("filepath").as_string("");
    }

    // 2. 解析实体定义 (Entities)
    std::unordered_map<std::string, std::size_t> nameToIdx;
    const pugi::xml_node entitiesNode = root.child("Entities");
    for (pugi::xml_node obj : entitiesNode.children("ScenarioObject"))
    {
        ScenarioEntityDesc desc{};
        desc.name = obj.attribute("name").as_string("");
        if (desc.name.empty())
        {
            continue;
        }
        const std::string lowerName = toLowerCopy(desc.name);
        desc.isEgo = (lowerName == "ego" || lowerName == "hero" || lowerName.find("ego") != std::string::npos);

        const pugi::xml_node dims = obj.child("Vehicle").child("BoundingBox").child("Dimensions");
        if (dims)
        {
            desc.length = dims.attribute("length").as_float(4.5f);
            desc.width = dims.attribute("width").as_float(1.9f);
            desc.height = dims.attribute("height").as_float(1.5f);
        }

        nameToIdx[desc.name] = outScenario.entities.size();
        outScenario.entities.push_back(desc);
    }

    if (outScenario.entities.empty())
    {
        outError = "OpenSCENARIO 文件未定义任何 ScenarioObject 实体";
        return false;
    }

    // 3. 解析 Storyboard / Init 初始位姿与初速度
    const pugi::xml_node storyboard = root.child("Storyboard");
    const pugi::xml_node initActions = storyboard.child("Init").child("Actions");
    for (pugi::xml_node priv : initActions.children("Private"))
    {
        const std::string entityRef = priv.attribute("entityRef").as_string("");
        auto it = nameToIdx.find(entityRef);
        if (it == nameToIdx.end())
        {
            continue;
        }
        ScenarioEntityDesc& entity = outScenario.entities[it->second];

        for (pugi::xml_node pa : priv.children("PrivateAction"))
        {
            const pugi::xml_node speedTarget = pa.child("LongitudinalAction")
                                                   .child("SpeedAction")
                                                   .child("SpeedActionTarget")
                                                   .child("AbsoluteTargetSpeed");
            if (speedTarget)
            {
                entity.initSpeed = speedTarget.attribute("value").as_float(entity.initSpeed);
            }

            const pugi::xml_node lanePos = pa.child("TeleportAction").child("Position").child("LanePosition");
            if (lanePos)
            {
                entity.roadId = lanePos.attribute("roadId").as_int(0);
                entity.laneId = lanePos.attribute("laneId").as_int(-1);
                entity.initS = lanePos.attribute("s").as_float(0.0f);
                entity.initOffset = lanePos.attribute("offset").as_float(0.0f);
            }
        }
    }

    // 4. 解析 Storyboard / Story 下的动态触发事件 (LaneChangeAction / SpeedAction)
    for (pugi::xml_node story : storyboard.children("Story"))
    {
        for (pugi::xml_node act : story.children("Act"))
        {
            for (pugi::xml_node mg : act.children("ManeuverGroup"))
            {
                std::string actorName;
                const pugi::xml_node actorRef = mg.child("Actors").child("EntityRef");
                if (actorRef)
                {
                    actorName = actorRef.attribute("entityRef").as_string("");
                }

                for (pugi::xml_node maneuver : mg.children("Maneuver"))
                {
                    for (pugi::xml_node ev : maneuver.children("Event"))
                    {
                        const std::string evName = ev.attribute("name").as_string("Event");
                        double triggerTime = 0.0;
                        const pugi::xml_node cond = ev.child("StartTrigger")
                                                        .child("ConditionGroup")
                                                        .child("Condition");
                        if (cond)
                        {
                            const pugi::xml_node simTime = cond.child("ByValueCondition").child("SimulationTimeCondition");
                            if (simTime)
                            {
                                triggerTime = simTime.attribute("value").as_double(0.0);
                            }
                        }

                        for (pugi::xml_node action : ev.children("Action"))
                        {
                            const pugi::xml_node pa = action.child("PrivateAction");
                            const pugi::xml_node laneChange = pa.child("LateralAction").child("LaneChangeAction");
                            if (laneChange)
                            {
                                ScenarioEventDesc desc{};
                                desc.eventName = evName;
                                desc.actorName = actorName;
                                desc.triggerTimeSec = triggerTime;
                                desc.actionType = ScenarioActionType::LaneChange;
                                desc.targetLaneId = laneChange.child("LaneChangeTarget")
                                                        .child("AbsoluteTargetLane")
                                                        .attribute("value")
                                                        .as_int(-1);
                                desc.durationSec = laneChange.child("LaneChangeActionDynamics")
                                                       .attribute("value")
                                                       .as_float(2.0f);
                                outScenario.events.push_back(desc);
                            }

                            const pugi::xml_node speedAction = pa.child("LongitudinalAction").child("SpeedAction");
                            if (speedAction)
                            {
                                ScenarioEventDesc desc{};
                                desc.eventName = evName;
                                desc.actorName = actorName;
                                desc.triggerTimeSec = triggerTime;
                                desc.actionType = ScenarioActionType::SetSpeed;
                                desc.targetSpeed = speedAction.child("SpeedActionTarget")
                                                       .child("AbsoluteTargetSpeed")
                                                       .attribute("value")
                                                       .as_float(10.0f);
                                desc.durationSec = speedAction.child("SpeedActionDynamics")
                                                       .attribute("value")
                                                       .as_float(1.5f);
                                outScenario.events.push_back(desc);
                            }
                        }
                    }
                }
            }
        }
    }

    // 5. 解析 StopTrigger 仿真截止时长
    const pugi::xml_node stopSimTime = storyboard.child("StopTrigger")
                                           .child("ConditionGroup")
                                           .child("Condition")
                                           .child("ByValueCondition")
                                           .child("SimulationTimeCondition");
    if (stopSimTime)
    {
        outScenario.stopDurationSec = stopSimTime.attribute("value").as_double(20.0);
    }

    return true;
}

} // namespace ofs
