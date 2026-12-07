/***********************************************************************
 * ASAM OpenDRIVE (.xodr) 路网解析与 Frenet 坐标映射封装 (RoadNetwork)
 * 基于 Apache-2.0 开源库 pageldev/libOpenDRIVE 0.5.0：
 * 1. 加载标准 .xodr 路网并建立整数 roadId -> Road 索引
 * 2. 提供高精度 Frenet (roadId, laneId, s, lateralOffset) -> 3D (x, y, z, headingRad)
 * 3. 提供车道存在性与道路长度查询，支撑 MOBIL 换道拓扑判断
 * 4. 提取三角化 3D 路面与车道标线网格，供 OFS_Render 直接上传 GPU
 ***********************************************************************/

#pragma once

#include "SimuTypes.h"
#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace odr
{
class OpenDriveMap;
class Road;
} // namespace odr

namespace ofs
{

// 车辆在 3D 世界空间中的位姿（由 Frenet 坐标映射得到）
struct RoadPose
{
    float posX = 0.0f;
    float posY = 0.0f;
    float posZ = 0.0f;
    float headingRad = 0.0f;
    float laneWidth = 3.5f;
};

// 路网中可行驶车道元数据（用于在任意 .xodr 路网上自动生成背景车流）
struct DrivingLaneSpan
{
    std::int32_t roadId = 0;
    std::int32_t laneId = -1;
    float length = 0.0f;
};

class RoadNetwork
{
public:
    RoadNetwork();
    ~RoadNetwork();

    RoadNetwork(const RoadNetwork&) = delete;
    RoadNetwork& operator=(const RoadNetwork&) = delete;

    // 从 ASAM OpenDRIVE (.xodr) 文件加载路网
    bool loadFromXodr(const std::string& xodrPath, std::string& outError);

    // 清空已加载路网（回退到默认直道模式）
    void clear();

    // 查询是否已加载真实 OpenDRIVE 路网
    bool isLoaded() const;

    // 获取当前加载的 .xodr 文件路径
    const std::string& getLoadedPath() const;

    // 获取指定道路长度 (米)，未知道路返回默认值
    float getRoadLength(std::int32_t roadId) const;

    // 查询指定道路在 s 处是否存在目标可行车道 (type == "driving")
    bool hasDrivingLane(std::int32_t roadId, std::int32_t laneId, float s) const;

    // 将 Frenet 坐标 (roadId, laneId, s, lateralOffset) 映射为世界空间 3D 位姿
    // lateralOffset 为相对当前车道中心线的横向偏移 (米，左正右负)
    bool evalLanePose(std::int32_t roadId,
                      std::int32_t laneId,
                      float s,
                      float lateralOffset,
                      RoadPose& outPose) const;

    // 生成可供 OpenGL 直接渲染的 3D 沥青路面与标准车道标线三角网格
    RoadMeshData buildRenderMesh(double eps = 0.25) const;

    // 查询当前路网在世界坐标 XY 平面上的包围盒（用于 2D 全局俯视自动居中适配）
    bool getNetworkBounds(float& outMinX, float& outMaxX, float& outMinY, float& outMaxY) const;

    // 枚举当前路网所有有效行车道 (type == "driving" 且 laneId != 0)
    std::vector<DrivingLaneSpan> listDrivingLanes() const;

private:
    const odr::Road* findRoad(std::int32_t roadId) const;

    std::string mLoadedPath;
    std::unique_ptr<odr::OpenDriveMap> mpMap;
    std::unordered_map<std::int32_t, const odr::Road*> mhRoadById;
};

} // namespace ofs
