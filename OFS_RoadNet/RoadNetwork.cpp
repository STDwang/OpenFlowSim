#include "RoadNetwork.h"

#include <iterator>
#include <OpenDriveMap.h>
#include <algorithm>
#include <cmath>
#include <exception>

namespace ofs
{

RoadNetwork::RoadNetwork() = default;
RoadNetwork::~RoadNetwork() = default;

bool RoadNetwork::loadFromXodr(const std::string& xodrPath, std::string& outError)
{
    clear();
    try
    {
        auto map = std::make_unique<odr::OpenDriveMap>(xodrPath, false, false, true, true, false, true, false);
        if (map->id_to_road.empty())
        {
            outError = "OpenDRIVE 文件不包含任何有效道路: " + xodrPath;
            return false;
        }

        for (const auto& kv : map->id_to_road)
        {
            try
            {
                const std::int32_t numericId = std::stoi(kv.first);
                mhRoadById[numericId] = &kv.second;
            }
            catch (...)
            {
                // 非纯数字道路 ID 暂忽略，保留首个道路作兜底
            }
        }
        mpMap = std::move(map);
        mLoadedPath = xodrPath;
        return true;
    }
    catch (const std::exception& ex)
    {
        outError = std::string("解析 OpenDRIVE 失败: ") + ex.what();
        return false;
    }
}

void RoadNetwork::clear()
{
    mhRoadById.clear();
    mpMap.reset();
    mLoadedPath.clear();
}

bool RoadNetwork::isLoaded() const
{
    return mpMap != nullptr && !mhRoadById.empty();
}

const std::string& RoadNetwork::getLoadedPath() const
{
    return mLoadedPath;
}

const odr::Road* RoadNetwork::findRoad(std::int32_t roadId) const
{
    if (!mpMap)
    {
        return nullptr;
    }
    auto it = mhRoadById.find(roadId);
    if (it != mhRoadById.end())
    {
        return it->second;
    }
    return nullptr;
}

float RoadNetwork::getRoadLength(std::int32_t roadId) const
{
    const odr::Road* pRoad = findRoad(roadId);
    if (pRoad != nullptr)
    {
        return static_cast<float>(pRoad->length);
    }
    return 9000.0f;
}

bool RoadNetwork::hasDrivingLane(std::int32_t roadId, std::int32_t laneId, float s) const
{
    if (laneId == 0)
    {
        return false;
    }
    const odr::Road* pRoad = findRoad(roadId);
    if (pRoad == nullptr)
    {
        // 无外部 .xodr 时的默认 4 车道直道回退 (-1..-4)
        return laneId <= -1 && laneId >= -4;
    }

    if (pRoad->s_to_lanesection.empty())
    {
        return false;
    }
    const double clampedS = std::clamp(static_cast<double>(s), 0.0, std::max(0.0, pRoad->length - 1e-3));
    auto lsIt = pRoad->s_to_lanesection.upper_bound(clampedS);
    if (lsIt != pRoad->s_to_lanesection.begin())
    {
        --lsIt;
    }
    const odr::LaneSection& ls = lsIt->second;
    auto it = ls.id_to_lane.find(laneId);
    if (it == ls.id_to_lane.end())
    {
        return false;
    }
    return it->second.type == "driving";
}

bool RoadNetwork::evalLanePose(std::int32_t roadId,
                               std::int32_t laneId,
                               float s,
                               float lateralOffset,
                               RoadPose& outPose) const
{
    const odr::Road* pRoad = findRoad(roadId);
    if (pRoad == nullptr)
    {
        // 无 .xodr 时回退到直道坐标系 (lane -1..-4 中心位于 y = -3.5 * laneId)
        outPose.posX = s;
        outPose.posY = static_cast<float>(laneId) * 3.5f + lateralOffset;
        outPose.posZ = 0.0f;
        outPose.headingRad = 0.0f;
        outPose.laneWidth = 3.5f;
        return true;
    }

    if (pRoad->s_to_lanesection.empty())
    {
        return false;
    }
    const double clampedS = std::clamp(static_cast<double>(s), 0.0, std::max(0.0, pRoad->length - 1e-3));
    // 直接按 const 引用查 s_to_lanesection，避免 libOpenDRIVE::get_lanesection() 按值深拷贝整张车道表
    auto lsIt = pRoad->s_to_lanesection.upper_bound(clampedS);
    if (lsIt != pRoad->s_to_lanesection.begin())
    {
        --lsIt;
    }
    const odr::LaneSection& ls = lsIt->second;
    auto it = ls.id_to_lane.find(laneId);
    if (it == ls.id_to_lane.end())
    {
        return false;
    }

    const odr::Lane& lane = it->second;
    const double tInner = lane.inner_border.get(clampedS);
    const double tOuter = lane.outer_border.get(clampedS);
    const double tCenter = 0.5 * (tInner + tOuter);
    const double laneW = std::abs(tOuter - tInner);

    odr::Vec3D eS{};
    const odr::Vec3D pt = pRoad->get_xyz(clampedS, tCenter + static_cast<double>(lateralOffset), 0.0, &eS);

    outPose.posX = static_cast<float>(pt[0]);
    outPose.posY = static_cast<float>(pt[1]);
    outPose.posZ = static_cast<float>(pt[2]);
    // 右侧车道 (laneId < 0) 顺参考线方向行驶，左侧车道逆参考线方向行驶
    double hdg = std::atan2(eS[1], eS[0]);
    if (laneId > 0)
    {
        hdg += 3.14159265358979323846;
    }
    outPose.headingRad = static_cast<float>(hdg);
    outPose.laneWidth = static_cast<float>(laneW > 0.5 ? laneW : 3.5);
    return true;
}

RoadMeshData RoadNetwork::buildRenderMesh(double eps) const
{
    RoadMeshData out{};
    if (!mpMap)
    {
        return out;
    }

    const odr::RoadNetworkMesh netMesh = mpMap->get_road_network_mesh(eps);

    auto convertMesh = [](const odr::Mesh3D& src,
                          float zLift,
                          std::vector<RoadMeshVertex>& dstVerts,
                          std::vector<std::uint32_t>& dstIndices)
    {
        const std::size_t vCount = src.vertices.size();
        dstVerts.resize(vCount);
        const bool hasNormals = src.normals.size() == vCount;
        const bool hasSt = src.st_coordinates.size() == vCount;

        for (std::size_t i = 0; i < vCount; ++i)
        {
            RoadMeshVertex v{};
            v.posX = static_cast<float>(src.vertices[i][0]);
            v.posY = static_cast<float>(src.vertices[i][1]);
            v.posZ = static_cast<float>(src.vertices[i][2]) + zLift;
            if (hasNormals)
            {
                v.normX = static_cast<float>(src.normals[i][0]);
                v.normY = static_cast<float>(src.normals[i][1]);
                v.normZ = static_cast<float>(src.normals[i][2]);
            }
            if (hasSt)
            {
                v.sCoord = static_cast<float>(src.st_coordinates[i][0]);
                v.tCoord = static_cast<float>(src.st_coordinates[i][1]);
            }
            dstVerts[i] = v;
        }
        dstIndices = src.indices;
    };

    // 路面在 z=0，标线微抬 0.008m 避免与沥青路面发生 Z-fighting
    convertMesh(netMesh.lanes_mesh, 0.0f, out.surfaceVerts, out.surfaceIndices);
    convertMesh(netMesh.roadmarks_mesh, 0.008f, out.markingVerts, out.markingIndices);
    return out;
}

} // namespace ofs
