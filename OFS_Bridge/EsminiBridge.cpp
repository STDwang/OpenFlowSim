#include "EsminiBridge.h"

#include <filesystem>
#include <iomanip>

namespace ofs
{

EsminiBridge::~EsminiBridge()
{
    disconnect();
}

const char* EsminiBridge::getBridgeName() const
{
    return "EsminiBridge (OpenSCENARIO / JSONL Co-Sim)";
}

void EsminiBridge::setXodrFilePath(const std::string& xodrPath)
{
    mXodrPath = xodrPath;
}

std::uint64_t EsminiBridge::getSyncedFrameCount() const
{
    return mSyncedFrames;
}

std::string EsminiBridge::getLastError() const
{
    return mLastError;
}

bool EsminiBridge::connect(const std::string& endpoint)
{
    disconnect();
    mLastError.clear();
    mSyncedFrames = 0;
    mbXoscExported = false;

    const std::string kJsonlPrefix = "jsonl://";
    const std::string kXoscPrefix = "xosc://";

    if (endpoint.rfind(kJsonlPrefix, 0) == 0)
    {
        mEndpointTarget = endpoint.substr(kJsonlPrefix.size());
        const std::filesystem::path p(mEndpointTarget);
        if (p.has_parent_path())
        {
            std::error_code ec;
            std::filesystem::create_directories(p.parent_path(), ec);
        }
        mStream.open(mEndpointTarget, std::ios::out | std::ios::trunc);
        if (!mStream.is_open())
        {
            mLastError = "无法打开 JSONL 桥接输出文件: " + mEndpointTarget;
            return false;
        }
        mMode = Mode::JsonlStream;
        return true;
    }

    if (endpoint.rfind(kXoscPrefix, 0) == 0)
    {
        mEndpointTarget = endpoint.substr(kXoscPrefix.size());
        if (mEndpointTarget.empty())
        {
            mLastError = "XOSC 导出路径不能为空";
            return false;
        }
        mMode = Mode::XoscExport;
        return true;
    }

    mLastError = "不支持的 esmini 桥接地址，期望 jsonl://<path> 或 xosc://<path>";
    return false;
}

void EsminiBridge::disconnect()
{
    if (mStream.is_open())
    {
        mStream.flush();
        mStream.close();
    }
    mMode = Mode::Disconnected;
    mbXoscExported = false;
}

bool EsminiBridge::syncStep(const SimuSnapshot& snapshot, EgoVehicleState& outEgoState)
{
    outEgoState = EgoVehicleState{};
    if (mMode == Mode::Disconnected)
    {
        mLastError = "esmini 桥接器未连接";
        return false;
    }

    const auto& v = snapshot.vehicles;
    const std::size_t count = v.getCount();
    std::size_t egoIdx = count;
    for (std::size_t i = 0; i < count; ++i)
    {
        if ((v.signalFlags[i] & 0x08) != 0)
        {
            egoIdx = i;
            break;
        }
    }

    if (egoIdx < count)
    {
        outEgoState.isValid = true;
        outEgoState.posX = v.posX[egoIdx];
        outEgoState.posY = v.posY[egoIdx];
        outEgoState.posZ = v.posZ[egoIdx];
        outEgoState.headingRad = v.headingRad[egoIdx];
        outEgoState.speed = v.speed[egoIdx];
    }

    if (mMode == Mode::XoscExport)
    {
        if (!mbXoscExported && count > 0)
        {
            OpenScenarioExportOptions opts{};
            opts.xodrFilePath = mXodrPath;
            std::string err;
            if (!OpenScenarioExporter::exportSnapshotToXosc(snapshot, mEndpointTarget, opts, err))
            {
                mLastError = err.empty() ? "导出 OpenSCENARIO 文件失败" : err;
                return false;
            }
            mbXoscExported = true;
        }
        ++mSyncedFrames;
        return true;
    }

    if (mMode == Mode::JsonlStream && mStream.is_open())
    {
        mStream << std::fixed << std::setprecision(3)
                << "{\"step\":" << snapshot.runInfo.stepIndex
                << ",\"t\":" << snapshot.runInfo.simuTimeSec
                << ",\"vehicles\":" << count
                << ",\"egoValid\":" << (outEgoState.isValid ? "true" : "false")
                << ",\"egoX\":" << outEgoState.posX
                << ",\"egoY\":" << outEgoState.posY
                << ",\"egoHdg\":" << outEgoState.headingRad
                << ",\"egoSpeed\":" << outEgoState.speed
                << "}\n";
        if (!mStream.good())
        {
            mLastError = "写入 JSONL 桥接输出失败: " + mEndpointTarget;
            return false;
        }
        ++mSyncedFrames;
        return true;
    }

    mLastError = "esmini 桥接器处于无效状态";
    return false;
}

} // namespace ofs
