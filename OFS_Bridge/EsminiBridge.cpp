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

bool EsminiBridge::connect(const std::string& endpoint)
{
    disconnect();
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
            return false;
        }
        mMode = Mode::JsonlStream;
        return true;
    }

    if (endpoint.rfind(kXoscPrefix, 0) == 0)
    {
        mEndpointTarget = endpoint.substr(kXoscPrefix.size());
        mMode = Mode::XoscExport;
        return true;
    }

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
        ++mSyncedFrames;
        return mStream.good();
    }

    return false;
}

} // namespace ofs
