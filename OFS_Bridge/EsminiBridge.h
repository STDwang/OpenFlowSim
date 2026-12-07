/***********************************************************************
 * esmini / OpenSCENARIO 联合仿真桥接器 (EsminiBridge)
 * 实现 ISimBridge 抽象接口，支持：
 * 1. "jsonl://<path>" 确定性闭环状态帧同步通道（供离线联调与 CI 回归测试）
 * 2. "xosc://<path>" 首帧自动导出标准 ASAM OpenSCENARIO (.xosc) 供 esmini 播放
 ***********************************************************************/

#pragma once

#include "ISimBridge.h"
#include "OpenScenarioExporter.h"
#include <cstdint>
#include <fstream>
#include <string>

namespace ofs
{

class EsminiBridge final : public ISimBridge
{
public:
    EsminiBridge() = default;
    ~EsminiBridge() override;

    const char* getBridgeName() const override;
    bool connect(const std::string& endpoint) override;
    void disconnect() override;
    bool syncStep(const SimuSnapshot& snapshot, EgoVehicleState& outEgoState) override;
    std::string getLastError() const override;

    // 设置关联的 OpenDRIVE 路网路径 (用于 xosc 模式导出)
    void setXodrFilePath(const std::string& xodrPath);

    // 获取累计成功同步的仿真步数
    std::uint64_t getSyncedFrameCount() const override;

private:
    enum class Mode : std::uint8_t
    {
        Disconnected = 0,
        JsonlStream = 1,
        XoscExport = 2
    };

    Mode mMode = Mode::Disconnected;
    std::string mEndpointTarget;
    std::string mXodrPath = "assets/maps/curved_highway.xodr";
    std::string mLastError;
    bool mbXoscExported = false;
    std::ofstream mStream;
    std::uint64_t mSyncedFrames = 0;
};

} // namespace ofs
