/***********************************************************************
 * 跨进程实时联合仿真 TCP 桥接器 (TcpSimBridge)
 * 实现 ISimBridge 抽象接口，采用零外部依赖的原生 Socket + JSON-Lines 协议：
 * 1. 每步向外部智驾规控进程发送 Ego 感知状态与最近前车净距/TTC
 * 2. 同步接收外部规控算法回传的纵向加速度控制指令 ({"step": 42, "accel": -3.5})
 *    step 字段可选以兼容旧客户端；若提供则必须与当前请求匹配。
 * 3. 与 scripts/mock_ad_agent.py 配套，开箱即跑完整 SIL 外部算法闭环
 ***********************************************************************/

#pragma once

#include "ISimBridge.h"
#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>

namespace ofs
{

class TcpSimBridge final : public ISimBridge
{
public:
    TcpSimBridge();
    ~TcpSimBridge() override;

    TcpSimBridge(const TcpSimBridge&) = delete;
    TcpSimBridge& operator=(const TcpSimBridge&) = delete;

    const char* getBridgeName() const override;
    // endpoint 格式："127.0.0.1:5555" 或 "tcp://127.0.0.1:5555"
    bool connect(const std::string& endpoint) override;
    void disconnect() override;
    bool syncStep(const SimuSnapshot& snapshot, EgoVehicleState& outEgoState) override;
    std::string getLastError() const override;
    std::uint64_t getSyncedFrameCount() const override;

    bool isConnected() const;

private:
    void setLastError(const std::string& error);

    std::intptr_t mSocket = -1;
    std::atomic<bool> mbConnected{false};
    std::atomic<std::uint64_t> mSyncedFrames{0};
    mutable std::mutex mErrorMutex;
    std::string mLastError;
    std::string mRecvBuffer;
};

} // namespace ofs
