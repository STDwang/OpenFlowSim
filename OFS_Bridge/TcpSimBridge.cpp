#include "TcpSimBridge.h"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <sstream>

namespace ofs
{

namespace
{

#ifdef _WIN32
void ensureWsaStarted()
{
    static bool initialized = false;
    if (!initialized)
    {
        WSADATA wsaData{};
        if (WSAStartup(MAKEWORD(2, 2), &wsaData) == 0)
        {
            initialized = true;
        }
    }
}
#endif

void closeNativeSocket(std::intptr_t& sock)
{
    if (sock < 0)
    {
        return;
    }
#ifdef _WIN32
    closesocket(static_cast<SOCKET>(sock));
#else
    close(static_cast<int>(sock));
#endif
    sock = -1;
}

bool parseHostPort(const std::string& endpoint, std::string& outHost, std::uint16_t& outPort)
{
    std::string clean = endpoint;
    const std::string prefix = "tcp://";
    if (clean.rfind(prefix, 0) == 0)
    {
        clean = clean.substr(prefix.size());
    }
    const std::size_t colonPos = clean.rfind(':');
    if (colonPos == std::string::npos)
    {
        return false;
    }
    outHost = clean.substr(0, colonPos);
    const int portVal = std::atoi(clean.substr(colonPos + 1).c_str());
    if (outHost.empty() || portVal <= 0 || portVal > 65535)
    {
        return false;
    }
    outPort = static_cast<std::uint16_t>(portVal);
    return true;
}

bool extractJsonFloatField(const std::string& jsonLine, const std::string& key, float& outVal)
{
    const std::string pattern = "\"" + key + "\"";
    const std::size_t keyPos = jsonLine.find(pattern);
    if (keyPos == std::string::npos)
    {
        return false;
    }
    const std::size_t colonPos = jsonLine.find(':', keyPos + pattern.size());
    if (colonPos == std::string::npos)
    {
        return false;
    }
    const char* startPtr = jsonLine.c_str() + colonPos + 1;
    char* endPtr = nullptr;
    const float parsed = std::strtof(startPtr, &endPtr);
    if (endPtr == startPtr || !std::isfinite(parsed))
    {
        return false;
    }
    outVal = parsed;
    return true;
}

} // namespace

TcpSimBridge::TcpSimBridge()
{
#ifdef _WIN32
    ensureWsaStarted();
#endif
}

TcpSimBridge::~TcpSimBridge()
{
    disconnect();
}

const char* TcpSimBridge::getBridgeName() const
{
    return "TcpSimBridge";
}

bool TcpSimBridge::connect(const std::string& endpoint)
{
    disconnect();
    mLastError.clear();

    std::string host;
    std::uint16_t port = 0;
    if (!parseHostPort(endpoint, host, port))
    {
        mLastError = "无效的 TCP 地址格式，期望 host:port，例如 127.0.0.1:5555";
        return false;
    }

#ifdef _WIN32
    ensureWsaStarted();
    SOCKET rawSock = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (rawSock == INVALID_SOCKET)
    {
        mLastError = "创建 Winsock TCP 套接字失败";
        return false;
    }
    DWORD timeoutMs = 150;
    setsockopt(rawSock, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&timeoutMs), sizeof(timeoutMs));
    setsockopt(rawSock, SOL_SOCKET, SO_SNDTIMEO, reinterpret_cast<const char*>(&timeoutMs), sizeof(timeoutMs));
#else
    int rawSock = socket(AF_INET, SOCK_STREAM, 0);
    if (rawSock < 0)
    {
        mLastError = "创建 POSIX TCP 套接字失败";
        return false;
    }
#endif

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    if (inet_pton(AF_INET, host.c_str(), &addr.sin_addr) <= 0)
    {
        mLastError = "无效的 IPv4 地址: " + host;
        std::intptr_t tmp = static_cast<std::intptr_t>(rawSock);
        closeNativeSocket(tmp);
        return false;
    }

    if (::connect(rawSock, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0)
    {
        mLastError = "连接外部规控服务失败 (" + host + ":" + std::to_string(port) + ")，请先启动 scripts/mock_ad_agent.py";
        std::intptr_t tmp = static_cast<std::intptr_t>(rawSock);
        closeNativeSocket(tmp);
        return false;
    }

    mSocket = static_cast<std::intptr_t>(rawSock);
    mbConnected = true;
    mSyncedFrames = 0;
    mRecvBuffer.clear();
    return true;
}

void TcpSimBridge::disconnect()
{
    closeNativeSocket(mSocket);
    mbConnected = false;
    mRecvBuffer.clear();
}

bool TcpSimBridge::syncStep(const SimuSnapshot& snapshot, EgoVehicleState& outEgoState)
{
    outEgoState = EgoVehicleState{};
    if (!mbConnected || mSocket < 0)
    {
        return false;
    }

    // 查找 Ego 车辆状态
    const auto& v = snapshot.vehicles;
    std::size_t egoIdx = v.getCount();
    for (std::size_t i = 0; i < v.getCount(); ++i)
    {
        if ((v.signalFlags[i] & 0x08) != 0)
        {
            egoIdx = i;
            break;
        }
    }
    if (egoIdx >= v.getCount())
    {
        return false;
    }

    // 序列化当前感知帧为单行 JSON-Lines
    std::ostringstream oss;
    oss.precision(3);
    oss << std::fixed
        << "{\"step\":" << snapshot.runInfo.stepIndex
        << ",\"time\":" << snapshot.runInfo.simuTimeSec
        << ",\"ego\":{\"x\":" << v.posX[egoIdx]
        << ",\"y\":" << v.posY[egoIdx]
        << ",\"speed\":" << v.speed[egoIdx]
        << ",\"accel\":" << v.accel[egoIdx]
        << ",\"lane\":" << v.laneIds[egoIdx]
        << "},\"lead_gap\":" << snapshot.safety.currentLeadGapM
        << ",\"ttc\":" << snapshot.safety.currentTtcSec
        << ",\"collision\":" << (snapshot.safety.collisionDetected ? "true" : "false")
        << "}\n";
    const std::string payload = oss.str();

#ifdef _WIN32
    const int sent = send(static_cast<SOCKET>(mSocket), payload.data(), static_cast<int>(payload.size()), 0);
#else
    const ssize_t sent = send(static_cast<int>(mSocket), payload.data(), payload.size(), 0);
#endif
    if (sent <= 0)
    {
        mLastError = "TCP 发送感知帧失败，连接已断开";
        disconnect();
        return false;
    }

    // 读取外部规控算法回传的单行 JSON 控制指令
    char chunk[512];
    while (mRecvBuffer.find('\n') == std::string::npos)
    {
#ifdef _WIN32
        const int n = recv(static_cast<SOCKET>(mSocket), chunk, static_cast<int>(sizeof(chunk)), 0);
#else
        const ssize_t n = recv(static_cast<int>(mSocket), chunk, sizeof(chunk), 0);
#endif
        if (n <= 0)
        {
            mLastError = "等待外部规控控制指令超时或连接断开";
            disconnect();
            return false;
        }
        mRecvBuffer.append(chunk, static_cast<std::size_t>(n));
    }

    const std::size_t nlPos = mRecvBuffer.find('\n');
    const std::string replyLine = mRecvBuffer.substr(0, nlPos);
    mRecvBuffer.erase(0, nlPos + 1);

    float cmdAccel = 0.0f;
    if (extractJsonFloatField(replyLine, "accel", cmdAccel))
    {
        outEgoState.isValid = true;
        outEgoState.overrideAccel = true;
        outEgoState.targetAccel = std::clamp(cmdAccel, -9.0f, 4.5f);
        outEgoState.posX = v.posX[egoIdx];
        outEgoState.posY = v.posY[egoIdx];
        outEgoState.posZ = v.posZ[egoIdx];
        outEgoState.headingRad = v.headingRad[egoIdx];
        outEgoState.speed = v.speed[egoIdx];
        ++mSyncedFrames;
        return true;
    }

    return false;
}

bool TcpSimBridge::isConnected() const
{
    return mbConnected;
}

std::uint64_t TcpSimBridge::getSyncedFrameCount() const
{
    return mSyncedFrames;
}

const std::string& TcpSimBridge::getLastError() const
{
    return mLastError;
}

} // namespace ofs
