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
#include <cerrno>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

#include <algorithm>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <locale>
#include <sstream>

namespace ofs
{

namespace
{

using SteadyClock = std::chrono::steady_clock;
constexpr auto kConnectTimeout = std::chrono::milliseconds(2000);
constexpr auto kStepTimeout = std::chrono::milliseconds(100);
constexpr std::size_t kMaxReplyBytes = 8192;

#ifdef _WIN32
using NativeSocket = SOCKET;
constexpr NativeSocket kInvalidSocket = INVALID_SOCKET;

int lastSocketError()
{
    return WSAGetLastError();
}

bool isWouldBlock(int error)
{
    return error == WSAEWOULDBLOCK || error == WSAEINPROGRESS || error == WSAEALREADY;
}

void closeSocket(NativeSocket socket)
{
    closesocket(socket);
}

bool makeNonBlocking(NativeSocket socket)
{
    u_long enabled = 1;
    return ioctlsocket(socket, FIONBIO, &enabled) == 0;
}

bool ensureWsaStarted()
{
    static const bool initialized = []()
    {
        WSADATA data{};
        return WSAStartup(MAKEWORD(2, 2), &data) == 0;
    }();
    return initialized;
}
#else
using NativeSocket = int;
constexpr NativeSocket kInvalidSocket = -1;

int lastSocketError()
{
    return errno;
}

bool isWouldBlock(int error)
{
    return error == EAGAIN || error == EWOULDBLOCK || error == EINPROGRESS || error == EALREADY;
}

void closeSocket(NativeSocket socket)
{
    close(socket);
}

bool makeNonBlocking(NativeSocket socket)
{
    const int flags = fcntl(socket, F_GETFL, 0);
    return flags >= 0 && fcntl(socket, F_SETFL, flags | O_NONBLOCK) == 0;
}
#endif

std::string socketErrorText(int error)
{
    return "socket error " + std::to_string(error);
}

NativeSocket toNativeSocket(std::intptr_t socket)
{
    return static_cast<NativeSocket>(socket);
}

bool waitForSocket(NativeSocket socket, bool writable, SteadyClock::time_point deadline,
                   std::string& outError)
{
    while (true)
    {
        const auto now = SteadyClock::now();
        if (now >= deadline)
        {
            outError = "TCP operation timed out";
            return false;
        }

        const auto remaining = std::chrono::duration_cast<std::chrono::microseconds>(deadline - now);
        timeval timeout{};
        timeout.tv_sec = static_cast<long>(remaining.count() / 1000000);
        timeout.tv_usec = static_cast<long>(remaining.count() % 1000000);

        fd_set readSet;
        fd_set writeSet;
        FD_ZERO(&readSet);
        FD_ZERO(&writeSet);
        if (writable)
        {
            FD_SET(socket, &writeSet);
        }
        else
        {
            FD_SET(socket, &readSet);
        }

#ifdef _WIN32
        const int ready = select(0, writable ? nullptr : &readSet,
                                 writable ? &writeSet : nullptr, nullptr, &timeout);
#else
        const int ready = select(socket + 1, writable ? nullptr : &readSet,
                                 writable ? &writeSet : nullptr, nullptr, &timeout);
#endif
        if (ready > 0)
        {
            return true;
        }
        if (ready == 0)
        {
            outError = "TCP operation timed out";
            return false;
        }

        const int error = lastSocketError();
#ifdef _WIN32
        if (error == WSAEINTR)
#else
        if (error == EINTR)
#endif
        {
            continue;
        }
        outError = "TCP select failed: " + socketErrorText(error);
        return false;
    }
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

    const std::string portText = clean.substr(colonPos + 1);
    if (portText.empty() || !std::all_of(portText.begin(), portText.end(),
                                         [](unsigned char ch) { return ch >= '0' && ch <= '9'; }))
    {
        return false;
    }

    char* end = nullptr;
    const unsigned long portVal = std::strtoul(portText.c_str(), &end, 10);
    outHost = clean.substr(0, colonPos);
    if (outHost.empty() || end == portText.c_str() || *end != '\0' || portVal == 0 || portVal > 65535)
    {
        return false;
    }
    outPort = static_cast<std::uint16_t>(portVal);
    return true;
}

bool parseControlReply(const std::string& line, std::uint64_t expectedStep,
                       float& outAccel, std::string& outError)
{
    std::size_t pos = 0;
    auto skipWhitespace = [&]()
    {
        while (pos < line.size() && (line[pos] == ' ' || line[pos] == '\t' ||
                                     line[pos] == '\r' || line[pos] == '\n'))
        {
            ++pos;
        }
    };
    auto parseNumber = [&](double& value, std::string& rawValue) -> bool
    {
        skipWhitespace();
        const std::size_t start = pos;
        if (pos < line.size() && line[pos] == '-')
        {
            ++pos;
        }
        if (pos >= line.size())
        {
            return false;
        }
        if (line[pos] == '0')
        {
            ++pos;
        }
        else if (line[pos] >= '1' && line[pos] <= '9')
        {
            while (pos < line.size() && line[pos] >= '0' && line[pos] <= '9')
            {
                ++pos;
            }
        }
        else
        {
            return false;
        }
        if (pos < line.size() && line[pos] == '.')
        {
            ++pos;
            const std::size_t fractionStart = pos;
            while (pos < line.size() && line[pos] >= '0' && line[pos] <= '9')
            {
                ++pos;
            }
            if (fractionStart == pos)
            {
                return false;
            }
        }
        if (pos < line.size() && (line[pos] == 'e' || line[pos] == 'E'))
        {
            ++pos;
            if (pos < line.size() && (line[pos] == '+' || line[pos] == '-'))
            {
                ++pos;
            }
            const std::size_t exponentStart = pos;
            while (pos < line.size() && line[pos] >= '0' && line[pos] <= '9')
            {
                ++pos;
            }
            if (exponentStart == pos)
            {
                return false;
            }
        }
        rawValue = line.substr(start, pos - start);
        const auto result = std::from_chars(rawValue.data(), rawValue.data() + rawValue.size(),
                                            value, std::chars_format::general);
        if (result.ec != std::errc{} || result.ptr != rawValue.data() + rawValue.size() ||
            !std::isfinite(value))
        {
            return false;
        }
        return true;
    };

    skipWhitespace();
    if (pos >= line.size() || line[pos++] != '{')
    {
        outError = "TCP control reply must be a JSON object";
        return false;
    }

    bool hasAccel = false;
    bool hasStep = false;
    bool commaJustSeen = false;
    double accel = 0.0;
    std::uint64_t step = 0;
    while (true)
    {
        skipWhitespace();
        if (pos < line.size() && line[pos] == '}')
        {
            if (commaJustSeen)
            {
                outError = "Trailing comma in TCP control reply";
                return false;
            }
            ++pos;
            break;
        }
        if (pos >= line.size() || line[pos++] != '"')
        {
            outError = "Malformed JSON key in TCP control reply";
            return false;
        }

        const std::size_t keyStart = pos;
        while (pos < line.size() && line[pos] != '"' && line[pos] != '\\')
        {
            ++pos;
        }
        if (pos >= line.size() || line[pos] != '"')
        {
            outError = "Malformed JSON string in TCP control reply";
            return false;
        }
        const std::string key = line.substr(keyStart, pos - keyStart);
        ++pos;
        commaJustSeen = false;
        skipWhitespace();
        if (pos >= line.size() || line[pos++] != ':')
        {
            outError = "Missing colon in TCP control reply";
            return false;
        }

        double value = 0.0;
        std::string rawValue;
        if (!parseNumber(value, rawValue))
        {
            outError = "TCP control values must be finite JSON numbers";
            return false;
        }

        if (key == "accel")
        {
            if (hasAccel)
            {
                outError = "Duplicate accel field in TCP control reply";
                return false;
            }
            accel = value;
            hasAccel = true;
        }
        else if (key == "step")
        {
            if (hasStep)
            {
                outError = "Duplicate step field in TCP control reply";
                return false;
            }
            if (rawValue.find_first_of(".eE-") != std::string::npos)
            {
                outError = "TCP control reply step must be a nonnegative integer";
                return false;
            }
            const auto stepResult = std::from_chars(rawValue.data(), rawValue.data() + rawValue.size(), step);
            if (stepResult.ec != std::errc{} || stepResult.ptr != rawValue.data() + rawValue.size())
            {
                outError = "TCP control reply step is outside the supported range";
                return false;
            }
            hasStep = true;
        }
        else
        {
            outError = "Unsupported field in TCP control reply: " + key;
            return false;
        }

        skipWhitespace();
        if (pos < line.size() && line[pos] == ',')
        {
            ++pos;
            commaJustSeen = true;
            continue;
        }
        if (pos < line.size() && line[pos] == '}')
        {
            ++pos;
            break;
        }
        outError = "Malformed TCP control reply object";
        return false;
    }

    skipWhitespace();
    if (pos != line.size() || !hasAccel)
    {
        outError = "TCP control reply must contain exactly one numeric accel field";
        return false;
    }
    if (hasStep && step != expectedStep)
    {
        outError = "TCP control reply step does not match the request";
        return false;
    }

    outAccel = static_cast<float>(std::clamp(accel, -9.0, 4.5));
    return true;
}

} // namespace

TcpSimBridge::TcpSimBridge()
{
#ifdef _WIN32
    if (!ensureWsaStarted())
    {
        setLastError("Winsock 初始化失败");
    }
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
    setLastError({});

#ifdef _WIN32
    if (!ensureWsaStarted())
    {
        setLastError("Winsock 初始化失败");
        return false;
    }
#endif

    std::string host;
    std::uint16_t port = 0;
    if (!parseHostPort(endpoint, host, port))
    {
        setLastError("无效的 TCP 地址格式，期望 host:port，例如 127.0.0.1:5555");
        return false;
    }

    NativeSocket rawSocket = socket(AF_INET, SOCK_STREAM, 0);
    if (rawSocket == kInvalidSocket)
    {
        setLastError("创建 TCP 套接字失败: " + socketErrorText(lastSocketError()));
        return false;
    }
    if (!makeNonBlocking(rawSocket))
    {
        setLastError("设置 TCP 套接字为非阻塞失败: " + socketErrorText(lastSocketError()));
        closeSocket(rawSocket);
        return false;
    }

    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(port);
    if (inet_pton(AF_INET, host.c_str(), &address.sin_addr) <= 0)
    {
        setLastError("无效的 IPv4 地址: " + host);
        closeSocket(rawSocket);
        return false;
    }

    const int connectResult = ::connect(rawSocket, reinterpret_cast<sockaddr*>(&address), sizeof(address));
    if (connectResult != 0)
    {
        const int error = lastSocketError();
        if (!isWouldBlock(error))
        {
            setLastError("连接外部规控服务失败 (" + host + ":" + std::to_string(port) +
                         "): " + socketErrorText(error));
            closeSocket(rawSocket);
            return false;
        }

        std::string waitError;
        if (!waitForSocket(rawSocket, true, SteadyClock::now() + kConnectTimeout, waitError))
        {
            setLastError("连接外部规控服务超时 (" + host + ":" + std::to_string(port) + ")");
            closeSocket(rawSocket);
            return false;
        }

        int socketError = 0;
#ifdef _WIN32
        int socketErrorLength = sizeof(socketError);
        const int optionResult = getsockopt(rawSocket, SOL_SOCKET, SO_ERROR,
                                             reinterpret_cast<char*>(&socketError), &socketErrorLength);
#else
        socklen_t socketErrorLength = sizeof(socketError);
        const int optionResult = getsockopt(rawSocket, SOL_SOCKET, SO_ERROR,
                                             &socketError, &socketErrorLength);
#endif
        if (optionResult != 0 || socketError != 0)
        {
            const int errorCode = optionResult != 0 ? lastSocketError() : socketError;
            setLastError("连接外部规控服务失败 (" + host + ":" + std::to_string(port) +
                         "): " + socketErrorText(errorCode));
            closeSocket(rawSocket);
            return false;
        }
    }

    mSocket = static_cast<std::intptr_t>(rawSocket);
    mbConnected.store(true, std::memory_order_release);
    mSyncedFrames.store(0, std::memory_order_release);
    mRecvBuffer.clear();
    return true;
}

void TcpSimBridge::disconnect()
{
    const NativeSocket socket = toNativeSocket(mSocket);
    if (socket != kInvalidSocket)
    {
        closeSocket(socket);
        mSocket = -1;
    }
    mbConnected.store(false, std::memory_order_release);
    mRecvBuffer.clear();
}

bool TcpSimBridge::syncStep(const SimuSnapshot& snapshot, EgoVehicleState& outEgoState)
{
    outEgoState = EgoVehicleState{};
    if (!mbConnected.load(std::memory_order_acquire) || mSocket < 0)
    {
        setLastError("TCP 桥接器未连接");
        return false;
    }

    const auto& vehicles = snapshot.vehicles;
    std::size_t egoIndex = vehicles.getCount();
    for (std::size_t i = 0; i < vehicles.getCount(); ++i)
    {
        if ((vehicles.signalFlags[i] & 0x08) != 0)
        {
            egoIndex = i;
            break;
        }
    }
    if (egoIndex >= vehicles.getCount())
    {
        setLastError("当前场景没有 Ego 车辆，TCP 闭环无法继续");
        disconnect();
        return false;
    }

    std::ostringstream stream;
    stream.imbue(std::locale::classic());
    stream.precision(3);
    stream << std::fixed
           << "{\"step\":" << snapshot.runInfo.stepIndex
           << ",\"time\":" << snapshot.runInfo.simuTimeSec
           << ",\"ego\":{\"x\":" << vehicles.posX[egoIndex]
           << ",\"y\":" << vehicles.posY[egoIndex]
           << ",\"speed\":" << vehicles.speed[egoIndex]
           << ",\"accel\":" << vehicles.accel[egoIndex]
           << ",\"lane\":" << vehicles.laneIds[egoIndex]
           << "},\"lead_gap\":" << snapshot.safety.currentLeadGapM
           << ",\"ttc\":" << snapshot.safety.currentTtcSec
           << ",\"collision\":" << (snapshot.safety.collisionDetected ? "true" : "false")
           << "}\n";
    const std::string payload = stream.str();
    const NativeSocket socket = toNativeSocket(mSocket);
    const auto deadline = SteadyClock::now() + kStepTimeout;
    std::string error;
    std::size_t sentBytes = 0;
    while (sentBytes < payload.size())
    {
        if (!waitForSocket(socket, true, deadline, error))
        {
            setLastError("发送 TCP 感知帧失败: " + error);
            disconnect();
            return false;
        }
#ifdef _WIN32
        const int sent = send(socket, payload.data() + sentBytes,
                              static_cast<int>(payload.size() - sentBytes), 0);
#else
        const ssize_t sent = send(socket, payload.data() + sentBytes, payload.size() - sentBytes,
#ifdef MSG_NOSIGNAL
                                  MSG_NOSIGNAL
#else
                                  0
#endif
        );
#endif
        if (sent > 0)
        {
            sentBytes += static_cast<std::size_t>(sent);
            continue;
        }
        const int socketError = lastSocketError();
        if (sent < 0 && isWouldBlock(socketError))
        {
            continue;
        }
        setLastError("发送 TCP 感知帧失败: " + socketErrorText(socketError));
        disconnect();
        return false;
    }

    char chunk[512];
    while (mRecvBuffer.find('\n') == std::string::npos)
    {
        if (mRecvBuffer.size() >= kMaxReplyBytes)
        {
            setLastError("TCP 控制回复超过大小限制");
            disconnect();
            return false;
        }
        if (!waitForSocket(socket, false, deadline, error))
        {
            setLastError("等待 TCP 控制回复失败: " + error);
            disconnect();
            return false;
        }
#ifdef _WIN32
        const int received = recv(socket, chunk, static_cast<int>(sizeof(chunk)), 0);
#else
        const ssize_t received = recv(socket, chunk, sizeof(chunk), 0);
#endif
        if (received > 0)
        {
            mRecvBuffer.append(chunk, static_cast<std::size_t>(received));
            if (mRecvBuffer.size() > kMaxReplyBytes)
            {
                setLastError("TCP 控制回复超过大小限制");
                disconnect();
                return false;
            }
            continue;
        }
        if (received == 0)
        {
            setLastError("外部规控服务关闭了 TCP 连接");
            disconnect();
            return false;
        }
        const int socketError = lastSocketError();
        if (isWouldBlock(socketError))
        {
            continue;
        }
        setLastError("读取 TCP 控制回复失败: " + socketErrorText(socketError));
        disconnect();
        return false;
    }

    const std::size_t newline = mRecvBuffer.find('\n');
    std::string replyLine = mRecvBuffer.substr(0, newline);
    mRecvBuffer.erase(0, newline + 1);
    if (!mRecvBuffer.empty())
    {
        setLastError("TCP 控制通道收到多余或乱序数据");
        disconnect();
        return false;
    }
    if (!replyLine.empty() && replyLine.back() == '\r')
    {
        replyLine.pop_back();
    }

    float commandAccel = 0.0f;
    if (!parseControlReply(replyLine, snapshot.runInfo.stepIndex, commandAccel, error))
    {
        setLastError("无效的 TCP 控制回复: " + error);
        disconnect();
        return false;
    }

    outEgoState.isValid = true;
    outEgoState.overrideAccel = true;
    outEgoState.targetAccel = commandAccel;
    outEgoState.posX = vehicles.posX[egoIndex];
    outEgoState.posY = vehicles.posY[egoIndex];
    outEgoState.posZ = vehicles.posZ[egoIndex];
    outEgoState.headingRad = vehicles.headingRad[egoIndex];
    outEgoState.speed = vehicles.speed[egoIndex];
    mSyncedFrames.fetch_add(1, std::memory_order_acq_rel);
    return true;
}

bool TcpSimBridge::isConnected() const
{
    return mbConnected.load(std::memory_order_acquire);
}

std::uint64_t TcpSimBridge::getSyncedFrameCount() const
{
    return mSyncedFrames.load(std::memory_order_acquire);
}

std::string TcpSimBridge::getLastError() const
{
    std::lock_guard<std::mutex> lock(mErrorMutex);
    return mLastError;
}

void TcpSimBridge::setLastError(const std::string& error)
{
    std::lock_guard<std::mutex> lock(mErrorMutex);
    mLastError = error;
}

} // namespace ofs
