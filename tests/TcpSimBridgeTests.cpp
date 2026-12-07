#include "TcpSimBridge.h"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

#include <chrono>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>

#ifdef _WIN32
using NativeSocket = SOCKET;
constexpr NativeSocket kInvalidSocket = INVALID_SOCKET;
void closeSocket(NativeSocket socket) { closesocket(socket); }
#else
using NativeSocket = int;
constexpr NativeSocket kInvalidSocket = -1;
void closeSocket(NativeSocket socket) { close(socket); }
#endif

#define OFS_CHECK(cond, msg)                                                                                           \
    do                                                                                                                 \
    {                                                                                                                  \
        if (!(cond))                                                                                                   \
        {                                                                                                              \
            std::cerr << "[FAIL] " << (msg) << " (" << __FILE__ << ":" << __LINE__ << ")\n";                           \
            std::exit(1);                                                                                              \
        }                                                                                                              \
    } while (false)

namespace
{

class MockTcpServer
{
public:
    MockTcpServer()
    {
        mListener = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
        OFS_CHECK(mListener != kInvalidSocket, "mock server socket creation failed");

        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        address.sin_port = 0;
        OFS_CHECK(bind(mListener, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0,
                  "mock server bind failed");
        OFS_CHECK(listen(mListener, 1) == 0, "mock server listen failed");

#ifdef _WIN32
        int addressLength = sizeof(address);
#else
        socklen_t addressLength = sizeof(address);
#endif
        OFS_CHECK(getsockname(mListener, reinterpret_cast<sockaddr*>(&address), &addressLength) == 0,
                  "mock server getsockname failed");
        mPort = ntohs(address.sin_port);
    }

    ~MockTcpServer()
    {
        if (mThread.joinable())
        {
            mThread.join();
        }
        if (mListener != kInvalidSocket)
        {
            closeSocket(mListener);
        }
    }

    std::string endpoint() const
    {
        return "127.0.0.1:" + std::to_string(mPort);
    }

    void start(std::string response, std::chrono::milliseconds delay = std::chrono::milliseconds(0),
               bool splitResponse = false)
    {
        mThread = std::thread([this, response = std::move(response), delay, splitResponse]()
        {
            fd_set listenerSet;
            FD_ZERO(&listenerSet);
            FD_SET(mListener, &listenerSet);
            timeval acceptTimeout{};
            acceptTimeout.tv_sec = 2;
#ifdef _WIN32
            const int ready = select(0, &listenerSet, nullptr, nullptr, &acceptTimeout);
#else
            const int ready = select(mListener + 1, &listenerSet, nullptr, nullptr, &acceptTimeout);
#endif
            if (ready <= 0)
            {
                closeSocket(mListener);
                mListener = kInvalidSocket;
                return;
            }

            NativeSocket client = accept(mListener, nullptr, nullptr);
            closeSocket(mListener);
            mListener = kInvalidSocket;
            if (client == kInvalidSocket)
            {
                return;
            }

            std::string request;
            while (request.find('\n') == std::string::npos && request.size() < 8192)
            {
                fd_set clientSet;
                FD_ZERO(&clientSet);
                FD_SET(client, &clientSet);
                timeval readTimeout{};
                readTimeout.tv_sec = 2;
#ifdef _WIN32
                const int readable = select(0, &clientSet, nullptr, nullptr, &readTimeout);
#else
                const int readable = select(client + 1, &clientSet, nullptr, nullptr, &readTimeout);
#endif
                if (readable <= 0)
                {
                    break;
                }
                char buffer[512];
#ifdef _WIN32
                const int received = recv(client, buffer, sizeof(buffer), 0);
#else
                const ssize_t received = recv(client, buffer, sizeof(buffer), 0);
#endif
                if (received <= 0)
                {
                    break;
                }
                request.append(buffer, static_cast<std::size_t>(received));
            }

            if (request.find('\n') != std::string::npos)
            {
                std::this_thread::sleep_for(delay);
                std::size_t sent = 0;
                const std::size_t splitAt = splitResponse ? response.size() / 2 : response.size();
                while (sent < response.size())
                {
                    std::size_t limit = response.size();
                    if (splitResponse && sent < splitAt)
                    {
                        limit = splitAt;
                    }
#ifdef _WIN32
                    const int count = send(client, response.data() + sent,
                                           static_cast<int>(limit - sent), 0);
#else
                    const ssize_t count = send(client, response.data() + sent, limit - sent, 0);
#endif
                    if (count <= 0)
                    {
                        break;
                    }
                    sent += static_cast<std::size_t>(count);
                    if (splitResponse && sent == splitAt)
                    {
                        std::this_thread::sleep_for(std::chrono::milliseconds(2));
                    }
                }
            }
            closeSocket(client);
        });
    }

private:
    NativeSocket mListener = kInvalidSocket;
    std::uint16_t mPort = 0;
    std::thread mThread;
};

ofs::SimuSnapshot makeEgoSnapshot(std::uint64_t step)
{
    ofs::SimuSnapshot snapshot;
    snapshot.runInfo.stepIndex = step;
    snapshot.vehicles.vehiIds = {1};
    snapshot.vehicles.roadIds = {1};
    snapshot.vehicles.laneIds = {-1};
    snapshot.vehicles.posX = {12.0f};
    snapshot.vehicles.posY = {-3.5f};
    snapshot.vehicles.posZ = {0.0f};
    snapshot.vehicles.headingRad = {0.0f};
    snapshot.vehicles.speed = {15.0f};
    snapshot.vehicles.accel = {0.0f};
    snapshot.vehicles.signalFlags = {0x08};
    return snapshot;
}

}

int main()
{
#ifdef _WIN32
    WSADATA data{};
    OFS_CHECK(WSAStartup(MAKEWORD(2, 2), &data) == 0, "test Winsock startup failed");
#endif

    ofs::TcpSimBridge bridge;
    OFS_CHECK(!bridge.connect("127.0.0.1:5555oops"), "endpoint parser must reject trailing junk");
    OFS_CHECK(!bridge.getLastError().empty(), "endpoint error should be exposed");

    const ofs::SimuSnapshot snapshot = makeEgoSnapshot(42);
    ofs::EgoVehicleState ego{};
    {
        MockTcpServer server;
        server.start("{\"step\":42,\"accel\":-12.0}\n", std::chrono::milliseconds(0), true);
        OFS_CHECK(bridge.connect(server.endpoint()), "loopback TCP connect failed");
        OFS_CHECK(bridge.syncStep(snapshot, ego), "split valid JSONL response should synchronize");
        OFS_CHECK(ego.isValid && ego.overrideAccel, "valid response must provide an accel override");
        OFS_CHECK(ego.targetAccel == -9.0f, "accel command should be clamped to the supported range");
        OFS_CHECK(bridge.getSyncedFrameCount() == 1, "successful sync frame count mismatch");
    }

    {
        MockTcpServer server;
        server.start("{\"step\":41,\"accel\":-2.0}\n");
        OFS_CHECK(bridge.connect(server.endpoint()), "loopback TCP connect failed for invalid reply test");
        OFS_CHECK(!bridge.syncStep(snapshot, ego), "mismatched step reply must fail closed");
        OFS_CHECK(!bridge.isConnected(), "protocol error must close the TCP connection");
        OFS_CHECK(bridge.getLastError().find("does not match") != std::string::npos,
                  "mismatched step should provide a diagnostic");
    }

    {
        MockTcpServer server;
        server.start("{\"accel\":true}\n");
        OFS_CHECK(bridge.connect(server.endpoint()), "loopback TCP connect failed for malformed reply test");
        OFS_CHECK(!bridge.syncStep(snapshot, ego), "non-numeric control value must fail closed");
        OFS_CHECK(!bridge.isConnected(), "malformed reply must close the TCP connection");
        OFS_CHECK(bridge.getLastError().find("TCP control values") != std::string::npos,
                  "malformed reply should provide a diagnostic");
    }

    {
        MockTcpServer server;
        server.start({}, std::chrono::milliseconds(250));
        OFS_CHECK(bridge.connect(server.endpoint()), "loopback TCP connect failed for timeout test");
        const auto started = std::chrono::steady_clock::now();
        OFS_CHECK(!bridge.syncStep(snapshot, ego), "missing control reply must time out");
        const auto elapsed = std::chrono::steady_clock::now() - started;
        OFS_CHECK(elapsed < std::chrono::seconds(1), "TCP step timeout must remain bounded");
        OFS_CHECK(!bridge.isConnected(), "timeout must close the TCP connection");
        OFS_CHECK(bridge.getLastError().find("timed out") != std::string::npos,
                  "timeout should provide a diagnostic");
    }

#ifdef _WIN32
    WSACleanup();
#endif
    std::cout << "[PASS] TCP bridge bounded I/O, partial replies, protocol validation, and timeout tests passed\n";
    return 0;
}
