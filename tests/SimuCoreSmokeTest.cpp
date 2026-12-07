/***********************************************************************
 * OpenFlowSim 核心无头冒烟测试与 1,000 车单步耗时基准
 * 验证：命令队列原子消费、双缓冲快照、空间哈希索引、IDM 跟驰防碰撞与确定性回放
 ***********************************************************************/

#include "EsminiBridge.h"
#include "OpenScenarioExporter.h"
#include "OpenScenarioLoader.h"
#include "SimuEngine.h"
#include "VehicleGeometry.h"
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <thread>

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

class FailOnSecondSyncBridge final : public ofs::ISimBridge
{
public:
    const char* getBridgeName() const override { return "FailOnSecondSyncBridge"; }
    bool connect(const std::string&) override { return true; }
    void disconnect() override {}

    bool syncStep(const ofs::SimuSnapshot&, ofs::EgoVehicleState&) override
    {
        ++mCalls;
        if (mCalls == 2)
        {
            mLastError = "mock bridge timeout";
            return false;
        }
        ++mSyncedFrames;
        return true;
    }

    std::string getLastError() const override { return mLastError; }
    std::uint64_t getSyncedFrameCount() const override { return mSyncedFrames; }

private:
    std::uint64_t mCalls = 0;
    std::uint64_t mSyncedFrames = 0;
    std::string mLastError;
};

}

int main()
{
    using namespace ofs;

    // OBB SAT must detect rotated overlap and reject axis-projection false positives.
    {
        const float diagonalHeading = std::acos(-1.0f) * 0.25f;
        const OrientedBox2D ego{0.0f, 0.0f, 0.0f, 2.0f, 1.0f};
        const OrientedBox2D rotatedOverlap{0.0f, 2.2f, diagonalHeading, 2.0f, 1.0f};
        const OrientedBox2D rotatedSeparate{3.95f, 1.99f, diagonalHeading, 2.0f, 1.0f};

        OFS_CHECK(orientedBoxesOverlap(ego, rotatedOverlap),
                  "不同朝向且实际重叠的车辆应触发 OBB 碰撞");
        OFS_CHECK(!orientedBoxesOverlap(ego, rotatedSeparate),
                  "仅轴向投影重叠但 OBB 实际分离时不应误报碰撞");
        OFS_CHECK(std::abs(projectedSpeed(10.0f, std::acos(-1.0f) * 0.5f, 1.0f, 0.0f)) < 1e-5f,
                  "横向行驶车辆不应被当作具有相同大小的纵向速度");
    }

    // 1. 验证两车同车道跟驰：后车高速逼近低速前车时应触发减速且不发生碰撞（关闭换道测纯跟驰）
    {
        SimuEngine engine(0.02);
        engine.setLaneChangeEnabled(false);
        SimuCommand leadCar{SimuCommandType::SpawnVehicle, 1, -1, 30.0f, 0.0f, 5.0f};
        SimuCommand egoCar{SimuCommandType::SpawnVehicle, 1, -1, 10.0f, 0.0f, 16.0f};
        engine.enqueueCommand(leadCar);
        engine.enqueueCommand(egoCar);

        for (int step = 0; step < 150; ++step)
        {
            engine.stepOnce();
            const SimuSnapshot& snap = engine.getLatestSnapshot();
            OFS_CHECK(snap.vehicles.getCount() == 2, "车辆数量异常");
            const float gap = snap.vehicles.posX[0] - snap.vehicles.posX[1];
            OFS_CHECK(gap > 4.5f, "车辆发生穿模碰撞");
        }
        std::cout << "[PASS] IDM 跟驰安全间距测试通过\n";
    }

    // 1b. P0-1 回归测试：60 km/h 追 45 m 外跨网格静止前车（关闭换道测纯纵向感知）
    {
        SimuEngine engine(0.02);
        engine.setLaneChangeEnabled(false);
        // 静止前车停在 x=45.0 (cell 2)，后车在 x=0.0 (cell 0) 以 16.67 m/s (60 km/h) 驶近
        engine.enqueueCommand(SimuCommand{SimuCommandType::SpawnVehicle, 1, -1, 45.0f, -3.5f, 0.0f});
        engine.enqueueCommand(SimuCommand{SimuCommandType::SpawnVehicle, 1, -1, 0.0f, -3.5f, 16.67f});

        float minNetGap = 1e6f;
        for (int step = 0; step < 300; ++step)
        {
            engine.stepOnce();
            const SimuSnapshot& snap = engine.getLatestSnapshot();
            const float centerDx = snap.vehicles.posX[0] - snap.vehicles.posX[1];
            const float netGap = centerDx - 4.5f;
            if (netGap < minNetGap)
            {
                minNetGap = netGap;
            }
            OFS_CHECK(netGap > 1.5f, "60 km/h 追跨网格静止前车发生穿模或过近");
        }
        std::cout << "[PASS] 跨网格远距静止前车防穿模回归测试通过 (minNetGap=" << minNetGap << " m)\n";
    }

    // 1c. 碰撞事件按接触边沿计数，而不是把持续重叠的每帧重复计为新碰撞
    {
        SimuEngine engine(0.02);
        engine.setLaneChangeEnabled(false);
        engine.enqueueCommand(SimuCommand{SimuCommandType::SpawnVehicle, 1, -1, 10.0f, -3.5f, 0.0f, true, 0});
        engine.enqueueCommand(SimuCommand{SimuCommandType::SpawnVehicle, 1, -1, 12.0f, -3.5f, 0.0f, false, 0});

        for (int step = 0; step < 10; ++step)
        {
            engine.stepOnce();
        }
        const auto& collisionSnap = engine.getLatestSnapshot();
        OFS_CHECK(collisionSnap.safety.collisionDetected, "重叠车辆应触发碰撞标记");
        OFS_CHECK(collisionSnap.safety.collisionCount == 1, "持续碰撞只能计为一个碰撞事件");
        OFS_CHECK(collisionSnap.safety.currentStatus == CurrentSafetyStatus::Collision,
                  "当前帧发生碰撞时安全状态应为 COLLISION");
        std::cout << "[PASS] 持续接触碰撞事件计数测试通过\n";
    }

    // 静止近距时 TTC 因无闭合速度不可用，安全状态仍须由净距规则给出 CAUTION。
    {
        SimuEngine engine(0.02);
        engine.setLaneChangeEnabled(false);
        engine.enqueueCommand(SimuCommand{SimuCommandType::SpawnVehicle, 1, -1, 0.0f, -3.5f, 0.0f, true, 0});
        engine.enqueueCommand(SimuCommand{SimuCommandType::SpawnVehicle, 1, -1, 6.5f, -3.5f, 0.0f, false, 0});
        engine.stepOnce();

        const SafetyMetrics& safety = engine.getLatestSnapshot().safety;
        OFS_CHECK(safety.currentTtcSec == kSafetyTtcUnavailableSec,
                  "无闭合速度时 TTC 应标记为不可用");
        OFS_CHECK(safety.currentLeadGapM < safety.currentRequiredGapM,
                  "静止近距场景应低于参考安全净距");
        OFS_CHECK(safety.currentStatus == CurrentSafetyStatus::CloseGap,
                  "静止近距不能因 TTC 不可用而显示 PASS");
        OFS_CHECK(!safety.collisionDetected, "未发生几何重叠时不应误报碰撞");
        std::cout << "[PASS] 静止近距安全状态回归测试通过\n";
    }

    // 高闭合速度场景应由 TTC 高危状态优先于普通净距提示。
    {
        SimuEngine engine(0.02);
        engine.setLaneChangeEnabled(false);
        engine.enqueueCommand(SimuCommand{SimuCommandType::SpawnVehicle, 1, -1, 0.0f, -3.5f, 20.0f, true, 0});
        engine.enqueueCommand(SimuCommand{SimuCommandType::SpawnVehicle, 1, -1, 35.0f, -3.5f, 0.0f, false, 0});
        engine.stepOnce();

        const SafetyMetrics& safety = engine.getLatestSnapshot().safety;
        OFS_CHECK(safety.currentTtcSec < kSafetyWarningTtcSec,
                  "高速逼近时应得到小于警戒阈值的 TTC");
        OFS_CHECK(safety.currentStatus == CurrentSafetyStatus::Warning,
                  "TTC 高危状态应优先于普通净距提示");
    }

    // 1d. P0-2 回归测试：无锁三缓冲在读者长期持有旧引用时，写者连续发布 50 帧不得篡改读者槽位
    {
        TripleBuffer<SimuSnapshot> tb;
        {
            SimuSnapshot& w = tb.getWriteBuffer();
            w.runInfo.stepIndex = 1;
            w.vehicles.posX = {10.0f, 20.0f};
            tb.publish();
        }
        const SimuSnapshot& heldRef = tb.getReadBuffer();
        OFS_CHECK(heldRef.runInfo.stepIndex == 1 && heldRef.vehicles.posX.size() == 2, "三缓冲首帧读取异常");

        // 写者连续高频覆盖发布 50 帧并改变 vector 容量
        for (std::uint64_t step = 2; step <= 51; ++step)
        {
            SimuSnapshot& w = tb.getWriteBuffer();
            w.runInfo.stepIndex = step;
            w.vehicles.posX.assign(static_cast<std::size_t>(step), static_cast<float>(step));
            tb.publish();
        }

        // 读者此前持有的引用必须毫发无损
        OFS_CHECK(heldRef.runInfo.stepIndex == 1 && heldRef.vehicles.posX.size() == 2 && heldRef.vehicles.posX[0] == 10.0f,
                  "三缓冲写者篡改了读者正在引用的槽位");

        // 读者下一帧刷新应立刻拿到最新的第 51 帧
        const SimuSnapshot& latestRef = tb.getReadBuffer();
        OFS_CHECK(latestRef.runInfo.stepIndex == 51 && latestRef.vehicles.posX.size() == 51, "三缓冲未拿到最新发布的帧");
        std::cout << "[PASS] 无锁三缓冲抗写者套圈并发安全测试通过\n";
    }

    // 2. 验证确定性回放：相同初始命令流运行 100 步，结果必须逐 bit 一致
    {
        SimuEngine engineA(0.02);
        SimuEngine engineB(0.02);
        for (int i = 0; i < 20; ++i)
        {
            SimuCommand cmd{SimuCommandType::SpawnVehicle, 1, -1, static_cast<float>(i * 15), 0.0f, 12.0f};
            engineA.enqueueCommand(cmd);
            engineB.enqueueCommand(cmd);
        }
        for (int step = 0; step < 100; ++step)
        {
            engineA.stepOnce();
            engineB.stepOnce();
        }
        const auto& snapA = engineA.getLatestSnapshot();
        const auto& snapB = engineB.getLatestSnapshot();
        OFS_CHECK(snapA.vehicles.getCount() == snapB.vehicles.getCount(), "确定性回放车辆数不一致");
        for (std::size_t i = 0; i < snapA.vehicles.getCount(); ++i)
        {
            OFS_CHECK(snapA.vehicles.posX[i] == snapB.vehicles.posX[i], "确定性回放位置不一致");
            OFS_CHECK(snapA.vehicles.speed[i] == snapB.vehicles.speed[i], "确定性回放速度不一致");
        }
        std::cout << "[PASS] 确定性回放一致测试通过\n";
    }

    // 3. 1,000 车无头单步耗时快速基准
    {
        SimuEngine benchEngine(0.02);
        for (int i = 0; i < 1000; ++i)
        {
            const int lane = -(i % 4 + 1);
            const float x = static_cast<float>((i / 4) * 14);
            benchEngine.enqueueCommand(SimuCommand{SimuCommandType::SpawnVehicle, 1, lane, x, static_cast<float>(lane * 3.5f), 14.0f});
        }
        double totalMs = 0.0;
        constexpr int kBenchSteps = 50;
        for (int step = 0; step < kBenchSteps; ++step)
        {
            benchEngine.stepOnce();
            totalMs += benchEngine.getLatestSnapshot().runInfo.lastStepCostMs;
        }
        std::cout << "[BENCH] 1,000 车平均单步耗时: " << (totalMs / kBenchSteps) << " ms (50Hz 预算: 20.0 ms)\n";
    }

    // 4. M2 回归测试：ASAM OpenDRIVE (.xodr) 弯道解析、Frenet 航向映射与 3D 路面网格提取
    {
        std::string xodrPath;
        for (const char* p : {"assets/maps/curved_highway.xodr",
                              "../assets/maps/curved_highway.xodr",
                              "../../assets/maps/curved_highway.xodr",
                              "../../../assets/maps/curved_highway.xodr"})
        {
            if (std::filesystem::exists(p))
            {
                xodrPath = p;
                break;
            }
        }
        OFS_CHECK(!xodrPath.empty(), "未找到样例路网 assets/maps/curved_highway.xodr");

        SimuEngine engine(0.02);
        std::string err;
        OFS_CHECK(engine.loadRoadNetwork(xodrPath, err), "OpenDRIVE 样例路网加载失败");
        RoadPose straightPose{};
        RoadPose curvePose{};
        OFS_CHECK(engine.getRoadNetwork().evalLanePose(1, -2, 100.0f, 0.0f, straightPose), "直道段位姿查询失败");
        OFS_CHECK(engine.getRoadNetwork().evalLanePose(1, -2, 390.0f, 0.0f, curvePose), "弯道段位姿查询失败");
        OFS_CHECK(std::abs(straightPose.headingRad) < 0.02f, "直道段航向角应接近 0");
        OFS_CHECK(curvePose.headingRad > 0.20f, "圆弧左弯段航向角应显著为正");

        const RoadMeshData mesh = engine.getRoadNetwork().buildRenderMesh(0.3);
        OFS_CHECK(!mesh.surfaceIndices.empty() && !mesh.markingIndices.empty(), "OpenDRIVE 路面或标线网格为空");
        std::cout << "[PASS] OpenDRIVE 弯道解析与 3D 网格提取测试通过 (curveHdg=" << curvePose.headingRad
                  << " rad, surfaceTris=" << (mesh.surfaceIndices.size() / 3) << ")\n";
    }

    // 5. M2 回归测试：MOBIL 多车道换道超车且全程零穿模
    {
        SimuEngine engine(0.02);
        engine.setLaneChangeEnabled(true);
        // 车道 -2 上有一辆慢车 (x=45m, v=4m/s)，后方高速车 (x=15m, v=16m/s) 应自动变道至相邻空闲车道
        engine.enqueueCommand(SimuCommand{SimuCommandType::SpawnVehicle, 1, -2, 45.0f, -7.0f, 4.0f, false, 0});
        engine.enqueueCommand(SimuCommand{SimuCommandType::SpawnVehicle, 1, -2, 15.0f, -7.0f, 16.0f, false, 0});

        bool changedLane = false;
        for (int step = 0; step < 250; ++step)
        {
            engine.stepOnce();
            const auto& v = engine.getLatestSnapshot().vehicles;
            if (v.laneIds[1] != -2)
            {
                changedLane = true;
            }
            if (v.laneIds[0] == v.laneIds[1])
            {
                const float netGap = std::abs(v.laneS[0] - v.laneS[1]) - 4.5f;
                OFS_CHECK(netGap > 1.5f, "MOBIL 多车道测试发生同车道穿模");
            }
        }
        OFS_CHECK(changedLane, "高速后车受慢车阻挡且旁道空闲时应触发 MOBIL 自动换道");
        std::cout << "[PASS] MOBIL 多车道自动换道与零穿模测试通过\n";
    }

    // 6. M3 回归测试：ASAM OpenSCENARIO (.xosc) 导出 + EsminiBridge 闭环同步验证
    {
        SimuEngine engine(0.02);
        engine.enqueueCommand(SimuCommand{SimuCommandType::SpawnVehicle, 1, -2, 100.0f, -7.0f, 15.0f, true, 0});
        engine.enqueueCommand(SimuCommand{SimuCommandType::SpawnVehicle, 1, -1, 118.0f, -3.5f, 12.0f, false, 0});
        engine.enqueueCommand(SimuCommand{SimuCommandType::SpawnVehicle, 1, -3, 130.0f, -10.5f, 13.5f, false, 0});

        EsminiBridge bridge;
        const std::string logPath = "build/test_outputs/esmini_sync_test.jsonl";
        OFS_CHECK(bridge.connect("jsonl://" + logPath), "EsminiBridge JSONL 连接失败");
        engine.setSimBridge(&bridge);

        for (int step = 0; step < 10; ++step)
        {
            engine.stepOnce();
        }
        engine.setSimBridge(nullptr);
        bridge.disconnect();

        OFS_CHECK(bridge.getSyncedFrameCount() == 11, "EsminiBridge 应统计连接握手帧与 10 个仿真步");
        OFS_CHECK(std::filesystem::exists(logPath) && std::filesystem::file_size(logPath) > 100, "JSONL 联调日志未生成");

        const std::string xoscPath = "build/test_outputs/test_cutin.xosc";
        OpenScenarioExportOptions opts{};
        opts.xodrFilePath = "assets/maps/curved_highway.xodr";
        std::string exportErr;
        OFS_CHECK(OpenScenarioExporter::exportSnapshotToXosc(engine.getLatestSnapshot(), xoscPath, opts, exportErr),
                  "OpenSCENARIO (.xosc) 导出失败");

        std::ifstream ifs(xoscPath);
        std::string xmlContent((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
        OFS_CHECK(xmlContent.find("<OpenSCENARIO>") != std::string::npos, "导出的 .xosc 缺少根节点");
        OFS_CHECK(xmlContent.find("CutInLaneChange") != std::string::npos, "导出的 .xosc 缺少 Cut-in 事件节点");
        std::cout << "[PASS] OpenSCENARIO (.xosc) 导出与 EsminiBridge 闭环同步测试通过\n";
    }

    // 7. M3 性能阶梯压测：5,000 车与 10,000 车平均单步耗时 (50Hz 预算 = 20.0 ms)
    for (int vehicleCount : {5000, 10000})
    {
        SimuEngine benchEngine(0.02);
        for (int i = 0; i < vehicleCount; ++i)
        {
            const int lane = -(i % 4 + 1);
            const float s = static_cast<float>((i / 4) * 33);
            benchEngine.enqueueCommand(SimuCommand{SimuCommandType::SpawnVehicle, 1, lane, s, static_cast<float>(lane * 3.5f), 13.5f, false, 0});
        }
        double totalMs = 0.0;
        constexpr int kSteps = 20;
        for (int step = 0; step < kSteps; ++step)
        {
            benchEngine.stepOnce();
            totalMs += benchEngine.getLatestSnapshot().runInfo.lastStepCostMs;
        }
        const double avgMs = totalMs / kSteps;
        OFS_CHECK(avgMs < 20.0, "高密度车流压测超过 50Hz 单步 20ms 预算");
        std::cout << "[BENCH] " << vehicleCount << " 车平均单步耗时: " << avgMs << " ms (50Hz 预算: 20.0 ms)\n";
    }

    // 8. 生产级 OpenSCENARIO (.xosc) + 真实复杂 OpenDRIVE (e6mini.xodr) 加载与 TTC/碰撞安全评测回归
    if (std::filesystem::exists("assets/scenarios/e6_cut_in.xosc") &&
        std::filesystem::exists("assets/maps/e6mini.xodr"))
    {
        ScenarioDefinition scenario{};
        std::string loadErr;
        OFS_CHECK(OpenScenarioLoader::loadFromXosc("assets/scenarios/e6_cut_in.xosc", scenario, loadErr),
                  "解析 e6_cut_in.xosc 失败");
        OFS_CHECK(scenario.entities.size() == 4, "e6_cut_in.xosc 实体数量应为 4");
        OFS_CHECK(scenario.events.size() == 2, "e6_cut_in.xosc 动态事件数量应为 2");

        SimuEngine scEngine(0.02);
        OFS_CHECK(scEngine.loadRoadNetwork(scenario.xodrFilePath, loadErr), "加载 e6mini.xodr 失败");

        float minX = 0.0f, maxX = 0.0f, minY = 0.0f, maxY = 0.0f;
        OFS_CHECK(scEngine.getRoadNetwork().getNetworkBounds(minX, maxX, minY, maxY), "e6mini.xodr 包围盒查询失败");
        OFS_CHECK((maxY - minY) > 1000.0f, "e6mini.xodr 纵向跨度应超过 1000 米");

        scEngine.loadScenario(scenario);
        for (int step = 0; step < 300; ++step)
        {
            scEngine.stepOnce();
        }
        const auto& snap = scEngine.getLatestSnapshot();
        OFS_CHECK(snap.safety.hasEgo, "安全评测未检测到 Ego 自车");
        OFS_CHECK(!snap.safety.collisionDetected, "E6 Cut-in 场景中内置 IDM 不应发生碰撞");
        OFS_CHECK(snap.safety.minTtcSec < 99.0f, "E6 Cut-in 场景应监测到有效近距 TTC");
        std::cout << "[PASS] OpenSCENARIO (.xosc) 加载执行 + e6mini.xodr + TTC 安全评测通过 "
                  << "(minTTC=" << snap.safety.minTtcSec << "s, minGap=" << snap.safety.minLeadGapM
                  << "m, maxDecel=" << snap.safety.maxDecelMps2 << "m/s2)\n";
    }

    // 桥接同步失败必须 fail-closed；显式解除桥接后才能恢复，且异常退出线程可被正常 join。
    {
        SimuEngine engine(0.02);
        engine.enqueueCommand(SimuCommand{SimuCommandType::SpawnVehicle, 1, -1, 0.0f, -3.5f, 10.0f, true, 0});
        engine.stepOnce();
        FailOnSecondSyncBridge bridge;
        OFS_CHECK(engine.setSimBridge(&bridge), "stopped engine should accept a bridge");
        OFS_CHECK(!engine.isBridgeFaulted(), "bridge attach handshake should succeed");

        engine.startSimu();
        for (int attempt = 0; attempt < 1000 && engine.isRunning(); ++attempt)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        OFS_CHECK(!engine.isRunning(), "bridge failure should stop the simulation thread");
        OFS_CHECK(engine.isBridgeFaulted(), "bridge failure state should remain latched");
        OFS_CHECK(engine.getLatestSnapshot().bridge.state == SimBridgeState::Faulted,
                  "published bridge status should report the fault");
        OFS_CHECK(engine.getLatestSnapshot().bridge.lastError == "mock bridge timeout",
                  "published bridge status should expose the failure reason");
        const std::uint64_t failedStep = engine.getLatestSnapshot().runInfo.stepIndex;
        engine.stepOnce();
        OFS_CHECK(engine.getLatestSnapshot().runInfo.stepIndex == failedStep,
                  "faulted engine must not advance through a manual step");

        engine.stopSimu();
        OFS_CHECK(engine.setSimBridge(nullptr), "explicit bridge removal should clear the fault");
        OFS_CHECK(!engine.isBridgeFaulted(), "explicit bridge removal should allow recovery");
        engine.stepOnce();
        OFS_CHECK(engine.getLatestSnapshot().runInfo.stepIndex == failedStep + 1,
                  "simulation should resume after explicitly switching away from the bridge");

        const std::uint64_t beforeRestart = engine.getLatestSnapshot().runInfo.stepIndex;
        engine.startSimu();
        std::this_thread::sleep_for(std::chrono::milliseconds(45));
        engine.stopSimu();
        OFS_CHECK(engine.getLatestSnapshot().runInfo.stepIndex > beforeRestart,
                  "simulation thread should be restartable after fault recovery");
        std::cout << "[PASS] Co-Sim fail-closed pause and explicit recovery test passed\n";
    }

    return 0;
}
