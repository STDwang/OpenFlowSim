/***********************************************************************
 * OpenFlowSim 核心无头冒烟测试与 1,000 车单步耗时基准
 * 验证：命令队列原子消费、双缓冲快照、空间哈希索引、IDM 跟驰防碰撞与确定性回放
 ***********************************************************************/

#include "SimuEngine.h"
#include <cmath>
#include <cstdlib>
#include <iostream>

#define OFS_CHECK(cond, msg)                                                                                           \
    do                                                                                                                 \
    {                                                                                                                  \
        if (!(cond))                                                                                                   \
        {                                                                                                              \
            std::cerr << "[FAIL] " << (msg) << " (" << __FILE__ << ":" << __LINE__ << ")\n";                           \
            std::exit(1);                                                                                              \
        }                                                                                                              \
    } while (false)

int main()
{
    using namespace ofs;

    // 1. 验证两车同车道跟驰：后车高速逼近低速前车时应触发减速且不发生碰撞
    {
        SimuEngine engine(0.02);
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

    // 1b. P0-1 回归测试：60 km/h 追 45 m 外跨网格静止前车（原 20m 空间哈希 cell 0 看不到 cell 2，会延迟感知致穿模）
    {
        SimuEngine engine(0.02);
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

    // 1c. P0-2 回归测试：无锁三缓冲在读者长期持有旧引用时，写者连续发布 50 帧不得篡改读者槽位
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

    return 0;
}
