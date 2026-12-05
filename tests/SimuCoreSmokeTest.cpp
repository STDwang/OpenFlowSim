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
