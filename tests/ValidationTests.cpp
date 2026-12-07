#include "RunArtifacts.h"

#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <sstream>
#include <string>

#define OFS_TEST_CHECK(condition, message) \
    do                                      \
    {                                       \
        if (!(condition))                   \
        {                                   \
            std::cerr << "[FAIL] " << message << '\n'; \
            return 1;                       \
        }                                   \
    } while (false)

int main()
{
    using namespace ofs;

    SafetyMetrics metrics{};
    metrics.hasEgo = true;
    metrics.collisionCount = 0;
    metrics.minTtcSec = 2.5f;
    metrics.maxDecelMps2 = 4.0f;
    metrics.maxJerkMps3 = 7.0f;

    OFS_TEST_CHECK(evaluateSafetyCriteria(metrics, {}).verdict == RunVerdict::Unassessed,
                   "缺少显式阈值时应为 UNASSESSED");

    SafetyThresholds passThresholds{};
    passThresholds.maxCollisions = 0;
    passThresholds.minTtcSec = 2.5;
    passThresholds.maxDecelMps2 = 4.0;
    passThresholds.maxJerkMps3 = 7.0;
    OFS_TEST_CHECK(evaluateSafetyCriteria(metrics, passThresholds).verdict == RunVerdict::Pass,
                   "阈值边界相等时应判为 PASS");

    SafetyThresholds failThresholds{};
    failThresholds.maxCollisions = 0;
    failThresholds.minTtcSec = 3.0;
    OFS_TEST_CHECK(evaluateSafetyCriteria(metrics, failThresholds).verdict == RunVerdict::Fail,
                   "任一有效阈值失败时应判为 FAIL");

    SafetyMetrics noEgo{};
    OFS_TEST_CHECK(evaluateSafetyCriteria(noEgo, passThresholds).verdict == RunVerdict::Inconclusive,
                   "缺失 Ego 时应判为 INCONCLUSIVE");

    SafetyMetrics noTtc = metrics;
    noTtc.minTtcSec = 99.9f;
    SafetyThresholds ttcThreshold{};
    ttcThreshold.minTtcSec = 1.0;
    OFS_TEST_CHECK(evaluateSafetyCriteria(noTtc, ttcThreshold).verdict == RunVerdict::Inconclusive,
                   "未观测到有效 TTC 时应判为 INCONCLUSIVE");

    const auto nonce = std::chrono::steady_clock::now().time_since_epoch().count();
    const std::filesystem::path tempDir =
        std::filesystem::temp_directory_path() / ("ofs_validation_tests_" + std::to_string(nonce));
    std::error_code ec;
    std::filesystem::create_directories(tempDir, ec);
    OFS_TEST_CHECK(!ec, "无法创建测试临时目录");
    const std::filesystem::path fingerprintInput = tempDir / "fingerprint.txt";
    {
        std::ofstream file(fingerprintInput, std::ios::binary | std::ios::trunc);
        file << 'a';
    }
    std::string fingerprint;
    std::string error;
    OFS_TEST_CHECK(fingerprintFile(fingerprintInput, fingerprint, error), "输入文件指纹计算失败");
    OFS_TEST_CHECK(fingerprint == "fnv1a64:af63dc4c8601ec8c", "FNV-1a 64 指纹值不稳定");

    std::ostringstream trace;
    writeTraceCsvHeader(trace);
    SimuSnapshot snapshot{};
    snapshot.runInfo.stepIndex = 1;
    snapshot.runInfo.simuTimeSec = 0.02;
    snapshot.safety.hasEgo = true;
    snapshot.safety.currentLeadGapM = 12.0f;
    snapshot.safety.currentTtcSec = 3.0f;
    snapshot.vehicles.vehiIds.push_back(1);
    snapshot.vehicles.roadIds.push_back(0);
    snapshot.vehicles.laneIds.push_back(-1);
    snapshot.vehicles.laneS.push_back(10.0f);
    snapshot.vehicles.laneT.push_back(0.0f);
    snapshot.vehicles.posX.push_back(10.0f);
    snapshot.vehicles.posY.push_back(-3.5f);
    snapshot.vehicles.posZ.push_back(0.0f);
    snapshot.vehicles.headingRad.push_back(0.0f);
    snapshot.vehicles.speed.push_back(10.0f);
    snapshot.vehicles.accel.push_back(0.0f);
    snapshot.vehicles.signalFlags.push_back(0x08);
    OFS_TEST_CHECK(writeTraceCsvRow(trace, snapshot), "Ego CSV 轨迹行写入失败");
    OFS_TEST_CHECK(trace.str().find("1,0.02,true,1,0,-1") != std::string::npos,
                   "Ego CSV 轨迹未包含预期字段");

    std::ostringstream noEgoTrace;
    writeTraceCsvHeader(noEgoTrace);
    SimuSnapshot noEgoSnapshot{};
    noEgoSnapshot.runInfo.stepIndex = 1;
    noEgoSnapshot.runInfo.simuTimeSec = 0.02;
    OFS_TEST_CHECK(writeTraceCsvRow(noEgoTrace, noEgoSnapshot), "无 Ego CSV 行写入失败");
    const std::string noEgoCsv = noEgoTrace.str();
    const std::size_t rowStart = noEgoCsv.find('\n') + 1;
    const std::size_t rowEnd = noEgoCsv.find('\n', rowStart);
    std::istringstream row(noEgoCsv.substr(rowStart, rowEnd - rowStart));
    std::size_t fieldCount = 0;
    std::string field;
    while (std::getline(row, field, ','))
    {
        ++fieldCount;
    }
    OFS_TEST_CHECK(fieldCount == 17, "无 Ego 轨迹行列数与 CSV 表头不一致");

    RunSummary summary{};
    summary.applicationVersion = "test";
    summary.scenarioName = "scenario \"quoted\"\nname";
    summary.scenarioPath = "scenario.xosc";
    summary.scenarioFingerprint = "fnv1a64:0000000000000000";
    summary.roadNetworkPath = "map.xodr";
    summary.roadNetworkFingerprint = "fnv1a64:0000000000000000";
    summary.safety = metrics;
    summary.evaluation = evaluateSafetyCriteria(metrics, {});
    summary.thresholds = {};
    summary.stepDtSec = 0.02;
    summary.requestedDurationSec = 1.0;
    summary.actualDurationSec = 1.0;
    summary.stepCount = 50;
    summary.finalVehicleCount = 1;
    const std::filesystem::path manifestPath = tempDir / "escaped_run.json";
    OFS_TEST_CHECK(writeRunManifest(manifestPath, summary, error), "运行清单写入失败");
    std::ifstream manifest(manifestPath);
    const std::string manifestText((std::istreambuf_iterator<char>(manifest)), std::istreambuf_iterator<char>());
    OFS_TEST_CHECK(manifestText.find("scenario \\\"quoted\\\"\\nname") != std::string::npos,
                   "JSON 字符串转义失败");

    std::filesystem::remove_all(tempDir, ec);
    std::cout << "[PASS] 运行产物与安全判定测试通过\n";
    return 0;
}
