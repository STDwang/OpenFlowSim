#include "OpenScenarioLoader.h"
#include "RunArtifacts.h"
#include "SimuEngine.h"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <exception>
#include <limits>
#include <locale>
#include <string>
#include <system_error>
#include <vector>

namespace
{

constexpr std::uint64_t kMaxRunSteps = 10000000;
constexpr int kExitSuccess = 0;
constexpr int kExitArguments = 2;
constexpr int kExitRuntime = 3;
constexpr int kExitCriteriaFailed = 4;
constexpr int kExitInconclusive = 5;

bool publishTrace(const std::filesystem::path& temporaryPath,
                  const std::filesystem::path& finalPath,
                  std::string& outError)
{
    std::error_code ec;
    std::filesystem::remove(finalPath, ec);
    if (ec)
    {
        outError = "无法替换 Ego 轨迹文件: " + finalPath.string() + " (" + ec.message() + ")";
        return false;
    }
    std::filesystem::rename(temporaryPath, finalPath, ec);
    if (ec)
    {
        outError = "无法发布 Ego 轨迹文件: " + finalPath.string() + " (" + ec.message() + ")";
        return false;
    }
    return true;
}

struct Arguments
{
    std::filesystem::path scenarioPath;
    std::filesystem::path outputDir;
    double stepDtSec = ofs::kDefaultStepDt;
    ofs::SafetyThresholds thresholds;
};

void printUsage(std::ostream& out)
{
    out << "Usage: OFS_ScenarioRunner --scenario <file.xosc> --out <directory> [options]\n"
        << "Options:\n"
        << "  --step-dt <seconds>          Fixed simulation step (default: 0.02)\n"
        << "  --max-collisions <count>     Maximum allowed collision count\n"
        << "  --min-ttc-sec <seconds>      Minimum observed TTC\n"
        << "  --max-decel-mps2 <value>     Maximum allowed deceleration magnitude\n"
        << "  --max-jerk-mps3 <value>      Maximum allowed jerk magnitude\n"
        << "  --help                       Show this help\n"
        << "Without safety thresholds the run verdict is UNASSESSED.\n"
        << "Exit codes: 0 completed/unassessed or passed, 2 arguments, 3 runtime, 4 failed criteria, 5 inconclusive.\n";
}

bool parseFiniteDouble(const std::string& text, double& outValue)
{
    if (text.empty())
    {
        return false;
    }
    errno = 0;
    char* end = nullptr;
    const double value = std::strtod(text.c_str(), &end);
    if (errno == ERANGE || end == text.c_str() || *end != '\0' || !std::isfinite(value))
    {
        return false;
    }
    outValue = value;
    return true;
}

bool parseCollisionCount(const std::string& text, std::uint32_t& outValue)
{
    if (text.empty())
    {
        return false;
    }
    errno = 0;
    char* end = nullptr;
    const unsigned long long value = std::strtoull(text.c_str(), &end, 10);
    if (errno == ERANGE || end == text.c_str() || *end != '\0' ||
        (!text.empty() && text.front() == '-') ||
        value > std::numeric_limits<std::uint32_t>::max())
    {
        return false;
    }
    outValue = static_cast<std::uint32_t>(value);
    return true;
}

bool parseArguments(int argc, char** argv, Arguments& args, bool& showHelp, std::string& error)
{
    showHelp = false;
    for (int i = 1; i < argc; ++i)
    {
        const std::string option = argv[i];
        if (option == "--help")
        {
            showHelp = true;
            return true;
        }
        if (i + 1 >= argc)
        {
            error = "选项缺少参数: " + option;
            return false;
        }
        const std::string value = argv[++i];
        if (option == "--scenario")
        {
            args.scenarioPath = value;
        }
        else if (option == "--out")
        {
            args.outputDir = value;
        }
        else if (option == "--step-dt")
        {
            if (!parseFiniteDouble(value, args.stepDtSec) || args.stepDtSec <= 1e-4)
            {
                error = "--step-dt 必须是大于 0.0001 的有限数值";
                return false;
            }
        }
        else if (option == "--max-collisions")
        {
            std::uint32_t maxCollisions = 0;
            if (!parseCollisionCount(value, maxCollisions))
            {
                error = "--max-collisions 必须是非负 32 位整数";
                return false;
            }
            args.thresholds.maxCollisions = maxCollisions;
        }
        else if (option == "--min-ttc-sec" || option == "--max-decel-mps2" || option == "--max-jerk-mps3")
        {
            double threshold = 0.0;
            if (!parseFiniteDouble(value, threshold) || threshold < 0.0)
            {
                error = option + " 必须是非负有限数值";
                return false;
            }
            if (option == "--min-ttc-sec")
            {
                args.thresholds.minTtcSec = threshold;
            }
            else if (option == "--max-decel-mps2")
            {
                args.thresholds.maxDecelMps2 = threshold;
            }
            else
            {
                args.thresholds.maxJerkMps3 = threshold;
            }
        }
        else
        {
            error = "未知选项: " + option;
            return false;
        }
    }

    if (args.scenarioPath.empty() || args.outputDir.empty())
    {
        error = "--scenario 与 --out 为必填参数";
        return false;
    }
    return true;
}

bool normalizeExistingFile(const std::filesystem::path& path,
                           std::filesystem::path& outPath,
                           std::string& outError)
{
    std::error_code ec;
    const auto absolutePath = std::filesystem::absolute(path, ec);
    if (ec)
    {
        outError = "无法解析路径: " + path.string() + " (" + ec.message() + ")";
        return false;
    }
    if (!std::filesystem::is_regular_file(absolutePath, ec) || ec)
    {
        outError = "输入文件不存在或不是普通文件: " + absolutePath.string();
        return false;
    }
    outPath = std::filesystem::weakly_canonical(absolutePath, ec);
    if (ec)
    {
        outPath = absolutePath.lexically_normal();
    }
    return true;
}

bool resolveRoadNetworkPath(const std::filesystem::path& scenarioPath,
                            const std::string& declaredPath,
                            std::filesystem::path& outPath,
                            std::string& outError)
{
    if (declaredPath.empty())
    {
        outError = "OpenSCENARIO 未指定 RoadNetwork/LogicFile";
        return false;
    }

    const std::filesystem::path declared(declaredPath);
    std::vector<std::filesystem::path> candidates;
    if (declared.is_absolute())
    {
        candidates.push_back(declared);
    }
    else
    {
        candidates.push_back(scenarioPath.parent_path() / declared);
        candidates.push_back(std::filesystem::current_path() / declared);
    }

    for (const auto& candidate : candidates)
    {
        std::error_code ec;
        if (std::filesystem::is_regular_file(candidate, ec) && !ec)
        {
            return normalizeExistingFile(candidate, outPath, outError);
        }
    }
    outError = "找不到 OpenDRIVE 路网: " + declaredPath +
               " (已尝试相对场景目录和当前工作目录解析)";
    return false;
}

bool prepareOutputDirectory(const std::filesystem::path& path,
                            std::filesystem::path& outPath,
                            std::string& outError)
{
    std::error_code ec;
    const auto absolutePath = std::filesystem::absolute(path, ec);
    if (ec)
    {
        outError = "无法解析输出目录: " + path.string() + " (" + ec.message() + ")";
        return false;
    }
    if (!std::filesystem::create_directories(absolutePath, ec) && ec)
    {
        outError = "无法创建输出目录: " + absolutePath.string() + " (" + ec.message() + ")";
        return false;
    }
    if (!std::filesystem::is_directory(absolutePath, ec) || ec)
    {
        outError = "输出路径不是目录: " + absolutePath.string();
        return false;
    }
    outPath = absolutePath.lexically_normal();
    return true;
}

bool runScenario(const Arguments& args, std::string& error, int& exitCode)
{
    std::filesystem::path scenarioPath;
    if (!normalizeExistingFile(args.scenarioPath, scenarioPath, error))
    {
        exitCode = kExitRuntime;
        return false;
    }

    std::filesystem::path outputDir;
    if (!prepareOutputDirectory(args.outputDir, outputDir, error))
    {
        exitCode = kExitRuntime;
        return false;
    }

    ofs::ScenarioDefinition scenario{};
    if (!ofs::OpenScenarioLoader::loadFromXosc(scenarioPath.string(), scenario, error))
    {
        exitCode = kExitRuntime;
        return false;
    }
    if (!std::isfinite(scenario.stopDurationSec) || scenario.stopDurationSec <= 0.0)
    {
        error = "场景 StopTrigger 时长必须是正的有限数值";
        exitCode = kExitRuntime;
        return false;
    }
    const double stepRatio = scenario.stopDurationSec / args.stepDtSec;
    const double nearestStepCount = std::round(stepRatio);
    const double ratioTolerance = 8.0 * std::numeric_limits<double>::epsilon() *
                                  std::max(1.0, std::abs(stepRatio));
    const double rawStepCount = std::abs(stepRatio - nearestStepCount) <= ratioTolerance
                                    ? nearestStepCount
                                    : std::ceil(stepRatio);
    if (!std::isfinite(rawStepCount) || rawStepCount < 1.0 ||
        rawStepCount > static_cast<double>(kMaxRunSteps))
    {
        error = "场景仿真步数超出允许范围 (1.." + std::to_string(kMaxRunSteps) + ")";
        exitCode = kExitRuntime;
        return false;
    }
    const auto stepCount = static_cast<std::uint64_t>(rawStepCount);

    std::filesystem::path roadPath;
    if (!resolveRoadNetworkPath(scenarioPath, scenario.xodrFilePath, roadPath, error))
    {
        exitCode = kExitRuntime;
        return false;
    }

    ofs::RunSummary summary{};
    summary.applicationVersion = OFS_APP_VERSION;
    summary.scenarioName = scenario.scenarioName;
    summary.scenarioPath = scenarioPath;
    summary.roadNetworkPath = roadPath;
    summary.stepDtSec = args.stepDtSec;
    summary.requestedDurationSec = scenario.stopDurationSec;
    summary.stepCount = stepCount;
    summary.thresholds = args.thresholds;
    if (!ofs::fingerprintFile(scenarioPath, summary.scenarioFingerprint, error) ||
        !ofs::fingerprintFile(roadPath, summary.roadNetworkFingerprint, error))
    {
        exitCode = kExitRuntime;
        return false;
    }

    ofs::SimuEngine engine(args.stepDtSec);
    if (!engine.loadRoadNetwork(roadPath.string(), error))
    {
        exitCode = kExitRuntime;
        return false;
    }
    engine.loadScenario(scenario);

    const auto tracePath = outputDir / "ego_trace.csv";
    const auto traceTemporaryPath = outputDir / "ego_trace.csv.tmp";
    std::ofstream trace(traceTemporaryPath, std::ios::out | std::ios::trunc);
    if (!trace.is_open())
    {
        error = "无法创建 Ego 轨迹文件: " + traceTemporaryPath.string();
        exitCode = kExitRuntime;
        return false;
    }
    trace.imbue(std::locale::classic());
    ofs::writeTraceCsvHeader(trace);
    if (!trace.good())
    {
        error = "写入 Ego 轨迹表头失败: " + traceTemporaryPath.string();
        exitCode = kExitRuntime;
        return false;
    }

    for (std::uint64_t step = 0; step < stepCount; ++step)
    {
        engine.stepOnce();
        const ofs::SimuSnapshot& snapshot = engine.getLatestSnapshot();
        if (!ofs::writeTraceCsvRow(trace, snapshot))
        {
            error = "写入 Ego 轨迹失败: " + traceTemporaryPath.string();
            exitCode = kExitRuntime;
            return false;
        }
        summary.totalStepCostMs += snapshot.runInfo.lastStepCostMs;
    }

    trace.flush();
    if (!trace.good())
    {
        error = "刷新 Ego 轨迹文件失败: " + traceTemporaryPath.string();
        exitCode = kExitRuntime;
        return false;
    }
    trace.close();
    if (!trace.good())
    {
        error = "关闭 Ego 轨迹文件失败: " + traceTemporaryPath.string();
        exitCode = kExitRuntime;
        return false;
    }
    if (!publishTrace(traceTemporaryPath, tracePath, error))
    {
        exitCode = kExitRuntime;
        return false;
    }

    const ofs::SimuSnapshot& finalSnapshot = engine.getLatestSnapshot();
    summary.actualDurationSec = finalSnapshot.runInfo.simuTimeSec;
    summary.finalVehicleCount = finalSnapshot.runInfo.vehiCountRunning;
    summary.safety = finalSnapshot.safety;
    summary.averageStepCostMs = summary.totalStepCostMs / static_cast<double>(stepCount);
    summary.evaluation = ofs::evaluateSafetyCriteria(summary.safety, summary.thresholds);

    if (!ofs::writeRunManifest(outputDir / "run.json", summary, error))
    {
        exitCode = kExitRuntime;
        return false;
    }

    std::cout << "Run completed: " << scenario.scenarioName
              << " | verdict=" << ofs::toString(summary.evaluation.verdict)
              << " | steps=" << summary.stepCount
              << " | output=" << outputDir.string() << '\n';
    switch (summary.evaluation.verdict)
    {
    case ofs::RunVerdict::Unassessed:
    case ofs::RunVerdict::Pass:
        exitCode = kExitSuccess;
        break;
    case ofs::RunVerdict::Fail:
        exitCode = kExitCriteriaFailed;
        break;
    case ofs::RunVerdict::Inconclusive:
        exitCode = kExitInconclusive;
        break;
    }
    return true;
}

} // namespace

int main(int argc, char** argv)
{
    Arguments args{};
    bool showHelp = false;
    std::string error;
    if (!parseArguments(argc, argv, args, showHelp, error))
    {
        std::cerr << "[ARGS ERROR] " << error << '\n';
        printUsage(std::cerr);
        return kExitArguments;
    }
    if (showHelp)
    {
        printUsage(std::cout);
        return kExitSuccess;
    }

    int exitCode = kExitRuntime;
    try
    {
        if (!runScenario(args, error, exitCode))
        {
            std::cerr << "[RUN ERROR] " << error << '\n';
        }
    }
    catch (const std::exception& ex)
    {
        std::cerr << "[RUN ERROR] " << ex.what() << '\n';
        exitCode = kExitRuntime;
    }
    return exitCode;
}
