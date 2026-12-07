#include "RunArtifacts.h"

#include <cmath>
#include <fstream>
#include <iomanip>
#include <locale>
#include <sstream>

namespace ofs
{

namespace
{

constexpr std::uint64_t kFnvOffsetBasis = 14695981039346656037ull;
constexpr std::uint64_t kFnvPrime = 1099511628211ull;
constexpr double kNoTtcSentinel = kSafetyTtcUnavailableSec;
constexpr double kNoLeadSentinel = kSafetyGapUnavailableM;

std::string escapeJson(const std::string& value)
{
    static constexpr char kHex[] = "0123456789abcdef";
    std::string escaped;
    escaped.reserve(value.size() + 2);
    for (const unsigned char ch : value)
    {
        switch (ch)
        {
        case '"':
            escaped += "\\\"";
            break;
        case '\\':
            escaped += "\\\\";
            break;
        case '\b':
            escaped += "\\b";
            break;
        case '\f':
            escaped += "\\f";
            break;
        case '\n':
            escaped += "\\n";
            break;
        case '\r':
            escaped += "\\r";
            break;
        case '\t':
            escaped += "\\t";
            break;
        default:
            if (ch < 0x20)
            {
                escaped += "\\u00";
                escaped += kHex[ch >> 4];
                escaped += kHex[ch & 0x0f];
            }
            else
            {
                escaped += static_cast<char>(ch);
            }
            break;
        }
    }
    return escaped;
}

void writeJsonString(std::ostream& out, const std::string& value)
{
    out << '"' << escapeJson(value) << '"';
}

void writeJsonNumber(std::ostream& out, double value)
{
    if (std::isfinite(value))
    {
        out << std::setprecision(12) << value;
    }
    else
    {
        out << "null";
    }
}

void writeOptionalNumber(std::ostream& out, const std::optional<double>& value)
{
    if (value.has_value())
    {
        writeJsonNumber(out, *value);
    }
    else
    {
        out << "null";
    }
}

void addCriterion(SafetyEvaluation& result,
                  const std::string& name,
                  const std::string& comparison,
                  double threshold,
                  std::optional<double> observed,
                  bool passed)
{
    result.criteria.push_back(CriterionEvaluation{name, comparison, threshold, observed, passed});
}

bool publishFile(const std::filesystem::path& temporaryPath,
                 const std::filesystem::path& finalPath,
                 std::string& outError)
{
    std::error_code ec;
    std::filesystem::remove(finalPath, ec);
    if (ec)
    {
        outError = "无法替换运行产物: " + finalPath.string() + " (" + ec.message() + ")";
        return false;
    }

    std::filesystem::rename(temporaryPath, finalPath, ec);
    if (ec)
    {
        outError = "无法发布运行产物: " + finalPath.string() + " (" + ec.message() + ")";
        return false;
    }
    return true;
}

} // namespace

bool SafetyThresholds::empty() const
{
    return !maxCollisions.has_value() &&
           !minTtcSec.has_value() &&
           !maxDecelMps2.has_value() &&
           !maxJerkMps3.has_value();
}

SafetyEvaluation evaluateSafetyCriteria(const SafetyMetrics& metrics,
                                        const SafetyThresholds& thresholds)
{
    SafetyEvaluation result{};
    if (thresholds.empty())
    {
        result.verdict = RunVerdict::Unassessed;
        return result;
    }

    bool hasUnavailableCriterion = false;
    bool hasFailedCriterion = false;
    auto addUnavailable = [&](const char* name, const char* comparison, double threshold)
    {
        addCriterion(result, name, comparison, threshold, std::nullopt, false);
        hasUnavailableCriterion = true;
    };

    if (thresholds.maxCollisions.has_value())
    {
        if (metrics.hasEgo)
        {
            const double observed = static_cast<double>(metrics.collisionCount);
            const bool passed = observed <= static_cast<double>(*thresholds.maxCollisions);
            addCriterion(result, "max_collisions", "<=", *thresholds.maxCollisions, observed, passed);
            hasFailedCriterion = hasFailedCriterion || !passed;
        }
        else
        {
            addUnavailable("max_collisions", "<=", *thresholds.maxCollisions);
        }
    }

    if (thresholds.minTtcSec.has_value())
    {
        if (metrics.hasEgo && std::isfinite(metrics.minTtcSec) &&
            static_cast<double>(metrics.minTtcSec) < kNoTtcSentinel)
        {
            const double observed = static_cast<double>(metrics.minTtcSec);
            const bool passed = observed >= *thresholds.minTtcSec;
            addCriterion(result, "min_ttc_sec", ">=", *thresholds.minTtcSec, observed, passed);
            hasFailedCriterion = hasFailedCriterion || !passed;
        }
        else
        {
            addUnavailable("min_ttc_sec", ">=", *thresholds.minTtcSec);
        }
    }

    if (thresholds.maxDecelMps2.has_value())
    {
        if (metrics.hasEgo && std::isfinite(metrics.maxDecelMps2))
        {
            const double observed = static_cast<double>(metrics.maxDecelMps2);
            const bool passed = observed <= *thresholds.maxDecelMps2;
            addCriterion(result, "max_decel_mps2", "<=", *thresholds.maxDecelMps2, observed, passed);
            hasFailedCriterion = hasFailedCriterion || !passed;
        }
        else
        {
            addUnavailable("max_decel_mps2", "<=", *thresholds.maxDecelMps2);
        }
    }

    if (thresholds.maxJerkMps3.has_value())
    {
        if (metrics.hasEgo && std::isfinite(metrics.maxJerkMps3))
        {
            const double observed = static_cast<double>(metrics.maxJerkMps3);
            const bool passed = observed <= *thresholds.maxJerkMps3;
            addCriterion(result, "max_jerk_mps3", "<=", *thresholds.maxJerkMps3, observed, passed);
            hasFailedCriterion = hasFailedCriterion || !passed;
        }
        else
        {
            addUnavailable("max_jerk_mps3", "<=", *thresholds.maxJerkMps3);
        }
    }

    if (hasFailedCriterion)
    {
        result.verdict = RunVerdict::Fail;
    }
    else if (hasUnavailableCriterion)
    {
        result.verdict = RunVerdict::Inconclusive;
    }
    else
    {
        result.verdict = RunVerdict::Pass;
    }
    return result;
}

const char* toString(RunVerdict verdict)
{
    switch (verdict)
    {
    case RunVerdict::Unassessed:
        return "UNASSESSED";
    case RunVerdict::Pass:
        return "PASS";
    case RunVerdict::Fail:
        return "FAIL";
    case RunVerdict::Inconclusive:
        return "INCONCLUSIVE";
    }
    return "INCONCLUSIVE";
}

bool fingerprintFile(const std::filesystem::path& path,
                     std::string& outFingerprint,
                     std::string& outError)
{
    std::ifstream input(path, std::ios::binary);
    if (!input.is_open())
    {
        outError = "无法读取输入文件以计算内容指纹: " + path.string();
        return false;
    }

    std::uint64_t hash = kFnvOffsetBasis;
    char ch = 0;
    while (input.get(ch))
    {
        hash ^= static_cast<unsigned char>(ch);
        hash *= kFnvPrime;
    }
    if (!input.eof())
    {
        outError = "读取输入文件失败: " + path.string();
        return false;
    }

    std::ostringstream value;
    value.imbue(std::locale::classic());
    value << "fnv1a64:" << std::hex << std::setfill('0') << std::setw(16) << hash;
    outFingerprint = value.str();
    return true;
}

void writeTraceCsvHeader(std::ostream& out)
{
    out << "step_index,sim_time_sec,ego_present,ego_id,road_id,lane_id,lane_s_m,lane_t_m,"
           "x_m,y_m,z_m,heading_rad,speed_mps,accel_mps2,lead_gap_m,ttc_sec,collision_detected,"
           "current_status,current_required_gap_m\n";
}

bool writeTraceCsvRow(std::ostream& out, const SimuSnapshot& snapshot)
{
    out.imbue(std::locale::classic());
    out << std::setprecision(9);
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

    out << snapshot.runInfo.stepIndex << ','
        << snapshot.runInfo.simuTimeSec << ','
        << (egoIndex < vehicles.getCount() ? "true" : "false") << ',';
    if (egoIndex < vehicles.getCount())
    {
        out << vehicles.vehiIds[egoIndex] << ','
            << vehicles.roadIds[egoIndex] << ','
            << vehicles.laneIds[egoIndex] << ','
            << vehicles.laneS[egoIndex] << ','
            << vehicles.laneT[egoIndex] << ','
            << vehicles.posX[egoIndex] << ','
            << vehicles.posY[egoIndex] << ','
            << vehicles.posZ[egoIndex] << ','
            << vehicles.headingRad[egoIndex] << ','
            << vehicles.speed[egoIndex] << ','
            << vehicles.accel[egoIndex] << ',';
    }
    else
    {
        for (int field = 0; field < 11; ++field)
        {
            out << ',';
        }
    }

    const double leadGap = snapshot.safety.currentLeadGapM;
    const double currentTtc = snapshot.safety.currentTtcSec;
    if (snapshot.safety.hasEgo && std::isfinite(leadGap) && leadGap < kNoLeadSentinel)
    {
        out << leadGap;
    }
    out << ',';
    if (snapshot.safety.hasEgo && std::isfinite(currentTtc) && currentTtc < kNoTtcSentinel)
    {
        out << currentTtc;
    }
    out << ',' << (snapshot.safety.collisionDetected ? "true" : "false")
        << ',' << toString(snapshot.safety.currentStatus) << ',';
    if (snapshot.safety.hasEgo && std::isfinite(snapshot.safety.currentRequiredGapM))
    {
        out << snapshot.safety.currentRequiredGapM;
    }
    else
    {
        out << "null";
    }
    out << '\n';
    return out.good();
}

bool writeRunManifest(const std::filesystem::path& path,
                      const RunSummary& summary,
                      std::string& outError)
{
    const std::filesystem::path temporaryPath = path.string() + ".tmp";
    std::ofstream out(temporaryPath, std::ios::out | std::ios::trunc);
    if (!out.is_open())
    {
        outError = "无法创建运行清单: " + temporaryPath.string();
        return false;
    }
    out.imbue(std::locale::classic());

    out << "{\n"
        << "  \"schema_version\": 1,\n"
        << "  \"application_version\": ";
    writeJsonString(out, summary.applicationVersion);
    out << ",\n"
        << "  \"run_status\": \"COMPLETED\",\n"
        << "  \"inputs\": {\n"
        << "    \"scenario_path\": ";
    writeJsonString(out, summary.scenarioPath.string());
    out << ",\n"
        << "    \"scenario_name\": ";
    writeJsonString(out, summary.scenarioName);
    out << ",\n"
        << "    \"scenario_fingerprint\": ";
    writeJsonString(out, summary.scenarioFingerprint);
    out << ",\n"
        << "    \"road_network_path\": ";
    writeJsonString(out, summary.roadNetworkPath.string());
    out << ",\n"
        << "    \"road_network_fingerprint\": ";
    writeJsonString(out, summary.roadNetworkFingerprint);
    out << "\n  },\n"
        << "  \"simulation\": {\n"
        << "    \"step_dt_sec\": ";
    writeJsonNumber(out, summary.stepDtSec);
    out << ",\n"
        << "    \"requested_duration_sec\": ";
    writeJsonNumber(out, summary.requestedDurationSec);
    out << ",\n"
        << "    \"actual_duration_sec\": ";
    writeJsonNumber(out, summary.actualDurationSec);
    out << ",\n"
        << "    \"step_count\": " << summary.stepCount << ",\n"
        << "    \"final_vehicle_count\": " << summary.finalVehicleCount << "\n"
        << "  },\n"
        << "  \"metrics\": {\n"
        << "    \"has_ego\": " << (summary.safety.hasEgo ? "true" : "false") << ",\n"
        << "    \"current_status\": ";
    writeJsonString(out, toString(summary.safety.currentStatus));
    out << ",\n"
        << "    \"collision_detected\": " << (summary.safety.collisionDetected ? "true" : "false") << ",\n"
        << "    \"collision_count\": " << summary.safety.collisionCount << ",\n"
        << "    \"current_required_gap_m\": ";
    if (summary.safety.hasEgo)
    {
    writeJsonNumber(out, summary.safety.currentRequiredGapM);
    }
    else
    {
    out << "null";
    }
    out << ",\n"
        << "    \"current_ttc_sec\": ";
    if (summary.safety.hasEgo && std::isfinite(summary.safety.currentTtcSec) &&
        static_cast<double>(summary.safety.currentTtcSec) < kNoTtcSentinel)
    {
        writeJsonNumber(out, summary.safety.currentTtcSec);
    }
    else
    {
        out << "null";
    }
    out << ",\n"
        << "    \"min_ttc_sec\": ";
    if (summary.safety.hasEgo && std::isfinite(summary.safety.minTtcSec) &&
        static_cast<double>(summary.safety.minTtcSec) < kNoTtcSentinel)
    {
        writeJsonNumber(out, summary.safety.minTtcSec);
    }
    else
    {
        out << "null";
    }
    out << ",\n"
        << "    \"current_lead_gap_m\": ";
    if (summary.safety.hasEgo && std::isfinite(summary.safety.currentLeadGapM) &&
        static_cast<double>(summary.safety.currentLeadGapM) < kNoLeadSentinel)
    {
        writeJsonNumber(out, summary.safety.currentLeadGapM);
    }
    else
    {
        out << "null";
    }
    out << ",\n"
        << "    \"min_lead_gap_m\": ";
    if (summary.safety.hasEgo && std::isfinite(summary.safety.minLeadGapM) &&
        static_cast<double>(summary.safety.minLeadGapM) < kNoLeadSentinel)
    {
        writeJsonNumber(out, summary.safety.minLeadGapM);
    }
    else
    {
        out << "null";
    }
    out << ",\n"
        << "    \"max_decel_mps2\": ";
    if (summary.safety.hasEgo)
    {
        writeJsonNumber(out, summary.safety.maxDecelMps2);
    }
    else
    {
        out << "null";
    }
    out << ",\n"
        << "    \"max_jerk_mps3\": ";
    if (summary.safety.hasEgo)
    {
        writeJsonNumber(out, summary.safety.maxJerkMps3);
    }
    else
    {
        out << "null";
    }
    out << "\n  },\n"
        << "  \"criteria\": {\n"
        << "    \"configured\": " << (summary.thresholds.empty() ? "false" : "true") << ",\n"
        << "    \"max_collisions\": ";
    if (summary.thresholds.maxCollisions.has_value())
    {
        out << *summary.thresholds.maxCollisions;
    }
    else
    {
        out << "null";
    }
    out << ",\n"
        << "    \"min_ttc_sec\": ";
    writeOptionalNumber(out, summary.thresholds.minTtcSec);
    out << ",\n"
        << "    \"max_decel_mps2\": ";
    writeOptionalNumber(out, summary.thresholds.maxDecelMps2);
    out << ",\n"
        << "    \"max_jerk_mps3\": ";
    writeOptionalNumber(out, summary.thresholds.maxJerkMps3);
    out << ",\n"
        << "    \"results\": [";
    for (std::size_t i = 0; i < summary.evaluation.criteria.size(); ++i)
    {
        const auto& criterion = summary.evaluation.criteria[i];
        out << (i == 0 ? "\n" : ",\n") << "      {\"name\": ";
        writeJsonString(out, criterion.name);
        out << ", \"comparison\": ";
        writeJsonString(out, criterion.comparison);
        out << ", \"threshold\": ";
        writeJsonNumber(out, criterion.threshold);
        out << ", \"observed\": ";
        writeOptionalNumber(out, criterion.observed);
        out << ", \"available\": " << (criterion.observed.has_value() ? "true" : "false")
            << ", \"passed\": " << (criterion.passed ? "true" : "false") << '}';
    }
    if (!summary.evaluation.criteria.empty())
    {
        out << '\n' << "    ";
    }
    out << "]\n"
        << "  },\n"
        << "  \"verdict\": ";
    writeJsonString(out, toString(summary.evaluation.verdict));
    out << ",\n"
        << "  \"performance\": {\n"
        << "    \"total_step_cost_ms\": ";
    writeJsonNumber(out, summary.totalStepCostMs);
    out << ",\n"
        << "    \"average_step_cost_ms\": ";
    writeJsonNumber(out, summary.averageStepCostMs);
    out << "\n  },\n"
        << "  \"trace_file\": \"ego_trace.csv\"\n"
        << "}\n";
    out.flush();
    if (!out.good())
    {
        out.close();
        outError = "写入运行清单失败: " + temporaryPath.string();
        return false;
    }
    out.close();
    if (!out.good())
    {
        outError = "关闭运行清单失败: " + temporaryPath.string();
        return false;
    }
    return publishFile(temporaryPath, path, outError);
}

} // namespace ofs
