/***********************************************************************
 * 无头场景运行产物与安全判定契约
 ***********************************************************************/

#pragma once

#include "SimuTypes.h"

#include <cstdint>
#include <filesystem>
#include <optional>
#include <ostream>
#include <string>
#include <vector>

namespace ofs
{

struct SafetyThresholds
{
    std::optional<std::uint32_t> maxCollisions;
    std::optional<double> minTtcSec;
    std::optional<double> maxDecelMps2;
    std::optional<double> maxJerkMps3;

    bool empty() const;
};

enum class RunVerdict
{
    Unassessed,
    Pass,
    Fail,
    Inconclusive
};

struct CriterionEvaluation
{
    std::string name;
    std::string comparison;
    double threshold = 0.0;
    std::optional<double> observed;
    bool passed = false;
};

struct SafetyEvaluation
{
    RunVerdict verdict = RunVerdict::Unassessed;
    std::vector<CriterionEvaluation> criteria;
};

struct RunSummary
{
    std::string applicationVersion;
    std::string scenarioName;
    std::filesystem::path scenarioPath;
    std::string scenarioFingerprint;
    std::filesystem::path roadNetworkPath;
    std::string roadNetworkFingerprint;
    double stepDtSec = 0.0;
    double requestedDurationSec = 0.0;
    double actualDurationSec = 0.0;
    std::uint64_t stepCount = 0;
    std::size_t finalVehicleCount = 0;
    double totalStepCostMs = 0.0;
    double averageStepCostMs = 0.0;
    SafetyMetrics safety;
    SafetyThresholds thresholds;
    SafetyEvaluation evaluation;
};

SafetyEvaluation evaluateSafetyCriteria(const SafetyMetrics& metrics,
                                        const SafetyThresholds& thresholds);

const char* toString(RunVerdict verdict);

bool fingerprintFile(const std::filesystem::path& path,
                     std::string& outFingerprint,
                     std::string& outError);

void writeTraceCsvHeader(std::ostream& out);
bool writeTraceCsvRow(std::ostream& out, const SimuSnapshot& snapshot);

bool writeRunManifest(const std::filesystem::path& path,
                      const RunSummary& summary,
                      std::string& outError);

} // namespace ofs
