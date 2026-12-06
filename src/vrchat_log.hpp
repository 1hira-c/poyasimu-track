#pragma once

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace poya {

enum class VrchatLogEventKind { None, CalibrationPreparing, CalibrationSampling, CalibrationCompleted };

struct VrchatLogPollResult {
    VrchatLogEventKind event { VrchatLogEventKind::None };
    std::string matchedLine;
    std::string activeFile;
};

std::optional<std::filesystem::path> detectVrchatLogDir(const std::filesystem::path& overrideDir = {});

class VrchatLogWatcher {
public:
    VrchatLogPollResult poll(const std::filesystem::path& overrideDir,
                             std::chrono::steady_clock::time_point now);
    void reset();

    const std::string& activeFile() const { return activeFileName_; }
    const std::string& lastEventSummary() const { return lastEventSummary_; }

private:
    std::filesystem::path configuredOverride_;
    std::filesystem::path currentFile_;
    std::string activeFileName_;
    std::string lastEventSummary_;
    uintmax_t offset_ { 0 };
    std::string partialLine_;
    bool initialized_ { false };
    bool pendingRemeasure_ { false };
    std::string pendingRemeasureLine_;
    std::chrono::steady_clock::time_point pendingRemeasureAt_ { };
    std::chrono::steady_clock::time_point suppressRemeasureUntil_ { };
    std::chrono::steady_clock::time_point lastScanAt_ { };

    std::optional<std::filesystem::path> findLatestLogFile(const std::filesystem::path& dir) const;
    static VrchatLogEventKind classifyLine(std::string_view line);
};

}
