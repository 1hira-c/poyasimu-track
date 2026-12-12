#include "vrchat_log.hpp"
#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <string_view>

namespace fs = std::filesystem;

namespace poya {

namespace {

using namespace std::chrono_literals;
constexpr auto kDirRescanInterval = 2s;
constexpr size_t kMaxReadChunk = 256 * 1024;

fs::path protonVrchatSuffix() {
    return fs::path("steamapps/compatdata/438100/pfx/drive_c/users/steamuser/AppData/LocalLow/VRChat/VRChat");
}

void collectLibraryPathsFromVdf(const fs::path& vdfPath, std::vector<fs::path>& roots) {
    std::ifstream f(vdfPath);
    if (!f)
        return;
    std::string line;
    while (std::getline(f, line)) {
        auto keyPos = line.find("\"path\"");
        if (keyPos == std::string::npos)
            continue;
        auto q1 = line.find('"', keyPos + 6);
        if (q1 == std::string::npos)
            continue;
        std::string extracted;
        for (size_t i = q1 + 1; i < line.size(); ++i) {
            if (line[i] == '\\' && i + 1 < line.size()) {
                extracted.push_back(line[++i]);
                continue;
            }
            if (line[i] == '"')
                break;
            extracted.push_back(line[i]);
        }
        if (!extracted.empty())
            roots.emplace_back(extracted);
    }
}

bool isVrchatLogFilename(const std::string& name) {
    return name.starts_with("output_log_") && name.ends_with(".txt");
}

}

std::optional<fs::path> detectVrchatLogDir(const fs::path& overrideDir) {
    std::error_code ec;
    if (!overrideDir.empty()) {
        if (fs::is_directory(overrideDir, ec))
            return overrideDir;
        return std::nullopt;
    }

    if (const char* env = std::getenv("POYASIMU_VRCHAT_LOG_DIR"); env && *env) {
        fs::path p(env);
        if (fs::is_directory(p, ec))
            return p;
    }

#ifdef _WIN32
    std::vector<fs::path> candidates;
    if (const char* profile = std::getenv("USERPROFILE"); profile && *profile)
        candidates.push_back(fs::path(profile) / "AppData" / "LocalLow" / "VRChat" / "VRChat");
    if (const char* localAppData = std::getenv("LOCALAPPDATA"); localAppData && *localAppData) {
        fs::path localPath(localAppData);
        if (localPath.has_parent_path())
            candidates.push_back(localPath.parent_path() / "LocalLow" / "VRChat" / "VRChat");
    }
    for (const auto& candidate : candidates) {
        if (fs::is_directory(candidate, ec))
            return candidate;
    }
    return std::nullopt;
#else
    const char* home = std::getenv("HOME");
    if (!home || !*home)
        return std::nullopt;
    const fs::path homePath(home);

    std::vector<fs::path> steamRoots {
        homePath / ".local/share/Steam",
        homePath / ".steam/steam",
        homePath / ".var/app/com.valvesoftware.Steam/.local/share/Steam",
    };

    const size_t baseCount = steamRoots.size();
    for (size_t i = 0; i < baseCount; ++i)
        collectLibraryPathsFromVdf(steamRoots[i] / "steamapps/libraryfolders.vdf", steamRoots);

    for (const auto& root : steamRoots) {
        fs::path candidate = root / protonVrchatSuffix();
        if (fs::is_directory(candidate, ec))
            return candidate;
    }
    return std::nullopt;
#endif
}

void VrchatLogWatcher::reset() {
    currentFile_.clear();
    activeFileName_.clear();
    lastEventSummary_.clear();
    offset_ = 0;
    partialLine_.clear();
    initialized_ = false;
    pendingRemeasure_ = false;
    pendingRemeasureLine_.clear();
    pendingRemeasureAt_ = { };
    suppressRemeasureUntil_ = { };
    lastScanAt_ = { };
}

std::optional<fs::path> VrchatLogWatcher::findLatestLogFile(const fs::path& dir) const {
    std::error_code ec;
    if (!fs::is_directory(dir, ec))
        return std::nullopt;

    std::optional<fs::path> latest;
    fs::file_time_type latestTime { };
    for (const auto& entry : fs::directory_iterator(dir, ec)) {
        if (ec)
            break;
        if (!entry.is_regular_file(ec))
            continue;
        std::string fname = entry.path().filename().string();
        if (!isVrchatLogFilename(fname))
            continue;
        auto mtime = entry.last_write_time(ec);
        if (ec)
            continue;
        if (!latest || mtime > latestTime
            || (mtime == latestTime && fname > latest->filename().string())) {
            latest = entry.path();
            latestTime = mtime;
        }
    }
    return latest;
}

VrchatLogEventKind VrchatLogWatcher::classifyLine(std::string_view line) {
    if (line.find("Calibrate FBT and reload avatar") != std::string_view::npos
        || line.find("Preparing for calibration") != std::string_view::npos
        || line.find("Initialize SixPoint Avatar VRCPlayer[Local]") != std::string_view::npos) {
        return VrchatLogEventKind::CalibrationPreparing;
    }
    if (line.find("Calibrating trackers") != std::string_view::npos) {
        return VrchatLogEventKind::CalibrationSampling;
    }
    return VrchatLogEventKind::None;
}

VrchatLogPollResult VrchatLogWatcher::poll(const fs::path& overrideDir,
                                           std::chrono::steady_clock::time_point now) {
    VrchatLogPollResult result { };

    if (overrideDir != configuredOverride_) {
        configuredOverride_ = overrideDir;
        reset();
    }

    if (!initialized_ || currentFile_.empty() || now - lastScanAt_ >= kDirRescanInterval) {
        lastScanAt_ = now;
        auto logDir = detectVrchatLogDir(overrideDir);
        if (!logDir) {
            activeFileName_.clear();
            return result;
        }
        auto latest = findLatestLogFile(*logDir);
        if (!latest) {
            activeFileName_.clear();
            return result;
        }
        if (*latest != currentFile_) {
            const bool firstAttach = !initialized_;
            currentFile_ = *latest;
            activeFileName_ = currentFile_.filename().string();
            partialLine_.clear();
            initialized_ = true;
            if (firstAttach) {
                std::error_code ec;
                offset_ = fs::file_size(currentFile_, ec);
                if (ec)
                    offset_ = 0;
                result.activeFile = activeFileName_;
                return result;
            }
            offset_ = 0;
        }
    }

    result.activeFile = activeFileName_;
    if (currentFile_.empty())
        return result;

    std::error_code ec;
    const uintmax_t size = fs::file_size(currentFile_, ec);
    if (ec) {
        currentFile_.clear();
        activeFileName_.clear();
        result.activeFile.clear();
        return result;
    }
    if (size < offset_) {
        offset_ = 0;
        partialLine_.clear();
        pendingRemeasure_ = false;
        pendingRemeasureLine_.clear();
    }
    if (size > offset_) {
        std::ifstream f(currentFile_, std::ios::binary);
        if (f) {
            f.seekg(static_cast<std::streamoff>(offset_), std::ios::beg);
            if (f) {
                const size_t toRead
                    = static_cast<size_t>(std::min<uintmax_t>(size - offset_, kMaxReadChunk));
                std::string chunk(toRead, '\0');
                f.read(chunk.data(), static_cast<std::streamsize>(toRead));
                const auto got = static_cast<size_t>(f.gcount());
                chunk.resize(got);
                offset_ += got;

                partialLine_.append(chunk);

                size_t pos = 0;
                while (true) {
                    auto nl = partialLine_.find('\n', pos);
                    if (nl == std::string::npos)
                        break;
                    std::string_view line(partialLine_.data() + pos, nl - pos);
                    if (!line.empty() && line.back() == '\r')
                        line.remove_suffix(1);
                    auto kind = classifyLine(line);
                    if (kind == VrchatLogEventKind::CalibrationPreparing) {
                        // Entering VRChat Calibrate FBT reloads the SixPoint avatar.
                        pendingRemeasure_ = false;
                        pendingRemeasureLine_.clear();
                        result.event = kind;
                        result.matchedLine = std::string(line);
                        lastEventSummary_ = "preparing";
                    } else if (line.find("Measure Human Avatar Avatar isRemeasure:True")
                               != std::string_view::npos) {
                        // Mid-reload burst also logs isRemeasure:True right before CacheComponents;
                        // an isolated isRemeasure:True indicates calibration confirmation completed.
                        pendingRemeasure_ = true;
                        pendingRemeasureLine_ = std::string(line);
                        pendingRemeasureAt_ = now;
                    } else if (line.find("CacheComponents:") != std::string_view::npos
                               || line.find("Initialize Limb Avatar VRCPlayer[Local]")
                                   != std::string_view::npos) {
                        pendingRemeasure_ = false;
                        pendingRemeasureLine_.clear();
                    } else if (kind == VrchatLogEventKind::CalibrationSampling) {
                        if (result.event == VrchatLogEventKind::None) {
                            result.event = kind;
                            result.matchedLine = std::string(line);
                        }
                        lastEventSummary_ = "sampling";
                    }
                    pos = nl + 1;
                }
                partialLine_.erase(0, pos);
                if (partialLine_.size() > 16 * 1024)
                    partialLine_.clear();
            }
        }
    }

    if (pendingRemeasure_ && result.event == VrchatLogEventKind::None
        && now - pendingRemeasureAt_ >= std::chrono::milliseconds(150)) {
        pendingRemeasure_ = false;
        result.event = VrchatLogEventKind::CalibrationCompleted;
        result.matchedLine = std::move(pendingRemeasureLine_);
        pendingRemeasureLine_.clear();
        lastEventSummary_ = "completed";
    }

    return result;
}

}
