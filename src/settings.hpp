#pragma once

#include "json.hpp"
#include "solver.hpp"
#include <filesystem>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace poya {

enum class SettingType { Number, Enum, Bool, String };
enum class SettingEffect { Live, Recalibrate };
enum class HandsMode { On, Off, Left, Right };
enum class TrackMode { Tracking, Standing };
enum class RollMode { Angle, Shift };
enum class SpineModel { Flex, Locked };
enum class CalTriggerMode { TouchOrPull, ShallowPull, TouchOnly };
enum class CalTriggerHands { Both, Either, Left, Right };
enum class CalPoseSource { Builtin, Auto, Template };
enum class RuntimeBackend { Auto, OpenXr, OpenVr };

struct Settings {
    double heightM { 1.70 };
    double seatedEyeHeightM { 0.80 };
    double curl { 0.45 };
    RollMode rollMode { RollMode::Angle };
    SpineModel spineModel { SpineModel::Flex };
    HandsMode hands { HandsMode::On };
    TrackMode mode { TrackMode::Tracking };

    bool calTriggerEnabled { true };
    CalTriggerMode calTriggerMode { CalTriggerMode::TouchOrPull };
    CalTriggerHands calTriggerHands { CalTriggerHands::Both };
    double calTriggerThreshold { 0.15 };
    CalPoseSource calPoseSource { CalPoseSource::Builtin };
    double calReleaseGraceMs { 750.0 };
    double calMaxHoldS { 15.0 };
    double calArmTimeoutS { 60.0 };
    bool calAutoArmVrchatLog { true };
    std::string vrchatLogDir { };

    RuntimeBackend runtimeBackend { RuntimeBackend::Auto };
    std::string oscHost { "127.0.0.1" };
    int oscPort { 9000 };
    bool oscSendHead { true };
    int oscRecvPort { 9001 };

    BodySize bodySize() const { return { heightM, seatedEyeHeightM }; }
    int handsMask() const;

    bool operator==(const Settings&) const = default;
};

struct SettingOption {
    std::string_view value;
    std::string_view label;
};

struct SettingSpec {
    std::string_view key;
    std::string_view category;
    std::string_view label;
    std::string_view description;
    SettingType type;
    SettingEffect effect;
    double minValue { 0 };
    double maxValue { 0 };
    double step { 0.01 };
    std::string_view unit;
    std::vector<SettingOption> options;
    JsonValue defaultValue;
    std::function<JsonValue(const Settings&)> get;
    std::function<void(Settings&, const JsonValue&)> set;
};

const std::vector<SettingSpec>& settingSpecs();
const SettingSpec* findSettingSpec(std::string_view key);

double estimatedSeatedHeight(double height);
void validateSettings(const Settings& s);

std::filesystem::path configDir();
std::filesystem::path settingsFilePath(const std::filesystem::path& dir = configDir());

Settings loadSettings(const std::filesystem::path& dir = configDir());
void saveSettings(const Settings& s, const std::filesystem::path& dir = configDir());

Settings applySettingsPatch(const Settings& current, const JsonValue& valuesObject);
Settings applySettingString(const Settings& current, std::string_view key, std::string_view rawValue);
Settings resetSetting(const Settings& current, std::optional<std::string_view> key = std::nullopt);

JsonValue settingsToJson(const Settings& s);
JsonValue schemaToJson();

std::string handsModeName(HandsMode mode);
std::string trackModeName(TrackMode mode);
std::string rollModeName(RollMode mode);
std::string spineModelName(SpineModel model);
std::string calTriggerModeName(CalTriggerMode mode);
std::string calTriggerHandsName(CalTriggerHands hands);
std::string calPoseSourceName(CalPoseSource source);
std::string runtimeBackendName(RuntimeBackend backend);
std::string formatSettingValue(const Settings& s, const SettingSpec& spec);

}
