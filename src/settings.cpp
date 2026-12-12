#include "settings.hpp"
#include <charconv>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <sstream>
#include <stdexcept>
#include "platform.hpp"

namespace fs = std::filesystem;

namespace poya {

namespace {

std::string trim(std::string_view sv) {
    size_t start = 0;
    while (start < sv.size() && (sv[start] == ' ' || sv[start] == '\t' || sv[start] == '\r' || sv[start] == '\n'))
        ++start;
    size_t end = sv.size();
    while (end > start && (sv[end - 1] == ' ' || sv[end - 1] == '\t' || sv[end - 1] == '\r' || sv[end - 1] == '\n'))
        --end;
    return std::string(sv.substr(start, end - start));
}

std::string readTextFile(const fs::path& path) {
    std::ifstream f(path);
    if (!f)
        return {};
    return { std::istreambuf_iterator<char>(f), {} };
}

double parseStrictNumber(std::string_view text, std::string_view label) {
    std::string s = trim(text);
    if (s.empty())
        throw std::invalid_argument("Numeric setting is empty: " + std::string(label));
    double value = 0;
    auto [ptr, ec] = std::from_chars(s.data(), s.data() + s.size(), value);
    if (ec != std::errc() || ptr != s.data() + s.size() || !std::isfinite(value))
        throw std::invalid_argument("Invalid numeric value for " + std::string(label) + ": " + s);
    return value;
}

HandsMode parseHandsMode(std::string_view s) {
    if (s == "on")
        return HandsMode::On;
    if (s == "off")
        return HandsMode::Off;
    if (s == "left")
        return HandsMode::Left;
    if (s == "right")
        return HandsMode::Right;
    throw std::invalid_argument("Invalid hands mode: " + std::string(s));
}

TrackMode parseTrackMode(std::string_view s) {
    if (s == "tracking")
        return TrackMode::Tracking;
    if (s == "standing")
        return TrackMode::Standing;
    throw std::invalid_argument("Invalid tracking mode: " + std::string(s));
}

RollMode parseRollMode(std::string_view s) {
    if (s == "angle")
        return RollMode::Angle;
    if (s == "shift")
        return RollMode::Shift;
    throw std::invalid_argument("Invalid roll_mode: " + std::string(s));
}

SpineModel parseSpineModel(std::string_view s) {
    if (s == "flex")
        return SpineModel::Flex;
    if (s == "locked")
        return SpineModel::Locked;
    throw std::invalid_argument("Invalid spine_model: " + std::string(s));
}

CalTriggerMode parseCalTriggerMode(std::string_view s) {
    if (s == "touch_or_pull")
        return CalTriggerMode::TouchOrPull;
    if (s == "shallow_pull")
        return CalTriggerMode::ShallowPull;
    if (s == "touch_only")
        return CalTriggerMode::TouchOnly;
    throw std::invalid_argument("Invalid cal_trigger_mode: " + std::string(s));
}

CalTriggerHands parseCalTriggerHands(std::string_view s) {
    if (s == "both")
        return CalTriggerHands::Both;
    if (s == "either")
        return CalTriggerHands::Either;
    if (s == "left")
        return CalTriggerHands::Left;
    if (s == "right")
        return CalTriggerHands::Right;
    throw std::invalid_argument("Invalid cal_trigger_hands: " + std::string(s));
}

CalPoseSource parseCalPoseSource(std::string_view s) {
    if (s == "builtin")
        return CalPoseSource::Builtin;
    if (s == "auto")
        return CalPoseSource::Auto;
    if (s == "template")
        return CalPoseSource::Template;
    throw std::invalid_argument("Invalid cal_pose_source: " + std::string(s));
}

RuntimeBackend parseRuntimeBackend(std::string_view s) {
    if (s == "auto")
        return RuntimeBackend::Auto;
    if (s == "openxr")
        return RuntimeBackend::OpenXr;
    if (s == "openvr")
        return RuntimeBackend::OpenVr;
    throw std::invalid_argument("Invalid runtime_backend: " + std::string(s));
}

void validateStringValue(const SettingSpec& spec, const JsonValue& v) {
    if (!v.isString())
        throw std::invalid_argument("Expected string for setting: " + std::string(spec.key));
    const auto& s = v.asString();
    if (s.size() > 4096)
        throw std::invalid_argument("String setting too long: " + std::string(spec.key));
    for (char c : s) {
        if (c == '\0' || c == '\n' || c == '\r')
            throw std::invalid_argument("Invalid control character in setting: " + std::string(spec.key));
    }
}

double readNumberValue(const SettingSpec& spec, const JsonValue& v) {
    if (!v.isNumber())
        throw std::invalid_argument("Expected number for setting: " + std::string(spec.key));
    double n = v.asNumber();
    if (!std::isfinite(n) || n < spec.minValue || n > spec.maxValue) {
        std::ostringstream oss;
        oss << "Setting '" << spec.key << "' out of range [" << spec.minValue << ", " << spec.maxValue << "]";
        throw std::invalid_argument(oss.str());
    }
    return n;
}

std::string_view readEnumValue(const SettingSpec& spec, const JsonValue& v) {
    if (!v.isString())
        throw std::invalid_argument("Expected string for setting: " + std::string(spec.key));
    const auto& s = v.asString();
    for (const auto& opt : spec.options) {
        if (opt.value == s)
            return opt.value;
    }
    std::string allowed;
    for (size_t i = 0; i < spec.options.size(); ++i) {
        if (i > 0)
            allowed += ", ";
        allowed += spec.options[i].value;
    }
    throw std::invalid_argument("Invalid value for '" + std::string(spec.key) + "': '" + s
                                + "' (allowed: " + allowed + ")");
}

void assignValidated(const SettingSpec& spec, Settings& target, const JsonValue& v) {
    if (spec.type == SettingType::Number)
        (void)readNumberValue(spec, v);
    else if (spec.type == SettingType::Enum)
        (void)readEnumValue(spec, v);
    else if (spec.type == SettingType::Bool && !v.isBool())
        throw std::invalid_argument("Expected boolean for setting: " + std::string(spec.key));
    else if (spec.type == SettingType::String)
        validateStringValue(spec, v);
    spec.set(target, v);
}

std::string_view typeName(SettingType t) {
    switch (t) {
    case SettingType::Number: return "number";
    case SettingType::Enum: return "enum";
    case SettingType::Bool: return "bool";
    case SettingType::String: return "string";
    }
    return "number";
}

std::string_view effectName(SettingEffect e) {
    switch (e) {
    case SettingEffect::Live: return "live";
    case SettingEffect::Recalibrate: return "recalibrate";
    }
    return "live";
}

}

int Settings::handsMask() const {
    switch (hands) {
    case HandsMode::Off: return 0;
    case HandsMode::Left: return 1;
    case HandsMode::Right: return 2;
    case HandsMode::On: return 3;
    }
    return 3;
}

const std::vector<SettingSpec>& settingSpecs() {
    static const std::vector<SettingSpec> specs {
        {
            "height_m",
            "体格",
            "身長",
            "アバター基準および脚長スケールの基準となる身長。変更して適用するとベッド較正をリセットします。",
            SettingType::Number,
            SettingEffect::Recalibrate,
            0.70,
            2.60,
            0.01,
            "m",
            {},
            JsonValue(1.70),
            [](const Settings& s) { return JsonValue(s.heightM); },
            [](Settings& s, const JsonValue& v) { s.heightM = v.asNumber(); },
        },
        {
            "seated_eye_height_m",
            "体格",
            "座面からのHMD高さ",
            "長座したときのマットレス表面からHMD中心までの高さ。長座判定の基準に使います。",
            SettingType::Number,
            SettingEffect::Recalibrate,
            0.20,
            2.50,
            0.01,
            "m",
            {},
            JsonValue(0.80),
            [](const Settings& s) { return JsonValue(s.seatedEyeHeightM); },
            [](Settings& s, const JsonValue& v) { s.seatedEyeHeightM = v.asNumber(); },
        },
        {
            "curl",
            "姿勢",
            "膝の曲げ具合",
            "横向き寝のときの上側の膝の曲げ具合 (0〜1)。大きいほど深く曲がります。",
            SettingType::Number,
            SettingEffect::Live,
            0.0,
            1.0,
            0.01,
            "",
            {},
            JsonValue(0.45),
            [](const Settings& s) { return JsonValue(s.curl); },
            [](Settings& s, const JsonValue& v) { s.curl = v.asNumber(); },
        },
        {
            "roll_mode",
            "姿勢",
            "寝返りの追従方式",
            "angle は頭の傾き角度に合わせて0〜90度を連続的になめらか追従、shift は横移動を伴う寝返りのみ切り替えます。",
            SettingType::Enum,
            SettingEffect::Live,
            0,
            0,
            1,
            "",
            { { "angle", "角度連動 (angle)" }, { "shift", "横移動判定 (shift)" } },
            JsonValue("angle"),
            [](const Settings& s) { return JsonValue(rollModeName(s.rollMode)); },
            [](Settings& s, const JsonValue& v) { s.rollMode = parseRollMode(v.asString()); },
        },
        {
            "spine_model",
            "姿勢",
            "背骨・座位追従モデル",
            "flex は2リンク背骨の到達範囲内なら腰・足を保ちつつ、範囲を超えた体幹移動には自然に追従します。locked は座位中の腰・足位置を強く固定します（比較用）。",
            SettingType::Enum,
            SettingEffect::Live,
            0,
            0,
            1,
            "",
            { { "flex", "背骨追従 (flex)" }, { "locked", "座位固定 (locked)" } },
            JsonValue("flex"),
            [](const Settings& s) { return JsonValue(spineModelName(s.spineModel)); },
            [](Settings& s, const JsonValue& v) { s.spineModel = parseSpineModel(v.asString()); },
        },
        {
            "hands",
            "入力・モード",
            "使用する手",
            "寝返り補助に使うコントローラー。枕元に置く場合は off、片手運用は left / right を選びます。",
            SettingType::Enum,
            SettingEffect::Live,
            0,
            0,
            0.01,
            "",
            { { "on", "両手 (on)" }, { "off", "なし (off)" }, { "left", "左手のみ (left)" }, { "right", "右手のみ (right)" } },
            JsonValue("on"),
            [](const Settings& s) { return JsonValue(handsModeName(s.hands)); },
            [](Settings& s, const JsonValue& v) { s.hands = parseHandsMode(v.asString()); },
        },
        {
            "mode",
            "入力・モード",
            "トラッキングモード",
            "tracking は通常の寝姿勢追跡、standing は立ち・VRChat較正用の直立ポーズを送出します。",
            SettingType::Enum,
            SettingEffect::Live,
            0,
            0,
            0.01,
            "",
            { { "tracking", "寝姿勢追跡 (tracking)" }, { "standing", "直立較正 (standing)" } },
            JsonValue("tracking"),
            [](const Settings& s) { return JsonValue(trackModeName(s.mode)); },
            [](Settings& s, const JsonValue& v) { s.mode = parseTrackMode(v.asString()); },
        },
        {
            "cal_trigger_enabled",
            "トリガー較正",
            "トリガー較正を有効にする",
            "許可（Arm）された状態でトリガーに触れるか浅く引くと一時的に較正姿勢を出力し、VRChatの確定操作へそのまま移行できます。",
            SettingType::Bool,
            SettingEffect::Live,
            0,
            0,
            1,
            "",
            {},
            JsonValue(true),
            [](const Settings& s) { return JsonValue(s.calTriggerEnabled); },
            [](Settings& s, const JsonValue& v) { s.calTriggerEnabled = v.asBool(); },
        },
        {
            "cal_trigger_mode",
            "トリガー較正",
            "保持の開始方式",
            "touch_or_pull はタッチまたは浅押し、shallow_pull はアナログ値閾値のみ、touch_only はタッチのみで保持します。",
            SettingType::Enum,
            SettingEffect::Live,
            0,
            0,
            1,
            "",
            { { "touch_or_pull", "タッチ / 浅押し" },
              { "shallow_pull", "浅押し閾値のみ" },
              { "touch_only", "タッチのみ" } },
            JsonValue("touch_or_pull"),
            [](const Settings& s) { return JsonValue(calTriggerModeName(s.calTriggerMode)); },
            [](Settings& s, const JsonValue& v) { s.calTriggerMode = parseCalTriggerMode(v.asString()); },
        },
        {
            "cal_trigger_hands",
            "トリガー較正",
            "保持に使うトリガー",
            "VRChatの標準両手確定は both、One Handed Calibration は either / left / right を選びます。",
            SettingType::Enum,
            SettingEffect::Live,
            0,
            0,
            1,
            "",
            { { "both", "両手同時 (both)" },
              { "either", "どちらか片手 (either)" },
              { "left", "左手のみ (left)" },
              { "right", "右手のみ (right)" } },
            JsonValue("both"),
            [](const Settings& s) { return JsonValue(calTriggerHandsName(s.calTriggerHands)); },
            [](Settings& s, const JsonValue& v) { s.calTriggerHands = parseCalTriggerHands(v.asString()); },
        },
        {
            "cal_trigger_threshold",
            "トリガー較正",
            "浅押し開始の閾値",
            "アナログトリガー値 (0〜1) がこの値以上で較正姿勢の保持を開始します。VRChatの確定より浅く設定します。",
            SettingType::Number,
            SettingEffect::Live,
            0.05,
            0.80,
            0.05,
            "",
            {},
            JsonValue(0.15),
            [](const Settings& s) { return JsonValue(s.calTriggerThreshold); },
            [](Settings& s, const JsonValue& v) { s.calTriggerThreshold = v.asNumber(); },
        },
        {
            "cal_pose_source",
            "トリガー較正",
            "一時出力する較正姿勢",
            "builtin は身長基準の直立姿勢、auto は保存テンプレートがあれば優先、template は保存テンプレートのみ許可します。",
            SettingType::Enum,
            SettingEffect::Live,
            0,
            0,
            1,
            "",
            { { "builtin", "組み込み直立姿勢" },
              { "auto", "テンプレート優先 (自動)" },
              { "template", "保存テンプレート必須" } },
            JsonValue("builtin"),
            [](const Settings& s) { return JsonValue(calPoseSourceName(s.calPoseSource)); },
            [](Settings& s, const JsonValue& v) { s.calPoseSource = parseCalPoseSource(v.asString()); },
        },
        {
            "cal_release_grace_ms",
            "トリガー較正",
            "離した後の解除猶予",
            "トリガーを離してから通常追跡へ戻るまでの保持猶予時間。VRChatのサンプリング完了を待ちます。",
            SettingType::Number,
            SettingEffect::Live,
            0.0,
            3000.0,
            50.0,
            "ms",
            {},
            JsonValue(750.0),
            [](const Settings& s) { return JsonValue(s.calReleaseGraceMs); },
            [](Settings& s, const JsonValue& v) { s.calReleaseGraceMs = v.asNumber(); },
        },
        {
            "cal_max_hold_s",
            "トリガー較正",
            "最長保持時間",
            "最初の開始要求から自動で通常出力へ戻す上限時間。長押しや停止漏れ時の安全ガードです。",
            SettingType::Number,
            SettingEffect::Live,
            2.0,
            30.0,
            1.0,
            "s",
            {},
            JsonValue(15.0),
            [](const Settings& s) { return JsonValue(s.calMaxHoldS); },
            [](Settings& s, const JsonValue& v) { s.calMaxHoldS = v.asNumber(); },
        },
        {
            "cal_arm_timeout_s",
            "トリガー較正",
            "許可 (Arm) の有効期限",
            "較正を許可してからトリガーが引かれなかった場合に自動で通常待機へ戻るまでの時間。",
            SettingType::Number,
            SettingEffect::Live,
            10.0,
            300.0,
            5.0,
            "s",
            {},
            JsonValue(60.0),
            [](const Settings& s) { return JsonValue(s.calArmTimeoutS); },
            [](Settings& s, const JsonValue& v) { s.calArmTimeoutS = v.asNumber(); },
        },
        {
            "cal_auto_arm_vrchat_log",
            "トリガー較正",
            "VRChatログで自動許可",
            "VRChatのoutput_logにCalibrate FBT準備ログが出たときに自動で1回だけ較正出力を許可します。",
            SettingType::Bool,
            SettingEffect::Live,
            0,
            0,
            1,
            "",
            {},
            JsonValue(true),
            [](const Settings& s) { return JsonValue(s.calAutoArmVrchatLog); },
            [](Settings& s, const JsonValue& v) { s.calAutoArmVrchatLog = v.asBool(); },
        },
        {
            "vrchat_log_dir",
            "トリガー較正",
            "VRChatログ保存先",
            "空欄の場合はSteamライブラリ(Proton compatdata/438100)から自動探索します。別場所の場合はパスを指定します。",
            SettingType::String,
            SettingEffect::Live,
            0,
            0,
            1,
            "",
            {},
            JsonValue(""),
            [](const Settings& s) { return JsonValue(s.vrchatLogDir); },
            [](Settings& s, const JsonValue& v) { s.vrchatLogDir = v.asString(); },
        },
        {
            "runtime_backend",
            "ランタイム・OSC",
            "XRランタイム",
            "auto は Monado/WiVRn (OpenXR + OSC) を優先し、非対応なら SteamVR (OpenVR) を選びます。再起動で反映されます。",
            SettingType::Enum,
            SettingEffect::Recalibrate,
            0,
            0,
            1,
            "",
            { { "auto", "自動 (Monado優先)" },
              { "openxr", "OpenXR + OSC (Monado/WiVRn)" },
              { "openvr", "OpenVR (SteamVR)" } },
            JsonValue("auto"),
            [](const Settings& s) { return JsonValue(runtimeBackendName(s.runtimeBackend)); },
            [](Settings& s, const JsonValue& v) { s.runtimeBackend = parseRuntimeBackend(v.asString()); },
        },
        {
            "osc_host",
            "ランタイム・OSC",
            "VRChat OSC 送信先ホスト",
            "OpenXR + OSC 経路でトラッカー座標を送る宛先ホスト（通常は 127.0.0.1）。",
            SettingType::String,
            SettingEffect::Live,
            0,
            0,
            1,
            "",
            {},
            JsonValue("127.0.0.1"),
            [](const Settings& s) { return JsonValue(s.oscHost); },
            [](Settings& s, const JsonValue& v) { s.oscHost = v.asString(); },
        },
        {
            "osc_port",
            "ランタイム・OSC",
            "VRChat OSC 送信ポート",
            "VRChat の OSC 受信ポート（既定 9000）。/tracking/trackers/1..5 を送信します。",
            SettingType::Number,
            SettingEffect::Live,
            1.0,
            65535.0,
            1.0,
            "",
            {},
            JsonValue(9000),
            [](const Settings& s) { return JsonValue(s.oscPort); },
            [](Settings& s, const JsonValue& v) { s.oscPort = static_cast<int>(std::llround(v.asNumber())); },
        },
        {
            "osc_send_head",
            "ランタイム・OSC",
            "OSC に頭基準 (/head) を送信",
            "有効にすると /tracking/trackers/head も送り、VRChat 側と座標空間を自動整列します。",
            SettingType::Bool,
            SettingEffect::Live,
            0,
            0,
            1,
            "",
            {},
            JsonValue(true),
            [](const Settings& s) { return JsonValue(s.oscSendHead); },
            [](Settings& s, const JsonValue& v) { s.oscSendHead = v.asBool(); },
        },
        {
            "osc_recv_port",
            "ランタイム・OSC",
            "VRChat OSC 受信ポート (補助)",
            "OpenXR がフォーカス外でトリガーを読めないときに VRChat の GestureWeight を補助受信するポート（既定 9001、0 で無効）。",
            SettingType::Number,
            SettingEffect::Live,
            0.0,
            65535.0,
            1.0,
            "",
            {},
            JsonValue(9001),
            [](const Settings& s) { return JsonValue(s.oscRecvPort); },
            [](Settings& s, const JsonValue& v) { s.oscRecvPort = static_cast<int>(std::llround(v.asNumber())); },
        },
    };
    return specs;
}

const SettingSpec* findSettingSpec(std::string_view key) {
    for (const auto& spec : settingSpecs()) {
        if (spec.key == key)
            return &spec;
    }
    return nullptr;
}

double estimatedSeatedHeight(double height) { return height * (0.80 / 1.70); }

void validateSettings(const Settings& s) {
    for (const auto& spec : settingSpecs()) {
        JsonValue val = spec.get(s);
        if (spec.type == SettingType::Number)
            (void)readNumberValue(spec, val);
        else if (spec.type == SettingType::Enum)
            (void)readEnumValue(spec, val);
        else if (spec.type == SettingType::String)
            validateStringValue(spec, val);
    }
    if (!(s.seatedEyeHeightM > 0 && s.seatedEyeHeightM < s.heightM)) {
        throw std::invalid_argument(
            "Check body height and seated mattress-to-HMD height (seated_eye_height_m must be < height_m)"
        );
    }
}

fs::path configDir() {
    if (auto p = std::getenv("POYASIMU_CONFIG_DIR"); p && *p)
        return fs::path(p);
#ifdef _WIN32
    if (auto p = std::getenv("APPDATA"); p && *p)
        return fs::path(p) / "poyasimu-track";
    if (auto p = std::getenv("LOCALAPPDATA"); p && *p)
        return fs::path(p) / "poyasimu-track";
    if (auto p = std::getenv("USERPROFILE"); p && *p)
        return fs::path(p) / ".config" / "poyasimu-track";
    throw std::runtime_error("APPDATA, LOCALAPPDATA, or USERPROFILE is required");
#else
    if (auto p = std::getenv("XDG_CONFIG_HOME"); p && *p)
        return fs::path(p) / "poyasimu-track";
    if (auto p = std::getenv("HOME"); p && *p)
        return fs::path(p) / ".config/poyasimu-track";
    throw std::runtime_error("HOME or XDG_CONFIG_HOME is required");
#endif
}

fs::path settingsFilePath(const fs::path& dir) { return dir / "settings.json"; }

Settings loadSettings(const fs::path& dir) {
    Settings s;
    const auto path = settingsFilePath(dir);
    if (fs::exists(path)) {
        std::string content = readTextFile(path);
        if (content.empty())
            throw std::runtime_error("Settings file is empty: " + path.string());
        JsonValue root = parseJson(content);
        if (!root.isObject())
            throw std::runtime_error("Settings file must be a JSON object");
        if (const auto* ver = root.find("version")) {
            if (!ver->isNumber() || ver->asNumber() != 1.0)
                throw std::runtime_error("Unsupported settings version");
        }
        for (const auto& spec : settingSpecs()) {
            if (const auto* val = root.find(spec.key))
                assignValidated(spec, s, *val);
        }
        validateSettings(s);
        return s;
    }

    // Legacy file fallback when settings.json does not exist yet
    std::string bodyText = readTextFile(dir / "body");
    if (!bodyText.empty()) {
        if (!(std::istringstream(bodyText) >> s.heightM >> s.seatedEyeHeightM))
            throw std::runtime_error("Invalid body dimensions");
    } else {
        std::string bedText = readTextFile(dir / "bed");
        if (!bedText.empty()) {
            if (!(std::istringstream(bedText) >> s.heightM))
                throw std::runtime_error("Invalid height in previous bed registration");
            s.seatedEyeHeightM = estimatedSeatedHeight(s.heightM);
        }
    }

    std::string curlText = trim(readTextFile(dir / "curl"));
    if (!curlText.empty())
        s.curl = parseStrictNumber(curlText, "curl");

    std::string handsText = trim(readTextFile(dir / "hands"));
    if (!handsText.empty()) {
        if (handsText == "off")
            s.hands = HandsMode::Off;
        else if (handsText == "left")
            s.hands = HandsMode::Left;
        else if (handsText == "right")
            s.hands = HandsMode::Right;
        else
            s.hands = HandsMode::On;
    }

    std::string modeText = trim(readTextFile(dir / "mode"));
    if (modeText == "standing")
        s.mode = TrackMode::Standing;
    else if (modeText == "tracking")
        s.mode = TrackMode::Tracking;

    validateSettings(s);
    return s;
}

void saveSettings(const Settings& s, const fs::path& dir) {
    validateSettings(s);
    fs::create_directories(dir);
    JsonValue root = JsonValue::object();
    root.set("version", JsonValue(1));
    for (const auto& spec : settingSpecs())
        root.set(std::string(spec.key), spec.get(s));

    const auto target = settingsFilePath(dir);
    const auto tmp = dir / ("settings.json." + std::to_string(currentProcessId()) + ".tmp");
    {
        std::ofstream out(tmp);
        out.exceptions(std::ios::badbit | std::ios::failbit);
        out << dumpJson(root, true) << '\n';
        out.close();
    }
    atomicReplaceFile(tmp, target);
}

Settings applySettingsPatch(const Settings& current, const JsonValue& valuesObject) {
    if (!valuesObject.isObject())
        throw std::invalid_argument("Settings payload must be a JSON object");
    Settings next = current;
    for (const auto& [key, val] : valuesObject.asObject()) {
        const auto* spec = findSettingSpec(key);
        if (!spec)
            throw std::invalid_argument("Unknown setting key: " + key);
        assignValidated(*spec, next, val);
    }
    validateSettings(next);
    return next;
}

Settings applySettingString(const Settings& current, std::string_view key, std::string_view rawValue) {
    const auto* spec = findSettingSpec(key);
    if (!spec)
        throw std::invalid_argument("Unknown setting key: " + std::string(key));
    JsonValue val;
    switch (spec->type) {
    case SettingType::Number:
        val = JsonValue(parseStrictNumber(rawValue, key));
        break;
    case SettingType::Enum:
        val = JsonValue(trim(rawValue));
        break;
    case SettingType::Bool: {
        std::string s = trim(rawValue);
        if (s == "true" || s == "1" || s == "on")
            val = JsonValue(true);
        else if (s == "false" || s == "0" || s == "off")
            val = JsonValue(false);
        else
            throw std::invalid_argument("Invalid boolean value for " + std::string(key) + ": " + s);
        break;
    }
    case SettingType::String:
        val = JsonValue(trim(rawValue));
        break;
    }
    Settings next = current;
    assignValidated(*spec, next, val);
    validateSettings(next);
    return next;
}

Settings resetSetting(const Settings& current, std::optional<std::string_view> key) {
    if (!key) {
        Settings defaults;
        validateSettings(defaults);
        return defaults;
    }
    const auto* spec = findSettingSpec(*key);
    if (!spec)
        throw std::invalid_argument("Unknown setting key: " + std::string(*key));
    Settings next = current;
    assignValidated(*spec, next, spec->defaultValue);
    validateSettings(next);
    return next;
}

JsonValue settingsToJson(const Settings& s) {
    JsonValue obj = JsonValue::object();
    for (const auto& spec : settingSpecs())
        obj.set(std::string(spec.key), spec.get(s));
    return obj;
}

JsonValue schemaToJson() {
    JsonValue::Array arr;
    for (const auto& spec : settingSpecs()) {
        JsonValue item = JsonValue::object();
        item.set("key", JsonValue(spec.key));
        item.set("category", JsonValue(spec.category));
        item.set("label", JsonValue(spec.label));
        item.set("description", JsonValue(spec.description));
        item.set("type", JsonValue(typeName(spec.type)));
        item.set("effect", JsonValue(effectName(spec.effect)));
        item.set("default", spec.defaultValue);
        if (spec.type == SettingType::Number) {
            item.set("min", JsonValue(spec.minValue));
            item.set("max", JsonValue(spec.maxValue));
            item.set("step", JsonValue(spec.step));
            item.set("unit", JsonValue(spec.unit));
        } else if (spec.type == SettingType::Enum) {
            JsonValue::Array opts;
            for (const auto& opt : spec.options) {
                JsonValue o = JsonValue::object();
                o.set("value", JsonValue(opt.value));
                o.set("label", JsonValue(opt.label));
                opts.push_back(std::move(o));
            }
            item.set("options", JsonValue(std::move(opts)));
        }
        arr.push_back(std::move(item));
    }
    return JsonValue(std::move(arr));
}

std::string handsModeName(HandsMode mode) {
    switch (mode) {
    case HandsMode::On: return "on";
    case HandsMode::Off: return "off";
    case HandsMode::Left: return "left";
    case HandsMode::Right: return "right";
    }
    return "on";
}

std::string trackModeName(TrackMode mode) {
    switch (mode) {
    case TrackMode::Tracking: return "tracking";
    case TrackMode::Standing: return "standing";
    }
    return "tracking";
}

std::string rollModeName(RollMode mode) {
    switch (mode) {
    case RollMode::Angle: return "angle";
    case RollMode::Shift: return "shift";
    }
    return "angle";
}

std::string spineModelName(SpineModel model) {
    switch (model) {
    case SpineModel::Flex: return "flex";
    case SpineModel::Locked: return "locked";
    }
    return "flex";
}

std::string calTriggerModeName(CalTriggerMode mode) {
    switch (mode) {
    case CalTriggerMode::TouchOrPull: return "touch_or_pull";
    case CalTriggerMode::ShallowPull: return "shallow_pull";
    case CalTriggerMode::TouchOnly: return "touch_only";
    }
    return "touch_or_pull";
}

std::string calTriggerHandsName(CalTriggerHands hands) {
    switch (hands) {
    case CalTriggerHands::Both: return "both";
    case CalTriggerHands::Either: return "either";
    case CalTriggerHands::Left: return "left";
    case CalTriggerHands::Right: return "right";
    }
    return "both";
}

std::string calPoseSourceName(CalPoseSource source) {
    switch (source) {
    case CalPoseSource::Builtin: return "builtin";
    case CalPoseSource::Auto: return "auto";
    case CalPoseSource::Template: return "template";
    }
    return "builtin";
}

std::string runtimeBackendName(RuntimeBackend backend) {
    switch (backend) {
    case RuntimeBackend::Auto: return "auto";
    case RuntimeBackend::OpenXr: return "openxr";
    case RuntimeBackend::OpenVr: return "openvr";
    }
    return "auto";
}

std::string formatSettingValue(const Settings& s, const SettingSpec& spec) {
    JsonValue v = spec.get(s);
    if (v.isString())
        return v.asString();
    return dumpJson(v);
}

}
