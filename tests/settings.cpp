#include "platform.hpp"
#include "settings.hpp"
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace fs = std::filesystem;
using namespace poya;

namespace {

void check(bool cond, const char* msg) {
    if (!cond)
        throw std::runtime_error(msg);
}

struct TempDir {
    fs::path path;
    TempDir() {
        path = fs::temp_directory_path()
            / ("poyasimu-settings-test-" + std::to_string(currentProcessId()));
        fs::remove_all(path);
        fs::create_directories(path);
    }
    ~TempDir() { fs::remove_all(path); }
};

void writeRaw(const fs::path& p, const std::string& content) {
    std::ofstream out(p);
    out << content;
}

void testJson() {
    auto parsed = parseJson(
        R"({"text":"hello \"world\"\n\t\u3042\uD83D\uDE00","num":-12.5,"arr":[true,false,null,0]})"
    );
    check(parsed.isObject(), "parsed object");
    check(parsed.find("text")->asString() == "hello \"world\"\n\tあ😀", "unicode and escapes");
    check(parsed.find("num")->asNumber() == -12.5, "negative float");
    const auto& arr = parsed.find("arr")->asArray();
    check(arr.size() == 4 && arr[0].asBool() && !arr[1].asBool() && arr[2].isNull()
              && arr[3].asNumber() == 0.0,
          "array primitives");

    JsonValue special = JsonValue::object();
    special.set("nan", JsonValue(std::numeric_limits<double>::quiet_NaN()));
    special.set("inf", JsonValue(std::numeric_limits<double>::infinity()));
    special.set("neg_zero", JsonValue(-0.0));
    std::string dumped = dumpJson(special);
    check(dumped == R"({"nan":null,"inf":null,"neg_zero":0})", "non-finite and -0 handling");

    bool threw = false;
    try {
        (void)parseJson("{bad}");
    } catch (const std::exception&) {
        threw = true;
    }
    check(threw, "invalid JSON throws");

    threw = false;
    try {
        (void)parseJson("{\"a\":1} trailing");
    } catch (const std::exception&) {
        threw = true;
    }
    check(threw, "trailing JSON throws");

    std::string deep(150, '[');
    deep.append(150, ']');
    threw = false;
    try {
        (void)parseJson(deep);
    } catch (const std::exception&) {
        threw = true;
    }
    check(threw, "deep nesting rejected");
}

void testSettingsSchemaAndPersistence() {
    TempDir tmp;

    auto schema = schemaToJson();
    check(schema.isArray() && schema.asArray().size() == settingSpecs().size()
              && settingSpecs().size() >= 15,
          "schema matches settingSpecs");

    Settings def = loadSettings(tmp.path);
    check(def == Settings {}, "empty directory yields defaults");

    Settings custom;
    custom.heightM = 1.76;
    custom.seatedEyeHeightM = 0.84;
    custom.curl = 0.62;
    custom.hands = HandsMode::Left;
    custom.mode = TrackMode::Standing;
    saveSettings(custom, tmp.path);
    check(fs::exists(settingsFilePath(tmp.path)), "settings.json written");

    Settings loaded = loadSettings(tmp.path);
    check(loaded == custom, "round-trip settings.json");

    // Forward compatibility: unknown keys in settings.json are ignored.
    JsonValue obj = parseJson(
        R"({"version":1,"height_m":1.65,"seated_eye_height_m":0.77,"curl":0.30,"future_flag":true})"
    );
    writeRaw(settingsFilePath(tmp.path), dumpJson(obj, true));
    Settings fwd = loadSettings(tmp.path);
    check(std::abs(fwd.heightM - 1.65) < 1e-9 && std::abs(fwd.curl - 0.30) < 1e-9,
          "unknown future keys ignored");

    // Simultaneous cross-field patch (shrinking height below previous seated_eye_height_m)
    JsonValue shrink = JsonValue::object();
    shrink.set("height_m", JsonValue(0.78));
    shrink.set("seated_eye_height_m", JsonValue(0.36));
    Settings shrunk = applySettingsPatch(custom, shrink);
    check(std::abs(shrunk.heightM - 0.78) < 1e-9 && std::abs(shrunk.seatedEyeHeightM - 0.36) < 1e-9,
          "simultaneous height and seated height patch");

    bool threw = false;
    try {
        JsonValue bad = JsonValue::object();
        bad.set("height_m", JsonValue(0.75));
        bad.set("seated_eye_height_m", JsonValue(0.76));
        (void)applySettingsPatch(custom, bad);
    } catch (const std::exception&) {
        threw = true;
    }
    check(threw, "seated_eye_height_m >= height_m rejected");

    threw = false;
    try {
        (void)applySettingString(custom, "curl", "1.2");
    } catch (const std::exception&) {
        threw = true;
    }
    check(threw, "out-of-range string rejected");

    Settings viaStr = applySettingString(custom, "hands", "right");
    check(viaStr.hands == HandsMode::Right && viaStr.handsMask() == 2, "string enum apply");

    Settings partialReset = resetSetting(custom, "curl");
    check(std::abs(partialReset.curl - 0.45) < 1e-9 && partialReset.hands == HandsMode::Left,
          "single key reset preserves other keys");

    Settings fullReset = resetSetting(custom);
    check(fullReset == Settings {}, "full reset restores all defaults");
}

void testLegacyFallback() {
    TempDir tmp;
    writeRaw(tmp.path / "body", "1.82 0.86\n");
    writeRaw(tmp.path / "curl", "0.70\n");
    writeRaw(tmp.path / "hands", "off\n");
    writeRaw(tmp.path / "mode", "standing\n");

    Settings s = loadSettings(tmp.path);
    check(std::abs(s.heightM - 1.82) < 1e-9 && std::abs(s.seatedEyeHeightM - 0.86) < 1e-9
              && std::abs(s.curl - 0.70) < 1e-9 && s.hands == HandsMode::Off
              && s.mode == TrackMode::Standing,
          "legacy files migrated on load");

    fs::remove(tmp.path / "body");
    writeRaw(tmp.path / "bed", "1.87 0 0 0 0 0 1\n");
    Settings sBed = loadSettings(tmp.path);
    check(std::abs(sBed.heightM - 1.87) < 1e-9
              && std::abs(sBed.seatedEyeHeightM - estimatedSeatedHeight(1.87)) < 1e-9,
          "legacy bed fallback estimates seated height");
}

}

int main() {
    try {
        testJson();
        testSettingsSchemaAndPersistence();
        testLegacyFallback();
        std::cout << "Settings schema, JSON, validation and legacy migration tests passed.\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
    return 0;
}
