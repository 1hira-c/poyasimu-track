#include "json.hpp"
#include <cctype>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <cstdio>

namespace poya {

namespace {

constexpr int kMaxJsonDepth = 64;

[[noreturn]] void throwTypeError(const char* expected) {
    throw std::runtime_error(std::string("JSON type mismatch: expected ") + expected);
}

void appendUtf8(std::string& out, uint32_t cp) {
    if (cp <= 0x7F) {
        out.push_back(static_cast<char>(cp));
    } else if (cp <= 0x7FF) {
        out.push_back(static_cast<char>(0xC0 | (cp >> 6)));
        out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
    } else if (cp <= 0xFFFF) {
        out.push_back(static_cast<char>(0xE0 | (cp >> 12)));
        out.push_back(static_cast<char>(0x80 | ((cp >> 6) & 0x3F)));
        out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
    } else if (cp <= 0x10FFFF) {
        out.push_back(static_cast<char>(0xF0 | (cp >> 18)));
        out.push_back(static_cast<char>(0x80 | ((cp >> 12) & 0x3F)));
        out.push_back(static_cast<char>(0x80 | ((cp >> 6) & 0x3F)));
        out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
    } else {
        throw std::runtime_error("Invalid Unicode code point in JSON");
    }
}

class Parser {
public:
    explicit Parser(std::string_view input) : input_(input) { }

    JsonValue parse() {
        skipWs();
        JsonValue v = parseValue(0);
        skipWs();
        if (pos_ != input_.size())
            throw std::runtime_error("Unexpected trailing characters in JSON");
        return v;
    }

private:
    std::string_view input_;
    size_t pos_ { 0 };

    void skipWs() {
        while (pos_ < input_.size()) {
            char c = input_[pos_];
            if (c == ' ' || c == '\t' || c == '\n' || c == '\r')
                ++pos_;
            else
                break;
        }
    }

    char peek() const {
        if (pos_ >= input_.size())
            throw std::runtime_error("Unexpected end of JSON input");
        return input_[pos_];
    }

    char get() {
        char c = peek();
        ++pos_;
        return c;
    }

    bool consumeLiteral(std::string_view lit) {
        if (input_.substr(pos_, lit.size()) == lit) {
            pos_ += lit.size();
            return true;
        }
        return false;
    }

    uint32_t parseHex4() {
        if (pos_ + 4 > input_.size())
            throw std::runtime_error("Truncated unicode escape in JSON");
        uint32_t val = 0;
        for (int i = 0; i < 4; ++i) {
            char c = input_[pos_++];
            val <<= 4;
            if (c >= '0' && c <= '9')
                val |= static_cast<uint32_t>(c - '0');
            else if (c >= 'a' && c <= 'f')
                val |= static_cast<uint32_t>(c - 'a' + 10);
            else if (c >= 'A' && c <= 'F')
                val |= static_cast<uint32_t>(c - 'A' + 10);
            else
                throw std::runtime_error("Invalid hex digit in unicode escape");
        }
        return val;
    }

    std::string parseString() {
        if (get() != '"')
            throw std::runtime_error("Expected '\"' in JSON");
        std::string out;
        while (pos_ < input_.size()) {
            unsigned char uc = static_cast<unsigned char>(input_[pos_++]);
            if (uc == '"')
                return out;
            if (uc < 0x20)
                throw std::runtime_error("Unescaped control character in JSON string");
            if (uc != '\\') {
                out.push_back(static_cast<char>(uc));
                continue;
            }
            char esc = get();
            switch (esc) {
            case '"': out.push_back('"'); break;
            case '\\': out.push_back('\\'); break;
            case '/': out.push_back('/'); break;
            case 'b': out.push_back('\b'); break;
            case 'f': out.push_back('\f'); break;
            case 'n': out.push_back('\n'); break;
            case 'r': out.push_back('\r'); break;
            case 't': out.push_back('\t'); break;
            case 'u': {
                uint32_t cp = parseHex4();
                if (cp >= 0xD800 && cp <= 0xDBFF) {
                    if (pos_ + 2 > input_.size() || input_[pos_] != '\\' || input_[pos_ + 1] != 'u')
                        throw std::runtime_error("Unpaired high surrogate in JSON string");
                    pos_ += 2;
                    uint32_t low = parseHex4();
                    if (low < 0xDC00 || low > 0xDFFF)
                        throw std::runtime_error("Invalid low surrogate in JSON string");
                    cp = 0x10000 + (((cp - 0xD800) << 10) | (low - 0xDC00));
                } else if (cp >= 0xDC00 && cp <= 0xDFFF) {
                    throw std::runtime_error("Unexpected low surrogate in JSON string");
                }
                appendUtf8(out, cp);
                break;
            }
            default:
                throw std::runtime_error("Invalid escape sequence in JSON string");
            }
        }
        throw std::runtime_error("Unterminated JSON string");
    }

    JsonValue parseNumber() {
        const size_t start = pos_;
        if (pos_ < input_.size() && input_[pos_] == '-')
            ++pos_;
        if (pos_ >= input_.size())
            throw std::runtime_error("Invalid JSON number");
        if (input_[pos_] == '0') {
            ++pos_;
        } else if (input_[pos_] >= '1' && input_[pos_] <= '9') {
            while (pos_ < input_.size() && input_[pos_] >= '0' && input_[pos_] <= '9')
                ++pos_;
        } else {
            throw std::runtime_error("Invalid JSON number");
        }
        if (pos_ < input_.size() && input_[pos_] == '.') {
            ++pos_;
            if (pos_ >= input_.size() || input_[pos_] < '0' || input_[pos_] > '9')
                throw std::runtime_error("Invalid fractional part in JSON number");
            while (pos_ < input_.size() && input_[pos_] >= '0' && input_[pos_] <= '9')
                ++pos_;
        }
        if (pos_ < input_.size() && (input_[pos_] == 'e' || input_[pos_] == 'E')) {
            ++pos_;
            if (pos_ < input_.size() && (input_[pos_] == '+' || input_[pos_] == '-'))
                ++pos_;
            if (pos_ >= input_.size() || input_[pos_] < '0' || input_[pos_] > '9')
                throw std::runtime_error("Invalid exponent in JSON number");
            while (pos_ < input_.size() && input_[pos_] >= '0' && input_[pos_] <= '9')
                ++pos_;
        }
        double value = 0;
        const auto [ptr, ec]
            = std::from_chars(input_.data() + start, input_.data() + pos_, value);
        if (ec != std::errc() || ptr != input_.data() + pos_ || !std::isfinite(value))
            throw std::runtime_error("JSON number out of range");
        return JsonValue(value);
    }

    JsonValue parseArray(int depth) {
        get(); // '['
        JsonValue::Array arr;
        skipWs();
        if (peek() == ']') {
            get();
            return JsonValue(std::move(arr));
        }
        while (true) {
            skipWs();
            arr.push_back(parseValue(depth + 1));
            skipWs();
            char c = get();
            if (c == ']')
                break;
            if (c != ',')
                throw std::runtime_error("Expected ',' or ']' in JSON array");
        }
        return JsonValue(std::move(arr));
    }

    JsonValue parseObject(int depth) {
        get(); // '{'
        JsonValue::Object obj;
        skipWs();
        if (peek() == '}') {
            get();
            return JsonValue(std::move(obj));
        }
        while (true) {
            skipWs();
            std::string key = parseString();
            skipWs();
            if (get() != ':')
                throw std::runtime_error("Expected ':' in JSON object");
            skipWs();
            JsonValue val = parseValue(depth + 1);
            // Replace if duplicate key to keep last-wins semantics while preserving order
            bool updated = false;
            for (auto& [k, existing] : obj) {
                if (k == key) {
                    existing = std::move(val);
                    updated = true;
                    break;
                }
            }
            if (!updated)
                obj.emplace_back(std::move(key), std::move(val));
            skipWs();
            char c = get();
            if (c == '}')
                break;
            if (c != ',')
                throw std::runtime_error("Expected ',' or '}' in JSON object");
        }
        return JsonValue(std::move(obj));
    }

    JsonValue parseValue(int depth) {
        if (depth > kMaxJsonDepth)
            throw std::runtime_error("JSON nesting depth exceeded");
        skipWs();
        char c = peek();
        switch (c) {
        case 'n':
            if (consumeLiteral("null"))
                return JsonValue(nullptr);
            throw std::runtime_error("Invalid token in JSON");
        case 't':
            if (consumeLiteral("true"))
                return JsonValue(true);
            throw std::runtime_error("Invalid token in JSON");
        case 'f':
            if (consumeLiteral("false"))
                return JsonValue(false);
            throw std::runtime_error("Invalid token in JSON");
        case '"':
            return JsonValue(parseString());
        case '[':
            return parseArray(depth);
        case '{':
            return parseObject(depth);
        default:
            if (c == '-' || (c >= '0' && c <= '9'))
                return parseNumber();
            throw std::runtime_error("Unexpected character in JSON");
        }
    }
};

void appendEscaped(std::string& out, std::string_view s) {
    out.push_back('"');
    for (unsigned char c : s) {
        switch (c) {
        case '"': out.append("\\\""); break;
        case '\\': out.append("\\\\"); break;
        case '\b': out.append("\\b"); break;
        case '\f': out.append("\\f"); break;
        case '\n': out.append("\\n"); break;
        case '\r': out.append("\\r"); break;
        case '\t': out.append("\\t"); break;
        default:
            if (c < 0x20) {
                char buf[7];
                std::snprintf(buf, sizeof(buf), "\\u%04x", static_cast<unsigned>(c));
                out.append(buf);
            } else {
                out.push_back(static_cast<char>(c));
            }
            break;
        }
    }
    out.push_back('"');
}

void dumpImpl(std::string& out, const JsonValue& v, bool pretty, int indent) {
    switch (v.type()) {
    case JsonValue::Type::Null:
        out.append("null");
        break;
    case JsonValue::Type::Bool:
        out.append(v.asBool() ? "true" : "false");
        break;
    case JsonValue::Type::Number: {
        double d = v.asNumber();
        if (!std::isfinite(d)) {
            out.append("null");
            break;
        }
        if (d == 0.0)
            d = 0.0; // avoid "-0"
        char buf[64];
        auto [ptr, ec] = std::to_chars(buf, buf + sizeof(buf), d);
        if (ec != std::errc()) {
            out.append("null");
        } else {
            out.append(buf, static_cast<size_t>(ptr - buf));
        }
        break;
    }
    case JsonValue::Type::String:
        appendEscaped(out, v.asString());
        break;
    case JsonValue::Type::Array: {
        const auto& arr = v.asArray();
        if (arr.empty()) {
            out.append("[]");
            break;
        }
        out.push_back('[');
        for (size_t i = 0; i < arr.size(); ++i) {
            if (i > 0)
                out.push_back(',');
            if (pretty) {
                out.push_back('\n');
                out.append(static_cast<size_t>((indent + 1) * 2), ' ');
            }
            dumpImpl(out, arr[i], pretty, indent + 1);
        }
        if (pretty) {
            out.push_back('\n');
            out.append(static_cast<size_t>(indent * 2), ' ');
        }
        out.push_back(']');
        break;
    }
    case JsonValue::Type::Object: {
        const auto& obj = v.asObject();
        if (obj.empty()) {
            out.append("{}");
            break;
        }
        out.push_back('{');
        for (size_t i = 0; i < obj.size(); ++i) {
            if (i > 0)
                out.push_back(',');
            if (pretty) {
                out.push_back('\n');
                out.append(static_cast<size_t>((indent + 1) * 2), ' ');
            }
            appendEscaped(out, obj[i].first);
            out.append(pretty ? ": " : ":");
            dumpImpl(out, obj[i].second, pretty, indent + 1);
        }
        if (pretty) {
            out.push_back('\n');
            out.append(static_cast<size_t>(indent * 2), ' ');
        }
        out.push_back('}');
        break;
    }
    }
}

}

JsonValue::Type JsonValue::type() const {
    if (isNull())
        return Type::Null;
    if (isBool())
        return Type::Bool;
    if (isNumber())
        return Type::Number;
    if (isString())
        return Type::String;
    if (isArray())
        return Type::Array;
    return Type::Object;
}

bool JsonValue::asBool() const {
    if (auto* p = std::get_if<bool>(&data_))
        return *p;
    throwTypeError("bool");
}

double JsonValue::asNumber() const {
    if (auto* p = std::get_if<double>(&data_))
        return *p;
    throwTypeError("number");
}

const std::string& JsonValue::asString() const {
    if (auto* p = std::get_if<std::string>(&data_))
        return *p;
    throwTypeError("string");
}

const JsonValue::Array& JsonValue::asArray() const {
    if (auto* p = std::get_if<Array>(&data_))
        return *p;
    throwTypeError("array");
}

JsonValue::Array& JsonValue::asArray() {
    if (auto* p = std::get_if<Array>(&data_))
        return *p;
    throwTypeError("array");
}

const JsonValue::Object& JsonValue::asObject() const {
    if (auto* p = std::get_if<Object>(&data_))
        return *p;
    throwTypeError("object");
}

JsonValue::Object& JsonValue::asObject() {
    if (auto* p = std::get_if<Object>(&data_))
        return *p;
    throwTypeError("object");
}

const JsonValue* JsonValue::find(std::string_view key) const {
    if (auto* obj = std::get_if<Object>(&data_)) {
        for (const auto& [k, v] : *obj)
            if (k == key)
                return &v;
    }
    return nullptr;
}

JsonValue* JsonValue::find(std::string_view key) {
    if (auto* obj = std::get_if<Object>(&data_)) {
        for (auto& [k, v] : *obj)
            if (k == key)
                return &v;
    }
    return nullptr;
}

void JsonValue::set(std::string key, JsonValue value) {
    auto& obj = asObject();
    for (auto& [k, existing] : obj) {
        if (k == key) {
            existing = std::move(value);
            return;
        }
    }
    obj.emplace_back(std::move(key), std::move(value));
}

JsonValue parseJson(std::string_view text) { return Parser(text).parse(); }

std::string dumpJson(const JsonValue& value, bool pretty, int indent) {
    std::string out;
    dumpImpl(out, value, pretty, indent);
    return out;
}

}
