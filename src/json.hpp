#pragma once

#include <cstddef>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

namespace poya {

class JsonValue {
public:
    enum class Type { Null, Bool, Number, String, Array, Object };

    using Array = std::vector<JsonValue>;
    using Object = std::vector<std::pair<std::string, JsonValue>>;

    JsonValue() = default;
    JsonValue(std::nullptr_t) : data_(nullptr) { }
    JsonValue(bool value) : data_(value) { }

    template <typename T>
        requires(std::is_arithmetic_v<std::remove_cvref_t<T>>
                 && !std::is_same_v<std::remove_cvref_t<T>, bool>)
    JsonValue(T value) : data_(static_cast<double>(value)) { }

    JsonValue(const char* value)
        : data_(value ? std::string(value) : std::string()) { }
    JsonValue(std::string_view value) : data_(std::string(value)) { }
    JsonValue(std::string value) : data_(std::move(value)) { }
    JsonValue(Array value) : data_(std::move(value)) { }
    JsonValue(Object value) : data_(std::move(value)) { }

    static JsonValue array(Array value = {}) { return JsonValue(std::move(value)); }
    static JsonValue object(Object value = {}) { return JsonValue(std::move(value)); }

    Type type() const;

    bool isNull() const { return std::holds_alternative<std::nullptr_t>(data_); }
    bool isBool() const { return std::holds_alternative<bool>(data_); }
    bool isNumber() const { return std::holds_alternative<double>(data_); }
    bool isString() const { return std::holds_alternative<std::string>(data_); }
    bool isArray() const { return std::holds_alternative<Array>(data_); }
    bool isObject() const { return std::holds_alternative<Object>(data_); }

    bool asBool() const;
    double asNumber() const;
    const std::string& asString() const;
    const Array& asArray() const;
    Array& asArray();
    const Object& asObject() const;
    Object& asObject();

    const JsonValue* find(std::string_view key) const;
    JsonValue* find(std::string_view key);
    void set(std::string key, JsonValue value);

    bool operator==(const JsonValue&) const = default;

private:
    std::variant<std::nullptr_t, bool, double, std::string, Array, Object> data_ { nullptr };
};

JsonValue parseJson(std::string_view text);
std::string dumpJson(const JsonValue& value, bool pretty = false, int indent = 0);

}
