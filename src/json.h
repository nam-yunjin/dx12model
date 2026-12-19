#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace dxm::detail {
class Json {
public:
    enum Type { Null, Bool, Number, String, Array, Object };

    static bool Parse(std::string_view text, Json& out);

    Type type = Null;
    double number = 0;
    std::string string;
    std::vector<Json> items;
    std::vector<std::pair<std::string, Json>> members;

    const Json& operator[](const char* key) const;
    const Json& operator[](const std::string& key) const { return (*this)[key.c_str()]; }
    const Json& operator[](size_t index) const;
    size_t Size() const { return items.size(); }
    bool Exists() const { return type != Null; }

    double AsDouble(double fallback = 0) const { return type == Number ? number : fallback; }
    bool AsBool(bool fallback = false) const { return type == Bool ? number != 0 : fallback; }
    size_t AsIndex(size_t fallback = SIZE_MAX) const;
};
}
