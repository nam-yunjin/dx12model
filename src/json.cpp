#include "json.h"

#include <charconv>
#include <cmath>
#include <iterator>

namespace dxm::detail {
namespace {
struct Parser {
    const char* p;
    const char* end;
    std::vector<Json> values;
    std::vector<std::pair<std::string, Json>> pairs;

    void Space() { while (p < end && (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r')) ++p; }
    bool Eat(char c)
    {
        Space();
        if (p == end || *p != c) return false;
        ++p;
        return true;
    }
    bool Word(std::string_view w)
    {
        if (size_t(end - p) < w.size() || std::string_view(p, w.size()) != w) return false;
        p += w.size();
        return true;
    }

    bool Hex4(uint32_t& out)
    {
        if (end - p < 4) return false;
        const auto r = std::from_chars(p, p + 4, out, 16);
        if (r.ptr != p + 4 || r.ec != std::errc{}) return false;
        p += 4;
        return true;
    }

    static void AppendUtf8(std::string& out, uint32_t u)
    {
        if (u < 0x80) {
            out += char(u);
            return;
        }
        static const uint32_t kLead[] = {0, 0xC0, 0xE0, 0xF0};
        const int extra = u < 0x800 ? 1 : u < 0x10000 ? 2 : 3;
        out += char(kLead[extra] | u >> (6 * extra));
        for (int i = extra - 1; i >= 0; --i) out += char(0x80 | (u >> (6 * i) & 0x3F));
    }

    bool Text(std::string& out)
    {
        while (p < end && *p != '"') {
            if (static_cast<unsigned char>(*p) < 0x20) return false;
            if (*p != '\\') { // the plain run up to the next quote or escape, in one go
                const char* run = p;
                while (p < end && *p != '"' && *p != '\\' && static_cast<unsigned char>(*p) >= 0x20) ++p;
                out.append(run, p);
                continue;
            }
            if (++p == end) return false;
            switch (const char c = *p++) {
            case '"': case '\\': case '/': out += c; break;
            case 'b': out += '\b'; break;
            case 'f': out += '\f'; break;
            case 'n': out += '\n'; break;
            case 'r': out += '\r'; break;
            case 't': out += '\t'; break;
            case 'u': {
                uint32_t u = 0, low = 0;
                if (!Hex4(u)) return false;
                if (u >= 0xD800 && u < 0xDC00) {
                    if (!Word("\\u") || !Hex4(low) || low < 0xDC00 || low > 0xDFFF) return false;
                    u = 0x10000 + ((u - 0xD800) << 10) + (low - 0xDC00);
                } else if (u >= 0xDC00 && u <= 0xDFFF) {
                    return false;
                }
                AppendUtf8(out, u);
                break;
            }
            default: return false;
            }
        }
        if (p == end) return false;
        ++p;
        return true;
    }

    bool Value(Json& v, int depth)
    {
        Space();
        if (p == end || depth > 64) return false;
        // The children of an array or object are gathered on one shared stack and moved over when the closing
        // bracket shows how many there are, so that no array is copied again and again as it grows.
        if (Eat('{')) {
            v.type = Json::Object;
            if (Eat('}')) return true;
            const size_t first = pairs.size();
            do {
                std::pair<std::string, Json> member;
                if (!Eat('"') || !Text(member.first) || !Eat(':') || !Value(member.second, depth + 1)) return false;
                pairs.push_back(std::move(member));
            } while (Eat(','));
            v.members.assign(std::make_move_iterator(pairs.begin() + std::ptrdiff_t(first)), std::make_move_iterator(pairs.end()));
            pairs.resize(first);
            return Eat('}');
        }
        if (Eat('[')) {
            v.type = Json::Array;
            if (Eat(']')) return true;
            const size_t first = values.size();
            do {
                Json item;
                if (!Value(item, depth + 1)) return false;
                values.push_back(std::move(item));
            } while (Eat(','));
            v.items.assign(std::make_move_iterator(values.begin() + std::ptrdiff_t(first)), std::make_move_iterator(values.end()));
            values.resize(first);
            return Eat(']');
        }
        if (Eat('"')) {
            v.type = Json::String;
            return Text(v.string);
        }
        if (Word("null")) return true;
        if (Word("true")) {
            v.type = Json::Bool;
            v.number = 1;
            return true;
        }
        if (Word("false")) {
            v.type = Json::Bool;
            return true;
        }
        if (*p != '-' && (*p < '0' || *p > '9')) return false;
        v.type = Json::Number;
        const auto r = std::from_chars(p, end, v.number); // unlike strtod, ignores the locale
        if (r.ptr == p || !std::isfinite(v.number)) return false;
        p = r.ptr;
        return true;
    }
};

const Json kNull;
}

bool Json::Parse(std::string_view text, Json& out)
{
    out = {};
    Parser parser{text.data(), text.data() + text.size(), {}, {}};
    if (!parser.Value(out, 0)) return false;
    parser.Space();
    return parser.p == parser.end;
}

const Json& Json::operator[](const char* key) const
{
    for (const auto& [name, value] : members)
        if (name == key) return value;
    return kNull;
}

const Json& Json::operator[](size_t index) const { return index < items.size() ? items[index] : kNull; }

size_t Json::AsIndex(size_t fallback) const
{
    return type == Number && number >= 0 && number < 9007199254740992.0 && number == std::floor(number) ? size_t(number) : fallback;
}
}
