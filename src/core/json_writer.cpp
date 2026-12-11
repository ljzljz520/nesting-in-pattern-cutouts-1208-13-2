#include "nest/json_writer.h"

#include <cstdio>
#include <fstream>
#include <utility>

namespace nest {

void JsonWriter::appendEscaped(std::string& out, const std::string& s) {
    for (unsigned char ch : s) {
        switch (ch) {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\b': out += "\\b"; break;
            case '\f': out += "\\f"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default:
                if (ch < 0x20) {
                    char hex[8];
                    std::snprintf(hex, sizeof(hex), "\\u%04x", ch);
                    out += hex;
                } else {
                    out.push_back(static_cast<char>(ch));
                }
        }
    }
}

void JsonWriter::valuePrefix() {
    if (!stack_.empty() && !stack_.back().isObject) {
        if (!stack_.back().first) buf.push_back(',');
        stack_.back().first = false;
    }
}

JsonWriter& JsonWriter::beginObject() {
    valuePrefix();
    buf.push_back('{');
    stack_.push_back({true, true});
    return *this;
}

JsonWriter& JsonWriter::endObject() {
    stack_.pop_back();
    buf.push_back('}');
    return *this;
}

JsonWriter& JsonWriter::beginArray() {
    valuePrefix();
    buf.push_back('[');
    stack_.push_back({false, true});
    return *this;
}

JsonWriter& JsonWriter::endArray() {
    stack_.pop_back();
    buf.push_back(']');
    return *this;
}

JsonWriter& JsonWriter::key(const std::string& k) {
    Ctx& c = stack_.back();
    if (!c.first) buf.push_back(',');
    c.first = false;
    buf.push_back('"');
    appendEscaped(buf, k);
    buf += "\":";
    return *this;
}

JsonWriter& JsonWriter::string(const std::string& v) {
    valuePrefix();
    buf.push_back('"');
    appendEscaped(buf, v);
    buf.push_back('"');
    return *this;
}

JsonWriter& JsonWriter::number(double v, int sig) {
    valuePrefix();
    char tmp[40];
    std::snprintf(tmp, sizeof(tmp), "%.*g", sig, v);
    buf += tmp;
    return *this;
}

JsonWriter& JsonWriter::integer(int64_t v) {
    valuePrefix();
    buf += std::to_string(v);
    return *this;
}

JsonWriter& JsonWriter::boolean(bool v) {
    valuePrefix();
    buf += v ? "true" : "false";
    return *this;
}

JsonWriter& JsonWriter::nullValue() {
    valuePrefix();
    buf += "null";
    return *this;
}

bool writeTextFile(const std::string& path, const std::string& content) {
    std::ofstream f(path, std::ios::binary | std::ios::trunc);
    if (!f) return false;
    f.write(content.data(), static_cast<std::streamsize>(content.size()));
    return f.good();
}

std::string readTextFile(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    if (!f) throw std::runtime_error("cannot open file: " + path);
    std::string s((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    return s;
}

}  // namespace nest
