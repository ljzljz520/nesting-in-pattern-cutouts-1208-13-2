#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace nest {

// Minimal streaming JSON writer. Usage:
//   JsonWriter j;
//   j.beginObject(); j.key("a").number(1.5); j.key("b").string("x");
//   j.key("arr").beginArray().number(1).number(2).endArray();
//   j.endObject();
class JsonWriter {
public:
    std::string buf;

    JsonWriter& beginObject();
    JsonWriter& endObject();
    JsonWriter& beginArray();
    JsonWriter& endArray();

    JsonWriter& key(const std::string& k);
    JsonWriter& string(const std::string& v);
    JsonWriter& number(double v, int sig = 17);
    JsonWriter& integer(int64_t v);
    JsonWriter& boolean(bool v);
    JsonWriter& nullValue();

    std::string take() { return std::move(buf); }

    static void appendEscaped(std::string& out, const std::string& s);

private:
    struct Ctx { bool isObject; bool first; };
    std::vector<Ctx> stack_;
    void valuePrefix();
};

// Write a JSON file atomically-ish (direct truncate write).
bool writeTextFile(const std::string& path, const std::string& content);
std::string readTextFile(const std::string& path);

}  // namespace nest
