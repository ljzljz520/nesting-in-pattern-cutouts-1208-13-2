#pragma once

#include <cctype>
#include <cmath>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

namespace nest {

struct JVal {
    enum Type { NUL, BOOL, NUM, STR, ARR, OBJ } type = NUL;
    bool b = false;
    double num = 0.0;
    std::string str;
    std::vector<JVal> arr;
    std::map<std::string, JVal> obj;

    bool isObj() const { return type == OBJ; }
    bool isArr() const { return type == ARR; }
    bool isNum() const { return type == NUM; }
    bool isStr() const { return type == STR; }

    const JVal& at(const std::string& k) const {
        auto it = obj.find(k);
        if (it == obj.end()) throw std::runtime_error("json missing key: " + k);
        return it->second;
    }
    const JVal* find(const std::string& k) const {
        auto it = obj.find(k);
        return it == obj.end() ? nullptr : &it->second;
    }
    double asNum(double dflt = 0.0) const { return type == NUM ? num : dflt; }
    int64_t asInt(int64_t dflt = 0) const { return type == NUM ? static_cast<int64_t>(std::llround(num)) : dflt; }
    bool asBool(bool dflt = false) const { return type == BOOL ? b : dflt; }
    const std::string& asStr() const { return str; }
};

class JsonParser {
public:
    explicit JsonParser(const std::string& s) : s_(s) {}

    JVal parse() {
        skipWs();
        JVal v = parseValue();
        skipWs();
        if (pos_ != s_.size()) throw std::runtime_error("json trailing data at " + std::to_string(pos_));
        return v;
    }

private:
    const std::string& s_;
    size_t pos_ = 0;

    [[noreturn]] void fail(const std::string& msg) {
        throw std::runtime_error("json parse error at " + std::to_string(pos_) + ": " + msg);
    }

    char peek() const { return pos_ < s_.size() ? s_[pos_] : '\0'; }
    char get() { return pos_ < s_.size() ? s_[pos_++] : '\0'; }

    void skipWs() {
        while (pos_ < s_.size() && (s_[pos_] == ' ' || s_[pos_] == '\t' ||
                                    s_[pos_] == '\n' || s_[pos_] == '\r'))
            ++pos_;
    }

    JVal parseValue() {
        skipWs();
        char c = peek();
        if (c == '{') return parseObject();
        if (c == '[') return parseArray();
        if (c == '"') { JVal v; v.type = JVal::STR; v.str = parseString(); return v; }
        if (c == 't' || c == 'f') return parseBool();
        if (c == 'n') return parseNull();
        return parseNumber();
    }

    JVal parseObject() {
        JVal v;
        v.type = JVal::OBJ;
        get();  // {
        skipWs();
        if (peek() == '}') { get(); return v; }
        while (true) {
            skipWs();
            if (peek() != '"') fail("expected string key");
            std::string key = parseString();
            skipWs();
            if (get() != ':') fail("expected ':'");
            JVal val = parseValue();
            v.obj.emplace(std::move(key), std::move(val));
            skipWs();
            char c = get();
            if (c == '}') break;
            if (c != ',') fail("expected ',' or '}'");
        }
        return v;
    }

    JVal parseArray() {
        JVal v;
        v.type = JVal::ARR;
        get();  // [
        skipWs();
        if (peek() == ']') { get(); return v; }
        while (true) {
            v.arr.push_back(parseValue());
            skipWs();
            char c = get();
            if (c == ']') break;
            if (c != ',') fail("expected ',' or ']'");
        }
        return v;
    }

    std::string parseString() {
        get();  // opening quote
        std::string out;
        while (true) {
            if (pos_ >= s_.size()) fail("unterminated string");
            char c = get();
            if (c == '"') break;
            if (c == '\\') {
                char e = get();
                switch (e) {
                    case '"': out.push_back('"'); break;
                    case '\\': out.push_back('\\'); break;
                    case '/': out.push_back('/'); break;
                    case 'b': out.push_back('\b'); break;
                    case 'f': out.push_back('\f'); break;
                    case 'n': out.push_back('\n'); break;
                    case 'r': out.push_back('\r'); break;
                    case 't': out.push_back('\t'); break;
                    case 'u': {
                        if (pos_ + 4 > s_.size()) fail("bad \\u");
                        unsigned code = 0;
                        for (int i = 0; i < 4; ++i) {
                            char h = get();
                            code <<= 4;
                            if (h >= '0' && h <= '9') code |= static_cast<unsigned>(h - '0');
                            else if (h >= 'a' && h <= 'f') code |= static_cast<unsigned>(h - 'a' + 10);
                            else if (h >= 'A' && h <= 'F') code |= static_cast<unsigned>(h - 'A' + 10);
                            else fail("bad hex");
                        }
                        if (code < 0x80) out.push_back(static_cast<char>(code));
                        else if (code < 0x800) {
                            out.push_back(static_cast<char>(0xC0 | (code >> 6)));
                            out.push_back(static_cast<char>(0x80 | (code & 0x3F)));
                        } else {
                            out.push_back(static_cast<char>(0xE0 | (code >> 12)));
                            out.push_back(static_cast<char>(0x80 | ((code >> 6) & 0x3F)));
                            out.push_back(static_cast<char>(0x80 | (code & 0x3F)));
                        }
                        break;
                    }
                    default: out.push_back(e); break;
                }
            } else {
                out.push_back(c);
            }
        }
        return out;
    }

    JVal parseBool() {
        if (s_.compare(pos_, 4, "true") == 0) { pos_ += 4; JVal v; v.type = JVal::BOOL; v.b = true; return v; }
        if (s_.compare(pos_, 5, "false") == 0) { pos_ += 5; JVal v; v.type = JVal::BOOL; v.b = false; return v; }
        fail("bad literal");
    }

    JVal parseNull() {
        if (s_.compare(pos_, 4, "null") == 0) { pos_ += 4; return JVal{}; }
        fail("bad literal");
    }

    JVal parseNumber() {
        size_t start = pos_;
        if (peek() == '-' || peek() == '+') ++pos_;
        while (pos_ < s_.size()) {
            char c = s_[pos_];
            if (std::isdigit(static_cast<unsigned char>(c)) || c == '.' || c == 'e' || c == 'E' || c == '+' || c == '-')
                ++pos_;
            else break;
        }
        JVal v;
        v.type = JVal::NUM;
        v.num = std::stod(s_.substr(start, pos_ - start));
        return v;
    }
};

inline JVal parseJson(const std::string& s) { return JsonParser(s).parse(); }

}  // namespace nest
