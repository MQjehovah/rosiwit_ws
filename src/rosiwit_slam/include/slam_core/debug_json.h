// ============================================================================
// debug_json.h — 调试 JSON 写入器 (纯计算, 无 ROS; header-only)
//
// 用途: /slam/debug/state (2026-12-06)。原来手拼的字符串流键名缩写、布尔是 0/1、
// 状态是数字, 而且 NaN 会写出非法 JSON。这里只做三件事:
//   1. JsonWriter     —— 流式写**带格式**的 JSON (2 空格缩进, "key": value);
//   2. jsonNumber     —— 最多 N 位小数、去掉尾零; 非有限值输出 null;
//   3. reindentJson   —— 把别处生成的 (压缩的) JSON 重新缩进, 可只取最外层对象的成员
//                        (把另一个模块的 JSON 并进当前文档), 同时校验它合法。
//
// 缩进约定: level = 值本身所在的嵌套深度, 它的成员在 level+1。顶层文档 level = 0。
// ============================================================================
#pragma once

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace rosiwit_slam {

/// 最多 prec 位小数、去掉尾零的十进制文本; 非有限值 -> "null"
inline std::string jsonNumber(double v, int prec = 3) {
    if (!std::isfinite(v)) return "null";
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.*f", prec < 0 ? 0 : (prec > 12 ? 12 : prec), v);
    std::string s(buf);
    if (s.find('.') != std::string::npos) {
        while (!s.empty() && s.back() == '0') s.pop_back();
        if (!s.empty() && s.back() == '.') s.pop_back();
    }
    if (s == "-0") s = "0";
    return s;
}

/// JSON 字符串字面量 (含引号)。只转义必须转义的: " \ 和 < 0x20 的控制字符 (\u00XX)。
/// UTF-8 多字节 (中文等) 原样输出。
inline std::string jsonString(const std::string& s) {
    std::string out;
    out.reserve(s.size() + 2);
    out += '"';
    for (unsigned char c : s) {
        switch (c) {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\n': out += "\\n"; break;
            case '\t': out += "\\t"; break;
            case '\r': out += "\\r"; break;
            case '\b': out += "\\b"; break;
            case '\f': out += "\\f"; break;
            default:
                if (c < 0x20) {
                    char buf[8];
                    std::snprintf(buf, sizeof(buf), "\\u%04x", c);
                    out += buf;
                } else {
                    out += static_cast<char>(c);
                }
        }
    }
    out += '"';
    return out;
}

/// 流式写入器。用法:
///   JsonWriter w;
///   w.beginObject().integer("a", 1).beginObject("b").str("c", "z").endObject().endObject();
///   w.str();
class JsonWriter {
public:
    /// level: 顶层值所在的嵌套深度 (嵌进别人的文档时 > 0), 见文件头的缩进约定
    explicit JsonWriter(int level = 0) : level_(level) {}

    JsonWriter& beginObject() {
        elementPrefix();
        out_ += '{';
        stack_.push_back(Scope{'}'});
        return *this;
    }
    JsonWriter& beginObject(const std::string& key) { member(key); return beginObject(); }
    JsonWriter& endObject() { return closeScope(); }

    JsonWriter& beginArray() {
        elementPrefix();
        out_ += '[';
        stack_.push_back(Scope{']'});
        return *this;
    }
    JsonWriter& beginArray(const std::string& key) { member(key); return beginArray(); }
    JsonWriter& endArray() { return closeScope(); }

    /// 数组元素: 数字
    JsonWriter& value(double v, int prec = 3) {
        elementPrefix();
        out_ += jsonNumber(v, prec);
        return *this;
    }

    /// 数组元素: 字符串
    JsonWriter& value(const std::string& v) {
        elementPrefix();
        out_ += jsonString(v);
        return *this;
    }

    /// 已是合法 JSON 值文本的字段 (jsonString(...) / "null" / "true" / 数字)
    JsonWriter& field(const std::string& key, const std::string& rawValue) {
        member(key);
        out_ += rawValue;
        afterKey_ = false;
        return *this;
    }
    JsonWriter& str(const std::string& key, const std::string& value) {
        return field(key, jsonString(value));
    }
    JsonWriter& num(const std::string& key, double value, int prec = 3) {
        return field(key, jsonNumber(value, prec));
    }
    JsonWriter& integer(const std::string& key, long long value) {
        return field(key, std::to_string(value));
    }
    JsonWriter& boolean(const std::string& key, bool value) {
        return field(key, value ? "true" : "false");
    }

    /// 把别处生成、已用 reindentJson(..., memberLevel() - 1, true, ...) 缩进好的成员序列并进当前对象。
    /// 片段首尾不带换行; 空片段什么都不加。
    JsonWriter& rawMembers(const std::string& members) {
        if (members.empty()) return *this;
        if (stack_.empty()) {
            out_ += members;
            return *this;
        }
        Scope& s = stack_.back();
        out_ += s.empty ? "\n" : ",\n";
        out_ += members;
        s.empty = false;
        return *this;
    }

    const std::string& str() const { return out_; }
    /// 当前最内层未闭合对象的成员所在深度 (把别人的 JSON 并进来时用)
    int memberLevel() const { return level_ + static_cast<int>(stack_.size()); }

private:
    struct Scope {
        char close;
        bool empty = true;
    };

    static std::string indent(int depth) {
        return std::string(static_cast<size_t>(depth > 0 ? 2 * depth : 0), ' ');
    }

    /// 新元素的前缀 (换行 + 缩进)。紧跟在 "key": 之后写的值不需要。
    void elementPrefix() {
        if (afterKey_) {
            afterKey_ = false;
            return;
        }
        if (stack_.empty()) return;                       // 顶层值: 不加前缀
        Scope& s = stack_.back();
        out_ += s.empty ? "\n" : ",\n";
        out_ += indent(level_ + static_cast<int>(stack_.size()));
        s.empty = false;
    }

    /// 写成员的 "key": 部分
    void member(const std::string& key) {
        elementPrefix();
        out_ += jsonString(key);
        out_ += ": ";
        afterKey_ = true;
    }

    JsonWriter& closeScope() {
        if (stack_.empty()) return *this;                 // 调用方写错: 不崩
        const bool empty = stack_.back().empty;
        const char close = stack_.back().close;
        stack_.pop_back();
        if (!empty) {
            out_ += '\n';
            out_ += indent(level_ + static_cast<int>(stack_.size()));   // 右括号回到本值所在的深度
        }
        out_ += close;
        return *this;
    }

    std::vector<Scope> stack_;
    std::string out_;
    int level_ = 0;
    bool afterKey_ = false;
};

namespace debug_json_detail {

inline bool isSpace(char c) { return c == ' ' || c == '\t' || c == '\n' || c == '\r'; }

/// 递归下降: 校验 JSON 文本并按深度重新输出 (字符串原样拷贝, 不二次转义)。
struct Reprinter {
    const std::string& in;
    std::string out;
    std::size_t i = 0;

    explicit Reprinter(const std::string& s) : in(s) {}

    static std::string indent(int depth) {
        return std::string(static_cast<size_t>(depth > 0 ? 2 * depth : 0), ' ');
    }
    void ws() { while (i < in.size() && isSpace(in[i])) ++i; }
    bool at(char c) const { return i < in.size() && in[i] == c; }
    bool eat(char c) {
        if (!at(c)) return false;
        ++i;
        return true;
    }

    bool parseString() {
        if (!eat('"')) return false;
        const std::size_t start = i - 1;
        while (i < in.size()) {
            const unsigned char c = static_cast<unsigned char>(in[i]);
            if (c == '"') {
                ++i;
                out += in.substr(start, i - start);
                return true;
            }
            if (c == '\\') {
                if (i + 1 >= in.size()) return false;
                const char e = in[i + 1];
                if (e == 'u') {
                    if (i + 5 >= in.size()) return false;
                    for (int k = 0; k < 4; ++k) {
                        const char h = in[i + 2 + k];
                        const bool hex = (h >= '0' && h <= '9') || (h >= 'a' && h <= 'f') ||
                                         (h >= 'A' && h <= 'F');
                        if (!hex) return false;
                    }
                    i += 6;
                } else if (e == '"' || e == '\\' || e == '/' || e == 'b' || e == 'f' ||
                           e == 'n' || e == 'r' || e == 't') {
                    i += 2;
                } else {
                    return false;
                }
                continue;
            }
            if (c < 0x20) return false;                  // 字符串里的裸控制字符不合法
            ++i;
        }
        return false;                                    // 没有结束引号
    }

    bool parseNumber() {
        const std::size_t start = i;
        while (i < in.size()) {
            const char c = in[i];
            const bool numChar = (c >= '0' && c <= '9') || c == '-' || c == '+' || c == '.' ||
                                 c == 'e' || c == 'E';
            if (!numChar) break;
            ++i;
        }
        if (i == start) return false;
        out += in.substr(start, i - start);
        return true;
    }

    bool parseLiteral(const char* lit) {
        const std::size_t n = std::char_traits<char>::length(lit);
        if (in.compare(i, n, lit) != 0) return false;
        i += n;
        out += lit;
        return true;
    }

    bool parseValue(int depth);

    /// 对象成员序列 (不含外层括号), 成员在 depth 层。调用方已吃过 '{'。空对象不输出任何内容。
    bool parseMembers(int depth) {
        ws();
        if (at('}')) return true;
        bool first = true;
        for (;;) {
            ws();
            prefix(first);
            out += indent(depth);
            if (!parseString()) return false;
            out += ": ";
            ws();
            if (!eat(':')) return false;                // 输入里的冒号
            ws();
            if (!parseValue(depth)) return false;       // 值和成员行在同一深度
            first = false;
            ws();
            if (!eat(',')) break;
        }
        return true;
    }

    /// 数组元素序列 (不含外层括号), 元素在 depth 层。调用方已吃过 '['。空数组不输出任何内容。
    bool parseItems(int depth) {
        ws();
        if (at(']')) return true;
        bool first = true;
        for (;;) {
            ws();
            prefix(first);
            out += indent(depth);
            if (!parseValue(depth)) return false;
            first = false;
            ws();
            if (!eat(',')) break;
        }
        return true;
    }

    /// 元素之间的分隔: 第一个元素前换行 (输出的最开头不换行, 并进别人的文档时用), 其余 ",\n"
    void prefix(bool first) {
        if (!first) out += ",\n";
        else if (!out.empty()) out += '\n';
    }
};

/// depth = 这个值所在的嵌套深度 (成员在 depth+1)
inline bool Reprinter::parseValue(int depth) {
    ws();
    if (i >= in.size()) return false;
    const char c = in[i];
    if (c == '{' || c == '[') {
        const bool isObject = (c == '{');
        ++i;
        out += c;
        const std::size_t before = out.size();
        if (isObject ? !parseMembers(depth + 1) : !parseItems(depth + 1)) return false;
        ws();
        if (!eat(isObject ? '}' : ']')) return false;
        if (out.size() != before) {                     // 非空: 右括号前换行, 回到本值的深度
            out += '\n';
            out += indent(depth);
        }
        out += isObject ? '}' : ']';
        return true;
    }
    if (c == '"') return parseString();
    if (c == 't') return parseLiteral("true");
    if (c == 'f') return parseLiteral("false");
    if (c == 'n') return parseLiteral("null");
    return parseNumber();
}

}  // namespace debug_json_detail

/// 把 JSON 文本 (压缩的或已缩进的) 校验并按深度重新缩进。
///   level          这个值所在的嵌套深度 (顶层文档 = 0), 成员在 level+1
///   unwrapObject   true = 只输出最外层对象的成员 (并进当前对象用); 成员落在 level+1
/// 解析失败 (非法 JSON、unwrap 但最外层不是对象) 返回 false, out 不变。
inline bool reindentJson(const std::string& in, int level, bool unwrapObject, std::string& out) {
    debug_json_detail::Reprinter r(in);
    r.ws();
    if (r.i >= in.size()) return false;
    if (unwrapObject) {
        if (!r.eat('{')) return false;
        if (!r.parseMembers(level + 1)) return false;
        r.ws();
        if (!r.eat('}')) return false;
    } else {
        if (!r.parseValue(level)) return false;
    }
    r.ws();
    if (r.i != in.size()) return false;                   // 尾部有多余内容
    out.swap(r.out);
    return true;
}

}  // namespace rosiwit_slam
