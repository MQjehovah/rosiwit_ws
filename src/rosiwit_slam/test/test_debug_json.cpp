// slam_core/debug_json.h 的单元测试: 带格式的 JSON 写入器 + 压缩 JSON 的重新缩进。
//
// /slam/debug/state (2026-12-06) 用它生成人可读的调试 JSON。原来的 loc_stats 是手拼的字符串流:
// 键名缩写、布尔是 0/1、状态是数字, 而且 NaN 会直接写出非法 JSON。
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <string>

#include "slam_core/debug_json.h"

using namespace rosiwit_slam;

namespace {
size_t countOccurrences(const std::string& text, const std::string& needle) {
    size_t n = 0;
    for (size_t k = text.find(needle); k != std::string::npos; k = text.find(needle, k + needle.size())) ++n;
    return n;
}
}  // namespace

TEST(DebugJson, EmptyObject) {
    JsonWriter w;
    w.beginObject().endObject();
    EXPECT_EQ(w.str(), "{}");
}

TEST(DebugJson, Scalars) {
    JsonWriter w;
    w.beginObject();
    w.str("name", "1122地图终版");
    w.boolean("on", true);
    w.boolean("off", false);
    w.integer("count", 2598320LL);
    w.integer("neg", -1LL);
    w.num("ratio", 0.934);
    w.num("trailing", 12.300);       // 尾零去掉
    w.num("zero", 0.0);
    w.field("raw", "null");
    w.endObject();
    EXPECT_EQ(w.str(),
        "{\n"
        "  \"name\": \"1122地图终版\",\n"
        "  \"on\": true,\n"
        "  \"off\": false,\n"
        "  \"count\": 2598320,\n"
        "  \"neg\": -1,\n"
        "  \"ratio\": 0.934,\n"
        "  \"trailing\": 12.3,\n"
        "  \"zero\": 0,\n"
        "  \"raw\": null\n"
        "}");
}

TEST(DebugJson, NonFiniteNumbersBecomeNull) {
    JsonWriter w;
    w.beginObject();
    w.num("nan", std::numeric_limits<double>::quiet_NaN());
    w.num("inf", std::numeric_limits<double>::infinity());
    w.num("neginf", -std::numeric_limits<double>::infinity());
    w.endObject();
    EXPECT_EQ(w.str(),
        "{\n"
        "  \"nan\": null,\n"
        "  \"inf\": null,\n"
        "  \"neginf\": null\n"
        "}");
}

TEST(DebugJson, PrecisionIsBounded) {
    JsonWriter w;
    w.beginObject();
    w.num("a", 1.23456789);           // 默认 3 位
    w.num("b", 1.23456789, 5);
    w.num("c", 123.456789, 1);
    w.endObject();
    EXPECT_NE(w.str().find("\"a\": 1.235"), std::string::npos) << w.str();
    EXPECT_NE(w.str().find("\"b\": 1.23457"), std::string::npos) << w.str();
    EXPECT_NE(w.str().find("\"c\": 123.5"), std::string::npos) << w.str();
}

TEST(DebugJson, StringsAreEscaped) {
    JsonWriter w;
    w.beginObject();
    w.str("q", "say \"hi\"");
    w.str("bs", "a\\b");
    w.str("ctl", "line1\nline2\ttab\x01");
    w.str("brace", "}]{");           // 括号在字符串里不能被当成结构
    w.endObject();
    EXPECT_EQ(w.str(),
        "{\n"
        "  \"q\": \"say \\\"hi\\\"\",\n"
        "  \"bs\": \"a\\\\b\",\n"
        "  \"ctl\": \"line1\\nline2\\ttab\\u0001\",\n"
        "  \"brace\": \"}]{\"\n"
        "}");
}

TEST(DebugJson, NestingAndIndentation) {
    JsonWriter w;
    w.beginObject();
    w.integer("top", 1);
    w.beginObject("inner");
    w.str("a", "x");
    w.beginArray("vec");
    w.value(0.5);
    w.value(-1.25);
    w.endArray();
    w.beginObject("deeper");
    w.boolean("leaf", true);
    w.endObject();
    w.endObject();
    w.beginObject("emptyObj").endObject();
    w.beginArray("emptyArr").endArray();
    w.endObject();
    EXPECT_EQ(w.str(),
        "{\n"
        "  \"top\": 1,\n"
        "  \"inner\": {\n"
        "    \"a\": \"x\",\n"
        "    \"vec\": [\n"
        "      0.5,\n"
        "      -1.25\n"
        "    ],\n"
        "    \"deeper\": {\n"
        "      \"leaf\": true\n"
        "    }\n"
        "  },\n"
        "  \"emptyObj\": {},\n"
        "  \"emptyArr\": []\n"
        "}");
}

TEST(DebugJson, ArrayElementsCanBeStrings) {
    JsonWriter w;
    w.beginObject();
    w.beginArray("keys");
    w.value("a.b");
    w.value("say \"hi\"");
    w.value("中文");
    w.endArray();
    w.endObject();
    EXPECT_EQ(w.str(),
        "{\n"
        "  \"keys\": [\n"
        "    \"a.b\",\n"
        "    \"say \\\"hi\\\"\",\n"
        "    \"中文\"\n"
        "  ]\n"
        "}");
    std::string re;
    EXPECT_TRUE(reindentJson(w.str(), 0, false, re)) << w.str();
}

TEST(DebugJson, WriterStartsAtGivenLevel) {
    // 从第 1 层开始写 (嵌进别人的文档时用): 这个对象本身在第 1 层, 成员在第 2 层 (4 个空格)
    JsonWriter w(1);
    w.beginObject();
    w.integer("k", 1);
    w.endObject();
    EXPECT_EQ(w.str(), "{\n    \"k\": 1\n  }");
}

TEST(DebugJson, ReindentCompactJson) {
    std::string out;
    ASSERT_TRUE(reindentJson(R"({"a":1,"b":{"c":[1,2,{"d":"e"}]},"f":true})", 0, false, out));
    EXPECT_EQ(out,
        "{\n"
        "  \"a\": 1,\n"
        "  \"b\": {\n"
        "    \"c\": [\n"
        "      1,\n"
        "      2,\n"
        "      {\n"
        "        \"d\": \"e\"\n"
        "      }\n"
        "    ]\n"
        "  },\n"
        "  \"f\": true\n"
        "}");
}

TEST(DebugJson, ReindentAtLevel) {
    // level = 值本身所在的嵌套深度, 成员在 level+1: 第 1 层的对象成员缩进 4 个空格, 右括号 2 个
    std::string out;
    ASSERT_TRUE(reindentJson(R"({"a":1})", 1, false, out));
    EXPECT_EQ(out, "{\n    \"a\": 1\n  }");
}

TEST(DebugJson, ReindentUnwrapDropsOuterBraces) {
    // 并进当前对象: 只要成员, 不要外层括号。level 指这个对象本来所在的深度 (顶层 = 0),
    // 成员落在 level+1 —— 正好是顶层对象的成员缩进。首尾不带换行 (换行由写入器在拼接时补)。
    std::string out;
    ASSERT_TRUE(reindentJson(R"({"a":1,"b":{"c":2}})", 0, true, out));
    EXPECT_EQ(out, "  \"a\": 1,\n  \"b\": {\n    \"c\": 2\n  }");
}

TEST(DebugJson, WriterSplicesReindentedMembers) {
    // 核心给出一整块 JSON, ROS 层把它的成员并进顶层文档: 缩进必须严丝合缝
    JsonWriter w;
    w.beginObject();
    w.integer("stamp", 7);
    std::string frag;
    ASSERT_TRUE(reindentJson(R"({"localization":{"status":"LOCALIZED"},"mapping":{}})",
                             w.memberLevel() - 1, true, frag));
    w.rawMembers(frag);
    w.str("mode", "localization");
    w.endObject();
    EXPECT_EQ(w.str(),
        "{\n"
        "  \"stamp\": 7,\n"
        "  \"localization\": {\n"
        "    \"status\": \"LOCALIZED\"\n"
        "  },\n"
        "  \"mapping\": {},\n"
        "  \"mode\": \"localization\"\n"
        "}");
}

TEST(DebugJson, SplicingEmptyFragmentAddsNothing) {
    JsonWriter w;
    w.beginObject();
    std::string frag;
    ASSERT_TRUE(reindentJson("{}", 0, true, frag));
    w.rawMembers(frag);
    w.integer("a", 1);
    w.endObject();
    EXPECT_EQ(w.str(), "{\n  \"a\": 1\n}");
}

TEST(DebugJson, ReindentUnwrapOfEmptyObjectGivesEmpty) {
    std::string out = "untouched";
    ASSERT_TRUE(reindentJson("{}", 0, true, out));
    EXPECT_EQ(out, "");
}

TEST(DebugJson, ReindentKeepsStringsVerbatim) {
    // 字符串里的括号/引号/转义不能被当成结构
    std::string out;
    ASSERT_TRUE(reindentJson(R"({"s":"a}\"b,{[","t":"中文\n","u":"x, y"})", 0, false, out));
    EXPECT_NE(out.find(R"("s": "a}\"b,{[")"), std::string::npos) << out;
    EXPECT_NE(out.find(R"("t": "中文\n")"), std::string::npos) << out;
    EXPECT_NE(out.find(R"("u": "x, y")"), std::string::npos) << out;
    // 转义序列原样保留 (不二次转义): 输入里的 \" 和 \n 在输出里各出现一次, 且没有被转成 \\"
    EXPECT_EQ(countOccurrences(out, "\\\""), 1u) << out;
    EXPECT_EQ(countOccurrences(out, "\\n"), 1u) << out;
    EXPECT_EQ(out.find("\\\\\""), std::string::npos) << out;
}

TEST(DebugJson, ReindentAcceptsPrettyInputAndIsIdempotent) {
    JsonWriter w;
    w.beginObject();
    w.integer("a", 1);
    w.beginObject("b");
    w.str("c", "z");
    w.endObject();
    w.endObject();
    const std::string once = w.str();
    std::string twice;
    ASSERT_TRUE(reindentJson(once, 0, false, twice));
    EXPECT_EQ(twice, once);
}

TEST(DebugJson, ReindentHandlesLiteralsAndWhitespace) {
    std::string out;
    ASSERT_TRUE(reindentJson(" [ 1 , null , true , false , -2.5e2 ] ", 0, false, out));
    EXPECT_EQ(out, "[\n  1,\n  null,\n  true,\n  false,\n  -2.5e2\n]");
}

TEST(DebugJson, ReindentRejectsMalformedInput) {
    std::string out;
    EXPECT_FALSE(reindentJson("", 0, false, out));
    EXPECT_FALSE(reindentJson("{", 0, false, out));
    EXPECT_FALSE(reindentJson(R"({"a":1,})", 0, false, out));
    EXPECT_FALSE(reindentJson(R"({"a":1 "b":2})", 0, false, out));
    EXPECT_FALSE(reindentJson(R"({"a":"unterminated})", 0, false, out));
    EXPECT_FALSE(reindentJson(R"({"a":1} trailing)", 0, false, out));
    EXPECT_FALSE(reindentJson("[1,2]", 0, true, out));      // unwrap 只对对象有意义
    EXPECT_FALSE(reindentJson("nonsense", 0, false, out));
}

TEST(DebugJson, EveryWriterOutputIsValidJson) {
    // 写入器的产物必须能被解析器读回 (格式合法), 包括边界值
    JsonWriter w;
    w.beginObject();
    w.num("nan", std::numeric_limits<double>::quiet_NaN());
    w.str("s", "\x7f\"\\");
    w.beginArray("arr");
    w.value(std::numeric_limits<double>::infinity());
    w.endArray();
    w.beginObject("o").endObject();
    w.endObject();
    std::string out;
    ASSERT_TRUE(reindentJson(w.str(), 0, false, out)) << w.str();
}

int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
