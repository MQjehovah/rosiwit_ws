// 测试辅助: 在 /proc/self/task 里按名字找本进程的线程, 读它的 nice。
// 只在 Linux 上有意义 (生产环境也只有 Linux)。
#pragma once

#include <dirent.h>

#include <chrono>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <thread>

namespace thread_probe {

struct Info {
    bool found = false;
    int nice = 0;
};

/// 名字要完全等于 comm (pthread 名字上限 15 字符)
inline Info find(const std::string& name) {
    Info out;
    DIR* d = opendir("/proc/self/task");
    if (!d) return out;
    while (dirent* e = readdir(d)) {
        if (e->d_name[0] == '.') continue;
        const std::string base = std::string("/proc/self/task/") + e->d_name;
        std::ifstream comm((base + "/comm").c_str());
        std::string comm_name;
        std::getline(comm, comm_name);
        if (comm_name != name) continue;
        std::ifstream stat((base + "/stat").c_str());
        std::string line;
        std::getline(stat, line);
        const std::size_t close = line.rfind(')');
        std::istringstream rest(line.substr(close + 2));   // ')' 之后从第 3 个字段 (state) 开始
        std::string tok;
        for (int field = 3; field <= 19; ++field) { rest >> tok; }   // 第 19 个字段 = nice
        out.nice = std::atoi(tok.c_str());
        out.found = true;
    }
    closedir(d);
    return out;
}

/// 等到名字为 name 的线程出现且 nice 已生效 (线程名先写、nice 下一行才设:
/// 线程刚出现在 /proc 里时读到的可能还是旧值, 所以要轮询到期望值或超时)
inline Info waitForNice(const std::string& name, int expected_nice, int timeout_ms = 2000) {
    Info info;
    for (int i = 0; i < timeout_ms / 5; ++i) {
        info = find(name);
        if (info.found && info.nice == expected_nice) return info;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return info;   // 超时: 返回最后看到的值 (让断言报出实际值)
}

}  // namespace thread_probe
