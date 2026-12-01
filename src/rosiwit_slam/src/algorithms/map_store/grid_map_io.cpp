// src/algorithms/map_store/grid_map_io.cpp
#include "algorithms/map_store/grid_map_io.h"

#include <cstdio>
#include <fstream>
#include <sstream>
#include <vector>

namespace rosiwit_slam {

int GridMapIo::toPgm(int8_t cell) {
    if (cell < 0) return kUnknownPgm;
    const int v = cell > 100 ? 100 : static_cast<int>(cell);
    // 100 -> 0 (黑), 0 -> 254 (白, 留 1 格给 unknown 区分)
    return kFreePgm - (v * kFreePgm) / 100;
}

int8_t GridMapIo::fromPgm(int gray) {
    if (gray >= 250) return 0;
    if (gray >= 200 && gray <= 210) return -1;   // unknown 带
    if (gray <= 0) return 100;
    const int v = ((kFreePgm - gray) * 100 + kFreePgm / 2) / kFreePgm;
    return static_cast<int8_t>(v < 1 ? 1 : (v > 99 ? 99 : v));
}

std::string GridMapIo::yamlPathOf(const std::string& pgm_path) {
    const std::string kExt = ".pgm";
    if (pgm_path.size() > kExt.size() &&
        pgm_path.compare(pgm_path.size() - kExt.size(), kExt.size(), kExt) == 0) {
        return pgm_path.substr(0, pgm_path.size() - kExt.size()) + ".yaml";
    }
    return pgm_path + ".yaml";
}

bool GridMapIo::save(const GridInfo& grid, const std::string& pgm_path) {
    if (grid.width <= 0 || grid.height <= 0) return false;
    if (grid.data.size() < static_cast<size_t>(grid.width) * grid.height) return false;

    const std::string pgm_tmp = pgm_path + ".tmp";
    {
        std::ofstream f(pgm_tmp, std::ios::binary);
        if (!f) return false;
        // PGM P5, maxval 255. 栅格是 row-major 从 (origin_y + height*res) 到 origin_y,
        // 而 PGM 是**从上到下**逐行写 —— 所以要倒序行 (nav map_server 的惯例)。
        f << "P5\n" << grid.width << " " << grid.height << "\n255\n";
        std::vector<unsigned char> row(static_cast<size_t>(grid.width));
        for (int y = grid.height - 1; y >= 0; --y) {
            const int8_t* src = grid.data.data() + static_cast<size_t>(y) * grid.width;
            for (int x = 0; x < grid.width; ++x) {
                row[static_cast<size_t>(x)] = static_cast<unsigned char>(toPgm(src[x]));
            }
            f.write(reinterpret_cast<const char*>(row.data()), static_cast<std::streamsize>(row.size()));
        }
        f.flush();
        if (!f) return false;
    }

    const std::string yaml_path = yamlPathOf(pgm_path);
    const std::string yaml_tmp = yaml_path + ".tmp";
    {
        std::ofstream f(yaml_tmp);
        if (!f) return false;
        // image 用相对路径: 整个地图目录可整体搬走
        std::string image = pgm_path;
        const size_t slash = image.find_last_of("/\\");
        if (slash != std::string::npos) image = image.substr(slash + 1);
        f.setf(std::ios::fixed);
        f.precision(6);
        f << "image: " << image << "\n"
          << "resolution: " << grid.resolution << "\n"
          << "origin: [" << grid.origin_x << ", " << grid.origin_y << ", 0.0]\n"
          << "negate: 0\n"
          << "occupied_thresh: 0.65\n"
          << "free_thresh: 0.196\n";
        f.flush();
        if (!f) return false;
    }

    // 先换图再换旁车: rename 在同一个目录内是原子的
    if (std::rename(pgm_tmp.c_str(), pgm_path.c_str()) != 0) return false;
    if (std::rename(yaml_tmp.c_str(), yaml_path.c_str()) != 0) return false;
    return true;
}

bool GridMapIo::load(const std::string& pgm_path, GridInfo& grid) {
    const std::string yaml_path = yamlPathOf(pgm_path);
    grid.resolution = 0.05;
    grid.origin_x = 0.0;
    grid.origin_y = 0.0;
    {
        std::ifstream y(yaml_path);
        std::string line;
        while (std::getline(y, line)) {
            const size_t c = line.find(':');
            if (c == std::string::npos) continue;
            std::string key = line.substr(0, c);
            while (!key.empty() && (key.back() == ' ' || key.back() == '\t')) key.pop_back();
            std::string val = line.substr(c + 1);
            if (key == "resolution") {
                std::istringstream(val) >> grid.resolution;
            } else if (key == "origin") {
                const size_t lb = val.find('['), rb = val.find(']');
                if (lb != std::string::npos && rb != std::string::npos) {
                    std::string nums = val.substr(lb + 1, rb - lb - 1);
                    for (char& ch : nums) if (ch == ',') ch = ' ';
                    std::istringstream is(nums);
                    is >> grid.origin_x >> grid.origin_y;
                }
            }
        }
    }

    std::ifstream f(pgm_path, std::ios::binary);
    if (!f) return false;
    std::string magic;
    int w = 0, h = 0, maxval = 0;
    f >> magic >> w >> h >> maxval;
    if (magic != "P5" || w <= 0 || h <= 0 || maxval <= 0) return false;
    f.get();   // 单个空白
    std::vector<unsigned char> buf(static_cast<size_t>(h) * w);
    f.read(reinterpret_cast<char*>(buf.data()), static_cast<std::streamsize>(buf.size()));
    if (static_cast<size_t>(f.gcount()) != buf.size()) return false;

    grid.width = w;
    grid.height = h;
    grid.data.assign(static_cast<size_t>(w) * h, -1);
    for (int y = 0; y < h; ++y) {
        const int src_y = h - 1 - y;   // 存盘时倒序, 读回再翻正
        for (int x = 0; x < w; ++x) {
            grid.data[static_cast<size_t>(y) * w + x] =
                fromPgm(buf[static_cast<size_t>(src_y) * w + x]);
        }
    }
    return true;
}

}  // namespace rosiwit_slam
