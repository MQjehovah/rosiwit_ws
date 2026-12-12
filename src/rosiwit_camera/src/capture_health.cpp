#include "rosiwit_camera/capture_health.h"

#include <cctype>

namespace rosiwit_camera {

std::string fourccToString(int fourcc) {
    std::string out(4, '?');
    for (int i = 0; i < 4; ++i) {
        const char c = static_cast<char>((fourcc >> (8 * i)) & 0xFF);
        out[static_cast<std::size_t>(i)] =
            std::isprint(static_cast<unsigned char>(c)) ? c : '?';
    }
    return out;
}

bool isMjpgFourcc(int fourcc) { return fourccToString(fourcc) == "MJPG"; }

}  // namespace rosiwit_camera
