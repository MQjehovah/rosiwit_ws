#pragma once

#include <string>

namespace rosiwit_camera {

/// Small pure-logic helper used by the capture node: after a run of
/// consecutive read failures the UVC device is likely stalled, so the node
/// should release and reopen it.
struct ReadFailurePolicy {
    int consecutive_failures = 0;
    int reopen_threshold = 50;

    /// Returns true when the caller should reopen the capture device.
    bool onFailure() { return ++consecutive_failures >= reopen_threshold; }

    void onSuccess() { consecutive_failures = 0; }
};

/// FourCC integer (V4L2/OpenCV) to a printable four-character string.
std::string fourccToString(int fourcc);

/// True when the FourCC is MJPG.
bool isMjpgFourcc(int fourcc);

}  // namespace rosiwit_camera
