#include "turret/camera/camera.h"

namespace turret::camera {

bool Camera::SetRoi(const Roi& roi) {
    const bool was_grabbing = IsGrabbing();
    FrameCallback cb = callback_;
    if (was_grabbing) Stop();

    CameraConfig c = config();
    c.roi = roi;
    bool ok = Configure(c);
    if (was_grabbing) ok = Start(std::move(cb)) && ok;
    return ok;
}

const char* ToString(TriggerMode mode) {
    switch (mode) {
        case TriggerMode::FreeRun: return "free-run";
        case TriggerMode::Software: return "software";
        case TriggerMode::Hardware: return "hardware";
    }
    return "?";
}

}  // namespace turret::camera
