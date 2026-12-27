#include "turret/stream/frame_note.h"

#include <chrono>
#include <cmath>
#include <cstdio>

namespace turret::stream {

std::string FrameNote(const camera::Frame& f, const std::optional<Pose>& gimbal, const std::optional<TargetBox>& target) {
    char text[160];
    std::snprintf(text, sizeof text, "{\"t\":%.1f,\"roi\":[%d,%d,%d,%d]",
                  std::chrono::duration<double, std::milli>(f.exposure_time.time_since_epoch()).count(), f.offset_x,
                  f.offset_y, f.width, f.height);
    std::string out = text;
    if (gimbal && std::isfinite(gimbal->yaw) && std::isfinite(gimbal->pitch)) {
        std::snprintf(text, sizeof text, ",\"pose\":[%.6f,%.6f]", gimbal->yaw, gimbal->pitch);
        out += text;
    }
    if (target && std::isfinite(target->x + target->y + target->width + target->height)) {
        std::snprintf(text, sizeof text, ",\"box\":[%.1f,%.1f,%.1f,%.1f]", target->x, target->y, target->width, target->height);
        out += text;
    }
    return out + "}";
}

}  // namespace turret::stream
