#pragma once
// What the browser is told about each picture of the live view (docs/api.md):
// it draws the marks and turns the view with this, not with states that belong
// to another moment.

#include <optional>
#include <string>

#include "turret/camera/camera.h"
#include "turret/core/pose_history.h"

namespace turret::stream {

struct TargetBox { double x = 0, y = 0, width = 0, height = 0; };   // centre, full sensor pixels

// One line of JSON:
// {"t":exposure, ms of the server's clock,"roi":[x,y,w,h],"pose":[yaw,pitch],"box":[x,y,w,h]}
// Without "pose" or "box" if there is none.
std::string FrameNote(const camera::Frame& frame, const std::optional<Pose>& gimbal,
                      const std::optional<TargetBox>& target);

}  // namespace turret::stream
