#pragma once
// What the web server and the PS4 buttons may ask of the tracker. Thread-safe,
// and returns quickly: results show up in TrackStatus.

#include <chrono>
#include <optional>
#include <string>

#include "turret/core/state.h"

namespace turret {

class TrackerControl {
public:
    virtual ~TrackerControl() = default;
    // Follow whatever is at this point of the picture (full sensor pixels).
    // `taken`: the exposure of the picture the person was looking at. It is some
    // 50 ms old by then, and the gimbal may have turned since. None = right now.
    // `steer`: also move the gimbal. Only while it is armed, otherwise the
    // tracker just watches: arming must never start a movement. It steers for the
    // person who asked, and stops when they are gone. False with *error if the
    // camera is not delivering or tracking is off.
    virtual bool Lock(const std::string& camera, double x, double y,
                      std::optional<std::chrono::steady_clock::time_point> taken, bool steer, SourceId person, std::string* error) = 0;
    virtual void Drop() = 0;
};

}  // namespace turret
