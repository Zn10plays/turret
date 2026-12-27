#pragma once
// What the web server and the PS4 buttons may ask of the tracker. Thread-safe,
// and returns quickly: results show up in TrackStatus.

#include <string>

#include "turret/core/state.h"

namespace turret {

class TrackerControl {
public:
    virtual ~TrackerControl() = default;
    // Follow whatever is at this point of the picture (full sensor pixels).
    // `steer`: also move the gimbal. Only while it is armed, otherwise the
    // tracker just watches: arming must never start a movement. It steers for the
    // person who asked, and stops when they are gone. False with *error if the
    // camera is not delivering or tracking is off.
    virtual bool Lock(const std::string& camera, double x, double y, bool steer, SourceId person, std::string* error) = 0;
    virtual void Drop() = 0;
};

}  // namespace turret
